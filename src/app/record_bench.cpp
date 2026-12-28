#include "common/frame_pool.hpp"
#include "common/latest_slot.hpp"
#include "inference/bpu_yolo.hpp"
#include "media/x5_camera.hpp"
#include "record/vpu_recorder.hpp"
#include "tracking/byte_tracker.hpp"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <vector>

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using pocket::media::X5Camera;
using namespace pocket::record;
using namespace std::chrono_literals;

constexpr char model[] = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                         "yolo11n_detect_bayese_640x640_nv12.bin";
constexpr std::uint64_t bench_subject = 1;
constexpr std::uint64_t dwell_ns = 500'000'000;
constexpr std::uint64_t late_after_ns = 210'000'000;
std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void interrupt(int) { interrupted.store(true, std::memory_order_relaxed); }

std::uint64_t mono_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

struct Options {
    fs::path out;
    unsigned seconds = 0;
    unsigned cycles = 1;
    unsigned snapshots = 0;
    bool bpu = false;
    VpuOptions vpu{};
};

unsigned number(std::string_view value, unsigned max, bool allow_zero = false) {
    unsigned result = 0;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, result);
    if (parsed.ec != std::errc{} || parsed.ptr != end || result > max || (!allow_zero && !result)) {
        throw std::invalid_argument("invalid numeric value: " + std::string(value));
    }
    return result;
}

Options options(int argc, char** argv) {
    Options opts;
    bool cycles_set = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view name = argv[i];
        if (name == "--with-bpu") {
            opts.bpu = true;
            continue;
        }
        if (++i == argc) throw std::invalid_argument("missing value for " + std::string(name));
        const std::string_view value = argv[i];
        if (name == "--out") {
            opts.out = argv[i];
        } else if (name == "--record") {
            opts.seconds = number(value, 3600);
        } else if (name == "--cycles") {
            opts.cycles = number(value, 100);
            cycles_set = true;
        } else if (name == "--snapshots") {
            opts.snapshots = number(value, 100);
        } else if (name == "--slow-disk-ms") {
            opts.vpu.slow_disk_ms = number(value, 1000, true);
        } else if (name == "--min-free-mb") {
            opts.vpu.min_free_mib = number(value, 1'000'000, true);
        } else {
            throw std::invalid_argument("unknown argument: " + std::string(name));
        }
    }
    if (cycles_set && !opts.seconds) opts.seconds = 5;
    if (opts.out.empty() || (!opts.seconds && !opts.snapshots)) {
        throw std::invalid_argument("set --out and at least one of --record, --cycles or --snapshots");
    }
    if (!fs::create_directory(opts.out)) throw std::invalid_argument("--out must be a new directory");
    return opts;
}

FramePtr owned_frame(const X5Camera::FrameLease& lease, int width, int height,
                     pocket::common::FramePool* pool = nullptr) {
    const auto pixels = lease.nv12();
    const auto row_bytes = static_cast<std::size_t>(width);
    const auto y_size = row_bytes * height;
    const auto copy_plane = [row_bytes](pocket::inference::Nv12Plane plane, int rows, std::uint8_t* dest) {
        if (plane.stride == row_bytes) {
            std::memcpy(dest, plane.data, rows * row_bytes);
        } else {
            for (int row = 0; row < rows; ++row) {
                std::memcpy(dest + row * row_bytes, plane.data + row * plane.stride, row_bytes);
            }
        }
    };
    const auto copy_pixels = [&](std::uint8_t* dest) {
        copy_plane(pixels.y, height, dest);
        copy_plane(pixels.uv, height / 2, dest + y_size);
    };
    const auto id = lease.frame_id();
    const auto pts_ns = lease.received_ns();
    if (pool) return pool->acquire(id, pts_ns, copy_pixels);
    auto frame = std::make_shared<Frame>(Frame{id, pts_ns, {}});
    frame->nv12.resize(y_size * 3 / 2);
    copy_pixels(frame->nv12.data());
    return frame;
}

struct ShotJob {
    SnapshotObservation obs{};
    SnapshotResult result{ShotStatus::waiting};
    std::uint64_t decision_ns = 0;
    const char* scenario = "";
};

class SnapshotBench {
public:
    SnapshotBench(const fs::path& directory, unsigned count) : directory_(directory), count_(count),
        report_(directory / "shots.csv") {
        report_.exceptions(std::ios::badbit | std::ios::failbit);
        report_ << "epoch,subject,observed_frame_id,selected_frame_id,observed_mono_ns,decision_mono_ns,"
                   "status,file,observation_source,scenario\n";
        writer_ = std::thread([this] { write(); });
    }

    ~SnapshotBench() { stop(); }

    void stop() {
        slot_.stop();
        if (writer_.joinable()) writer_.join();
    }

    unsigned completed() const { return completed_.load(); }
    unsigned saved() const { return saved_; }  // After stop().
    bool failed() const { return failed_.load(); }

    void sample(std::uint32_t detection_id, std::uint64_t observed_ns, const FramePtr& preview) {
        if (failed() || completed() == count_ || completed() < submitted_) return;
        const auto epoch = submitted_ + 1;
        if (!epoch_begin_ns_) {
            controller_.authorize(epoch, bench_subject);
            epoch_begin_ns_ = observed_ns;
        }
        const bool missing = count_ >= 20 && epoch == count_ - 1;
        const bool late = count_ >= 20 && epoch == count_;
        const bool settled = observed_ns - epoch_begin_ns_ >= dwell_ns;
        if (!missing || !settled) ring_.push(preview);
        SnapshotObservation obs{epoch, bench_subject, detection_id, observed_ns, true, 0, 0};
        const auto now = mono_ns();
        if (late && settled) {
            if (!delayed_) delayed_ = obs;
            if (now - delayed_->observed_ns < late_after_ns) return;
            obs = *delayed_;
        }
        auto result = controller_.observe(obs, now, ring_);
        if (result.status == ShotStatus::waiting) return;
        const auto expected = missing ? ShotStatus::missing_frame : late ? ShotStatus::late : ShotStatus::ready;
        if (result.status != expected) unexpected_.store(true);
        slot_.publish({obs, std::move(result), now, missing ? "missing" : late ? "delayed" : "normal"});
        ++submitted_;
        epoch_begin_ns_ = 0;
        delayed_.reset();
    }

private:
    void write() {
        try {
            ShotJob job;
            while (slot_.take(job)) {
                std::string name;
                auto status = job.result.status;
                if (status == ShotStatus::ready) {
                    name = "shot-" + std::to_string(job.obs.epoch) + ".ppm";
                    status = job.result.complete_write(write_snapshot(directory_ / name, *job.result.frame));
                    if (status == ShotStatus::saved) {
                        ++saved_;
                    } else {
                        name.clear();
                        failed_.store(true);
                    }
                }
                report_ << job.obs.epoch << ',' << job.obs.subject << ',' << job.obs.frame_id << ',';
                if (job.result.frame) report_ << job.result.frame->id;
                report_ << ',' << job.obs.observed_ns << ',' << job.decision_ns << ','
                        << shot_status_name(status) << ',' << name << ",scripted_fixed_mount,"
                        << job.scenario << '\n' << std::flush;
                if (unexpected_.load()) failed_.store(true);
                ++completed_;
            }
        } catch (const std::exception& error) {
            std::cerr << "snapshot writer: " << error.what() << '\n';
            failed_.store(true);
        }
    }

    const fs::path directory_;
    const unsigned count_;
    SnapshotController controller_;
    HighResRing ring_{16};
    std::optional<SnapshotObservation> delayed_;
    std::uint64_t epoch_begin_ns_ = 0;
    unsigned submitted_ = 0;
    unsigned saved_ = 0;
    std::atomic<unsigned> completed_{0};
    std::atomic<bool> failed_{false};
    std::atomic<bool> unexpected_{false};
    std::ofstream report_;
    pocket::common::LatestSlot<ShotJob> slot_;
    std::thread writer_;
};

class Capture {
public:
    Capture(X5Camera& camera, VpuRecorder& recorder, SnapshotBench* shots,
            pocket::inference::BpuYoloDetector* detector)
        : camera_(camera), recorder_(recorder), shots_(shots) {
        stamps.reserve(19'000);
        if (detector) infer_ = std::thread([this, detector] { infer(*detector); });
        try {
            capture_ = std::thread([this, detector] { capture(detector != nullptr); });
        } catch (...) {
            stop();
            throw;
        }
    }

    ~Capture() { stop(); }

    void stop() {
        stop_.store(true);
        if (capture_.joinable()) capture_.join();
        latest_.stop();
        if (infer_.joinable()) infer_.join();
    }

    bool ready() const { return ready_.load(); }
    bool failed() const { return failed_.load() || (shots_ && shots_->failed()); }

    // Access these on the owner thread after stop().
    std::vector<std::uint64_t> stamps;
    std::uint64_t matched = 0;
    std::uint64_t mismatched = 0;
    std::uint64_t bpu_frames = 0;
    std::uint64_t tracks = 0;

private:
    struct DetectionStamp {
        std::uint32_t frame_id;
        std::uint64_t received_ns;
    };

    void pair_frames(std::deque<DetectionStamp>& detections, std::deque<FramePtr>& previews) {
        while (!detections.empty() && !previews.empty()) {
            const auto detection = detections.front();
            const auto& preview = previews.front();
            const auto delta = preview->id - detection.frame_id;
            if (delta == 0) {
                ++matched;
                ready_.store(true);
                if (shots_) shots_->sample(detection.frame_id, detection.received_ns, preview);
                detections.pop_front();
                previews.pop_front();
            } else {
                // A short unsigned distance orders IDs across 32-bit wraparound.
                if (delta < 0x80000000u) {
                    detections.pop_front();
                } else {
                    previews.pop_front();
                }
                ++mismatched;
            }
        }
        if (detections.size() > 4) {
            detections.pop_front();
            ++mismatched;
        }
        if (previews.size() > 4) {
            previews.pop_front();
            ++mismatched;
        }
    }

    void capture(bool with_bpu) {
        unsigned misses = 0;
        std::deque<DetectionStamp> detections;
        std::deque<FramePtr> previews;
        try {
            while (!stop_.load()) {
                std::uint32_t id = 0;
                std::uint64_t observed_ns = 0;
                FramePtr detection;
                {
                    const auto lease = camera_.acquire(X5Camera::Stream::detection, 80);
                    if (lease) {
                        id = lease.frame_id();
                        observed_ns = lease.received_ns();
                        if (with_bpu) {
                            detection = owned_frame(lease, pocket::inference::yolo_width,
                                                    pocket::inference::yolo_height, &detection_pool_);
                        }
                    }
                }
                FramePtr preview;
                {
                    const auto lease = camera_.acquire(X5Camera::Stream::preview, 80);
                    if (lease) preview = owned_frame(lease, record_width, record_height, &preview_pool_);
                }
                if (detection) latest_.publish(std::move(detection));
                if (preview) {
                    stamps.push_back(preview->pts_ns);
                    recorder_.offer(preview);
                    previews.push_back(preview);
                }
                if (observed_ns) detections.push_back({id, observed_ns});
                pair_frames(detections, previews);
                if (preview && observed_ns) {
                    misses = 0;
                } else if (++misses == 20) {
                    throw std::runtime_error("20 consecutive incomplete camera acquisitions");
                }
            }
        } catch (const std::exception& error) {
            std::cerr << "capture: " << error.what() << '\n';
            failed_.store(true);
        }
    }

    void infer(pocket::inference::BpuYoloDetector& detector) {
        try {
            pocket::tracking::ByteTracker tracker;
            FramePtr frame;
            while (latest_.take(frame)) {
                const auto view = pocket::inference::packed_yolo_frame(frame->nv12.data(), frame->nv12.size());
                const auto result = detector.detect(view);
                tracks += tracker.update(result.detections, frame->pts_ns).size();
                ++bpu_frames;
            }
        } catch (const std::exception& error) {
            std::cerr << "inference: " << error.what() << '\n';
            failed_.store(true);
        }
    }

    X5Camera& camera_;
    VpuRecorder& recorder_;
    SnapshotBench* shots_;
    pocket::common::FramePool detection_pool_{4, pocket::inference::yolo_frame_bytes};
    pocket::common::FramePool preview_pool_{8, record_bytes};
    pocket::common::LatestSlot<FramePtr> latest_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> ready_{false};
    std::atomic<bool> failed_{false};
    std::thread infer_;
    std::thread capture_;
};

std::size_t fd_count() {
    // The directory iterator owns one descriptor during enumeration.
    return static_cast<std::size_t>(std::distance(fs::directory_iterator("/proc/self/fd"),
                                                  fs::directory_iterator{})) - 1;
}

struct Segment {
    double elapsed_seconds = 0;
    std::size_t fd_start = 0;
    std::size_t fd_end = 0;
    VpuStats stats;
};

bool wait_until(Clock::time_point deadline, const Capture& capture) {
    while (Clock::now() < deadline && !capture.failed() && !interrupted.load()) {
        std::this_thread::sleep_until(std::min(deadline, Clock::now() + 10ms));
    }
    return !capture.failed() && !interrupted.load();
}

double capture_p95(const Capture& capture) {
    if (capture.stamps.size() < 2) return 0;
    std::vector<std::uint64_t> intervals;
    intervals.reserve(capture.stamps.size() - 1);
    for (std::size_t i = 1; i < capture.stamps.size(); ++i) {
        intervals.push_back(capture.stamps[i] - capture.stamps[i - 1]);
    }
    const auto p95 = intervals.begin() + (intervals.size() * 95 - 1) / 100;
    std::nth_element(intervals.begin(), p95, intervals.end());
    return *p95 / 1'000'000.0;
}

void report_run(const Options& opts, const Capture& capture, const std::vector<Segment>& segments,
                const pocket::media::X5FrameStats& lease, const SnapshotBench* shots, int rc) {
    std::ofstream out(opts.out / "run.json");
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << std::setprecision(10) << std::boolalpha
        << "{\n  \"encoding\":\"hardware H.264 Annex B\",\"width\":" << record_width
        << ",\"height\":" << record_height << ",\"nominal_fps\":" << record_fps
        << ",\"slow_disk_ms\":" << opts.vpu.slow_disk_ms << ",\"min_free_mib\":" << opts.vpu.min_free_mib
        << ",\"capture_frames\":" << capture.stamps.size() << ",\"capture_p95_ms\":" << capture_p95(capture)
        << ",\"matched_frames\":" << capture.matched << ",\"mismatched_frames\":" << capture.mismatched
        << ",\"with_bpu\":" << opts.bpu << ",\"bpu_frames\":" << capture.bpu_frames
        << ",\"tracker_outputs\":" << capture.tracks
        << ",\n  \"lease\":{\"borrowed\":" << lease.borrowed << ",\"returned\":" << lease.returned
        << ",\"outstanding\":" << lease.outstanding << ",\"duplicate_returns\":" << lease.duplicate_returns
        << ",\"max_held\":" << lease.max_held << ",\"get_errors\":" << lease.get_errors << '}';
    if (shots) {
        out << ",\n  \"snapshots\":{\"requested\":" << opts.snapshots << ",\"completed\":" << shots->completed()
            << ",\"saved\":" << shots->saved() << ",\"observation_source\":\"scripted_fixed_mount\"}";
    }
    out << ",\n  \"segments\":[";
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& segment = segments[i];
        const auto& stats = segment.stats;
        const auto& queue = stats.queue;
        out << (i ? ",\n" : "\n") << "    {\"index\":" << i + 1
            << ",\"elapsed_seconds\":" << segment.elapsed_seconds
            << ",\"fd_start\":" << segment.fd_start << ",\"fd_end\":" << segment.fd_end
            << ",\"encoded_frames\":" << stats.encoded << ",\"bytes\":" << stats.bytes
            << ",\"dropped_frames\":" << queue.dropped_full + queue.dropped_busy + queue.dropped_stopped
            << ",\"dropped_full\":" << queue.dropped_full << ",\"dropped_busy\":" << queue.dropped_busy
            << ",\"dropped_stopped\":" << queue.dropped_stopped << ",\"rejected_pts\":" << queue.rejected_pts
            << ",\"queue_max_depth\":" << queue.max_depth << ",\"low_space\":" << queue.low_space
            << ",\"low_space_available_mib\":" << stats.low_space_available_mib
            << ",\"low_space_elapsed_ns\":" << stats.low_space_elapsed_ns
            << ",\"worker_error\":" << !stats.error.empty() << '}';
    }
    out << "\n  ],\"exit_rc\":" << rc << "\n}\n";
    out.close();
}

int run(const Options& opts) {
    std::unique_ptr<pocket::inference::BpuYoloDetector> detector;
    if (opts.bpu) {
        detector = std::make_unique<pocket::inference::BpuYoloDetector>(model);
        const std::vector<std::uint8_t> warmup(pocket::inference::yolo_frame_bytes);
        detector->detect(pocket::inference::packed_yolo_frame(warmup.data(), warmup.size()));
    }
    X5Camera camera((opts.out / "lifecycle.csv").string(), {record_width, record_height});
    VpuRecorder recorder;
    auto shots = opts.snapshots ? std::make_unique<SnapshotBench>(opts.out, opts.snapshots) : nullptr;
    Capture capture(camera, recorder, shots.get(), detector.get());
    const auto ready_deadline = Clock::now() + 5s;
    while (!capture.ready() && Clock::now() < ready_deadline && !capture.failed() && !interrupted.load()) {
        std::this_thread::sleep_for(10ms);
    }
    bool healthy = capture.ready() && !capture.failed() && !interrupted.load();
    bool low_space = false;
    std::vector<Segment> segments;
    for (unsigned cycle = 1; opts.seconds && cycle <= opts.cycles && healthy && !low_space; ++cycle) {
        Segment segment;
        recorder.start(opts.out / ("segment-" + std::to_string(cycle)), opts.vpu);
        const auto begin = Clock::now();
        const auto deadline = begin + std::chrono::seconds(opts.seconds);
        healthy = wait_until(begin + 500ms, capture);
        segment.fd_start = fd_count();
        healthy = healthy && wait_until(deadline, capture);
        segment.fd_end = fd_count();
        const auto end = Clock::now();
        segment.stats = recorder.stop();
        segment.elapsed_seconds = std::chrono::duration<double>(end - begin).count();
        low_space = segment.stats.queue.low_space;
        const bool fd_ok = low_space ? (segment.fd_end <= segment.fd_start)
                                     : (segment.fd_start == segment.fd_end);
        healthy = healthy && segment.stats.error.empty() && fd_ok &&
                  (low_space || segment.stats.encoded != 0);
        segments.push_back(std::move(segment));
    }
    const auto shots_deadline = Clock::now() + std::chrono::seconds(opts.snapshots * 2 + 5);
    while (healthy && shots && shots->completed() < opts.snapshots && Clock::now() < shots_deadline) {
        healthy = wait_until(Clock::now() + 10ms, capture);
    }
    capture.stop();
    if (shots) shots->stop();
    const auto lease = camera.stats();
    healthy = healthy && !capture.failed() && !interrupted.load() &&
              (!opts.bpu || capture.bpu_frames > 0) &&
              (!shots || (shots->completed() == opts.snapshots &&
                          shots->saved() == opts.snapshots - (opts.snapshots >= 20 ? 2 : 0)));
    const int rc = camera.close(healthy) ? (low_space ? 2 : 0) : 1;
    report_run(opts, capture, segments, lease, shots.get(), rc);
    std::cout << "record exit_rc=" << rc << " capture_frames=" << capture.stamps.size()
              << " capture_p95_ms=" << capture_p95(capture) << " leases=" << lease.borrowed << '/'
              << lease.returned << " bpu_frames=" << capture.bpu_frames << '\n';
    return rc;
}
}

int main(int argc, char** argv) {
    try {
        std::signal(SIGINT, interrupt);
        std::signal(SIGTERM, interrupt);
        return run(options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        std::cerr << "Usage: pocket_record_bench --out DIR [--record SECONDS] [--cycles N] "
                     "[--with-bpu] [--slow-disk-ms MS] [--min-free-mb MIB] [--snapshots N]\n";
        return 1;
    }
}
