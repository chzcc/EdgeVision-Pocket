#include "app/pocket_orchestrator.hpp"
#include "calibration/calibration_loader.hpp"
#include "common/frame_pool.hpp"
#include "common/latest_slot.hpp"
#include "eis/eis_stabilizer.hpp"
#include "gimbal/codec.hpp"
#include "inference/bpu_yolo.hpp"
#include "media/x5_camera.hpp"
#include "record/vpu_recorder.hpp"
#include "stabilization/horizon_estimator.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <sys/epoll.h>
#include <sys/resource.h>
#include <sys/timerfd.h>
#include <unistd.h>

namespace {

namespace fs = std::filesystem;
using namespace pocket;
using namespace pocket::app;
using namespace pocket::inference;
using namespace pocket::record;
using media::X5Camera;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr char model[] = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                         "yolo11n_detect_bayese_640x640_nv12.bin";
constexpr std::uint64_t second = 1'000'000'000;
constexpr std::uint64_t period = second / 100;
std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void interrupt(int) { interrupted.store(true, std::memory_order_relaxed); }

std::uint64_t mono_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

struct Options {
    fs::path out;
    fs::path calibration;
    std::optional<modes::SpeedProfile> speed;
    bool demo{};
    bool record{};
    bool horizon{};
    int horizon_stride = 3;
    bool has_horizon_stride = false;
    bool eis{};
};

Options options(int argc, char** argv) {
    Options result;
    bool ab = false;
    bool has_record = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--demo" && !result.demo) {
            result.demo = true;
        } else if (arg == "--out" && result.out.empty() && i + 1 < argc) {
            result.out = argv[++i];
        } else if (arg == "--ab-seconds" && !ab && i + 1 < argc && std::string_view(argv[++i]) == "60") {
            ab = true;
        } else if (arg == "--record" && !has_record && i + 1 < argc) {
            const std::string_view setting = argv[++i];
            if (setting != "on" && setting != "off") throw std::invalid_argument("use --record on or off");
            result.record = setting == "on";
            has_record = true;
        } else if (arg == "--calibration" && result.calibration.empty() && i + 1 < argc) {
            const std::string_view path = argv[++i];
            if (path.empty()) throw std::invalid_argument("--calibration requires a YAML path");
            result.calibration = path;
        } else if (arg == "--speed" && !result.speed && i + 1 < argc) {
            const std::string_view setting = argv[++i];
            if (setting == "slow") result.speed = modes::SpeedProfile::Slow;
            else if (setting == "standard") result.speed = modes::SpeedProfile::Standard;
            else if (setting == "fast") result.speed = modes::SpeedProfile::Fast;
            else throw std::invalid_argument("use --speed slow, standard or fast");
        } else if (arg == "--horizon" && !result.horizon) {
            result.horizon = true;
        } else if (arg == "--horizon-stride" && !result.has_horizon_stride && i + 1 < argc) {
            const std::string_view setting = argv[++i];
            const auto end = setting.data() + setting.size();
            const auto parsed = std::from_chars(setting.data(), end, result.horizon_stride, 10);
            if (parsed.ec != std::errc{} || parsed.ptr != end ||
                result.horizon_stride < 1 || result.horizon_stride > 30) {
                throw std::invalid_argument("--horizon-stride requires an integer from 1 to 30");
            }
            result.has_horizon_stride = true;
        } else if (arg == "--eis" && !result.eis) {
            result.eis = true;
        } else {
            throw std::invalid_argument("invalid argument: " + std::string(arg));
        }
    }
    if (result.has_horizon_stride && !result.horizon)
        throw std::invalid_argument("--horizon-stride requires --horizon");
    if (result.demo == ab || has_record != ab || result.out.empty())
        throw std::invalid_argument("select --demo or --ab-seconds 60 --record on|off and a new --out directory");
    return result;
}

std::ofstream output(const fs::path& path) {
    std::ofstream stream(path);
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    return stream;
}

class Fd {
public:
    ~Fd() { if (fd_ >= 0) close(fd_); }
    Fd() = default;
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    int* address() { return &fd_; }
    operator int() const { return fd_; }
private:
    int fd_{-1};
};

void sys_ok(int rc, const char* operation) {
    if (rc < 0) throw std::system_error(errno, std::generic_category(), operation);
}

void make_nonblocking(int fd) {
    sys_ok(fcntl(fd, F_SETFL, O_NONBLOCK), "set PTY nonblocking");
    sys_ok(fcntl(fd, F_SETFD, FD_CLOEXEC), "set PTY close-on-exec");
}

struct ControlRow {
    std::uint64_t sent_ns, reply_ns, expirations;
    ControlSample sample;
};

// The fixture echoes a sequence in an unused mock attitude field. Gate only receives
// joint angles and angular rates, with names and units assigned at the decode boundary.
xf::Reply mock_reply(std::uint16_t sequence, bool manual) {
    xf::Reply reply{0xb5, 0x9a, 0x26, 0, 0x19, static_cast<std::uint8_t>(manual ? 0x21 : 0)};
    reply[12] = static_cast<std::uint8_t>(sequence);
    reply[13] = static_cast<std::uint8_t>(sequence >> 8);
    std::uint16_t crc = 0;
    for (std::size_t i = 0; i < reply.size() - 2; ++i) {
        crc ^= static_cast<std::uint16_t>(reply[i] << 8);
        for (int bit = 0; bit < 8; ++bit)
            crc = static_cast<std::uint16_t>((crc << 1) ^ (crc & 0x8000 ? 0x1021 : 0));
    }
    reply[24] = static_cast<std::uint8_t>(crc >> 8);
    reply[25] = static_cast<std::uint8_t>(crc);
    return reply;
}

class PtyControl {
public:
    explicit PtyControl(PocketOrchestrator& app) : app_(app) {
        rows.reserve(7'000);
        sys_ok(openpty(master_.address(), slave_.address(), nullptr, nullptr, nullptr), "openpty");
        termios settings{};
        sys_ok(tcgetattr(slave_, &settings), "get PTY settings");
        cfmakeraw(&settings);
        sys_ok(tcsetattr(slave_, TCSANOW, &settings), "set raw PTY");
        make_nonblocking(master_);
        make_nonblocking(slave_);
        *timer_.address() = timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC | TFD_NONBLOCK);
        sys_ok(timer_, "timerfd_create");
        *epoll_.address() = epoll_create1(EPOLL_CLOEXEC);
        sys_ok(epoll_, "epoll_create1");
        monitor(timer_);
        monitor(slave_);
        peer_ = std::thread([this] { guarded([this] { mock_loop(); }); });
        try {
            worker_ = std::thread([this] { guarded([this] { control_loop(); }); });
        } catch (...) {
            stop();
            throw;
        }
    }

    ~PtyControl() { stop(); }

    void stop() {
        app_.stop_control();
        stopping_ = true;
        if (worker_.joinable()) worker_.join();
        if (peer_.joinable()) peer_.join();
    }

    std::atomic<bool> request_manual{false}, manual_confirmed{false}, failed{false}, severe_delay{false};
    std::vector<ControlRow> rows;  // Read after stop().

private:
    void monitor(int fd) {
        epoll_event event{};
        event.events = EPOLLIN;
        event.data.fd = fd;
        sys_ok(epoll_ctl(epoll_, EPOLL_CTL_ADD, fd, &event), "epoll_ctl");
    }

    template<class Action>
    void guarded(Action action) {
        try {
            action();
        } catch (const std::exception& error) {
            app_.stop_control();
            failed = true;
            std::cerr << "PTY: " << error.what() << '\n';
        }
    }

    void mock_loop() {
        xf::Request packet{};
        std::size_t used = 0;
        bool manual = false;
        while (!stopping_) {
            pollfd ready{master_, POLLIN, 0};
            const auto nready = poll(&ready, 1, 20);
            if (nready < 0 && errno == EINTR) continue;
            sys_ok(nready, "poll PTY mock");
            if (!nready) continue;
            const auto n = read(master_, packet.data() + used, packet.size() - used);
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            sys_ok(static_cast<int>(n), "read PTY mock request");
            if (!n) throw std::runtime_error("PTY mock disconnected");
            used += static_cast<std::size_t>(n);
            if (used != packet.size()) continue;
            used = 0;
            const auto request = xf::decode_tx(packet);
            if (!request) throw std::runtime_error("PTY mock request CRC");
            const auto [roll, pitch, yaw] = request->value;
            if (roll || (!manual && (pitch || yaw))) throw std::runtime_error("PTY motion invariant");
            manual = manual || (request->cmd >> 3) == 4;
            const auto reply = mock_reply(static_cast<std::uint16_t>(request->camera[0]), manual);
            if (write(master_, reply.data(), reply.size()) != static_cast<ssize_t>(reply.size()))
                throw std::runtime_error("PTY mock reply write incomplete");
        }
    }

    void read_replies() {
        std::array<std::uint8_t, 256> bytes{};
        const auto n = read(slave_, bytes.data(), bytes.size());
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) return;
        sys_ok(static_cast<int>(n), "read PTY reply");
        if (!n) throw std::runtime_error("PTY disconnected");
        for (ssize_t i = 0; i < n; ++i) {
            const auto response = parser_.push(bytes[static_cast<std::size_t>(i)]);
            if (!response) continue;
            const auto& [pitch_rate, roll_rate, yaw_rate, echo, pitch_att, yaw_att,
                         pitch_joint, roll_joint, yaw_joint] = response->data;
            const auto sequence = static_cast<std::uint16_t>(echo);
            if (sequence >= rows.size() || rows[sequence].reply_ns) continue;
            const bool healthy = response->fw == 0x26 && response->hw == 0 && response->inv == 1 &&
                response->mode == 4 && response->temp_ready && response->cmd_status != 2;
            const auto now = mono_ns();
            if (healthy) rows[sequence].reply_ns = now;
            if (healthy && response->cmd_value == 4 && response->cmd_status == 1) manual_confirmed = true;
            app_.feedback(now, {healthy, {pitch_joint, yaw_joint}, {pitch_rate, yaw_rate}});
        }
    }

    void control_loop() {
        const itimerspec interval{{0, static_cast<long>(period)}, {0, static_cast<long>(period)}};
        sys_ok(timerfd_settime(timer_, 0, &interval, nullptr), "timerfd_settime");
        unsigned consecutive_late = 0;
        bool requested_manual = false;
        while (!stopping_) {
            std::array<epoll_event, 2> ready{};
            const int count = epoll_wait(epoll_, ready.data(), static_cast<int>(ready.size()), 40);
            if (count < 0 && errno == EINTR) continue;
            sys_ok(count, "epoll_wait");
            bool timer_ready = false;
            for (int i = 0; i < count; ++i) {
                if (ready[i].data.fd == slave_) read_replies();
                else timer_ready = true;
            }
            if (!timer_ready) continue;
            std::uint64_t ticks = 0;
            if (read(timer_, &ticks, sizeof ticks) != sizeof ticks || !ticks)
                throw std::runtime_error("timerfd read incomplete");
            const auto decision_ns = mono_ns();
            bool written = false;
            app_.tick(decision_ns, ticks, [&](const ControlSample& sample) {
                if (rows.size() >= 65'536) return false;
                xf::Tx request{};
                if (request_manual && !requested_manual) {
                    request.cmd = (4 << 3) | 1;
                    requested_manual = true;
                }
                request.value = {sample.roll, sample.rates.pitch, sample.rates.yaw};
                request.camera[0] = static_cast<std::uint32_t>(rows.size());
                const auto bytes = xf::encode(request);
                const auto send_ns = mono_ns();
                written = write(slave_, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size());
                if (written) {
                    consecutive_late = !rows.empty() && send_ns - rows.back().sent_ns > 2 * period
                        ? consecutive_late + 1 : 0;
                    if (consecutive_late >= 3) severe_delay = true;
                    rows.push_back({send_ns, 0, ticks, sample});
                }
                return written;
            });
            if (!written) throw std::runtime_error("PTY request write incomplete");
        }
    }

    PocketOrchestrator& app_;
    Fd master_, slave_, timer_, epoll_;
    xf::Parser parser_;
    std::atomic<bool> stopping_{false};
    std::thread peer_, worker_;
};

FramePtr copy_frame(common::FramePool& pool, const X5Camera::FrameLease& lease, int width, int height) {
    const auto pixels = lease.nv12();
    const auto row_bytes = static_cast<std::size_t>(width);
    const auto area = row_bytes * height;
    const auto bytes = area + area / 2;
    const auto copy_plane = [row_bytes](Nv12Plane plane, int rows, std::uint8_t* dest) {
        if (plane.stride == row_bytes) {
            std::memcpy(dest, plane.data, row_bytes * rows);
        } else {
            for (int row = 0; row < rows; ++row) {
                std::memcpy(dest + row * row_bytes, plane.data + row * plane.stride, row_bytes);
            }
        }
    };
    return pool.acquire(lease.frame_id(), lease.received_ns(), [&](std::uint8_t* dest) {
        if (pixels.y.stride == row_bytes && pixels.uv.stride == row_bytes &&
            pixels.y.size >= bytes && pixels.uv.data == pixels.y.data + area) {
            std::memcpy(dest, pixels.y.data, bytes);
        } else {
            copy_plane(pixels.y, height, dest);
            copy_plane(pixels.uv, height / 2, dest + area);
        }
    });
}

struct FramePair { FramePtr detection, preview; };

class Capture {
public:
    Capture(X5Camera& camera, bool copy_preview)
        : thread_([this, &camera, copy_preview] { run(camera, copy_preview); }) {}
    ~Capture() { stop(); }
    void stop() {
        stopping_ = true;
        if (thread_.joinable()) thread_.join();
        latest.stop();
    }
    common::LatestSlot<FramePair> latest;
    bool failed{};  // Read after stop().
    std::uint64_t unmatched{};

private:
    void run(X5Camera& camera, bool copy_preview) {
        std::deque<FramePtr> detection, preview;
        unsigned misses = 0;
        unsigned unmatched_streak = 0;
        try {
            while (!stopping_) {
                bool complete = true;
                bool published = false;
                {
                    const auto lease = camera.acquire(X5Camera::Stream::detection, 80);
                    if (lease) detection.push_back(copy_frame(detection_pool_, lease, yolo_width, yolo_height));
                    else complete = false;
                }
                {
                    const auto lease = camera.acquire(X5Camera::Stream::preview, 80);
                    if (!lease) {
                        complete = false;
                    } else if (copy_preview) {
                        preview.push_back(copy_frame(preview_pool_, lease, record_width, record_height));
                    } else {
                        preview.push_back(std::make_shared<Frame>(Frame{lease.frame_id(), lease.received_ns(), {}}));
                    }
                }
                while (!detection.empty() && !preview.empty()) {
                    const auto delta = preview.front()->id - detection.front()->id;
                    if (!delta) {
                        latest.publish({detection.front(), preview.front()});
                        published = true;
                    } else {
                        ++unmatched;
                    }
                    if (delta < 0x80000000u) detection.pop_front();
                    if (!delta || delta >= 0x80000000u) preview.pop_front();
                }
                for (auto* queue : {&detection, &preview}) {
                    if (queue->size() <= 4) continue;
                    queue->pop_front();
                    ++unmatched;
                }
                misses = complete ? 0 : misses + 1;
                unmatched_streak = published ? 0 : unmatched_streak + 1;
                if (misses == 20) throw std::runtime_error("20 incomplete camera acquisitions; possible ISP stall");
                if (unmatched_streak == 20) throw std::runtime_error("20 acquisitions without matched frame pair");
            }
        } catch (const std::exception& error) {
            failed = true;
            std::cerr << "capture: " << error.what() << '\n';
        }
        latest.stop();
    }

    common::FramePool detection_pool_{4, yolo_frame_bytes};
    common::FramePool preview_pool_{6, record_bytes};
    std::atomic<bool> stopping_{false};
    std::thread thread_;
};

OrchestratorConfig app_config(const fs::path& calibration_path) {
    OrchestratorConfig config{};
    config.intrinsics = {yolo_width, yolo_height, 420, 420, 320, 180, {}, "D3-PTY-only"};
    config.direction = {1, 1};
    if (!calibration_path.empty()) {
        // Match the repository's IMX415 640x360 calibration profile and input orientation.
        auto loaded = calibration::load_calibration_yaml(calibration_path.string(),
            "nominal_imx415_fl28_640x360", true, false);
        if (!loaded.ok || !loaded.config) throw std::invalid_argument(loaded.error);
        if (loaded.config->intrinsics.width != yolo_width || loaded.config->intrinsics.height != yolo_height) {
            throw std::invalid_argument("calibration dimensions must match the 640x360 detection stream");
        }
        config.intrinsics = std::move(loaded.config->intrinsics);
        config.direction = loaded.config->direction;
    }
    config.anchor.mode = composition::AnchorMode::BboxBaseline;
    config.servo.expected_calibration_id = config.intrinsics.calibration_id;
    config.gate.allowed = {true, true};
    config.gate.pitch.soft_limit_enabled = config.gate.yaw.soft_limit_enabled = true;
    return config;
}

void script_demo(unsigned step, FrameInput& frame) {
    const tracking::Detection off_center{410, 66, 510, 186, 0.95f, 0};
    const tracking::Detection centered{270, 66, 370, 186, 0.95f, 0};
    frame.detections = {step >= 22 ? centered : off_center};
    constexpr std::array<float, 6> crossing{530, 530, 505, 480, 455, 438};
    if (step >= 11 && step <= 16) {
        const auto x = crossing[step - 11];
        frame.detections.push_back({x, 66, x + 100, 186, 0.94f, 0});
    }
    if (step == 3) frame.select = tracking::Point2f{460, 126};
    if (step == 17) frame.select = tracking::Point2f{420, 126};
    if (step == 24) frame.select = tracking::Point2f{320, 126};
}

std::size_t fd_count() {
    return static_cast<std::size_t>(std::distance(fs::directory_iterator("/proc/self/fd"), fs::directory_iterator{}));
}

struct Percentiles { double p50{}, p95{}, p99{}, max{}; };

Percentiles percentiles(std::vector<double> values) {
    if (values.empty()) return {};
    std::sort(values.begin(), values.end());
    const auto p = [&](double fraction) { return values[static_cast<std::size_t>(std::ceil(fraction * values.size())) - 1]; };
    return {p(.5), p(.95), p(.99), values.back()};
}

void write_percentiles(std::ostream& out, const Percentiles& p) {
    out << "{\"p50\":" << p.p50 << ",\"p95\":" << p.p95 << ",\"p99\":" << p.p99 << ",\"max\":" << p.max << '}';
}

struct ControlStats {
    std::size_t sent{}, valid{}, over_20ms{}, missed_ticks{}, nonzero{};
    Percentiles intervals;
    double valid_ratio() const { return sent ? static_cast<double>(valid) / sent : 0; }
};

ControlStats control_report(const fs::path& out, const std::vector<ControlRow>& rows,
                            std::uint64_t start, std::uint64_t end) {
    auto trace = output(out / "control_ticks.csv");
    trace << "send_ns,reply_ns,expirations,pitch_ddeg_s,yaw_ddeg_s,roll_ddeg_s,intent_frame_id,in_window\n";
    ControlStats stats{};
    std::vector<double> gaps;
    std::uint64_t previous = 0;
    for (const auto& row : rows) {
        const bool included = row.sent_ns >= start && row.sent_ns < end;
        trace << row.sent_ns << ',' << row.reply_ns << ',' << row.expirations << ',' << row.sample.rates.pitch
              << ',' << row.sample.rates.yaw << ',' << row.sample.roll << ',';
        if (row.sample.frame_id) trace << *row.sample.frame_id;
        trace << ',' << included << '\n';
        if (!included) continue;
        ++stats.sent;
        stats.valid += row.reply_ns != 0;
        stats.nonzero += row.sample.rates.pitch != 0 || row.sample.rates.yaw != 0;
        stats.missed_ticks += row.expirations - 1;
        if (previous) {
            stats.over_20ms += row.sent_ns - previous > 2 * period;
            gaps.push_back((row.sent_ns - previous) / 1e6);
        }
        previous = row.sent_ns;
    }
    stats.intervals = percentiles(std::move(gaps));
    return stats;
}

void write_control(std::ostream& out, const ControlStats& stats, double seconds) {
    out << "{\"sent\":" << stats.sent << ",\"valid_replies\":" << stats.valid
        << ",\"valid_reply_ratio\":" << stats.valid_ratio() << ",\"send_hz\":" << (seconds > 0 ? stats.sent / seconds : 0)
        << ",\"over_20_ms\":" << stats.over_20ms << ",\"missed_ticks\":" << stats.missed_ticks
        << ",\"nonzero\":" << stats.nonzero << ",\"interval_ms\":";
    write_percentiles(out, stats.intervals);
    out << '}';
}

int run(const Options& opts) {
    auto settings = app_config(opts.calibration);
    if (!fs::create_directory(opts.out)) throw std::invalid_argument("--out must be a new directory");
    auto config = output(opts.out / "config.json");
    config << "{\"control\":\"PTY XF-A5\",\"hz\":100,\"detection\":[640,360],"
              "\"preview\":[1920,1080],\"demo\":" << (opts.demo ? "true" : "false")
           << ",\"ab_record\":" << (opts.record ? "true" : "false")
           << ",\"subject_source\":\"" << (opts.demo ? "scripted_boxes_live_frames" : "bpu_yolo11n")
           << "\",\"calibration\":\"" << settings.intrinsics.calibration_id << "\"}\n";
    config.close();
    auto events = output(opts.out / "events.jsonl");
    BpuYoloDetector detector(model);
    X5Camera camera((opts.out / "lifecycle.csv").string(), {record_width, record_height});
    auto session = mono_ns();
    PocketOrchestrator app(std::move(settings), session, session);
    if (opts.speed) app.set_speed_profile(*opts.speed);
    PtyControl control(app);
    VpuRecorder recorder;
    Capture capture(camera, opts.demo || opts.record);
    VpuStats vpu;
    bool recording = opts.record;
    if (recording) recorder.start(opts.out / "recording", {});
    const auto startup = mono_ns();
    std::uint64_t start = opts.demo ? startup : 0;
    std::uint64_t end = 0;
    std::size_t fd_start = 0, fd_end = 0;
    std::clock_t cpu_start = std::clock(), cpu_end = cpu_start;
    std::uint64_t mode_epoch = 0;
    unsigned startup_frames = 0, step = 0, shots = 0;
    bool ambiguous = false, expired = false, acknowledged = false, restarted = false;
    std::vector<double> bpu, postprocess, orchestrator;
    std::vector<double> horizon_ms, eis_ms;
    std::uint64_t vision_index = 0;
    std::size_t horizon_evaluated_frames = 0;
    std::size_t horizon_valid_frames = 0;
    double eis_min_retain = 1.0;
    stabilization::HorizonEstimator horizon;
    static_assert(!eis::EisStabilizer::feeds_back_to_gimbal);
    eis::EisStabilizer eis_stabilizer;
    FramePtr eis_previous;
    std::vector<std::uint8_t> eis_output(opts.eis ? yolo_frame_bytes : 0);
    FramePair pair;
    const PocketOrchestrator::WriteShot save = [&](const std::string& name, const Frame& frame) {
        return write_snapshot(opts.out / name, frame);
    };
    while (!interrupted && !control.failed && (!opts.record || !control.severe_delay) && capture.latest.take(pair)) {
        const auto now = mono_ns();
        if (opts.demo && now - startup > 15 * second) break;
        if (opts.demo && !startup_frames) fd_start = fd_count();
        if (!opts.demo && !start && now - startup >= second) {
            fd_start = fd_count();
            cpu_start = std::clock();
            start = mono_ns();
            end = start + 60 * second;
        }
        if (end && now >= end) break;
        const auto& low = *pair.detection;
        const auto result = detector.detect(packed_yolo_frame(low.nv12.data(), low.nv12.size()));
        FrameInput input{session, low.id, low.pts_ns, {}, low.nv12.data(), yolo_width,
                         {}, {}, pair.preview, recording};
        if (opts.demo) {
            if (++startup_frames == 5) {
                mode_epoch = app.request_mode(modes::ShootMode::SubjectTrack);
                control.request_manual = true;
            }
            if (mode_epoch && !acknowledged && control.manual_confirmed)
                acknowledged = app.confirm_mode(mode_epoch, modes::FirmwareModeAck::SubjectTrack);
            if (acknowledged) {
                script_demo(++step, input);
                if (step == 8) {
                    recorder.start(opts.out / "recording", {});
                    recording = true;
                }
                if (step == 20) std::this_thread::sleep_for(210ms);
                if (step == 21) app.cancel();
                if (step == 49) {
                    app.cancel();
                    vpu = recorder.stop();
                    recording = false;
                    app.reset_session(++session, mono_ns());
                    input.session_id = session;
                }
            }
        } else {
            std::copy_if(result.detections.begin(), result.detections.end(), std::back_inserter(input.detections),
                         [](const auto& box) { return box.class_id == 0; });
        }
        input.recording_active = recording;
        const auto begin = mono_ns();
        const auto event = app.process(input, begin, opts.demo ? save : PocketOrchestrator::WriteShot{});
        const auto done = mono_ns();
        write_event(events, event);
        if (recording) recorder.offer(pair.preview);
        const bool in_window = start && now >= start;
        if (opts.horizon && vision_index % static_cast<std::uint64_t>(opts.horizon_stride) == 0) {
            const auto horizon_begin = mono_ns();
            const auto estimate = horizon.estimate_y_plane(low.nv12.data(), yolo_width, yolo_height, yolo_width);
            const auto horizon_end = mono_ns();
            if (in_window) {
                horizon_ms.push_back((horizon_end - horizon_begin) / 1e6);
                ++horizon_evaluated_frames;
                horizon_valid_frames += estimate.valid;
            }
        }
        ++vision_index;
        if (opts.eis) {
            const auto eis_begin = mono_ns();
            eis::EisMotion shift{};
            if (eis_previous) {
                shift = eis_stabilizer.estimate_background_shift(eis_previous->nv12.data(), low.nv12.data(),
                    yolo_width, yolo_height, yolo_width);
            }
            const auto crop = eis_stabilizer.update(shift, yolo_width, yolo_height);
            if (!eis_stabilizer.crop_and_resize_nv12(low.nv12.data(), yolo_width, yolo_height, crop,
                                                   eis_output.data())) {
                throw std::runtime_error("EIS produced an invalid detection stream crop");
            }
            const auto eis_end = mono_ns();
            eis_previous = pair.detection;
            if (in_window) {
                eis_ms.push_back((eis_end - eis_begin) / 1e6);
                eis_min_retain = std::min({eis_min_retain, crop.retain_w_ratio, crop.retain_h_ratio});
            }
        }
        if (in_window) {
            bpu.push_back(result.infer_ms);
            postprocess.push_back(result.postprocess_ms);
            orchestrator.push_back((done - begin) / 1e6);
        }
        if (opts.demo) {
            ambiguous |= std::string_view(event.reason) == "ambiguous_crossing" && !event.motion_authorized;
            expired |= std::string_view(event.reason) == "expired" && !event.motion_authorized;
            shots += event.shot_status == ShotStatus::saved;
            if (step == 49) {
                restarted = std::string_view(event.mode) == "observing" && !event.motion_authorized;
                break;
            }
        }
    }
    const auto finished = mono_ns();
    cpu_end = std::clock();
    fd_end = fd_count();
    app.stop_control();
    capture.stop();
    // Allow the final zero tick and any in-flight mock response to complete.
    std::this_thread::sleep_for(30ms);
    control.stop();
    if (recording) vpu = recorder.stop();
    events.close();
    const auto lease = camera.stats();
    if (!start) start = startup;
    const bool complete = opts.demo ? restarted : end && finished >= end;
    if (!end || finished < end) end = finished;
    const auto elapsed = (end - start) / 1e9;
    const auto control_stats = control_report(opts.out, control.rows, start, end);
    const auto fps = elapsed > 0 ? bpu.size() / elapsed : 0;
    const bool balanced = lease.borrowed == lease.returned && !lease.outstanding && !lease.duplicate_returns;
    const bool healthy = complete && elapsed > 0 && !interrupted && !capture.failed && !control.failed && balanced &&
        vpu.error.empty() && !vpu.queue.low_space && (!(opts.record || opts.demo) || vpu.encoded > 0) &&
        control_stats.valid_ratio() >= 0.999 && control_stats.sent / elapsed >= 50 &&
        (opts.demo ? ambiguous && expired && shots == 1 && control_stats.nonzero > 0 :
                     fps >= 25 && fd_start == fd_end && !control_stats.nonzero && !control.severe_delay);
    const int rc = camera.close(healthy) ? 0 : 1;

    auto control_json = output(opts.out / "control_stats.json");
    write_control(control_json, control_stats, elapsed);
    control_json << '\n';
    auto summary = output(opts.out / "summary.json");
    summary << "{\"exit_rc\":" << rc << ",\"window_seconds\":" << elapsed << ",\"control\":";
    write_control(summary, control_stats, elapsed);
    summary << ",\"vision_frames\":" << bpu.size() << ",\"vision_fps\":" << fps << ",\"bpu_ms\":";
    write_percentiles(summary, percentiles(bpu));
    summary << ",\"postprocess_ms\":";
    write_percentiles(summary, percentiles(postprocess));
    summary << ",\"orchestrator_ms\":";
    write_percentiles(summary, percentiles(orchestrator));
    if (opts.horizon) {
        summary << ",\"horizon_stride\":" << opts.horizon_stride
                << ",\"horizon_evaluated_frames\":" << horizon_evaluated_frames
                << ",\"horizon_ms\":";
        write_percentiles(summary, percentiles(std::move(horizon_ms)));
        summary << ",\"horizon_valid_frames\":" << horizon_valid_frames;
    }
    if (opts.eis) {
        summary << ",\"eis_ms\":";
        write_percentiles(summary, percentiles(std::move(eis_ms)));
        summary << ",\"eis_min_retain\":" << eis_min_retain;
    }
    rusage usage{};
    sys_ok(getrusage(RUSAGE_SELF, &usage), "getrusage");
    const auto cpu_percent = elapsed > 0 ? 100.0 * (cpu_end - cpu_start) / CLOCKS_PER_SEC / elapsed : 0;
    summary << ",\"cpu_percent\":" << cpu_percent
            << ",\"peak_rss_kib\":" << usage.ru_maxrss
            << ",\"steady_fd_start\":" << fd_start << ",\"steady_fd_end\":" << fd_end
            << ",\"lease\":{\"borrowed\":" << lease.borrowed << ",\"returned\":" << lease.returned
            << ",\"outstanding\":" << lease.outstanding << ",\"duplicate_returns\":" << lease.duplicate_returns
            << ",\"max_held\":" << lease.max_held << ",\"get_errors\":" << lease.get_errors << '}'
            << ",\"unmatched\":" << capture.unmatched << ",\"superseded\":" << capture.latest.superseded_count()
            << ",\"encoded\":" << vpu.encoded << ",\"dropped_full\":" << vpu.queue.dropped_full
            << ",\"dropped_busy\":" << vpu.queue.dropped_busy << ",\"dropped_stopped\":" << vpu.queue.dropped_stopped
            << ",\"rejected_pts\":" << vpu.queue.rejected_pts << ",\"shots\":" << shots
            << ",\"crossing_hold\":" << (ambiguous ? "true" : "false")
            << ",\"expired_hold\":" << (expired ? "true" : "false")
            << ",\"restart_observing\":" << (restarted ? "true" : "false") << "}\n";
    std::cout << "exit_rc=" << rc << " vision_fps=" << fps << " replies=" << control_stats.valid << '/'
              << control_stats.sent << " encoded=" << vpu.encoded << " shots=" << shots << '\n';
    return rc;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    try {
        return run(options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "pocket_app: " << error.what() << '\n';
        return 1;
    }
}
