#include "calibration/camera_model.hpp"
#include "common/frame_pool.hpp"
#include "common/incident_recorder.hpp"
#include "common/latest_slot.hpp"
#include "composition/framing_anchor.hpp"
#include "control/visual_servo.hpp"
#include "eis/eis_stabilizer.hpp"
#include "inference/bpu_yolo.hpp"
#include "inference/bpu_yolo_pose.hpp"
#include "interaction/gesture_record.hpp"
#include "media/x5_camera.hpp"
#include "media/x5_isp_backend.hpp"
#include "quality/color_pipeline.hpp"
#include "quality/frame_analysis_cache.hpp"
#include "quality/isp_3a.hpp"
#include "quality/sharpness.hpp"
#include "record/vpu_recorder.hpp"
#include "system/energy_budget.hpp"
#include "system/power_governor.hpp"
#include "system/power_thermal_sampler.hpp"
#include "tracking/appearance_reid.hpp"
#include "tracking/byte_tracker.hpp"
#include "tracking/subject_selector.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csetjmp>
#include <csignal>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <locale>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <jpeglib.h>
#include <jerror.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace {
namespace fs = std::filesystem;
using namespace pocket;
using media::X5Camera;
using record::FramePtr;
constexpr int width = inference::yolo_width;
constexpr int height = inference::yolo_height;
constexpr std::uint64_t fresh_ns = 150'000'000;
constexpr std::uint64_t bridge_hold_ns = 300'000'000;
constexpr std::uint64_t telemetry_heartbeat_ns = 50'000'000;
constexpr std::uint64_t motion_power_hint_ns = 1'000'000'000;
constexpr char calibration_id[] = "nominal_imx415_fl28_640x360";
// FL2.8 and the IMX415 1.45 um pixel pitch, scaled from 3840 px to 640 px.
constexpr double nominal_focal_px = 322.0;
static_assert(width == 640 && height == 360);
std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void interrupt(int) { interrupted.store(true, std::memory_order_relaxed); }

std::uint64_t now_ns() {
    timespec stamp{};
    if (clock_gettime(CLOCK_MONOTONIC, &stamp) != 0) throw std::runtime_error("clock_gettime failed");
    return static_cast<std::uint64_t>(stamp.tv_sec) * 1'000'000'000 + stamp.tv_nsec;
}

control::ServoConfig servo_config() {
    control::ServoConfig config;
    config.mode = control::ServoMode::ProportionalDeadzone;
    config.inner_deadzone_deg = 2.2;
    config.outer_deadzone_deg = 4.2;
    config.kp_yaw = 1.6;
    config.kp_pitch = 1.5;
    config.smooth_deadzone = true;
    config.enable_adaptive_deadzone = true;
    config.enable_jerk_limit = true;
    config.enable_alpha_beta_prediction = true;
    config.max_rate_ddeg_s = 140;
    config.expected_calibration_id = calibration_id;
    return config;
}

constexpr tracking::ByteTrackConfig tracker_config() {
    tracking::ByteTrackConfig config;
    config.track_high_thresh = 0.45f;
    config.track_low_thresh = 0.12f;
    config.new_track_thresh = 0.55f;
    config.match_thresh = 0.88f;
    config.low_match_thresh = 0.40f;
    config.track_buffer = 120;
    config.max_time_lost_ns = 4'000'000'000;
    return config;
}

constexpr tracking::SelectorConfig selector_config() {
    tracking::SelectorConfig config;
    config.loss_grace_ns = 4'000'000'000;
    config.crossing_grace_ns = 500'000'000;
    config.ambiguity_iou_thresh = 0.35f;
    config.enable_reacquire_ramp = true;
    return config;
}

constexpr tracking::ReIdConfig reid_config() {
    tracking::ReIdConfig config;
    config.rotate_180 = true;
    config.single_person_min_similarity = 0.60f;
    config.max_center_shift_ratio = 0.85f;
    config.enable_long_term_gallery = true;
    return config;
}

bool one_hand_raised(const inference::PoseDetection& pose) {
    const auto& points = pose.keypoints;
    const auto usable = [](const auto& pt) { return pt.score >= 0.45f && std::isfinite(pt.y); };
    float head_y = static_cast<float>(height);
    bool has_head = false;
    for (const auto index : {0, 1, 2}) {
        if (!usable(points[index])) continue;
        head_y = std::min(head_y, height - points[index].y);
        has_head = true;
    }
    if (!has_head) return false;
    const auto raised = [&](const auto& wrist) {
        return usable(wrist) && height - wrist.y < head_y - 0.04f * height;
    };
    const auto lowered = [&](const auto& wrist, const auto& shoulder) {
        return !usable(wrist) || (usable(shoulder) && height - wrist.y >= height - shoulder.y);
    };
    const bool left = raised(points[9]), right = raised(points[10]);
    return (left && !right && lowered(points[10], points[6])) ||
           (right && !left && lowered(points[9], points[5]));
}

constexpr composition::AnchorConfig anchor_config() {
    composition::AnchorConfig config;
    config.mode = composition::AnchorMode::FaceHeadPriority;
    config.enable_one_euro = true;
    config.one_euro_min_cutoff_hz = 0.8f;
    config.one_euro_beta = 0.025f;
    config.enable_source_blend = true;
    config.blend_tau_s = 0.08f;
    return config;
}

const char* preset_name(composition::FramingPreset preset) {
    if (preset == composition::FramingPreset::LeftThird) return "left_third";
    if (preset == composition::FramingPreset::RightThird) return "right_third";
    return "center";
}

const char* anchor_source(composition::AnchorSource source) {
    using composition::AnchorSource;
    switch (source) {
        case AnchorSource::EyeMidpoint: return "eye_midpoint";
        case AnchorSource::FacePartial: return "face_partial";
        case AnchorSource::ShoulderFallback: return "shoulder_fallback";
        case AnchorSource::HeadSafeBbox: return "head_safe_bbox";
        case AnchorSource::BboxBaseline: return "bbox_baseline";
        case AnchorSource::Expired: return "expired";
        case AnchorSource::Invalid: return "invalid";
    }
    return "invalid";
}

const char* servo_status(control::ServoStatus status) {
    switch (status) {
        case control::ServoStatus::Active: return "active";
        case control::ServoStatus::InDeadzone: return "in_deadzone";
        case control::ServoStatus::HoldUncalibrated: return "hold_uncalibrated";
        case control::ServoStatus::HoldCalibMismatch: return "hold_calib_mismatch";
        case control::ServoStatus::HoldStale: return "hold_stale";
        case control::ServoStatus::HoldInvalidInput: return "hold_invalid_input";
    }
    return "hold_invalid_input";
}

struct Options {
    fs::path runtime, records;
    std::string model;
    bool pose_mode = true;
    bool bpu = true;
    bool write_nv12 = false;
};

Options options(int argc, char** argv) {
    Options result;
    for (int i = 1; i < argc; ++i) {
        const std::string name = argv[i];
        if (name == "--no-bpu") {
            result.bpu = false;
        } else if (name == "--write-nv12") {
            result.write_nv12 = true;
        } else if ((name == "--runtime-dir" || name == "--record-dir" || name == "--model" ||
                    name == "--detector-mode") && i + 1 < argc) {
            const std::string value = argv[++i];
            if (value.empty()) throw std::invalid_argument("empty option value");
            if (name == "--runtime-dir") result.runtime = value;
            else if (name == "--record-dir") result.records = value;
            else if (name == "--model") result.model = value;
            else if (value == "pose" || value == "detect") result.pose_mode = value == "pose";
            else throw std::invalid_argument("--detector-mode must be pose or detect");
        } else {
            throw std::invalid_argument("usage: pocket_studio_bridge --runtime-dir DIR --record-dir DIR "
                                        "[--detector-mode pose|detect] [--model FILE] [--no-bpu] [--write-nv12]");
        }
    }
    if (result.runtime.empty() || result.records.empty()) {
        throw std::invalid_argument("--runtime-dir and --record-dir are required");
    }
    if (result.model.empty()) {
        result.model = result.pose_mode
            ? "/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/yolo11n_pose_bayese_640x640_nv12.bin"
            : "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/yolo11n_detect_bayese_640x640_nv12.bin";
    }
    return result;
}

class CameraOwner {
public:
    CameraOwner() {
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (fd_ < 0) throw std::runtime_error("cannot allocate camera ownership socket");
        constexpr char name[] = "edgevision-pocket-studio-camera";
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        std::memcpy(address.sun_path + 1, name, sizeof(name) - 1);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), offsetof(sockaddr_un, sun_path) + sizeof(name)) != 0) {
            close(fd_);
            throw std::runtime_error("cannot reserve the Studio camera owner");
        }
    }
    ~CameraOwner() { close(fd_); }
    CameraOwner(const CameraOwner&) = delete;
    CameraOwner& operator=(const CameraOwner&) = delete;

private:
    int fd_;
};

FramePtr copy_frame(common::FramePool& pool, const X5Camera::FrameLease& lease, int w, int h) {
    const auto view = lease.nv12();
    const auto row_bytes = static_cast<std::size_t>(w);
    const auto copy_plane = [row_bytes](inference::Nv12Plane plane, int rows, std::uint8_t* dest) {
        if (plane.stride == row_bytes) {
            std::memcpy(dest, plane.data, rows * row_bytes);
        } else {
            for (int row = 0; row < rows; ++row) {
                std::memcpy(dest + row * row_bytes, plane.data + row * plane.stride, row_bytes);
            }
        }
    };
    return pool.acquire(lease.frame_id(), lease.received_ns(), [&](std::uint8_t* dest) {
        copy_plane(view.y, h, dest);
        copy_plane(view.uv, h / 2, dest + h * row_bytes);
    });
}

struct CaptureStatus {
    media::X5FrameStats leases;
    std::uint64_t frames = 0;
};

class FrameWakeup {
public:
    FrameWakeup() : fd(eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)) {
        if (fd < 0) throw std::runtime_error("Studio frame eventfd failed");
    }
    ~FrameWakeup() { close(fd); }
    FrameWakeup(const FrameWakeup&) = delete;
    FrameWakeup& operator=(const FrameWakeup&) = delete;

    void notify() const {
        const std::uint64_t event = 1;
        while (write(fd, &event, sizeof(event)) < 0 && errno == EINTR) {}
    }

    void consume() const {
        std::uint64_t events;
        while (read(fd, &events, sizeof(events)) < 0 && errno == EINTR) {}
    }

    const int fd;
};

class Capture {
public:
    Capture(X5Camera& camera, record::VpuRecorder& recorder, const FrameWakeup& wakeup)
        : camera_(camera), recorder_(recorder), wakeup_(wakeup), worker_([this] { run(); }) {}
    ~Capture() { stop(); }

    void stop() {
        stopping_.store(true);
        if (worker_.joinable()) worker_.join();
    }

    CaptureStatus status() const {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return status_;
    }

    void set_recording(bool active) {
        std::lock_guard<std::mutex> lock(record_mutex_);
        if (active) {
            recording_gen_.store(++next_gen_, std::memory_order_relaxed);
        } else {
            recording_gen_.store(0, std::memory_order_relaxed);
        }
    }

    std::atomic<bool> failed{false};
    common::LatestSlot<FramePtr> frames;

private:
    void run() noexcept {
        std::uint64_t captured = 0;
        try {
            while (!stopping_.load()) {
                FramePtr detection;
                {
                    const auto lease = camera_.acquire(X5Camera::Stream::detection, 40);
                    if (lease) detection = copy_frame(detection_pool_, lease, width, height);
                }
                if (detection) {
                    ++captured;
                    frames.publish(std::move(detection));
                    wakeup_.notify();
                }
                FramePtr preview;
                std::uint64_t gen = 0;
                {
                    const auto lease = camera_.acquire(X5Camera::Stream::preview, 40);
                    gen = recording_gen_.load(std::memory_order_relaxed);
                    if (lease && gen != 0 && recorder_.status().state != record::VpuState::Failed) {
                        preview = copy_frame(record_pool_, lease, record::record_width, record::record_height);
                    }
                }
                if (preview) {
                    std::lock_guard<std::mutex> lock(record_mutex_);
                    if (recording_gen_.load(std::memory_order_relaxed) == gen && !recorder_.offer(preview) &&
                        recorder_.status().state == record::VpuState::Failed) {
                        recording_gen_.store(0, std::memory_order_relaxed);
                    }
                }
                std::lock_guard<std::mutex> lock(status_mutex_);
                status_ = {camera_.stats(), captured};
            }
        } catch (const std::exception& error) {
            std::cerr << "Studio capture: " << error.what() << '\n';
            failed.store(true);
            wakeup_.notify();
        }
    }

    X5Camera& camera_;
    record::VpuRecorder& recorder_;
    const FrameWakeup& wakeup_;
    common::FramePool detection_pool_{5, inference::yolo_frame_bytes};
    common::FramePool record_pool_{6, record::record_bytes};
    std::atomic<bool> stopping_{false};
    std::atomic<std::uint64_t> recording_gen_{0};
    std::uint64_t next_gen_{0};
    std::mutex record_mutex_;
    mutable std::mutex status_mutex_;
    CaptureStatus status_{};
    std::thread worker_;
};

struct JpegError {
    jpeg_error_mgr base;
    std::jmp_buf recovery;
};

void jpeg_error(j_common_ptr info) {
    auto* state = reinterpret_cast<JpegError*>(info->err);
    std::longjmp(state->recovery, 1);
}

class JpegPublisher {
public:
    explicit JpegPublisher(const fs::path& directory)
        : tmp_(directory / "live.jpg.tmp"), destination_(directory / "live.jpg") {}
    ~JpegPublisher() { jpeg_destroy_compress(&encoder_); }
    JpegPublisher(const JpegPublisher&) = delete;
    JpegPublisher& operator=(const JpegPublisher&) = delete;

    void publish(const std::vector<std::uint8_t>& pixels, std::uint64_t pts_ns,
                 const quality::ColorPipeline& pipeline, int split_x) {
        if (!encoder_.mem) initialize();
        if (!encode(pixels, pts_ns, pipeline, split_x)) {
            initialize();
            if (!encode(pixels, pts_ns, pipeline, split_x))
                throw std::runtime_error("cannot encode Studio JPEG preview");
        }
        std::unique_ptr<std::FILE, decltype(&std::fclose)> file(std::fopen(tmp_.c_str(), "wb"), &std::fclose);
        if (!file) throw std::runtime_error("cannot open Studio JPEG preview");
        if (std::fwrite(output_.bytes.data(), 1, output_.bytes.size(), file.get()) != output_.bytes.size())
            throw std::runtime_error("cannot write Studio JPEG preview");
        if (std::fclose(file.release()) != 0) throw std::runtime_error("cannot close Studio JPEG preview");
        fs::rename(tmp_, destination_);
    }

private:
    struct Destination : jpeg_destination_mgr {
        std::array<JOCTET, 16 * 1024> block{};
        std::vector<JOCTET> bytes;
    };

    static Destination& destination(j_compress_ptr encoder) {
        return *static_cast<Destination*>(encoder->dest);
    }

    static void start_output(j_compress_ptr encoder) {
        auto& output = destination(encoder);
        output.bytes.clear();
        output.next_output_byte = output.block.data();
        output.free_in_buffer = output.block.size();
    }

    static void append_output(j_compress_ptr encoder, std::size_t count) {
        auto& output = destination(encoder);
        bool appended = false;
        try {
            output.bytes.insert(output.bytes.end(), output.block.data(), output.block.data() + count);
            appended = true;
        } catch (const std::exception&) {
            // Exit the C++ exception handler before libjpeg jumps back to encode().
        }
        if (!appended) ERREXIT1(encoder, JERR_OUT_OF_MEMORY, 0);
    }

    static boolean flush_output(j_compress_ptr encoder) {
        auto& output = destination(encoder);
        append_output(encoder, output.block.size());
        output.next_output_byte = output.block.data();
        output.free_in_buffer = output.block.size();
        return TRUE;
    }

    static void finish_output(j_compress_ptr encoder) {
        const auto& output = destination(encoder);
        append_output(encoder, output.block.size() - output.free_in_buffer);
    }

    bool encode(const std::vector<std::uint8_t>& pixels, std::uint64_t pts_ns,
                const quality::ColorPipeline& pipeline, int split_x) {
        // A libjpeg jump skips only trivial scanline and destination callback locals.
        if (setjmp(error_.recovery) != 0) {
            reset();
            return false;
        }
        encoder_.dest = &output_;
        jpeg_start_compress(&encoder_, TRUE);
        // APP15 keeps the capture timestamp and encoded pixels in the same atomic file.
        std::array<JOCTET, 15> marker{'E', 'P', '-', 'P', 'T', 'S', 0};
        for (std::size_t i = 7; i < marker.size(); ++i)
            marker[i] = static_cast<JOCTET>(pts_ns >> (8 * (marker.size() - i - 1)));
        jpeg_write_marker(&encoder_, JPEG_APP0 + 15, marker.data(), marker.size());
        while (encoder_.next_scanline < encoder_.image_height) {
            const auto y = encoder_.next_scanline;
            const auto* luma = pixels.data() + y * width;
            const auto* chroma = pixels.data() + width * height + y / 2 * width;
            pipeline.grade_scanline_ycbcr(luma, chroma, width, row_.data(), split_x);
            JSAMPROW scanline = row_.data();
            jpeg_write_scanlines(&encoder_, &scanline, 1);
        }
        jpeg_finish_compress(&encoder_);
        return true;
    }

    void initialize() {
        encoder_.err = jpeg_std_error(&error_.base);
        error_.base.error_exit = jpeg_error;
        if (setjmp(error_.recovery) != 0) {
            reset();
            throw std::runtime_error("cannot initialize Studio JPEG preview");
        }
        jpeg_create_compress(&encoder_);
        encoder_.image_width = width;
        encoder_.image_height = height;
        encoder_.input_components = 3;
        encoder_.in_color_space = JCS_YCbCr;
        jpeg_set_defaults(&encoder_);
        jpeg_set_quality(&encoder_, 78, TRUE);
        output_.init_destination = start_output;
        output_.empty_output_buffer = flush_output;
        output_.term_destination = finish_output;
    }

    void reset() noexcept {
        jpeg_destroy_compress(&encoder_);
        encoder_ = {};
    }

    const fs::path tmp_, destination_;
    jpeg_compress_struct encoder_{};
    JpegError error_{};
    std::array<JSAMPLE, width * 3> row_{};
    Destination output_{};
};

class PreviewWorker {
public:
    explicit PreviewWorker(const fs::path& directory)
        : jpeg_(directory), nv12_tmp_(directory / "live.nv12.tmp"),
          nv12_destination_(directory / "live.nv12"), worker_(&PreviewWorker::run, this) {}

    ~PreviewWorker() { stop(); }

    void submit(FramePtr frame, bool eis_enabled, const eis::EisCropWindow& eis_win,
                bool write_nv12, quality::ColorConfig color) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_ || failed.load()) return;
            if (has_pending_) ++drops;
            auto& slot = slots_[pending_slot_];
            slot.frame.swap(frame);
            slot.eis_enabled = eis_enabled;
            slot.eis_win = eis_win;
            slot.write_nv12 = write_nv12;
            slot.color = color;
            has_pending_ = true;
        }
        ready_.notify_one();
    }

    // Startup waits for the worker to publish before emitting ready telemetry.
    void publish_sync(const FramePtr& frame, bool eis_enabled,
                      const eis::EisCropWindow& eis_win, bool write_nv12, quality::ColorConfig color) {
        submit(frame, eis_enabled, eis_win, write_nv12, color);
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return published.load() || failed.load() || stopping_; });
        if (!published.load()) throw std::runtime_error("cannot publish initial Studio preview");
    }

    void stop() {
        FramePtr pending;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
            pending.swap(slots_[pending_slot_].frame);
        }
        ready_.notify_one();
        if (worker_.joinable()) worker_.join();
    }

    std::atomic<bool> failed{false};
    std::atomic<std::uint64_t> drops{0};
    std::atomic<std::uint64_t> published{0};
    std::atomic<std::uint64_t> published_jpeg_pts_ns{0};

private:
    struct PreviewJob {
        FramePtr frame;
        std::vector<std::uint8_t> stabilized = std::vector<std::uint8_t>(inference::yolo_frame_bytes);
        bool eis_enabled = false;
        eis::EisCropWindow eis_win{};
        bool write_nv12 = false;
        quality::ColorConfig color{};
    };

    void publish(PreviewJob& slot, const record::Frame& frame) {
        const auto& nv12 = frame.nv12;
        if (slot.write_nv12) {
            const int fd = open(nv12_tmp_.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
            if (fd < 0) throw std::runtime_error("cannot open Studio NV12 preview");
            std::size_t bytes = 0;
            while (bytes < nv12.size()) {
                const auto written = write(fd, nv12.data() + bytes, nv12.size() - bytes);
                if (written < 0 && errno == EINTR) continue;
                if (written <= 0) break;
                bytes += static_cast<std::size_t>(written);
            }
            if (close(fd) != 0 || bytes != nv12.size()) {
                throw std::runtime_error("cannot write Studio NV12 preview");
            }
            fs::rename(nv12_tmp_, nv12_destination_);
        }
        const bool stabilized = slot.eis_enabled && slot.eis_win.w > 0 &&
            eis_.crop_and_resize_nv12(nv12.data(), width, height, slot.eis_win, slot.stabilized.data());
        if (!(slot.color == color_config_)) {
            color_pipeline_ = quality::ColorPipeline(slot.color);
            color_config_ = slot.color;
        }
        jpeg_.publish(stabilized ? slot.stabilized : nv12, frame.pts_ns, color_pipeline_,
                      slot.color.split_preview ? width / 2 : -1);
    }

    void run() {
        std::uint64_t pts_ns = 0;
        try {
            while (true) {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [this] { return stopping_ || has_pending_; });
                if (stopping_) return;
                auto& slot = slots_[pending_slot_];
                auto frame = std::move(slot.frame);
                pending_slot_ = 1 - pending_slot_;
                has_pending_ = false;
                lock.unlock();
                pts_ns = frame->pts_ns;
                publish(slot, *frame);
                frame.reset();
                published_jpeg_pts_ns.store(pts_ns);
                {
                    std::lock_guard<std::mutex> done(mutex_);
                    ++published;
                }
                ready_.notify_all();
            }
        } catch (const std::exception& error) {
            {
                std::lock_guard<std::mutex> done(mutex_);
                failed.store(true);
            }
            ready_.notify_all();
            std::cerr << "Studio preview frame " << pts_ns << ": " << error.what() << '\n';
        }
    }

    JpegPublisher jpeg_;
    quality::ColorConfig color_config_{};
    quality::ColorPipeline color_pipeline_{};
    static_assert(!eis::EisStabilizer::feeds_back_to_gimbal);
    eis::EisStabilizer eis_;
    const fs::path nv12_tmp_, nv12_destination_;
    std::array<PreviewJob, 2> slots_{};
    std::mutex mutex_;
    std::condition_variable ready_;
    bool stopping_{false};
    bool has_pending_{false};
    std::size_t pending_slot_{0};
    std::thread worker_;
};

using Fields = std::map<std::string, std::string>;

Fields parse(const std::string& line) {
    std::istringstream input(line);
    char next = 0;
    if (!(input >> next) || next != '{') return {};
    Fields fields;
    do {
        std::string key, value;
        input >> std::ws;
        if (input.peek() != '"' || !(input >> std::quoted(key) >> next) || next != ':') return {};
        input >> std::ws;
        if (key == "cmd" || key == "preset" || key == "profile" || key == "range" || key == "mode" ||
            key == "param") {
            if (input.peek() != '"' || !(input >> std::quoted(value))) return {};
            if (std::any_of(value.begin(), value.end(), [](unsigned char ch) {
                return !(std::isalnum(ch) || ch == '_');
            })) return {};
        } else {
            for (int ch = input.peek(); ch != std::char_traits<char>::eof() && ch != ',' && ch != '}'
                 && !std::isspace(static_cast<unsigned char>(ch)); ch = input.peek()) {
                value.push_back(static_cast<char>(input.get()));
            }
        }
        if (!fields.emplace(key, value).second || value.empty() || !(input >> next)) return {};
    } while (next == ',');
    if (next != '}' || (input >> std::ws).peek() != std::char_traits<char>::eof()) return {};
    return fields;
}

std::uint64_t integer(const std::string& text) {
    std::uint64_t value = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size()) {
        throw std::invalid_argument("expected an unsigned integer");
    }
    return value;
}

double finite_number(const std::string& text) {
    std::istringstream input(text);
    input.imbue(std::locale::classic());
    double value = 0.0;
    if (!(input >> value) || input.peek() != std::char_traits<char>::eof() || !std::isfinite(value)) {
        throw std::invalid_argument("expected a finite number");
    }
    return value;
}

float coordinate(const std::string& text, int size) {
    std::size_t end = 0;
    const double value = std::stod(text, &end);
    if (end != text.size() || !std::isfinite(value) || value < 0 || value > 1) {
        throw std::invalid_argument("expected a normalized coordinate");
    }
    return static_cast<float>(value * size);
}

void append_json_string(std::string& out, std::string_view text) {
    constexpr char hex[] = "0123456789abcdef";
    out += '"';
    for (const unsigned char ch : text) {
        if (ch < 32 || ch >= 127) {
            out += "\\u00";
            out += hex[ch >> 4];
            out += hex[ch & 0xf];
        } else {
            if (ch == '\\' || ch == '"') out += '\\';
            out += static_cast<char>(ch);
        }
    }
    out += '"';
}

class TelemetryWriter {
public:
    explicit TelemetryWriter(std::string& out) : out_(out) {}

    TelemetryWriter& operator<<(const char* text) {
        out_ += text;
        return *this;
    }
    TelemetryWriter& operator<<(char ch) {
        out_ += ch;
        return *this;
    }
    TelemetryWriter& operator<<(bool value) { return *this << (value ? "true" : "false"); }

    template <class Int, std::enable_if_t<std::is_integral_v<Int>, int> = 0>
    TelemetryWriter& operator<<(Int value) {
        char buffer[32];
        const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
        out_.append(buffer, static_cast<std::size_t>(result.ptr - buffer));
        return *this;
    }

    TelemetryWriter& operator<<(double value) {
        char buffer[32];
        value = std::isfinite(value) ? value : 0.0;
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L && \
    (!defined(_GLIBCXX_RELEASE) || _GLIBCXX_RELEASE >= 11)
        const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value, std::chars_format::general, 6);
        if (result.ec == std::errc{}) out_.append(buffer, result.ptr);
        else out_ += '0';
#else
        const int size = std::snprintf(buffer, sizeof(buffer), "%.6g", value);
        if (size > 0 && static_cast<std::size_t>(size) < sizeof(buffer))
            out_.append(buffer, static_cast<std::size_t>(size));
        else out_ += '0';
#endif
        return *this;
    }

    void quoted(std::string_view value) { append_json_string(out_, value); }

    template <class Number>
    void sensor(const std::optional<Number>& value) {
        if (value) *this << *value;
        else *this << "null";
    }

private:
    std::string& out_;
};

class Studio {
public:
    Studio(const Options& opts, Capture& capture, record::VpuRecorder& recorder,
           inference::BpuYoloDetector* detector, inference::BpuYoloPoseDetector* pose_detector,
           std::int64_t isp_handle)
        : opts_(opts), capture_(capture), recorder_(recorder), detector_(detector), pose_detector_(pose_detector),
          hw_isp_backend_(isp_handle),
          hw_isp_(hw_isp_backend_, {media::IspParam::Contrast, media::IspParam::Saturation, media::IspParam::Sharpness}),
          preview_worker_(opts.runtime), legacy_rotation_(detector ? inference::yolo_frame_bytes : 0) {
        selector_.reset_session(session_);
        frame_analysis_.prepare(width, height);
        telemetry_buf_.reserve(4864);
        if (pose_detector_) {
            pose_detections_.reserve(32);
            pose_boxes_.reserve(32);
        }
        hw_isp_ready_ = hw_isp_.snapshot_baseline();
    }

    ~Studio() {
        if (!hw_isp_restored_ && !restore_hw_isp()) std::fputs("Studio ISP baseline restore failed\n", stderr);
    }

    bool restore_hw_isp() {
        hw_isp_writes_enabled_ = false;
        hw_isp_restored_ = hw_isp_.restore_all_baseline();
        return hw_isp_restored_;
    }

    bool process(FramePtr frame) {
        const bool had_subject = selector_.state() == tracking::SubjectState::Locked;
        frame_ = std::move(frame);
        const auto started = now_ns();
        frame_analysis_.analyze(frame_->nv12.data(), width);
        const bool motion = frame_analysis_.detects_motion();
        update_power(started, true, motion && power_.tier == system::PowerTier::DeepEco);
        if (power_.bpu_hz == 0 || !bpu_deadline_.take(started, power_.bpu_hz)) {
            const auto subject = selector_.current_observation();
            if (subject && (started < subject->obs_ns || started - subject->obs_ns > fresh_ns)) {
                clear_framing();
                reset_servo();
            }
            update_eis();
            return false;
        }
        if (pose_detector_) {
            const auto timings = pose_detector_->detect_into(
                inference::packed_yolo_frame(frame_->nv12.data(), frame_->nv12.size()), pose_detections_, true);
            infer_ms_ = timings.infer_ms;
            inference::rotate_pose_detections_180(pose_detections_);
            pose_boxes_.clear();
            for (const auto& pose : pose_detections_) pose_boxes_.push_back(pose.box);
            tracker_.update_into(pose_boxes_, frame_->pts_ns, tracks_);
        } else if (detector_) {
            if (!inference::rotate_nv12_180(frame_->nv12.data(), legacy_rotation_.data(), width, height)) {
                throw std::runtime_error("invalid Studio NV12 rotation");
            }
            auto result = detector_->detect(inference::packed_yolo_frame(legacy_rotation_.data(), legacy_rotation_.size()));
            infer_ms_ = result.infer_ms;
            auto& detections = result.detections;
            detections.erase(std::remove_if(detections.begin(), detections.end(), [](const auto& d) {
                return d.class_id != 0;
            }), detections.end());
            inference::rotate_detections_180(detections);
            tracker_.update_into(detections, frame_->pts_ns, tracks_);
        }
        if (pose_detector_ || detector_) ++infer_frames_;
        const auto now = now_ns();
        if (auto_lock_ && !had_subject && now >= frame_->pts_ns && now - frame_->pts_ns <= fresh_ns) {
            if (const auto id = selfie_selector_.update(tracks_, width, height)) {
                auto_selected_ = select_track(*id).status == tracking::SelectStatus::Selected;
            }
        }
        update_subject(now);
        const bool lost_subject = selector_.state() != tracking::SubjectState::Locked;
        if (auto_selected_ && lost_subject) cancel();
        update_eis();
        update_gesture();
        return had_subject && lost_subject;
    }

    void command(const std::string& line) {
        std::uint64_t id = 0;
        try {
            const auto fields = parse(line);
            if (fields.count("id")) id = integer(fields.at("id"));
            const auto& cmd = fields.at("cmd");
            if (cmd == "motion_context") {
                update_motion_context(fields);
                return;
            }
            if (cmd == "quit") quitting = true;
            else if (cmd == "cancel") {
                auto_lock_ = false;
                selfie_selector_.set_enabled(false);
                cancel();
            }
            else if (cmd == "select") select_subject(fields);
            else if (cmd == "set_framing") set_framing(fields.at("preset"));
            else if (cmd == "motion_power_hint") {
                const auto& mode = fields.at("mode");
                if (mode == "follow") follow_until_ns_ = now_ns() + motion_power_hint_ns;
                else if (mode == "preset") preset_until_ns_ = now_ns() + motion_power_hint_ns;
                else throw std::invalid_argument("invalid motion power hint");
            }
            else if (cmd == "set_color_profile") {
                const auto profile = quality::parse_color_profile(fields.at("profile"));
                if (!profile) throw std::invalid_argument("invalid color profile");
                color_profile_ = *profile;
                update_record_color();
            } else if (cmd == "set_color_range") {
                const auto range = quality::parse_color_range_mode(fields.at("range"));
                if (!range) throw std::invalid_argument("invalid color range");
                color_range_mode_ = *range;
                update_record_color();
            } else if (cmd == "set_split_preview" || cmd == "set_ae_face_priority") {
                const auto& enable = fields.at("enable");
                if (enable != "0" && enable != "1") throw std::invalid_argument("expected 0 or 1");
                if (cmd == "set_split_preview") split_preview_ = enable == "1";
                else face_priority_ae_ = enable == "1";
            } else if (cmd == "set_hw_isp_enable") {
                const auto& enable = fields.at("enable");
                if (enable != "0" && enable != "1") throw std::invalid_argument("expected 0 or 1");
                if (enable == "0") reset_hw_isp();
                else {
                    if (!hw_isp_ready_ || !hw_isp_.enable_writes(true)) {
                        throw std::runtime_error("hardware ISP writes unavailable");
                    }
                    hw_isp_writes_enabled_ = true;
                    hw_isp_restored_ = false;
                }
            } else if (cmd == "set_hw_isp_param") {
                set_hw_isp_param(fields);
            } else if (cmd == "reset_hw_isp") {
                reset_hw_isp();
            }
            else if (cmd == "set_auto_lock" || cmd == "set_eis" || cmd == "set_eco_mode" ||
                     cmd == "set_gesture_record") {
                const auto enable = integer(fields.at("enable"));
                if (enable > 1) throw std::invalid_argument("expected 0 or 1");
                set_option(cmd, enable == 1);
            }
            else if (cmd == "record_start") start_recording();
            else if (cmd == "record_stop") stop_recording();
            else throw std::invalid_argument("unknown media command");
            std::cout << "{\"type\":\"ack\",\"id\":" << id << ",\"ok\":true,\"recording\":"
                      << recording_ << ",\"encoded\":" << record_stats_.encoded << ",\"subject_epoch\":"
                      << selector_.epoch() << ",\"subject_id\":";
            subject_json(std::cout);
            if (cmd == "set_hw_isp_enable" || cmd == "set_hw_isp_param" || cmd == "reset_hw_isp") {
                write_hw_isp_status(std::cout);
            }
            std::cout << "}\n" << std::flush;
        } catch (const std::exception& error) {
            const char* message = "invalid media command";
            if (dynamic_cast<const std::runtime_error*>(&error)) message = error.what();
            std::string quoted_message;
            append_json_string(quoted_message, message);
            std::cout << "{\"type\":\"ack\",\"id\":" << id << ",\"ok\":false,\"error\":"
                      << quoted_message << "}\n" << std::flush;
        }
    }

    void telemetry(std::uint64_t now, const CaptureStatus& status, bool final = false,
                   bool force_publish = false) {
        const bool valid_clock = frame_ && now >= frame_->pts_ns;
        const bool fresh = !final && valid_clock && now - frame_->pts_ns <= fresh_ns;
        if (!fresh) {
            if (final || !valid_clock || now - frame_->pts_ns >= fresh_ns + bridge_hold_ns) {
                cancel();
            } else {
                // Keep the selected identity during the FOLLOW bridge hold without publishing an old plan.
                clear_framing();
                reset_servo();
            }
            if (prev_eis_frame_) reset_eis();
        }
        update_power(now, !final);
        const bool should_publish = fresh && frame_->pts_ns != published_ &&
            jpeg_deadline_.take(now, power_.jpeg_hz);
        (void)force_publish;
        const bool first_publish = should_publish && published_ == 0;
        if (fresh && frame_->pts_ns != last_iq_pts_ns_ && iq_deadline_.take(now, power_.iq_hz)) {
            update_iq();
            last_iq_pts_ns_ = frame_->pts_ns;
        }
        if (should_publish && budget_.allow_sharpness) {
            quality::Rect roi{0, 0, width, height};
            if (const auto subject = selector_.current_observation()) {
                const auto& box = subject->box;
                const auto x = static_cast<int>(box.x1);
                const auto y = static_cast<int>(box.y1);
                roi = {x, y, static_cast<int>(box.x2) - x, static_cast<int>(box.y2) - y};
            }
            sharpness_ = quality::SharpnessEvaluator::evaluate_y_plane(frame_->nv12.data(), width, height, width, roi);
        }
        if (first_publish) {
            preview_worker_.publish_sync(frame_, eis_enabled_ && budget_.allow_eis, eis_win_,
                                         opts_.write_nv12 && power_.diagnostics, color_config());
        }
        const auto elapsed = now - previous_ns_;
        if (elapsed >= 1'000'000'000) {
            fps_ = (status.frames - previous_frames_) * 1e9 / elapsed;
            previous_frames_ = status.frames;
            previous_ns_ = now;
        }
        const auto& lease = status.leases;
        telemetry_buf_.clear();
        TelemetryWriter out(telemetry_buf_);
        const bool eco_active = power_.tier == system::PowerTier::Eco || power_.tier == system::PowerTier::DeepEco;
        out << "{\"type\":\"telemetry\",\"camera\":{\"width\":" << width
            << ",\"height\":" << height << ",\"fresh\":" << fresh << ",\"capture_fps\":" << fps_
            << ",\"frame_id\":" << (frame_ ? frame_->id : 0) << ",\"frame_pts_ns\":"
            << (frame_ ? frame_->pts_ns : 0) << ",\"borrowed\":" << lease.borrowed
            << ",\"returned\":" << lease.returned << ",\"outstanding\":" << lease.outstanding
            << ",\"duplicate_returns\":" << lease.duplicate_returns
            << ",\"preview_drops\":" << preview_worker_.drops.load()
            << ",\"jpeg_pts_ns\":" << preview_worker_.published_jpeg_pts_ns.load()
            << ",\"jpeg_frames\":" << preview_worker_.published.load() << "},\"bpu\":{\"enabled\":"
            << (detector_ || pose_detector_) << ",\"bpu_ms\":" << infer_ms_ << ",\"infer_frames\":" << infer_frames_
            << ",\"power_mode\":\"" << (eco_active ? "eco_10hz" : "active_30hz")
            << "\",\"eco_mode\":" << eco_mode_ << ",\"power_tier\":";
        out.quoted(system::power_tier_name(power_.tier));
        out << ",\"thermal_state\":";
        out.quoted(system::thermal_state_name(power_.thermal));
        out << ",\"soc_temp_c\":";
        out.sensor(power_sample_.soc_temp_c);
        out << ",\"cpu_freq_khz\":";
        out.sensor(power_sample_.cpu_freq_khz);
        out << ",\"bpu_ratio\":";
        out.sensor(power_sample_.bpu_ratio);
        out << ",\"target_bpu_hz\":" << (detector_ || pose_detector_ ? power_.bpu_hz : 0u)
            << "},\"tracks\":[";
        if (fresh) {
            const char* comma = "";
            for (const auto& t : tracks_) {
                out << comma << "{\"track_id\":" << t.track_id << ",\"score\":" << t.score
                    << ",\"x1\":" << t.x1 / width << ",\"y1\":" << t.y1 / height
                    << ",\"x2\":" << t.x2 / width << ",\"y2\":" << t.y2 / height << '}';
                comma = ",";
            }
        }
        out << "],\"subject_epoch\":" << selector_.epoch() << ",\"subject_id\":";
        subject_json(out);
        framing_json(out);
        const auto* tracking_state = searching_ ? "searching" : selector_.locked_track_id() ? "locked" : "observing";
        out << ",\"tracking_state\":\"" << tracking_state << "\",\"eis\":{\"enabled\":" << eis_enabled_
            << ",\"dx_px\":" << eis_motion_.dx_px << ",\"dy_px\":" << eis_motion_.dy_px
            << ",\"retain_w\":" << eis_win_.retain_w_ratio;
        if (eis_enabled_ && eis_win_.w > 0 && eis_win_.h > 0) {
            out << ",\"crop\":{\"x\":" << static_cast<double>(eis_win_.x) / width
                << ",\"y\":" << static_cast<double>(eis_win_.y) / height
                << ",\"w\":" << static_cast<double>(eis_win_.w) / width
                << ",\"h\":" << static_cast<double>(eis_win_.h) / height << '}';
        }
        out << "},\"gesture\":{\"enabled\":" << gesture_record_enabled_
            << ",\"cue\":\"" << gesture_cue_ << "\"},\"auto_lock\":" << auto_lock_
            << ",\"servo\":{\"status\":\"" << servo_status_
            << "\",\"calibration_id\":\"" << calibration_id << "\",\"nominal\":true"
            << ",\"yaw_err_deg\":" << servo_output_.yaw_err_deg
            << ",\"pitch_err_deg\":" << servo_output_.pitch_err_deg
            << ",\"planned_yaw_dps\":" << servo_output_.rates.yaw / 10.0
            << ",\"planned_pitch_dps\":" << servo_output_.rates.pitch / 10.0
            << "},\"sharpness\":{\"laplacian_var\":" << sharpness_.laplacian_var
            << ",\"tenengrad_mean\":" << sharpness_.tenengrad_mean << ",\"contrast_std\":" << sharpness_.contrast_std
            << ",\"label\":";
        out.quoted(sharpness_label());
        out << '}';
        iq_json(out);
        const auto live = recorder_.status();
        const bool record_fault = live.state == record::VpuState::Failed;
        if (record_fault && !record_fault_observed_) {
            record_incident(now, live.queue_depth, IncidentEvent::RecordFault);
        } else if (!final && fresh && frame_->pts_ns != incident_frame_ns_) {
            record_incident(now, live.queue_depth, searching_ ? IncidentEvent::Coasting :
                (selector_.state() == tracking::SubjectState::Hold ? IncidentEvent::Hold : IncidentEvent::Frame));
            incident_frame_ns_ = frame_->pts_ns;
        }
        record_fault_observed_ = record_fault;
        out << ",\"record\":{\"active\":" << (recording_ && live.state != record::VpuState::Failed)
            << ",\"encoded\":" << live.encoded << ",\"state\":";
        out.quoted(record_state_name(live.state));
        out << ",\"dropped\":" << live.dropped << ",\"queue_depth\":" << live.queue_depth << ",\"error\":";
        out.quoted(live.error.empty() ? record_stats_.error : live.error);
        out << "}}";
        std::cout.write(telemetry_buf_.data(), static_cast<std::streamsize>(telemetry_buf_.size()));
        std::cout.put('\n');
        std::cout.flush();
        if (should_publish) {
            if (!first_publish) {
                preview_worker_.submit(frame_, eis_enabled_ && budget_.allow_eis, eis_win_,
                                       opts_.write_nv12 && power_.diagnostics, color_config());
            }
            published_ = frame_->pts_ns;
        }
    }

    bool preview_failed() const { return preview_worker_.failed.load(); }
    void dump_incident(bool healthy) {
        const auto writer = recorder_.status();
        const bool recorder_failed = writer.state == record::VpuState::Failed;
        const auto reason = !healthy ? IncidentReason::Fault :
            recorder_failed ? IncidentReason::RecordFault : IncidentReason::Stop;
        record_incident(now_ns(), writer.queue_depth, healthy && !recorder_failed
            ? IncidentEvent::Stop : IncidentEvent::Fault);
        if (!incident_.dump_json(opts_.runtime / "incident.json", reason))
            std::fputs("Studio incident snapshot failed\n", stderr);
    }
    void stop_preview() {
        reset_eis();
        preview_worker_.stop();
    }

    void stop_recording() {
        if (!recording_) return;
        capture_.set_recording(false);
        recording_ = false;
        record_stats_ = recorder_.stop();
        if (!record_stats_.error.empty()) throw std::runtime_error("VPU recording failed");
    }

    void flush_pending_gesture() {
        if (!pending_gesture_toggle_) return;
        pending_gesture_toggle_ = false;
        try {
            if (recording_) stop_recording();
            else start_recording();
        } catch (const std::exception& error) {
            record_stats_.error = error.what();
        }
        gesture_cue_ = recording_ ? "recording" : "cooldown";
    }

    bool quitting = false;

private:
    void reset_hw_isp() {
        if (!restore_hw_isp()) throw std::runtime_error("hardware ISP baseline restore failed");
    }

    void set_hw_isp_param(const Fields& fields) {
        const auto& name = fields.at("param");
        media::IspParam param;
        if (name == "contrast") param = media::IspParam::Contrast;
        else if (name == "saturation") param = media::IspParam::Saturation;
        else if (name == "sharpness") param = media::IspParam::Sharpness;
        else throw std::invalid_argument("invalid hardware ISP parameter");
        const auto result = hw_isp_.apply(param, finite_number(fields.at("value")));
        if (result.locked_out) hw_isp_writes_enabled_ = false;
        if (!result.ok) throw std::runtime_error(result.reason);
    }

    template <typename Writer>
    void write_hw_isp_status(Writer& out) const {
        out << ",\"hw_ready\":" << hw_isp_ready_
            << ",\"hw_writes_enabled\":" << hw_isp_writes_enabled_
            << ",\"hw_locked_out\":" << hw_isp_.locked_out();
    }

    quality::ColorConfig color_config() const {
        auto range = quality::ColorRange::Unknown;
        switch (color_range_mode_) {
            case quality::ColorRangeMode::Auto: break;
            case quality::ColorRangeMode::Limited: range = quality::ColorRange::Limited; break;
            case quality::ColorRangeMode::Full: range = quality::ColorRange::Full; break;
        }
        quality::ColorConfig config;
        config.profile = color_profile_;
        config.input = {quality::ColorMatrix::Bt601, range};
        config.output = {quality::ColorMatrix::Bt601, quality::ColorRange::Full};
        config.split_preview = split_preview_;
        return config;
    }

    void update_record_color() {
        auto config = color_config();
        config.split_preview = false;
        recorder_.set_color_config(config);
    }

    static std::optional<quality::Rect> face_roi_in_isp(const composition::PoseKeypoints& upright) {
        float min_x = width, min_y = height, max_x = 0, max_y = 0;
        int count = 0;
        for (const auto* point : {&upright.left_eye, &upright.right_eye, &upright.nose,
                                  &upright.left_ear, &upright.right_ear}) {
            if (!std::isfinite(point->score) || point->score < anchor_config().min_face_score ||
                !std::isfinite(point->x) || !std::isfinite(point->y) ||
                point->x < 0 || point->x > width || point->y < 0 || point->y > height) continue;
            min_x = std::min(min_x, width - point->x);
            min_y = std::min(min_y, height - point->y);
            max_x = std::max(max_x, width - point->x);
            max_y = std::max(max_y, height - point->y);
            ++count;
        }
        if (count < 2) return std::nullopt;
        const float padding = std::max(6.0f, 0.35f * (max_x - min_x));
        const int x = static_cast<int>(std::floor(min_x - padding));
        const int y = static_cast<int>(std::floor(min_y - padding));
        return quality::Rect{x, y, static_cast<int>(std::ceil(max_x + padding)) - x,
                            static_cast<int>(std::ceil(max_y + padding)) - y};
    }

    void update_iq() {
        const auto subject = selector_.current_observation();
        float motion = eis_motion_px_s_;
        if (subject && iq_subject_ && subject->epoch == iq_subject_->epoch &&
            subject->track_id == iq_subject_->track_id && subject->obs_ns > iq_subject_->obs_ns) {
            const auto& a = iq_subject_->box;
            const auto& b = subject->box;
            const double delta = std::hypot((b.x1 + b.x2 - a.x1 - a.x2) / 2,
                                            (b.y1 + b.y2 - a.y1 - a.y2) / 2);
            motion = std::max(motion, static_cast<float>(delta * 1e9 / (subject->obs_ns - iq_subject_->obs_ns)));
        }
        iq_subject_ = subject;
        const bool locked = subject && frame_->pts_ns >= subject->obs_ns &&
                            frame_->pts_ns - subject->obs_ns <= fresh_ns &&
                            selector_.state() == tracking::SubjectState::Locked;
        quality::Rect face{};
        if (locked && face_roi_) face = *face_roi_;
        iq_metrics_ = isp_3a_.analyze_with_hw_hist(frame_->nv12.data(), width, height, width, face, motion,
            color_config().input, nullptr, face_priority_ae_, frame_->pts_ns, &frame_analysis_);
    }

    void iq_json(TelemetryWriter& out) const {
        out << ",\"iq\":{\"profile\":";
        out.quoted(quality::color_profile_name(color_profile_));
        out << ",\"range_mode\":";
        out.quoted(quality::color_range_mode_name(color_range_mode_));
        out << ",\"split_preview\":" << split_preview_ << ",\"face_priority_ae\":" << face_priority_ae_
            << ",\"luma_p10\":" << iq_metrics_.luma_p10 << ",\"luma_p50\":" << iq_metrics_.luma_p50
            << ",\"luma_p90\":" << iq_metrics_.luma_p90
            << ",\"highlight_clip_pct\":" << iq_metrics_.highlight_clip_pct
            << ",\"shadow_clip_pct\":" << iq_metrics_.shadow_clip_pct
            << ",\"face_luma\":" << iq_metrics_.face_luma
            << ",\"wb_cb_err\":" << iq_metrics_.wb_cb_err << ",\"wb_cr_err\":" << iq_metrics_.wb_cr_err
            << ",\"wb_cast\":";
        out.quoted(iq_metrics_.wb_cast);
        out << ",\"ae_ev_bias\":" << iq_metrics_.ae_ev_bias << ",\"ae_shutter_ms\":" << iq_metrics_.ae_shutter_ms
            << ",\"ae_gain\":" << iq_metrics_.ae_gain;
        write_hw_isp_status(out);
        out << '}';
    }

    void update_power(std::uint64_t now, bool live, bool motion = false) {
        if (live && sensor_deadline_.take(now, 1)) power_sample_ = power_sampler_.sample();
        system::PowerInputs input;
        input.live = live;
        input.empty = tracks_.empty() && pose_detections_.empty() && !auto_lock_;
        input.locked = selector_.state() == tracking::SubjectState::Locked;
        input.inside_deadzone = servo_output_.status == control::ServoStatus::InDeadzone;
        input.following = now < follow_until_ns_;
        const auto writer = recording_ ? recorder_.status() : record::VpuStatusSnapshot{};
        input.recording = recording_ && writer.state != record::VpuState::Failed;
        input.preset = now < preset_until_ns_;
        input.motion = motion;
        input.eco_enabled = eco_mode_;
        input.soc_temp_c = power_sample_.soc_temp_c;
        const auto prior_budget = budget_;
        power_ = power_governor_.update(now, input);
        const double frame_age_ms = frame_ && now >= frame_->pts_ns ? (now - frame_->pts_ns) * 1e-6 : 0;
        const double queue_age_ms = writer.oldest_pts_ns && now >= writer.oldest_pts_ns
            ? (now - writer.oldest_pts_ns) * 1e-6 : 0;
        budget_ = energy_budget_.decide(power_.tier, power_.thermal, fresh_ns * 1e-6 - frame_age_ms - infer_ms_,
                                       queue_age_ms);
        power_.bpu_hz = static_cast<unsigned>(budget_.bpu_hz);
        power_.jpeg_hz = static_cast<unsigned>(budget_.jpeg_hz);
        power_.iq_hz = static_cast<unsigned>(budget_.advisor_hz);
        if (prior_budget.allow_eis && !budget_.allow_eis) reset_eis();
        if (prior_budget.allow_sharpness && !budget_.allow_sharpness) sharpness_ = {};
    }

    void set_option(const std::string& cmd, bool enable) {
        if (cmd == "set_auto_lock") {
            auto_lock_ = enable;
            selfie_selector_.set_enabled(auto_lock_);
            if (!auto_lock_ && auto_selected_) cancel();
        } else if (cmd == "set_eis") {
            if (eis_enabled_ == enable) return;
            eis_enabled_ = enable;
            reset_eis();
        } else if (cmd == "set_eco_mode") {
            eco_mode_ = enable;
        } else if (gesture_record_enabled_ != enable) {
            gesture_record_enabled_ = enable;
            gesture_wait_release_ = false;
            pending_gesture_toggle_ = false;
            gesture_ctrl_.cancel();
            gesture_controller_recording_ = false;
            gesture_cue_ = "idle";
        }
    }

    void reset_eis() {
        prev_eis_frame_.reset();
        eis_ = eis::EisStabilizer{};
        eis_motion_ = {};
        eis_motion_px_s_ = 0;
        eis_win_ = {};
        has_prev_eis_box_ = false;
    }

    void update_eis() {
        if (!eis_enabled_ || !budget_.allow_eis) return;
        const auto observation = selector_.current_observation();
        if (prev_eis_frame_) {
            std::optional<quality::Rect> exclude;
            if (observation || has_prev_eis_box_) {
                auto box = observation ? observation->box : prev_eis_box_;
                if (has_prev_eis_box_) {
                    box.x1 = std::min(box.x1, prev_eis_box_.x1);
                    box.y1 = std::min(box.y1, prev_eis_box_.y1);
                    box.x2 = std::max(box.x2, prev_eis_box_.x2);
                    box.y2 = std::max(box.y2, prev_eis_box_.y2);
                }
                constexpr int padding_px = 8;
                const int x = static_cast<int>(std::floor(box.x1)) - padding_px;
                const int y = static_cast<int>(std::floor(box.y1)) - padding_px;
                exclude = quality::Rect{x, y, static_cast<int>(std::ceil(box.x2)) + padding_px - x,
                                        static_cast<int>(std::ceil(box.y2)) + padding_px - y};
            }
            const bool unchanged = frame_analysis_.is_static() &&
                std::memcmp(prev_eis_frame_->nv12.data(), frame_->nv12.data(), width * height) == 0;
            eis_motion_ = unchanged ? eis::EisMotion{0, 0, true} :
                eis_.estimate_background_shift(prev_eis_frame_->nv12.data(), frame_->nv12.data(),
                                               width, height, width, exclude);
            eis_motion_px_s_ = eis_motion_.valid && frame_->pts_ns > prev_eis_frame_->pts_ns
                ? static_cast<float>(std::hypot(eis_motion_.dx_px, eis_motion_.dy_px) * 1e9 /
                                     (frame_->pts_ns - prev_eis_frame_->pts_ns)) : 0.0f;
            eis_win_ = eis_.update(eis_motion_, width, height);
        }
        has_prev_eis_box_ = observation.has_value();
        if (observation) prev_eis_box_ = observation->box;
        prev_eis_frame_ = frame_;
    }

    void update_gesture() {
        if (!pose_detector_ || !gesture_record_enabled_) return;
        using interaction::GestureCue;
        using interaction::GestureType;
        const bool multiple = tracks_.size() > 1 || pose_detections_.size() > 1;
        const bool raised = !multiple && pose_detections_.size() == 1 && one_hand_raised(pose_detections_.front());
        if (!raised) gesture_wait_release_ = false;
        auto gesture = GestureType::None;
        if (raised && !gesture_wait_release_) {
            // Both start and stop use the same pose. Preserve the controller's dwell/cooldown
            // when a manual command changes the actual recorder state between gestures.
            gesture = gesture_controller_recording_ ? GestureType::ClosedFistStop : GestureType::OpenPalmStart;
        }
        const auto decision = gesture_ctrl_.update(gesture, multiple, frame_->pts_ns);
        gesture_controller_recording_ = decision.recording_active;
        if (decision.toggle_recording) {
            gesture_wait_release_ = true;
            pending_gesture_toggle_ = true;
            gesture_cue_ = recording_ ? "confirming_stop" : "confirming_start";
        } else if (decision.cue == GestureCue::ConfirmingStart || decision.cue == GestureCue::ConfirmingStop) {
            gesture_cue_ = recording_ ? "confirming_stop" : "confirming_start";
        } else if (decision.cue == GestureCue::RejectedAmbiguous) {
            gesture_cue_ = "rejected_ambiguous";
        } else if (decision.cue == GestureCue::Cooldown) {
            gesture_cue_ = "cooldown";
        } else {
            gesture_cue_ = recording_ ? "recording" : "idle";
        }
    }

    template <class Writer>
    void subject_json(Writer& out) const {
        if (const auto id = selector_.locked_track_id()) out << id;
        else out << "null";
    }

    void update_subject(std::uint64_t now) {
        const auto epoch = selector_.epoch();
        auto update = selector_.update(session_, epoch, frame_->pts_ns, now, tracks_);
        bool reacquired = false;
        if (update.status == tracking::UpdateStatus::Coasting) {
            reid_.set_frozen(true);
            // Always verify appearance before recovering from coasting, even if the tracker
            // reused the original track ID on a passerby.
            const auto matched = reid_.match_strided(frame_->nv12.data(), width, height, width, tracks_);
            if (matched && selector_.rebind_track(session_, epoch, *matched, frame_->pts_ns, now, tracks_)) {
                reacquired = true;
                update = {tracking::UpdateStatus::Ok, selector_.current_observation()};
            }
        }
        searching_ = update.status == tracking::UpdateStatus::Coasting;
        if (update.observation) {
            reid_.set_frozen(false);
            if (reacquired) reset_servo();
            const auto& box = update.observation->box;
            if (reacquired || reid_skip_ == 0) {
                reid_.observe_strided(frame_->nv12.data(), width, height, width, box);
                reid_skip_ = 4;
            } else {
                --reid_skip_;
            }
            const inference::PoseDetection* best = nullptr;
            float best_iou = 0.30f;
            for (const auto& pose : pose_detections_) {
                const float iou = inference::detail::overlap(box, pose.box);
                if (iou >= best_iou && (!best || iou > best_iou)) {
                    best = &pose;
                    best_iou = iou;
                }
            }
            has_face_points_ = best != nullptr;
            face_points_ = best ? inference::to_pose_keypoints(*best) : composition::PoseKeypoints{};
            auto upright_pose = face_points_;
            for (auto* point : {&upright_pose.left_eye, &upright_pose.right_eye, &upright_pose.nose,
                                &upright_pose.left_ear, &upright_pose.right_ear,
                                &upright_pose.left_shoulder, &upright_pose.right_shoulder}) {
                point->x = width - point->x;
                point->y = height - point->y;
            }
            upright_box_ = box;
            inference::detail::rotate_box_180(upright_box_);
            // The upper edge of a portrait is the lower edge of the raw ISP frame.
            anchor_result_ = anchor_.update(upright_pose, upright_box_, frame_->pts_ns);
            face_roi_ = best ? face_roi_in_isp(upright_pose) : std::nullopt;
        } else {
            reid_skip_ = 0;
            clear_framing();
        }
        update_plan(now);
    }

    void update_plan(std::uint64_t now) {
        reference_ = composition::headroom_adjusted_reference_px(preset_, width, height, upright_box_, anchor_result_);
        if (searching_) {
            reset_servo();
            servo_status_ = "searching";
        } else if (motion_hold_) {
            reset_servo();
            if (anchor_result_.valid) {
                servo_output_.status = control::ServoStatus::InDeadzone;
                servo_status_ = servo_status(servo_output_.status);
            }
        } else if (anchor_result_.valid) {
            const auto point = anchor_result_.anchor_px;
            const auto gyro = now >= gyro_ns_ && now - gyro_ns_ <= fresh_ns ? gyro_ : std::nullopt;
            servo_output_ = servo_.compute(camera_model_, {point.x, point.y}, {reference_.x, reference_.y},
                frame_->pts_ns, now, 0.0, anchor_result_.gain_scale, gyro,
                selector_.reacquire_ramp_scale(frame_->pts_ns));
            servo_status_ = servo_status(servo_output_.status);
        } else {
            reset_servo();
        }
    }

    void update_motion_context(const Fields& fields) {
        const auto epoch = integer(fields.at("epoch"));
        const auto hold = integer(fields.at("hold"));
        const auto stamp = integer(fields.at("stamp_ns"));
        if (hold > 1 || epoch < motion_epoch_) return;
        const auto now = now_ns();
        std::optional<control::GimbalRate> gyro;
        if (stamp && stamp <= now && now - stamp <= fresh_ns) {
            gyro = control::GimbalRate{finite_number(fields.at("yaw_dps")), finite_number(fields.at("pitch_dps"))};
        }
        const bool reset = epoch != motion_epoch_ || (hold != 0) != motion_hold_;
        motion_epoch_ = epoch;
        motion_hold_ = hold != 0;
        gyro_ = gyro;
        gyro_ns_ = stamp;
        if (reset) {
            reset_servo();
            update_plan(now);
        }
    }

    void set_framing(const std::string& name) {
        using composition::FramingPreset;
        FramingPreset preset;
        if (name == "center") preset = FramingPreset::CenterEyeLine;
        else if (name == "left_third") preset = FramingPreset::LeftThird;
        else if (name == "right_third") preset = FramingPreset::RightThird;
        else throw std::invalid_argument("invalid framing preset");
        if (preset == preset_) return;
        preset_ = preset;
        update_plan(now_ns());
    }

    void record_incident(std::uint64_t now, std::size_t queue_depth, IncidentEvent event) {
        incident_.push({now, frame_ ? frame_->id : 0u, selector_.epoch(), motion_epoch_,
                        servo_output_.rates.yaw * 0.1, servo_output_.rates.pitch * 0.1,
                        power_.tier, power_.thermal, queue_depth, event});
    }

    void framing_json(TelemetryWriter& out) const {
        // Every point on the wire uses normalized raw ISP coordinates.
        const auto normalized = [](float value, int size) { return std::clamp(value / size, 0.0f, 1.0f); };
        const auto write_point = [&](float x, float y) {
            out << '[' << normalized(x, width) << ',' << normalized(y, height) << ']';
        };
        out << ",\"framing\":{\"preset\":\"" << preset_name(preset_) << "\",\"reference_x\":"
            << normalized(width - reference_.x, width) << ",\"reference_y\":"
            << normalized(height - reference_.y, height) << ",\"anchor\":";
        if (anchor_result_.valid) write_point(width - anchor_result_.anchor_px.x, height - anchor_result_.anchor_px.y);
        else out << "null";
        out << ",\"source\":\"" << anchor_source(anchor_result_.source) << "\",\"face_points\":";
        if (has_face_points_) {
            const auto write_face = [&](composition::Keypoint point) {
                if (point.score >= anchor_config().min_face_score) write_point(point.x, point.y);
                else out << "null";
            };
            out << "{\"left_eye\":";
            write_face(face_points_.left_eye);
            out << ",\"right_eye\":";
            write_face(face_points_.right_eye);
            out << ",\"nose\":";
            write_face(face_points_.nose);
            out << '}';
        } else out << "null";
        out << '}';
    }

    void reset_servo() {
        servo_.reset();
        servo_output_ = {};
        servo_status_ = "idle";
    }

    void clear_framing() {
        anchor_.reset();
        anchor_result_ = {};
        has_face_points_ = false;
        face_roi_.reset();
        upright_box_ = {};
        reference_ = composition::preset_reference_px(preset_, width, height);
    }

    void cancel() {
        selector_.cancel();
        searching_ = false;
        reid_.reset();
        reid_skip_ = 0;
        auto_selected_ = false;
        selfie_selector_.set_enabled(false);
        selfie_selector_.set_enabled(auto_lock_);
        clear_framing();
        reset_servo();
    }

    tracking::SelectResult select_track(std::uint64_t id) {
        constexpr tracking::FrameTransform transform{width, height, width, height};
        const auto found = std::find_if(tracks_.begin(), tracks_.end(), [id](const auto& t) { return t.track_id == id; });
        if (found == tracks_.end()) return {tracking::SelectStatus::NoTarget, selector_.epoch()};
        reid_.reset();
        reid_skip_ = 0;
        return selector_.select({(found->x1 + found->x2) / 2, (found->y1 + found->y2) / 2},
                                transform, {*found}, frame_->pts_ns - 1);
    }

    void select_subject(const Fields& fields) {
        cancel();
        const auto now = now_ns();
        if (!frame_ || now < frame_->pts_ns || now - frame_->pts_ns > fresh_ns) {
            throw std::runtime_error("no fresh camera frame");
        }
        constexpr tracking::FrameTransform transform{width, height, width, height};
        tracking::SelectResult result{};
        if (fields.count("track_id")) {
            result = select_track(integer(fields.at("track_id")));
            if (result.status == tracking::SelectStatus::NoTarget) throw std::runtime_error("target is no longer visible");
        } else {
            result = selector_.select({coordinate(fields.at("x"), width), coordinate(fields.at("y"), height)},
                                      transform, tracks_, frame_->pts_ns - 1);
        }
        if (result.status == tracking::SelectStatus::Selected) update_subject(now);
        if (!selector_.current_observation()) throw std::runtime_error("no unique visible subject");
    }

    void start_recording() {
        if (recording_) {
            if (recorder_.status().state != record::VpuState::Failed) return;
            capture_.set_recording(false);
            recording_ = false;
            record_stats_ = recorder_.stop();
        }
        if (!frame_ || now_ns() - frame_->pts_ns > fresh_ns) throw std::runtime_error("no fresh camera frame");
        const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
        const auto stem = opts_.records / ("studio-" + std::to_string(stamp) + "-" + std::to_string(getpid()));
        recorder_.start(stem, {});
        recording_ = true;
        record_stats_ = {};
        capture_.set_recording(true);
    }

    static const char* record_state_name(record::VpuState state) {
        switch (state) {
            case record::VpuState::Idle: return "idle";
            case record::VpuState::Starting: return "starting";
            case record::VpuState::Recording: return "recording";
            case record::VpuState::Draining: return "draining";
            case record::VpuState::Stopped: return "stopped";
            case record::VpuState::Failed: return "failed";
        }
        return "unknown";
    }

    const char* sharpness_label() const {
        switch (sharpness_.label) {
            case quality::SharpnessLabel::Sharp: return "sharp";
            case quality::SharpnessLabel::BlurSuspect: return "blur_suspect";
            case quality::SharpnessLabel::LowTexture: return "low_texture";
            case quality::SharpnessLabel::InvalidRoi: return "invalid_roi";
        }
        return "invalid_roi";
    }

    const Options& opts_;
    Capture& capture_;
    record::VpuRecorder& recorder_;
    inference::BpuYoloDetector* detector_;
    inference::BpuYoloPoseDetector* pose_detector_;
    media::X5IspBackend hw_isp_backend_;
    media::IspController hw_isp_;
    bool hw_isp_ready_ = false;
    bool hw_isp_writes_enabled_ = false;
    bool hw_isp_restored_ = false;
    PreviewWorker preview_worker_;
    tracking::ByteTracker tracker_{tracker_config()};
    tracking::SubjectSelector selector_{selector_config()};
    tracking::ReIdMatcher reid_{reid_config()};
    unsigned reid_skip_ = 0;
    bool searching_ = false;
    static_assert(!interaction::SelfieSelector::authorizes_gimbal_motion);
    interaction::SelfieSelector selfie_selector_;
    bool auto_lock_ = false;
    bool auto_selected_ = false;
    composition::FramingPreset preset_ = composition::FramingPreset::CenterEyeLine;
    composition::FramingAnchor anchor_{anchor_config()};
    composition::AnchorResult anchor_result_{};
    composition::PoseKeypoints face_points_{};
    bool has_face_points_ = false;
    tracking::Detection upright_box_{};
    tracking::Point2f reference_ = composition::preset_reference_px(preset_, width, height);
    // A3/P1-C raw background shifts right/up for positive yaw/pitch, respectively.
    const calibration::CameraModel camera_model_{
        {width, height, nominal_focal_px, nominal_focal_px, 320.0, 180.0, {}, calibration_id}, {1, -1}};
    control::VisualServo servo_{servo_config()};
    control::ServoOutput servo_output_{};
    const char* servo_status_ = "idle";
    quality::SharpnessMetrics sharpness_{};
    quality::Isp3AEngine isp_3a_{};
    quality::Isp3AMetrics iq_metrics_{};
    std::optional<quality::Rect> face_roi_;
    std::optional<tracking::Observation> iq_subject_;
    quality::ColorProfile color_profile_ = quality::ColorProfile::Standard;
    quality::ColorRangeMode color_range_mode_ = quality::ColorRangeMode::Auto;
    bool split_preview_ = false;
    bool face_priority_ae_ = true;
    std::string telemetry_buf_;
    std::vector<tracking::TrackedObject> tracks_;
    std::vector<inference::PoseDetection> pose_detections_;
    std::vector<tracking::Detection> pose_boxes_;
    std::vector<std::uint8_t> legacy_rotation_;
    FramePtr frame_;
    record::VpuStats record_stats_{};
    bool recording_ = false;
    static_assert(!interaction::GestureRecordController::authorizes_gimbal_motion);
    interaction::GestureRecordController gesture_ctrl_;
    bool gesture_record_enabled_ = false;
    bool gesture_controller_recording_ = false;
    bool gesture_wait_release_ = false;
    bool pending_gesture_toggle_ = false;
    const char* gesture_cue_ = "idle";
    static_assert(!eis::EisStabilizer::feeds_back_to_gimbal);
    eis::EisStabilizer eis_;
    eis::EisMotion eis_motion_{};
    float eis_motion_px_s_ = 0;
    eis::EisCropWindow eis_win_{};
    bool eis_enabled_ = false;
    bool has_prev_eis_box_ = false;
    tracking::Detection prev_eis_box_{};
    FramePtr prev_eis_frame_;
    bool eco_mode_ = true;
    system::PowerGovernor power_governor_{};
    system::PowerPolicy power_{};
    system::PowerThermalSampler power_sampler_{};
    system::PowerThermalSample power_sample_{};
    quality::FrameAnalysisCache frame_analysis_;
    system::EnergyBudgetController energy_budget_;
    system::BudgetDecision budget_;
    IncidentRecorder incident_;
    std::uint64_t incident_frame_ns_ = 0;
    std::uint64_t motion_epoch_ = 0;
    std::uint64_t gyro_ns_ = 0;
    std::optional<control::GimbalRate> gyro_;
    bool motion_hold_ = false;
    bool record_fault_observed_ = false;
    system::CadenceDeadline sensor_deadline_, bpu_deadline_, jpeg_deadline_, iq_deadline_;
    std::uint64_t follow_until_ns_ = 0, preset_until_ns_ = 0;
    std::uint64_t last_iq_pts_ns_ = 0;
    double infer_ms_ = 0;
    std::uint64_t infer_frames_ = 0;
    double fps_ = 0;
    std::uint64_t previous_ns_ = now_ns();
    std::uint64_t previous_frames_ = 0;
    std::uint64_t published_ = 0;
    static constexpr std::uint64_t session_ = 1;
};

void command_input(Studio& studio, std::string& pending) {
    std::array<char, 4096> bytes{};
    const auto count = read(STDIN_FILENO, bytes.data(), bytes.size());
    if (count < 0 && errno == EINTR) return;
    if (count < 0) throw std::runtime_error("Studio command read failed");
    if (count == 0) { studio.quitting = true; return; }
    pending.append(bytes.data(), static_cast<std::size_t>(count));
    for (auto end = pending.find('\n'); end != std::string::npos && !studio.quitting; end = pending.find('\n')) {
        if (end > 1024) throw std::runtime_error("Studio command line too long");
        studio.command(pending.substr(0, end));
        pending.erase(0, end + 1);
    }
    if (pending.size() > 1024) throw std::runtime_error("Studio command line too long");
}

int run(const Options& opts) {
    const CameraOwner owner;
    fs::create_directories(opts.runtime);
    fs::create_directories(opts.records);
    X5Camera camera((opts.runtime / "lifecycle.csv").string(), {record::record_width, record::record_height});
    std::unique_ptr<inference::BpuYoloDetector> detector;
    std::unique_ptr<inference::BpuYoloPoseDetector> pose_detector;
    if (opts.bpu && opts.pose_mode) pose_detector = std::make_unique<inference::BpuYoloPoseDetector>(opts.model, 0.22f);
    else if (opts.bpu) detector = std::make_unique<inference::BpuYoloDetector>(opts.model);
    bool ok = true;
    {
        record::VpuRecorder recorder;
        const FrameWakeup wakeup;
        Capture capture(camera, recorder, wakeup);
        Studio studio(opts, capture, recorder, detector.get(), pose_detector.get(), camera.isp_vnode_handle());
        std::cout << std::boolalpha;
        std::uint64_t due = 0;
        std::string pending;
        try {
            while (!interrupted.load(std::memory_order_relaxed) && !studio.quitting &&
                   !capture.failed.load() && !studio.preview_failed() && std::cout) {
                std::array<pollfd, 2> inputs{{{STDIN_FILENO, POLLIN, 0}, {wakeup.fd, POLLIN, 0}}};
                const auto before_wait = now_ns();
                const int timeout_ms = due > before_wait
                    ? static_cast<int>((due - before_wait + 999'999) / 1'000'000) : 0;
                if (poll(inputs.data(), inputs.size(), timeout_ms) < 0) {
                    if (errno == EINTR) continue;
                    throw std::runtime_error("Studio event poll failed");
                }
                if (interrupted.load(std::memory_order_relaxed) || capture.failed.load()) break;
                if (inputs[1].revents & POLLIN) wakeup.consume();
                else if (inputs[1].revents) throw std::runtime_error("Studio frame event failed");
                bool processed_frame = false;
                bool subject_lost = false;
                if (auto frame = capture.frames.try_take()) {
                    subject_lost = studio.process(std::move(*frame));
                    processed_frame = true;
                }
                if (inputs[0].revents & (POLLIN | POLLHUP)) command_input(studio, pending);
                else if (inputs[0].revents) throw std::runtime_error("Studio command pipe failed");
                if (studio.quitting || studio.preview_failed()) break;
                const auto now = now_ns();
                if (processed_frame || subject_lost || now >= due) {
                    studio.telemetry(now, capture.status(), false, subject_lost);
                    due = now + telemetry_heartbeat_ns;
                }
                studio.flush_pending_gesture();
            }
        } catch (const std::exception& error) {
            std::cerr << "Studio bridge: " << error.what() << '\n';
            ok = false;
        }
        capture.stop();
        try {
            studio.stop_recording();
        } catch (const std::exception& error) {
            std::cerr << "Studio bridge: " << error.what() << '\n';
            ok = false;
        }
        studio.stop_preview();
        if (!studio.restore_hw_isp()) ok = false;
        const auto stats = camera.stats();
        studio.telemetry(now_ns(), {stats, capture.status().frames}, true);
        ok = ok && std::cout && !capture.failed.load() && !studio.preview_failed() && stats.borrowed == stats.returned
             && stats.outstanding == 0 && stats.duplicate_returns == 0;
        studio.dump_incident(ok);
    }
    detector.reset();
    pose_detector.reset();
    return camera.close(ok) ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    std::signal(SIGPIPE, SIG_IGN);
    try {
        return run(options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "Studio bridge: " << error.what() << '\n';
        return 1;
    }
}
