#include "calibration/camera_model.hpp"
#include "common/frame_pool.hpp"
#include "common/latest_slot.hpp"
#include "composition/framing_anchor.hpp"
#include "control/visual_servo.hpp"
#include "inference/bpu_yolo.hpp"
#include "media/x5_camera.hpp"
#include "quality/sharpness.hpp"
#include "record/vpu_recorder.hpp"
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
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <jpeglib.h>
#include <poll.h>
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
constexpr std::uint64_t jpeg_publish_ns = 100'000'000;
constexpr std::uint64_t telemetry_heartbeat_ns = 50'000'000;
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
    config.max_rate_ddeg_s = 60;
    config.expected_calibration_id = calibration_id;
    return config;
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
    std::string model = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                        "yolo11n_detect_bayese_640x640_nv12.bin";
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
        } else if ((name == "--runtime-dir" || name == "--record-dir" || name == "--model") && i + 1 < argc) {
            const std::string value = argv[++i];
            if (value.empty()) throw std::invalid_argument("empty option value");
            if (name == "--runtime-dir") result.runtime = value;
            else if (name == "--record-dir") result.records = value;
            else result.model = value;
        } else {
            throw std::invalid_argument("usage: pocket_studio_bridge --runtime-dir DIR --record-dir DIR "
                                        "[--model FILE] [--no-bpu] [--write-nv12]");
        }
    }
    if (result.runtime.empty() || result.records.empty()) {
        throw std::invalid_argument("--runtime-dir and --record-dir are required");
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

class Capture {
public:
    Capture(X5Camera& camera, record::VpuRecorder& recorder)
        : camera_(camera), recorder_(recorder), worker_([this] { run(); }) {}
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
                }
                FramePtr preview;
                std::uint64_t gen = 0;
                {
                    const auto lease = camera_.acquire(X5Camera::Stream::preview, 40);
                    gen = recording_gen_.load(std::memory_order_relaxed);
                    if (lease && gen != 0) {
                        preview = copy_frame(record_pool_, lease, record::record_width, record::record_height);
                    }
                }
                if (preview) {
                    std::lock_guard<std::mutex> lock(record_mutex_);
                    if (recording_gen_.load(std::memory_order_relaxed) == gen) recorder_.offer(preview);
                }
                std::lock_guard<std::mutex> lock(status_mutex_);
                status_ = {camera_.stats(), captured};
            }
        } catch (const std::exception& error) {
            std::cerr << "Studio capture: " << error.what() << '\n';
            failed.store(true);
        }
    }

    X5Camera& camera_;
    record::VpuRecorder& recorder_;
    common::FramePool detection_pool_{4, inference::yolo_frame_bytes};
    common::FramePool record_pool_{6, record::record_bytes};
    std::atomic<bool> stopping_{false};
    std::atomic<std::uint64_t> recording_gen_{0};
    std::uint64_t next_gen_{0};
    std::mutex record_mutex_;
    mutable std::mutex status_mutex_;
    CaptureStatus status_{};
    std::thread worker_;
};

void publish_nv12(const fs::path& directory, const std::vector<std::uint8_t>& pixels) {
    const auto tmp = directory / "live.nv12.tmp";
    std::ofstream file(tmp, std::ios::binary | std::ios::trunc);
    file.write(reinterpret_cast<const char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
    file.close();
    if (!file) throw std::runtime_error("cannot write Studio NV12 preview");
    fs::rename(tmp, directory / "live.nv12");
}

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
        : tmp_(directory / "live.jpg.tmp"), destination_(directory / "live.jpg") {
        initialize();
    }
    ~JpegPublisher() { jpeg_destroy_compress(&encoder_); }
    JpegPublisher(const JpegPublisher&) = delete;
    JpegPublisher& operator=(const JpegPublisher&) = delete;

    void publish(const std::vector<std::uint8_t>& pixels) {
        if (!encoder_.mem) initialize();
        std::unique_ptr<std::FILE, decltype(&std::fclose)> file(std::fopen(tmp_.c_str(), "wb"), &std::fclose);
        if (!file) throw std::runtime_error("cannot open Studio JPEG preview");
        encode(file.get(), pixels);
        if (std::fclose(file.release()) != 0) throw std::runtime_error("cannot close Studio JPEG preview");
        fs::rename(tmp_, destination_);
    }

private:
    void encode(std::FILE* file, const std::vector<std::uint8_t>& pixels) {
        // The caller owns the file. A libjpeg jump skips only trivial scanline locals.
        if (setjmp(error_.recovery) != 0) {
            reset();
            throw std::runtime_error("cannot encode Studio JPEG preview");
        }
        jpeg_stdio_dest(&encoder_, file);
        jpeg_start_compress(&encoder_, TRUE);
        while (encoder_.next_scanline < encoder_.image_height) {
            const auto y = encoder_.next_scanline;
            const auto* luma = pixels.data() + y * width;
            const auto* chroma = pixels.data() + width * height + y / 2 * width;
            for (int x = 0; x < width; x += 2) {
                const auto u = chroma[x];
                const auto v = chroma[x + 1];
                row_[3 * x] = luma[x];
                row_[3 * x + 1] = u;
                row_[3 * x + 2] = v;
                row_[3 * x + 3] = luma[x + 1];
                row_[3 * x + 4] = u;
                row_[3 * x + 5] = v;
            }
            JSAMPROW scanline = row_.data();
            jpeg_write_scanlines(&encoder_, &scanline, 1);
        }
        jpeg_finish_compress(&encoder_);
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
    }

    void reset() noexcept {
        jpeg_destroy_compress(&encoder_);
        encoder_ = {};
    }

    const fs::path tmp_, destination_;
    jpeg_compress_struct encoder_{};
    JpegError error_{};
    std::array<JSAMPLE, width * 3> row_{};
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
        if (key == "cmd") {
            if (input.peek() != '"' || !(input >> std::quoted(value))) return {};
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

float coordinate(const std::string& text, int size) {
    std::size_t end = 0;
    const double value = std::stod(text, &end);
    if (end != text.size() || !std::isfinite(value) || value < 0 || value > 1) {
        throw std::invalid_argument("expected a normalized coordinate");
    }
    return static_cast<float>(value * size);
}

std::string json_string(const std::string& text) {
    std::ostringstream result;
    result << '"';
    for (const unsigned char ch : text) {
        if (ch == '\\' || ch == '"') result << '\\' << ch;
        else if (ch < 32 || ch >= 127) result << "\\u00" << std::hex << std::setw(2) << std::setfill('0') << int(ch);
        else result << ch;
    }
    result << '"';
    return result.str();
}

class Studio {
public:
    Studio(const Options& opts, Capture& capture, record::VpuRecorder& recorder,
           inference::BpuYoloDetector* detector)
        : opts_(opts), capture_(capture), recorder_(recorder), detector_(detector), jpeg_(opts.runtime) {
        selector_.reset_session(session_);
    }

    bool process(FramePtr frame) {
        const bool had_subject = selector_.current_observation().has_value();
        frame_ = std::move(frame);
        if (detector_) {
            if (!inference::rotate_nv12_180(frame_->nv12.data(), upright_.data(), width, height)) {
                throw std::runtime_error("invalid Studio NV12 rotation");
            }
            auto result = detector_->detect(inference::packed_yolo_frame(upright_.data(), upright_.size()));
            infer_ms_ = result.infer_ms;
            auto& detections = result.detections;
            detections.erase(std::remove_if(detections.begin(), detections.end(), [](const auto& d) {
                return d.class_id != 0;
            }), detections.end());
            inference::rotate_detections_180(detections);
            tracks_ = tracker_.update(detections, frame_->pts_ns);
        }
        update_subject();
        return had_subject && !selector_.current_observation();
    }

    void command(const std::string& line) {
        std::uint64_t id = 0;
        try {
            const auto fields = parse(line);
            if (fields.count("id")) id = integer(fields.at("id"));
            const auto& cmd = fields.at("cmd");
            if (cmd == "quit") quitting = true;
            else if (cmd == "cancel") cancel();
            else if (cmd == "select") select_subject(fields);
            else if (cmd == "record_start") start_recording();
            else if (cmd == "record_stop") stop_recording();
            else throw std::invalid_argument("unknown media command");
            std::cout << "{\"type\":\"ack\",\"id\":" << id << ",\"ok\":true,\"recording\":"
                      << recording_ << ",\"encoded\":" << record_stats_.encoded << ",\"subject_epoch\":"
                      << selector_.epoch() << ",\"subject_id\":";
            subject_json(std::cout);
            std::cout << "}\n" << std::flush;
        } catch (const std::exception& error) {
            const char* message = "invalid media command";
            if (dynamic_cast<const std::runtime_error*>(&error)) message = error.what();
            std::cout << "{\"type\":\"ack\",\"id\":" << id << ",\"ok\":false,\"error\":"
                      << json_string(message) << "}\n" << std::flush;
        }
    }

    void telemetry(std::uint64_t now, const CaptureStatus& status, bool final = false,
                   bool force_publish = false) {
        const bool fresh = !final && frame_ && now - frame_->pts_ns <= fresh_ns;
        if (!fresh) cancel();
        const bool should_publish = fresh && frame_->pts_ns != published_ && (force_publish || now >= next_publish_ns_);
        const bool first_publish = should_publish && published_ == 0;
        if (should_publish) {
            quality::Rect roi{0, 0, width, height};
            if (const auto subject = selector_.current_observation()) {
                const auto& box = subject->box;
                const auto x = static_cast<int>(box.x1);
                const auto y = static_cast<int>(box.y1);
                roi = {x, y, static_cast<int>(box.x2) - x, static_cast<int>(box.y2) - y};
            }
            sharpness_ = quality::SharpnessEvaluator::evaluate_y_plane(frame_->nv12.data(), width, height, width, roi);
            if (first_publish) {
                if (opts_.write_nv12) publish_nv12(opts_.runtime, frame_->nv12);
                jpeg_.publish(frame_->nv12);
                published_ = frame_->pts_ns;
                next_publish_ns_ = now + jpeg_publish_ns;
            }
        }
        const auto elapsed = now - previous_ns_;
        if (elapsed >= 1'000'000'000) {
            fps_ = (status.frames - previous_frames_) * 1e9 / elapsed;
            previous_frames_ = status.frames;
            previous_ns_ = now;
        }
        const auto& lease = status.leases;
        std::ostringstream out;
        out << std::boolalpha << "{\"type\":\"telemetry\",\"camera\":{\"width\":" << width
            << ",\"height\":" << height << ",\"fresh\":" << fresh << ",\"capture_fps\":" << fps_
            << ",\"frame_id\":" << (frame_ ? frame_->id : 0) << ",\"frame_pts_ns\":"
            << (frame_ ? frame_->pts_ns : 0) << ",\"borrowed\":" << lease.borrowed
            << ",\"returned\":" << lease.returned << ",\"outstanding\":" << lease.outstanding
            << ",\"duplicate_returns\":" << lease.duplicate_returns << "},\"bpu\":{\"enabled\":"
            << (detector_ != nullptr) << ",\"bpu_ms\":" << infer_ms_ << "},\"tracks\":[";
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
        out << ",\"framing\":{\"reference_y\":0.35,\"anchor\":";
        if (anchor_result_.valid) out << '[' << anchor_result_.anchor_px.x / width << ',' << anchor_result_.anchor_px.y / height << ']';
        else out << "null";
        out << ",\"source\":\"bbox_baseline\"},\"servo\":{\"status\":\"" << servo_status_
            << "\",\"calibration_id\":\"" << calibration_id << "\",\"nominal\":true"
            << ",\"yaw_err_deg\":" << servo_output_.yaw_err_deg
            << ",\"pitch_err_deg\":" << servo_output_.pitch_err_deg
            << ",\"planned_yaw_dps\":" << servo_output_.rates.yaw / 10.0
            << ",\"planned_pitch_dps\":" << servo_output_.rates.pitch / 10.0
            << "},\"sharpness\":{\"laplacian_var\":" << sharpness_.laplacian_var
            << ",\"tenengrad_mean\":" << sharpness_.tenengrad_mean << ",\"contrast_std\":" << sharpness_.contrast_std
            << ",\"label\":" << json_string(sharpness_label()) << "},\"record\":{\"active\":" << recording_
            << ",\"encoded\":" << record_stats_.encoded << ",\"error\":" << json_string(record_stats_.error) << "}}\n";
        std::cout << out.str() << std::flush;
        if (should_publish && !first_publish) {
            if (opts_.write_nv12) publish_nv12(opts_.runtime, frame_->nv12);
            jpeg_.publish(frame_->nv12);
            published_ = frame_->pts_ns;
            next_publish_ns_ = now + jpeg_publish_ns;
        }
    }

    void stop_recording() {
        if (!recording_) return;
        capture_.set_recording(false);
        recording_ = false;
        record_stats_ = recorder_.stop();
        if (!record_stats_.error.empty()) throw std::runtime_error("VPU recording failed");
    }

    bool quitting = false;

private:
    void subject_json(std::ostream& out) const {
        const auto observation = selector_.current_observation();
        if (observation) out << observation->track_id;
        else out << "null";
    }

    void update_subject() {
        const auto now = now_ns();
        const auto update = selector_.update(session_, selector_.epoch(), frame_->pts_ns, now, tracks_);
        if (update.observation) {
            anchor_result_ = anchor_.update({}, update.observation->box, frame_->pts_ns);
        } else {
            anchor_.reset();
            anchor_result_ = {};
        }
        if (anchor_result_.valid) {
            const auto point = anchor_result_.anchor_px;
            // Tracking uses raw ISP coordinates. Plan in the upright preview coordinates.
            servo_output_ = servo_.compute(camera_model_, {width - point.x, height - point.y},
                                           {320.0, 126.0}, frame_->pts_ns, now, 0.0, 1.0f);
            servo_status_ = servo_status(servo_output_.status);
        } else {
            reset_servo();
        }
    }

    void reset_servo() {
        servo_.reset();
        servo_output_ = {};
        servo_status_ = "idle";
    }

    void cancel() {
        selector_.cancel();
        anchor_.reset();
        anchor_result_ = {};
        reset_servo();
    }

    void select_subject(const Fields& fields) {
        cancel();
        const auto now = now_ns();
        if (!frame_ || now - frame_->pts_ns > fresh_ns) throw std::runtime_error("no fresh camera frame");
        constexpr tracking::FrameTransform transform{width, height, width, height};
        tracking::SelectResult result{};
        if (fields.count("track_id")) {
            const auto id = integer(fields.at("track_id"));
            const auto found = std::find_if(tracks_.begin(), tracks_.end(), [id](const auto& t) { return t.track_id == id; });
            if (found == tracks_.end()) throw std::runtime_error("target is no longer visible");
            result = selector_.select({(found->x1 + found->x2) / 2, (found->y1 + found->y2) / 2},
                                      transform, {*found}, frame_->pts_ns - 1);
        } else {
            result = selector_.select({coordinate(fields.at("x"), width), coordinate(fields.at("y"), height)},
                                      transform, tracks_, frame_->pts_ns - 1);
        }
        if (result.status == tracking::SelectStatus::Selected) update_subject();
        if (!selector_.current_observation()) throw std::runtime_error("no unique visible subject");
    }

    void start_recording() {
        if (recording_) return;
        if (!frame_ || now_ns() - frame_->pts_ns > fresh_ns) throw std::runtime_error("no fresh camera frame");
        const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
        const auto stem = opts_.records / ("studio-" + std::to_string(stamp) + "-" + std::to_string(getpid()));
        recorder_.start(stem, {});
        recording_ = true;
        record_stats_ = {};
        capture_.set_recording(true);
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
    JpegPublisher jpeg_;
    tracking::ByteTracker tracker_;
    tracking::SubjectSelector selector_;
    composition::FramingAnchor anchor_{{composition::AnchorMode::BboxBaseline}};
    composition::AnchorResult anchor_result_{};
    // A3/P1-C raw background shifts right/up for positive yaw/pitch, respectively.
    const calibration::CameraModel camera_model_{
        {width, height, nominal_focal_px, nominal_focal_px, 320.0, 180.0, {}, calibration_id}, {1, -1}};
    control::VisualServo servo_{servo_config()};
    control::ServoOutput servo_output_{};
    const char* servo_status_ = "idle";
    quality::SharpnessMetrics sharpness_{};
    std::vector<tracking::TrackedObject> tracks_;
    std::array<std::uint8_t, inference::yolo_frame_bytes> upright_{};
    FramePtr frame_;
    record::VpuStats record_stats_{};
    bool recording_ = false;
    double infer_ms_ = 0;
    double fps_ = 0;
    std::uint64_t previous_ns_ = now_ns();
    std::uint64_t previous_frames_ = 0;
    std::uint64_t published_ = 0;
    std::uint64_t next_publish_ns_ = 0;
    static constexpr std::uint64_t session_ = 1;
};

void command_input(Studio& studio, std::string& pending, int timeout_ms) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const auto ready = poll(&input, 1, timeout_ms);
    if (ready < 0 && errno != EINTR) throw std::runtime_error("Studio command poll failed");
    if (ready <= 0) return;
    if (!(input.revents & (POLLIN | POLLHUP))) throw std::runtime_error("Studio command pipe failed");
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
    if (opts.bpu) detector = std::make_unique<inference::BpuYoloDetector>(opts.model);
    bool ok = true;
    {
        record::VpuRecorder recorder;
        Capture capture(camera, recorder);
        Studio studio(opts, capture, recorder, detector.get());
        std::cout << std::boolalpha;
        std::uint64_t due = 0;
        std::string pending;
        try {
            while (!interrupted.load(std::memory_order_relaxed) && !studio.quitting && !capture.failed.load() && std::cout) {
                bool processed_frame = false;
                bool subject_lost = false;
                if (auto frame = capture.frames.try_take()) {
                    subject_lost = studio.process(std::move(*frame));
                    processed_frame = true;
                }
                command_input(studio, pending, processed_frame ? 0 : 10);
                if (studio.quitting) break;
                const auto now = now_ns();
                if (processed_frame || subject_lost || now >= due) {
                    studio.telemetry(now, capture.status(), false, subject_lost);
                    due = now + telemetry_heartbeat_ns;
                }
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
        const auto stats = camera.stats();
        studio.telemetry(now_ns(), {stats, capture.status().frames}, true);
        ok = ok && std::cout && !capture.failed.load() && stats.borrowed == stats.returned
             && stats.outstanding == 0 && stats.duplicate_returns == 0;
    }
    detector.reset();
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
