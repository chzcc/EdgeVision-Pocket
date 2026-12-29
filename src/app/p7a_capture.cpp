#include "media/x5_camera.hpp"
#include "quality/sharpness.hpp"

#include <charconv>
#include <chrono>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <sys/stat.h>

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using pocket::inference::yolo_height;
using pocket::inference::yolo_width;
using pocket::media::X5Camera;
using pocket::quality::SharpnessEvaluator;
using pocket::quality::SharpnessLabel;

constexpr int warmup_frames = 5;
constexpr unsigned acquire_timeout_ms = 2000;

struct Options {
    std::string_view distance;
    std::string_view label;
    int frames = 30;
    fs::path out;
};

Options parse_options(int argc, char** argv) {
    Options options;
    std::set<std::string_view> seen;
    for (int index = 1; index < argc; index += 2) {
        const std::string_view name = argv[index];
        if (name != "--distance" && name != "--label" && name != "--frames" && name != "--out") {
            throw std::invalid_argument("unknown option " + std::string(name));
        }
        if (!seen.insert(name).second) {
            throw std::invalid_argument("duplicate option " + std::string(name));
        }
        if (index + 1 >= argc || !*argv[index + 1] ||
            std::string_view(argv[index + 1]).substr(0, 2) == "--") {
            throw std::invalid_argument("missing value for " + std::string(name));
        }
        const std::string_view value = argv[index + 1];
        if (name == "--distance") {
            if (value != "0.5" && value != "1" && value != "2" && value != "3") {
                throw std::invalid_argument("--distance must be 0.5, 1, 2 or 3");
            }
            options.distance = value;
        } else if (name == "--label") {
            if (value != "sharp" && value != "blur" && value != "low_texture") {
                throw std::invalid_argument("--label must be sharp, blur or low_texture");
            }
            options.label = value;
        } else if (name == "--frames") {
            const auto* end = value.data() + value.size();
            const auto result = std::from_chars(value.data(), end, options.frames);
            if (result.ec != std::errc{} || result.ptr != end ||
                options.frames < 1 || options.frames > 300) {
                throw std::invalid_argument("--frames must be an integer in 1..300");
            }
        } else {
            options.out = value;
        }
    }
    if (options.distance.empty() || options.label.empty() || options.out.empty()) {
        throw std::invalid_argument("--distance, --label and --out are required");
    }
    return options;
}

std::ofstream output_file(const fs::path& path) {
    std::ofstream output;
    output.imbue(std::locale::classic());
    output.exceptions(std::ios::badbit | std::ios::failbit);
    output.open(path, std::ios::binary);
    output << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10);
    return output;
}

std::size_t fd_count() {
    std::size_t count = 0;
    for (auto it = fs::directory_iterator("/proc/self/fd"); it != fs::directory_iterator(); ++it) {
        ++count;
    }
    return count - 1;  // Exclude the directory iterator's own descriptor.
}

void save_sample(const fs::path& path, const pocket::inference::Nv12Plane& y) {
    auto sample = output_file(path);
    sample << "P5\n" << yolo_width << ' ' << yolo_height << "\n255\n";
    for (int row = 0; row < yolo_height; ++row) {
        sample.write(reinterpret_cast<const char*>(y.data + row * y.stride), yolo_width);
    }
    sample.close();
}

void capture_samples(const Options& options, X5Camera& camera, int& captured) {
    auto samples = output_file(options.out / "samples.csv.tmp");
    samples << "frame_id,pts_ns,distance_m,label,laplacian_var,tenengrad,low_texture,cpu_us\n";
    for (int index = -warmup_frames; index < options.frames; ++index) {
        {
            // Keep the configured second VSE output drained, as in vision_bench.
            const auto preview = camera.acquire(X5Camera::Stream::preview, acquire_timeout_ms);
            if (!preview) throw std::runtime_error("timed out acquiring preview frame");
        }
        const auto frame = camera.acquire(X5Camera::Stream::detection, acquire_timeout_ms);
        if (!frame) throw std::runtime_error("timed out acquiring detection frame");
        if (index < 0) continue;

        const auto y = frame.nv12().y;
        if (y.stride > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            throw std::runtime_error("Y plane stride exceeds evaluator range");
        }
        const auto begin = Clock::now();
        const auto metrics = SharpnessEvaluator::evaluate_y_plane(
            y.data, yolo_width, yolo_height, static_cast<int>(y.stride), {0, 0, yolo_width, yolo_height});
        const auto cpu_us = std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
        if (metrics.label == SharpnessLabel::InvalidRoi) {
            throw std::runtime_error("sharpness evaluator rejected detection frame");
        }
        if (index == 0) save_sample(options.out / "sample.pgm", y);
        // The lease exposes nanoseconds for the receive clock and raw ticks for the SDK clock.
        samples << frame.frame_id() << ',' << frame.received_ns() << ',' << options.distance << ','
                << options.label << ',' << metrics.laplacian_var << ',' << metrics.tenengrad_mean
                << ',' << (metrics.label == SharpnessLabel::LowTexture) << ',' << cpu_us << '\n';
        ++captured;
    }
    samples.close();
}

int capture(const Options& options) {
    if (!fs::create_directory(options.out)) {
        throw std::runtime_error("--out must be a new directory");
    }
    const auto fd_start = fd_count();
    pocket::media::X5FrameStats leases;
    int captured = 0;
    bool close_ok = false;
    std::exception_ptr failure;
    try {
        X5Camera camera((options.out / "lifecycle.csv").string(), {1920, 1080});
        try {
            capture_samples(options, camera, captured);
        } catch (...) {
            failure = std::current_exception();
        }
        leases = camera.stats();
        close_ok = camera.close(!failure);
    } catch (...) {
        if (!failure) failure = std::current_exception();
    }
    const auto fd_end = fd_count();
    const bool balanced = leases.borrowed == leases.returned && leases.outstanding == 0 &&
                          leases.duplicate_returns == 0;
    const bool passed = !failure && close_ok && balanced && fd_start == fd_end;
    auto summary = output_file(options.out / "summary.json");
    summary << "{\n  \"requested_frames\":" << options.frames << ",\n  \"captured_frames\":" << captured
            << ",\n  \"borrowed\":" << leases.borrowed << ",\n  \"returned\":" << leases.returned
            << ",\n  \"outstanding\":" << leases.outstanding
            << ",\n  \"duplicate_returns\":" << leases.duplicate_returns
            << ",\n  \"leases_balanced\":" << balanced << ",\n  \"fd_start\":" << fd_start
            << ",\n  \"fd_end\":" << fd_end << ",\n  \"passed\":" << passed << "\n}\n";
    summary.close();
    if (failure) std::rethrow_exception(failure);
    if (!passed) throw std::runtime_error("camera close, lease balance or descriptor count check failed");
    fs::rename(options.out / "samples.csv.tmp", options.out / "samples.csv");
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    umask(077);
    try {
        return capture(parse_options(argc, argv));
    } catch (const std::invalid_argument& error) {
        std::cerr << "pocket_p7a_capture: " << error.what() << '\n'
                  << "Usage: pocket_p7a_capture --distance <0.5|1|2|3> "
                     "--label <sharp|blur|low_texture> [--frames <1..300>] --out <new_dir>\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "pocket_p7a_capture: " << error.what() << '\n';
        return 1;
    }
}
