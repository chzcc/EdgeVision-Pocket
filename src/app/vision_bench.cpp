#include "common/frame_pool.hpp"
#include "common/latest_slot.hpp"
#include "inference/bpu_yolo.hpp"
#include "media/x5_camera.hpp"
#include "tracking/byte_tracker.hpp"

#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using pocket::inference::BpuYoloDetector;
using pocket::inference::packed_yolo_frame;
using pocket::inference::rotate_detections_180;
using pocket::inference::yolo_frame_bytes;
using pocket::inference::yolo_height;
using pocket::inference::yolo_width;
using pocket::media::X5Camera;
using pocket::tracking::Detection;

constexpr char model_path[] = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                              "yolo11n_detect_bayese_640x640_nv12.bin";
constexpr int parity_count = 30;
constexpr char parity_reference[] = R"PY(
import pathlib
import runpy
import sys

import numpy

if numpy.__version__ != '1.26.4':
    raise SystemExit(f'Expected NumPy 1.26.4, found {numpy.__version__}')
reference, samples, report, count = sys.argv[1:]
detector = runpy.run_path(reference)['PersonDetector']()
with pathlib.Path(report).open('x') as output:
    for index in range(int(count)):
        payload = (pathlib.Path(samples) / f'{index:02}.nv12').read_bytes()
        persons = detector.detect_nv12(payload)['persons']
        print(index, len(persons), file=output)
        for person in persons:
            print(*person['xyxy'], person['score'], file=output)
print(f'Python reference: NumPy {numpy.__version__}, {count} frames', flush=True)
)PY";

using PackedFrame = std::array<std::uint8_t, yolo_frame_bytes>;
static_assert(std::atomic<bool>::is_always_lock_free, "signal flag needs lock-free atomics");
std::atomic<bool> interrupted{false};

void signal_handler(int) { interrupted.store(true, std::memory_order_relaxed); }

void install_signals() {
    struct sigaction action{};
    action.sa_handler = signal_handler;
    if (sigemptyset(&action.sa_mask) || sigaction(SIGINT, &action, nullptr) ||
        sigaction(SIGTERM, &action, nullptr)) {
        throw std::runtime_error("cannot install signal handlers");
    }
}

double ms(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

std::ofstream output_file(const fs::path& path, std::ios::openmode flags = std::ios::out) {
    std::ofstream file(path, flags);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::setprecision(9);
    return file;
}

std::size_t fd_count() {
    // Linux directory iteration adds one descriptor for /proc/self/fd.
    std::size_t count = 0;
    for (const auto& entry : fs::directory_iterator("/proc/self/fd")) {
        static_cast<void>(entry);
        ++count;
    }
    return count - 1;
}

std::vector<std::string> fd_targets() {
    std::vector<std::string> targets;
    const auto scan_fd = "/proc/" + std::to_string(getpid()) + "/fd";
    for (const auto& entry : fs::directory_iterator("/proc/self/fd")) {
        std::error_code error;
        const auto target = fs::read_symlink(entry.path(), error).string();
        if (error == std::errc::no_such_file_or_directory) continue;
        if (error) throw fs::filesystem_error("read descriptor target", entry.path(), error);
        if (target != scan_fd) targets.push_back(target);
    }
    std::sort(targets.begin(), targets.end());
    return targets;
}

void log_fd_targets(std::ostream& output, const char* phase, const std::vector<std::string>& targets) {
    for (const auto& target : targets) output << phase << '\t' << target << '\n';
}

struct Usage {
    double cpu_seconds;
    double rss_mb;
    double peak_rss_mb;
};

Usage usage() {
    rusage value{};
    if (getrusage(RUSAGE_SELF, &value) != 0) throw std::runtime_error("getrusage failed");
    const auto seconds = [](timeval t) { return t.tv_sec + t.tv_usec / 1e6; };
    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line)) {
        if (line.compare(0, 6, "VmRSS:") == 0) {
            return {seconds(value.ru_utime) + seconds(value.ru_stime),
                    std::stoul(line.substr(6)) / 1024.0, value.ru_maxrss / 1024.0};
        }
    }
    throw std::runtime_error("VmRSS unavailable");
}

struct Frame {
    pocket::record::FramePtr pixels;
    std::uint32_t id = 0;
    std::uint64_t timestamp = 0;
    std::uint64_t receive_ns = 0;
    Clock::time_point capture_start;
    double capture_ms = 0;
};

void pack(const X5Camera::FrameLease& lease, std::uint8_t* destination) {
    const auto view = lease.nv12();
    constexpr auto area = static_cast<std::size_t>(yolo_width) * yolo_height;
    if (view.y.stride == yolo_width && view.uv.stride == yolo_width &&
        view.y.size >= yolo_frame_bytes && view.uv.data == view.y.data + area) {
        std::memcpy(destination, view.y.data, yolo_frame_bytes);
        return;
    }
    const auto copy_plane = [](pocket::inference::Nv12Plane plane, int rows, std::uint8_t* out) {
        if (plane.stride == yolo_width) {
            std::memcpy(out, plane.data, rows * yolo_width);
        } else {
            for (int row = 0; row < rows; ++row) {
                std::memcpy(out + row * yolo_width, plane.data + row * plane.stride, yolo_width);
            }
        }
    };
    copy_plane(view.y, yolo_height, destination);
    copy_plane(view.uv, yolo_height / 2, destination + area);
}

using Slot = pocket::common::LatestSlot<Frame>;

void capture(X5Camera& camera, Slot& slot, Clock::time_point deadline) {
    pocket::common::FramePool pool{4, yolo_frame_bytes};
    auto last_detection = Clock::now();
    auto last_preview = last_detection;
    while (!interrupted.load(std::memory_order_relaxed) && Clock::now() < deadline) {
        Frame frame;
        frame.capture_start = Clock::now();
        {
            auto lease = camera.acquire(X5Camera::Stream::detection, 40);
            if (lease) {
                last_detection = Clock::now();
                frame.id = lease.frame_id();
                frame.timestamp = lease.source_timestamp();
                frame.receive_ns = lease.received_ns();
                // Return SDK buffers on the capture thread before publishing the bounded copy.
                frame.pixels = pool.acquire(frame.id, frame.receive_ns, [&](std::uint8_t* destination) {
                    pack(lease, destination);
                });
            }
        }
        frame.capture_ms = ms(frame.capture_start, Clock::now());
        if (frame.pixels && !slot.publish(std::move(frame))) break;
        {
            auto preview = camera.acquire(X5Camera::Stream::preview, 40);
            if (preview) last_preview = Clock::now();
        }
        const auto now = Clock::now();
        if (now - last_detection > std::chrono::seconds(2) ||
            now - last_preview > std::chrono::seconds(2)) {
            throw std::runtime_error("VSE stream stalled for 2 seconds");
        }
    }
}

double quantile(const std::vector<double>& sorted, double probability) {
    if (sorted.empty()) return 0;
    const double index = (sorted.size() - 1) * probability;
    const auto base = static_cast<std::size_t>(index);
    if (base + 1 == sorted.size()) return sorted.back();
    return sorted[base] + (index - base) * (sorted[base + 1] - sorted[base]);
}

void statistics(std::ostream& output, std::vector<double> values) {
    std::sort(values.begin(), values.end());
    output << "{\"p50\":" << quantile(values, 0.50) << ",\"p95\":" << quantile(values, 0.95)
           << ",\"p99\":" << quantile(values, 0.99) << ",\"max\":"
           << (values.empty() ? 0 : values.back()) << '}';
}

void box_json(std::ostream& output, const Detection& box) {
    output << "{\"class_id\":" << box.class_id << ",\"xyxy\":[" << box.x1 << ',' << box.y1
           << ',' << box.x2 << ',' << box.y2 << "],\"score\":" << box.score << '}';
}

template<class Range, class Write>
void json_array(std::ostream& output, const Range& values, Write write) {
    output << '[';
    bool first = true;
    for (const auto& value : values) {
        if (!first) output << ',';
        first = false;
        write(output, value);
    }
    output << ']';
}

void write_frame(std::ostream& output, std::uint64_t sequence, const Frame& frame,
                 const std::vector<Detection>& boxes,
                 const std::vector<pocket::tracking::TrackedObject>& tracks) {
    output << "{\"sequence\":" << sequence << ",\"frame_id\":" << frame.id << ",\"timestamp_raw\":"
           << frame.timestamp << ",\"received_ns\":" << frame.receive_ns << ",\"detections\":";
    json_array(output, boxes, box_json);
    output << ",\"tracks\":";
    json_array(output, tracks, [](std::ostream& stream, const auto& track) {
        stream << "{\"id\":" << track.track_id << ",\"xyxy\":[" << track.x1 << ',' << track.y1
               << ',' << track.x2 << ',' << track.y2 << "],\"score\":" << track.score << '}';
    });
    output << "}\n";
}

void save_nv12(const fs::path& path, const std::vector<std::uint8_t>& frame) {
    auto file = output_file(path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(frame.data()), frame.size());
    file.close();
}

std::string sample_name(int index) {
    return (index < 10 ? "0" : "") + std::to_string(index) + ".nv12";
}

int live(int seconds, const fs::path& directory, bool parity_samples, bool rotate) {
    install_signals();
    const auto initial_fds = fd_targets();
    Slot slot;
    constexpr std::array<const char*, 6> stage_names{
        "capture", "letterbox", "infer", "postprocess", "track", "total"};
    std::array<std::vector<double>, stage_names.size()> timings;
    std::uint64_t frames = 0;
    int samples = 0;
    pocket::media::X5FrameStats leases;
    bool run_ok = false;
    double elapsed = 0;
    double cpu_percent = 0;
    Usage end_usage{};
    std::size_t steady_fds = 0, final_steady_fds = 0;
    std::vector<std::string> warmed_fds, after_camera_fds;
    std::exception_ptr failure;
    {
        BpuYoloDetector detector(model_path);
        PackedFrame warmup{};
        detector.detect(packed_yolo_frame(warmup.data(), warmup.size()));
        warmed_fds = fd_targets();
        X5Camera camera((directory / "lifecycle.csv").string());
        auto events = output_file(directory / "detections.jsonl");
        const auto samples_dir = directory / "parity_inputs";
        if (parity_samples && !fs::create_directory(samples_dir)) {
            throw std::runtime_error("parity_inputs directory already exists");
        }
        steady_fds = fd_count();
        const auto begin = Clock::now();
        const auto deadline = begin + std::chrono::seconds(seconds);
        const auto begin_usage = usage();
        const auto sample_step = std::chrono::milliseconds(seconds * 1000 / parity_count);
        auto next_sample = begin;
        std::exception_ptr capture_error;
        std::thread capture_thread([&] {
            try {
                capture(camera, slot, deadline);
            } catch (...) {
                capture_error = std::current_exception();
            }
            slot.stop();
        });
        Frame frame;
        try {
            pocket::tracking::ByteTracker tracker;
            while (slot.take(frame)) {
                const auto& bytes = frame.pixels->nv12;
                const auto view = packed_yolo_frame(bytes.data(), bytes.size());
                auto result = detector.detect(view);
                const auto track_start = Clock::now();
                if (rotate) rotate_detections_180(result.detections);
                const auto tracks = tracker.update(result.detections, frame.receive_ns);
                const auto tracked = Clock::now();
                const std::array<double, stage_names.size()> frame_ms{
                    frame.capture_ms, result.letterbox_ms, result.infer_ms, result.postprocess_ms,
                    ms(track_start, tracked), ms(frame.capture_start, tracked)};
                for (std::size_t stage = 0; stage < frame_ms.size(); ++stage) {
                    timings[stage].push_back(frame_ms[stage]);
                }
                write_frame(events, ++frames, frame, result.detections, tracks);
                if (frames == 1) save_nv12(directory / "first.nv12", bytes);
                if (parity_samples && samples < parity_count && Clock::now() >= next_sample) {
                    save_nv12(samples_dir / sample_name(samples++), bytes);
                    next_sample += sample_step;
                }
            }
            if (frame.pixels) save_nv12(directory / "last.nv12", frame.pixels->nv12);
            events.flush();
        } catch (...) {
            failure = std::current_exception();
            slot.stop();
        }
        capture_thread.join();
        if (!failure) failure = capture_error;
        elapsed = ms(begin, Clock::now()) / 1000;
        end_usage = usage();
        cpu_percent = (end_usage.cpu_seconds - begin_usage.cpu_seconds) * 100 / elapsed;
        final_steady_fds = fd_count();
        leases = camera.stats();
        run_ok = camera.close(!failure && frames > 0 && steady_fds == final_steady_fds);
        events.close();
        after_camera_fds = fd_targets();
    }
    const auto final_fds = fd_targets();
    const double fps = frames / elapsed;
    const bool completed = elapsed >= seconds && !interrupted.load(std::memory_order_relaxed);
    const bool passed = run_ok &&
                        (!completed || (fps >= 25 && (!parity_samples || samples == parity_count)));
    auto descriptors = output_file(directory / "fd_targets.tsv");
    descriptors << "phase\ttarget\n";
    log_fd_targets(descriptors, "initial", initial_fds);
    log_fd_targets(descriptors, "bpu_warmed", warmed_fds);
    log_fd_targets(descriptors, "camera_closed", after_camera_fds);
    log_fd_targets(descriptors, "final", final_fds);
    descriptors.close();
    auto report = output_file(directory / "summary.json");
    report << "{\n  \"requested_seconds\":" << seconds << ",\"elapsed_seconds\":" << elapsed
           << ",\"completed\":" << (completed ? "true" : "false")
           << ",\"interrupted\":" << (interrupted.load(std::memory_order_relaxed) ? "true" : "false")
           << ",\"frames\":" << frames << ",\"fps\":" << fps << ",\"cpu_percent\":" << cpu_percent
           << ",\"rss_mb\":" << end_usage.rss_mb << ",\"peak_rss_mb\":" << end_usage.peak_rss_mb
           << ",\"detection_rotation_degrees\":" << (rotate ? 180 : 0)
           << ",\"parity_samples\":" << samples
           << ",\"published\":" << slot.published_count() << ",\"superseded\":" << slot.superseded_count()
           << ",\n  \"fd\":{\"initial\":" << initial_fds.size() << ",\"steady_start\":" << steady_fds
           << ",\"steady_end\":" << final_steady_fds << ",\"final\":" << final_fds.size() << "},"
           << "\n  \"lease\":{\"borrowed\":" << leases.borrowed << ",\"returned\":" << leases.returned
           << ",\"outstanding\":" << leases.outstanding << ",\"duplicate_returns\":"
           << leases.duplicate_returns << ",\"max_held\":" << leases.max_held
           << ",\"get_errors\":" << leases.get_errors << "},\n  \"stage_ms\":{";
    for (std::size_t stage = 0; stage < stage_names.size(); ++stage) {
        report << (stage == 0 ? "" : ",") << "\n    \"" << stage_names[stage] << "\":";
        statistics(report, std::move(timings[stage]));
    }
    report << "\n  },\"exit_rc\":" << (passed ? 0 : 1) << "\n}\n";
    report.close();
    if (failure) std::rethrow_exception(failure);
    std::cout << "live frames=" << frames << " fps=" << fps << " fd=" << steady_fds
              << "->" << final_steady_fds << " leases=" << leases.borrowed << '/' << leases.returned
              << " samples=" << samples << '\n';
    return passed ? 0 : 1;
}

void run_reference(const fs::path& reference, const fs::path& samples, const fs::path& output) {
    const auto count = std::to_string(parity_count);
    const pid_t child = fork();
    if (child < 0) throw std::runtime_error("fork Python reference failed");
    if (child == 0) {
        execl("/usr/bin/python3", "python3", "-B", "-s", "-c", parity_reference, reference.c_str(),
              samples.c_str(), output.c_str(), count.c_str(), static_cast<char*>(nullptr));
        _exit(127);
    }
    int status = 0;
    pid_t waited;
    do {
        waited = waitpid(child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited != child || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        throw std::runtime_error("Python reference failed (wait status " + std::to_string(status) + ")");
    }
}

double iou(const Detection& a, const Detection& b) {
    const double width = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
    const double height = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
    if (width <= 0 || height <= 0) return 0;
    const double intersect = width * height;
    return intersect / ((a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - intersect);
}

struct Match {
    std::size_t cpp_index, python_index;
    double iou, score_difference;
};

std::vector<Match> match(const std::vector<Detection>& cpp, const std::vector<Detection>& python) {
    std::vector<Match> candidates;
    for (std::size_t a = 0; a < cpp.size(); ++a) {
        for (std::size_t b = 0; b < python.size(); ++b) {
            const double overlap = iou(cpp[a], python[b]);
            // Equal zero-area boxes can survive the reference's post-NMS clipping.
            const bool identical = cpp[a].x1 == python[b].x1 && cpp[a].y1 == python[b].y1 &&
                                   cpp[a].x2 == python[b].x2 && cpp[a].y2 == python[b].y2;
            if (overlap >= 0.5 || identical) {
                candidates.push_back({a, b, identical ? 1.0 : overlap,
                                      std::abs(cpp[a].score - python[b].score)});
            }
        }
    }
    std::stable_sort(candidates.begin(), candidates.end(), [](const Match& a, const Match& b) {
        if (a.iou != b.iou) return a.iou > b.iou;
        return a.score_difference < b.score_difference;
    });
    std::vector<bool> used_cpp(cpp.size()), used_python(python.size());
    std::vector<Match> pairs;
    for (const auto& pair : candidates) {
        if (used_cpp[pair.cpp_index] || used_python[pair.python_index]) continue;
        used_cpp[pair.cpp_index] = true;
        used_python[pair.python_index] = true;
        pairs.push_back(pair);
    }
    return pairs;
}

int parity(const fs::path& samples, const fs::path& directory, const fs::path& reference) {
    const auto reference_output = directory / "python_reference.tsv";
    run_reference(reference, samples, reference_output);
    std::ifstream python(reference_output);
    auto report = output_file(directory / "parity.json");
    BpuYoloDetector detector(model_path);
    std::size_t unmatched = 0, cpp_total = 0, python_total = 0;
    std::vector<double> overlaps;
    double max_difference = 0;
    report << "{\n  \"images\":[";
    for (int index = 0; index < parity_count; ++index) {
        const auto name = sample_name(index);
        PackedFrame frame;
        std::ifstream input(samples / name, std::ios::binary);
        if (!input.read(reinterpret_cast<char*>(frame.data()), frame.size()) ||
            input.peek() != std::char_traits<char>::eof()) {
            throw std::runtime_error("invalid parity input " + name);
        }
        const auto cpp = detector.detect(packed_yolo_frame(frame.data(), frame.size())).detections;
        int reference_index = -1;
        int count = -1;
        if (!(python >> reference_index >> count) || reference_index != index || count < 0 || count > 8400) {
            throw std::runtime_error("invalid Python reference frame");
        }
        std::vector<Detection> expected(count);
        for (auto& box : expected) {
            if (!(python >> box.x1 >> box.y1 >> box.x2 >> box.y2 >> box.score)) {
                throw std::runtime_error("invalid Python reference box");
            }
            box.class_id = 0;
        }
        const auto pairs = match(cpp, expected);
        cpp_total += cpp.size();
        python_total += expected.size();
        unmatched += cpp.size() + expected.size() - 2 * pairs.size();
        report << (index == 0 ? "" : ",") << "\n    {\"image\":\"" << name << "\",\"cpp\":";
        json_array(report, cpp, box_json);
        report << ",\"python\":";
        json_array(report, expected, box_json);
        report << ",\"matches\":[";
        bool first = true;
        for (const auto& pair : pairs) {
            overlaps.push_back(pair.iou);
            max_difference = std::max(max_difference, pair.score_difference);
            report << (first ? "" : ",") << "{\"cpp_index\":" << pair.cpp_index << ",\"python_index\":"
                   << pair.python_index << ",\"iou\":" << pair.iou
                   << ",\"score_difference\":" << pair.score_difference << '}';
            first = false;
        }
        report << "]}";
    }
    std::sort(overlaps.begin(), overlaps.end());
    const double min_iou = overlaps.empty() ? 0.0 : overlaps.front();
    const auto largest_count = std::max(cpp_total, python_total);
    const double match_rate = largest_count ? static_cast<double>(overlaps.size()) / largest_count : 0;
    report << "\n  ],\"image_count\":" << parity_count << ",\"cpp_boxes\":" << cpp_total
           << ",\"python_boxes\":" << python_total << ",\"matched\":" << overlaps.size()
           << ",\"unmatched\":" << unmatched << ",\"match_rate\":" << match_rate
           << ",\"min_iou\":" << min_iou << ",\"iou\":";
    statistics(report, overlaps);
    report << ",\"max_score_difference\":" << max_difference << "\n}\n";
    report.close();
    std::cout << "parity images=" << parity_count << " matched=" << overlaps.size() << " unmatched="
              << unmatched << " min_iou=" << min_iou << " max_score_difference=" << max_difference << '\n';
    return unmatched == 0 && min_iou >= 0.98 ? 0 : 1;
}
}  // namespace

int main(int argc, char* argv[]) {
    umask(077);
    try {
        if (argc >= 4 && std::string(argv[1]) == "--live") {
            std::size_t consumed = 0;
            const std::string duration(argv[2]);
            const int seconds = std::stoi(duration, &consumed);
            if (consumed != duration.size() || seconds < 1 || seconds > 600) {
                throw std::runtime_error("live duration must be 1..600 seconds");
            }
            bool samples = false;
            bool rotate = false;
            for (int arg = 4; arg < argc; ++arg) {
                const std::string option(argv[arg]);
                if (option == "--parity-samples") samples = true;
                else if (option == "--rotate-180") rotate = true;
                else throw std::runtime_error("unknown option " + option);
            }
            const fs::path directory(argv[3]);
            fs::create_directories(directory);
            return live(seconds, directory, samples, rotate);
        }
        if (argc == 5 && std::string(argv[1]) == "--parity") {
            const fs::path directory(argv[3]);
            fs::create_directories(directory);
            return parity(argv[2], directory, argv[4]);
        }
        std::cerr << "Usage: pocket_vision_bench --live SECONDS OUTPUT [--parity-samples] [--rotate-180]\n"
                     "       pocket_vision_bench --parity NV12_DIRECTORY OUTPUT scripts/p2/detect.py\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "pocket_vision_bench: " << error.what() << '\n';
        return 1;
    }
}
