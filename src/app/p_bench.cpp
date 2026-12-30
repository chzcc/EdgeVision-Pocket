#include "control/servo_bench.hpp"
#include "control/visual_servo.hpp"
#include "eis/eis_stabilizer.hpp"
#include "focus/af_controller.hpp"
#include "inference/yolo_pose_postprocess.hpp"
#include "interaction/gesture_record.hpp"
#include "quality/color_pipeline.hpp"
#include "quality/focus_bench.hpp"
#include "quality/iq_evaluator.hpp"
#include "quality/isp_3a.hpp"
#include "quality/sharpness.hpp"
#include "stabilization/horizon_estimator.hpp"
#include "tracking/appearance_reid.hpp"
#include "tracking/byte_tracker.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace pocket;
constexpr auto usage = "Usage: pocket_p_bench --out <DIR> [--p4-step] [--p4-ab] [--p6-horizon]"
                       " [--p7-focus] [--p8-af] [--p8-eis] [--p8-gesture] [--perf-modules] [--isp-bench]"
                       " [--opt-bench] [--all]\n";

struct Options {
    fs::path out;
    bool step{}, ab{}, horizon{}, focus{};
    bool p8_af{}, p8_eis{}, p8_gesture{};
    bool perf_modules{};
    bool isp_bench{};
    bool opt_bench{};

    bool extensions_selected() const { return p8_af || p8_eis || p8_gesture; }
    void select_all() {
        step = ab = horizon = focus = p8_af = p8_eis = p8_gesture = perf_modules = isp_bench = true;
    }
};

Options parse_options(int argc, char** argv) {
    Options options{};
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--out") {
            if (!options.out.empty() || i + 1 == argc || std::string(argv[i + 1]).rfind("--", 0) == 0)
                throw std::invalid_argument("--out requires one directory");
            options.out = argv[++i];
            if (options.out.empty()) throw std::invalid_argument("--out requires one directory");
        } else if (arg == "--p4-step") {
            options.step = true;
        } else if (arg == "--p4-ab") {
            options.ab = true;
        } else if (arg == "--p6-horizon") {
            options.horizon = true;
        } else if (arg == "--p7-focus") {
            options.focus = true;
        } else if (arg == "--p8-af") {
            options.p8_af = true;
        } else if (arg == "--p8-eis") {
            options.p8_eis = true;
        } else if (arg == "--p8-gesture") {
            options.p8_gesture = true;
        } else if (arg == "--perf-modules") {
            options.perf_modules = true;
        } else if (arg == "--isp-bench") {
            options.isp_bench = true;
        } else if (arg == "--opt-bench") {
            options.opt_bench = true;
        } else if (arg == "--all") {
            options.select_all();
        } else {
            throw std::invalid_argument("unknown argument: " + arg);
        }
    }
    if (options.out.empty()) throw std::invalid_argument("--out is required");
    if (!(options.step || options.ab || options.horizon || options.focus || options.extensions_selected() ||
          options.perf_modules || options.isp_bench || options.opt_bench))
        options.select_all();
    return options;
}

bool report_step(std::ostream& json, const fs::path& out) {
    const auto rows = control::run_p4b_step_bench((out / "step.csv").string());
    int passed = 0, limit_hits = 0, unauthorized = 0;
    for (const auto& row : rows) {
        if (row.passed) ++passed;
        limit_hits += row.limit_hits;
        unauthorized += row.unauthorized_outputs;
    }
    json << "  \"p4_step\": {\"trials\": " << rows.size() << ", \"passed_trials\": " << passed
         << ", \"limit_hits\": " << limit_hits << ", \"unauthorized_outputs\": " << unauthorized << "},\n";
    return passed >= 18 && limit_hits == 0 && unauthorized == 0;
}

bool report_composition(std::ostream& json, const fs::path& out) {
    const auto rows = control::run_p4c_composition_ab((out / "composition.csv").string());
    int wrong = 0, restarted = 0, occlusions = 0, cancellations = 0, probes = 0;
    int bbox_frames = 0, eye_frames = 0, bbox_composed = 0, eye_composed = 0;
    double min_eye_rate = 1.0;
    for (const auto& row : rows) {
        if (row.mode == composition::AnchorMode::BboxBaseline) {
            bbox_frames += row.frames;
            bbox_composed += row.composed_frames;
        } else {
            eye_frames += row.frames;
            eye_composed += row.composed_frames;
            min_eye_rate = std::min(min_eye_rate, row.in_frame_composition_rate);
        }
        occlusions += row.occlusions;
        cancellations += row.cancellations;
        probes += row.revoke_probe_frames;
        wrong += row.wrong_subject_switches;
        restarted += row.auto_restarts_after_revoke;
    }
    json << "  \"p4_ab\": {\"trials\": " << rows.size()
         << ", \"bbox_composition_rate\": " << static_cast<double>(bbox_composed) / bbox_frames
         << ", \"eye_line_composition_rate\": " << static_cast<double>(eye_composed) / eye_frames
         << ", \"min_eye_line_trial_rate\": " << min_eye_rate
         << ", \"occlusions\": " << occlusions << ", \"cancellations\": " << cancellations
         << ", \"revoke_probe_frames\": " << probes << ", \"wrong_subject_switches\": " << wrong
         << ", \"auto_restarts_after_revoke\": " << restarted << "},\n";
    return min_eye_rate >= 0.85 && wrong == 0 && restarted == 0;
}

bool report_horizon(std::ostream& json, const fs::path& out) {
    constexpr int width = 640, height = 360;
    constexpr std::array<double, 4> angles{0, 5, -8, 12};
    std::vector<stabilization::ImageAngleRow> rows;
    std::vector<std::uint8_t> plane(width * height);
    stabilization::HorizonEstimator estimator;
    double max_error = 0, total_us = 0;
    std::size_t valid = 0;
    for (double angle : angles) {
        const double slope = std::tan(angle * (std::acos(-1.0) / 180));
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x)
                plane[y * width + x] = y >= height * 0.5 + slope * (x - width * 0.5) ? 220 : 24;
        }
        if (rows.empty()) estimator.estimate_y_plane(plane.data(), width, height, width);
        const auto begin = std::chrono::steady_clock::now();
        const auto estimate = estimator.estimate_y_plane(plane.data(), width, height, width);
        const double cpu_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
        if (estimate.valid) {
            ++valid;
            max_error = std::max(max_error, std::abs(estimate.roll_deg - angle));
        }
        total_us += cpu_us;
        rows.push_back({rows.size() + 1, angle, estimate, cpu_us});
    }
    stabilization::write_image_angle_csv((out / "image_angle.csv").string(), rows);
    json << "  \"p6_horizon\": {\"samples\": " << rows.size() << ", \"valid_samples\": " << valid
         << ", \"max_error_deg\": " << max_error << ", \"avg_cpu_us\": " << total_us / rows.size() << "},\n";
    return valid == rows.size() && max_error <= 1.0;
}

bool report_focus(std::ostream& json, const fs::path& out) {
    const auto summary = quality::run_p7a_focus_bench((out / "focus.csv").string());
    json << "  \"p7_focus\": {\"tp\": " << summary.matrix.tp << ", \"fn\": " << summary.matrix.fn
         << ", \"fp\": " << summary.matrix.fp << ", \"tn\": " << summary.matrix.tn
         << ", \"balanced_accuracy\": " << summary.balanced_accuracy
         << ", \"false_reject_rate\": " << summary.false_reject_rate << ", \"avg_cpu_us\": " << summary.avg_cpu_us
         << ", \"low_texture_count\": " << summary.low_texture_count << "},\n";
    return summary.balanced_accuracy >= 0.85;
}

bool report_af(std::ostream& json) {
    const auto result = focus::run_p8a_af_bench();
    json << "  \"p8_af\": {\"fixed_focus_blocked\": " << result.fixed_focus_blocked
         << ", \"trials\": " << result.trials << ", \"passed_trials\": " << result.passed_trials
         << ", \"worst_recovery_ns\": " << result.worst_recovery_ns
         << ", \"occlusion_frozen\": " << result.occlusion_frozen
         << ", \"positions_in_range\": " << result.positions_in_range
         << ", \"reversals\": " << result.reversals << "},\n";
    return result.fixed_focus_blocked && result.trials == 20 && result.passed_trials >= 18 &&
        result.worst_recovery_ns <= 2'000'000'000 && result.occlusion_frozen && result.positions_in_range;
}

bool report_eis(std::ostream& json) {
    const auto result = eis::run_p8b_eis_bench();
    json << "  \"p8_eis\": {\"pre_hf_rms\": " << result.pre_hf_rms
         << ", \"post_hf_rms\": " << result.post_hf_rms
         << ", \"rms_reduction_ratio\": " << result.rms_reduction_ratio
         << ", \"min_retain_w\": " << result.min_retain_w << ", \"min_retain_h\": " << result.min_retain_h
         << ", \"black_border_pixels\": " << result.black_border_pixels
         << ", \"avg_cpu_us\": " << result.avg_cpu_us
         << ", \"avg_crop_us\": " << result.avg_crop_us
         << ", \"subject_motion_ignored\": " << result.subject_motion_ignored << "},\n";
    return result.rms_reduction_ratio >= 0.20 && result.min_retain_w >= 0.85 && result.min_retain_h >= 0.85 &&
        result.black_border_pixels == 0 && result.subject_motion_ignored;
}

bool report_gesture(std::ostream& json) {
    const auto result = interaction::run_p8c_gesture_bench();
    json << "  \"p8_gesture\": {\"start_trials\": " << result.start_trials << ", \"starts\": " << result.starts
         << ", \"stop_trials\": " << result.stop_trials << ", \"stops\": " << result.stops
         << ", \"negative_stream_seconds\": " << result.negative_stream_seconds
         << ", \"false_triggers\": " << result.false_triggers
         << ", \"ambiguity_trials\": " << result.ambiguity_trials
         << ", \"unauthorized_selections\": " << result.unauthorized_selections
         << ", \"motion_authorized\": " << result.motion_authorized << "},\n";
    return result.start_trials == 20 && result.stop_trials == 20 && result.starts >= 18 && result.stops >= 18 &&
        result.negative_stream_seconds == 1'800 && result.false_triggers == 0 && result.ambiguity_trials == 10 &&
        result.unauthorized_selections == 0 && !result.motion_authorized;
}

void write_report(const fs::path& path, const std::string& contents) {
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(path);
    file << contents;
    file.close();
}

constexpr int perf_width = 640;
constexpr int perf_height = 360;
constexpr int perf_y_bytes = perf_width * perf_height;
constexpr std::size_t perf_iterations = 64, perf_warmup = 8, opt_iterations = 500;

struct PerfResult {
    double p50_us, p95_us, p99_us, max_us;
    bool passed;
};

template <std::size_t Iterations = perf_iterations, class Workload>
PerfResult measure(Workload run) {
    using Clock = std::chrono::steady_clock;
    bool passed = true;
    for (std::size_t i = 0; i < perf_warmup; ++i) passed = run() && passed;
    std::array<double, Iterations> durations{};
    for (auto& duration : durations) {
        const auto start = Clock::now();
        passed = run() && passed;
        duration = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    }
    std::sort(durations.begin(), durations.end());
    return {durations[(50 * durations.size() + 99) / 100 - 1],
            durations[(95 * durations.size() + 99) / 100 - 1],
            durations[(99 * durations.size() + 99) / 100 - 1], durations.back(), passed};
}

PerfResult perf_pose() {
    using namespace inference;
    using Status = YoloPoseResult::Status;
    std::array<std::vector<float>, 9> data;
    std::array<YoloTensorView, 9> views{};
    for (std::size_t i = 0; i < data.size(); ++i) {
        const auto& shape = yolo_pose_output_shapes[i];
        data[i].resize(shape[1] * shape[2] * shape[3], i % 3 == 0 ? -12.0f : 0.0f);
        views[i] = {data[i].data(), data[i].size(), shape};
    }
    data[0][25 * 80 + 15] = 3.0f;
    data[0][40 * 80 + 40] = 2.0f;
    data[0][55 * 80 + 65] = 1.0f;
    YoloPosePostProcess decoder;
    std::vector<PoseDetection> detections;
    detections.reserve(3);
    auto result = measure([&] {
        return decoder.decode_into(views, detections) == Status::ok && detections.size() == 3;
    });
    data[6].back() = std::numeric_limits<float>::quiet_NaN();
    const auto status = decoder.decode_into(views, detections);
    result.passed = result.passed && status == Status::nonfinite_tensor && detections.empty();
    return result;
}

std::vector<std::uint8_t> perf_image(std::size_t bytes) {
    std::vector<std::uint8_t> pixels(bytes);
    std::uint32_t state = 123;
    for (auto& pixel : pixels) {
        state = 1664525u * state + 1013904223u;
        pixel = static_cast<std::uint8_t>(state >> 24);
    }
    return pixels;
}

void shift_luma(const std::vector<std::uint8_t>& source, std::vector<std::uint8_t>& shifted,
                int w, int h, int dx, int dy) {
    for (int y = dy; y < h; ++y)
        std::copy_n(source.data() + (y - dy) * w, w - dx, shifted.data() + y * w + dx);
}

PerfResult perf_eis(const std::vector<std::uint8_t>& frame) {
    constexpr quality::Rect exclude{280, 32, 80, 96};
    constexpr int shift_x = 3, shift_y = 2;
    eis::EisStabilizer stabilizer({0.075, 0.15, 12});
    auto shifted = frame;
    auto resized = frame;
    shift_luma(frame, shifted, perf_width, perf_height, shift_x, shift_y);
    for (int y = exclude.y; y < exclude.y + exclude.h; ++y)
        std::fill_n(shifted.data() + y * perf_width + exclude.x, exclude.w, 0);
    auto result = measure([&] {
        const auto motion = stabilizer.estimate_background_shift(frame.data(), shifted.data(),
                                                                 perf_width, perf_height, perf_width, exclude);
        const auto crop = stabilizer.update(motion, perf_width, perf_height);
        const bool resized_ok = stabilizer.crop_and_resize_nv12(shifted.data(), perf_width, perf_height,
                                                               crop, resized.data());
        return resized_ok && motion.valid && motion.dx_px == shift_x && motion.dy_px == shift_y &&
            crop.black_border_pixels == 0;
    });
    // This shift places the rightmost and bottommost patches flush with the plane edges.
    constexpr int edge = 24;
    const auto edge_prev = perf_image(edge * edge);
    std::vector<std::uint8_t> edge_curr(edge * edge);
    shift_luma(edge_prev, edge_curr, edge, edge, 1, 1);
    const auto motion = stabilizer.estimate_background_shift(edge_prev.data(), edge_curr.data(), edge, edge, edge);
    result.passed = result.passed && motion.valid && motion.dx_px == 1 && motion.dy_px == 1;
    return result;
}

template <std::size_t Iterations = perf_iterations>
PerfResult perf_tracking() {
    tracking::ByteTracker tracker;
    std::array<tracking::Detection, 12> expected{};
    std::vector<tracking::Detection> detections;
    detections.reserve(expected.size());
    std::vector<tracking::TrackedObject> tracks;
    tracks.reserve(expected.size());
    int tick = 0;
    return measure<Iterations>([&] {
        const int turn = tick % 48;
        const int phase = std::min(turn, 48 - turn);
        const bool drop = tick % 24 == 12;
        expected[0] = {78.0f + 3 * phase, 52, 116.0f + 3 * phase, 100, 0.9f, 0};
        expected[1] = {159.0f - 3 * phase, 64, 197.0f - 3 * phase, 112, 0.9f, 0};
        for (std::size_t i = 2; i < expected.size(); ++i) {
            const float x = 36.0f + 112 * ((i - 2) % 5) + phase;
            const float y = 130.0f + 90 * ((i - 2) / 5);
            expected[i] = {x, y, x + 38, y + 48, 0.9f, 0};
        }
        detections.assign(expected.begin(), expected.begin() + expected.size() - (drop ? 1 : 0));
        if (tick % 2 != 0) std::reverse(detections.begin(), detections.end());
        tracker.update_into(detections, static_cast<std::uint64_t>(++tick) * 33'333'333, tracks);
        if (tracks.size() != detections.size()) return false;
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            const auto& track = tracks[i];
            const auto& box = expected[i];
            if (track.track_id != i + 1 || track.x1 != box.x1 || track.y1 != box.y1 ||
                track.x2 != box.x2 || track.y2 != box.y2 || !std::isfinite(track.score)) return false;
        }
        return true;
    });
}

template <std::size_t Iterations = perf_iterations>
PerfResult perf_appearance() {
    std::vector<std::uint8_t> frame(perf_y_bytes * 3 / 2);
    constexpr tracking::Detection box{24, 48, 124, 300, 0.9f, 0};
    std::vector<tracking::TrackedObject> tracks;
    for (int i = 0; i < 4; ++i) {
        const int left = i * 160;
        const float offset = static_cast<float>(left);
        tracks.push_back({static_cast<std::uint64_t>(i + 1), 0, 0.9f, box.x1 + offset, box.y1,
                          box.x2 + offset, box.y2, 1, 1});
        for (int y = 0; y < perf_height * 3 / 2; ++y)
            std::fill_n(frame.data() + y * perf_width + left, 160, static_cast<std::uint8_t>(32 + 48 * i));
    }
    tracking::AppearanceFeature reference{};
    const bool ready = tracking::extract_nv12_appearance(frame.data(), perf_width, perf_height, box, reference);
    tracking::ReIdConfig config;
    config.max_center_shift_ratio = 1.0f;
    tracking::ReIdMatcher matcher(config);
    matcher.observe(frame.data(), perf_width, perf_height, box);
    return measure<Iterations>([&] {
        tracking::AppearanceFeature feature{};
        const bool extracted = tracking::extract_nv12_appearance(frame.data(), perf_width, perf_height, box, feature);
        const auto id = matcher.match(frame.data(), perf_width, perf_height, tracks);
        const float similarity = tracking::bhattacharyya_similarity(reference, feature);
        return ready && extracted && id == tracks.front().track_id && similarity >= 0.9999f && similarity <= 1.0f;
    });
}

template <std::size_t N>
bool report_modules(std::ostream& summary, const fs::path& out, const std::string& group,
                    const std::array<std::pair<const char*, PerfResult>, N>& modules) {
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::boolalpha << "{\n";
    bool passed = true;
    for (const auto& [name, result] : modules) {
        json << "    \"" << name << "\": {\"iterations\": " << perf_iterations
             << ", \"p50_us\": " << result.p50_us << ", \"p95_us\": " << result.p95_us
             << ", \"max_us\": " << result.max_us << ", \"passed\": " << result.passed << "},\n";
        passed = result.passed && passed;
    }
    json << "    \"passed\": " << passed << "\n  }";
    const auto contents = json.str();
    write_report(out / (group + ".json"), contents + '\n');
    summary << "  \"" << group << "\": " << contents << ",\n";
    return passed;
}

bool report_perf_modules(std::ostream& summary, const fs::path& out) {
    const auto frame = perf_image(perf_y_bytes * 3 / 2);
    const auto sharpness = measure([&] {
        const auto full = quality::SharpnessEvaluator::evaluate_y_plane(
            frame.data(), perf_width, perf_height, perf_width, {0, 0, perf_width, perf_height});
        const auto portrait = quality::SharpnessEvaluator::evaluate_y_plane(
            frame.data(), perf_width, perf_height, perf_width, {234, 45, 172, 270});
        return full.label == quality::SharpnessLabel::Sharp && portrait.label == quality::SharpnessLabel::Sharp;
    });
    const std::array<std::pair<const char*, PerfResult>, 5> modules{{
        {"yolo_pose_postprocess", perf_pose()},
        {"eis_estimate_and_resize", perf_eis(frame)},
        {"byte_tracker_update", perf_tracking()},
        {"appearance_reid", perf_appearance()},
        {"sharpness_y_plane", sharpness},
    }};
    return report_modules(summary, out, "perf_modules", modules);
}

bool report_isp_bench(std::ostream& summary, const fs::path& out) {
    using namespace quality;
    const ColorSpec limited{ColorMatrix::Bt601, ColorRange::Limited};
    const ColorSpec full{ColorMatrix::Bt601, ColorRange::Full};
    const ColorPipeline cinema({ColorProfile::CinemaWarm, limited, full});
    const ColorPipeline portrait({ColorProfile::Portrait, limited, full});
    const auto preview = perf_image(perf_y_bytes * 3 / 2);
    std::array<std::uint8_t, perf_width * 3> scanline{};
    const auto jpeg_rows = measure([&] {
        bool passed = true;
        for (int y = 0; y < perf_height; ++y) {
            const auto* luma = preview.data() + y * perf_width;
            const auto* chroma = preview.data() + perf_y_bytes + y / 2 * perf_width;
            cinema.grade_scanline_ycbcr(luma, chroma, perf_width, scanline.data());
            passed = passed && scanline[0] <= 244;
        }
        return passed;
    });

    constexpr int video_width = 1920, video_height = 1080;
    constexpr int video_y_bytes = video_width * video_height;
    auto video = perf_image(video_y_bytes * 3 / 2);
    video[video.size() - 2] = 128;
    video.back() = 128;
    std::vector<std::uint8_t> graded(video.size());
    const auto nv12 = measure([&] {
        portrait.grade_nv12_planes(video.data(), video.data() + video_y_bytes, video_width, video_height,
                                   video_width, graded.data(), graded.data() + video_y_bytes, video_width);
        return graded.front() <= 247 && graded.back() == 130;
    });
    Isp3AEngine isp;
    const auto advisor = measure([&] {
        const auto metrics = isp.analyze(preview.data(), perf_width, perf_height, perf_width,
                                         Rect{260, 80, 120, 110}, 0, limited);
        return metrics.has_face_roi && metrics.luma_p10 <= metrics.luma_p50 &&
               metrics.luma_p50 <= metrics.luma_p90 && std::isfinite(metrics.ae_ev_bias) &&
               metrics.ae_shutter_ms > 0;
    });
    const auto delta_e = measure([] {
        const auto value = delta_e_2000({50, 2.6772, -79.7751}, {50, 0, -82.7485});
        return std::abs(value - 2.0425) < 1e-4;
    });
    const std::array<std::pair<const char*, PerfResult>, 4> modules{{
        {"grade_scanline_ycbcr_640x360", jpeg_rows}, {"grade_nv12_planes_1920x1080", nv12},
        {"isp_3a_640x360", advisor}, {"delta_e_2000", delta_e},
    }};
    return report_modules(summary, out, "isp_bench", modules);
}

void write_servo_opt(std::ostream& json, bool optimized) {
    constexpr double focal_px = 322;
    constexpr std::uint64_t step_ns = 33'333'333;
    constexpr double dt = step_ns * 1e-9;
    const calibration::CameraModel model{{perf_width, perf_height, focal_px, focal_px,
                                          320, 180, {}, "opt_bench"}, {1, -1}};
    control::ServoConfig config;
    config.expected_calibration_id = "opt_bench";
    config.inner_deadzone_deg = 0.8;
    config.outer_deadzone_deg = 1.8;
    config.smooth_deadzone = true;
    config.enable_adaptive_deadzone = optimized;
    config.enable_jerk_limit = optimized;
    control::VisualServo servo(config);
    constexpr calibration::Point2d reference{320, 126};
    const double jitter[] = {0, 13, 8, -12, -4, -16, 6, 15, 5, -5, -13};
    constexpr std::size_t phases = sizeof(jitter) / sizeof(jitter[0]);
    calibration::Point2d previous{}, previous2{}, previous_nonzero{};
    std::array<double, opt_iterations - 2> jerks{};
    double sum_squared = 0;
    unsigned reversals = 0;
    for (std::size_t i = 0; i < opt_iterations; ++i) {
        const auto ns = (i + 1) * step_ns;
        const auto result = servo.compute(model, {reference.x + 1 + jitter[i % phases],
                                                  reference.y + jitter[(i + 3) % phases] * 0.7},
                                          reference, ns, ns);
        const calibration::Point2d command{result.rates.yaw * 0.1, result.rates.pitch * 0.1};
        sum_squared += command.x * command.x + command.y * command.y;
        reversals += (command.x * previous_nonzero.x < 0) + (command.y * previous_nonzero.y < 0);
        if (command.x != 0) previous_nonzero.x = command.x;
        if (command.y != 0) previous_nonzero.y = command.y;
        if (i >= 2) {
            jerks[i - 2] = std::hypot(command.x - 2 * previous.x + previous2.x,
                                      command.y - 2 * previous.y + previous2.y) / (dt * dt);
        }
        previous2 = previous;
        previous = command;
    }
    std::sort(jerks.begin(), jerks.end());
    json << "{\"stationary_command_rms_deg_s\": " << std::sqrt(sum_squared / opt_iterations)
         << ", \"reversals\": " << reversals
         << ", \"jerk_p95_deg_s3\": " << jerks[(95 * jerks.size() + 99) / 100 - 1] << '}';
}

bool report_opt_bench(std::ostream& summary, const fs::path& out) {
    using namespace quality;
    const auto frame = perf_image(perf_y_bytes * 3 / 2);
    stabilization::HorizonEstimator estimator;
    Isp3AEngine advisor;
    const ColorSpec limited{ColorMatrix::Bt601, ColorRange::Limited};
    const ColorPipeline cinema({ColorProfile::CinemaWarm, limited, {ColorMatrix::Bt601, ColorRange::Full}});
    std::array<std::uint8_t, perf_width * 3> scanline{};
    unsigned row = 0;
    const std::array<std::pair<const char*, PerfResult>, 6> modules{{
        {"sharpness_y_plane", measure<opt_iterations>([&] {
            const auto result = SharpnessEvaluator::evaluate_y_plane(
                frame.data(), perf_width, perf_height, perf_width, {0, 0, perf_width, perf_height});
            return std::isfinite(result.laplacian_var) && result.laplacian_var > 0;
        })},
        {"horizon_estimator", measure<opt_iterations>([&] {
            const auto result = estimator.estimate_y_plane(frame.data(), perf_width, perf_height, perf_width);
            return std::isfinite(result.confidence);
        })},
        {"isp_3a_640x360", measure<opt_iterations>([&] {
            const auto result = advisor.analyze(frame.data(), perf_width, perf_height, perf_width,
                                                Rect{260, 80, 120, 110}, 0, limited);
            return result.has_face_roi && result.luma_p10 <= result.luma_p50 &&
                result.luma_p50 <= result.luma_p90 && std::isfinite(result.ae_ev_bias);
        })},
        {"byte_tracker_update", perf_tracking<opt_iterations>()},
        {"appearance_reid", perf_appearance<opt_iterations>()},
        {"color_grade_scanline", measure<opt_iterations>([&] {
            const auto y = row++ % perf_height;
            cinema.grade_scanline_ycbcr(frame.data() + y * perf_width,
                frame.data() + perf_y_bytes + (y / 2) * perf_width, perf_width, scanline.data());
            return scanline[0] <= 244;
        })},
    }};
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::boolalpha << "{\n";
    bool passed = true;
    for (const auto& [name, result] : modules) {
        json << "    \"" << name << "\": {\"iterations\": " << opt_iterations
             << ", \"p50_us\": " << result.p50_us << ", \"p95_us\": " << result.p95_us
             << ", \"p99_us\": " << result.p99_us << ", \"max_us\": " << result.max_us
             << ", \"passed\": " << result.passed << "},\n";
        passed = result.passed && passed;
    }
    json << "    \"servo_opt\": {\"baseline\": ";
    write_servo_opt(json, false);
    json << ", \"optimized\": ";
    write_servo_opt(json, true);
    const auto predictive = control::run_predictive_servo_bench();
    passed = predictive.passed && passed;
    json << "},\n    \"predictive_servo\": {\"baseline_rms_deg\": " << predictive.baseline_rms_deg
         << ", \"predictive_rms_deg\": " << predictive.predictive_rms_deg
         << ", \"preset_derivative_kick_dps\": " << predictive.preset_derivative_kick_dps
         << ", \"passed\": " << predictive.passed << "},\n    \"passed\": " << passed << "\n  }";
    const auto contents = json.str();
    write_report(out / "opt_bench.json", contents + '\n');
    summary << "  \"opt_bench\": " << contents << ",\n";
    return passed;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << usage;
        return 0;
    }
    try {
        const auto options = parse_options(argc, argv);
        fs::create_directories(options.out);
        std::ostringstream json;
        json.imbue(std::locale::classic());
        json << "{\n" << std::boolalpha;
        bool passed = true;
        if (options.step) passed = report_step(json, options.out) && passed;
        if (options.ab) passed = report_composition(json, options.out) && passed;
        if (options.horizon) passed = report_horizon(json, options.out) && passed;
        if (options.focus) passed = report_focus(json, options.out) && passed;
        if (options.perf_modules) passed = report_perf_modules(json, options.out) && passed;
        if (options.isp_bench) passed = report_isp_bench(json, options.out) && passed;
        if (options.opt_bench) passed = report_opt_bench(json, options.out) && passed;
        if (options.extensions_selected()) {
            std::ostringstream p8;
            p8.imbue(std::locale::classic());
            p8 << std::boolalpha;
            bool extensions_passed = true;
            if (options.p8_af) extensions_passed = report_af(p8) && extensions_passed;
            if (options.p8_eis) extensions_passed = report_eis(p8) && extensions_passed;
            if (options.p8_gesture) extensions_passed = report_gesture(p8) && extensions_passed;
            const auto extension_results = p8.str();
            p8 << "  \"passed\": " << extensions_passed << "\n}\n";
            write_report(options.out / "p8_summary.json", "{\n" + p8.str());
            json << extension_results;
            passed = extensions_passed && passed;
        }
        json << "  \"passed\": " << passed << "\n}\n";

        const auto path = options.out / "summary.json";
        write_report(path, json.str());
        std::cout << "summary=" << path.string() << " passed=" << std::boolalpha << passed << '\n';
        return passed ? 0 : 1;
    } catch (const std::invalid_argument& error) {
        std::cerr << error.what() << '\n' << usage;
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "pocket_p_bench: " << error.what() << '\n';
        return 1;
    }
}
