#include "control/servo_bench.hpp"
#include "eis/eis_stabilizer.hpp"
#include "focus/af_controller.hpp"
#include "interaction/gesture_record.hpp"
#include "quality/focus_bench.hpp"
#include "stabilization/horizon_estimator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace pocket;
constexpr auto usage = "Usage: pocket_p_bench --out <DIR> [--p4-step] [--p4-ab] [--p6-horizon]"
                       " [--p7-focus] [--p8-af] [--p8-eis] [--p8-gesture] [--all]\n";

struct Options {
    fs::path out;
    bool step{}, ab{}, horizon{}, focus{};
    bool p8_af{}, p8_eis{}, p8_gesture{};

    bool extensions_selected() const { return p8_af || p8_eis || p8_gesture; }
    void select_all() {
        step = ab = horizon = focus = p8_af = p8_eis = p8_gesture = true;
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
        } else if (arg == "--all") {
            options.select_all();
        } else {
            throw std::invalid_argument("unknown argument: " + arg);
        }
    }
    if (options.out.empty()) throw std::invalid_argument("--out is required");
    if (!(options.step || options.ab || options.horizon || options.focus || options.extensions_selected()))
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
