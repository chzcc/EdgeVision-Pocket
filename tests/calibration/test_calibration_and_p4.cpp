#include "calibration/calibration_loader.hpp"
#include "control/servo_bench.hpp"
#include "control/visual_servo.hpp"

#include <array>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace {

namespace fs = std::filesystem;
using namespace pocket;
constexpr auto calibration_id = "nominal_imx415_fl28_640x360";

void check(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

class TestDirectory {
public:
    TestDirectory() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto parent = fs::temp_directory_path();
        for (int attempt = 0; attempt < 20; ++attempt) {
            const auto candidate = parent / ("pocket-calibration-" + std::to_string(stamp) + "-" +
                                             std::to_string(attempt));
            if (fs::create_directory(candidate)) {
                path = candidate;
                return;
            }
        }
        throw std::runtime_error("could not create a calibration fixture directory");
    }

    ~TestDirectory() {
        std::error_code ec;
        fs::remove(path / "fixture.yaml", ec);
        fs::remove(path, ec);
    }

    fs::path path;
};

void calibration_cases(const std::string& source) {
    const auto valid = calibration::load_calibration_yaml(source, calibration_id, true, false);
    check(valid.ok && valid.config && valid.error.empty(), "nominal fixture failed: " + valid.error);
    const auto& config = *valid.config;
    const auto& intrinsics = config.intrinsics;
    check(config.nominal && config.rotate_180 && !config.mirror_x && intrinsics.rotate_180 && !intrinsics.mirror_x &&
          intrinsics.width == 640 && intrinsics.height == 360 && intrinsics.fx == 322.0 && intrinsics.fy == 322.0 &&
          intrinsics.cx == 320.0 && intrinsics.cy == 180.0 && intrinsics.dist == std::array<double, 5>{} &&
          config.direction.yaw_sign == 1 && config.direction.pitch_sign == -1, "incorrect nominal fixture fields");

    const auto rejected = [](const std::string& path, const std::string& id, bool rotate, bool mirror,
                             const std::string& error) {
        const auto result = calibration::load_calibration_yaml(path, id, rotate, mirror);
        check(!result.ok && !result.config && result.error.find(error) != std::string::npos,
              "expected calibration rejection for " + error + ", got " + result.error);
    };
    rejected(source, "wrong_id", true, false, "calibration_id mismatch");
    rejected(source, calibration_id, false, false, "rotate_180 mismatch");
    rejected(source, calibration_id, true, true, "mirror_x mismatch");

    TestDirectory test_directory;
    rejected((test_directory.path / "missing.yaml").string(), calibration_id, true, false, "cannot open");
    const auto fixture = (test_directory.path / "fixture.yaml").string();
    std::ifstream input(source);
    const std::string original{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
    const auto write = [&](const std::string& contents) {
        std::ofstream out;
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(fixture);
        out << contents;
        out.close();
    };
    const auto replace_line = [&](const std::string& field, const std::string& replacement) {
        auto contents = original;
        const auto begin = contents.find(field + ':');
        check(begin != std::string::npos, "test fixture missing " + field);
        const auto end = contents.find('\n', begin);
        contents.replace(begin, end == std::string::npos ? std::string::npos : end - begin, replacement);
        write(contents);
    };
    const auto reject_value = [&](const std::string& field, const std::string& value, const std::string& message) {
        replace_line(field, field + ": " + value);
        rejected(fixture, calibration_id, true, false, message);
    };

    write(original + "\nnot a mapping\n");
    rejected(fixture, calibration_id, true, false, "expected key: value");
    write(original + "\nunknown: 42\n");
    rejected(fixture, calibration_id, true, false, "unknown key");
    write(original + "\nfx: 322.0\n");
    rejected(fixture, calibration_id, true, false, "duplicate key fx");
    replace_line("height", "");
    rejected(fixture, calibration_id, true, false, "missing key height");
    reject_value("fx", "# absent", "empty value for fx");
    reject_value("fx", "0", "invalid fx or fy");
    reject_value("fy", "-2", "invalid fx or fy");
    reject_value("fy", "inf", "invalid fx or fy");
    reject_value("cx", "640", "invalid cx or cy");
    reject_value("cy", "-0.01", "invalid cx or cy");
    reject_value("yaw_sign", "0", "invalid yaw_sign or pitch_sign");
    reject_value("pitch_sign", "1.0", "invalid yaw_sign or pitch_sign");
    reject_value("k2", "NaN", "invalid k2");
    reject_value("k3", "0 garbage", "invalid k3");
    reject_value("rotate_180", "yes", "invalid boolean");
    replace_line("fx", "\tfx: 322.0\t# inline comment");
    check(calibration::load_calibration_yaml(fixture, calibration_id, true, false).ok, "inline comment rejected");
}

void servo_rate_case() {
    control::ServoConfig config{};
    config.expected_calibration_id = "test";
    control::VisualServo servo(config);
    check(servo.max_rate() == 300, "default servo rate");
    servo.set_max_rate(17);
    const calibration::CameraModel camera({640, 360, 322, 322, 320, 180, {}, "test"}, {1, -1});
    const auto output = servo.compute(camera, {460, 200}, {320, 180}, 1, 1);
    check(servo.max_rate() == 17 && output.status == control::ServoStatus::Active && output.rates.yaw == 17,
          "servo rate setter failed to clamp output");
    for (auto invalid : {0, -1}) {
        bool threw = false;
        try {
            servo.set_max_rate(static_cast<std::int16_t>(invalid));
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw && servo.max_rate() == 17, "invalid servo rate accepted");
    }
}

void benchmark_cases() {
    const auto steps = control::run_p4b_step_bench();
    constexpr std::array<const char*, 4> directions{"left", "right", "up", "down"};
    int passed = 0;
    for (std::size_t i = 0; i < steps.size(); ++i) {
        const auto& step = steps[i];
        check(step.direction == std::string(directions[i / 5]), "expected five steps in each direction");
        check(step.limit_hits == 0 && step.unauthorized_outputs == 0 && step.soft_limit_margin_deg > 0 &&
              step.soft_limit_margin_deg < 45, "step limit, safety or motion failure");
        if (step.passed) ++passed;
    }
    check(passed >= 18, "P4-B passed only " + std::to_string(passed) + " of 20 trials");
    std::cout << "p4b_passed=" << passed << '/' << steps.size() << '\n';

    const auto trials = control::run_p4c_composition_ab();
    int eye_trials = 0;
    for (const auto& trial : trials) {
        check(trial.frames == 1800 && trial.authorized_frames >= 1500 && trial.occlusions == 10 &&
              trial.cancellations == 10 && trial.revoke_probe_frames >= 100, "incomplete P4-C replay");
        check(trial.wrong_subject_switches == 0 && trial.auto_restarts_after_revoke == 0,
              "P4-C identity or revocation failure");
        if (trial.mode == composition::AnchorMode::EyeLineWithShoulderFallback) {
            ++eye_trials;
            check(trial.shoulder_fallback_frames > 0 && trial.in_frame_composition_rate >= 0.85,
                  "P4-C eye-line or shoulder fallback failure");
        } else {
            check(trial.shoulder_fallback_frames == 0, "unexpected shoulder fallback in bbox baseline");
        }
        std::cout << "p4c_mode=" << (trial.mode == composition::AnchorMode::BboxBaseline ? "bbox" : "eye")
                  << " trial=" << trial.trial << " composition_rate=" << trial.in_frame_composition_rate << '\n';
    }
    check(eye_trials == 3 && trials.size() - eye_trials == 3, "incorrect P4-C A/B trial count");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        check(argc == 2, "expected nominal calibration fixture path");
        calibration_cases(argv[1]);
        servo_rate_case();
        benchmark_cases();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
