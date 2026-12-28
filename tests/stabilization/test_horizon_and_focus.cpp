#include "app/pocket_orchestrator.hpp"
#include "quality/focus_bench.hpp"
#include "stabilization/horizon_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

using namespace pocket;
constexpr int width = 640, height = 360, stride = 656;
constexpr std::uint64_t ms = 1'000'000;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

double slope(double angle) {
    return std::tan(angle * (std::acos(-1.0) / 180));
}

std::vector<std::uint8_t> edge(double angle, int img_width = width, int img_height = height,
                               int img_stride = stride) {
    std::vector<std::uint8_t> plane(img_stride * img_height, 255);
    const double gradient = slope(angle);
    for (int y = 0; y < img_height; ++y) {
        for (int x = 0; x < img_width; ++x)
            plane[y * img_stride + x] = y >= img_height * 0.5 + gradient * (x - img_width * 0.5) ? 220 : 24;
    }
    return plane;
}

void horizon_cases() {
    using stabilization::estimate_horizon_y_plane;
    for (double angle : {0.0, 5.0, -8.0, 12.0}) {
        const auto plane = edge(angle);
        const auto result = estimate_horizon_y_plane(plane.data(), width, height, stride);
        std::cout << "roll_expected=" << angle << " roll_estimated=" << result.roll_deg
                  << " conf=" << result.confidence << " edges=" << result.edge_pixels
                  << " valid=" << result.valid << '\n';
        check(result.valid && result.confidence >= 0.25 && result.edge_pixels >= 40 &&
              std::abs(result.roll_deg - angle) <= 1.0, "inaccurate horizon estimate");
    }

    auto plane = edge(5);
    constexpr quality::Rect subject{120, 35, 400, 290};
    const double competing_slope = slope(-18);
    for (int y = subject.y; y < subject.y + subject.h; ++y) {
        for (int x = subject.x; x < subject.x + subject.w; ++x) {
            const double band = (y - competing_slope * x) / 16;
            plane[y * stride + x] = static_cast<int>(band) % 2 == 0 ? 0 : 255;
        }
    }
    const auto unmasked = estimate_horizon_y_plane(plane.data(), width, height, stride);
    const auto masked = estimate_horizon_y_plane(plane.data(), width, height, stride, subject);
    check(unmasked.valid && std::abs(unmasked.roll_deg - 5) > 3, "ROI fixture lacked a competing strong edge");
    check(masked.valid && std::abs(masked.roll_deg - 5) <= 1.0, "ROI did not remove a competing edge");
    check(!estimate_horizon_y_plane(plane.data(), width, height, stride, quality::Rect{0, 0, width, height}).valid,
          "fully excluded plane returned an angle");

    check(!estimate_horizon_y_plane(edge(40.0).data(), width, height, stride).valid,
          "steep 40 deg edge was not rejected");

    // E6 L4-high regressions: borderline gradient precision & vertical-init accumulation order.
    {
        constexpr int bw = 48, bh = 10;
        constexpr std::uint8_t major_rows[bh]{25, 25, 29, 29, 33, 33, 31, 31, 41, 42};
        std::vector<std::uint8_t> borderline(bw * bh);
        for (int y = 0; y < bh; ++y) {
            std::fill_n(borderline.data() + y * bw, bw, major_rows[y]);
            borderline[y * bw + 10] = static_cast<std::uint8_t>(major_rows[y] - 1);
            borderline[y * bw + 11] = static_cast<std::uint8_t>(major_rows[y] - 1);
        }
        const auto res = estimate_horizon_y_plane(borderline.data(), bw, bh, bw);
        check(!res.valid && res.edge_pixels < 20, "borderline float Sobel flipped valid=true");

        constexpr std::uint8_t minor_rows[bh]{24, 24, 27, 27, 28, 28, 40, 40, 37, 38};
        for (int y = 0; y < bh; ++y) std::fill_n(borderline.data() + y * bw, bw, minor_rows[y]);
        const auto init_res = estimate_horizon_y_plane(borderline.data(), bw, bh, bw);
        check(!init_res.valid && init_res.edge_pixels == 0, "vertical init FMA altered edge_pixels");
    }
    std::fill(plane.begin(), plane.end(), 123);
    check(!estimate_horizon_y_plane(plane.data(), width, height, stride).valid, "weak texture returned an angle");
    check(!estimate_horizon_y_plane(nullptr, width, height, stride).valid, "null plane passed");
    check(!estimate_horizon_y_plane(plane.data(), width, height, width - 1).valid, "bad stride passed");
    check(!estimate_horizon_y_plane(plane.data(), width, -1, stride).valid, "bad height passed");
}

void reused_horizon_cases() {
    stabilization::HorizonEstimator estimator;
    constexpr int small_width = 157, small_height = 91, small_stride = 163;
    const auto wide = edge(5.0);
    const auto small = edge(-8.0, small_width, small_height, small_stride);
    const auto steep = edge(40.0, small_width, small_height, small_stride);
    const auto first = estimator.estimate_y_plane(wide.data(), width, height, stride);
    const auto resized = estimator.estimate_y_plane(small.data(), small_width, small_height, small_stride);
    check(resized.valid && std::abs(resized.roll_deg + 8) <= 1.0, "resized horizon estimate was inaccurate");
    check(!estimator.estimate_y_plane(steep.data(), small_width, small_height, small_stride).valid,
          "reused estimator accepted a steep 40 deg edge");
    const auto restored = estimator.estimate_y_plane(wide.data(), width, height, stride);
    check(first.valid && restored.valid && first.roll_deg == restored.roll_deg &&
          first.edge_pixels == restored.edge_pixels && first.confidence == restored.confidence,
          "resizing left stale horizon state");
}

void focus_cases() {
    const auto result = quality::run_p7a_focus_bench();
    check(result.matrix.tp + result.matrix.fn == 30 && result.matrix.fp + result.matrix.tn == 30,
          "focus chart samples missing");
    check(result.balanced_accuracy >= 0.85 && result.low_texture_count >= 8, "focus classifier missed target");
    check(result.false_reject_rate >= 0 && result.false_reject_rate <= 1 && result.avg_cpu_us >= 0,
          "invalid focus metrics");
    std::cout << "focus_balanced_accuracy=" << result.balanced_accuracy
              << " low_texture_count=" << result.low_texture_count << '\n';
}

void speed_profile_cases() {
    using modes::SpeedProfile;
    app::OrchestratorConfig config{};
    config.intrinsics = {width, height, 322.0, 322.0, 320.0, 180.0, {}, "profile_test"};
    config.direction = {1, 1};
    config.servo.expected_calibration_id = "profile_test";
    config.anchor.mode = composition::AnchorMode::BboxBaseline;
    config.gate.allowed = {true, true};
    config.gate.pitch.max_rate_ddeg_s = 40;
    config.gate.yaw.max_rate_ddeg_s = 40;
    app::PocketOrchestrator full_range(config, 1, ms);
    const auto slow = full_range.set_speed_profile(SpeedProfile::Slow);
    const auto standard = full_range.set_speed_profile(SpeedProfile::Standard);
    const auto fast = full_range.set_speed_profile(SpeedProfile::Fast);
    check(slow.max_rate_ddeg_s == 10 && slow.max_accel_ddeg_s2 == 100, "Slow limits");
    check(standard.max_rate_ddeg_s == 20 && standard.max_accel_ddeg_s2 == 150, "Standard limits");
    check(fast.max_rate_ddeg_s == 30 && fast.max_accel_ddeg_s2 == 200, "Fast limits");

    config.gate.pitch.max_rate_ddeg_s = 25;
    config.gate.yaw.max_rate_ddeg_s = 18;
    std::uint64_t now = ms;
    app::PocketOrchestrator clamped(config, 1, now);
    check(clamped.set_speed_profile(SpeedProfile::Slow).max_rate_ddeg_s == 10, "clamped Slow rate");
    check(clamped.set_speed_profile(SpeedProfile::Standard).max_rate_ddeg_s == 18, "clamped Standard rate");
    check(clamped.set_speed_profile(SpeedProfile::Fast).max_rate_ddeg_s == 18, "clamped Fast rate");
    const auto epoch = clamped.request_mode(modes::ShootMode::SubjectTrack);
    check(clamped.confirm_mode(epoch, modes::FirmwareModeAck::SubjectTrack), "mode setup failed");

    app::FrameInput frame{};
    frame.session_id = 1;
    frame.detections.push_back({410, 66, 510, 186, 0.95f, 0});
    const auto advance = [&] {
        now += 10 * ms;
        clamped.feedback(now, {true, {}, {}});
        return clamped.tick(now, 1, [](const auto&) { return true; });
    };
    const auto submit = [&] {
        advance();
        ++frame.frame_id;
        frame.observed_ns = now;
        return clamped.process(frame, now);
    };
    submit();
    frame.select = tracking::Point2f{460, 126};
    submit();
    frame.select.reset();
    submit();
    check(submit().motion_authorized && advance().rates.yaw != 0, "speed switch fixture did not move");

    check(clamped.set_speed_profile(SpeedProfile::Slow).max_rate_ddeg_s == 10, "speed switch rate");
    const auto stopped = advance();
    check(stopped.rates.yaw == 0 && stopped.rates.pitch == 0 && !stopped.frame_id,
          "speed switch kept a pending intent");
    for (int i = 0; i < 4; ++i) check(!submit().motion_authorized, "speed switch reauthorized automatically");

    frame.select = tracking::Point2f{460, 126};
    submit();
    frame.select.reset();
    submit();
    for (int i = 0; i < 8; ++i) check(submit().motion_authorized, "explicit reselection failed");
    check(advance().rates.yaw == 10, "Slow servo rate was not applied after reselection");
}

}  // namespace

int main() {
    try {
        horizon_cases();
        reused_horizon_cases();
        focus_cases();
        speed_profile_cases();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
