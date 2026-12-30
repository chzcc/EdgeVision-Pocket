#pragma once

#include "calibration/camera_model.hpp"
#include "control/gate.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace pocket::control {

enum class ServoMode { ProportionalDeadzone, FeedforwardLatencyComp };
enum class ServoStatus {
    Active, InDeadzone, HoldUncalibrated, HoldCalibMismatch, HoldStale, HoldInvalidInput
};

struct ServoConfig {
    ServoMode mode{ServoMode::ProportionalDeadzone};
    double inner_deadzone_deg{0.8};
    double outer_deadzone_deg{1.8};
    double kp_yaw{2.2};
    double kp_pitch{2.0};
    double k_ff{0.7};
    double max_lead_s{0.08};
    double vel_filter_tau_s{0.08};
    std::int16_t max_rate_ddeg_s{300};
    std::uint64_t max_age_ns{150'000'000};
    std::string expected_calibration_id;
    bool smooth_deadzone{false};
    bool enable_adaptive_deadzone{false};
    bool enable_jerk_limit{false};
    double max_accel_deg_s2{36.0};
    double max_jerk_deg_s3{360.0};
    bool enable_alpha_beta_prediction{false};
};

struct GimbalRate {
    double yaw_deg_s{};
    double pitch_deg_s{};
};

struct ServoOutput {
    AxisRates rates{};
    ServoStatus status{ServoStatus::HoldUncalibrated};
    double yaw_err_deg{};
    double pitch_err_deg{};
    GimbalRate estimated_target_rate{};
};

class VisualServo {
public:
    explicit VisualServo(ServoConfig config = {}) : config_(std::move(config)) {}
    void reset();
    void set_max_rate(std::int16_t max_rate_ddeg_s) {
        if (max_rate_ddeg_s <= 0) throw std::invalid_argument("servo max rate must be positive");
        config_.max_rate_ddeg_s = max_rate_ddeg_s;
    }
    std::int16_t max_rate() const { return config_.max_rate_ddeg_s; }
    ServoOutput compute(const calibration::CameraModel& model, calibration::Point2d target_px,
                        calibration::Point2d ref_px, std::uint64_t obs_ns, std::uint64_t now_ns,
                        double roll_rad = 0.0, float gain_scale = 1.0f);
    ServoOutput compute(const calibration::CameraModel& model, calibration::Point2d target_px,
                        calibration::Point2d ref_px, std::uint64_t obs_ns, std::uint64_t now_ns,
                        double roll_rad, float gain_scale,
                        std::optional<GimbalRate> measured_gimbal_rate_deg_s,
                        float reacquire_ramp_scale = 1.0f);

private:
    ServoOutput hold(ServoStatus status);
    void reset_shaping();
    ServoConfig config_;
    bool active_{};
    std::optional<std::uint64_t> previous_ns_;
    calibration::AngularError previous_error_{};
    calibration::AngularError velocity_deg_s_{};
    calibration::AngularError estimated_angle_{};
    AxisRates previous_rates_{};
    calibration::AngularError commanded_deg_s_{};
    std::optional<std::uint64_t> noise_ns_;
    calibration::AngularError noise_error_{};
    double noise_deg_{};
    std::optional<std::uint64_t> shaping_ns_;
    double shaped_yaw_deg_s_{}, shaped_pitch_deg_s_{};
    double accel_yaw_deg_s2_{}, accel_pitch_deg_s2_{};
};

}  // namespace pocket::control
