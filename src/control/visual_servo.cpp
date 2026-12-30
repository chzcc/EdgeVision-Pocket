#include "control/visual_servo.hpp"

#include <algorithm>
#include <cmath>

namespace pocket::control {
namespace {

bool valid_config(const ServoConfig& c) {
    const double values[] = {c.inner_deadzone_deg, c.outer_deadzone_deg, c.kp_yaw, c.kp_pitch,
                             c.k_ff, c.max_lead_s, c.vel_filter_tau_s};
    for (double value : values) {
        if (!std::isfinite(value) || value < 0) return false;
    }
    return c.inner_deadzone_deg <= c.outer_deadzone_deg && c.max_rate_ddeg_s >= 0 &&
           (c.mode == ServoMode::ProportionalDeadzone || c.mode == ServoMode::FeedforwardLatencyComp);
}

std::int16_t quantize(double deg_s, std::int16_t limit) {
    // Bound the llround input even for finite gains far beyond the actuator range.
    const double bounded = std::clamp(deg_s * 10, -32768.0, 32768.0);
    const long long cap = limit;
    return static_cast<std::int16_t>(std::clamp(std::llround(bounded), -cap, cap));
}

}  // namespace

void VisualServo::reset() {
    active_ = false;
    previous_ns_.reset();
    previous_error_ = {};
    velocity_deg_s_ = {};
    previous_rates_ = {};
    commanded_deg_s_ = {};
}

ServoOutput VisualServo::hold(ServoStatus status) {
    reset();
    return {{}, status};
}

ServoOutput VisualServo::compute(const calibration::CameraModel& model,
                                 calibration::Point2d target_px, calibration::Point2d ref_px,
                                 std::uint64_t obs_ns, std::uint64_t now_ns,
                                 double roll_rad, float gain_scale) {
    const auto& c = config_;
    if (!model.is_valid()) return hold(ServoStatus::HoldUncalibrated);
    if (c.expected_calibration_id.empty() || model.calibration_id() != c.expected_calibration_id)
        return hold(ServoStatus::HoldCalibMismatch);
    if (now_ns < obs_ns || now_ns - obs_ns > c.max_age_ns)
        return hold(ServoStatus::HoldStale);
    if (!valid_config(c) || !std::isfinite(gain_scale) || gain_scale < 0)
        return hold(ServoStatus::HoldInvalidInput);
    const auto error = model.compute_angular_error(target_px, ref_px, roll_rad);
    if (!error) return hold(ServoStatus::HoldInvalidInput);

    double lead_s = 0;
    if (c.mode == ServoMode::FeedforwardLatencyComp) {
        // Estimate camera motion from the previous command. This is a proxy
        // for joint velocity when the actuator is slewing or rate limited.
        if (previous_ns_ && obs_ns > *previous_ns_) {
            const double dt = (obs_ns - *previous_ns_) * 1e-9;
            const double alpha = dt / (dt + c.vel_filter_tau_s);
            const auto filter = [dt, alpha](double current, double previous, double velocity) {
                return velocity + alpha * ((current - previous)/dt - velocity);
            };
            velocity_deg_s_.yaw_deg = filter(error->yaw_deg, previous_error_.yaw_deg,
                                             velocity_deg_s_.yaw_deg);
            velocity_deg_s_.pitch_deg = filter(error->pitch_deg, previous_error_.pitch_deg,
                                               velocity_deg_s_.pitch_deg);
            commanded_deg_s_.yaw_deg += alpha * (previous_rates_.yaw * 0.1 - commanded_deg_s_.yaw_deg);
            commanded_deg_s_.pitch_deg += alpha * (previous_rates_.pitch * 0.1 - commanded_deg_s_.pitch_deg);
        } else if (previous_ns_ && obs_ns < *previous_ns_) {
            return hold(ServoStatus::HoldStale);
        }
        previous_ns_ = obs_ns;
        previous_error_ = *error;
        lead_s = std::min(c.max_lead_s, (now_ns - obs_ns) * 1e-9);
    }

    const double magnitude = std::hypot(error->yaw_deg, error->pitch_deg);
    if (c.smooth_deadzone && magnitude <= c.inner_deadzone_deg) active_ = false;
    else active_ = active_ ? magnitude > c.inner_deadzone_deg : magnitude >= c.outer_deadzone_deg;
    ServoOutput output{{}, ServoStatus::InDeadzone, error->yaw_deg, error->pitch_deg};
    if (!active_) {
        previous_rates_ = {};
        return output;
    }

    const double scale = c.smooth_deadzone ? std::max(0.0, (magnitude - c.inner_deadzone_deg) / magnitude) : 1.0;
    const auto rate = [&](double kp, double angle, double relative, double commanded) {
        const double target = relative + commanded;
        return scale * gain_scale * (kp * (angle + lead_s * relative) + c.k_ff * target);
    };
    const double yaw = rate(c.kp_yaw, error->yaw_deg, velocity_deg_s_.yaw_deg, commanded_deg_s_.yaw_deg);
    const double pitch = rate(c.kp_pitch, error->pitch_deg, velocity_deg_s_.pitch_deg, commanded_deg_s_.pitch_deg);
    if (!std::isfinite(yaw) || !std::isfinite(pitch)) return hold(ServoStatus::HoldInvalidInput);
    output.status = ServoStatus::Active;
    output.rates.yaw = quantize(yaw, c.max_rate_ddeg_s);
    output.rates.pitch = quantize(pitch, c.max_rate_ddeg_s);
    previous_rates_ = output.rates;
    return output;
}

}  // namespace pocket::control
