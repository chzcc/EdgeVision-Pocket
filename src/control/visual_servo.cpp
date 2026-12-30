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
           (!c.enable_jerk_limit ||
            (std::isfinite(c.max_accel_deg_s2) && c.max_accel_deg_s2 > 0 &&
             std::isfinite(c.max_jerk_deg_s3) && c.max_jerk_deg_s3 > 0)) &&
           (c.mode == ServoMode::ProportionalDeadzone || c.mode == ServoMode::FeedforwardLatencyComp);
}

std::int16_t quantize(double deg_s, std::int16_t limit) {
    // Bound the llround input even for finite gains far beyond the actuator range.
    const double bounded = std::clamp(deg_s * 10, -32768.0, 32768.0);
    const long long cap = limit;
    return static_cast<std::int16_t>(std::clamp(std::llround(bounded), -cap, cap));
}

void shape_rate(double target, double dt, double cap, const ServoConfig& config,
                double& velocity, double& accel) {
    const double error = std::clamp(target, -cap, cap) - velocity;
    const double max_accel = config.max_accel_deg_s2;
    const double max_jerk = config.max_jerk_deg_s3;
    const double step = max_jerk * dt;
    // Bound acceleration by the velocity change needed to ramp it back to zero.
    const double distance = std::abs(error);
    const double jerk = std::min(max_jerk, 2 * max_accel / dt);
    const double half_dt = dt / 2;
    const double brake = 2 * distance / (std::sqrt(2 * distance / jerk + half_dt * half_dt) + half_dt);
    const double desired = std::copysign(std::min({max_accel, brake, distance / dt}), error);
    accel += std::clamp(desired - accel, -step, step);
    const double next = velocity + accel * dt;
    velocity = std::clamp(next, -cap, cap);
    if (next != velocity) accel = 0;
}

}  // namespace

void VisualServo::reset() {
    active_ = false;
    previous_ns_.reset();
    previous_error_ = {};
    velocity_deg_s_ = {};
    previous_rates_ = {};
    commanded_deg_s_ = {};
    noise_ns_.reset();
    noise_error_ = {};
    noise_deg_ = 0;
    reset_shaping();
}

void VisualServo::reset_shaping() {
    shaping_ns_.reset();
    shaped_yaw_deg_s_ = shaped_pitch_deg_s_ = 0;
    accel_yaw_deg_s2_ = accel_pitch_deg_s2_ = 0;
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

    double inner = c.inner_deadzone_deg;
    if (c.enable_adaptive_deadzone) {
        if (noise_ns_ && obs_ns < *noise_ns_) return hold(ServoStatus::HoldStale);
        if (!noise_ns_ || obs_ns > *noise_ns_) {
            if (noise_ns_ && obs_ns - *noise_ns_ <= c.max_age_ns) {
                const double dt = (obs_ns - *noise_ns_) * 1e-9;
                const double delta = std::hypot(error->yaw_deg - noise_error_.yaw_deg,
                                                error->pitch_deg - noise_error_.pitch_deg);
                noise_deg_ += -std::expm1(-dt / 0.18) * (std::min(1.5, delta) - noise_deg_);
            } else {
                noise_deg_ = 0;
            }
            noise_ns_ = obs_ns;
            noise_error_ = *error;
        }
        inner = std::min(c.outer_deadzone_deg, inner + noise_deg_);
    }
    if (c.enable_jerk_limit && shaping_ns_ &&
        (obs_ns < *shaping_ns_ || obs_ns - *shaping_ns_ > c.max_age_ns))
        return hold(ServoStatus::HoldStale);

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
    if (c.smooth_deadzone && magnitude <= inner) active_ = false;
    else active_ = active_ ? magnitude > inner : magnitude >= c.outer_deadzone_deg;
    ServoOutput output{{}, ServoStatus::InDeadzone, error->yaw_deg, error->pitch_deg};
    if (!active_) {
        previous_rates_ = {};
        if (c.enable_jerk_limit) {
            reset_shaping();
            commanded_deg_s_ = {};
            velocity_deg_s_ = {};
        }
        return output;
    }

    const double scale = c.smooth_deadzone ? std::max(0.0, (magnitude - inner) / magnitude) : 1.0;
    const auto rate = [&](double kp, double angle, double relative, double commanded) {
        const double target = relative + commanded;
        return scale * gain_scale * (kp * (angle + lead_s * relative) + c.k_ff * target);
    };
    double yaw = rate(c.kp_yaw, error->yaw_deg, velocity_deg_s_.yaw_deg, commanded_deg_s_.yaw_deg);
    double pitch = rate(c.kp_pitch, error->pitch_deg, velocity_deg_s_.pitch_deg, commanded_deg_s_.pitch_deg);
    if (!std::isfinite(yaw) || !std::isfinite(pitch)) return hold(ServoStatus::HoldInvalidInput);
    if (c.enable_jerk_limit) {
        if ((yaw == 0 && pitch == 0) || c.max_rate_ddeg_s == 0) {
            reset_shaping();
        } else if (!shaping_ns_ || obs_ns > *shaping_ns_) {
            const double dt = shaping_ns_ ? std::min(0.05, (obs_ns - *shaping_ns_) * 1e-9) : 1.0 / 30.0;
            const double cap = c.max_rate_ddeg_s * 0.1;
            shape_rate(yaw, dt, cap, c, shaped_yaw_deg_s_, accel_yaw_deg_s2_);
            shape_rate(pitch, dt, cap, c, shaped_pitch_deg_s_, accel_pitch_deg_s2_);
            shaping_ns_ = obs_ns;
        }
        yaw = shaped_yaw_deg_s_;
        pitch = shaped_pitch_deg_s_;
    }
    output.status = ServoStatus::Active;
    output.rates.yaw = quantize(yaw, c.max_rate_ddeg_s);
    output.rates.pitch = quantize(pitch, c.max_rate_ddeg_s);
    previous_rates_ = output.rates;
    return output;
}

}  // namespace pocket::control
