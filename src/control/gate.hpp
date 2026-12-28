#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace pocket::control {

struct AxisRates {
    std::int16_t pitch{};  // 0.1 deg/s
    std::int16_t yaw{};
};

struct AxisMask {
    bool pitch{false};
    bool yaw{false};
};

struct JointAngles {
    std::int16_t pitch_cdeg{};  // 0.01 deg
    std::int16_t yaw_cdeg{};
};

struct AxisLimits {
    std::int16_t max_rate_ddeg_s{30};
    std::int16_t max_accel_ddeg_s2{200};
    std::int16_t min_joint_cdeg{-2000};
    std::int16_t max_joint_cdeg{2000};
    bool soft_limit_enabled{false};
};

struct GateConfig {
    AxisMask allowed{};
    AxisLimits pitch{};
    AxisLimits yaw{};
    std::uint64_t feedback_timeout_ns{30'000'000};
};

// Single owner: serialize all calls in the control loop. All timestamps are
// local monotonic nanoseconds. A connection alone never grants motion.
class Gate {
public:
    explicit Gate(GateConfig config = {}) : config_(config) {
        validate_limits(config_.pitch);
        validate_limits(config_.yaw);
        if (config_.feedback_timeout_ns == 0)
            throw std::invalid_argument("feedback timeout must be positive");
    }

    void connect(std::uint64_t now_ns) {
        revoke(State::observing);
        last_event_ns_ = last_feedback_ns_ = now_ns;
        have_feedback_ = false;
        has_last_joints_ = false;
    }

    void disconnect() { fault(); }

    void feedback(std::uint64_t now_ns, bool healthy,
                  std::optional<JointAngles> joints = std::nullopt) {
        // Check the previous gap before a new packet can mask a timeout.
        if (!advance(now_ns)) return;
        if (!healthy || (requires_joints() && !joints)) {
            fault();
            return;
        }
        have_feedback_ = true;
        last_feedback_ns_ = now_ns;
        if (joints) {
            last_joints_ = *joints;
            has_last_joints_ = true;
        }
        if (has_intent_ && (blocked(intent_.rates) || blocked(last_output_))) cancel();
    }

    void fault() {
        if (!faulted()) revoke(State::fault);
    }

    void cancel() {
        if (state_ == State::observing || state_ == State::armed) revoke(State::observing);
    }

    std::uint64_t epoch() const { return epoch_; }
    bool faulted() const { return state_ == State::fault; }

    bool arm(std::uint64_t epoch, std::uint64_t now_ns) {
        if (!advance(now_ns) || epoch != epoch_ || !have_feedback_ ||
            state_ != State::observing) return false;
        armed_ns_ = now_ns;
        state_ = State::armed;
        return true;
    }

    bool submit(std::uint64_t epoch, AxisRates requested, std::uint64_t source_ns,
                std::uint64_t expires_ns) {
        if (state_ != State::armed || epoch != epoch_ || source_ns < armed_ns_) return false;
        if (has_intent_ && source_ns <= intent_.source_ns) return false;
        if (expires_ns <= source_ns || expires_ns <= last_event_ns_ ||
            (has_intent_ && source_ns >= intent_.expires_ns)) {
            cancel();
            return false;
        }
        if ((requested.pitch && !config_.allowed.pitch) ||
            (requested.yaw && !config_.allowed.yaw)) return false;
        const AxisRates rates{clamp_rate(requested.pitch, config_.pitch),
                              clamp_rate(requested.yaw, config_.yaw)};
        intent_ = Intent{rates, source_ns, expires_ns};
        has_intent_ = true;
        ++intent_seq_;
        return true;
    }

    AxisRates decide(std::uint64_t now_ns, std::uint64_t expirations) {
        if (!advance(now_ns) || state_ != State::armed) return {};
        if (expirations > 1) {
            cancel();  // Never catch up by resending a skipped motion.
            return {};
        }
        if (!motion_valid(now_ns) || expirations == 0) return {};
        const auto dt = has_last_output_ns_ ? now_ns - last_output_ns_ : 10'000'000;
        last_output_.pitch = config_.allowed.pitch
            ? slew(last_output_.pitch, intent_.rates.pitch, config_.pitch, dt) : 0;
        last_output_.yaw = config_.allowed.yaw
            ? slew(last_output_.yaw, intent_.rates.yaw, config_.yaw, dt) : 0;
        last_output_ns_ = now_ns;
        has_last_output_ns_ = true;
        last_output_epoch_ = epoch_;
        last_output_seq_ = intent_seq_;
        return last_output_;
    }

    // Recheck the exact sampled rates before each write without taking another slew step.
    bool valid_for_write(std::uint64_t now_ns, AxisRates rates) {
        return advance(now_ns) && motion_valid(now_ns) && has_last_output_ns_ &&
               epoch_ == last_output_epoch_ && intent_seq_ == last_output_seq_ &&
               last_output_ns_ >= intent_.source_ns &&
               rates.pitch == last_output_.pitch && rates.yaw == last_output_.yaw;
    }

private:
    enum class State { offline, observing, armed, fault };
    struct Intent {
        AxisRates rates;
        std::uint64_t source_ns;
        std::uint64_t expires_ns;
    };

    static void validate_limits(const AxisLimits& limits) {
        if (limits.max_rate_ddeg_s < 0 || limits.max_accel_ddeg_s2 < 0 ||
            limits.min_joint_cdeg > limits.max_joint_cdeg)
            throw std::invalid_argument("invalid axis limits");
    }

    bool requires_joints() const {
        return config_.pitch.soft_limit_enabled || config_.yaw.soft_limit_enabled;
    }

    static std::int16_t clamp_rate(int rate, const AxisLimits& limits) {
        const int cap = limits.max_rate_ddeg_s;
        return static_cast<std::int16_t>(std::clamp(rate, -cap, cap));
    }

    static std::int16_t slew(int previous, int target, const AxisLimits& limits,
                             std::uint64_t dt) {
        if (limits.max_accel_ddeg_s2 == 0) return clamp_rate(previous, limits);
        // Saturate before multiplication and narrowing. No int16 reversal needs more.
        constexpr std::uint64_t full_range = 65'535;
        constexpr std::uint64_t second = 1'000'000'000;
        const auto elapsed = std::min(dt, full_range * second);
        const auto delta = elapsed * limits.max_accel_ddeg_s2 / second;
        const int step = std::clamp<int>(static_cast<int>(delta), 1, 65'535);
        return clamp_rate(std::clamp(target, previous - step, previous + step), limits);
    }

    static bool blocked(const AxisLimits& limits, int joint, int rate) {
        return limits.soft_limit_enabled &&
               ((joint <= limits.min_joint_cdeg && rate < 0) ||
                (joint < limits.min_joint_cdeg && rate == 0) ||
                (joint >= limits.max_joint_cdeg && rate > 0) ||
                (joint > limits.max_joint_cdeg && rate == 0));
    }

    bool blocked(AxisRates rates) const {
        if (!has_last_joints_) return requires_joints();
        return blocked(config_.pitch, last_joints_.pitch_cdeg, rates.pitch) ||
               blocked(config_.yaw, last_joints_.yaw_cdeg, rates.yaw);
    }

    bool motion_valid(std::uint64_t now_ns) {
        if (state_ != State::armed || !has_intent_) return false;
        if (intent_.source_ns > now_ns || blocked(intent_.rates) || blocked(last_output_)) {
            cancel();
            return false;
        }
        return true;
    }

    void revoke(State next) {
        ++epoch_;
        ++intent_seq_;
        has_intent_ = false;
        last_output_ = {};
        has_last_output_ns_ = false;
        state_ = next;
    }

    bool advance(std::uint64_t now_ns) {
        if (state_ == State::offline || faulted()) return false;
        if (now_ns < last_event_ns_ || now_ns - last_feedback_ns_ >= config_.feedback_timeout_ns) {
            fault();
            return false;
        }
        last_event_ns_ = now_ns;
        if (has_intent_ && now_ns >= intent_.expires_ns) cancel();
        return true;
    }

    GateConfig config_;
    bool has_last_joints_{false};
    JointAngles last_joints_{};
    AxisRates last_output_{};
    bool has_last_output_ns_{false};
    std::uint64_t last_output_ns_{};
    State state_{State::offline};
    std::uint64_t epoch_{};
    std::uint64_t intent_seq_{};
    std::uint64_t last_output_epoch_{};
    std::uint64_t last_output_seq_{};
    std::uint64_t last_event_ns_{};
    std::uint64_t last_feedback_ns_{};
    std::uint64_t armed_ns_{};
    bool have_feedback_{};
    bool has_intent_{false};
    Intent intent_{};
};

}  // namespace pocket::control
