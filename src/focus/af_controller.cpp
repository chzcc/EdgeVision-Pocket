#include "focus/af_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace pocket::focus {
namespace {

int advance_position(int position, std::int64_t delta, int limit_min, int limit_max) {
    return static_cast<int>(std::clamp<std::int64_t>(position + delta, limit_min, limit_max));
}

double lens_sharpness(int position, int peak) {
    const double distance = (static_cast<double>(position) - peak) / 7.0;
    return 0.12 + 0.88 * std::exp(-0.5 * distance * distance);
}

}  // namespace

AfController::AfController(ActuatorCapability capability, AfConfig config)
    : capability_(std::move(capability)), config_(config),
      status_(capability_.present && capability_.min_pos < capability_.max_pos
                  ? AfStatus::Idle : AfStatus::BlockedNoActuator),
      position_(capability_.min_pos), best_position_(position_) {
    config_.coarse_step = std::max(1, config_.coarse_step);
    config_.fine_step = std::clamp(config_.fine_step, 1, config_.coarse_step);
    if (!std::isfinite(config_.lock_ratio) || !std::isfinite(config_.unlock_ratio) ||
        config_.unlock_ratio <= 0.0 || config_.unlock_ratio >= config_.lock_ratio || config_.lock_ratio > 1.0) {
        config_.lock_ratio = AfConfig{}.lock_ratio;
        config_.unlock_ratio = AfConfig{}.unlock_ratio;
    }
    config_.min_confidence = std::isfinite(config_.min_confidence)
        ? std::clamp(config_.min_confidence, 0.0, 1.0) : AfConfig{}.min_confidence;
}

void AfController::set_mode(AfMode mode) {
    if (status_ == AfStatus::BlockedNoActuator) return;
    // A repeated AF-S request starts a new shot. Repeated AF-C requests keep the lock.
    if (mode == mode_ && mode != AfMode::SingleShot) return;
    mode_ = mode;
    phase_ = Phase::Start;
    status_ = AfStatus::Idle;
}

AfCommand AfController::move_to(int target) {
    const int direction = (target > position_) - (target < position_);
    if (direction != 0) {
        if (direction_ != 0 && direction != direction_ &&
            reversals_ < std::numeric_limits<std::uint32_t>::max()) ++reversals_;
        direction_ = direction;
    }
    position_ = target;
    return {status_, position_, direction != 0, reversals_};
}

AfCommand AfController::begin_sweep() {
    phase_ = Phase::Coarse;
    status_ = AfStatus::Sweeping;
    best_sharpness_ = 0.0;
    best_position_ = capability_.min_pos;
    auto command = move_to(best_position_);
    // Establish the first sweep position before accepting any sharpness sample.
    command.move_lens = true;
    return command;
}

AfCommand AfController::step(const AfInput& input) {
    if (status_ == AfStatus::BlockedNoActuator || mode_ == AfMode::Off) {
        return {status_, position_, false, reversals_};
    }
    const bool fresh = !last_update_ns_ || input.now_ns > *last_update_ns_;
    if (fresh) last_update_ns_ = input.now_ns;
    if (input.subject_occluded) {
        status_ = AfStatus::FrozenOcclusion;
    } else if (!std::isfinite(input.confidence) || input.confidence < config_.min_confidence ||
               !std::isfinite(input.sharpness) || input.sharpness < 0.0) {
        status_ = AfStatus::HoldLowConfidence;
    } else if (fresh) {
        if (phase_ == Phase::Start) return begin_sweep();
        if (phase_ == Phase::Locked) {
            status_ = AfStatus::Locked;
            if (mode_ == AfMode::Continuous && input.now_ns - locked_ns_ >= config_.settle_hold_ns &&
                input.sharpness < config_.unlock_ratio * best_sharpness_) {
                return begin_sweep();
            }
        } else if (phase_ == Phase::Verify) {
            if (best_sharpness_ <= 0.0 || input.sharpness < config_.lock_ratio * best_sharpness_) {
                return begin_sweep();
            }
            phase_ = Phase::Locked;
            status_ = AfStatus::Locked;
            locked_ns_ = input.now_ns;
        } else {
            status_ = AfStatus::Sweeping;
            if (input.sharpness > best_sharpness_) {
                best_sharpness_ = input.sharpness;
                best_position_ = position_;
            }
            const int minimum = capability_.min_pos;
            const int maximum = capability_.max_pos;
            if (phase_ == Phase::Coarse) {
                if (position_ < maximum) {
                    return move_to(advance_position(position_, config_.coarse_step, minimum, maximum));
                }
                phase_ = Phase::Fine;
                fine_end_ = advance_position(best_position_, config_.coarse_step, minimum, maximum);
                return move_to(advance_position(best_position_, -config_.coarse_step, minimum, maximum));
            }
            if (position_ < fine_end_) {
                return move_to(advance_position(position_, config_.fine_step, minimum, fine_end_));
            }
            phase_ = Phase::Verify;
            return move_to(best_position_);
        }
    }
    return {status_, position_, false, reversals_};
}

AfBenchResult run_p8a_af_bench() {
    constexpr std::uint64_t ms = 1'000'000;
    constexpr auto sample_ns = 20 * ms;
    constexpr auto deadline_ns = 2'000 * ms;
    constexpr auto hold_ns = 500 * ms;
    constexpr int min_pos = 0, max_pos = 96;
    AfBenchResult result{};
    AfController fixed;
    fixed.set_mode(AfMode::Continuous);
    const auto blocked = fixed.step({1.0, 1.0, false, 0});
    result.fixed_focus_blocked = fixed.status() == AfStatus::BlockedNoActuator && !blocked.move_lens;

    AfController motor({true, min_pos, max_pos, "simulated"});
    motor.set_mode(AfMode::Continuous);
    int position = min_pos;
    std::uint64_t now_ns = 0;
    const auto take_sample = [&](int peak, bool occluded) {
        const auto command = motor.step({lens_sharpness(position, peak), 1.0, occluded, now_ns});
        if (command.move_lens) position = command.target_pos;
        result.positions_in_range = result.positions_in_range &&
            command.target_pos >= min_pos && command.target_pos <= max_pos;
        result.reversals = command.reversals;
        return command;
    };

    for (int trial = 0; trial <= 20; ++trial) {
        const int peak = trial % 2 == 0 ? 21 : 75;
        const auto reference_peak = lens_sharpness(peak, peak);
        bool has_stable = false;
        std::uint64_t stable_from = 0;
        bool recovered = false;
        for (std::uint64_t elapsed = 0; elapsed <= deadline_ns + hold_ns; elapsed += sample_ns) {
            const double measured = lens_sharpness(position, peak);
            const auto command = take_sample(peak, false);
            if (command.status == AfStatus::Locked && !command.move_lens && measured >= 0.90 * reference_peak) {
                if (!has_stable) {
                    has_stable = true;
                    stable_from = elapsed;
                }
                if (elapsed - stable_from >= hold_ns && stable_from <= deadline_ns) {
                    recovered = true;
                    if (trial != 0) result.worst_recovery_ns = std::max(result.worst_recovery_ns, stable_from);
                }
            } else {
                has_stable = false;
            }
            now_ns += sample_ns;
            if (recovered) break;
        }
        if (trial != 0) {
            ++result.trials;
            if (recovered) ++result.passed_trials;
        }
    }
    const int frozen_pos = position;
    result.occlusion_frozen = true;
    for (int frame = 0; frame < 40; ++frame, now_ns += sample_ns) {
        const auto command = take_sample(75, true);
        result.occlusion_frozen = result.occlusion_frozen && command.status == AfStatus::FrozenOcclusion &&
            !command.move_lens && command.target_pos == frozen_pos;
    }
    return result;
}

}  // namespace pocket::focus
