#include "system/power_governor.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace pocket::system {
namespace {

constexpr std::uint64_t second_ns = 1'000'000'000;
constexpr std::array<double, 3> enter_c{70, 78, 84};
constexpr std::array<double, 3> exit_c{66, 74, 79};

std::uint64_t elapsed_while(std::optional<std::uint64_t>& since, bool condition, std::uint64_t now) {
    if (!condition) {
        since.reset();
        return 0;
    }
    if (!since) since = now;
    return now - *since;
}

}  // namespace

PowerPolicy PowerGovernor::update(std::uint64_t now, const PowerInputs& input) {
    if (last_update_ && now < *last_update_) {
        empty_since_.reset();
        steady_since_.reset();
        thermal_since_ = now;
    }
    last_update_ = now;
    if (!thermal_since_ || now - *thermal_since_ >= 2 * second_ns) {
        if (input.soc_temp_c && std::isfinite(*input.soc_temp_c)) {
            auto level = static_cast<std::size_t>(thermal_);
            const auto previous = level;
            while (level < enter_c.size() && *input.soc_temp_c >= enter_c[level]) ++level;
            while (level > 0 && *input.soc_temp_c <= exit_c[level - 1]) --level;
            if (level != previous) {
                thermal_ = static_cast<ThermalState>(level);
                thermal_since_ = now;
            }
        }
    }
    const bool protected_activity = input.locked || input.following || input.recording || input.preset;
    const auto empty_ns = elapsed_while(empty_since_, input.live && input.eco_enabled &&
        input.empty && !protected_activity && !input.motion, now);
    const auto steady_ns = elapsed_while(steady_since_, input.live && input.eco_enabled &&
        input.locked && input.inside_deadzone && !input.following && !input.recording && !input.preset, now);

    if (!input.live) return {PowerTier::Standby, thermal_};
    PowerPolicy policy{PowerTier::Active, thermal_, 30, 10, 10, true, true};
    if (input.recording) {
        policy.tier = PowerTier::Recording;
        policy.iq_hz = 5;
    } else if (input.following) {
        policy.tier = PowerTier::Follow;
    } else if (steady_ns > 1'500'000'000) {
        policy = {PowerTier::SteadyLocked, thermal_, 15, 10, 5, true, true};
    } else if (empty_ns >= 10 * second_ns) {
        policy = {PowerTier::DeepEco, thermal_, 3, 2, 1, true, true};
    } else if (empty_ns >= 2 * second_ns) {
        policy = {PowerTier::Eco, thermal_, 10, 4, 2, true, true};
    }

    if (thermal_ >= ThermalState::Warm) policy.diagnostics = false;
    if (thermal_ >= ThermalState::Hot) policy.jpeg_hz = std::min(policy.jpeg_hz, 5u);
    if (thermal_ == ThermalState::Critical) {
        policy.optional_imaging = false;
        if (!protected_activity) policy.bpu_hz = std::min(policy.bpu_hz, 10u);
    }
    return policy;
}

bool CadenceDeadline::take(std::uint64_t now, unsigned hz) {
    if (hz == 0) {
        reset();
        return false;
    }
    const auto period = std::max<std::uint64_t>(1, second_ns / hz);
    constexpr auto max_ns = std::numeric_limits<std::uint64_t>::max();
    if (!last_ns_ || now < *last_ns_ || hz > hz_) {
        due_ns_ = now;
    } else if (hz < hz_) {
        // Rephase to the slower rate starting at the most recent grant.
        due_ns_ = *last_ns_ + std::min(period, max_ns - *last_ns_);
    }
    hz_ = hz;
    if (now < due_ns_ || now == last_ns_) return false;
    const auto step = period - (now - due_ns_) % period;
    due_ns_ = now + std::min(step, max_ns - now);
    last_ns_ = now;
    return true;
}

bool frame_motion_wakeup(const std::uint8_t* y, int w, int h, int stride,
                         LumaMotionSample& previous, unsigned threshold) {
    if (!y || w <= 0 || h <= 0 || stride < w ||
        static_cast<std::uint64_t>(h - 1) * stride + (w - 1) >
            static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max())) {
        previous.initialized = false;
        return false;
    }
    unsigned difference = 0;
    std::size_t index = 0;
    for (int gy = 0; gy < 12; ++gy) {
        const auto row = (2 * gy + 1) * static_cast<std::int64_t>(h) / 24;
        for (int gx = 0; gx < 16; ++gx) {
            const auto col = (2 * gx + 1) * static_cast<std::int64_t>(w) / 32;
            const auto value = y[row * stride + col];
            difference += std::abs(static_cast<int>(value) - previous.pixels[index]);
            previous.pixels[index++] = value;
        }
    }
    const bool woke = previous.initialized && difference > 0 &&
        static_cast<std::uint64_t>(difference) >= static_cast<std::uint64_t>(threshold) * index;
    previous.initialized = true;
    return woke;
}

const char* power_tier_name(PowerTier tier) {
    switch (tier) {
        case PowerTier::Standby: return "standby";
        case PowerTier::DeepEco: return "deep_eco";
        case PowerTier::Eco: return "eco";
        case PowerTier::SteadyLocked: return "steady_locked";
        case PowerTier::Active: return "active";
        case PowerTier::Follow: return "follow";
        case PowerTier::Recording: return "recording";
    }
    return "standby";
}

const char* thermal_state_name(ThermalState state) {
    switch (state) {
        case ThermalState::Normal: return "normal";
        case ThermalState::Warm: return "warm";
        case ThermalState::Hot: return "hot";
        case ThermalState::Critical: return "critical";
    }
    return "normal";
}

}  // namespace pocket::system
