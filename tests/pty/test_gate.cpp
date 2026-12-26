#include "control/gate.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {

using pocket::control::AxisRates;
using pocket::control::Gate;
using pocket::control::GateConfig;
using pocket::control::JointAngles;

bool operator==(AxisRates a, AxisRates b) {
    return a.pitch == b.pitch && a.yaw == b.yaw;
}

bool operator!=(AxisRates a, AxisRates b) {
    return !(a == b);
}

Gate dual_gate() {
    GateConfig config;
    config.allowed = {true, true};
    return Gate(config);
}

constexpr std::uint64_t ms = 1'000'000;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Counts {
    int after_cancel{};
    int after_timeout{};
    int after_overrun{};
};

// Positive control before every revocation: returning zero unconditionally must fail.
void activate(Gate& gate, std::uint64_t t) {
    gate.connect(t);
    require(!gate.arm(gate.epoch(), t), "armed before first reply");
    gate.feedback(t, true);
    require(gate.arm(gate.epoch(), t), "failed to arm");
    require(gate.submit(gate.epoch(), {-7, 6}, t, t + 50 * ms), "failed to submit");
    require(gate.decide(t, 0) == AxisRates{} && gate.decide(t, 1) == AxisRates{-2, 2}, "initial tick");
}

void cancellation(std::uint64_t t, Counts& counts) {
    auto gate = dual_gate();
    activate(gate, t);
    const auto old = gate.epoch();
    gate.cancel();
    require(!gate.faulted() && old != gate.epoch(), "cancel epoch");
    counts.after_cancel += gate.decide(t + ms, 1) != AxisRates{};
    require(!gate.arm(old, t + ms), "late arm");
    require(gate.arm(gate.epoch(), t + 2 * ms), "explicit rearm");
    require(!gate.submit(old, {9, 6}, t + 3 * ms, t + 15 * ms), "late callback");
    require(!gate.submit(gate.epoch(), {8, 6}, t + ms, t + 15 * ms), "pre-arm frame");
    counts.after_cancel += gate.decide(t + 3 * ms, 1) != AxisRates{};
    require(gate.submit(gate.epoch(), {5, 6}, t + 4 * ms, t + 10 * ms), "fresh callback");
    require(gate.decide(t + 4 * ms, 1) == AxisRates{2, 2}, "fresh authorization");
}

void expiry(std::uint64_t t, Counts& counts) {
    auto gate = dual_gate();
    activate(gate, t);
    const auto old = gate.epoch();
    require(gate.submit(old, {2, 6}, t + ms, t + 12 * ms), "second frame");
    require(!gate.submit(old, {3, 6}, t + ms, t + 99 * ms), "duplicate renewal");
    require(!gate.submit(old, {4, 6}, t, t + 99 * ms), "reordered frame");
    require(gate.decide(t + 12 * ms - 1, 1) == AxisRates{0, 4}, "premature expiry");
    counts.after_timeout += gate.decide(t + 12 * ms, 1) != AxisRates{};
    require(!gate.faulted() && gate.epoch() != old, "intent expiry");
    require(!gate.submit(old, {8, 6}, t + 13 * ms, t + 18 * ms), "late intent");
    counts.after_timeout += gate.decide(t + 14 * ms, 1) != AxisRates{};

    activate(gate, t);
    const auto epoch = gate.epoch();
    require(gate.decide(t + 30 * ms - 1, 1) == AxisRates{-7, 6}, "premature reply timeout");
    counts.after_timeout += gate.decide(t + 30 * ms, 1) != AxisRates{};
    gate.feedback(t + 31 * ms, true);
    gate.cancel();
    require(gate.faulted() && gate.epoch() != epoch, "lost fault priority");
    require(!gate.arm(gate.epoch(), t + 31 * ms), "rearmed during fault");
    counts.after_timeout += gate.decide(t + 32 * ms, 1) != AxisRates{};
}

void missed_ticks(std::uint64_t t, Counts& counts) {
    auto gate = dual_gate();
    activate(gate, t);
    const auto old = gate.epoch();
    counts.after_overrun += gate.decide(t + 20 * ms, 2) != AxisRates{};
    require(gate.epoch() != old && !gate.faulted(), "overrun epoch");
    gate.feedback(t + 21 * ms, true);
    require(!gate.submit(old, {5, 6}, t + 21 * ms, t + 40 * ms), "expired epoch");
    counts.after_overrun += gate.decide(t + 22 * ms, 1) != AxisRates{};
}

void authorization_and_slew() {
    GateConfig config;
    config.allowed = {true, false};
    config.pitch.max_rate_ddeg_s = 4;
    Gate pitch_only(config);
    pitch_only.connect(0);
    pitch_only.feedback(0, true);
    const auto epoch = pitch_only.epoch();
    require(pitch_only.arm(epoch, 0), "pitch arm");
    require(!pitch_only.submit(epoch, {4, 1}, 0, 20 * ms), "unauthorized yaw");
    require(pitch_only.submit(epoch, {32767, 0}, 0, 20 * ms), "pitch submit");
    require(pitch_only.decide(0, 1) == AxisRates{2, 0}, "pitch only");

    config.allowed = {false, true};
    Gate yaw_only(config);
    yaw_only.connect(0);
    yaw_only.feedback(0, true);
    require(yaw_only.arm(yaw_only.epoch(), 0), "yaw arm");
    require(!yaw_only.submit(yaw_only.epoch(), {-1, 2}, 0, 20 * ms), "unauthorized pitch");

    config.allowed = {true, true};
    config.yaw.max_accel_ddeg_s2 = 400;
    config.yaw.max_rate_ddeg_s = 9;
    Gate gate(config);
    gate.connect(0);
    gate.feedback(0, true);
    require(gate.arm(gate.epoch(), 0), "dual arm");
    require(gate.submit(gate.epoch(), {32767, -32768}, 0, 25 * ms), "dual submit");
    const auto first = gate.decide(0, 1);
    require(first == AxisRates{2, -4}, "first step");
    require(gate.valid_for_write(ms, first), "write recheck");
    require(!gate.valid_for_write(ms, {2, 0}), "wrong yaw");
    require(gate.decide(5 * ms, 1) == AxisRates{3, -6}, "half period");
    require(gate.decide(15 * ms, 1) == AxisRates{4, -9}, "rate caps");
    require(!gate.valid_for_write(25 * ms, {4, -9}), "stale write");
    require(gate.decide(25 * ms, 1) == AxisRates{}, "expiry at write");
}

void require_invalid_config(GateConfig config) {
    try {
        Gate gate(config);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("invalid gate config accepted");
}

void config_boundaries() {
    for (auto axis : {&GateConfig::pitch, &GateConfig::yaw}) {
        GateConfig config;
        auto& limits = config.*axis;
        limits.max_rate_ddeg_s = -1;
        require_invalid_config(config);
        limits.max_rate_ddeg_s = 0;
        limits.max_accel_ddeg_s2 = -1;
        require_invalid_config(config);
        limits.max_accel_ddeg_s2 = 0;
        limits.min_joint_cdeg = 1;
        limits.max_joint_cdeg = 0;
        require_invalid_config(config);
        limits.min_joint_cdeg = 0;
        Gate valid(config);
        config.feedback_timeout_ns = 0;
        require_invalid_config(config);
    }

    GateConfig config;
    config.allowed = {true, true};
    config.pitch.max_accel_ddeg_s2 = 0;
    Gate gate(config);
    gate.connect(0);
    gate.feedback(0, true);
    require(gate.arm(gate.epoch(), 0), "zero accel arm");
    require(gate.submit(gate.epoch(), {-7, 6}, 0, 25 * ms), "zero accel submit");
    require(gate.decide(0, 1) == AxisRates{0, 2}, "zero accel first step");
    require(gate.decide(10 * ms, 1) == AxisRates{0, 4}, "zero accel drift");
}

void missing_joints() {
    for (auto axis : {&GateConfig::pitch, &GateConfig::yaw}) {
        GateConfig config;
        config.allowed = {true, true};
        (config.*axis).soft_limit_enabled = true;
        Gate startup(config);
        startup.connect(0);
        startup.feedback(0, true);
        require(startup.faulted() && !startup.arm(startup.epoch(), 0), "missing first joints");

        Gate gate(config);
        gate.connect(ms);
        gate.feedback(ms, true, JointAngles{});
        const auto epoch = gate.epoch();
        require(gate.arm(epoch, ms), "joint feedback arm");
        require(gate.submit(epoch, {7, -6}, ms, 20 * ms), "joint feedback submit");
        const auto moving = gate.decide(ms, 1);
        require(moving == AxisRates{2, -2} && gate.valid_for_write(ms, moving), "moving");
        gate.feedback(2 * ms, true);
        require(gate.faulted() && gate.epoch() != epoch, "missing joints during motion");
        require(!gate.valid_for_write(2 * ms, moving), "stale joints allowed write");
        gate.cancel();
        gate.feedback(3 * ms, true, JointAngles{});
        require(gate.faulted() && gate.decide(3 * ms, 1) == AxisRates{}, "joint fault latch");
    }
}

void replaced_intent() {
    auto gate = dual_gate();
    activate(gate, 0);
    const auto epoch = gate.epoch();
    const auto sampled = gate.decide(10 * ms, 1);
    require(sampled == AxisRates{-4, 4} && gate.valid_for_write(10 * ms, sampled), "sample");
    require(!gate.submit(epoch, {7, -6}, 0, 40 * ms), "duplicate source");
    require(gate.valid_for_write(10 * ms, sampled), "rejected submit invalidated sample");

    // The replacement was captured before the tick but arrived after it.
    require(gate.submit(epoch, {7, -6}, 5 * ms, 40 * ms), "replacement");
    require(!gate.valid_for_write(11 * ms, sampled), "superseded sample accepted");
    const auto fresh = gate.decide(20 * ms, 1);
    require(fresh == AxisRates{-2, 2} && gate.valid_for_write(20 * ms, fresh), "fresh sample");
    require(gate.submit(epoch, {7, -6}, 20 * ms, 40 * ms), "same target replacement");
    require(!gate.valid_for_write(20 * ms, fresh), "same target reused sample");
    gate.cancel();
    require(!gate.valid_for_write(20 * ms, fresh), "revoked sample accepted");
}

void soft_limits() {
    GateConfig config;
    config.allowed = {true, true};
    config.pitch.soft_limit_enabled = true;
    config.yaw.soft_limit_enabled = true;
    Gate gate(config);
    for (const int sign : {-1, 1}) {
        const auto edge = static_cast<std::int16_t>(sign * 2000);
        const auto beyond = static_cast<std::int16_t>(sign * 2001);
        const auto outward = static_cast<std::int16_t>(sign * 5);
        const auto inward = static_cast<std::int16_t>(-outward);
        gate.connect(0);
        gate.feedback(0, true, JointAngles{edge, 0});
        auto epoch = gate.epoch();
        require(gate.arm(epoch, 0), "limit arm");
        require(gate.submit(epoch, {outward, 5}, 0, 20 * ms), "edge request");
        require(gate.decide(0, 1) == AxisRates{} && gate.epoch() != epoch, "pitch edge");

        epoch = gate.epoch();
        require(gate.arm(epoch, ms), "limit rearm");
        require(gate.submit(epoch, {inward, outward}, ms, 20 * ms), "inward request");
        const auto moving = gate.decide(ms, 1);
        require(moving.pitch * sign < 0 && moving.yaw * sign > 0, "inward blocked");
        gate.feedback(2 * ms, true, JointAngles{edge, beyond});
        require(gate.epoch() != epoch && !gate.valid_for_write(2 * ms, moving), "yaw revoked");
        require(gate.decide(2 * ms, 1) == AxisRates{}, "yaw stop");

        epoch = gate.epoch();
        require(gate.arm(epoch, 3 * ms), "outside rearm");
        require(gate.submit(epoch, {5, 0}, 3 * ms, 20 * ms), "zero yaw request");
        require(gate.decide(3 * ms, 1) == AxisRates{} && gate.epoch() != epoch, "outside zero");
    }
}

void connection_cases() {
    auto gate = dual_gate();
    require(!gate.arm(gate.epoch(), 0) && gate.decide(0, 1) == AxisRates{}, "offline motion");
    gate.connect(0);
    require(gate.decide(29 * ms, 1) == AxisRates{} && !gate.faulted(), "awaiting first packet");
    gate.feedback(30 * ms, true);
    require(gate.faulted(), "late first reply hid timeout");
    activate(gate, 100 * ms);
    const auto old = gate.epoch();
    gate.disconnect();
    require(gate.faulted() && gate.epoch() != old, "disconnect");
    gate.connect(102 * ms);
    require(!gate.faulted() && !gate.arm(gate.epoch(), 102 * ms), "stale feedback");
    gate.feedback(103 * ms, true);
    require(!gate.arm(old, 103 * ms) && gate.decide(103 * ms, 1) == AxisRates{}, "reconnect");
    require(gate.arm(gate.epoch(), 104 * ms), "new connection");
    require(!gate.submit(old, {7, 6}, 105 * ms, 110 * ms), "old connection frame");
    gate.feedback(106 * ms, false);
    gate.cancel();
    require(gate.faulted() && gate.decide(107 * ms, 1) == AxisRates{}, "bad status");

    activate(gate, 200 * ms);
    gate.feedback(230 * ms, true);
    require(gate.faulted() && gate.decide(231 * ms, 1) == AxisRates{}, "late reply hid timeout");
    activate(gate, 300 * ms);
    gate.fault();
    require(gate.faulted() && gate.decide(301 * ms, 1) == AxisRates{}, "explicit fault");
    activate(gate, 400 * ms);
    require(gate.decide(399 * ms, 1) == AxisRates{} && gate.faulted(), "clock rollback");
    activate(gate, 500 * ms);
    require(gate.submit(gate.epoch(), {4, 6}, 510 * ms, 520 * ms), "queue future frame");
    require(gate.decide(501 * ms, 1) == AxisRates{} && gate.decide(511 * ms, 1) == AxisRates{},
            "future frame revived");
}

}  // namespace

int main() {
    try {
        authorization_and_slew();
        config_boundaries();
        missing_joints();
        replaced_intent();
        soft_limits();
        connection_cases();
        Counts counts;
        for (std::uint64_t i = 0; i < 10; ++i) {
            const auto t = i * 1'000'000'001;
            cancellation(t, counts);
            expiry(t, counts);
            missed_ticks(t, counts);
        }
        std::cout << "gate_simulated rounds=10 post_cancel_nonzero=" << counts.after_cancel
                  << " post_timeout_nonzero=" << counts.after_timeout
                  << " post_overrun_nonzero=" << counts.after_overrun << '\n';
        require(counts.after_cancel + counts.after_timeout + counts.after_overrun == 0,
                "unexpected nonzero motion");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
