#include "system/power_governor.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
using namespace pocket::system;
constexpr std::uint64_t second = 1'000'000'000;

#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    std::exit(EXIT_FAILURE); \
} } while (false)

void power_tiers() {
    PowerGovernor governor;
    PowerInputs input;
    input.live = false;
    auto policy = governor.update(0, input);
    CHECK(policy.tier == PowerTier::Standby && !policy.bpu_hz && !policy.jpeg_hz && !policy.iq_hz);
    input.live = input.empty = true;
    CHECK(governor.update(0, input).tier == PowerTier::Active);
    CHECK(governor.update(2 * second - 1, input).tier == PowerTier::Active);
    policy = governor.update(2 * second, input);
    CHECK(policy.tier == PowerTier::Eco && policy.bpu_hz == 10 && policy.jpeg_hz == 4 && policy.iq_hz == 2);
    policy = governor.update(10 * second, input);
    CHECK(policy.tier == PowerTier::DeepEco && policy.bpu_hz == 3 && policy.jpeg_hz == 2 && policy.iq_hz == 1);

    LumaMotionSample sample;
    std::array<std::uint8_t, 40 * 24> luma{};
    luma.fill(40);
    CHECK(!frame_motion_wakeup(luma.data(), 32, 24, 40, sample));
    luma.fill(42);
    CHECK(!frame_motion_wakeup(luma.data(), 32, 24, 40, sample));
    for (int y = 0; y < 24; ++y) {
        for (int x = 8; x < 24; ++x) luma[y * 40 + x] = 80;
    }
    input.motion = frame_motion_wakeup(luma.data(), 32, 24, 40, sample);
    CHECK(input.motion && governor.update(10 * second + 1, input).tier == PowerTier::Active);
    CHECK(!frame_motion_wakeup(luma.data(), 32, 24, 40, sample));
    input.motion = false;
    input.locked = input.inside_deadzone = true;
    CHECK(governor.update(11 * second, input).tier == PowerTier::Active);
    CHECK(governor.update(12'500'000'000, input).tier == PowerTier::Active);
    policy = governor.update(12'500'000'001, input);
    CHECK(policy.tier == PowerTier::SteadyLocked && policy.bpu_hz == 15 &&
          policy.jpeg_hz == 10 && policy.iq_hz == 5);
    input.following = true;
    policy = governor.update(25 * second, input);
    CHECK(policy.tier == PowerTier::Follow && policy.bpu_hz == 30 && policy.iq_hz == 10);
    input.recording = true;
    policy = governor.update(26 * second, input);
    CHECK(policy.tier == PowerTier::Recording && policy.bpu_hz == 30 && policy.iq_hz == 5);
    input.locked = input.recording = input.following = false;
    input.preset = true;
    CHECK(governor.update(50 * second, input).tier == PowerTier::Active);
}

void thermal_policy() {
    PowerGovernor governor;
    PowerInputs input;
    input.soc_temp_c = 70;
    auto policy = governor.update(0, input);
    CHECK(policy.thermal == ThermalState::Warm && !policy.diagnostics &&
          policy.jpeg_hz == 10 && policy.optional_imaging);
    input.soc_temp_c = 85;
    CHECK(governor.update(2 * second - 1, input).thermal == ThermalState::Warm);
    input.soc_temp_c = 78;
    policy = governor.update(2 * second, input);
    CHECK(policy.thermal == ThermalState::Hot && policy.jpeg_hz == 5 && policy.optional_imaging);
    for (std::uint64_t i = 21; i < 60; ++i) {
        input.soc_temp_c = 78 + 1.4 * std::sin(static_cast<double>(i)) + (i % 2 ? 0.2 : -0.2);
        CHECK(governor.update(i * second / 10, input).thermal == ThermalState::Hot);
    }
    input.soc_temp_c = 84;
    policy = governor.update(6 * second, input);
    CHECK(policy.thermal == ThermalState::Critical && !policy.optional_imaging && policy.bpu_hz == 10);
    input.recording = true;
    CHECK(governor.update(7 * second, input).bpu_hz == 30);
    input.recording = false;
    input.following = true;
    CHECK(governor.update(7 * second + 1, input).bpu_hz == 30);
    input.soc_temp_c = 78.9;
    CHECK(governor.update(8 * second - 1, input).thermal == ThermalState::Critical);
    CHECK(governor.update(8 * second, input).thermal == ThermalState::Hot);
    input.soc_temp_c.reset();
    CHECK(governor.update(10 * second, input).thermal == ThermalState::Hot);
    input.soc_temp_c = 74;
    CHECK(governor.update(11 * second, input).thermal == ThermalState::Warm);
    input.soc_temp_c = 66;
    CHECK(governor.update(13 * second, input).thermal == ThermalState::Normal);
}

void deadlines() {
    CadenceDeadline cadence;
    CHECK(!cadence.take(0, 0));
    CHECK(cadence.take(0, 10));
    CHECK(cadence.take(110'000'000, 10));
    CHECK(cadence.take(200'000'000, 10));
    CHECK(cadence.take(555'000'000, 10));
    CHECK(!cadence.take(556'000'000, 10));
    CHECK(cadence.take(600'000'000, 10));
    CHECK(!cadence.take(601'000'000, 2));
    CHECK(cadence.take(602'000'000, 30));
}
}  // namespace

int main() {
    power_tiers();
    thermal_policy();
    deadlines();
}
