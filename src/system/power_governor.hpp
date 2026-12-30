#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace pocket::system {

enum class PowerTier { Standby, DeepEco, Eco, SteadyLocked, Active, Follow, Recording };
enum class ThermalState { Normal, Warm, Hot, Critical };

struct PowerInputs {
    bool live = true;
    bool empty = false;
    bool locked = false;
    bool inside_deadzone = false;
    bool following = false;
    bool recording = false;
    bool preset = false;
    bool motion = false;
    bool eco_enabled = true;
    std::optional<double> soc_temp_c{};
};

struct PowerPolicy {
    PowerTier tier = PowerTier::Standby;
    ThermalState thermal = ThermalState::Normal;
    unsigned bpu_hz = 0;
    unsigned jpeg_hz = 0;
    unsigned iq_hz = 0;
    bool diagnostics = false;
    bool optional_imaging = false;
};

class PowerGovernor {
public:
    PowerPolicy update(std::uint64_t now_ns, const PowerInputs& input);

private:
    std::optional<std::uint64_t> empty_since_, steady_since_, last_update_, thermal_since_;
    ThermalState thermal_ = ThermalState::Normal;
};

class CadenceDeadline {
public:
    bool take(std::uint64_t now_ns, unsigned hz);
    void reset() { *this = {}; }

private:
    unsigned hz_ = 0;
    std::uint64_t due_ns_ = 0;
    std::optional<std::uint64_t> last_ns_;
};

struct LumaMotionSample {
    std::array<std::uint8_t, 16 * 12> pixels{};
    bool initialized = false;
};

bool frame_motion_wakeup(const std::uint8_t* y, int w, int h, int stride,
                         LumaMotionSample& previous, unsigned threshold = 6);
const char* power_tier_name(PowerTier tier);
const char* thermal_state_name(ThermalState state);

}  // namespace pocket::system
