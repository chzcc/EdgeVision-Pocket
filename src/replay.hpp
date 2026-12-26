#pragma once

#include <chrono>
#include <cstddef>
#include <istream>
#include <optional>
#include <string>

namespace pocket {

enum class Axis { unknown, absent, verified };

// In-memory P0 preflight data only. Never infer axis availability from telemetry.
struct Hardware {
    Axis yaw = Axis::unknown;
    Axis pitch = Axis::unknown;
    Axis roll = Axis::unknown;
    std::string calibration_id;
};

enum class Inhibit { missing_config, unknown_axis, calibration_mismatch, replay_only };
Inhibit preflight(const std::optional<Hardware>& hardware, const std::string& expected_id);

struct ReplaySummary {
    std::size_t frames = 0;
    std::chrono::milliseconds simulated_span{0};
    int first_pitch_cdeg = 0;
    int last_pitch_cdeg = 0;
};

// There is deliberately no real serial backend in the P0 binary.
struct NullOutput {
    std::size_t serial_open_attempts = 0;
    std::size_t motion_commands = 0;
    std::optional<Inhibit> last_inhibit;
    void observe(Inhibit reason) { last_inhibit = reason; }
    void open_serial() { ++serial_open_attempts; }
    void send_motion() { ++motion_commands; }
};

ReplaySummary replay(std::istream& samples, Inhibit reason, NullOutput& output);

}  // namespace pocket
