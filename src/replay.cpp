#include "replay.hpp"

#include <array>
#include <charconv>
#include <cstdint>
#include <stdexcept>
#include <string_view>

namespace pocket {
namespace {

// Original Python tuple logs contain no receive times. Use a synthetic 10 ms
// interval for deterministic tests. This does not measure the historical rate.
class SimClock {
public:
    std::chrono::milliseconds now() const { return elapsed_; }
    void tick() { elapsed_ += std::chrono::milliseconds{10}; }

private:
    std::chrono::milliseconds elapsed_{0};
};

// P0 accepts complete XF(A5) responses only. Stream reassembly belongs to P1.
int pitch_cdeg(std::string_view line) {
    const auto start = line.find("('");
    const auto invalid = std::runtime_error("invalid XF reply");
    if (start == line.npos) throw invalid;
    line.remove_prefix(start + 2);
    std::array<unsigned, 26> bytes{};
    if (line.find('\'') != 2 * bytes.size()) throw invalid;
    std::uint16_t crc = 0;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        const auto* begin = line.data() + i * 2;
        const auto parsed = std::from_chars(begin, begin + 2, bytes[i], 16);
        if (parsed.ec != std::errc{} || parsed.ptr != begin + 2) throw invalid;
        if (i >= 24) continue;
        crc ^= static_cast<std::uint16_t>(bytes[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
        }
    }
    if (bytes[0] != 0xb5 || bytes[1] != 0x9a ||
        crc != (bytes[24] << 8 | bytes[25])) throw invalid;
    const auto value = static_cast<int>(bytes[14] | (bytes[15] << 8));
    return value < 32768 ? value : value - 65536;
}

}  // namespace

Inhibit preflight(const std::optional<Hardware>& hardware, const std::string& expected_id) {
    if (!hardware || hardware->calibration_id.empty() || expected_id.empty()) {
        return Inhibit::missing_config;
    }
    if (hardware->yaw == Axis::unknown || hardware->pitch == Axis::unknown ||
        hardware->roll == Axis::unknown) {
        return Inhibit::unknown_axis;
    }
    if (hardware->calibration_id != expected_id) return Inhibit::calibration_mismatch;
    return Inhibit::replay_only;
}

ReplaySummary replay(std::istream& samples, Inhibit reason, NullOutput& output) {
    SimClock clock;
    ReplaySummary result;
    std::string line;
    while (std::getline(samples, line)) {
        if (line.empty() || line == "\r") continue;
        const auto pitch = pitch_cdeg(line);
        if (result.frames == 0) result.first_pitch_cdeg = pitch;
        result.last_pitch_cdeg = pitch;
        result.simulated_span = clock.now();
        output.observe(reason);
        ++result.frames;
        clock.tick();
    }
    if (!samples.eof() || result.frames == 0) throw std::runtime_error("empty or unreadable log");
    if (output.serial_open_attempts || output.motion_commands) {
        throw std::logic_error("unexpected output in replay");
    }
    return result;
}

}  // namespace pocket
