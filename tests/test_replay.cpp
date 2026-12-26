#include "replay.hpp"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {

void check(bool ok, const char* message) {
    if (!ok) throw std::logic_error(message);
}

void run(const std::string& name, std::istream& input) {
    using namespace pocket;
    std::optional<Hardware> hw = Hardware{Axis::verified, Axis::verified, Axis::absent, "v1"};
    Inhibit expected = Inhibit::replay_only;
    if (name == "missing_config") {
        hw->calibration_id.clear();
        check(preflight(hw, "v1") == Inhibit::missing_config, "missing field");
        hw.reset();
        expected = Inhibit::missing_config;
    } else if (name == "unknown_axis") {
        hw->roll = Axis::unknown;
        expected = Inhibit::unknown_axis;
    } else if (name == "calibration_mismatch") {
        hw->calibration_id = "v2";
        expected = Inhibit::calibration_mismatch;
    } else {
        check(name == "simulation" || name == "bad_sample", "unknown test");
    }
    NullOutput output;
    const auto reason = preflight(hw, "v1");
    check(reason == expected, "wrong inhibit reason");
    if (name == "bad_sample") {
        std::string line;
        check(static_cast<bool>(std::getline(input, line)), "missing first sample");
        line.at(line.find("('") + 2 + 28) = '0';  // corrupt pitch, keep original CRC
        std::istringstream damaged(line);
        try {
            replay(damaged, reason, output);
            throw std::logic_error("accepted corrupted sample");
        } catch (const std::runtime_error&) {
            check(!output.last_inhibit, "corrupt sample delivered");
        }
    } else {
        const auto summary = replay(input, reason, output);
        check(output.last_inhibit == expected, "lost motion inhibit");
        check(summary.frames == 6 && summary.simulated_span.count() == 50, "replay clock");
        check(summary.first_pitch_cdeg == -21 && summary.last_pitch_cdeg == -10, "pitch");
    }
    std::cout << name << " serial_open_attempts=" << output.serial_open_attempts
              << " motion_commands=" << output.motion_commands << '\n';
    check(output.serial_open_attempts == 0 && output.motion_commands == 0, "unexpected output");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        check(argc == 3, "expected test name and fixture");
        std::ifstream input(argv[2]);
        run(argv[1], input);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
