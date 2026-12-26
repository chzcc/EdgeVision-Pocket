#include "replay.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: pocket_replay <uart-log-file>\n";
        return 2;
    }
    try {
        if (!std::filesystem::is_regular_file(argv[1])) {
            std::cerr << "Expected a regular offline log file\n";
            return 2;
        }
        std::ifstream input(argv[1]);
        pocket::NullOutput output;
        const auto reason = pocket::preflight(std::nullopt, "");
        const auto data = pocket::replay(input, reason, output);
        std::cout << "platform=" << POCKET_PLATFORM
                  << " mode=replay state=observe config=missing"
                  << " frames=" << data.frames
                  << " simulated_span_ms=" << data.simulated_span.count()
                  << " serial_open_attempts=" << output.serial_open_attempts
                  << " motion_commands=" << output.motion_commands
                  << " first_pitch_cdeg=" << data.first_pitch_cdeg
                  << " last_pitch_cdeg=" << data.last_pitch_cdeg << '\n';
    } catch (const std::exception& e) {
        std::cerr << "Replay failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
