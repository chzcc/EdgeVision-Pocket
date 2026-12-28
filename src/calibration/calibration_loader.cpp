#include "calibration/calibration_loader.hpp"

#include <array>
#include <cmath>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>
#include <utility>

namespace pocket::calibration {
namespace {

constexpr std::array<const char*, 17> keys{
    "calibration_id", "nominal", "width", "height", "fx", "fy", "cx", "cy",
    "k1", "k2", "p1", "p2", "k3", "yaw_sign", "pitch_sign", "rotate_180", "mirror_x"
};
constexpr std::array<const char*, 5> distortion_keys{"k1", "k2", "p1", "p2", "k3"};

std::string trim(const std::string& value) {
    constexpr auto whitespace = " \t\r";
    const auto first = value.find_first_not_of(whitespace);
    if (first == std::string::npos) return {};
    return value.substr(first, value.find_last_not_of(whitespace) - first + 1);
}

template <typename Number>
bool parse_number(const std::string& value, Number& number) {
    std::istringstream input(value);
    input.imbue(std::locale::classic());
    input >> std::noskipws >> number;
    return !input.fail() && input.eof() && std::isfinite(number);
}

bool parse_bool(const std::string& value, bool& output) {
    if (value != "true" && value != "false") return false;
    output = value == "true";
    return true;
}

}  // namespace

CalibrationLoadResult load_calibration_yaml(const std::string& path, const std::string& expected_id,
                                            bool expected_rotate_180, bool expected_mirror_x) {
    const auto fail = [&](std::string reason) -> CalibrationLoadResult {
        return {false, path + ": " + reason, std::nullopt};
    };
    std::ifstream input(path);
    if (!input) return fail("cannot open calibration");

    std::map<std::string, std::string> values;
    std::string line;
    for (std::size_t number = 1; std::getline(input, line); ++number) {
        const auto hash = line.find('#');
        if (hash != std::string::npos) {
            if (hash > 0 && !std::isspace(static_cast<unsigned char>(line[hash - 1]))) {
                return fail("inline comment must be preceded by whitespace at line " + std::to_string(number));
            }
            line = line.substr(0, hash);
        }
        line = trim(line);
        if (line.empty()) continue;
        const auto colon = line.find(':');
        if (colon == std::string::npos || line.find(':', colon + 1) != std::string::npos)
            return fail("expected key: value at line " + std::to_string(number));
        if (colon + 1 < line.size() && !std::isspace(static_cast<unsigned char>(line[colon + 1])))
            return fail("expected whitespace after ':' at line " + std::to_string(number));
        auto key = trim(line.substr(0, colon));
        auto value = trim(line.substr(colon + 1));
        bool known = false;
        for (const auto* allowed : keys) {
            if (key == allowed) {
                known = true;
                break;
            }
        }
        if (!known) return fail("unknown key '" + key + "'");
        if (value.empty()) return fail("empty value for " + key);
        if (!values.emplace(key, std::move(value)).second) return fail("duplicate key " + key);
    }
    if (input.bad() || !input.eof()) return fail("error reading calibration");
    for (const auto* key : keys) {
        if (values.count(key) == 0) return fail(std::string("missing key ") + key);
    }

    CalibrationConfig config{};
    auto& camera = config.intrinsics;
    const auto number = [&](const char* key, auto& result) {
        return parse_number(values.at(key), result);
    };
    if (!number("width", camera.width) || !number("height", camera.height) ||
        camera.width <= 0 || camera.height <= 0) return fail("invalid width or height");
    if (!number("fx", camera.fx) || !number("fy", camera.fy) || camera.fx <= 0 || camera.fy <= 0)
        return fail("invalid fx or fy");
    if (!number("cx", camera.cx) || !number("cy", camera.cy) || camera.cx < 0 || camera.cy < 0 ||
        camera.cx >= camera.width || camera.cy >= camera.height) return fail("invalid cx or cy");
    for (std::size_t i = 0; i < distortion_keys.size(); ++i) {
        if (!number(distortion_keys[i], camera.dist[i]))
            return fail(std::string("invalid ") + distortion_keys[i]);
    }
    const auto sign = [&](const char* key, int& result) {
        return number(key, result) && (result == -1 || result == 1);
    };
    if (!sign("yaw_sign", config.direction.yaw_sign) || !sign("pitch_sign", config.direction.pitch_sign))
        return fail("invalid yaw_sign or pitch_sign");
    if (!parse_bool(values.at("nominal"), config.nominal) ||
        !parse_bool(values.at("rotate_180"), config.rotate_180) ||
        !parse_bool(values.at("mirror_x"), config.mirror_x)) return fail("invalid boolean value");

    camera.calibration_id = values.at("calibration_id");
    if (camera.calibration_id != expected_id) return fail("calibration_id mismatch");
    if (config.rotate_180 != expected_rotate_180) return fail("rotate_180 mismatch");
    if (config.mirror_x != expected_mirror_x) return fail("mirror_x mismatch");
    camera.rotate_180 = config.rotate_180;
    camera.mirror_x = config.mirror_x;
    return {true, {}, std::move(config)};
}

}  // namespace pocket::calibration
