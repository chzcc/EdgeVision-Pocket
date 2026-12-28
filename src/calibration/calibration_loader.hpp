#pragma once

#include "calibration/camera_model.hpp"

#include <optional>
#include <string>

namespace pocket::calibration {

struct CalibrationConfig {
    CameraIntrinsics intrinsics;
    AxisDirection direction;
    bool nominal{};
    bool rotate_180{};
    bool mirror_x{};
};

struct CalibrationLoadResult {
    bool ok{};
    std::string error;
    std::optional<CalibrationConfig> config;
};

CalibrationLoadResult load_calibration_yaml(const std::string& path, const std::string& expected_id,
                                            bool expected_rotate_180, bool expected_mirror_x);

}  // namespace pocket::calibration
