#pragma once

#include "quality/sharpness.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace pocket::stabilization {

struct HorizonEstimate {
    double roll_deg{};
    double confidence{};
    std::size_t edge_pixels{};
    bool valid{};
};

// Positive roll means the edge slopes down toward the right in image coordinates.
class HorizonEstimator {
public:
    HorizonEstimate estimate_y_plane(const std::uint8_t* y_plane, int width, int height, int stride,
                                     std::optional<quality::Rect> exclude_roi = std::nullopt);

private:
    std::vector<float> down_, tmp_, smooth_;
    std::vector<float> col_sum_;
};

HorizonEstimate estimate_horizon_y_plane(const std::uint8_t* y_plane, int width, int height,
                                          int stride, std::optional<quality::Rect> exclude_roi = std::nullopt);

struct ImageAngleRow {
    std::size_t sample_id{};
    double expected_roll_deg{};
    HorizonEstimate estimate;
    double cpu_us{};
};

void write_image_angle_csv(const std::string& path, const std::vector<ImageAngleRow>& rows);

}  // namespace pocket::stabilization
