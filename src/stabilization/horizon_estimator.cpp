#include "stabilization/horizon_estimator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <vector>

namespace pocket::stabilization {
namespace {

constexpr int zero_bin = 60;
constexpr int bins_per_degree = 2;
constexpr int bin_count = 2 * zero_bin + 1;
constexpr double pi = 3.14159265358979323846;

struct AngleBin {
    double weight{};
    double weighted_angle{};
};

}  // namespace

HorizonEstimate estimate_horizon_y_plane(const std::uint8_t* y_plane, int width, int height,
                                          int stride, std::optional<quality::Rect> exclude_roi) {
    if (!y_plane || width < 6 || height < 6 || stride < width) return {};
    const auto last_byte = static_cast<std::uint64_t>(height - 1) * stride + (width - 1);
    if (last_byte > static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max())) return {};

    // Isotropic 2x2 downsample + separable [1, 2, 1] 2D blur removes staircase aliasing without
    // biasing steep edges into shallow bins.
    const int w2 = width / 2;
    const int h2 = height / 2;
    if (w2 < 5 || h2 < 5) return {};
    std::vector<float> down(static_cast<std::size_t>(w2) * h2);
    for (int y = 0; y < h2; ++y) {
        const auto* r0 = y_plane + static_cast<std::size_t>(2 * y) * stride;
        const auto* r1 = r0 + stride;
        auto* out = down.data() + static_cast<std::size_t>(y) * w2;
        for (int x = 0; x < w2; ++x) {
            out[x] = 0.25f * static_cast<float>(r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]);
        }
    }
    // Run three isotropic 5x5 box-blur passes (O(N) sliding window on the 2x2 downsampled image)
    // to approximate a wide isotropic Gaussian (sigma ~3.2 downsampled px / ~6.4 full-res px).
    // This eliminates shallow-angle staircase aliasing while measuring steep angles accurately so
    // |angle| > 30 deg is cleanly rejected instead of clamped into shallow bins.
    constexpr int box_r = 2;
    std::vector<float> tmp(down.size());
    std::vector<float> smooth(down.size());
    const auto box_pass = [&](const std::vector<float>& input, std::vector<float>& output) {
        const float inv = 1.0f / static_cast<float>(2 * box_r + 1);
        for (int y = 0; y < h2; ++y) {
            const auto* src = input.data() + static_cast<std::size_t>(y) * w2;
            auto* dst = tmp.data() + static_cast<std::size_t>(y) * w2;
            float sum = 0.0f;
            for (int k = -box_r; k <= box_r; ++k) sum += src[std::clamp(k, 0, w2 - 1)];
            for (int x = 0; x < w2; ++x) {
                dst[x] = sum * inv;
                sum += src[std::clamp(x + box_r + 1, 0, w2 - 1)] - src[std::clamp(x - box_r, 0, w2 - 1)];
            }
        }
        for (int x = 0; x < w2; ++x) {
            float sum = 0.0f;
            for (int k = -box_r; k <= box_r; ++k) sum += tmp[static_cast<std::size_t>(std::clamp(k, 0, h2 - 1)) * w2 + x];
            for (int y = 0; y < h2; ++y) {
                output[static_cast<std::size_t>(y) * w2 + x] = sum * inv;
                sum += tmp[static_cast<std::size_t>(std::clamp(y + box_r + 1, 0, h2 - 1)) * w2 + x] -
                       tmp[static_cast<std::size_t>(std::clamp(y - box_r, 0, h2 - 1)) * w2 + x];
            }
        }
    };
    box_pass(down, smooth);
    box_pass(smooth, down);
    box_pass(down, smooth);

    int left = 0, right = 0, top = 0, bottom = 0;
    if (exclude_roi && exclude_roi->w > 0 && exclude_roi->h > 0) {
        const auto& box = *exclude_roi;
        const auto clip = [](std::int64_t value, int extent) {
            return static_cast<int>(std::clamp<std::int64_t>(value, 0, extent));
        };
        // Expand by the effective isotropic support radius (3 * box_r + 1 = 7 downsampled cells).
        constexpr int support = 3 * box_r + 1;
        left = clip(std::int64_t{box.x} / 2 - support, w2);
        right = clip((std::int64_t{box.x} + box.w + 1) / 2 + support, w2);
        top = clip(std::int64_t{box.y} / 2 - support, h2);
        bottom = clip((std::int64_t{box.y} + box.h + 1) / 2 + support, h2);
    }

    std::array<AngleBin, bin_count> histogram{};
    HorizonEstimate result{};
    double total_weight = 0.0;
    constexpr double min_grad = 12.0;
    for (int y = 2; y < h2 - 2; ++y) {
        const bool mask_row = y >= top && y < bottom;
        const auto* r0 = smooth.data() + static_cast<std::size_t>(y - 1) * w2;
        const auto* r1 = r0 + w2;
        const auto* r2 = r1 + w2;
        for (int x = 2; x < w2 - 2; ++x) {
            if (mask_row && x >= left && x < right) continue;
            const double gx = (r0[x + 1] + 2.0 * r1[x + 1] + r2[x + 1]) -
                              (r0[x - 1] + 2.0 * r1[x - 1] + r2[x - 1]);
            const double gy = (r2[x - 1] + 2.0 * r2[x] + r2[x + 1]) -
                              (r0[x - 1] + 2.0 * r0[x] + r0[x + 1]);
            const double mag = std::hypot(gx, gy);
            if (mag <= min_grad) continue;
            total_weight += mag;
            double sx = gx, sy = gy;
            if (sy < 0.0) { sx = -sx; sy = -sy; }
            const double angle_deg = std::atan2(-sx, sy) * (180.0 / pi);
            if (std::abs(angle_deg) > 30.0) continue;
            const int bin_idx = std::clamp(
                zero_bin + static_cast<int>(std::lround(angle_deg * bins_per_degree)),
                0, bin_count - 1);
            auto& bin = histogram[bin_idx];
            bin.weight += mag;
            bin.weighted_angle += mag * angle_deg;
            ++result.edge_pixels;
        }
    }
    if (result.edge_pixels < 20 || total_weight <= 0.0) return result;

    const auto peak = std::max_element(histogram.begin(), histogram.end(), [](const auto& a, const auto& b) {
        return a.weight < b.weight;
    });
    const int center = static_cast<int>(peak - histogram.begin());
    const int radius = 3 * bins_per_degree;
    double peak_weight = 0.0, weighted_angle = 0.0;
    for (int bin = std::max(0, center - radius); bin <= std::min(bin_count - 1, center + radius); ++bin) {
        peak_weight += histogram[bin].weight;
        weighted_angle += histogram[bin].weighted_angle;
    }
    result.confidence = std::min(1.0, peak_weight / total_weight);
    if (result.confidence >= 0.25) {
        result.roll_deg = weighted_angle / peak_weight;
        result.valid = true;
    }
    return result;
}

void write_image_angle_csv(const std::string& path, const std::vector<ImageAngleRow>& rows) {
    std::ofstream output(path);
    output.imbue(std::locale::classic());
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output << "sample_id,expected_roll_deg,roll_deg,confidence,edge_pixels,valid,cpu_us\n";
    for (const auto& row : rows) {
        const auto& estimate = row.estimate;
        output << row.sample_id << ',' << row.expected_roll_deg << ',' << estimate.roll_deg << ','
               << estimate.confidence << ',' << estimate.edge_pixels << ',' << estimate.valid << ',' << row.cpu_us << '\n';
    }
    output.close();
}

}  // namespace pocket::stabilization
