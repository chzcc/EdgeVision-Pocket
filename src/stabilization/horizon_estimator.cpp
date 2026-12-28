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
constexpr int box_r = 2;

struct AngleBin {
    double weight{};
    double weighted_angle{};
};

// Radius two with replicated endpoints. The caller supplies at least five samples.
void blur_line(const float* src, float* dst, int extent, std::size_t step) {
    constexpr float inv = 1.0f / static_cast<float>(2 * box_r + 1);
    float sum = 0.0f;
    for (int k = -box_r; k <= box_r; ++k) sum += src[std::max(k, 0) * step];
    int i = 0;
    for (; i < box_r; ++i) {
        dst[i * step] = sum * inv;
        sum += src[(i + box_r + 1) * step] - src[0];
    }
    for (; i < extent - box_r - 1; ++i) {
        dst[i * step] = sum * inv;
        sum += src[(i + box_r + 1) * step] - src[(i - box_r) * step];
    }
    const float last = src[(extent - 1) * step];
    for (; i < extent; ++i) {
        dst[i * step] = sum * inv;
        sum += last - src[(i - box_r) * step];
    }
}

}  // namespace

HorizonEstimate HorizonEstimator::estimate_y_plane(const std::uint8_t* y_plane, int width, int height,
                                                   int stride, std::optional<quality::Rect> exclude_roi) {
    if (!y_plane || width < 6 || height < 6 || stride < width) return {};
    const auto last_byte = static_cast<std::uint64_t>(height - 1) * stride + (width - 1);
    if (last_byte > static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max())) return {};

    // Isotropic 2x2 downsampling before the separable box blur.
    const int w2 = width / 2;
    const int h2 = height / 2;
    if (w2 < 5 || h2 < 5) return {};
    if (static_cast<std::size_t>(w2) > down_.max_size() / h2) return {};
    const auto size = static_cast<std::size_t>(w2) * h2;
    down_.resize(size);
    tmp_.resize(size);
    smooth_.resize(size);
    for (int y = 0; y < h2; ++y) {
        const auto* r0 = y_plane + static_cast<std::size_t>(2 * y) * stride;
        const auto* r1 = r0 + stride;
        auto* out = down_.data() + static_cast<std::size_t>(y) * w2;
        for (int x = 0; x < w2; ++x) {
            out[x] = 0.25f * static_cast<float>(r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]);
        }
    }
    // Run three isotropic 5x5 box-blur passes (O(N) sliding window on the 2x2 downsampled image)
    // to approximate a wide isotropic Gaussian (sigma ~3.2 downsampled px / ~6.4 full-res px).
    // This eliminates shallow-angle staircase aliasing while measuring steep angles accurately so
    // |angle| > 30 deg is cleanly rejected instead of clamped into shallow bins.
    const auto box_pass = [&](const std::vector<float>& input, std::vector<float>& output) {
        for (int y = 0; y < h2; ++y) {
            const auto offset = static_cast<std::size_t>(y) * w2;
            blur_line(input.data() + offset, tmp_.data() + offset, w2, 1);
        }
        for (int x = 0; x < w2; ++x) {
            blur_line(tmp_.data() + x, output.data() + x, h2, w2);
        }
    };
    box_pass(down_, smooth_);
    box_pass(smooth_, down_);
    box_pass(down_, smooth_);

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
    constexpr double tan_30 = 0.5773502691896258;
    for (int y = 2; y < h2 - 2; ++y) {
        const bool mask_row = y >= top && y < bottom;
        const auto* r0 = smooth_.data() + static_cast<std::size_t>(y - 1) * w2;
        const auto* r1 = r0 + w2;
        const auto* r2 = r1 + w2;
        for (int x = 2; x < w2 - 2; ++x) {
            if (mask_row && x >= left && x < right) continue;
            const double gx = (r0[x + 1] + 2.0 * r1[x + 1] + r2[x + 1]) -
                              (r0[x - 1] + 2.0 * r1[x - 1] + r2[x - 1]);
            const double gy = (r2[x - 1] + 2.0 * r2[x] + r2[x + 1]) -
                              (r0[x - 1] + 2.0 * r0[x] + r0[x + 1]);
            if (gx * gx + gy * gy <= min_grad * min_grad) continue;
            const double mag = std::hypot(gx, gy);
            total_weight += mag;
            double sx = gx, sy = gy;
            if (sy < 0.0) { sx = -sx; sy = -sy; }
            if (std::abs(sx) > sy * tan_30) continue;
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

HorizonEstimate estimate_horizon_y_plane(const std::uint8_t* y_plane, int width, int height,
                                          int stride, std::optional<quality::Rect> exclude_roi) {
    return HorizonEstimator{}.estimate_y_plane(y_plane, width, height, stride, exclude_roi);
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
