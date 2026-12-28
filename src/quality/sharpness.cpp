#include "quality/sharpness.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace pocket::quality {
namespace {

Rect clip(Rect roi, int width, int height) {
    if (width <= 0 || height <= 0 || roi.w <= 0 || roi.h <= 0) return {};
    const int left = std::clamp(roi.x, 0, width);
    const int top = std::clamp(roi.y, 0, height);
    const int right = std::min<std::int64_t>(width, std::int64_t{roi.x} + roi.w);
    const int bottom = std::min<std::int64_t>(height, std::int64_t{roi.y} + roi.h);
    return {left, top, right - left, bottom - top};
}

double variance(std::uint64_t sum_abs, std::uint64_t sum_squared, std::uint64_t count) {
#if defined(__SIZEOF_INT128__)
    __extension__ using u128 = unsigned __int128;
    const u128 term1 = static_cast<u128>(count) * sum_squared;
    const u128 term2 = static_cast<u128>(sum_abs) * sum_abs;
    if (term1 <= term2) return 0.0;
    const double n = static_cast<double>(count);
    return static_cast<double>(term1 - term2) / (n * n);
#else
    const long double n = static_cast<long double>(count);
    const long double num = n * static_cast<long double>(sum_squared) -
                            static_cast<long double>(sum_abs) * static_cast<long double>(sum_abs);
    return num > 0.0L ? static_cast<double>(num / (n * n)) : 0.0;
#endif
}

double variance_signed(std::int64_t sum, std::uint64_t sum_squared, std::uint64_t count) {
    const std::uint64_t sum_abs = sum < 0
        ? static_cast<std::uint64_t>(-(sum + 1)) + 1u
        : static_cast<std::uint64_t>(sum);
    return variance(sum_abs, sum_squared, count);
}

// Scale by 15 so both pixel and cell boundaries are integral.
double overlap(int start, int length, int extent, int cell) {
    const auto begin = std::max(15LL * start, 1LL * cell * extent);
    const auto end = std::min(15LL * (start + length), 1LL * (cell + 1) * extent);
    return std::max(0LL, end - begin);
}

}  // namespace

SharpnessMetrics SharpnessEvaluator::evaluate_y_plane(const std::uint8_t* y_plane, int width,
                                                      int height, int stride, Rect roi,
                                                      SharpnessThresholds thresholds) {
    if (!y_plane || width < 3 || height < 3 || stride < width) return {};
    roi = clip(roi, width, height);
    if (roi.w < 3 || roi.h < 3) return {};

    const int right = roi.x + roi.w - 1;
    const int bottom = roi.y + roi.h - 1;
    const auto pixel_count = static_cast<std::uint64_t>(roi.w) * roi.h;
    const auto inner_count = static_cast<std::uint64_t>(roi.w - 2) * (roi.h - 2);
    constexpr auto max_sum = std::numeric_limits<std::uint64_t>::max();
    constexpr auto max_offset = std::numeric_limits<std::ptrdiff_t>::max();
    // The Sobel bound also covers both Laplacian accumulators, including the signed sum.
    if (pixel_count > max_sum / (255 * 255) || inner_count > max_sum / (2 * 1020 * 1020) ||
        static_cast<std::uint64_t>(bottom) * stride + right > static_cast<std::uint64_t>(max_offset)) {
        return {};
    }

    std::uint64_t sum_y = 0, sum_y2 = 0, sum_lap2 = 0, grad_sum = 0;
    std::int64_t sum_lap = 0;
    const auto add_intensity = [&](int value) {
        sum_y += value;
        sum_y2 += value * value;
    };
    const auto* top_row = y_plane + static_cast<std::size_t>(roi.y) * stride;
    const auto* bottom_row = y_plane + static_cast<std::size_t>(bottom) * stride;
    for (int x = roi.x; x <= right; ++x) {
        add_intensity(top_row[x]);
        add_intensity(bottom_row[x]);
    }
    for (int y = roi.y + 1; y < bottom; ++y) {
        const auto* row = y_plane + static_cast<std::size_t>(y) * stride;
        const auto* above = row - stride;
        const auto* below = row + stride;
        add_intensity(row[roi.x]);
        add_intensity(row[right]);
        for (int x = roi.x + 1; x < right; ++x) {
            add_intensity(row[x]);
            const int lap = above[x] + below[x] + row[x-1] + row[x+1] - 4 * row[x];
            sum_lap += lap;
            sum_lap2 += lap * lap;
            const int gx = above[x+1] - above[x-1] + 2 * (row[x+1] - row[x-1])
                         + below[x+1] - below[x-1];
            const int gy = below[x-1] - above[x-1] + 2 * (below[x] - above[x])
                         + below[x+1] - above[x+1];
            grad_sum += gx * gx + gy * gy;
        }
    }
    SharpnessMetrics result{variance_signed(sum_lap, sum_lap2, inner_count), double(grad_sum) / inner_count,
                            std::sqrt(variance(sum_y, sum_y2, pixel_count)), SharpnessLabel::Sharp};
    if (result.contrast_std < thresholds.low_texture_std) {
        result.label = SharpnessLabel::LowTexture;
    } else if (result.laplacian_var < thresholds.blur_laplacian_var) {
        result.label = SharpnessLabel::BlurSuspect;
    }
    return result;
}

std::optional<double> SharpnessEvaluator::aggregate_afm_grid(const std::array<double, 225>& grid,
                                                            int img_w, int img_h, Rect roi) {
    roi = clip(roi, img_w, img_h);
    if (roi.w <= 0 || roi.h <= 0) return std::nullopt;
    long double weighted = 0;
    double area = 0;
    for (int row = 0; row < 15; ++row) {
        const double dy = overlap(roi.y, roi.h, img_h, row);
        for (int col = 0; col < 15; ++col) {
            const double value = grid[row * 15 + col];
            if (!std::isfinite(value)) return std::nullopt;
            const double weight = dy * overlap(roi.x, roi.w, img_w, col);
            weighted += static_cast<long double>(value) * weight;
            area += weight;
        }
    }
    return static_cast<double>(weighted / area);
}

double ConfusionMatrix::balanced_accuracy() const {
    const double positives = double(tp) + fn;
    const double negatives = double(tn) + fp;
    if (!positives || !negatives) return 0;
    return (tp / positives + tn / negatives) / 2;
}

double ConfusionMatrix::false_reject_rate() const {
    const double positives = double(tp) + fn;
    return positives ? fn / positives : 0;
}

}  // namespace pocket::quality
