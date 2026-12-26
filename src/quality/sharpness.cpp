#include "quality/sharpness.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>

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

struct Moments {
    double count{}, mean{}, squared_deviation{};
    void add(double value) {
        const double delta = value - mean;
        mean += delta / ++count;
        squared_deviation += delta * (value - mean);
    }
    double variance() const { return squared_deviation / count; }
};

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

    Moments intensity, laplacian;
    double gradient_sum = 0;
    for (int y = roi.y; y < roi.y + roi.h; ++y) {
        const auto* row = y_plane + std::size_t(y) * stride;
        for (int x = roi.x; x < roi.x + roi.w; ++x) {
            intensity.add(row[x]);
            if (y == roi.y || y == roi.y + roi.h - 1 ||
                x == roi.x || x == roi.x + roi.w - 1) continue;
            const auto* above = row - stride;
            const auto* below = row + stride;
            laplacian.add(above[x] + below[x] + row[x-1] + row[x+1] - 4 * row[x]);
            const int gx = above[x+1] - above[x-1] + 2 * (row[x+1] - row[x-1])
                         + below[x+1] - below[x-1];
            const int gy = below[x-1] - above[x-1] + 2 * (below[x] - above[x])
                         + below[x+1] - above[x+1];
            gradient_sum += gx * gx + gy * gy;
        }
    }
    SharpnessMetrics result{laplacian.variance(), gradient_sum / laplacian.count,
                            std::sqrt(intensity.variance()), SharpnessLabel::Sharp};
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
