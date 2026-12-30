#include "quality/sharpness.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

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

#if defined(__ARM_NEON) || defined(__aarch64__)
int16x8_t load_wide(const std::uint8_t* pixels) {
    return vreinterpretq_s16_u16(vmovl_u8(vld1_u8(pixels)));
}

int16x8_t load_slide(const std::uint8_t* center, int remaining) {
    if (remaining >= 14) return load_wide(center + 7);
    // The last full block needs only two lanes from the right-hand load.
    return vextq_s16(load_wide(center + 1), vdupq_n_s16(0), 6);
}

int32x4_t add_squares(int32x4_t sum, int16x8_t values) {
    const auto lo = vget_low_s16(values);
    const auto hi = vget_high_s16(values);
    return vmlal_s16(vmlal_s16(sum, lo, lo), hi, hi);
}

std::int64_t reduce(int32x4_t values) {
    const auto pairs = vpaddlq_s32(values);
    return vgetq_lane_s64(pairs, 0) + vgetq_lane_s64(pairs, 1);
}
#endif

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
        int x = roi.x + 1;
#if defined(__ARM_NEON) || defined(__aarch64__)
        auto al = vdupq_n_s16(0), rl = al, bl = al;
        if (right - x >= 8) {
            al = load_wide(above + x - 1);
            rl = load_wide(row + x - 1);
            bl = load_wide(below + x - 1);
        }
        while (right - x >= 8) {
            // Each gradient lane receives at most 32 * 4 * 1020^2 per batch.
            const int end = x + 8 * std::min((right - x) / 8, 32);
            auto y_sum = vdupq_n_u32(0);
            auto y2_sum = vdupq_n_s32(0);
            auto lap_sum = vdupq_n_s32(0);
            auto lap2_sum = vdupq_n_s32(0);
            auto gradient_sum = vdupq_n_s32(0);
            for (; x < end; x += 8) {
                const auto an = load_slide(above + x, right - x);
                const auto rn = load_slide(row + x, right - x);
                const auto bn = load_slide(below + x, right - x);
                const auto ac = vextq_s16(al, an, 1), ar = vextq_s16(al, an, 2);
                const auto rc = vextq_s16(rl, rn, 1), rr = vextq_s16(rl, rn, 2);
                const auto bc = vextq_s16(bl, bn, 1), br = vextq_s16(bl, bn, 2);

                const auto lap = vsubq_s16(vaddq_s16(vaddq_s16(ac, bc), vaddq_s16(rl, rr)),
                                           vshlq_n_s16(rc, 2));
                const auto gx = vaddq_s16(vaddq_s16(vsubq_s16(ar, al), vsubq_s16(br, bl)),
                                          vshlq_n_s16(vsubq_s16(rr, rl), 1));
                const auto gy = vaddq_s16(vaddq_s16(vsubq_s16(bl, al), vsubq_s16(br, ar)),
                                          vshlq_n_s16(vsubq_s16(bc, ac), 1));
                y_sum = vpadalq_u16(y_sum, vreinterpretq_u16_s16(rc));
                y2_sum = add_squares(y2_sum, rc);
                lap_sum = vpadalq_s16(lap_sum, lap);
                lap2_sum = add_squares(lap2_sum, lap);
                gradient_sum = add_squares(add_squares(gradient_sum, gx), gy);
                al = an;
                rl = rn;
                bl = bn;
            }
            const auto y_pairs = vpaddlq_u32(y_sum);
            sum_y += vgetq_lane_u64(y_pairs, 0) + vgetq_lane_u64(y_pairs, 1);
            sum_y2 += reduce(y2_sum);
            sum_lap += reduce(lap_sum);
            sum_lap2 += reduce(lap2_sum);
            grad_sum += reduce(gradient_sum);
        }
#endif
        const auto* a = above + x - 1;
        const auto* r = row + x - 1;
        const auto* b = below + x - 1;
        for (; x < right; ++x, ++a, ++r, ++b) {
            add_intensity(r[1]);
            const int lap = a[1] + b[1] + r[0] + r[2] - 4 * r[1];
            sum_lap += lap;
            sum_lap2 += lap * lap;
            const int gx = a[2] - a[0] + 2 * (r[2] - r[0]) + b[2] - b[0];
            const int gy = b[0] - a[0] + 2 * (b[1] - a[1]) + b[2] - a[2];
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
