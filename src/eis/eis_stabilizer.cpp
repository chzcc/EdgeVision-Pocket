#include "eis/eis_stabilizer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace pocket::eis {
namespace {

constexpr int patch_half = 2;
constexpr int patch_side = 2 * patch_half + 1;
constexpr int max_match_cost = patch_side * patch_side * 32;
constexpr int kStackMapCap = 2048;

struct Offset {
    int x;
    int y;

    bool operator==(const Offset& other) const { return x == other.x && y == other.y; }
};

struct Exclusion {
    int left = 0, top = 0, right = 0, bottom = 0;

    bool overlaps_patch(int x, int y) const {
        return left < right && top < bottom && x + patch_half >= left && x - patch_half < right &&
            y + patch_half >= top && y - patch_half < bottom;
    }
};

Exclusion clip_exclusion(std::optional<quality::Rect> roi, int width, int height) {
    if (!roi || roi->w <= 0 || roi->h <= 0) return {};
    const auto right = static_cast<std::int64_t>(roi->x) + roi->w;
    const auto bottom = static_cast<std::int64_t>(roi->y) + roi->h;
    return {std::clamp(roi->x, 0, width), std::clamp(roi->y, 0, height),
        static_cast<int>(std::clamp<std::int64_t>(right, 0, width)),
        static_cast<int>(std::clamp<std::int64_t>(bottom, 0, height))};
}

bool valid_plane(int width, int height, int stride) {
    return width > 0 && height > 0 && stride >= width &&
        height <= std::numeric_limits<std::ptrdiff_t>::max() / stride;
}

const std::uint8_t* patch_start(const std::uint8_t* plane, int x, int y, int stride) {
    return plane + static_cast<std::ptrdiff_t>(y - patch_half) * stride + (x - patch_half);
}

std::optional<Offset> match_patch(const std::uint8_t* prev, const std::uint8_t* curr,
                                  int width, int height, int stride, Offset anchor, int radius,
                                  const Exclusion& excluded) {
    if (excluded.overlaps_patch(anchor.x, anchor.y)) return std::nullopt;
    std::array<std::uint8_t, patch_side * patch_side> reference{};
    const auto* source = patch_start(prev, anchor.x, anchor.y, stride);
    for (int row = 0; row < patch_side; ++row) {
        for (int col = 0; col < patch_side; ++col) {
            reference[row * patch_side + col] = source[static_cast<std::ptrdiff_t>(row) * stride + col];
        }
    }
    const auto contrast = std::minmax_element(reference.begin(), reference.end());
    if (*contrast.second - *contrast.first < 12) return std::nullopt;

#if defined(__ARM_NEON) || defined(__aarch64__)
    constexpr std::uint8_t mask_bytes[8]{0xff, 0xff, 0xff, 0xff, 0xff, 0, 0, 0};
    const auto mask = vld1_u8(mask_bytes);
    uint8x8_t ref_rows[patch_side];
    for (int row = 0; row < patch_side; ++row) {
        std::uint8_t lanes[8]{};
        std::copy_n(reference.data() + row * patch_side, patch_side, lanes);
        ref_rows[row] = vld1_u8(lanes);
    }
#endif

    const int left = anchor.x - std::min(radius, anchor.x - patch_half);
    const int right = anchor.x + std::min(radius, (width - 1 - patch_half) - anchor.x);
    const int top = anchor.y - std::min(radius, anchor.y - patch_half);
    const int bottom = anchor.y + std::min(radius, (height - 1 - patch_half) - anchor.y);
    int best_cost = max_match_cost + 1;
    bool tied = false;
    Offset best{};
    for (int y = top; y <= bottom; ++y) {
        for (int x = left; x <= right; ++x) {
            if (excluded.overlaps_patch(x, y)) continue;
            const auto* candidate = patch_start(curr, x, y, stride);
            int cost = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
            // Use the image width, excluding stride padding, for each eight-byte load.
            if (x - patch_half <= width - 8) {
                for (int row = 0; row < patch_side; ++row) {
                    const auto* pixels = candidate + static_cast<std::ptrdiff_t>(row) * stride;
                    const auto diff = vand_u8(vabd_u8(ref_rows[row], vld1_u8(pixels)), mask);
#if defined(__aarch64__)
                    cost += vaddlv_u8(diff);
#else
                    const auto sums = vpaddl_u32(vpaddl_u16(vpaddl_u8(diff)));
                    cost += static_cast<int>(vget_lane_u64(sums, 0));
#endif
                    if (cost > best_cost) break;
                }
            } else
#endif
            for (int row = 0; row < patch_side; ++row) {
                const auto* pixels = candidate + static_cast<std::ptrdiff_t>(row) * stride;
                const auto* ref = reference.data() + row * patch_side;
                cost += std::abs(ref[0] - pixels[0]) + std::abs(ref[1] - pixels[1]) +
                        std::abs(ref[2] - pixels[2]) + std::abs(ref[3] - pixels[3]) +
                        std::abs(ref[4] - pixels[4]);
                if (cost > best_cost) break;
            }
            if (cost < best_cost) {
                best_cost = cost;
                best = {x - anchor.x, y - anchor.y};
                tied = false;
            } else if (cost == best_cost) {
                tied = true;
            }
        }
    }
    if (tied || best_cost > max_match_cost) return std::nullopt;
    return best;
}

int crop_margin(int dimension, double ratio) {
    const auto max_margin = static_cast<int>(static_cast<std::int64_t>(dimension) * 3 / 40);
    return std::min(max_margin, static_cast<int>(std::floor(ratio * dimension)));
}

int resize_coordinate(int out, int from, int to) {
    return static_cast<int>((2 * static_cast<std::int64_t>(out) + 1) * from / (2LL * to));
}

bool valid_window(const EisCropWindow& win, int width, int height) {
    return win.x >= 0 && win.y >= 0 && win.w > 0 && win.h > 0 &&
        win.w <= width && win.h <= height && win.x <= width - win.w && win.y <= height - win.h;
}

template<int sample_bytes>
void resize_plane(const std::uint8_t* src, int width, int height, int stride,
                  const EisCropWindow& win, std::uint8_t* dst, int* x_map) {
    const int cols = width / sample_bytes;
    const int rows = height / sample_bytes;
    // For UV, project each output chroma cell's center in luma coordinates,
    // then select its containing source chroma cell. This also handles odd crop origins.
    for (int x = 0; x < cols; ++x) {
        x_map[x] = (win.x + resize_coordinate(x, win.w, cols)) / sample_bytes * sample_bytes;
    }
    for (int y = 0; y < rows; ++y) {
        const int source_y = (win.y + resize_coordinate(y, win.h, rows)) / sample_bytes;
        const auto* row = src + static_cast<std::ptrdiff_t>(source_y) * stride;
        auto* out = dst + static_cast<std::ptrdiff_t>(y) * width;
        const auto copy_sample = [&](int x) {
            const int sx = x_map[x];
            out[sample_bytes * x] = row[sx];
            if constexpr (sample_bytes == 2) out[2 * x + 1] = row[sx + 1];
        };
        int x = 0;
        for (; x <= cols - 4; x += 4) {
            copy_sample(x);
            copy_sample(x + 1);
            copy_sample(x + 2);
            copy_sample(x + 3);
        }
        for (; x < cols; ++x) copy_sample(x);
    }
}

std::uint8_t pattern(int x, int y) {
    std::uint32_t bits = static_cast<std::uint32_t>(x) * 0x9e3779b1U + static_cast<std::uint32_t>(y);
    bits ^= bits >> 16;
    bits *= 0x7feb352dU;
    bits ^= bits >> 15;
    return static_cast<std::uint8_t>(bits >> 24);
}

quality::Rect cover(quality::Rect first, quality::Rect second) {
    const int x = std::min(first.x, second.x);
    const int y = std::min(first.y, second.y);
    return {x, y, std::max(first.x + first.w, second.x + second.w) - x,
        std::max(first.y + first.h, second.y + second.h) - y};
}

double high_frequency_rms(double energy, int samples) {
    // A second difference removes constant-velocity pan and has gain four at Nyquist.
    return std::sqrt(energy / samples) / 4.0;
}

}  // namespace

EisStabilizer::EisStabilizer(EisConfig config) : config_(config) {
    constexpr EisConfig defaults{};
    config_.max_crop_margin_ratio = std::isfinite(config_.max_crop_margin_ratio)
        ? std::clamp(config_.max_crop_margin_ratio, 0.0, defaults.max_crop_margin_ratio)
        : defaults.max_crop_margin_ratio;
    config_.smooth_alpha = std::isfinite(config_.smooth_alpha) && config_.smooth_alpha > 0.0
        ? std::min(config_.smooth_alpha, 1.0) : defaults.smooth_alpha;
    config_.search_radius = std::max(config_.search_radius, 0);
}

EisMotion EisStabilizer::estimate_background_shift(const std::uint8_t* prev_y, const std::uint8_t* curr_y,
                                                   int width, int height, int stride,
                                                   std::optional<quality::Rect> exclude_roi) const {
    if (prev_y == nullptr || curr_y == nullptr || !valid_plane(width, height, stride) ||
        width < 16 || height < 16) return {};
    const auto excluded = clip_exclusion(exclude_roi, width, height);
    const int left = width / 8, right = width - 1 - left;
    const int top = height / 8, bottom = height - 1 - top;
    const std::array<Offset, 8> anchors{{
        {left, top}, {width / 2, top}, {right, top}, {left, height / 2},
        {right, height / 2}, {left, bottom}, {width / 2, bottom}, {right, bottom},
    }};
    std::array<Offset, 8> matches{};
    auto end = matches.begin();
    for (const auto anchor : anchors) {
        const auto match = match_patch(prev_y, curr_y, width, height, stride, anchor,
                                       config_.search_radius, excluded);
        if (match) *end++ = *match;
    }
    for (auto match = matches.begin(); match != end; ++match) {
        const auto votes = std::count(matches.begin(), end, *match);
        if (votes >= 2 && votes > (end - matches.begin()) / 2) {
            return {static_cast<double>(match->x), static_cast<double>(match->y), true};
        }
    }
    return {};
}

EisCropWindow EisStabilizer::update(EisMotion shift, int width, int height) {
    if (width_ != width || height_ != height) {
        width_ = width;
        height_ = height;
        residual_x_ = residual_y_ = 0.0;
    }
    if (width <= 0 || height <= 0) return {};
    if (!shift.valid || !std::isfinite(shift.dx_px) || !std::isfinite(shift.dy_px)) shift = {};
    // Track (accumulated position - smoothed position) without storing the unbounded pan.
    const double retain = 1.0 - config_.smooth_alpha;
    const double max_dx = width;
    const double max_dy = height;
    residual_x_ = retain * (residual_x_ + std::clamp(shift.dx_px, -max_dx, max_dx));
    residual_y_ = retain * (residual_y_ + std::clamp(shift.dy_px, -max_dy, max_dy));
    const int margin_x = crop_margin(width, config_.max_crop_margin_ratio);
    const int margin_y = crop_margin(height, config_.max_crop_margin_ratio);
    const int crop_w = width - 2 * margin_x;
    const int crop_h = height - 2 * margin_y;
    const auto offset = [](double residual, int margin) {
        return static_cast<int>(std::round(std::clamp(residual, -static_cast<double>(margin),
                                                      static_cast<double>(margin))));
    };
    return {margin_x + offset(residual_x_, margin_x), margin_y + offset(residual_y_, margin_y),
        crop_w, crop_h, static_cast<double>(crop_w) / width, static_cast<double>(crop_h) / height, 0};
}

bool EisStabilizer::crop_and_resize_y_plane(const std::uint8_t* src, int width, int height, int stride,
                                           const EisCropWindow& win, std::uint8_t* dst) const {
    if (src == nullptr || dst == nullptr || src == dst || !valid_plane(width, height, stride) ||
        !valid_window(win, width, height)) return false;
    std::array<int, kStackMapCap> stack_map{};
    std::vector<int> heap_map;
    int* x_map = stack_map.data();
    if (width > kStackMapCap) {
        heap_map.resize(static_cast<std::size_t>(width));
        x_map = heap_map.data();
    }
    resize_plane<1>(src, width, height, stride, win, dst, x_map);
    return true;
}

bool EisStabilizer::crop_and_resize_nv12(const std::uint8_t* src, int width, int height,
                                        const EisCropWindow& win, std::uint8_t* dst) const {
    if (src == nullptr || dst == nullptr || width % 2 || height % 2 ||
        !valid_plane(width, height, width) || !valid_window(win, width, height)) return false;
    const auto area = static_cast<std::ptrdiff_t>(width) * height;
    if (area / 2 > std::numeric_limits<std::ptrdiff_t>::max() - area) return false;
    const auto from = reinterpret_cast<std::uintptr_t>(src);
    const auto to = reinterpret_cast<std::uintptr_t>(dst);
    const auto bytes = static_cast<std::uintmax_t>(area + area / 2);
    const auto upper = std::max(to, from);
    if (bytes - 1 > std::numeric_limits<std::uintptr_t>::max() - upper ||
        upper - std::min(to, from) < bytes) return false;

    std::array<int, kStackMapCap> stack_map{};
    std::vector<int> heap_map;
    int* x_map = stack_map.data();
    if (width > kStackMapCap) {
        heap_map.resize(static_cast<std::size_t>(width));
        x_map = heap_map.data();
    }
    resize_plane<1>(src, width, height, width, win, dst, x_map);
    resize_plane<2>(src + area, width, height, width, win, dst + area, x_map);
    return true;
}

EisBenchResult run_p8b_eis_bench() {
    using Clock = std::chrono::steady_clock;
    using Microseconds = std::chrono::duration<double, std::micro>;
    constexpr int width = 640, height = 360, frames = 120;
    EisBenchResult result{};
    result.subject_motion_ignored = true;
    EisStabilizer stabilizer;
    std::vector<std::uint8_t> clean_prev(width * height), clean_curr(width * height);
    std::vector<std::uint8_t> subject_prev(width * height), subject_curr(width * height);
    std::vector<std::uint8_t> resized(width * height);
    quality::Rect previous_roi{};
    Offset previous_pan{};
    std::array<double, 2> last_pre{}, last_post{}, last_pre_delta{}, last_post_delta{};
    double pre_energy = 0.0, post_energy = 0.0, update_us = 0.0, crop_us = 0.0;
    for (int frame = 0; frame < frames; ++frame) {
        const int jitter = frame % 2 == 0 ? 6 : -6;
        const Offset pan{frame / 4 + jitter, frame / 8 - jitter};
        const quality::Rect roi{280 - frame / 2 - jitter, 32 + jitter, 120, 70};
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                clean_curr[y * width + x] = pattern(x - pan.x, y - pan.y);
            }
        }
        subject_curr = clean_curr;
        for (int y = 0; y < roi.h; ++y) {
            for (int x = 0; x < roi.w; ++x) {
                subject_curr[(roi.y + y) * width + roi.x + x] = pattern(x + 177, y - 39);
            }
        }
        EisCropWindow window;
        if (frame == 0) {
            window = stabilizer.update({}, width, height);
        } else {
            const auto masked_roi = cover(previous_roi, roi);
            const auto start = Clock::now();
            const auto shift = stabilizer.estimate_background_shift(subject_prev.data(), subject_curr.data(),
                                                                    width, height, width, masked_roi);
            window = stabilizer.update(shift, width, height);
            update_us += Microseconds(Clock::now() - start).count();
            const auto clean = stabilizer.estimate_background_shift(clean_prev.data(), clean_curr.data(),
                                                                    width, height, width);
            result.subject_motion_ignored = result.subject_motion_ignored && shift.valid && clean.valid &&
                shift.dx_px == clean.dx_px && shift.dy_px == clean.dy_px &&
                shift.dx_px == pan.x - previous_pan.x && shift.dy_px == pan.y - previous_pan.y;
        }
        const auto crop_start = Clock::now();
        if (!stabilizer.crop_and_resize_y_plane(subject_curr.data(), width, height, width, window, resized.data())) {
            throw std::logic_error("EIS produced an invalid bench crop");
        }
        crop_us += Microseconds(Clock::now() - crop_start).count();
        result.min_retain_w = std::min(result.min_retain_w, window.retain_w_ratio);
        result.min_retain_h = std::min(result.min_retain_h, window.retain_h_ratio);
        const int inside_w = std::min(width, window.x + window.w) - std::max(0, window.x);
        const int inside_h = std::min(height, window.y + window.h) - std::max(0, window.y);
        const int outside = window.w * window.h - std::max(0, inside_w) * std::max(0, inside_h);
        result.black_border_pixels += std::max(outside, window.black_border_pixels);
        const std::array<double, 2> pre{static_cast<double>(pan.x), static_cast<double>(pan.y)};
        const std::array<double, 2> post{(pre[0] - window.x) / window.retain_w_ratio,
                                         (pre[1] - window.y) / window.retain_h_ratio};
        for (std::size_t axis = 0; axis < pre.size(); ++axis) {
            const double pre_delta = pre[axis] - last_pre[axis];
            const double post_delta = post[axis] - last_post[axis];
            if (frame >= 2) {
                const double pre_hf = pre_delta - last_pre_delta[axis];
                const double post_hf = post_delta - last_post_delta[axis];
                pre_energy += pre_hf * pre_hf;
                post_energy += post_hf * post_hf;
            }
            last_pre_delta[axis] = pre_delta;
            last_post_delta[axis] = post_delta;
        }
        last_pre = pre;
        last_post = post;
        previous_pan = pan;
        previous_roi = roi;
        clean_prev.swap(clean_curr);
        subject_prev.swap(subject_curr);
    }
    result.pre_hf_rms = high_frequency_rms(pre_energy, frames - 2);
    result.post_hf_rms = high_frequency_rms(post_energy, frames - 2);
    result.rms_reduction_ratio = 1.0 - result.post_hf_rms / result.pre_hf_rms;
    result.avg_cpu_us = update_us / (frames - 1);
    result.avg_crop_us = crop_us / frames;
    return result;
}

}  // namespace pocket::eis
