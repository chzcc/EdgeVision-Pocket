#include "quality/isp_3a.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace pocket::quality {
namespace {

float bounded(float value, float low, float high, float fallback) {
    return std::clamp(std::isfinite(value) ? value : fallback, low, high);
}

Rect clip_roi(Rect rect, int width, int height) {
    const int x = std::clamp(rect.x, 0, width);
    const int y = std::clamp(rect.y, 0, height);
    const auto right = std::clamp<std::int64_t>(static_cast<std::int64_t>(rect.x) + rect.w, x, width);
    const auto bottom = std::clamp<std::int64_t>(static_cast<std::int64_t>(rect.y) + rect.h, y, height);
    return {x, y, static_cast<int>(right) - x, static_cast<int>(bottom) - y};
}

bool skin_chroma(float cb, float cr) {
    const float u = (cb - 107.5f) / 22.5f;
    const float v = (cr - 153.0f) / 20.0f;
    return u * u + v * v <= 1.0f;
}

float luma(int code, bool limited) {
    return limited ? std::clamp((code - 16) / 219.0f, 0.0f, 1.0f) : code / 255.0f;
}

}  // namespace

void Isp3AEngine::reset() {
    ev_bias_ = 0.0f;
    r_gain_ = 1.0f;
    b_gain_ = 1.0f;
}

void Isp3AEngine::set_config(Isp3AConfig config) {
    config.target_face_luma = bounded(config.target_face_luma, 0.01f, 1.0f, 0.56f);
    config.target_global_luma = bounded(config.target_global_luma, 0.01f, 1.0f, 0.46f);
    config.face_weight = bounded(config.face_weight, 0.0f, 1.0f, 0.70f);
    config.highlight_clip_limit_pct = bounded(config.highlight_clip_limit_pct, 0.0f, 100.0f, 3.0f);
    if (config.flicker_hz != 50 && config.flicker_hz != 60) config.flicker_hz = 0;
    config.min_shutter_ms = bounded(config.min_shutter_ms, 0.001f, 1000.0f, 1.0f);
    config.max_shutter_ms = bounded(config.max_shutter_ms, config.min_shutter_ms, 1000.0f, 20.0f);
    config.motion_shutter_cap_ms = bounded(config.motion_shutter_cap_ms, config.min_shutter_ms,
                                           config.max_shutter_ms, 10.0f);
    config.motion_threshold_px_s = bounded(config.motion_threshold_px_s, 0.0f, 1e6f, 80.0f);
    config.max_gain = bounded(config.max_gain, 1.0f, 1024.0f, 16.0f);
    config.ev_deadband = bounded(config.ev_deadband, 0.0f, 1.0f, 0.08f);
    config.ev_damping = bounded(config.ev_damping, 0.0f, 1.0f, 0.25f);
    config.max_ev_step = bounded(config.max_ev_step, 0.0f, 10.0f, 0.35f);
    config.max_wb_correction = bounded(config.max_wb_correction, 0.0f, 1.0f, 0.15f);
    config.subsample_step = std::max(1, config.subsample_step);
    config_ = config;
    r_gain_ = std::clamp(r_gain_, 1 - config.max_wb_correction, 1 + config.max_wb_correction);
    b_gain_ = std::clamp(b_gain_, 1 - config.max_wb_correction, 1 + config.max_wb_correction);
}

Isp3AMetrics Isp3AEngine::analyze(const std::uint8_t* nv12, int width, int height, int stride,
                                 std::optional<Rect> face_roi, float motion_px_s, ColorSpec spec,
                                 bool face_priority) {
    Isp3AMetrics metrics;
    if (!nv12 || width < 2 || height < 2 || stride < width ||
        static_cast<std::uint64_t>(width) * height > std::numeric_limits<std::uint32_t>::max() ||
        static_cast<std::uint64_t>(stride) * (height + static_cast<std::int64_t>(height / 2)) >
            static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max())) return metrics;

    const Rect face = face_roi ? clip_roi(*face_roi, width, height) : Rect{};
    const bool limited = spec.range == ColorRange::Limited;
    const float chroma_scale = limited ? 255.0f / 224.0f : 1.0f;
    const auto* uv_plane = nv12 + static_cast<std::ptrdiff_t>(stride) * height;
    std::array<std::uint32_t, 225> grid_counts{};
    std::uint32_t samples = 0;
    std::uint32_t highlights = 0;
    std::uint32_t shadows = 0;
    std::uint32_t face_samples = 0;
    double y_sum = 0;
    double face_sum = 0;
    double cb_sum = 0;
    double cr_sum = 0;

    for (std::int64_t y = 0; y < height; y += config_.subsample_step) {
        const auto* row = nv12 + y * stride;
        const auto* uv = y / 2 < height / 2 ? uv_plane + (y / 2) * stride : nullptr;
        const auto grid_row = y * 15 / height;
        for (std::int64_t x = 0; x < width; x += config_.subsample_step) {
            const int code = row[x];
            const float level = luma(code, limited);
            const auto grid = static_cast<std::size_t>(grid_row * 15 + x * 15 / width);
            ++metrics.histogram[code];
            ++grid_counts[grid];
            metrics.grid_luma[grid] += level;
            ++samples;
            y_sum += level;
            highlights += level >= 0.98f;
            shadows += level <= 0.02f;
            if (x >= face.x && x < face.x + face.w && y >= face.y && y < face.y + face.h) {
                face_sum += level;
                ++face_samples;
            }

            const auto pair = x & ~std::int64_t{1};
            if (!uv || pair + 1 >= width || level < 0.12f || level >= 0.98f) continue;
            const float cb = (uv[pair] - 128) * chroma_scale;
            const float cr = (uv[pair + 1] - 128) * chroma_scale;
            if (cb * cb + cr * cr > 48 * 48 || skin_chroma(cb + 128, cr + 128) ||
                skin_chroma(uv[pair], uv[pair + 1])) continue;
            cb_sum += cb;
            cr_sum += cr;
            ++metrics.wb_neutral_samples;
        }
    }

    for (std::size_t i = 0; i < grid_counts.size(); ++i) {
        if (grid_counts[i]) metrics.grid_luma[i] /= grid_counts[i];
    }
    const auto percentile = [&](std::uint64_t percent) {
        const auto rank = (percent * samples + 99) / 100;
        std::uint32_t count = 0;
        for (int code = 0; code < 256; ++code) {
            count += metrics.histogram[code];
            if (count >= rank) return luma(code, limited);
        }
        return 1.0f;
    };
    metrics.luma_p10 = percentile(10);
    metrics.luma_p50 = percentile(50);
    metrics.luma_p90 = percentile(90);
    metrics.highlight_clip_pct = 100.0f * highlights / samples;
    metrics.shadow_clip_pct = 100.0f * shadows / samples;
    metrics.has_face_roi = face_samples > 0;
    if (metrics.has_face_roi) metrics.face_luma = static_cast<float>(face_sum / face_samples);
    const float weight = face_priority && metrics.has_face_roi ? config_.face_weight : 0.0f;
    metrics.weighted_luma = weight * metrics.face_luma + (1 - weight) * static_cast<float>(y_sum / samples);
    const float target = weight * config_.target_face_luma + (1 - weight) * config_.target_global_luma;
    float error = target - metrics.weighted_luma;
    const float excess_clip = metrics.highlight_clip_pct - config_.highlight_clip_limit_pct;
    if (excess_clip > 0) error = std::min(error, -config_.ev_deadband - excess_clip / 100.0f);

    const bool moving = std::isfinite(motion_px_s) && std::abs(motion_px_s) >= config_.motion_threshold_px_s;
    const float cap = moving ? config_.motion_shutter_cap_ms : config_.max_shutter_ms;
    const float period = config_.flicker_hz ? 500.0f / config_.flicker_hz : 0.0f;
    // Find the usable exposure range before integrating so the advisor cannot wind up at a limit.
    const auto quantize = [&](float shutter) {
        if (period == 0 || shutter < period) return shutter;
        const float multiple = std::floor(shutter / period) * period;
        if (multiple >= config_.min_shutter_ms) return multiple;
        const float next = std::ceil(config_.min_shutter_ms / period) * period;
        return next <= cap ? next : shutter;
    };
    const float min_shutter = quantize(config_.min_shutter_ms);
    if (std::abs(error) > config_.ev_deadband) {
        ev_bias_ += std::clamp(error * config_.ev_damping, -config_.max_ev_step, config_.max_ev_step);
    }
    ev_bias_ = std::clamp(ev_bias_, std::log2(min_shutter / 10),
                         std::log2(quantize(cap) * config_.max_gain / 10));
    const float exposure = 10 * std::exp2(ev_bias_);
    metrics.ae_ev_bias = ev_bias_;
    metrics.ae_shutter_ms = quantize(std::clamp(exposure, min_shutter, cap));
    metrics.ae_gain = std::clamp(exposure / metrics.ae_shutter_ms, 1.0f, config_.max_gain);

    if (metrics.wb_neutral_samples) {
        metrics.wb_cb_err = static_cast<float>(cb_sum / metrics.wb_neutral_samples);
        metrics.wb_cr_err = static_cast<float>(cr_sum / metrics.wb_neutral_samples);
        const float cast = metrics.wb_cr_err - metrics.wb_cb_err;
        metrics.wb_cast = cast > 4 ? "warm" : cast < -4 ? "cool" : "neutral";
        const float limit = config_.max_wb_correction;
        const float r = std::clamp(-metrics.wb_cr_err / 128, -limit, limit);
        const float b = std::clamp(-metrics.wb_cb_err / 128, -limit, limit);
        constexpr float wb_damping = 0.25f;
        r_gain_ = std::clamp(r_gain_ + wb_damping * (1 + r - r_gain_), 1 - limit, 1 + limit);
        b_gain_ = std::clamp(b_gain_ + wb_damping * (1 + b - b_gain_), 1 - limit, 1 + limit);
    }
    metrics.awb_r_gain = r_gain_;
    metrics.awb_b_gain = b_gain_;
    return metrics;
}

}  // namespace pocket::quality
