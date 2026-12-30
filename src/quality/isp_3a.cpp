#include "quality/isp_3a.hpp"
#include "quality/frame_analysis_cache.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>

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

constexpr auto make_luma_lut(bool limited) {
    std::array<float, 256> levels{};
    for (int code = 0; code < 256; ++code) {
        levels[code] = limited ? std::clamp((code - 16) / 219.0f, 0.0f, 1.0f) : code / 255.0f;
    }
    return levels;
}

constexpr auto limited_luma = make_luma_lut(true);
constexpr auto full_luma = make_luma_lut(false);

double time_alpha(double nominal_alpha, double dt) {
    // Convert the 30 Hz coefficient to the same exponential response at elapsed time dt.
    if (dt <= 0) return 0;
    if (nominal_alpha >= 1) return 1;
    return -std::expm1(std::log1p(-nominal_alpha) * (dt * 30.0));
}

}  // namespace

void Isp3AEngine::reset() {
    ev_bias_ = 0.0f;
    r_gain_ = 1.0f;
    b_gain_ = 1.0f;
    previous_ns_.reset();
    previous_scene_luma_.reset();
    cast_ = Cast::Neutral;
    moving_ = false;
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
    return analyze_timed(nv12, width, height, stride, 0, face_roi, motion_px_s, spec, face_priority);
}

Isp3AMetrics Isp3AEngine::analyze_timed(const std::uint8_t* nv12, int width, int height, int stride,
                                       std::uint64_t now_ns, std::optional<Rect> face_roi,
                                       float motion_px_s, ColorSpec spec, bool face_priority) {
    return analyze_with_hw_hist(nv12, width, height, stride, face_roi, motion_px_s, spec,
                                nullptr, face_priority, now_ns);
}

Isp3AMetrics Isp3AEngine::analyze_with_hw_hist(
    const std::uint8_t* nv12, int width, int height, int stride, std::optional<Rect> face_roi,
    float motion_px_s, ColorSpec spec, const std::array<std::uint32_t, 256>* hw_hist,
    bool face_priority, std::uint64_t now_ns, const FrameAnalysisCache* cache) {
    Isp3AMetrics metrics;
    if (!nv12 || width < 2 || height < 2 || stride < width ||
        static_cast<std::uint64_t>(width) * height > std::numeric_limits<std::uint32_t>::max() ||
        static_cast<std::uint64_t>(stride) * (height + static_cast<std::int64_t>(height / 2)) >
            static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max())) return metrics;

    if (grid_width_ != width) {
        x_grid_.resize(static_cast<std::size_t>(width));
        for (std::int64_t x = 0; x < width; ++x) x_grid_[x] = x * 15 / width;
        grid_width_ = width;
    }
    double dt = 1.0 / 30.0;
    if (now_ns == 0) previous_ns_.reset();
    else if (previous_ns_ && now_ns < *previous_ns_) {
        reset();
    } else if (previous_ns_) {
        dt = (now_ns - *previous_ns_) * 1e-9;
    }
    if (now_ns != 0) previous_ns_ = now_ns;
    const Rect face = face_roi ? clip_roi(*face_roi, width, height) : Rect{};
    const bool limited = spec.range == ColorRange::Limited;
    const auto& y_luma_lut = limited ? limited_luma : full_luma;
    const float chroma_scale = limited ? 255.0f / 224.0f : 1.0f;
    const auto* uv_plane = nv12 + static_cast<std::ptrdiff_t>(stride) * height;
    std::array<std::uint32_t, 225> grid_counts{};
    const auto hw_samples = hw_hist
        ? std::accumulate(hw_hist->begin(), hw_hist->end(), std::uint64_t{0}) : 0;
    if (hw_samples) metrics.histogram = *hw_hist;
    std::uint32_t samples = 0;
    std::uint32_t face_samples = 0;
    double y_sum = 0;
    double face_sum = 0;
    double cb_sum = 0;
    double cr_sum = 0;

    for (std::int64_t y = 0; y < height; y += config_.subsample_step) {
        const auto* row = nv12 + y * stride;
        const auto* uv = y / 2 < height / 2 ? uv_plane + (y / 2) * stride : nullptr;
        const auto grid_base = (y * 15 / height) * 15;
        const bool in_face_row = y >= face.y && y < face.y + face.h;
        for (std::int64_t x = 0; x < width; x += config_.subsample_step) {
            const int code = row[x];
            const float level = y_luma_lut[code];
            const auto grid = static_cast<std::size_t>(grid_base + x_grid_[x]);
            if (!hw_samples) ++metrics.histogram[code];
            ++grid_counts[grid];
            metrics.grid_luma[grid] += level;
            ++samples;
            y_sum += level;
            if (in_face_row && x >= face.x && x < face.x + face.w) {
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
    const auto hist_samples = hw_samples ? hw_samples : samples;
    const auto percentile = [&](std::uint64_t percent) {
        const auto rank = (percent * hist_samples + 99) / 100;
        std::uint64_t count = 0;
        for (int code = 0; code < 256; ++code) {
            count += metrics.histogram[code];
            if (count >= rank) return y_luma_lut[code];
        }
        return 1.0f;
    };
    metrics.luma_p10 = percentile(10);
    metrics.luma_p50 = percentile(50);
    const float scene_luma = cache && !hw_samples
        ? (limited ? std::clamp((cache->mean_luma() - 16) / 219, 0.0f, 1.0f) : cache->mean_luma() / 255)
        : metrics.luma_p50;
    const bool scene_cut = previous_scene_luma_ && std::abs(scene_luma - *previous_scene_luma_) > 0.25f;
    previous_scene_luma_ = scene_luma;
    if (scene_cut) {
        ev_bias_ = 0;
        r_gain_ = b_gain_ = 1;
        cast_ = Cast::Neutral;
        moving_ = false;
    }
    metrics.luma_p90 = percentile(90);
    std::uint64_t highlights = 0, shadows = 0;
    for (std::size_t code = 0; code < metrics.histogram.size(); ++code) {
        if (y_luma_lut[code] >= 0.98f) highlights += metrics.histogram[code];
        if (y_luma_lut[code] <= 0.02f) shadows += metrics.histogram[code];
    }
    metrics.highlight_clip_pct = 100.0f * highlights / hist_samples;
    metrics.shadow_clip_pct = 100.0f * shadows / hist_samples;
    metrics.has_face_roi = face_samples > 0;
    if (metrics.has_face_roi) metrics.face_luma = static_cast<float>(face_sum / face_samples);
    const float weight = face_priority && metrics.has_face_roi ? config_.face_weight : 0.0f;
    metrics.weighted_luma = weight * metrics.face_luma + (1 - weight) * static_cast<float>(y_sum / samples);
    const float target = weight * config_.target_face_luma + (1 - weight) * config_.target_global_luma;
    float error = target - metrics.weighted_luma;
    const float excess_clip = metrics.highlight_clip_pct - config_.highlight_clip_limit_pct;
    if (excess_clip > 0) error = std::min(error, -config_.ev_deadband - excess_clip / 100.0f);

    const float motion_threshold = (moving_ ? 0.8f : 1.0f) * config_.motion_threshold_px_s;
    moving_ = std::isfinite(motion_px_s) && std::abs(motion_px_s) >= motion_threshold;
    const float cap = moving_ ? config_.motion_shutter_cap_ms : config_.max_shutter_ms;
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
    const float min_ev = std::log2(min_shutter / 10);
    const float max_ev = std::log2(quantize(cap) * config_.max_gain / 10);
    ev_bias_ = std::clamp(ev_bias_, min_ev, max_ev);
    if (scene_cut && metrics.weighted_luma > 0 && config_.ev_damping > 0 &&
        config_.max_ev_step > 0 && std::abs(error) > config_.ev_deadband) {
        const float correction = std::max(0.01f, metrics.weighted_luma + error) / metrics.weighted_luma;
        ev_bias_ = std::clamp(std::log2(correction), min_ev, max_ev);
    }
    if (std::abs(error) > config_.ev_deadband) {
        const float step = std::min(std::abs(error) * config_.ev_damping, config_.max_ev_step);
        const double nominal_alpha = std::min(1.0, step / std::max(1e-6, double(max_ev) - min_ev));
        const float bound = error > 0 ? max_ev : min_ev;
        ev_bias_ += static_cast<float>(time_alpha(nominal_alpha, dt) * (bound - ev_bias_));
    }
    ev_bias_ = std::clamp(ev_bias_, min_ev, max_ev);
    const float exposure = 10 * std::exp2(ev_bias_);
    metrics.ae_ev_bias = ev_bias_;
    metrics.ae_shutter_ms = quantize(std::clamp(exposure, min_shutter, cap));
    metrics.ae_gain = std::clamp(exposure / metrics.ae_shutter_ms, 1.0f, config_.max_gain);

    if (metrics.wb_neutral_samples) {
        metrics.wb_cb_err = static_cast<float>(cb_sum / metrics.wb_neutral_samples);
        metrics.wb_cr_err = static_cast<float>(cr_sum / metrics.wb_neutral_samples);
    }
    if (metrics.wb_neutral_samples && metrics.wb_neutral_samples >= config_.min_neutral_samples) {
        const float cast = metrics.wb_cr_err - metrics.wb_cb_err;
        if (cast >= 4.5f) cast_ = Cast::Warm;
        else if (cast <= -4.5f) cast_ = Cast::Cool;
        else if ((cast_ == Cast::Warm && cast <= 2.5f) || (cast_ == Cast::Cool && cast >= -2.5f))
            cast_ = Cast::Neutral;
        const float limit = config_.max_wb_correction;
        const float r = std::clamp(-metrics.wb_cr_err / 128, -limit, limit);
        const float b = std::clamp(-metrics.wb_cb_err / 128, -limit, limit);
        constexpr double wb_tau_s = 0.85;
        const float alpha = scene_cut ? 1.0f : static_cast<float>(-std::expm1(-dt / wb_tau_s));
        r_gain_ = std::clamp(r_gain_ + alpha * (1 + r - r_gain_), 1 - limit, 1 + limit);
        b_gain_ = std::clamp(b_gain_ + alpha * (1 + b - b_gain_), 1 - limit, 1 + limit);
    }
    metrics.wb_cast = cast_ == Cast::Warm ? "warm" : cast_ == Cast::Cool ? "cool" : "neutral";
    metrics.awb_r_gain = r_gain_;
    metrics.awb_b_gain = b_gain_;
    return metrics;
}

}  // namespace pocket::quality
