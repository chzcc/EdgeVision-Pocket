#pragma once

#include "quality/color_spec.hpp"
#include "quality/sharpness.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace pocket::quality {

class FrameAnalysisCache;

struct Isp3AConfig {
    float target_face_luma = 0.56f;
    float target_global_luma = 0.46f;
    float face_weight = 0.70f;
    float highlight_clip_limit_pct = 3.0f;
    int flicker_hz = 50;
    float min_shutter_ms = 1.0f;
    float max_shutter_ms = 20.0f;
    float motion_shutter_cap_ms = 10.0f;
    float motion_threshold_px_s = 80.0f;
    float max_gain = 16.0f;
    float ev_deadband = 0.08f;
    float ev_damping = 0.25f;
    float max_ev_step = 0.35f;
    float max_wb_correction = 0.15f;
    int subsample_step = 2;
    std::uint32_t min_neutral_samples = 16;
};

struct Isp3AMetrics {
    std::array<std::uint32_t, 256> histogram{};
    float luma_p10 = 0.0f, luma_p50 = 0.0f, luma_p90 = 0.0f;
    float highlight_clip_pct = 0.0f, shadow_clip_pct = 0.0f;
    std::array<float, 225> grid_luma{};
    bool has_face_roi = false;
    float face_luma = 0.0f;
    float weighted_luma = 0.0f;
    float wb_cb_err = 0.0f, wb_cr_err = 0.0f;
    const char* wb_cast = "neutral";
    std::uint32_t wb_neutral_samples = 0;
    float ae_ev_bias = 0.0f, ae_shutter_ms = 10.0f, ae_gain = 1.0f;
    float awb_r_gain = 1.0f, awb_b_gain = 1.0f;
};

class Isp3AEngine {
public:
    void reset();
    void set_config(Isp3AConfig config);
    Isp3AMetrics analyze(const std::uint8_t* nv12, int width, int height, int stride,
                         std::optional<Rect> face_roi, float motion_px_s, ColorSpec spec,
                         bool face_priority = true);
    Isp3AMetrics analyze_timed(const std::uint8_t* nv12, int width, int height, int stride,
                               std::uint64_t now_ns, std::optional<Rect> face_roi, float motion_px_s,
                               ColorSpec spec, bool face_priority = true);
    Isp3AMetrics analyze_with_hw_hist(const std::uint8_t* nv12, int width, int height, int stride,
                                      std::optional<Rect> face_roi, float motion_px_s, ColorSpec spec,
                                      const std::array<std::uint32_t, 256>* hw_hist,
                                      bool face_priority = true, std::uint64_t now_ns = 0,
                                      const FrameAnalysisCache* cache = nullptr);

private:
    enum class Cast { Neutral, Warm, Cool };
    Isp3AConfig config_{};
    int grid_width_ = 0;
    std::vector<std::uint8_t> x_grid_;
    std::optional<std::uint64_t> previous_ns_;
    std::optional<float> previous_scene_luma_;
    Cast cast_ = Cast::Neutral;
    bool moving_ = false;
    float ev_bias_ = 0.0f;
    float r_gain_ = 1.0f;
    float b_gain_ = 1.0f;
};

}  // namespace pocket::quality
