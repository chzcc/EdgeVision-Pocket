#pragma once

#include "quality/sharpness.hpp"

#include <cstdint>
#include <optional>

namespace pocket::eis {

struct EisConfig {
    double max_crop_margin_ratio = 0.075;
    double smooth_alpha = 0.15;
    int search_radius = 16;
};

struct EisMotion {
    double dx_px = 0.0;
    double dy_px = 0.0;
    bool valid = false;
};

struct EisCropWindow {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    double retain_w_ratio = 1.0;
    double retain_h_ratio = 1.0;
    int black_border_pixels = 0;
};

class EisStabilizer {
public:
    static constexpr bool feeds_back_to_gimbal = false;

    explicit EisStabilizer(EisConfig config = {});

    // Positive shift means image content moved right/down from prev_y to curr_y.
    // The optional ROI is excluded in both planes. Use the union for a moving subject.
    EisMotion estimate_background_shift(const std::uint8_t* prev_y, const std::uint8_t* curr_y,
                                        int width, int height, int stride,
                                        std::optional<quality::Rect> exclude_roi = std::nullopt) const;
    EisCropWindow update(EisMotion shift, int width, int height);
    // Source is strided; destination is packed. The caller owns non-overlapping buffers.
    bool crop_and_resize_y_plane(const std::uint8_t* src, int width, int height, int stride,
                                 const EisCropWindow& win, std::uint8_t* dst) const;
    // Both buffers are packed NV12 and must not overlap.
    bool crop_and_resize_nv12(const std::uint8_t* src, int width, int height,
                              const EisCropWindow& win, std::uint8_t* dst) const;

private:
    EisConfig config_;
    int width_ = 0;
    int height_ = 0;
    double residual_x_ = 0.0;
    double residual_y_ = 0.0;
};

struct EisBenchResult {
    double pre_hf_rms = 0.0;
    double post_hf_rms = 0.0;
    double rms_reduction_ratio = 0.0;
    double min_retain_w = 1.0;
    double min_retain_h = 1.0;
    int black_border_pixels = 0;
    double avg_cpu_us = 0.0;
    bool subject_motion_ignored = false;
    double avg_crop_us = 0.0;
};

EisBenchResult run_p8b_eis_bench();

}  // namespace pocket::eis
