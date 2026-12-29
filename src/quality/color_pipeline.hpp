#pragma once

#include "quality/color_spec.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace pocket::quality {

class ColorPipeline {
public:
    explicit ColorPipeline(ColorConfig config = {});
    bool is_identity() const { return identity_; }
    bool range_applied() const { return range_applied_; }

    // For odd widths, the last pixel reuses the last complete chroma pair.
    void grade_scanline_ycbcr(const std::uint8_t* src_y, const std::uint8_t* src_uv,
                             int width, std::uint8_t* dst_ycbcr, int split_x = -1) const;
    // Source and destination planes use distinct storage, especially when sharpening.
    void grade_nv12_planes(const std::uint8_t* src_y, const std::uint8_t* src_uv,
                           int width, int height, int src_stride, std::uint8_t* dst_y,
                           std::uint8_t* dst_uv, int dst_stride) const;

private:
    struct Chroma { int cb; int cr; };
    int matrix_luma(Chroma chroma) const;
    Chroma grade_chroma(Chroma chroma) const;
    void grade_chroma_row(const std::uint8_t* src, std::uint8_t* dst, int width) const;

    std::array<std::uint8_t, 256> y_lut_{};
    std::array<std::uint8_t, 256> chroma_lut_{};
    std::vector<std::uint16_t> uv_lut_;
    std::vector<std::int8_t> matrix_luma_lut_;
    std::array<int, 6> matrix_{};
    ColorRange input_range_{ColorRange::Unknown};
    ColorRange output_range_{ColorRange::Unknown};
    bool range_applied_{};
    bool matrix_applied_{};
    bool identity_{};
    bool pure_range_scale_{false};
    int saturation_q8_{256};
    int vibrance_q8_{};
    int warmth_cb_{};
    int warmth_cr_{};
    int skin_protection_q10_{};
    int sharpen_q8_{};
    int coring_threshold_{};
};

}  // namespace pocket::quality
