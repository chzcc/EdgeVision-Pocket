#include "quality/color_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace pocket::quality {
namespace {

constexpr int code_count = 256;

std::size_t uv_index(int cb, int cr) {
    return (static_cast<std::size_t>(cb) << 8) | static_cast<std::size_t>(cr);
}

std::uint16_t pack_uv(int cb, int cr) {
    return static_cast<std::uint16_t>(cb | (cr << 8));
}

int round_signed(int value, int divisor) {
    return value < 0 ? -((-value + divisor / 2) / divisor) : (value + divisor / 2) / divisor;
}

int expand_chroma(int code) {
    // Round the positive code, including the 128 offset, before centering it.
    return std::clamp((code * 255 - 3968 + 112) / 224, 0, 255) - 128;
}

int compress_chroma(int centered) {
    return std::clamp((centered * 224 + 128 * 255 + 127) / 255, 16, 240);
}

double tone(ColorProfile profile, double y) {
    switch (profile) {
        case ColorProfile::Standard: return y;
        case ColorProfile::Flat: return 0.055 + 0.85 * std::pow(y, 0.88);
        case ColorProfile::CinemaWarm: {
            const double shoulder = std::max(0.0, (y - 0.72) / 0.28);
            return y + 0.26 * y * (1 - y) * (2 * y - 1) - 0.045 * shoulder * shoulder;
        }
        case ColorProfile::Portrait: {
            const double shoulder = std::max(0.0, (y - 0.68) / 0.32);
            return std::pow(y, 0.93) - 0.035 * shoulder * shoulder;
        }
    }
    return y;
}

int sharpen(const std::uint8_t* center, int stride, int amount, int threshold) {
    const int y = *center;
    int sum = 0;
    int max_gradient = 0;
    for (int row = -1; row <= 1; ++row) {
        const auto* neighbor = center + static_cast<std::ptrdiff_t>(row) * stride;
        for (int x = -1; x <= 1; ++x) {
            sum += neighbor[x];
            max_gradient = std::max(max_gradient, std::abs(y - neighbor[x]));
        }
    }
    if (max_gradient < threshold) return y;
    const int detail = 9 * y - sum;
    const int cored = std::max(0, std::abs(detail) - 9 * threshold);
    return std::clamp(y + round_signed((detail < 0 ? -cored : cored) * amount, 9 * 256), 0, 255);
}

#if defined(__ARM_NEON) || defined(__aarch64__)
int16x8_t scale_chroma(int16x8_t centered, int factor, int bias) {
    const auto offset = vdupq_n_s32(bias);
    const auto lo = vmlaq_n_s32(offset, vmovl_s16(vget_low_s16(centered)), factor);
    const auto hi = vmlaq_n_s32(offset, vmovl_s16(vget_high_s16(centered)), factor);
    return vcombine_s16(vshrn_n_s32(lo, 16), vshrn_n_s32(hi, 16));
}
#endif

#if defined(__aarch64__)
uint8x16_t lookup_luma(const uint8x16x4_t (&tables)[4], uint8x16_t indices) {
    // Each lookup returns zero outside its 64 entries. Exactly one contributes per lane.
    const auto v0 = vqtbl4q_u8(tables[0], indices);
    const auto v1 = vqtbl4q_u8(tables[1], vsubq_u8(indices, vdupq_n_u8(64)));
    const auto v2 = vqtbl4q_u8(tables[2], vsubq_u8(indices, vdupq_n_u8(128)));
    const auto v3 = vqtbl4q_u8(tables[3], vsubq_u8(indices, vdupq_n_u8(192)));
    return vorrq_u8(vorrq_u8(v0, v1), vorrq_u8(v2, v3));
}
#endif

}  // namespace

ColorPipeline::ColorPipeline(ColorConfig config) {
    input_range_ = config.input.range;
    output_range_ = config.output.range;
    range_applied_ = input_range_ != ColorRange::Unknown && output_range_ != ColorRange::Unknown &&
                     input_range_ != output_range_;
    matrix_applied_ = config.input.matrix != ColorMatrix::Unknown &&
                      config.output.matrix != ColorMatrix::Unknown &&
                      config.input.matrix != config.output.matrix;
    if (std::isfinite(config.sharpen_amount)) {
        sharpen_q8_ = static_cast<int>(std::lround(std::clamp(config.sharpen_amount, 0.0f, 4.0f) * 256));
    }
    coring_threshold_ = std::clamp(config.coring_threshold, 0, 255);
    identity_ = !range_applied_ && !matrix_applied_ && config.profile == ColorProfile::Standard &&
                sharpen_q8_ == 0;

    switch (config.profile) {
        case ColorProfile::Standard: break;
        case ColorProfile::Flat: saturation_q8_ = 224; break;
        case ColorProfile::CinemaWarm:
            saturation_q8_ = 246;
            vibrance_q8_ = 20;
            warmth_cb_ = -3;
            warmth_cr_ = 4;
            break;
        case ColorProfile::Portrait:
            saturation_q8_ = 252;
            vibrance_q8_ = 14;
            warmth_cb_ = -1;
            warmth_cr_ = 2;
            skin_protection_q10_ = 896;
            break;
    }

    if (matrix_applied_) {
        const bool from_601 = config.input.matrix == ColorMatrix::Bt601;
        const double kr_in = from_601 ? 0.299 : 0.2126;
        const double kb_in = from_601 ? 0.114 : 0.0722;
        const double kr_out = from_601 ? 0.2126 : 0.299;
        const double kb_out = from_601 ? 0.0722 : 0.114;
        const double kg_in = 1 - kr_in - kb_in;
        const double kg_out = 1 - kr_out - kb_out;
        const double y_cb = 2 * (1 - kb_in) * (kb_out - kg_out * kb_in / kg_in);
        const double y_cr = 2 * (1 - kr_in) * (kr_out - kg_out * kr_in / kg_in);
        const std::array<double, 6> coefficients{
            y_cb, y_cr, (2 * (1 - kb_in) - y_cb) / (2 * (1 - kb_out)),
            -y_cr / (2 * (1 - kb_out)), -y_cb / (2 * (1 - kr_out)),
            (2 * (1 - kr_in) - y_cr) / (2 * (1 - kr_out))};
        for (std::size_t i = 0; i < matrix_.size(); ++i) {
            matrix_[i] = static_cast<int>(std::lround(coefficients[i] * 4096));
        }
    }

    const bool limited_input = input_range_ == ColorRange::Limited;
    const bool limited_output = range_applied_ ? output_range_ == ColorRange::Limited : limited_input;
    const bool remap_luma = range_applied_ || config.profile != ColorProfile::Standard;
    const int input_black = limited_input ? 16 : 0;
    const int input_span = limited_input ? 219 : 255;
    const int output_black = limited_output ? 16 : 0;
    const int output_span = limited_output ? 219 : 255;
    for (int code = 0; code < 256; ++code) {
        const double y = std::clamp(static_cast<double>(code - input_black) / input_span, 0.0, 1.0);
        y_lut_[code] = static_cast<std::uint8_t>(remap_luma
            ? std::lround(output_black + output_span * tone(config.profile, y)) : code);
    }

    pure_range_scale_ = range_applied_ && !matrix_applied_ && saturation_q8_ == 256 &&
                        vibrance_q8_ == 0 && warmth_cb_ == 0 && warmth_cr_ == 0;
    if (pure_range_scale_) {
        for (int code = 0; code < code_count; ++code) {
            chroma_lut_[code] = static_cast<std::uint8_t>(grade_chroma({code, code}).cb);
        }
    } else if (!identity_) {
        uv_lut_.resize(code_count * code_count);
        if (matrix_applied_) matrix_luma_lut_.resize(code_count * code_count);
        for (int cb = 0; cb < code_count; ++cb) {
            for (int cr = 0; cr < code_count; ++cr) {
                const auto index = uv_index(cb, cr);
                const auto graded = grade_chroma({cb, cr});
                uv_lut_[index] = pack_uv(graded.cb, graded.cr);
                // Both BT.601/709 directions peak at an absolute offset of 42 codes.
                if (matrix_applied_) matrix_luma_lut_[index] = static_cast<std::int8_t>(matrix_luma({cb, cr}));
            }
        }
    }
}

int ColorPipeline::matrix_luma(Chroma chroma) const {
    const bool limited = input_range_ == ColorRange::Limited;
    const int cb = limited ? expand_chroma(chroma.cb) : chroma.cb - 128;
    const int cr = limited ? expand_chroma(chroma.cr) : chroma.cr - 128;
    const int delta = matrix_[0] * cb + matrix_[1] * cr;
    return limited ? round_signed(delta * 219, 4096 * 255) : round_signed(delta, 4096);
}

ColorPipeline::Chroma ColorPipeline::grade_chroma(Chroma chroma) const {
    const bool stylized = saturation_q8_ != 256 || vibrance_q8_ != 0 || warmth_cb_ != 0 || warmth_cr_ != 0;
    if (!range_applied_ && !matrix_applied_ && !stylized) return chroma;
    const bool limited_input = input_range_ == ColorRange::Limited;
    int cb = limited_input ? expand_chroma(chroma.cb) : chroma.cb - 128;
    int cr = limited_input ? expand_chroma(chroma.cr) : chroma.cr - 128;
    if (matrix_applied_) {
        const int converted_cb = round_signed(matrix_[2] * cb + matrix_[3] * cr, 4096);
        cr = round_signed(matrix_[4] * cb + matrix_[5] * cr, 4096);
        cb = converted_cb;
    }
    if (stylized) {
        const int magnitude = std::min(128, std::max(std::abs(cb), std::abs(cr)));
        const int saturation = saturation_q8_ + vibrance_q8_ * (128 - 2 * magnitude) / 128;
        int weight = 1024;
        if (skin_protection_q10_) {
            const int u = cb + 20;
            const int v = cr - 25;
            // Full-range skin ellipse centered at Cb=108, Cr=153.
            const int distance_q10 = (u * u * 1024) / (23 * 23) + (v * v * 1024) / (20 * 20);
            weight -= skin_protection_q10_ * std::max(0, 1024 - distance_q10) / 1024;
        }
        cb += round_signed(((saturation - 256) * cb + 256 * warmth_cb_) * weight, 256 * 1024);
        cr += round_signed(((saturation - 256) * cr + 256 * warmth_cr_) * weight, 256 * 1024);
    }
    const bool limited_output = range_applied_ ? output_range_ == ColorRange::Limited : limited_input;
    return limited_output ? Chroma{compress_chroma(cb), compress_chroma(cr)}
                          : Chroma{std::clamp(cb + 128, 0, 255), std::clamp(cr + 128, 0, 255)};
}

void ColorPipeline::grade_chroma_row(const std::uint8_t* src, std::uint8_t* dst, int width) const {
    const int paired_width = width & ~1;
    int x = 0;
    if (pure_range_scale_) {
#if defined(__ARM_NEON) || defined(__aarch64__)
        const bool expand = input_range_ == ColorRange::Limited;
        // Q16 factors preserve every 8-bit code. The small expansion bias resolves
        // exact half codes toward the higher code, including negative chroma.
        const int factor = expand ? 74606 : 57569;
        const int bias = expand ? 32832 : 32768;
        const auto center = vdupq_n_s16(128);
        for (; x <= paired_width - 16; x += 16) {
            const auto codes = vld1q_u8(src + x);
            const auto lo = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(codes))), center);
            const auto hi = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(codes))), center);
            vst1q_u8(dst + x, vcombine_u8(vqmovun_s16(vaddq_s16(scale_chroma(lo, factor, bias), center)),
                                         vqmovun_s16(vaddq_s16(scale_chroma(hi, factor, bias), center))));
        }
#endif
        for (; x < paired_width; ++x) dst[x] = chroma_lut_[src[x]];
    } else {
        const auto store_pair = [&](int pair) {
            const auto uv = uv_lut_[uv_index(src[pair], src[pair + 1])];
            dst[pair] = static_cast<std::uint8_t>(uv);
            dst[pair + 1] = static_cast<std::uint8_t>(uv >> 8);
        };
        for (; x <= paired_width - 8; x += 8) {
#if defined(__aarch64__)
            if (x <= paired_width - 16) {
                __builtin_prefetch(uv_lut_.data() + uv_index(src[x + 8], src[x + 9]));
            }
#endif
            store_pair(x);
            store_pair(x + 2);
            store_pair(x + 4);
            store_pair(x + 6);
        }
        for (; x < paired_width; x += 2) store_pair(x);
    }
    if (paired_width < width) dst[paired_width] = src[paired_width];
}

void ColorPipeline::grade_scanline_ycbcr(const std::uint8_t* src_y, const std::uint8_t* src_uv,
                                         int width, std::uint8_t* dst_ycbcr, int split_x) const {
    if (!src_y || !src_uv || !dst_ycbcr || width <= 0) return;
    int x = 0;
    const int raw_width = identity_ ? width : std::clamp(split_x, 0, width);
#if defined(__ARM_NEON) || defined(__aarch64__)
    for (; x <= raw_width - 16; x += 16, dst_ycbcr += 48) {
        const auto uv = vld2_u8(src_uv + x);
        const auto u = vzip_u8(uv.val[0], uv.val[0]);
        const auto v = vzip_u8(uv.val[1], uv.val[1]);
        const uint8x16x3_t ycbcr{{vld1q_u8(src_y + x), vcombine_u8(u.val[0], u.val[1]),
                                 vcombine_u8(v.val[0], v.val[1])}};
        vst3q_u8(dst_ycbcr, ycbcr);
    }
#endif
    const auto store_pixel = [&](std::uint8_t y, std::uint16_t uv) {
        dst_ycbcr[0] = y;
        dst_ycbcr[1] = static_cast<std::uint8_t>(uv);
        dst_ycbcr[2] = static_cast<std::uint8_t>(uv >> 8);
        dst_ycbcr += 3;
    };
    for (; x <= raw_width - 2; x += 2) {
        const auto uv = pack_uv(src_uv[x], src_uv[x + 1]);
        store_pixel(src_y[x], uv);
        store_pixel(src_y[x + 1], uv);
    }
    const auto store_edge_pair = [&] {
        const int pair = std::min(x & ~1, (width & ~1) - 2);
        const Chroma raw = pair < 0 ? Chroma{128, 128} : Chroma{src_uv[pair], src_uv[pair + 1]};
        const bool has_second = x < width - 1;
        const auto raw_uv = pack_uv(raw.cb, raw.cr);
        const bool graded_pair = x + has_second >= raw_width;
        const auto index = uv_index(raw.cb, raw.cr);
        const auto graded_uv = !graded_pair ? raw_uv : pure_range_scale_
            ? pack_uv(chroma_lut_[raw.cb], chroma_lut_[raw.cr]) : uv_lut_[index];
        const int offset = graded_pair && matrix_applied_ ? matrix_luma_lut_[index] : 0;
        const auto store = [&] {
            const int y = src_y[x];
            if (x < raw_width) store_pixel(src_y[x], raw_uv);
            else store_pixel(y_lut_[std::clamp(y + offset, 0, 255)], graded_uv);
            ++x;
        };
        store();
        if (has_second) store();
    };
    if (x < raw_width) store_edge_pair();
    if (!identity_ && !matrix_applied_) {
        const auto grade_pairs = [&](auto lookup_uv) {
            const auto store_pair = [&](int pair) {
                const auto uv = lookup_uv(src_uv[pair], src_uv[pair + 1]);
                store_pixel(y_lut_[src_y[pair]], uv);
                store_pixel(y_lut_[src_y[pair + 1]], uv);
            };
            for (; x <= width - 4; x += 4) {
                store_pair(x);
                store_pair(x + 2);
            }
            if (x <= width - 2) {
                store_pair(x);
                x += 2;
            }
        };
        if (pure_range_scale_) {
            grade_pairs([&](int cb, int cr) { return pack_uv(chroma_lut_[cb], chroma_lut_[cr]); });
        } else {
            grade_pairs([&](int cb, int cr) { return uv_lut_[uv_index(cb, cr)]; });
        }
    }
    while (x < width) store_edge_pair();
}

void ColorPipeline::grade_nv12_planes(const std::uint8_t* src_y, const std::uint8_t* src_uv,
                                       int width, int height, int src_stride, std::uint8_t* dst_y,
                                       std::uint8_t* dst_uv, int dst_stride) const {
    if (!src_y || !src_uv || !dst_y || !dst_uv || width <= 0 || height <= 0 ||
        src_stride < width || dst_stride < width) return;
    const int chroma_rows = height / 2;
    if (identity_) {
        for (int row = 0; row < height; ++row) {
            const auto* y = src_y + static_cast<std::ptrdiff_t>(row) * src_stride;
            auto* out = dst_y + static_cast<std::ptrdiff_t>(row) * dst_stride;
            if (out != y) std::memcpy(out, y, static_cast<std::size_t>(width));
        }
    } else if (!sharpen_q8_ && !matrix_applied_) {
#if defined(__aarch64__)
        const auto* lut = y_lut_.data();
        const uint8x16x4_t tables[4] = {vld1q_u8_x4(lut), vld1q_u8_x4(lut + 64),
                                       vld1q_u8_x4(lut + 128), vld1q_u8_x4(lut + 192)};
#endif
        for (int row = 0; row < height; ++row) {
            const auto* y = src_y + static_cast<std::ptrdiff_t>(row) * src_stride;
            auto* out = dst_y + static_cast<std::ptrdiff_t>(row) * dst_stride;
            int x = 0;
#if defined(__aarch64__)
            for (; x <= width - 16; x += 16) {
                vst1q_u8(out + x, lookup_luma(tables, vld1q_u8(y + x)));
            }
#else
            for (; x <= width - 8; x += 8) {
                out[x] = y_lut_[y[x]];
                out[x + 1] = y_lut_[y[x + 1]];
                out[x + 2] = y_lut_[y[x + 2]];
                out[x + 3] = y_lut_[y[x + 3]];
                out[x + 4] = y_lut_[y[x + 4]];
                out[x + 5] = y_lut_[y[x + 5]];
                out[x + 6] = y_lut_[y[x + 6]];
                out[x + 7] = y_lut_[y[x + 7]];
            }
#endif
            for (; x < width; ++x) out[x] = y_lut_[y[x]];
        }
    } else {
        const int min_y = input_range_ == ColorRange::Limited ? 16 : 0;
        const int max_y = input_range_ == ColorRange::Limited ? 235 : 255;
        for (int row = 0; row < height; ++row) {
            const auto* y = src_y + static_cast<std::ptrdiff_t>(row) * src_stride;
            auto* out = dst_y + static_cast<std::ptrdiff_t>(row) * dst_stride;
            const auto* uv = chroma_rows > 0
                ? src_uv + static_cast<std::ptrdiff_t>(std::min(row / 2, chroma_rows - 1)) * src_stride
                : nullptr;
            for (int x = 0; x < width; ++x) {
                int code = y[x];
                if (sharpen_q8_ && row > 0 && row < height - 1 && x > 0 && x < width - 1) {
                    code = sharpen(y + x, src_stride, sharpen_q8_, coring_threshold_);
                }
                if (matrix_applied_ && uv && width >= 2) {
                    const int pair = std::min(x & ~1, (width & ~1) - 2);
                    code = std::clamp(code + matrix_luma_lut_[uv_index(uv[pair], uv[pair + 1])], min_y, max_y);
                }
                out[x] = y_lut_[code];
            }
        }
    }
    for (int row = 0; row < chroma_rows; ++row) {
        const auto* uv = src_uv + static_cast<std::ptrdiff_t>(row) * src_stride;
        auto* out = dst_uv + static_cast<std::ptrdiff_t>(row) * dst_stride;
        if (identity_) {
            if (out != uv) std::memcpy(out, uv, static_cast<std::size_t>(width));
        } else {
            grade_chroma_row(uv, out, width);
        }
    }
}

}  // namespace pocket::quality
