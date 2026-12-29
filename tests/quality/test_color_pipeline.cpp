#include "quality/color_pipeline.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>

namespace {
using namespace pocket::quality;

// Each of the 32-pixel vector body and 15-pixel tail sees all 256 codes.
constexpr int width = 47;
constexpr int height = 18;
constexpr int body_width = 32;
constexpr int src_stride = 51;
constexpr int dst_stride = 56;
constexpr std::uint8_t padding = 0xab;
static_assert(height * (width - body_width) >= 256);

void compare_planes_to_scalar(ColorProfile profile, ColorRange input, ColorRange output) {
    const ColorPipeline pipeline({profile, {ColorMatrix::Bt601, input}, {ColorMatrix::Bt601, output}});
    std::array<std::uint8_t, src_stride * height> y{};
    std::array<std::uint8_t, src_stride * (height / 2)> uv{};
    std::array<std::uint8_t, dst_stride * height> graded_y;
    std::array<std::uint8_t, dst_stride * (height / 2)> graded_uv;
    graded_y.fill(padding);
    graded_uv.fill(padding);
    for (int row = 0; row < height; ++row) {
        for (int x = 0; x < width; ++x) {
            const int code = x < body_width ? row * body_width + x
                                            : row * (width - body_width) + x - body_width;
            y[static_cast<std::size_t>(row) * src_stride + x] = static_cast<std::uint8_t>(code);
        }
    }
    for (std::size_t i = 0; i < uv.size(); ++i) uv[i] = static_cast<std::uint8_t>(i * 37);

    pipeline.grade_nv12_planes(y.data(), uv.data(), width, height, src_stride, graded_y.data(),
                               graded_uv.data(), dst_stride);
    for (int row = 0; row < height; ++row) {
        const auto* raw_uv = uv.data() + row / 2 * src_stride;
        const auto* actual_uv = graded_uv.data() + row / 2 * dst_stride;
        const auto* actual_y = graded_y.data() + row * dst_stride;
        std::array<std::uint8_t, width * 3> scalar{};
        pipeline.grade_scanline_ycbcr(y.data() + row * src_stride, raw_uv, width, scalar.data());
        for (int x = 0; x < dst_stride; ++x) {
            const auto expected_y = x < width ? scalar[x * 3] : padding;
            const auto expected_uv = x < width - 1 ? scalar[x * 3 + 1 + (x & 1)]
                                  : x == width - 1 ? raw_uv[x] : padding;
            if (actual_y[x] != expected_y || actual_uv[x] != expected_uv) {
                std::cerr << "LUT mismatch, profile=" << static_cast<int>(profile)
                          << " input=" << static_cast<int>(input) << " output=" << static_cast<int>(output)
                          << " row=" << row << " column=" << x << '\n';
                std::exit(1);
            }
        }
    }
}
}  // namespace

int main() {
    for (const auto profile : {ColorProfile::Standard, ColorProfile::Flat, ColorProfile::CinemaWarm,
                               ColorProfile::Portrait}) {
        for (const auto input : {ColorRange::Limited, ColorRange::Full}) {
            for (const auto output : {ColorRange::Limited, ColorRange::Full}) {
                compare_planes_to_scalar(profile, input, output);
            }
        }
    }
}
