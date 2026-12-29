#pragma once

#include <cstdint>
#include <vector>

namespace pocket::quality {

struct Rgb8 { std::uint8_t r, g, b; };
struct Lab { double l, a, b; };

struct GrayscaleEvaluation {
    bool valid = false;
    bool monotonic = false;
    double gamma = 0.0;
    double rms_error = 0.0;
};

struct ColorPatchEvaluation {
    double mean_delta_e = 0.0;
    double max_delta_e = 0.0;
    double mean_delta_c = 0.0;
    double mean_snr_db = 0.0;
    bool valid = false;
};

Lab srgb_to_lab(Rgb8 rgb);
double delta_e_2000(Lab reference, Lab sample);
// Samples are normalized luma at uniformly spaced stimuli from black to white.
GrayscaleEvaluation evaluate_grayscale(const std::vector<double>& measured_luma);
// Patch standard deviations, when supplied, are positive and in 8-bit luma codes.
ColorPatchEvaluation evaluate_color_patches(const std::vector<Rgb8>& references,
                                            const std::vector<Rgb8>& samples,
                                            const std::vector<double>& patch_std = {});

}  // namespace pocket::quality
