#include "quality/iq_evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace pocket::quality {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double degrees = 180.0 / pi;
constexpr double twenty_five_to_seven = 6103515625.0;

double linear(std::uint8_t code) {
    const double v = code / 255.0;
    return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
}

double lab_curve(double v) {
    constexpr double d = 6.0 / 29.0;
    return v > d * d * d ? std::cbrt(v) : v / (3 * d * d) + 4.0 / 29.0;
}

double hue(double a, double b) {
    if (a == 0 && b == 0) return 0;
    const double angle = std::atan2(b, a) * degrees;
    return angle < 0 ? angle + 360 : angle;
}

double chroma_weight(double chroma) {
    const double power = std::pow(chroma, 7);
    return std::sqrt(power / (power + twenty_five_to_seven));
}

}  // namespace

Lab srgb_to_lab(Rgb8 rgb) {
    const double r = linear(rgb.r);
    const double g = linear(rgb.g);
    const double b = linear(rgb.b);
    const double x = lab_curve((0.4124564 * r + 0.3575761 * g + 0.1804375 * b) / 0.95047);
    const double y = lab_curve(0.2126729 * r + 0.7151522 * g + 0.0721750 * b);
    const double z = lab_curve((0.0193339 * r + 0.1191920 * g + 0.9503041 * b) / 1.08883);
    return {116 * y - 16, 500 * (x - y), 200 * (y - z)};
}

double delta_e_2000(Lab reference, Lab sample) {
    const double mean_c = (std::hypot(reference.a, reference.b) + std::hypot(sample.a, sample.b)) / 2;
    const double g = 0.5 * (1 - chroma_weight(mean_c));
    const double a1 = (1 + g) * reference.a;
    const double a2 = (1 + g) * sample.a;
    const double c1 = std::hypot(a1, reference.b);
    const double c2 = std::hypot(a2, sample.b);
    const double h1 = hue(a1, reference.b);
    const double h2 = hue(a2, sample.b);
    const double h_sum = h1 + h2;
    const bool both_chromatic = c1 != 0 && c2 != 0;
    double delta_h = 0;
    double mean_h = h_sum;
    if (both_chromatic) {
        delta_h = h2 - h1;
        // Keep exact half-turn inputs on the same branch despite atan2 rounding.
        if (std::abs(delta_h) <= 180 + 1e-12) {
            mean_h = h_sum / 2;
        } else {
            delta_h += delta_h > 0 ? -360 : 360;
            mean_h = (h_sum + (h_sum < 360 ? 360 : -360)) / 2;
        }
    }

    const double mean_l = (reference.l + sample.l) / 2;
    const double mean_adjusted_c = (c1 + c2) / 2;
    const double l_offset = mean_l - 50;
    const double t = 1 - 0.17 * std::cos((mean_h - 30) / degrees)
                     + 0.24 * std::cos(2 * mean_h / degrees)
                     + 0.32 * std::cos((3 * mean_h + 6) / degrees)
                     - 0.20 * std::cos((4 * mean_h - 63) / degrees);
    const double s_l = 1 + 0.015 * l_offset * l_offset / std::sqrt(20 + l_offset * l_offset);
    const double s_c = 1 + 0.045 * mean_adjusted_c;
    const double s_h = 1 + 0.015 * mean_adjusted_c * t;
    const double h_offset = (mean_h - 275) / 25;
    const double rotation = -2 * chroma_weight(mean_adjusted_c) *
                            std::sin(60 * std::exp(-h_offset * h_offset) / degrees);
    const double l_term = (sample.l - reference.l) / s_l;
    const double c_term = (c2 - c1) / s_c;
    const double h_term = 2 * std::sqrt(c1 * c2) * std::sin(delta_h / (2 * degrees)) / s_h;
    return std::sqrt(l_term * l_term + c_term * c_term + h_term * h_term + rotation * c_term * h_term);
}

GrayscaleEvaluation evaluate_grayscale(const std::vector<double>& measured_luma) {
    if (measured_luma.size() < 3) return {};
    for (const double value : measured_luma) {
        if (!std::isfinite(value) || value < 0 || value > 1) return {};
    }
    const double steps = static_cast<double>(measured_luma.size() - 1);
    double xy = 0;
    double xx = 0;
    for (std::size_t i = 1; i < measured_luma.size() - 1; ++i) {
        if (measured_luma[i] <= 0) continue;
        const double x = std::log(i / steps);
        xy += x * std::log(measured_luma[i]);
        xx += x * x;
    }
    const bool monotonic = std::is_sorted(measured_luma.begin(), measured_luma.end());
    if (xx == 0) return {false, monotonic, 0.0, 0.0};
    const double gamma = xy / xx;
    double squares = 0;
    for (std::size_t i = 0; i < measured_luma.size(); ++i) {
        const double expected = i == 0 ? 0 : std::pow(i / steps, gamma);
        const double error = measured_luma[i] - expected;
        squares += error * error;
    }
    return {true, monotonic, gamma, std::sqrt(squares / measured_luma.size())};
}

ColorPatchEvaluation evaluate_color_patches(const std::vector<Rgb8>& references,
                                            const std::vector<Rgb8>& samples,
                                            const std::vector<double>& patch_std) {
    const auto count = references.size();
    if (count == 0 || samples.size() != count || (!patch_std.empty() && patch_std.size() != count)) return {};
    ColorPatchEvaluation result;
    std::size_t neutral_count = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto reference = srgb_to_lab(references[i]);
        const auto sample = srgb_to_lab(samples[i]);
        const double distance = delta_e_2000(reference, sample);
        result.mean_delta_e += distance;
        result.max_delta_e = std::max(result.max_delta_e, distance);
        if (references[i].r == references[i].g && references[i].g == references[i].b) {
            result.mean_delta_c += std::hypot(sample.a - reference.a, sample.b - reference.b);
            ++neutral_count;
        }
        if (!patch_std.empty()) {
            const double noise = patch_std[i];
            if (!std::isfinite(noise) || noise <= 0) return {};
            const auto rgb = samples[i];
            const double luma = 0.2126 * rgb.r + 0.7152 * rgb.g + 0.0722 * rgb.b;
            result.mean_snr_db += 20 * (std::log10(std::max(1.0, luma)) - std::log10(noise));
        }
    }
    result.mean_delta_e /= count;
    if (neutral_count) result.mean_delta_c /= neutral_count;
    result.mean_snr_db /= count;
    result.valid = true;
    return result;
}

}  // namespace pocket::quality
