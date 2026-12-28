#include "quality/focus_bench.hpp"

#include <array>
#include <chrono>
#include <fstream>
#include <locale>
#include <stdexcept>
#include <vector>

namespace pocket::quality {
namespace {

constexpr int width = 640, height = 360;
enum class Chart { Sharp, Defocus, MotionBlur, LowTexture };

struct Distance {
    double meters;
    int cell;
};

constexpr std::array<Distance, 4> distances{{{0.5, 30}, {1.0, 22}, {2.0, 15}, {3.0, 10}}};

const char* name(Chart chart) {
    switch (chart) {
        case Chart::Sharp: return "sharp";
        case Chart::Defocus: return "defocus";
        case Chart::MotionBlur: return "motion_blur";
        case Chart::LowTexture: return "low_texture";
    }
    return "invalid";
}

const char* name(SharpnessLabel label) {
    switch (label) {
        case SharpnessLabel::Sharp: return "sharp";
        case SharpnessLabel::BlurSuspect: return "blur_suspect";
        case SharpnessLabel::LowTexture: return "low_texture";
        case SharpnessLabel::InvalidRoi: return "invalid_roi";
    }
    return "invalid";
}

// Evaluate a periodic square wave after one box filter. Multiplying two filtered
// waves makes a checkerboard with the corresponding separable 2D defocus.
std::vector<double> wave(int size, int cell, int phase, int radius) {
    const int period = 2 * cell;
    std::vector<double> cycle(period);
    for (int index = 0; index < period; ++index) {
        int sum = 0;
        for (int offset = -radius; offset <= radius; ++offset) {
            const int source = (index + offset + period) % period;
            sum += source < cell ? 1 : -1;
        }
        cycle[index] = static_cast<double>(sum) / (2 * radius + 1);
    }
    std::vector<double> values(size);
    for (int i = 0; i < size; ++i) values[i] = cycle[(i + phase) % period];
    return values;
}

void draw_chart(std::vector<std::uint8_t>& plane, Chart chart, int cell, int variant) {
    const bool stripes = chart == Chart::MotionBlur || (chart == Chart::Sharp && variant % 2 == 1);
    const int radius = chart == Chart::Defocus ? 2 * cell / 3 :
                      chart == Chart::MotionBlur ? 3 * cell / 4 : 0;
    const auto columns = wave(width, cell, 3 * variant, radius);
    const auto rows = stripes ? std::vector<double>(height, 1.0) : wave(height, cell, 5 * variant, radius);
    const int amplitude = chart == Chart::LowTexture ? 2 : 65 + variant % 8;
    for (int y = 0; y < height; ++y) {
        auto* row = plane.data() + y * width;
        for (int x = 0; x < width; ++x)
            row[x] = static_cast<std::uint8_t>(128 + amplitude * columns[x] * rows[y]);
    }
}

}  // namespace

FocusBenchSummary run_p7a_focus_bench(const std::string& csv_path) {
    std::ofstream output;
    if (!csv_path.empty()) {
        output.imbue(std::locale::classic());
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(csv_path);
        output << "sample_id,distance_m,ground_truth,predicted,laplacian_var,tenengrad_mean,contrast_std,cpu_us\n";
    }

    FocusBenchSummary summary{};
    std::vector<std::uint8_t> plane(width * height);
    int sample_id = 0;
    double total_us = 0;
    const auto evaluate = [&](const Distance& distance, Chart chart, int variant) {
        draw_chart(plane, chart, distance.cell, variant);
        const auto begin = std::chrono::steady_clock::now();
        const auto metrics = SharpnessEvaluator::evaluate_y_plane(plane.data(), width, height, width,
                                                                   {0, 0, width, height});
        const double cpu_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
        if (metrics.label == SharpnessLabel::InvalidRoi) {
            throw std::runtime_error("focus benchmark encountered InvalidRoi");
        }
        const bool sharp = metrics.label == SharpnessLabel::Sharp;
        if (chart == Chart::Sharp) {
            ++(sharp ? summary.matrix.tp : summary.matrix.fn);
        } else if (chart == Chart::Defocus || chart == Chart::MotionBlur) {
            ++(sharp ? summary.matrix.fp : summary.matrix.tn);
        }
        if (metrics.label == SharpnessLabel::LowTexture) ++summary.low_texture_count;
        ++sample_id;
        total_us += cpu_us;
        if (output.is_open()) {
            output << sample_id << ',' << distance.meters << ',' << name(chart) << ',' << name(metrics.label) << ','
                   << metrics.laplacian_var << ',' << metrics.tenengrad_mean << ',' << metrics.contrast_std << ','
                   << cpu_us << '\n';
        }
    };

    for (int sample = 0; sample < 30; ++sample) {
        const auto& distance = distances[sample % distances.size()];
        evaluate(distance, Chart::Sharp, sample);
        evaluate(distance, (sample + sample / 4) % 2 == 0 ? Chart::Defocus : Chart::MotionBlur, sample);
    }
    for (const auto& distance : distances) {
        for (int variant = 0; variant < 2; ++variant) evaluate(distance, Chart::LowTexture, variant);
    }
    if (output.is_open()) output.close();
    summary.balanced_accuracy = summary.matrix.balanced_accuracy();
    summary.false_reject_rate = summary.matrix.false_reject_rate();
    summary.avg_cpu_us = total_us / sample_id;
    return summary;
}

}  // namespace pocket::quality
