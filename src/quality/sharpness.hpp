#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace pocket::quality {

struct Rect { int x{}; int y{}; int w{}; int h{}; };
enum class SharpnessLabel { Sharp, BlurSuspect, LowTexture, InvalidRoi };

struct SharpnessMetrics {
    double laplacian_var{};
    double tenengrad_mean{};
    double contrast_std{};
    SharpnessLabel label{SharpnessLabel::InvalidRoi};
};

struct SharpnessThresholds {
    double low_texture_std{6.0};
    double blur_laplacian_var{80.0};
};

class SharpnessEvaluator {
public:
    static SharpnessMetrics evaluate_y_plane(const std::uint8_t* y_plane, int width, int height,
                                            int stride, Rect roi, SharpnessThresholds thresholds = {});
    static std::optional<double> aggregate_afm_grid(const std::array<double, 225>& grid_15x15,
                                                   int img_w, int img_h, Rect roi);
};

struct ConfusionMatrix {
    int tp{}, fn{}, fp{}, tn{};
    double balanced_accuracy() const;
    double false_reject_rate() const;
};

}  // namespace pocket::quality
