#pragma once

#include "quality/sharpness.hpp"

#include <cstddef>
#include <string>

namespace pocket::quality {

struct FocusBenchSummary {
    ConfusionMatrix matrix;
    double balanced_accuracy{};
    double false_reject_rate{};
    double avg_cpu_us{};
    std::size_t low_texture_count{};
};

FocusBenchSummary run_p7a_focus_bench(const std::string& csv_path = "");

}  // namespace pocket::quality
