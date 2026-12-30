#pragma once

#include "composition/framing_anchor.hpp"

#include <array>
#include <string>

namespace pocket::control {

struct StepBenchTrial {
    int trial{};
    const char* direction{};
    double init_x_pct{}, init_y_pct{};
    double settle_time_s{-1.0};  // Negative when the settling window was never completed.
    double max_overshoot_pct{};
    int reversals{};
    double soft_limit_margin_deg{};
    int limit_hits{}, unauthorized_outputs{};
    bool passed{};
};

struct CompositionBenchTrial {
    composition::AnchorMode mode{};
    int trial{}, frames{}, composed_frames{}, authorized_frames{}, shoulder_fallback_frames{};
    int occlusions{}, cancellations{}, revoke_probe_frames{};
    double in_frame_composition_rate{};
    int wrong_subject_switches{}, auto_restarts_after_revoke{};
};

struct PredictiveServoBench {
    double baseline_rms_deg{};
    double predictive_rms_deg{};
    double preset_derivative_kick_dps{};
    bool passed{};
};

std::array<StepBenchTrial, 20> run_p4b_step_bench(const std::string& csv_path = "");
std::array<CompositionBenchTrial, 6> run_p4c_composition_ab(const std::string& csv_path = "");
PredictiveServoBench run_predictive_servo_bench();

}  // namespace pocket::control
