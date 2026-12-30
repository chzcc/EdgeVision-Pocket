#include "system/energy_budget.hpp"

#include <algorithm>
#include <cmath>

namespace pocket::system {

BudgetDecision EnergyBudgetController::decide(PowerTier tier, ThermalState thermal,
                                              double deadline_slack_ms, double record_queue_age_ms) const {
    BudgetDecision result;
    result.effective_tier = tier;
    switch (tier) {
        case PowerTier::Standby: return result;
        case PowerTier::DeepEco: result.bpu_hz = 3; result.jpeg_hz = 2; break;
        case PowerTier::Eco: result.bpu_hz = 10; result.jpeg_hz = 4; break;
        case PowerTier::SteadyLocked: result.bpu_hz = 15; result.jpeg_hz = 8; break;
        case PowerTier::Active:
        case PowerTier::Follow:
        case PowerTier::Recording: result.bpu_hz = 30; result.jpeg_hz = 10; break;
    }

    const bool deadline_pressure = !std::isfinite(deadline_slack_ms) || deadline_slack_ms < 15;
    const bool recording_pressure = !std::isfinite(record_queue_age_ms) || record_queue_age_ms >= 67;
    const bool needs_identity = tier >= PowerTier::SteadyLocked;
    result.degraded_thermal = thermal >= ThermalState::Warm;
    if (thermal >= ThermalState::Hot || deadline_pressure || recording_pressure) {
        result.jpeg_hz = std::min(result.jpeg_hz, recording_pressure ? 2.0f : 5.0f);
    }
    if (thermal == ThermalState::Critical && tier == PowerTier::Active && !deadline_pressure) {
        // Active may contain an unselected subject, so preserve the detection cadence.
        result.jpeg_hz = std::min(result.jpeg_hz, 2.0f);
    }
    if (!result.degraded_thermal && !deadline_pressure && !recording_pressure) {
        result.advisor_hz = needs_identity ? (tier == PowerTier::Recording ? 5.0f : 8.0f) : 1.0f;
        result.allow_eis = needs_identity;
        result.allow_sharpness = needs_identity;
    }

    // Workload score in estimated mW. Coefficients are fixed, not hardware measurements.
    result.estimated_mw = static_cast<std::uint32_t>(900 + 30 * result.bpu_hz + 18 * result.jpeg_hz +
        14 * result.advisor_hz + 100 * result.allow_eis + 60 * result.allow_sharpness +
        350 * (tier == PowerTier::Recording));
    return result;
}

}  // namespace pocket::system
