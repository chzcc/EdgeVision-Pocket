#pragma once

#include "system/power_governor.hpp"

namespace pocket::system {

struct BudgetDecision {
    PowerTier effective_tier = PowerTier::Standby;
    float bpu_hz = 0;
    float jpeg_hz = 0;
    float advisor_hz = 0;
    bool allow_eis = false;
    bool allow_sharpness = false;
    bool degraded_thermal = false;
    std::uint32_t estimated_mw = 0;
};

class EnergyBudgetController {
public:
    // Slack and age use the same monotonic clock as the frame deadlines.
    // This policy only schedules media work. UART and recording are independent.
    BudgetDecision decide(PowerTier tier, ThermalState thermal, double deadline_slack_ms,
                          double record_queue_age_ms) const;
};

}  // namespace pocket::system
