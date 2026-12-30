#include "system/energy_budget.hpp"

#include <cstdint>
#include <iostream>

int main() {
    using namespace pocket::system;
    EnergyBudgetController controller;
    std::uint64_t total = 0, baseline = 0, eco_only = 0;
    unsigned missed_follow = 0, missed_recording = 0, unsafe_eco = 0;
    for (int second = 0; second < 3600; ++second) {
        const int phase = second % 600;
        const bool recording = phase >= 440 && phase < 505;
        const bool following = phase >= 350 && phase < 440;
        const auto tier = phase < 260 || phase >= 535 ? PowerTier::DeepEco :
            phase < 310 ? PowerTier::Eco : phase < 350 ? PowerTier::Active :
            following ? PowerTier::Follow : recording ? PowerTier::Recording : PowerTier::SteadyLocked;
        const auto thermal = phase >= 470 && phase < 505 ? ThermalState::Hot :
            phase >= 460 && phase < 535 ? ThermalState::Warm : ThermalState::Normal;
        const double slack = phase >= 410 && phase < 440 ? 8 : 100;
        const double queue_age = recording && phase >= 480 ? 90 : 0;
        const auto decision = controller.decide(tier, thermal, slack, queue_age);
        total += decision.estimated_mw;
        baseline += 900 + 30 * 30 + 18 * 10 + 14 * (recording ? 5 : 10) + 100 + 60 + 350 * recording;
        const auto eco = controller.decide(PowerTier::Eco, thermal, slack, queue_age);
        eco_only += eco.estimated_mw + 350 * recording;
        missed_follow += following && (decision.bpu_hz < 30 || decision.effective_tier != tier);
        missed_recording += recording && (decision.bpu_hz < 30 || decision.effective_tier != tier);
        unsafe_eco += (following || recording) && eco.bpu_hz < 30;
        if ((thermal != ThermalState::Normal || slack < 15 || queue_age >= 67) &&
            (decision.allow_eis || decision.allow_sharpness || decision.advisor_hz != 0)) return 1;
    }
    const auto critical = controller.decide(PowerTier::Follow, ThermalState::Critical, -10, 120);
    std::cout << "estimated_mJ=" << total << " fixed_v2_mJ=" << baseline << " eco_only_mJ=" << eco_only
              << " missed_follow=" << missed_follow << " missed_recording=" << missed_recording << '\n';
    return total * 5 <= baseline * 4 && !missed_follow && !missed_recording && unsafe_eco > 0 &&
        critical.bpu_hz == 30 && critical.degraded_thermal ? 0 : 1;
}
