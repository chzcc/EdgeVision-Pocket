#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace pocket::focus {

struct ActuatorCapability {
    bool present = false;
    int min_pos = 0;
    int max_pos = 0;
    std::string driver;
};

enum class AfMode { Off, SingleShot, Continuous };
enum class AfStatus { BlockedNoActuator, Idle, Sweeping, Locked, HoldLowConfidence, FrozenOcclusion };

struct AfConfig {
    int coarse_step = 8;
    int fine_step = 2;
    double lock_ratio = 0.90;
    double unlock_ratio = 0.80;
    double min_confidence = 0.35;
    std::uint64_t settle_hold_ns = 500'000'000;
};

struct AfInput {
    double sharpness = 0.0;
    double confidence = 0.0;
    bool subject_occluded = false;
    std::uint64_t now_ns = 0;
};

struct AfCommand {
    AfStatus status = AfStatus::Idle;
    int target_pos = 0;
    bool move_lens = false;
    std::uint32_t reversals = 0;
};

class AfController {
public:
    explicit AfController(ActuatorCapability capability = {}, AfConfig config = {});
    void set_mode(AfMode mode);
    AfStatus status() const { return status_; }
    // After a move, the caller supplies the next observation once the lens reaches the target.
    AfCommand step(const AfInput& input);

private:
    enum class Phase { Start, Coarse, Fine, Verify, Locked };

    AfCommand begin_sweep();
    AfCommand move_to(int target);

    ActuatorCapability capability_;
    AfConfig config_;
    AfMode mode_ = AfMode::Off;
    AfStatus status_;
    Phase phase_ = Phase::Start;
    int position_;
    int best_position_;
    int fine_end_ = 0;
    int direction_ = 0;
    double best_sharpness_ = 0.0;
    std::uint32_t reversals_ = 0;
    std::uint64_t locked_ns_ = 0;
    std::optional<std::uint64_t> last_update_ns_;
};

struct AfBenchResult {
    bool fixed_focus_blocked = false;
    int trials = 0;
    int passed_trials = 0;
    std::uint64_t worst_recovery_ns = 0;
    bool occlusion_frozen = false;
    bool positions_in_range = true;
    std::uint32_t reversals = 0;
};

AfBenchResult run_p8a_af_bench();

}  // namespace pocket::focus
