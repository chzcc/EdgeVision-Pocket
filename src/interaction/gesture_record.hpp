#pragma once

#include "tracking/byte_tracker.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace pocket::interaction {

struct SelfieConfig {
    std::uint32_t stable_frames = 5;
    double center_ratio = 0.50;
};

class SelfieSelector {
public:
    static constexpr bool authorizes_gimbal_motion = false;

    explicit SelfieSelector(SelfieConfig config = {});
    void set_enabled(bool enabled);
    bool enabled() const { return enabled_; }
    // Call once per distinct video frame; duplicate calls advance stability count.
    std::optional<std::uint64_t> update(const std::vector<tracking::TrackedObject>& tracks,
                                        int width, int height);

private:
    SelfieConfig config_;
    bool enabled_ = false;
    bool has_candidate_{false};
    std::uint64_t candidate_{};
    std::uint32_t consecutive_frames_ = 0;
};

enum class GestureType { None, OpenPalmStart, ClosedFistStop, Ambiguous };
enum class GestureCue { Idle, ConfirmingStart, ConfirmingStop, Recording, Cooldown, RejectedAmbiguous };

struct GestureConfig {
    std::uint64_t dwell_ns = 600'000'000;
    std::uint64_t cooldown_ns = 1'500'000'000;
    std::uint64_t max_gap_ns = 250'000'000;
};

struct GestureDecision {
    bool toggle_recording = false;
    bool recording_active = false;
    GestureCue cue = GestureCue::Idle;
    bool motion_authorized = false;
};

class GestureRecordController {
public:
    static constexpr bool authorizes_gimbal_motion = false;

    explicit GestureRecordController(GestureConfig config = {}) : config_(config) {}
    // Feed None when a frame has no usable gesture observation.
    GestureDecision update(GestureType gesture, bool multi_person, std::uint64_t now_ns);
    GestureDecision cancel(std::optional<std::uint64_t> now_ns = std::nullopt);

private:
    GestureConfig config_;
    bool recording_active_ = false;
    bool has_confirm_since_{false};
    std::uint64_t confirm_since_{};
    bool has_last_update_ns_{false};
    std::uint64_t last_update_ns_{};
    bool has_last_toggle_ns_{false};
    std::uint64_t last_toggle_ns_{};
};

struct GestureBenchResult {
    int start_trials = 0;
    int starts = 0;
    int stop_trials = 0;
    int stops = 0;
    int negative_stream_seconds = 0;
    int false_triggers = 0;
    int ambiguity_trials = 0;
    int unauthorized_selections = 0;
    bool motion_authorized = false;
};

GestureBenchResult run_p8c_gesture_bench();

}  // namespace pocket::interaction
