#include "interaction/gesture_record.hpp"

#include <algorithm>
#include <cmath>

namespace pocket::interaction {

SelfieSelector::SelfieSelector(SelfieConfig config) : config_(config) {
    config_.stable_frames = std::max(config_.stable_frames, std::uint32_t{1});
    if (!std::isfinite(config_.center_ratio) || config_.center_ratio <= 0.0 || config_.center_ratio > 1.0) {
        config_.center_ratio = SelfieConfig{}.center_ratio;
    }
}

void SelfieSelector::set_enabled(bool enabled) {
    if (enabled_ == enabled) return;
    enabled_ = enabled;
    has_candidate_ = false;
    consecutive_frames_ = 0;
}

std::optional<std::uint64_t> SelfieSelector::update(const std::vector<tracking::TrackedObject>& tracks,
                                                   int width, int height) {
    std::optional<std::uint64_t> unique;
    if (enabled_ && width > 0 && height > 0) {
        const double margin = (1.0 - config_.center_ratio) * 0.5;
        for (const auto& track : tracks) {
            if (track.track_id == 0 || track.class_id != 0 || !(track.x1 < track.x2 && track.y1 < track.y2)) {
                continue;
            }
            const double x = (static_cast<double>(track.x1) + track.x2) * 0.5;
            const double y = (static_cast<double>(track.y1) + track.y2) * 0.5;
            if (!(x >= width * margin && x < width * (1.0 - margin) &&
                  y >= height * margin && y < height * (1.0 - margin))) continue;
            if (unique) {
                unique.reset();
                break;
            }
            unique = track.track_id;
        }
    }
    if (unique.has_value() != has_candidate_ || (unique && *unique != candidate_)) {
        has_candidate_ = unique.has_value();
        candidate_ = unique.value_or(0);
        consecutive_frames_ = 0;
    }
    if (!has_candidate_) return std::nullopt;
    if (consecutive_frames_ < config_.stable_frames) ++consecutive_frames_;
    if (consecutive_frames_ >= config_.stable_frames) return candidate_;
    return std::nullopt;
}

GestureDecision GestureRecordController::update(GestureType gesture, bool multi_person, std::uint64_t now_ns) {
    const bool fresh = !has_last_update_ns_ || now_ns > last_update_ns_;
    const bool gap_too_large = has_last_update_ns_ && fresh && (now_ns - last_update_ns_ > config_.max_gap_ns);
    if (fresh) {
        last_update_ns_ = now_ns;
        has_last_update_ns_ = true;
    }
    if (gap_too_large) has_confirm_since_ = false;
    if (multi_person || gesture == GestureType::Ambiguous) {
        has_confirm_since_ = false;
        return {false, recording_active_, GestureCue::RejectedAmbiguous, false};
    }
    if (has_last_toggle_ns_ && last_update_ns_ - last_toggle_ns_ < config_.cooldown_ns) {
        return {false, recording_active_, GestureCue::Cooldown, false};
    }
    const auto normal_cue = recording_active_ ? GestureCue::Recording : GestureCue::Idle;
    const auto target = recording_active_ ? GestureType::ClosedFistStop : GestureType::OpenPalmStart;
    if (gesture != target || !fresh) {
        has_confirm_since_ = false;
        return {false, recording_active_, normal_cue, false};
    }
    if (!has_confirm_since_) {
        confirm_since_ = now_ns;
        has_confirm_since_ = true;
    }
    if (now_ns - confirm_since_ < config_.dwell_ns) {
        const auto cue = recording_active_ ? GestureCue::ConfirmingStop : GestureCue::ConfirmingStart;
        return {false, recording_active_, cue, false};
    }
    has_confirm_since_ = false;
    last_toggle_ns_ = now_ns;
    has_last_toggle_ns_ = true;
    recording_active_ = !recording_active_;
    return {true, recording_active_, recording_active_ ? GestureCue::Recording : GestureCue::Cooldown, false};
}

GestureDecision GestureRecordController::cancel(std::optional<std::uint64_t> now_ns) {
    has_confirm_since_ = false;
    if (now_ns && (!has_last_update_ns_ || *now_ns > last_update_ns_)) {
        last_update_ns_ = *now_ns;
        has_last_update_ns_ = true;
    }
    const bool was_recording = recording_active_;
    if (was_recording) {
        last_toggle_ns_ = last_update_ns_;
        has_last_toggle_ns_ = has_last_update_ns_;
    }
    recording_active_ = false;
    return {was_recording, false, GestureCue::Idle, false};
}

GestureBenchResult run_p8c_gesture_bench() {
    constexpr std::uint64_t ms = 1'000'000;
    constexpr GestureConfig config{};
    GestureBenchResult result{};
    GestureRecordController controller;
    std::uint64_t now_ns = 0;
    const auto present_gesture = [&](GestureType gesture, bool should_record) {
        int toggles = 0;
        bool recording = false;
        for (std::uint64_t elapsed = 0; elapsed <= config.dwell_ns + 200 * ms; elapsed += 50 * ms) {
            const auto decision = controller.update(gesture, false, now_ns);
            if (decision.toggle_recording) ++toggles;
            recording = decision.recording_active;
            result.motion_authorized = result.motion_authorized || decision.motion_authorized;
            now_ns += 50 * ms;
        }
        now_ns += config.cooldown_ns;
        return toggles == 1 && recording == should_record;
    };
    for (int trial = 0; trial < 20; ++trial) {
        ++result.start_trials;
        if (present_gesture(GestureType::OpenPalmStart, true)) ++result.starts;
        ++result.stop_trials;
        if (present_gesture(GestureType::ClosedFistStop, false)) ++result.stops;
    }

    GestureRecordController negative;
    result.negative_stream_seconds = 1'800;
    for (int sample = 0; sample <= result.negative_stream_seconds * 10; ++sample) {
        GestureType gesture = GestureType::None;
        if (sample % 23 < 3) gesture = GestureType::OpenPalmStart;
        else if (sample % 31 == 0) gesture = GestureType::ClosedFistStop;
        else if (sample % 47 == 0) gesture = GestureType::Ambiguous;
        const auto decision = negative.update(gesture, sample % 109 < 2,
                                              static_cast<std::uint64_t>(sample) * 100 * ms);
        if (decision.toggle_recording) ++result.false_triggers;
        result.motion_authorized = result.motion_authorized || decision.motion_authorized;
    }

    const tracking::TrackedObject first{1, 0, 0.9f, 240, 70, 300, 290, 10, 10};
    const tracking::TrackedObject second{2, 0, 0.9f, 340, 70, 400, 290, 10, 10};
    const std::vector<tracking::TrackedObject> one{first}, two{first, second};
    for (int trial = 0; trial < 10; ++trial) {
        ++result.ambiguity_trials;
        SelfieSelector selfie;
        selfie.set_enabled(true);
        for (int frame = 0; frame < 8; ++frame) selfie.update(one, 640, 360);
        GestureRecordController crowded;
        crowded.update(GestureType::OpenPalmStart, false, 0);
        bool unauthorized = false;
        for (int frame = 0; frame < 10; ++frame) {
            const auto decision = crowded.update(GestureType::OpenPalmStart, true,
                                                static_cast<std::uint64_t>(frame + 1) * 100 * ms);
            const auto selection = selfie.update(two, 640, 360);
            unauthorized = unauthorized || selection.has_value() ||
                decision.toggle_recording || decision.cue != GestureCue::RejectedAmbiguous;
            result.motion_authorized = result.motion_authorized || decision.motion_authorized;
        }
        if (unauthorized) ++result.unauthorized_selections;
    }
    return result;
}

}  // namespace pocket::interaction
