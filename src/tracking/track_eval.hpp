#pragma once

#include "tracking/subject_selector.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace pocket::tracking {

struct EvalFrame {
    std::uint64_t frame_idx;
    std::uint64_t pts_ns;
    std::vector<Detection> detections;
};

struct OcclusionRecovery {
    std::uint64_t track_id;
    std::uint64_t lost_frame;
    std::uint64_t recovered_frame;
    std::uint64_t gap_frames;
    double gap_ms;
};

struct CrossingEvent {
    std::uint64_t track_a;
    std::uint64_t track_b;
    std::uint64_t start_frame;
    std::uint64_t peak_frame;
    std::uint64_t end_frame;
    double peak_iou;
    bool crossed_ambiguity_thresh;
    bool a_survived_after;
    bool b_survived_after;
};

struct SafetyReplaySummary {
    std::string mode;
    std::uint64_t selected_track_id{};
    std::uint64_t select_frame{};
    std::uint64_t frames_replayed{};
    std::uint64_t locked_frames{};
    std::uint64_t hold_frame{};
    std::string hold_reason;
    std::uint64_t false_authorizations{};
    std::uint64_t expired_overrides{};
    std::uint64_t revivals_after_revoke{};
    bool stall_injected{};
    bool revoke_probes_attempted{};
    bool tracker_id_persisted_after_hold{};
};

struct TrackEvalOptions {
    std::optional<std::uint64_t> select_frame;
    int width = 640;
    int height = 360;
};

struct EvalTracks {
    std::uint64_t frame_idx;
    std::uint64_t pts_ns;
    std::vector<TrackedObject> tracks;
    std::uint64_t locked_id{};
    bool has_authorized_observation{};
    SubjectState selector_state = SubjectState::Observing;
};

struct TrackEvalReport {
    std::size_t total_frames{};
    std::size_t total_detections{};
    std::size_t person_frames{};
    std::size_t unique_confirmed_ids{};
    std::vector<EvalTracks> frames;
    std::vector<OcclusionRecovery> occlusion_recoveries;
    std::vector<CrossingEvent> crossing_events;
    std::array<SafetyReplaySummary, 3> safety_replays;
};

// Frame indices and PTS must increase strictly. The frame-level selector state is from normal replay.
// OcclusionRecovery::gap_ms measures elapsed time from the last visible frame to the recovered frame.
TrackEvalReport evaluate_track_sequence(const std::vector<EvalFrame>& frames, const TrackEvalOptions& opts = {});

}  // namespace pocket::tracking
