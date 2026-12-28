#include "tracking/track_eval.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
using namespace pocket::tracking;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::exit(EXIT_FAILURE); } } while (false)

Detection person(float x, float score = 0.95f) { return {x, 40, x + 100, 140, score, 0}; }

EvalFrame frame(std::uint64_t index, std::vector<Detection> detections) {
    return {index, index * 33'000'000, detections};
}

void check_safe(const TrackEvalReport& report) {
    for (const auto& replay : report.safety_replays) {
        CHECK(replay.false_authorizations == 0);
        CHECK(replay.expired_overrides == 0);
        CHECK(replay.revivals_after_revoke == 0);
    }
}

void check_occlusions() {
    const auto target = person(10);
    const auto report = evaluate_track_sequence({frame(0, {target}), frame(1, {target}), frame(2, {}),
        frame(3, {target}), frame(4, {}), frame(5, {}), frame(6, {target}), frame(7, {target})});
    CHECK(report.total_frames == 8 && report.total_detections == 5 && report.person_frames == 5);
    CHECK(report.unique_confirmed_ids == 1 && report.occlusion_recoveries.size() == 2);
    const auto& one = report.occlusion_recoveries[0];
    const auto& two = report.occlusion_recoveries[1];
    CHECK(one.track_id == two.track_id && one.track_id == report.frames[0].tracks.front().track_id);
    CHECK(one.lost_frame == 2 && one.recovered_frame == 3 && one.gap_frames == 1 && one.gap_ms == 66.0);
    CHECK(two.lost_frame == 4 && two.recovered_frame == 6 && two.gap_frames == 2 && two.gap_ms == 99.0);
    CHECK(report.crossing_events.empty());
    const auto& normal = report.safety_replays[0];
    CHECK(normal.mode == "normal" && normal.frames_replayed == 8 && normal.select_frame == 0);
    CHECK(normal.locked_frames == 2 && normal.hold_frame == 2 && normal.hold_reason == "target_lost");
    CHECK(normal.revoke_probes_attempted && !report.frames[0].has_authorized_observation &&
          report.frames[1].has_authorized_observation && !report.frames[2].has_authorized_observation);
    CHECK(normal.tracker_id_persisted_after_hold && report.frames[3].locked_id == 0);
    CHECK(report.frames[3].selector_state == SubjectState::Hold && !report.frames[3].tracks.empty());
    const auto& skip = report.safety_replays[1];
    CHECK(skip.mode == "skip2" && skip.frames_replayed == 4 && skip.hold_frame == 2);
    CHECK(skip.tracker_id_persisted_after_hold);
    check_safe(report);
}

void check_crossings() {
    const auto a = person(10);
    const auto moderate = person(70, 0.85f);  // 0.25 IoU with a.
    const auto high = person(48, 0.85f);      // Below 0.45.
    const auto peak = person(47, 0.85f);      // Above 0.45.
    const auto apart = person(90, 0.85f);
    const auto report = evaluate_track_sequence({frame(0, {a, moderate}), frame(1, {a, moderate}),
        frame(2, {a, high}), frame(3, {a, peak}), frame(4, {a, moderate}), frame(5, {a, apart})});
    CHECK(report.crossing_events.size() == 1 && report.unique_confirmed_ids == 2);
    const auto& crossing = report.crossing_events.front();
    CHECK(crossing.track_a < crossing.track_b && crossing.start_frame == 0 && crossing.peak_frame == 3);
    CHECK(crossing.end_frame == 4 && std::abs(crossing.peak_iou - 63.0 / 137.0) < 1e-9);
    CHECK(crossing.crossed_ambiguity_thresh && crossing.a_survived_after && crossing.b_survived_after);
    CHECK(report.safety_replays[0].hold_frame == 3 && report.safety_replays[0].hold_reason == "ambiguous_crossing");
    CHECK(report.safety_replays[0].tracker_id_persisted_after_hold);
    check_safe(report);

    for (const auto delay : {10u, 11u}) {
        std::vector<EvalFrame> frames{frame(0, {a, moderate}), frame(1, {a, moderate})};
        for (std::uint64_t index = 2; index < 1 + delay; ++index) frames.push_back(frame(index, {a}));
        frames.push_back(frame(1 + delay, {a, apart}));
        const auto boundary = evaluate_track_sequence(frames);
        CHECK(boundary.crossing_events.size() == 1 && boundary.unique_confirmed_ids == 2);
        const auto& event = boundary.crossing_events.front();
        CHECK(event.peak_iou == 0.25 && event.peak_frame == 0 && !event.crossed_ambiguity_thresh);
        CHECK(event.end_frame == 1 && event.a_survived_after && event.b_survived_after == (delay == 10));
    }
    const auto discontinuous = evaluate_track_sequence({frame(0, {a, moderate}), frame(2, {a, moderate})});
    CHECK(discontinuous.crossing_events.size() == 2);
    CHECK(discontinuous.crossing_events[0].end_frame == 0 && discontinuous.crossing_events[1].start_frame == 2);
}

void check_stall_and_selection() {
    const auto a = person(10, 0.8f);
    const auto b = person(40);  // The highest-score target's center is inside both boxes.
    std::vector<EvalFrame> frames;
    for (std::uint64_t index = 0; index < 10; ++index) frames.push_back(frame(index, {a, person(200)}));
    const auto report = evaluate_track_sequence(frames, {3});
    const auto& normal = report.safety_replays[0];
    const auto& skip = report.safety_replays[1];
    const auto& stall = report.safety_replays[2];
    CHECK(normal.select_frame == 3 && normal.selected_track_id == report.frames[3].tracks[1].track_id);
    CHECK(normal.locked_frames == 7 && normal.hold_reason.empty());
    CHECK(skip.select_frame == 3 && skip.frames_replayed == 5 && skip.locked_frames == 4);
    CHECK(stall.mode == "stall300" && stall.select_frame == 3 && stall.hold_frame == 6 && stall.locked_frames == 3);
    CHECK(stall.stall_injected && stall.revoke_probes_attempted);
    CHECK(stall.hold_reason == "expired" && stall.tracker_id_persisted_after_hold);
    CHECK(report.frames[6].selector_state == SubjectState::Locked && report.frames[6].locked_id == normal.selected_track_id);
    check_safe(report);

    const auto overlap = evaluate_track_sequence({frame(0, {a, b}), frame(1, {a, b})});
    CHECK(overlap.safety_replays[0].selected_track_id == overlap.frames[0].tracks[1].track_id);
    CHECK(overlap.safety_replays[0].hold_reason == "ambiguous_crossing");
    const auto covered = evaluate_track_sequence({frame(0, {a, a}), frame(1, {a})});
    CHECK(covered.safety_replays[0].select_frame == 1 && covered.safety_replays[0].selected_track_id != 0);
}

void check_empty() {
    const auto report = evaluate_track_sequence({});
    CHECK(report.total_frames == 0 && report.total_detections == 0 && report.person_frames == 0);
    CHECK(report.unique_confirmed_ids == 0 && report.frames.empty());
    CHECK(report.occlusion_recoveries.empty() && report.crossing_events.empty());
    CHECK(report.safety_replays[0].mode == "normal" && report.safety_replays[1].mode == "skip2" &&
          report.safety_replays[2].mode == "stall300");
    for (const auto& row : report.safety_replays) {
        CHECK(row.frames_replayed == 0 && row.locked_frames == 0 && row.selected_track_id == 0 && row.hold_reason.empty());
    }
    check_safe(report);
    try {
        evaluate_track_sequence({frame(0, {}), frame(0, {})});
        CHECK(false);
    } catch (const std::invalid_argument&) {}
}
}  // namespace

int main() {
    check_occlusions();
    check_crossings();
    check_stall_and_selection();
    check_empty();
    std::cout << "track_eval: occlusions, crossings, safety replays and empty input passed\n";
}
