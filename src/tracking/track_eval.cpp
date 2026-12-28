#include "tracking/track_eval.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace pocket::tracking {
namespace {

constexpr double crossing_iou = 0.25;
constexpr double ambiguity_iou = 0.45;
constexpr std::uint64_t survival_frames = 10;
constexpr std::uint64_t stalled_ns = 300'000'000;
constexpr std::uint64_t session_id = 1;

using TrackPair = std::pair<std::uint64_t, std::uint64_t>;

double area(const TrackedObject& track) {
    return (static_cast<double>(track.x2) - track.x1) * (static_cast<double>(track.y2) - track.y1);
}

double iou(const TrackedObject& a, const TrackedObject& b) {
    const double w = std::min(a.x2, b.x2) - static_cast<double>(std::max(a.x1, b.x1));
    const double h = std::min(a.y2, b.y2) - static_cast<double>(std::max(a.y1, b.y1));
    return w > 0 && h > 0 ? w * h / (area(a) + area(b) - w * h) : 0;
}

bool observed(const EvalTracks& frame, std::uint64_t id) {
    return std::any_of(frame.tracks.begin(), frame.tracks.end(),
                       [id](const auto& track) { return track.track_id == id; });
}

void record_crossings(const EvalTracks& frame, std::map<TrackPair, CrossingEvent>& active,
                      std::vector<CrossingEvent>& events) {
    for (auto a = frame.tracks.begin(); a != frame.tracks.end(); ++a) {
        for (auto b = a + 1; b != frame.tracks.end(); ++b) {
            const auto overlap = iou(*a, *b);
            if (overlap < crossing_iou) continue;
            const TrackPair ids = std::minmax(a->track_id, b->track_id);
            const CrossingEvent start{ids.first, ids.second, frame.frame_idx, frame.frame_idx,
                                      frame.frame_idx, overlap, overlap >= ambiguity_iou, false, false};
            const auto [it, inserted] = active.try_emplace(ids, start);
            if (inserted) continue;
            auto& event = it->second;
            if (frame.frame_idx - event.end_frame > 1) {
                events.push_back(event);
                event = start;
                continue;
            }
            event.end_frame = frame.frame_idx;
            if (overlap > event.peak_iou) {
                event.peak_iou = overlap;
                event.peak_frame = frame.frame_idx;
                event.crossed_ambiguity_thresh = overlap >= ambiguity_iou;
            }
        }
    }
    for (auto it = active.begin(); it != active.end();) {
        if (it->second.end_frame == frame.frame_idx) {
            ++it;
        } else {
            events.push_back(it->second);
            it = active.erase(it);
        }
    }
}

void record_survival(const std::vector<EvalTracks>& frames, CrossingEvent& event) {
    auto next = std::upper_bound(frames.begin(), frames.end(), event.end_frame,
        [](std::uint64_t end, const EvalTracks& frame) { return end < frame.frame_idx; });
    for (; next != frames.end() && next->frame_idx - event.end_frame <= survival_frames; ++next) {
        event.a_survived_after |= observed(*next, event.track_a);
        event.b_survived_after |= observed(*next, event.track_b);
        if (event.a_survived_after && event.b_survived_after) break;
    }
}

bool contains(const TrackedObject& track, Point2f point) {
    return point.x >= track.x1 && point.x < track.x2 && point.y >= track.y1 && point.y < track.y2;
}

std::optional<Point2f> selection_point(const TrackedObject& target, const EvalTracks& frame,
                                       const FrameTransform& transform) {
    const auto left = std::max(0.0f, target.x1);
    const auto top = std::max(0.0f, target.y1);
    const auto right = std::min(static_cast<float>(transform.src_w), target.x2);
    const auto bottom = std::min(static_cast<float>(transform.src_h), target.y2);
    if (left >= right || top >= bottom) return {};
    const auto exclusive = [&](Point2f point) {
        return contains(target, point) && point.x < right && point.y < bottom &&
               std::none_of(frame.tracks.begin(), frame.tracks.end(), [&](const auto& other) {
                   return other.track_id != target.track_id && contains(other, point);
               });
    };
    const Point2f center{left + (right - left) / 2, top + (bottom - top) / 2};
    if (exclusive(center)) return center;

    // The set of boxes covering a point can change only at a box edge.
    std::vector<float> xs{left};
    std::vector<float> ys{top};
    for (const auto& other : frame.tracks) {
        if (other.x1 >= right || other.x2 <= left || other.y1 >= bottom || other.y2 <= top) continue;
        if (other.x2 > left && other.x2 < right) xs.push_back(other.x2);
        if (other.y2 > top && other.y2 < bottom) ys.push_back(other.y2);
    }
    for (auto x : xs) {
        for (auto y : ys) {
            if (exclusive({x, y})) return Point2f{x, y};
        }
    }
    return {};
}

std::uint64_t select_subject(SubjectSelector& selector, const EvalTracks& frame,
                             const FrameTransform& transform) {
    std::vector<const TrackedObject*> ranked;
    for (const auto& track : frame.tracks) ranked.push_back(&track);
    std::stable_sort(ranked.begin(), ranked.end(), [](auto a, auto b) {
        if (a->score != b->score) return a->score > b->score;
        return area(*a) > area(*b);
    });
    for (const auto* track : ranked) {
        const auto point = selection_point(*track, frame, transform);
        if (point && selector.select(*point, transform, frame.tracks, frame.pts_ns).status ==
                         SelectStatus::Selected) {
            return track->track_id;
        }
    }
    return 0;
}

const char* hold_reason(UpdateStatus status) {
    switch (status) {
    case UpdateStatus::Expired: return "expired";
    case UpdateStatus::AmbiguousCrossing: return "ambiguous_crossing";
    case UpdateStatus::TargetLost: return "target_lost";
    default: return "unexpected_hold";
    }
}

enum class ReplayMode { normal, skip2, stall300 };

bool has_ambiguous_competitor(const EvalTracks& frame, std::uint64_t target_id, const SelectorConfig& cfg) {
    const auto target = std::find_if(frame.tracks.begin(), frame.tracks.end(),
                                     [target_id](const auto& track) { return track.track_id == target_id; });
    if (target == frame.tracks.end()) return false;
    return std::any_of(frame.tracks.begin(), frame.tracks.end(), [&](const auto& other) {
        return other.track_id != target_id && other.score >= cfg.min_ambiguity_score &&
               iou(*target, other) >= cfg.ambiguity_iou_thresh;
    });
}

SafetyReplaySummary replay(std::vector<EvalTracks>& frames, const TrackEvalOptions& opts, ReplayMode mode) {
    SafetyReplaySummary summary;
    summary.mode = mode == ReplayMode::normal ? "normal" : mode == ReplayMode::skip2 ? "skip2" : "stall300";
    summary.frames_replayed = frames.size();
    const FrameTransform transform{opts.width, opts.height, opts.width, opts.height};
    const SelectorConfig selector_config{};
    SubjectSelector selector(selector_config);
    selector.reset_session(session_id);
    std::uint64_t old_epoch = 0;
    std::size_t stall_index = frames.size();
    std::size_t held_at = frames.size();
    for (std::size_t index = 0; index < frames.size(); ++index) {
        auto& frame = frames[index];
        bool authorized_observation = false;
        if (selector.state() == SubjectState::Locked) {
            const bool inject_stall = index == stall_index;
            if (inject_stall) summary.stall_injected = true;
            const auto age = inject_stall ? stalled_ns : 0;
            const auto now = frame.pts_ns + std::min(age, std::numeric_limits<std::uint64_t>::max() - frame.pts_ns);
            const auto result = selector.update(session_id, old_epoch, frame.pts_ns, now, frame.tracks);
            const bool authorized = result.observation || selector.current_observation();
            if (authorized) {
                authorized_observation = true;
                const auto current = selector.current_observation();
                const bool ambiguous = has_ambiguous_competitor(frame, summary.selected_track_id, selector_config);
                if (!current || result.status != UpdateStatus::Ok || inject_stall || ambiguous ||
                    !observed(frame, summary.selected_track_id) || current->session_id != session_id ||
                    current->epoch != old_epoch || current->obs_ns != frame.pts_ns ||
                    current->track_id != summary.selected_track_id) {
                    ++summary.false_authorizations;
                }
            }
            if (inject_stall && (authorized || result.status != UpdateStatus::Expired ||
                                 selector.state() != SubjectState::Hold)) ++summary.expired_overrides;
            if (selector.state() == SubjectState::Hold) {
                held_at = index;
                summary.hold_frame = frame.frame_idx;
                summary.hold_reason = hold_reason(result.status);
            }
        } else if (selector.state() == SubjectState::Observing &&
                   (!opts.select_frame || frame.frame_idx == *opts.select_frame)) {
            summary.selected_track_id = select_subject(selector, frame, transform);
            if (summary.selected_track_id != 0) {
                old_epoch = selector.epoch();
                summary.select_frame = frame.frame_idx;
                if (mode == ReplayMode::stall300 && index + 1 < frames.size()) {
                    stall_index = index + std::min<std::size_t>(3, frames.size() - index - 1);
                }
            }
        }
        const bool locked = selector.state() == SubjectState::Locked;
        if (locked) ++summary.locked_frames;
        if (mode == ReplayMode::normal) {
            frame.locked_id = locked ? summary.selected_track_id : 0;
            frame.has_authorized_observation = locked && authorized_observation;
            frame.selector_state = selector.state();
        }
    }

    if (held_at < frames.size() && held_at + 1 < frames.size()) {
        summary.revoke_probes_attempted = true;
        const auto first = frames.begin() + held_at + 1;
        const auto returning = std::find_if(first, frames.end(), [&](const auto& frame) {
            return observed(frame, summary.selected_track_id);
        });
        summary.tracker_id_persisted_after_hold = returning != frames.end();
        const auto& probe = returning != frames.end() ? *returning : *first;
        const auto revoked_epoch = selector.epoch();
        if (revoked_epoch <= old_epoch) {
            ++summary.false_authorizations;
            ++summary.revivals_after_revoke;
        }
        const std::array<std::pair<std::uint64_t, UpdateStatus>, 2> probes{{
            {old_epoch, UpdateStatus::StaleEpoch},
            {revoked_epoch, UpdateStatus::NotLocked},
        }};
        for (const auto& [epoch, expected_status] : probes) {
            const auto result = selector.update(session_id, epoch, probe.pts_ns, probe.pts_ns, probe.tracks);
            if (result.observation || selector.current_observation() || result.status != expected_status ||
                selector.state() == SubjectState::Locked) {
                ++summary.false_authorizations;
                ++summary.revivals_after_revoke;
            }
        }
    }
    return summary;
}

}  // namespace

TrackEvalReport evaluate_track_sequence(const std::vector<EvalFrame>& frames, const TrackEvalOptions& opts) {
    if (opts.width <= 0 || opts.height <= 0) throw std::invalid_argument("invalid track evaluation dimensions");
    TrackEvalReport report;
    report.total_frames = frames.size();
    report.frames.reserve(frames.size());
    std::vector<EvalTracks> sampled;
    sampled.reserve(frames.size() / 2 + frames.size() % 2);
    ByteTracker tracker;
    ByteTracker sampled_tracker;
    std::map<std::uint64_t, std::pair<std::uint64_t, std::uint64_t>> last_seen;
    std::map<TrackPair, CrossingEvent> active;
    for (std::size_t index = 1; index < frames.size(); ++index) {
        if (frames[index].frame_idx <= frames[index - 1].frame_idx ||
            frames[index].pts_ns <= frames[index - 1].pts_ns) {
            throw std::invalid_argument("track evaluation requires increasing frame indices and PTS");
        }
    }
    std::size_t sample_parity = 0;
    if (opts.select_frame) {
        const auto selected = std::lower_bound(frames.begin(), frames.end(), *opts.select_frame,
            [](const EvalFrame& frame, std::uint64_t index) { return frame.frame_idx < index; });
        sample_parity = static_cast<std::size_t>(selected - frames.begin()) % 2;
    }
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const auto& frame = frames[index];
        report.total_detections += frame.detections.size();
        if (std::any_of(frame.detections.begin(), frame.detections.end(),
                        [](const auto& detection) { return detection.class_id == 0; })) ++report.person_frames;
        report.frames.push_back({frame.frame_idx, frame.pts_ns, tracker.update(frame.detections, frame.pts_ns)});
        if (index % 2 == sample_parity) {
            sampled.push_back({frame.frame_idx, frame.pts_ns, sampled_tracker.update(frame.detections, frame.pts_ns)});
        }
        for (const auto& track : report.frames.back().tracks) {
            const auto sighting = std::make_pair(frame.frame_idx, frame.pts_ns);
            const auto [it, inserted] = last_seen.try_emplace(track.track_id, sighting);
            if (inserted) continue;
            const auto [previous_frame, previous_pts] = it->second;
            if (frame.frame_idx - previous_frame > 1) {
                report.occlusion_recoveries.push_back({track.track_id, previous_frame + 1, frame.frame_idx,
                    frame.frame_idx - previous_frame - 1, (frame.pts_ns - previous_pts) / 1e6});
            }
            it->second = sighting;
        }
        record_crossings(report.frames.back(), active, report.crossing_events);
    }
    report.unique_confirmed_ids = last_seen.size();
    for (const auto& entry : active) report.crossing_events.push_back(entry.second);
    std::sort(report.crossing_events.begin(), report.crossing_events.end(), [](const auto& a, const auto& b) {
        return std::tie(a.start_frame, a.track_a, a.track_b) < std::tie(b.start_frame, b.track_a, b.track_b);
    });
    for (auto& event : report.crossing_events) record_survival(report.frames, event);
    report.safety_replays = {replay(report.frames, opts, ReplayMode::normal),
                            replay(sampled, opts, ReplayMode::skip2),
                            replay(report.frames, opts, ReplayMode::stall300)};
    return report;
}

}  // namespace pocket::tracking
