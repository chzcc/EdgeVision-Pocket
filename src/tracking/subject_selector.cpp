#include "tracking/subject_selector.hpp"

#include <algorithm>
#include <cmath>

namespace pocket::tracking {
namespace {

bool valid(Point2f p, const FrameTransform& t) {
    return std::isfinite(p.x) && std::isfinite(p.y) && t.src_w > 0 && t.src_h > 0 &&
           t.dst_w > 0 && t.dst_h > 0 && std::isfinite(t.scale) && t.scale > 0 &&
           std::isfinite(t.pad_x) && std::isfinite(t.pad_y) && t.pad_x >= 0 && t.pad_y >= 0;
}

double overlap(const TrackedObject& a, const TrackedObject& b) {
    const double w = std::max(0.f, std::min(a.x2, b.x2) - std::max(a.x1, b.x1));
    const double h = std::max(0.f, std::min(a.y2, b.y2) - std::max(a.y1, b.y1));
    const double area = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - w*h;
    return area > 0 ? w*h / area : 0;
}

bool ambiguous(const TrackedObject& target, const std::vector<TrackedObject>& tracks,
               const SelectorConfig& config) {
    return std::any_of(tracks.begin(), tracks.end(), [&](const auto& other) {
        return other.track_id != target.track_id && other.score >= config.min_ambiguity_score &&
               overlap(target, other) >= config.ambiguity_iou_thresh;
    });
}

}  // namespace

std::optional<Point2f> map_preview_to_source(Point2f p, const FrameTransform& t) {
    if (!valid(p, t) || p.x < 0 || p.y < 0 || p.x >= t.dst_w || p.y >= t.dst_h)
        return std::nullopt;
    // Preview coordinates use pixel indices, with the last pixel at size - 1.
    if (t.mirror_x) p.x = t.dst_w - 1 - p.x;
    if (t.rotate_180) {
        p.x = t.dst_w - 1 - p.x;
        p.y = t.dst_h - 1 - p.y;
    }
    p.x = (p.x - t.pad_x) / t.scale;
    p.y = (p.y - t.pad_y) / t.scale;
    if (p.x < 0 || p.y < 0 || p.x >= t.src_w || p.y >= t.src_h) return std::nullopt;
    return p;
}

void SubjectSelector::revoke(SubjectState state) {
    ++epoch_;
    state_ = state;
    track_id_ = 0;
    last_obs_ns_ = 0;
    has_lost_since_ = false;
    lost_since_ns_ = 0;
    has_crossing_since_ = false;
    crossing_since_ns_ = 0;
    coasting_since_ns_.reset();
    reacquired_ns_.reset();
    observation_.reset();
}

void SubjectSelector::observe(const TrackedObject& track, std::uint64_t obs_ns) {
    has_lost_since_ = false;
    lost_since_ns_ = 0;
    has_crossing_since_ = false;
    crossing_since_ns_ = 0;
    coasting_since_ns_.reset();
    last_obs_ns_ = obs_ns;
    observation_ = Observation{session_id_, epoch_, obs_ns, track_id_,
        {track.x1, track.y1, track.x2, track.y2, track.score, track.class_id}};
}

void SubjectSelector::reset_session(std::uint64_t session_id) {
    session_id_ = session_id;
    cancel();
}

void SubjectSelector::cancel() {
    revoke(SubjectState::Observing);
}

std::optional<UpdateStatus> SubjectSelector::coasting_expired(std::uint64_t now_ns) const {
    const auto expired = [now_ns](std::uint64_t since, std::uint64_t grace) {
        return now_ns < since || now_ns - since > grace;
    };
    if (has_crossing_since_ && expired(crossing_since_ns_, config_.crossing_grace_ns))
        return UpdateStatus::AmbiguousCrossing;
    if (has_lost_since_ && expired(lost_since_ns_, config_.loss_grace_ns))
        return UpdateStatus::TargetLost;
    if (coasting_since_ns_ && expired(*coasting_since_ns_, std::max(config_.loss_grace_ns, config_.crossing_grace_ns)))
        return has_crossing_since_ ? UpdateStatus::AmbiguousCrossing : UpdateStatus::TargetLost;
    return std::nullopt;
}

SelectResult SubjectSelector::select(Point2f p, const FrameTransform& tf,
                                     const std::vector<TrackedObject>& tracks, std::uint64_t now_ns) {
    revoke(SubjectState::Observing);
    if (!valid(p, tf)) return {SelectStatus::InvalidInput, epoch_};
    const auto source = map_preview_to_source(p, tf);
    if (!source) return {SelectStatus::OutOfBounds, epoch_};
    const TrackedObject* target = nullptr;
    for (const auto& track : tracks) {
        if (source->x >= track.x1 && source->x < track.x2 &&
            source->y >= track.y1 && source->y < track.y2) {
            if (target) return {SelectStatus::AmbiguousOverlap, epoch_};
            target = &track;
        }
    }
    if (!target) return {SelectStatus::NoTarget, epoch_};
    track_id_ = target->track_id;
    last_obs_ns_ = now_ns;
    state_ = SubjectState::Locked;
    return {SelectStatus::Selected, epoch_};
}

UpdateResult SubjectSelector::update(std::uint64_t session_id, std::uint64_t epoch,
                                     std::uint64_t obs_ns, std::uint64_t now_ns,
                                     const std::vector<TrackedObject>& tracks) {
    if (session_id != session_id_) return {UpdateStatus::StaleSession, {}};
    if (epoch != epoch_) return {UpdateStatus::StaleEpoch, {}};
    if (state_ != SubjectState::Locked) return {UpdateStatus::NotLocked, {}};
    if (obs_ns <= last_obs_ns_ || now_ns < obs_ns) return {UpdateStatus::StaleTimestamp, {}};

    const auto hold = [this](UpdateStatus status) {
        revoke(SubjectState::Hold);
        return UpdateResult{status, {}};
    };
    if (now_ns - obs_ns > config_.max_observation_age_ns) return hold(UpdateStatus::Expired);
    if (const auto expired = coasting_expired(now_ns)) return hold(*expired);
    const auto target = std::find_if(tracks.begin(), tracks.end(), [this](const auto& track) {
        return track.track_id == track_id_;
    });
    if (target == tracks.end()) {
        if (config_.loss_grace_ns == 0) return hold(UpdateStatus::TargetLost);
        if (!has_lost_since_) {
            has_lost_since_ = true;
            lost_since_ns_ = now_ns;
        }
    } else if (ambiguous(*target, tracks, config_)) {
        if (config_.crossing_grace_ns == 0) return hold(UpdateStatus::AmbiguousCrossing);
        if (!has_crossing_since_) {
            has_crossing_since_ = true;
            crossing_since_ns_ = now_ns;
        }
    }
    if (awaiting_reidentification()) {
        if (!coasting_since_ns_) coasting_since_ns_ = now_ns;
        reacquired_ns_.reset();
        observation_.reset();
        last_obs_ns_ = obs_ns;
        return {UpdateStatus::Coasting, std::nullopt};
    }
    observe(*target, obs_ns);
    return {UpdateStatus::Ok, observation_};
}

bool SubjectSelector::rebind_track(std::uint64_t session_id, std::uint64_t epoch, std::uint64_t new_track_id,
                                   std::uint64_t obs_ns, std::uint64_t now_ns,
                                   const std::vector<TrackedObject>& tracks) {
    // The caller may verify appearance on the same frame that update marked coasting.
    if (session_id != session_id_ || epoch != epoch_ || state_ != SubjectState::Locked ||
        !awaiting_reidentification() || obs_ns < last_obs_ns_ || now_ns < obs_ns ||
        now_ns - obs_ns > config_.max_observation_age_ns || coasting_expired(now_ns)) return false;

    const TrackedObject* target = nullptr;
    for (const auto& track : tracks) {
        if (track.track_id != new_track_id) continue;
        if (target) return false;
        target = &track;
    }
    if (!target || ambiguous(*target, tracks, config_)) return false;
    track_id_ = new_track_id;
    observe(*target, obs_ns);
    if (config_.enable_reacquire_ramp) reacquired_ns_ = obs_ns;
    return true;
}

float SubjectSelector::reacquire_ramp_scale(std::uint64_t obs_ns) const {
    if (!config_.enable_reacquire_ramp) return 1.0f;
    if (!observation_) return 0.0f;
    if (!reacquired_ns_) return 1.0f;
    if (obs_ns <= *reacquired_ns_) return 0.0f;
    return std::min(1.0f, (obs_ns - *reacquired_ns_) / 300'000'000.0f);
}

}  // namespace pocket::tracking
