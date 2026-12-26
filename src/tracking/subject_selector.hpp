#pragma once

#include "tracking/byte_tracker.hpp"
#include <optional>

namespace pocket::tracking {

struct Point2f { float x, y; };

struct FrameTransform {
    int src_w, src_h, dst_w, dst_h;
    float pad_x = 0, pad_y = 0, scale = 1;
    bool rotate_180 = false, mirror_x = false;
};

std::optional<Point2f> map_preview_to_source(Point2f preview_pt, const FrameTransform& tf);

enum class SubjectState { Observing, Locked, Hold };
enum class SelectStatus { Selected, NoTarget, AmbiguousOverlap, OutOfBounds, InvalidInput };
enum class UpdateStatus {
    Ok, NotLocked, StaleSession, StaleEpoch, StaleTimestamp, Expired, AmbiguousCrossing, TargetLost
};

struct SelectorConfig {
    std::uint64_t max_observation_age_ns = 150'000'000;
    float ambiguity_iou_thresh = 0.45f;
    float min_ambiguity_score = 0.5f;
};

struct Observation {
    std::uint64_t session_id, epoch, obs_ns, track_id;
    Detection box;
};

struct SelectResult {
    SelectStatus status;
    std::uint64_t epoch;
};

struct UpdateResult {
    UpdateStatus status;
    std::optional<Observation> observation;
};

class SubjectSelector {
public:
    explicit SubjectSelector(SelectorConfig config = {}) : config_(config) {}
    void reset_session(std::uint64_t session_id);
    void cancel();
    SelectResult select(Point2f preview_pt, const FrameTransform& tf,
                        const std::vector<TrackedObject>& tracks, std::uint64_t now_ns);
    UpdateResult update(std::uint64_t session_id, std::uint64_t epoch, std::uint64_t obs_ns,
                        std::uint64_t now_ns, const std::vector<TrackedObject>& tracks);
    SubjectState state() const { return state_; }
    std::uint64_t epoch() const { return epoch_; }
    std::optional<Observation> current_observation() const { return observation_; }

private:
    void revoke(SubjectState state);
    SelectorConfig config_;
    SubjectState state_ = SubjectState::Observing;
    std::uint64_t session_id_ = 0, epoch_ = 0, track_id_ = 0, last_obs_ns_ = 0;
    std::optional<Observation> observation_;
};

}  // namespace pocket::tracking
