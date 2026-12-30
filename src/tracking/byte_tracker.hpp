// Source: EdgeVision-RK/src/tracking/byte_tracker.hpp | Pocket: tracking namespace and monotonic expiry.
#pragma once

#include "tracking/detection.hpp"

#include <cstdint>
#include <memory>
#include <vector>

namespace pocket::tracking {

struct TrackedObject {
    std::uint64_t track_id = 0;
    int class_id = -1;
    float score = 0;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    std::uint32_t age = 0;
    std::uint32_t hits = 0;
};

struct ByteTrackConfig {
    float track_high_thresh = 0.50f;
    float track_low_thresh = 0.10f;
    float new_track_thresh = 0.60f;
    float match_thresh = 0.80f;      // Maximum 1 - IoU cost.
    float low_match_thresh = 0.50f;  // Minimum IoU.
    int track_buffer = 30;
    int min_hits = 2;
    std::uint64_t max_time_lost_ns = 1'000'000'000;
};

class ByteTracker {
public:
    explicit ByteTracker(ByteTrackConfig config = {});
    ~ByteTracker();
    ByteTracker(const ByteTracker&) = delete;
    ByteTracker& operator=(const ByteTracker&) = delete;

    // Only confirmed tracks observed in this frame are returned.
    std::vector<TrackedObject> update(const std::vector<Detection>& detections, std::uint64_t now_ns);
    void update_into(const std::vector<Detection>& detections, std::uint64_t now_ns,
                     std::vector<TrackedObject>& out);
    // Confirmed tracks that expired during the most recent update.
    const std::vector<TrackedObject>& removed() const { return removed_; }

private:
    struct Track;
    struct Workspace;
    ByteTrackConfig config_;
    std::unique_ptr<Workspace> ws_;
    std::vector<Track> tracks_;
    std::vector<TrackedObject> removed_;
    std::uint64_t frame_ = 0;
    std::uint64_t last_update_ns_ = 0;
    std::uint64_t next_id_ = 1;
};

}  // namespace pocket::tracking
