#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

namespace pocket::record {

struct Frame {
    std::uint32_t id;
    std::uint64_t pts_ns;
    std::vector<std::uint8_t> nv12;
};

using FramePtr = std::shared_ptr<const Frame>;

struct RecordStats {
    std::uint64_t dropped_full = 0;
    std::uint64_t dropped_busy = 0;
    std::uint64_t dropped_stopped = 0;
    std::uint64_t rejected_pts = 0;
    std::size_t max_depth = 0;
    bool low_space = false;
};

class BoundedRecordQueue {
public:
    struct LiveStats {
        std::uint64_t dropped;
        std::size_t depth;
    };

    explicit BoundedRecordQueue(std::size_t capacity);

    // Capture offers owned pixels without waiting for the consumer or holding an SDK lease.
    bool offer(FramePtr frame);
    FramePtr take();
    void finish();
    void abort();
    bool check_space(std::uint64_t free_bytes, std::uint64_t min_free_mib);
    RecordStats stats() const;
    LiveStats live_stats() const;
    std::uint64_t oldest_pts_ns() const { return oldest_pts_ns_.load(std::memory_order_relaxed); }

private:
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::vector<FramePtr> slots_;
    std::size_t head_ = 0;
    std::size_t depth_ = 0;
    std::uint64_t last_pts_ns_ = 0;
    bool has_pts_ = false;
    bool finished_ = false;
    RecordStats stats_{};
    std::atomic<std::uint64_t> busy_{0};
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::size_t> live_depth_{0};
    std::atomic<std::uint64_t> oldest_pts_ns_{0};
};

// Owned and accessed by the observation producer.
class HighResRing {
public:
    explicit HighResRing(std::size_t capacity);
    void push(const FramePtr& frame);
    FramePtr find(std::uint32_t frame_id) const;

private:
    std::vector<FramePtr> slots_;
    std::size_t next_ = 0;
};

struct SnapshotConfig {
    double max_rate_deg_s = 0.5;
    std::uint64_t max_age_ns = 200'000'000;
    std::uint64_t max_gap_ns = 150'000'000;
};

struct SnapshotObservation {
    std::uint64_t epoch;
    std::uint64_t subject;
    std::uint32_t frame_id;
    std::uint64_t observed_ns;
    bool centered;
    double pitch_deg_s;
    double yaw_deg_s;
};

enum class ShotStatus {
    waiting, ready, saved, unauthorized, wrong_subject, late, out_of_order,
    missing_frame, duplicate, write_failed
};

const char* shot_status_name(ShotStatus status);

struct SnapshotResult {
    ShotStatus status;
    FramePtr frame{};

    ShotStatus complete_write(bool committed) const;
};

class SnapshotController {
public:
    explicit SnapshotController(SnapshotConfig config = {});
    bool authorize(std::uint64_t epoch, std::uint64_t subject);
    void revoke();
    SnapshotResult observe(const SnapshotObservation& obs, std::uint64_t now_ns,
                           const HighResRing& ring);

private:
    SnapshotConfig config_;
    std::uint64_t epoch_ = 0;
    std::uint64_t subject_ = 0;
    std::uint64_t last_observed_ns_ = 0;
    std::uint64_t stable_since_ns_ = 0;
    bool active_ = false;
    bool consumed_ = false;
    bool stable_ = false;
};

}  // namespace pocket::record
