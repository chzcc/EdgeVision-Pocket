#include "record/record_policy.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace pocket::record {
namespace {
constexpr std::uint64_t mib = 1024 * 1024;
constexpr std::uint64_t dwell_ns = 500'000'000;
}

BoundedRecordQueue::BoundedRecordQueue(std::size_t capacity) : slots_(capacity) {
    if (slots_.empty()) throw std::invalid_argument("record queue needs a positive capacity");
}

bool BoundedRecordQueue::offer(FramePtr frame) {
    if (!frame) return false;
    FramePtr dropped;
    {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) {
            busy_.fetch_add(1, std::memory_order_relaxed);
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        if (finished_) {
            ++stats_.dropped_stopped;
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        if (has_pts_ && frame->pts_ns <= last_pts_ns_) {
            ++stats_.rejected_pts;
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        last_pts_ns_ = frame->pts_ns;
        has_pts_ = true;
        if (depth_ == slots_.size()) {
            dropped = std::move(slots_[head_]);
            head_ = (head_ + 1) % slots_.size();
            --depth_;
            ++stats_.dropped_full;
            dropped_.fetch_add(1, std::memory_order_relaxed);
        }
        slots_[(head_ + depth_) % slots_.size()] = std::move(frame);
        ++depth_;
        oldest_pts_ns_.store(slots_[head_]->pts_ns, std::memory_order_relaxed);
        live_depth_.store(depth_, std::memory_order_relaxed);
        stats_.max_depth = std::max(stats_.max_depth, depth_);
    }
    ready_.notify_one();
    return true;
}

FramePtr BoundedRecordQueue::take() {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] { return depth_ != 0 || finished_; });
    if (depth_ == 0) return {};
    auto result = std::move(slots_[head_]);
    head_ = (head_ + 1) % slots_.size();
    --depth_;
    oldest_pts_ns_.store(depth_ ? slots_[head_]->pts_ns : 0, std::memory_order_relaxed);
    live_depth_.store(depth_, std::memory_order_relaxed);
    return result;
}

void BoundedRecordQueue::finish() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        finished_ = true;
    }
    ready_.notify_all();
}

void BoundedRecordQueue::abort() {
    std::vector<FramePtr> discarded;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        finished_ = true;
        stats_.dropped_stopped += depth_;
        dropped_.fetch_add(depth_, std::memory_order_relaxed);
        depth_ = 0;
        oldest_pts_ns_.store(0, std::memory_order_relaxed);
        live_depth_.store(0, std::memory_order_relaxed);
        discarded.swap(slots_);
    }
    ready_.notify_all();
}

bool BoundedRecordQueue::check_space(std::uint64_t free_bytes, std::uint64_t min_free_mib) {
    if (free_bytes / mib < min_free_mib) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.low_space = true;
        }
        abort();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return !stats_.low_space;
}

RecordStats BoundedRecordQueue::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = stats_;
    result.dropped_busy = busy_.load(std::memory_order_relaxed);
    return result;
}

BoundedRecordQueue::LiveStats BoundedRecordQueue::live_stats() const {
    return {dropped_.load(std::memory_order_relaxed), live_depth_.load(std::memory_order_relaxed)};
}

HighResRing::HighResRing(std::size_t capacity) : slots_(capacity) {
    if (slots_.empty()) throw std::invalid_argument("frame ring needs a positive capacity");
}

void HighResRing::push(const FramePtr& frame) {
    slots_[next_] = frame;
    next_ = (next_ + 1) % slots_.size();
}

FramePtr HighResRing::find(std::uint32_t frame_id) const {
    for (const auto& frame : slots_) {
        if (frame && frame->id == frame_id) return frame;
    }
    return {};
}

const char* shot_status_name(ShotStatus status) {
    switch (status) {
        case ShotStatus::waiting: return "waiting";
        case ShotStatus::ready: return "ready";
        case ShotStatus::saved: return "ok";
        case ShotStatus::unauthorized: return "unauthorized";
        case ShotStatus::wrong_subject: return "wrong_subject";
        case ShotStatus::late: return "late";
        case ShotStatus::out_of_order: return "out_of_order";
        case ShotStatus::missing_frame: return "missing_frame";
        case ShotStatus::duplicate: return "duplicate";
        case ShotStatus::write_failed: return "write_failed";
    }
    return "unknown";
}

ShotStatus SnapshotResult::complete_write(bool committed) const {
    if (status != ShotStatus::ready || !frame) return status;
    return committed ? ShotStatus::saved : ShotStatus::write_failed;
}

SnapshotController::SnapshotController(SnapshotConfig config) : config_(config) {
    if (!std::isfinite(config.max_rate_deg_s) || config.max_rate_deg_s <= 0 ||
        config.max_age_ns == 0 || config.max_gap_ns == 0) {
        throw std::invalid_argument("invalid snapshot thresholds");
    }
}

bool SnapshotController::authorize(std::uint64_t epoch, std::uint64_t subject) {
    if (epoch <= epoch_ || subject == 0) return false;
    epoch_ = epoch;
    subject_ = subject;
    last_observed_ns_ = 0;
    active_ = true;
    consumed_ = false;
    stable_ = false;
    return true;
}

void SnapshotController::revoke() {
    active_ = false;
    stable_ = false;
}

SnapshotResult SnapshotController::observe(const SnapshotObservation& obs, std::uint64_t now_ns,
                                           const HighResRing& ring) {
    if (!active_ || obs.epoch != epoch_) return {ShotStatus::unauthorized};
    if (consumed_) return {ShotStatus::duplicate};
    if (obs.subject != subject_) {
        stable_ = false;
        return {ShotStatus::wrong_subject};
    }
    if (obs.observed_ns <= last_observed_ns_) {
        stable_ = false;
        return {ShotStatus::out_of_order};
    }
    if (obs.observed_ns > now_ns || now_ns - obs.observed_ns > config_.max_age_ns) {
        stable_ = false;
        return {ShotStatus::late};
    }
    if (obs.observed_ns - last_observed_ns_ > config_.max_gap_ns) stable_ = false;
    last_observed_ns_ = obs.observed_ns;
    if (!obs.centered || !(std::abs(obs.pitch_deg_s) < config_.max_rate_deg_s) ||
        !(std::abs(obs.yaw_deg_s) < config_.max_rate_deg_s)) {
        stable_ = false;
        return {ShotStatus::waiting};
    }
    if (!stable_) {
        stable_ = true;
        stable_since_ns_ = obs.observed_ns;
    }
    if (obs.observed_ns - stable_since_ns_ < dwell_ns) return {ShotStatus::waiting};
    auto frame = ring.find(obs.frame_id);
    if (!frame) return {ShotStatus::missing_frame};
    if (frame->pts_ns > now_ns || now_ns - frame->pts_ns > config_.max_age_ns) {
        stable_ = false;
        return {ShotStatus::late};
    }
    consumed_ = true;
    return {ShotStatus::ready, std::move(frame)};
}

}  // namespace pocket::record
