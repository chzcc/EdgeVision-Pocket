#pragma once

#include "record/record_policy.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace pocket::common {

struct FramePoolStats {
    std::uint64_t acquired = 0;
    std::uint64_t reused = 0;
    std::uint64_t allocated = 0;
    std::uint64_t returned = 0;
    std::uint64_t outstanding = 0;
    std::uint64_t peak_outstanding = 0;
    // Misses count an empty free list, including cold allocations within capacity.
    std::uint64_t pool_misses = 0;
    std::uint64_t overflow_allocs = 0;
};

class FramePool {
public:
    using Stats = FramePoolStats;

    // `capacity` bounds recycled free-list buffers; overflow allocations are freed on return.
    // Callers bound simultaneous outstanding frames via their pipeline queue depth.
    FramePool(std::size_t capacity, std::size_t frame_bytes, bool prewarm = false)
        : state_(std::make_shared<State>(capacity, frame_bytes, prewarm)) {}
    FramePool(const FramePool&) = delete;
    FramePool& operator=(const FramePool&) = delete;

    // Fill the fixed-size buffer before exposing a read-only frame to consumers.
    template <class WritePixels>
    record::FramePtr acquire(std::uint32_t id, std::uint64_t pts_ns, WritePixels write_pixels) {
        std::unique_ptr<record::Frame> frame;
        bool pooled = true;
        {
            std::unique_lock<std::mutex> lock(state_->mutex);
            if (!state_->free_.empty()) {
                frame = std::move(state_->free_.back());
                state_->free_.pop_back();
                ++state_->stats.reused;
            } else {
                pooled = state_->pooled < state_->capacity;
                if (!pooled) lock.unlock();
                frame = state_->make_frame();
                if (!pooled) lock.lock();
                if (pooled) ++state_->pooled;
                else ++state_->stats.overflow_allocs;
                ++state_->stats.pool_misses;
                ++state_->stats.allocated;
            }
            ++state_->stats.acquired;
            ++state_->stats.outstanding;
            state_->stats.peak_outstanding =
                std::max(state_->stats.peak_outstanding, state_->stats.outstanding);
        }

        std::shared_ptr<record::Frame> owned(frame.release(),
            [weak = std::weak_ptr<State>(state_), pooled](record::Frame* returned) {
                std::unique_ptr<record::Frame> frame(returned);
                if (auto state = weak.lock()) {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    ++state->stats.returned;
                    --state->stats.outstanding;
                    if (pooled) state->free_.push_back(std::move(frame));
                }
            });
        owned->id = id;
        owned->pts_ns = pts_ns;
        write_pixels(owned->nv12.data());
        return owned;
    }

    FramePoolStats stats() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->stats;
    }

private:
    struct State {
        State(std::size_t capacity, std::size_t frame_bytes, bool prewarm)
            : capacity(capacity), frame_bytes(frame_bytes) {
            free_.reserve(capacity);
            if (prewarm) {
                for (; pooled < capacity; ++pooled) free_.push_back(make_frame());
                stats.allocated = pooled;
            }
        }

        std::unique_ptr<record::Frame> make_frame() const {
            auto frame = std::make_unique<record::Frame>();
            frame->nv12.resize(frame_bytes);
            return frame;
        }

        std::mutex mutex;
        std::vector<std::unique_ptr<record::Frame>> free_;
        const std::size_t capacity;
        const std::size_t frame_bytes;
        std::size_t pooled = 0;
        Stats stats;
    };

    const std::shared_ptr<State> state_;
};

}  // namespace pocket::common
