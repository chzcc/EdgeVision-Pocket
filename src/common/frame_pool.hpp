#pragma once

#include "record/record_policy.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace pocket::common {

class FramePool {
public:
    struct Stats {
        std::uint64_t acquired = 0;
        std::uint64_t reused = 0;
        std::uint64_t allocated = 0;
        std::uint64_t returned = 0;
    };

    // `capacity` bounds recycled free-list buffers; overflow allocations are freed on return.
    // Callers bound simultaneous outstanding frames via their pipeline queue depth.
    FramePool(std::size_t capacity, std::size_t frame_bytes)
        : state_(std::make_shared<State>(capacity, frame_bytes)) {}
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
                frame = std::make_unique<record::Frame>();
                frame->nv12.resize(state_->frame_bytes);
                if (!pooled) lock.lock();
                if (pooled) ++state_->pooled;
                ++state_->stats.allocated;
            }
            ++state_->stats.acquired;
        }

        std::shared_ptr<record::Frame> owned(frame.release(),
            [weak = std::weak_ptr<State>(state_), pooled](record::Frame* returned) {
                std::unique_ptr<record::Frame> frame(returned);
                if (auto state = weak.lock()) {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    ++state->stats.returned;
                    if (pooled) state->free_.push_back(std::move(frame));
                }
            });
        owned->id = id;
        owned->pts_ns = pts_ns;
        write_pixels(owned->nv12.data());
        return owned;
    }

    Stats stats() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->stats;
    }

private:
    struct State {
        State(std::size_t capacity, std::size_t frame_bytes)
            : capacity(capacity), frame_bytes(frame_bytes) {
            free_.reserve(capacity);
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
