#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>

namespace pocket::common {

template<class T>
class LatestSlot {
public:
    bool publish(T item) {
        std::optional<T> discarded;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_) return false;
            if (value_) {
                discarded.emplace(std::move(*value_));
                value_.reset();
                ++superseded_;
            }
            value_.emplace(std::move(item));
            ++published_;
        }
        ready_.notify_one();
        return true;
    }

    bool take(T& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopped_ || value_; });
        auto item = std::move(value_);
        value_.reset();
        lock.unlock();
        if (!item) return false;
        out = std::move(*item);
        return true;
    }

    std::optional<T> try_take() {
        std::optional<T> item;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (value_) {
                item.emplace(std::move(*value_));
                value_.reset();
            }
        }
        return item;
    }

    void stop() {
        std::optional<T> discarded;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
            if (value_) {
                discarded.emplace(std::move(*value_));
                value_.reset();
            }
        }
        ready_.notify_all();
    }

    std::uint64_t published_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return published_;
    }

    std::uint64_t superseded_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return superseded_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<T> value_;
    bool stopped_ = false;
    std::uint64_t published_ = 0;
    std::uint64_t superseded_ = 0;
};

}  // namespace pocket::common
