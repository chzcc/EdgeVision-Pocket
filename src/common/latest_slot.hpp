#pragma once

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace pocket::common {

template<class T>
class LatestSlot {
public:
    bool publish(T item) {
        auto incoming = std::make_unique<T>(std::move(item));
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_) return false;
            if (value_) ++superseded_;
            ++published_;
            value_.swap(incoming);
        }
        ready_.notify_one();
        return true;
    }

    bool take(T& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopped_ || value_; });
        auto item = std::move(value_);
        lock.unlock();
        if (!item) return false;
        out = std::move(*item);
        return true;
    }

    std::optional<T> try_take() {
        std::unique_lock<std::mutex> lock(mutex_);
        auto item = std::move(value_);
        lock.unlock();
        if (!item) return std::nullopt;
        return std::move(*item);
    }

    void stop() {
        std::unique_ptr<T> discarded;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
            discarded = std::move(value_);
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
    std::unique_ptr<T> value_;
    bool stopped_ = false;
    std::uint64_t published_ = 0;
    std::uint64_t superseded_ = 0;
};

}  // namespace pocket::common
