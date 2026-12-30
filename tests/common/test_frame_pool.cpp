#include "common/frame_pool.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace {
using pocket::common::FramePool;
using pocket::record::FramePtr;
constexpr std::size_t frame_bytes = 64;

#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    std::exit(EXIT_FAILURE); \
} } while (false)

FramePtr acquire(FramePool& pool, std::uint32_t id) {
    return pool.acquire(id, 1000 + id, [id](std::uint8_t* pixels) {
        std::fill_n(pixels, frame_bytes, static_cast<std::uint8_t>(id));
    });
}

void check_frame(const FramePtr& frame, std::uint32_t id) {
    CHECK(frame->id == id && frame->pts_ns == 1000 + id && frame->nv12.size() == frame_bytes);
    CHECK(std::all_of(frame->nv12.begin(), frame->nv12.end(), [id](std::uint8_t pixel) {
        return pixel == static_cast<std::uint8_t>(id);
    }));
}

void reuse_and_fallback() {
    FramePool pool(1, frame_bytes);
    auto first = acquire(pool, 1);
    auto alias = first;
    const auto* address = alias.get();
    const auto* pixels = alias->nv12.data();
    first.reset();
    CHECK(pool.stats().returned == 0 && pool.stats().outstanding == 1);
    auto overflow = acquire(pool, 2);
    CHECK(overflow.get() != address);
    CHECK(pool.stats().outstanding == 2);
    overflow.reset();
    overflow = acquire(pool, 3);
    CHECK(overflow.get() != address && pool.stats().allocated == 3);
    check_frame(alias, 1);
    alias.reset();
    auto reused = acquire(pool, 4);
    CHECK(reused.get() == address && reused->nv12.data() == pixels);
    check_frame(reused, 4);
    reused.reset();
    overflow.reset();
    const auto stats = pool.stats();
    CHECK(stats.acquired == 4 && stats.reused == 1 && stats.allocated == 3 && stats.returned == 4);
    CHECK(stats.outstanding == 0 && stats.peak_outstanding == 2);
    CHECK(stats.pool_misses == 3 && stats.overflow_allocs == 2);
}

void concurrent_borrow_and_return() {
    constexpr unsigned workers = 8;
    constexpr unsigned iterations = 300;
    FramePool pool(4, frame_bytes);
    std::atomic<unsigned> borrowed{0};
    std::array<std::thread, workers> threads;
    for (unsigned worker = 0; worker < workers; ++worker) {
        threads[worker] = std::thread([&, worker] {
            for (unsigned i = 0; i < iterations; ++i) {
                const auto id = worker * iterations + i;
                const auto frame = acquire(pool, id);
                if (i == 0) {
                    ++borrowed;
                    while (borrowed.load() < workers) std::this_thread::yield();
                }
                check_frame(frame, id);
            }
        });
    }
    for (auto& thread : threads) thread.join();
    const auto stats = pool.stats();
    CHECK(stats.acquired == workers * iterations && stats.returned == stats.acquired);
    CHECK(stats.allocated >= workers && stats.reused > 0 && stats.reused + stats.allocated == stats.acquired);
    CHECK(stats.outstanding == 0 && stats.peak_outstanding == workers);
}

void frames_outlive_pool() {
    FramePtr pooled, overflow;
    {
        FramePool pool(1, frame_bytes, true);
        CHECK(pool.stats().allocated == 1 && pool.stats().outstanding == 0);
        pooled = acquire(pool, 5);
        CHECK(pool.stats().pool_misses == 0 && pool.stats().overflow_allocs == 0);
        overflow = acquire(pool, 6);
        CHECK(pool.stats().pool_misses == 1 && pool.stats().overflow_allocs == 1);
    }
    check_frame(pooled, 5);
    check_frame(overflow, 6);
    pooled.reset();
    overflow.reset();
}
}  // namespace

int main() {
    reuse_and_fallback();
    concurrent_borrow_and_return();
    frames_outlive_pool();
}
