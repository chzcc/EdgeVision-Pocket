#pragma once

#include "quality/color_spec.hpp"
#include "record/record_policy.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>

namespace pocket::record {

inline constexpr int record_width = 1920;
inline constexpr int record_height = 1080;
inline constexpr int record_fps = 30;
inline constexpr std::size_t record_bytes = record_width * record_height * 3 / 2;

struct VpuOptions {
    std::size_t queue_capacity = 4;
    unsigned slow_disk_ms = 0;
    std::uint64_t min_free_mib = 128;
};

struct VpuStats {
    RecordStats queue{};
    std::uint64_t encoded = 0;
    std::uint64_t bytes = 0;
    std::uint64_t low_space_available_mib = 0;
    std::uint64_t low_space_elapsed_ns = 0;
    std::string error;
};

enum class VpuState { Idle, Starting, Recording, Draining, Stopped, Failed };

struct VpuStatusSnapshot {
    VpuState state = VpuState::Idle;
    std::uint64_t encoded = 0;
    std::uint64_t dropped = 0;
    std::uint64_t last_pts_us = 0;
    std::size_t queue_depth = 0;
    std::string error;
    std::uint64_t oldest_pts_ns = 0;
};

class VpuRecorder {
public:
    VpuRecorder();
    ~VpuRecorder();
    VpuRecorder(const VpuRecorder&) = delete;
    VpuRecorder& operator=(const VpuRecorder&) = delete;

    // Serialize start and stop on the owner thread. The capture thread may offer during either.
    void start(const std::filesystem::path& stem, VpuOptions options);
    bool offer(const FramePtr& frame);
    VpuStats stop();
    VpuStatusSnapshot status() const;
    void set_color_config(quality::ColorConfig config);

private:
    struct Session;
    std::mutex color_mutex_;
    quality::ColorConfig color_config_{};
    std::shared_ptr<Session> session_;
};

// Write full-color PPM through a temporary sibling, then atomically publish it.
bool write_snapshot(const std::filesystem::path& destination, const Frame& frame);

}  // namespace pocket::record
