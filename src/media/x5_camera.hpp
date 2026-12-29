#pragma once

#include "inference/yolo_postprocess.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace pocket::media {

struct X5FrameStats {
    std::uint64_t borrowed = 0;
    std::uint64_t returned = 0;
    std::uint64_t outstanding = 0;
    std::uint64_t duplicate_returns = 0;
    std::uint64_t max_held = 0;
    std::uint64_t get_errors = 0;
};

class X5Camera {
    struct Impl;

public:
    enum class Stream { detection, preview };
    struct PreviewSize {
        int width;
        int height;
    };

    class FrameLease {
    public:
        FrameLease();
        ~FrameLease();
        FrameLease(FrameLease&&) noexcept;
        FrameLease& operator=(FrameLease&&) noexcept;
        FrameLease(const FrameLease&) = delete;
        FrameLease& operator=(const FrameLease&) = delete;

        explicit operator bool() const;
        std::uint32_t frame_id() const;
        std::uint64_t source_timestamp() const;
        std::uint64_t received_ns() const;
        inference::Nv12View nv12() const;

    private:
        friend class X5Camera;
        struct State;
        explicit FrameLease(std::unique_ptr<State> state);
        std::unique_ptr<State> state_;
    };

    explicit X5Camera(const std::string& lifecycle_path, PreviewSize preview = {1280, 720});
    ~X5Camera();
    X5Camera(const X5Camera&) = delete;
    X5Camera& operator=(const X5Camera&) = delete;

    // Use acquisition and leases on one capture thread, then join it before close().
    FrameLease acquire(Stream stream, unsigned timeout_ms);
    X5FrameStats stats() const;
    // For ISP controls on the owning thread while this camera is open.
    std::int64_t isp_vnode_handle() const;
    bool close(bool run_ok);

private:
    std::shared_ptr<Impl> impl_;
};

}  // namespace pocket::media
