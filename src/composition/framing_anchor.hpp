#pragma once

#include "tracking/subject_selector.hpp"
#include <cstdint>
#include <optional>

namespace pocket::composition {

struct Keypoint { float x{}; float y{}; float score{}; };
struct PoseKeypoints {
    Keypoint left_eye, right_eye, nose, left_shoulder, right_shoulder;
};

enum class FramingPreset { CenterEyeLine, LeftThird, RightThird };
enum class AnchorMode { EyeLineWithShoulderFallback, BboxBaseline };
enum class AnchorSource { EyeMidpoint, ShoulderFallback, BboxBaseline, Expired, Invalid };

struct AnchorResult {
    AnchorSource source{AnchorSource::Invalid};
    tracking::Point2f anchor_px{};
    float gain_scale{};
    bool valid{};
};

struct AnchorConfig {
    AnchorMode mode{AnchorMode::EyeLineWithShoulderFallback};
    float min_eye_score{0.5f};
    float min_shoulder_score{0.4f};
    float fallback_gain_scale{0.5f};
    std::uint64_t max_fallback_ns{1'500'000'000};
};

tracking::Point2f preset_reference_px(FramingPreset preset, int width, int height);

class FramingAnchor {
public:
    explicit FramingAnchor(AnchorConfig config = {}) : config_(config) {}
    AnchorResult update(const PoseKeypoints& pose, const tracking::Detection& bbox,
                        std::uint64_t now_ns);
    void reset();

private:
    AnchorConfig config_;
    std::optional<tracking::Point2f> eye_minus_shoulder_offset_;
    std::uint64_t last_eye_ns_{};
    std::uint64_t last_update_ns_{};
};

}  // namespace pocket::composition
