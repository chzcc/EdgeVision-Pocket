#pragma once

#include "tracking/subject_selector.hpp"
#include <cstdint>

namespace pocket::composition {

struct Keypoint { float x{}; float y{}; float score{}; };
struct PoseKeypoints {
    Keypoint left_eye, right_eye, nose, left_shoulder, right_shoulder;
    Keypoint left_ear{}, right_ear{};
};

enum class FramingPreset { CenterEyeLine, LeftThird, RightThird };
enum class AnchorMode { EyeLineWithShoulderFallback, BboxBaseline, FaceHeadPriority };
enum class AnchorSource { EyeMidpoint, ShoulderFallback, BboxBaseline, Expired, Invalid, FacePartial, HeadSafeBbox };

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
    float min_face_score{0.45f};
    float face_partial_gain_scale{0.9f};
    float head_safe_gain_scale{0.45f};
    bool enable_one_euro{false};
    float one_euro_min_cutoff_hz{1.2f};
    float one_euro_beta{0.04f};
    float one_euro_d_cutoff_hz{1.0f};
    std::uint64_t one_euro_reset_gap_ns{500'000'000};
    bool enable_source_blend{false};
    float blend_tau_s{0.08f};
};

tracking::Point2f preset_reference_px(FramingPreset preset, int width, int height);
tracking::Point2f headroom_adjusted_reference_px(FramingPreset preset, int width, int height,
                                                const tracking::Detection& bbox, const AnchorResult& anchor);

class FramingAnchor {
public:
    explicit FramingAnchor(AnchorConfig config = {}) : config_(config) {}
    AnchorResult update(const PoseKeypoints& pose, const tracking::Detection& bbox,
                        std::uint64_t now_ns);
    void reset();

private:
    AnchorResult resolve(const PoseKeypoints& pose, const tracking::Detection& bbox, std::uint64_t now_ns);
    void learn_offset(tracking::Point2f face, tracking::Point2f shoulder, std::uint64_t now_ns);
    tracking::Point2f filter(tracking::Point2f point, std::uint64_t now_ns);
    AnchorResult blend(AnchorResult result, std::uint64_t now_ns);

    struct FilterAxis { double raw{}, value{}, derivative{}; };
    AnchorConfig config_;
    bool has_eye_offset_{false};
    tracking::Point2f eye_minus_shoulder_offset_{};
    std::uint64_t last_eye_ns_{};
    std::uint64_t last_update_ns_{};
    bool has_euro_{false};
    std::uint64_t euro_ns_{};
    FilterAxis euro_x_{}, euro_y_{};
    AnchorResult blended_{};
    std::uint64_t blend_ns_{};
    double blend_x_offset_{}, blend_y_offset_{}, blend_gain_offset_{};
};

}  // namespace pocket::composition
