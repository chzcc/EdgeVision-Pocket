#include "composition/framing_anchor.hpp"
#include <cmath>

namespace pocket::composition {
namespace {

bool reliable(Keypoint point, float threshold) {
    return std::isfinite(point.score) && point.score >= threshold &&
           std::isfinite(point.x) && std::isfinite(point.y);
}

tracking::Point2f midpoint(float x1, float y1, float x2, float y2) {
    return {static_cast<float>((double(x1) + x2) / 2),
            static_cast<float>((double(y1) + y2) / 2)};
}

}  // namespace

tracking::Point2f preset_reference_px(FramingPreset preset, int width, int height) {
    if (width <= 0 || height <= 0) return {};
    float x = 0.50f;
    if (preset == FramingPreset::LeftThird) x = 0.33f;
    if (preset == FramingPreset::RightThird) x = 0.67f;
    return {x * width, 0.35f * height};
}

void FramingAnchor::reset() {
    eye_minus_shoulder_offset_.reset();
    last_eye_ns_ = 0;
    last_update_ns_ = 0;
}

AnchorResult FramingAnchor::update(const PoseKeypoints& pose, const tracking::Detection& bbox,
                                  std::uint64_t now_ns) {
    if (config_.mode == AnchorMode::BboxBaseline) {
        if (!(bbox.x1 < bbox.x2 && bbox.y1 < bbox.y2) ||
            !std::isfinite(bbox.x1) || !std::isfinite(bbox.y1) ||
            !std::isfinite(bbox.x2) || !std::isfinite(bbox.y2)) return {};
        return {AnchorSource::BboxBaseline, midpoint(bbox.x1, bbox.y1, bbox.x2, bbox.y2), 1, true};
    }
    if (now_ns < last_update_ns_ || now_ns < last_eye_ns_) {
        eye_minus_shoulder_offset_.reset();
        return {};
    }
    last_update_ns_ = now_ns;
    const bool shoulders = reliable(pose.left_shoulder, config_.min_shoulder_score) &&
                           reliable(pose.right_shoulder, config_.min_shoulder_score);
    const auto shoulder = midpoint(pose.left_shoulder.x, pose.left_shoulder.y,
                                   pose.right_shoulder.x, pose.right_shoulder.y);
    if (reliable(pose.left_eye, config_.min_eye_score) &&
        reliable(pose.right_eye, config_.min_eye_score)) {
        const auto eye = midpoint(pose.left_eye.x, pose.left_eye.y,
                                  pose.right_eye.x, pose.right_eye.y);
        last_eye_ns_ = now_ns;
        eye_minus_shoulder_offset_.reset();
        if (shoulders) {
            const tracking::Point2f offset{eye.x - shoulder.x, eye.y - shoulder.y};
            if (std::isfinite(offset.x) && std::isfinite(offset.y)) {
                eye_minus_shoulder_offset_ = offset;
            }
        }
        return {AnchorSource::EyeMidpoint, eye, 1, true};
    }
    if (!eye_minus_shoulder_offset_) return {};
    if (now_ns - last_eye_ns_ > config_.max_fallback_ns) {
        eye_minus_shoulder_offset_.reset();
        return {AnchorSource::Expired, {}, 0, false};
    }
    if (!shoulders || !std::isfinite(config_.fallback_gain_scale)) return {};
    const tracking::Point2f anchor{shoulder.x + eye_minus_shoulder_offset_->x,
                                   shoulder.y + eye_minus_shoulder_offset_->y};
    if (!std::isfinite(anchor.x) || !std::isfinite(anchor.y)) return {};
    return {AnchorSource::ShoulderFallback, anchor, config_.fallback_gain_scale, true};
}

}  // namespace pocket::composition
