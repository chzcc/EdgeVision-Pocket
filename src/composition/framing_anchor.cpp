#include "composition/framing_anchor.hpp"
#include <algorithm>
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

bool valid_box(const tracking::Detection& box) {
    return box.x1 < box.x2 && box.y1 < box.y2 &&
           std::isfinite(box.x1) && std::isfinite(box.y1) &&
           std::isfinite(box.x2) && std::isfinite(box.y2);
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
    has_eye_offset_ = false;
    last_eye_ns_ = 0;
    last_update_ns_ = 0;
    has_euro_ = false;
    blended_ = {};
    blend_x_offset_ = blend_y_offset_ = blend_gain_offset_ = 0;
}

AnchorResult FramingAnchor::update(const PoseKeypoints& pose, const tracking::Detection& bbox,
                                  std::uint64_t now_ns) {
    if (has_euro_ && now_ns <= euro_ns_) has_euro_ = false;
    auto result = resolve(pose, bbox, now_ns);
    if (config_.enable_one_euro && result.valid) result.anchor_px = filter(result.anchor_px, now_ns);
    return config_.enable_source_blend ? blend(result, now_ns) : result;
}

AnchorResult FramingAnchor::blend(AnchorResult result, std::uint64_t now_ns) {
    const double tau = config_.blend_tau_s;
    if (!result.valid || !blended_.valid || now_ns < blend_ns_ ||
        now_ns - blend_ns_ > config_.one_euro_reset_gap_ns || !(tau > 0) || !std::isfinite(tau)) {
        blend_x_offset_ = blend_y_offset_ = blend_gain_offset_ = 0;
    } else if (result.source != blended_.source) {
        blend_x_offset_ = double(blended_.anchor_px.x) - result.anchor_px.x;
        blend_y_offset_ = double(blended_.anchor_px.y) - result.anchor_px.y;
        blend_gain_offset_ = double(blended_.gain_scale) - result.gain_scale;
        result.anchor_px = blended_.anchor_px;
        result.gain_scale = blended_.gain_scale;
    } else {
        const double decay = std::exp(-static_cast<double>(now_ns - blend_ns_) * 1e-9 / tau);
        blend_x_offset_ *= decay;
        blend_y_offset_ *= decay;
        blend_gain_offset_ *= decay;
        result.anchor_px.x = static_cast<float>(result.anchor_px.x + blend_x_offset_);
        result.anchor_px.y = static_cast<float>(result.anchor_px.y + blend_y_offset_);
        result.gain_scale = static_cast<float>(result.gain_scale + blend_gain_offset_);
        if (!std::isfinite(result.anchor_px.x) || !std::isfinite(result.anchor_px.y) ||
            !std::isfinite(result.gain_scale)) result = {};
        result.gain_scale = std::max(0.0f, result.gain_scale);
    }
    blend_ns_ = now_ns;
    blended_ = result;
    return result;
}

AnchorResult FramingAnchor::resolve(const PoseKeypoints& pose, const tracking::Detection& bbox,
                                   std::uint64_t now_ns) {
    if (config_.mode == AnchorMode::BboxBaseline) {
        if (!valid_box(bbox)) return {};
        return {AnchorSource::BboxBaseline, midpoint(bbox.x1, bbox.y1, bbox.x2, bbox.y2), 1, true};
    }
    if (now_ns < last_update_ns_ || now_ns < last_eye_ns_) {
        has_eye_offset_ = false;
        return {};
    }
    last_update_ns_ = now_ns;
    const bool face_head = config_.mode == AnchorMode::FaceHeadPriority;
    if (face_head && now_ns - last_eye_ns_ > config_.max_fallback_ns) has_eye_offset_ = false;
    const bool shoulders = reliable(pose.left_shoulder, config_.min_shoulder_score) &&
                           reliable(pose.right_shoulder, config_.min_shoulder_score);
    const auto shoulder = midpoint(pose.left_shoulder.x, pose.left_shoulder.y,
                                   pose.right_shoulder.x, pose.right_shoulder.y);
    if (reliable(pose.left_eye, config_.min_eye_score) &&
        reliable(pose.right_eye, config_.min_eye_score)) {
        const auto eye = midpoint(pose.left_eye.x, pose.left_eye.y,
                                  pose.right_eye.x, pose.right_eye.y);
        if (!face_head) {
            last_eye_ns_ = now_ns;
            has_eye_offset_ = false;
        }
        if (shoulders) learn_offset(eye, shoulder, now_ns);
        return {AnchorSource::EyeMidpoint, eye, 1, true};
    }
    if (face_head) {
        double x = 0, y = 0, weight = 0;
        for (const auto point : {pose.left_eye, pose.right_eye, pose.nose, pose.left_ear, pose.right_ear}) {
            if (!reliable(point, config_.min_face_score)) continue;
            x += double(point.score) * point.x;
            y += double(point.score) * point.y;
            weight += point.score;
        }
        if (weight > 0 && std::isfinite(config_.face_partial_gain_scale)) {
            const tracking::Point2f face{static_cast<float>(x / weight), static_cast<float>(y / weight)};
            const bool partial_eye = reliable(pose.left_eye, config_.min_face_score) ||
                                     reliable(pose.right_eye, config_.min_face_score);
            if (shoulders && reliable(pose.nose, config_.min_face_score) && (!has_eye_offset_ || partial_eye)) {
                learn_offset(face, shoulder, now_ns);
            }
            return {AnchorSource::FacePartial, face, config_.face_partial_gain_scale, true};
        }
    }
    if (has_eye_offset_ && now_ns - last_eye_ns_ > config_.max_fallback_ns) {
        has_eye_offset_ = false;
        return {AnchorSource::Expired, {}, 0, false};
    }
    if (has_eye_offset_ && shoulders && std::isfinite(config_.fallback_gain_scale)) {
        const tracking::Point2f anchor{shoulder.x + eye_minus_shoulder_offset_.x,
                                      shoulder.y + eye_minus_shoulder_offset_.y};
        if (std::isfinite(anchor.x) && std::isfinite(anchor.y)) {
            return {AnchorSource::ShoulderFallback, anchor, config_.fallback_gain_scale, true};
        }
    }
    if (face_head && valid_box(bbox) && std::isfinite(config_.head_safe_gain_scale)) {
        const auto x = midpoint(bbox.x1, bbox.y1, bbox.x2, bbox.y2).x;
        const auto y = static_cast<float>(bbox.y1 + 0.22f * (double(bbox.y2) - bbox.y1));
        return {AnchorSource::HeadSafeBbox, {x, y}, config_.head_safe_gain_scale, true};
    }
    return {};
}

void FramingAnchor::learn_offset(tracking::Point2f face, tracking::Point2f shoulder, std::uint64_t now_ns) {
    const tracking::Point2f offset{face.x - shoulder.x, face.y - shoulder.y};
    if (!std::isfinite(offset.x) || !std::isfinite(offset.y)) return;
    has_eye_offset_ = true;
    eye_minus_shoulder_offset_ = offset;
    last_eye_ns_ = now_ns;
}

tracking::Point2f FramingAnchor::filter(tracking::Point2f point, std::uint64_t now_ns) {
    if (!(config_.one_euro_min_cutoff_hz > 0 && config_.one_euro_beta >= 0 && config_.one_euro_d_cutoff_hz > 0) ||
        !std::isfinite(config_.one_euro_min_cutoff_hz) || !std::isfinite(config_.one_euro_beta) ||
        !std::isfinite(config_.one_euro_d_cutoff_hz)) return point;
    if (!has_euro_ || now_ns - euro_ns_ > config_.one_euro_reset_gap_ns) {
        has_euro_ = true;
        euro_ns_ = now_ns;
        euro_x_ = {point.x, point.x, 0};
        euro_y_ = {point.y, point.y, 0};
        return point;
    }
    const double dt = (now_ns - euro_ns_) * 1e-9;
    euro_ns_ = now_ns;
    const auto alpha = [dt](double cutoff) { return 1.0 / (1.0 + 1.0 / (6.283185307179586 * cutoff * dt)); };
    const auto smooth = [&](FilterAxis& axis, double raw) {
        const double derivative = (raw - axis.raw) / dt;
        axis.raw = raw;
        axis.derivative += alpha(config_.one_euro_d_cutoff_hz) * (derivative - axis.derivative);
        const double cutoff = config_.one_euro_min_cutoff_hz + config_.one_euro_beta * std::abs(axis.derivative);
        axis.value += alpha(cutoff) * (raw - axis.value);
        return static_cast<float>(axis.value);
    };
    return {smooth(euro_x_, point.x), smooth(euro_y_, point.y)};
}

tracking::Point2f headroom_adjusted_reference_px(FramingPreset preset, int width, int height,
                                                const tracking::Detection& bbox, const AnchorResult& anchor) {
    auto ref = preset_reference_px(preset, width, height);
    if (anchor.valid && width > 0 && height > 0 && bbox.y1 < bbox.y2 && std::isfinite(bbox.y1) &&
        bbox.y1 < 0.08f * height && anchor.anchor_px.y < 0.50f * height) {
        ref.y = std::min(0.50f * height, ref.y + std::min(0.06f * height, (0.08f * height - bbox.y1) * 0.75f));
    }
    return ref;
}

}  // namespace pocket::composition
