#include "tracking/appearance_reid.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace pocket::tracking {
namespace {

bool extract(const std::uint8_t* nv12, int width, int height, int row_stride, const Detection& box,
             bool rotate_180, AppearanceFeature& out) {
    if (!nv12 || width <= 0 || height <= 0 || width % 2 || height % 2 || row_stride < width ||
        static_cast<std::uint64_t>(row_stride) * (height + static_cast<std::int64_t>(height / 2)) >
            static_cast<std::uint64_t>(std::numeric_limits<std::ptrdiff_t>::max()) ||
        !std::isfinite(box.x1) || !std::isfinite(box.x2) ||
        !std::isfinite(box.y1) || !std::isfinite(box.y2)) return false;
    const double w = static_cast<double>(box.x2) - box.x1;
    const double h = static_cast<double>(box.y2) - box.y1;
    if (w <= 0 || h <= 0) return false;

    // An upside-down image's upper portrait is toward the bottom of the sensor box.
    const auto bound = [](double coord, int size) { return std::clamp(coord, 0.0, static_cast<double>(size)); };
    const int left = static_cast<int>(std::ceil(bound(box.x1 + 0.15 * w, width)));
    const int right = static_cast<int>(std::ceil(bound(box.x2 - 0.15 * w, width)));
    const int top = static_cast<int>(std::ceil(bound(box.y1 + (rotate_180 ? 0.35 : 0.05) * h, height)));
    const int bottom = static_cast<int>(std::ceil(bound(box.y1 + (rotate_180 ? 0.95 : 0.65) * h, height)));
    if (right - left < 4 || bottom - top < 4) return false;

    constexpr int y_bins = 16, uv_bins = 24;
    const auto stride = static_cast<std::size_t>(row_stride);
    const auto* uv = nv12 + stride * height;
    std::array<std::size_t, 64> counts{};
    std::size_t samples = 0;
    for (int y = top; y < bottom; y += 2) {
        const auto* luma_row = nv12 + stride * y;
        const auto* chroma_row = uv + stride * (y / 2);
        for (int x = left; x < right; x += 2) {
            const int chroma_x = x & ~1;
            ++counts[luma_row[x] >> 4];
            ++counts[y_bins + ((static_cast<unsigned>(chroma_row[chroma_x]) * 24u) >> 8)];
            ++counts[y_bins + uv_bins + ((static_cast<unsigned>(chroma_row[chroma_x + 1]) * 24u) >> 8)];
            ++samples;
        }
    }
    for (std::size_t i = 0; i < out.size(); ++i) {
        const float weight = i < y_bins ? 0.25f : 0.375f;
        out[i] = static_cast<float>(counts[i]) / static_cast<float>(samples) * weight;
    }
    return true;
}

}  // namespace

bool extract_nv12_appearance(const std::uint8_t* nv12, int width, int height,
                             const Detection& box, AppearanceFeature& out) {
    return extract_nv12_appearance(nv12, width, height, width, box, out);
}

bool extract_nv12_appearance(const std::uint8_t* nv12, int width, int height, int stride,
                             const Detection& box, AppearanceFeature& out) {
    return extract(nv12, width, height, stride, box, false, out);
}

float bhattacharyya_similarity(const AppearanceFeature& a, const AppearanceFeature& b) {
    float sum = 0.0f;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const float prod = a[i] * b[i];
        if (!(prod >= 0.0f)) return 0.0f;
        sum += std::sqrt(prod);
    }
    return std::min(sum, 1.0f);
}

void ReIdMatcher::reset() {
    has_gallery_ = false;
    gallery_ = {};
    long_term_gallery_ = {};
    frozen_ = false;
    last_box_ = {};
}

void ReIdMatcher::observe(const std::uint8_t* nv12, int width, int height, const Detection& box) {
    observe_strided(nv12, width, height, width, box);
}

void ReIdMatcher::observe_strided(const std::uint8_t* nv12, int width, int height, int stride,
                                 const Detection& box) {
    if (frozen_) return;
    AppearanceFeature feature{};
    if (!extract(nv12, width, height, stride, box, config_.rotate_180, feature)) return;
    if (has_gallery_) {
        for (std::size_t i = 0; i < feature.size(); ++i) {
            gallery_[i] += config_.gallery_ema_alpha * (feature[i] - gallery_[i]);
            if (config_.enable_long_term_gallery)
                long_term_gallery_[i] += 0.02f * (feature[i] - long_term_gallery_[i]);
        }
    } else {
        gallery_ = feature;
        if (config_.enable_long_term_gallery) long_term_gallery_ = feature;
        has_gallery_ = true;
    }
    last_box_ = box;
}

std::optional<std::uint64_t> ReIdMatcher::match(const std::uint8_t* nv12, int width, int height,
                                               const std::vector<TrackedObject>& tracks) const {
    return match_strided(nv12, width, height, width, tracks);
}

std::optional<std::uint64_t> ReIdMatcher::match_strided(const std::uint8_t* nv12, int width, int height,
                                                       int stride, const std::vector<TrackedObject>& tracks) const {
    if (!has_gallery_ || width <= 0 || height <= 0) return std::nullopt;
    std::uint64_t best_id = 0;
    float best = -1.0f, second = -1.0f;
    const double last_height = static_cast<double>(last_box_.y2) - last_box_.y1;
    for (const auto& track : tracks) {
        if (track.track_id == 0) continue;
        const double ratio = (static_cast<double>(track.y2) - track.y1) / last_height;
        if (!(ratio >= config_.min_height_ratio && ratio <= config_.max_height_ratio)) continue;
        const double dx = (static_cast<double>(track.x1) - last_box_.x1 + track.x2 - last_box_.x2) * 0.5;
        const double dy = (static_cast<double>(track.y1) - last_box_.y1 + track.y2 - last_box_.y2) * 0.5;
        if (!(std::hypot(dx, dy) <= config_.max_center_shift_ratio * std::max(width, height))) continue;

        const Detection box{track.x1, track.y1, track.x2, track.y2, track.score, track.class_id};
        AppearanceFeature feature{};
        if (!extract(nv12, width, height, stride, box, config_.rotate_180, feature)) continue;
        float similarity = bhattacharyya_similarity(gallery_, feature);
        if (config_.enable_long_term_gallery)
            similarity = std::max(similarity, 0.9f * bhattacharyya_similarity(long_term_gallery_, feature));
        if (similarity > best) {
            second = best;
            best = similarity;
            best_id = track.track_id;
        } else {
            second = std::max(second, similarity);
        }
    }
    const auto valid_tracks = std::count_if(tracks.begin(), tracks.end(),
                                            [](const auto& track) { return track.track_id != 0; });
    const float required_sim = valid_tracks == 1 && config_.single_person_min_similarity > 0.0f
        ? config_.single_person_min_similarity : config_.min_similarity;
    if (best_id && best >= required_sim && (second < 0 || best - second >= config_.min_margin))
        return best_id;
    return std::nullopt;
}

}  // namespace pocket::tracking
