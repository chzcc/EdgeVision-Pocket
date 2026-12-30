#pragma once

#include "tracking/byte_tracker.hpp"

#include <array>
#include <optional>

namespace pocket::tracking {

using AppearanceFeature = std::array<float, 64>;

bool extract_nv12_appearance(const std::uint8_t* nv12, int width, int height,
                             const Detection& box, AppearanceFeature& out);
bool extract_nv12_appearance(const std::uint8_t* nv12, int width, int height, int stride,
                             const Detection& box, AppearanceFeature& out);
float bhattacharyya_similarity(const AppearanceFeature& a, const AppearanceFeature& b);

struct ReIdConfig {
    float min_similarity = 0.78f;
    float min_margin = 0.08f;
    float min_height_ratio = 0.55f;
    float max_height_ratio = 1.80f;
    float max_center_shift_ratio = 0.65f;
    float gallery_ema_alpha = 0.15f;
    bool rotate_180 = false;  // Packed image and box are both in upside-down sensor coordinates.
    float single_person_min_similarity = -1.0f;
    bool enable_long_term_gallery = false;
};

class ReIdMatcher {
public:
    explicit ReIdMatcher(ReIdConfig config = {}) : config_(config) {}
    void reset();
    void set_frozen(bool frozen) { frozen_ = frozen; }
    void observe(const std::uint8_t* nv12, int width, int height, const Detection& box);
    void observe_strided(const std::uint8_t* nv12, int width, int height, int stride,
                         const Detection& box);
    std::optional<std::uint64_t> match(const std::uint8_t* nv12, int width, int height,
                                       const std::vector<TrackedObject>& tracks) const;
    std::optional<std::uint64_t> match_strided(const std::uint8_t* nv12, int width, int height, int stride,
                                              const std::vector<TrackedObject>& tracks) const;

private:
    ReIdConfig config_;
    bool has_gallery_{false};
    AppearanceFeature gallery_{};
    AppearanceFeature long_term_gallery_{};
    bool frozen_{false};
    Detection last_box_{};
};

}  // namespace pocket::tracking
