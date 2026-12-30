#include "tracking/appearance_reid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace pocket::tracking;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::abort(); } } while (false)

void binning_and_similarity() {
    constexpr int width = 16, height = 16;
    constexpr Detection box{0, 0, width, height, 0.9f, 0};
    std::vector<std::uint8_t> frame(width * height * 3 / 2);
    for (int value = 0; value < 256; ++value) {
        std::fill(frame.begin(), frame.end(), static_cast<std::uint8_t>(value));
        AppearanceFeature expected{}, actual{};
        expected[value * 16 / 256] = 0.25f;
        expected[16 + value * 24 / 256] = 0.375f;
        expected[40 + value * 24 / 256] = 0.375f;
        CHECK(extract_nv12_appearance(frame.data(), width, height, box, actual));
        CHECK(actual == expected);
    }
    AppearanceFeature a{}, b{};
    a[0] = b[1] = 1.0f;
    CHECK(bhattacharyya_similarity(a, b) == 0.0f);
    CHECK(bhattacharyya_similarity(a, a) == 1.0f);
    float scalar = 0.0f;
    for (std::size_t i = 0; i < a.size(); ++i) {
        a[i] = static_cast<float>(i) / 2016.0f;
        b[i] = static_cast<float>(a.size() - 1 - i) / 2016.0f;
        scalar += std::sqrt(a[i] * b[i]);
    }
    const auto similarity = bhattacharyya_similarity(a, b);
    CHECK(similarity >= 0.0f && similarity <= 1.0f);
    CHECK(std::abs(similarity - scalar) < 1e-6f);
    // Exact scalar parity on boundary distributions flagged in F6 audit.
    AppearanceFeature h1{}, h2{};
    h1[1] = static_cast<float>(153) / 1275.0f * 0.25f;
    h1[2] = static_cast<float>(1122) / 1275.0f * 0.25f;
    h2[1] = static_cast<float>(153) / 1275.0f * 0.25f;
    h2[3] = static_cast<float>(1122) / 1275.0f * 0.25f;
    h1[16] = h2[16] = 0.375f;
    h1[40] = h2[40] = 0.375f;
    float expected_sum = 0.0f;
    for (std::size_t i = 0; i < h1.size(); ++i) expected_sum += std::sqrt(h1[i] * h2[i]);
    CHECK(bhattacharyya_similarity(h1, h2) == std::min(expected_sum, 1.0f));
}

int main() {
    binning_and_similarity();
    constexpr int width = 64, height = 64;
    constexpr Detection box{8, 8, 32, 52, 0.9f, 0};
    constexpr TrackedObject candidate{2, 0, 0.9f, 8, 8, 32, 52, 1, 1};
    constexpr TrackedObject other{3, 0, 0.9f, 36, 8, 60, 52, 1, 1};
    std::vector<std::uint8_t> original(width * height * 3 / 2, 64);
    auto moderate = original;
    // Keep the luminance and U histograms, and shift V entirely into another bin.
    for (std::size_t i = width * height + 1; i < moderate.size(); i += 2) moderate[i] = 192;
    AppearanceFeature before{}, after{};
    CHECK(extract_nv12_appearance(original.data(), width, height, box, before));
    CHECK(extract_nv12_appearance(moderate.data(), width, height, box, after));
    const auto similarity = bhattacharyya_similarity(before, after);
    CHECK(similarity >= 0.62f && similarity <= 0.75f);

    ReIdMatcher baseline;
    baseline.observe(original.data(), width, height, box);
    CHECK(!baseline.match(moderate.data(), width, height, {candidate}));

    ReIdConfig config;
    config.single_person_min_similarity = 0.60f;
    ReIdMatcher tuned(config);
    tuned.observe(original.data(), width, height, box);
    CHECK(tuned.match(moderate.data(), width, height, {candidate}) == candidate.track_id);
    CHECK(tuned.match(moderate.data(), width, height, {candidate, {}}) == candidate.track_id);
    // Even a second candidate that fails the geometric filter keeps the strict similarity threshold.
    auto distant = other;
    distant.x1 += width;
    distant.x2 += width;
    CHECK(!tuned.match(moderate.data(), width, height, {candidate, distant}));
    CHECK(!tuned.match(original.data(), width, height, {candidate, other}));

    config.enable_long_term_gallery = true;
    config.single_person_min_similarity = -1.0f;
    config.gallery_ema_alpha = 1.0f;
    ReIdMatcher anchored(config);
    anchored.observe(original.data(), width, height, box);
    anchored.observe(moderate.data(), width, height, box);
    CHECK(anchored.match(original.data(), width, height, {candidate}) == candidate.track_id);
    const std::vector<std::uint8_t> passerby(original.size(), 224);
    anchored.set_frozen(true);
    for (int i = 0; i < 100; ++i) anchored.observe(passerby.data(), width, height, box);
    CHECK(anchored.match(original.data(), width, height, {candidate}) == candidate.track_id);
    CHECK(!anchored.match(passerby.data(), width, height, {candidate}));
    anchored.set_frozen(false);
    anchored.observe(passerby.data(), width, height, box);
    CHECK(anchored.match(passerby.data(), width, height, {candidate}) == candidate.track_id);
}
