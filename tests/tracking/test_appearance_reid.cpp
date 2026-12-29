#include "tracking/appearance_reid.hpp"

#include <cstdlib>
#include <iostream>

using namespace pocket::tracking;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::abort(); } } while (false)

int main() {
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
}
