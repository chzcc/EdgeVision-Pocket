#include "composition/framing_anchor.hpp"
#include "quality/sharpness.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

namespace {
using namespace pocket::composition;
using namespace pocket::quality;

#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    std::exit(EXIT_FAILURE); \
} } while (false)

void framing() {
    const auto center = preset_reference_px(FramingPreset::CenterEyeLine, 1000, 800);
    const auto left = preset_reference_px(FramingPreset::LeftThird, 1000, 800);
    const auto right = preset_reference_px(FramingPreset::RightThird, 1000, 800);
    CHECK(center.x == 500 && left.x == 330 && right.x == 670);
    CHECK(center.y == 280 && left.y == 280 && right.y == 280);

    FramingAnchor anchor;
    PoseKeypoints pose{{40, 90, .5f}, {60, 110, .8f}, {}, {10, 170, .4f}, {80, 190, .9f}};
    auto result = anchor.update(pose, {}, 1);
    CHECK(result.valid && result.source == AnchorSource::EyeMidpoint && result.gain_scale == 1);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 100);
    pose.left_eye.y -= 50;
    pose.right_eye.y -= 50;
    pose.left_shoulder.y -= 40;
    pose.right_shoulder.y -= 40;
    result = anchor.update(pose, {}, 2);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 50);
    pose.left_eye.score = 0;
    pose.left_shoulder.x += 10;
    pose.right_shoulder.x += 10;
    result = anchor.update(pose, {}, 1'500'000'002);
    CHECK(result.valid && result.source == AnchorSource::ShoulderFallback && result.gain_scale == .5f);
    CHECK(result.anchor_px.x == 60 && result.anchor_px.y == 50);
    result = anchor.update(pose, {}, 1'500'000'003);
    CHECK(!result.valid && result.source == AnchorSource::Expired && result.gain_scale == 0);
    // Clock rollback after expiry must never revive ShoulderFallback.
    result = anchor.update(pose, {}, 1'000'000'000);
    CHECK(!result.valid && result.source == AnchorSource::Invalid && result.gain_scale == 0);
    anchor.reset();
    CHECK(anchor.update(pose, {}, 3).source == AnchorSource::Invalid);
    pose.left_eye.score = 1;
    pose.right_eye.x = std::numeric_limits<float>::infinity();
    CHECK(anchor.update(pose, {}, 4).source == AnchorSource::Invalid);

    FramingAnchor baseline({AnchorMode::BboxBaseline});
    result = baseline.update({}, {10, 20, 90, 180}, 1);
    CHECK(result.valid && result.source == AnchorSource::BboxBaseline && result.gain_scale == 1);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 100);
    CHECK(!baseline.update({}, {}, 2).valid);
}

void face_head_framing() {
    const pocket::tracking::Detection box{10, 10, 90, 210};
    FramingAnchor anchor({AnchorMode::FaceHeadPriority});
    PoseKeypoints pose{{40, 90, .8f}, {60, 110, .8f}, {80, 135, .9f},
                       {10, 170, .9f}, {90, 190, .9f}, {}, {110, 115, .45f}};
    auto result = anchor.update(pose, box, 1);
    CHECK(result.valid && result.source == AnchorSource::EyeMidpoint && result.gain_scale == 1);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 100);

    pose.left_eye.score = pose.right_eye.score = 0;
    result = anchor.update(pose, box, 2);
    CHECK(result.valid && result.source == AnchorSource::FacePartial && result.gain_scale == .9f);
    CHECK(std::abs(result.anchor_px.x - 90) < .001f);
    CHECK(std::abs(result.anchor_px.y - 128.3333f) < .001f);

    pose.nose.score = pose.right_ear.score = 0;
    result = anchor.update(pose, box, 1'500'000'001);
    CHECK(result.valid && result.source == AnchorSource::ShoulderFallback && result.gain_scale == .5f);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 100);

    result = anchor.update(pose, box, 1'500'000'002);
    CHECK(result.valid && result.source == AnchorSource::HeadSafeBbox && result.gain_scale == .45f);
    CHECK(result.anchor_px.x == 50 && result.anchor_px.y == 54);
    CHECK(!anchor.update({}, {10, 10, std::numeric_limits<float>::infinity(), 210}, 1'500'000'003).valid);

    anchor.reset();
    pose.nose.score = .9f;
    CHECK(anchor.update(pose, box, 10).source == AnchorSource::FacePartial);
    pose.nose.score = 0;
    result = anchor.update(pose, box, 11);
    CHECK(result.source == AnchorSource::ShoulderFallback && result.anchor_px.y == 135);
    pose.nose.score = pose.left_eye.score = .9f;
    CHECK(anchor.update(pose, box, 12).source == AnchorSource::FacePartial);
    pose.nose.score = pose.left_eye.score = 0;
    result = anchor.update(pose, box, 13);
    CHECK(result.source == AnchorSource::ShoulderFallback && result.anchor_px.y == 112.5f);
}

void one_euro_and_headroom() {
    AnchorConfig config;
    config.mode = AnchorMode::FaceHeadPriority;
    config.enable_one_euro = true;
    FramingAnchor anchor(config);
    std::uint64_t now = 1;
    const auto update = [&](float x, float y) {
        PoseKeypoints pose{};
        pose.left_eye = pose.right_eye = {x, y, 1};
        return anchor.update(pose, {}, now);
    };
    CHECK(update(100, 80).anchor_px.x == 100);
    for (int i = 0; i < 20; ++i) {
        now += 33'333'333;
        const float jitter = i % 2 ? 2.0f : -2.0f;
        const auto point = update(100 + jitter, 80 - jitter).anchor_px;
        CHECK(std::abs(point.x - 100) < 1.2f && std::abs(point.y - 80) < 1.2f);
    }
    now += 33'333'333;
    const auto step = update(240, 200).anchor_px;
    CHECK(step.x > 200 && step.x < 240 && step.y > 170 && step.y < 200);
    now += 500'000'001;
    const auto reset = update(20, 30).anchor_px;
    CHECK(reset.x == 20 && reset.y == 30);
    const auto duplicate = update(25, 35).anchor_px;
    CHECK(duplicate.x == 25 && duplicate.y == 35);
    anchor.reset();
    CHECK(update(22, 31).anchor_px.x == 22);

    const AnchorResult eyes{AnchorSource::EyeMidpoint, {40, 60}, 1, true};
    const auto preset = FramingPreset::LeftThird;
    auto ref = headroom_adjusted_reference_px(preset, 1000, 800, {20, 40, 200, 500}, eyes);
    CHECK(ref.x == 330 && ref.y == 298);
    ref = headroom_adjusted_reference_px(preset, 1000, 800, {20, -100, 200, 500}, eyes);
    CHECK(ref.y == 328);
    CHECK(headroom_adjusted_reference_px(preset, 1000, 800, {20, 64, 200, 500}, eyes).y == 280);
    CHECK(headroom_adjusted_reference_px(preset, 1000, 800, {20, 20, 200, 500}, {}).y == 280);
}

constexpr int size = 96;
using Plane = std::vector<std::uint8_t>;

SharpnessMetrics evaluate(const Plane& pixels, SharpnessLabel expected) {
    constexpr int stride = size + 64;
    Plane padded(size * stride, 231);
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) padded[y * stride + x] = pixels[y * size + x];
    }
    const Rect roi{-2, -1, size + 5, size + 2};
    const auto a = SharpnessEvaluator::evaluate_y_plane(pixels.data(), size, size, size, roi);
    const auto b = SharpnessEvaluator::evaluate_y_plane(padded.data(), size, size, stride, roi);
    CHECK(a.label == expected && a.label == b.label);
    CHECK(a.laplacian_var == b.laplacian_var && a.tenengrad_mean == b.tenengrad_mean);
    CHECK(a.contrast_std == b.contrast_std);
    return a;
}

void sharpness() {
    Plane checker(size * size), blurred(size * size);
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            checker[y * size + x] = (x / 16 + y / 16) % 2 ? 240 : 16;
        }
    }
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            int sum = 0;
            for (int dy = -6; dy <= 6; ++dy) {
                for (int dx = -6; dx <= 6; ++dx) {
                    sum += checker[((y + dy + size) % size) * size + (x + dx + size) % size];
                }
            }
            blurred[y * size + x] = sum / 169;
        }
    }
    const auto sharp = evaluate(checker, SharpnessLabel::Sharp);
    const auto blur = evaluate(blurred, SharpnessLabel::BlurSuspect);
    CHECK(sharp.laplacian_var > blur.laplacian_var && sharp.tenengrad_mean > blur.tenengrad_mean);
    evaluate(Plane(size * size, 128), SharpnessLabel::LowTexture);
    const auto invalid = SharpnessLabel::InvalidRoi;
    const Rect roi{0, 0, 3, 3};
    const auto* data = checker.data();
    CHECK(SharpnessEvaluator::evaluate_y_plane(nullptr, size, size, size, roi).label == invalid);
    CHECK(SharpnessEvaluator::evaluate_y_plane(data, size, size, size - 1, roi).label == invalid);
    CHECK(SharpnessEvaluator::evaluate_y_plane(data, 2, size, size, roi).label == invalid);
    CHECK(SharpnessEvaluator::evaluate_y_plane(data, size, 2, size, roi).label == invalid);
    for (Rect bad : {Rect{size, 0, 3, 3}, Rect{0, 0, -1, 3}, Rect{-1, 0, 3, 3}}) {
        CHECK(SharpnessEvaluator::evaluate_y_plane(data, size, size, size, bad).label == invalid);
    }
}

void sharpness_exact_cases() {
    constexpr int height = 13;
    const auto check_roi = [&](int width, int stride, Rect roi) {
        Plane pixels(stride * height, 0xff);
        std::uint32_t random = 123456;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                random = 1664525u * random + 1013904223u;
                pixels[y * stride + x] = static_cast<std::uint8_t>(random >> 24);
            }
        }
        const auto sample = [&](int x, int y) { return static_cast<int>(pixels[y * stride + x]); };
        std::int64_t sum_y = 0, sum_y2 = 0, sum_lap = 0, sum_lap2 = 0, grad_sum = 0;
        for (int y = 0; y < roi.h; ++y) {
            for (int x = 0; x < roi.w; ++x) {
                const int col = roi.x + x, row = roi.y + y;
                const int value = sample(col, row);
                sum_y += value;
                sum_y2 += value * value;
                if (x == 0 || y == 0 || x == roi.w - 1 || y == roi.h - 1) continue;
                constexpr int lap_kernel[3][3]{{0, 1, 0}, {1, -4, 1}, {0, 1, 0}};
                constexpr int sobel[3][3]{{-1, 0, 1}, {-2, 0, 2}, {-1, 0, 1}};
                int lap = 0, gx = 0, gy = 0;
                for (int dy = 0; dy < 3; ++dy) {
                    for (int dx = 0; dx < 3; ++dx) {
                        const int pixel = sample(col + dx - 1, row + dy - 1);
                        lap += pixel * lap_kernel[dy][dx];
                        gx += pixel * sobel[dy][dx];
                        gy += pixel * sobel[dx][dy];
                    }
                }
                sum_lap += lap;
                sum_lap2 += lap * lap;
                grad_sum += gx * gx + gy * gy;
            }
        }
        const auto variance = [](std::int64_t sum, std::int64_t squares, int count) {
            return static_cast<double>(count * squares - sum * sum) / (static_cast<double>(count) * count);
        };
        const int inner = (roi.w - 2) * (roi.h - 2);
        const double lap = variance(sum_lap, sum_lap2, inner);
        const double contrast = std::sqrt(variance(sum_y, sum_y2, roi.w * roi.h));
        const auto result = SharpnessEvaluator::evaluate_y_plane(pixels.data(), width, height, stride, roi);
        CHECK(result.laplacian_var == lap);
        CHECK(result.tenengrad_mean == static_cast<double>(grad_sum) / inner);
        CHECK(result.contrast_std == contrast);
        const SharpnessThresholds thresholds;
        const auto expected = contrast < thresholds.low_texture_std ? SharpnessLabel::LowTexture :
            lap < thresholds.blur_laplacian_var ? SharpnessLabel::BlurSuspect : SharpnessLabel::Sharp;
        CHECK(result.label == expected);
    };
    for (const int width : {3, 7, 15, 17, 640}) {
        check_roi(width, width, {0, 0, width, height});
        check_roi(width + 7, width + 14, {3, 2, width, height - 3});
    }
}

void afm_and_statistics() {
    std::array<double, 225> grid{};
    grid[0] = 1;
    grid[1] = 3;
    grid[15] = 5;
    grid[16] = 7;
    const auto aggregate = [&](Rect roi) {
        return SharpnessEvaluator::aggregate_afm_grid(grid, 150, 150, roi);
    };
    CHECK(aggregate({2, 2, 1, 1}) == 1);
    CHECK(aggregate({9, 8, 4, 4}) == 4.5);
    CHECK(aggregate({-2, 0, 14, 1}) == 16.0 / 12);
    CHECK(SharpnessEvaluator::aggregate_afm_grid(grid, 45, 30, {2, 0, 2, 1}) == 2);
    CHECK(!aggregate({150, 0, 1, 1}) && !aggregate({0, 0, 1, -1}));
    grid.back() = std::numeric_limits<double>::quiet_NaN();
    CHECK(!aggregate({0, 0, 1, 1}));

    const ConfusionMatrix matrix{3, 1, 2, 2};
    CHECK(matrix.balanced_accuracy() == .625 && matrix.false_reject_rate() == .25);
    const ConfusionMatrix empty{};
    CHECK(empty.balanced_accuracy() == 0 && empty.false_reject_rate() == 0);
    const ConfusionMatrix positives{1, 1, 0, 0};
    CHECK(positives.balanced_accuracy() == 0 && positives.false_reject_rate() == .5);
}
}  // namespace

int main() {
    framing();
    face_head_framing();
    one_euro_and_headroom();
    sharpness();
    sharpness_exact_cases();
    afm_and_statistics();
}
