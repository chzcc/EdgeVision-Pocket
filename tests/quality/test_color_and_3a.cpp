#include "media/isp_controller.hpp"
#include "quality/color_pipeline.hpp"
#include "quality/iq_evaluator.hpp"
#include "quality/isp_3a.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string_view>
#include <vector>

namespace {
using namespace pocket::quality;
using namespace pocket::media;

#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    std::exit(EXIT_FAILURE); \
} } while (false)

constexpr ColorSpec limited{ColorMatrix::Bt601, ColorRange::Limited};
constexpr ColorSpec full{ColorMatrix::Bt601, ColorRange::Full};

void range_and_planes() {
    const ColorPipeline expand({ColorProfile::Standard, limited, full});
    const ColorPipeline compress({ColorProfile::Standard, full, limited});
    CHECK(expand.range_applied() && compress.range_applied() && !expand.is_identity());
    const std::array<std::uint8_t, 4> y{16, 235, 16, 235};
    const std::array<std::uint8_t, 4> uv{128, 128, 16, 240};
    std::array<std::uint8_t, 12> row{};
    expand.grade_scanline_ycbcr(y.data(), uv.data(), 4, row.data());
    CHECK(row[0] == 0 && row[3] == 255 && row[1] == 128 && row[2] == 128);
    CHECK(row[7] == 1 && row[8] == 255);
    const std::array<std::uint8_t, 4> full_y{row[0], row[3], row[6], row[9]};
    const std::array<std::uint8_t, 4> full_uv{row[1], row[2], row[7], row[8]};
    compress.grade_scanline_ycbcr(full_y.data(), full_uv.data(), 4, row.data());
    CHECK(row[0] == 16 && row[3] == 235 && row[1] == 128 && row[2] == 128);
    CHECK(row[7] == 16 && row[8] == 240);

    // Cover every code in both directions, with NEON blocks, a scalar tail and distinct strides.
    constexpr int width = 258, src_stride = 264, dst_stride = 270;
    std::array<std::uint8_t, src_stride * 2> src_y{};
    std::array<std::uint8_t, src_stride> src_uv{};
    for (int x = 0; x < width; ++x) {
        src_y[x] = src_y[src_stride + x] = src_uv[x] = static_cast<std::uint8_t>(x);
    }
    for (const auto* pipeline : {&expand, &compress}) {
        const bool expanding = pipeline == &expand;
        std::array<std::uint8_t, dst_stride * 2> dst_y{};
        std::array<std::uint8_t, dst_stride> dst_uv{};
        std::array<std::uint8_t, width * 3> scanline{};
        dst_uv.fill(77);
        dst_y.fill(77);
        pipeline->grade_scanline_ycbcr(src_y.data(), src_uv.data(), width, scanline.data());
        pipeline->grade_nv12_planes(src_y.data(), src_uv.data(), width, 2, src_stride,
                                    dst_y.data(), dst_uv.data(), dst_stride);
        for (int x = 0; x < width; ++x) {
            const double level = expanding ? (src_y[x] - 16) * 255.0 / 219 : src_y[x] * 219.0 / 255 + 16;
            const double chroma = expanding ? (src_uv[x] - 128) * 255.0 / 224 + 128
                                            : (src_uv[x] - 128) * 224.0 / 255 + 128;
            CHECK(dst_y[x] == std::clamp(std::lround(level), expanding ? 0L : 16L, expanding ? 255L : 235L));
            CHECK(dst_uv[x] == std::clamp(std::lround(chroma), expanding ? 0L : 16L, expanding ? 255L : 240L));
            CHECK(dst_y[x] == scanline[3 * x] && dst_y[dst_stride + x] == dst_y[x]);
            CHECK(dst_uv[x] == scanline[3 * (x & ~1) + 1 + (x & 1)]);
        }
        CHECK(dst_y[width] == 77 && dst_uv[width] == 77);
    }
}

void matrix_profiles_and_coring() {
    const ColorSpec hd{ColorMatrix::Bt709, ColorRange::Full};
    const ColorPipeline to_hd({ColorProfile::Standard, full, hd});
    const ColorPipeline to_sd({ColorProfile::Standard, hd, full});
    const std::array<std::uint8_t, 4> y{48, 85, 130, 215};
    const std::array<std::uint8_t, 4> uv{108, 151, 160, 97};
    std::array<std::uint8_t, 12> raw{}, graded{}, restored{};
    const ColorPipeline identity({ColorProfile::Standard, full, full});
    CHECK(identity.is_identity());
    identity.grade_scanline_ycbcr(y.data(), uv.data(), 4, raw.data());
    const ColorPipeline unknown({ColorProfile::Standard, {ColorMatrix::Bt601, ColorRange::Unknown}, full});
    CHECK(unknown.is_identity() && !unknown.range_applied());
    unknown.grade_scanline_ycbcr(y.data(), uv.data(), 4, restored.data());
    CHECK(restored == raw);
    const ColorPipeline unknown_output({ColorProfile::Standard, limited, {}});
    CHECK(unknown_output.is_identity() && !unknown_output.range_applied());
    to_hd.grade_scanline_ycbcr(y.data(), uv.data(), 4, graded.data());
    CHECK(graded[0] == 45 && graded[1] == 110 && graded[2] == 150);
    const std::array<std::uint8_t, 4> converted_y{graded[0], graded[3], graded[6], graded[9]};
    const std::array<std::uint8_t, 4> converted_uv{graded[1], graded[2], graded[7], graded[8]};
    to_sd.grade_scanline_ycbcr(converted_y.data(), converted_uv.data(), 4, restored.data());
    for (std::size_t i = 0; i < raw.size(); ++i) CHECK(std::abs(restored[i] - raw[i]) <= 1);

    for (const auto profile : {ColorProfile::Flat, ColorProfile::CinemaWarm, ColorProfile::Portrait}) {
        CHECK(parse_color_profile(color_profile_name(profile)) == profile);
        const ColorPipeline pipeline({profile, full, full});
        CHECK(!pipeline.is_identity());
        pipeline.grade_scanline_ycbcr(y.data(), uv.data(), 4, graded.data());
        CHECK(graded != raw);
        pipeline.grade_scanline_ycbcr(y.data(), uv.data(), 4, restored.data(), 1);
        CHECK(std::equal(raw.begin(), raw.begin() + 3, restored.begin()));
        CHECK(std::equal(graded.begin() + 3, graded.end(), restored.begin() + 3));
    }
    // Check odd-width and NEON-boundary split_x handling without over-reading past width.
    for (const int w : {15, 16, 17, 31, 32, 33}) {
        std::vector<std::uint8_t> sy(w, 128), suv(w + 1, 140);
        std::vector<std::uint8_t> sraw(w * 3), sgraded(w * 3), ssplit(w * 3);
        const ColorPipeline cinema({ColorProfile::CinemaWarm, full, full});
        identity.grade_scanline_ycbcr(sy.data(), suv.data(), w, sraw.data());
        cinema.grade_scanline_ycbcr(sy.data(), suv.data(), w, sgraded.data());
        const int split = w / 2;
        cinema.grade_scanline_ycbcr(sy.data(), suv.data(), w, ssplit.data(), split);
        CHECK(std::equal(sraw.begin(), sraw.begin() + split * 3, ssplit.begin()));
        CHECK(std::equal(sgraded.begin() + split * 3, sgraded.end(), ssplit.begin() + split * 3));
    }
    CHECK(!parse_color_profile("dlog") && !parse_color_range_mode("bt709"));
    CHECK(parse_color_range_mode(color_range_mode_name(ColorRangeMode::Auto)) == ColorRangeMode::Auto);

    ColorConfig config;
    config.sharpen_amount = 1;
    const ColorPipeline sharper(config);
    std::array<std::uint8_t, 24> patch{}, out{};
    std::fill_n(patch.begin(), 16, 100);
    std::fill(patch.begin() + 16, patch.end(), 128);
    patch[5] = 103;
    patch[9] = 97;
    sharper.grade_nv12_planes(patch.data(), patch.data() + 16, 4, 4, 4, out.data(), out.data() + 16, 4);
    CHECK(out == patch);
    patch[5] = 180;
    sharper.grade_nv12_planes(patch.data(), patch.data() + 16, 4, 4, 4, out.data(), out.data() + 16, 4);
    CHECK(out[5] > patch[5] && out[0] == patch[0] && out[17] == 128);
    identity.grade_nv12_planes(patch.data(), patch.data() + 16, 4, 4, 4, out.data(), out.data() + 16, 4);
    CHECK(out == patch);
}

void advisor() {
    constexpr int width = 32, height = 24, stride = 36;
    constexpr std::size_t y_size = stride * height;
    std::array<std::uint8_t, y_size * 3 / 2> nv12{};
    nv12.fill(128);
    for (int y = 0; y < height; ++y) {
        std::fill_n(nv12.begin() + y * stride, width, 168);
        for (int x = 10; x < 22 && y >= 6 && y < 18; ++x) nv12[y * stride + x] = 52;
    }
    const Rect face{10, 6, 12, 12};
    const auto face_frame = nv12;
    Isp3AEngine engine;
    const auto with_face = engine.analyze(nv12.data(), width, height, stride, face, 0, full);
    CHECK(with_face.has_face_roi && with_face.face_luma < with_face.luma_p50 && with_face.ae_ev_bias > 0);
    engine.reset();
    const auto global = engine.analyze(nv12.data(), width, height, stride, face, 0, full, false);
    CHECK(global.has_face_roi && global.ae_ev_bias < with_face.ae_ev_bias && nv12 == face_frame);
    for (int y = 0; y < 4; ++y) std::fill_n(nv12.begin() + y * stride, width, 255);
    engine.reset();
    const auto clipped = engine.analyze(nv12.data(), width, height, stride, face, 0, full);
    CHECK(clipped.highlight_clip_pct > 3 && clipped.ae_ev_bias < 0);

    nv12 = face_frame;
    for (const int hz : {50, 60}) {
        Isp3AConfig config;
        config.flicker_hz = hz;
        engine.set_config(config);
        engine.reset();
        Isp3AMetrics metrics;
        for (int i = 0; i < 100; ++i) metrics = engine.analyze(nv12.data(), width, height, stride, face, 0, full);
        const float period = 500.0f / hz;
        CHECK(metrics.ae_shutter_ms > period && metrics.ae_shutter_ms <= config.max_shutter_ms);
        CHECK(std::abs(metrics.ae_shutter_ms / period - std::round(metrics.ae_shutter_ms / period)) < 1e-5f);
        const auto moving = engine.analyze(nv12.data(), width, height, stride, face, 80, full);
        CHECK(moving.ae_shutter_ms <= config.motion_shutter_cap_ms && moving.ae_gain > 1);
    }
    std::fill_n(nv12.begin(), y_size, 117);
    engine.set_config({});
    engine.reset();
    for (int i = 0; i < 100; ++i) {
        const auto steady = engine.analyze(nv12.data(), width, height, stride, std::nullopt, 0, full);
        CHECK(steady.ae_ev_bias == 0 && steady.ae_shutter_ms == 10 && steady.ae_gain == 1);
    }

    for (int y = 0; y < height / 2; ++y) {
        for (int x = 0; x < width; x += 2) {
            const auto p = y_size + y * stride + x;
            nv12[p] = x < width / 2 ? 108 : 139;
            nv12[p + 1] = x < width / 2 ? 153 : 122;
        }
    }
    const auto wb = engine.analyze(nv12.data(), width, height, stride, Rect{-11, -11, 16, 16}, 0, full);
    CHECK(wb.has_face_roi && wb.wb_neutral_samples == 96 && wb.wb_cb_err == 11 && wb.wb_cr_err == -6);
    CHECK(std::string_view(wb.wb_cast) == "cool" && wb.awb_b_gain < 1 && wb.awb_r_gain > 1);
    CHECK(engine.analyze(nv12.data(), 31, 23, stride, Rect{1, 2, std::numeric_limits<int>::max(), 8},
                         0, full).has_face_roi);
    CHECK(!engine.analyze(nv12.data(), width, height, width - 1, face, 0, full).has_face_roi);
}

void timed_advisor() {
    constexpr int width = 16, height = 16, y_size = width * height;
    constexpr std::uint64_t second = 1'000'000'000;
    std::array<std::uint8_t, y_size * 3 / 2> frame{};
    const auto load = [&](std::uint8_t y, std::uint8_t cb, std::uint8_t cr) {
        std::fill_n(frame.begin(), y_size, y);
        for (std::size_t i = y_size; i < frame.size(); i += 2) {
            frame[i] = cb;
            frame[i + 1] = cr;
        }
    };
    Isp3AEngine engine;
    const auto analyze = [&](std::uint64_t now, float motion = 0) {
        return engine.analyze_timed(frame.data(), width, height, width, now, std::nullopt, motion, full);
    };
    std::array<Isp3AMetrics, 3> at_two_seconds{};
    std::array<double, 3> ev_settle_s{}, wb_settle_s{};
    std::size_t rate_index = 0;
    for (const unsigned hz : {4, 10, 30}) {
        engine.reset();
        load(117, 128, 128);
        analyze(second);
        load(65, 137, 120);
        for (unsigned sample = 1; sample <= 16 * hz; ++sample) {
            const auto state = analyze(second + sample * second / hz);
            const double elapsed_s = double(sample) / hz;
            if (sample == 2 * hz) at_two_seconds[rate_index] = state;
            if (!ev_settle_s[rate_index] && state.ae_ev_bias >= 0.9f * std::log2(32.0f))
                ev_settle_s[rate_index] = elapsed_s;
            if (!wb_settle_s[rate_index] && 1 - state.awb_b_gain >= 0.9f * 9 / 128)
                wb_settle_s[rate_index] = elapsed_s;
        }
        ++rate_index;
    }
    const auto& reference = at_two_seconds.back();
    CHECK(reference.ae_ev_bias > 0.2f && reference.awb_b_gain < 0.95f);
    for (const auto& result : at_two_seconds) {
        CHECK(std::abs(result.ae_ev_bias - reference.ae_ev_bias) < reference.ae_ev_bias * 0.10f);
        CHECK(std::abs(result.awb_b_gain - reference.awb_b_gain) < (1 - reference.awb_b_gain) * 0.10f);
        CHECK(std::abs(result.awb_r_gain - reference.awb_r_gain) < (reference.awb_r_gain - 1) * 0.10f);
    }
    for (const auto& times : {ev_settle_s, wb_settle_s}) {
        CHECK(times.back() > 0);
        for (double elapsed : times) CHECK(std::abs(elapsed - times.back()) <= times.back() * 0.10);
    }

    engine.reset();
    for (unsigned i = 0; i < 80; ++i) {
        load(117, 128, i % 2 == 0 ? 132 : 124);
        CHECK(std::string_view(analyze(second + i * (second / 30)).wb_cast) == "neutral");
    }
    load(117, 128, 133);
    CHECK(std::string_view(analyze(4 * second).wb_cast) == "warm");
    load(117, 128, 131);
    CHECK(std::string_view(analyze(5 * second).wb_cast) == "warm");
    load(117, 128, 130);
    CHECK(std::string_view(analyze(6 * second).wb_cast) == "neutral");

    Isp3AConfig config;
    config.min_neutral_samples = 65;
    engine.set_config(config);
    engine.reset();
    load(117, 137, 120);
    const auto under_sampled = analyze(second);
    CHECK(under_sampled.wb_neutral_samples == 64 && under_sampled.awb_b_gain == 1);
    CHECK(std::string_view(under_sampled.wb_cast) == "neutral");
    engine.set_config({});
    load(220, 137, 120);
    CHECK(std::abs(analyze(2 * second).awb_b_gain - (1 - 9 / 128.0f)) < 1e-6f);

    config = {};
    config.flicker_hz = 0;
    engine.set_config(config);
    engine.reset();
    load(48, 128, 128);
    analyze(second);
    CHECK(analyze(20 * second).ae_shutter_ms > 10);
    CHECK(analyze(21 * second, 80).ae_shutter_ms <= 10);
    CHECK(analyze(22 * second, 70).ae_shutter_ms <= 10);
    CHECK(analyze(23 * second, 63).ae_shutter_ms > 10);
}

void hardware_histogram() {
    constexpr int width = 8, height = 8;
    std::array<std::uint8_t, width * height * 3 / 2> frame{};
    frame.fill(128);
    const ColorSpec spec{ColorMatrix::Bt601, ColorRange::Full};
    Isp3AEngine software, empty, hardware;
    std::array<std::uint32_t, 256> histogram{};
    const auto expected = software.analyze(frame.data(), width, height, width, {}, 0, spec);
    const auto fallback = empty.analyze_with_hw_hist(frame.data(), width, height, width, {}, 0, spec, &histogram);
    CHECK(fallback.histogram == expected.histogram && fallback.luma_p50 == expected.luma_p50);
    histogram[0] = std::numeric_limits<std::uint32_t>::max();
    histogram[255] = histogram[0];
    const auto result = hardware.analyze_with_hw_hist(frame.data(), width, height, width, {}, 0, spec, &histogram);
    CHECK(result.histogram == histogram && result.luma_p10 == 0 && result.luma_p50 == 0 && result.luma_p90 == 1);
    CHECK(result.highlight_clip_pct == 50 && result.shadow_clip_pct == 50);
    CHECK(result.grid_luma == expected.grid_luma && result.wb_neutral_samples == expected.wb_neutral_samples);
}

void iq() {
    // Sharma, Wu and Dalal (2005), supplementary CIEDE2000 test data.
    struct Pair { Lab reference, sample; double distance; };
    const std::array<Pair, 8> pairs{{
        {{50, 2.6772, -79.7751}, {50, 0, -82.7485}, 2.0425},
        {{50, 3.1571, -77.2803}, {50, 0, -82.7485}, 2.8615},
        {{50, 2.8361, -74.0200}, {50, 0, -82.7485}, 3.4412},
        {{50, -1.3802, -84.2814}, {50, 0, -82.7485}, 1.0000},
        {{50, -1.1848, -84.8006}, {50, 0, -82.7485}, 1.0000},
        {{50, -0.9009, -85.5211}, {50, 0, -82.7485}, 1.0000},
        {{50, 2.4900, -0.0010}, {50, -2.4900, 0.0010}, 7.1792},
        {{50, 2.4900, -0.0010}, {50, -2.4900, 0.0011}, 7.2195},
    }};
    for (const auto& pair : pairs) {
        CHECK(std::abs(delta_e_2000(pair.reference, pair.sample) - pair.distance) < 1e-4);
        CHECK(std::abs(delta_e_2000(pair.sample, pair.reference) - pair.distance) < 1e-4);
    }
    CHECK(std::abs(srgb_to_lab({255, 0, 0}).l - 53.2408) < 1e-4);
    const auto gamma = evaluate_grayscale({0, 0.0625, 0.25, 0.5625, 1});
    CHECK(gamma.valid && gamma.monotonic && std::abs(gamma.gamma - 2) < 1e-9 && gamma.rms_error < 1e-9);
    CHECK(!evaluate_grayscale({0, 0.42, 0.30, 1}).monotonic);
    const auto patches = evaluate_color_patches({{100, 100, 100}}, {{100, 100, 100}}, {2});
    CHECK(patches.valid && patches.mean_delta_e == 0 && patches.mean_delta_c == 0);
    CHECK(std::abs(patches.mean_snr_db - 20 * std::log10(50.0)) < 1e-9);
    const auto cast = evaluate_color_patches({{100, 100, 100}, {20, 60, 100}},
                                             {{110, 100, 90}, {40, 60, 100}});
    CHECK(cast.valid && cast.mean_delta_c > 0 && cast.max_delta_e >= cast.mean_delta_e);
    CHECK(!evaluate_color_patches({{100, 100, 100}}, {}).valid);
}

class Backend : public IspHardwareBackend {
public:
    IspCapabilities discover() override {
        return {true, false, {{IspParam::Contrast, {0, 2, true}}, {IspParam::Saturation, {0, 2, true}},
                              {IspParam::Sharpness, {0, 1, false}}}};
    }
    bool read(IspParam, double& out) override { out = value; return true; }
    bool write(IspParam, double requested) override {
        ++writes;
        if (rollback_fails && requested == 1) return false;
        value = mismatch && requested != 1 ? requested - 0.1 : requested;
        return !write_fails || requested == 1;
    }
    double value = 1;
    unsigned writes = 0;
    bool mismatch = false;
    bool rollback_fails = false;
    bool write_fails = false;
};

void controller() {
    Backend backend;
    IspController controller(backend, {IspParam::Contrast, IspParam::Sharpness});
    CHECK(!controller.enable_writes(true));
    CHECK(controller.snapshot_baseline() && controller.capabilities().read_stats);
    CHECK(!controller.apply(IspParam::Contrast, 1.5).ok && backend.writes == 0);
    CHECK(controller.enable_writes(true));
    CHECK(!controller.apply(IspParam::Saturation, 1.5).ok);
    CHECK(!controller.apply(IspParam::Sharpness, 0.5).ok && backend.writes == 0);
    const auto clamped = controller.apply(IspParam::Contrast, 5);
    CHECK(clamped.ok && clamped.readback == 2 && backend.value == 2);
    CHECK(controller.restore_all_baseline() && backend.value == 1 && backend.writes == 2);
    CHECK(controller.enable_writes(true));
    backend.mismatch = true;
    const auto mismatch = controller.apply(IspParam::Contrast, 1.5);
    CHECK(!mismatch.ok && mismatch.rolled_back && !mismatch.locked_out && backend.value == 1);
    backend.write_fails = true;
    const auto write_failure = controller.apply(IspParam::Contrast, 1.5);
    CHECK(!write_failure.ok && write_failure.rolled_back && backend.value == 1);
    backend.rollback_fails = true;
    const auto failure = controller.apply(IspParam::Contrast, 1.5);
    CHECK(!failure.ok && !failure.rolled_back && failure.locked_out);
    const auto writes = backend.writes;
    CHECK(!controller.enable_writes(true) && !controller.snapshot_baseline() && !controller.restore_all_baseline());
    CHECK(controller.apply(IspParam::Contrast, 1).locked_out && backend.writes == writes);
}

}  // namespace

int main() {
    range_and_planes();
    matrix_profiles_and_coring();
    advisor();
    timed_advisor();
    hardware_histogram();
    iq();
    controller();
}
