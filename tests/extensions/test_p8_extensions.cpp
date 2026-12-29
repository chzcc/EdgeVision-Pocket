#include "eis/eis_stabilizer.hpp"
#include "focus/af_controller.hpp"
#include "interaction/gesture_record.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using namespace pocket;
constexpr std::uint64_t ms = 1'000'000;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void af_cases() {
    using namespace focus;
    for (const auto& capability : {ActuatorCapability{false, 0, 96, {}},
                                   ActuatorCapability{true, 10, 10, "invalid"},
                                   ActuatorCapability{true, 20, 10, "inverted"}}) {
        AfController blocked(capability);
        for (const auto mode : {AfMode::Off, AfMode::SingleShot, AfMode::Continuous}) {
            blocked.set_mode(mode);
            const auto command = blocked.step({1.0, 1.0, false, 0});
            check(blocked.status() == AfStatus::BlockedNoActuator &&
                  command.status == AfStatus::BlockedNoActuator && !command.move_lens,
                  "AF moved without a usable actuator");
        }
    }

    AfController controller({true, 0, 24, "simulated"});
    check(controller.status() == AfStatus::Idle && !controller.step({1.0, 1.0, false, 0}).move_lens,
          "AF moved in Off mode");
    controller.set_mode(AfMode::SingleShot);
    int position = 0;
    std::uint64_t now = 0;
    AfCommand command{};
    for (int frame = 0; frame < 25; ++frame) {
        now += 20 * ms;
        const double sharpness = 1.0 / (1.0 + 0.05 * (position - 10) * (position - 10));
        command = controller.step({sharpness, 1.0, false, now});
        if (command.move_lens) position = command.target_pos;
        check(command.target_pos >= 0 && command.target_pos <= 24, "AF-S sent a position outside the actuator range");
    }
    check(command.status == AfStatus::Locked && position == 10 && command.reversals > 0,
          "AF-S failed to resolve the fine peak");
    now += 600 * ms;
    command = controller.step({0.1, 1.0, false, now});
    check(command.status == AfStatus::Locked && !command.move_lens, "AF-S restarted without a new shot");

    controller.set_mode(AfMode::Continuous);
    for (int frame = 0; frame < 25; ++frame) {
        now += 20 * ms;
        command = controller.step({1.0, 1.0, false, now});
        if (command.status == AfStatus::Locked) break;
    }
    check(command.status == AfStatus::Locked, "AF-C did not acquire an initial lock");
    position = command.target_pos;
    command = controller.step({0.2, 1.0, false, now + 100 * ms});
    check(command.status == AfStatus::Locked && !command.move_lens, "AF-C ignored the settle hold");
    command = controller.step({0.2, 0.1, false, now + 600 * ms});
    check(command.status == AfStatus::HoldLowConfidence && !command.move_lens && command.target_pos == position,
          "AF-C moved at low confidence");
    command = controller.step({0.2, 1.0, true, now + 700 * ms});
    check(command.status == AfStatus::FrozenOcclusion && !command.move_lens && command.target_pos == position,
          "AF-C moved during occlusion");
    command = controller.step({0.85, 1.0, false, now + 800 * ms});
    check(command.status == AfStatus::Locked && !command.move_lens, "AF-C lost lock inside the hysteresis band");
    command = controller.step({0.79, 1.0, false, now + 820 * ms});
    check(command.status == AfStatus::Sweeping, "AF-C failed to restart below its unlock ratio");

    const auto bench = run_p8a_af_bench();
    check(bench.fixed_focus_blocked && bench.trials == 20 && bench.passed_trials >= 18 &&
          bench.worst_recovery_ns <= 2'000 * ms && bench.occlusion_frozen &&
          bench.positions_in_range && bench.reversals > 0, "AF-C near/far recovery failed");
    std::cout << "af_recovered=" << bench.passed_trials << '/' << bench.trials
              << " worst_recovery_ns=" << bench.worst_recovery_ns << " reversals=" << bench.reversals << '\n';
}

void eis_cases() {
    using namespace eis;
    static_assert(!EisStabilizer::feeds_back_to_gimbal);
    const auto bench = run_p8b_eis_bench();
    check(bench.rms_reduction_ratio >= 0.20 && bench.min_retain_w >= 0.85 && bench.min_retain_h >= 0.85 &&
          bench.black_border_pixels == 0 && bench.subject_motion_ignored, "EIS background bench failed");
    check(bench.avg_crop_us >= 0.0, "EIS crop timing was negative");
    std::cout << "eis_rms_reduction_ratio=" << bench.rms_reduction_ratio
              << " min_retain_w=" << bench.min_retain_w << " min_retain_h=" << bench.min_retain_h
              << " black_border_pixels=" << bench.black_border_pixels << " avg_cpu_us=" << bench.avg_cpu_us
              << " avg_crop_us=" << bench.avg_crop_us << '\n';

    EisStabilizer stabilizer({1.0, 0.15, 16});
    for (const int width : {1, 13, 640, 641}) {
        for (const int height : {1, 14, 359, 360}) {
            for (const double dx : {1e100, -1e100, std::numeric_limits<double>::infinity()}) {
                const auto win = stabilizer.update({dx, -dx, true}, width, height);
                check(win.w > 0 && win.h > 0 && win.x >= 0 && win.y >= 0 &&
                      win.x <= width - win.w && win.y <= height - win.h &&
                      win.retain_w_ratio >= 0.85 && win.retain_h_ratio >= 0.85 &&
                      win.black_border_pixels == 0, "EIS crop escaped the source or retention bound");
            }
        }
    }
    EisStabilizer pan;
    for (int frame = 0; frame < 120; ++frame) pan.update({1, 0, true}, 640, 360);
    const auto before = pan.update({1, 0, true}, 640, 360);
    const auto after = pan.update({1, 0, true}, 640, 360);
    check(before.x == after.x && before.y == after.y, "EIS crop kept chasing constant pan");

    constexpr int width = 4, height = 3, stride = 6;
    std::array<std::uint8_t, stride * height> plane{
        1, 2, 3, 4, 0, 0, 5, 6, 7, 8, 0, 0, 9, 10, 11, 12, 0, 0,
    };
    std::array<std::uint8_t, width * height> resized{};
    const EisCropWindow win{1, 1, 2, 2};
    check(stabilizer.crop_and_resize_y_plane(plane.data(), width, height, stride, win, resized.data()) &&
          resized == std::array<std::uint8_t, width * height>{6, 6, 7, 7, 10, 10, 11, 11, 10, 10, 11, 11},
          "EIS nearest-neighbor resize did not honor the crop and input stride");
    for (const EisCropWindow invalid : {EisCropWindow{-1, 1, 2, 2}, EisCropWindow{3, 0, 2, 2},
                                        EisCropWindow{0, 2, 1, 2}, EisCropWindow{0, 0, 0, 1},
                                        EisCropWindow{std::numeric_limits<int>::max(), 0, 1, 1}}) {
        check(!stabilizer.crop_and_resize_y_plane(plane.data(), width, height, stride, invalid, resized.data()),
              "EIS accepted an out-of-bounds crop");
    }
    check(!stabilizer.crop_and_resize_y_plane(nullptr, width, height, stride, win, resized.data()) &&
          !stabilizer.crop_and_resize_y_plane(plane.data(), width, height, stride, win, nullptr) &&
          !stabilizer.crop_and_resize_y_plane(plane.data(), width, height, stride, win, plane.data()) &&
          !stabilizer.crop_and_resize_y_plane(plane.data(), width, height, width - 1, win, resized.data()),
          "EIS accepted an invalid resize layout");

    constexpr int side = 64;
    std::array<std::uint8_t, side * side> textured{};
    for (int i = 0; i < side * side; ++i) textured[i] = static_cast<std::uint8_t>(i * 123 + i / 11);
    check(!stabilizer.estimate_background_shift(nullptr, textured.data(), side, side, side).valid &&
          !stabilizer.estimate_background_shift(textured.data(), textured.data(), side, side, side - 1).valid &&
          !stabilizer.estimate_background_shift(textured.data(), textured.data(), side, side, side,
                                                 quality::Rect{0, 0, side, side}).valid,
          "EIS used an invalid or fully excluded frame");
    constexpr quality::Rect top_band{0, 0, side, side / 4};
    std::array<std::uint8_t, side * side> foreground_only{};
    for (int i = 0; i < side * top_band.h; ++i) foreground_only[i] = textured[i];
    check(stabilizer.estimate_background_shift(foreground_only.data(), foreground_only.data(), side, side, side).valid &&
          !stabilizer.estimate_background_shift(foreground_only.data(), foreground_only.data(), side, side, side,
                                                top_band).valid,
          "EIS used foreground texture inside the exclusion");
}

void eis_nv12_cases() {
    const eis::EisStabilizer stabilizer;
    constexpr int width = 4, height = 4;
    constexpr int bytes = width * height * 3 / 2;
    const std::array<std::uint8_t, bytes> input{
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
        31, 101, 32, 102, 33, 103, 34, 104,
    };
    std::array<std::uint8_t, bytes> resized{};
    const eis::EisCropWindow win{2, 2, 2, 2};
    check(stabilizer.crop_and_resize_nv12(input.data(), width, height, win, resized.data()) &&
          resized == std::array<std::uint8_t, bytes>{11, 11, 12, 12, 11, 11, 12, 12, 15, 15, 16, 16, 15, 15, 16, 16,
                                                      34, 104, 34, 104, 34, 104, 34, 104},
          "NV12 crop changed Y or UV bytes or left a black border");
    check(stabilizer.crop_and_resize_nv12(input.data(), width, height, {1, 1, 3, 3}, resized.data()) &&
          resized == std::array<std::uint8_t, bytes>{6, 7, 7, 8, 10, 11, 11, 12, 10, 11, 11, 12, 14, 15, 15, 16,
                                                      31, 101, 32, 102, 33, 103, 34, 104},
          "odd NV12 crop origin did not use the matching chroma cells");
    std::array<std::uint8_t, 2 * bytes> buffer{};
    auto* base = buffer.data();
    check(stabilizer.crop_and_resize_nv12(base, width, height, win, base + bytes),
          "NV12 rejected adjacent buffers");
    check(!stabilizer.crop_and_resize_nv12(base, width, height, win, base) &&
          !stabilizer.crop_and_resize_nv12(base, width, height, win, base + bytes - 1) &&
          !stabilizer.crop_and_resize_nv12(base + 1, width, height, win, base),
          "NV12 accepted overlapping buffers");
    const eis::EisCropWindow even_crop{0, 0, 2, 2};
    check(!stabilizer.crop_and_resize_nv12(input.data(), 3, height, even_crop, resized.data()) &&
          !stabilizer.crop_and_resize_nv12(input.data(), width, 3, even_crop, resized.data()) &&
          !stabilizer.crop_and_resize_nv12(input.data(), width, height, {3, 0, 2, 2}, resized.data()) &&
          !stabilizer.crop_and_resize_nv12(nullptr, width, height, win, resized.data()) &&
          !stabilizer.crop_and_resize_nv12(input.data(), width, height, win, nullptr),
          "NV12 accepted an invalid layout");
}

void eis_edge_and_resize_parity() {
    const eis::EisStabilizer stabilizer({0.075, 0.15, 12});
    constexpr int side = 24;
    std::vector<std::uint8_t> prev(side * side), curr(side * side);
    std::uint32_t state = 123;
    for (auto& pixel : prev) {
        state = 1664525u * state + 1013904223u;
        pixel = static_cast<std::uint8_t>(state >> 24);
    }
    for (int y = 1; y < side; ++y) {
        for (int x = 1; x < side; ++x) curr[y * side + x] = prev[(y - 1) * side + x - 1];
    }
    // Leave only the rightmost anchors. Their matching centers reach x = width - 3
    // and the bottom match's last patch row reaches the end of the allocated plane.
    const auto shift = stabilizer.estimate_background_shift(prev.data(), curr.data(), side, side, side,
                                                             quality::Rect{0, 0, 16, side});
    check(shift.valid && shift.dx_px == 1 && shift.dy_px == 1, "EIS lost a right-edge match");

    const auto reference_resize = [](const std::uint8_t* input, int width, int height, int stride,
                                     const eis::EisCropWindow& crop, int sample_bytes, std::uint8_t* output) {
        const int cols = width / sample_bytes;
        const int rows = height / sample_bytes;
        for (int y = 0; y < rows; ++y) {
            const int sy = (crop.y + (2 * y + 1) * crop.h / (2 * rows)) / sample_bytes;
            for (int x = 0; x < cols; ++x) {
                const int sx = (crop.x + (2 * x + 1) * crop.w / (2 * cols)) / sample_bytes;
                for (int byte = 0; byte < sample_bytes; ++byte) {
                    output[y * width + x * sample_bytes + byte] = input[sy * stride + sx * sample_bytes + byte];
                }
            }
        }
    };
    constexpr int y_width = 13, y_height = 9, y_stride = 17;
    const eis::EisCropWindow odd_y_crop{1, 1, 11, 7};
    std::vector<std::uint8_t> resized(y_width * y_height), expected(resized.size());
    reference_resize(prev.data(), y_width, y_height, y_stride, odd_y_crop, 1, expected.data());
    check(stabilizer.crop_and_resize_y_plane(prev.data(), y_width, y_height, y_stride, odd_y_crop, resized.data()) &&
          resized == expected, "unrolled odd-sized Y resize differs from the reference");

    constexpr int nv_width = 18, nv_height = 10, luma_bytes = nv_width * nv_height;
    const eis::EisCropWindow odd_nv12_crop{3, 1, 13, 7};
    resized.resize(luma_bytes * 3 / 2);
    expected.resize(resized.size());
    reference_resize(prev.data(), nv_width, nv_height, nv_width, odd_nv12_crop, 1, expected.data());
    reference_resize(prev.data() + luma_bytes, nv_width, nv_height, nv_width, odd_nv12_crop, 2,
                     expected.data() + luma_bytes);
    check(stabilizer.crop_and_resize_nv12(prev.data(), nv_width, nv_height, odd_nv12_crop, resized.data()) &&
          resized == expected, "unrolled NV12 resize differs from the reference");
}

void gesture_cases() {
    using namespace interaction;
    static_assert(!SelfieSelector::authorizes_gimbal_motion);
    static_assert(!GestureRecordController::authorizes_gimbal_motion);
    const tracking::TrackedObject first{1, 0, 0.9f, 240, 70, 300, 290, 10, 10};
    const tracking::TrackedObject second{2, 0, 0.9f, 340, 70, 400, 290, 10, 10};
    const tracking::TrackedObject edge{3, 0, 0.9f, 8, 70, 90, 290, 10, 10};
    const std::vector<tracking::TrackedObject> one{first, edge}, two{first, second};
    SelfieSelector selfie({3, 0.50});
    for (int frame = 0; frame < 5; ++frame) {
        check(!selfie.update(one, 640, 360), "selfie selector was enabled by default");
    }
    selfie.set_enabled(true);
    check(!selfie.update(one, 640, 360) && !selfie.update(one, 640, 360) &&
          selfie.update(one, 640, 360) == first.track_id, "selfie selector did not wait for a stable central person");
    check(!selfie.update(two, 640, 360), "selfie selector accepted a crowded frame");
    check(!selfie.update(one, 640, 360), "selfie selector kept its frame count across ambiguity");
    check(!selfie.update({}, 640, 360) && !selfie.update(one, 640, 360),
          "selfie selector kept its frame count after losing the target");
    check(!selfie.update({second}, 640, 360), "selfie selector carried stability across an ID change");
    selfie.set_enabled(false);
    selfie.set_enabled(true);
    check(!selfie.update(one, 640, 360), "re-enabling selfie selector restored a stale candidate");

    GestureRecordController gestures;
    const auto update = [&](GestureType type, std::uint64_t time_ms, bool crowded = false) {
        const auto decision = gestures.update(type, crowded, time_ms * ms);
        check(!decision.motion_authorized, "gesture authorized gimbal motion");
        return decision;
    };
    check(update(GestureType::OpenPalmStart, 0).cue == GestureCue::ConfirmingStart &&
          !update(GestureType::OpenPalmStart, 200).toggle_recording &&
          !update(GestureType::OpenPalmStart, 400).toggle_recording &&
          !update(GestureType::OpenPalmStart, 599).toggle_recording, "gesture started before dwell");
    check(update(GestureType::OpenPalmStart, 600, true).cue == GestureCue::RejectedAmbiguous,
          "multiple people were not rejected immediately");
    check(!update(GestureType::OpenPalmStart, 601).toggle_recording &&
          !update(GestureType::OpenPalmStart, 801).toggle_recording &&
          !update(GestureType::OpenPalmStart, 1'001).toggle_recording &&
          !update(GestureType::OpenPalmStart, 1'200).toggle_recording,
          "gesture confirmation survived ambiguity");
    const auto start = update(GestureType::OpenPalmStart, 1'201);
    check(start.toggle_recording && start.recording_active && start.cue == GestureCue::Recording,
          "start gesture did not toggle at the dwell threshold");
    check(update(GestureType::ClosedFistStop, 2'700).cue == GestureCue::Cooldown &&
          update(GestureType::ClosedFistStop, 2'701).cue == GestureCue::ConfirmingStop &&
          !update(GestureType::ClosedFistStop, 2'901).toggle_recording &&
          !update(GestureType::ClosedFistStop, 3'101).toggle_recording &&
          !update(GestureType::ClosedFistStop, 3'300).toggle_recording,
          "stop confirmation ignored the cooldown or dwell boundary");
    const auto stop = update(GestureType::ClosedFistStop, 3'301);
    check(stop.toggle_recording && !stop.recording_active, "stop gesture did not turn off recording");
    // Gap > max_gap_ns (250 ms) must reset confirmation instead of triggering off two stale frames.
    check(update(GestureType::OpenPalmStart, 4'801).cue == GestureCue::ConfirmingStart &&
          !update(GestureType::OpenPalmStart, 5'401).toggle_recording,
          "gesture triggered across a large observation gap");
    check(!gestures.cancel(5'401).toggle_recording &&
          !update(GestureType::OpenPalmStart, 5'402).toggle_recording &&
          !update(GestureType::OpenPalmStart, 5'602).toggle_recording &&
          !update(GestureType::OpenPalmStart, 5'802).toggle_recording &&
          !update(GestureType::OpenPalmStart, 6'001).toggle_recording,
          "cancel did not clear pending confirmation");
    check(update(GestureType::OpenPalmStart, 6'002).recording_active, "fresh dwell did not start recording");
    const auto canceled = gestures.cancel(6'002);
    check(canceled.toggle_recording && !canceled.recording_active && !canceled.motion_authorized &&
          canceled.cue == GestureCue::Idle, "cancel did not immediately stop recording");
    check(!gestures.cancel(6'003).toggle_recording, "cancel was not idempotent");

    const auto bench = run_p8c_gesture_bench();
    check(bench.start_trials == 20 && bench.starts >= 18 && bench.stop_trials == 20 && bench.stops >= 18 &&
          bench.negative_stream_seconds == 1'800 && bench.false_triggers == 0 && bench.ambiguity_trials == 10 &&
          bench.unauthorized_selections == 0 && !bench.motion_authorized, "gesture acceptance bench failed");
    std::cout << "gesture_starts=" << bench.starts << '/' << bench.start_trials << " stops=" << bench.stops
              << '/' << bench.stop_trials << " false_triggers=" << bench.false_triggers
              << " unauthorized_selections=" << bench.unauthorized_selections << '\n';
}

}  // namespace

int main() {
    try {
        af_cases();
        eis_cases();
        eis_nv12_cases();
        eis_edge_and_resize_parity();
        gesture_cases();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
