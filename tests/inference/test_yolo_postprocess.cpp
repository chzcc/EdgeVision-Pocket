#include "inference/yolo_postprocess.hpp"
#include "tracking/byte_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {
using namespace pocket::inference;

void expect(bool passed, const char* message) {
    if (passed) return;
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
}

struct Fixture {
    std::array<std::vector<float>, 6> buffers;
    std::array<YoloTensorView, 6> views;

    Fixture() {
        for (std::size_t index = 0; index < views.size(); ++index) {
            const auto& shape = yolo_output_shapes[index];
            auto& buffer = buffers[index];
            buffer.resize(shape[1] * shape[2] * shape[3], index % 2 == 0 ? -10.0f : 0.0f);
            views[index] = {buffer.data(), buffer.size(), shape};
        }
    }

    void candidate(int level, int x, int y, float logit, int distance_bin, bool other_class = false) {
        const auto& shape = yolo_output_shapes[level * 2];
        const int cell = y * shape[2] + x;
        auto* classes = buffers[level * 2].data() + cell * shape[3];
        classes[0] = logit;
        if (other_class) classes[1] = logit + 1;
        auto* bins = buffers[level * 2 + 1].data() + cell * 64;
        for (int side = 0; side < 4; ++side) bins[side * 16 + distance_bin] = 30;
    }
};

void check_letterbox() {
    constexpr std::size_t stride = 672;
    constexpr std::size_t y_end = yolo_side * yolo_side;
    std::vector<std::uint8_t> y(stride * yolo_height, 70);
    std::vector<std::uint8_t> uv(stride * yolo_height / 2, 91);
    std::vector<std::uint8_t> output(yolo_input_bytes, 0);
    y[stride - 1] = 199;
    uv[stride - 1] = 199;
    Nv12View source{{y.data(), y.size(), stride}, {uv.data(), uv.size(), stride}};
    constexpr std::size_t pad = yolo_pad_rows * yolo_side;
    init_letterbox_nv12_padding_640x640(output.data(), output.size() - 1);
    init_letterbox_nv12_padding_640x640(nullptr, output.size());
    expect(std::all_of(output.begin(), output.end(), [](auto value) { return value == 0; }), "invalid padding no-op");
    init_letterbox_nv12_padding_640x640(output.data(), output.size());
    expect(output.front() == 125 && output[pad - 1] == 125 && output[y_end - pad] == 125,
           "Y padding");
    expect(output[pad] == 0 && output[y_end - pad - 1] == 0 && output[y_end + pad / 2] == 0 &&
           output[output.size() - pad / 2 - 1] == 0, "padding leaves active pixels untouched");
    output[0] = 19;
    output[y_end - pad] = 20;
    output[y_end] = 21;
    output.back() = 22;
    expect(copy_nv12_640x360_into_letterbox_640x640(source, output.data(), output.size()), "copy strided content");
    expect(output.front() == 19 && output[y_end - pad] == 20 && output[y_end] == 21 && output.back() == 22,
           "content copy leaves padding untouched");
    std::vector<std::uint8_t> legacy(yolo_input_bytes);
    expect(letterbox_nv12_640x360_to_640x640(source, legacy.data(), legacy.size()), "valid letterbox");
    init_letterbox_nv12_padding_640x640(output.data(), output.size());
    expect(output == legacy, "split letterbox matches the wrapper");
    expect(output[pad] == 70 && output[pad + yolo_side] == 70 &&
           output[y_end - pad - 1] == 70, "Y stride and placement");
    expect(output[y_end] == 128 && output[y_end + pad / 2 - 1] == 128 &&
           output.back() == 128, "UV padding");
    expect(output[y_end + pad / 2] == 91 && output[y_end + pad / 2 + yolo_side] == 91 &&
           output[output.size() - pad / 2 - 1] == 91, "UV stride and placement");
    source.uv.size = 1;
    expect(!letterbox_nv12_640x360_to_640x640(source, output.data(), output.size()), "short UV");
    expect(!copy_nv12_640x360_into_letterbox_640x640(source, output.data(), output.size()), "short UV for copy");
    expect(output == legacy, "invalid copy and wrapper leave the destination unchanged");
}

void check_rotation(int width, int height) {
    const auto area = static_cast<std::size_t>(width * height);
    const auto bytes = area * 3 / 2;
    std::vector<std::uint8_t> source(bytes + 2, 17);
    std::vector<std::uint8_t> rotated(bytes + 2, 19);
    auto* const input = source.data() + 1;
    auto* const output = rotated.data() + 1;
    for (std::size_t i = 0; i < area; ++i) input[i] = static_cast<std::uint8_t>((i * 73) % 251);
    for (std::size_t i = 0; i < area / 2; i += 2) {
        input[area + i] = static_cast<std::uint8_t>((i / 2) % 123);
        input[area + i + 1] = static_cast<std::uint8_t>(128 + (i / 2) % 127);
    }
    expect(rotate_nv12_180(input, output, width, height), "valid unaligned NV12 rotation");
    for (std::size_t i = 0; i < area; ++i) expect(output[i] == input[area - 1 - i], "reversed Y");
    for (std::size_t i = 0; i < area / 2; i += 2) {
        expect(output[area + i] == input[bytes - 2 - i] && output[area + i + 1] == input[bytes - 1 - i],
               "reversed UV pairs preserve U and V");
    }
    expect(rotated.front() == 19 && rotated.back() == 19, "rotation respects destination boundaries");
    expect(!rotate_nv12_180(input, output, width - 1, height) &&
           !rotate_nv12_180(input, output, width, height - 1) &&
           !rotate_nv12_180(input, output, 0, height) &&
           !rotate_nv12_180(input, output, width, -2) &&
           !rotate_nv12_180(input, input, width, height) &&
           !rotate_nv12_180(input, input + 1, width, height) &&
           !rotate_nv12_180(input + 1, input, width, height) &&
           !rotate_nv12_180(nullptr, output, width, height) &&
           !rotate_nv12_180(input, nullptr, width, height), "invalid rotations are rejected");
}

void check_decode() {
    Fixture fixture;
    fixture.candidate(0, 12, 30, 3, 2);
    fixture.buffers[0][(30 * 80 + 12) * 80 + 7] = 3;  // Class 0 wins ties with later classes.
    fixture.candidate(0, 13, 30, 2, 2);  // Suppressed by the higher score.
    fixture.candidate(0, 65, 30, 6, 2, true);
    const auto threshold = static_cast<float>(std::log(0.35 / 0.65));
    fixture.candidate(1, 0, 8, threshold, 2);
    fixture.candidate(2, 8, 10, std::nextafter(threshold, -1.0f), 2);
    YoloPostProcess process;
    auto result = process.decode(fixture.views);
    expect(result.status == YoloResult::Status::ok && result.detections.size() == 2,
           "person rank, threshold boundary and NMS");
    const auto& first = result.detections.front();
    expect(first.class_id == 0 && std::abs(first.x1 - 84) < 0.001f &&
           std::abs(first.x2 - 116) < 0.001f && std::abs(first.y1 - 88) < 0.001f &&
           std::abs(first.y2 - 120) < 0.001f && std::abs(first.score - 0.952574f) < 0.00001f,
           "stride 8 DFL, sigmoid and inverse pad");
    const auto& clipped = result.detections.back();
    expect(clipped.x1 == 0 && clipped.y1 == 0 && std::abs(clipped.x2 - 40) < 0.001f &&
           std::abs(clipped.y2 - 28) < 0.001f && std::abs(clipped.score - 0.35f) < 0.000001f,
           "stride 16 clipping");

    pocket::tracking::ByteTracker tracker;
    tracker.update(result.detections, 1);
    const auto tracks = tracker.update(result.detections, 33'000'001);
    expect(tracks.size() == 1 && tracks.front().class_id == 0, "ByteTracker integration");
    rotate_detections_180(result.detections);
    expect(std::abs(first.x1 - 524) < 0.001f && std::abs(first.x2 - 556) < 0.001f &&
           std::abs(first.y1 - 240) < 0.001f && std::abs(first.y2 - 272) < 0.001f, "180 degree mapping");

    auto invalid = fixture.views;
    invalid[0].shape[3] = 79;
    expect(process.decode(invalid).status == YoloResult::Status::invalid_tensor, "wrong shape");
    invalid = fixture.views;
    invalid[0].data = nullptr;
    expect(process.decode(invalid).status == YoloResult::Status::invalid_tensor, "null data");
    invalid = fixture.views;
    --invalid[5].size;
    expect(process.decode(invalid).status == YoloResult::Status::invalid_tensor, "short tensor");
}

void check_nonfinite() {
    Fixture fixture;
    fixture.candidate(0, 0, 0, 3, 2);
    const YoloPostProcess process;
    const auto infinity = std::numeric_limits<float>::infinity();
    const auto nan = std::numeric_limits<float>::quiet_NaN();
    // Finite signed-zero and subnormal values must pass and preserve class-0 tie-breaking.
    {
        Fixture finite;
        const auto subnormal = std::numeric_limits<float>::denorm_min();
        finite.candidate(0, 5, 5, 0.0f, 2);
        finite.buffers[0][(5 * 80 + 5) * 80 + 0] = -0.0f;
        finite.buffers[0][(5 * 80 + 5) * 80 + 1] = 0.0f;
        finite.buffers[0][(5 * 80 + 5) * 80 + 2] = subnormal;
        finite.buffers[0][(5 * 80 + 5) * 80 + 3] = -subnormal;
        finite.buffers[1][0] = -0.0f;
        finite.buffers[1][1] = subnormal;
        const auto ok_result = process.decode(finite.views);
        expect(ok_result.status == YoloResult::Status::ok, "signed zero and subnormals stay finite");
    }
    for (std::size_t tensor = 0; tensor < fixture.buffers.size(); ++tensor) {
        const auto& original = fixture.buffers[tensor];
        std::vector<float> shifted(original.size() + 1);
        std::copy(original.begin(), original.end(), shifted.begin() + 1);
        auto views = fixture.views;
        views[tensor].data = shifted.data() + 1;
        const auto channels = static_cast<std::size_t>(views[tensor].shape[3]);
        const std::array<std::size_t, 6> indices{0, 15, 16, channels - 1, channels, original.size() - 1};
        for (auto index : indices) {
            for (auto invalid : {nan, infinity, -infinity}) {
                shifted[1 + index] = invalid;
                const auto result = process.decode(views);
                expect(result.status == YoloResult::Status::nonfinite_tensor && result.detections.empty(),
                       "nonfinite class or DFL rejected at SIMD/cell/tensor boundary");
                shifted[1 + index] = original[index];
            }
        }
    }
}
}  // namespace

int main() {
    check_letterbox();
    check_rotation(640, 360);
    check_rotation(18, 6);
    check_decode();
    check_nonfinite();
    std::cout << "yolo_postprocess: letterbox, NV12 rotation, decode parity and nonfinite rejection passed\n";
}
