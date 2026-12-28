#include "inference/yolo_postprocess.hpp"
#include "tracking/byte_tracker.hpp"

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
    expect(letterbox_nv12_640x360_to_640x640(source, output.data(), output.size()), "valid letterbox");
    constexpr std::size_t pad = yolo_pad_rows * yolo_side;
    expect(output.front() == 125 && output[pad - 1] == 125 && output[y_end - pad] == 125,
           "Y padding");
    expect(output[pad] == 70 && output[pad + yolo_side] == 70 &&
           output[y_end - pad - 1] == 70, "Y stride and placement");
    expect(output[y_end] == 128 && output[y_end + pad / 2 - 1] == 128 &&
           output.back() == 128, "UV padding");
    expect(output[y_end + pad / 2] == 91 && output[y_end + pad / 2 + yolo_side] == 91 &&
           output[output.size() - pad / 2 - 1] == 91, "UV stride and placement");
    source.uv.size = 1;
    expect(!letterbox_nv12_640x360_to_640x640(source, output.data(), output.size()), "short UV");
}

void check_decode() {
    Fixture fixture;
    fixture.candidate(0, 12, 30, 3, 2);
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
    fixture.buffers[0].back() = std::numeric_limits<float>::quiet_NaN();
    auto rejected = process.decode(fixture.views);
    expect(rejected.status == YoloResult::Status::nonfinite_tensor && rejected.detections.empty(),
           "NaN class outside candidates");
    fixture.buffers[0].back() = -10;
    fixture.buffers[5].back() = std::numeric_limits<float>::infinity();
    rejected = process.decode(fixture.views);
    expect(rejected.status == YoloResult::Status::nonfinite_tensor && rejected.detections.empty(),
           "infinite DFL outside candidates");
}
}  // namespace

int main() {
    check_letterbox();
    check_decode();
}
