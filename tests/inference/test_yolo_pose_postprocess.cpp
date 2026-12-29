#include "inference/yolo_pose_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
using namespace pocket::inference;
using Status = YoloPoseResult::Status;

#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    std::exit(EXIT_FAILURE); \
} } while (false)

bool near(float actual, float expected) { return std::abs(actual - expected) < 0.0001f; }

struct Tensors {
    std::array<std::vector<float>, 9> data;
    std::array<YoloTensorView, 9> views{};

    Tensors() {
        for (std::size_t index = 0; index < data.size(); ++index) {
            const auto& shape = yolo_pose_output_shapes[index];
            data[index].resize(shape[1] * shape[2] * shape[3], index % 3 == 0 ? -12.0f : 0.0f);
            views[index] = {data[index].data(), data[index].size(), shape};
        }
    }

    void person(int x, int y, float logit) {
        const int cell = y * 80 + x;
        data[0][cell] = logit;
        auto* box = data[1].data() + cell * 64;
        std::fill(box, box + 64, -30.0f);
        for (int side = 0; side < 4; ++side) box[side * 16 + 2 + side] = 30.0f;
        auto* keypoints = data[2].data() + cell * 51;
        for (std::size_t i = 0; i < pose_keypoint_count; ++i) {
            keypoints[i * 3] = static_cast<float>(i) * 0.25f;
            keypoints[i * 3 + 1] = static_cast<float>(i) * 0.125f - 0.5f;
            keypoints[i * 3 + 2] = static_cast<float>(i) * 0.25f - 2.0f;
        }
        keypoints[48] = 100;
        keypoints[49] = -100;
    }
};

void tensor_contract() {
    const Tensors tensors;
    const YoloPosePostProcess post;
    CHECK(post.decode(tensors.views).status == Status::ok);
    CHECK(post.decode(tensors.views).detections.empty());
    for (std::size_t i = 0; i < tensors.views.size(); ++i) {
        auto views = tensors.views;
        views[i].data = nullptr;
        CHECK(post.decode(views).status == Status::invalid_tensor);
        views[i] = tensors.views[i];
        ++views[i].shape[0];
        CHECK(post.decode(views).status == Status::invalid_tensor);
        views[i] = tensors.views[i];
        --views[i].size;
        CHECK(post.decode(views).status == Status::invalid_tensor);

        const auto shape = views[i].shape;
        const int row = shape[2] * shape[3] * 4;
        const int bytes = shape[1] * row;
        const std::array<int, 4> strides{bytes, row, shape[3] * 4, 4};
        CHECK(dense_pose_output(i, PoseTensorLayout::nhwc, strides, bytes));
        CHECK(dense_pose_output(i, PoseTensorLayout::nchw, strides, bytes) == (i % 3 == 0));
        CHECK(!dense_pose_output(i, PoseTensorLayout::unsupported, strides, bytes));
        CHECK(!dense_pose_output(i, PoseTensorLayout::nhwc, {bytes, row + 4, shape[3] * 4, 4}, bytes));
        CHECK(!dense_pose_output(i, PoseTensorLayout::nhwc, strides, bytes + 4));
    }
}

void decode_and_rotate() {
    Tensors tensors;
    tensors.person(20, 30, 2.0f);
    tensors.person(21, 30, 1.0f);  // Suppressed by the higher score in the adjacent cell.
    tensors.person(0, 0, -0.7f);  // Below the 0.35 probability threshold.
    const YoloPosePostProcess post;
    auto result = post.decode(tensors.views);
    CHECK(result.status == Status::ok && result.detections.size() == 1);
    const auto detection = result.detections.front();
    const auto box = detection.box;
    CHECK(box.class_id == 0 && near(box.score, 1.0f / (1.0f + std::exp(-2.0f))));
    CHECK(near(box.x1, 148) && near(box.x2, 196) && near(box.y1, 80) && near(box.y2, 144));
    for (std::size_t i = 0; i < pose_keypoint_count; ++i) {
        const auto point = detection.keypoints[i];
        CHECK(near(point.x, i == 16 ? 640 : 160 + 4 * static_cast<float>(i)));
        CHECK(near(point.y, i == 16 ? 0 : 92 + 2 * static_cast<float>(i)));
        CHECK(near(point.score, 1.0f / (1.0f + std::exp(2.0f - 0.25f * static_cast<float>(i)))));
    }
    const auto pose = to_pose_keypoints(detection);
    CHECK(pose.nose.x == 160 && pose.left_eye.x == 164 && pose.right_eye.x == 168);
    CHECK(pose.left_ear.x == 172 && pose.right_ear.x == 176);
    CHECK(pose.left_shoulder.x == 180 && pose.right_shoulder.x == 184);

    rotate_pose_detections_180(result.detections);
    const auto& rotated = result.detections.front();
    CHECK(near(rotated.box.x1, 444) && near(rotated.box.x2, 492));
    CHECK(near(rotated.box.y1, 216) && near(rotated.box.y2, 280));
    CHECK(rotated.box.score == box.score && rotated.box.class_id == box.class_id);
    for (std::size_t i = 0; i < pose_keypoint_count; ++i) {
        CHECK(near(rotated.keypoints[i].x, 640 - detection.keypoints[i].x));
        CHECK(near(rotated.keypoints[i].y, 360 - detection.keypoints[i].y));
        CHECK(rotated.keypoints[i].score == detection.keypoints[i].score);
    }
}

void finiteness() {
    Tensors tensors;
    const YoloPosePostProcess post;
    tensors.person(20, 30, 2.0f);
    tensors.person(21, 30, 1.0f);
    const auto bad = std::numeric_limits<float>::quiet_NaN();
    const auto infinity = std::numeric_limits<float>::infinity();
    tensors.data[8].back() = infinity;  // Below threshold, its coordinates are never used.
    CHECK(post.decode(tensors.views).status == Status::ok);
    tensors.data[6].back() = bad;
    auto result = post.decode(tensors.views);
    CHECK(result.status == Status::nonfinite_tensor && result.detections.empty());
    tensors.data[6].back() = -12;
    const int suppressed_cell = 30 * 80 + 21;
    tensors.data[1][suppressed_cell * 64] = infinity;
    result = post.decode(tensors.views);
    CHECK(result.status == Status::nonfinite_tensor && result.detections.empty());
    tensors.data[1][suppressed_cell * 64] = 0;
    tensors.data[2][suppressed_cell * 51 + 50] = bad;
    result = post.decode(tensors.views);
    CHECK(result.status == Status::nonfinite_tensor && result.detections.empty());
    tensors.data[2][suppressed_cell * 51 + 50] = 0;
    CHECK(post.decode(tensors.views).status == Status::ok);
}

void scan_lanes_and_order() {
    Tensors tensors;
    const YoloPosePostProcess post;
    tensors.person(20, 30, 3.0f);
    tensors.person(21, 30, 2.0f);
    tensors.person(40, 40, 2.0f);
    tensors.person(65, 50, 2.0f);
    std::vector<PoseDetection> detections;
    detections.reserve(3);
    CHECK(post.decode_into(tensors.views, detections) == Status::ok);
    CHECK(detections.size() == 3);
    CHECK(detections[0].keypoints[0].x == 160);
    CHECK(detections[1].keypoints[0].x == 520);
    CHECK(detections[2].keypoints[0].x == 320);
    const auto* storage = detections.data();

    const auto check_logit = [&](float& logit) {
        const float original = logit;
        const auto inf = std::numeric_limits<float>::infinity();
        for (const auto bad : {std::numeric_limits<float>::quiet_NaN(), inf, -inf}) {
            logit = bad;
            CHECK(post.decode_into(tensors.views, detections) == Status::nonfinite_tensor);
            CHECK(detections.empty());
        }
        logit = original;
    };
    // Mix threshold hits and low logits in the same four-lane group.
    for (int lane = 0; lane < 4; ++lane) check_logit(tensors.data[0][30 * 80 + 20 + lane]);
    // Global cells 8397..8399 are the last three lanes of the stride-32 head.
    for (int cell = 397; cell < 400; ++cell) check_logit(tensors.data[6][cell]);
    CHECK(post.decode_into(tensors.views, detections) == Status::ok);
    CHECK(detections.size() == 3 && detections.data() == storage);
}

void fused_rotation() {
    std::vector<std::uint8_t> packed(yolo_frame_bytes), rotated(yolo_frame_bytes);
    std::vector<std::uint8_t> expected(yolo_input_bytes), fused(yolo_input_bytes);
    std::uint32_t random = 123;
    for (auto& byte : packed) {
        random = 1664525u * random + 1013904223u;
        byte = static_cast<std::uint8_t>(random >> 24);
    }
    const auto source = packed_yolo_frame(packed.data(), packed.size());
    CHECK(rotate_nv12_180(packed.data(), rotated.data(), yolo_width, yolo_height));
    init_letterbox_nv12_padding_640x640(expected.data(), expected.size());
    CHECK(copy_nv12_640x360_into_letterbox_640x640(packed_yolo_frame(rotated.data(), rotated.size()),
                                                expected.data(), expected.size()));
    init_letterbox_nv12_padding_640x640(fused.data(), fused.size());
    CHECK(copy_nv12_640x360_rotated180_into_letterbox_640x640(source, fused.data(), fused.size()));
    CHECK(fused == expected);

    constexpr std::size_t y_stride = yolo_width + 17, uv_stride = yolo_width + 35;
    std::vector<std::uint8_t> y(1 + y_stride * (yolo_height - 1) + yolo_width, 0x22);
    std::vector<std::uint8_t> uv(1 + uv_stride * (yolo_height / 2 - 1) + yolo_width, 0x44);
    for (int row = 0; row < yolo_height; ++row) {
        std::copy_n(source.y.data + row * yolo_width, yolo_width, y.data() + 1 + row * y_stride);
    }
    for (int row = 0; row < yolo_height / 2; ++row) {
        std::copy_n(source.uv.data + row * yolo_width, yolo_width, uv.data() + 1 + row * uv_stride);
    }
    const Nv12View strided{{y.data() + 1, y.size() - 1, y_stride}, {uv.data() + 1, uv.size() - 1, uv_stride}};
    std::fill(fused.begin(), fused.end(), 0x99);
    init_letterbox_nv12_padding_640x640(fused.data(), fused.size());
    CHECK(copy_nv12_640x360_rotated180_into_letterbox_640x640(strided, fused.data(), fused.size()));
    CHECK(fused == expected);
    CHECK(!copy_nv12_640x360_rotated180_into_letterbox_640x640(strided, fused.data(), fused.size() - 1));
    CHECK(!copy_nv12_640x360_rotated180_into_letterbox_640x640(strided, nullptr, fused.size()));
    auto invalid = strided;
    --invalid.uv.size;
    CHECK(!copy_nv12_640x360_rotated180_into_letterbox_640x640(invalid, fused.data(), fused.size()));
    auto alias = source;
    alias.y.data = fused.data() + 1;
    CHECK(!copy_nv12_640x360_rotated180_into_letterbox_640x640(alias, fused.data(), fused.size()));
    alias = source;
    alias.uv.data = fused.data() + 1;
    CHECK(!copy_nv12_640x360_rotated180_into_letterbox_640x640(alias, fused.data(), fused.size()));
    CHECK(fused == expected);
}

}  // namespace

int main() {
    tensor_contract();
    decode_and_rotate();
    finiteness();
    scan_lanes_and_order();
    fused_rotation();
}
