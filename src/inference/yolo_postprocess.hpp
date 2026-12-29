#pragma once

#include "tracking/detection.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pocket::inference {

inline constexpr int yolo_width = 640;
inline constexpr int yolo_height = 360;
inline constexpr int yolo_side = 640;
inline constexpr int yolo_pad_rows = (yolo_side - yolo_height) / 2;
inline constexpr std::size_t yolo_frame_bytes = yolo_width * yolo_height * 3 / 2;
inline constexpr std::size_t yolo_input_bytes = yolo_side * yolo_side * 3 / 2;
inline constexpr std::array<int, 3> yolo_strides{8, 16, 32};

struct Nv12Plane {
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    std::size_t stride = 0;
};

struct Nv12View {
    Nv12Plane y;
    Nv12Plane uv;
};

struct YoloTensorView {
    const float* data = nullptr;
    std::size_t size = 0;  // Float elements, in dense NHWC order.
    std::array<int, 4> shape{};
};

inline constexpr std::array<std::array<int, 4>, 6> yolo_output_shapes{{
    {1, 80, 80, 80}, {1, 80, 80, 64}, {1, 40, 40, 80},
    {1, 40, 40, 64}, {1, 20, 20, 80}, {1, 20, 20, 64},
}};

struct YoloResult {
    enum class Status { ok, invalid_tensor, nonfinite_tensor };
    Status status = Status::ok;
    std::vector<tracking::Detection> detections;
};

class YoloPostProcess {
public:
    YoloResult decode(const std::array<YoloTensorView, 6>& tensors) const;
};

Nv12View packed_yolo_frame(const std::uint8_t* data, std::size_t size);
void init_letterbox_nv12_padding_640x640(std::uint8_t* destination, std::size_t destination_size);
bool copy_nv12_640x360_into_letterbox_640x640(Nv12View source, std::uint8_t* destination,
                                            std::size_t destination_size);
bool copy_nv12_640x360_rotated180_into_letterbox_640x640(Nv12View source, std::uint8_t* destination,
                                                       std::size_t destination_size);
bool letterbox_nv12_640x360_to_640x640(Nv12View source, std::uint8_t* destination,
                                      std::size_t destination_size);
bool rotate_nv12_180(const std::uint8_t* src, std::uint8_t* dst, int width, int height);
void rotate_detections_180(std::vector<tracking::Detection>& detections);

namespace detail {
inline constexpr int dfl_bins = 16;
inline constexpr float nms_threshold = 0.45f;
float dfl_distance(const float* logits);
float overlap(const tracking::Detection& a, const tracking::Detection& b);
void clip_letterboxed_box(tracking::Detection& box);
void rotate_box_180(tracking::Detection& box);
}  // namespace detail

}  // namespace pocket::inference
