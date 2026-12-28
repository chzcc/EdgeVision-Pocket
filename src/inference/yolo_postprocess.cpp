#include "inference/yolo_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace pocket::inference {
namespace {

constexpr int dfl_bins = 16;
constexpr float nms_threshold = 0.45f;

bool fits(Nv12Plane plane, std::size_t rows) {
    return plane.data && plane.size >= yolo_width && plane.stride >= yolo_width &&
           plane.stride <= (plane.size - yolo_width) / (rows - 1);
}

void copy_rows(Nv12Plane plane, int rows, std::uint8_t* destination) {
    if (plane.stride == yolo_width) {
        std::memcpy(destination, plane.data, static_cast<std::size_t>(rows) * yolo_width);
        return;
    }
    for (int row = 0; row < rows; ++row) {
        std::memcpy(destination + row * yolo_width, plane.data + row * plane.stride, yolo_width);
    }
}

float dfl_distance(const float* logits) {
    const float maximum = *std::max_element(logits, logits + dfl_bins);
    float sum = 0;
    float weighted = 0;
    for (int bin = 0; bin < dfl_bins; ++bin) {
        const float weight = std::exp(logits[bin] - maximum);
        sum += weight;
        weighted += weight * static_cast<float>(bin);
    }
    return weighted / sum;
}

float overlap(const tracking::Detection& a, const tracking::Detection& b) {
    const float width = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
    const float height = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
    if (width <= 0 || height <= 0) return 0;
    const float intersection = width * height;
    const float union_area = (a.x2 - a.x1) * (a.y2 - a.y1) +
                             (b.x2 - b.x1) * (b.y2 - b.y1) - intersection;
    return intersection / union_area;
}

}  // namespace

Nv12View packed_yolo_frame(const std::uint8_t* data, std::size_t size) {
    if (!data || size != yolo_frame_bytes) return {};
    constexpr std::size_t y_size = yolo_width * yolo_height;
    return {{data, y_size, yolo_width}, {data + y_size, y_size / 2, yolo_width}};
}

bool letterbox_nv12_640x360_to_640x640(Nv12View source, std::uint8_t* destination,
                                      std::size_t destination_size) {
    if (!destination || destination_size != yolo_input_bytes ||
        !fits(source.y, yolo_height) || !fits(source.uv, yolo_height / 2)) {
        return false;
    }
    constexpr std::size_t y_bytes = yolo_side * yolo_side;
    constexpr std::size_t pad_bytes = yolo_pad_rows * yolo_side;
    auto* const uv = destination + y_bytes;
    std::memset(destination, 125, pad_bytes);
    copy_rows(source.y, yolo_height, destination + pad_bytes);
    std::memset(uv - pad_bytes, 125, pad_bytes);
    std::memset(uv, 128, pad_bytes / 2);
    copy_rows(source.uv, yolo_height / 2, uv + pad_bytes / 2);
    std::memset(destination + destination_size - pad_bytes / 2, 128, pad_bytes / 2);
    return true;
}

YoloResult YoloPostProcess::decode(const std::array<YoloTensorView, 6>& tensors) const {
    for (std::size_t index = 0; index < tensors.size(); ++index) {
        const auto& tensor = tensors[index];
        const auto& shape = yolo_output_shapes[index];
        const auto size = static_cast<std::size_t>(shape[1] * shape[2] * shape[3]);
        if (!tensor.data || tensor.shape != shape || tensor.size != size) {
            return {YoloResult::Status::invalid_tensor, {}};
        }
    }
    static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == sizeof(std::uint32_t));
    for (const auto& tensor : tensors) {
        std::uint32_t nonfinite = 0;
        for (std::size_t i = 0; i < tensor.size; ++i) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, tensor.data + i, sizeof(bits));
            nonfinite |= static_cast<std::uint32_t>((bits & 0x7F800000u) == 0x7F800000u);
        }
        if (nonfinite != 0) {
            return {YoloResult::Status::nonfinite_tensor, {}};
        }
    }

    static const float threshold_logit = static_cast<float>(std::log(0.35 / 0.65));
    std::vector<tracking::Detection> candidates;
    candidates.reserve(64);
    for (std::size_t level = 0; level < yolo_strides.size(); ++level) {
        const int stride = yolo_strides[level];
        const int grid = yolo_side / stride;
        const auto& classes = tensors[level * 2];
        const auto& boxes = tensors[level * 2 + 1];
        for (int cell = 0; cell < grid * grid; ++cell) {
            const auto* scores = classes.data + cell * classes.shape[3];
            if (scores[0] < threshold_logit ||
                std::max_element(scores, scores + classes.shape[3]) != scores) {
                continue;
            }
            const float x = static_cast<float>(cell % grid) + 0.5f;
            const float y = static_cast<float>(cell / grid) + 0.5f;
            const auto* box = boxes.data + cell * boxes.shape[3];
            candidates.push_back({
                (x - dfl_distance(box)) * stride,
                (y - dfl_distance(box + dfl_bins)) * stride,
                (x + dfl_distance(box + 2 * dfl_bins)) * stride,
                (y + dfl_distance(box + 3 * dfl_bins)) * stride,
                1.0f / (1.0f + std::exp(-scores[0])),
                0,
            });
        }
    }
    // Like the Python reference, suppress boxes in input coordinates before clipping.
    std::reverse(candidates.begin(), candidates.end());
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const auto& a, const auto& b) { return a.score > b.score; });
    YoloResult result;
    for (const auto& candidate : candidates) {
        if (std::none_of(result.detections.begin(), result.detections.end(),
                         [&candidate](const auto& kept) { return overlap(candidate, kept) >= nms_threshold; })) {
            result.detections.push_back(candidate);
        }
    }
    for (auto& box : result.detections) {
        box.x1 = std::clamp(box.x1, 0.0f, static_cast<float>(yolo_width));
        box.x2 = std::clamp(box.x2, 0.0f, static_cast<float>(yolo_width));
        box.y1 = std::clamp(box.y1 - yolo_pad_rows, 0.0f, static_cast<float>(yolo_height));
        box.y2 = std::clamp(box.y2 - yolo_pad_rows, 0.0f, static_cast<float>(yolo_height));
    }
    return result;
}

void rotate_detections_180(std::vector<tracking::Detection>& detections) {
    for (auto& box : detections) {
        const float left = yolo_width - box.x2;
        const float top = yolo_height - box.y2;
        box.x2 = yolo_width - box.x1;
        box.y2 = yolo_height - box.y1;
        box.x1 = left;
        box.y1 = top;
    }
}

}  // namespace pocket::inference
