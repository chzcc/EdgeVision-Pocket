#include "inference/yolo_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace pocket::inference {
namespace {

constexpr std::size_t class_count = 80;
constexpr std::size_t y_bytes = yolo_side * yolo_side;
constexpr std::size_t pad_bytes = yolo_pad_rows * yolo_side;
constexpr std::uint32_t exponent_mask = 0x7F800000u;
static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == sizeof(std::uint32_t));

bool nonfinite(float value) {
    std::uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & exponent_mask) == exponent_mask;
}

#if defined(__ARM_NEON) || defined(__aarch64__)
uint32x4_t nonfinite_mask(float32x4_t values) {
    const auto exponent = vdupq_n_u32(exponent_mask);
    return vceqq_u32(vandq_u32(vreinterpretq_u32_f32(values), exponent), exponent);
}

bool any(uint32x4_t mask) {
    const auto lanes = vreinterpretq_u64_u32(mask);
    return (vgetq_lane_u64(lanes, 0) | vgetq_lane_u64(lanes, 1)) != 0;
}
#endif

bool has_nonfinite(const float* data, std::size_t count) {
#if defined(__ARM_NEON) || defined(__aarch64__)
    while (count >= 16) {
        const auto first = vorrq_u32(nonfinite_mask(vld1q_f32(data)),
                                     nonfinite_mask(vld1q_f32(data + 4)));
        const auto second = vorrq_u32(nonfinite_mask(vld1q_f32(data + 8)),
                                      nonfinite_mask(vld1q_f32(data + 12)));
        if (any(vorrq_u32(first, second))) return true;
        data += 16;
        count -= 16;
    }
#endif
    for (std::size_t index = 0; index < count; ++index) {
        if (nonfinite(data[index])) return true;
    }
    return false;
}

enum class CellStatus { rejected, candidate, nonfinite };

CellStatus classify_cell(const float* scores, float threshold) {
    const auto person = scores[0];
    if (nonfinite(person)) return CellStatus::nonfinite;
    if (person < threshold) {
        return has_nonfinite(scores, class_count) ? CellStatus::nonfinite : CellStatus::rejected;
    }
    bool outranked = false;
#if defined(__ARM_NEON) || defined(__aarch64__)
    const auto person_scores = vdupq_n_f32(person);
    auto invalid = vdupq_n_u32(0);
    auto higher = vdupq_n_u32(0);
    for (std::size_t i = 0; i < class_count; i += 4) {
        const auto values = vld1q_f32(scores + i);
        const auto bad = nonfinite_mask(values);
        invalid = vorrq_u32(invalid, bad);
        higher = vorrq_u32(higher, vcgtq_f32(vbslq_f32(bad, person_scores, values), person_scores));
    }
    if (any(invalid)) return CellStatus::nonfinite;
    outranked = any(higher);
#else
    for (std::size_t i = 1; i < class_count; ++i) {
        const auto score = scores[i];
        if (nonfinite(score)) return CellStatus::nonfinite;
        outranked |= score > person;
    }
#endif
    return outranked ? CellStatus::rejected : CellStatus::candidate;
}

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

bool overlaps_destination(Nv12Plane plane, const std::uint8_t* destination, std::size_t size) {
    const auto src = reinterpret_cast<std::uintptr_t>(plane.data);
    const auto dst = reinterpret_cast<std::uintptr_t>(destination);
    return src <= dst ? dst - src < plane.size : src - dst < size;
}

template <bool chroma>
void copy_rotated_rows(Nv12Plane plane, int rows, std::uint8_t* destination) {
    constexpr std::size_t columns = yolo_width;
    constexpr std::size_t step = chroma ? 2 : 1;
    for (int row = 0; row < rows; ++row) {
        const auto* end = plane.data + (rows - 1 - row) * plane.stride + columns;
        auto* out = destination + row * columns;
        std::size_t x = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
        for (; x + 16 <= columns; x += 16) {
            if constexpr (chroma) {
                std::uint16_t pairs[8];
                std::memcpy(pairs, end - x - sizeof(pairs), sizeof(pairs));
                const auto reversed = vrev64q_u16(vld1q_u16(pairs));
                vst1q_u16(pairs, vextq_u16(reversed, reversed, 4));
                std::memcpy(out + x, pairs, sizeof(pairs));
            } else {
                const auto reversed = vrev64q_u8(vld1q_u8(end - x - 16));
                vst1q_u8(out + x, vextq_u8(reversed, reversed, 8));
            }
        }
#endif
        for (; x < columns; x += step) std::memcpy(out + x, end - x - step, step);
    }
}

}  // namespace

namespace detail {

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

void clip_letterboxed_box(tracking::Detection& box) {
    box.x1 = std::clamp(box.x1, 0.0f, static_cast<float>(yolo_width));
    box.x2 = std::clamp(box.x2, 0.0f, static_cast<float>(yolo_width));
    box.y1 = std::clamp(box.y1 - yolo_pad_rows, 0.0f, static_cast<float>(yolo_height));
    box.y2 = std::clamp(box.y2 - yolo_pad_rows, 0.0f, static_cast<float>(yolo_height));
}

void rotate_box_180(tracking::Detection& box) {
    const float left = yolo_width - box.x2;
    const float top = yolo_height - box.y2;
    box.x2 = yolo_width - box.x1;
    box.y2 = yolo_height - box.y1;
    box.x1 = left;
    box.y1 = top;
}

}  // namespace detail

Nv12View packed_yolo_frame(const std::uint8_t* data, std::size_t size) {
    if (!data || size != yolo_frame_bytes) return {};
    constexpr std::size_t y_size = yolo_width * yolo_height;
    return {{data, y_size, yolo_width}, {data + y_size, y_size / 2, yolo_width}};
}

void init_letterbox_nv12_padding_640x640(std::uint8_t* destination, std::size_t destination_size) {
    if (!destination || destination_size != yolo_input_bytes) return;
    auto* const uv = destination + y_bytes;
    std::memset(destination, 125, pad_bytes);
    std::memset(uv - pad_bytes, 125, pad_bytes);
    std::memset(uv, 128, pad_bytes / 2);
    std::memset(destination + destination_size - pad_bytes / 2, 128, pad_bytes / 2);
}

bool copy_nv12_640x360_into_letterbox_640x640(Nv12View source, std::uint8_t* destination,
                                            std::size_t destination_size) {
    if (!destination || destination_size != yolo_input_bytes ||
        !fits(source.y, yolo_height) || !fits(source.uv, yolo_height / 2)) {
        return false;
    }
    copy_rows(source.y, yolo_height, destination + pad_bytes);
    copy_rows(source.uv, yolo_height / 2, destination + y_bytes + pad_bytes / 2);
    return true;
}

bool letterbox_nv12_640x360_to_640x640(Nv12View source, std::uint8_t* destination,
                                      std::size_t destination_size) {
    if (!copy_nv12_640x360_into_letterbox_640x640(source, destination, destination_size)) return false;
    init_letterbox_nv12_padding_640x640(destination, destination_size);
    return true;
}

bool copy_nv12_640x360_rotated180_into_letterbox_640x640(Nv12View source, std::uint8_t* destination,
                                                       std::size_t destination_size) {
    if (!destination || destination_size != yolo_input_bytes ||
        !fits(source.y, yolo_height) || !fits(source.uv, yolo_height / 2) ||
        overlaps_destination(source.y, destination, destination_size) ||
        overlaps_destination(source.uv, destination, destination_size)) return false;
    copy_rotated_rows<false>(source.y, yolo_height, destination + pad_bytes);
    copy_rotated_rows<true>(source.uv, yolo_height / 2, destination + y_bytes + pad_bytes / 2);
    return true;
}

bool rotate_nv12_180(const std::uint8_t* src, std::uint8_t* dst, int width, int height) {
    if (!src || !dst || src == dst || width <= 0 || height <= 0 || width % 2 || height % 2) {
        return false;
    }
    const auto columns = static_cast<std::size_t>(width);
    const auto rows = static_cast<std::size_t>(height);
    if (rows > std::numeric_limits<std::size_t>::max() / columns) return false;
    const auto area = columns * rows;
    if (area > std::numeric_limits<std::size_t>::max() - area / 2) return false;
    const auto total = area + area / 2;
    const auto src_addr = reinterpret_cast<std::uintptr_t>(src);
    const auto dst_addr = reinterpret_cast<std::uintptr_t>(dst);
    if (src_addr <= std::numeric_limits<std::uintptr_t>::max() - total &&
        dst_addr <= std::numeric_limits<std::uintptr_t>::max() - total &&
        src_addr < dst_addr + total && dst_addr < src_addr + total) {
        return false;
    }
    const auto* y_end = src + area;
    const auto* uv_end = y_end + area / 2;
    std::size_t y = 0;
    std::size_t uv = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
    for (; area - y >= 16; y += 16) {
        const auto reversed = vrev64q_u8(vld1q_u8(y_end - y - 16));
        vst1q_u8(dst + y, vextq_u8(reversed, reversed, 8));
    }
    for (; area / 2 - uv >= 16; uv += 16) {
        // Typed staging keeps the pair loads and stores valid for unaligned byte buffers.
        std::uint16_t pairs[8];
        std::memcpy(pairs, uv_end - uv - sizeof(pairs), sizeof(pairs));
        const auto reversed = vrev64q_u16(vld1q_u16(pairs));
        vst1q_u16(pairs, vextq_u16(reversed, reversed, 4));
        std::memcpy(dst + area + uv, pairs, sizeof(pairs));
    }
#endif
    for (; y < area; ++y) dst[y] = *(y_end - y - 1);
    for (; uv < area / 2; uv += 2) {
        std::memcpy(dst + area + uv, uv_end - uv - 2, 2);
    }
    return true;
}

YoloResult YoloPostProcess::decode(const std::array<YoloTensorView, 6>& tensors) const {
    using namespace detail;
    for (std::size_t index = 0; index < tensors.size(); ++index) {
        const auto& tensor = tensors[index];
        const auto& shape = yolo_output_shapes[index];
        const auto size = static_cast<std::size_t>(shape[1] * shape[2] * shape[3]);
        if (!tensor.data || tensor.shape != shape || tensor.size != size) {
            return {YoloResult::Status::invalid_tensor, {}};
        }
    }
    static const float threshold_logit = static_cast<float>(std::log(0.35 / 0.65));
    struct Cell { std::size_t level; int index; };
    std::vector<Cell> candidate_cells;
    candidate_cells.reserve(64);
    for (std::size_t level = 0; level < yolo_strides.size(); ++level) {
        const int grid = yolo_side / yolo_strides[level];
        const auto& classes = tensors[level * 2];
        const auto& boxes = tensors[level * 2 + 1];
        for (int cell = 0; cell < grid * grid; ++cell) {
            const auto* scores = classes.data + cell * classes.shape[3];
            const auto status = classify_cell(scores, threshold_logit);
            if (status == CellStatus::nonfinite) return {YoloResult::Status::nonfinite_tensor, {}};
            if (status == CellStatus::candidate) candidate_cells.push_back({level, cell});
        }
        if (has_nonfinite(boxes.data, boxes.size)) return {YoloResult::Status::nonfinite_tensor, {}};
    }

    std::vector<tracking::Detection> candidates;
    candidates.reserve(candidate_cells.size());
    for (const auto& cell : candidate_cells) {
        const auto& classes = tensors[cell.level * 2];
        const auto& boxes = tensors[cell.level * 2 + 1];
        const int stride = yolo_strides[cell.level];
        const int grid = yolo_side / stride;
        const float x = static_cast<float>(cell.index % grid) + 0.5f;
        const float y = static_cast<float>(cell.index / grid) + 0.5f;
        const auto* box = boxes.data + cell.index * boxes.shape[3];
        const float person = classes.data[cell.index * classes.shape[3]];
        candidates.push_back({
            (x - dfl_distance(box)) * stride,
            (y - dfl_distance(box + dfl_bins)) * stride,
            (x + dfl_distance(box + 2 * dfl_bins)) * stride,
            (y + dfl_distance(box + 3 * dfl_bins)) * stride,
            1.0f / (1.0f + std::exp(-person)),
            0,
        });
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
    for (auto& box : result.detections) clip_letterboxed_box(box);
    return result;
}

void rotate_detections_180(std::vector<tracking::Detection>& detections) {
    for (auto& box : detections) detail::rotate_box_180(box);
}

}  // namespace pocket::inference
