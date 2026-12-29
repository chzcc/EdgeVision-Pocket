#include "inference/yolo_pose_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace pocket::inference {
namespace {

constexpr int box_channels = 4 * detail::dfl_bins;
constexpr int keypoint_channels = 3 * pose_keypoint_count;

#if defined(__ARM_NEON) || defined(__aarch64__)
uint32x4_t nonfinite_mask(float32x4_t values) {
    const auto exponent = vdupq_n_u32(0x7f800000u);
    return vceqq_u32(vandq_u32(vreinterpretq_u32_f32(values), exponent), exponent);
}

bool any_lane(uint32x4_t mask) {
#if defined(__aarch64__)
    return vmaxvq_u32(mask) != 0;
#else
    const auto pair = vorr_u32(vget_low_u32(mask), vget_high_u32(mask));
    return (vget_lane_u32(pair, 0) | vget_lane_u32(pair, 1)) != 0;
#endif
}
#endif

bool finite(const float* data, int count) {
    int index = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
    for (; index <= count - 4; index += 4) {
        if (any_lane(nonfinite_mask(vld1q_f32(data + index)))) return false;
    }
#endif
    return std::all_of(data + index, data + count, [](float value) { return std::isfinite(value); });
}

float sigmoid(float logit) {
    return 1.0f / (1.0f + std::exp(-logit));
}

}  // namespace

bool dense_pose_output(std::size_t index, PoseTensorLayout layout,
                       const std::array<int, 4>& strides, int byte_size) {
    if (index >= yolo_pose_output_shapes.size()) return false;
    const auto& shape = yolo_pose_output_shapes[index];
    // The one-channel class heads can be tagged NCHW with the same HWC shape and strides.
    if (layout != PoseTensorLayout::nhwc && !(layout == PoseTensorLayout::nchw && shape[3] == 1)) return false;
    int bytes = sizeof(float);
    for (int axis = 3; axis >= 0; --axis) {
        if (strides[axis] != bytes) return false;
        bytes *= shape[axis];
    }
    return byte_size == bytes;
}

YoloPosePostProcess::YoloPosePostProcess(float score_threshold) {
    if (!(0.0f < score_threshold && score_threshold < 1.0f))
        throw std::invalid_argument("pose score threshold must be between zero and one");
    const double threshold = score_threshold;
    threshold_logit_ = static_cast<float>(std::log(threshold / (1.0 - threshold)));
    std::size_t cells = 0;
    for (const int stride : yolo_strides) {
        const int grid = yolo_side / stride;
        cells += grid * grid;
    }
    candidate_cells_.reserve(cells);
    candidates_.reserve(cells);
}

YoloPoseResult::Status YoloPosePostProcess::decode_into(const std::array<YoloTensorView, 9>& tensors,
                                                        std::vector<PoseDetection>& out) const {
    using Status = YoloPoseResult::Status;
    out.clear();
    for (std::size_t index = 0; index < tensors.size(); ++index) {
        const auto& tensor = tensors[index];
        const auto& shape = yolo_pose_output_shapes[index];
        const auto size = static_cast<std::size_t>(shape[1] * shape[2] * shape[3]);
        if (!tensor.data || tensor.shape != shape || tensor.size != size) return Status::invalid_tensor;
    }

    candidate_cells_.clear();
    candidates_.clear();
#if defined(__ARM_NEON) || defined(__aarch64__)
    const auto threshold = vdupq_n_f32(threshold_logit_);
#endif
    for (std::size_t level = 0; level < yolo_strides.size(); ++level) {
        const int grid = yolo_side / yolo_strides[level];
        const int count = grid * grid;
        const auto* classes = tensors[level * 3].data;
        int index = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
        for (; index <= count - 4; index += 4) {
            const auto values = vld1q_f32(classes + index);
            if (!any_lane(vorrq_u32(nonfinite_mask(values), vcgeq_f32(values, threshold)))) continue;
            for (int lane = 0; lane < 4; ++lane) {
                const float score = classes[index + lane];
                if (!std::isfinite(score)) return Status::nonfinite_tensor;
                if (score >= threshold_logit_) candidate_cells_.push_back({level, index + lane, score});
            }
        }
#endif
        for (; index < count; ++index) {
            const float score = classes[index];
            if (!std::isfinite(score)) return Status::nonfinite_tensor;
            if (score >= threshold_logit_) candidate_cells_.push_back({level, index, score});
        }
    }

    std::sort(candidate_cells_.begin(), candidate_cells_.end(), [](const Cell& a, const Cell& b) {
        if (a.logit != b.logit) return a.logit > b.logit;
        if (a.level != b.level) return a.level > b.level;
        return a.index > b.index;
    });
    for (const auto& cell : candidate_cells_) {
        const auto* box = tensors[cell.level * 3 + 1].data + cell.index * box_channels;
        const auto* keypoints = tensors[cell.level * 3 + 2].data + cell.index * keypoint_channels;
        // Inspect all class logits, but read box and keypoint values only for cells above threshold.
        // This avoids streaming the dense auxiliary heads and still checks cells suppressed by NMS.
        if (!finite(box, box_channels) || !finite(keypoints, keypoint_channels)) {
            return Status::nonfinite_tensor;
        }
        const int stride = yolo_strides[cell.level];
        const int grid = yolo_side / stride;
        const float gx = static_cast<float>(cell.index % grid);
        const float gy = static_cast<float>(cell.index / grid);
        using detail::dfl_bins;
        using detail::dfl_distance;
        const tracking::Detection bounds{
            (gx + 0.5f - dfl_distance(box)) * stride,
            (gy + 0.5f - dfl_distance(box + dfl_bins)) * stride,
            (gx + 0.5f + dfl_distance(box + 2 * dfl_bins)) * stride,
            (gy + 0.5f + dfl_distance(box + 3 * dfl_bins)) * stride,
            sigmoid(cell.logit), 0,
        };
        if (std::any_of(candidates_.begin(), candidates_.end(), [&bounds](const PoseDetection& kept) {
                return detail::overlap(bounds, kept.box) >= detail::nms_threshold;
            })) continue;

        auto& detection = candidates_.emplace_back();
        detection.box = bounds;
        for (std::size_t i = 0; i < detection.keypoints.size(); ++i) {
            const auto* raw = keypoints + i * 3;
            const float x = (raw[0] * 2.0f + gx) * stride;
            const float y = (raw[1] * 2.0f + gy) * stride - yolo_pad_rows;
            detection.keypoints[i] = {std::clamp(x, 0.0f, static_cast<float>(yolo_width)),
                                      std::clamp(y, 0.0f, static_cast<float>(yolo_height)), sigmoid(raw[2])};
        }
    }
    for (auto& detection : candidates_) detail::clip_letterboxed_box(detection.box);
    // Reuse the caller's pre-allocated vector capacity in steady state.
    out.assign(candidates_.begin(), candidates_.end());
    return Status::ok;
}

YoloPoseResult YoloPosePostProcess::decode(const std::array<YoloTensorView, 9>& tensors) const {
    YoloPoseResult result;
    result.status = decode_into(tensors, result.detections);
    return result;
}

composition::PoseKeypoints to_pose_keypoints(const PoseDetection& detection) {
    const auto& keypoints = detection.keypoints;
    return {keypoints[1], keypoints[2], keypoints[0], keypoints[5], keypoints[6], keypoints[3], keypoints[4]};
}

void rotate_pose_detections_180(std::vector<PoseDetection>& detections) {
    for (auto& detection : detections) {
        detail::rotate_box_180(detection.box);
        for (auto& keypoint : detection.keypoints) {
            keypoint.x = yolo_width - keypoint.x;
            keypoint.y = yolo_height - keypoint.y;
        }
    }
}

}  // namespace pocket::inference
