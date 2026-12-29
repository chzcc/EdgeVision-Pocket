#pragma once

#include "composition/framing_anchor.hpp"
#include "inference/yolo_postprocess.hpp"

namespace pocket::inference {

inline constexpr std::size_t pose_keypoint_count = 17;
inline constexpr std::array<std::array<int, 4>, 9> yolo_pose_output_shapes{{
    {1, 80, 80, 1}, {1, 80, 80, 64}, {1, 80, 80, 51},
    {1, 40, 40, 1}, {1, 40, 40, 64}, {1, 40, 40, 51},
    {1, 20, 20, 1}, {1, 20, 20, 64}, {1, 20, 20, 51},
}};

enum class PoseTensorLayout { nhwc, nchw, unsupported };
bool dense_pose_output(std::size_t index, PoseTensorLayout layout,
                       const std::array<int, 4>& strides, int byte_size);

struct PoseDetection {
    tracking::Detection box;
    std::array<composition::Keypoint, pose_keypoint_count> keypoints{};
};

struct YoloPoseResult {
    enum class Status { ok, invalid_tensor, nonfinite_tensor };
    Status status = Status::ok;
    std::vector<PoseDetection> detections;
};

composition::PoseKeypoints to_pose_keypoints(const PoseDetection& detection);
void rotate_pose_detections_180(std::vector<PoseDetection>& detections);

class YoloPosePostProcess {
public:
    explicit YoloPosePostProcess(float score_threshold = 0.35f);
    YoloPosePostProcess(const YoloPosePostProcess&) = delete;
    YoloPosePostProcess& operator=(const YoloPosePostProcess&) = delete;
    // Single-owner scratch storage. Do not call decode concurrently on one instance.
    YoloPoseResult decode(const std::array<YoloTensorView, 9>& tensors) const;
    YoloPoseResult::Status decode_into(const std::array<YoloTensorView, 9>& tensors,
                                       std::vector<PoseDetection>& out) const;

private:
    struct Cell {
        std::size_t level;
        int index;
        float logit;
    };
    float threshold_logit_;
    mutable std::vector<Cell> candidate_cells_;
    mutable std::vector<PoseDetection> candidates_;
};

}  // namespace pocket::inference
