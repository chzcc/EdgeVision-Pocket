#pragma once

#include "inference/yolo_pose_postprocess.hpp"

#include <memory>
#include <string>

namespace pocket::inference {

struct BpuYoloPoseTimings {
    double letterbox_ms = 0;
    double infer_ms = 0;
    double postprocess_ms = 0;
};

struct BpuYoloPoseResult {
    std::vector<PoseDetection> detections;
    double letterbox_ms = 0;
    double infer_ms = 0;
    double postprocess_ms = 0;
};

class BpuYoloPoseDetector {
public:
    explicit BpuYoloPoseDetector(const std::string& model_path, float score_threshold = 0.35f);
    ~BpuYoloPoseDetector();
    BpuYoloPoseDetector(const BpuYoloPoseDetector&) = delete;
    BpuYoloPoseDetector& operator=(const BpuYoloPoseDetector&) = delete;

    // Single owner. Detections are in the orientation fed to the model.
    BpuYoloPoseResult detect(Nv12View frame, bool rotate_180 = false);
    BpuYoloPoseTimings detect_into(Nv12View frame, std::vector<PoseDetection>& out, bool rotate_180 = false);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pocket::inference
