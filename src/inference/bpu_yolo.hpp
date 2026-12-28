#pragma once

#include "inference/yolo_postprocess.hpp"

#include <memory>
#include <string>

namespace pocket::inference {

struct BpuYoloResult {
    std::vector<tracking::Detection> detections;
    double letterbox_ms = 0;
    double infer_ms = 0;
    double postprocess_ms = 0;
};

class BpuYoloDetector {
public:
    explicit BpuYoloDetector(const std::string& model_path);
    ~BpuYoloDetector();
    BpuYoloDetector(const BpuYoloDetector&) = delete;
    BpuYoloDetector& operator=(const BpuYoloDetector&) = delete;

    BpuYoloResult detect(Nv12View frame);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pocket::inference
