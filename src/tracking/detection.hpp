// Source: EdgeVision-RK/src/inference/detection.hpp | Pocket: tracking namespace.
#pragma once

namespace pocket::tracking {

struct Detection {
    float x1 = 0.0f;
    float y1 = 0.0f;
    float x2 = 0.0f;
    float y2 = 0.0f;
    float score = 0.0f;
    int class_id = -1;
};

}  // namespace pocket::tracking
