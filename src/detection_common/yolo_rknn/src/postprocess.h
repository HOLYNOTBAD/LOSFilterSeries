#pragma once

#include "yolo_rknn/yolo_detector.h"
#include <cstddef>

namespace yolo_rknn {
// 与导出器约定：每行 cx, cy, w, h, objectness, class probabilities。
std::vector<DetectionBox> postprocess(const float* predictions, std::size_t rows,
    std::size_t columns, cv::Size input_size, cv::Size image_size,
    float confidence_threshold, float nms_threshold);
cv::Mat preprocess(const cv::Mat& image, cv::Size input_size);
}  // namespace yolo_rknn
