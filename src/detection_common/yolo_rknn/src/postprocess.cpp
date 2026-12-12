#include "postprocess.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace yolo_rknn {
cv::Mat preprocess(const cv::Mat& image, cv::Size input_size) {
  if (image.type() != CV_8UC3 || image.empty())
    throw std::invalid_argument("YOLO expects a non-empty CV_8UC3 BGR image");
  const float scale = std::min(float(input_size.width) / image.cols,
                               float(input_size.height) / image.rows);
  // 半像素对齐与原 CUDA 预处理的采样几何一致，OpenCV 插值存在数值差异。
  const float tx = (input_size.width - scale * image.cols) / 2 + (scale - 1) / 2;
  const float ty = (input_size.height - scale * image.rows) / 2 + (scale - 1) / 2;
  cv::Mat rgb, resized;
  cv::warpAffine(image, resized, cv::Matx23f(scale, 0, tx, 0, scale, ty),
                 input_size, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                 cv::Scalar(114, 114, 114));
  cv::cvtColor(resized, rgb, cv::COLOR_BGR2RGB);
  return rgb;
}

std::vector<DetectionBox> postprocess(const float* predictions, std::size_t rows,
    std::size_t columns, cv::Size input_size, cv::Size image_size,
    float confidence_threshold, float nms_threshold) {
  if (!predictions || columns < 6 || input_size.empty() || image_size.empty())
    throw std::invalid_argument("Invalid YOLO output or image dimensions");
  std::map<int, std::vector<DetectionBox>> classes;
  for (std::size_t i = 0; i < rows; ++i) {
    const float* p = predictions + i * columns;
    if (!std::all_of(p, p + columns, [](float v) { return std::isfinite(v); }) ||
        p[4] < 0.1F || p[2] <= 0 || p[3] <= 0) continue;
    const auto best = std::max_element(p + 5, p + columns);
    const float confidence = p[4] * *best;
    if (confidence <= confidence_threshold) continue;
    DetectionBox box;
    box.rect = cv::Rect2f(p[0] - p[2] / 2, p[1] - p[3] / 2, p[2], p[3]);
    box.confidence = confidence;
    box.class_id = static_cast<int>(best - (p + 5));
    classes[box.class_id].push_back(box);
  }
  const float scale = std::min(float(input_size.width) / image_size.width,
                               float(input_size.height) / image_size.height);
  const float pad_x = (input_size.width - scale * image_size.width) / 2;
  const float pad_y = (input_size.height - scale * image_size.height) / 2;
  std::vector<DetectionBox> result;
  for (auto& entry : classes) {
    auto& boxes = entry.second;
    std::stable_sort(boxes.begin(), boxes.end(), [](const DetectionBox& a,
                                                  const DetectionBox& b) {
      return a.confidence > b.confidence;
    });
    std::vector<bool> suppressed(boxes.size(), false);
    for (std::size_t i = 0; i < boxes.size(); ++i) {
      if (suppressed[i]) continue;
      const auto& rect = boxes[i].rect;
      for (std::size_t j = i + 1; j < boxes.size(); ++j) {
        if (suppressed[j]) continue;
        const float intersection = (rect & boxes[j].rect).area();
        const float union_area = rect.area() + boxes[j].rect.area() - intersection;
        if (union_area > 0 && intersection / union_area > nms_threshold)
          suppressed[j] = true;
      }
      // 先 NMS，再按原接口的 round + clip 语义映射至输入图像。
      const double x = std::round((rect.x - pad_x) / scale);
      const double y = std::round((rect.y - pad_y) / scale);
      const double w = std::round(rect.width / scale);
      const double h = std::round(rect.height / scale);
      const float left = std::max(0.0, std::min(double(image_size.width), x));
      const float top = std::max(0.0, std::min(double(image_size.height), y));
      const float right = std::max(0.0, std::min(double(image_size.width), x + w));
      const float bottom = std::max(0.0, std::min(double(image_size.height), y + h));
      if (right <= left || bottom <= top) continue;
      auto box = boxes[i];
      box.rect = cv::Rect2f(left, top, right - left, bottom - top);
      result.push_back(box);
    }
  }
  return result;
}
}  // namespace yolo_rknn
