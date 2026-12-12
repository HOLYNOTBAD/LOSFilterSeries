#include <yolo_rknn/yolo_detector.h>
#include <opencv2/imgcodecs.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: yolo_rknn_image model.rknn image.jpg\n";
    return 2;
  }
  try {
    const auto image = cv::imread(argv[2]);
    if (image.empty()) throw std::runtime_error("Cannot read input image");
    yolo_rknn::YoloDetector detector(argv[1]);
    for (const auto& box : detector.detect(image))
      std::cout << box.class_id << ' ' << box.confidence << ' ' << box.rect.x
                << ' ' << box.rect.y << ' ' << box.rect.width << ' ' << box.rect.height << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
