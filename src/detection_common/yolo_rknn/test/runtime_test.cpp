#include <yolo_rknn/yolo_detector.h>
#include <gtest/gtest.h>
#include <cstdio>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <unistd.h>

extern "C" { extern int mock_contexts, mock_outputs, mock_failure, mock_runs; }
class Runtime : public ::testing::Test {
 protected:
  std::string file;
  void SetUp() override {
    char path[] = "/tmp/yolo-rknn-test-XXXXXX";
    int fd = mkstemp(path);
    ASSERT_GE(fd, 0);
    close(fd);
    file = path;
    std::ofstream(file) << "test fixture";
    mock_failure = mock_runs = 0;
  }
  void TearDown() override {
    std::remove(file.c_str());
    EXPECT_EQ(mock_contexts, 0);
    EXPECT_EQ(mock_outputs, 0);
  }
};

TEST_F(Runtime, InputAndRepeatedInference) {
  yolo_rknn::YoloDetector detector(file);
  EXPECT_TRUE(detector.detect(cv::Mat()).empty());
  EXPECT_EQ(mock_runs, 0);
  cv::Mat parent(170,330,CV_8UC3,cv::Scalar(1,2,3));
  auto roi = parent(cv::Rect(3,5,320,160));
  for (int i = 0; i < 3; ++i) {
    const auto result = detector.detect(roi);
    ASSERT_EQ(result.size(), 1U);
    EXPECT_EQ(result[0].rect, cv::Rect2f(80,40,160,80));
    EXPECT_EQ(mock_outputs, 0);
  }
  EXPECT_EQ(mock_runs, 3);
  EXPECT_STREQ(detector.platformName(), "RK3588/RKNN");
  EXPECT_THROW(detector.detect(cv::Mat(3,3,CV_8UC1)), std::invalid_argument);
}
TEST_F(Runtime, ConstructorFailureReleasesContext) {
  mock_failure = 1;
  EXPECT_THROW(yolo_rknn::YoloDetector detector(file), std::runtime_error);
}
TEST_F(Runtime, InferenceFailuresReleaseOutputs) {
  yolo_rknn::YoloDetector detector(file);
  const cv::Mat image(30,40,CV_8UC3);
  for (int failure = 2; failure <= 4; ++failure) {
    mock_failure = failure;
    EXPECT_THROW(detector.detect(image), std::runtime_error);
    EXPECT_EQ(mock_outputs, 0);
  }
  mock_failure = 0;
  EXPECT_EQ(detector.detect(image).size(), 1U);
}
TEST_F(Runtime, InvalidArgumentsDoNotCreateContext) {
  EXPECT_THROW(yolo_rknn::YoloDetector detector(""), std::invalid_argument);
  EXPECT_THROW(yolo_rknn::YoloDetector detector(file, -1), std::invalid_argument);
  EXPECT_THROW(yolo_rknn::YoloDetector detector(file, 0.3F,
      std::numeric_limits<float>::quiet_NaN()), std::invalid_argument);
  EXPECT_THROW(yolo_rknn::YoloDetector detector(file + ".absent"), std::runtime_error);
}
