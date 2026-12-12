#include "postprocess.h"
#include <gtest/gtest.h>
#include <limits>

using yolo_rknn::postprocess;

TEST(Postprocess, ConfidenceAndClassAwareNms) {
  const float p[] = {
    100, 100, 40, 40, 0.9F, 0.9F, 0.1F,
    101, 101, 40, 40, 0.8F, 0.9F, 0.1F,
    100, 100, 40, 40, 0.9F, 0.1F, 0.9F,
    200, 200, 40, 40, 0.2F, 0.9F, 0.1F};
  const auto result = postprocess(p, 4, 7, {640,480}, {640,480}, 0.3F, 0.3F);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_EQ(result[0].class_id, 0);
  EXPECT_EQ(result[1].class_id, 1);
  EXPECT_FLOAT_EQ(result[0].confidence, 0.9F * 0.9F);
  EXPECT_EQ(result[0].rect, cv::Rect2f(80,80,40,40));
}

TEST(Postprocess, LetterboxCoordinatesAndClipping) {
  const float p[] = {320,240,320,160,1,1, 0,80,80,80,1,1};
  const auto result = postprocess(p, 2, 6, {640,480}, {320,160}, 0.3F, 0.3F);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_EQ(result[0].rect, cv::Rect2f(80,40,160,80));
  EXPECT_EQ(result[1].rect, cv::Rect2f(0,0,20,20));
}

TEST(Postprocess, ThresholdAndInvalidValues) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float p[] = {100,100,40,40,1,0.3F, 100,100,40,40,nan,1,
                     100,100,-4,40,1,1, 900,900,10,10,1,1};
  EXPECT_TRUE(postprocess(p, 4, 6, {640,480}, {640,480}, 0.3F, 0.3F).empty());
}

TEST(Preprocess, NonContiguousRoiAndRgb) {
  cv::Mat parent(60,80,CV_8UC3,cv::Scalar(10,20,30));
  const cv::Mat roi = parent(cv::Rect(3,5,40,30));
  ASSERT_FALSE(roi.isContinuous());
  const auto view_result = yolo_rknn::preprocess(roi, {640,480});
  const auto clone_result = yolo_rknn::preprocess(roi.clone(), {640,480});
  EXPECT_EQ(cv::norm(view_result, clone_result, cv::NORM_INF), 0);
  EXPECT_EQ(view_result.at<cv::Vec3b>(240,320), cv::Vec3b(30,20,10));
  EXPECT_THROW(yolo_rknn::preprocess(cv::Mat(2,2,CV_8UC1), {640,480}), std::invalid_argument);
}
