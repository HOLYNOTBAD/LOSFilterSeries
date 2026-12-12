#include <limits>

#include <gtest/gtest.h>

#include "dc_mscekf/kinematics_history.h"

namespace dc_mscekf {
namespace {

TEST(KinematicsHistoryTest, RequiresPositiveWindow) {
  EXPECT_THROW(KinematicsHistory{ros::Duration(0)}, std::invalid_argument);
  EXPECT_THROW(KinematicsHistory{ros::Duration(-1)}, std::invalid_argument);
}

TEST(KinematicsHistoryTest, EmptyAndSingleSample) {
  KinematicsHistory history;
  Eigen::Vector3d result(2, 3, 4);
  EXPECT_EQ(AccelLookup::Empty, history.accelAt(ros::Time(1), result));
  EXPECT_EQ(Eigen::Vector3d(2, 3, 4), result);
  const Eigen::Vector3d value(1, -2, 3);
  ASSERT_TRUE(history.push(ros::Time(1), value));
  EXPECT_EQ(AccelLookup::HeldBefore, history.accelAt(ros::Time(0), result));
  EXPECT_EQ(value, result);
  EXPECT_EQ(AccelLookup::InRange, history.accelAt(ros::Time(1), result));
  EXPECT_EQ(value, result);
  EXPECT_EQ(AccelLookup::HeldAfter, history.accelAt(ros::Time(2), result));
  EXPECT_EQ(value, result);
}

TEST(KinematicsHistoryTest, InterpolatesNanosecondOffsetsAtEpochTimestamps) {
  KinematicsHistory history;
  const unsigned int epoch = 1700000000;
  ASSERT_TRUE(history.push(ros::Time(epoch, 0), {0, 5, -4}));
  ASSERT_TRUE(history.push(ros::Time(epoch, 8), {16, 9, 4}));
  Eigen::Vector3d result;
  EXPECT_EQ(AccelLookup::InRange, history.accelAt(ros::Time(epoch, 2), result));
  EXPECT_EQ(Eigen::Vector3d(4, 6, -2), result);
}

TEST(KinematicsHistoryTest, KeepsLeftNeighbourOfWindowBoundary) {
  KinematicsHistory history(ros::Duration(1));
  for (unsigned int ms : {0, 40, 800, 1250}) {
    ASSERT_TRUE(history.push(ros::Time(ms / 1000, (ms % 1000) * 1000000),
                             Eigen::Vector3d::Constant(ms)));
  }
  Eigen::Vector3d result;
  EXPECT_EQ(AccelLookup::HeldBefore, history.accelAt(ros::Time(0), result));
  EXPECT_EQ(Eigen::Vector3d::Constant(40), result);
  EXPECT_EQ(AccelLookup::InRange, history.accelAt(ros::Time(0, 250000000), result));
  EXPECT_TRUE(result.isApprox(Eigen::Vector3d::Constant(250)));
}

TEST(KinematicsHistoryTest, ReplacesDuplicateAndRejectsMalformedOrOlderSamples) {
  KinematicsHistory history;
  ASSERT_TRUE(history.push(ros::Time(2), {1, 2, 3}));
  ASSERT_TRUE(history.push(ros::Time(2), {4, 5, 6}));
  EXPECT_FALSE(history.push(ros::Time(1), {9, 9, 9}));
  EXPECT_FALSE(history.push(ros::Time(2), {0, std::numeric_limits<double>::quiet_NaN(), 0}));
  EXPECT_FALSE(history.push(ros::Time(3), {0, 0, std::numeric_limits<double>::infinity()}));
  Eigen::Vector3d result;
  EXPECT_EQ(AccelLookup::HeldAfter, history.accelAt(ros::Time(3), result));
  EXPECT_EQ(Eigen::Vector3d(4, 5, 6), result);
  history.clear();
  EXPECT_EQ(AccelLookup::Empty, history.accelAt(ros::Time(2), result));
  EXPECT_TRUE(history.push(ros::Time(0), {0, 0, 0}));
}

}  // namespace
}  // namespace dc_mscekf

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
