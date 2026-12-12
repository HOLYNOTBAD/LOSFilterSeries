#pragma once
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <swarm_msgs/BoundingBoxSequence.h>
#include <swarm_msgs/BoundingBoxes.h>

#include <functional>
#include <memory>
#include <ostream>

#include "dc_mscekf/attitude_history.h"
#include "dc_mscekf/kinematics_history.h"
#include "dc_mscekf/msc_filter.h"

class BBoxMscEkfNode {
 public:
  explicit BBoxMscEkfNode(bool parameter_extension = false);
  virtual ~BBoxMscEkfNode() = default;

 protected:
  friend class OfflineReplayRunner;
  friend class NodeTestAccess;
  using Vector3 = Eigen::Vector3d;
  void imuCallback(const sensor_msgs::ImuConstPtr& msg);
  void poseCallback(const geometry_msgs::PoseStampedConstPtr& msg);
  // Extension hooks preserve the same sensor timing and replay order in both nodes.
  virtual void velocityCallback(const geometry_msgs::TwistStampedConstPtr&) {}
  virtual void afterObservation(bool, const ros::Time&) {}
  virtual void onLost() {}
  virtual void afterReset() {}
  virtual void appendDiagnostics(std::ostream&) const {}
  void bboxCallback(const swarm_msgs::BoundingBoxesConstPtr& msg);
  void outputTimerCallback(const ros::TimerEvent&);
  bool resetTrial(std_srvs::Trigger::Request&, std_srvs::Trigger::Response&);
  void processBBox(const swarm_msgs::BoundingBoxesConstPtr& msg);
  bool validateTimestamp(const ros::Time& input, ros::Time* validated) const;
  bool fresh(const ros::Time& now) const;
  bool cameraRotation(double time, Eigen::Matrix3d* R_wc, bool future = false) const;
  dc_mscekf::KinematicsProvider acceleration() const;
  bool makeBox(const dc_mscekf::MscFilter& filter, const Eigen::Matrix3d& R_wc,
               swarm_msgs::BoundingBox* box, double expand_sigma = 0) const;
  bool inImage(const Vector3& c) const;
  void publishRoi(const dc_mscekf::MscFilter& current, bool valid);
  void publishDiagnostics(const dc_mscekf::MscFilter& current, bool valid, bool in_image);
  double measurementQuality(const swarm_msgs::BoundingBox& box, const Eigen::Vector4d& edges,
                            double time);

  ros::NodeHandle nh_, pnh_;
  ros::Publisher bbox_pub_, bearing_pub_, timing_pub_, state_pub_, roi_pub_, sequence_pub_;
  ros::Subscriber bbox_sub_, imu_sub_, pose_sub_;
  ros::Timer output_timer_;
  ros::ServiceServer reset_service_;
  std::string input_topic_, imu_topic_, pose_topic_;
  std::string velocity_topic_;
  double output_rate_hz_ = 50;
  dc_mscekf::CameraModelConfig camera_;
  Eigen::Matrix3d R_bc_ = Eigen::Matrix3d::Identity();
  dc_mscekf::AttitudeHistory attitude_;
  dc_mscekf::KinematicsHistory kinematics_;
  dc_mscekf::MscFilter filter_;
  swarm_msgs::BoundingBoxesConstPtr pending_;
  swarm_msgs::BoundingBox box_template_;
  std_msgs::Header image_header_;
  bool has_template_ = false, use_pose_ = false, use_imu_ = true, use_image_stamp_ = true;
  bool receive_on_skew_ = true;
  double max_delay_ = .22, fallback_delay_ = .045, time_offset_ = 0, max_skew_ = 5;
  double max_imu_age_ = .08, future_tolerance_ = .02, anchor_advance_ = .3;
  double max_publish_coast_ = -1, lpf_hz_ = 20, margin_ = 2, kappa_ = .1;
  double sigma_center_ = 3, sigma_half_ = 10, sigma_bearing_ = .006;
  double min_quality_ = .25, reference_area_ = 26244, min_box_ = 8.1, min_confidence_ = .01;
  double jump_start_ = 1012.5, jump_full_ = 3645, last_quality_time_ = -1;
  Eigen::Vector2d last_center_ = Eigen::Vector2d::Zero();
  double roi_horizon_ = .08, sequence_horizon_ = .6, sequence_step_ = .005, roi_sigma_ = 2;
  Vector3 smoothed_accel_ = Vector3::Zero();
  ros::Time accel_stamp_;
  std::function<void(const swarm_msgs::BoundingBoxes&)> replay_output_observer_;
  std::function<void(const geometry_msgs::PointStamped&)> replay_bearing_observer_;
  std::function<void(const std_msgs::String&)> replay_timing_observer_, replay_state_observer_;
};
