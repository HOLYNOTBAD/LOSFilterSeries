#include "dc_mscekf/bbox_filter_node.h"

#include <iomanip>
#include <sstream>
#include <stdexcept>
using namespace dc_mscekf;
using namespace dc_mscekf::math;

BBoxMscEkfNode::BBoxMscEkfNode(bool parameter_extension) : nh_(), pnh_("~") {
  auto param = [&](const char* name, auto& value) { pnh_.param(name, value, value); };
  MscConfig c;
  param("msc_substep_s", c.substep_s);
  param("msc_fixed_substeps", c.fixed_substeps);
  param("msc_coupling", c.msc_coupling);
  param("ownship_accel", c.ownship_accel);
  param("estimate_delta", c.estimate_delta);
  param("q_u_min", c.q_u_min);
  param("q_eta_min", c.q_eta_min);
  param("q_lambda", c.q_lambda);
  param("q_delta", c.q_delta);
  param("sigma_target_accel", c.sigma_target_accel);
  param("sigma_ownship_accel", c.sigma_ownship_accel);
  param("s2_gyro_noise_std_rad_s", c.sigma_gyro);
  param("initial_eta_std", c.initial_eta_std);
  param("s2_initial_bearing_std_rad", c.initial_bearing_std);
  param("s2_initial_omega_std_rad_s", c.initial_u_std);
  param("delta_prior_mean", c.delta_prior_mean);
  param("delta_prior_std", c.delta_prior_std);
  param("nis_soft_quantile", c.nis_soft_quantile);
  param("reacquire_gate_quantile", c.reacquire_gate_quantile);
  param("coast_after_s", c.coast_after_s);
  param("lost_bearing_std_rad", c.lost_bearing_std);
  param("reacquire_confirm_n", c.reacquire_confirm_n);
  param("reacquire_window_s", c.reacquire_window_s);
  param("reacquire_max_rate_rad_s", c.reacquire_max_rate);
  filter_ = MscFilter(c);
  std::string requested_provider;
  if (!parameter_extension && pnh_.getParam("param_provider", requested_provider) &&
      requested_provider != "fixed")
    throw std::invalid_argument("dc_mscekf only supports param_provider=fixed; learned providers live in LosDreamer dc_mscekf_offline_nn_v1");
  pnh_.param<std::string>("input_topic", input_topic_, "/tracker/bbox_raw");
  pnh_.param<std::string>("imu_topic", imu_topic_, "/mavros/imu/data");
  pnh_.param<std::string>("pose_topic", pose_topic_, "/mavros/local_position/pose");
  param("output_rate_hz", output_rate_hz_);
  param("use_pose_attitude", use_pose_);
  param("use_imu_attitude", use_imu_);
  param("use_image_stamp", use_image_stamp_);
  param("max_delay_s", max_delay_);
  param("fallback_delay_s", fallback_delay_);
  nh_.param("/camera/time_offset", time_offset_, 0.0);
  param("cam_imu_time_offset_s", time_offset_);
  param("max_input_stamp_skew_s", max_skew_);
  param("use_receive_time_on_stamp_skew", receive_on_skew_);
  param("s2_max_imu_age_s", max_imu_age_);
  param("imu_future_tolerance_s", future_tolerance_);
  param("anchor_advance_s", anchor_advance_);
  param("max_publish_coast_s", max_publish_coast_);
  param("ownship_accel_lpf_hz", lpf_hz_);
  param("censor_margin_px", margin_);
  param("censor_half_visible_kappa", kappa_);
  param("edge_sigma_center_px", sigma_center_);
  param("edge_sigma_half_px", sigma_half_);
  param("sigma_bearing_meas_rad", sigma_bearing_);
  param("measurement_quality_min_weight", min_quality_);
  param("quality_reference_area_px2", reference_area_);
  param("min_box_size_px", min_box_);
  param("min_confidence_for_bearing", min_confidence_);
  param("quality_jump_rate_start_px_s", jump_start_);
  param("quality_jump_rate_full_px_s", jump_full_);
  param("roi_prediction_horizon_s", roi_horizon_);
  param("roi_prediction_sequence_horizon_s", sequence_horizon_);
  param("roi_prediction_sequence_step_s", sequence_step_);
  param("roi_sigma", roi_sigma_);
  AttitudeHistoryConfig history;
  param("attitude_buffer_s", history.buffer_duration_s);
  param("max_attitude_age_s", history.max_sample_age_s);
  history.buffer_duration_s = std::max(history.buffer_duration_s,
                                       max_delay_ + std::abs(time_offset_) + 1.0 / output_rate_hz_);
  attitude_.configure(history);
  kinematics_ = KinematicsHistory(ros::Duration(history.buffer_duration_s));
  if (!nh_.getParam("/camera/img_width", camera_.image_width) ||
      !nh_.getParam("/camera/img_height", camera_.image_height) ||
      !nh_.getParam("/camera/fx", camera_.fx) || !nh_.getParam("/camera/fy", camera_.fy) ||
      !nh_.getParam("/camera/cx", camera_.cx) || !nh_.getParam("/camera/cy", camera_.cy))
    throw std::runtime_error("missing /camera intrinsics");
  std::string distortion;
  nh_.param<std::string>("/camera/distortion_model", distortion, "none");
  if (distortion != "none" && !distortion.empty())
    throw std::runtime_error("MSC v4 currently requires pinhole images");
  std::vector<double> extrinsic;
  if (!nh_.getParam("/camera/R_cam_body", extrinsic) || extrinsic.size() != 9)
    throw std::runtime_error("invalid /camera/R_cam_body");
  for (int i = 0; i < 9; ++i) R_bc_(i / 3, i % 3) = extrinsic[i];
  if (!R_bc_.allFinite() ||
      (R_bc_.transpose() * R_bc_ - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      R_bc_.determinant() < 0 ||
      !(camera_.fx > 0 && camera_.fy > 0 && output_rate_hz_ > 0 && sequence_step_ > 0 &&
        max_delay_ >= 0 && sigma_half_ > 0))
    throw std::runtime_error("invalid MSC camera or timing parameters");
  camera_.clip_output_to_image = false;
  auto topic = [&](const char* key, const char* fallback) {
    std::string s;
    pnh_.param<std::string>(key, s, fallback);
    return s;
  };
  bbox_pub_ =
      nh_.advertise<swarm_msgs::BoundingBoxes>(topic("output_topic", "/offline/dc_s2ekf/bbox"), 10);
  bearing_pub_ =
      nh_.advertise<geometry_msgs::PointStamped>("/offline/dc_s2ekf/internal_bearing", 10);
  timing_pub_ = nh_.advertise<std_msgs::String>("/offline/dc_s2ekf/timing", 100);
  state_pub_ = nh_.advertise<std_msgs::String>("/offline/dc_s2ekf/msc_state", 100);
  roi_pub_ = nh_.advertise<swarm_msgs::BoundingBoxes>(
      topic("roi_prediction_topic", "/offline/dc_s2ekf/bbox_roi_prediction"), 10);
  sequence_pub_ = nh_.advertise<swarm_msgs::BoundingBoxSequence>(
      topic("roi_prediction_sequence_topic", "/offline/dc_s2ekf/bbox_roi_prediction_sequence"), 10);
  bbox_sub_ = nh_.subscribe(input_topic_, 10, &BBoxMscEkfNode::bboxCallback, this);
  imu_sub_ = nh_.subscribe(imu_topic_, 100, &BBoxMscEkfNode::imuCallback, this);
  pose_sub_ = nh_.subscribe(pose_topic_, 100, &BBoxMscEkfNode::poseCallback, this);
  output_timer_ = nh_.createTimer(ros::Duration(1 / output_rate_hz_),
                                  &BBoxMscEkfNode::outputTimerCallback, this);
  reset_service_ = pnh_.advertiseService("reset_trial", &BBoxMscEkfNode::resetTrial, this);
  ROS_INFO_STREAM("MSC: coupling=" << c.msc_coupling << " ownship_accel=" << c.ownship_accel
                                      << " estimate_delta=" << c.estimate_delta);
}

bool BBoxMscEkfNode::validateTimestamp(const ros::Time& input, ros::Time* validated) const {
  const auto now = ros::Time::now();
  if (input.isZero()) {
    *validated = now;
    return !now.isZero();
  }
  if (now.isZero() || std::abs(timeDeltaSec(input, now)) <= max_skew_) {
    *validated = input;
    return true;
  }
  if (receive_on_skew_) {
    *validated = now;
    return true;
  }
  return false;
}
void BBoxMscEkfNode::poseCallback(const geometry_msgs::PoseStampedConstPtr& msg) {
  if (!msg || !use_pose_) return;
  const auto& q = msg->pose.orientation;
  if (!Eigen::Vector4d(q.w, q.x, q.y, q.z).allFinite()) return;
  ros::Time stamp;
  if (validateTimestamp(msg->header.stamp, &stamp)) attitude_.pushPose(stamp, fromMsg(q));
}
void BBoxMscEkfNode::imuCallback(const sensor_msgs::ImuConstPtr& msg) {
  if (!msg) return;
  const auto& q = msg->orientation;
  const auto& w = msg->angular_velocity;
  const auto& f = msg->linear_acceleration;
  const Eigen::Vector4d quat(q.w, q.x, q.y, q.z);
  const Vector3 rate(w.x, w.y, w.z), force(f.x, f.y, f.z);
  if (!quat.allFinite() || quat.norm() < 1e-8 || !rate.allFinite() ||
      msg->orientation_covariance[0] == -1)
    return;
  ros::Time stamp;
  if (!validateTimestamp(msg->header.stamp, &stamp)) return;
  if (attitude_.hasImuRate() && stamp <= attitude_.lastImuStamp()) return;
  attitude_.pushImu(stamp, fromMsg(q), fromEigen(rate), use_imu_);
  if (!force.allFinite() || msg->linear_acceleration_covariance[0] == -1) return;
  const Vector3 accel = quatToMatrix(fromMsg(q)) * force + Vector3(0, 0, -9.80665);
  const double dt = accel_stamp_.isZero() ? 0 : timeDeltaSec(stamp, accel_stamp_);
  const double alpha = dt > 0 && lpf_hz_ > 0 ? 1 - std::exp(-2 * M_PI * lpf_hz_ * dt) : 1;
  smoothed_accel_ += alpha * (accel - smoothed_accel_);
  kinematics_.push(stamp, smoothed_accel_);
  accel_stamp_ = stamp;
}
bool BBoxMscEkfNode::fresh(const ros::Time& now) const {
  if (!attitude_.hasImuRate()) return false;
  const double age = timeDeltaSec(now, attitude_.lastImuStamp());
  if (age < -future_tolerance_ || age > max_imu_age_) return false;
  return !filter_.config().ownship_accel ||
         (!accel_stamp_.isZero() && timeDeltaSec(now, accel_stamp_) <= max_imu_age_);
}
KinematicsProvider BBoxMscEkfNode::acceleration() const {
  return [this](double t, Vector3& a) {
    ros::Time stamp;
    stamp.fromSec(t);
    return kinematics_.accelAt(stamp, a) != AccelLookup::Empty;
  };
}
bool BBoxMscEkfNode::cameraRotation(double t, Eigen::Matrix3d* R_wc, bool future) const {
  ros::Time stamp;
  stamp.fromSec(t);
  Quat q;
  if (future && stamp > ros::Time::now()) {
    if (!attitude_.attitudeAt(ros::Time::now(), &q)) return false;
    const Vector3 rate = toEigen(attitude_.lastImuRate());
    const double angle = rate.norm() * timeDeltaSec(stamp, ros::Time::now());
    Eigen::Matrix3d delta = Eigen::Matrix3d::Identity();
    if (rate.norm() > 1e-12) delta = Eigen::AngleAxisd(angle, rate.normalized()).toRotationMatrix();
    *R_wc = quatToMatrix(q) * delta * R_bc_;
    return true;
  }
  if (!attitude_.attitudeAt(stamp, &q)) return false;
  *R_wc = quatToMatrix(q) * R_bc_;
  return true;
}
void BBoxMscEkfNode::bboxCallback(const swarm_msgs::BoundingBoxesConstPtr& msg) {
  if (!msg) return;
  auto copy = boost::make_shared<swarm_msgs::BoundingBoxes>(*msg);
  if (!copy->bounding_boxes.empty()) {
    auto& b = copy->bounding_boxes.front();
    EdgeMeasurement m;
    if (!std::isfinite(b.probability) ||
        !classifyCensoring(Edges4(b.xmin, b.xmax, b.ymin, b.ymax),
                           {0., double(camera_.image_width), 0., double(camera_.image_height)},
                           margin_, kappa_, &m))
      copy->bounding_boxes.clear();
    else {
      b.xmin = m.edges[0];
      b.xmax = m.edges[1];
      b.ymin = m.edges[2];
      b.ymax = m.edges[3];
    }
  }
  pending_ = copy;
}
double BBoxMscEkfNode::measurementQuality(const swarm_msgs::BoundingBox& b, const Edges4& e,
                                              double time) {
  const double area = (e[1] - e[0]) * (e[3] - e[2]);
  const double wa = clamp(smoothstep(min_box_ * min_box_, reference_area_, area), min_quality_, 1);
  const double wc = clamp(smoothstep(min_confidence_, 1, b.probability), min_quality_, 1);
  const Eigen::Vector2d center((e[0] + e[1]) / 2, (e[2] + e[3]) / 2);
  double wj = 1;
  if (last_quality_time_ >= 0 && time > last_quality_time_) {
    const double rate = (center - last_center_).norm() / (time - last_quality_time_);
    wj = 1 - (1 - min_quality_) * smoothstep(jump_start_, jump_full_, rate);
  }
  last_center_ = center;
  last_quality_time_ = time;
  return clamp(wa * wc * wj, min_quality_, 1);
}
void BBoxMscEkfNode::processBBox(const swarm_msgs::BoundingBoxesConstPtr& msg) {
  if (msg->bounding_boxes.empty()) return;
  const auto now = ros::Time::now();
  auto stamp = shiftedTime(now, -fallback_delay_);
  const double delay = timeDeltaSec(now, msg->image_header.stamp);
  const bool use_image =
      use_image_stamp_ && !msg->image_header.stamp.isZero() && delay >= 0 && delay <= max_delay_;
  if (use_image) stamp = msg->image_header.stamp;
  const auto effective = shiftedTime(stamp, time_offset_);
  bool accepted = false;
  Eigen::Matrix3d R_wc;
  EdgeMeasurement m;
  const auto& b = msg->bounding_boxes.front();
  if (effective <= now && fresh(now) && cameraRotation(effective.toSec(), &R_wc) &&
      classifyCensoring(Edges4(b.xmin, b.xmax, b.ymin, b.ymax),
                        {0., double(camera_.image_width), 0., double(camera_.image_height)},
                        margin_, kappa_, &m)) {
    const double quality = measurementQuality(b, m.edges, effective.toSec());
    const double aspect =
        std::sqrt(clamp((m.edges[1] - m.edges[0]) / (m.edges[3] - m.edges[2]), .25, 4));
    const double sx =
        std::max(sigma_center_ * clamp(aspect, .7, 1.8), .5 * sigma_bearing_ * camera_.fx) /
        std::sqrt(quality);
    const double sy =
        std::max(sigma_center_ * clamp(1 / aspect, .7, 1.8), .5 * sigma_bearing_ * camera_.fy) /
        std::sqrt(quality);
    m.R = edgeNoise(sx, sy, sigma_half_);
    m.confidence = b.probability;
    accepted =
        filter_.observe(m, R_wc.transpose(), camera_, effective.toSec(), acceleration()).accepted;
    afterObservation(accepted, effective);
    if (accepted) {
      box_template_ = b;
      has_template_ = true;
      image_header_ = msg->image_header;
    }
  }
  std::ostringstream text;
  text << "{\"process_time_ns\":" << now.toNSec()
       << ",\"input_header_time_ns\":" << msg->header.stamp.toNSec()
       << ",\"image_time_ns\":" << msg->image_header.stamp.toNSec()
       << ",\"measurement_time_ns\":" << stamp.toNSec()
       << ",\"effective_measurement_time_ns\":" << effective.toNSec() << ",\"time_reason\":\""
       << (use_image ? "image_stamp" : "fallback_delay")
       << "\",\"compensated_valid\":" << (accepted ? "true" : "false") << "}";
  std_msgs::String output;
  output.data = text.str();
  timing_pub_.publish(output);
  if (replay_timing_observer_) replay_timing_observer_(output);
}
bool BBoxMscEkfNode::inImage(const Vector3& c) const {
  if (c.z() <= 0) return false;
  const double x = camera_.cx + camera_.fx * c.x() / c.z(),
               y = camera_.cy + camera_.fy * c.y() / c.z();
  return x >= 0 && x < camera_.image_width && y >= 0 && y < camera_.image_height;
}
bool BBoxMscEkfNode::makeBox(const MscFilter& f, const Eigen::Matrix3d& R_wc,
                                 swarm_msgs::BoundingBox* b, double sigma) const {
  const auto& x = f.state();
  const auto p = predictEdges(R_wc.transpose() * x.b, x.lambda, camera_);
  if (!has_template_ || !std::all_of(p.valid.begin(), p.valid.end(), [](bool v) { return v; }))
    return false;
  Edges4 e = p.edges;
  if (sigma > 0) {
    const auto H = edgeJacobian(x.b, x.E, x.lambda, R_wc.transpose(), camera_);
    const Eigen::Vector4d variance = (H * x.P * H.transpose()).diagonal();
    for (int i = 0; i < 4; ++i)
      e[i] += (i % 2 ? 1 : -1) * sigma * std::sqrt(std::max(0., variance[i]));
  }
  if (!e.allFinite() || e.cwiseAbs().maxCoeff() > 9e15) return false;
  *b = box_template_;
  b->xmin = std::llround(e[0]);
  b->xmax = std::llround(e[1]);
  b->ymin = std::llround(e[2]);
  b->ymax = std::llround(e[3]);
  b->a = e[1] - e[0];
  b->b = e[3] - e[2];
  return true;
}
void BBoxMscEkfNode::outputTimerCallback(const ros::TimerEvent&) {
  if (pending_) {
    const auto msg = pending_;
    pending_.reset();
    processBBox(msg);
  }
  const auto now = ros::Time::now();
  // 将锚点移到可接受延迟之前；摄像头/IMU 负时偏也要覆盖。
  const double anchor = now.toSec() - max_delay_ - std::max(0., -time_offset_);
  if (filter_.initialized() && now.toSec() - filter_.time() > anchor_advance_ &&
      anchor > filter_.time() && fresh(now))
    filter_.propagate(anchor, acceleration());
  MscFilter current = filter_;
  current.setPredictionTrace(true);
  Eigen::Matrix3d R_wc = Eigen::Matrix3d::Identity();
  bool valid = current.initialized() && fresh(now) &&
               current.propagate(now.toSec(), acceleration()) && cameraRotation(now.toSec(), &R_wc);
  if (valid && current.status() == TrackStatus::LOST) {
    filter_.markLost();
    onLost();
    valid = false;
  }
  const Vector3 c = R_wc.transpose() * current.state().b;
  const bool visible = valid && inImage(c);
  swarm_msgs::BoundingBoxes boxes;
  boxes.header.stamp = now;
  boxes.image_header = image_header_;
  if (valid &&
      (max_publish_coast_ < 0 || now.toSec() - filter_.lastSuccessTime() <= max_publish_coast_)) {
    swarm_msgs::BoundingBox b;
    if (makeBox(current, R_wc, &b)) boxes.bounding_boxes.push_back(b);
  }
  geometry_msgs::PointStamped bearing;
  bearing.header = boxes.header;
  bearing.header.frame_id = "camera_optical";
  // NaN 明确表示该输出时刻无效，保证离线有效率的分母包含丢失帧。
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  bearing.point.x = valid ? c.x() : invalid;
  bearing.point.y = valid ? c.y() : invalid;
  bearing.point.z = valid ? c.z() : invalid;
  bbox_pub_.publish(boxes);
  bearing_pub_.publish(bearing);
  if (replay_output_observer_) replay_output_observer_(boxes);
  if (replay_bearing_observer_) replay_bearing_observer_(bearing);
  publishDiagnostics(current, valid, visible);
  publishRoi(current, visible);
}
void BBoxMscEkfNode::publishDiagnostics(const MscFilter& current, bool valid, bool visible) {
  const auto& x = current.state();
  const auto& d = filter_.diagnostics();
  std::ostringstream text;
  text << std::setprecision(15) << "{\"time_ns\":" << ros::Time::now().toNSec() << ",\"status\":\""
       << statusName(current.status(visible)) << "\",\"valid\":" << (valid ? "true" : "false")
       << ",\"eta\":" << x.eta << ",\"lambda\":" << x.lambda << ",\"delta\":" << x.delta
       << ",\"r\":";
  const double range = std::exp(x.delta - x.lambda);
  if (std::isfinite(range))
    text << range;
  else
    text << "null";
  text << ",\"P_diagonal\":[";
  for (int i = 0; i < 7; ++i) {
    if (i) text << ",";
    text << x.P(i, i);
  }
  text << "]";
  // Preserve the full bearing marginal and tangent basis for native replay
  // NEES/coverage metrics; diagonal entries alone cannot recover the ellipse.
  text << ",\"bearing_w\":[" << x.b.x() << ',' << x.b.y() << ',' << x.b.z()
       << "],\"u_w\":[" << x.u.x() << ',' << x.u.y() << ',' << x.u.z()
       << "],\"basis_w\":[";
  for (int i = 0; i < 3; ++i) {
    if (i) text << ',';
    text << '[' << x.E(i, 0) << ',' << x.E(i, 1) << ']';
  }
  text << "],\"bearing_covariance\":[[" << x.P(0, 0) << ',' << x.P(0, 1)
       << "],[" << x.P(1, 0) << ',' << x.P(1, 1) << "]]";
  text << ",\"q_u_min\":" << filter_.config().q_u_min
       << ",\"msc_coupling\":" << (filter_.config().msc_coupling ? "true" : "false")
       << ",\"ownship_accel\":" << (filter_.config().ownship_accel ? "true" : "false")
       << ",\"nis\":" << d.nis << ",\"equality_count\":" << d.equality_count << ",\"used_edges\":[";
  for (int i = 0; i < 4; ++i) {
    if (i) text << ",";
    text << (d.used[i] ? "true" : "false");
  }
  text << "],\"inequality_edges\":[";
  for (int i = 0; i < 4; ++i) {
    if (i) text << ",";
    text << (d.inequality[i] ? "true" : "false");
  }
  text << "],\"initializations\":" << filter_.initializationCount()
       << ",\"anchor_time_s\":" << filter_.time();
  appendDiagnostics(text);
  text << "}";
  std_msgs::String output;
  output.data = text.str();
  state_pub_.publish(output);
  if (replay_state_observer_) replay_state_observer_(output);
}
void BBoxMscEkfNode::publishRoi(const MscFilter& current, bool valid) {
  if (roi_pub_.getNumSubscribers() == 0 && sequence_pub_.getNumSubscribers() == 0) return;
  const auto now = ros::Time::now();
  swarm_msgs::BoundingBoxSequence sequence;
  sequence.header.stamp = now;
  swarm_msgs::BoundingBoxes single;
  single.header.stamp = shiftedTime(now, roi_horizon_);
  single.image_header = single.header;
  if (valid) {
    MscFilter future = current;
    const int n = static_cast<int>(std::ceil(sequence_horizon_ / sequence_step_));
    for (int i = 0; i <= n; ++i) {
      const double t = now.toSec() + std::min(sequence_horizon_, i * sequence_step_);
      Eigen::Matrix3d R_wc;
      if (!future.propagate(t, acceleration()) || !cameraRotation(t, &R_wc, true)) break;
      if (future.status() == TrackStatus::LOST || !inImage(R_wc.transpose() * future.state().b))
        continue;
      swarm_msgs::TimedBoundingBox item;
      item.predicted_time.fromSec(t);
      if (makeBox(future, R_wc, &item.bbox, roi_sigma_)) sequence.predictions.push_back(item);
    }
    MscFilter one = current;
    Eigen::Matrix3d R_wc;
    if (one.propagate(single.header.stamp.toSec(), acceleration()) &&
        cameraRotation(one.time(), &R_wc, true) && one.status() != TrackStatus::LOST &&
        inImage(R_wc.transpose() * one.state().b)) {
      swarm_msgs::BoundingBox b;
      if (makeBox(one, R_wc, &b, roi_sigma_)) single.bounding_boxes.push_back(b);
    }
  }
  sequence_pub_.publish(sequence);
  roi_pub_.publish(single);
}
bool BBoxMscEkfNode::resetTrial(std_srvs::Trigger::Request&,
                                    std_srvs::Trigger::Response& response) {
  filter_.reset();
  afterReset();
  pending_.reset();
  kinematics_.clear();
  attitude_ = AttitudeHistory{};
  AttitudeHistoryConfig cfg;
  pnh_.param("attitude_buffer_s", cfg.buffer_duration_s, 1.0);
  pnh_.param("max_attitude_age_s", cfg.max_sample_age_s, .25);
  cfg.buffer_duration_s =
      std::max(cfg.buffer_duration_s, max_delay_ + std::abs(time_offset_) + 1 / output_rate_hz_);
  attitude_.configure(cfg);
  smoothed_accel_.setZero();
  accel_stamp_ = ros::Time();
  has_template_ = false;
  last_quality_time_ = -1;
  image_header_ = std_msgs::Header{};
  response.success = true;
  response.message = "MSC trial and sensor histories cleared";
  return true;
}
