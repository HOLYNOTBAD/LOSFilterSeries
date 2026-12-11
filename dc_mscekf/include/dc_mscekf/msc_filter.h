#pragma once

#include <deque>
#include <functional>

#include "dc_mscekf/sphere_edge_model.h"
#include "dc_mscekf/process_params.h"

namespace dc_mscekf {
using KinematicsProvider = std::function<bool(double, Vector3&)>;
enum class TrackStatus { UNINIT, TRACKING, COAST_IN_VIEW, COAST_OUT_OF_VIEW, LOST };
enum class UpdateMode { Tracking, Reacquire };
const char* statusName(TrackStatus status);

struct MscConfig {
  double substep_s = 0.005;
  bool fixed_substeps = false;  // Phase 2: fixed steps plus final remainder.
  bool msc_coupling = false, ownship_accel = false, estimate_delta = false;
  double q_u_min = 1.4, q_eta_min = 1e-10, q_lambda = 1e-4, q_delta = 0;
  double sigma_target_accel = 0, sigma_ownship_accel = 0.5, sigma_gyro = 0.01;
  double initial_bearing_std = 0.2, initial_u_std = 0.5, initial_eta_std = 1e-5;
  double delta_prior_mean = -1.20, delta_prior_std = 0.65;
  double nis_soft_quantile = 0.99, reacquire_gate_quantile = 0.997;
  double coast_after_s = 0.1, lost_bearing_std = 0.35;
  int reacquire_confirm_n = 3;
  double reacquire_window_s = 0.5, reacquire_max_rate = 2.0;
  bool geometryOnly() const { return !msc_coupling && !ownship_accel; }
};
struct MscState {
  Vector3 b = Vector3::UnitZ(), u = Vector3::Zero();
  Basis E = tangentBasis(Vector3::UnitZ());
  double eta = 0, lambda = -4.6, delta = -1.20;
  MscCovariance P = MscCovariance::Zero();
};
struct UpdateResult {
  bool accepted = false, gated = false, reinitialized = false;
  double nis = 0;
  int equality_count = 0;
  std::array<bool, 4> used{{false, false, false, false}}, inequality{{false, false, false, false}};
  std::array<double, 4> y{{0, 0, 0, 0}}, S_diag{{0, 0, 0, 0}};
  double confidence = 1.0, gap_s = 0.0;
};
struct TraceEvent {
  std::string kind;
  double t0 = 0, t1 = 0;
  MscState prior, post;
  ProcessParams params;
  UpdateResult report;
  EdgeMeasurement measurement;
  CameraModelConfig camera;
  Eigen::Matrix3d R_cw = Eigen::Matrix3d::Identity();
  std::vector<std::array<double, 4>> acceleration;
  bool covariance = true, reacquire = false, preserve_delta = false, prediction = false;
  InitResult initial;
  Vector3 initial_velocity = Vector3::Zero();
  double delta_mean = 0, delta_std = 0;
};

// 无订阅的核心；time 是与输入一致的 ROS 秒，后验锚点与最后成功观测时间分开。
class MscFilter {
 public:
  explicit MscFilter(const MscConfig& config = MscConfig{});
  void reset();
  void initialize(const InitResult& initial, double stamp, bool preserve_delta = false,
                  const Vector3& velocity = Vector3::Zero());
  bool propagate(double stamp, const KinematicsProvider& accel = {}, bool covariance = true);
  MscFilter predictCopy(double stamp, const KinematicsProvider& accel = {},
                        bool covariance = true) const;
  UpdateResult update(const EdgeMeasurement& measurement, const Eigen::Matrix3d& R_cw,
                      const CameraModelConfig& camera, UpdateMode mode);
  UpdateResult observe(const EdgeMeasurement& measurement, const Eigen::Matrix3d& R_cw,
                       const CameraModelConfig& camera, double stamp,
                       const KinematicsProvider& accel = {});
  TrackStatus status(bool in_image = true) const;
  void markLost() {
    lost_ = true;
    candidates_.clear();
  }
  double bearingStd() const;
  bool initialized() const { return initialized_; }
  double time() const { return time_; }
  double lastSuccessTime() const { return last_success_; }
  int initializationCount() const { return initialization_count_; }
  const MscState& state() const { return state_; }
  const MscConfig& config() const { return config_; }
  const UpdateResult& diagnostics() const { return diagnostics_; }
  void setProcessParams(const ProcessParams& params);
  const ProcessParams& processParams() const { return params_; }
  bool applyDeltaPrior(double mean, double std);
  bool deltaPriorApplied() const { return delta_prior_applied_; }
  using TraceSink = std::function<void(const TraceEvent&)>;
  void setTraceSink(TraceSink sink) { trace_sink_ = std::move(sink); }
  void setPredictionTrace(bool value) { trace_prediction_ = value; }
  // 纯数学接口供差分、真值初始化和坐标系回归使用。
  static MscCovariance processJacobian(const MscState& state, const Vector3& accel,
                                       const MscConfig& config);
  static MscError drift(const MscState& state, const Vector3& accel, const MscConfig& config);
  static void inject(MscState* state, const MscError& error);
  static void step(MscState* state, double h, const Vector3& accel, const MscConfig& config,
                   bool covariance = true, const ProcessParams& params = ProcessParams{});
  void setState(const MscState& state, double stamp);

 private:
  struct Candidate {
    InitResult init;
    double time;
  };
  MscConfig config_;
  MscState state_;
  double time_ = 0, last_success_ = 0;
  bool initialized_ = false, lost_ = false;
  int initialization_count_ = 0;
  std::deque<Candidate> candidates_;
  UpdateResult diagnostics_;
  ProcessParams params_;
  bool delta_prior_applied_ = false;
  TraceSink trace_sink_;
  bool trace_prediction_ = false;
};
}  // namespace dc_mscekf
