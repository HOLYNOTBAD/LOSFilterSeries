#include "dc_mscekf/msc_filter.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <boost/math/distributions/chi_squared.hpp>
#include <stdexcept>

namespace dc_mscekf {
namespace {
double gate(int dimension, double probability) {
  return boost::math::quantile(boost::math::chi_squared(dimension), probability);
}
void transport(MscState* x, const Vector3& b) {
  const Eigen::Matrix3d rotation = Eigen::Quaterniond::FromTwoVectors(x->b, b).toRotationMatrix();
  x->u = rotation * x->u;
  x->E = rotation * x->E;
  x->b = b;
  x->u -= b.dot(x->u) * b;
}
bool finite(const MscState& x) {
  return x.b.allFinite() && x.u.allFinite() && x.E.allFinite() && x.P.allFinite() &&
         std::isfinite(x.eta) && std::isfinite(x.lambda) && std::isfinite(x.delta);
}
}  // namespace
const char* statusName(TrackStatus s) {
  switch (s) {
    case TrackStatus::UNINIT:
      return "UNINIT";
    case TrackStatus::TRACKING:
      return "TRACKING";
    case TrackStatus::COAST_IN_VIEW:
      return "COAST_IN_VIEW";
    case TrackStatus::COAST_OUT_OF_VIEW:
      return "COAST_OUT_OF_VIEW";
    case TrackStatus::LOST:
      return "LOST";
  }
  return "UNINIT";
}
MscFilter::MscFilter(const MscConfig& config) : config_(config) {
  for (double value : {config.q_u_min, config.q_eta_min, config.q_lambda, config.q_delta,
                       config.sigma_target_accel, config.sigma_ownship_accel, config.sigma_gyro,
                       config.initial_bearing_std, config.initial_u_std, config.initial_eta_std,
                       config.delta_prior_std, config.coast_after_s, config.lost_bearing_std,
                       config.reacquire_window_s, config.reacquire_max_rate}) {
    if (!std::isfinite(value) || value < 0)
      throw std::invalid_argument("MSC noise and limits must be finite and nonnegative");
  }
  if (!std::isfinite(config.delta_prior_mean)) throw std::invalid_argument("invalid radius prior");
  if (!(config.substep_s > 0 && std::isfinite(config.substep_s)) ||
      !(config.nis_soft_quantile > 0 && config.nis_soft_quantile < 1) ||
      !(config.reacquire_gate_quantile > 0 && config.reacquire_gate_quantile < 1) ||
      config.reacquire_confirm_n < 2)
    throw std::invalid_argument("invalid MSC configuration");
}
void MscFilter::reset() {
  state_ = MscState{};
  time_ = last_success_ = 0;
  initialized_ = lost_ = false;
  initialization_count_ = 0;
  candidates_.clear();
  diagnostics_ = UpdateResult{};
  params_ = ProcessParams{};
  delta_prior_applied_ = false;
}
void MscFilter::initialize(const InitResult& init, double stamp, bool preserve,
                           const Vector3& velocity) {
  if (!init.valid || !init.bearing.allFinite() || init.bearing.norm() < 1e-9 ||
      !std::isfinite(init.lambda) || init.lambda >= 0 || !std::isfinite(stamp))
    throw std::invalid_argument("invalid MSC initialization");
  TraceEvent trace;
  if (trace_sink_) {
    trace.prediction = trace_prediction_; trace.kind = "initialize"; trace.t0 = time_; trace.t1 = stamp; trace.prior = state_;
    trace.params = params_; trace.initial = init; trace.initial_velocity = velocity;
    trace.preserve_delta = preserve && initialized_;
  }
  const double delta = preserve && initialized_ ? state_.delta : config_.delta_prior_mean;
  const double variance =
      preserve && initialized_ ? state_.P(6, 6) : std::pow(config_.delta_prior_std, 2);
  state_ = MscState{};
  state_.b = init.bearing.normalized();
  state_.E = tangentBasis(state_.b);
  state_.u = velocity - state_.b.dot(velocity) * state_.b;
  state_.lambda = init.lambda;
  state_.delta = delta;
  state_.P.diagonal() << std::pow(config_.initial_bearing_std, 2),
      std::pow(config_.initial_bearing_std, 2), std::pow(config_.initial_u_std, 2),
      std::pow(config_.initial_u_std, 2), std::pow(config_.initial_eta_std, 2),
      std::pow(init.lambda_std, 2), variance;
  initialized_ = true;
  lost_ = false;
  time_ = last_success_ = stamp;
  ++initialization_count_;
  candidates_.clear();
  if (trace_sink_) { trace.post = state_; trace_sink_(trace); }
}
void MscFilter::setState(const MscState& x, double stamp) {
  if (!finite(x)) throw std::invalid_argument("nonfinite MSC state");
  state_ = x;
  time_ = last_success_ = stamp;
  initialized_ = true;
  lost_ = false;
}
MscError MscFilter::drift(const MscState& x, const Vector3& input, const MscConfig& c) {
  const Vector3 a = c.ownship_accel ? input : Vector3::Zero();
  const double s = std::exp(x.lambda - x.delta), ar = x.b.dot(a);
  const Eigen::Vector2d u = x.E.transpose() * x.u, ap = x.E.transpose() * a;
  MscError f = MscError::Zero();
  f.head<2>() = u;
  f.segment<2>(2) = (c.msc_coupling ? -2 * x.eta : 0) * u - s * ap;
  if (!c.geometryOnly()) {
    f[4] = x.u.squaredNorm() - x.eta * x.eta - s * ar;
    f[5] = -x.eta;
  }
  return f;
}
MscCovariance MscFilter::processJacobian(const MscState& x, const Vector3& input,
                                         const MscConfig& c) {
  const Vector3 a = c.ownship_accel ? input : Vector3::Zero();
  const double s = std::exp(x.lambda - x.delta), ar = x.b.dot(a);
  const Eigen::Vector2d u = x.E.transpose() * x.u, ap = x.E.transpose() * a;
  MscCovariance F = MscCovariance::Zero();
  F.block<2, 2>(0, 2).setIdentity();
  // 比较两条传播后的状态时仍有球面曲率；名义基的平行输运不能消去它。
  F.block<2, 2>(2, 0) = (s * ar - x.u.squaredNorm()) * Eigen::Matrix2d::Identity() +
                         u * u.transpose();
  if (c.msc_coupling) {
    F.block<2, 2>(2, 2) = -2 * x.eta * Eigen::Matrix2d::Identity();
    F.block<2, 1>(2, 4) = -2 * u;
  }
  F.block<2, 1>(2, 5) = -s * ap;
  F.block<2, 1>(2, 6) = s * ap;
  F.block<1, 2>(4, 0) = -s * ap.transpose();
  F.block<1, 2>(4, 2) = 2 * u.transpose();
  F(4, 4) = -2 * x.eta;
  F(4, 5) = -s * ar;
  F(4, 6) = s * ar;
  F(5, 4) = -1;
  if (c.geometryOnly()) {
    F.row(4).setZero();
    F.row(5).setZero();
  }
  return F;
}
void MscFilter::inject(MscState* x, const MscError& dx) {
  const Vector3 b = expMap(x->b, x->E * dx.head<2>());
  x->u += x->E * dx.segment<2>(2);
  transport(x, b);
  x->eta += dx[4];
  x->lambda += dx[5];
  x->delta += dx[6];
}
void MscFilter::step(MscState* x, double h, const Vector3& a, const MscConfig& c, bool covariance,
                     const ProcessParams& params) {
  const MscError f = drift(*x, a, c);
  const Vector3 g = x->E * f.segment<2>(2);
  if (covariance) {
    const MscCovariance transition = MscCovariance::Identity() + h * processJacobian(*x, a, c);
    x->P = (transition * x->P * transition.transpose()).eval();
    const double s = std::exp(x->lambda - x->delta);
    const double physical = s * s *
                            (c.sigma_target_accel * c.sigma_target_accel +
                             (c.ownship_accel ? c.sigma_ownship_accel * c.sigma_ownship_accel : 0));
    const double qu = std::max(c.q_u_min, physical) * params.q_tan_mult;
    const double qe = std::max(c.q_eta_min, physical) * params.q_rad_mult;
    for (int i = 0; i < 2; ++i) {
      x->P(i, i) += h * h * h * qu / 3 + h * h * c.sigma_gyro * c.sigma_gyro;
      x->P(i, i + 2) += h * h * qu / 2;
      x->P(i + 2, i) += h * h * qu / 2;
      x->P(i + 2, i + 2) += h * qu;
    }
    x->P(4, 4) += h * qe;
    x->P(5, 5) += h * c.q_lambda;
    if (c.estimate_delta) x->P(6, 6) += h * c.q_delta;
    x->P = (0.5 * (x->P + x->P.transpose())).eval();
  }
  const Vector3 b = expMap(x->b, h * x->u + 0.5 * h * h * g);
  x->u += h * g;
  transport(x, b);
  x->eta += h * f[4];
  x->lambda += h * f[5];
}
bool MscFilter::propagate(double stamp, const KinematicsProvider& accel, bool covariance) {
  if (!initialized_ || !std::isfinite(stamp) || stamp < time_) return false;
  TraceEvent trace;
  if (trace_sink_) {
    trace.prediction = trace_prediction_; trace.kind = "propagate"; trace.t0 = time_; trace.t1 = stamp; trace.prior = state_;
    trace.params = params_; trace.covariance = covariance;
  }
  MscState next = state_;
  const double dt = stamp - time_;
  if (dt / config_.substep_s > std::numeric_limits<int>::max()) return false;
  const int steps = static_cast<int>(std::ceil(dt / config_.substep_s));
  for (int i = 0; i < steps; ++i) {
    const double offset = config_.fixed_substeps ? i * config_.substep_s : i * (dt / steps);
    const double h = config_.fixed_substeps ? std::min(config_.substep_s, dt - offset) : dt / steps;
    Vector3 a = Vector3::Zero();
    if (config_.ownship_accel && (!accel || !accel(time_ + offset, a) || !a.allFinite()))
      return false;
    if (trace_sink_) trace.acceleration.push_back({{time_ + offset, a.x(), a.y(), a.z()}});
    step(&next, h, a, config_, covariance, params_);
    if (!finite(next)) return false;  // 失败保留原后验，节点标为无效
  }
  state_ = next;
  time_ = stamp;
  if (trace_sink_) { trace.post = state_; trace_sink_(trace); }
  return true;
}
MscFilter MscFilter::predictCopy(double stamp, const KinematicsProvider& accel,
                                 bool covariance) const {
  MscFilter copy = *this;
  copy.trace_prediction_ = true;
  if (!copy.propagate(stamp, accel, covariance))
    throw std::runtime_error("MSC prediction unavailable");
  return copy;
}
double MscFilter::bearingStd() const {
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(state_.P.topLeftCorner<2, 2>());
  return std::sqrt(std::max(0.0, solver.eigenvalues().maxCoeff()));
}
TrackStatus MscFilter::status(bool in_image) const {
  if (!initialized_) return TrackStatus::UNINIT;
  if (lost_ || bearingStd() > config_.lost_bearing_std) return TrackStatus::LOST;
  if (time_ - last_success_ <= config_.coast_after_s) return TrackStatus::TRACKING;
  return in_image ? TrackStatus::COAST_IN_VIEW : TrackStatus::COAST_OUT_OF_VIEW;
}
UpdateResult MscFilter::update(const EdgeMeasurement& m, const Eigen::Matrix3d& R_cw,
                               const CameraModelConfig& camera, UpdateMode mode) {
  UpdateResult result;
  result.confidence = m.confidence;
  result.gap_s = time_ - last_success_;
  const MscState prior = state_;
  auto finish = [&](UpdateResult value) {
    if (trace_sink_) {
      TraceEvent trace; trace.prediction = trace_prediction_; trace.kind = "update"; trace.t0 = trace.t1 = time_;
      trace.prior = prior; trace.post = state_; trace.params = params_; trace.report = value;
      trace.measurement = m; trace.R_cw = R_cw; trace.camera = camera;
      trace.reacquire = mode == UpdateMode::Reacquire; trace_sink_(trace);
    }
    return value;
  };
  if (config_.geometryOnly() && mode == UpdateMode::Tracking) {
    // 4a 按设计的四维几何基线：完整轴给尺寸，其他帧保持；不积累 MSC 径向动力学。
    const auto direct = invertBox(m, camera);
    if (direct.valid) {
      state_.lambda = direct.lambda;
      state_.P.row(5).setZero();
      state_.P.col(5).setZero();
      state_.P(5, 5) = direct.lambda_std * direct.lambda_std;
    }
  }
  const auto prediction = predictEdges(R_cw * state_.b, state_.lambda, camera);
  std::array<bool, 4> valid;
  const auto full_H = edgeJacobian(state_.b, state_.E, state_.lambda, R_cw, camera, &valid);
  std::vector<int> equal, active;
  for (int i = 0; i < 4; ++i)
    if (valid[i]) {
      if (!m.censored[i])
        equal.push_back(i);
      else if (i % 2 ? prediction.edges[i] < m.bounds[i] : prediction.edges[i] > m.bounds[i])
        active.push_back(i);
    }
  result.equality_count = equal.size();
  auto matrices = [&](const std::vector<int>& ids, Eigen::MatrixXd& H, Eigen::VectorXd& y,
                      Eigen::MatrixXd& R) {
    const int n = ids.size();
    H.resize(n, 7);
    y.resize(n);
    R.resize(n, n);
    for (int i = 0; i < n; ++i) {
      const int edge = ids[i];
      H.row(i) = full_H.row(edge);
      y[i] = (m.censored[edge] ? m.bounds[edge] : m.edges[edge]) - prediction.edges[edge];
      for (int j = 0; j < n; ++j) R(i, j) = m.R(edge, ids[j]);
    }
  };
  if (mode == UpdateMode::Reacquire && !equal.empty()) {
    Eigen::MatrixXd H, R;
    Eigen::VectorXd y;
    matrices(equal, H, y, R);
    const Eigen::MatrixXd S = H * state_.P * H.transpose() + R;
    Eigen::LDLT<Eigen::MatrixXd> solve(S);
    if (!solve.isPositive()) return finish(result);
    result.nis = y.dot(solve.solve(y));
    if (result.nis > gate(equal.size(), config_.reacquire_gate_quantile)) {
      result.gated = true;
      return finish(result);
    }
    if (config_.geometryOnly()) {
      auto accepted = update(m, R_cw, camera, UpdateMode::Tracking);
      accepted.nis = result.nis;
      return finish(accepted);
    }
  }
  std::vector<int> ids = equal;
  ids.insert(ids.end(), active.begin(), active.end());
  if (ids.empty()) {
    state_ = prior;
    return finish(result);
  }
  Eigen::MatrixXd H, R;
  Eigen::VectorXd y;
  matrices(ids, H, y, R);
  Eigen::MatrixXd S = H * state_.P * H.transpose() + R;
  for (size_t i = 0; i < ids.size(); ++i) {
    result.y[ids[i]] = y[i];
    result.S_diag[ids[i]] = S(i, i);
  }
  Eigen::LDLT<Eigen::MatrixXd> solve(S);
  if (!solve.isPositive()) return finish(result);
  if (mode == UpdateMode::Tracking) result.nis = y.dot(solve.solve(y));
  if (mode == UpdateMode::Tracking && result.nis > gate(ids.size(), config_.nis_soft_quantile)) {
    R *= result.nis / gate(ids.size(), config_.nis_soft_quantile);
    S = H * state_.P * H.transpose() + R;
    solve.compute(S);
  }
  Eigen::MatrixXd K = solve.solve(H * state_.P).transpose();
  if (!config_.estimate_delta) K.row(6).setZero();
  if (config_.geometryOnly()) {
    K.row(4).setZero();
    K.row(5).setZero();
  }
  MscState next = state_;
  next.P = eigen::josephCovariance(state_.P, K, H, R);
  inject(&next, K * y);
  if (!finite(next)) return finish(result);
  if (next.lambda >= 0) {
    // A rejected mean must not retain the covariance correction. Let repeated
    // consistent boxes use the existing gated reacquisition confirmation.
    state_ = prior;
    result.gated = true;
    return finish(result);
  }
  state_ = next;
  for (int i : ids) {
    result.used[i] = true;
    result.inequality[i] = m.censored[i];
  }
  // 只有等式观测可确认目标身份，纯不等式不终止 COAST。
  result.accepted = !equal.empty();
  if (result.accepted) {
    last_success_ = time_;
    candidates_.clear();
  }
  return finish(result);
}
UpdateResult MscFilter::observe(const EdgeMeasurement& m, const Eigen::Matrix3d& R_cw,
                                const CameraModelConfig& camera, double stamp,
                                const KinematicsProvider& accel) {
  diagnostics_ = UpdateResult{};
  InitResult initial = invertBox(m, camera);
  initial.bearing = R_cw.transpose() * initial.bearing;
  if (initialized_ && stamp <= time_) return diagnostics_;
  if (initialized_ && !propagate(stamp, accel)) return diagnostics_;
  if (!initialized_ || status() == TrackStatus::LOST) {
    if (initial.valid) {
      const bool prior = initialized_;
      initialize(initial, stamp, prior);
      diagnostics_.accepted = true;
      diagnostics_.reinitialized = prior;
    }
    return diagnostics_;
  }
  const auto mode =
      status() == TrackStatus::TRACKING ? UpdateMode::Tracking : UpdateMode::Reacquire;
  diagnostics_ = update(m, R_cw, camera, mode);
  if (mode == UpdateMode::Reacquire && initial.valid && diagnostics_.equality_count == 0)
    diagnostics_.gated = true;
  if (!diagnostics_.gated || !initial.valid) return diagnostics_;
  while (!candidates_.empty() && stamp - candidates_.front().time > config_.reacquire_window_s)
    candidates_.pop_front();
  if (!candidates_.empty()) {
    const auto& previous = candidates_.back();
    if (logMap(previous.init.bearing, initial.bearing).norm() / (stamp - previous.time) >
        config_.reacquire_max_rate)
      candidates_.clear();
  }
  candidates_.push_back({initial, stamp});
  if (static_cast<int>(candidates_.size()) >= config_.reacquire_confirm_n) {
    const auto& previous = candidates_[candidates_.size() - 2];
    const Vector3 velocity =
        -logMap(initial.bearing, previous.init.bearing) / (stamp - previous.time);
    initialize(initial, stamp, true, velocity);
    diagnostics_.accepted = true;
    diagnostics_.reinitialized = true;
  }
  return diagnostics_;
}
void MscFilter::setProcessParams(const ProcessParams& params) {
  params_ = params;
  // valid=false blocks the optional prior; the already-sanitized EMA multipliers
  // still ease back to one instead of making an abrupt covariance jump.
  if (!std::isfinite(params.q_tan_mult) || !std::isfinite(params.q_rad_mult) ||
      params.q_tan_mult < parameter_limits::q_mult_min || params.q_tan_mult > parameter_limits::q_mult_max ||
      params.q_rad_mult < parameter_limits::q_mult_min || params.q_rad_mult > parameter_limits::q_mult_max) {
    params_ = ProcessParams{};
    params_.valid = false;
  }
  params_.turn_rate = 0.0;
  if (!params_.valid) params_.has_delta_prior = false;
}
bool MscFilter::applyDeltaPrior(double mean, double std) {
  if (!initialized_ || delta_prior_applied_ || !std::isfinite(mean) || !std::isfinite(std) ||
      !(std > 0 && std < parameter_limits::delta_information_ratio * config_.delta_prior_std)) return false;
  const MscState prior = state_;
  const double prior_var = config_.delta_prior_std * config_.delta_prior_std;
  const double R = 1.0 / (1.0 / (std * std) - 1.0 / prior_var);
  const double z = R * (mean / (std * std) - config_.delta_prior_mean / prior_var);
  const MscError K = state_.P.col(6) / (state_.P(6, 6) + R);
  MscError H = MscError::Zero(); H[6] = 1.0;
  const MscCovariance A = MscCovariance::Identity() - K * H.transpose();
  MscState next = state_;
  next.P = (A * state_.P * A.transpose() + R * K * K.transpose()).eval();
  next.P = (0.5 * (next.P + next.P.transpose())).eval();
  inject(&next, K * (z - state_.delta));
  if (!finite(next) || next.lambda >= 0) return false;
  state_ = next;
  delta_prior_applied_ = true;
  if (trace_sink_) {
    TraceEvent trace; trace.prediction = trace_prediction_; trace.kind = "delta_prior"; trace.t0 = trace.t1 = time_;
    trace.prior = prior; trace.post = state_; trace.params = params_; trace.delta_mean = mean;
    trace.delta_std = std; trace_sink_(trace);
  }
  return true;
}
}  // namespace dc_mscekf
