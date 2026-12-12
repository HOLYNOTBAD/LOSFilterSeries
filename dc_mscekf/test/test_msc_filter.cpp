#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <boost/math/distributions/chi_squared.hpp>
#include <random>

#include "dc_s2ekf_offline_v1/s2_filter.h"
#include "dc_mscekf/msc_filter.h"
using namespace dc_mscekf;
namespace {
CameraModelConfig camera() {
  CameraModelConfig c;
  c.fx = c.fy = 1000;
  c.cx = 320;
  c.cy = 240;
  return c;
}
MscConfig quiet() {
  MscConfig c;
  c.msc_coupling = true;
  c.ownship_accel = true;
  c.estimate_delta = true;
  c.q_u_min = c.q_eta_min = c.q_lambda = c.q_delta = 0;
  c.sigma_target_accel = c.sigma_ownship_accel = c.sigma_gyro = 0;
  return c;
}
MscState cartesian(const Vector3& p, const Vector3& v, double radius) {
  MscState x;
  x.b = p.normalized();
  x.E = tangentBasis(x.b);
  x.eta = x.b.dot(v) / p.norm();
  x.u = (v - x.b.dot(v) * x.b) / p.norm();
  x.lambda = std::log(radius / p.norm());
  x.delta = std::log(radius);
  return x;
}
EdgeMeasurement measurement(const MscState& x, double sc = .3, double sh = .4) {
  EdgeMeasurement m;
  m.edges = predictEdges(x.b, x.lambda, camera()).edges;
  m.bounds = m.edges;
  m.R = edgeNoise(sc, sc, sh);
  return m;
}
void noise(EdgeMeasurement* m, std::mt19937& rng, double sc = .3, double sh = .4) {
  std::normal_distribution<double> n(0, 1);
  for (int axis = 0; axis < 2; ++axis) {
    double center = sc * n(rng), half = sh * n(rng);
    m->edges[2 * axis] += center - half;
    m->edges[2 * axis + 1] += center + half;
  }
}
MscError error(const MscState& estimate, const MscState& truth) {
  MscError e;
  e.head<2>() = estimate.E.transpose() * logMap(estimate.b, truth.b);
  const auto R = Eigen::Quaterniond::FromTwoVectors(truth.b, estimate.b).toRotationMatrix();
  e.segment<2>(2) = estimate.E.transpose() * (R * truth.u - estimate.u);
  e[4] = truth.eta - estimate.eta;
  e[5] = truth.lambda - estimate.lambda;
  e[6] = truth.delta - estimate.delta;
  return e;
}
TEST(MscPropagation, T3WorldCameraEquivarianceAndLegacyStationaryCovariance) {
  MscConfig c = quiet();
  c.msc_coupling = c.ownship_accel = false;
  c.q_u_min = .2;
  MscState x = cartesian({1, 2, 30}, {2, -1, 0}, .5);
  x.P.setIdentity();
  x.P *= .01;
  const double dt = .03;
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(.2, Vector3(1, 2, 3).normalized()).toRotationMatrix();
  auto world = x, cam = x;
  cam.b = rotation * x.b;
  cam.u = rotation * x.u;
  cam.E = rotation * x.E;
  MscFilter::step(&world, dt, Vector3::Zero(), c);
  MscFilter::step(&cam, dt, Vector3::Zero(), c);
  EXPECT_LT((cam.b - rotation * world.b).norm(), 1e-12);
  EXPECT_LT((cam.P - world.P).norm(), 1e-12);
  // v1 的非零速度输运会投影缩短 u/P；静止时严格等价，连续谱匹配后验证 P。
  dc_s2ekf_offline_v1::S2Filter old;
  dc_s2ekf_offline_v1::S2FilterConfig old_config;
  old_config.initial_bearing_std_rad = .2;
  old_config.initial_omega_std_rad_s = .5;
  old_config.process_accel_std_rad_s2 = std::sqrt(c.q_u_min);
  old_config.continuous_process_noise = true;
  old_config.gyro_noise_std_rad_s = 0;
  old.configure(old_config);
  old.initialize({0, 0, 1}, ros::Time(1));
  MscFilter current(c);
  InitResult init;
  init.valid = true;
  init.bearing = Vector3::UnitZ();
  current.initialize(init, 1);
  old.propagate(dt, Eigen::Matrix3d::Identity());
  auto ours = current.state();
  MscFilter::step(&ours, dt, Vector3::Zero(), c);
  Eigen::Matrix4d legacy = Eigen::Matrix4d::Zero();
  for (int axis = 0; axis < 2; ++axis) {
    legacy(axis, axis) = .04 + dt * dt * .25 + dt * dt * dt * c.q_u_min / 3;
    legacy(axis, axis + 2) = legacy(axis + 2, axis) = dt * .25 + dt * dt * c.q_u_min / 2;
    legacy(axis + 2, axis + 2) = .25 + dt * c.q_u_min;
  }
  EXPECT_LT((ours.P.topLeftCorner<4, 4>() - legacy).norm(), 1e-12);
  EXPECT_LT((ours.b - dc_s2ekf_offline_v1::math::toEigen(old.bearing())).norm(), 1e-9);
}
TEST(MscPropagation, T3LegacyNonzeroRateSingleStepBearing) {
  dc_s2ekf_offline_v1::S2Filter old;
  dc_s2ekf_offline_v1::S2FilterConfig old_config;
  old.configure(old_config);
  old.initialize({0, 0, 1}, ros::Time(1));
  old.propagate(.03, Eigen::Matrix3d::Identity());
  dc_s2ekf_offline_v1::S2MeasurementNoise noise;
  noise.pixel_u_jacobian_c = {.001, 0, 0};
  noise.pixel_v_jacobian_c = {0, .001, 0};
  old.update({.02, .01, 1}, noise, 1, ros::Time(1.03));
  MscState x;
  x.b = dc_s2ekf_offline_v1::math::toEigen(old.bearing());
  x.E = tangentBasis(x.b);
  x.u = logMap(
      x.b, dc_s2ekf_offline_v1::math::toEigen(old.predictBearing(1., Eigen::Matrix3d::Identity())));
  ASSERT_GT(x.u.norm(), 1e-5);
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(.4, Vector3::UnitY()).toRotationMatrix();
  auto cfg = quiet();
  cfg.msc_coupling = cfg.ownship_accel = false;
  MscFilter::step(&x, .03, Vector3::Zero(), cfg);
  old.propagate(.03, rotation);
  EXPECT_LT((rotation * x.b - dc_s2ekf_offline_v1::math::toEigen(old.bearing())).norm(), 1e-9);
}
TEST(MscPropagation, T4CartesianTruthAndCouplingAblation) {
  const Vector3 p0(2, 1, 30), v0(3, -.5, -8), a(2, .5, 0);
  const double radius = .5, T = 2;
  auto initial = cartesian(p0, v0, radius);
  auto full = initial, ablation = initial;
  auto c = quiet(), disabled = c;
  disabled.msc_coupling = false;
  for (int i = 0; i < 400; ++i) {
    MscFilter::step(&full, .005, a, c);
    MscFilter::step(&ablation, .005, a, disabled);
  }
  const auto truth = cartesian(p0 + T * v0 - .5 * T * T * a, v0 - T * a, radius);
  const double angle = logMap(full.b, truth.b).norm(), off = logMap(ablation.b, truth.b).norm();
  std::cout << "T4 bearing_rad=" << angle
            << " lambda_relative=" << std::abs((full.lambda - truth.lambda) / truth.lambda)
            << " uncoupled_rad=" << off << std::endl;
  EXPECT_LT(angle, .0005);
  EXPECT_LT(std::abs((full.lambda - truth.lambda) / truth.lambda), .01);
  EXPECT_GT(off, 5 * angle);
  EXPECT_NEAR(full.b.norm(), 1, 1e-12);
  EXPECT_NEAR(full.b.dot(full.u), 0, 1e-12);
}
TEST(MscUpdate, InactiveInequalitiesDoNothingAndActiveAreOneSided) {
  auto c = quiet();
  MscFilter f(c);
  auto x = cartesian({-3, 0, 10}, {0, 0, 0}, .8);
  x.P = .001 * MscCovariance::Identity();
  f.setState(x, 1);
  auto m = measurement(x);
  m.censored.fill(true);
  for (int i = 0; i < 4; ++i) m.bounds[i] += i % 2 ? -5 : 5;
  const auto before = f.state();
  auto result = f.update(m, Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(std::count(result.used.begin(), result.used.end(), true), 0);
  EXPECT_EQ((f.state().P - before.P).norm(), 0);
  m.bounds[0] = m.edges[0] - 10;
  result = f.update(m, Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
  EXPECT_TRUE(result.inequality[0]);
  EXPECT_LT(predictEdges(f.state().b, f.state().lambda, camera()).edges[0], m.edges[0]);
}
TEST(MscUpdate, T5CensoredMonteCarloHasNoInwardBias) {
  std::mt19937 rng(415);
  double proper = 0, naive = 0;
  int count = 0;
  auto cfg = quiet();
  cfg.ownship_accel = false;
  cfg.q_u_min = 1e-6;
  cfg.q_eta_min = 1e-7;
  for (int trial = 0; trial < 200; ++trial) {
    MscState initial = cartesian({-2.8, 0, 10}, {-.6, 0, 0}, .8);
    initial.P = MscCovariance::Identity() * 1e-5;
    MscFilter censored(cfg), equal(cfg);
    censored.setState(initial, 1);
    equal.setState(initial, 1);
    for (int frame = 1; frame <= 40; ++frame) {
      const double t = frame / 30.;
      const auto truth = cartesian(Vector3(-2.8, 0, 10) + t * Vector3(-.6, 0, 0), {-.6, 0, 0}, .8);
      auto raw = measurement(truth);
      noise(&raw, rng);
      EdgeMeasurement m;
      ASSERT_TRUE(classifyCensoring(raw.edges, {0, 640, 0, 480}, 2, .1, &m));
      m.R = raw.R;
      censored.propagate(1 + t);
      equal.propagate(1 + t);
      censored.update(m, Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
      auto wrong = m;
      wrong.censored.fill(false);
      equal.update(wrong, Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
      if (frame >= 20) {
        const double actual = 1000 * truth.b.x() / truth.b.z();
        proper += 1000 * censored.state().b.x() / censored.state().b.z() - actual;
        naive += 1000 * equal.state().b.x() / equal.state().b.z() - actual;
        ++count;
      }
    }
  }
  proper /= count;
  naive /= count;
  std::cout << "T5 mean_bias_px=" << proper << " equality_control_px=" << naive << std::endl;
  EXPECT_LT(std::abs(proper), .5);
  EXPECT_GT(naive, 3);
}
TEST(MscConsistency, T6TwoHundredNoisyTrajectories) {
  std::mt19937 rng(416);
  std::normal_distribution<double> n(0, 1);
  auto cfg = quiet();
  cfg.ownship_accel = false;
  cfg.nis_soft_quantile = .999999;
  const auto truth = cartesian({.5, -.2, 20}, {0, 0, 0}, .5);
  double nees = 0, nis = 0;
  int updates = 0;
  for (int trial = 0; trial < 200; ++trial) {
    auto x = truth;
    MscError stddev;
    stddev << .0005, .0005, .001, .001, .005, .01, .15;
    x.P = stddev.array().square().matrix().asDiagonal();
    MscError perturb;
    for (int i = 0; i < 7; ++i) perturb[i] = stddev[i] * n(rng);
    MscFilter::inject(&x, perturb);
    MscFilter f(cfg);
    f.setState(x, 1);
    for (int frame = 1; frame <= 60; ++frame) {
      auto m = measurement(truth);
      noise(&m, rng);
      f.propagate(1 + frame / 30.);
      auto d = f.update(m, Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
      ASSERT_TRUE(d.accepted);
      nis += d.nis;
      ++updates;
    }
    const auto e = error(f.state(), truth);
    nees += e.dot(f.state().P.ldlt().solve(e));
  }
  nees /= 200;
  nis /= updates;
  const auto chi = boost::math::chi_squared(7 * 200);
  std::cout << "T6 mean_NEES=" << nees << " mean_NIS=" << nis << std::endl;
  EXPECT_GT(nees, boost::math::quantile(chi, .025) / 200);
  EXPECT_LT(nees, boost::math::quantile(chi, .975) / 200);
  EXPECT_NEAR(nis, 4, .2);
}
TEST(MscLifecycle, T7DropoutsDoNotResetByElapsedTime) {
  std::mt19937 rng(417);
  int passed = 0;
  auto cfg = quiet();
  cfg.ownship_accel = false;
  cfg.q_u_min = .001;
  cfg.initial_u_std = .01;
  const auto truth = cartesian({0, 0, 20}, {0, 0, 0}, .5);
  for (int trial = 0; trial < 200; ++trial) {
    MscFilter f(cfg);
    auto m = measurement(truth);
    f.observe(m, Eigen::Matrix3d::Identity(), camera(), 1);
    for (double duration : {1., 2., 3.}) {
      auto observed = m;
      noise(&observed, rng);
      const double next = f.time() + duration;
      auto d = f.observe(observed, Eigen::Matrix3d::Identity(), camera(), next);
      if (duration == 1 && d.accepted) ++passed;
      EXPECT_EQ(f.initializationCount(), 1);
    }
  }
  EXPECT_GE(passed, 190);
}
TEST(MscLifecycle, LostPreservesScaleAndResetTrialClearsIt) {
  auto cfg = quiet();
  cfg.ownship_accel = false;
  cfg.q_u_min = 1.4;
  MscFilter f(cfg);
  auto truth = cartesian({0, 0, 20}, {0, 0, 0}, .5);
  auto m = measurement(truth);
  f.observe(m, Eigen::Matrix3d::Identity(), camera(), 1);
  auto x = f.state();
  x.delta = -.7;
  x.P(6, 6) = .02;
  f.setState(x, 1);
  ASSERT_TRUE(f.propagate(2));
  EXPECT_EQ(f.status(), TrackStatus::LOST);
  f.observe(m, Eigen::Matrix3d::Identity(), camera(), 2.1);
  EXPECT_NEAR(f.state().delta, -.7, 1e-12);
  EXPECT_NEAR(f.state().P(6, 6), .02, 1e-12);
  f.reset();
  EXPECT_EQ(f.status(), TrackStatus::UNINIT);
  f.observe(m, Eigen::Matrix3d::Identity(), camera(), 3);
  EXPECT_EQ(f.state().delta, cfg.delta_prior_mean);
}
TEST(MscLifecycle, CandidateConfirmationAndSchmidtCovariance) {
  auto cfg = quiet();
  cfg.ownship_accel = false;
  cfg.estimate_delta = false;
  cfg.initial_bearing_std = .001;
  cfg.initial_u_std = .001;
  MscFilter f(cfg);
  auto truth = cartesian({0, 0, 20}, {0, 0, 0}, .5);
  auto m = measurement(truth);
  f.observe(m, Eigen::Matrix3d::Identity(), camera(), 1);
  auto wrong = cartesian({4, 0, 20}, {0, 0, 0}, .5);
  auto detected = measurement(wrong);
  const double variance = f.state().P(6, 6);
  for (int i = 0; i < 3; ++i) {
    const auto d = f.observe(detected, Eigen::Matrix3d::Identity(), camera(), 1.2 + .04 * i);
    EXPECT_TRUE(d.gated);
    EXPECT_EQ(d.reinitialized, i == 2);
  }
  EXPECT_EQ(f.initializationCount(), 2);
  EXPECT_NEAR(f.state().P(6, 6), variance, 1e-12);
  auto x = f.state();
  x.P(0, 6) = x.P(6, 0) = 1e-5;
  f.setState(x, 2);
  f.update(measurement(x), Eigen::Matrix3d::Identity(), camera(), UpdateMode::Tracking);
  EXPECT_NEAR(f.state().P(6, 6), variance, 1e-12);
  Eigen::SelfAdjointEigenSolver<MscCovariance> eigen(f.state().P);
  EXPECT_GT(eigen.eigenvalues().minCoeff(), -1e-10);
}
TEST(MscLifecycle, UnprojectableCoastCanConfirmCandidates) {
  auto cfg = quiet();
  cfg.ownship_accel = false;
  MscFilter f(cfg);
  auto x = cartesian({0, 0, -20}, {0, 0, 0}, .5);
  x.P = MscCovariance::Identity() * 1e-6;
  f.setState(x, 1);
  const auto m = measurement(cartesian({0, 0, 20}, {0, 0, 0}, .5));
  for (int i = 0; i < 3; ++i) f.observe(m, Eigen::Matrix3d::Identity(), camera(), 1.2 + .03 * i);
  EXPECT_EQ(f.status(), TrackStatus::TRACKING);
  EXPECT_GT(f.state().b.z(), .99);
}
TEST(MscObservability, T8ManeuverLearnsRadiusAndStaticDoesNot) {
  auto cfg = quiet();
  cfg.q_u_min = 1e-7;
  cfg.q_eta_min = 1e-7;
  cfg.q_lambda = 1e-8;
  const double radius = .5;
  auto initial = cartesian({0, 0, 10}, {0, 0, 0}, radius);
  auto m = measurement(initial);
  auto provider = [](double t, Vector3& a) {
    a = Vector3(2 * std::sin(2 * (t - 1)), 0, 0);
    return true;
  };
  MscFilter moving(cfg), stationary(cfg);
  moving.observe(m, Eigen::Matrix3d::Identity(), camera(), 1, provider);
  stationary.observe(m, Eigen::Matrix3d::Identity(), camera(), 1, provider);
  auto fixed = cfg;
  fixed.estimate_delta = false;
  MscFilter schmidt(fixed);
  schmidt.observe(m, Eigen::Matrix3d::Identity(), camera(), 1, provider);
  const auto zero = [](double, Vector3& a) {
    a.setZero();
    return true;
  };
  const double prior = stationary.state().P(6, 6);
  for (int frame = 1; frame <= 150; ++frame) {
    double t = frame / 30.;
    Vector3 p(-t + .5 * std::sin(2 * t), 0, 10), v(-1 + std::cos(2 * t), 0, 0);
    const auto truth = cartesian(p, v, radius);
    moving.observe(measurement(truth), Eigen::Matrix3d::Identity(), camera(), 1 + t, provider);
    stationary.observe(m, Eigen::Matrix3d::Identity(), camera(), 1 + t, zero);
    schmidt.observe(m, Eigen::Matrix3d::Identity(), camera(), 1 + t, zero);
  }
  std::cout << "T8 delta_error=" << moving.state().delta - std::log(radius)
            << " P_delta=" << moving.state().P(6, 6) << std::endl;
  EXPECT_LT(std::abs(moving.state().delta - std::log(radius)), .2);
  EXPECT_GT(stationary.state().P(6, 6), .99 * prior);
  EXPECT_LT((stationary.state().b - schmidt.state().b).norm(), 1e-10);
}
}  // namespace
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(MscPhysicalScale, RejectsOvershootAndConfirmsNewScale) {
  MscConfig config;
  config.msc_coupling = config.ownship_accel = config.estimate_delta = true;
  MscFilter filter(config);
  InitResult init;
  init.valid = true;
  init.bearing = Vector3::UnitZ();
  init.lambda = -8.3;
  init.lambda_std = 10.;
  filter.initialize(init, 0.);
  EdgeMeasurement m;
  const auto cam = camera();
  m.edges << cam.cx - 20, cam.cx + 20, cam.cy - 20, cam.cy + 20;
  m.bounds = m.edges;
  m.R = edgeNoise(3, 3, 10);
  const auto prior = filter.state();
  auto report = filter.update(m, Eigen::Matrix3d::Identity(), cam, UpdateMode::Tracking);
  EXPECT_TRUE(report.gated);
  EXPECT_FALSE(report.accepted);
  EXPECT_DOUBLE_EQ(filter.state().lambda, prior.lambda);
  EXPECT_TRUE(filter.state().P.isApprox(prior.P, 0.));
  EXPECT_TRUE(filter.state().b.isApprox(prior.b, 0.));
  auto acceleration = [](double, Vector3& a) { a.setZero(); return true; };
  for (double stamp : {.01, .02, .03})
    report = filter.observe(m, Eigen::Matrix3d::Identity(), cam, stamp, acceleration);
  EXPECT_TRUE(report.reinitialized);
  EXPECT_TRUE(report.accepted);
  EXPECT_LT(filter.state().lambda, 0.);
  EXPECT_LT((predictEdges(filter.state().b, filter.state().lambda, cam).edges - m.edges).norm(), 1e-8);
  for (double lambda : {0., 1., 1000.}) {
    const auto prediction = predictEdges(Vector3::UnitZ(), lambda, cam);
    EXPECT_TRUE(std::none_of(prediction.valid.begin(), prediction.valid.end(), [](bool v) { return v; }));
  }
}
