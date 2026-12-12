#include <gtest/gtest.h>

#include <random>

#include "dc_mscekf/msc_filter.h"
using namespace dc_mscekf;
namespace {
CameraModelConfig camera() {
  CameraModelConfig c;
  c.fx = 1000;
  c.fy = 950;
  c.cx = 320;
  c.cy = 240;
  return c;
}
TEST(SphereGeometry, T1DenseSilhouetteAndRoundtrip) {
  std::mt19937 rng(410);
  std::uniform_real_distribution<double> pos(-.8, .8), size(.005, .12);
  for (int trial = 0; trial < 100; ++trial) {
    const Vector3 b = Vector3(pos(rng), pos(rng), 1).normalized();
    const double rho = size(rng), lambda = std::log(std::sin(rho));
    const auto p = predictEdges(b, lambda, camera());
    Edges4 sampled;
    sampled << 1e10, -1e10, 1e10, -1e10;
    const Basis E = tangentBasis(b);
    for (int i = 0; i < 20000; ++i) {
      const double phi = 2 * M_PI * i / 20000;
      const Vector3 ray =
          std::cos(rho) * b + std::sin(rho) * (std::cos(phi) * E.col(0) + std::sin(phi) * E.col(1));
      double x = 320 + 1000 * ray.x() / ray.z(), y = 240 + 950 * ray.y() / ray.z();
      sampled[0] = std::min(sampled[0], x);
      sampled[1] = std::max(sampled[1], x);
      sampled[2] = std::min(sampled[2], y);
      sampled[3] = std::max(sampled[3], y);
    }
    ASSERT_TRUE(std::all_of(p.valid.begin(), p.valid.end(), [](bool v) { return v; }));
    EXPECT_LT((sampled - p.edges).cwiseAbs().maxCoeff(), .05);
    EdgeMeasurement m;
    m.edges = p.edges;
    m.R = edgeNoise(3, 3, 10);
    const auto init = invertBox(m, camera());
    ASSERT_TRUE(init.valid);
    EXPECT_LT((predictEdges(init.bearing, init.lambda, camera()).edges - p.edges).norm(), 1e-6);
    for (int clipped = 0; clipped < 4; ++clipped) {
      auto partial = m;
      partial.censored[clipped] = true;
      auto inverse = invertBox(partial, camera());
      ASSERT_TRUE(inverse.valid);
      EXPECT_LT((predictEdges(inverse.bearing, inverse.lambda, camera()).edges - p.edges).norm(),
                1e-6);
    }
  }
}
TEST(SphereGeometry, RectCensoringAndInvalidProjection) {
  EdgeMeasurement m;
  ASSERT_TRUE(classifyCensoring(Edges4(-20, 50, 100, 200), {0, 640, 0, 480}, 2, .1, &m));
  EXPECT_TRUE(m.censored[0]);
  EXPECT_TRUE(m.censored[2]);
  EXPECT_TRUE(m.censored[3]);
  EXPECT_FALSE(m.censored[1]);
  EXPECT_FALSE(invertBox(m, camera()).valid);
  ASSERT_TRUE(classifyCensoring(Edges4(99, 180, 130, 200), {100, 300, 100, 300}, 2, .1, &m));
  EXPECT_TRUE(m.censored[0]);
  EXPECT_EQ(m.bounds[0], 100);
  EXPECT_FALSE(classifyCensoring(Edges4(-30, -1, 10, 20), {0, 640, 0, 480}, 2, .1, &m));
  auto behind = predictEdges(-Vector3::UnitZ(), -2, camera());
  EXPECT_EQ(std::count(behind.valid.begin(), behind.valid.end(), true), 0);
}
TEST(CameraProjection, KeepsOffscreenPixelsAndReportsVisibility) {
  CameraModel model;
  auto config = camera();
  config.clip_output_to_image = true;
  model.configure(config);
  double u, v;
  bool visible = true;
  ASSERT_TRUE(model.pixelFromBearing({1, 0, 1}, &u, &v, &visible));
  EXPECT_FALSE(visible);
  EXPECT_DOUBLE_EQ(u, 1320);
  ASSERT_TRUE(model.pixelFromBearing({0, 0, 1}, &u, &v, &visible));
  EXPECT_TRUE(visible);
  EXPECT_FALSE(model.pixelFromBearing({0, 0, -1}, &u, &v, &visible));
  EXPECT_FALSE(visible);
  swarm_msgs::BoundingBox box;
  model.measurementToBox(Measurement(-10, 20, 40, 40), &box, true);
  EXPECT_EQ(box.xmin, -30);
}
TEST(MscJacobian, T2ContinuousFAndObservationH) {
  std::mt19937 rng(412);
  std::normal_distribution<double> noise(0, 1);
  MscConfig cfg;
  cfg.ownship_accel = true;
  cfg.msc_coupling = true;
  for (int trial = 0; trial < 100; ++trial) {
    MscState s;
    s.b = Vector3(.3 * noise(rng), .3 * noise(rng), 1).normalized();
    s.E = tangentBasis(s.b);
    s.u = s.E * Eigen::Vector2d(noise(rng), noise(rng));
    s.eta = .2 * noise(rng);
    s.lambda = -3 + .1 * noise(rng);
    s.delta = -1.2;
    const Vector3 accel(2 * noise(rng), 2 * noise(rng), 2 * noise(rng));
    // 先传播名义/扰动状态，再在传播后的共同切空间比较。仅微分 drift 会漏掉曲率。
    auto difference = [](const MscState& nominal, const MscState& other) {
      MscError e;
      e.head<2>() = nominal.E.transpose() * logMap(nominal.b, other.b);
      const auto R = Eigen::Quaterniond::FromTwoVectors(other.b, nominal.b).toRotationMatrix();
      e.segment<2>(2) = nominal.E.transpose() * (R * other.u - nominal.u);
      e[4] = other.eta - nominal.eta;
      e[5] = other.lambda - nominal.lambda;
      e[6] = other.delta - nominal.delta;
      return e;
    };
    auto numericalF = [&](double h) {
      constexpr double eps = 1e-4;
      auto nominal = s;
      MscFilter::step(&nominal, h, accel, cfg, false);
      MscCovariance phi;
      for (int col = 0; col < 7; ++col) {
        MscError dx = MscError::Zero();
        dx[col] = eps;
        auto p = s, n = s;
        MscFilter::inject(&p, dx);
        MscFilter::inject(&n, -dx);
        MscFilter::step(&p, h, accel, cfg, false);
        MscFilter::step(&n, h, accel, cfg, false);
        phi.col(col) = (difference(nominal, p) - difference(nominal, n)) / (2 * eps);
      }
      return MscCovariance((phi - MscCovariance::Identity()) / h);
    };
    for (int stage = 0; stage < 3; ++stage) {
      cfg.msc_coupling = stage > 0;
      cfg.ownship_accel = stage > 1;
      const MscCovariance numeric = 2 * numericalF(1e-5) - numericalF(2e-5);
      EXPECT_LT((numeric - MscFilter::processJacobian(s, accel, cfg)).norm() / numeric.norm(), 1e-4);
    }
    const auto H = edgeJacobian(s.b, s.E, s.lambda, Eigen::Matrix3d::Identity(), camera());
    // 独立微分：切平面线性扰动后归一化，步长不同于实现。
    EdgeJacobian independent = EdgeJacobian::Zero();
    for (int col : {0, 1, 5}) {
      const Vector3 d = col == 5 ? Vector3::Zero().eval() : Vector3(s.E.col(col) * 1e-7);
      independent.col(col) =
          (predictEdges((s.b + d).normalized(), s.lambda + (col == 5 ? 1e-7 : 0), camera()).edges -
           predictEdges((s.b - d).normalized(), s.lambda - (col == 5 ? 1e-7 : 0), camera()).edges) /
          2e-7;
    }
    EXPECT_LT((H - independent).norm() / independent.norm(), 1e-4);
  }
}
}  // namespace
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
