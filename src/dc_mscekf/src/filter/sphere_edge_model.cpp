#include "dc_mscekf/sphere_edge_model.h"

#include <cmath>
#include <stdexcept>

namespace dc_mscekf {
Vector3 expMap(const Vector3& b, const Vector3& tangent) {
  const Vector3 v = tangent - b.dot(tangent) * b;
  const double angle = v.norm();
  return (std::cos(angle) * b + (angle < 1e-10 ? 1.0 : std::sin(angle) / angle) * v).normalized();
}
Vector3 logMap(const Vector3& b, const Vector3& other) {
  const Vector3 v = other - b.dot(other) * b;
  const double length = v.norm();
  if (length < 1e-12) return Vector3::Zero();
  return v * (std::atan2(length, b.dot(other)) / length);
}
Basis tangentBasis(const Vector3& b) {
  Basis E;
  Vector3 seed = std::abs(b.x()) < 0.9 ? Vector3::UnitX() : Vector3::UnitY();
  E.col(0) = (seed - b.dot(seed) * b).normalized();
  E.col(1) = b.cross(E.col(0)).normalized();
  return E;
}
EdgePrediction predictEdges(const Vector3& c, double lambda, const CameraModelConfig& camera) {
  EdgePrediction result;
  // log(R/r) >= 0 places the camera inside the target sphere. Do not turn an
  // invalid state into a different valid sphere by clamping its radius.
  if (!c.allFinite() || !std::isfinite(lambda) || lambda >= 0 || c.z() <= 0) return result;
  const double radius = std::exp(lambda);
  for (int axis = 0; axis < 2; ++axis) {
    const double k = std::hypot(c[axis], c.z());
    if (k <= radius) continue;
    const double alpha = std::atan2(c[axis], c.z()), psi = std::asin(radius / k);
    for (int side = 0; side < 2; ++side) {
      const int i = 2 * axis + side;
      const double angle = alpha + (side ? psi : -psi);
      if (std::abs(angle) >= M_PI_2 - 1e-8) continue;
      result.edges[i] =
          (axis ? camera.cy : camera.cx) + (axis ? camera.fy : camera.fx) * std::tan(angle);
      result.valid[i] = std::isfinite(result.edges[i]);
    }
  }
  return result;
}
EdgeJacobian edgeJacobian(const Vector3& b, const Basis& E, double lambda,
                          const Eigen::Matrix3d& R_cw, const CameraModelConfig& camera,
                          std::array<bool, 4>* valid) {
  EdgeJacobian H = EdgeJacobian::Zero();
  auto ok = predictEdges(R_cw * b, lambda, camera).valid;
  constexpr double eps = 1e-6;
  for (int j : {0, 1, 5}) {
    const auto plus = predictEdges(R_cw * (j == 5 ? b : expMap(b, eps * E.col(j))),
                                   lambda + (j == 5 ? eps : 0), camera);
    const auto minus = predictEdges(R_cw * (j == 5 ? b : expMap(b, -eps * E.col(j))),
                                    lambda - (j == 5 ? eps : 0), camera);
    for (int i = 0; i < 4; ++i) {
      ok[i] = ok[i] && plus.valid[i] && minus.valid[i];
      if (ok[i]) H(i, j) = (plus.edges[i] - minus.edges[i]) / (2 * eps);
    }
  }
  for (int i = 0; i < 4; ++i)
    if (!ok[i]) H.row(i).setZero();
  if (valid) *valid = ok;
  return H;
}
bool classifyCensoring(const Edges4& raw, const ImageRect& rect, double margin, double kappa,
                       EdgeMeasurement* m) {
  if (!m || !raw.allFinite() || raw[1] <= raw[0] || raw[3] <= raw[2] || rect.xmax <= rect.xmin ||
      rect.ymax <= rect.ymin)
    return false;
  const double lo[2] = {rect.xmin, rect.ymin}, hi[2] = {rect.xmax, rect.ymax};
  for (int axis = 0; axis < 2; ++axis) {
    const int i = 2 * axis;
    m->edges[i] = math::clamp(raw[i], lo[axis], hi[axis]);
    m->edges[i + 1] = math::clamp(raw[i + 1], lo[axis], hi[axis]);
    if (m->edges[i + 1] <= m->edges[i]) return false;
    m->censored[i] = m->edges[i] <= lo[axis] + margin;
    m->censored[i + 1] = m->edges[i + 1] >= hi[axis] - 1 - margin;
    m->bounds[i] = m->censored[i] ? lo[axis] : m->edges[i];
    m->bounds[i + 1] = m->censored[i + 1] ? hi[axis] - 1 : m->edges[i + 1];
  }
  const bool clipped_x = m->censored[0] || m->censored[1];
  const bool clipped_y = m->censored[2] || m->censored[3];
  const double w = m->edges[1] - m->edges[0], h = m->edges[3] - m->edges[2];
  auto indirect = [&](int i) {
    if (!m->censored[i]) {
      m->censored[i] = true;
      m->bounds[i] = m->edges[i];
    }
  };
  if (clipped_x && w < (0.5 + kappa) * h) {
    indirect(2);
    indirect(3);
  }
  if (clipped_y && h < (0.5 + kappa) * w) {
    indirect(0);
    indirect(1);
  }
  return true;
}
InitResult invertBox(const EdgeMeasurement& m, const CameraModelConfig& camera) {
  InitResult result;
  const bool full_x = !m.censored[0] && !m.censored[1];
  const bool full_y = !m.censored[2] && !m.censored[3];
  if ((!full_x && !full_y) || (m.censored[0] && m.censored[1]) || (m.censored[2] && m.censored[3]))
    return result;
  double angle[4];
  for (int i = 0; i < 4; ++i)
    angle[i] =
        std::atan((m.edges[i] - (i < 2 ? camera.cx : camera.cy)) / (i < 2 ? camera.fx : camera.fy));
  double tx = std::tan((angle[0] + angle[1]) / 2), ty = std::tan((angle[2] + angle[3]) / 2);
  if (!full_y) {
    const int i = m.censored[2] ? 3 : 2;
    ty = std::tan(angle[i]) + (i == 2 ? 1 : -1) * std::sqrt(1 + tx * tx) *
                                  std::sin((angle[1] - angle[0]) / 2) / std::cos(angle[i]);
  }
  if (!full_x) {
    const int i = m.censored[0] ? 1 : 0;
    tx = std::tan(angle[i]) + (i == 0 ? 1 : -1) * std::sqrt(1 + ty * ty) *
                                  std::sin((angle[3] - angle[2]) / 2) / std::cos(angle[i]);
  }
  result.bearing = Vector3(tx, ty, 1).normalized();
  double radius = 0, variance = 0;
  int count = 0;
  for (int axis = 0; axis < 2; ++axis)
    if (axis ? full_y : full_x) {
      const int i = 2 * axis;
      radius += std::hypot(result.bearing[axis], result.bearing.z()) *
                std::sin((angle[i + 1] - angle[i]) / 2);
      const double width = m.edges[i + 1] - m.edges[i];
      if (width <= 0) return result;
      variance += (m.R(i, i) + m.R(i + 1, i + 1) - 2 * m.R(i, i + 1)) / (width * width);
      ++count;
    }
  radius /= count;
  if (!(radius > 0 && radius < 1)) return result;
  result.lambda = std::log(radius);
  result.lambda_std = std::sqrt(std::max(1e-10, variance / (count * count)));
  result.valid = true;
  return result;
}
Eigen::Matrix4d edgeNoise(double sx, double sy, double sh) {
  Eigen::Matrix4d R = Eigen::Matrix4d::Zero();
  for (int axis = 0; axis < 2; ++axis) {
    const double c = axis ? sy * sy : sx * sx, h = sh * sh;
    R.block<2, 2>(2 * axis, 2 * axis) << c + h, c - h, c - h, c + h;
  }
  return R;
}
}  // namespace dc_mscekf
