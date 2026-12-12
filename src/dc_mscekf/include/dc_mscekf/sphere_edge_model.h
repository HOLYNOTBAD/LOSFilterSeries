#pragma once

#include <Eigen/Core>
#include <array>

#include "dc_mscekf/camera_model.h"

namespace dc_mscekf {
using Vector3 = Eigen::Vector3d;
using Basis = Eigen::Matrix<double, 3, 2>;
using Edges4 = Eigen::Vector4d;  // xmin, xmax, ymin, ymax，像素
using EdgeJacobian = Eigen::Matrix<double, 4, 7>;

struct ImageRect {
  double xmin, xmax, ymin, ymax;
};
struct EdgePrediction {
  Edges4 edges = Edges4::Zero();
  std::array<bool, 4> valid{{false, false, false, false}};
};
struct EdgeMeasurement {
  double confidence = 1.0;
  Edges4 edges = Edges4::Zero();
  Edges4 bounds = Edges4::Zero();
  std::array<bool, 4> censored{{false, false, false, false}};
  Eigen::Matrix4d R = Eigen::Matrix4d::Identity();
};
struct InitResult {
  bool valid = false;
  Vector3 bearing = Vector3::UnitZ();  // invertBox 返回相机系，节点转到 ENU
  double lambda = -4.6;
  double lambda_std = 0.5;
};

Vector3 expMap(const Vector3& b, const Vector3& tangent);
Vector3 logMap(const Vector3& b, const Vector3& other);
Basis tangentBasis(const Vector3& b);
EdgePrediction predictEdges(const Vector3& c, double lambda, const CameraModelConfig& camera);
EdgeJacobian edgeJacobian(const Vector3& b, const Basis& E, double lambda,
                          const Eigen::Matrix3d& R_cw, const CameraModelConfig& camera,
                          std::array<bool, 4>* valid = nullptr);
bool classifyCensoring(const Edges4& raw, const ImageRect& rect, double margin, double kappa,
                       EdgeMeasurement* measurement);
InitResult invertBox(const EdgeMeasurement& measurement, const CameraModelConfig& camera);
Eigen::Matrix4d edgeNoise(double sigma_center_x, double sigma_center_y, double sigma_half);
}  // namespace dc_mscekf
