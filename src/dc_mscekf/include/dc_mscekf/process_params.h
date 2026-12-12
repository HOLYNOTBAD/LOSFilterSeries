#pragma once

namespace dc_mscekf {
// Optional external process calibration. The standalone MSC node keeps these defaults.
namespace parameter_limits {
constexpr double q_mult_min = 0.5, q_mult_max = 8.0;
constexpr double delta_information_ratio = 0.95;
}
struct ProcessParams {
  double q_tan_mult = 1.0, q_rad_mult = 1.0;
  bool has_delta_prior = false;
  double delta_mean = -1.2, delta_std = 0.65;
  double turn_rate = 0.0;
  bool valid = true;
};
}  // namespace dc_mscekf
