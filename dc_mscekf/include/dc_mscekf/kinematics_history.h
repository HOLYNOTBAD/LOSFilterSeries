#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <iterator>
#include <stdexcept>

#include <Eigen/Core>
#include <ros/time.h>

namespace dc_mscekf {

enum class AccelLookup { Empty, InRange, HeldBefore, HeldAfter };

// Time-indexed ENU acceleration in m/s². Each replay trial owns its history.
class KinematicsHistory {
 public:
  explicit KinematicsHistory(ros::Duration duration = ros::Duration(1, 0)) {
    if (duration.toNSec() <= 0) {
      throw std::invalid_argument("history duration must be positive");
    }
    window_ns_ = static_cast<std::uint64_t>(duration.toNSec());
  }

  bool push(const ros::Time& stamp, const Eigen::Vector3d& accel_w) {
    const auto ns = stamp.toNSec();
    if (!accel_w.allFinite() || (!samples_.empty() && ns < samples_.back().ns)) {
      return false;
    }
    if (!samples_.empty() && ns == samples_.back().ns) {
      samples_.back().accel_w = accel_w;
      return true;
    }

    samples_.push_back({ns, accel_w});
    // Keep the left interpolation neighbour when the cutoff falls between samples.
    while (samples_.size() >= 2 && ns - samples_[1].ns >= window_ns_) {
      samples_.pop_front();
    }
    return true;
  }

  // Outside the retained samples, return the nearest endpoint and indicate its side.
  // Empty leaves accel_w untouched.
  AccelLookup accelAt(const ros::Time& stamp, Eigen::Vector3d& accel_w) const {
    if (samples_.empty()) return AccelLookup::Empty;
    const auto ns = stamp.toNSec();
    if (ns < samples_.front().ns) {
      accel_w = samples_.front().accel_w;
      return AccelLookup::HeldBefore;
    }
    if (ns > samples_.back().ns) {
      accel_w = samples_.back().accel_w;
      return AccelLookup::HeldAfter;
    }

    const auto right = std::lower_bound(
        samples_.begin(), samples_.end(), ns,
        [](const Sample& sample, std::uint64_t value) { return sample.ns < value; });
    if (right->ns == ns) {
      accel_w = right->accel_w;
    } else {
      const auto left = std::prev(right);
      const double fraction = static_cast<double>(ns - left->ns) / (right->ns - left->ns);
      accel_w = (1.0 - fraction) * left->accel_w + fraction * right->accel_w;
    }
    return AccelLookup::InRange;
  }

  void clear() { samples_.clear(); }

  // Neural features must not interpolate across the exposure time into a later
  // IMU sample. Core propagation keeps its existing interpolation convention.
  bool causalAccelAt(const ros::Time& stamp, double max_age_s,
                     Eigen::Vector3d& accel_w) const {
    const auto ns = stamp.toNSec();
    const auto right = std::upper_bound(samples_.begin(), samples_.end(), ns,
        [](std::uint64_t value, const Sample& sample) { return value < sample.ns; });
    if (right == samples_.begin()) return false;
    const auto sample = std::prev(right);
    if ((ns - sample->ns) * 1e-9 > max_age_s) return false;
    accel_w = sample->accel_w;
    return true;
  }

 private:
  struct Sample {
    std::uint64_t ns;
    Eigen::Vector3d accel_w;
  };
  std::deque<Sample> samples_;
  std::uint64_t window_ns_;
};

}  // namespace dc_mscekf
