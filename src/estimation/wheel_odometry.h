#pragma once
#include "core/messages.h"
#include <array>

namespace omninav {
// Planar encoder odometry. No simulator pose, actuator command, or ROS input.
// Rolling constraints are supplemented with low-weight no-lateral-slip priors;
// parallel wheels cannot observe strafe. Covariance explicitly reflects this.
class WheelOdometry {
 public:
  bool update(const ModuleFeedback& feedback);
  const RobotState& state() const { return state_; }
  const std::array<double, 9>& covariance() const { return covariance_; }
  bool healthy() const { return healthy_; }
 private:
  RobotState state_{};
  std::array<double, 9> covariance_{};
  bool initialized_{false}, healthy_{false};
};
} // namespace omninav