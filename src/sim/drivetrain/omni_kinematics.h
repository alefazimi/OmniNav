#pragma once

#include <array>

#include "core/messages.h"

namespace omninav {

struct WheelModuleTarget {
  double steer_rad;
  double wheel_radps;  // Signed speed before actuator polarity.
};

// FL, FR, BL, BR targets from body twist. Use measured steer for the shortest turn;
// hold the last steering angles on stop.
class OmniKinematics {
 public:
  static constexpr int kNumModules = 4;
  static constexpr double kWheelRadiusM = 0.09;

  std::array<WheelModuleTarget, kNumModules> solve_module_targets(
      const Twist& requested_body_twist,
      const std::array<double, kNumModules>& current_steer_rad);

 private:
  std::array<double, kNumModules> last_steer_target_rad_{};
};

}  // namespace omninav