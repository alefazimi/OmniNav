#pragma once

// Plant/robot messages use SI units and a shared simulation clock (ns).

#include <array>
#include <cstdint>

namespace omninav {

// Plant -> stack: the robot's measured planar state. WORLD frame.
struct RobotState {
  double x_m, y_m, yaw_rad;               // WORLD
  double vx_mps, vy_mps, yaw_rate_radps;  // WORLD
  int64_t t_ns;
};

// Measured joints in raw axis coordinates, FL/FR/BL/BR; never actuator targets.
struct ModuleFeedback {
  std::array<double, 4> steer_rad{};
  std::array<double, 4> steer_rate_radps{};
  std::array<double, 4> wheel_rad{};
  std::array<double, 4> wheel_rate_radps{};
  int64_t t_ns{0};
};

// Borrowed optical-axis depth [m], top row first; valid only during the callback.
// No-hit threshold: 0.99 * zfar * stat.extent.
struct DepthFrame {
  int cam;
  const float* depth_m;
  int width, height;
  int64_t t_ns;
};

// Operator -> stack: raw teleop intent, BODY frame, before any shaping.
struct OperatorCmd {
  double vx_mps, vy_mps, wz_radps;  // BODY
  int64_t t_ns;
  uint64_t seq;
};

// Body twist published once per control tick; the plant computes wheel commands.
struct Twist {
  double vx_mps, vy_mps, wz_radps;  // BODY
};

}  // namespace omninav
