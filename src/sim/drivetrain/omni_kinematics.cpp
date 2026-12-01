#include "sim/drivetrain/omni_kinematics.h"

#include <cmath>

namespace omninav {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kSteerLimitRad = 1.6580627893946132;  // 95 degrees
constexpr double kModuleXBodyM[] = {0.24, 0.24, -0.24, -0.24};
constexpr double kModuleYBodyM[] = {0.18, -0.18, 0.18, -0.18};
constexpr double kHoldTranslationMps = 0.02;
constexpr double kHoldYawRadps = 0.05;
constexpr double kUndefinedDirectionMps = 1e-6;

double wrap_angle_rad(double angle_rad) {
  return std::remainder(angle_rad, 2.0 * kPi);
}

// A half-turn reverses wheel speed. Forward wins exact ties.
WheelModuleTarget choose_target(double direction_rad, double speed_mps, double current_rad) {
  const double reversed_rad = wrap_angle_rad(direction_rad + kPi);
  const bool reverse = std::abs(direction_rad) > kSteerLimitRad ||
      (std::abs(reversed_rad) <= kSteerLimitRad &&
       std::abs(wrap_angle_rad(reversed_rad - current_rad)) <
       std::abs(wrap_angle_rad(direction_rad - current_rad)));
  const double wheel_radps = speed_mps / OmniKinematics::kWheelRadiusM;
  return reverse ? WheelModuleTarget{reversed_rad, -wheel_radps}
                 : WheelModuleTarget{direction_rad, wheel_radps};
}
}  // namespace

std::array<WheelModuleTarget, OmniKinematics::kNumModules> OmniKinematics::solve_module_targets(
    const Twist& requested_body_twist, const std::array<double, kNumModules>& current_steer_rad) {
  const auto [vx_mps, vy_mps, yaw_radps] = requested_body_twist;
  const bool stopped = std::hypot(vx_mps, vy_mps) < kHoldTranslationMps &&
                       std::abs(yaw_radps) < kHoldYawRadps;
  std::array<WheelModuleTarget, kNumModules> targets{};
  for (int i = 0; i < kNumModules; ++i) {
    targets[i] = {last_steer_target_rad_[i], 0.0};
    if (stopped) continue;

    const double module_vx_mps = vx_mps - yaw_radps * kModuleYBodyM[i];
    const double module_vy_mps = vy_mps + yaw_radps * kModuleXBodyM[i];
    const double speed_mps = std::hypot(module_vx_mps, module_vy_mps);
    // A moving base can pivot about one module: hold only that module.
    if (speed_mps < kUndefinedDirectionMps) continue;

    targets[i] = choose_target(std::atan2(module_vy_mps, module_vx_mps), speed_mps, current_steer_rad[i]);
    last_steer_target_rad_[i] = targets[i].steer_rad;
  }
  return targets;
}

}  // namespace omninav