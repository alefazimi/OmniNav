// A fixed sequence against the reference drivetrain contract. No simulator,
// ROS, or reference checkout is needed to run it. Module order: FL, FR, BL, BR.
#include "sim/drivetrain/omni_kinematics.h"

#include <array>
#include <cmath>
#include <iostream>

int main() {
  using namespace omninav;
  using Four = std::array<double, 4>;
  OmniKinematics solver;
  const Four zero{};
  const double half_pi = std::acos(-1.0) / 2.0;
  // A unit spin gives each module 0.30 m/s at the 0.24 x 0.18 m offsets.
  const double spin_angle = std::atan2(0.24, 0.18);
  const Four spin_angles{-spin_angle, spin_angle, spin_angle, -spin_angle};
  auto check = [&](const char* step, Twist twist, Four measured, Four angles, Four speeds) {
    const auto actual = solver.solve_module_targets(twist, measured);
    for (int i = 0; i < 4; ++i) {
      if (!(std::abs(actual[i].steer_rad - angles[i]) < 1e-12 &&
            std::abs(actual[i].wheel_radps - speeds[i]) < 1e-12)) {
        std::cerr << step << ", module " << i << ": expected " << angles[i] << ", " << speeds[i]
                  << "; got " << actual[i].steer_rad << ", " << actual[i].wheel_radps << '\n';
        return false;
      }
    }
    return true;
  };

  const double spin = 0.30 / 0.09;
  if (!check("initial hold", {}, zero, zero, zero) ||
      !check("forward", {0.18,0,0}, zero, zero, {2,2,2,2}) ||
      !check("backward", {-0.18,0,0}, zero, zero, {-2,-2,-2,-2}) ||
      !check("strafe overlap", {0,0.09,0}, {0,-1,1,-1},
             {half_pi,-half_pi,half_pi,-half_pi}, {1,-1,1,-1}) ||
      !check("rotate", {0,0,1}, zero, spin_angles, {-spin,spin,-spin,spin}) ||
      !check("hold after rotation", {}, zero, spin_angles, zero) ||
      !check("subthreshold command", {0.019,0,0.049}, zero, spin_angles, zero)) return 1;

  // The base pivots exactly around FL. That wheel holds its last target,
  // not its measured angle; the three moving wheels still solve normally.
  const double diagonal = std::hypot(0.36, 0.48) / 0.09;
  if (!check("pivot about FL", {0.18,-0.24,1}, zero,
             {-spin_angle,0,-half_pi,-spin_angle}, {0,4,0.48/0.09,diagonal})) return 1;
  return 0;
}