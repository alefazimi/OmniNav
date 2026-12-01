#pragma once
// Limit parasitic lateral surface speed while a wheel turns toward its target.
// Suppress drive when the steer error reaches a quarter turn.
#include <algorithm>
#include <cmath>

inline double driveProfileRadps(double base_radps, double theta_err_rad,
                                 double r_wheel_m, double lat_budget_mps) {
  const double theta = std::remainder(theta_err_rad, 2.0 * M_PI);   // (-pi, pi]
  const double proj = base_radps * std::max(std::cos(theta), 0.0);  // [rad/s]
  const double s = std::sin(std::fabs(theta));                      // in [0, 1]
  if (s <= 0.0) return proj;   // theta == 0 (or +-pi): nothing to clamp
  const double bound = lat_budget_mps / (r_wheel_m * s);             // [rad/s]
  return std::clamp(proj, -bound, bound);
}
