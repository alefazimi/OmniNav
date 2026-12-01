#include "estimation/wheel_odometry.h"
#include <algorithm>
#include <cmath>

namespace omninav {
bool WheelOdometry::update(const ModuleFeedback& f) {
  healthy_ = false;
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(f.steer_rad[i]) || !std::isfinite(f.steer_rate_radps[i]) ||
        !std::isfinite(f.wheel_rate_radps[i])) return false;
  if (f.t_ns < 0 || (initialized_ && f.t_ns <= state_.t_ns)) return false;
  const double dt = initialized_ ? (f.t_ns - state_.t_ns) * 1e-9 : 0.0;
  if (dt > 0.25) { state_.t_ns = f.t_ns; return false; }
  constexpr double x[] = {0.24, 0.24, -0.24, -0.24};
  constexpr double y[] = {0.18, -0.18, 0.18, -0.18};
  constexpr double radius = 0.09, offset = 0.045;
  double a[3][3]{}, b[3]{};
  auto row = [&](const double* h, double z, double weight) {
    for (int j = 0; j < 3; ++j) {
      b[j] += weight * h[j] * z;
      for (int k = 0; k < 3; ++k) a[j][k] += weight * h[j] * h[k];
    }
  };
  double lateral_uncertainty = 0;
  for (int i = 0; i < 4; ++i) {
    const double c = std::cos(f.steer_rad[i]), s = std::sin(f.steer_rad[i]);
    // Contact offset is lateral: +45 mm left, -45 mm right in caster frame.
    const double lateral_offset = (i & 1) ? -offset : offset;
    const double rolling[] = {c, s, -y[i]*c + x[i]*s - lateral_offset};
    const double side[] = {-s, c, y[i]*s + x[i]*c};
    const double sign = (i & 1) ? 1.0 : -1.0;
    const double speed = sign * radius * f.wheel_rate_radps[i] +
                         lateral_offset * f.steer_rate_radps[i];
    row(rolling, speed, 1.0);
    row(side, 0.0, 0.05); // explicit slip prior, not another sensor measurement
    lateral_uncertainty += std::abs(f.steer_rate_radps[i]);
  }
  double aug[3][7]{};
  for (int j = 0; j < 3; ++j) {
    for (int k = 0; k < 3; ++k) aug[j][k] = a[j][k];
    aug[j][3] = b[j]; aug[j][4+j] = 1;
  }
  for (int j = 0; j < 3; ++j) {
    int pivot = j;
    for (int k = j+1; k < 3; ++k)
      if (std::abs(aug[k][j]) > std::abs(aug[pivot][j])) pivot = k;
    if (std::abs(aug[pivot][j]) < 1e-9) return false;
    for (int k = 0; k < 7; ++k) std::swap(aug[j][k], aug[pivot][k]);
    const double scale = aug[j][j];
    for (double& v : aug[j]) v /= scale;
    for (int r = 0; r < 3; ++r) if (r != j) {
      const double factor = aug[r][j];
      for (int k = 0; k < 7; ++k) aug[r][k] -= factor * aug[j][k];
    }
  }
  const double vx = aug[0][3], vy = aug[1][3], w = aug[2][3];
  if (!std::isfinite(vx+vy+w) || std::hypot(vx,vy) > 3 || std::abs(w) > 6) return false;
  const double yaw = state_.yaw_rad + w * dt * 0.5;
  state_.vx_mps = std::cos(yaw)*vx - std::sin(yaw)*vy;
  state_.vy_mps = std::sin(yaw)*vx + std::cos(yaw)*vy;
  state_.yaw_rate_radps = w;
  state_.x_m += state_.vx_mps * dt; state_.y_m += state_.vy_mps * dt;
  state_.yaw_rad = std::remainder(state_.yaw_rad + w*dt, 2*M_PI);
  state_.t_ns = f.t_ns;
  const double variance = 0.0025 + lateral_uncertainty * 0.002;
  for (int j = 0; j < 3; ++j)
    for (int k = 0; k < 3; ++k) covariance_[3*j+k] = variance * aug[j][4+k];
  initialized_ = healthy_ = true;
  return true;
}
} // namespace omninav