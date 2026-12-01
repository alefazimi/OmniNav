#pragma once

#include "core/types.h"

#include <cmath>
#include <cstddef>
#include <vector>

namespace omninav {

// One camera frame's free space, WORLD frame and intrinsics-free so the grid can
// use it with pure geometry. Produced by DepthProjector alongside the obstacle
// Scan; consumed by OccupancyGrid::clearObserved.
struct FreeProfile {
  Vec2   origin_w{};             // camera planar origin at image time [m, WORLD]
  double forward_bearing_w{0.0}; // world bearing of the camera optical axis [rad], (-pi, pi]
  double half_hfov_rad{0.0};     // half horizontal FOV [rad]
  double cover_from_m{0.0};      // vertical-coverage floor [m]: cells nearer are
                                 // in the vertical blind cone -> never cleared
  // Per sector: min(nearest obstacle, farthest floor, clear_range); no floor means zero.
  std::vector<float> free_range_m;
  TimeNs t_ns{0};

  // Shared by projector and grid: half-open bins from -half_hfov, clamped at the edges.
  // Input is relative to the optical axis [rad], not the QP's full-circle bearing.
  int sectorOf(double rel_bearing_rad) const {
    const int n = static_cast<int>(free_range_m.size());
    const double step = 2.0 * half_hfov_rad / n;          // n>=1 by contract
    int s = static_cast<int>(
        std::floor((rel_bearing_rad + half_hfov_rad) / step));
    if (s < 0) s = 0; else if (s >= n) s = n - 1;
    return s;
  }
};

} // namespace omninav
