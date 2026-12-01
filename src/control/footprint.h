#pragma once

// Body-frame signed distance, separating normal and contact moment arm for an oriented box.

#include "core/types.h"

#include <algorithm>
#include <cmath>

namespace omninav {

struct FootprintContact {
  double sd{0.0};   // signed distance from q to the box [m]: >0 outside, <0 inside
  Vec2 c_body{};    // nearest point on the box boundary, body frame [m]
  Vec2 n_body{};    // unit separating normal (obstacle -> robot), body frame
  bool degenerate{false}; // true when the normal is ill-defined (q on boundary)
};

// q = obstacle point in BODY frame; (ax, ay) = footprint half-extents [m].
inline FootprintContact pointToBox(const Vec2& q, double ax, double ay) {
  const double dx = std::abs(q.x) - ax;
  const double dy = std::abs(q.y) - ay;
  FootprintContact r;
  if (dx > 0.0 || dy > 0.0) {
    // OUTSIDE: nearest point is the clamp of q to the box.
    const double cx = std::clamp(q.x, -ax, ax);
    const double cy = std::clamp(q.y, -ay, ay);
    r.c_body = Vec2{cx, cy};
    const double ex = q.x - cx, ey = q.y - cy; // box-surface -> obstacle
    const double d = std::hypot(ex, ey);
    r.sd = d;
    if (d > 1e-12) {
      r.n_body = Vec2{-ex / d, -ey / d}; // (c - q)/d : obstacle -> robot
    } else {
      r.degenerate = true; // exactly on a face/corner
    }
  } else {
    // Inside the box, the nearest face sets the exit. The normal points inward
    // (obstacle toward robot center), continuous with the exterior gradient.
    if (dx > dy) { // x-face nearest (both dx,dy <= 0; larger = closer to 0)
      r.sd = dx;
      r.c_body = Vec2{std::copysign(ax, q.x), q.y};
      r.n_body = Vec2{-std::copysign(1.0, q.x), 0.0};
    } else {       // y-face nearest
      r.sd = dy;
      r.c_body = Vec2{q.x, std::copysign(ay, q.y)};
      r.n_body = Vec2{0.0, -std::copysign(1.0, q.y)};
    }
  }
  return r;
}

// Moment arm of the contact normal about the body origin, (r_c x n_hat)_z.
// FRAME-INVARIANT (both rotate by R(psi)), so compute it in body frame:
// this is the CBF row's coefficient on yaw rate omega.
inline double contactMomentArm(const FootprintContact& fc) {
  return fc.c_body.x * fc.n_body.y - fc.c_body.y * fc.n_body.x;
}

} // namespace omninav
