#pragma once

// Map world y-up to screen y-down here only. Center and scale are in world m and px/m.

#include <cmath>

#include "core/types.h"

namespace omninav {

struct PanelView {
  float cx_px{0.0f};      // panel center pixel (screen coords, y-down)
  float cy_px{0.0f};
  float px_per_m{60.0f};  // zoom [px/m]
  Vec2 center_w{};        // world point [m] shown at (cx_px, cy_px)
};

inline Vec2 worldToPanel(const PanelView& v, const Vec2& p_w) {
  const double dx = p_w.x - v.center_w.x;
  const double dy = p_w.y - v.center_w.y;
  return Vec2{v.cx_px + dx * v.px_per_m,
             v.cy_px - dy * v.px_per_m};  // world +y -> screen up
}

inline Vec2 panelToWorld(const PanelView& v, const Vec2& p_px) {
  const double dx = (p_px.x - v.cx_px) / v.px_per_m;
  const double dy = (v.cy_px - p_px.y) / v.px_per_m;  // invert y-down
  return Vec2{v.center_w.x + dx, v.center_w.y + dy};
}

// Multiplicative scroll-zoom for the map view: each wheel notch scales
// px_per_m by 1.1, clamped to [15, 400] px/m. Monotonic in wheel. Pure --
// (std::pow via core/types.h's <cmath>).
inline float clampZoom(float px_per_m, float wheel) {
  float z = px_per_m * std::pow(1.1f, wheel);
  if (z < 15.0f) z = 15.0f;
  if (z > 400.0f) z = 400.0f;
  return z;
}

// BODY twist -> WORLD linear velocity [m/s]: rotate (vx, vy) by yaw; w is
// ignored (angular, frame-free). Used for the map's u_des/u_safe arrows.
inline Vec2 bodyToWorldVel(const Twist2& u_body, double yaw_rad) {
  return bodyToWorld(Vec2{u_body.vx, u_body.vy}, yaw_rad);
}

}  // namespace omninav
