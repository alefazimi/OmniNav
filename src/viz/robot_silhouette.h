#pragma once

// World-frame outlines of the chassis and steered wheels for the console.

#include "core/params.h"
#include "core/types.h"

#include <array>
#include <cmath>
#include <vector>

namespace omninav {

// Per-module commanded steer angle [rad, BODY] from a BODY twist, module order
// FL,FR,BL,BR. delta_i = atan2(vy + w*s_ix, vx - w*s_iy) with steer-axis
// offsets s_i = (+-module_x_m, +-module_y_m). Same geometry as OmniKinematics,
// without its choice of rolling direction.
inline std::array<double, 4> moduleSteerAngles(const Twist2& u_body,
                                               const Params& p) {
  const double sx[4] = {p.module_x_m, p.module_x_m, -p.module_x_m, -p.module_x_m};
  const double sy[4] = {p.module_y_m, -p.module_y_m, p.module_y_m, -p.module_y_m};
  std::array<double, 4> delta{};
  for (int i = 0; i < 4; ++i) {
    const double wx = u_body.vx - u_body.w * sy[i];
    const double wy = u_body.vy + u_body.w * sx[i];
    delta[i] = std::atan2(wy, wx);
  }
  return delta;
}

// Five closed world-frame loops: chassis followed by wheels in FL/FR/BL/BR order.
inline std::vector<std::vector<Vec2>> robotSilhouetteStrips(
    const Pose2& T_WB, const std::array<double, 4>& delta, const Params& p) {
  const double cy = std::cos(T_WB.yaw_rad), sy = std::sin(T_WB.yaw_rad);
  auto toWorld = [&](const Vec2& b) {
    return Vec2{T_WB.x_m + cy * b.x - sy * b.y, T_WB.y_m + sy * b.x + cy * b.y};
  };
  std::vector<std::vector<Vec2>> out;
  out.reserve(5);

  // [0] chassis oriented box (front-left corner first, closing point repeats).
  const double hx = p.chassis_half_x_m, hy = p.chassis_half_y_m;
  out.push_back({toWorld({hx, hy}), toWorld({hx, -hy}), toWorld({-hx, -hy}),
                 toWorld({-hx, hy}), toWorld({hx, hy})});

  // [1..4] wheels. off_sign follows module_y sign: FL,BL = +, FR,BR = -.
  const double sx[4] = {p.module_x_m, p.module_x_m, -p.module_x_m, -p.module_x_m};
  const double sylo[4] = {p.module_y_m, -p.module_y_m, p.module_y_m, -p.module_y_m};
  const double off[4] = {+1.0, -1.0, +1.0, -1.0};
  const double hl = p.wheel_radius_m;           // half-length (along steer)
  const double hw = 0.5 * p.wheel_draw_width_m; // half-width (perpendicular)
  for (int i = 0; i < 4; ++i) {
    const double cd = std::cos(delta[i]), sd = std::sin(delta[i]);
    const double k = off[i] * p.wheel_offset_m;       // caster trail magnitude
    const Vec2 center{sx[i] - sd * k, sylo[i] + cd * k};  // s_i + R(delta)*(0,k)
    auto corner = [&](double a, double w) {
      return toWorld(Vec2{center.x + a * hl * cd + w * hw * (-sd),
                          center.y + a * hl * sd + w * hw * cd});
    };
    out.push_back({corner(+1, +1), corner(+1, -1), corner(-1, -1),
                   corner(-1, +1), corner(+1, +1)});
  }
  return out;
}

}  // namespace omninav
