#include "viz/cbf_view.h"

#include <algorithm>
#include <cmath>

namespace omninav {

namespace {

// Arrowhead half-angle: barbs sit +-30 deg off the reversed shaft direction.
constexpr double kHeadHalfAngleRad = M_PI / 6.0;

Vec2 rot(const Vec2& v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return Vec2{c * v.x - s * v.y, s * v.x + c * v.y};
}

// Append an arrow as two strips: shaft {from, to} + 3-point head
// {barb, tip, barb} trailing back toward `from`. Zero-length arrows append
// nothing (a dot would read as data).
void appendArrow(std::vector<std::vector<Vec2>>& group, const Vec2& from,
                 const Vec2& to, double head_frac) {
  const Vec2 shaft{to.x - from.x, to.y - from.y};
  const double len = norm(shaft);
  if (len < 1e-9) return;
  group.push_back({from, to});
  const double head_len = head_frac * len;
  const Vec2 back{shaft.x * (-head_len / len), shaft.y * (-head_len / len)};
  const Vec2 b1 = rot(back, kHeadHalfAngleRad);
  const Vec2 b2 = rot(back, -kHeadHalfAngleRad);
  group.push_back({Vec2{to.x + b1.x, to.y + b1.y}, to,
                   Vec2{to.x + b2.x, to.y + b2.y}});
}

} // namespace

CbfView buildCbfView(const CbfVizData& d, const CbfViewConfig& cfg) {
  CbfView v;
  if (!d.valid) return v;

  const double L = cfg.line_half_len_mps;

  // Origin crosshair (body velocity space: v_x forward, v_y left).
  v.axes.push_back({Vec2{-L, 0.0}, Vec2{L, 0.0}});
  v.axes.push_back({Vec2{0.0, -L}, Vec2{0.0, L}});

  // Cost level sets: ||u - u_des|| circles. Closed by REPEATING the first
  // point (exact, instead of trusting cos(2*pi) round-trips).
  for (int k = 1; k <= cfg.cost_ring_count; ++k) {
    const double r = cfg.cost_ring_step_mps * k;
    std::vector<Vec2> ring;
    ring.reserve(cfg.circle_segments + 1);
    for (int i = 0; i < cfg.circle_segments; ++i) {
      const double a = 2.0 * M_PI * i / cfg.circle_segments;
      ring.push_back(Vec2{d.u_des_b.x + r * std::cos(a),
                          d.u_des_b.y + r * std::sin(a)});
    }
    ring.push_back(ring.front());
    v.cost_rings.push_back(std::move(ring));
  }

  // Rotate the world-fixed speed octagon into the body-frame velocity plot.
  {
    const double R = d.v_cap / std::cos(M_PI / 8.0);
    std::vector<Vec2> oct;
    oct.reserve(9);
    for (int j = 0; j < 8; ++j) {
      const double a = (j + 0.5) * (M_PI / 4.0) - d.psi_rad;
      oct.push_back(Vec2{R * std::cos(a), R * std::sin(a)});
    }
    oct.push_back(oct.front());
    v.octagon.push_back(std::move(oct));
  }

  // Barrier rows: one half-plane boundary each (the line n_b . u = rhs,
  // drawn +-line_half_len about its foot n_b*rhs); active rows additionally
  // get a short feasible-direction stub along +n_b, and a world-overlay ray
  // from the selected obstacle point to the robot.
  const int n_rows = std::min(d.n_rows, kCbfVizMaxRows);
  for (int i = 0; i < n_rows; ++i) {
    const CbfVizRow& row = d.rows[i];
    const Vec2 foot{row.n_b.x * row.rhs, row.n_b.y * row.rhs};
    const Vec2 t{-row.n_b.y, row.n_b.x};  // along the boundary
    std::vector<Vec2> boundary{Vec2{foot.x - t.x * L, foot.y - t.y * L},
                               Vec2{foot.x + t.x * L, foot.y + t.y * L}};
    if (row.active) {
      v.constraints_active.push_back(std::move(boundary));
      v.constraints_active.push_back(
          {foot, Vec2{foot.x + row.n_b.x * cfg.normal_stub_mps,
                      foot.y + row.n_b.y * cfg.normal_stub_mps}});
      v.world_normals.push_back({row.obstacle_w, d.robot_w});
    } else {
      v.constraints_inactive.push_back(std::move(boundary));
    }
  }

  // The projection picture: u_des, u_safe, and the intervention between them.
  appendArrow(v.intervention, d.u_des_b, d.u_safe_b, cfg.arrowhead_frac);
  v.u_des.push_back(d.u_des_b);
  v.u_safe.push_back(d.u_safe_b);

  // World overlay velocity arrows, anchored at the robot; length is
  // world_vel_scale_s seconds of travel [m].
  appendArrow(v.world_vel_des, d.robot_w,
              Vec2{d.robot_w.x + cfg.world_vel_scale_s * d.u_des_w.x,
                   d.robot_w.y + cfg.world_vel_scale_s * d.u_des_w.y},
              cfg.arrowhead_frac);
  appendArrow(v.world_vel_safe, d.robot_w,
              Vec2{d.robot_w.x + cfg.world_vel_scale_s * d.u_safe_w.x,
                   d.robot_w.y + cfg.world_vel_scale_s * d.u_safe_w.y},
              cfg.arrowhead_frac);

  return v;
}

} // namespace omninav
