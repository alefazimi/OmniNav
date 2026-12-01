#pragma once

// Build body-frame velocity-space geometry and world-frame overlays from a QP snapshot.
// These are display primitives, not inputs to the solve.

#include "core/cbf_view_data.h"
#include "core/types.h"

#include <vector>

namespace omninav {

struct CbfViewConfig {
  double cost_ring_step_mps = 0.1; // radius spacing of cost level-set circles
  int cost_ring_count = 4;         // number of cost circles about u_des
  int circle_segments = 48;        // polyline segments per circle
  double line_half_len_mps = 1.2;  // half-length of a drawn half-plane segment
  double normal_stub_mps = 0.08;   // feasible-direction stub on active rows
  double world_vel_scale_s = 0.5;  // overlay arrow length = scale * |v| [m]
  double arrowhead_frac = 0.18;    // arrowhead length as a fraction of the shaft
};

// Strip/point groups, each logged to its own Rerun entity with its own color.
// A group may be empty (e.g. no active constraints) -- the sink logs it empty
// anyway, which clears the previous frame's strips so nothing goes stale.
struct CbfView {
  // --- velocity-space panel (BODY frame, m/s) ---
  std::vector<std::vector<Vec2>> axes;                 // origin crosshair
  std::vector<std::vector<Vec2>> cost_rings;           // ||u - u_des|| circles
  std::vector<std::vector<Vec2>> octagon;              // speed cap (1 closed strip)
  std::vector<std::vector<Vec2>> constraints_inactive; // half-plane boundaries
  std::vector<std::vector<Vec2>> constraints_active;   // + feasible-side stubs
  std::vector<std::vector<Vec2>> intervention;         // u_des -> u_safe arrow
  std::vector<Vec2> u_des;                             // 1 point
  std::vector<Vec2> u_safe;                            // 1 point
  // --- world overlay (WORLD frame, m) ---
  std::vector<std::vector<Vec2>> world_normals;   // obstacle -> robot (active rows)
  std::vector<std::vector<Vec2>> world_vel_des;   // robot -> u_des arrow
  std::vector<std::vector<Vec2>> world_vel_safe;  // robot -> u_safe arrow
};

// Build all groups from a snapshot. If d.valid is false the result is empty
// (the caller skips logging entirely -- a frozen tick leaves the panel
// un-updated rather than flashing blank). cfg defaults suit the shipped
// 0.5 m/s cap; widen line_half_len/bounds together if v_max is raised.
CbfView buildCbfView(const CbfVizData& d, const CbfViewConfig& cfg = {});

} // namespace omninav
