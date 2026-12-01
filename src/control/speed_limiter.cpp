#include "control/speed_limiter.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace omninav {

namespace {
constexpr double kMinSpeedMps = 1e-6; // below this the motion direction is undefined
} // namespace

SpeedLimiter::SpeedLimiter(const Params& params) : params_(params) {}

FilterOutput SpeedLimiter::filter(const FilterInput& in) {
  FilterOutput out;
  // Fail closed on corrupt upstream state. A non-finite pose leaves
  // min_d2 = inf (min(inf, NaN) = inf) so v_allowed = inf and the command would
  // pass through (fail-OPEN). Freeze to zero instead.
  if (!inputsFinite(in)) {
    out.u_body = Twist2{0.0, 0.0, 0.0};
    out.diag.mode = FilterMode::kFrozen;
    out.diag.h_min_m = params_.snapshot_radius_m - params_.dSafe();
    return out;
  }
  out.u_body = in.u_des_body;
  // Spec cap, not a safety intervention — mode/intervention track the planar
  // safety decision (the input pipeline normally clamps w before us anyway).
  out.u_body.w =
      std::clamp(in.u_des_body.w, -params_.w_max_radps, params_.w_max_radps);
  out.diag.mode = FilterMode::kNominal;
  // An empty snapshot certifies clearance to its radius; a missing map certifies nothing.
  // The input-side degraded cap handles missing maps.
  out.diag.h_min_m = params_.snapshot_radius_m - params_.dSafe();

  const double inf = std::numeric_limits<double>::infinity();
  const Vec2 x_w{in.state_w.x_m, in.state_w.y_m};
  const Vec2 u_des_W =
      bodyToWorld(Vec2{in.u_des_body.vx, in.u_des_body.vy}, in.state_w.yaw_rad);
  const double speed_des = norm(u_des_W);

  // Stage-2 law: certify stoppability along the commanded direction.
  // d_along = nearest along-track distance inside a swept corridor of the
  // robot's lateral clearance; v_allowed inverts the stopping-distance model
  // stopDistanceM(v) = v*(t_react + tau_eff)  (reaction + first-order
  // tracking-lag coast).
  double v_allowed = inf;
  if (in.obstacles && !in.obstacles->pts_world.empty()) {
    // d^2 in the loop (min commutes with monotone sqrt): one sqrt per call
    // keeps the worst case (~7.8k points, fully occupied snapshot disc) well
    // inside the ~100 us budget.
    double min_d2 = inf;           // over ALL points -> h_min (CBF-consistent)
    double d_along = inf;          // over corridor points -> the ramp input
    const double half_w = params_.corridorHalfWidthM();
    const bool moving = speed_des > kMinSpeedMps;
    const double ux = moving ? u_des_W.x / speed_des : 0.0;
    const double uy = moving ? u_des_W.y / speed_des : 0.0;
    for (const Vec2& p : in.obstacles->pts_world) {
      const double rx = p.x - x_w.x, ry = p.y - x_w.y;
      min_d2 = std::min(min_d2, rx * rx + ry * ry);
      if (!moving) continue;
      const double s = rx * ux + ry * uy;            // along-track [m]
      if (s <= 0.0) continue;                        // behind the motion
      const double e = std::fabs(rx * uy - ry * ux); // cross-track [m]
      if (e > half_w) continue;                      // passes clear
      d_along = std::min(d_along, s);
    }
    out.diag.h_min_m = std::sqrt(min_d2) - params_.dSafe();
    if (d_along < inf) {
      // Invert the stopping-distance model: stopDistanceM(v) = v*(t_react+tau_eff)
      // is linear in v, so stopDistanceM(1.0) is the per-(m/s) coast distance
      // and dividing the available along-track clearance by it yields v_allowed.
      v_allowed =
          std::max(0.0, d_along - params_.dSafe()) / params_.stopDistanceM(1.0);
    }
  }

  const double v_target = std::min({speed_des, v_allowed, in.v_cap_mps});
  if (speed_des > kMinSpeedMps && v_target < speed_des) {
    const double scale = v_target / speed_des;
    out.u_body.vx *= scale;
    out.u_body.vy *= scale;
    out.diag.mode = FilterMode::kLimited;
    out.diag.intervention_mps = speed_des - v_target;
    // Obstacle ramp binding only — the cap is input-side policy, not a
    // barrier row; keeps the count comparable with the QP's active rows.
    out.diag.active_constraints =
        (v_allowed < std::min(speed_des, in.v_cap_mps)) ? 1 : 0;
  }
  return out;
}

} // namespace omninav
