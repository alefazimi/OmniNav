#pragma once

// Platform geometry comes from the model; measured values name their calibration tool.
// Other tuning values are policy defaults. Raw calibration samples are in docs/calib/.

#include "core/types.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace omninav {

struct Params {
  // Camera intrinsics (fixed by the model).

  // Square pixels: fx = fy = (height/2)/tan(58°/2); principal point at image center.
  double fx_px = 216.4857;
  double cx_px = 211.5;
  double cy_px = 119.5;
  std::size_t img_width_px = 424;                          // [authored-geometry]
  std::size_t img_height_px = 240;                         // [authored-geometry]

  // No-hit depth [m] = 0.99 × scene zfar × extent.
  double depth_no_hit_m = 63.36;

  // Body-frame ground cutoff: highest measured floor return + 15 mm.
  // At the settled pose, obstacles below ~25 mm above the floor may be missed.
  // [measured: calib_perception, 2026-07-06]
  double z_band_min_body_m = 0.0357;
  // Tallest collision geom + 50 mm. [measured: calib_perception, 2026-07-06]
  double z_band_max_body_m = 0.4141;

  // Mapping.
  double grid_window_m = 6.0;          // [policy default]
  double cell_m = 0.005;               // [m]; eps_grid = cell/sqrt(2). [policy default]
  double snapshot_radius_m = 2.5;      // [policy default]
  // Suspend decay inside the worst near-field blind radius + 20%.
  // This does not cover gaps between cameras. [measured: calib_perception, 2026-07-06]
  double r_hold_m = 0.8456;
  TimeNs ttl_ns = secondsToNs(5.0);    // [policy default]
  std::uint8_t hit_confirm = 2;        // hits before a cell counts occupied. [policy default]
  std::uint8_t confidence_max = 255;   // saturating ceiling on hit count. [policy default]

  // Lower confidence only when a camera sees past the cell at obstacle height.
  bool   clear_enabled   = true;       // [policy default]
  double clear_range_m   = 3.0;        // [m] max range clearing is trusted. [policy default]
  int    clear_decrement = 2;          // confidence drop per seen-through frame. [policy default]
  double clear_margin_m  = 0.02;       // [m] saw-past slack. [policy default]
  int    clear_sectors   = 120;        // uniform free-range sectors over the HFOV. [policy default]

  // --- Hot loop / handoffs ---
  std::size_t pose_ring_capacity = 256;                    // [policy default]
  TimeNs pose_extrapolation_max_ns = secondsToNs(0.005);   // [policy default]
  std::size_t frame_queue_capacity = 8;                    // [policy default]

  // --- Watchdogs / degraded modes ---
  TimeNs cmd_stale_ns = secondsToNs(0.25);       // deadman threshold. [policy default]
  TimeNs snapshot_stale_ns = secondsToNs(0.50);  // stale-map threshold. [policy default]
  double degraded_speed_cap_mps = 0.2;           // cap while map missing/stale. [policy default]
  bool degraded_cap_enabled = true;              // [policy default]

  // --- Command limits & intent shaping ---
  double v_max_mps = 0.5;          // [policy default]
  double w_max_radps = 1.0;        // [policy default]
  double a_cmd_accel_mps2 = 5.0;   // intent slew, speeding up. [policy default]
  double a_cmd_decel_mps2 = 20.0;  // intent slew, slowing down. [policy default]

  // --- Safety filter ---
  std::string filter = "cbf";      // active SafetyFilter: passthrough|limiter|cbf. [policy default]
  double t_react_s = 0.15;         // sensing+processing latency allowance. [policy default]
  // Forward-step first-order lag [s], not a bound on overshoot (R² = 0.951).
  // [measured: calib_tracking rev2, 2026-07-06]
  double tau_eff_s = 0.0414;
  double cbf_damping_zeta = 0.7;   // Dimensionless damping for alphaCbf(). [policy default]
  double cbf_recovery_frac = 0.0;  // [-] in [0,1]: barrier recovery-side weight. [policy default]
  double omega_weight = 0.25;      // [(m/s)^2 / (rad/s)^2] v-vs-omega exchange rate. [policy default]
  int qp_n_sectors = 36;           // barrier rows = 10-deg bearing sectors. [policy default]
  double rho_slack = 1e3;          // [m/s] exact-penalty weight on shared slack. [policy default]
  double qp_eps = 1e-4;            // OSQP eps_abs = eps_rel. [policy default]
  int qp_max_iter = 1500;          // OSQP iteration cap. [policy default]

  // Swept envelope: union of chassis AABB and all wheel discs over steering rotation.
  double robot_half_x_m = 0.3750;  // [measured: calib_footprint, 2026-07-06]
  double robot_half_y_m = 0.3150;  // [measured: calib_footprint, 2026-07-06]
  // Circumscribed radius for the circular limiter.
  double r_robot_m = 0.4897;       // [measured: calib_footprint, 2026-07-06]

  // Exclude self-hits using the swept box, not its circle. Keep the guard below
  // cbfMarginM() so obstacles at the barrier remain visible.
  double self_hit_guard_m = 0.01;

  // Fixed body-frame geometry for the console silhouette; not YAML tuning keys.
  double module_x_m       = 0.24;   // [m] steer-axis |x| offset, body frame
  double module_y_m       = 0.18;   // [m] steer-axis |y| offset, body frame
  double wheel_offset_m   = 0.045;  // [m] caster trail (wheel center off steer axis, caster-y)
  double wheel_radius_m   = 0.09;   // [m] = OmniKinematics::kWheelRadiusM / XML wheel sphere
  double chassis_half_x_m = 0.3253; // [m] calibrated chassis AABB half-x
  double chassis_half_y_m = 0.2679; // [m] calibrated chassis AABB half-y
  double wheel_draw_width_m = 0.06; // [m] COSMETIC silhouette wheel width -- not a measured tire dim

  // Tracking margin: double the peak forward-step error, with a 3 mm floor.
  // Count lateral drift and overshoot, not undershoot. [measured: calib_tracking rev2, 2026-07-06]
  double eps_track_m = 0.009;
  // Steering margin: worst direction-change error by the same metric, plus 20%.
  // Round up to the next mm. [measured: calib_tracking rev2, 2026-07-06]
  double eps_steer_m = 0.015;
  double eps_stale_m = 0.005;   // obstacle-motion staleness. [policy default]
  double eps_inflate_m = 0.01;  // perception-uncertainty allowance. [policy default]

  // Telemetry settings do not affect control. log_cbf_view also enables QP geometry capture.
  int scalar_log_every_n_ticks = 4;    // 200 Hz tick -> ~50 Hz scalar series. [policy default]
  int status_log_every_n_ticks = 40;   // ~5 Hz status table. [policy default]
  int cbf_view_log_every_n_ticks = 8;  // ~25 Hz velocity-space panel. [policy default]
  bool log_all_cameras = true;         // false trims image/scan logging to the front camera. [policy default]
  bool log_obstacle_view = false;      // masked view is DERIVED from depth_camera
  bool log_cbf_view = true;            // QP velocity-space panel (capture + log). [policy default]
  double obstacle_view_far_m = 3.0;    // [m] obstacle-view colormap/display horizon. [policy default]

  // Worst distance from an obstacle to its grid-cell center [m].
  double epsGridM() const { return cell_m / std::sqrt(2.0); }

  // Uncertainty margin [m], excluding the oriented footprint itself.
  double cbfMarginM() const {
    return eps_track_m + eps_steer_m + eps_stale_m + epsGridM() + eps_inflate_m;
  }

  // Circular limiter standoff [m].
  double dSafe() const { return r_robot_m + cbfMarginM(); }

  // Lateral corridor margin uses only grid and inflation; tracking terms apply along-track.
  double corridorHalfWidthM() const {
    return r_robot_m + epsGridM() + eps_inflate_m;
  }

  // Class-K gain [1/s] from tracking lag and damping.
  double alphaCbf() const {
    return 1.0 / (4.0 * tau_eff_s * cbf_damping_zeta * cbf_damping_zeta);
  }

  // Stopping distance [m]: reaction travel plus first-order coast.
  double stopDistanceM(double v_mps) const {
    return v_mps * (t_react_s + tau_eff_s);
  }
};

}  // namespace omninav
