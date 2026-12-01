#pragma once

// Snapshot of one QP solve for display. Use core types so control and viz stay independent.

#include "core/types.h"

namespace omninav {

// Max barrier rows mirrored into the panel. qp_n_sectors defaults to 36
// (core/params.h); 64 leaves headroom without bloating the inline struct
// (~64 * 56 B ~= 3.6 KB, a filter member filled in place -- never copied per
// tick). Rows past the cap are dropped from the PANEL only (the QP itself is
// unaffected); n_rows reports what was kept.
inline constexpr int kCbfVizMaxRows = 64;

struct CbfVizRow {
  Vec2 n_b{};          // unit constraint normal, BODY frame (points from the
                       // obstacle toward the robot = the feasible side)
  double rhs{0.0};     // 2D half-plane RHS [m/s]: n_b . v_b >= rhs. The solved
                       // omega is folded in (rhs = -alpha*h_used - mom*omega*)
                       // so this is the EXACT translation-space slice the QP's
                       // v solved against at this tick's omega.
  double h_m{0.0};     // true signed barrier value [m] (sd_box - cbfMargin)
  double dual{0.0};    // |lambda_i| for the row [m/s] (KKT shadow price)
  bool active{false};  // row binds within the active tolerance
  Vec2 obstacle_w{};   // the selected obstacle point, WORLD [m] (overlay anchor)
};

struct CbfVizData {
  bool valid{false};    // false => no QP ran this tick (frozen/no-map/finite
                        // guard) -- consumers must not draw

  // Shared scalars.
  double alpha{0.0};    // class-K gain [1/s] (Params::alphaCbf())
  double v_cap{0.0};    // octagon speed cap this tick [m/s] (input-side)
  double margin_m{0.0}; // cbfMarginM() [m] (label only)
  double psi_rad{0.0};  // robot yaw [rad] (the octagon cap is world-frame;
                        // the panel rotates it into body by -psi)
  double slack{0.0};    // shared slack delta* [m/s] (> 0 = genuine conflict)
  double omega_des{0.0};   // [rad/s] (frame-free)
  double omega_safe{0.0};  // [rad/s]
  int mode{0};          // FilterMode as int (names mapped at the display edge)
  int n_active{0};      // active barrier rows (the KKT story: 0 / 1 / >= 2)

  // PANEL (BODY frame).
  Vec2 u_des_b{};       // shaped operator desire, body velocity [m/s]
  Vec2 u_safe_b{};      // filter output, body velocity [m/s]

  // OVERLAY (WORLD frame).
  Vec2 robot_w{};       // robot center [m]
  Vec2 u_des_w{};       // shaped operator desire, world velocity [m/s]
  Vec2 u_safe_w{};      // filter output, world velocity [m/s]

  int n_rows{0};        // populated rows in `rows` (<= kCbfVizMaxRows)
  CbfVizRow rows[kCbfVizMaxRows]{};
};

} // namespace omninav
