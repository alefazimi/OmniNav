#pragma once

// A filter maps one shaped intent and obstacle snapshot to a safe body twist.
// No I/O, clocks or threads; implementations document persistent state. Apply caps
// to the input: scaling the output can violate a barrier when inside the margin.

#include <cmath>
#include <cstdint>

#include "core/types.h"
#include "mapping/obstacle_snapshot.h"

namespace omninav {

struct FilterInput {
  Twist2 u_des_body;                  // operator desire, BODY frame (deadman-
                                      // shaped by app/ before this call)
  bool have_command{false};           // false until the first CommandMessage
  Pose2 state_w;                      // current pose, WORLD frame
  Twist2 vel_w;                       // current twist, WORLD frame
  const ObstacleSnapshot* obstacles;  // may be nullptr (no map yet) — app/
                                      // applies the degraded cap in that case
  double v_cap_mps{0.0};              // speed bound for THIS tick (nominal
                                      // v_max, or degraded cap — input-side)
};

enum class FilterMode {
  kPassthrough,  // stage-1 skeleton: no filtering
  kNominal,      // filtering active, command unmodified (already safe)
  kLimited,      // command modified to stay safe
  kFrozen,       // infeasible/conflict: zero twist override
};

struct FilterDiag {
  FilterMode mode{FilterMode::kPassthrough};
  double h_min_m{0.0};            // smallest barrier value this tick
  double intervention_mps{0.0};   // ||u_safe - u_des|| (the minimality metric)
  int active_constraints{0};      // obstacle/barrier constraints shaping the
                                  // output (input-side caps excluded)

  // --- QP-specific diagnostics (CbfQpFilter only; benign defaults else) ---
  double slack_mps{0.0};       // shared slack delta* [m/s]; > 0 = the margin
                               // is violated AND constraints genuinely
                               // conflict — the lockout-escape signal
  double qp_solve_us{-1.0};    // OSQP-reported solve+update time [us] (setup excluded); < 0 = no QP ran
  double max_dual_abs{0.0};    // Largest barrier dual magnitude [m/s]; compare with rho_slack.
  std::uint64_t qp_failures{0};        // cumulative non-solved statuses
  std::uint64_t skipped_degenerate{0}; // cumulative < 1 mm points skipped
};

struct FilterOutput {
  Twist2 u_body;   // safe command, BODY frame (what gets published)
  FilterDiag diag; // telemetry: control/h_min, control/intervention, ...
};

// True iff every field the filters read is finite. A non-finite pose, command,
// or cap means corrupt upstream state (e.g. a diverged sim step -> NaN qpos). A
// safety filter must FAIL CLOSED on it (freeze) rather than skip the resulting
// NaN obstacle points and pass the command through (fail-OPEN). Both
// CbfQpFilter and SpeedLimiter call this at entry.
inline bool inputsFinite(const FilterInput& in) {
  return std::isfinite(in.state_w.x_m) && std::isfinite(in.state_w.y_m) &&
         std::isfinite(in.state_w.yaw_rad) && std::isfinite(in.u_des_body.vx) &&
         std::isfinite(in.u_des_body.vy) && std::isfinite(in.u_des_body.w) &&
         std::isfinite(in.v_cap_mps);
}

// Optional per-tick geometry for display only; consumers must not feed it back into control.
struct CbfVizData;
class SafetyFilter {
 public:
  virtual ~SafetyFilter() = default;
  virtual FilterOutput filter(const FilterInput& in) = 0;
  virtual const CbfVizData* lastVizData() const { return nullptr; }
};

} // namespace omninav
