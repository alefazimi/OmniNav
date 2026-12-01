#pragma once

// Track desired world velocity and yaw rate subject to one oriented-box barrier per sector:
// n·v + (r×n)z * omega + delta >= -alpha * max(h, recovery*h), where h = signed distance - margin.
// Also bound planar speed and yaw rate; return body-frame velocity. Solve with delta = 0
// unless certified infeasible, then penalize shared slack. Reuse the fixed OSQP workspace.

#include "core/cbf_view_data.h"
#include "core/params.h"
#include "control/safety_filter.h"

#include <cstdint>
#include <memory>

namespace omninav {

class CbfQpFilter final : public SafetyFilter {
 public:
  explicit CbfQpFilter(const Params& params);
  ~CbfQpFilter() override;
  // Non-copyable/movable: owns the OSQP workspace via unique_ptr<Impl> (already
  // implicit from the unique_ptr member + user dtor; stated for the reader).
  CbfQpFilter(const CbfQpFilter&) = delete;
  CbfQpFilter& operator=(const CbfQpFilter&) = delete;

  FilterOutput filter(const FilterInput& in) override;

  // Dev-viz hook (safety_filter.h): this tick's QP-geometry snapshot,
  // or nullptr while Params::log_cbf_view keeps capture disabled (then the
  // fill in unpackSolution is skipped too -- zero per-tick cost). viz_.valid
  // is cleared on frozen/no-solve ticks so a stale panel never renders.
  const CbfVizData* lastVizData() const override {
    return params_.log_cbf_view ? &viz_ : nullptr;
  }

 private:
  struct Impl; // OSQP workspace + fixed-sparsity arrays (cbf_qp_filter.cpp)
  const Params& params_;
  std::unique_ptr<Impl> impl_;
  // Solve relaxed while latched. Release when slack falls within tolerance or the solver fails.
  bool conflict_latch_ = false;
  std::uint64_t qp_failures_{0};
  std::uint64_t skipped_degenerate_{0};

  // Result from the three-state solve schedule. `status` is the raw OSQP
  // status_val (stored as int to keep osqp.h confined to the .cpp; failed()
  // is defined in cbf_qp_filter.cpp where OSQP_SOLVED* are visible).
  struct SolveResult {
    int    status;
    double solve_us;
    bool failed() const;
  };

  // Once-per-tick locals bundled into a POD so sub-methods share them
  // without re-computing from params/input. Populated by makeTickCtx().
  struct TickCtx {
    int    S;            // sector count
    double margin;       // cbfMarginM()
    double alpha;        // alphaCbf()
    double recov;        // cbf_recovery_frac
    double v_cap;        // max(in.v_cap_mps, 1e-6)
    double w_q;          // omega_weight
    double psi;          // state yaw [rad]
    double omega_des;    // desired yaw rate (frame-free)
    double snapshot_r;   // snapshot_radius_m (no-info h_min sentinel)
    Vec2   u_des_W;      // u_des translation in WORLD frame
  };
  TickCtx makeTickCtx(const FilterInput& in) const;

  // One O(N) selection pass: bin points by bearing, keep the nearest h per
  // sector in impl_->sec_h/nx/ny/mom/px/py. Returns h_min over all points.
  double selectNearestPerSector(const FilterInput& in, const TickCtx& c);

  // Fill barrier rows, octagon bounds, slack-sign lower bound, and q[0..2].
  // Does NOT touch q[3] or u[row_slack()] — those are latch-dependent and
  // remain in the solve schedule.
  void assembleRows(const TickCtx& c);

  // Three-state OSQP solve schedule (see .cpp for the state machine).
  // Reads and writes conflict_latch_; updates q[3] and u[row_slack()] then
  // calls the appropriate osqp_update_* + osqp_solve sequence. Returns the
  // raw solver status and accumulated solve+update time [µs].
  SolveResult solveWithSchedule();

  // Unpack the QP solution into out: read x[0..3], release the conflict latch
  // if delta* ~ 0, rotate world→body, fill out.diag, walk the active/dual
  // loop, and set the mode flag. Takes FilterInput again -- needed solely to
  // fill the dev-viz snapshot (viz_); that need is why this parameter, once
  // dropped, was restored.
  void unpackSolution(const FilterInput& in, const TickCtx& c,
                      FilterOutput& out);

  // Dev-viz snapshot backing lastVizData() -- filled in place by
  // unpackSolution (rows mirrored during its existing active/dual walk) when
  // Params::log_cbf_view is set; invalidated by the frozen paths in filter().
  CbfVizData viz_;
};

} // namespace omninav
