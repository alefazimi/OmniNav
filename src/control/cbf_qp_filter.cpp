#include "control/cbf_qp_filter.h"

#include "control/footprint.h"

#include <osqp.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace omninav {
namespace {

// A row is "active" when its left bound binds to within this distance — the
// KKT story made visible (0 free, 1 sliding, >= 2 cornered). [m/s]
constexpr double kActiveTol = 1e-3;
// Mode is kLimited when the QP moved the command or spent slack beyond this;
// doubles as the conflict-latch release threshold (delta* below this is
// hard-equivalent by exact penalty — schedule note below). [m/s]
constexpr double kInterventionTol = 1e-3;
// Yaw modification beyond this [rad/s] also flags kLimited (the QP withheld
// some of the operator's requested spin — the footprint-coupling signal).
constexpr double kOmegaTol = 1e-3;

} // namespace

// Fixed CSC columns: vx, vy, yaw rate, shared slack. Rows: S barriers, four speed caps,
// yaw cap (S+4), slack bound (S+5). Empty sectors impose no constraint.
// Pin slack at zero with no penalty until hard infeasibility is certified. Relax only
// the slack bound and cost; keeping rho out of nominal solves avoids loose dual tolerances.
struct CbfQpFilter::Impl {
  int S{0};
  c_int n_rows{0};
  std::vector<c_float> Ax;       // CSC values, layout above
  std::vector<c_int> Ai, Ap;     // CSC row indices / column pointers
  std::vector<c_float> Px;       // P = diag(2, 2, 2*w_omega, 0), upper-tri CSC
  std::vector<c_int> Pi, Pp;
  std::vector<c_float> q, l, u;  // 4 / n_rows / n_rows
  // Per-tick selection scratch (no allocation on the hot path): the kept
  // point's signed-distance barrier value h, its world normal, and its
  // moment arm, per sector. sec_px/sec_py keep the kept obstacle point
  // (world) per sector, written in the same selection pass.
  std::vector<double> sec_h, sec_nx, sec_ny, sec_mom, sec_px, sec_py;
  OSQPWorkspace* work{nullptr};
  OSQPSettings settings;
  OSQPData data;
  csc Amat, Pmat;

  // Column-base offsets into Ax/Ai (ascending-row order within each column).
  int base_vx() const { return 0; }
  int base_vy() const { return S + 4; }
  int base_w() const { return 2 * (S + 4); }
  int base_d() const { return 2 * (S + 4) + (S + 1); }

  // Row offsets into l/u (and structural-row targets in Ai). The S barrier rows
  // occupy [0, S); the four octagon-cap rows start at row_oct(); the omega-cap
  // row is row_omega(); the slack-sign row is row_slack().
  int row_oct()   const { return S; }       // S..S+3 (vx, vy, vx+vy, vx-vy caps)
  int row_omega() const { return S + 4; }
  int row_slack() const { return S + 5; }

  explicit Impl(const Params& p) {
    S = p.qp_n_sectors;
    n_rows = static_cast<c_int>(S + 6);
    const int nnz = 4 * S + 10;
    Ax.assign(nnz, 0.0);
    Ai.resize(nnz);
    Ap = {0, static_cast<c_int>(S + 4), static_cast<c_int>(2 * S + 8),
          static_cast<c_int>(3 * S + 9), static_cast<c_int>(4 * S + 10)};

    // col 0 (v_x) and col 1 (v_y): rows 0..S-1 (barrier), then S..S+3 (octagon).
    for (int c = 0; c < 2; ++c) {
      const int base = c * (S + 4);
      for (int k = 0; k < S; ++k) Ai[base + k] = k;
      for (int k = 0; k < 4; ++k) Ai[base + S + k] = row_oct() + k;
    }
    // col 2 (omega): rows 0..S-1 (moment arm), then row S+4 (omega-cap = 1).
    {
      const int base = base_w();
      for (int k = 0; k < S; ++k) Ai[base + k] = k;        // moment arm (per tick)
      Ai[base + S] = row_omega();                           // omega-cap row
      Ax[base + S] = 1.0;                                  // constant
    }
    // col 3 (delta): rows 0..S-1 (slack in every barrier row), then row S+5.
    {
      const int base = base_d();
      for (int k = 0; k < S; ++k) {
        Ai[base + k] = k;
        Ax[base + k] = 1.0;                                // constant
      }
      Ai[base + S] = row_slack();                           // slack-sign row
      Ax[base + S] = 1.0;                                  // constant
    }
    // Octagon values (constant): c_hat_k at 22.5 + 45k degrees, in cols 0,1.
    // ctor-local: baked into Ax once here and never re-read afterward.
    for (int k = 0; k < 4; ++k) {
      const double th = (22.5 + 45.0 * k) * M_PI / 180.0;
      Ax[base_vx() + S + k] = std::cos(th);
      Ax[base_vy() + S + k] = std::sin(th);
    }
    // P = diag(2, 2, 2*w_omega, 0): the omega diagonal carries the v-vs-omega
    // exchange rate (objective (omega-omega_des)^2 scaled by w_omega); the
    // delta diagonal is structurally present at 0 (PSD; conditioning knob
    // 1e-6 could be added without refactoring).
    Px = {2.0, 2.0, 2.0 * p.omega_weight, 0.0};
    Pi = {0, 1, 2, 3};
    Pp = {0, 1, 2, 3, 4};
    q = {0.0, 0.0, 0.0, 0.0}; // q[0..2] = desired pulls (per tick); q[3] -> rho
                              // only in phase 2
    l.assign(n_rows, -OSQP_INFTY);
    u.assign(n_rows, OSQP_INFTY);
    // omega-cap row (S+4): |omega| <= w_max (constants from params; not phase
    // dependent — yaw is always live).
    l[row_omega()] = -p.w_max_radps;
    u[row_omega()] = p.w_max_radps;
    // slack-sign row (S+5) starts phase-1 pinned: delta == 0.
    l[row_slack()] = 0.0;
    u[row_slack()] = 0.0;
    sec_h.assign(S, 0.0);
    sec_nx.assign(S, 0.0);
    sec_ny.assign(S, 0.0);
    sec_mom.assign(S, 0.0);
    sec_px.assign(S, 0.0);
    sec_py.assign(S, 0.0);

    Amat = csc{static_cast<c_int>(Ax.size()), n_rows, 4,
               Ap.data(), Ai.data(), Ax.data(), -1};
    Pmat = csc{4, 4, 4, Pp.data(), Pi.data(), Px.data(), -1};
    data.n = 4;
    data.m = n_rows;
    data.P = &Pmat;
    data.A = &Amat;
    data.q = q.data();
    data.l = l.data();
    data.u = u.data();

    osqp_set_default_settings(&settings);
    settings.eps_abs = p.qp_eps;
    settings.eps_rel = p.qp_eps;
    settings.max_iter = p.qp_max_iter;
    settings.polish = 0; // also load-bearing: polish() is the one alloc path inside osqp_solve, and disabling it keeps solves allocation-free + deterministic
    settings.verbose = 0;
    // OSQP 0.6.3 auto-warm-starts every osqp_solve from the previous solution
    // stored in the workspace — no explicit osqp_warm_start call needed.
    settings.warm_start = 1;
    // Iteration-based rho adaptation: the default uses wall-time fractions,
    // which would make solves run-to-run nondeterministic (tests + replay).
    settings.adaptive_rho_interval = 25; // — matches OSQP's CHECK_TERMINATION cadence (25), so rho adapts exactly once per termination check
    // Disable OSQP's wall-time limit so only iteration count and convergence stop the solve.
    settings.time_limit = 0;
    const c_int rc = osqp_setup(&work, &data, &settings);
    if (rc != 0 || work == nullptr) {
      // Partial workspaces leak rather than dangle: cleanup tolerates them.
      if (work != nullptr) osqp_cleanup(work);
      work = nullptr;
      // ~Impl does NOT run if a ctor throws — nothing else here owns memory.
      throw std::runtime_error(
          "CbfQpFilter: osqp_setup failed (code " + std::to_string(rc) +
          ") — refusing to construct a safety filter that cannot solve");
    }
  }

  ~Impl() {
    if (work) osqp_cleanup(work);
  }
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete; // raw OSQPWorkspace* owner
};

CbfQpFilter::CbfQpFilter(const Params& params)
    : params_(params),
      impl_(std::make_unique<Impl>(params)) {}

CbfQpFilter::~CbfQpFilter() = default;

CbfQpFilter::TickCtx CbfQpFilter::makeTickCtx(const FilterInput& in) const {
  const double psi = in.state_w.yaw_rad;
  TickCtx c;
  c.S          = impl_->S;
  c.margin     = params_.cbfMarginM();          // box IS the geometry: no r_robot
  c.alpha      = params_.alphaCbf();            // [1/s] derived: 1/(4 tau_eff zeta^2)
  c.recov      = params_.cbf_recovery_frac;     // 0=one-sided .. 1=two-sided
  c.v_cap      = std::max(in.v_cap_mps, 1e-6); // [m/s] floor: keeps octagon l < u
  c.w_q        = params_.omega_weight;          // [ (m/s)^2/(rad/s)^2 ] objective scale
  c.psi        = psi;
  c.omega_des  = in.u_des_body.w;              // frame-free scalar
  c.snapshot_r = params_.snapshot_radius_m;
  // u_des to WORLD for the v columns (grad h is world-frame; the translational
  // objective is rotation-invariant so it means the same thing in either
  // frame). omega_des stays frame-free.
  c.u_des_W    = bodyToWorld(Vec2{in.u_des_body.vx, in.u_des_body.vy}, psi);
  return c;
}

double CbfQpFilter::selectNearestPerSector(const FilterInput& in,
                                           const TickCtx& c) {
  Impl& w = *impl_;
  const double inf = std::numeric_limits<double>::infinity();
  // --- per-sector nearest-by-footprint-distance selection ------------------
  // One O(N) pass: bin by bearing of (obstacle - robot center), keep the
  // smallest barrier value h = sd_box - margin per sector. sd_box comes from
  // the oriented-box geometry (footprint.h) in BODY frame; the world normal
  // (for the v columns) is R(psi)*n_body and the moment arm is frame-invariant.
  for (int k = 0; k < c.S; ++k) w.sec_h[k] = inf; // capacity from ctor — no alloc
  double h_min = inf; // over ALL non-degenerate points (selection-independent)
  if (in.obstacles) {
    for (const Vec2& p : in.obstacles->pts_world) {
      const Vec2 d_w{p.x - in.state_w.x_m, p.y - in.state_w.y_m}; // robot->obs, W
      const Vec2 q_body = worldToBody(d_w, c.psi);                 // obstacle, body
      const FootprintContact fc =
          pointToBox(q_body, params_.robot_half_x_m, params_.robot_half_y_m);
      if (fc.degenerate) { // normal ill-defined (obstacle on the box boundary)
        ++skipped_degenerate_;
        continue;
      }
      const double h = fc.sd - c.margin;
      if (!(h == h)) { // NaN guard (non-finite pose/point): skip+count rather
                       // than reach the sector cast (UB on NaN).
        ++skipped_degenerate_;
        continue;
      }
      h_min = std::min(h_min, h);
      // bearing for binning = obstacle bearing from robot CENTER (unchanged).
      const double bearing = std::atan2(d_w.y, d_w.x);
      int k = static_cast<int>((bearing + M_PI) / (2.0 * M_PI) * c.S);
      k = std::clamp(k, 0, c.S - 1);
      if (h < w.sec_h[k]) {
        const Vec2 n_w = bodyToWorld(fc.n_body, c.psi); // separating normal, world
        w.sec_h[k] = h;
        w.sec_nx[k] = n_w.x;
        w.sec_ny[k] = n_w.y;
        w.sec_mom[k] = contactMomentArm(fc);             // (r_c x n_hat)_z
        w.sec_px[k] = p.x;                               // kept obstacle pt
        w.sec_py[k] = p.y;
      }
    }
  }
  return h_min;
}

void CbfQpFilter::assembleRows(const TickCtx& c) {
  Impl& w = *impl_;
  const double inf = std::numeric_limits<double>::infinity();
  const int    S         = c.S;
  const double alpha     = c.alpha;
  const double recov     = c.recov;
  const double v_cap     = c.v_cap;
  const double w_q       = c.w_q;
  const double omega_des = c.omega_des;
  const Vec2   u_des_W   = c.u_des_W;

  // Outside the margin, bound approach speed by alpha*h. Inside, zero recovery
  // forbids further approach but permits a stop; positive recovery can make opposing rows infeasible.
  for (int k = 0; k < S; ++k) {
    if (w.sec_h[k] == inf) {
      w.Ax[w.base_vx() + k] = 0.0;
      w.Ax[w.base_vy() + k] = 0.0;
      w.Ax[w.base_w() + k] = 0.0;
      w.l[k] = -OSQP_INFTY;
      w.u[k] = OSQP_INFTY;
      continue;
    }
    w.Ax[w.base_vx() + k] = w.sec_nx[k]; // n_hat_x (world)
    w.Ax[w.base_vy() + k] = w.sec_ny[k]; // n_hat_y (world)
    w.Ax[w.base_w() + k] = w.sec_mom[k]; // (r_c x n_hat)_z (frame-invariant)
    w.l[k] = -alpha * std::max(w.sec_h[k], recov * w.sec_h[k]); // recov 0..1
    w.u[k] = OSQP_INFTY;
  }
  for (int k = 0; k < 4; ++k) { // octagon bounds track this tick's cap (v only)
    w.l[w.row_oct() + k] = -v_cap;
    w.u[w.row_oct() + k] = v_cap;
  }
  // omega-cap row (S+4) bounds are constant (set in the ctor) — yaw is always
  // a live DOF, NOT phase dependent.
  w.l[w.row_slack()] = 0.0; // slack-sign row: delta >= 0 (common to both forms)

  // Desired-velocity pulls. q[2] (omega cost) is set EVERY tick and is NOT
  // phase dependent. q[3] (rho) flips with the phase below.
  w.q[0] = -2.0 * u_des_W.x;
  w.q[1] = -2.0 * u_des_W.y;
  w.q[2] = -2.0 * w_q * omega_des;
}

// SolveResult::failed() lives here (not in the header) so that the OSQP
// status constants (OSQP_SOLVED, OSQP_SOLVED_INACCURATE) remain confined to
// the .cpp — the header stores status as plain int to avoid leaking osqp.h.
bool CbfQpFilter::SolveResult::failed() const {
  return status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE;
}

CbfQpFilter::SolveResult CbfQpFilter::solveWithSchedule() {
  Impl& w = *impl_;
  // Each phase must update both the slack bound and cost before solving, including after a freeze.
  int status;
  double solve_us; // solve+update only: run_time would fold one-time setup
                   // into tick 1's number
  if (!conflict_latch_) {
    // --- phase 1: the HARD QP (delta pinned to 0) -------------------------
    w.u[w.row_slack()] = 0.0;
    w.q[3] = 0.0; // hard cost: no rho (schedule note above)
    osqp_update_lin_cost(w.work, w.q.data());
    osqp_update_A(w.work, w.Ax.data(), OSQP_NULL,
                  static_cast<c_int>(w.Ax.size()));
    osqp_update_bounds(w.work, w.l.data(), w.u.data());
    osqp_solve(w.work);
    status = w.work->info->status_val;
    solve_us = (w.work->info->solve_time + w.work->info->update_time) * 1e6;

    if (status == OSQP_PRIMAL_INFEASIBLE ||
        status == OSQP_PRIMAL_INFEASIBLE_INACCURATE) {
      // --- phase 2: certified conflict (h < 0 with opposing demands) — free
      // the slack, exact penalty in the cost, warm re-solve, and latch so
      // following ticks skip re-certification. -----------------------------
      conflict_latch_ = true;
      w.q[3] = params_.rho_slack;
      w.u[w.row_slack()] = OSQP_INFTY;
      osqp_update_lin_cost(w.work, w.q.data());
      osqp_update_bounds(w.work, w.l.data(), w.u.data());
      osqp_solve(w.work);
      status = w.work->info->status_val;
      solve_us += (w.work->info->solve_time + w.work->info->update_time) * 1e6;
    }
  } else {
    // --- latched: still in the certified-conflict regime — configure the
    // workspace directly in phase-2 form and solve ONCE (no per-tick
    // re-certification while parked in conflict). --------------------------
    w.u[w.row_slack()] = OSQP_INFTY;
    w.q[3] = params_.rho_slack;
    osqp_update_lin_cost(w.work, w.q.data());
    osqp_update_A(w.work, w.Ax.data(), OSQP_NULL,
                  static_cast<c_int>(w.Ax.size()));
    osqp_update_bounds(w.work, w.l.data(), w.u.data());
    osqp_solve(w.work);
    status = w.work->info->status_val;
    solve_us = (w.work->info->solve_time + w.work->info->update_time) * 1e6;
  }
  return {status, solve_us};
}

void CbfQpFilter::unpackSolution(const FilterInput& in, const TickCtx& c,
                                 FilterOutput& out) {
  Impl& w = *impl_;
  const int    S         = c.S;
  const double psi       = c.psi;
  const double omega_des = c.omega_des;
  const Vec2   u_des_W   = c.u_des_W;

  const double inf = std::numeric_limits<double>::infinity();

  const double vx_W = w.work->solution->x[0];
  const double vy_W = w.work->solution->x[1];
  const double omega = w.work->solution->x[2]; // from the QP (omega-cap row
                                               // enforces +-w_max) — replaces
                                               // a simpler pipeline clamp
  const double delta = // pinned ~0 on phase-1 ticks; > 0 while the conflict
                       // persists on phase-2/latched ticks
      std::max(0.0, static_cast<double>(w.work->solution->x[3]));
  if (conflict_latch_ && delta <= kInterventionTol) {
    // Exact-penalty release: delta* ~ 0 means this relaxed
    // solution IS the hard QP's, so publishing it is hard-equivalent —
    // unlatch and resume phase-1 certification next tick.
    conflict_latch_ = false;
  }
  // (v_x, v_y) world -> body; omega is frame-free and comes straight from the
  // QP solution.
  const Vec2 u_safe_B = worldToBody(Vec2{vx_W, vy_W}, psi);
  out.u_body.vx = u_safe_B.x;
  out.u_body.vy = u_safe_B.y;
  out.u_body.w = omega;

  out.diag.slack_mps = delta;
  // Intervention is TRANSLATIONAL-only: the yaw the QP withheld shows up in
  // the mode flag below, not here.
  out.diag.intervention_mps = std::hypot(vx_W - u_des_W.x, vy_W - u_des_W.y);

  int active = 0;
  double max_dual = 0.0;
  // Dev-viz capture rides the existing sector walk (no second pass):
  // read-only mirrors of solver state, never inputs to it. Rows beyond the
  // panel cap are dropped from the DISPLAY only.
  const bool capture = params_.log_cbf_view;
  int viz_rows = 0;
  for (int k = 0; k < S; ++k) {
    if (w.sec_h[k] == inf) continue;
    const double row = w.Ax[w.base_vx() + k] * vx_W +
                       w.Ax[w.base_vy() + k] * vy_W +
                       w.Ax[w.base_w() + k] * omega + delta;
    const bool row_active = (row - w.l[k] < kActiveTol);
    if (row_active) ++active;
    const double dual =
        std::fabs(static_cast<double>(w.work->solution->y[k]));
    max_dual = std::max(max_dual, dual);
    if (capture && viz_rows < kCbfVizMaxRows) {
      CbfVizRow& vr = viz_.rows[viz_rows++];
      // Panel normal is BODY frame (rotation-invariant dot: n_b.v_b ==
      // n_w.v_w); rhs is the 2D translation slice of row k AT THE SOLVED
      // omega -- n.v >= l - mom*omega* -- exactly what the v solution saw.
      // Slack is NOT folded in: when delta* > 0, u_safe rendering outside
      // the drawn boundary is the honest picture of a bought-out row.
      vr.n_b = worldToBody(
          Vec2{w.Ax[w.base_vx() + k], w.Ax[w.base_vy() + k]}, psi);
      vr.rhs = w.l[k] - w.Ax[w.base_w() + k] * omega;
      vr.h_m = w.sec_h[k];
      vr.dual = dual;
      vr.active = row_active;
      vr.obstacle_w = Vec2{w.sec_px[k], w.sec_py[k]};
    }
  }
  out.diag.active_constraints = active;
  out.diag.max_dual_abs = max_dual;
  // kLimited if the QP moved translation, withheld yaw, or spent slack.
  out.diag.mode = (out.diag.intervention_mps > kInterventionTol ||
                   std::fabs(omega - omega_des) > kOmegaTol ||
                   delta > kInterventionTol)
                      ? FilterMode::kLimited
                      : FilterMode::kNominal;

  if (capture) {
    viz_.alpha = c.alpha;
    viz_.v_cap = c.v_cap;
    viz_.margin_m = c.margin;
    viz_.psi_rad = psi;
    viz_.slack = delta;
    viz_.omega_des = omega_des;
    viz_.omega_safe = omega;
    viz_.mode = static_cast<int>(out.diag.mode);
    viz_.n_active = active;
    viz_.u_des_b = Vec2{in.u_des_body.vx, in.u_des_body.vy};
    viz_.u_safe_b = u_safe_B;
    viz_.robot_w = Vec2{in.state_w.x_m, in.state_w.y_m};
    viz_.u_des_w = u_des_W;
    viz_.u_safe_w = Vec2{vx_W, vy_W};
    viz_.n_rows = viz_rows;
    viz_.valid = true;  // LAST: readers gate on it
  }
}

FilterOutput CbfQpFilter::filter(const FilterInput& in) {
  FilterOutput out;

  // Fail closed on corrupt upstream state. A non-finite pose makes
  // every obstacle delta NaN; the per-point NaN guard then skips ALL points and
  // the QP would pass the command through with zero barrier rows (fail-OPEN).
  // Freeze instead — the same zero-twist override as a solver failure.
  if (!inputsFinite(in)) {
    viz_.valid = false;  // no solve -> the panel freezes, never draws junk
    out.u_body = Twist2{0.0, 0.0, 0.0};
    out.diag.mode = FilterMode::kFrozen;
    return out;
  }

  const TickCtx c = makeTickCtx(in);
  const double inf = std::numeric_limits<double>::infinity();
  const double h_min = selectNearestPerSector(in, c);
  out.diag.h_min_m = (h_min == inf)
                         ? c.snapshot_r - c.margin // no-info sentinel
                         : h_min;

  assembleRows(c);

  const SolveResult sr = solveWithSchedule();
  out.diag.qp_solve_us = sr.solve_us;
  out.diag.qp_failures = qp_failures_;
  out.diag.skipped_degenerate = skipped_degenerate_;

  if (sr.failed()) {
    // SOLVED_INACCURATE is accepted. On failure freeze and clear the latch to re-certify next tick.
    conflict_latch_ = false;
    ++qp_failures_;
    viz_.valid = false;  // failed solve -> nothing trustworthy to draw
    out.diag.qp_failures = qp_failures_;
    out.u_body.vx = 0.0;
    out.u_body.vy = 0.0;
    out.u_body.w = 0.0;
    out.diag.mode = FilterMode::kFrozen;
    return out;
  }

  unpackSolution(in, c, out);
  return out;
}

} // namespace omninav
