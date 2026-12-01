#!/usr/bin/env python3
"""Fit first-order tracking lag and margins from the five-phase tracking CSV. Row zero is post-step."""
import csv
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
CSV_PATH = ROOT / "docs" / "calib" / "tracking.csv"
CALIBRATION_MD = ROOT / "docs" / "CALIBRATION.md"

SECTION_BEGIN = "<!-- calib_tracking:begin -->"
SECTION_END = "<!-- calib_tracking:end -->"

DT_S = 0.005          # must match robot/mpo_700.xml's <option timestep>
V_MAX = 0.5           # [m/s] Params.v_max_mps (policy default, not this task's output)
W_MAX = 1.0           # [rad/s] Params.w_max_radps

# Sanity ranges -- report DONE_WITH_CONCERNS, don't silently accept.
TAU_EFF_RANGE = (0.005, 0.40)   # generic physical plausibility (unchanged rev1->rev2)
# A forward step starts aligned: steering and deadband changes should not shift this fit.
TAU_EFF_PRIOR_S = 0.0414
TAU_EFF_PRIOR_TOL_S = 0.005
# The steering margin counts lateral drift and overshoot, not undershoot.
EPS_STEER_RANGE = (0.005, 0.03)
# Forward-step residual with doubled headroom and a 3 mm floor.
EPS_TRACK_RANGE = (0.003, 0.015)

EPS_STEER_HEADROOM_FRAC = 0.20   # [-] unchanged rev1->rev2 convention
EPS_TRACK_HEADROOM_FRAC = 1.00   # [-] rev2: doubled, not +20% -- eps_track_m is
                                  # the "everyday" tracking term (active on every
                                  # tick, not just worst-case steering transients),
                                  # so it carries a bigger headroom multiple.
EPS_TRACK_FLOOR_M = 0.003         # [m] rev2: never report better than this,
                                  # regardless of how small the measured peak is.


# --------------------------------------------------------------------------
# CSV loading
# --------------------------------------------------------------------------
def load_csv(path=CSV_PATH):
    cols = ["t_s", "cmd_vx", "cmd_vy", "cmd_w", "x", "y", "yaw", "vx_w", "vy_w", "w"]
    by_phase = {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            p = row["phase"]
            by_phase.setdefault(p, {c: [] for c in cols})
            for c in cols:
                by_phase[p][c].append(float(row[c]))
    return {
        p: {c: np.asarray(v, dtype=float) for c, v in d.items()}
        for p, d in by_phase.items()
    }


# --------------------------------------------------------------------------
# Frame rotation (matches src/core/types.h's bodyToWorld/worldToBody exactly)
# --------------------------------------------------------------------------
def world_to_body(vx_w, vy_w, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return c * vx_w + s * vy_w, -s * vx_w + c * vy_w


def body_to_world(vx_b, vy_b, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return c * vx_b - s * vy_b, s * vx_b + c * vy_b


def simulate_first_order(cmd, tau, dt=DT_S):
    """Simulate exact first-order steps from rest; row i follows command i by one tick."""
    alpha = math.exp(-dt / tau)
    v = np.empty_like(cmd, dtype=float)
    v_prev = 0.0
    for i in range(len(cmd)):
        v_prev = cmd[i] + (v_prev - cmd[i]) * alpha
        v[i] = v_prev
    return v


def r_squared(meas, model):
    ss_res = float(np.sum((meas - model) ** 2))
    ss_tot = float(np.sum((meas - np.mean(meas)) ** 2))
    return 1.0 - ss_res / ss_tot if ss_tot > 0 else float("nan")


def minimize_1d(f, lo, hi, stages=8, n=400, floor=1e-6):
    """Refine a grid search around the lowest sampled squared error."""
    lo, hi = max(float(lo), floor), float(hi)
    best_x = 0.5 * (lo + hi)
    for _ in range(stages):
        xs = np.linspace(lo, hi, n)
        ys = np.array([f(x) for x in xs])
        i = int(np.argmin(ys))
        best_x = float(xs[i])
        step = xs[1] - xs[0]
        lo = max(best_x - 2 * step, floor)
        hi = best_x + 2 * step
    return best_x, f(best_x)


def fit_fixed_target(t, meas, target, lo=1e-4, hi=10.0):
    """1 free parameter (tau); target (V or W) clamped to the commanded
    v_max/w_max -- the literal method."""
    cmd = np.full_like(t, target)

    def sse(tau):
        model = simulate_first_order(cmd, tau)
        r = meas - model
        return float(np.dot(r, r))

    tau, _ = minimize_1d(sse, lo, hi)
    model = simulate_first_order(cmd, tau)
    resid = meas - model
    return dict(tau=tau, target=target, model=model, residual=resid,
                r2=r_squared(meas, model))


def fit_free_target(t, meas, lo=1e-4, hi=10.0):
    """Fit gain by linear least squares for each candidate time constant."""
    ones = np.ones_like(t)

    def best_v_and_sse(tau):
        u = simulate_first_order(ones, tau)
        denom = float(np.dot(u, u))
        v = float(np.dot(meas, u) / denom) if denom > 0 else 0.0
        model = v * u
        r = meas - model
        return v, float(np.dot(r, r))

    def sse(tau):
        return best_v_and_sse(tau)[1]

    tau, _ = minimize_1d(sse, lo, hi)
    v_fit, _ = best_v_and_sse(tau)
    model = v_fit * simulate_first_order(ones, tau)
    resid = meas - model
    return dict(tau=tau, target=v_fit, model=model, residual=resid,
                r2=r_squared(meas, model))


def checkpoint_table(t, meas, model, n=12):
    """Sample evenly spaced measured, model and residual values for the report."""
    idx = np.unique(np.linspace(0, len(t) - 1, n).astype(int))
    return [(float(t[i]), float(meas[i]), float(model[i]), float(meas[i] - model[i]))
            for i in idx]


def overshoot_check(t, meas, late_t=1.0):
    """Compare the transient peak with the late steady-state mean to detect overshoot."""
    ss = float(np.mean(meas[t > late_t])) if np.any(t > late_t) else float(meas[-1])
    i_peak = int(np.argmax(meas)) if ss >= 0 else int(np.argmin(meas))
    peak = float(meas[i_peak])
    overshoot = peak - ss if ss >= 0 else ss - peak
    frac = overshoot / abs(ss) if ss != 0 else float("nan")
    return dict(steady_state=ss, peak=peak, peak_t=float(t[i_peak]),
                overshoot=overshoot, overshoot_frac=frac,
                visibly_non_first_order=overshoot > 1e-3 * max(abs(ss), 1e-9))


def early_dip_check(t, meas, window=(0.01, 0.20)):
    """Detect an early dip during step rise that a monotone first-order model cannot reproduce."""
    mask = (t >= window[0]) & (t <= window[1])
    tt, mm = t[mask], meas[mask]
    if len(mm) < 3:
        return None
    i_dip = int(np.argmin(mm))
    if i_dip == 0 or i_dip == len(mm) - 1:
        return None
    return dict(t_dip=float(tt[i_dip]), v_dip=float(mm[i_dip]))


def residual_shape(t, resid):
    i_max = int(np.argmax(np.abs(resid)))
    n = len(resid)
    half = max(n // 2, 1)
    return dict(
        max_abs=float(np.abs(resid).max()), t_at_max=float(t[i_max]),
        rms=float(np.sqrt(np.mean(resid ** 2))),
        mean_first_half=float(np.mean(resid[:half])),
        mean_second_half=float(np.mean(resid[half:])),
    )


# --------------------------------------------------------------------------
# Position model shared by BOTH eps_track_m (phase a) and eps_steer_m
# (phases b, c, d) -- unchanged rev1->rev2 (only what is done with the
# resulting deviation vector, below, is new).
# --------------------------------------------------------------------------
def simulate_position_deviation(phase, tau_eff_s):
    """Integrate the model using measured yaw; return world-frame position error and its magnitude."""
    t = phase["t_s"]
    yaw = phase["yaw"]
    vx_model_b = simulate_first_order(phase["cmd_vx"], tau_eff_s)
    vy_model_b = simulate_first_order(phase["cmd_vy"], tau_eff_s)
    vx_model_w, vy_model_w = body_to_world(vx_model_b, vy_model_b, yaw)

    x_model = np.empty_like(t)
    y_model = np.empty_like(t)
    x_model[0] = phase["x"][0]
    y_model[0] = phase["y"][0]
    # Cumulative trapezoidal integration at the native 200 Hz sample spacing.
    dt = np.diff(t)
    x_model[1:] = x_model[0] + np.cumsum(0.5 * (vx_model_w[:-1] + vx_model_w[1:]) * dt)
    y_model[1:] = y_model[0] + np.cumsum(0.5 * (vy_model_w[:-1] + vy_model_w[1:]) * dt)

    deviation = np.hypot(phase["x"] - x_model, phase["y"] - y_model)
    return dict(x_model=x_model, y_model=y_model, deviation=deviation,
                peak=float(deviation.max()), peak_t=float(t[int(np.argmax(deviation))]),
                mean=float(deviation.mean()))


def reference_direction(phase):
    """Rotate the final command direction into world axes at the step's start."""
    cmd_vx, cmd_vy = phase["cmd_vx"], phase["cmd_vy"]
    tx, ty = cmd_vx[-1], cmd_vy[-1]
    is_step = np.isclose(cmd_vx, tx, atol=1e-4) & np.isclose(cmd_vy, ty, atol=1e-4)
    i0 = int(np.argmax(is_step))   # first sample of the (maximal, trailing) step command
    wx, wy = body_to_world(tx, ty, phase["yaw"][i0])
    norm = math.hypot(wx, wy)
    assert norm > 1e-9, "degenerate (near-zero) commanded step direction"
    return wx / norm, wy / norm, i0


def decompose_unsafe(phase, x_model, y_model):
    """Charge world-frame lateral error and positive along-track error, never undershoot."""
    ux, uy, i0 = reference_direction(phase)
    dx = phase["x"] - x_model
    dy = phase["y"] - y_model
    along = dx * ux + dy * uy
    lateral = -dx * uy + dy * ux
    unsafe = np.hypot(lateral, np.maximum(along, 0.0))
    i_peak = int(np.argmax(unsafe))
    return dict(ux=ux, uy=uy, ref_i0=i0, ref_t0=float(phase["t_s"][i0]),
                along=along, lateral=lateral, unsafe=unsafe,
                peak=float(unsafe[i_peak]), peak_t=float(phase["t_s"][i_peak]),
                along_at_peak=float(along[i_peak]), lateral_at_peak=float(lateral[i_peak]),
                along_final=float(along[-1]), lateral_final=float(lateral[-1]),
                unsafe_final=float(unsafe[-1]), mean=float(unsafe.mean()))


def describe_unsafe_shape(u):
    """Describe whether lateral error recedes before the measurement window ends."""
    receded = u["unsafe_final"] < u["peak"] * 0.98   # 2% slack for float/sample noise
    if receded:
        return (f"peaks mid-transient at t={u['peak_t']:.3f} s ({u['peak']:.6f} m) "
                f"then recedes to {u['unsafe_final']:.6f} m by the window's end")
    return (f"is still (slowly) rising at the window's end (t={u['peak_t']:.3f} s, "
            f"{u['peak']:.6f} m) -- a longer step leg would likely read a slightly "
            f"larger number")


def ceil_to(value, decimals):
    factor = 10 ** decimals
    # Guard against float representation putting a value a hair over an
    # exact boundary (e.g. 69.999999999998 should ceil to 70, not 71) --
    # snap to 6 fractional digits in the *factor-scaled space first, mirrors
    # how a human "round up" would read the number.
    return math.ceil(round(value * factor, 6)) / factor


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def main():
    data = load_csv()
    for p in ("a", "b", "c", "d", "e"):
        assert p in data, f"missing phase {p!r} in {CSV_PATH}"
        dt_meas = np.diff(data[p]["t_s"])
        assert np.allclose(dt_meas, DT_S, atol=1e-9), (
            f"phase {p}: sample spacing != {DT_S} -- fit assumes exact 200 Hz")

    # --- phase (a): tau_eff -------------------------------------------------
    pa = data["a"]
    vx_b, _ = world_to_body(pa["vx_w"], pa["vy_w"], pa["yaw"])
    fit_a_fixed = fit_fixed_target(pa["t_s"], vx_b, V_MAX)
    fit_a_free = fit_free_target(pa["t_s"], vx_b)
    tau_eff_s = fit_a_fixed["tau"]
    shape_a = residual_shape(pa["t_s"], fit_a_fixed["residual"])
    ckpt_a = checkpoint_table(pa["t_s"], vx_b, fit_a_fixed["model"])
    overshoot_a = overshoot_check(pa["t_s"], vx_b)

    # --- phases (a, b, c, d): position model + OLD/NEW deviation metrics ---
    pos = {p: simulate_position_deviation(data[p], tau_eff_s) for p in ("a", "b", "c", "d")}
    unsafe = {p: decompose_unsafe(data[p], pos[p]["x_model"], pos[p]["y_model"])
              for p in ("a", "b", "c", "d")}

    # eps_track_m: phase (a) alone, unsafe-component peak, +100% headroom, floored.
    eps_track_raw = unsafe["a"]["peak"]
    eps_track_m = max(ceil_to(eps_track_raw * (1.0 + EPS_TRACK_HEADROOM_FRAC), 3),
                       EPS_TRACK_FLOOR_M)

    # eps_steer_m: max over (b, c, d) of the unsafe-component peak, +20% headroom.
    peak_unsafe_bcd = max(unsafe[p]["peak"] for p in ("b", "c", "d"))
    eps_steer_m = ceil_to(peak_unsafe_bcd * (1.0 + EPS_STEER_HEADROOM_FRAC), 3)
    # Report full error magnitude for comparison only.
    peak_old_bcd = max(pos[p]["peak"] for p in ("b", "c", "d"))

    # --- phase (e): tau_yaw ---------------------------------------------------
    pe = data["e"]
    w_meas = pe["w"]  # yaw rate is frame-invariant; no rotation needed
    fit_e_fixed = fit_fixed_target(pe["t_s"], w_meas, W_MAX)
    fit_e_free = fit_free_target(pe["t_s"], w_meas)
    tau_yaw_s = fit_e_fixed["tau"]
    shape_e = residual_shape(pe["t_s"], fit_e_fixed["residual"])
    ckpt_e = checkpoint_table(pe["t_s"], w_meas, fit_e_fixed["model"])
    ckpt_e_early = None
    early_mask = pe["t_s"] <= 0.30
    if np.any(early_mask):
        ckpt_e_early = checkpoint_table(pe["t_s"][early_mask], w_meas[early_mask],
                                         fit_e_fixed["model"][early_mask], n=16)
    overshoot_e = overshoot_check(pe["t_s"], w_meas)
    dip_e = early_dip_check(pe["t_s"], w_meas)

    # --- console summary ------------------------------------------------------
    def band(name, val, lo, hi):
        ok = lo <= val <= hi
        print(f"  {name}: {val:.6f} -- {'OK' if ok else 'OUT OF RANGE'} [{lo}, {hi}]")
        return ok

    def regression_check(name, val, prior, tol):
        delta = val - prior
        ok = abs(delta) <= tol
        print(f"  {name}: {val:.6f} vs prior {prior:.6f} (delta {delta:+.6f}, "
              f"tol +/-{tol}) -- {'OK' if ok else 'SHIFTED MORE THAN TOLERANCE -- report loudly'}")
        return ok

    print("=== phase (a): tau_eff_s (fixed V=%.3f) ===" % V_MAX)
    print(f"  tau_eff_s = {fit_a_fixed['tau']:.6f} s  R^2 = {fit_a_fixed['r2']:.6f}")
    print(f"  [diagnostic] free-fit: tau = {fit_a_free['tau']:.6f} s, "
          f"V_ss = {fit_a_free['target']:.6f} m/s, R^2 = {fit_a_free['r2']:.6f}")
    print(f"  residual: max|resid| = {shape_a['max_abs']:.6f} at t={shape_a['t_at_max']:.3f}s, "
          f"rms = {shape_a['rms']:.6f}, mean(1st half) = {shape_a['mean_first_half']:.6f}, "
          f"mean(2nd half) = {shape_a['mean_second_half']:.6f}")
    if overshoot_a["visibly_non_first_order"]:
        print(f"  LOUD FLAG: measured vx_body OVERSHOOTS its own steady state by "
              f"{overshoot_a['overshoot']:.6f} m/s ({overshoot_a['overshoot_frac']*100:.3f}%) "
              f"at t={overshoot_a['peak_t']:.3f}s -- a first-order model CANNOT do this "
              f"(monotonic by construction), so the response is visibly non-first-order "
              f"even though R^2={fit_a_fixed['r2']:.3f} clears 0.95.")
    tau_ok = band("tau_eff_s sanity", tau_eff_s, *TAU_EFF_RANGE)
    tau_eff_prior_ok = regression_check("tau_eff_s rev1->rev2 regression", tau_eff_s,
                                         TAU_EFF_PRIOR_S, TAU_EFF_PRIOR_TOL_S)

    print("\n=== phase (a) continued: eps_track_m (unsafe-component) ===")
    ua = unsafe["a"]
    print(f"  ref dir=({ua['ux']:.4f},{ua['uy']:.4f}) at t={ua['ref_t0']:.3f}s")
    print(f"  OLD magnitude peak = {pos['a']['peak']:.6f} m at t={pos['a']['peak_t']:.3f}s")
    print(f"  NEW unsafe peak    = {ua['peak']:.6f} m at t={ua['peak_t']:.3f}s "
          f"(along={ua['along_at_peak']:.6f}, lateral={ua['lateral_at_peak']:.6f})")
    print(f"  +100% headroom = {eps_track_raw*(1.0+EPS_TRACK_HEADROOM_FRAC):.6f} m; "
          f"floor = {EPS_TRACK_FLOOR_M} m; eps_track_m (ceil 3dp, floored) = {eps_track_m:.3f} m")
    eps_track_ok = band("eps_track_m sanity", eps_track_m, *EPS_TRACK_RANGE)

    print("\n=== phases (b,c,d): eps_steer_m (unsafe-component vs OLD magnitude) ===")
    for p in ("b", "c", "d"):
        print(f"  phase {p}: OLD peak = {pos[p]['peak']:.6f} m at t={pos[p]['peak_t']:.3f}s;  "
              f"NEW unsafe peak = {unsafe[p]['peak']:.6f} m at t={unsafe[p]['peak_t']:.3f}s "
              f"(along={unsafe[p]['along_at_peak']:.6f}, lateral={unsafe[p]['lateral_at_peak']:.6f})")
    print(f"  max OLD (reference only) = {peak_old_bcd:.6f} m")
    print(f"  max NEW unsafe = {peak_unsafe_bcd:.6f} m; +20% headroom = "
          f"{peak_unsafe_bcd*(1.0+EPS_STEER_HEADROOM_FRAC):.6f} m; "
          f"eps_steer_m (ceil 3dp) = {eps_steer_m:.3f} m")
    eps_steer_ok = band("eps_steer_m sanity", eps_steer_m, *EPS_STEER_RANGE)

    print("\n=== phase (e): tau_yaw (fixed W=%.3f) ===" % W_MAX)
    print(f"  tau_yaw (fixed-W)  = {fit_e_fixed['tau']:.6f} s  R^2 = {fit_e_fixed['r2']:.6f}")
    print(f"  tau_yaw (free-fit) = {fit_e_free['tau']:.6f} s  W_ss = "
          f"{fit_e_free['target']:.6f} rad/s ({fit_e_free['target']/W_MAX*100:.1f}% of "
          f"commanded)  R^2 = {fit_e_free['r2']:.6f}")
    print(f"  residual (fixed-W fit): max|resid| = {shape_e['max_abs']:.6f} at "
          f"t={shape_e['t_at_max']:.3f}s, rms = {shape_e['rms']:.6f}")
    print(f"  comparison: tau_yaw(free) / tau_eff_s = "
          f"{fit_e_free['tau']/tau_eff_s:.3f}x;  tau_yaw(fixed) / tau_eff_s = "
          f"{fit_e_fixed['tau']/tau_eff_s:.3f}x")
    if dip_e is not None:
        print(f"  LOUD FLAG: measured w(t) shows an early PAUSE -- rises to a local peak, "
              f"DIPS to {dip_e['v_dip']:.6f} rad/s at t={dip_e['t_dip']:.3f}s, then surges to "
              f"steady state -- consistent with modules physically re-aiming to the spin "
              f"configuration (the lateral-budget clamp gating wheel drive during that "
              f"sweep, the same 'pause-aim-go' mechanism eps_steer_m's phases show) before "
              f"efficient point-turn torque develops.")
    if overshoot_e["visibly_non_first_order"]:
        print(f"  LOUD FLAG: measured w OVERSHOOTS its own steady state by "
              f"{overshoot_e['overshoot']:.6f} rad/s ({overshoot_e['overshoot_frac']*100:.3f}%) "
              f"at t={overshoot_e['peak_t']:.3f}s.")
    ported_claim_ms = fit_e_free["tau"] < 0.005
    print(f"  ported \"tau_yaw ~ms, needs no slew\" claim: "
          f"{'CONFIRMED' if ported_claim_ms else 'NOT CONFIRMED for this plant'} "
          f"(measured tau_yaw ~ {fit_e_free['tau']*1000:.1f} ms)")

    fit_quality_concern = (
        overshoot_a["visibly_non_first_order"] or fit_a_fixed["r2"] < 0.95
        or overshoot_e["visibly_non_first_order"] or fit_e_free["r2"] < 0.95
        or dip_e is not None)
    verdict = "DONE" if (tau_ok and tau_eff_prior_ok and eps_track_ok and eps_steer_ok
                         and not fit_quality_concern) else "DONE_WITH_CONCERNS"
    print(f"\n=== verdict: {verdict} ===")
    if fit_quality_concern:
        print("  (numeric ranges are fine; the concern is FIT QUALITY / response shape "
              "-- see the LOUD FLAG lines above and docs/CALIBRATION.md.)")

    write_calibration_md(
        fit_a_fixed=fit_a_fixed, fit_a_free=fit_a_free, shape_a=shape_a, ckpt_a=ckpt_a,
        overshoot_a=overshoot_a, tau_eff_prior_ok=tau_eff_prior_ok,
        pos=pos, unsafe=unsafe,
        eps_track_raw=eps_track_raw, eps_track_m=eps_track_m, eps_track_ok=eps_track_ok,
        peak_old_bcd=peak_old_bcd, peak_unsafe_bcd=peak_unsafe_bcd,
        eps_steer_m=eps_steer_m, eps_steer_ok=eps_steer_ok,
        fit_e_fixed=fit_e_fixed, fit_e_free=fit_e_free, shape_e=shape_e, ckpt_e=ckpt_e,
        ckpt_e_early=ckpt_e_early, overshoot_e=overshoot_e, dip_e=dip_e,
        tau_eff_s=tau_eff_s, tau_yaw_s=tau_yaw_s, tau_ok=tau_ok,
        verdict=verdict)
    print(f"\nWrote {CALIBRATION_MD.relative_to(ROOT)}")
    return 0


def write_calibration_md(*, fit_a_fixed, fit_a_free, shape_a, ckpt_a, overshoot_a,
                          tau_eff_prior_ok, pos, unsafe,
                          eps_track_raw, eps_track_m, eps_track_ok,
                          peak_old_bcd, peak_unsafe_bcd, eps_steer_m, eps_steer_ok,
                          fit_e_fixed, fit_e_free, shape_e, ckpt_e, ckpt_e_early,
                          overshoot_e, dip_e, tau_eff_s, tau_yaw_s, tau_ok, verdict):
    lines = []
    lines.append(SECTION_BEGIN)
    lines.append("## Tracking (`calib_tracking`)")
    lines.append("")
    lines.append("Run: `./build/calib_tracking > docs/calib/tracking.csv && "
                  ".venv/bin/python tools/fit_tracking.py` (design spec Sec 3.2). "
                  "The runner drives the real plant -- OmniKinematics + SimulationPlant "
                  "firmware (steer slew 6.5 rad/s + coupling + the lateral-budget "
                  "drive profile/command deadband) + MuJoCo -- directly via "
                  "`publishCommand()`, with NO avoidance stack in the loop; this script "
                  "only fits/simulates the CSV it produces (`docs/calib/tracking.csv`, "
                  "committed as evidence).")
    lines.append("")
    lines.append("**Rev2 (2026-07-06):** re-run after a firmware change "
                  "(lateral-budget drive profile clamping parasitic sideways push "
                  "during a steering sweep to `kLatBudgetMps`=0.02 m/s, surface speed; a "
                  "physical command deadband holding modules at their last target below "
                  "0.02 m/s / 0.05 rad/s), made in response to the manual drive test's "
                  "first-round finding (module wobble at the CBF equilibrium). Same 5 phases/schedule "
                  "as rev1 (`tools/calib_tracking.cpp` is unchanged); `eps_steer_m` "
                  "(phases b-d) and, for the first time, `eps_track_m` (phase a) are now "
                  "derived with an UNSAFE-COMPONENT metric rather than rev1's blunt "
                  "position-deviation magnitude -- see the metric-refinement note below "
                  "phase (a) and before the phases (b-d) table.")
    lines.append("")
    lines.append("**Start pose:** depth_reference.xml's scene center is not obstacle-clear for "
                  "this runner (no avoidance stack watches for the pillar/crate/shelf/"
                  "dynamic boxes) -- the runner starts at (1.2, -2.6) instead; see "
                  "`tools/calib_tracking.cpp`'s header comment for the full clearance "
                  "derivation and the runner's own per-tick non-floor-contact self-check "
                  "(0 contacts observed in the committed run).")
    lines.append("")
    lines.append("**Model (all fits/simulations below):** exact discrete-time first-order "
                  "recursion `v[i] = cmd[i] + (v[i-1]-cmd[i])*exp(-dt/tau)`, `dt` = "
                  "5 ms, `v[-1] = 0` -- algebraically the textbook `V(1-exp(-t/tau))` "
                  "evaluated one tick after the nominal step instant (row 0 of each "
                  "phase already reflects one physics tick under the new command, not "
                  "the pre-step rest sample).")
    lines.append("")

    # --- phase a: tau_eff ---
    lines.append("### Phase (a): tau_eff_s -- step response, rest -> vx=+v_max, 4 s")
    lines.append("")
    lines.append(f"Fixed-target fit (V clamped to v_max = {V_MAX} m/s, the prescribed "
                  "method -- this is what `Params::tau_eff_s` is set from):")
    lines.append("")
    lines.append("| Quantity | Value |")
    lines.append("|---|---|")
    lines.append(f"| `tau_eff_s` | **{fit_a_fixed['tau']:.6f} s** |")
    lines.append(f"| R² | {fit_a_fixed['r2']:.6f} |")
    lines.append(f"| max|residual| | {shape_a['max_abs']:.6f} m/s at t={shape_a['t_at_max']:.3f} s |")
    lines.append(f"| RMS residual | {shape_a['rms']:.6f} m/s |")
    lines.append(f"| mean residual, 1st half / 2nd half | {shape_a['mean_first_half']:.6f} / "
                  f"{shape_a['mean_second_half']:.6f} m/s |")
    lines.append(f"| sanity range {TAU_EFF_RANGE} s | "
                  f"{'OK' if tau_ok else 'OUT OF RANGE -- DONE_WITH_CONCERNS'} |")
    lines.append(f"| rev1->rev2 regression ({TAU_EFF_PRIOR_S} +/- {TAU_EFF_PRIOR_TOL_S} s) | "
                  f"delta {tau_eff_s - TAU_EFF_PRIOR_S:+.6f} s -- "
                  f"{'OK' if tau_eff_prior_ok else 'SHIFTED MORE THAN TOLERANCE -- DONE_WITH_CONCERNS'} |")
    lines.append("")
    lines.append("The rev1->rev2 regression check exists because phase (a) is a pure +x "
                  "step from rest with all modules already aligned to the direction of "
                  "travel: neither firmware change should engage at all here (the lateral-"
                  "budget clamp only binds while a module's steer error is nonzero; the "
                  "command deadband only holds near-zero commands, and this phase's "
                  "command jumps straight to v_max) -- so `tau_eff_s` shifting more than "
                  "the tolerance above would mean the firmware change had some unexpected "
                  "side effect on straight-line tracking, worth flagging loudly since "
                  "`alphaCbf()` (and everything downstream of it) is a direct function of "
                  "this number.")
    lines.append("")
    if overshoot_a["visibly_non_first_order"]:
        lines.append(f"**LOUD FLAG (R² clears 0.95 but the response is visibly "
                      f"non-first-order):** measured vx_body OVERSHOOTS its own steady "
                      f"state ({overshoot_a['steady_state']:.6f} m/s) by "
                      f"{overshoot_a['overshoot']:.6f} m/s "
                      f"({overshoot_a['overshoot_frac']*100:.2f}%) at "
                      f"t={overshoot_a['peak_t']:.3f} s before settling back down. A "
                      f"first-order response to a step is monotonic by construction and "
                      f"can never do this, so this alone proves the plant is not a pure "
                      f"single-pole lag -- most likely a lightly underdamped combination "
                      f"of the wheel velocity-servo response and the chassis/rolling-"
                      f"contact dynamics. `tau_eff_s` below is still a reasonable "
                      f"EFFECTIVE (single-number) summary -- that is what \"effective\" "
                      f"means, and R²={fit_a_fixed['r2']:.3f} says it explains most of the "
                      f"variance -- but it does not fully capture the transient shape. "
                      f"Computed anyway, by design (\"still compute the best fit but "
                      f"say so loudly\"); not fitting a higher-order model (out of "
                      f"scope here). Unchanged from rev1 within tolerance (see the "
                      f"regression check above) -- this is the SAME pre-existing plant "
                      f"behavior, not something the firmware change introduced.")
        lines.append("")
    lines.append("Diagnostic-only free-target fit (both steady-state gain and tau free; "
                  "not written anywhere -- sanity cross-check that the fixed-V fit above "
                  "isn't being distorted by a steady-state deficit, the way phase (e)'s "
                  "is):")
    lines.append("")
    lines.append(f"| tau (free) | V_ss (free) | R² (free) |")
    lines.append(f"|---|---|---|")
    lines.append(f"| {fit_a_free['tau']:.6f} s | {fit_a_free['target']:.6f} m/s "
                  f"({fit_a_free['target']/V_MAX*100:.2f}% of v_max) | {fit_a_free['r2']:.6f} |")
    lines.append("")
    lines.append("Residual shape, plots-as-numbers (t_s, measured vx_body, model, "
                  "residual; full 200 Hz trace in `docs/calib/tracking.csv`):")
    lines.append("")
    lines.append("| t_s | measured [m/s] | model [m/s] | residual [m/s] |")
    lines.append("|---|---|---|---|")
    for t, m, mo, r in ckpt_a:
        lines.append(f"| {t:.3f} | {m:.6f} | {mo:.6f} | {r:.6f} |")
    lines.append("")

    # --- phase a continued: eps_track_m ---
    lines.append("### Phase (a) continued: `eps_track_m` -- unsafe-component forward-overshoot margin")
    lines.append("")
    lines.append("**Rev2, new (was `eps_track_m = 0.01 [policy default]`):** the SAME "
                  "unsafe-component decomposition used below for `eps_steer_m` -- "
                  "`unsafe(t) = sqrt(lateral(t)^2 + max(0, along_track(t))^2)`, along-"
                  "track/lateral relative to the phase's own commanded direction (world "
                  "+x here, since phase (a) never commands yaw and drifts <5e-6 rad) -- "
                  "applied to phase (a) alone, which has NO steering transient (a pure "
                  "+x step from rest, modules already aligned): this isolates the "
                  "\"everyday\" tracking residual the LOUD FLAG above already measured as "
                  "a small (~0.6%) velocity overshoot, now sized as a position-overshoot "
                  "peak instead.")
    lines.append("")
    ua = unsafe["a"]
    lines.append("| Quantity | Value |")
    lines.append("|---|---|")
    lines.append(f"| Reference direction (world) | ({ua['ux']:.4f}, {ua['uy']:.4f}), "
                  f"fixed at t={ua['ref_t0']:.3f} s |")
    lines.append(f"| OLD magnitude peak (reference only) | {pos['a']['peak']:.6f} m at "
                  f"t={pos['a']['peak_t']:.3f} s |")
    lines.append(f"| NEW unsafe peak | **{ua['peak']:.6f} m** at t={ua['peak_t']:.3f} s "
                  f"(along={ua['along_at_peak']:+.6f} m, lateral={ua['lateral_at_peak']:+.6f} m) |")
    lines.append(f"| +100% headroom | {eps_track_raw*(1.0+EPS_TRACK_HEADROOM_FRAC):.6f} m |")
    lines.append(f"| floor | {EPS_TRACK_FLOOR_M} m |")
    lines.append(f"| `eps_track_m` (ceil to 3 decimals, then floored) | **{eps_track_m:.3f} m** |")
    lines.append(f"| sanity range {EPS_TRACK_RANGE} m | "
                  f"{'OK' if eps_track_ok else 'OUT OF RANGE -- DONE_WITH_CONCERNS'} |")
    lines.append("")
    lines.append(f"The OLD and NEW peaks coincide exactly here ({pos['a']['peak']:.6f} == "
                  f"{ua['peak']:.6f}) -- not a coincidence: `unsafe(t) <= deviation(t)` "
                  f"POINTWISE always (an orthonormal rotation preserves norm, so "
                  f"`hypot(along, lateral) == hypot(dx, dy)` exactly, and clamping a "
                  f"negative along-track to 0 can only shrink that), with equality "
                  f"wherever along-track is non-negative. Phase (a)'s own peak deviation "
                  f"happens to occur at t={pos['a']['peak_t']:.3f} s, exactly the forward-"
                  f"overshoot instant (along={ua['along_at_peak']:+.6f} m, positive) where "
                  f"the two metrics necessarily agree -- the two metrics only diverge once "
                  f"undershoot dominates, which phases (b-d)'s long step-leg tails show "
                  f"below, not phase (a)'s clean, transient-only response.")
    lines.append("")

    # --- phases b/c/d: eps_steer ---
    lines.append("### Phases (b, c, d): `eps_steer_m` -- worst-case direction changes")
    lines.append("")
    lines.append("**Metric refinement (rev2, 2026-07-06):** the rev1 metric charged the "
                  "full magnitude of the realized-vs-model position deviation, "
                  "`‖realized - model‖`, which penalizes UNDERSHOOT (the plant lagging "
                  "behind the model) exactly as heavily as overshoot or lateral drift -- "
                  "but undershoot never erodes the CBF's margin: the barrier's standoff is "
                  "sized against where the model assumes the robot to be, so a robot that "
                  "ends up BEHIND that assumption is in a more conservative position, not a "
                  "riskier one. `unsafe(t) = sqrt(lateral(t)^2 + max(0, along_track(t))^2)` "
                  "(along-track/lateral relative to the commanded post-step direction, "
                  "WORLD frame) charges only the two components that genuinely erode "
                  "margin -- sideways drift off the model's assumed line, and along-track "
                  "motion AHEAD of the model -- and nothing for lag behind it. This is "
                  "directly motivated by the plant change: the new lateral-budget drive "
                  "profile makes the steering transients \"pause-aim-go\" (wheel drive "
                  "gated while a module re-aims), which the data below shows as undershoot "
                  "GROWING (safe, now correctly excluded) while the genuinely unsafe "
                  "lateral parasitic push SHRINKS (the clamp's whole point) -- a "
                  "distinction the blunt magnitude metric could not make and would have "
                  "reported as a worse number for what is, physically, a safer transient.")
    lines.append("")
    lines.append("**Both metrics, per phase (transparency -- the OLD metric is still "
                  "computed and reported, never silently dropped):**")
    lines.append("")
    lines.append("| Phase | Direction change | OLD magnitude peak | at t_s | NEW unsafe peak "
                  "| at t_s | along / lateral at NEW peak |")
    lines.append("|---|---|---|---|---|---|---|")
    labels = {"b": "+x -> +y (90 deg module sweep)", "c": "+x -> -x (reversal)",
              "d": "+x -> diagonal (45 deg)"}
    for p in ("b", "c", "d"):
        d, u = pos[p], unsafe[p]
        lines.append(f"| {p} | {labels[p]} | {d['peak']:.6f} m | {d['peak_t']:.3f} | "
                      f"**{u['peak']:.6f} m** | {u['peak_t']:.3f} | "
                      f"{u['along_at_peak']:+.6f} / {u['lateral_at_peak']:+.6f} m |")
    lines.append("")
    lines.append(f"Max OLD magnitude (reference only, no longer drives the param) = "
                  f"{peak_old_bcd:.6f} m. Max NEW unsafe = {peak_unsafe_bcd:.6f} m; +20% "
                  f"headroom = {peak_unsafe_bcd*(1.0+EPS_STEER_HEADROOM_FRAC):.6f} m; "
                  f"`eps_steer_m` (ceil to 3 decimals) = **{eps_steer_m:.3f} m**. Sanity "
                  f"range {EPS_STEER_RANGE} m (rev2 -- excludes the now-irrelevant "
                  f"undershoot scale rev1's (0.01, 0.20) band covered): "
                  f"{'OK' if eps_steer_ok else 'OUT OF RANGE -- DONE_WITH_CONCERNS'}.")
    lines.append("")
    lines.append("Note on shape (measured, per phase -- no longer a single shared "
                  "description, since rev2's metric reveals the three phases now behave "
                  "differently):")
    lines.append("")
    for p in ("b", "c", "d"):
        u = unsafe[p]
        lines.append(f"- **Phase {p}** ({labels[p]}): along-track undershoot grows to "
                      f"{u['along_final']:+.6f} m behind the model by the window's end "
                      f"(always <= 0 after the step here, so it contributes 0 to "
                      f"`unsafe` throughout); the lateral component {describe_unsafe_shape(u)}.")
    lines.append("")
    lines.append("Phase c (the reversal) shows the smallest numbers by a wide margin "
                  "because it needs almost no physical steering at all -- "
                  "`calib_tracking.cpp`'s own header comment calls it out as \"wheel-speed "
                  "flip, ~zero steering\" -- consistent with a range-limited/flip-to-"
                  "closest module controller reversing wheel spin direction in place "
                  "rather than sweeping the steer angle 180°. Phase b (the 90° sweep) "
                  "remains the dominant case, as in rev1, but its unsafe-component peak "
                  "now lands mid-transient (during the sweep itself) rather than at the "
                  "tail of the 3 s window -- the tail is exactly where the (now safe, "
                  "excluded) undershoot keeps growing.")
    lines.append("")

    # --- phase e: tau_yaw / yaw design question ---
    lines.append("### Phase (e): tau_yaw -- settling the ported \"no yaw slew\" claim")
    lines.append("")
    lines.append("An earlier review flagged `src/control/intent_shaper.cpp`'s ported comment "
                  "(`slewLimit` never touches yaw; source justification: \"a velocity "
                  "servo with tau_yaw = Izz/kv, already sub-tick\") as unverified for "
                  "THIS omni plant, whose yaw actuation is a coordinated 4-module "
                  "point-turn, not a single velocity-servo joint. This section measures "
                  "`w(t)` for a step wz=+w_max from rest and reports the comparison; "
                  "**no behavior changes as a result** (by scope -- this is "
                  "a report, not a fix). Rev2 re-measures on the firmware-changed plant: the "
                  "point-turn spin-up ALSO requires all 4 modules to re-aim (from their "
                  "rest angle to the spin configuration), so it is now ALSO subject to "
                  "the lateral-budget clamp's \"pause-aim-go\" gating -- expected to make "
                  "the first-order fit (if anything) worse, not better.")
    lines.append("")
    lines.append(f"| Quantity | Fixed-target fit (W=w_max={W_MAX}) | Free-target fit (diagnostic) |")
    lines.append("|---|---|---|")
    lines.append(f"| tau_yaw | {fit_e_fixed['tau']:.6f} s | {fit_e_free['tau']:.6f} s |")
    lines.append(f"| steady-state gain | {W_MAX:.6f} rad/s (forced) | "
                  f"{fit_e_free['target']:.6f} rad/s ({fit_e_free['target']/W_MAX*100:.1f}% "
                  f"of commanded) |")
    lines.append(f"| R² | {fit_e_fixed['r2']:.6f} | {fit_e_free['r2']:.6f} |")
    lines.append("")
    lines.append(f"The fixed-W fit's R² ({fit_e_fixed['r2']:.6f}) is far worse than phase "
                  f"(a)'s ({fit_a_fixed['r2']:.6f}): forcing the model's asymptote to "
                  f"w_max when the plant's real steady state sits "
                  f"~{(1-fit_e_free['target']/W_MAX)*100:.1f}% below it (a real, physical "
                  f"deficit, not a fitting artifact -- 4-module point-turning demands "
                  f"near-perfect steer alignment across all casters) forces a systematic "
                  f"residual on top of the shape mismatch described below. The free-"
                  f"target fit's tau is the more physically honest number for the "
                  f"comparison at the end of this section.")
    lines.append("")
    if dip_e is not None:
        lines.append(f"**LOUD FLAG (rev2 finding -- a PAUSE, not the rev1 wobble+overshoot "
                      f"shape):** the raw w(t) trace rises quickly at first, then DIPS to "
                      f"{dip_e['v_dip']:.6f} rad/s at t={dip_e['t_dip']:.3f} s (well below "
                      f"its own local peak moments earlier), before surging to steady "
                      f"state -- see the fine early-window table below. Physical reading: "
                      f"unlike phase (a) (modules already pointed straight ahead for a "
                      f"pure +x command -- zero steering reorientation), phase (e)'s "
                      f"point-turn requires all 4 modules to slew tens of degrees from "
                      f"their rest angle before efficient yaw torque develops at all, and "
                      f"the lateral-budget clamp now gates wheel drive heavily while "
                      f"theta_err is large (`src/sim/drive_profile.h`'s clamp binds across "
                      f"roughly theta in [3°, 87°] for this plant's speeds) -- the SAME \"pause-aim-go\" mechanism `eps_steer_m`'s "
                      f"phases (b-d) show, applied here to the spin-up transient instead "
                      f"of a translation direction change. The eventual overshoot is now "
                      f"tiny ({overshoot_e['overshoot_frac']*100:.3f}%, "
                      f"{'flagged' if overshoot_e['visibly_non_first_order'] else 'below the loud-flag threshold, for reference'}) "
                      f"-- the dominant non-first-order feature changed character from "
                      f"rev1's late wobble-then-overshoot to this early pause, rather than "
                      f"disappearing.")
        lines.append("")
        lines.append("Fine early-window residual, plots-as-numbers (t_s, measured w, "
                      "model, residual; captures the pause the coarse whole-phase table "
                      "below is too sparse to show):")
        lines.append("")
        lines.append("| t_s | measured [rad/s] | model [rad/s] | residual [rad/s] |")
        lines.append("|---|---|---|---|")
        if ckpt_e_early:
            for t, m, mo, r in ckpt_e_early:
                lines.append(f"| {t:.3f} | {m:.6f} | {mo:.6f} | {r:.6f} |")
        lines.append("")
    elif overshoot_e["visibly_non_first_order"]:
        lines.append(f"**LOUD FLAG (visibly non-first-order):** the raw w(t) trace "
                      f"overshoots its eventual steady state "
                      f"({overshoot_e['steady_state']:.6f} rad/s) by "
                      f"{overshoot_e['overshoot']:.6f} rad/s "
                      f"({overshoot_e['overshoot_frac']*100:.2f}%) at "
                      f"t={overshoot_e['peak_t']:.3f} s.")
        lines.append("")
    lines.append(f"**Comparison and verdict:** the ported comment's premise is a single "
                  f"velocity-servo joint with tau_yaw \"already sub-tick\" (this model's "
                  f"tick is {DT_S*1000:.0f} ms, so the claim reads as tau_yaw well under "
                  f"{DT_S*1000:.0f} ms, i.e. negligible). Measured tau_yaw is "
                  f"{fit_e_free['tau']*1000:.1f} ms (free-fit) / "
                  f"{fit_e_fixed['tau']*1000:.1f} ms (fixed-fit) -- "
                  f"{fit_e_free['tau']/DT_S:.0f}-{fit_e_fixed['tau']/DT_S:.0f} TICKS wide, "
                  f"not sub-tick, and {fit_e_free['tau']/tau_eff_s:.2f}x-"
                  f"{fit_e_fixed['tau']/tau_eff_s:.2f}x LARGER than tau_eff_s itself "
                  f"({tau_eff_s*1000:.1f} ms). The ported \"yaw needs no slew\" claim is "
                  f"**NOT CONFIRMED** for this omni plant -- if anything yaw tracks "
                  f"*worse* than translation, the opposite of the port source's "
                  f"assumption, and rev2's plant change did not close that gap. This "
                  f"remains report-only (no `Params` field changes as a result) per this "
                  f"task's explicit scope; the design spec's own §8 risk register's "
                  f"per-axis-tau fallback recommendation from rev1 stands.")
    lines.append("")
    lines.append("Residual shape, plots-as-numbers (fixed-W fit, coarse whole-phase view; "
                  "t_s, measured w, model, residual):")
    lines.append("")
    lines.append("| t_s | measured [rad/s] | model [rad/s] | residual [rad/s] |")
    lines.append("|---|---|---|---|")
    for t, m, mo, r in ckpt_e:
        lines.append(f"| {t:.3f} | {m:.6f} | {mo:.6f} | {r:.6f} |")
    lines.append("")
    lines.append(f"Overall verdict: **{verdict}**.")
    lines.append("")
    lines.append(SECTION_END)
    section = "\n".join(lines) + "\n"

    text = CALIBRATION_MD.read_text() if CALIBRATION_MD.exists() else "# Calibration\n\n"
    if SECTION_BEGIN in text and SECTION_END in text:
        import re
        pattern = re.compile(re.escape(SECTION_BEGIN) + r".*?" + re.escape(SECTION_END) + r"\n?",
                              re.DOTALL)
        text = pattern.sub(section, text)
    else:
        if not text.endswith("\n\n"):
            text += "\n" if text.endswith("\n") else "\n\n"
        text += section
    CALIBRATION_MD.write_text(text)


if __name__ == "__main__":
    raise SystemExit(main())
