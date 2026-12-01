#include "control/intent_shaper.h"

#include <algorithm>
#include <cmath>

namespace omninav {
namespace {

// dt guards: nominal 200 Hz tick; clamp protects the slew limiter against a
// hiccup in state delivery turning into one giant velocity step.
constexpr double kNominalDtS = 0.005;
constexpr double kDtMaxS = 0.020;

// Shaping stages, run in order by IntentShaper::shape(). Each is a pure
// function of (intent, ctx, params); slewLimit also threads its previous planar
// output. These were objects behind a CommandStage interface, but the set is
// fixed at compile time, so a flat call sequence is simpler and allocation-free
// (no virtual dispatch, no per-stage heap allocation).

// Operator-link watchdog. Some command sources stream idle/zero commands at
// a nonzero rate even with no input held; a staleness trip is meant to catch
// the input pipe actually dying, not the operator centering the stick —
// target zero either way. The slew stage downstream turns that into a
// bounded-decel ramp rather than a step.
void deadman(ShapedIntent& intent, const StageContext& ctx, const Params& p) {
  const bool stale =
      !ctx.have_cmd || (ctx.now_ns - ctx.cmd_t_ns) > p.cmd_stale_ns;
  if (stale) {
    intent.u_body = Twist2{};
    intent.fresh = false;
  }
}

// Lower the tick's speed bound while the obstacle map is missing or stale.
// Input-side by design spec §1's composition rule: the filter sees a smaller
// v_cap, never a post-scaled output. Enabled from stage 2 on (config watchdog.*).
void degradedCap(ShapedIntent& intent, const StageContext& ctx,
                 const Params& p) {
  if (p.degraded_cap_enabled && !ctx.map_live) {
    intent.v_cap_mps = std::min(intent.v_cap_mps, p.degraded_speed_cap_mps);
  }
}

// Enforce the tick's speed bound: scale the planar speed down to v_cap
// (covers a combined two-axis command, e.g. ||u|| = sqrt(2) m/s at a diagonal)
// and clamp yaw rate to the configured limit. Runs AFTER the degraded stage
// so it enforces whatever cap survived.
void speedClamp(ShapedIntent& intent, const Params& p) {
  const double v = std::hypot(intent.u_body.vx, intent.u_body.vy);
  if (v > intent.v_cap_mps && v > 0.0) {
    const double s = intent.v_cap_mps / v;
    intent.u_body.vx *= s;
    intent.u_body.vy *= s;
  }
  intent.u_body.w = std::clamp(intent.u_body.w, -p.w_max_radps, p.w_max_radps);
}

// Slew planar intent only. Release uses faster deceleration; equal-speed reversal uses acceleration.
void slewLimit(ShapedIntent& intent, const StageContext& ctx, const Params& p,
               Vec2& prev_xy) {
  const Vec2 target{intent.u_body.vx, intent.u_body.vy};
  const bool speeding_up = norm(target) >= norm(prev_xy);
  const double a = speeding_up ? p.a_cmd_accel_mps2 : p.a_cmd_decel_mps2;
  const double step_max = a * ctx.dt_s;

  Vec2 out = target;
  const Vec2 d{target.x - prev_xy.x, target.y - prev_xy.y};
  const double dn = norm(d);
  if (dn > step_max) {
    const double s = step_max / dn;
    out = Vec2{prev_xy.x + d.x * s, prev_xy.y + d.y * s};
  }
  prev_xy = out;
  intent.u_body.vx = out.x;
  intent.u_body.vy = out.y;
}

} // namespace

// Slew last so deadman stops and degraded caps also produce bounded ramps.
ShapedIntent IntentShaper::shape(const StageContext& ctx_in) {
  StageContext ctx = ctx_in;
  ctx.dt_s = nextDt(ctx_in.now_ns);

  ShapedIntent intent;
  intent.u_body = ctx.have_cmd ? ctx.u_raw_body : Twist2{};
  intent.fresh = ctx.have_cmd;
  intent.v_cap_mps = params_.v_max_mps;

  deadman(intent, ctx, params_);
  degradedCap(intent, ctx, params_);
  speedClamp(intent, params_);
  slewLimit(intent, ctx, params_, prev_xy_);
  return intent;
}

double IntentShaper::nextDt(TimeNs now_ns) {
  double dt = kNominalDtS;
  if (prev_now_ns_ > 0 && now_ns > prev_now_ns_) {
    dt = std::min(static_cast<double>(now_ns - prev_now_ns_) * kNsToS, kDtMaxS);
  }
  prev_now_ns_ = now_ns;
  return dt;
}

} // namespace omninav
