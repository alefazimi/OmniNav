#include "app/runtime_settings.h"

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace omninav {
namespace {

std::vector<std::string> splitDotted(const std::string& path) {
  std::vector<std::string> parts;
  std::stringstream ss(path);
  std::string part;
  while (std::getline(ss, part, '.')) parts.push_back(part);
  return parts;
}

// Resolves "section.key" against the document; undefined node if absent.
// Clone first: yaml-cpp node handles are shared references, and lookups on a
// shared handle have known mutate-on-access footguns; cloning a <1 kB doc per
// key is free and makes every lookup provably side-effect-free.
YAML::Node resolve(const YAML::Node& root, const std::string& dotted) {
  YAML::Node n = YAML::Clone(root);
  for (const std::string& part : splitDotted(dotted)) {
    if (!n.IsMap()) return YAML::Node(YAML::NodeType::Undefined);
    n.reset(n[part]);
    if (!n.IsDefined()) return YAML::Node(YAML::NodeType::Undefined);
  }
  return n;
}

[[noreturn]] void fail(const std::string& path, const char* what) {
  throw std::runtime_error("config: " + std::string(what) + " for key '" +
                           path + "'");
}

// Registers every legal key and overlays present ones onto fields.
class Binder {
 public:
  explicit Binder(const YAML::Node& root) : root_(root) {}

  template <typename T>
  void bind(const std::string& path, T& field) {
    known_.insert(path);
    const YAML::Node n = resolve(root_, path);
    if (!n.IsDefined()) return; // absent -> compiled-in default
    try {
      field = n.as<T>();
    } catch (const YAML::Exception&) {
      fail(path, "bad value/type");
    }
  }

  // Bind a uint8 param via an int temporary with an inclusive [lo,hi] range check.
  void bindU8(const std::string& path, std::uint8_t& field, int lo, int hi) {
    int v = field;
    bind(path, v);
    if (v < lo || v > hi)
      throw std::runtime_error("config: " + path + " out of [" +
                               std::to_string(lo) + "," + std::to_string(hi) + "]");
    field = static_cast<std::uint8_t>(v);
  }

  // YAML carries human-friendly seconds; Params carries TimeNs.
  void bindSeconds(const std::string& path, TimeNs& field) {
    double s = static_cast<double>(field) * kNsToS;
    bind(path, s);
    if (s < 0.0) fail(path, "negative duration");
    field = secondsToNs(s);
  }

  // Walk the document; any leaf whose dotted path was never registered is a
  // typo and aborts the run.
  void rejectUnknown() const { rejectUnknownIn(root_, ""); }

 private:
  void rejectUnknownIn(const YAML::Node& node, const std::string& prefix) const {
    if (!node.IsMap()) {
      if (!prefix.empty() && known_.count(prefix) == 0) {
        fail(prefix, "unknown key (typo?)");
      }
      return;
    }
    for (const auto& kv : node) {
      const std::string key = kv.first.as<std::string>();
      rejectUnknownIn(kv.second, prefix.empty() ? key : prefix + "." + key);
    }
  }

  const YAML::Node& root_;
  std::set<std::string> known_;
};

void validate(const Params& p) {
  auto require = [](bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(std::string("config: ") + msg);
  };
  require(p.v_max_mps > 0.0, "command.v_max_mps must be > 0");
  require(p.w_max_radps > 0.0, "command.w_max_radps must be > 0");
  require(p.a_cmd_accel_mps2 > 0.0, "command.a_cmd_accel_mps2 must be > 0");
  require(p.a_cmd_decel_mps2 > 0.0, "command.a_cmd_decel_mps2 must be > 0");
  require(p.cell_m > 0.0, "mapping.cell_m must be > 0");
  require(p.snapshot_radius_m > 0.0, "mapping.snapshot_radius_m must be > 0");
  require(p.clear_range_m > 0.0, "mapping.clear_range_m must be > 0");
  require(p.clear_decrement >= 1, "mapping.clear_decrement must be >= 1");
  require(p.clear_margin_m >= 0.0, "mapping.clear_margin_m must be >= 0");
  require(p.clear_sectors >= 4, "mapping.clear_sectors must be >= 4");
  require(p.hit_confirm >= 1,
          "mapping.hit_confirm must be >= 1 (extract()'s not-occupied test is "
          "confidence < hit_confirm, so 0 classifies every never-observed cell "
          "as an obstacle: barrier rows in all directions and a per-tick point "
          "set the size of the snapshot disk)");
  require(p.confidence_max >= p.hit_confirm,
          "mapping.confidence_max must be >= hit_confirm (else a cell never "
          "reaches the occupied threshold)");
  require(p.r_hold_m >= 0.0, "mapping.r_hold_m must be >= 0");
  require(p.grid_window_m > 0.0, "mapping.grid_window_m must be > 0");
  require(p.degraded_speed_cap_mps > 0.0,
          "watchdog.degraded_speed_cap_mps must be > 0");
  require(p.t_react_s >= 0.0, "safety.t_react_s must be >= 0");
  // A nonpositive lag would make the barrier gain undefined or reverse its sign.
  require(p.tau_eff_s > 0.0, "safety.tau_eff_s must be > 0");
  require(p.cbf_damping_zeta >= 0.65 && p.cbf_damping_zeta <= 5.0,
          "safety.cbf_damping_zeta must be in [0.65, 5.0] (alpha = "
          "1/(4*tau_eff_s*zeta^2); below 0.65 the derived gain under-damps "
          "the tracking-lag approach and the overshoot breaches the margin "
          "-> contact)");
  require(p.cbf_recovery_frac >= 0.0 && p.cbf_recovery_frac <= 1.0,
          "safety.cbf_recovery_frac must be in [0, 1] (0 one-sided, 1 two-sided)");
  require(p.omega_weight > 0.0,
          "safety.omega_weight must be > 0 (yaw objective exchange rate; 0 would "
          "drop yaw from the QP cost)");
  require(p.qp_n_sectors >= 4 && p.qp_n_sectors <= 360,
          "safety.qp_n_sectors must be in [4, 360]");
  require(p.rho_slack >= 100.0,
          "safety.rho_slack must be >= 100 (exact penalty needs rho > the SUM "
          "of active barrier duals (~10 here, <=3 active rows in 2D); shipped "
          "1e3 = 100x headroom)");
  require(p.qp_eps > 0.0 && p.qp_eps <= 1e-2,
          "safety.qp_eps must be in (0, 1e-2] (above that, 'solved' tolerates "
          "m/s-scale row violations)");
  require(p.qp_max_iter >= 10, "safety.qp_max_iter must be >= 10");
  require(p.z_band_max_body_m > p.z_band_min_body_m,
          "perception z band: max must exceed min");
  require(p.self_hit_guard_m >= 0.0,
          "perception.self_hit_guard_m must be >= 0");
  // Hardening: a future yaml could otherwise widen
  // this guard (or shrink the eps_* margin terms cbfMarginM() sums) until
  // the self-hit box swallows the CBF standoff, silently reopening a
  // near-barrier blind spot fixed once already -- the same unvalidated
  // cross-parameter class that caused that bug.
  require(p.self_hit_guard_m < p.cbfMarginM(),
          "perception.self_hit_guard_m must stay below cbfMarginM() (the "
          "self-hit box must never swallow the CBF standoff; see "
          "core/params.h's self_hit_guard_m comment)");
  require(p.filter == "passthrough" || p.filter == "limiter" ||
              p.filter == "cbf",
          "filter must be one of: passthrough, limiter, cbf");
  // Safety-margin terms (audit F5, ported as design per the spec's §4): the
  // margin/dSafe formulas are the SUM of these, so a negative term silently
  // SHRINKS the keep-out distance.
  require(p.eps_track_m >= 0.0, "margins.eps_track_m must be >= 0");
  require(p.eps_steer_m >= 0.0, "margins.eps_steer_m must be >= 0");
  require(p.eps_stale_m >= 0.0, "margins.eps_stale_m must be >= 0");
  require(p.eps_inflate_m >= 0.0, "margins.eps_inflate_m must be >= 0");
  // Telemetry: the cadence values are decimation MODULI
  // (viz/telemetry_rerun.cpp computes `++counter % n`; n = 0 is UB) and the
  // obstacle-view horizon is a colormap divisor.
  require(p.scalar_log_every_n_ticks >= 1,
          "telemetry.scalar_log_every_n_ticks must be >= 1 (decimation modulus)");
  require(p.status_log_every_n_ticks >= 1,
          "telemetry.status_log_every_n_ticks must be >= 1 (decimation modulus)");
  require(p.cbf_view_log_every_n_ticks >= 1,
          "telemetry.cbf_view_log_every_n_ticks must be >= 1 (decimation modulus)");
  require(p.obstacle_view_far_m > 0.0,
          "telemetry.obstacle_view_far_m must be > 0 (colormap divisor)");
}

} // namespace

Params loadRuntimeSettings(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("config: cannot load '" + path +
                             "': " + e.what());
  }

  Params p;
  if (root.IsNull()) return p; // empty file -> all defaults
  if (!root.IsMap()) {
    throw std::runtime_error("config: root of '" + path + "' must be a map");
  }

  Binder b(root);

  // The whitelist below IS the set of legal YAML keys. Tunables only —
  // platform constants (camera intrinsics, robot geometry, hot-loop ring
  // capacities) stay compiled into core/params.h; see runtime_settings.h's header
  // comment for the field-by-field include/exclude rationale.
  b.bind("perception.z_band_min_body_m", p.z_band_min_body_m);
  b.bind("perception.z_band_max_body_m", p.z_band_max_body_m);
  b.bind("perception.self_hit_guard_m", p.self_hit_guard_m);

  b.bind("mapping.grid_window_m", p.grid_window_m);
  b.bind("mapping.cell_m", p.cell_m);
  b.bind("mapping.snapshot_radius_m", p.snapshot_radius_m);
  b.bind("mapping.r_hold_m", p.r_hold_m);
  b.bindSeconds("mapping.ttl_s", p.ttl_ns);
  b.bindU8("mapping.hit_confirm", p.hit_confirm, 0, 255);
  b.bindU8("mapping.confidence_max", p.confidence_max, 1, 255);
  b.bind("mapping.clear_enabled", p.clear_enabled);
  b.bind("mapping.clear_range_m", p.clear_range_m);
  b.bind("mapping.clear_decrement", p.clear_decrement);
  b.bind("mapping.clear_margin_m", p.clear_margin_m);
  b.bind("mapping.clear_sectors", p.clear_sectors);

  b.bindSeconds("watchdog.cmd_stale_s", p.cmd_stale_ns);
  b.bindSeconds("watchdog.snapshot_stale_s", p.snapshot_stale_ns);
  b.bind("watchdog.degraded_speed_cap_mps", p.degraded_speed_cap_mps);
  b.bind("watchdog.degraded_cap_enabled", p.degraded_cap_enabled);

  b.bind("command.v_max_mps", p.v_max_mps);
  b.bind("command.w_max_radps", p.w_max_radps);
  b.bind("command.a_cmd_accel_mps2", p.a_cmd_accel_mps2);
  b.bind("command.a_cmd_decel_mps2", p.a_cmd_decel_mps2);

  b.bind("filter", p.filter);
  b.bind("safety.t_react_s", p.t_react_s);
  b.bind("safety.tau_eff_s", p.tau_eff_s);
  b.bind("safety.cbf_damping_zeta", p.cbf_damping_zeta);
  b.bind("safety.cbf_recovery_frac", p.cbf_recovery_frac);
  b.bind("safety.omega_weight", p.omega_weight);
  b.bind("safety.qp_n_sectors", p.qp_n_sectors);
  b.bind("safety.rho_slack", p.rho_slack);
  b.bind("safety.qp_eps", p.qp_eps);
  b.bind("safety.qp_max_iter", p.qp_max_iter);

  b.bind("margins.eps_track_m", p.eps_track_m);
  b.bind("margins.eps_steer_m", p.eps_steer_m);
  b.bind("margins.eps_stale_m", p.eps_stale_m);
  b.bind("margins.eps_inflate_m", p.eps_inflate_m);

  // Telemetry knobs (display-side only; the master enable is the app
  // entry's --rerun flag, not a config key -- see core/params.h).
  b.bind("telemetry.scalar_log_every_n_ticks", p.scalar_log_every_n_ticks);
  b.bind("telemetry.status_log_every_n_ticks", p.status_log_every_n_ticks);
  b.bind("telemetry.cbf_view_log_every_n_ticks", p.cbf_view_log_every_n_ticks);
  b.bind("telemetry.log_all_cameras", p.log_all_cameras);
  b.bind("telemetry.log_obstacle_view", p.log_obstacle_view);
  b.bind("telemetry.log_cbf_view", p.log_cbf_view);
  b.bind("telemetry.obstacle_view_far_m", p.obstacle_view_far_m);

  b.rejectUnknown();
  validate(p);
  return p;
}

} // namespace omninav
