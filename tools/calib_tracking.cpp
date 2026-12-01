// Record five contact-free tracking phases at 200 Hz: forward, strafe, reversal, diagonal, yaw.
// The first sample follows one physics tick; times restart after each zero-command settle.
// Commands use the body frame; realized velocities use world axes. Supply a compatible
// scene explicitly; the historical fixture is gone. Do not retune safety from unrelated scenes.

#include "core/params.h"
#include "sim/simulation_plant.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr double kDtS = 0.005;          // must match robot/mpo_700.xml's <option timestep>
constexpr int64_t kSettleTicks = 100;   // 0.5 s at zero command

// Start position chosen for clearance in the historical fixture.
constexpr double kStartX = 1.2;
constexpr double kStartY = -2.6;

struct Leg {
  const char* name;   // diagnostic only (not in the CSV)
  double dur_s;
  Twist cmd;
};

struct PhaseSpec {
  char label;
  std::vector<Leg> legs;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: %s /absolute/path/to/calibration-scene.xml\n", argv[0]);
    return 1;
  }
  const omninav::Params params;             // policy defaults only (v_max/w_max) -- not
  const double kVMax = params.v_max_mps;       // one of this task's measured outputs, so
  const double kWMax = params.w_max_radps;     // reading it live (not re-hardcoding) is safe DRY.
  const double kDiag = kVMax / std::sqrt(2.0); // 0.353553...; the "(0.354, 0.354)" target rounded

  const std::vector<PhaseSpec> phases = {
      {'a', {{"a", 4.0, {kVMax, 0.0, 0.0}}}},
      {'b', {{"b_cruise", 2.0, {kVMax, 0.0, 0.0}}, {"b_step", 3.0, {0.0, kVMax, 0.0}}}},
      {'c', {{"c_cruise", 2.0, {kVMax, 0.0, 0.0}}, {"c_step", 3.0, {-kVMax, 0.0, 0.0}}}},
      {'d', {{"d_cruise", 2.0, {kVMax, 0.0, 0.0}}, {"d_step", 3.0, {kDiag, kDiag, 0.0}}}},
      {'e', {{"e", 4.0, {0.0, 0.0, kWMax}}}},
  };

  const std::string scene = argv[1];
  bool any_bad_contact = false;

  std::printf("t_s,phase,cmd_vx,cmd_vy,cmd_w,x,y,yaw,vx_w,vy_w,w\n");

  for (const PhaseSpec& ps : phases) {
    SimulationPlant sim(scene);
    if (std::fabs(sim.model()->opt.timestep - kDtS) > 1e-12) {
      std::fprintf(stderr,
                    "calib_tracking: model timestep %.6f != expected %.6f -- "
                    "the 200 Hz/tick-count assumptions below would be wrong.\n",
                    sim.model()->opt.timestep, kDtS);
      return 1;
    }
    sim.data()->qpos[0] = kStartX;
    sim.data()->qpos[1] = kStartY;
    mj_forward(sim.model(), sim.data());

    const int floor_gid = mj_name2id(sim.model(), mjOBJ_GEOM, "floor");

    struct Sample { RobotState s; Twist cmd; };
    std::vector<Sample> buf;
    buf.reserve(static_cast<size_t>(kSettleTicks) + 800);
    Twist cur_cmd{0.0, 0.0, 0.0};
    bool bad_contact_reported = false;
    int64_t bad_contact_count = 0;

    sim.onState([&](const RobotState& s) {
      buf.push_back({s, cur_cmd});
      const mjData* d = sim.data();
      for (int i = 0; i < d->ncon; ++i) {
        const int g0 = d->contact[i].geom[0];
        const int g1 = d->contact[i].geom[1];
        if (g0 != floor_gid && g1 != floor_gid) {
          ++bad_contact_count;
          if (!bad_contact_reported) {
            bad_contact_reported = true;
            std::fprintf(stderr,
                "calib_tracking: NON-FLOOR CONTACT phase=%c sample=%zu "
                "geom1=%d(%s) geom2=%d(%s) -- measurement INVALID, a collision "
                "injected contact forces into the plant response.\n",
                ps.label, buf.size(), g0, mj_id2name(sim.model(), mjOBJ_GEOM, g0),
                g1, mj_id2name(sim.model(), mjOBJ_GEOM, g1));
          }
        }
      }
    });

    // Settle: zero command, let any initial-reset transient die out.
    sim.publishCommand(cur_cmd);
    sim.step(kSettleTicks);
    const size_t settle_n = buf.size();
    if (static_cast<int64_t>(settle_n) != kSettleTicks) {
      std::fprintf(stderr, "calib_tracking: expected %lld settle samples, got %zu\n",
                   static_cast<long long>(kSettleTicks), settle_n);
      return 1;
    }
    const RobotState& settle_end = buf.back().s;
    std::fprintf(stderr,
        "calib_tracking: phase=%c settle end: vx_w=%.6f vy_w=%.6f w=%.6f "
        "yaw=%.6f (want ~0 -- confirms genuine rest before the step)\n",
        ps.label, settle_end.vx_mps, settle_end.vy_mps, settle_end.yaw_rate_radps,
        settle_end.yaw_rad);

    // Scripted legs.
    for (const Leg& leg : ps.legs) {
      cur_cmd = leg.cmd;
      sim.publishCommand(cur_cmd);
      const int64_t n_ticks = std::llround(leg.dur_s / kDtS);
      sim.step(n_ticks);
    }

    if (bad_contact_count > 0) {
      any_bad_contact = true;
      std::fprintf(stderr, "calib_tracking: phase=%c total non-floor-contact samples=%lld\n",
                   ps.label, static_cast<long long>(bad_contact_count));
    }

    for (size_t i = settle_n; i < buf.size(); ++i) {
      const Sample& row = buf[i];
      const double t_s = static_cast<double>(i - settle_n) * kDtS;
      std::printf("%.3f,%c,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                  t_s, ps.label, row.cmd.vx_mps, row.cmd.vy_mps, row.cmd.wz_radps,
                  row.s.x_m, row.s.y_m, row.s.yaw_rad,
                  row.s.vx_mps, row.s.vy_mps, row.s.yaw_rate_radps);
    }
  }

  if (any_bad_contact) {
    std::fprintf(stderr,
        "calib_tracking: FAILED -- at least one phase touched something "
        "other than the floor. Fix the start pose (kStartX/kStartY) before "
        "trusting this CSV.\n");
    return 1;
  }
  return 0;
}
