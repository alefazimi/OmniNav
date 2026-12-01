// Measure body-frame floor heights and blind ranges from rendered depth, before height filtering.
// Supply a compatible clear scene; the historical fixture is gone. Do not replace safety
// settings with a fit from an unrelated scene. CSV goes to stdout, diagnostics to stderr.

#include "core/params.h"
#include "core/types.h"
#include "perception/camera_model.h"
#include "sim/simulation_plant.h"
#include "sim/depth.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace {

using omninav::CamId;
using omninav::camName;
using omninav::CameraModel;
using omninav::kNumCams;
using omninav::Params;
using omninav::Vec3;

constexpr double kDtS = 0.005;            // must match robot/mpo_700.xml's <option timestep>
constexpr int64_t kSettleTicks = 100;     // 0.5 s zero-command settle (contact/compliance)
constexpr int kFramesPerCam = 5;          // "several frames per camera"
constexpr int kTicksPerCycle = 20;        // sim/scheduler.h: one full 4-camera cycle
constexpr double kStartX = 0.5;
constexpr double kStartY = 2.3;
constexpr std::size_t kW = 424, kH = 240;

// Classify in body z, not optical depth: a fixed depth tolerance varies with ray slope.
constexpr double kZMatchTolM = 0.0105;

// Depth delivery order swaps back and left relative to CamId.
constexpr CamId kSimCamToCamId[kNumCams] = {CamId::kFront, CamId::kLeft,
                                            CamId::kBack, CamId::kRight};

struct ColStat {
  double near_range_m = std::numeric_limits<double>::infinity();
  double far_range_m = -std::numeric_limits<double>::infinity();
  double min_z_body_m = std::numeric_limits<double>::infinity();
  double max_z_body_m = -std::numeric_limits<double>::infinity();
  long n_ground = 0;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: %s /absolute/path/to/calibration-scene.xml\n", argv[0]);
    return 1;
  }
  const Params params;
  const CameraModel camera(params.fx_px, params.cx_px, params.cy_px);
  const std::string scene = argv[1];

  SimulationPlant sim(scene);
  if (std::fabs(sim.model()->opt.timestep - kDtS) > 1e-12) {
    std::fprintf(stderr,
                 "calib_perception: model timestep %.6f != expected %.6f\n",
                 sim.model()->opt.timestep, kDtS);
    return 1;
  }

  sim.data()->qpos[0] = kStartX;
  sim.data()->qpos[1] = kStartY;
  mj_forward(sim.model(), sim.data());

  const int floor_gid = mj_name2id(sim.model(), mjOBJ_GEOM, "floor");
  bool bad_contact_reported = false;
  long bad_contact_count = 0;
  sim.onState([&](const RobotState&) {
    const mjData* d = sim.data();
    for (int i = 0; i < d->ncon; ++i) {
      const int g0 = d->contact[i].geom[0];
      const int g1 = d->contact[i].geom[1];
      if (g0 != floor_gid && g1 != floor_gid) {
        ++bad_contact_count;
        if (!bad_contact_reported) {
          bad_contact_reported = true;
          std::fprintf(stderr,
              "calib_perception: NON-FLOOR CONTACT geom1=%d(%s) geom2=%d(%s) "
              "-- the clear-pose claim is WRONG; measurement invalid.\n",
              g0, mj_id2name(sim.model(), mjOBJ_GEOM, g0), g1,
              mj_id2name(sim.model(), mjOBJ_GEOM, g1));
        }
      }
    }
  });

  // Settle: zero command (the default -- publishCommand is never called at
  // all, so ctrl stays at the slew-initialized hold; see SimulationPlant's ctor),
  // let contact/compliance die out before trusting qpos[2] as "the" height.
  sim.step(kSettleTicks);

  // Verify the "yaw 0, level chassis" assumption this whole measurement
  // leans on, rather than silently trusting it (calib_footprint.py's
  // load-bearing assert, same idea, C++ side).
  const double qw = sim.data()->qpos[3], qx = sim.data()->qpos[4],
               qy = sim.data()->qpos[5], qz = sim.data()->qpos[6];
  if (std::fabs(qw - 1.0) > 1e-6 || std::fabs(qx) > 1e-6 ||
      std::fabs(qy) > 1e-6 || std::fabs(qz) > 1e-6) {
    std::fprintf(stderr,
        "calib_perception: base_link quaternion not level/yaw-0 after "
        "settle (%.9f %.9f %.9f %.9f) -- the body-frame floor-z shortcut "
        "below assumes this.\n",
        qw, qx, qy, qz);
    return 1;
  }
  const double floor_body_z = -sim.data()->qpos[2];
  std::fprintf(stderr,
      "calib_perception: settled qpos[2]=%.9f m -> floor_body_z=%.9f m "
      "(world floor is z=0; body origin sits this far off it)\n",
      sim.data()->qpos[2], floor_body_z);

  sim.enableDepth();
  struct Frame {
    int cam;  // SIM index (see kSimCamToCamId)
    std::vector<float> depth;
  };
  std::vector<Frame> frames;
  sim.onDepth([&](const DepthFrame& f) {
    frames.push_back({f.cam, std::vector<float>(f.depth_m, f.depth_m + f.width * f.height)});
  });
  sim.step(kFramesPerCam * kTicksPerCycle);

  if (bad_contact_count > 0) {
    std::fprintf(stderr,
        "calib_perception: FAILED -- %ld non-floor-contact samples; fix "
        "kStartX/kStartY before trusting anything below.\n",
        bad_contact_count);
    return 1;
  }

  // Group by SIM camera index, verify count, verify determinism ("several
  // frames per camera (deterministic anyway)" -- checked, not assumed).
  std::array<std::vector<const Frame*>, kNumCams> by_sim_cam;
  for (const Frame& f : frames) {
    if (f.cam < 0 || f.cam >= kNumCams) {
      std::fprintf(stderr, "calib_perception: frame with out-of-range cam=%d\n", f.cam);
      return 1;
    }
    by_sim_cam[static_cast<std::size_t>(f.cam)].push_back(&f);
  }
  for (int sc = 0; sc < kNumCams; ++sc) {
    const auto& fv = by_sim_cam[static_cast<std::size_t>(sc)];
    if (static_cast<int>(fv.size()) != kFramesPerCam) {
      std::fprintf(stderr,
          "calib_perception: sim cam %d got %zu frames, expected %d\n", sc,
          fv.size(), kFramesPerCam);
      return 1;
    }
    double max_abs_diff = 0.0;
    for (std::size_t k = 1; k < fv.size(); ++k) {
      for (std::size_t i = 0; i < kW * kH; ++i) {
        max_abs_diff = std::max(
            max_abs_diff,
            std::fabs(static_cast<double>(fv[k]->depth[i]) - static_cast<double>(fv[0]->depth[i])));
      }
    }
    std::fprintf(stderr,
        "calib_perception: sim cam %d (%s): %d frames, max frame-to-frame "
        "depth diff = %.9f m\n",
        sc, camName(kSimCamToCamId[static_cast<std::size_t>(sc)]), kFramesPerCam,
        max_abs_diff);
    if (max_abs_diff > 1e-4) {
      std::fprintf(stderr,
          "calib_perception: FAILED -- sim cam %d is not static/deterministic "
          "across frames (diff %.9f m > 1e-4 m); a scene object is moving.\n",
          sc, max_abs_diff);
      return 1;
    }
  }

  // Diagnostic anchor pixel for test_camera_model.cpp's restored measured-
  // anchor subtest: front camera (sim index 0), bottom row, center column.
  // int(cx+0.5) matches test_safety_runtime.cpp's own center-pixel
  // convention (paintNearBlock) for consistency across this repo's tests.
  {
    const int uc = static_cast<int>(params.cx_px + 0.5);
    const int v_bottom = static_cast<int>(kH) - 1;
    const float anchor_depth =
        by_sim_cam[0][0]->depth[static_cast<std::size_t>(v_bottom) * kW + static_cast<std::size_t>(uc)];
    std::fprintf(stderr,
        "calib_perception: ANCHOR (front cam, u=%d, v=%d, frame 0) raw depth "
        "= %.9f m -- for test_camera_model.cpp's restored measured-anchor "
        "subtest.\n",
        uc, v_bottom, static_cast<double>(anchor_depth));
  }

  // Report two distinct gaps: ray directions at the principal row, and ground-hit bearings
  // from the body origin. Only the latter includes mount translation at finite range.
  // With camera tilt, the horizon does not coincide with the principal row.
  {
    // Unwrap intervals about known boresights so crossing 0° does not introduce a spurious gap.
    struct Cov { const char* name; double center_deg, lo_deg, hi_deg; int lo_col, hi_col; };
    static constexpr double kBoresightDeg[kNumCams] = {0.0, 180.0, 90.0, 270.0};  // CamId order: front,back,left,right
    std::array<Cov, kNumCams> cov{};
    for (int c = 0; c < kNumCams; ++c) {
      const CamId id = static_cast<CamId>(c);
      const double center = kBoresightDeg[static_cast<std::size_t>(c)];
      // Cross-check the assumed boresight against the production on-axis
      // ray (u = cx) rather than trusting the table blindly.
      const omninav::Vec2 d_c = camera.groundRayDirBody(id, params.cx_px);
      const double measured_center = std::atan2(d_c.y, d_c.x) * 180.0 / M_PI;
      const double center_err = omninav::wrapToPi((measured_center - center) * M_PI / 180.0) * 180.0 / M_PI;
      if (std::fabs(center_err) > 1e-6) {
        std::fprintf(stderr,
            "calib_perception: WEDGE %s boresight mismatch: assumed %.4f, "
            "measured %.4f (err %.6f deg)\n",
            camName(id), center, measured_center, center_err);
      }
      const omninav::Vec2 d_lo = camera.groundRayDirBody(id, 0.0);
      const omninav::Vec2 d_hi = camera.groundRayDirBody(id, static_cast<double>(kW) - 1.0);
      const double delta_lo = omninav::wrapToPi(
          (std::atan2(d_lo.y, d_lo.x) * 180.0 / M_PI - center) * M_PI / 180.0) * 180.0 / M_PI;
      const double delta_hi = omninav::wrapToPi(
          (std::atan2(d_hi.y, d_hi.x) * 180.0 / M_PI - center) * M_PI / 180.0) * 180.0 / M_PI;
      const double lo = center + std::min(delta_lo, delta_hi);
      const double hi = center + std::max(delta_lo, delta_hi);
      const int lo_col = (delta_lo <= delta_hi) ? 0 : static_cast<int>(kW) - 1;
      const int hi_col = (delta_lo <= delta_hi) ? static_cast<int>(kW) - 1 : 0;
      cov[static_cast<std::size_t>(c)] = {camName(id), center, lo, hi, lo_col, hi_col};
      std::fprintf(stderr,
          "calib_perception: WEDGE %s ground-bearing coverage [%.4f, %.4f] deg "
          "(center %.4f, width %.4f deg) -- translation-FREE, PRINCIPAL ROW "
          "ONLY (v=cy; the fov_overlay drawing convention), NOT a coverage-gap "
          "or asymptote number -- see (A)/(B) in the comment above\n",
          camName(id), lo, hi, center, hi - lo);
    }
    // Sort by the UNWRAPPED center (0/90/180/270) -- monotonic by
    // construction, no further wraparound handling needed for the sort
    // itself; only the final wraparound (last camera's hi to the first
    // camera's lo + 360) closes the loop.
    std::array<int, kNumCams> order = {0, 1, 2, 3};
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      return cov[static_cast<std::size_t>(a)].center_deg < cov[static_cast<std::size_t>(b)].center_deg;
    });

    // Back-project at depths 0 and 1 to recover the ray origin and direction in the body frame.
    struct RB { double range_m, bearing_deg; bool ok; };
    const auto rangeBearing = [&](CamId cam, double u, double v) -> RB {
      const Vec3 p0 = camera.camToBody(camera.backprojectZDepth(u, v, 0.0), cam);
      const Vec3 p1 = camera.camToBody(camera.backprojectZDepth(u, v, 1.0), cam);
      const double Kz = p1.z - p0.z;
      if (std::fabs(Kz) < 1e-15) return RB{0.0, 0.0, false};
      const double d = (floor_body_z - p0.z) / Kz;
      if (!(d > 0.0)) return RB{0.0, 0.0, false};
      const double x = p0.x + d * (p1.x - p0.x);
      const double y = p0.y + d * (p1.y - p0.y);
      return RB{std::hypot(x, y), std::atan2(y, x) * 180.0 / M_PI, true};
    };
    // Row where the ray through column u runs exactly horizontal (Kz=0,
    // range -> infinity): Kz is affine in v (camToBody is affine, and
    // backprojectZDepth's row term is linear in v), so two probes at v=0/1
    // pin it exactly -- no assumption that this row is column-independent.
    const auto vHorizon = [&](CamId cam, double u) {
      const double kz0 = camera.camToBody(camera.backprojectZDepth(u, 0.0, 1.0), cam).z -
                         camera.camToBody(camera.backprojectZDepth(u, 0.0, 0.0), cam).z;
      const double kz1 = camera.camToBody(camera.backprojectZDepth(u, 1.0, 1.0), cam).z -
                         camera.camToBody(camera.backprojectZDepth(u, 1.0, 0.0), cam).z;
      return -kz0 / (kz1 - kz0);
    };
    const double v_bottom = static_cast<double>(kH) - 1.0;
    // Bisect v in (vHorizon(cam,u), v_bottom] for range(v) == target_m
    // (within 1e-4 m). Monotonicity (range strictly decreasing as v
    // increases toward the bottom row) is checked live below, per diagonal,
    // before any bisection result is trusted -- not assumed.
    const auto solveForRange = [&](CamId cam, double u, double target_m) -> RB {
      double lo = vHorizon(cam, u) + 1e-6, hi = v_bottom;
      const RB rb_hi = rangeBearing(cam, u, hi);
      if (!rb_hi.ok || target_m < rb_hi.range_m) return RB{0.0, 0.0, false};  // nearer than this column's physical near field
      for (int it = 0; it < 100; ++it) {
        const double mid = 0.5 * (lo + hi);
        const RB rb = rangeBearing(cam, u, mid);
        if (!rb.ok || rb.range_m > target_m) lo = mid; else hi = mid;
      }
      RB result = rangeBearing(cam, u, hi);
      if (!(std::fabs(result.range_m - target_m) < 1e-4)) result.ok = false;
      return result;
    };
    const auto unwrapDeg = [](double raw_deg, double center_deg) {
      return center_deg + omninav::wrapToPi((raw_deg - center_deg) * M_PI / 180.0) * 180.0 / M_PI;
    };

    static constexpr double kShellRangesM[] = {1.29, 2.0, 5.28, 13.1, 55.0};
    // Far-range probes used ONLY to self-verify the r -> infinity asymptote
    // (see the replaced block below) -- NOT part of the near/mid-field shell
    // table above, so that table's existing transcribed values in
    // tools/fit_perception.py are untouched by this fix.
    static constexpr double kAsymptoteProbeRangesM[] = {1e3, 1e6, 1e9};
    static constexpr int kNumAsymptoteProbes =
        static_cast<int>(sizeof(kAsymptoteProbeRangesM) / sizeof(kAsymptoteProbeRangesM[0]));
    std::fprintf(stderr,
        "calib_perception: WEDGE-RANGE per-diagonal coverage gap AS SEEN "
        "FROM THE BODY ORIGIN (translation-inclusive; (B) above) -- this is "
        "the quantity (A) alone understated:\n");
    for (int k = 0; k < kNumCams; ++k) {
      const int ia = order[static_cast<std::size_t>(k)];
      const int ib = order[static_cast<std::size_t>((k + 1) % kNumCams)];
      const Cov& a = cov[static_cast<std::size_t>(ia)];
      const Cov& b = cov[static_cast<std::size_t>(ib)];
      const CamId cam_a = static_cast<CamId>(ia);
      const CamId cam_b = static_cast<CamId>(ib);
      const bool wrap = (k == kNumCams - 1);
      const double u_a = static_cast<double>(a.hi_col);
      const double u_b = static_cast<double>(b.lo_col);

      // Live monotonicity check (range strictly decreasing as v increases)
      // for both edge columns -- the bisection above silently mis-converges
      // if this doesn't hold, so it is verified, not assumed.
      for (const auto& probe : {std::make_pair(cam_a, u_a), std::make_pair(cam_b, u_b)}) {
        const double r_bot = rangeBearing(probe.first, probe.second, v_bottom).range_m;
        const double r_mid = rangeBearing(probe.first, probe.second, 0.5 * (vHorizon(probe.first, probe.second) + v_bottom)).range_m;
        const double r_top = rangeBearing(probe.first, probe.second, vHorizon(probe.first, probe.second) + 1.0).range_m;
        if (!(r_bot < r_mid && r_mid < r_top)) {
          std::fprintf(stderr,
              "calib_perception: WEDGE-RANGE FAILED -- range(v) not monotonic "
              "for cam=%s u=%.1f (bottom=%.4f mid=%.4f near-horizon=%.4f); "
              "bisection below is unsound.\n",
              camName(probe.first), probe.second, r_bot, r_mid, r_top);
          return 1;
        }
      }

      // Near field: the two cameras' OWN bottom row (v=kH-1) -- not a
      // common target range (the two ranges naturally differ; mount
      // asymmetry -- front/back/left/right sit at different offsets).
      {
        const RB rb_a = rangeBearing(cam_a, u_a, v_bottom);
        const RB rb_b = rangeBearing(cam_b, u_b, v_bottom);
        const double bear_a = unwrapDeg(rb_a.bearing_deg, a.center_deg);
        double bear_b = unwrapDeg(rb_b.bearing_deg, b.center_deg);
        if (wrap) bear_b += 360.0;
        std::fprintf(stderr,
            "calib_perception: WEDGE-RANGE %s-%s near-field (bottom row): "
            "range=%.6f/%.6f m bearing=%.6f/%.6f deg gap=%.6f deg%s\n",
            a.name, b.name, rb_a.range_m, rb_b.range_m, bear_a, bear_b,
            bear_b - bear_a, (rb_a.ok && rb_b.ok) ? "" : " (SOLVE FAILED)");
      }

      for (double target : kShellRangesM) {
        const RB rb_a = solveForRange(cam_a, u_a, target);
        const RB rb_b = solveForRange(cam_b, u_b, target);
        const double bear_a = unwrapDeg(rb_a.bearing_deg, a.center_deg);
        double bear_b = unwrapDeg(rb_b.bearing_deg, b.center_deg);
        if (wrap) bear_b += 360.0;
        std::fprintf(stderr,
            "calib_perception: WEDGE-RANGE %s-%s range=%.4f m: "
            "bearing=%.6f/%.6f deg gap=%.6f deg%s\n",
            a.name, b.name, target, bear_a, bear_b, bear_b - bear_a,
            (rb_a.ok && rb_b.ok) ? "" : " (SOLVE FAILED)");
      }

      // Check the asymptote by comparing far-range ground bearings, not principal-row directions.
      {
        double gaps[kNumAsymptoteProbes];
        for (int pi = 0; pi < kNumAsymptoteProbes; ++pi) {
          const double target = kAsymptoteProbeRangesM[pi];
          const RB rb_a = solveForRange(cam_a, u_a, target);
          const RB rb_b = solveForRange(cam_b, u_b, target);
          const double bear_a = unwrapDeg(rb_a.bearing_deg, a.center_deg);
          double bear_b = unwrapDeg(rb_b.bearing_deg, b.center_deg);
          if (wrap) bear_b += 360.0;
          gaps[pi] = bear_b - bear_a;
          std::fprintf(stderr,
              "calib_perception: WEDGE-RANGE %s-%s range=%.6g m (asymptote "
              "probe): bearing=%.6f/%.6f deg gap=%.6f deg%s\n",
              a.name, b.name, target, bear_a, bear_b, gaps[pi],
              (rb_a.ok && rb_b.ok) ? "" : " (SOLVE FAILED)");
        }
        const double last = gaps[kNumAsymptoteProbes - 1];
        const double prev = gaps[kNumAsymptoteProbes - 2];
        const double convergence_diff_deg = std::fabs(last - prev);
        if (!(convergence_diff_deg < 1e-3)) {
          std::fprintf(stderr,
              "calib_perception: WEDGE-RANGE FAILED -- %s-%s asymptote did "
              "not converge (gap(%.0g m)=%.6f deg, gap(%.0g m)=%.6f deg, "
              "diff=%.6f deg >= 1e-3 deg); refusing to report an unverified "
              "asymptote.\n",
              a.name, b.name, kAsymptoteProbeRangesM[kNumAsymptoteProbes - 2],
              prev, kAsymptoteProbeRangesM[kNumAsymptoteProbes - 1], last,
              convergence_diff_deg);
          return 1;
        }
        std::fprintf(stderr,
            "calib_perception: WEDGE-RANGE %s-%s asymptote (r -> infinity, "
            "SELF-VERIFIED: last two far-range probes agree to %.6f deg < "
            "1e-3 deg): CONVERGED gap=%.6f deg\n",
            a.name, b.name, convergence_diff_deg, last);
      }
    }
  }

  // noHitDepthM sanity check (Params::depth_no_hit_m is authored, not
  // measured here -- just cross-checked live).
  {
    const double live = noHitDepthM(sim.model());
    std::fprintf(stderr,
        "calib_perception: noHitDepthM(model) = %.9f m vs Params::depth_no_hit_m "
        "= %.9f m (diff %.9f m)\n",
        live, params.depth_no_hit_m, std::fabs(live - params.depth_no_hit_m));
  }

  // --- core measurement: per (CamId, column) ground-return aggregation ---
  std::array<std::array<ColStat, kW>, kNumCams> stats{};

  // Residual histogram (|p_B.z - floor_body_z|, EVERY valid, non-no-hit
  // pixel, not just the ones near the accept/reject boundary): empirical
  // justification for kZMatchTolM, not a guess. Log-spaced buckets.
  constexpr int kNumBuckets = 22;
  constexpr double kBucketEdges[kNumBuckets] = {
      1e-4, 3e-4, 1e-3, 2e-3, 3e-3, 4e-3, 5e-3, 6e-3, 7e-3, 8e-3, 9e-3,
      1e-2, 1.1e-2, 1.2e-2, 1.4e-2, 1.6e-2, 2e-2, 3e-2, 5e-2, 1e-1, 1.0, 1e18};
  long hist[kNumBuckets] = {0};
  long total_valid_pixels = 0;

  for (int sc = 0; sc < kNumCams; ++sc) {
    const CamId cam_id = kSimCamToCamId[static_cast<std::size_t>(sc)];
    for (const Frame* f : by_sim_cam[static_cast<std::size_t>(sc)]) {
      for (std::size_t v = 0; v < kH; ++v) {
        for (std::size_t u = 0; u < kW; ++u) {
          const double d = static_cast<double>(f->depth[v * kW + u]);
          if (!(d > 0.0 && d < params.depth_no_hit_m)) continue;  // no-hit/far-clip

          const Vec3 p_C = camera.backprojectZDepth(static_cast<double>(u), static_cast<double>(v), d);
          const Vec3 p_B = camera.camToBody(p_C, cam_id);
          const double z_resid = std::fabs(p_B.z - floor_body_z);

          ++total_valid_pixels;
          int bi = 0;
          while (bi < kNumBuckets - 1 && z_resid > kBucketEdges[bi]) ++bi;
          ++hist[bi];

          if (z_resid > kZMatchTolM) continue;  // not a floor return

          const double range = std::hypot(p_B.x, p_B.y);
          ColStat& s = stats[static_cast<std::size_t>(cam_id)][u];
          s.near_range_m = std::min(s.near_range_m, range);
          s.far_range_m = std::max(s.far_range_m, range);
          s.min_z_body_m = std::min(s.min_z_body_m, p_B.z);
          s.max_z_body_m = std::max(s.max_z_body_m, p_B.z);
          ++s.n_ground;
        }
      }
    }
  }

  std::fprintf(stderr,
      "calib_perception: ground-classification residual histogram "
      "(|p_B.z - floor_body_z|, n=%ld valid pixels, tolerance=%.4f m):\n",
      total_valid_pixels, kZMatchTolM);
  for (int b = 0; b < kNumBuckets; ++b)
    std::fprintf(stderr, "  <= %.6g m: %ld\n", kBucketEdges[b], hist[b]);

  long empty_cols = 0;
  for (int c = 0; c < kNumCams; ++c)
    for (std::size_t u = 0; u < kW; ++u)
      if (stats[static_cast<std::size_t>(c)][u].n_ground == 0) ++empty_cols;
  std::fprintf(stderr,
      "calib_perception: %ld / %zu (camera, column) cells have ZERO ground "
      "returns (see CSV rows with n_ground=0; excluded from blind-radius "
      "stats downstream, not silently folded in)\n",
      empty_cols, static_cast<std::size_t>(kNumCams) * kW);

  std::printf("cam,col,n_ground,near_range_m,far_range_m,min_z_body_m,max_z_body_m\n");
  for (int c = 0; c < kNumCams; ++c) {
    const CamId id = static_cast<CamId>(c);
    for (std::size_t u = 0; u < kW; ++u) {
      const ColStat& s = stats[static_cast<std::size_t>(c)][u];
      if (s.n_ground == 0) {
        std::printf("%s,%zu,0,nan,nan,nan,nan\n", camName(id), u);
      } else {
        std::printf("%s,%zu,%ld,%.6f,%.6f,%.6f,%.6f\n", camName(id), u, s.n_ground,
                    s.near_range_m, s.far_range_m, s.min_z_body_m, s.max_z_body_m);
      }
    }
  }

  return 0;
}
