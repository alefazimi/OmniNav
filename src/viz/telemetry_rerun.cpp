// The Rerun-backed Telemetry sink + the makeTelemetry() factory. The
// ONLY translation unit that includes rerun.hpp -- header confinement, the
// osqp.h pattern. Entity schema and decimation policy are documented on the
// hooks in viz/telemetry.h; geometry comes from the pure builders
// (viz/depth_view.h, viz/cbf_view.h) so everything below is a thin adapter.

#include "viz/telemetry.h"

#include "viz/cbf_view.h"
#include "viz/depth_view.h"

#include <rerun.hpp>

#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>

namespace omninav {

namespace {

// Flip world y only at the Rerun 2D display boundary.
inline std::pair<float, float> worldToView2D(const Vec2& p) {
  return {static_cast<float>(p.x), static_cast<float>(-p.y)};
}

inline std::vector<rerun::Position2D> toViewPoints2D(
    const std::vector<Vec2>& pts_world) {
  std::vector<rerun::Position2D> out;
  out.reserve(pts_world.size());
  for (const Vec2& p : pts_world) {
    const auto [vx, vy] = worldToView2D(p);
    out.emplace_back(vx, vy);
  }
  return out;
}

// Decimation gate: advance the counter, return true to SKIP this call.
inline bool decimateSkip(int& counter, int every_n) {
  return (++counter % every_n) != 0;
}

class RerunTelemetry final : public Telemetry {
 public:
  RerunTelemetry(std::shared_ptr<rerun::RecordingStream> rr,
                 const Params& params)
      : rr_(std::move(rr)),
        params_(params),
        view_spec_(makeDepthViewSpec(params)) {}

  void setTickTime(TimeNs t_ns) override {
    rr_->set_time_duration_nanos("sim_time", t_ns);
  }

  void logState(const Pose2& pose_w, const Twist2& vel_w) override {
    // Decimated: the viewer doesn't need 200 Hz pose, and at full rate these
    // five streams dominate the .rrd. Safety transients live in logControl's
    // full-rate pair, not here.
    if (decimateSkip(state_count_, params_.scalar_log_every_n_ticks)) return;
    rr_->log("robot/position",
             rerun::Points3D({{static_cast<float>(pose_w.x_m),
                               static_cast<float>(pose_w.y_m), 0.0f}}));
    rr_->log("robot/yaw_rad", rerun::archetypes::Scalars(pose_w.yaw_rad));
    rr_->log("robot/velocity_x", rerun::archetypes::Scalars(vel_w.vx));
    rr_->log("robot/velocity_y", rerun::archetypes::Scalars(vel_w.vy));
    rr_->log("robot/angular_velocity", rerun::archetypes::Scalars(vel_w.w));
  }

  void logControl(const Twist2& u_des_body, const Twist2& u_safe_body,
                  double h_min_m, double intervention_mps, int mode) override {
    // Safety-critical scalars EVERY tick: an h_min dip or a FROZEN episode
    // can last 1-2 ticks (< 10 ms) -- shorter than the decimation window --
    // and hiding the exact event we must prove we handle is not acceptable.
    // One f64 each at 200 Hz is noise next to the image streams.
    rr_->log("control/h_min_m", rerun::archetypes::Scalars(h_min_m));
    rr_->log("control/intervention_mps",
             rerun::archetypes::Scalars(intervention_mps));
    // mode is discrete -> log on change (every transition captured exactly;
    // the viewer step-holds between samples). -1 sentinel logs the first tick.
    if (mode != last_logged_mode_) {
      rr_->log("control/mode",
               rerun::archetypes::Scalars(static_cast<double>(mode)));
      last_logged_mode_ = mode;
    }
    if (decimateSkip(control_count_, params_.scalar_log_every_n_ticks)) return;
    rr_->log("control/u_des/vx", rerun::archetypes::Scalars(u_des_body.vx));
    rr_->log("control/u_des/vy", rerun::archetypes::Scalars(u_des_body.vy));
    rr_->log("control/u_des/w", rerun::archetypes::Scalars(u_des_body.w));
    rr_->log("control/u_safe/vx", rerun::archetypes::Scalars(u_safe_body.vx));
    rr_->log("control/u_safe/vy", rerun::archetypes::Scalars(u_safe_body.vy));
    rr_->log("control/u_safe/w", rerun::archetypes::Scalars(u_safe_body.w));
  }

  void logQpDiag(double solve_us, double slack_mps, int active,
                 double max_dual_abs, std::uint64_t failures,
                 std::uint64_t skipped_degenerate) override {
    if (decimateSkip(qp_count_, params_.scalar_log_every_n_ticks)) return;
    rr_->log("diag/qp/solve_us", rerun::archetypes::Scalars(solve_us));
    rr_->log("diag/qp/slack_mps", rerun::archetypes::Scalars(slack_mps));
    rr_->log("diag/qp/active_constraints",
             rerun::archetypes::Scalars(static_cast<double>(active)));
    rr_->log("diag/qp/max_dual_abs",
             rerun::archetypes::Scalars(max_dual_abs));
    rr_->log("diag/qp/failures",
             rerun::archetypes::Scalars(static_cast<double>(failures)));
    rr_->log("diag/qp/skipped_degenerate",
             rerun::archetypes::Scalars(static_cast<double>(skipped_degenerate)));
  }

  void logCbfView(const CbfVizData& d, TimeNs t_ns) override {
    if (!d.valid) return;  // frozen/no-solve tick: leave the panel un-updated
    if (decimateSkip(cbf_view_count_, params_.cbf_view_log_every_n_ticks)) {
      return;
    }
    const CbfView v = buildCbfView(d);
    // Velocity-space panel (BODY frame). logWorldStrips2D negates y, which
    // on Rerun's y-down 2D view yields the standard math-plot orientation:
    // +v_x (forward) = screen-right, +v_y (body-left) = screen-up. Colors
    // 0xRRGGBBAA.
    logWorldStrips2D("cbf/vel/axes", v.axes, 0x55555580u, t_ns);
    logWorldStrips2D("cbf/vel/cost_rings", v.cost_rings, 0x888888A0u, t_ns);
    logWorldStrips2D("cbf/vel/octagon", v.octagon, 0x4363D8C8u, t_ns);
    logWorldStrips2D("cbf/vel/constraints_inactive", v.constraints_inactive,
                     0x9999994Du, t_ns);
    logWorldStrips2D("cbf/vel/constraints_active", v.constraints_active,
                     0xE6194BFFu, t_ns);
    logWorldStrips2D("cbf/vel/intervention", v.intervention, 0xF58231FFu, t_ns);
    logViewPoints("cbf/vel/u_des", v.u_des, 0xFFFFFFFFu, 0.018f, t_ns);
    logViewPoints("cbf/vel/u_safe", v.u_safe, 0x3CB44BFFu, 0.018f, t_ns);
    // World overlay (WORLD frame) -- drawn over the occupancy map.
    logWorldStrips2D("cbf/world/normals", v.world_normals, 0xE6194BC8u, t_ns);
    logWorldStrips2D("cbf/world/vel_des", v.world_vel_des, 0xCCCCCCC8u, t_ns);
    logWorldStrips2D("cbf/world/vel_safe", v.world_vel_safe, 0x3CB44BC8u, t_ns);
  }

  void logStatus(const Status& s) override {
    if (decimateSkip(status_count_, params_.status_log_every_n_ticks)) return;
    // Index-matched to FilterMode (control/safety_filter.h); viz depends on
    // core/ only, so the enum itself is not visible here -- keep in sync.
    static constexpr const char* kModeNames[] = {"passthrough", "nominal",
                                                 "limited", "FROZEN"};
    const char* mode =
        (s.mode >= 0 && s.mode < 4) ? kModeNames[s.mode] : "unknown";
    auto f = [](const char* fmt, auto... args) {
      char b[96];
      std::snprintf(b, sizeof b, fmt, args...);
      return std::string(b);
    };
    const std::string age =
        s.map_age_ms < 0.0 ? "no map yet" : f("%.0f ms", s.map_age_ms);
    const std::string qp =
        s.qp_solve_us < 0.0
            ? std::string("—")
            : f("%.0f µs, %d active, δ=%.3f m/s", s.qp_solve_us, s.qp_active,
                s.qp_slack_mps);

    std::string md = "| signal | value |\n|---|---|\n";
    const auto row = [&md](const char* name, const std::string& value) {
      md += "| ";
      md += name;
      md += " | ";
      md += value;
      md += " |\n";
    };
    row("mode", std::string("**") + mode + "**");
    row("h_min", f("%.3f m", s.h_min_m));
    row("intervention", f("%.2f m/s", s.intervention_mps));
    row("u_des (body)", f("%.2f, %.2f m/s; %.2f rad/s", s.u_des_body.vx,
                          s.u_des_body.vy, s.u_des_body.w));
    row("u_safe (body)", f("%.2f, %.2f m/s; %.2f rad/s", s.u_safe_body.vx,
                           s.u_safe_body.vy, s.u_safe_body.w));
    row("operator", s.have_command ? "live" : "no command yet");
    row("map points", f("%zu", s.map_points));
    row("map age", age);
    row("queue drops",
        f("%llu", static_cast<unsigned long long>(s.queue_drops)));
    row("frames dropped (no pose)",
        f("%llu", static_cast<unsigned long long>(s.frames_dropped_no_pose)));
    row("frames dropped (bad size)",
        f("%llu", static_cast<unsigned long long>(s.frames_dropped_bad_size)));
    row("qp", qp);

    rr_->log("status", rerun::TextDocument(md).with_media_type(
                           rerun::MediaType::markdown()));
  }

  void logTickTiming(double tick_us, double filter_us,
                     double period_ms) override {
    if (decimateSkip(tick_timing_count_, params_.scalar_log_every_n_ticks)) {
      return;
    }
    rr_->log("diag/latency/state_cb_us", rerun::archetypes::Scalars(tick_us));
    rr_->log("diag/latency/filter_us", rerun::archetypes::Scalars(filter_us));
    if (period_ms >= 0.0) {
      rr_->log("diag/rate/state_period_ms",
               rerun::archetypes::Scalars(period_ms));
    }
  }

  void logDepthCbTiming(double depth_cb_us) override {
    rr_->log("diag/latency/depth_cb_us",
             rerun::archetypes::Scalars(depth_cb_us));
  }

  void logWorkerTiming(double frame_ms, double perception_ms,
                       double integrate_ms, double log_image_ms) override {
    rr_->log("diag/latency/worker_frame_ms",
             rerun::archetypes::Scalars(frame_ms));
    rr_->log("diag/latency/perception_ms",
             rerun::archetypes::Scalars(perception_ms));
    rr_->log("diag/latency/integrate_ms",
             rerun::archetypes::Scalars(integrate_ms));
    rr_->log("diag/latency/log_image_ms",
             rerun::archetypes::Scalars(log_image_ms));
  }

  void logCpuCallback(double busy_frac, double process_cores) override {
    rr_->log("diag/cpu/callback_busy_frac",
             rerun::archetypes::Scalars(busy_frac));
    rr_->log("diag/cpu/process_cores",
             rerun::archetypes::Scalars(process_cores));
  }

  void logCpuWorker(double busy_frac) override {
    rr_->log("diag/cpu/worker_busy_frac",
             rerun::archetypes::Scalars(busy_frac));
  }

  void logQueueDrops(std::uint64_t total_drops) override {
    rr_->log("diag/rate/queue_drops",
             rerun::archetypes::Scalars(static_cast<double>(total_drops)));
  }

  void logFramesDroppedNoPose(std::uint64_t count) override {
    rr_->log("diag/perception/frames_dropped_no_pose",
             rerun::archetypes::Scalars(static_cast<double>(count)));
  }

  void logFramesDroppedBadSize(std::uint64_t count) override {
    rr_->log("diag/perception/frames_dropped_bad_size",
             rerun::archetypes::Scalars(static_cast<double>(count)));
  }

  void logDepthImage(CamId cam, const float* depth, std::size_t width,
                     std::size_t height, TimeNs t_ns) override {
    // Worker thread only -- images never log from the callback thread.
    if (!params_.log_all_cameras && cam != CamId::kFront) return;
    // Store uint16 mm; meter=1000 keeps viewer distances in metres.
    const std::size_t n = width * height;
    depth_mm_.resize(n);  // no-op after the first frame
    for (std::size_t i = 0; i < n; ++i) {
      depth_mm_[i] = depthToMillimetresU16(depth[i]);
    }
    rr_->set_time_duration_nanos("sim_time", t_ns);
    rr_->log(std::string("depth_camera/") + camName(cam),
             rerun::DepthImage(depth_mm_.data(),
                               {static_cast<uint32_t>(width),
                                static_cast<uint32_t>(height)})
                 .with_meter(1000.0f));
  }

  void logObstacleView(CamId cam, const float* depth, std::size_t width,
                       std::size_t height, TimeNs t_ns) override {
    if (!params_.log_obstacle_view) return;
    if (!params_.log_all_cameras && cam != CamId::kFront) return;
    obstacle_rgb_.resize(3 * width * height);  // no-op after the first frame
    obstacleViewRGB(depth, width, height, view_spec_, obstacle_rgb_.data());
    rr_->set_time_duration_nanos("sim_time", t_ns);
    rr_->log(std::string("obstacle_view/") + camName(cam),
             rerun::Image::from_rgb24(
                 rerun::borrow(obstacle_rgb_.data(), obstacle_rgb_.size()),
                 {static_cast<uint32_t>(width), static_cast<uint32_t>(height)}));
  }

  void logScanPts(const std::vector<Vec2>& pts_world, CamId cam,
                  TimeNs t_ns) override {
    if (!params_.log_all_cameras && cam != CamId::kFront) return;
    rr_->set_time_duration_nanos("sim_time", t_ns);
    rr_->log(std::string("perception/scan_pts/") + camName(cam),
             rerun::Points2D(toViewPoints2D(pts_world)));
  }

  void logMapSnapshot(const std::vector<Vec2>& pts_world,
                      std::size_t occupied_cells, TimeNs t_ns) override {
    rr_->set_time_duration_nanos("sim_time", t_ns);
    // Radius = half a cell so each occupied-cell point renders as a disc
    // that ~fills the cell it stands for (extract() returns cell CENTERS) --
    // otherwise the map reads as sparse dots. Tracks cell_m.
    const float cell_radius_m = static_cast<float>(params_.cell_m * 0.5);
    rr_->log("map/snapshot_pts",
             rerun::Points2D(toViewPoints2D(pts_world))
                 .with_radii(cell_radius_m));
    rr_->log("map/occupied_cells",
             rerun::archetypes::Scalars(static_cast<double>(occupied_cells)));
  }

  void logClearedCells(std::size_t count, TimeNs t_ns) override {
    rr_->set_time_duration_nanos("sim_time", t_ns);
    rr_->log("map/cleared_cells",
             rerun::archetypes::Scalars(static_cast<double>(count)));
  }

  void logWorldStrips2D(const char* entity_path,
                        const std::vector<std::vector<Vec2>>& strips_world,
                        std::uint32_t rgba, TimeNs t_ns) override {
    rr_->set_time_duration_nanos("sim_time", t_ns);
    std::vector<rerun::LineStrip2D> strips;
    strips.reserve(strips_world.size());
    for (const std::vector<Vec2>& s : strips_world) {
      std::vector<rerun::Vec2D> pts;
      pts.reserve(s.size());
      for (const Vec2& p : s) {
        const auto [vx, vy] = worldToView2D(p);
        pts.push_back({vx, vy});
      }
      strips.emplace_back(std::move(pts));
    }
    rr_->log(entity_path, rerun::LineStrips2D(std::move(strips))
                              .with_colors(rerun::Color(rgba)));
  }

 private:
  // vector<Vec2> -> Points2D in view coords (y negated), one color + radius.
  void logViewPoints(const char* entity_path, const std::vector<Vec2>& pts,
                     std::uint32_t rgba, float radius_m, TimeNs t_ns) {
    rr_->set_time_duration_nanos("sim_time", t_ns);
    rr_->log(entity_path, rerun::Points2D(toViewPoints2D(pts))
                              .with_colors(rerun::Color(rgba))
                              .with_radii(radius_m));
  }

  std::shared_ptr<rerun::RecordingStream> rr_;
  const Params& params_;
  const DepthViewSpec view_spec_;
  int state_count_{0};        // decimation counters (callback thread only)
  int control_count_{0};
  int status_count_{0};
  int tick_timing_count_{0};
  int cbf_view_count_{0};
  int qp_count_{0};           // independent counter -- may run out of phase
                              // with control_count_ when the QP activates
                              // mid-run; fine for health series
  int last_logged_mode_{-1};  // control/mode on-change edge; -1 logs tick 1
  std::vector<std::uint8_t> obstacle_rgb_;  // scratch, worker thread only
  std::vector<std::uint16_t> depth_mm_;     // scratch, worker thread only
};

}  // namespace

std::unique_ptr<Telemetry> makeTelemetry(const TelemetryConfig& cfg,
                                         const Params& params) {
  // An empty path means "no file sink" -- only meaningful with a live
  // stream to send the data somewhere (the --rerun-view mode).
  if (cfg.path.empty() && !cfg.live) {
    throw std::invalid_argument(
        "TelemetryConfig: a file path is required unless live is set");
  }
  // Parent directory first: RecordingStream::save() will not create it, and
  // the default path lives under logs/ (gitignored) which a fresh clone
  // lacks. Failures below THROW (rerun's own error type) -- the caller's
  // fail-loud contract, same as a malformed params.yaml.
  if (!cfg.path.empty()) {
    const std::filesystem::path out(cfg.path);
    if (out.has_parent_path()) {
      std::filesystem::create_directories(out.parent_path());
    }
  }
  auto rr = std::make_shared<rerun::RecordingStream>(cfg.app_id);
  if (cfg.live) {
    // Spawn or reuse the pinned viewer on the default gRPC port.
    rerun::SpawnOptions sp;
    sp.hide_welcome_screen = true;
    const std::string viewer = cfg.viewer_path;
    if (!viewer.empty()) sp.executable_path = viewer;
    rerun::spawn(sp).throw_on_failure();
    if (cfg.path.empty()) {
      // View-only (run.sh's plain-teleop default): stream to the viewer,
      // write nothing -- zero disk growth, zero ResourceGuard interaction.
      rr->set_sinks(rerun::GrpcSink{}).throw_on_failure();
    } else {
      // Recording modes: the file is the ground truth; the gRPC sink
      // additionally streams to the viewer just spawned/reused.
      rr->set_sinks(rerun::GrpcSink{}, rerun::FileSink{cfg.path})
          .throw_on_failure();
    }
  } else {
    rr->save(cfg.path).throw_on_failure();
  }
  // Store static display parameters so replay can reconstruct omitted obstacle images.
  {
    const DepthViewSpec vs = makeDepthViewSpec(params);
    auto logv = [&](const char* k, double v) {
      rr->log_static(std::string("meta/depth_view_spec/") + k,
                     rerun::archetypes::Scalars(v));
    };
    logv("fx_px", vs.fx_px);
    logv("cy_px", vs.cy_px);
    logv("cam_z_body_m", vs.cam_z_body_m);
    logv("tilt_sin", vs.tilt_sin);
    logv("tilt_cos", vs.tilt_cos);
    logv("z_band_min_body_m", vs.z_band_min_body_m);
    logv("z_band_max_body_m", vs.z_band_max_body_m);
    logv("depth_no_hit_m", vs.depth_no_hit_m);
    logv("color_far_m", vs.color_far_m);
  }
  return std::make_unique<RerunTelemetry>(std::move(rr), params);
}

} // namespace omninav
