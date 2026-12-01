#pragma once

// Optional sink; hooks default to no-ops. Keep entity paths stable for replay and blueprints.
// Callbacks log control; the perception worker stamps its own image/map timeline. Log the map
// before worker timing/CPU so they inherit its timestamp. The GUI supplies measured steering.
// Rerun flips world y only for 2D display; 3D positions remain in world coordinates.

#include "core/cbf_view_data.h"
#include "core/tracking_data.h"
#include "core/params.h"
#include "core/types.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace omninav {

class Telemetry {
 public:
  virtual ~Telemetry() = default;

  // Set the rerun timeline to the tick's time base (message-header clock,
  // ns). Callback thread; call before the per-tick scalar hooks.
  virtual void setTickTime(TimeNs t_ns) { (void)t_ns; }

  // robot/{position, yaw_rad, velocity_*}: pose + world twist, decimated to
  // the scalar cadence. Callback thread.
  virtual void logState(const Pose2& pose_w, const Twist2& vel_w) {
    (void)pose_w;
    (void)vel_w;
  }

  // control/{h_min_m, intervention_mps} EVERY tick and control/mode on
  // change (safety transients must not fall between decimation samples);
  // control/{u_des, u_safe}/* decimated. Twists BODY frame. Callback thread.
  virtual void logControl(const Twist2& u_des_body, const Twist2& u_safe_body,
                          double h_min_m, double intervention_mps, int mode) {
    (void)u_des_body;
    (void)u_safe_body;
    (void)h_min_m;
    (void)intervention_mps;
    (void)mode;
  }

  // diag/qp/{solve_us, slack_mps, active_constraints, max_dual_abs,
  // failures, skipped_degenerate}: CBF-QP solver health, decimated. Callback
  // thread; call only on ticks where a QP actually ran (qp_solve_us >= 0).
  virtual void logQpDiag(double solve_us, double slack_mps, int active,
                         double max_dual_abs, std::uint64_t failures,
                         std::uint64_t skipped_degenerate) {
    (void)solve_us;
    (void)slack_mps;
    (void)active;
    (void)max_dual_abs;
    (void)failures;
    (void)skipped_degenerate;
  }

  // cbf/vel/* (BODY velocity-space panel) + cbf/world/* (world overlay): the
  // QP visualization built by viz/cbf_view.h from a filter snapshot
  // (SafetyFilter::lastVizData()). No-op when d.valid is false; decimated by
  // cbf_view_log_every_n_ticks. Callback thread.
  virtual void logCbfView(const CbfVizData& d, TimeNs t_ns) {
    (void)d;
    (void)t_ns;
  }

  // Actual command handed to firmware after execution gating, NOT measured
  // velocity. Produced at the publish seam; explicit stamp avoids timeline order.
  struct Flow {
    TimeNs t_ns{-1};
    bool navigation{false}, gate_stopped{false};
    TrackingDiagnostics tracking{};
    Twist2 executed_body{};
  };
  virtual void logFlow(const Flow& f) { (void)f; }

  // status: ONE live markdown table of current values (~5 Hz) -- the human
  // summary panel; the scalar series above stay the machine-readable record.
  struct Status {
    int mode{0};                 // FilterMode as int (names mapped in the sink)
    double h_min_m{0.0};         // smallest barrier value this tick [m]
    double intervention_mps{0.0};
    Twist2 u_des_body{};         // [m/s, m/s, rad/s], BODY frame
    Twist2 u_safe_body{};        // [m/s, m/s, rad/s], BODY frame
    Twist2 u_raw_body{};         // nominal/source command BEFORE input shaping
    bool have_command{false};
    std::size_t map_points{0};   // snapshot points within snapshot_radius
    double map_age_ms{-1.0};     // tick time - snapshot built_at_ns; < 0 = no map
    std::uint64_t queue_drops{0};
    std::uint64_t frames_dropped_no_pose{0};
    std::uint64_t frames_dropped_bad_size{0};
    double qp_solve_us{-1.0};    // < 0 renders as "—" (filter is not the QP)
    double qp_slack_mps{0.0};
    int qp_active{0};
  };
  virtual void logStatus(const Status& s) { (void)s; }

  // diag/latency + diag/rate scalars (core/cpu_meter.h readings; the one
  // sanctioned wall-clock use). Callback thread, decimated; period < 0 on
  // the first tick is skipped by the sink.
  virtual void logTickTiming(double tick_us, double filter_us,
                             double period_ms) {
    (void)tick_us;
    (void)filter_us;
    (void)period_ms;
  }
  // diag/latency/depth_cb_us: onDepth's own cost, per event (includes the
  // inline perception cost in kInlineSync mode -- documented there).
  virtual void logDepthCbTiming(double depth_cb_us) { (void)depth_cb_us; }
  // diag/latency/worker_* : per-frame worker cost split. Worker thread.
  virtual void logWorkerTiming(double frame_ms, double perception_ms,
                               double integrate_ms, double log_image_ms) {
    (void)frame_ms;
    (void)perception_ms;
    (void)integrate_ms;
    (void)log_image_ms;
  }
  // diag/cpu/*: busy fraction of the sampled thread / process cores.
  virtual void logCpuCallback(double busy_frac, double process_cores) {
    (void)busy_frac;
    (void)process_cores;
  }
  virtual void logCpuWorker(double busy_frac) { (void)busy_frac; }

  // diag/rate + diag/perception drop counters, logged on change from their
  // owning threads.
  virtual void logQueueDrops(std::uint64_t total_drops) { (void)total_drops; }
  virtual void logFramesDroppedNoPose(std::uint64_t count) { (void)count; }
  virtual void logFramesDroppedBadSize(std::uint64_t count) { (void)count; }

  // depth_camera/{front,back,left,right}: raw depth as uint16 mm
  // (meter=1000). Worker thread, per frame (~10 Hz per camera);
  // log_all_cameras=false trims to front-only.
  virtual void logDepthImage(CamId cam, const float* depth, std::size_t width,
                             std::size_t height, TimeNs t_ns) {
    (void)cam;
    (void)depth;
    (void)width;
    (void)height;
    (void)t_ns;
  }

  // obstacle_view/{front,back,left,right}: the masked, distance-colored
  // rendering of the same frame (viz/depth_view.h) -- "what perception will
  // treat as obstacle". Worker thread; gated by log_obstacle_view.
  virtual void logObstacleView(CamId cam, const float* depth,
                               std::size_t width, std::size_t height,
                               TimeNs t_ns) {
    (void)cam;
    (void)depth;
    (void)width;
    (void)height;
    (void)t_ns;
  }

  // perception/scan_pts/{front,back,left,right} (Points2D, WORLD [m]): one
  // frame's column-min obstacle scan. Worker thread.
  virtual void logScanPts(const std::vector<Vec2>& pts_world, CamId cam,
                          TimeNs t_ns) {
    (void)pts_world;
    (void)cam;
    (void)t_ns;
  }

  // map/snapshot_pts (Points2D, WORLD [m], cell-sized discs) +
  // map/occupied_cells (scalar): the extracted snapshot -- exactly what the
  // filter consumes. Worker thread, per frame.
  virtual void logMapSnapshot(const std::vector<Vec2>& pts_world,
                              std::size_t occupied_cells, TimeNs t_ns) {
    (void)pts_world;
    (void)occupied_cells;
    (void)t_ns;
  }

  // map/cleared_cells (scalar): cells freed by clearObserved this frame --
  // watch phantoms dissolve, confirm clearing isn't eroding real obstacles.
  virtual void logClearedCells(std::size_t count, TimeNs t_ns) {
    (void)count;
    (void)t_ns;
  }

  // Generic world-frame strip sink for VIZ OVERLAYS only (map/robot_marker,
  // perception/fov/*) -- geometry the app builds read-only from pose +
  // extrinsics and the pipeline never consumes. Color is packed 0xRRGGBBAA.
  // Worker thread.
  virtual void logWorldStrips2D(const char* entity_path,
                                const std::vector<std::vector<Vec2>>& strips_world,
                                std::uint32_t rgba, TimeNs t_ns) {
    (void)entity_path;
    (void)strips_world;
    (void)rgba;
    (void)t_ns;
  }

  // Actual physical steer-joint angles [rad], module order FL,FR,BL,BR, for
  // the console silhouette; called from the sim/main loop (main thread).
  virtual void logSteerAngles(const std::array<double, 4>& steer_rad) {
    (void)steer_rad;
  }
};

// Recording builds return an SDK sink; OFF builds return null.
struct TelemetryConfig {
  std::string path;         // .rrd output path; EMPTY = no file sink (then
                            // live must be set -- the view-only mode)
  bool live{false};         // spawn/reuse a viewer and stream to it (gRPC)
  std::string viewer_path;  // viewer executable for live spawn (the pinned
                            // .venv/bin/rerun); empty = search PATH for
                            // "rerun" (version drift risk -- callers should
                            // pass the pinned one)
  std::string app_id{"omninav"};  // must match the blueprint's --app-id
};
std::unique_ptr<Telemetry> makeTelemetry(const TelemetryConfig& cfg,
                                         const Params& params);

} // namespace omninav
