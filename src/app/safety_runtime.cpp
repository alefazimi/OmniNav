#include "app/safety_runtime.h"

#include "control/cbf_qp_filter.h"
#include "control/passthrough_filter.h"
#include "control/speed_limiter.h"
#include "core/log.h"
#include "perception/fov_overlay.h"

#include <stdexcept>
#include <string>
#include <utility>

namespace omninav {

namespace {

// The filter switch (design spec §1: "THE upgrade seam"): one binary,
// selected by config string, exactly like the ported pattern. Every arm is
// explicit; an unrecognized string throws rather than silently falling back
// to some default filter (a wrong-filter-by-typo is a safety bug, not a
// warning).
std::unique_ptr<SafetyFilter> makeFilter(const Params& p) {
  if (p.filter == "passthrough") return std::make_unique<PassthroughFilter>();
  if (p.filter == "limiter") return std::make_unique<SpeedLimiter>(p);
  if (p.filter == "cbf") return std::make_unique<CbfQpFilter>(p);
  throw std::invalid_argument("SafetyRuntime: unknown filter: " + p.filter);
}

// Depth frames arrive front/left/back/right; CamId swaps back and left.
constexpr CamId kSimCamToCamId[kNumCams] = {CamId::kFront, CamId::kLeft,
                                            CamId::kBack, CamId::kRight};

// CPU-meter cadence (cpu_meter.h): ~1 Hz on each thread -- every 200
// control ticks (5 ms each) and every 40 worker frames (~40 Hz aggregate
// over the staggered cameras). Constants, not Params: sampling cadence has
// no tuning story, unlike the log decimation knobs.
constexpr int kCpuSampleEveryNTicks = 200;
constexpr int kCpuSampleEveryNFrames = 40;

}  // namespace

SafetyRuntime::SafetyRuntime(Params params,
                                       std::function<void(const Twist&)> publish,
                                       PerceptionMode mode, Telemetry* telem)
    : params_(std::move(params)),
      camera_(params_.fx_px, params_.cx_px, params_.cy_px),
      depth_projector_(params_, camera_),
      grid_(params_),
      filter_(makeFilter(params_)),
      pose_history_(params_.pose_ring_capacity, params_.pose_extrapolation_max_ns),
      pipeline_(params_),
      publish_(std::move(publish)),
      telem_(telem),
      mode_(mode),
      frame_queue_(params_.frame_queue_capacity) {
  // Start the worker after every member it reads has been initialized.
  if (mode_ == PerceptionMode::kAsyncWorker) {
    worker_ = std::thread(&SafetyRuntime::runPerceptionWorker, this);
  }
  SWNAV_LOG_INFO(
      "collision avoidance constructed: filter={} grid_window={}m cell={}m "
      "queue_cap={} mode={}",
      params_.filter, params_.grid_window_m, params_.cell_m,
      params_.frame_queue_capacity,
      mode_ == PerceptionMode::kAsyncWorker ? "async_worker (worker started)"
                                            : "inline_sync (no worker)");
}

SafetyRuntime::~SafetyRuntime() {
  // Safe in inline mode: the queue is idle and the thread is not joinable.
  frame_queue_.requestStop();
  if (worker_.joinable()) worker_.join();
  SWNAV_LOG_INFO(
      "collision avoidance shutdown: {} (queue_drops={}, "
      "frames_dropped_no_pose={}, frames_dropped_bad_size={})",
      mode_ == PerceptionMode::kAsyncWorker ? "worker joined" : "no worker (inline)",
      frame_queue_.dropCount(), frames_dropped_no_pose_,
      frames_dropped_bad_size_);
}

// ---------------------------------------------------------------- onState

void SafetyRuntime::onState(const RobotState& s) {
  // Latency instrumentation. MEASUREMENT is unconditional (two vDSO
  // clock reads, ~25 ns each -- core/cpu_meter.h's stated noise floor
  // against the 5 ms budget) so control flow stays straight-line; LOGGING is
  // what's gated on telem_. Nothing measured here feeds back into control.
  StopwatchNs tick_sw;
  const TimeNs now = s.t_ns;
  const Pose2 pose_w{s.x_m, s.y_m, s.yaw_rad, now};
  pose_history_.push(pose_w);  // for onDepth's pose-at-image-time lookups

  // Cross-thread handoff #2: one atomic load. `snap` keeps the snapshot
  // alive for the rest of this tick (immutable once published, by contract).
  const std::shared_ptr<const ObstacleSnapshot> snap = snapshot_.load();

  // Input-side intent shaping (safety_filter.h's composition rule: degraded
  // modes and feel-shaping act on the input, never by post-scaling the
  // filter's output).
  StageContext ctx;
  ctx.now_ns = now;
  if (have_cmd_) {
    ctx.have_cmd = true;
    ctx.u_raw_body =
        Twist2{latest_cmd_.vx_mps, latest_cmd_.vy_mps, latest_cmd_.wz_radps};
    ctx.cmd_t_ns = latest_cmd_.t_ns;
  }
  ctx.map_live = snap && (now - snap->built_at_ns) <= params_.snapshot_stale_ns;
  // MC harness diagnostic: mirrors intent_shaper.cpp's own
  // degradedCap() condition exactly, so an external harness can measure
  // "fraction of ticks at degraded cap" without building its own shadow
  // staleness/perception logic (onState's snapshot_/map_live state is
  // otherwise fully private).
  last_degraded_ = params_.degraded_cap_enabled && !ctx.map_live;
  const ShapedIntent intent = pipeline_.shape(ctx);

  FilterInput in;
  in.u_des_body = intent.u_body;
  in.have_command = intent.fresh;  // false also when the deadman tripped
  in.state_w = pose_w;
  in.vel_w = Twist2{s.vx_mps, s.vy_mps, s.yaw_rate_radps};
  in.obstacles = snap.get();  // may be nullptr (no map yet); filters handle it
  in.v_cap_mps = intent.v_cap_mps;

  StopwatchNs filter_sw;
  const FilterOutput out = filter_->filter(in);
  const double filter_us = filter_sw.elapsedUs();

  // THE 200 Hz publish: every onState call publishes exactly once.
  publish_(Twist{out.u_body.vx, out.u_body.vy, out.u_body.w});

  // Telemetry -- AFTER the publish, so the sink can never delay the
  // command (the sink's own log calls are non-blocking batch appends, but
  // the ordering makes the property structural). telem_ == nullptr is
  // "telemetry off": one branch, nothing else.
  if (telem_) {
    telem_->setTickTime(now);
    telem_->logState(pose_w, in.vel_w);
    telem_->logControl(in.u_des_body, out.u_body, out.diag.h_min_m,
                       out.diag.intervention_mps,
                       static_cast<int>(out.diag.mode));
    if (out.diag.qp_solve_us >= 0.0) {  // < 0 = no QP ran (other filter arm)
      telem_->logQpDiag(out.diag.qp_solve_us, out.diag.slack_mps,
                        out.diag.active_constraints, out.diag.max_dual_abs,
                        out.diag.qp_failures, out.diag.skipped_degenerate);
    }
    if (const CbfVizData* vd = filter_->lastVizData()) {
      telem_->logCbfView(*vd, now);
    }

    Telemetry::Status st;
    st.mode = static_cast<int>(out.diag.mode);
    st.h_min_m = out.diag.h_min_m;
    st.intervention_mps = out.diag.intervention_mps;
    st.u_des_body = in.u_des_body;
    st.u_safe_body = out.u_body;
    st.u_raw_body = ctx.u_raw_body;
    st.have_command = in.have_command;
    st.map_points = snap ? snap->pts_world.size() : 0;
    st.map_age_ms =
        snap ? static_cast<double>(now - snap->built_at_ns) / 1e6 : -1.0;
    st.queue_drops = frame_queue_.dropCount();
    st.frames_dropped_no_pose = frames_dropped_no_pose_;
    st.frames_dropped_bad_size = frames_dropped_bad_size_;
    st.qp_solve_us = out.diag.qp_solve_us;
    st.qp_slack_mps = out.diag.slack_mps;
    st.qp_active = out.diag.active_constraints;
    telem_->logStatus(st);

    // Wall period between consecutive onState calls (< 0 on the first tick;
    // the sink skips it).
    const TimeNs wall = tick_sw.startNs();
    const double period_ms =
        last_tick_wall_ns_ >= 0
            ? static_cast<double>(wall - last_tick_wall_ns_) / 1e6
            : -1.0;
    last_tick_wall_ns_ = wall;
    telem_->logTickTiming(tick_sw.elapsedUs(), filter_us, period_ms);

    // Queue drops, on change (the drop counter increments on THIS thread's
    // push side, so the edge detector is single-threaded).
    const std::uint64_t drops = frame_queue_.dropCount();
    if (drops != last_logged_queue_drops_) {
      telem_->logQueueDrops(drops);
      last_logged_queue_drops_ = drops;
    }

    if (++cpu_tick_count_ >= kCpuSampleEveryNTicks) {
      cpu_tick_count_ = 0;
      const double busy = cb_cpu_meter_.sample();
      const double cores = process_cpu_meter_.sample();
      if (busy >= 0.0) telem_->logCpuCallback(busy, cores);
    }
  }
}

// ---------------------------------------------------------------- onCommand

void SafetyRuntime::onCommand(const OperatorCmd& c) {
  // Store only -- the next onState call shapes it (deadman/staleness is
  // evaluated against THAT tick's time, not this callback's).
  latest_cmd_ = c;
  have_cmd_ = true;
}

// ---------------------------------------------------------------- onDepth

void SafetyRuntime::onDepth(const DepthFrame& f) {
  // Per-event cost of this callback, dropped-frame exits included. In
  // kInlineSync mode the measurement deliberately INCLUDES integrateDepthCapture()'s
  // inline perception cost -- that serialization onto the callback thread is
  // exactly the mode tradeoff the class comment documents, made visible.
  StopwatchNs cb_sw;
  // Reject bad buffers and mismatched intrinsics before reading pixels.
  const bool bad_cam = f.cam < 0 || f.cam >= kNumCams;
  const bool bad_size =
      !bad_cam &&
      (f.depth_m == nullptr || f.width < 0 || f.height < 0 ||
       static_cast<std::size_t>(f.width) != params_.img_width_px ||
       static_cast<std::size_t>(f.height) != params_.img_height_px);
  if (bad_cam || bad_size) {
    ++frames_dropped_bad_size_;
    if (telem_) {  // every increment is a change: log directly
      telem_->logFramesDroppedBadSize(frames_dropped_bad_size_);
      telem_->logDepthCbTiming(cb_sw.elapsedUs());
    }
    return;
  }

  // Pose-at-image-time lookup happens HERE, on the callback thread, where
  // the pose ring is single-threaded (io.h's callback contract) -- no pixel
  // is touched off this thread's budget.
  const std::optional<Pose2> pose = pose_history_.at(f.t_ns);
  if (!pose) {
    ++frames_dropped_no_pose_;  // startup edge or a lookup miss: drop+count
    if (telem_) {
      telem_->logFramesDroppedNoPose(frames_dropped_no_pose_);
      telem_->logDepthCbTiming(cb_sw.elapsedUs());
    }
    return;
  }

  QueuedFrame item;
  item.cam_id = kSimCamToCamId[f.cam];
  item.width = static_cast<std::size_t>(f.width);
  item.height = static_cast<std::size_t>(f.height);
  // COPY the pixels now: io.h's contract is that f.depth_m is valid only
  // during this callback (true in BOTH modes -- kInlineSync's integrateDepthCapture()
  // call below happens before this function returns, but the copy is made
  // unconditionally, before the branch, so this guarantee never depends on
  // which mode is active).
  item.depth.assign(f.depth_m, f.depth_m + item.width * item.height);
  item.t_ns = f.t_ns;
  item.pose_at_image = *pose;

  if (mode_ == PerceptionMode::kAsyncWorker) {
    frame_queue_.push(std::move(item));
  } else {
    // kInlineSync: no worker, no queue -- run the SAME per-frame processing
    // right here, synchronously, on this callback thread. io.h's
    // single-callback-thread contract (onState/onDepth/onCommand all one
    // thread, in order) is exactly what makes this safe: nothing else can
    // be touching grid_/snapshot_ concurrently, in either mode.
    integrateDepthCapture(item);
  }
  if (telem_) telem_->logDepthCbTiming(cb_sw.elapsedUs());
}

// ---------------------------------------------------------------- worker

void SafetyRuntime::runPerceptionWorker() {
  while (std::optional<QueuedFrame> item = frame_queue_.pop()) {
    integrateDepthCapture(*item);
  }
}

// ------------------------------------------------------------ integrateDepthCapture

void SafetyRuntime::integrateDepthCapture(const QueuedFrame& item) {
  try {
    StopwatchNs frame_sw;  // whole-frame + per-module split (worker role)
    FreeProfile free;
    StopwatchNs section_sw;
    const Scan scan = depth_projector_.process(
        item.cam_id, item.depth.data(), item.width, item.height,
        item.t_ns, item.pose_at_image, &free);
    const double perception_ms = section_sw.elapsedMs();

    const Vec2 robot_w{item.pose_at_image.x_m, item.pose_at_image.y_m};
    section_sw.restart();
    grid_.recenter(robot_w);
    grid_.integrate(scan);
    // clearObserved AFTER integrate (a re-confirmed obstacle nets +1, then
    // is held by the saw-past gate) and BEFORE decay. Telemetry keeps the
    // freed count: map/cleared_cells is how phantom dissolution stays observable.
    const std::size_t cleared = grid_.clearObserved(free);
    grid_.decay(scan.t_ns, robot_w);  // time base = message timestamps

    // Publish the immutable map before telemetry so logging cannot delay this handoff.
    std::shared_ptr<const ObstacleSnapshot> snap =
        grid_.extract(item.pose_at_image, params_.snapshot_radius_m);
    snapshot_.store(snap);  // keep a local share for the logging below
    const double integrate_ms = section_sw.elapsedMs();

    if (telem_) {
      section_sw.restart();
      telem_->logDepthImage(item.cam_id, item.depth.data(), item.width,
                            item.height, item.t_ns);
      telem_->logObstacleView(item.cam_id, item.depth.data(), item.width,
                              item.height, item.t_ns);
      telem_->logScanPts(scan.pts_world, item.cam_id, item.t_ns);
      telem_->logMapSnapshot(snap->pts_world, grid_.occupiedCount(),
                             item.t_ns);
      telem_->logClearedCells(cleared, item.t_ns);
      // Viz overlays the pipeline never consumes (perception/fov_overlay.h):
      // the oriented footprint + heading spoke, and each camera's FOV wedge
      // at the snapshot radius. Iterating CamId VALUES here (0..3), not sim
      // camera indices -- no order trap: each camera is drawn once and the
      // entity path is keyed by camName().
      telem_->logWorldStrips2D(
          "map/robot_marker",
          robotMarkerStrips(item.pose_at_image, params_.robot_half_x_m,
                            params_.robot_half_y_m),
          0xFFFFFFC8u, item.t_ns);
      for (int c = 0; c < kNumCams; ++c) {
        const CamId cam = static_cast<CamId>(c);
        if (!params_.log_all_cameras && cam != CamId::kFront) continue;
        telem_->logWorldStrips2D(
            (std::string("perception/fov/") + camName(cam)).c_str(),
            {cameraFovWedge(item.pose_at_image, camera_, cam,
                            static_cast<double>(params_.img_width_px),
                            params_.snapshot_radius_m, 16)},
            0x4363D840u, item.t_ns);
      }
      const double log_image_ms = section_sw.elapsedMs();
      telem_->logWorkerTiming(frame_sw.elapsedMs(), perception_ms,
                              integrate_ms, log_image_ms);
      if (++cpu_frame_count_ >= kCpuSampleEveryNFrames) {
        cpu_frame_count_ = 0;
        const double busy = worker_cpu_meter_.sample();
        if (busy >= 0.0) telem_->logCpuWorker(busy);
      }
    }
  } catch (const std::exception& e) {
    // Drop a bad frame without terminating the worker or unwinding the caller.
    SWNAV_LOG_ERROR(
        "perception: frame processing threw (continuing, map frozen): {}",
        e.what());
  }
}

}  // namespace omninav
