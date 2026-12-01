#pragma once

// State, command and depth callbacks run in order on one thread; onState publishes at 200 Hz.
// Async mode copies borrowed pixels to a worker and returns immutable map snapshots.
// Inline mode processes frames on the callback thread: deterministic replay, but slow
// frames can delay control. Neither mode uses wall time for control decisions.

#include "control/intent_shaper.h"
#include "control/safety_filter.h"
#include "core/atomic_shared_ptr.h"
#include "core/cpu_meter.h"
#include "core/frame_queue.h"
#include "core/messages.h"  // seam types: RobotState/DepthFrame/OperatorCmd/Twist
#include "core/params.h"
#include "core/pose_history.h"
#include "core/types.h"
#include "mapping/obstacle_snapshot.h"
#include "mapping/occupancy_grid.h"
#include "perception/camera_model.h"
#include "perception/depth_projector.h"
#include "viz/telemetry.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace omninav {

class SafetyRuntime {
 public:
  enum class PerceptionMode { kAsyncWorker, kInlineSync };

  // Publish once per onState, on the callback thread. A borrowed telemetry sink
  // must outlive the runtime and accept calls from both threads.
  SafetyRuntime(Params params, std::function<void(const Twist&)> publish,
                     PerceptionMode mode = PerceptionMode::kAsyncWorker,
                     Telemetry* telem = nullptr);
  ~SafetyRuntime();  // Stop the queue and join any worker.

  SafetyRuntime(const SafetyRuntime&) = delete;
  SafetyRuntime& operator=(const SafetyRuntime&) = delete;

  // Store the pose, shape intent, then publish the filtered twist.
  void onState(const RobotState& s);

  // Copy pixels with the pose at image time; drop invalid frames or missing poses.
  void onDepth(const DepthFrame& f);

  // Stores the latest operator command; the NEXT onState call shapes it
  // (staleness/deadman is evaluated there, against that tick's time).
  void onCommand(const OperatorCmd& c);

  // Whether the last tick applied the stale/missing-map cap; false before the first tick.
  bool lastTickDegraded() const { return last_degraded_; }

 private:
  // Owned row-major optical depth [m] and the body pose at image time.
  struct QueuedFrame {
    CamId cam_id{CamId::kFront};
    std::vector<float> depth;
    std::size_t width{0};
    std::size_t height{0};
    TimeNs t_ns{0};
    Pose2 pose_at_image;
  };

  void runPerceptionWorker();

  // Process one frame either inline or on the worker; isolate failures to that frame.
  void integrateDepthCapture(const QueuedFrame& item);

  // Declaration order: params_ and camera_ must outlive the modules borrowing them.
  Params params_;
  CameraModel camera_;
  DepthProjector depth_projector_;        // worker thread only
  OccupancyGrid grid_;                    // worker thread only
  std::unique_ptr<SafetyFilter> filter_;  // callback thread only

  // --- callback-thread-local state (one input thread; no sync) ---
  PoseHistory pose_history_;
  IntentShaper pipeline_;
  std::function<void(const Twist&)> publish_;
  // Telemetry sink: borrowed, nullable, set once in the ctor and never
  // reassigned -- the pointer itself is immutable, so both threads may read
  // it without sync; the SINK handles its own thread-safety (telemetry.h).
  Telemetry* telem_{nullptr};
  OperatorCmd latest_cmd_{};
  bool have_cmd_{false};  // true once any command has ever arrived; staleness
                         // (not this flag) is what the deadman stage checks
  bool last_degraded_{false};  // mirrors intent_shaper.cpp's degradedCap() gate
  std::uint64_t frames_dropped_no_pose_{0};
  std::uint64_t frames_dropped_bad_size_{0};

  // --- Telemetry instrumentation state ---
  // Callback-thread-local (like everything above):
  TimeNs last_tick_wall_ns_{-1};              // onState wall-period tracker
  std::uint64_t last_logged_queue_drops_{0};  // log-on-change edge detector
  int cpu_tick_count_{0};                     // ~1 Hz CPU-meter cadence
  CpuMeter cb_cpu_meter_ = makeThreadCpuMeter();
  CpuMeter process_cpu_meter_ = makeProcessCpuMeter();
  // Worker-role meter, sampled inside integrateDepthCapture() only: the worker
  // thread in kAsyncWorker mode, the callback thread wearing its perception
  // hat in kInlineSync. cpu_meter.h's calling-thread rule holds either way
  // because the FIRST sample also happens inside integrateDepthCapture().
  int cpu_frame_count_{0};
  CpuMeter worker_cpu_meter_ = makeThreadCpuMeter();

  PerceptionMode mode_;

  // --- the two cross-thread handoffs (kAsyncWorker only; kInlineSync
  // touches neither frame_queue_ (onDepth calls integrateDepthCapture() directly)
  // nor relies on snapshot_'s atomicity (same-thread store/load) -- but
  // still uses the SAME snapshot_ object either way: harmless, and one
  // fewer thing that differs between the two modes) ---
  FrameQueue<QueuedFrame> frame_queue_;
  AtomicSharedPtr<const ObstacleSnapshot> snapshot_;

  // Start the async worker only after all its dependencies are constructed.
  std::thread worker_;
};

}  // namespace omninav
