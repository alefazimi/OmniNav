#pragma once

// Publish latest values directly to ConsoleState; the render thread need not wait for a full frame.

#include "core/params.h"
#include "viz/console_state.h"
#include "viz/depth_view.h"
#include "viz/telemetry.h"

#include <cstdint>
#include <vector>

namespace omninav {

class ConsoleSink final : public Telemetry {
 public:
  ConsoleSink(ConsoleState& state, const Params& params)
      : state_(state), view_spec_(makeDepthViewSpec(params)) {}

  void setTickTime(TimeNs t_ns) override { tick_ns_ = t_ns; }

  void logState(const Pose2& pose_w, const Twist2& vel_w) override {
    state_.setPose(pose_w, vel_w);
  }
  void logStatus(const Status& s) override { state_.setStatus(s, tick_ns_); }
  void logFlow(const Flow& f) override { state_.setFlow(f); }

  // Main thread (src/app/simulator_main.cpp's render loop, after sim.step()) -- see the
  // class doc comment above; the other hooks on this page are 200 Hz-thread.
  void logSteerAngles(const std::array<double, 4>& steer_rad) override {
    state_.setSteer(steer_rad);
  }

  void logObstacleView(CamId cam, const float* depth, std::size_t w,
                       std::size_t h, TimeNs t_ns) override;

  void logScanPts(const std::vector<Vec2>& pts_world, CamId,
                  TimeNs t) override {
    state_.setScan(pts_world, t);
  }

  void logWorldStrips2D(const char* entity_path,
                        const std::vector<std::vector<Vec2>>& strips_world,
                        std::uint32_t, TimeNs) override;

  void logMapSnapshot(const std::vector<Vec2>& pts_world,
                      std::size_t occupied_cells, TimeNs t_ns) override {
    state_.setMapPoints(pts_world, occupied_cells, t_ns);
  }

 private:
  ConsoleState& state_;
  TimeNs tick_ns_{-1};  // callback thread only; worker hooks use explicit stamps
  const DepthViewSpec view_spec_;
  std::vector<std::uint8_t> rgb_;  // scratch, worker thread only
};

}  // namespace omninav
