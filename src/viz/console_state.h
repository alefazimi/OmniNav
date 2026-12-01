#pragma once

// Latest-value staging between control/perception writers and the GUI reader.
// Lock each layer separately; rendering must not hold locks while drawing.

#include "core/types.h"
#include "viz/telemetry.h"
#include "viz/console_status.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace omninav {

// One obstacle-view panel's double-buffered RGB8 staging.
class PanelSlot {
 public:
  // Writer thread. `rgb` is 3*w*h bytes (row-major RGB8, row 0 = image top).
  void write(const std::uint8_t* rgb, std::size_t w, std::size_t h,
             TimeNs t_ns);
  // Reader thread. Returns true iff a new frame was taken since the last
  // read; on true, `out` holds the copied RGB8 and w/h/t_ns are set. On
  // false, w/h/t_ns still report the last frame's geometry/stamp.
  bool read(std::vector<std::uint8_t>& out, std::size_t& w, std::size_t& h,
            TimeNs& t_ns);
  // Latest frame's timestamp [ns] (0 if never written) -- for staleness.
  TimeNs stamp() const;

 private:
  mutable std::mutex m_;
  std::vector<std::uint8_t> front_, back_;  // RGB8; back_ is writer-owned
  std::size_t w_{0}, h_{0};
  TimeNs t_ns_{0};
  bool dirty_{false};
};

// A consistent snapshot of everything the occupancy-map panel draws. All
// pipeline frame [m]: simulator world in teleop, continuous encoder odom in NAV.
// Historical _w names denote that pipeline frame, NOT estimated SLAM map.
struct MapSnapshot {
  std::vector<Vec2> snapshot_pts_w;               // occupied cell centers [m], world
  std::vector<std::vector<Vec2>> robot_marker_w;  // footprint strips [m], world
  std::vector<std::vector<Vec2>> fov_w;           // per-camera FOV wedges, flattened [m], world
  std::vector<Vec2> scan_pts_w;                   // latest scan points [m], world
  std::size_t occupied_cells{0};
  TimeNs t_ns{-1};
  TimeNs scan_t_ns{-1};
};

struct ConsoleSnapshot {
  TimeNs t_ns{-1}, steer_t_ns{-1};
  Telemetry::Status status{};
  Pose2 pose{};
  Twist2 vel_w{};
  Telemetry::Flow flow{};
  std::array<double, 4> steer{};
  std::vector<Vec2> trajectory;  // full-run driven path in the pipeline frame
  MapSnapshot map;
};

// UI-owned freeze latch. Source snapshots remain independently timestamped;
// this does not claim map and cameras were sampled simultaneously.
struct ConsoleDisplay {
  bool frozen{false};
  ConsoleSnapshot frame;
};

class ConsoleState {
 public:
  PanelSlot& panel(CamId cam) { return panels_[static_cast<int>(cam)]; }

  void setStatus(const Telemetry::Status& s, TimeNs t_ns = -1);
  void setFlow(const Telemetry::Flow& f);
  Telemetry::Status status() const;

  void setPose(const Pose2& pose_w, const Twist2& vel_w);
  Pose2 pose() const;
  Twist2 vel() const;

  // Measured steer [rad], FL/FR/BL/BR, updated on the GUI thread after physics.
  void setSteer(const std::array<double, 4>& steer_rad);
  std::array<double, 4> steer() const;

  // Per-layer map setters (perception-worker thread); each latest-value under
  // map_m_. No accumulate-then-flush: a layer is simply its most recent value.
  void setMapPoints(const std::vector<Vec2>& pts_w, std::size_t occupied,
                    TimeNs t_ns);
  void setRobotMarker(const std::vector<std::vector<Vec2>>& strips_w);
  void setFov(CamId cam, const std::vector<Vec2>& wedge_w);  // keyed per camera
  void setScan(const std::vector<Vec2>& pts_w, TimeNs t_ns = -1);

  MapSnapshot map() const;  // consistent copy of the map layers (flattens fov)
  ConsoleSnapshot snapshot() const;
  TimeNs tickStamp() const;

 private:
  PanelSlot panels_[kNumCams];

  mutable std::mutex scalar_m_;
  Telemetry::Status status_{};
  Telemetry::Flow flow_{};
  Pose2 pose_{};
  Twist2 vel_{};
  std::array<double, 4> steer_rad_{};  // main-thread data, guarded with status/pose
  TimeNs status_t_ns_{-1}, steer_t_ns_{-1}, trajectory_t_ns_{-1};
  std::vector<Vec2> trajectory_;  // driven map trail, sampled at <=50 Hz

  mutable std::mutex map_m_;
  std::vector<Vec2> map_pts_w_;
  std::size_t occupied_cells_{0};
  TimeNs map_t_ns_{-1}, scan_t_ns_{-1};
  std::vector<std::vector<Vec2>> robot_marker_w_;
  std::array<std::vector<Vec2>, kNumCams> fov_by_cam_;  // per-camera latest wedge
  std::vector<Vec2> scan_pts_w_;
};

}  // namespace omninav
