#include "viz/console_state.h"

#include <cmath>

namespace omninav {

void PanelSlot::write(const std::uint8_t* rgb, std::size_t w, std::size_t h,
                      TimeNs t_ns) {
  // back_ is writer-owned between swaps -> fill without the lock.
  back_.assign(rgb, rgb + 3 * w * h);
  std::lock_guard<std::mutex> lk(m_);
  std::swap(front_, back_);  // O(1) buffer-pointer swap
  w_ = w;
  h_ = h;
  t_ns_ = t_ns;
  dirty_ = true;
}

bool PanelSlot::read(std::vector<std::uint8_t>& out, std::size_t& w,
                     std::size_t& h, TimeNs& t_ns) {
  std::lock_guard<std::mutex> lk(m_);
  w = w_;
  h = h_;
  t_ns = t_ns_;
  if (!dirty_) return false;
  out = front_;  // copy under lock (~40 us); caller uploads outside the lock
  dirty_ = false;
  return true;
}

TimeNs PanelSlot::stamp() const {
  std::lock_guard<std::mutex> lk(m_);
  return t_ns_;
}

void ConsoleState::setStatus(const Telemetry::Status& s, TimeNs t_ns) {
  std::lock_guard<std::mutex> lk(scalar_m_);
  if (t_ns < status_t_ns_) {
    trajectory_.clear();
    trajectory_t_ns_ = -1;
  }
  if (t_ns >= 0 && (trajectory_t_ns_ < 0 || t_ns - trajectory_t_ns_ >= secondsToNs(0.02))) {
    const Vec2 point{pose_.x_m, pose_.y_m};
    if (std::isfinite(point.x) && std::isfinite(point.y) &&
        (trajectory_.empty() || point.x != trajectory_.back().x || point.y != trajectory_.back().y))
      trajectory_.push_back(point);
    trajectory_t_ns_ = t_ns;
  }
  status_ = s;
  status_t_ns_ = t_ns;
}
void ConsoleState::setFlow(const Telemetry::Flow& f) {
  std::lock_guard<std::mutex> lk(scalar_m_);
  flow_=f;
}
Telemetry::Status ConsoleState::status() const {
  std::lock_guard<std::mutex> lk(scalar_m_);
  return status_;
}
void ConsoleState::setPose(const Pose2& pose_w, const Twist2& vel_w) {
  std::lock_guard<std::mutex> lk(scalar_m_);
  pose_ = pose_w;
  vel_ = vel_w;
}
Pose2 ConsoleState::pose() const {
  std::lock_guard<std::mutex> lk(scalar_m_);
  return pose_;
}
Twist2 ConsoleState::vel() const {
  std::lock_guard<std::mutex> lk(scalar_m_);
  return vel_;
}
void ConsoleState::setSteer(const std::array<double, 4>& steer_rad) {
  std::lock_guard<std::mutex> lk(scalar_m_);
  steer_rad_ = steer_rad;
  steer_t_ns_ = status_t_ns_;  // latest control tick, not a joint capture clock
}
std::array<double, 4> ConsoleState::steer() const {
  std::lock_guard<std::mutex> lk(scalar_m_);
  return steer_rad_;
}
void ConsoleState::setMapPoints(const std::vector<Vec2>& pts_w,
                                std::size_t occupied, TimeNs t_ns) {
  std::lock_guard<std::mutex> lk(map_m_);
  map_pts_w_ = pts_w;
  occupied_cells_ = occupied;
  map_t_ns_ = t_ns;
}
void ConsoleState::setRobotMarker(
    const std::vector<std::vector<Vec2>>& strips_w) {
  std::lock_guard<std::mutex> lk(map_m_);
  robot_marker_w_ = strips_w;
}
void ConsoleState::setFov(CamId cam, const std::vector<Vec2>& wedge_w) {
  std::lock_guard<std::mutex> lk(map_m_);
  fov_by_cam_[static_cast<int>(cam)] = wedge_w;
}
void ConsoleState::setScan(const std::vector<Vec2>& pts_w, TimeNs t_ns) {
  std::lock_guard<std::mutex> lk(map_m_);
  scan_pts_w_ = pts_w;
  scan_t_ns_ = t_ns;
}
MapSnapshot ConsoleState::map() const {
  std::lock_guard<std::mutex> lk(map_m_);
  MapSnapshot m;
  m.snapshot_pts_w = map_pts_w_;
  m.robot_marker_w = robot_marker_w_;
  m.fov_w.clear();
  for (const auto& w : fov_by_cam_)
    if (!w.empty()) m.fov_w.push_back(w);
  m.scan_pts_w = scan_pts_w_;
  m.occupied_cells = occupied_cells_;
  m.t_ns = map_t_ns_;
  m.scan_t_ns = scan_t_ns_;
  return m;
}

TimeNs ConsoleState::tickStamp() const {
  std::lock_guard<std::mutex> lk(scalar_m_);
  return status_t_ns_;
}

ConsoleSnapshot ConsoleState::snapshot() const {
  ConsoleSnapshot out;
  {
    std::lock_guard<std::mutex> lk(scalar_m_);
    out.t_ns = status_t_ns_;
    out.steer_t_ns = steer_t_ns_;
    out.status = status_;
    out.pose = pose_;
    out.vel_w = vel_;
    out.flow = flow_;
    out.steer = steer_rad_;
    out.trajectory = trajectory_;  // freeze owns a stable copy; producer keeps appending
  }
  out.map = map();  // separate worker clock; never hold both locks
  return out;
}

}  // namespace omninav
