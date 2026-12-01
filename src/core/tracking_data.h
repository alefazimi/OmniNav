#pragma once
#include "core/types.h"
#include <array>
#include <cmath>
#include <cstdint>

namespace omninav {
// Display-only navigation diagnostics. Never an input to a safety decision.
// Error/reference are estimated MAP frame, not continuous encoder odom/world.
struct TrackingDiagnostics {
  TimeNs t_ns{-1};
  bool active{false};
  std::uint64_t reference_id{0};
  Vec2 reference{}, error{};
  double yaw_rad{0}, value{0}, nominal_derivative{0}, gain{0}, speed_cap{0};
  Twist2 nominal_body{};
  std::array<char,160> status{};
  // v2 display landmarks: session start in continuous odom, FINAL goal in map.
  // odom_from_map is an explicit TF, never inferred from truth or follower error.
  bool home_valid{false}, goal_valid{false}, transform_valid{false}, wall_fresh{true};
  Vec2 home_odom{}, goal_map{};
  Pose2 odom_from_map{};
  TimeNs transform_t_ns{-1};
};
inline bool trackingFresh(const TrackingDiagnostics& d, TimeNs now) {
  return d.active && d.t_ns >= 0 && now >= d.t_ns && now-d.t_ns <= 250000000LL;
}
// /navigation/tracking Float64MultiArray, v1: sec, nsec, active, ref-id,
// ref-x/y, error-x/y, map-yaw, V, nominal fixed-ref Vdot, gain, vmax, body vx/vy/w.
// v2 appends: 2, home-valid, home-odom-x/y, goal-valid, final-goal-map-x/y,
// TF-valid, TF-sec/nsec, odom-from-map-x/y/yaw. v1 remains readable (no landmarks).
// Strict finite/bounds validation; malformed diagnostics cannot appear active.
template<class Values>
TrackingDiagnostics decodeTracking(const Values& a) {
  TrackingDiagnostics d;
  if (a.size()!=16 && a.size()!=29) return d;
  for (double v:a) if (!std::isfinite(v)) return d;
  if (a[0]<0 || a[0]>2147483647 || std::floor(a[0])!=a[0] ||
      a[1]<0 || a[1]>=1e9 || std::floor(a[1])!=a[1] ||
      (a[2]!=0 && a[2]!=1) || a[3]<0 || a[3]>9007199254740991.0 || std::floor(a[3])!=a[3]) return d;
  d.t_ns=static_cast<TimeNs>(a[0])*1000000000LL+static_cast<TimeNs>(a[1]);
  d.reference_id=static_cast<std::uint64_t>(a[3]);
  if (a.size()==29) {
    if (a[16]!=2 || (a[17]!=0 && a[17]!=1) || (a[20]!=0 && a[20]!=1) ||
        (a[23]!=0 && a[23]!=1) || a[24]<0 || a[24]>2147483647 || std::floor(a[24])!=a[24] ||
        a[25]<0 || a[25]>=1e9 || std::floor(a[25])!=a[25]) return TrackingDiagnostics{};
    d.home_valid=a[17]==1; d.home_odom={a[18],a[19]};
    d.goal_valid=a[20]==1; d.goal_map={a[21],a[22]};
    d.transform_valid=a[23]==1;
    d.transform_t_ns=static_cast<TimeNs>(a[24])*1000000000LL+static_cast<TimeNs>(a[25]);
    d.odom_from_map.x_m=a[26]; d.odom_from_map.y_m=a[27]; d.odom_from_map.yaw_rad=a[28];
  }
  if (a[2]==0) return d;
  const double v=0.5*(a[6]*a[6]+a[7]*a[7]);
  if (!std::isfinite(v) || a[9]<0 || std::abs(a[9]-v)>1e-8*(1+v) ||
      a[10]>0 || a[11]<=0 || a[12]<=0 || a[12]>0.5 ||
      std::hypot(a[13],a[14])>a[12]+1e-8 || a[15]!=0) return TrackingDiagnostics{};
  d.active=true; d.reference={a[4],a[5]}; d.error={a[6],a[7]};
  d.yaw_rad=a[8]; d.value=a[9]; d.nominal_derivative=a[10];
  d.gain=a[11]; d.speed_cap=a[12]; d.nominal_body={a[13],a[14],a[15]};
  return d;
}
}  // namespace omninav