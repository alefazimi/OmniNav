#pragma once

// SI units; message timestamps in ns. World: z up. Body: x forward, y left, z up.
// Optical frame: x right, y down, z forward. Label generic vectors with frame and units.

#include <cstdint>
#include <cmath>

namespace omninav {

using TimeNs = int64_t; // nanoseconds, monotonic/message-header clock domain

// CamId order differs from depth delivery order; map by name, not raw index.
enum class CamId : int { kFront = 0, kBack = 1, kLeft = 2, kRight = 3 };
inline constexpr int kNumCams = 4;
inline const char* camName(CamId id) {
  switch (id) {
    case CamId::kFront: return "front";
    case CamId::kBack:  return "back";
    case CamId::kLeft:  return "left";
    case CamId::kRight: return "right";
  }
  return "unknown";
}

inline constexpr double kNsToS = 1e-9;
inline constexpr TimeNs secondsToNs(double s) {
  return static_cast<TimeNs>(s * 1e9);
}

struct Vec2 {
  double x{0.0}; // [m] or [m/s]
  double y{0.0};
};

struct Vec3 {
  double x{0.0}; // [m]; frame per context (used for camera-frame points)
  double y{0.0};
  double z{0.0};
};

// Planar pose of the body in the WORLD frame at time t_ns.
struct Pose2 {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0}; // wrapped to (-pi, pi]
  TimeNs t_ns{0};
};

// Planar twist. Frame is documented wherever a Twist2 appears:
// operator commands and published commands are BODY frame (core/messages.h's
// OperatorCmd and Twist — the orchestrator converts at that seam), RobotState
// velocities and CBF math are WORLD frame.
struct Twist2 {
  double vx{0.0}; // [m/s]
  double vy{0.0}; // [m/s]
  double w{0.0};  // [rad/s]
};

// Wrap an angle to (-pi, pi].
inline double wrapToPi(double a) {
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0) a += 2.0 * M_PI;
  return a - M_PI;
}

// Rotate a planar vector body->world by yaw psi: v_W = R(psi) * v_B.
inline Vec2 bodyToWorld(const Vec2& v_B, double psi_rad) {
  const double c = std::cos(psi_rad), s = std::sin(psi_rad);
  return Vec2{c * v_B.x - s * v_B.y, s * v_B.x + c * v_B.y};
}

// Rotate a planar vector world->body: v_B = R(psi)^T * v_W.
inline Vec2 worldToBody(const Vec2& v_W, double psi_rad) {
  const double c = std::cos(psi_rad), s = std::sin(psi_rad);
  return Vec2{c * v_W.x + s * v_W.y, -s * v_W.x + c * v_W.y};
}

inline double norm(const Vec2& v) { return std::hypot(v.x, v.y); }

}  // namespace omninav
