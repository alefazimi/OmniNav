#include "perception/fov_overlay.h"

#include <cmath>

namespace omninav {

namespace {

// Body point -> world point at pose T_WB: p_W = t_W + R(yaw) * p_B.
inline Vec2 bodyPtToWorld(const Vec2& p_B, const Pose2& T_WB) {
  const Vec2 r = bodyToWorld(p_B, T_WB.yaw_rad);
  return Vec2{T_WB.x_m + r.x, T_WB.y_m + r.y};
}

} // namespace

std::vector<std::vector<Vec2>> robotMarkerStrips(const Pose2& T_WB,
                                                 double half_x_m,
                                                 double half_y_m) {
  // Oriented footprint rectangle: the body-frame box corners (±half_x, ±half_y)
  // mapped to world, so the marker yaws with the robot like the MuJoCo body.
  // This IS the geometry the CBF protects (oriented box), and the camera mounts
  // sit on its faces, so the FOV cones emanate from the rectangle edges. CCW
  // loop from the front-left corner; the closing point repeats index 0.
  std::vector<Vec2> rect;
  rect.reserve(5);
  rect.push_back(bodyPtToWorld(Vec2{half_x_m, half_y_m}, T_WB));   // front-left
  rect.push_back(bodyPtToWorld(Vec2{half_x_m, -half_y_m}, T_WB));  // front-right
  rect.push_back(bodyPtToWorld(Vec2{-half_x_m, -half_y_m}, T_WB)); // back-right
  rect.push_back(bodyPtToWorld(Vec2{-half_x_m, half_y_m}, T_WB));  // back-left
  rect.push_back(rect.front());                                    // close loop

  // Heading spoke: center -> front face (body +x), so the marker shows yaw.
  std::vector<Vec2> spoke = {Vec2{T_WB.x_m, T_WB.y_m},
                             bodyPtToWorld(Vec2{half_x_m, 0.0}, T_WB)};

  return {std::move(rect), std::move(spoke)};
}

std::vector<Vec2> cameraFovWedge(const Pose2& T_WB, const CameraModel& cam,
                                 CamId id, double img_width_px, double range_m,
                                 int arc_samples) {
  const int n = arc_samples < 2 ? 2 : arc_samples;
  const CameraExtrinsics& e = cam.extrinsics(id);
  const Vec2 apex_body{e.t_B.x, e.t_B.y}; // mount projected to the ground plane

  std::vector<Vec2> strip;
  strip.reserve(static_cast<std::size_t>(n) + 2);
  strip.push_back(bodyPtToWorld(apex_body, T_WB)); // apex
  for (int i = 0; i < n; ++i) {
    const double u =
        (img_width_px - 1.0) * static_cast<double>(i) / (n - 1);
    const Vec2 d = cam.groundRayDirBody(id, u); // unit, body frame
    const Vec2 p_B{apex_body.x + range_m * d.x, apex_body.y + range_m * d.y};
    strip.push_back(bodyPtToWorld(p_B, T_WB));
  }
  strip.push_back(bodyPtToWorld(apex_body, T_WB)); // close back to apex
  return strip;
}

} // namespace omninav
