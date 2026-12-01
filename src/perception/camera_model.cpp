#include "perception/camera_model.h"
#include "perception/camera_rig.h"

#include <cmath>

namespace omninav {

namespace {

// Convert MJCF (right, up, back) to optical axes (right, down, forward).
CameraExtrinsics fromRig(CamId cam) {
  const RigExtrinsics& rc = CameraRig::camToBody(cam);
  return CameraExtrinsics{
      rc.R_BC.col0,                                              // right, unchanged
      Vec3{-rc.R_BC.col1.x, -rc.R_BC.col1.y, -rc.R_BC.col1.z},    // down = -up
      Vec3{-rc.R_BC.col2.x, -rc.R_BC.col2.y, -rc.R_BC.col2.z},    // forward = -(x×y)
      rc.t_B};
}

} // namespace

const std::array<CameraExtrinsics, kNumCams> CameraModel::kExtrinsics = {{
    fromRig(CamId::kFront), fromRig(CamId::kBack), fromRig(CamId::kLeft),
    fromRig(CamId::kRight)}};

CameraModel::CameraModel(double fx_px, double cx_px, double cy_px)
    : fx_px_(fx_px), cx_px_(cx_px), cy_px_(cy_px) {}

Vec3 CameraModel::backprojectZDepth(double u_px, double v_px,
                                    double depth_m) const {
  return Vec3{depth_m * (u_px - cx_px_) / fx_px_,
              depth_m * (v_px - cy_px_) / fx_px_, // fy = fx (Params)
              depth_m};
}

Vec3 CameraModel::camToBody(const Vec3& p_C, CamId cam) const {
  // p_B = R_BC * p_C + t_B, with R_BC's columns = the camera axes in body
  // frame (so this is a column-weighted sum — no transpose anywhere).
  const CameraExtrinsics& e = extrinsics(cam);
  return Vec3{
      e.cam_x_B.x * p_C.x + e.cam_y_B.x * p_C.y + e.cam_z_B.x * p_C.z + e.t_B.x,
      e.cam_x_B.y * p_C.x + e.cam_y_B.y * p_C.y + e.cam_z_B.y * p_C.z + e.t_B.y,
      e.cam_x_B.z * p_C.x + e.cam_y_B.z * p_C.y + e.cam_z_B.z * p_C.z + e.t_B.z};
}

Vec2 CameraModel::groundRayDirBody(CamId cam, double u_px) const {
  // A ground-plane ray is p_C = (xc, 0, 1) with xc = (u - cx)/fx (principal
  // row v = cy zeroes the camera-y/down component). Its body direction is the
  // ROTATION-only part of camToBody: dir_B = xc * camX_B + 1 * camZ_B (the
  // translation t_B is the apex, not part of the direction). Drop z, normalize.
  const double xc = (u_px - cx_px_) / fx_px_;
  const CameraExtrinsics& e = extrinsics(cam);
  const double dx = xc * e.cam_x_B.x + e.cam_z_B.x;
  const double dy = xc * e.cam_x_B.y + e.cam_z_B.y;
  const double n = std::hypot(dx, dy);
  return Vec2{dx / n, dy / n};
}

} // namespace omninav
