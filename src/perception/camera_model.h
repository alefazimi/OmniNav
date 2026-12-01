#pragma once

// Pinhole depth cameras: intrinsics from Params, fixed mounts from camera_rig.h.

#include "core/types.h"

#include <array>

namespace omninav {

struct CameraExtrinsics {
  Vec3 cam_x_B; // camera +X (image right) expressed in body frame
  Vec3 cam_y_B; // camera +Y (image down)  expressed in body frame
  Vec3 cam_z_B; // camera +Z (optical fwd) expressed in body frame
  Vec3 t_B;     // camera origin in body frame [m]
};

class CameraModel {
 public:
  // intrinsics from Params (fx = fy, principal point); extrinsics compiled in.
  CameraModel(double fx_px, double cx_px, double cy_px);

  // Back-project optical-axis depth [m], not radial range, into the camera frame.
  Vec3 backprojectZDepth(double u_px, double v_px, double depth_m) const;

  // Transform a camera-frame point into the BODY frame for the given camera.
  // p_B = R_BC * p_C + t_B (column-weighted sum; no transpose).
  Vec3 camToBody(const Vec3& p_C, CamId cam) const;

  // Unit direction (BODY frame, ground plane x-y) of the viewing ray through
  // image column u_px at the principal row. Derived from the SAME fx/cx and
  // extrinsics as back-projection, so a drawn FOV wedge bounds exactly where
  // scan points can land. Pure intrinsics+extrinsics; used by the FOV overlay.
  Vec2 groundRayDirBody(CamId cam, double u_px) const;

  const CameraExtrinsics& extrinsics(CamId cam) const {
    return kExtrinsics[static_cast<int>(cam)];
  }

 private:
  double fx_px_, cx_px_, cy_px_;

  // Built once from perception/camera_rig.h (see camera_model.cpp's
  // fromRig()); never hardcoded here. Cameras sit 0.28 m above the body
  // origin (CameraRig), 12 deg down-tilted.
  static const std::array<CameraExtrinsics, kNumCams> kExtrinsics;
};

} // namespace omninav
