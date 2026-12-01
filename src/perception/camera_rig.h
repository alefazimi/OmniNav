#pragma once

// Use the rounded MJCF mount constants, not full-precision trig.
// R_BC uses MuJoCo axes (right, up, back); CameraModel converts to optical axes.
// Index by CamId (front/back/left/right), not depth delivery order (front/left/back/right).

#include "core/types.h"

#include <array>

namespace omninav {

// One 3x3 rotation, stored as its columns (col-major) -- see the file
// comment above for the axis convention.
struct Mat3ColMajor {
  Vec3 col0; // camera +X (image right), body frame
  Vec3 col1; // camera +Y (image up), body frame
  Vec3 col2; // col0 x col1; camera views along -col2, body frame
};

struct RigExtrinsics {
  Mat3ColMajor R_BC;
  Vec3 t_B; // camera origin, body frame [m]
};

namespace detail {

// a x b. Exact (introduces no rounding beyond what's already in col0/col1)
// for every entry in kRigTable below: col0 is always a signed unit basis
// vector, so each product below is a multiply by 0, 1, or -1.
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
  return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
              a.x * b.y - a.y * b.x};
}

inline constexpr double kS = 0.208; // CAM_TILT_SIN (tools/convert_mpo700.py)
inline constexpr double kC = 0.978; // CAM_TILT_COS
inline constexpr double kH = 0.28;  // CAM_H_M (mount height, body frame)

} // namespace detail

// Indexed by CamId. col2 is derived from the converter's two authored axes.
inline constexpr std::array<RigExtrinsics, kNumCams> kRigTable = {{
    // CamId::kFront <- converter "cam_front": pos (0.30, 0, 0.28)
    RigExtrinsics{
        Mat3ColMajor{Vec3{0.0, -1.0, 0.0}, Vec3{detail::kS, 0.0, detail::kC},
                     detail::cross(Vec3{0.0, -1.0, 0.0},
                                   Vec3{detail::kS, 0.0, detail::kC})},
        Vec3{0.30, 0.0, detail::kH}},
    // CamId::kBack <- converter "cam_back": pos (-0.28, 0, 0.28)
    RigExtrinsics{
        Mat3ColMajor{Vec3{0.0, 1.0, 0.0}, Vec3{-detail::kS, 0.0, detail::kC},
                     detail::cross(Vec3{0.0, 1.0, 0.0},
                                   Vec3{-detail::kS, 0.0, detail::kC})},
        Vec3{-0.28, 0.0, detail::kH}},
    // CamId::kLeft <- converter "cam_left": pos (0, 0.25, 0.28)
    RigExtrinsics{
        Mat3ColMajor{Vec3{1.0, 0.0, 0.0}, Vec3{0.0, detail::kS, detail::kC},
                     detail::cross(Vec3{1.0, 0.0, 0.0},
                                   Vec3{0.0, detail::kS, detail::kC})},
        Vec3{0.0, 0.25, detail::kH}},
    // CamId::kRight <- converter "cam_right": pos (0, -0.25, 0.28)
    RigExtrinsics{
        Mat3ColMajor{Vec3{-1.0, 0.0, 0.0}, Vec3{0.0, -detail::kS, detail::kC},
                     detail::cross(Vec3{-1.0, 0.0, 0.0},
                                   Vec3{0.0, -detail::kS, detail::kC})},
        Vec3{0.0, -0.25, detail::kH}},
}};

// Authored camera rig lookup: the sole source of camera extrinsics in this
// tree (alongside core/params.h for intrinsics -- see the phase-2 port
// rule). No per-instance state, so this is a pure static table + accessor
// rather than an object.
class CameraRig {
 public:
  static constexpr int kNumCams = omninav::kNumCams;

  static constexpr const RigExtrinsics& camToBody(CamId cam) {
    return kRigTable[static_cast<int>(cam)];
  }
};

} // namespace omninav
