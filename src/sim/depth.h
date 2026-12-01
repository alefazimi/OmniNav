#pragma once
// Depth-buffer linearization and no-hit sentinel for offscreen MuJoCo cameras.
// Pure functions (no MuJoCo state side-effects) except noHitDepthM which reads
// model parameters (znear/zfar/extent) to derive the configured far threshold.
#include <cmath>
#include <mujoco/mujoco.h>

// Raw [0,1] z-buffer value -> metres (z-depth along the camera axis).
// near = extent * map.znear, far = extent * map.zfar  (MuJoCo convention).
// Derivation: GL NDC depth = 2*raw - 1; projective inverse:
//   z_eye = d / (ndc + c),  c = -(far+near)/(far-near),  d = -2*far*near/(far-near)
// Verified: raw=0 -> near, raw=1 -> far (see test_depth_linearize).
inline float linearizeDepth(float raw, double near, double far) {
  const double c = -(far + near) / (far - near);
  const double d = -(2.0 * far * near) / (far - near);
  return static_cast<float>(d / (2.0 * raw - 1.0 + c));
}

// No-hit sentinel [m]: pixels at or above this threshold did not hit geometry.
// Derived from model constants — not a magic number.
// spec: 0.99 * zfar * stat.extent  (leaves 1% margin below the true far plane).
inline double noHitDepthM(const mjModel* m) {
  return 0.99 * m->vis.map.zfar * m->stat.extent;
}

// Pinhole intrinsics for a MuJoCo camera: fy = (H/2)/tan(fovy/2); square
// pixels (fx = fy); principal point at the image center. Spec §6 derivation —
// gives DepthFrame consumers the in-contract unprojection phase 2 needs.
struct CameraIntrinsics { double fx, fy, cx, cy; };
inline CameraIntrinsics intrinsicsFromFovy(double fovy_deg, int width, int height) {
  const double fy = (height / 2.0) / std::tan(fovy_deg * M_PI / 180.0 / 2.0);
  return {fy, fy, (width - 1) / 2.0, (height - 1) / 2.0};
}
