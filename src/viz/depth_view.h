#pragma once

// Color obstacle depth by distance; mask ground and no-hit pixels black.

#include "core/params.h"

#include <cstddef>
#include <cstdint>
#include <array>

namespace omninav {

// Match the rounded MJCF rig constants without adding a perception dependency.
inline constexpr double kCamTiltSin = 0.208; // camera_rig.h detail::kS
inline constexpr double kCamTiltCos = 0.978; // camera_rig.h detail::kC
inline constexpr double kCamZBodyM  = 0.28;  // camera_rig.h detail::kH [m]

struct DepthViewSpec {
  // Pinhole intrinsics [px] (fy = fx, core/params.h).
  double fx_px{0.0};
  double cy_px{0.0};
  // Mount geometry (rig literals above; identical for all four cameras).
  double cam_z_body_m{kCamZBodyM}; // [m], BODY frame
  double tilt_sin{kCamTiltSin};    // [-] 12 deg down-tilt, rounded per rig
  double tilt_cos{kCamTiltCos};    // [-]
  // Height band, BODY frame [m] (core/params.h): keep z_band_min <= z_B <=
  // z_band_max.
  double z_band_min_body_m{0.0};
  double z_band_max_body_m{0.0};
  // No-hit sentinel [m]: depths >= this are "sky" (core/params.h).
  double depth_no_hit_m{0.0};
  // Colormap range AND display horizon [m]: distance 0 -> red ... far -> cyan;
  // beyond far is masked, not clamped -- a distant wall would otherwise paint
  // an uninformative solid-cyan band across the panel. Display-only knob
  // (Params::obstacle_view_far_m); perception has no such cut.
  double color_far_m{0.0};
};

// The one sanctioned way to fill a spec: intrinsics/band/no-hit live from
// Params (no duplicated calibration numbers), rig geometry from the pinned
// literals above, far horizon from Params::obstacle_view_far_m.
DepthViewSpec makeDepthViewSpec(const Params& p);

// Shared by obstacle pixels and the distance legend; fraction clamped to [0,1].
std::array<std::uint8_t,3> obstacleDistanceColor(double fraction);

// Fills rgb (size 3*width*height, row-major RGB8) from the depth buffer
// (row-major, top-left first, z-depth metres, CAMERA frame -- sim/io.h's
// DepthFrame contract). Masked pixels are black.
void obstacleViewRGB(const float* depth, std::size_t width, std::size_t height,
                     const DepthViewSpec& spec, std::uint8_t* rgb);

// Quantize optical depth to uint16 mm: nonpositive or NaN -> 0; saturate at 65535.
std::uint16_t depthToMillimetresU16(float depth_m);

} // namespace omninav
