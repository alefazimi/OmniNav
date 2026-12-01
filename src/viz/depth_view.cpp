#include "viz/depth_view.h"

#include <cmath>
#include <algorithm>

namespace omninav {

std::array<std::uint8_t,3> obstacleDistanceColor(double fraction) {
  constexpr double stops[4][3]={{255,48,48},{255,144,32},{255,224,48},{48,224,255}};
  const double t=std::isfinite(fraction) ? std::clamp(fraction,0.0,1.0)*3 : 0;
  const int segment=std::min(2,static_cast<int>(t));
  const double blend=t-segment;
  std::array<std::uint8_t,3> color{};
  for(int i=0;i<3;++i)
    color[i]=static_cast<std::uint8_t>(stops[segment][i]*(1-blend)+stops[segment+1][i]*blend+0.5);
  return color;
}

DepthViewSpec makeDepthViewSpec(const Params& p) {
  DepthViewSpec s;  // cam_z/tilt keep their pinned rig-literal defaults
  s.fx_px = p.fx_px;
  s.cy_px = p.cy_px;
  s.z_band_min_body_m = p.z_band_min_body_m;
  s.z_band_max_body_m = p.z_band_max_body_m;
  s.depth_no_hit_m = p.depth_no_hit_m;
  s.color_far_m = p.obstacle_view_far_m;
  return s;
}

void obstacleViewRGB(const float* depth, std::size_t width, std::size_t height,
                     const DepthViewSpec& spec, std::uint8_t* rgb) {
  for (std::size_t v = 0; v < height; ++v) {
    const double v_px = static_cast<double>(v);
    for (std::size_t u = 0; u < width; ++u) {
      const std::size_t i = v * width + u;
      std::uint8_t r = 0, g = 0, b = 0;  // masked = black
      const double d = static_cast<double>(depth[i]);
      // Keep test, in the pipeline's order (depth_projector.h step 1): a
      // real return (NaN/<=0 are "no depth"), not the no-hit sentinel, and
      // -- display-only -- inside the colormap horizon.
      if (d > 0.0 && d < spec.depth_no_hit_m && d < spec.color_far_m) {
        // Match CameraModel's body-z operation order so display and perception agree at band edges.
        const double y_C = d * (v_px - spec.cy_px) / spec.fx_px;
        const double z_B =
            -spec.tilt_cos * y_C - spec.tilt_sin * d + spec.cam_z_body_m;
        if (z_B >= spec.z_band_min_body_m && z_B <= spec.z_band_max_body_m) {
          const auto color=obstacleDistanceColor(d/spec.color_far_m);
          r=color[0]; g=color[1]; b=color[2];
        }
      }
      rgb[3 * i] = r;
      rgb[3 * i + 1] = g;
      rgb[3 * i + 2] = b;
    }
  }
}

std::uint16_t depthToMillimetresU16(float depth_m) {
  if (!(depth_m > 0.0f)) return 0;               // <= 0, NaN -> "no depth"
  const float mm = depth_m * 1000.0f;
  if (mm >= 65535.0f) return 65535;              // saturate (incl. +inf)
  return static_cast<std::uint16_t>(mm + 0.5f);  // round to nearest
}

} // namespace omninav
