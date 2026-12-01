// stdin (little-endian): uint32 width, height; 9 doubles in expand_rrd.py SPEC_KEYS order;
// then width*height uint16 mm per frame until EOF. stdout: packed RGB, 3 bytes/pixel.
#include "viz/depth_view.h"

#include <cstdint>
#include <cstdio>
#include <vector>

int main() {
  using omninav::DepthViewSpec;
  std::uint32_t w = 0, h = 0;
  if (std::fread(&w, sizeof(w), 1, stdin) != 1) return 1;
  if (std::fread(&h, sizeof(h), 1, stdin) != 1) return 1;
  double f[9];
  if (std::fread(f, sizeof(double), 9, stdin) != 9) return 1;
  DepthViewSpec spec;
  spec.fx_px = f[0];
  spec.cy_px = f[1];
  spec.cam_z_body_m = f[2];
  spec.tilt_sin = f[3];
  spec.tilt_cos = f[4];
  spec.z_band_min_body_m = f[5];
  spec.z_band_max_body_m = f[6];
  spec.depth_no_hit_m = f[7];
  spec.color_far_m = f[8];

  const std::size_t n = static_cast<std::size_t>(w) * h;
  std::vector<std::uint16_t> mm(n);
  std::vector<float> depth(n);
  std::vector<std::uint8_t> rgb(3 * n);
  while (std::fread(mm.data(), sizeof(std::uint16_t), n, stdin) == n) {
    for (std::size_t i = 0; i < n; ++i)
      depth[i] = mm[i] == 0 ? 0.0f : static_cast<float>(mm[i]) / 1000.0f;
    omninav::obstacleViewRGB(depth.data(), w, h, spec, rgb.data());
    if (std::fwrite(rgb.data(), 1, rgb.size(), stdout) != rgb.size()) return 1;
  }
  return 0;
}
