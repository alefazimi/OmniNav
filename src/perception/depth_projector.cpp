#include "perception/depth_projector.h"

#include <cmath>
#include <limits>
#include <vector>

namespace omninav {

DepthProjector::DepthProjector(const Params& params, const CameraModel& camera)
    : params_(params), camera_(camera) {}

Scan DepthProjector::process(CamId cam, const float* depth, std::size_t width,
                             std::size_t height, TimeNs t_image_ns,
                             const Pose2& T_WB_at_image,
                             FreeProfile* out_free) const {
  Scan scan;
  scan.t_ns = t_image_ns;
  scan.cam_id = cam;

  // Per-column nearest in-band survivor (MIN reduction — never average: a
  // mean would dilute or displace obstacles narrower than a pixel's
  // footprint). Rows sweep outermost so the buffer reads in memory order;
  // per-column bests accumulate in two small arrays (img_width_px doubles).
  // Comparisons use squared planar range — no sqrt in the pixel loop.
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> best_range_sq(width, inf); // per-call scratch by design — ~13 KB (img_width_px doubles), unmeasurable vs the >100k-px back-projection per frame; measure perception_ms before caching
  std::vector<Vec2> best_B(width); // planar body-frame point per column [m]
  // Farthest FLOOR (below-band ground) camera-range per column [m]; 0 = no floor seen.
  // Drives floor-POSITIVE clearing: a column is free only out to where the camera actually
  // saw the GROUND, not merely where it saw no obstacle (see free_profile.h's own doc).
  std::vector<double> floor_range_col(width, 0.0);

  // Self-hit exclusion box half-extents: the robot's swept envelope
  // (Params::robot_half_x/y_m -- the CBF's own footprint) grown by a small
  // guard. See the self-hit comment below and core/params.h's
  // self_hit_guard_m comment for the full rationale.
  const double x_lim = params_.robot_half_x_m + params_.self_hit_guard_m;
  const double y_lim = params_.robot_half_y_m + params_.self_hit_guard_m;
  const CameraExtrinsics& e = camera_.extrinsics(cam); // camera origin for floor/obstacle range
  for (std::size_t v = 0; v < height; ++v) {
    for (std::size_t u = 0; u < width; ++u) {
      const double d = static_cast<double>(depth[v * width + u]);
      // One comparison shape rejects no-hit/far-clip, NaN, zero, negative.
      if (!(d > 0.0 && d < params_.depth_no_hit_m)) continue;
      const Vec3 p_C = camera_.backprojectZDepth(static_cast<double>(u),
                                                 static_cast<double>(v), d);
      const Vec3 p_B = camera_.camToBody(p_C, cam);
      // Band edges INCLUSIVE; overhead rejected; below-band = FLOOR (positive free space).
      // self-hit is INCLUSIVE at the box+guard boundary; no-hit REJECTS at exactly depth_no_hit_m.
      if (p_B.z > params_.z_band_max_body_m) continue;          // overhead: ignore
      if (p_B.z < params_.z_band_min_body_m) {                  // FLOOR: ground seen here ->
        if (out_free) {                                         // the column is clear to here
          const double fdx = p_B.x - e.t_B.x, fdy = p_B.y - e.t_B.y;
          const double fr = std::sqrt(fdx * fdx + fdy * fdy);
          if (fr > floor_range_col[u]) floor_range_col[u] = fr;
        }
        continue;
      }
      // Use the swept box plus guard. A circumscribed circle would hide obstacles
      // near a flat face, even outside the CBF margin.
      if (std::fabs(p_B.x) <= x_lim && std::fabs(p_B.y) <= y_lim) continue;
      const double range_sq = p_B.x * p_B.x + p_B.y * p_B.y;
      if (range_sq < best_range_sq[u]) { // strict <: on a tie the first-scanned (topmost row) wins
        best_range_sq[u] = range_sq;
        best_B[u] = Vec2{p_B.x, p_B.y};
      }
    }
  }

  // Survivors -> WORLD with the pose AT THE IMAGE TIMESTAMP (never the
  // latest pose: staleness at speed would smear the map).
  scan.pts_world.reserve(width);
  for (std::size_t u = 0; u < width; ++u) {
    if (best_range_sq[u] == inf) continue;
    const Vec2 r = bodyToWorld(best_B[u], T_WB_at_image.yaw_rad);
    scan.pts_world.push_back(
        Vec2{r.x + T_WB_at_image.x_m, r.y + T_WB_at_image.y_m});
  }
  if (out_free) {
    const double fx = params_.fx_px, cx = params_.cx_px, cy = params_.cy_px;
    const double psi = T_WB_at_image.yaw_rad;
    out_free->t_ns = t_image_ns;
    // Camera planar origin in world (mount offset matters at near range).
    const Vec2 t_xy_w = bodyToWorld(Vec2{e.t_B.x, e.t_B.y}, psi);
    out_free->origin_w =
        Vec2{T_WB_at_image.x_m + t_xy_w.x, T_WB_at_image.y_m + t_xy_w.y};
    // Optical-axis bearing in world (cam_z_B is the forward axis).
    const double fwd = psi + std::atan2(e.cam_z_B.y, e.cam_z_B.x);
    out_free->forward_bearing_w = std::atan2(std::sin(fwd), std::cos(fwd)); // (-pi, pi]
    out_free->half_hfov_rad =
        std::atan(std::max(cx, (static_cast<double>(width) - 1.0) - cx) / fx);
    // Vertical-coverage floor: the bottom row's downward ray reaches z_band_min
    // at this horizontal range (spec gate 2). Horizontal-camera geometry.
    out_free->cover_from_m = (e.t_B.z - params_.z_band_min_body_m) * fx /
                             ((static_cast<double>(height) - 1.0) - cy);
    // FLOOR-POSITIVE free range: clear only where the camera positively saw the GROUND.
    // free_range[s] = min(nearest in-band obstacle, farthest floor return). A sector with
    // NO floor evidence stays 0 -> clears nothing: absence of an obstacle is NOT free
    // (that would wrongly clear short cubes and grazing gaps). The floor extent is capped
    // at clear_range via near_obs's cap default; an occluder caps it nearer.
    const int n = params_.clear_sectors;
    const double cap = params_.clear_range_m;
    std::vector<float> near_obs(static_cast<std::size_t>(n), static_cast<float>(cap));
    out_free->free_range_m.assign(static_cast<std::size_t>(n), 0.0f); // = farthest floor seen
    for (std::size_t u = 0; u < width; ++u) {
      const double bearing = std::atan((cx - static_cast<double>(u)) / fx);
      const int s = out_free->sectorOf(bearing);
      const std::size_t su = static_cast<std::size_t>(s);
      if (best_range_sq[u] != inf) { // nearest in-band obstacle (MIN over the sector)
        const double dxr = best_B[u].x - e.t_B.x, dyr = best_B[u].y - e.t_B.y;
        const float r = static_cast<float>(std::hypot(dxr, dyr));
        if (r < near_obs[su]) near_obs[su] = r;
      }
      if (floor_range_col[u] > 0.0) { // farthest floor seen (MAX over the sector)
        const float fr = static_cast<float>(floor_range_col[u]);
        if (fr > out_free->free_range_m[su]) out_free->free_range_m[su] = fr;
      }
    }
    for (std::size_t s = 0; s < static_cast<std::size_t>(n); ++s) {
      if (near_obs[s] < out_free->free_range_m[s]) // occluder caps the floor-confirmed range
        out_free->free_range_m[s] = near_obs[s];
    }
  }

  return scan;
}

} // namespace omninav
