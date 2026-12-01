#include "mapping/occupancy_grid.h"

#include <algorithm>
#include <cmath>

namespace omninav {

OccupancyGrid::OccupancyGrid(const Params& params) : params_(params) {
  side_ = static_cast<std::size_t>(
      std::ceil(params_.grid_window_m / params_.cell_m));
  cells_.assign(side_ * side_, Cell{});
  // Window starts centered on the world origin; first recenter() fixes it.
  origin_w_ = Vec2{-0.5 * params_.grid_window_m, -0.5 * params_.grid_window_m};
}

int OccupancyGrid::cellIndex(const Vec2& p_w) const {
  // NaN/inf world coords (e.g. a corrupt pose upstream) must be a clean
  // reject, not UB: (long)floor(NaN) is undefined — on this toolchain it
  // yields 0, which would silently bump cell (0,0).
  if (!std::isfinite(p_w.x) || !std::isfinite(p_w.y)) return -1;
  // floor, not int-cast: world coords go negative.
  const long ix =
      static_cast<long>(std::floor((p_w.x - origin_w_.x) / params_.cell_m));
  const long iy =
      static_cast<long>(std::floor((p_w.y - origin_w_.y) / params_.cell_m));
  const long side = static_cast<long>(side_);
  if (ix < 0 || iy < 0 || ix >= side || iy >= side) return -1;
  return static_cast<int>(iy * side + ix);
}

long OccupancyGrid::clampIdx(double offset_m) const {
  const long i = static_cast<long>(std::floor(offset_m / params_.cell_m));
  return std::min(std::max(i, 0L), static_cast<long>(side_) - 1);
}

Vec2 OccupancyGrid::cellCenter(std::size_t ix, std::size_t iy) const {
  return Vec2{origin_w_.x + (static_cast<double>(ix) + 0.5) * params_.cell_m,
              origin_w_.y + (static_cast<double>(iy) + 0.5) * params_.cell_m};
}

void OccupancyGrid::integrate(const Scan& scan) {
  // Hits accumulate per point, not per frame: multiple points may confirm the same cell.
  for (const Vec2& p : scan.pts_world) {
    const int i = cellIndex(p);
    if (i < 0) continue;
    Cell& c = cells_[static_cast<std::size_t>(i)];
    if (c.confidence < params_.confidence_max) ++c.confidence;
    if (scan.t_ns > c.last_seen) c.last_seen = scan.t_ns;
  }
}

void OccupancyGrid::recenter(const Vec2& robot_w) {
  if (!std::isfinite(robot_w.x) || !std::isfinite(robot_w.y)) return;
  // Shift whole cells to preserve world alignment. Newly exposed cells start empty.
  const double half = 0.5 * params_.grid_window_m;
  const long sx = static_cast<long>(
      std::floor((robot_w.x - half - origin_w_.x) / params_.cell_m));
  const long sy = static_cast<long>(
      std::floor((robot_w.y - half - origin_w_.y) / params_.cell_m));
  if (sx == 0 && sy == 0) return;

  // Index-direction derivation: a world point p has old index ox = (p −
  // origin_old)/cell; after the origin advances by +s cells its new index is
  // nx = ox − s, so new(ix,iy) = old(ix+sx, iy+sy).  Source coordinates
  // outside [0, side) are clipped — they have scrolled off the window.
  scratch_.assign(cells_.size(), Cell{});
  const long side = static_cast<long>(side_);
  for (long iy = 0; iy < side; ++iy) {
    const long oy = iy + sy; // source row in the OLD window
    if (oy < 0 || oy >= side) continue;
    for (long ix = 0; ix < side; ++ix) {
      const long ox = ix + sx;
      if (ox < 0 || ox >= side) continue;
      scratch_[static_cast<std::size_t>(iy * side + ix)] =
          cells_[static_cast<std::size_t>(oy * side + ox)];
    }
  }
  cells_.swap(scratch_);
  origin_w_.x += static_cast<double>(sx) * params_.cell_m;
  origin_w_.y += static_cast<double>(sy) * params_.cell_m;
}

void OccupancyGrid::decay(TimeNs now_ns, const Vec2& robot_w) {
  // Refresh held cells so TTL starts at exit, not when the robot entered the blind zone.
  const double r_hold_sq = params_.r_hold_m * params_.r_hold_m;
  for (std::size_t iy = 0; iy < side_; ++iy) {
    for (std::size_t ix = 0; ix < side_; ++ix) {
      Cell& c = cells_[iy * side_ + ix];
      if (c.confidence == 0) continue;
      const Vec2 p = cellCenter(ix, iy);
      const double dx = p.x - robot_w.x;
      const double dy = p.y - robot_w.y;
      if (dx * dx + dy * dy <= r_hold_sq) {
        // Held: blind zones are all near-field. max mirrors integrate's
        // monotonic-last_seen guard — an out-of-timestamp-order frame must
        // not move the clock backward.
        c.last_seen = std::max(c.last_seen, now_ns);
      } else if (now_ns > c.last_seen && now_ns - c.last_seen > params_.ttl_ns) {
        // ordering guard: out-of-timestamp-order frames are a no-op here
        // regardless of TimeNs signedness — no false expiry
        c = Cell{}; // expired: releases pushed obstacles
      }
    }
  }
}

std::size_t OccupancyGrid::clearObserved(const FreeProfile& fp) {
  if (!params_.clear_enabled) return 0;
  if (!std::isfinite(fp.origin_w.x) || !std::isfinite(fp.origin_w.y)) return 0;
  const int n = static_cast<int>(fp.free_range_m.size());
  if (n <= 0) return 0;
  const double cr = params_.clear_range_m;
  const double margin = params_.clear_margin_m;

  // Sweep only the bounding box of clear_range around the CAMERA origin, clamped
  // to the window (same pattern as extract). origin_w_ is the grid window origin.
  const long ix0 = clampIdx(fp.origin_w.x - cr - origin_w_.x);
  const long ix1 = clampIdx(fp.origin_w.x + cr - origin_w_.x);
  const long iy0 = clampIdx(fp.origin_w.y - cr - origin_w_.y);
  const long iy1 = clampIdx(fp.origin_w.y + cr - origin_w_.y);

  std::size_t freed = 0;
  for (long iy = iy0; iy <= iy1; ++iy) {
    for (long ix = ix0; ix <= ix1; ++ix) {
      Cell& c = cells_[static_cast<std::size_t>(iy) * side_ +
                       static_cast<std::size_t>(ix)];
      if (c.confidence == 0) continue;
      const Vec2 p = cellCenter(static_cast<std::size_t>(ix),
                                static_cast<std::size_t>(iy));
      const double dx = p.x - fp.origin_w.x, dy = p.y - fp.origin_w.y;
      const double d = std::hypot(dx, dy);
      if (d < fp.cover_from_m || d > cr) continue;          // gate 2 + range
      const double rel = wrapToPi(std::atan2(dy, dx) - fp.forward_bearing_w);
      if (std::fabs(rel) > fp.half_hfov_rad) continue;      // gate 1 (FOV/seam)
      // Sector via FreeProfile::sectorOf — same formula as depth_projector
      // producer (guaranteed by sharing the method; drift here = false-clear).
      // rel here and perception's atan((cx-u)/fx) both measure CCW-from-axis,
      // so a cell reads its own sector's range, never a neighbour's.
      const int s = fp.sectorOf(rel);
      if (d + margin < static_cast<double>(fp.free_range_m[static_cast<std::size_t>(s)])) {
        const int dec = params_.clear_decrement;            // gate 3 (saw past)
        c.confidence =
            (c.confidence > dec) ? static_cast<std::uint8_t>(c.confidence - dec) : 0;
        if (c.confidence < params_.hit_confirm) { c = Cell{}; ++freed; }
      }
    }
  }
  return freed;
}

std::unique_ptr<const ObstacleSnapshot> OccupancyGrid::extract(
    const Pose2& robot_pose_w, double radius_m) const {
  auto snap = std::make_unique<ObstacleSnapshot>();
  snap->built_at_ns = robot_pose_w.t_ns;
  // Stamped before the corrupt-pose early-out below: an empty snapshot is still
  // a distinct extraction, and a reader tracking gen must see it as one rather
  // than as "same snapshot as last tick".
  snap->gen = next_gen_++;

  if (!std::isfinite(robot_pose_w.x_m) || !std::isfinite(robot_pose_w.y_m)) {
    return snap; // empty: a corrupt pose must not index the grid
  }

  // Sweep only the bounding box of the radius, clamped to the window.
  // A robot far outside the window degenerates the sweep to a clamped edge
  // strip whose cells all fail the r² check below — safe without a special case.
  const long ix0 = clampIdx(robot_pose_w.x_m - radius_m - origin_w_.x);
  const long ix1 = clampIdx(robot_pose_w.x_m + radius_m - origin_w_.x);
  const long iy0 = clampIdx(robot_pose_w.y_m - radius_m - origin_w_.y);
  const long iy1 = clampIdx(robot_pose_w.y_m + radius_m - origin_w_.y);
  const double r_sq = radius_m * radius_m;

  for (long iy = iy0; iy <= iy1; ++iy) {
    for (long ix = ix0; ix <= ix1; ++ix) {
      const Cell& c = cells_[static_cast<std::size_t>(iy) * side_ +
                             static_cast<std::size_t>(ix)];
      if (c.confidence < params_.hit_confirm) continue;
      const Vec2 p = cellCenter(static_cast<std::size_t>(ix),
                                static_cast<std::size_t>(iy));
      const double dx = p.x - robot_pose_w.x_m;
      const double dy = p.y - robot_pose_w.y_m;
      if (dx * dx + dy * dy <= r_sq) snap->pts_world.push_back(p);
    }
  }
  return snap;
}

std::size_t OccupancyGrid::occupiedCount() const {
  std::size_t n = 0;
  for (const Cell& c : cells_) {
    if (c.confidence >= params_.hit_confirm) ++n;
  }
  return n;
}

} // namespace omninav
