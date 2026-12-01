#pragma once

// Worker-owned rolling grid. Only immutable obstacle snapshots cross threads.

#include "core/params.h"
#include "core/types.h"
#include "mapping/obstacle_snapshot.h"
#include "perception/depth_projector.h"
#include "perception/free_profile.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace omninav {

class OccupancyGrid {
 public:
  explicit OccupancyGrid(const Params& params);
  // Non-copyable: borrows a const Params& (a copy would alias it; copy-assign is
  // already impossible with a reference member). Owned once, never copied.
  OccupancyGrid(const OccupancyGrid&) = delete;
  OccupancyGrid& operator=(const OccupancyGrid&) = delete;

  // Fold one scan into the grid: for each point, bump the cell's hit
  // confidence (saturating) and stamp last_seen = scan.t_ns. MIN-pooling
  // semantics: occupancy accumulates; observation never *clears* here
  // (clearing is decay's/clearObserved's job — both below).
  void integrate(const Scan& scan);

  // Shift the rolling window so it stays centered on the robot. Cells that
  // remain inside the window KEEP their state (shift, never re-rasterize);
  // cells that fall off the edge are forgotten.
  void recenter(const Vec2& robot_w);

  // Hold cells inside r_hold. Outside it, expire them after a full TTL without a hit.
  void decay(TimeNs now_ns, const Vec2& robot_w);

  // Clear only within vertical coverage and horizontal FOV, with evidence of free range past the cell.
  std::size_t clearObserved(const FreeProfile& fp);

  // Snapshot confirmed cell centers within radius_m (inclusive). Ownership passes to the caller.
  std::unique_ptr<const ObstacleSnapshot> extract(const Pose2& robot_pose_w,
                                                  double radius_m) const;

  // Telemetry helpers (worker thread; low rate).
  std::size_t occupiedCount() const;

 private:
  struct Cell {
    std::uint8_t confidence{0}; // saturating hit count
    TimeNs last_seen{0};        // newest scan that hit this cell; decay()
                                // also refreshes it inside r_hold, which is
                                // what implements suspend + restart-on-exit
  };

  const Params& params_;
  std::vector<Cell> cells_;   // side x side, row-major
  std::vector<Cell> scratch_; // recenter shift buffer (worker thread only)
  std::size_t side_{0};       // cells per edge = grid_window_m / cell_m
  Vec2 origin_w_{};           // world position of cell (0,0) corner [m]

  // Single-writer extraction counter. Zero means no snapshot has been produced yet.
  mutable std::uint64_t next_gen_{1};

  // World point -> cell index, or -1 if outside the window.
  int cellIndex(const Vec2& p_w) const;
  // Center of cell (ix, iy) in the WORLD frame [m].
  Vec2 cellCenter(std::size_t ix, std::size_t iy) const;
  // World-offset [m] -> clamped cell index along one axis, in [0, side_-1].
  long clampIdx(double offset_m) const;
};

} // namespace omninav
