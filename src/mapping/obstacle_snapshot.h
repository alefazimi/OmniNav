#pragma once

// Immutable after publication. World-frame points let control use the current pose.

#include "core/types.h"

#include <cstdint>
#include <vector>

namespace omninav {

struct ObstacleSnapshot {
  std::vector<Vec2> pts_world;  // occupied-cell centers within snapshot_radius [m]
  std::uint64_t gen{0};         // Per-grid extraction ID; zero means never extracted.
  TimeNs built_at_ns{0};        // Pose time, not ID: held poses can repeat a timestamp.
};

} // namespace omninav
