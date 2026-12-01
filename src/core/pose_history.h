#pragma once

// World-frame pose ring for timestamped lookup. State and image callbacks share one thread.

#include "core/types.h"

#include <optional>
#include <vector>

namespace omninav {

class PoseHistory {
 public:
  // capacity: number of poses retained (~256 = 1.28 s at 200 Hz).
  // extrapolation_max_ns: how far past the newest sample at() may hold-latest.
  PoseHistory(std::size_t capacity, TimeNs extrapolation_max_ns);

  // Append a pose. Timestamps are expected monotonically increasing (200 Hz
  // state stream); a non-monotonic push resets the ring (defensive, counted).
  void push(const Pose2& pose_w);

  // Interpolated pose at time t (linear in x/y, shortest-arc in yaw).
  //   - t within [oldest, newest]: interpolate between bracketing samples.
  //   - t in (newest, newest + extrapolation_max]: hold newest (<=5 mm error
  //     at 1 m/s — inside the eps_stale margin).
  //   - otherwise: nullopt (caller drops the frame and counts it).
  std::optional<Pose2> at(TimeNs t_ns) const;

  std::size_t size() const { return size_; }
  bool empty() const { return size_ == 0; }
  std::uint64_t resetCount() const { return resets_; } // non-monotonic pushes seen

 private:
  std::vector<Pose2> buf_; // fixed capacity ring
  std::size_t head_{0};    // index of next write
  std::size_t size_{0};
  TimeNs extrapolation_max_ns_;
  std::uint64_t resets_{0};

  // Index of the i-th oldest element (0 <= i < size_).
  std::size_t idx(std::size_t i) const;
};

} // namespace omninav
