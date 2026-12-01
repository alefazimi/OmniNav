#include "core/pose_history.h"

namespace omninav {

PoseHistory::PoseHistory(std::size_t capacity, TimeNs extrapolation_max_ns)
    : buf_(capacity), extrapolation_max_ns_(extrapolation_max_ns) {}

std::size_t PoseHistory::idx(std::size_t i) const {
  // head_ points at the next write slot; oldest element is head_ - size_.
  return (head_ + buf_.size() - size_ + i) % buf_.size();
}

void PoseHistory::push(const Pose2& pose_w) {
  if (size_ > 0 && pose_w.t_ns <= buf_[idx(size_ - 1)].t_ns) {
    // Non-monotonic timestamp: defensive reset (shouldn't happen on the 200 Hz
    // stream; counted so telemetry can surface it).
    head_ = 0;
    size_ = 0;
    ++resets_;
  }
  buf_[head_] = pose_w;
  head_ = (head_ + 1) % buf_.size();
  if (size_ < buf_.size()) ++size_;
}

std::optional<Pose2> PoseHistory::at(TimeNs t_ns) const {
  if (size_ == 0) return std::nullopt;

  const Pose2& newest = buf_[idx(size_ - 1)];
  if (t_ns >= newest.t_ns) {
    // Hold-latest within the allowed extrapolation window (edge case: image
    // timestamp can lead the latest state sample by < one state period).
    if (t_ns - newest.t_ns <= extrapolation_max_ns_) return newest;
    return std::nullopt;
  }

  const Pose2& oldest = buf_[idx(0)];
  if (t_ns < oldest.t_ns) return std::nullopt; // fell off the ring

  // Walk back from newest: the query time is typically ~100 ms (≈20 samples)
  // behind, so a backwards linear scan beats binary search on average and the
  // ring is small either way.
  for (std::size_t i = size_ - 1; i > 0; --i) {
    const Pose2& a = buf_[idx(i - 1)];
    const Pose2& b = buf_[idx(i)];
    if (a.t_ns <= t_ns && t_ns <= b.t_ns) {
      const double span = static_cast<double>(b.t_ns - a.t_ns);
      const double s = span > 0 ? static_cast<double>(t_ns - a.t_ns) / span : 0.0;
      Pose2 out;
      out.x_m = a.x_m + s * (b.x_m - a.x_m);
      out.y_m = a.y_m + s * (b.y_m - a.y_m);
      out.yaw_rad = wrapToPi(a.yaw_rad + s * wrapToPi(b.yaw_rad - a.yaw_rad));
      out.t_ns = t_ns;
      return out;
    }
  }
  return std::nullopt; // unreachable if invariants hold
}

} // namespace omninav
