#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace omninav {

inline double parseStartupDelay(const std::string& text) {
  std::size_t used = 0;
  const double seconds = std::stod(text, &used);
  if (used != text.size() || !std::isfinite(seconds) || seconds < 0)
    throw std::invalid_argument("startup delay must be finite and nonnegative");
  return seconds;
}

struct GuiFrame {
  std::int64_t ticks{0};
  double wall_dt_s{0};
  double startup_remaining_s{0};
  bool started{false};
};

// GUI-only wall pacing. Call every render frame, including during startup;
// physics remains fixed-dt and headless stepping is entirely unaffected.
class GuiPacing {
 public:
  using Clock = std::chrono::steady_clock;
  GuiPacing(double delay_s, Clock::time_point now)
      : delay_s_(delay_s), start_(now), last_(now), pending_(delay_s > 0) {
    if (!std::isfinite(delay_s) || delay_s < 0)
      throw std::invalid_argument("startup delay must be finite and nonnegative");
  }

  GuiFrame next(Clock::time_point now) {
    GuiFrame frame;
    const auto dt = now - last_;
    last_ = now;
    if (pending_) {
      frame.startup_remaining_s = std::max(
          0.0, delay_s_ - std::chrono::duration<double>(now - start_).count());
      accum_ns_ = 0;
      if (frame.startup_remaining_s == 0) {
        pending_ = false;
        frame.started = true;
      }
      // Also discard the boundary frame: never charge hold time to physics,
      // even if the user dragged/minimized the window across the deadline.
      return frame;
    }
    frame.wall_dt_s = std::chrono::duration<double>(dt).count();
    accum_ns_ += std::chrono::duration_cast<std::chrono::nanoseconds>(dt).count();
    const auto raw = accum_ns_ / kTickNs;
    frame.ticks = std::min(raw, kMaxTicksPerFrame);
    // Preserve fractional ticks, but discard stall backlog beyond 200 ms.
    accum_ns_ = raw > kMaxTicksPerFrame ? 0 : accum_ns_ - frame.ticks * kTickNs;
    return frame;
  }

 private:
  static constexpr std::int64_t kTickNs = 5'000'000;
  static constexpr std::int64_t kMaxTicksPerFrame = 40;
  double delay_s_;
  Clock::time_point start_, last_;
  bool pending_;
  std::int64_t accum_ns_{0};
};

}  // namespace omninav