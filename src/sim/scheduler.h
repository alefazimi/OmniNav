#pragma once
// Deterministic per-tick plan for the 200 Hz loop (5 ms ticks): state every
// tick; one camera per 25 ms slot (each cam at 10 Hz); teleop poll ~28.6 Hz.
#include <cstdint>

struct TickPlan {
  bool emit_state;
  int render_cam;
  bool poll_teleop;
};

inline TickPlan planTick(int64_t tick) {
  const int m = static_cast<int>(tick % 20);
  const int cam = (m % 5 == 0) ? m / 5 : -1;
  return {true, cam, tick % 7 == 0};
}
