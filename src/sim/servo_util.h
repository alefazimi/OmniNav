#pragma once
// Firmware-style servo target shaping. Pure math, no MuJoCo.

// Move `current` toward `target` by at most `max_step` (>= 0; caller's units,
// here rad with max_step = rate_limit_radps * dt_s). Lands exactly on `target`
// when within reach — no overshoot, no residual creep.
inline double slewToward(double current, double target, double max_step) {
  const double delta = target - current;
  if (delta > max_step)  return current + max_step;
  if (delta < -max_step) return current - max_step;
  return target;
}
