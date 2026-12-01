#pragma once

// Circular-footprint baseline: limit translation along the command direction; cap yaw independently.

#include "core/params.h"
#include "control/safety_filter.h"

namespace omninav {

class SpeedLimiter final : public SafetyFilter {
 public:
  explicit SpeedLimiter(const Params& params);
  // Non-copyable: borrows a const Params& reference; owned via unique_ptr.
  SpeedLimiter(const SpeedLimiter&) = delete;
  SpeedLimiter& operator=(const SpeedLimiter&) = delete;

  // Limit speed to available corridor distance / (reaction time + tracking lag).
  FilterOutput filter(const FilterInput& in) override;

 private:
  const Params& params_;
};

} // namespace omninav
