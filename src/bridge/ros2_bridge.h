#pragma once

// ROS-free composition seam. The bridge is an optional read-only tap; it never
// receives commands or supplies state to collision avoidance / estimation.
#include "core/messages.h"
#include "core/params.h"
#include <array>
#include <memory>

namespace omninav {

struct VisualizationTruth {
  RobotState planar{};
  double z_m{0.0};
  std::array<double, 4> orientation_wxyz{1.0, 0.0, 0.0, 0.0};
  ModuleFeedback joints{};
  std::uint64_t obstacle_contact_samples{0}; // evaluation only; cumulative physics samples
};

class Ros2Bridge {
 public:
  virtual ~Ros2Bridge() = default;
  // Single producer (simulation callback thread). State is decimated to 50 Hz;
  // depth captures include an exact-time truth pose, independently of cadence.
  virtual void onState(const VisualizationTruth& truth) = 0;
  // Copies transient pixels before returning; no ROS conversion/publication here.
  virtual void onDepth(const DepthFrame& frame, const VisualizationTruth& truth) = 0;
};

// Throws when explicitly requested from a non-ROS build. No ROS init otherwise.
std::unique_ptr<Ros2Bridge> makeRos2Bridge(const Params& params);

} // namespace omninav