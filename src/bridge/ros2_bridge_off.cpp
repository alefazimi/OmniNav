#include "bridge/navigation_gateway.h"
#include "bridge/ros2_bridge.h"
#include <stdexcept>

namespace omninav {
std::unique_ptr<NavigationGateway> makeNavigationGateway(const Params&) {
  throw std::runtime_error("--navigation requires a SWNAV_ROS2=ON build");
}
std::unique_ptr<Ros2Bridge> makeRos2Bridge(const Params&) {
  throw std::runtime_error("--ros2 requires a build configured with -DSWNAV_ROS2=ON");
}
} // namespace omninav