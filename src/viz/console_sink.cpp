#include "viz/console_sink.h"

#include <cstring>

namespace omninav {

void ConsoleSink::logObstacleView(CamId cam, const float* depth,
                                  std::size_t w, std::size_t h, TimeNs t_ns) {
  rgb_.resize(3 * w * h);  // no-op after the first frame
  obstacleViewRGB(depth, w, h, view_spec_, rgb_.data());
  state_.panel(cam).write(rgb_.data(), w, h, t_ns);
}

void ConsoleSink::logWorldStrips2D(
    const char* entity_path,
    const std::vector<std::vector<Vec2>>& strips_world, std::uint32_t,
    TimeNs) {
  // Two overlay families share this hook: the robot footprint marker (one
  // logWorldStrips2D per frame) and the per-camera FOV wedges (one per camera,
  // path "perception/fov/<camName>"). Route by entity-path; FOV is keyed per
  // camera so each is independent latest-value.
  if (std::strncmp(entity_path, "map/robot_marker", 16) == 0) {
    state_.setRobotMarker(strips_world);
  } else if (std::strncmp(entity_path, "perception/fov/", 15) == 0) {
    const char* suffix = entity_path + 15;  // after "perception/fov/"
    for (int c = 0; c < kNumCams; ++c) {
      const CamId cam = static_cast<CamId>(c);
      if (std::strcmp(suffix, camName(cam)) == 0) {
        state_.setFov(cam, strips_world.empty() ? std::vector<Vec2>{}
                                                : strips_world.front());
        break;
      }
    }
  }
}

}  // namespace omninav
