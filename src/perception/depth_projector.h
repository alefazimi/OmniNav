#pragma once

// Project a depth frame into a world-frame obstacle scan on the perception worker.

#include "core/params.h"
#include "core/types.h"
#include "perception/camera_model.h"
#include "perception/free_profile.h"

#include <cstddef>
#include <vector>

namespace omninav {

// Per-frame output: obstacle points in the WORLD frame at the image timestamp.
// Points are emitted in ascending image-column order — consumers must not rely
// on it (unspecified by contract).
struct Scan {
  std::vector<Vec2> pts_world; // height-band filtered, column-min reduced [m]
  TimeNs t_ns{0};              // image header timestamp
  CamId cam_id{CamId::kFront};
};

class DepthProjector {
 public:
  DepthProjector(const Params& params, const CameraModel& camera);
  // Non-copyable: borrows const Params&/CameraModel& references; owned once.
  DepthProjector(const DepthProjector&) = delete;
  DepthProjector& operator=(const DepthProjector&) = delete;

  // Keep the nearest in-band, non-self return per column; averaging can erase thin obstacles.
  // Transform using the pose at image time, not the latest pose. Width and height must match
  // the configured intrinsics; the caller validates the buffer.
  Scan process(CamId cam, const float* depth, std::size_t width,
               std::size_t height, TimeNs t_image_ns,
               const Pose2& T_WB_at_image,
               FreeProfile* out_free = nullptr) const;

 private:
  const Params& params_;
  const CameraModel& camera_;
};

} // namespace omninav
