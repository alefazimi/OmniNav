#pragma once

// Read-only world-frame overlays; never used by mapping or control.

#include "core/types.h"
#include "perception/camera_model.h"

#include <vector>

namespace omninav {

// Draw the oriented footprint and heading at T_WB (body in world).
std::vector<std::vector<Vec2>> robotMarkerStrips(const Pose2& T_WB,
                                                 double half_x_m,
                                                 double half_y_m);

// Closed world-frame wedge from the ground-projected mount through the image-edge bearings.
std::vector<Vec2> cameraFovWedge(const Pose2& T_WB, const CameraModel& cam,
                                 CamId id, double img_width_px, double range_m,
                                 int arc_samples);

} // namespace omninav
