#pragma once

// Operator-view presets only. Never modifies mjModel/mjData, the fixed sensor
// cameras, or the independent depth renderer's mjvCamera.
#include <algorithm>
#include <mujoco/mujoco.h>

namespace omninav {

enum class ViewerPreset { kFollow, kTopDown, kOverview, kInspect };

inline const char* viewerPresetName(ViewerPreset preset) {
  switch (preset) {
    case ViewerPreset::kFollow:   return "Follow robot";
    case ViewerPreset::kTopDown:  return "Top-down";
    case ViewerPreset::kOverview: return "Scene overview";
    case ViewerPreset::kInspect:  return "Close inspection";
  }
  return "Follow robot";
}

inline void applyViewerPreset(ViewerPreset preset, const mjModel* m,
                              const mjData* d, mjvCamera* cam) {
  mjv_defaultCamera(cam);  // reset accumulated mouse adjustments too
  const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
  const bool room = preset == ViewerPreset::kOverview;
  cam->type = !room && base >= 0 ? mjCAMERA_TRACKING : mjCAMERA_FREE;
  cam->trackbodyid = !room ? base : -1;
  for (int i = 0; i < 3; ++i)
    cam->lookat[i] = !room && base >= 0 ? d->xpos[3 * base + i] : m->stat.center[i];
  cam->azimuth = 90.0;
  switch (preset) {
    case ViewerPreset::kFollow:
      cam->distance = 3.0;
      cam->elevation = -25.0;
      break;
    case ViewerPreset::kTopDown:
      cam->distance = std::max(6.0, m->stat.extent);
      cam->elevation = -90.0;
      break;
    case ViewerPreset::kOverview:
      // Sensor clipping depends on stat.extent, so large scenes retain their
      // calibrated extent and scale only this operator view from the floor.
      {
        const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
        double span = m->stat.extent;
        if (floor >= 0 && m->geom_type[floor] == mjGEOM_PLANE)
          span = std::max(span, std::max(m->geom_size[3 * floor], m->geom_size[3 * floor + 1]));
        cam->distance = std::max(6.0, 1.6 * span);
      }
      cam->azimuth = 135.0;
      cam->elevation = -55.0;
      break;
    case ViewerPreset::kInspect:
      cam->distance = 1.5;
      cam->azimuth = 135.0;
      cam->elevation = -20.0;
      break;
  }
}

}  // namespace omninav
