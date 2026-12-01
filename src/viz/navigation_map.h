#pragma once

#include "viz/console_geom.h"
#include "viz/console_state.h"
#include <algorithm>

namespace omninav {
enum class LandmarkHealth { kMissing, kStale, kFresh };
struct MapLandmark {
  Vec2 local{};
  LandmarkHealth health{LandmarkHealth::kMissing};
  bool drawable{false};
};
struct MapLandmarks { MapLandmark home, goal; };

// Local perception is ODOM in navigation. Never overlay estimated-map points
// directly or align them with simulator truth. Home stays fixed in session odom
// across replans, goal replacement and SLAM corrections.
inline MapLandmarks navigationLandmarks(const ConsoleSnapshot& f, bool stalled) {
  MapLandmarks out;
  const auto& d=f.flow.tracking;
  const bool fresh=f.flow.t_ns==f.t_ns && d.wall_fresh && !stalled &&
      !consoleStale(f.t_ns,d.t_ns,secondsToNs(0.25));
  if (d.home_valid && std::isfinite(d.home_odom.x) && std::isfinite(d.home_odom.y))
    out.home={d.home_odom,fresh ? LandmarkHealth::kFresh : LandmarkHealth::kStale,true};
  if (d.goal_valid && d.transform_valid &&
      std::isfinite(d.goal_map.x) && std::isfinite(d.goal_map.y) &&
      std::isfinite(d.odom_from_map.x_m) && std::isfinite(d.odom_from_map.y_m) &&
      std::isfinite(d.odom_from_map.yaw_rad)) {
    const auto p=bodyToWorld(d.goal_map,d.odom_from_map.yaw_rad);
    const bool tf_fresh=!consoleStale(f.t_ns,d.transform_t_ns,secondsToNs(0.5));
    out.goal={{p.x+d.odom_from_map.x_m,p.y+d.odom_from_map.y_m},
              fresh && tf_fresh ? LandmarkHealth::kFresh : LandmarkHealth::kStale,true};
  }
  return out;
}

// Fit robot and both markers with enough space for labels. Unlike manual zoom,
// fit can zoom below 15 px/m so a distant final goal is never silently excluded.
inline PanelView fitNavigationView(Vec2 home, Vec2 goal, Vec2 robot, float width, float height) {
  const double min_x=std::min({home.x,goal.x,robot.x}), max_x=std::max({home.x,goal.x,robot.x});
  const double min_y=std::min({home.y,goal.y,robot.y}), max_y=std::max({home.y,goal.y,robot.y});
  PanelView v;
  v.center_w={(min_x+max_x)/2,(min_y+max_y)/2};
  v.px_per_m=static_cast<float>(std::min({400.0,
      std::max(1.0f,width-150)/std::max(2.0,max_x-min_x),
      std::max(1.0f,height-80)/std::max(2.0,max_y-min_y)}));
  return v;
}

struct MapIndicator { Vec2 pixel{}; bool offscreen{false}; };
// Intersect a center-to-marker ray with an inset rectangle: preserves direction,
// unlike independent x/y clamping. Returns a visible edge indicator when needed.
inline MapIndicator mapIndicator(const PanelView& v, Vec2 point, float width, float height) {
  const Vec2 p=worldToPanel(v,point);
  const double hx=std::max(1.0f,width/2-18), hy=std::max(1.0f,height/2-18);
  const double dx=p.x-v.cx_px,dy=p.y-v.cy_px;
  const double scale=std::max({1.0,std::abs(dx)/hx,std::abs(dy)/hy});
  return {{v.cx_px+dx/scale,v.cy_px+dy/scale},scale>1};
}
}  // namespace omninav