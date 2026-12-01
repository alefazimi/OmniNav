#pragma once

// Operator dashboard geometry, in pixels relative to the scrollable canvas.

#include "core/types.h"
#include <algorithm>
#include <cmath>

namespace omninav {

struct LayoutRect { float x{0.0f}, y{0.0f}, w{0.0f}, h{0.0f}; };  // [px], y-down

// Determine content BEFORE BeginChild, from the unscrolled viewport. Feeding
// last frame's GetContentRegionAvail() back into content size makes scrollbars
// appear/disappear every frame. Account for coupled axes (one bar may require
// the other) and round down so fractional panel edges cannot overflow by 1 px.
inline LayoutRect dashboardCanvas(float width, float height, float scrollbar) {
  bool horizontal = width < 900.0f, vertical = height < 680.0f;
  for (int i = 0; i < 2; ++i) {
    horizontal = width - (vertical ? scrollbar : 0.0f) < 900.0f;
    vertical = height - (horizontal ? scrollbar : 0.0f) < 680.0f;
  }
  return {0, 0, std::max(900.0f, std::floor(width - (vertical ? scrollbar : 0.0f))),
          std::max(680.0f, std::floor(height - (horizontal ? scrollbar : 0.0f)))};
}

struct DashboardLayout {
  LayoutRect map, detail, lower_left, lower_right, status;
};
// Operator: local map / cameras above compact flow / Motion tables + health.
// The UI supplies a scrollable >=900x680 canvas on smaller windows.
inline DashboardLayout dashboardLayout(float width, float height) {
  const float w = std::max(900.0f, width), h = std::max(680.0f, height);
  const float left = (w - 8) * 0.62f;
  const float body_h = h - 64;
  const float top = (body_h - 8) * 0.58f;
  return {{0, 0, left, top}, {left + 8, 0, w - left - 8, top},
          {0, top + 8, left, body_h - top - 8},
          {left + 8, top + 8, w - left - 8, body_h - top - 8},
          {0,body_h+8,w,56.0f}};
}

// Letterbox a content_w x content_h image into cell, preserving aspect,
// centered (no crop, no stretch). scale = min(cell.w/content_w, cell.h/content_h).
inline LayoutRect aspectFitRect(const LayoutRect& cell, float content_w,
                                float content_h) {
  const float sx = cell.w / content_w, sy = cell.h / content_h;
  const float s = sx < sy ? sx : sy;
  const float w = content_w * s, h = content_h * s;
  return {cell.x + 0.5f * (cell.w - w), cell.y + 0.5f * (cell.h - h), w, h};
}

}  // namespace omninav
