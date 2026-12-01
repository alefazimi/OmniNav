#pragma once

#include "core/types.h"

namespace omninav {
// -1 is missing; a legitimate frame at simulation time zero is not missing.
inline bool consoleStale(TimeNs now, TimeNs stamp, TimeNs limit) {
  return stamp < 0 || now < stamp || now - stamp > limit;
}
inline const char* consoleModeName(int mode) {
  // Mirrors core-facing FilterMode ordinals; viz must not include control/.
  switch (mode) {
    case 0: return "Passthrough";
    case 1: return "Nominal";
    case 2: return "Limited";
    case 3: return "Frozen";
    default: return "Unknown";
  }
}
}  // namespace omninav
