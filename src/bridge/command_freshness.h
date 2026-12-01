#pragma once
#include "core/types.h"
#include <chrono>

namespace omninav {

// Sender stamps use simulation time. Receive age uses a different, monotonic
// wall clock: a paused simulation cannot keep an old intent alive indefinitely.
inline bool commandFresh(TimeNs now, TimeNs stamp, std::chrono::steady_clock::duration age) {
  return stamp > 0 && now >= stamp && now-stamp <= 250000000LL &&
         age <= std::chrono::seconds(1);
}

} // namespace omninav