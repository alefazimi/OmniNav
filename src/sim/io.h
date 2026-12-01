#pragma once
// Plant callbacks run in order on one thread. Copy borrowed messages/buffers to retain them.
#include <cstdint>

#include "core/messages.h"

// Preserve the plant's unqualified names for shared messages.
using omninav::DepthFrame;
using omninav::OperatorCmd;
using omninav::RobotState;
using omninav::Twist;

class CommandSource {                          // teleop / scripted seam
 public:
  virtual ~CommandSource() = default;
  virtual bool poll(int64_t t_ns, OperatorCmd* out) = 0;  // true if new cmd
};
