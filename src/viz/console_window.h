#pragma once

// Main-thread GLFW/ImGui console; sink() exposes the owned telemetry sink.

#include "core/params.h"
#include "core/types.h"
#include "viz/telemetry.h"

#include <memory>
#include <string>

namespace omninav {

struct ConsoleConfig {
  std::string title{"OmniNav — Operator Console"};
  std::string scene;
  bool navigation{false};  // local perception frame: odom in NAV, world in teleop
  TimeNs stale_after_ns{secondsToNs(0.5)};  // panel greys out past this age
};

class Console {
 public:
  virtual ~Console() = default;
  virtual Telemetry* sink() = 0;      // the ConsoleSink, to tee
  virtual void setStartupRemaining(double) {}  // display-only, main thread
  virtual void render() = 0;          // main thread, after the sim swap
  virtual bool shouldClose() const = 0;
};

// Real impl in console_window.cpp; null-returning stub in console_off.cpp.
// Constructs window B (GLFW must already be initialized by the sim). Throws
// on window/GL/ImGui init failure -- fail loud (a requested console that
// cannot build is a config error, not a silent downgrade), matching the
// Rerun-spawn convention.
std::unique_ptr<Console> makeConsole(const ConsoleConfig& cfg,
                                     const Params& params);

}  // namespace omninav
