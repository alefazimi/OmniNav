#include "viz/console_window.h"

// SWNAV_CONSOLE=OFF stub: no ImGui/GLFW window is built. makeConsole returns
// null; src/app/simulator_main.cpp treats a null console as "no console" (best-effort UI,
// not a hard requirement) and prints a one-line notice. Mirrors
// viz/telemetry_off.cpp.
namespace omninav {

std::unique_ptr<Console> makeConsole(const ConsoleConfig& cfg,
                                     const Params& params) {
  (void)cfg;
  (void)params;
  return nullptr;
}

}  // namespace omninav
