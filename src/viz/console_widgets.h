#pragma once
#include "viz/console_state.h"

namespace omninav {
// ImGui-only content components. Caller owns child-window layout and snapshots.
void consoleMotion(const ConsoleSnapshot& f);
void consoleFlow(const ConsoleSnapshot& f);
void consoleHealthStrip(const ConsoleSnapshot& f);
}  // namespace omninav
