#pragma once

#include "viz/console_window.h"
#include <GLFW/glfw3.h>
#include <stdexcept>

namespace omninav {

// Construct before the plant so its external depth context outlives the plant
// even on an exception. Destroy the console only after its telemetry callers.
class DesktopWindows {
 public:
  DesktopWindows() {
    if (!glfwInit()) throw std::runtime_error("glfwInit failed");
    viewer_ = glfwCreateWindow(1280, 900, "OmniNav — MuJoCo Simulator", nullptr, nullptr);
    if (!viewer_) {
      glfwTerminate();
      throw std::runtime_error("window failed");
    }
    glfwMakeContextCurrent(viewer_);
    glfwSwapInterval(1);
  }
  DesktopWindows(const DesktopWindows&) = delete;
  DesktopWindows& operator=(const DesktopWindows&) = delete;
  ~DesktopWindows() {
    console_.reset();
    glfwDestroyWindow(viewer_);
    glfwTerminate();
  }

  GLFWwindow* viewer() const { return viewer_; }
  Console* openConsole(const ConsoleConfig& config, const Params& params) {
    console_ = makeConsole(config, params);
    // The console constructor selects its own context. Depth and viewer GL
    // resources must subsequently be allocated in the simulator's context.
    glfwMakeContextCurrent(viewer_);
    return console_.get();
  }
 private:
  GLFWwindow* viewer_ = nullptr;
  std::unique_ptr<Console> console_;
};

} // namespace omninav