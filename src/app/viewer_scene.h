#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <memory>

namespace omninav {

// Viewer GL objects and mouse/key bindings. The external window, model and
// data outlive this object. The operator camera never alters depth rendering.
class ViewerScene {
 public:
  ViewerScene(GLFWwindow* window, const mjModel* model, mjData* data);
  ~ViewerScene();
  void render(bool avoidance, double startup_remaining_s);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace omninav