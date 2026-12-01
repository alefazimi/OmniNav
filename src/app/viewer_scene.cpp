#include "app/viewer_scene.h"
#include "app/viewer_camera.h"
#include <cmath>
#include <cstdio>

namespace omninav {

struct ViewerScene::Impl {
  GLFWwindow* window;
  const mjModel* model;
  mjData* data;
  mjvScene scene;
  mjrContext context;
  mjvCamera camera;
  mjvOption options;
  ViewerPreset preset = ViewerPreset::kFollow;
  bool left = false, right = false, show_help = true;
  double last_x = 0.0, last_y = 0.0;

  static Impl& get(GLFWwindow* w) { return *static_cast<Impl*>(glfwGetWindowUserPointer(w)); }

  Impl(GLFWwindow* w, const mjModel* m, mjData* d) : window(w), model(m), data(d) {
    mjv_defaultScene(&scene);
    mjv_makeScene(model, &scene, 2000);
    applyViewerPreset(preset, model, data, &camera);
    mjv_defaultOption(&options);
    mjr_defaultContext(&context);
    mjr_makeContext(model, &context, mjFONTSCALE_100);

    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, [](GLFWwindow* w, int key, int, int action, int) {
      if (action != GLFW_PRESS) return;
      auto& v = get(w);
      switch (key) {
        case GLFW_KEY_1: v.preset = ViewerPreset::kFollow; break;
        case GLFW_KEY_2: v.preset = ViewerPreset::kTopDown; break;
        case GLFW_KEY_3: v.preset = ViewerPreset::kOverview; break;
        case GLFW_KEY_4: v.preset = ViewerPreset::kInspect; break;
        case GLFW_KEY_R: break;  // Reset the camera, not the robot.
        case GLFW_KEY_H: v.show_help = !v.show_help; return;
        default: return;  // Teleop polls its keys independently.
      }
      applyViewerPreset(v.preset, v.model, v.data, &v.camera);
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int button, int action, int) {
      auto& v = get(w);
      if (button == GLFW_MOUSE_BUTTON_LEFT) v.left = action == GLFW_PRESS;
      if (button == GLFW_MOUSE_BUTTON_RIGHT) v.right = action == GLFW_PRESS;
      glfwGetCursorPos(w, &v.last_x, &v.last_y);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow* w, double x, double y) {
      auto& v = get(w);
      if (!v.left && !v.right) return;
      const double dx = x - v.last_x, dy = y - v.last_y;
      v.last_x = x; v.last_y = y;
      int height;
      glfwGetWindowSize(w, nullptr, &height);
      if (height > 0) mjv_moveCamera(v.model, v.left ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V,
                                     dx / height, dy / height, &v.scene, &v.camera);
    });
    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double y) {
      auto& v = get(w);
      mjv_moveCamera(v.model, mjMOUSE_ZOOM, 0, -0.05 * y, &v.scene, &v.camera);
    });
  }

  ~Impl() {
    glfwSetKeyCallback(window, nullptr);
    glfwSetMouseButtonCallback(window, nullptr);
    glfwSetCursorPosCallback(window, nullptr);
    glfwSetScrollCallback(window, nullptr);
    glfwSetWindowUserPointer(window, nullptr);
    glfwMakeContextCurrent(window);
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
  }
};

ViewerScene::ViewerScene(GLFWwindow* window, const mjModel* model, mjData* data)
    : impl_(std::make_unique<Impl>(window, model, data)) {}
ViewerScene::~ViewerScene() = default;

void ViewerScene::render(bool avoidance, double remaining) {
  auto& v = *impl_;
  int width, height;
  glfwGetFramebufferSize(v.window, &width, &height);
  mjrRect vp{0, 0, width, height};
  mjv_updateScene(v.model, v.data, &v.options, nullptr, &v.camera, mjCAT_ALL, &v.scene);
  // The plant's depth renderer can leave its offscreen FBO bound in this context.
  mjr_setBuffer(mjFB_WINDOW, &v.context);
  mjr_render(vp, &v.scene, &v.context);
  if (remaining > 0 && width > 0 && height > 0) {
    char countdown[192];
    std::snprintf(countdown, sizeof(countdown), "STARTUP HOLD: %.0f s remaining\nPhysics / simulation clock paused\nView controls live", std::ceil(remaining));
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMRIGHT, vp, countdown, "", &v.context);
  }
  if (v.show_help && width > 0 && height > 0) {
    char view[256];
    std::snprintf(view, sizeof(view), "%s\n%s\n\nW / S\nA / D\nQ / E\nShift\n1 / 2 / 3 / 4\nR\nMouse\nH / Esc",
                  viewerPresetName(v.preset), avoidance ? "Avoidance enabled" : "RAW TELEOP - avoidance disabled");
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, vp, view,
                "Mouse-adjustable view\n\n\nForward / back\nLeft / right\nYaw left / right\nBoost\nFollow / top / room / inspect\nReset current camera\nOrbit / pan / scroll zoom\nHide help / quit", &v.context);
  }
  glfwSwapBuffers(v.window);
}

}  // namespace omninav