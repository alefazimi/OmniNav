#pragma once
// EGL pbuffer OpenGL context for offscreen MuJoCo depth rendering.
// Headless-only: do NOT mix with the GLFW context used by src/app/simulator_main.cpp.
#include <EGL/egl.h>

class EglContext {
 public:
  // Creates a surfaceless (pbuffer 424x240) EGL/OpenGL context and makes it current.
  // Every EGL call is error-checked; throws std::runtime_error with the eglGetError
  // code on failure (format: "EglContext: <call> failed, err=0x<hex>").
  EglContext();
  ~EglContext();
  EglContext(const EglContext&) = delete;
  EglContext& operator=(const EglContext&) = delete;

 private:
  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLSurface surface_ = EGL_NO_SURFACE;
  EGLContext context_ = EGL_NO_CONTEXT;
};
