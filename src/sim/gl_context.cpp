#include "sim/gl_context.h"
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
std::string hexErr(EGLint e) {
  std::ostringstream os;
  os << "0x" << std::uppercase << std::hex << e;
  return os.str();
}
} // namespace

// EGL_DEFAULT_DISPLAY is shared process-wide; terminate it only after the last user exits.
static int g_display_refcount = 0;

EglContext::EglContext() {
  display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (display_ == EGL_NO_DISPLAY)
    throw std::runtime_error("EglContext: eglGetDisplay failed, err=" + hexErr(eglGetError()));

  if (g_display_refcount == 0) {
    EGLint major = 0, minor = 0;
    if (!eglInitialize(display_, &major, &minor))
      throw std::runtime_error("EglContext: eglInitialize failed, err=" + hexErr(eglGetError()));
  }
  ++g_display_refcount;  // this instance now holds a reference on the shared display

  const EGLint attribs[] = {
    EGL_SURFACE_TYPE,    EGL_PBUFFER_BIT,
    EGL_RED_SIZE,        8,
    EGL_GREEN_SIZE,      8,
    EGL_BLUE_SIZE,       8,
    EGL_ALPHA_SIZE,      8,
    EGL_DEPTH_SIZE,      24,
    EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
    EGL_NONE
  };
  EGLConfig config = nullptr;
  EGLint n_config = 0;
  if (!eglChooseConfig(display_, attribs, &config, 1, &n_config) || n_config == 0)
    throw std::runtime_error("EglContext: eglChooseConfig failed (n=" +
                             std::to_string(n_config) + "), err=" + hexErr(eglGetError()));

  const EGLint pb_attribs[] = {EGL_WIDTH, 424, EGL_HEIGHT, 240, EGL_NONE};
  surface_ = eglCreatePbufferSurface(display_, config, pb_attribs);
  if (surface_ == EGL_NO_SURFACE)
    throw std::runtime_error("EglContext: eglCreatePbufferSurface failed, err=" + hexErr(eglGetError()));

  if (!eglBindAPI(EGL_OPENGL_API))
    throw std::runtime_error("EglContext: eglBindAPI failed, err=" + hexErr(eglGetError()));

  const EGLint ctx_attribs[] = {EGL_NONE};
  context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, ctx_attribs);
  if (context_ == EGL_NO_CONTEXT)
    throw std::runtime_error("EglContext: eglCreateContext failed, err=" + hexErr(eglGetError()));

  if (!eglMakeCurrent(display_, surface_, surface_, context_))
    throw std::runtime_error("EglContext: eglMakeCurrent failed, err=" + hexErr(eglGetError()));
}

EglContext::~EglContext() {
  if (display_ != EGL_NO_DISPLAY) {
    eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    // Surface/context are per-instance resources: always destroy ours.
    if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
    if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
    // The display is shared: only the last live EglContext terminates it.
    if (--g_display_refcount == 0) eglTerminate(display_);
  }
}
