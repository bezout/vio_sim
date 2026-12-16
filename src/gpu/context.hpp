#pragma once
#ifdef VIOSIM_HAVE_EGL_OPENGL
#include <EGL/egl.h>

namespace vio::gpu {

class Context {
public:
    Context();
    ~Context();
    Context(const Context&)=delete;
    Context& operator=(const Context&)=delete;
    bool activate() const noexcept { return eglMakeCurrent(display,surface,surface,context); }
private:
    EGLDisplay display=EGL_NO_DISPLAY;
    EGLContext context=EGL_NO_CONTEXT;
    EGLSurface surface=EGL_NO_SURFACE;
};

// Restore the calling thread's bindings, including an external GUI context.
class CurrentContext {
public:
    explicit CurrentContext(const Context&);
    ~CurrentContext();
    CurrentContext(const CurrentContext&)=delete;
    CurrentContext& operator=(const CurrentContext&)=delete;
private:
    EGLDisplay display=eglGetCurrentDisplay();
    EGLContext context=eglGetCurrentContext();
    EGLSurface draw=eglGetCurrentSurface(EGL_DRAW);
    EGLSurface read=eglGetCurrentSurface(EGL_READ);
};

} // namespace vio::gpu
#endif
