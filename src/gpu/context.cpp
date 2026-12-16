#include "context.hpp"
#ifdef VIOSIM_HAVE_EGL_OPENGL
#include <EGL/eglext.h>
#include <stdexcept>

namespace vio::gpu {
namespace {
struct SharedDisplay {
    EGLDisplay handle=EGL_NO_DISPLAY;
    SharedDisplay() {
        EGLint major=0,minor=0;
#ifdef EGL_PLATFORM_SURFACELESS_MESA
        auto get_platform=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        if(get_platform) handle=get_platform(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr);
        if(handle!=EGL_NO_DISPLAY && eglInitialize(handle,&major,&minor)) return;
#endif
        handle=eglGetDisplay(EGL_DEFAULT_DISPLAY);
        if(handle==EGL_NO_DISPLAY || !eglInitialize(handle,&major,&minor))
            throw std::runtime_error("Cannot initialize EGL display");
    }
    ~SharedDisplay() { eglTerminate(handle); }
};

} // namespace

Context::Context() {
    // EGL displays are process-wide. Terminating one when a second
    // renderer is destroyed also invalidates the first renderer's context.
    static const SharedDisplay shared;
    display=shared.handle;
    if(!eglBindAPI(EGL_OPENGL_API)) throw std::runtime_error("Cannot bind EGL OpenGL API");
    const EGLint attributes[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
                               EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_NONE};
    EGLConfig egl_config{}; EGLint count=0;
    if(!eglChooseConfig(display,attributes,&egl_config,1,&count) || count==0) throw std::runtime_error("No EGL OpenGL pbuffer configuration");
    const EGLint pbuffer_attributes[]={EGL_WIDTH,1,EGL_HEIGHT,1,EGL_NONE};
    surface=eglCreatePbufferSurface(display,egl_config,pbuffer_attributes);
    if(surface==EGL_NO_SURFACE) throw std::runtime_error("Cannot create EGL pbuffer surface");
    const EGLint context_attributes[]={EGL_CONTEXT_MAJOR_VERSION_KHR,4,EGL_CONTEXT_MINOR_VERSION_KHR,3,
                                       EGL_CONTEXT_OPENGL_PROFILE_MASK_KHR,EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT_KHR,EGL_NONE};
    context=eglCreateContext(display,egl_config,EGL_NO_CONTEXT,context_attributes);
    if(context==EGL_NO_CONTEXT) {
        eglDestroySurface(display,surface);
        throw std::runtime_error("Cannot create an OpenGL 4.3 EGL context");
    }
}

Context::~Context() {
    eglDestroyContext(display,context);
    eglDestroySurface(display,surface);
}

CurrentContext::CurrentContext(const Context& target) {
    if(!target.activate()) throw std::runtime_error("Cannot activate VioSim GPU context");
}

CurrentContext::~CurrentContext() {
    eglMakeCurrent(display==EGL_NO_DISPLAY?eglGetCurrentDisplay():display,draw,read,context);
}

} // namespace vio::gpu
#endif
