#include "gl_view.hpp"

#include <QOpenGLContext>
#include <QWindow>

#ifdef Q_OS_WIN
#include <qt_windows.h>
#else
#include <GL/glx.h>
#endif

namespace pathrefine {

bool GlView::apply_vsync(bool enabled) {
    // At frameSwapped the compositor has the window surface current. The
    // widget's own context renders to an offscreen framebuffer.
    auto* gl=QOpenGLContext::currentContext();
    if (!gl || gl->surface()!=window()->windowHandle()) { return false; }
    const int interval=enabled ? 1 : 0;
#ifdef Q_OS_WIN
    using SwapInterval=BOOL (WINAPI *)(int);
    auto set_interval=reinterpret_cast<SwapInterval>(gl->getProcAddress("wglSwapIntervalEXT"));
    return set_interval && set_interval(interval);
#else
    auto* display=glXGetCurrentDisplay();
    const auto drawable=glXGetCurrentDrawable();
    if (!display || !drawable) { return false; }
    const auto extensions=QByteArray(glXQueryExtensionsString(display,DefaultScreen(display))).split(' ');
    if (extensions.contains("GLX_EXT_swap_control")) {
        auto set_interval=reinterpret_cast<PFNGLXSWAPINTERVALEXTPROC>(gl->getProcAddress("glXSwapIntervalEXT"));
        if (!set_interval) { return false; }
        set_interval(display,drawable,interval);
        unsigned actual=0;
        glXQueryDrawable(display,drawable,GLX_SWAP_INTERVAL_EXT,&actual);
        return actual==unsigned(interval);
    }
    if (extensions.contains("GLX_MESA_swap_control")) {
        auto set_interval=reinterpret_cast<PFNGLXSWAPINTERVALMESAPROC>(gl->getProcAddress("glXSwapIntervalMESA"));
        return set_interval && set_interval(interval)==0;
    }
    return false;
#endif
}

} // namespace pathrefine
