//! Surfaceless OpenGL context for GPU checks.

use std::{
    ffi::{CString, c_char, c_int, c_uint, c_void},
    ptr,
};

const EGL_NONE: c_int = 0x3038;
const EGL_SURFACE_TYPE: c_int = 0x3033;
const EGL_PBUFFER_BIT: c_int = 1;
const EGL_RENDERABLE_TYPE: c_int = 0x3040;
const EGL_OPENGL_BIT: c_int = 8;
const EGL_RED_SIZE: c_int = 0x3024;
const EGL_GREEN_SIZE: c_int = 0x3023;
const EGL_BLUE_SIZE: c_int = 0x3022;
const EGL_ALPHA_SIZE: c_int = 0x3021;
const EGL_DEPTH_SIZE: c_int = 0x3025;
const EGL_WIDTH: c_int = 0x3057;
const EGL_HEIGHT: c_int = 0x3056;
const EGL_OPENGL_API: c_uint = 0x30A2;
const EGL_PLATFORM_SURFACELESS_MESA: c_uint = 0x31DD;
type Display = *mut c_void;
type Config = *mut c_void;
type Surface = *mut c_void;
type Context = *mut c_void;
#[link(name = "EGL")]
unsafe extern "C" {
    fn eglGetProcAddress(name: *const c_char) -> *const c_void;
    fn eglInitialize(d: Display, major: *mut c_int, minor: *mut c_int) -> u32;
    fn eglBindAPI(api: c_uint) -> u32;
    fn eglChooseConfig(
        d: Display,
        attrs: *const c_int,
        configs: *mut Config,
        size: c_int,
        count: *mut c_int,
    ) -> u32;
    fn eglCreatePbufferSurface(d: Display, c: Config, attrs: *const c_int) -> Surface;
    fn eglCreateContext(d: Display, c: Config, share: Context, attrs: *const c_int) -> Context;
    fn eglMakeCurrent(d: Display, draw: Surface, read: Surface, ctx: Context) -> u32;
    fn eglDestroyContext(d: Display, c: Context) -> u32;
    fn eglDestroySurface(d: Display, s: Surface) -> u32;
    fn eglTerminate(d: Display) -> u32;
}

pub(super) struct Egl {
    d: Display,
    s: Surface,
    c: Context,
}
impl Egl {
    pub(super) fn new(width: u32, height: u32) -> Result<Self, String> {
        unsafe {
            let get = eglGetProcAddress(c"eglGetPlatformDisplayEXT".as_ptr());
            if get.is_null() {
                return Err("EGL surfaceless platform entry point is unavailable".into());
            }
            let get: unsafe extern "C" fn(c_uint, *mut c_void, *const c_int) -> Display =
                std::mem::transmute(get);
            let d = get(EGL_PLATFORM_SURFACELESS_MESA, ptr::null_mut(), ptr::null());
            if d.is_null() {
                return Err("eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA) failed".into());
            }
            let (mut maj, mut min) = (0, 0);
            if eglInitialize(d, &mut maj, &mut min) == 0 {
                return Err("eglInitialize failed; check headless EGL driver availability".into());
            }
            if eglBindAPI(EGL_OPENGL_API) == 0 {
                eglTerminate(d);
                return Err("eglBindAPI(EGL_OPENGL_API) failed".into());
            }
            let attrs = [
                EGL_SURFACE_TYPE,
                EGL_PBUFFER_BIT,
                EGL_RENDERABLE_TYPE,
                EGL_OPENGL_BIT,
                EGL_RED_SIZE,
                8,
                EGL_GREEN_SIZE,
                8,
                EGL_BLUE_SIZE,
                8,
                EGL_ALPHA_SIZE,
                8,
                EGL_DEPTH_SIZE,
                24,
                EGL_NONE,
            ];
            let (mut config, mut count) = (ptr::null_mut(), 0);
            if eglChooseConfig(d, attrs.as_ptr(), &mut config, 1, &mut count) == 0 || count == 0 {
                eglTerminate(d);
                return Err("EGL has no RGBA8/depth24 OpenGL pbuffer config".into());
            }
            let p = [
                EGL_WIDTH,
                width as c_int,
                EGL_HEIGHT,
                height as c_int,
                EGL_NONE,
            ];
            let s = eglCreatePbufferSurface(d, config, p.as_ptr());
            if s.is_null() {
                eglTerminate(d);
                return Err("eglCreatePbufferSurface failed".into());
            }
            let ca = [0x3098, 3, 0x30FB, 3, 0x30FD, 1, EGL_NONE];
            let c = eglCreateContext(d, config, ptr::null_mut(), ca.as_ptr());
            if c.is_null() {
                eglDestroySurface(d, s);
                eglTerminate(d);
                return Err("EGL could not create an OpenGL 3.3 core context".into());
            }
            if eglMakeCurrent(d, s, s, c) == 0 {
                eglDestroyContext(d, c);
                eglDestroySurface(d, s);
                eglTerminate(d);
                return Err("eglMakeCurrent failed".into());
            }
            Ok(Self { d, s, c })
        }
    }
    pub(super) fn load_gl(&self) -> glow::Context {
        unsafe {
            glow::Context::from_loader_function(|name| {
                CString::new(name)
                    .ok()
                    .map_or(ptr::null(), |s| eglGetProcAddress(s.as_ptr()))
            })
        }
    }
}

impl Drop for Egl {
    fn drop(&mut self) {
        unsafe {
            eglMakeCurrent(self.d, ptr::null_mut(), ptr::null_mut(), ptr::null_mut());
            eglDestroyContext(self.d, self.c);
            eglDestroySurface(self.d, self.s);
            eglTerminate(self.d);
        }
    }
}
