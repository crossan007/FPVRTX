/*
 * display.c - fpvrx's native Wayland window: shows each picture as soon as it's ready, with no
 * queue in between, and takes keys typed into the window.
 *
 * Why not ffplay: its pipe, demuxer, frame queue and SDL renderer added ~50 ms between our write
 * and the screen (latency test, Dec 2026). Here a picture is copied into a shared-memory buffer and
 * committed at once; the compositor shows the latest one at its next refresh ("mailbox": a picture
 * it hasn't shown yet is replaced, never queued). The compositor scales it (wp_viewporter), so the
 * copy is the only per-pixel work, and it reports when each picture reached the screen
 * (wp_presentation), which gives the display's share of the lag.
 *
 * Surfaces: the toplevel is a black 1x1 buffer stretched to the window; the picture is a
 * subsurface centred on it at 4:3 (letterboxed in fullscreen or after a resize). The subsurface is
 * desynchronised, so committing a picture doesn't wait for the toplevel.
 *
 * Threads: one event thread per window dispatches the compositor's events with d->mx held; every
 * request that touches the surfaces is made with d->mx held too, so a listener never runs half-way
 * through a commit (and a presentation feedback gets its listener before its events can arrive).
 */
#define _GNU_SOURCE
#include "display.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <wayland-client.h>
#include <wayland-egl.h>
#include <xkbcommon/xkbcommon.h>
#include <xkbcommon/xkbcommon-keysyms.h>

#include "wl/idle-inhibit-unstable-v1-client-protocol.h"
#include "wl/presentation-time-client-protocol.h"
#include "wl/tearing-control-v1-client-protocol.h"
#include "wl/viewporter-client-protocol.h"
#include "wl/xdg-decoration-unstable-v1-client-protocol.h"
#include "wl/xdg-shell-client-protocol.h"

#define NBUF 3      /* one on screen, one the compositor may still be reading, one to fill */

typedef struct { struct disp *d; double tc, tref; } pfb_t;

struct disp {
    int w, h;                       /* picture size */
    int ww, wh;                     /* window size when not fullscreen */
    void (*on_key)(void *, int);
    void *u;
    void (*logf)(const char *, ...);

    struct wl_display *dpy;
    struct wl_registry *reg;
    struct wl_compositor *comp;
    struct wl_subcompositor *subc;
    struct wl_shm *shm;
    struct xdg_wm_base *wm;
    struct wp_viewporter *vpr;
    struct wp_presentation *pres;
    struct wp_tearing_control_manager_v1 *tearm;
    struct zxdg_decoration_manager_v1 *decm;
    struct zwp_idle_inhibit_manager_v1 *idlem;
    struct wl_seat *seat;
    struct wl_keyboard *kb;

    struct wl_surface *top, *vid;
    struct wl_subsurface *sub;
    struct wp_viewport *vp_top, *vp_vid;
    struct xdg_surface *xs;
    struct xdg_toplevel *tl;
    struct zxdg_toplevel_decoration_v1 *deco;
    struct wp_tearing_control_v1 *tear;
    struct zwp_idle_inhibitor_v1 *idle;

    int fmt_bgr888;                 /* the compositor takes 3-byte R,G,B pixels: a plain copy */
    uint32_t fmt;
    int stride;
    uint8_t *mem;
    size_t memsz;
    struct wl_buffer *buf[NBUF], *black;
    uint8_t *px[NBUF];
    int busy[NBUF];                 /* attached, or being filled; cleared by the release event */
    int dy0[NBUF], dy1[NBUF];       /* rows each buffer lacks: changed since it was last filled */
    int cy0, cy1;                   /* rows changed since the last commit: its damage */

    struct xkb_context *xkb;
    struct xkb_keymap *xkm;
    struct xkb_state *xst;

    pthread_mutex_t mx;
    pthread_t thr;
    int wk[2];                      /* wakes the event thread to stop */
    volatile int stop, dead;
    int configured, mapped, is_fs, cw, ch;
    clockid_t clk;

    /* DISP_GL: the toplevel is an EGL surface the window's size; no subsurface, no viewports */
    int gl, gl_cur, gl_err, tex_ok;
    EGLDisplay edpy;
    EGLContext ectx;
    EGLConfig ecfg;
    EGLSurface esurf;
    struct wl_egl_window *ew;
    GLuint prog, tex;
    int ack_pending;                /* a configure to acknowledge with the next picture */
    uint32_t ack_serial;
    int pw, ph, sw, sh;             /* pending and current window size */
    disp_stats_t st;
};

/* ---- shm ---- */

static void buf_release(void *data, struct wl_buffer *b)
{
    (void)b;
    *(int *)data = 0;
}
static const struct wl_buffer_listener buf_lis = { .release = buf_release };

static void shm_format(void *data, struct wl_shm *s, uint32_t f)
{
    (void)s;
    struct disp *d = data;
    if (f == WL_SHM_FORMAT_BGR888) d->fmt_bgr888 = 1;
}
static const struct wl_shm_listener shm_lis = { .format = shm_format };

static int make_buffers(struct disp *d)
{
    const char *force = getenv("FPVRX_SHM");          /* "xrgb": skip the 3-byte format */
    d->fmt = d->fmt_bgr888 && !(force && !strcmp(force, "xrgb")) ? WL_SHM_FORMAT_BGR888 : WL_SHM_FORMAT_XRGB8888;
    int bpp = d->fmt == WL_SHM_FORMAT_BGR888 ? 3 : 4;
    d->stride = (d->w * bpp + 3) & ~3;
    size_t one = (size_t)d->stride * d->h;
    d->memsz = NBUF * one + 4;                          /* + the black pixel */
    int fd = memfd_create("fpvrx-display", MFD_CLOEXEC);
    if (fd < 0 || ftruncate(fd, (off_t)d->memsz) < 0) { if (fd >= 0) close(fd); return 0; }
    d->mem = mmap(NULL, d->memsz, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (d->mem == MAP_FAILED) { close(fd); d->mem = NULL; return 0; }
    memset(d->mem, 0, d->memsz);
    struct wl_shm_pool *pool = wl_shm_create_pool(d->shm, fd, (int32_t)d->memsz);
    for (int i = 0; i < NBUF; i++) {
        d->px[i] = d->mem + i * one;
        d->buf[i] = wl_shm_pool_create_buffer(pool, (int32_t)(i * one), d->w, d->h, d->stride, d->fmt);
        wl_buffer_add_listener(d->buf[i], &buf_lis, &d->busy[i]);
        d->dy0[i] = 0; d->dy1[i] = d->h;
    }
    d->cy0 = 0; d->cy1 = d->h;
    uint32_t *bp = (uint32_t *)(d->mem + NBUF * one);
    *bp = 0xff000000u;
    d->black = wl_shm_pool_create_buffer(pool, (int32_t)(NBUF * one), 1, 1, 4, WL_SHM_FORMAT_XRGB8888);
    wl_shm_pool_destroy(pool);
    close(fd);
    return 1;
}

/* ---- keyboard ---- */

static void kb_keymap(void *data, struct wl_keyboard *k, uint32_t fmt, int32_t fd, uint32_t size)
{
    (void)k;
    struct disp *d = data;
    if (fmt != WL_KEYBOARD_KEYMAP_FORMAT_XKB_V1) { close(fd); return; }
    char *m = mmap(NULL, size, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return;
    struct xkb_keymap *km = xkb_keymap_new_from_string(d->xkb, m, XKB_KEYMAP_FORMAT_TEXT_V1, XKB_KEYMAP_COMPILE_NO_FLAGS);
    munmap(m, size);
    if (!km) return;
    struct xkb_state *st = xkb_state_new(km);
    if (!st) { xkb_keymap_unref(km); return; }
    if (d->xst) xkb_state_unref(d->xst);
    if (d->xkm) xkb_keymap_unref(d->xkm);
    d->xkm = km;
    d->xst = st;
}

static void kb_enter(void *data, struct wl_keyboard *k, uint32_t serial, struct wl_surface *s, struct wl_array *keys)
{ (void)data; (void)k; (void)serial; (void)s; (void)keys; }
static void kb_leave(void *data, struct wl_keyboard *k, uint32_t serial, struct wl_surface *s)
{ (void)data; (void)k; (void)serial; (void)s; }

static void kb_key(void *data, struct wl_keyboard *k, uint32_t serial, uint32_t time, uint32_t key, uint32_t state)
{
    (void)k; (void)serial; (void)time;
    struct disp *d = data;
    if (state != WL_KEYBOARD_KEY_STATE_PRESSED || !d->xst) return;
    xkb_keysym_t sym = xkb_state_key_get_one_sym(d->xst, key + 8);
    int c;
    if (sym == XKB_KEY_F11) c = 'f';
    else {
        uint32_t u = xkb_state_key_get_utf32(d->xst, key + 8);
        if (u == 0 || u >= 128) return;
        c = (int)u;
    }
    d->on_key(d->u, c);
}

static void kb_mods(void *data, struct wl_keyboard *k, uint32_t serial, uint32_t dep, uint32_t lat, uint32_t lock, uint32_t group)
{
    (void)k; (void)serial;
    struct disp *d = data;
    if (d->xst) xkb_state_update_mask(d->xst, dep, lat, lock, 0, 0, group);
}

static void kb_repeat(void *data, struct wl_keyboard *k, int32_t rate, int32_t delay)
{ (void)data; (void)k; (void)rate; (void)delay; }   /* no key repeat: every key here is a toggle */

static const struct wl_keyboard_listener kb_lis = {
    .keymap = kb_keymap, .enter = kb_enter, .leave = kb_leave, .key = kb_key,
    .modifiers = kb_mods, .repeat_info = kb_repeat,
};

static void seat_caps(void *data, struct wl_seat *s, uint32_t caps)
{
    struct disp *d = data;
    if ((caps & WL_SEAT_CAPABILITY_KEYBOARD) && !d->kb) {
        d->kb = wl_seat_get_keyboard(s);
        wl_keyboard_add_listener(d->kb, &kb_lis, d);
    } else if (!(caps & WL_SEAT_CAPABILITY_KEYBOARD) && d->kb) {
        wl_keyboard_destroy(d->kb);
        d->kb = NULL;
    }
}
static void seat_name(void *data, struct wl_seat *s, const char *name) { (void)data; (void)s; (void)name; }
static const struct wl_seat_listener seat_lis = { .capabilities = seat_caps, .name = seat_name };

/* ---- window ---- */

static void wm_ping(void *data, struct xdg_wm_base *wm, uint32_t serial) { (void)data; xdg_wm_base_pong(wm, serial); }
static const struct xdg_wm_base_listener wm_lis = { .ping = wm_ping };

static void tl_configure(void *data, struct xdg_toplevel *t, int32_t w, int32_t h, struct wl_array *states)
{
    (void)t;
    struct disp *d = data;
    d->cw = w; d->ch = h;
    d->is_fs = 0;
    uint32_t *s;
    wl_array_for_each(s, states) if (*s == XDG_TOPLEVEL_STATE_FULLSCREEN) d->is_fs = 1;
    if (getenv("FPVRX_DEBUG")) d->logf("window: configure %dx%d%s\n", w, h, d->is_fs ? " fullscreen" : "");
}

static void tl_close(void *data, struct xdg_toplevel *t)
{
    (void)t;
    struct disp *d = data;
    d->on_key(d->u, DISP_CLOSE);
}
static const struct xdg_toplevel_listener tl_lis = { .configure = tl_configure, .close = tl_close };

/* lay the window out for the size the compositor asked for, then acknowledge it */
static void xs_configure(void *data, struct xdg_surface *xs, uint32_t serial)
{
    struct disp *d = data;
    int W = d->cw > 0 ? d->cw : d->ww, H = d->ch > 0 ? d->ch : d->wh;
    if (!d->is_fs) { d->ww = W; d->wh = H; }
    if (d->gl) {            /* EGL commits the surface: resize and acknowledge with the next picture */
        d->pw = W; d->ph = H;
        d->ack_serial = serial;
        d->ack_pending = 1;
        d->configured = 1;
        return;
    }
    int vw = W, vh = (W * 3 + 2) / 4;                   /* the picture at 4:3, as large as fits */
    if (vh > H) { vh = H; vw = (H * 4 + 1) / 3; }
    wp_viewport_set_destination(d->vp_vid, vw, vh);
    wl_subsurface_set_position(d->sub, (W - vw) / 2, (H - vh) / 2);
    wl_surface_commit(d->vid);
    wp_viewport_set_destination(d->vp_top, W, H);
    xdg_surface_ack_configure(xs, serial);
    if (!d->mapped) { wl_surface_attach(d->top, d->black, 0, 0); d->mapped = 1; }
    wl_surface_damage_buffer(d->top, 0, 0, 1, 1);
    wl_surface_commit(d->top);
    d->configured = 1;
}
static const struct xdg_surface_listener xs_lis = { .configure = xs_configure };

/* ---- presentation feedback ---- */

static void pres_clock(void *data, struct wp_presentation *p, uint32_t clk)
{
    (void)p;
    ((struct disp *)data)->clk = (clockid_t)clk;
}
static const struct wp_presentation_listener pres_lis = { .clock_id = pres_clock };

static void fb_sync(void *data, struct wp_presentation_feedback *f, struct wl_output *o)
{ (void)data; (void)f; (void)o; }

static void fb_presented(void *data, struct wp_presentation_feedback *f, uint32_t sec_hi, uint32_t sec_lo,
                         uint32_t nsec, uint32_t refresh, uint32_t seq_hi, uint32_t seq_lo, uint32_t flags)
{
    (void)seq_hi; (void)seq_lo;
    pfb_t *r = data;
    struct disp *d = r->d;
    double tp = (double)(((uint64_t)sec_hi << 32) | sec_lo) + nsec * 1e-9;
    double dl = tp - r->tc;
    if (dl >= 0 && dl < 1) d->st.delay = d->st.delay > 0 ? d->st.delay + 0.1 * (dl - d->st.delay) : dl;
    if (r->tref > 0 && d->clk == CLOCK_MONOTONIC) {
        double a = tp - r->tref;
        if (a >= 0 && a < 2) d->st.age = d->st.age > 0 ? d->st.age + 0.1 * (a - d->st.age) : a;
    }
    d->st.refresh = refresh * 1e-9;
    d->st.flags = flags;
    d->st.shown++;
    wp_presentation_feedback_destroy(f);
    free(r);
}

static void fb_discarded(void *data, struct wp_presentation_feedback *f)
{
    pfb_t *r = data;
    r->d->st.replaced++;
    wp_presentation_feedback_destroy(f);
    free(r);
}
static const struct wp_presentation_feedback_listener fb_lis = {
    .sync_output = fb_sync, .presented = fb_presented, .discarded = fb_discarded,
};

/* ---- registry ---- */

static void reg_global(void *data, struct wl_registry *r, uint32_t name, const char *iface, uint32_t ver)
{
    struct disp *d = data;
#define BIND(field, itf, v) d->field = wl_registry_bind(r, name, &itf, ver < (v) ? ver : (v))
    if (!strcmp(iface, wl_compositor_interface.name) && ver >= 4) BIND(comp, wl_compositor_interface, 4);
    else if (!strcmp(iface, wl_subcompositor_interface.name)) BIND(subc, wl_subcompositor_interface, 1);
    else if (!strcmp(iface, wl_shm_interface.name)) { BIND(shm, wl_shm_interface, 1); wl_shm_add_listener(d->shm, &shm_lis, d); }
    else if (!strcmp(iface, xdg_wm_base_interface.name)) { BIND(wm, xdg_wm_base_interface, 2); xdg_wm_base_add_listener(d->wm, &wm_lis, d); }
    else if (!strcmp(iface, wp_viewporter_interface.name)) BIND(vpr, wp_viewporter_interface, 1);
    else if (!strcmp(iface, wp_presentation_interface.name)) { BIND(pres, wp_presentation_interface, 1); wp_presentation_add_listener(d->pres, &pres_lis, d); }
    else if (!strcmp(iface, wp_tearing_control_manager_v1_interface.name)) BIND(tearm, wp_tearing_control_manager_v1_interface, 1);
    else if (!strcmp(iface, zxdg_decoration_manager_v1_interface.name)) BIND(decm, zxdg_decoration_manager_v1_interface, 1);
    else if (!strcmp(iface, zwp_idle_inhibit_manager_v1_interface.name)) BIND(idlem, zwp_idle_inhibit_manager_v1_interface, 1);
    else if (!strcmp(iface, wl_seat_interface.name) && !d->seat) { BIND(seat, wl_seat_interface, 5); wl_seat_add_listener(d->seat, &seat_lis, d); }
#undef BIND
}
static void reg_remove(void *data, struct wl_registry *r, uint32_t name) { (void)data; (void)r; (void)name; }
static const struct wl_registry_listener reg_lis = { .global = reg_global, .global_remove = reg_remove };

/* ---- event thread ---- */

static void *ev_thr(void *arg)
{
    struct disp *d = arg;
    int fd = wl_display_get_fd(d->dpy);
    while (!d->stop) {
        pthread_mutex_lock(&d->mx);
        int bad = 0;
        while (wl_display_prepare_read(d->dpy) != 0)
            if (wl_display_dispatch_pending(d->dpy) < 0) { bad = 1; break; }
        pthread_mutex_unlock(&d->mx);
        if (bad) goto dead;
        if (wl_display_flush(d->dpy) < 0 && errno != EAGAIN) { wl_display_cancel_read(d->dpy); goto dead; }
        struct pollfd p[2] = { { fd, POLLIN, 0 }, { d->wk[0], POLLIN, 0 } };
        if (poll(p, 2, -1) < 0 || !(p[0].revents & (POLLIN | POLLERR | POLLHUP))) {
            wl_display_cancel_read(d->dpy);
            continue;
        }
        if (wl_display_read_events(d->dpy) < 0) goto dead;
        pthread_mutex_lock(&d->mx);
        bad = wl_display_dispatch_pending(d->dpy) < 0;
        pthread_mutex_unlock(&d->mx);
        if (bad) goto dead;
    }
    return NULL;
dead:
    d->dead = 1;
    if (!d->stop) d->on_key(d->u, DISP_CLOSE);
    return NULL;
}

/* ---- GPU drawing (DISP_GL) ---- */

static void gl_fini(struct disp *d)
{
    if (d->edpy != EGL_NO_DISPLAY && d->edpy) {
        eglMakeCurrent(d->edpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (d->esurf) eglDestroySurface(d->edpy, d->esurf);
        if (d->ectx) eglDestroyContext(d->edpy, d->ectx);
        eglTerminate(d->edpy);
    }
    if (d->ew) wl_egl_window_destroy(d->ew);
    d->edpy = NULL; d->esurf = NULL; d->ectx = NULL; d->ew = NULL;
    d->gl = 0;
}

static GLuint gl_shader(GLenum type, const char *src)
{
    GLuint sh = glCreateShader(type);
    glShaderSource(sh, 1, &src, NULL);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    return ok ? sh : 0;
}

/* a GLES2 context (set up without a surface) and a texture for the picture; the context is left
   unbound here, for disp_present's thread to take, and the EGL surface is made there, with the first
   picture, at the size the compositor asked for. (Made here, at the default size, its first buffer
   kept that size after the fullscreen resize, and KWin then shrank the fullscreen window to fit it.)
   0 + reason if there's no usable GPU. */
static int gl_init(struct disp *d, char *why, size_t nwhy)
{
    PFNEGLGETPLATFORMDISPLAYEXTPROC gpd = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    d->edpy = gpd ? gpd(EGL_PLATFORM_WAYLAND_EXT, d->dpy, NULL) : eglGetDisplay((EGLNativeDisplayType)d->dpy);
    if (d->edpy == EGL_NO_DISPLAY || !eglInitialize(d->edpy, NULL, NULL)) {
        snprintf(why, nwhy, "no EGL display");
        d->edpy = NULL;
        return 0;
    }
    eglBindAPI(EGL_OPENGL_ES_API);
    /* an opaque 8-bit RGB config (no alpha: the compositor can then scan the buffer out as it is) */
    const EGLint ca[] = { EGL_SURFACE_TYPE, EGL_WINDOW_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                          EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_NONE };
    EGLConfig cf[64], cfg = NULL;
    EGLint n = 0;
    eglChooseConfig(d->edpy, ca, cf, 64, &n);
    for (int i = 0; i < n && !cfg; i++) {
        EGLint a = -1;
        eglGetConfigAttrib(d->edpy, cf[i], EGL_ALPHA_SIZE, &a);
        if (a == 0) cfg = cf[i];
    }
    if (!cfg && n > 0) cfg = cf[0];
    if (!cfg) { snprintf(why, nwhy, "no EGL config"); return 0; }
    d->ecfg = cfg;
    const char *ext = eglQueryString(d->edpy, EGL_EXTENSIONS);
    if (!ext || !strstr(ext, "EGL_KHR_surfaceless_context")) { snprintf(why, nwhy, "no EGL_KHR_surfaceless_context"); return 0; }
    const EGLint xa[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    d->ectx = eglCreateContext(d->edpy, cfg, EGL_NO_CONTEXT, xa);
    if (!d->ectx || !eglMakeCurrent(d->edpy, EGL_NO_SURFACE, EGL_NO_SURFACE, d->ectx)) {
        snprintf(why, nwhy, "can't create an EGL context (0x%x)", eglGetError());
        return 0;
    }
    const char *rn = (const char *)glGetString(GL_RENDERER);
    const char *force = getenv("FPVRX_GL");
    snprintf(why, nwhy, "%s", rn ? rn : "?");
    if (rn && (strstr(rn, "llvmpipe") || strstr(rn, "softpipe")) && !(force && !strcmp(force, "force"))) {
        snprintf(why, nwhy, "only the software renderer (%s) is available: is the GPU driver loaded and "
                 "matching its libraries? (a reboot after a driver update fixes that)", rn);
        return 0;
    }
    static const char *vs =
        "attribute vec2 p; varying vec2 t;\n"
        "void main() { t = vec2(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5); gl_Position = vec4(p, 0.0, 1.0); }\n";
    static const char *fs =
        "precision mediump float; varying vec2 t; uniform sampler2D s;\n"
        "void main() { gl_FragColor = vec4(texture2D(s, t).rgb, 1.0); }\n";
    GLuint v = gl_shader(GL_VERTEX_SHADER, vs), f = gl_shader(GL_FRAGMENT_SHADER, fs);
    if (!v || !f) { snprintf(why, nwhy, "shader compile failed"); return 0; }
    d->prog = glCreateProgram();
    glAttachShader(d->prog, v);
    glAttachShader(d->prog, f);
    glBindAttribLocation(d->prog, 0, "p");
    glLinkProgram(d->prog);
    GLint ok = 0;
    glGetProgramiv(d->prog, GL_LINK_STATUS, &ok);
    if (!ok) { snprintf(why, nwhy, "shader link failed"); return 0; }
    glUseProgram(d->prog);
    glUniform1i(glGetUniformLocation(d->prog, "s"), 0);
    static const GLfloat quad[8] = { -1, -1, 1, -1, -1, 1, 1, 1 };
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
    glGenTextures(1, &d->tex);
    glBindTexture(GL_TEXTURE_2D, d->tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, d->w, d->h, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
    if (glGetError() != GL_NO_ERROR) { snprintf(why, nwhy, "GL setup failed"); return 0; }
    eglMakeCurrent(d->edpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    d->gl = 1;
    return 1;
}

static void add_feedback(struct disp *d, struct wl_surface *s, double tref)
{
    if (!d->pres) return;
    pfb_t *r = malloc(sizeof *r);
    if (!r) return;
    struct timespec ts;
    clock_gettime(d->clk, &ts);
    r->d = d; r->tc = ts.tv_sec + ts.tv_nsec * 1e-9; r->tref = tref;
    wp_presentation_feedback_add_listener(wp_presentation_feedback(d->pres, s), &fb_lis, r);
}

static int present_gl(struct disp *d, const uint8_t *rgb, int y0, int y1, double tref)
{
    pthread_mutex_lock(&d->mx);
    if (!d->configured) { d->st.dropped++; pthread_mutex_unlock(&d->mx); return 0; }
    if (d->ack_pending) {       /* the new size goes with this picture's commit */
        if (getenv("FPVRX_DEBUG")) d->logf("window: ack %u: %dx%d -> %dx%d\n", d->ack_serial, d->sw, d->sh, d->pw, d->ph);
        if (!d->ew) d->ew = wl_egl_window_create(d->top, d->pw, d->ph);
        else if (d->pw != d->sw || d->ph != d->sh) wl_egl_window_resize(d->ew, d->pw, d->ph, 0, 0);
        d->sw = d->pw; d->sh = d->ph;
        xdg_surface_ack_configure(d->xs, d->ack_serial);
        d->ack_pending = 0;
    }
    int W = d->sw, H = d->sh;
    pthread_mutex_unlock(&d->mx);
    if (!d->gl_cur) {           /* first picture: the surface, and the context on this thread */
        d->esurf = d->ew ? eglCreateWindowSurface(d->edpy, d->ecfg, (EGLNativeWindowType)d->ew, NULL) : EGL_NO_SURFACE;
        if (!d->esurf || !eglMakeCurrent(d->edpy, d->esurf, d->esurf, d->ectx)) {
            if (!d->gl_err++) d->logf("window: can't make the EGL surface current (0x%x)\n", eglGetError());
            if (d->esurf) { eglDestroySurface(d->edpy, d->esurf); d->esurf = NULL; }
            return 0;
        }
        eglSwapInterval(d->edpy, 0);      /* don't wait for the refresh: the compositor takes the latest */
        d->gl_cur = 1;
    }
    int vw = W, vh = (W * 3 + 2) / 4;                   /* the picture at 4:3, as large as fits */
    if (vh > H) { vh = H; vw = (H * 4 + 1) / 3; }
    glViewport(0, 0, W, H);
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glViewport((W - vw) / 2, (H - vh) / 2, vw, vh);
    if (!d->tex_ok) { y0 = 0; y1 = d->h; }            /* the texture holds nothing yet */
    if (y1 > y0)       /* only the rows that changed: the texture keeps the rest */
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, y0, d->w, y1 - y0, GL_RGB, GL_UNSIGNED_BYTE, rgb + (size_t)y0 * d->w * 3);
    d->tex_ok = 1;
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    pthread_mutex_lock(&d->mx);
    add_feedback(d, d->top, tref);
    pthread_mutex_unlock(&d->mx);
    if (!eglSwapBuffers(d->edpy, d->esurf)) {
        if (!d->gl_err++) d->logf("window: eglSwapBuffers failed (0x%x)\n", eglGetError());
        return 0;
    }
    return 1;
}

/* ---- API ---- */

static void destroy(struct disp *d)
{
    if (!d) return;
    if (d->dpy) {
        gl_fini(d);
        if (d->idle) zwp_idle_inhibitor_v1_destroy(d->idle);
        if (d->tear) wp_tearing_control_v1_destroy(d->tear);
        if (d->deco) zxdg_toplevel_decoration_v1_destroy(d->deco);
        if (d->tl) xdg_toplevel_destroy(d->tl);
        if (d->xs) xdg_surface_destroy(d->xs);
        if (d->vp_vid) wp_viewport_destroy(d->vp_vid);
        if (d->vp_top) wp_viewport_destroy(d->vp_top);
        if (d->sub) wl_subsurface_destroy(d->sub);
        if (d->vid) wl_surface_destroy(d->vid);
        if (d->top) wl_surface_destroy(d->top);
        for (int i = 0; i < NBUF; i++) if (d->buf[i]) wl_buffer_destroy(d->buf[i]);
        if (d->black) wl_buffer_destroy(d->black);
        wl_display_flush(d->dpy);
        wl_display_disconnect(d->dpy);
    }
    if (d->mem) munmap(d->mem, d->memsz);
    if (d->xst) xkb_state_unref(d->xst);
    if (d->xkm) xkb_keymap_unref(d->xkm);
    if (d->xkb) xkb_context_unref(d->xkb);
    if (d->wk[0] > 0) { close(d->wk[0]); close(d->wk[1]); }
    pthread_mutex_destroy(&d->mx);
    free(d);
}

disp_t *disp_open(const char *title, int w, int h, int win_h, int flags,
                  void (*on_key)(void *u, int c), void *u, void (*logf)(const char *fmt, ...))
{
    struct disp *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    d->w = w; d->h = h;
    d->wh = win_h > 0 ? win_h : 720;
    d->ww = (d->wh * 4 + 1) / 3;
    d->on_key = on_key; d->u = u; d->logf = logf;
    d->clk = CLOCK_MONOTONIC;
    pthread_mutex_init(&d->mx, NULL);
    if (!(d->dpy = wl_display_connect(NULL))) {
        logf("window: can't connect to a Wayland display (%s)\n", getenv("WAYLAND_DISPLAY") ? "WAYLAND_DISPLAY is set" : "WAYLAND_DISPLAY isn't set");
        destroy(d);
        return NULL;
    }
    d->reg = wl_display_get_registry(d->dpy);
    wl_registry_add_listener(d->reg, &reg_lis, d);
    wl_display_roundtrip(d->dpy);                       /* globals */
    wl_display_roundtrip(d->dpy);                       /* shm formats, seat capabilities, clock */
    const char *miss = !d->comp ? "wl_compositor v4" : !d->subc ? "wl_subcompositor" : !d->shm ? "wl_shm"
                     : !d->wm ? "xdg_wm_base" : !d->vpr ? "wp_viewporter" : NULL;
    if (miss) { logf("window: the compositor lacks %s\n", miss); destroy(d); return NULL; }
    d->xkb = xkb_context_new(XKB_CONTEXT_NO_FLAGS);

    d->top = wl_compositor_create_surface(d->comp);
    d->xs = xdg_wm_base_get_xdg_surface(d->wm, d->top);
    xdg_surface_add_listener(d->xs, &xs_lis, d);
    d->tl = xdg_surface_get_toplevel(d->xs);
    xdg_toplevel_add_listener(d->tl, &tl_lis, d);
    xdg_toplevel_set_title(d->tl, title);
    xdg_toplevel_set_app_id(d->tl, "fpvrx");
    xdg_toplevel_set_min_size(d->tl, 160, 120);
    if (d->decm) {
        d->deco = zxdg_decoration_manager_v1_get_toplevel_decoration(d->decm, d->tl);
        zxdg_toplevel_decoration_v1_set_mode(d->deco, ZXDG_TOPLEVEL_DECORATION_V1_MODE_SERVER_SIDE);
    }
    char why[256] = "";
    if ((flags & DISP_GL) && !gl_init(d, why, sizeof why)) {
        logf("window: GPU drawing unavailable, using shared memory: %s\n", why);
        gl_fini(d);
    }
    if (!d->gl) {               /* shared memory: the picture in a subsurface, scaled by the compositor */
        if (!make_buffers(d)) { logf("window: shared memory: %s\n", strerror(errno)); destroy(d); return NULL; }
        d->vid = wl_compositor_create_surface(d->comp);
        d->sub = wl_subcompositor_get_subsurface(d->subc, d->vid, d->top);
        wl_subsurface_set_desync(d->sub);
        d->vp_top = wp_viewporter_get_viewport(d->vpr, d->top);
        d->vp_vid = wp_viewporter_get_viewport(d->vpr, d->vid);
        wp_viewport_set_destination(d->vp_vid, d->ww, d->wh);
        wl_surface_commit(d->vid);
    }
    if (d->tearm) {     /* show a picture mid-refresh rather than wait (only takes effect where tearing is allowed) */
        d->tear = wp_tearing_control_manager_v1_get_tearing_control(d->tearm, d->gl ? d->top : d->vid);
        wp_tearing_control_v1_set_presentation_hint(d->tear, WP_TEARING_CONTROL_V1_PRESENTATION_HINT_ASYNC);
    }
    if (d->idlem) d->idle = zwp_idle_inhibit_manager_v1_create_inhibitor(d->idlem, d->top);   /* no screen blanking */
    if (flags & DISP_FULLSCREEN) xdg_toplevel_set_fullscreen(d->tl, NULL);
    wl_surface_commit(d->top);
    wl_display_roundtrip(d->dpy);                       /* the first configure */

    if (pipe2(d->wk, O_CLOEXEC) < 0) { d->wk[0] = d->wk[1] = 0; destroy(d); return NULL; }
    if (pthread_create(&d->thr, NULL, ev_thr, d)) { destroy(d); return NULL; }
    d->st.gl = d->gl;
    if (w > 64)
        logf("window: %s; %s%s, %s%s%s%s\n", title,
             d->gl ? "GPU drawing: " : "",
             d->gl ? why : d->fmt == WL_SHM_FORMAT_BGR888 ? "rgb24 buffers (plain copy)" : "xrgb buffers (converted)",
             d->pres ? "presentation feedback" : "no presentation feedback",
             d->tearm ? ", tearing hint" : "", d->decm ? ", server-side decorations" : ", no decorations",
             d->idlem ? ", screen blanking held off" : "");
    return d;
}

static void to_xrgb(uint32_t *restrict o, const uint8_t *restrict s, int n)
{
    for (int i = 0; i < n; i++) o[i] = 0xff000000u | (uint32_t)s[3 * i] << 16 | (uint32_t)s[3 * i + 1] << 8 | s[3 * i + 2];
}

int disp_present_rows(disp_t *d, const uint8_t *rgb, int y0, int y1, double tref)
{
    if (d->dead) return -1;
    if (y0 < 0) y0 = 0;
    if (y1 > d->h) y1 = d->h;
    if (d->gl) {
        /* a dropped picture's rows must go with the next one */
        if (y1 > y0) { if (y0 < d->cy0) d->cy0 = y0; if (y1 > d->cy1) d->cy1 = y1; }
        int r = present_gl(d, rgb, d->cy0, d->cy1, tref);
        if (r == 1) { d->cy0 = d->h; d->cy1 = 0; }
        return r;
    }
    pthread_mutex_lock(&d->mx);
    if (y1 > y0)
        for (int k = 0; k < NBUF; k++) {
            if (y0 < d->dy0[k]) d->dy0[k] = y0;
            if (y1 > d->dy1[k]) d->dy1[k] = y1;
        }
    if (y1 > y0) { if (y0 < d->cy0) d->cy0 = y0; if (y1 > d->cy1) d->cy1 = y1; }
    int i = -1;
    if (d->configured)
        for (int k = 0; k < NBUF; k++) if (!d->busy[k]) { i = k; break; }
    if (i < 0) { d->st.dropped++; pthread_mutex_unlock(&d->mx); return 0; }
    d->busy[i] = 1;
    const int fy0 = d->dy0[i], fy1 = d->dy1[i];
    d->dy0[i] = d->h; d->dy1[i] = 0;
    pthread_mutex_unlock(&d->mx);

    const size_t rowb = (size_t)d->w * 3;
    for (int y = fy0; y < fy1; y++) {   /* the rows this buffer lacks; it holds the rest already */
        uint8_t *o = d->px[i] + (size_t)y * d->stride;
        if (d->fmt == WL_SHM_FORMAT_BGR888) memcpy(o, rgb + y * rowb, rowb);
        else to_xrgb((uint32_t *)o, rgb + y * rowb, d->w);
    }

    pthread_mutex_lock(&d->mx);
    wl_surface_attach(d->vid, d->buf[i], 0, 0);
    if (d->cy1 > d->cy0) wl_surface_damage_buffer(d->vid, 0, d->cy0, d->w, d->cy1 - d->cy0);
    d->cy0 = d->h; d->cy1 = 0;
    add_feedback(d, d->vid, tref);
    wl_surface_commit(d->vid);
    pthread_mutex_unlock(&d->mx);
    wl_display_flush(d->dpy);
    return 1;
}

int disp_present(disp_t *d, const uint8_t *rgb, double tref)
{
    return disp_present_rows(d, rgb, 0, d->h, tref);
}

void disp_fullscreen(disp_t *d, int on)
{
    pthread_mutex_lock(&d->mx);
    if (on < 0) on = !d->is_fs;
    if (on) xdg_toplevel_set_fullscreen(d->tl, NULL);
    else xdg_toplevel_unset_fullscreen(d->tl);
    pthread_mutex_unlock(&d->mx);
    wl_display_flush(d->dpy);
}

void disp_stats(disp_t *d, disp_stats_t *s)
{
    pthread_mutex_lock(&d->mx);
    *s = d->st;
    s->win_w = d->gl ? d->sw : d->cw > 0 ? d->cw : d->ww;
    s->win_h = d->gl ? d->sh : d->ch > 0 ? d->ch : d->wh;
    s->fullscreen = d->is_fs;
    pthread_mutex_unlock(&d->mx);
}

void disp_close(disp_t *d)
{
    if (!d) return;
    d->stop = 1;
    if (write(d->wk[1], "x", 1) < 0) { /* the thread also stops at its next event */ }
    pthread_join(d->thr, NULL);
    destroy(d);
}
