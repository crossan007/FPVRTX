/* display.h - fpvrx's native Wayland window (display.c) */
#ifndef FPVRX_DISPLAY_H
#define FPVRX_DISPLAY_H
#include <stdint.h>

typedef struct disp disp_t;

#define DISP_CLOSE (-1)   /* on_key: the window's close button (or the compositor went away) */

#define DISP_FULLSCREEN 1 /* disp_open flags: start fullscreen */
#define DISP_GL         2 /* draw with the GPU (EGL/GLES2), so that fullscreen the compositor can put
                             our buffer straight on screen and, with tearing allowed, at once instead
                             of at the next refresh. Falls back to shared memory without a GPU driver. */

/* Opens a window showing rgb24 pictures of w x h, displayed at 4:3, win_h pixels tall to start
   with (letterboxed when resized or fullscreen); flags DISP_*. on_key(u, c) gets each ASCII key pressed in the
   window (Return 13, Esc 27, F11 as 'f') and DISP_CLOSE; it runs on the window's event thread and
   must not call disp_* on the same window. NULL if there's no Wayland display (the reason is
   logged through logf). */
disp_t *disp_open(const char *title, int w, int h, int win_h, int flags,
                  void (*on_key)(void *u, int c), void *u,
                  void (*logf)(const char *fmt, ...));

/* Shows the picture as soon as the compositor can, replacing any picture not yet on screen
   (no queue). tref: a CLOCK_MONOTONIC time the picture's age is measured from (0 = none).
   With DISP_GL, always call it from the same thread (it holds the GL context).
   Returns 1 shown, 0 dropped (no free buffer, or the window isn't mapped yet), -1 window gone. */
int disp_present(disp_t *d, const uint8_t *rgb, double tref);
/* The same, saying that only rows y0..y1-1 changed since the last call: only those are copied and
   damaged (the window's buffers keep the rest). */
int disp_present_rows(disp_t *d, const uint8_t *rgb, int y0, int y1, double tref);

void disp_fullscreen(disp_t *d, int on);    /* 1 on, 0 off, -1 toggle */

typedef struct {
    double delay;       /* commit -> on screen, s, smoothed (0 until known) */
    double age;         /* tref -> on screen, s, smoothed (0 until known) */
    double refresh;     /* the output's refresh period, s (0 = unknown) */
    long shown, replaced, dropped;   /* counts since disp_open */
    unsigned flags;     /* wp_presentation flags of the last shown picture: 1 vsync (0 = shown
                           mid-refresh: tearing), 8 zero-copy (our buffer scanned out directly) */
    int gl;             /* drawing with the GPU */
    int win_w, win_h, fullscreen;   /* the window's size now */
} disp_stats_t;
void disp_stats(disp_t *d, disp_stats_t *s);

void disp_close(disp_t *d);
#endif
