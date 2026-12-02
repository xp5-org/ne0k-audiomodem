/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* plat_x11.c -- plat.h on Xlib.  C89. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/select.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include "plat.h"

static Display *dpy;
static Window win;
static GC gc;
static XImage *img;
static int iw, ih;
static Atom wm_delete;

int plat_open(int w, int h, int min_w, int min_h, const char *title)
{
    XSizeHints sh;
    int scr;
    dpy = XOpenDisplay(0);
    if (!dpy) { fprintf(stderr, "no X display (DISPLAY unset?).  Try: --selftest\n"); return 2; }
    scr = DefaultScreen(dpy);
    if (DefaultDepth(dpy, scr) < 24) { fprintf(stderr, "needs a 24-bit X visual\n"); return 2; }
    win = XCreateSimpleWindow(dpy, RootWindow(dpy, scr), 0, 0, (unsigned)w, (unsigned)h, 0, 0, 0);
    XStoreName(dpy, win, title);
    sh.flags = PMinSize; sh.min_width = min_w; sh.min_height = min_h;
    XSetWMNormalHints(dpy, win, &sh);
    XSelectInput(dpy, win, ExposureMask | ButtonPressMask | ButtonReleaseMask | PointerMotionMask |
                 KeyPressMask | KeyReleaseMask | StructureNotifyMask);
    wm_delete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &wm_delete, 1);
    gc = XCreateGC(dpy, win, 0, 0);
    XMapWindow(dpy, win);
    XFlush(dpy);
    return 0;
}

static int key_of(KeySym ks)
{
    switch (ks) {
    case XK_BackSpace: return PK_BACKSPACE;
    case XK_Delete: return PK_DEL;
    case XK_Return: case XK_KP_Enter: return PK_ENTER;
    case XK_Tab: return PK_TAB;
    case XK_Left: return PK_LEFT;
    case XK_Right: return PK_RIGHT;
    case XK_Up: return PK_UP;
    case XK_Down: return PK_DOWN;
    case XK_Home: return PK_HOME;
    case XK_End: return PK_END;
    case XK_Shift_L: case XK_Shift_R: return PK_SHIFT;
    case XK_Escape: return PK_ESC;
    case XK_Control_L: case XK_Control_R: return PK_CTRL;
    default: return ks >= XK_F1 && ks <= XK_F12 ? PK_F1 + (int)(ks - XK_F1) : PK_NONE;
    }
}

int plat_next(PEvent *e)
{
    XEvent ev;
    while (XPending(dpy)) {
        XNextEvent(dpy, &ev);
        memset(e, 0, sizeof *e);
        switch (ev.type) {
        case MotionNotify: e->type = PE_MOTION; e->x = ev.xmotion.x; e->y = ev.xmotion.y; return 1;
        case ButtonPress: case ButtonRelease:
            e->down = ev.type == ButtonPress; e->x = ev.xbutton.x; e->y = ev.xbutton.y;
            switch (ev.xbutton.button) {
            case Button1: e->type = PE_BUTTON; e->button = PB_LEFT; return 1;
            case Button2: e->type = PE_BUTTON; e->button = PB_MIDDLE; return 1;
            case Button3: e->type = PE_BUTTON; e->button = PB_RIGHT; return 1;
            case Button4: if (e->down) { e->type = PE_SCROLL; e->scroll = 1.0f; return 1; } break;
            case Button5: if (e->down) { e->type = PE_SCROLL; e->scroll = -1.0f; return 1; } break;
            default: break;
            }
            break;
        case KeyPress: case KeyRelease: {
            char kb[16];
            KeySym ks;
            int n = XLookupString(&ev.xkey, kb, sizeof kb, &ks, 0);
            e->type = PE_KEY; e->down = ev.type == KeyPress; e->key = key_of(ks);
            if (ev.xkey.state & ControlMask) e->mods |= PM_CTRL;
            if (ev.xkey.state & ShiftMask) e->mods |= PM_SHIFT;
            /* with Control held XLookupString gives a control code: report the letter instead */
            if (ks >= 32 && ks <= 126) e->ch = (int)ks;
            else if (n == 1 && (unsigned char)kb[0] >= 32 && kb[0] != 127) e->ch = (unsigned char)kb[0];
            return 1;
        }
        case ConfigureNotify:
            e->type = PE_RESIZE; e->x = ev.xconfigure.width; e->y = ev.xconfigure.height; return 1;
        case Expose:
            e->type = PE_RESIZE; e->x = -1; return 1;           /* redraw */
        case ClientMessage:
            if ((Atom)ev.xclient.data.l[0] == wm_delete) { e->type = PE_QUIT; return 1; }
            break;
        default: break;
        }
    }
    return 0;
}

int plat_wait(int fd)
{
    fd_set r;
    struct timeval tv;
    int xf = ConnectionNumber(dpy), mx = xf, i, rc;
    if (XPending(dpy)) return 0;
    FD_ZERO(&r); FD_SET(xf, &r);
    if (fd >= 0) { FD_SET(fd, &r); if (fd > mx) mx = fd; }
    for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0) { FD_SET(plat_fds[i], &r); if (plat_fds[i] > mx) mx = plat_fds[i]; }
    tv.tv_sec = plat_timeout_ms / 1000; tv.tv_usec = (plat_timeout_ms % 1000) * 1000;
    rc = select(mx + 1, &r, 0, 0, plat_timeout_ms > 0 ? &tv : 0);
    if (rc < 0) return 0;
    if (rc == 0) return 1;                                   /* the timer */
    return !FD_ISSET(xf, &r) || rc > 1;
}

void plat_present(const unsigned int *fb, int w, int h)
{
    int x, y;
    if (!img || iw != w || ih != h) {
        Visual *v = DefaultVisual(dpy, DefaultScreen(dpy));
        if (img) XDestroyImage(img);            /* frees its data too */
        img = XCreateImage(dpy, v, (unsigned)DefaultDepth(dpy, DefaultScreen(dpy)), ZPixmap, 0,
                           (char *)malloc((size_t)w * (size_t)h * 4), (unsigned)w, (unsigned)h, 32, 0);
        if (!img) return;
        iw = w; ih = h;
    }
    /* XPutPixel copes with any 24/32-bit visual and byte order; this is ~0.5 Mpixel per frame */
    if (img->bits_per_pixel == 32 && img->red_mask == 0xff0000 && img->byte_order == LSBFirst
        && img->bytes_per_line == w * 4) {
        unsigned char *d = (unsigned char *)img->data;
        const unsigned int *s = fb;
        long i, n = (long)w * h;
        for (i = 0; i < n; i++, s++, d += 4) {
            d[0] = (unsigned char)(*s); d[1] = (unsigned char)(*s >> 8); d[2] = (unsigned char)(*s >> 16); d[3] = 0;
        }
    } else {
        for (y = 0; y < h; y++) for (x = 0; x < w; x++) XPutPixel(img, x, y, fb[(long)y * w + x]);
    }
    XPutImage(dpy, win, gc, img, 0, 0, 0, 0, (unsigned)w, (unsigned)h);
    XFlush(dpy);
}

void plat_close(void)
{
    if (img) XDestroyImage(img);
    img = 0;
    if (dpy) XCloseDisplay(dpy);
    dpy = 0;
}

const char *plat_cfg_path(void) { return "ne0k-nuklear.cfg"; }
