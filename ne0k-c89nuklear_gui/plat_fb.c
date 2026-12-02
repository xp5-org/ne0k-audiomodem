/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* plat_fb.c -- plat.h on the Linux framebuffer (/dev/fb0) + evdev (/dev/input/event*).  C89.
 * No X server, no libX11, no libc beyond the plain system calls: for a one-app Linux guest
 * (kernel + this binary as /init) on i586.  The UI fills the whole framebuffer: the first event
 * is a PE_RESIZE to the framebuffer size.  Keyboard = US layout.  The mouse is relative; the
 * pointer is drawn here (a small arrow) because the UI buffer carries none.
 *   env NE0K_FB=/dev/fb0   NE0K_INPUT=/dev/input/eventN,eventM   (default: scan event0..31)
 * Ctrl+Q quits (main.c).  16, 24 and 32 bits per pixel are handled. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <linux/fb.h>
#include <linux/input.h>
#include <linux/kd.h>
#include "plat.h"

#define MAXIN 8
#define BITSZ(n) (((n) + 7) / 8)

static int fbfd = -1, ttyfd = -1, nin = 0, infd[MAXIN];
static unsigned char *fbmem;
static long fbsize, stride;
static int fw, fh, bpp, started, mx, my, shift_dn, ctrl_dn, resend = 1;
static unsigned rsh, gsh, bsh, rlen, glen, blen;
static const unsigned int *lastfb;
static int lastw, lasth;

static const char K0[] = "\0\0" "1234567890-=\0\0" "qwertyuiop[]\0\0" "asdfghjkl;'`\0\\" "zxcvbnm,./\0\0\0 ";
static const char K1[] = "\0\0" "!@#$%^&*()_+\0\0" "QWERTYUIOP{}\0\0" "ASDFGHJKL:\"~\0|" "ZXCVBNM<>?\0\0\0 ";

static int is_bit(const unsigned char *m, int n) { return (m[n / 8] >> (n % 8)) & 1; }

/* the PS/2 mouse (psmouse) probes a moment after boot, after this program has started: plat_wait rescans
   until both a keyboard and a pointer have shown up */
static int have_idx[32], have_kbd, have_ptr;
static int try_input(const char *path)
{
    unsigned char ev[BITSZ(EV_MAX + 1)], key[BITSZ(KEY_MAX + 1)], rel[BITSZ(REL_MAX + 1)];
    int fd, ok = 0;
    if (nin >= MAXIN) return 0;
    fd = open(path, O_RDONLY | O_NONBLOCK);
    if (fd < 0) return 0;
    memset(ev, 0, sizeof ev); memset(key, 0, sizeof key); memset(rel, 0, sizeof rel);
    if (ioctl(fd, EVIOCGBIT(0, sizeof ev), ev) >= 0) {
        if (is_bit(ev, EV_KEY)) {
            ioctl(fd, EVIOCGBIT(EV_KEY, sizeof key), key);
            if (is_bit(key, KEY_A)) { ok = 1; have_kbd = 1; }
            else if (is_bit(key, BTN_LEFT)) ok = 1;      /* mouse buttons */
        }
        if (is_bit(ev, EV_REL)) { ioctl(fd, EVIOCGBIT(EV_REL, sizeof rel), rel); if (is_bit(rel, REL_X)) { ok = 1; have_ptr = 1; } }
    }
    if (ok) infd[nin++] = fd; else close(fd);
    return ok;
}

static void find_inputs(void)
{
    const char *e = getenv("NE0K_INPUT");
    char p[64];
    int i;
    if (e && *e) {
        char list[256], *t;
        strncpy(list, e, sizeof list - 1); list[sizeof list - 1] = 0;
        for (t = strtok(list, ","); t; t = strtok(0, ",")) {
            if (*t == '/') try_input(t);
            else { sprintf(p, "/dev/input/%.40s", t); try_input(p); }
        }
        return;
    }
    for (i = 0; i < 32; i++) {
        if (have_idx[i]) continue;
        sprintf(p, "/dev/input/event%d", i);
        if (try_input(p)) have_idx[i] = 1;
    }
}



int plat_open(int w, int h, int min_w, int min_h, const char *title)
{
    struct fb_var_screeninfo v;
    struct fb_fix_screeninfo f;
    const char *dev = getenv("NE0K_FB");
    (void)w; (void)h; (void)title;
    if (getpid() == 1) mount("proc", "/proc", "proc", 0, 0);   /* the program is init: /proc for INFO's memory lines */
    fbfd = open(dev && *dev ? dev : "/dev/fb0", O_RDWR);
    if (fbfd < 0) { fprintf(stderr, "cannot open framebuffer: %s (CONFIG_FB, vesafb/vga16fb?).  Try: --selftest\n", strerror(errno)); return 2; }
    if (ioctl(fbfd, FBIOGET_VSCREENINFO, &v) < 0 || ioctl(fbfd, FBIOGET_FSCREENINFO, &f) < 0) {
        fprintf(stderr, "framebuffer ioctl failed: %s\n", strerror(errno)); return 2;
    }
    if (v.bits_per_pixel != 16 && v.bits_per_pixel != 24 && v.bits_per_pixel != 32) {
        fprintf(stderr, "framebuffer is %u bpp; needs 16, 24 or 32\n", v.bits_per_pixel); return 2;
    }
    fw = (int)v.xres; fh = (int)v.yres; bpp = (int)v.bits_per_pixel; stride = (long)f.line_length;
    if (fw < min_w || fh < min_h) { fprintf(stderr, "framebuffer %dx%d is below the %dx%d minimum\n", fw, fh, min_w, min_h); return 2; }
    rsh = v.red.offset; gsh = v.green.offset; bsh = v.blue.offset;
    rlen = v.red.length; glen = v.green.length; blen = v.blue.length;
    fbsize = stride * (long)v.yres_virtual;
    fbmem = (unsigned char *)mmap(0, (size_t)fbsize, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
    if (fbmem == (unsigned char *)MAP_FAILED) { fprintf(stderr, "mmap framebuffer: %s\n", strerror(errno)); fbmem = 0; return 2; }
    find_inputs();
    if (!nin) fprintf(stderr, "warning: no keyboard/mouse in /dev/input (CONFIG_INPUT_EVDEV, i8042, devtmpfs?)\n");
    ttyfd = open("/dev/tty0", O_RDWR);                       /* hide the text cursor / console redraws */
    if (ttyfd >= 0) ioctl(ttyfd, KDSETMODE, KD_GRAPHICS);
    mx = fw / 2; my = fh / 2; started = 1; resend = 1;
    return 0;
}

static int clampi(int a, int lo, int hi) { return a < lo ? lo : a > hi ? hi : a; }

static int key_of(int code)
{
    switch (code) {
    case KEY_BACKSPACE: return PK_BACKSPACE;
    case KEY_DELETE: return PK_DEL;
    case KEY_ENTER: case KEY_KPENTER: return PK_ENTER;
    case KEY_TAB: return PK_TAB;
    case KEY_LEFT: return PK_LEFT;
    case KEY_RIGHT: return PK_RIGHT;
    case KEY_UP: return PK_UP;
    case KEY_DOWN: return PK_DOWN;
    case KEY_HOME: return PK_HOME;
    case KEY_END: return PK_END;
    case KEY_LEFTSHIFT: case KEY_RIGHTSHIFT: return PK_SHIFT;
    case KEY_ESC: return PK_ESC;
    case KEY_LEFTCTRL: case KEY_RIGHTCTRL: return PK_CTRL;
    case KEY_F11: return PK_F11;
    case KEY_F12: return PK_F12;
    default: return code >= KEY_F1 && code <= KEY_F10 ? PK_F1 + (code - KEY_F1) : PK_NONE;
    }
}

static int read_one(int fd, PEvent *e)
{
    struct input_event ie;
    for (;;) {
        ssize_t n = read(fd, &ie, sizeof ie);
        if (n != (ssize_t)sizeof ie) return 0;
        memset(e, 0, sizeof *e);
        if (ie.type == EV_REL) {
            if (ie.code == REL_X) { mx = clampi(mx + ie.value, 0, fw - 1); e->type = PE_MOTION; }
            else if (ie.code == REL_Y) { my = clampi(my + ie.value, 0, fh - 1); e->type = PE_MOTION; }
            else if (ie.code == REL_WHEEL) { e->type = PE_SCROLL; e->scroll = ie.value > 0 ? 1.0f : -1.0f; }
            else continue;
            e->x = mx; e->y = my; return 1;
        }
        if (ie.type == EV_KEY && ie.value != 2) {                /* 2 = autorepeat: the UI has its own */
            int dn = ie.value != 0;
            if (ie.code == BTN_LEFT || ie.code == BTN_RIGHT || ie.code == BTN_MIDDLE) {
                e->type = PE_BUTTON; e->down = dn; e->x = mx; e->y = my;
                e->button = ie.code == BTN_LEFT ? PB_LEFT : ie.code == BTN_RIGHT ? PB_RIGHT : PB_MIDDLE;
                return 1;
            }
            if (ie.code == KEY_LEFTSHIFT || ie.code == KEY_RIGHTSHIFT) shift_dn = dn;
            if (ie.code == KEY_LEFTCTRL || ie.code == KEY_RIGHTCTRL) ctrl_dn = dn;
            e->type = PE_KEY; e->down = dn; e->key = key_of(ie.code);
            if (ctrl_dn) e->mods |= PM_CTRL;
            if (shift_dn) e->mods |= PM_SHIFT;
            if (ie.code == KEY_SPACE) e->ch = ' ';
            else if (ie.code > 1 && ie.code < (int)sizeof K0 - 1 && K0[ie.code]) e->ch = (unsigned char)(shift_dn ? K1[ie.code] : K0[ie.code]);
            if (e->key == PK_NONE && !e->ch) continue;      /* Ctrl itself etc.: carried in mods */
            return 1;
        }
    }
}

int plat_next(PEvent *e)
{
    int i;
    if (resend) { resend = 0; memset(e, 0, sizeof *e); e->type = PE_RESIZE; e->x = fw; e->y = fh; return 1; }
    for (i = 0; i < nin; i++) if (read_one(infd[i], e)) return 1;
    return 0;
}

int plat_wait(int fd)
{
    fd_set r;
    struct timeval tv;
    int i, m = fd, rc, scan = !(have_kbd && have_ptr);
    FD_ZERO(&r);
    for (i = 0; i < nin; i++) { FD_SET(infd[i], &r); if (infd[i] > m) m = infd[i]; }
    if (fd >= 0) FD_SET(fd, &r);
    for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0) { FD_SET(plat_fds[i], &r); if (plat_fds[i] > m) m = plat_fds[i]; }
    if (m < 0 && !scan && plat_timeout_ms <= 0) return 0;
    tv.tv_sec = scan ? 1 : plat_timeout_ms / 1000; tv.tv_usec = scan ? 0 : (plat_timeout_ms % 1000) * 1000;
    if (scan && plat_timeout_ms > 0 && plat_timeout_ms < 1000) { tv.tv_sec = 0; tv.tv_usec = plat_timeout_ms * 1000; }
    rc = select(m + 1, &r, 0, 0, scan || plat_timeout_ms > 0 ? &tv : 0);
    if (rc < 0) return 0;
    if (rc == 0 && scan) { int n0 = nin; find_inputs(); if (nin != n0) resend = 1; return plat_timeout_ms > 0; }
    if (rc == 0) return 1;                                   /* the timer */
    if (fd >= 0 && FD_ISSET(fd, &r)) return 1;
    for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0 && FD_ISSET(plat_fds[i], &r)) return 1;
    return 0;
}

static unsigned pack(unsigned c)
{
    unsigned r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255;
    return ((r >> (8 - rlen)) << rsh) | ((g >> (8 - glen)) << gsh) | ((b >> (8 - blen)) << bsh);
}

static void put(int x, int y, unsigned c)
{
    unsigned char *p;
    unsigned v;
    if (x < 0 || y < 0 || x >= fw || y >= fh) return;
    p = fbmem + (long)y * stride + (long)x * (bpp / 8);
    v = pack(c);
    if (bpp == 32) *(unsigned *)p = v;
    else if (bpp == 16) *(unsigned short *)p = (unsigned short)v;
    else { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); p[2] = (unsigned char)(v >> 16); }
}

static void cursor(void)
{
    int i, j;
    for (j = 0; j < 12; j++) for (i = 0; i <= j && i < 8; i++) {           /* arrow: white fill, black edge */
        unsigned c = (i == 0 || i == j || j == 11 || i == 7) ? 0x000000u : 0xffffffu;
        put(mx + i, my + j, c);
    }
}

void plat_present(const unsigned int *fb, int w, int h)
{
    int x, y, ox, oy, cw = w < fw ? w : fw, ch = h < fh ? h : fh;
    if (!fbmem) return;
    lastfb = fb; lastw = w; lasth = h;
    ox = (fw - cw) / 2; oy = (fh - ch) / 2;
    for (y = 0; y < ch; y++) {
        const unsigned int *s = fb + (long)y * w;
        unsigned char *d = fbmem + (long)(y + oy) * stride + (long)ox * (bpp / 8);
        if (bpp == 32 && rsh == 16 && gsh == 8 && bsh == 0) { memcpy(d, s, (size_t)cw * 4); continue; }
        for (x = 0; x < cw; x++) {
            unsigned v = pack(s[x]);
            if (bpp == 32) ((unsigned *)d)[x] = v;
            else if (bpp == 16) ((unsigned short *)d)[x] = (unsigned short)v;
            else { d[x * 3] = (unsigned char)v; d[x * 3 + 1] = (unsigned char)(v >> 8); d[x * 3 + 2] = (unsigned char)(v >> 16); }
        }
    }
    cursor();
}

void plat_close(void)
{
    int i;
    if (ttyfd >= 0) { ioctl(ttyfd, KDSETMODE, KD_TEXT); close(ttyfd); ttyfd = -1; }
    for (i = 0; i < nin; i++) close(infd[i]);
    nin = 0;
    if (fbmem) munmap(fbmem, (size_t)fbsize);
    fbmem = 0;
    if (fbfd >= 0) close(fbfd);
    fbfd = -1;
}

const char *plat_cfg_path(void) { return "ne0k-nuklear.cfg"; }
