/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* plat_mac.c -- plat.h on Cocoa, written in C89 against the Objective-C runtime's C API.
 *
 * Links only system frameworks (AppKit, QuartzCore, CoreGraphics, libobjc), so the app runs on a
 * stock Mac: no XQuartz, no Homebrew.  The frame buffer becomes a CGImage set as the content
 * view's layer contents (nearest-neighbour scaling, so Retina screens get crisp doubled pixels).
 *
 * The SDK headers are not included: objc.h types BOOL as C99 bool on arm64 and the CF/CG headers
 * use typed enums, neither of which is C89.  The few symbols used are declared here; every
 * objc_msgSend call is cast to its exact prototype, which is what makes it ABI-correct.
 */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/select.h>
#include <sys/time.h>
#include "plat.h"

typedef struct objc_object *id;
typedef struct objc_selector *SEL;
typedef signed char OBOOL;           /* BOOL results: only the low byte is read */
typedef double CGFloat;              /* 64-bit macOS */
typedef struct { CGFloat x, y; } NSPoint;
typedef struct { CGFloat w, h; } NSSize;
typedef struct { NSPoint o; NSSize s; } NSRect;

extern id objc_getClass(const char *name);
extern SEL sel_registerName(const char *name);
extern void objc_msgSend(void);
#if defined(__x86_64__)
extern void objc_msgSend_stret(void);
#endif
extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);
extern id NSDefaultRunLoopMode;      /* NSString * */
extern id kCAFilterNearest;          /* NSString * */

extern void *CGColorSpaceCreateDeviceRGB(void);
extern void CGColorSpaceRelease(void *cs);
extern void *CGDataProviderCreateWithData(void *info, const void *data, size_t size,
                                          void (*release)(void *info, const void *data, size_t size));
extern void CGDataProviderRelease(void *p);
extern void *CGImageCreate(size_t w, size_t h, size_t bpc, size_t bpp, size_t bpr, void *cs,
                           unsigned int info, void *provider, const CGFloat *decode,
                           unsigned char interpolate, int intent);
extern void CGImageRelease(void *img);

/* typed objc_msgSend shapes */
typedef id (*MsgId)(id, SEL);
typedef id (*MsgIdId)(id, SEL, id);
typedef id (*MsgIdStr)(id, SEL, const char *);
typedef void (*MsgV)(id, SEL);
typedef void (*MsgVId)(id, SEL, id);
typedef void (*MsgVB)(id, SEL, OBOOL);
typedef void (*MsgVL)(id, SEL, long);
typedef void (*MsgVSize)(id, SEL, NSSize);
typedef OBOOL (*MsgB)(id, SEL);
typedef unsigned long (*MsgUL)(id, SEL);
typedef unsigned short (*MsgUS)(id, SEL);
typedef double (*MsgD)(id, SEL);
typedef id (*MsgIdD)(id, SEL, double);
typedef NSPoint (*MsgPt)(id, SEL);
typedef NSRect (*MsgRect)(id, SEL);
typedef id (*MsgInit)(id, SEL, NSRect, unsigned long, unsigned long, OBOOL);
typedef id (*MsgNext)(id, SEL, unsigned long, id, id, OBOOL);

#define MSG(T) ((T)objc_msgSend)
#define S(n) sel_registerName(n)
#define C(n) objc_getClass(n)

static id app, win, view, pending;
static int vw, vh, closed;
static char cfg[1024];

static NSRect frame_of(id o)
{
#if defined(__x86_64__)
    return ((NSRect (*)(id, SEL))objc_msgSend_stret)(o, S("frame"));   /* 32-byte struct */
#else
    return MSG(MsgRect)(o, S("frame"));
#endif
}

static id nsstr(const char *s) { return MSG(MsgIdStr)((id)C("NSString"), S("stringWithUTF8String:"), s); }

int plat_open(int w, int h, int min_w, int min_h, const char *title)
{
    void *pool = objc_autoreleasePoolPush();
    NSRect r;
    NSSize mn;
    app = MSG(MsgId)((id)C("NSApplication"), S("sharedApplication"));
    if (!app) { fprintf(stderr, "no NSApplication\n"); return 2; }
    MSG(MsgVL)(app, S("setActivationPolicy:"), 0L);                    /* regular app: Dock, menu bar, focus */
    r.o.x = 0; r.o.y = 0; r.s.w = w; r.s.h = h;
    win = MSG(MsgId)((id)C("NSWindow"), S("alloc"));
    win = MSG(MsgInit)(win, S("initWithContentRect:styleMask:backing:defer:"), r,
                       1UL | 2UL | 4UL | 8UL,  /* titled, closable, miniaturizable, resizable */
                       2UL, 0);                /* buffered */
    MSG(MsgVB)(win, S("setReleasedWhenClosed:"), 0);
    MSG(MsgVId)(win, S("setTitle:"), nsstr(title));
    mn.w = min_w; mn.h = min_h;
    MSG(MsgVSize)(win, S("setContentMinSize:"), mn);
    MSG(MsgVB)(win, S("setAcceptsMouseMovedEvents:"), 1);
    view = MSG(MsgId)(win, S("contentView"));
    MSG(MsgVB)(view, S("setWantsLayer:"), 1);
    MSG(MsgVId)(MSG(MsgId)(view, S("layer")), S("setMagnificationFilter:"), kCAFilterNearest);
    MSG(MsgV)(win, S("center"));
    MSG(MsgVId)(win, S("makeKeyAndOrderFront:"), 0);
    MSG(MsgV)(app, S("finishLaunching"));
    MSG(MsgVB)(app, S("activateIgnoringOtherApps:"), 1);
    vw = w; vh = h;
    objc_autoreleasePoolPop(pool);
    return 0;
}

static int key_of(unsigned short kc)
{
    switch (kc) {
    case 51: return PK_BACKSPACE;
    case 117: return PK_DEL;
    case 36: case 76: return PK_ENTER;
    case 48: return PK_TAB;
    case 123: return PK_LEFT;
    case 124: return PK_RIGHT;
    case 125: return PK_DOWN;
    case 126: return PK_UP;
    case 115: return PK_HOME;
    case 119: return PK_END;
    case 53: return PK_ESC;
    case 122: return PK_F1;
    case 120: return PK_F2;
    case 99: return PK_F3;
    case 118: return PK_F4;
    case 96: return PK_F5;
    case 97: return PK_F6;
    case 98: return PK_F7;
    case 100: return PK_F8;
    case 101: return PK_F9;
    case 109: return PK_F10;
    case 103: return PK_F11;
    case 111: return PK_F12;
    default: return PK_NONE;
    }
}

static int ctrl_owed = -1;   /* a Control edge not handed out yet: Shift changed in the same event */

/* one NSEvent -> at most one PEvent; returns 1 when *e was filled */
static int translate(id ev, PEvent *e)
{
    unsigned long type = MSG(MsgUL)(ev, S("type"));
    unsigned long fl = MSG(MsgUL)(ev, S("modifierFlags"));
    int mine = MSG(MsgId)(ev, S("window")) == win, out = 0;
    memset(e, 0, sizeof *e);
    if (fl & (1UL << 17)) e->mods |= PM_SHIFT;
    if (fl & ((1UL << 18) | (1UL << 20))) e->mods |= PM_CTRL;       /* Control or Command */
    switch (type) {
    case 1: case 2: case 3: case 4: case 25: case 26:                 /* mouse down/up: left, right, other */
    case 5: case 6: case 7: case 27: {                                /* moved, dragged */
        NSPoint p;
        if (!mine) break;
        p = MSG(MsgPt)(ev, S("locationInWindow"));
        e->x = (int)p.x; e->y = vh - 1 - (int)p.y;
        if (e->y < 0) break;                                          /* title bar */
        if (type == 5 || type == 6 || type == 7 || type == 27) { e->type = PE_MOTION; out = 1; break; }
        e->type = PE_BUTTON;
        e->down = type == 1 || type == 3 || type == 25;
        e->button = (type == 1 || type == 2) ? PB_LEFT : (type == 3 || type == 4) ? PB_RIGHT : PB_MIDDLE;
        if (e->button == PB_LEFT && (fl & (1UL << 18))) e->button = PB_RIGHT;  /* ctrl-click */
        out = 1;
    } break;
    case 22: {                                                        /* scroll wheel / trackpad */
        double dy = MSG(MsgD)(ev, S("scrollingDeltaY"));
        if (MSG(MsgB)(ev, S("hasPreciseScrollingDeltas"))) dy /= 10.0;
        if (dy != 0.0 && mine) { e->type = PE_SCROLL; e->scroll = (float)dy; out = 1; }
    } break;
    case 10: case 11: {                                               /* key down / up */
        id s = MSG(MsgId)(ev, S((e->mods & PM_CTRL) ? "charactersIgnoringModifiers" : "characters"));
        const char *u = s ? (const char *)MSG(MsgId)(s, S("UTF8String")) : 0;
        e->type = PE_KEY; e->down = type == 10;
        e->key = key_of(MSG(MsgUS)(ev, S("keyCode")));
        if (e->key == PK_NONE && u && (unsigned char)u[0] >= 32 && (unsigned char)u[0] < 127) e->ch = u[0];
        out = e->key != PK_NONE || e->ch;
    } break;
    case 12: {                                 /* modifiers changed: Shift for text selection, Control as a key of its own */
        static int shift, ctrl;
        int now = (fl & (1UL << 17)) != 0, cnow = (fl & (1UL << 18)) != 0;
        if (cnow != ctrl) { ctrl = cnow; ctrl_owed = cnow; }
        if (now != shift) { shift = now; e->type = PE_KEY; e->key = PK_SHIFT; e->down = now; out = 1; }
        else if (ctrl_owed >= 0) { e->type = PE_KEY; e->key = PK_CTRL; e->down = ctrl_owed; ctrl_owed = -1; out = 1; }
    } break;
    default: break;
    }
    /* AppKit handles the rest (title bar drags, resize, close button, Dock).  Keys stay with us:
       no responder takes them and AppKit would beep. */
    if (type != 10 && type != 11) MSG(MsgVId)(app, S("sendEvent:"), ev);
    return out;
}

static int state_event(PEvent *e)
{
    NSRect f;
    memset(e, 0, sizeof *e);
    if (!closed && !MSG(MsgB)(win, S("isVisible")) && !MSG(MsgB)(win, S("isMiniaturized"))) {
        closed = 1; e->type = PE_QUIT; return 1;
    }
    f = frame_of(view);
    if ((int)f.s.w != vw || (int)f.s.h != vh) {
        vw = (int)f.s.w; vh = (int)f.s.h;
        e->type = PE_RESIZE; e->x = vw; e->y = vh; return 1;
    }
    return 0;
}

int plat_next(PEvent *e)
{
    void *pool = objc_autoreleasePoolPush();
    int got = 0;
    if (pending) {
        id ev = pending;
        pending = 0;
        got = translate(ev, e);
        MSG(MsgV)(ev, S("release"));
    }
    if (!got && ctrl_owed >= 0) {
        memset(e, 0, sizeof *e);
        e->type = PE_KEY; e->key = PK_CTRL; e->down = ctrl_owed; ctrl_owed = -1; got = 1;
    }
    while (!got) {
        id ev = MSG(MsgNext)(app, S("nextEventMatchingMask:untilDate:inMode:dequeue:"), ~0UL,
                             MSG(MsgId)((id)C("NSDate"), S("distantPast")), NSDefaultRunLoopMode, 1);
        if (!ev) break;
        got = translate(ev, e);
    }
    if (!got) got = state_event(e);
    objc_autoreleasePoolPop(pool);
    return got;
}

int plat_wait(int fd)
{
    int i, mx = fd, any = fd >= 0, waited = 0;
    for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0) { any = 1; if (plat_fds[i] > mx) mx = plat_fds[i]; }
    for (;;) {
        void *pool = objc_autoreleasePoolPush();
        id ev = MSG(MsgNext)(app, S("nextEventMatchingMask:untilDate:inMode:dequeue:"), ~0UL,
                             MSG(MsgIdD)((id)C("NSDate"), S("dateWithTimeIntervalSinceNow:"), any || plat_timeout_ms > 0 ? 0.02 : 1.0),
                             NSDefaultRunLoopMode, 1);
        if (ev) pending = MSG(MsgId)(ev, S("retain"));
        objc_autoreleasePoolPop(pool);
        if (pending) return 0;
        if (any) {
            fd_set r;
            struct timeval tv;
            FD_ZERO(&r);
            if (fd >= 0) FD_SET(fd, &r);
            for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0) FD_SET(plat_fds[i], &r);
            tv.tv_sec = 0; tv.tv_usec = 0;
            if (select(mx + 1, &r, 0, 0, &tv) > 0) return 1;
        }
        waited += 20;
        if (plat_timeout_ms > 0 && waited >= plat_timeout_ms) return 1;     /* the timer */
    }
}

static void free_pixels(void *info, const void *data, size_t size) { (void)info; (void)size; free((void *)data); }

void plat_present(const unsigned int *fb, int w, int h)
{
    void *pool = objc_autoreleasePoolPush();
    size_t n = (size_t)w * (size_t)h * 4;
    void *px = malloc(n), *cs, *dp, *img;
    id ca = (id)C("CATransaction");
    if (!px) { objc_autoreleasePoolPop(pool); return; }
    memcpy(px, fb, n);
    cs = CGColorSpaceCreateDeviceRGB();
    dp = CGDataProviderCreateWithData(0, px, n, free_pixels);
    /* 0x00RRGGBB words, little-endian: kCGBitmapByteOrder32Little | kCGImageAlphaNoneSkipFirst */
    img = CGImageCreate((size_t)w, (size_t)h, 8, 32, (size_t)w * 4, cs, (2U << 12) | 6U, dp, 0, 0, 0);
    MSG(MsgV)(ca, S("begin"));
    MSG(MsgVB)(ca, S("setDisableActions:"), 1);
    MSG(MsgVId)(MSG(MsgId)(view, S("layer")), S("setContents:"), (id)img);
    MSG(MsgV)(ca, S("commit"));
    CGImageRelease(img);
    CGDataProviderRelease(dp);
    CGColorSpaceRelease(cs);
    objc_autoreleasePoolPop(pool);
}

void plat_close(void)
{
    if (win && !closed) MSG(MsgV)(win, S("close"));
}

const char *plat_cfg_path(void)
{
    const char *home = getenv("HOME");
    if (!cfg[0]) {
        if (home && strlen(home) < sizeof cfg - 64) sprintf(cfg, "%s/Library/Application Support/ne0k-nuklear.cfg", home);
        else strcpy(cfg, "ne0k-nuklear.cfg");
    }
    return cfg;
}
