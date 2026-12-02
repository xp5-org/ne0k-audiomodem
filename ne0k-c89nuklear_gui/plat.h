/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* plat.h -- the window layer under main.c.  main.c draws every frame into a 0x00RRGGBB pixel
 * buffer itself (built-in font, no server fonts), so a platform only opens a window, turns its
 * input into PEvents and shows the buffer:
 *
 *   plat_x11.c  Linux / BSD: Xlib (libX11 ships with every X desktop)
 *   plat_mac.c  macOS: Cocoa through the Objective-C runtime's C API (system frameworks only,
 *               nothing to install, no XQuartz)
 */
#ifndef NE0K_PLAT_H
#define NE0K_PLAT_H

enum { PE_NONE, PE_MOTION, PE_BUTTON, PE_SCROLL, PE_KEY, PE_RESIZE, PE_QUIT };
enum { PB_LEFT, PB_MIDDLE, PB_RIGHT };
enum { PK_NONE, PK_BACKSPACE, PK_DEL, PK_ENTER, PK_TAB, PK_LEFT, PK_RIGHT, PK_UP, PK_DOWN,
       PK_HOME, PK_END, PK_SHIFT, PK_ESC,
       PK_F1, PK_F2, PK_F3, PK_F4, PK_F5, PK_F6, PK_F7, PK_F8, PK_F9, PK_F10, PK_F11, PK_F12, PK_CTRL };
#define PM_CTRL  1      /* Control on X11, Command on macOS */
#define PM_SHIFT 2

typedef struct {
    int type;
    int x, y;           /* PE_MOTION, PE_BUTTON; PE_RESIZE: new width, height */
    int button, down;   /* PE_BUTTON; down also for PE_KEY */
    int key;            /* PE_KEY: PK_*; PK_NONE with ch for a printable key */
    int ch;             /* PE_KEY: printable ASCII 32..126 (lower case unless shifted), else 0 */
    int mods;           /* PE_KEY: PM_* */
    float scroll;       /* PE_SCROLL: +1 up, -1 down */
} PEvent;

/* 0 on success; prints why and returns non-zero when there is no display */
int plat_open(int w, int h, int min_w, int min_h, const char *title);
/* next queued event: 1 and *e filled, 0 when the queue is empty */
int plat_next(PEvent *e);
/* defined by main.c: more descriptors to wake on (-1 = unused: serial console, data port, audio, TCP
   control clients) and a timer (wake after plat_timeout_ms even with nothing to read; 0 = never) */
#define PLAT_NFD 12
extern int plat_fds[PLAT_NFD];
extern int plat_timeout_ms;
/* block until input arrives, fd (>= 0) or one of plat_fds is readable, or plat_timeout_ms passes;
   returns 1 for a readable descriptor or the timer, 0 when window input is waiting */
int plat_wait(int fd);
/* show a w x h 0x00RRGGBB buffer, row 0 at the top */
void plat_present(const unsigned int *fb, int w, int h);
void plat_close(void);
/* where Settings are saved: the working directory on X11, Application Support on macOS
   (an app started from Finder runs in / ) */
const char *plat_cfg_path(void);

#endif
