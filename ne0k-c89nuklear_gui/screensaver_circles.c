/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* screensaver_circles.c -- falling circles with bump physics, C89.
 *
 * Circles spawn at the top edge, fall at a fixed speed and rest on the bottom edge.  Two circles that overlap
 * push each other apart.  At SC_MAX circles the oldest is dropped when a new one spawns.
 *
 * Physics runs in fixed 1/30 s steps whatever the frame rate, so the fall speed does not change with it.  The area
 * may change size between frames: positions are kept and clamped into the new one.
 *
 * The work is bounded whatever happens on screen.  A step is one pass over the pairs, at most SC_MAX * (SC_MAX - 1)
 * / 2 of them, and a bump moves only the two circles it names: nothing calls back into the pair loop, so a pile
 * settles over later steps instead of in a chain inside one.  A frame takes at most SC_MAX_STEPS steps; time beyond
 * that, such as the hours the saver was off, is dropped rather than counted down.
 *
 * Use, from the code that owns the screen:
 *     if (sc_circles_update(w, h, now_ms)) { clear the area; sc_circles_paint(ring, user); }
 * with w, h the area's size, now_ms any millisecond clock, and ring a function that draws one outline.
 * sc_circles_reset() empties the screen and restarts the spawn timer.  Memory: the circle table is static,
 * SC_MAX * sizeof (sc_circle) bytes; nothing is allocated. */
#include <string.h>
#include <math.h>
#include "screensaver_circles.h"

#define SC_MIN_RADIUS 8
#define SC_MAX_RADIUS 64
#define SC_SPEED 0.5f              /* pixels per step */
#define SC_MAX 50                  /* circles on screen */
#define SC_STEP_MS 33              /* 30 steps per second */
#define SC_SPAWN_MS 700
#define SC_MAX_STEPS 4             /* steps taken in one frame after a stall, the rest is dropped */

typedef struct {
    float x, y, r;                 /* centre and radius, relative to the area's top left */
    unsigned char cr, cg, cb;
} sc_circle;

static sc_circle sc_list[SC_MAX];  /* oldest first */
static int sc_n;
static unsigned long sc_seed = 1UL;
static unsigned long sc_last_ms, sc_spawn_ms, sc_acc_ms;
static int sc_started;

/* 32-bit LCG, the high bits are the good ones */
static unsigned long sc_rand(void)
{
    sc_seed = (sc_seed * 1103515245UL + 12345UL) & 0xFFFFFFFFUL;
    return (sc_seed >> 8) & 0xFFFFFFUL;
}

/* uniform integer lo..hi */
static int sc_range(int lo, int hi)
{
    if (hi <= lo) return lo;
    return lo + (int)(sc_rand() % (unsigned long)(hi - lo + 1));
}

void sc_circles_reset(void)
{
    sc_n = 0;
    sc_started = 0;
}

static void sc_spawn(float w)
{
    sc_circle c;
    int r = sc_range(SC_MIN_RADIUS, SC_MAX_RADIUS);

    c.r = (float)r;
    c.x = (float)sc_range(r, (int)w - r);
    c.y = 0.0f;
    c.cr = (unsigned char)sc_range(64, 255);   /* not near black: the area is black */
    c.cg = (unsigned char)sc_range(64, 255);
    c.cb = (unsigned char)sc_range(64, 255);
    if (sc_n >= SC_MAX) {
        memmove(&sc_list[0], &sc_list[1], sizeof(sc_circle) * (size_t)(SC_MAX - 1));
        sc_n = SC_MAX - 1;
    }
    sc_list[sc_n++] = c;
}

/* push two overlapping circles apart along the line between their centres, each by half the overlap */
static void sc_bump(sc_circle *a, sc_circle *b, float dx, float dy, float d2)
{
    float dist = (float)sqrt((double)d2), overlap, ux, uy;

    if (dist < 0.0001f) { ux = 1.0f; uy = 0.0f; dist = 0.0f; }   /* same centre: separate sideways */
    else { ux = dx / dist; uy = dy / dist; }
    overlap = 0.5f * (a->r + b->r - dist);
    a->x -= overlap * ux;
    a->y -= overlap * uy;
    b->x += overlap * ux;
    b->y += overlap * uy;
}

/* one step: every circle falls, each overlapping pair is pushed apart once, then all are clamped into the area */
static void sc_step(float w, float h)
{
    int i, j;

    for (i = 0; i < sc_n; i++) sc_list[i].y += SC_SPEED;
    for (i = 0; i < sc_n; i++) {
        sc_circle *c = &sc_list[i];

        for (j = i + 1; j < sc_n; j++) {
            sc_circle *o = &sc_list[j];
            float dx = o->x - c->x, dy = o->y - c->y, md = c->r + o->r;

            if (dx > md || dx < -md || dy > md || dy < -md) continue;   /* boxes apart: no multiply needed */
            if (dx * dx + dy * dy < md * md) sc_bump(c, o, dx, dy, dx * dx + dy * dy);
        }
    }
    for (i = 0; i < sc_n; i++) {               /* a bump or a resize must not leave one outside the area */
        sc_circle *c = &sc_list[i];

        if (c->x < c->r) c->x = c->r;
        if (c->x > w - c->r) c->x = w - c->r;
        if (c->y > h - c->r) c->y = h - c->r;  /* the floor */
    }
}

int sc_circles_update(float w, float h, unsigned long now_ms)
{
    if (w < 2.0f * SC_MAX_RADIUS || h < 2.0f * SC_MAX_RADIUS) return 0;   /* too small for the largest circle */
    if (!sc_started) {
        sc_started = 1;
        sc_seed = (now_ms * 2654435761UL + 1UL) & 0xFFFFFFFFUL;
        sc_last_ms = now_ms;
        sc_spawn_ms = now_ms;
        sc_acc_ms = 0;
        sc_n = 0;
    }
    sc_acc_ms += now_ms - sc_last_ms;
    sc_last_ms = now_ms;
    if (sc_acc_ms > (unsigned long)(SC_MAX_STEPS * SC_STEP_MS)) sc_acc_ms = (unsigned long)(SC_MAX_STEPS * SC_STEP_MS);
    while (sc_acc_ms >= SC_STEP_MS) {
        sc_acc_ms -= SC_STEP_MS;
        sc_step(w, h);
    }
    if (now_ms - sc_spawn_ms >= SC_SPAWN_MS) {
        sc_spawn(w);
        sc_spawn_ms = now_ms;
    }
    return 1;
}

void sc_circles_paint(sc_ring_fn ring, void *u)
{
    int i;

    for (i = 0; i < sc_n; i++) {
        const sc_circle *c = &sc_list[i];

        ring(u, (int)c->x, (int)c->y, (int)c->r, ((unsigned long)c->cr << 16) | ((unsigned long)c->cg << 8) | c->cb);
    }
}
