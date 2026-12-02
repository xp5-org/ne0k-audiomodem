/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* screensaver_circles.h -- falling circles with bump physics, C89; see screensaver_circles.c */
#ifndef NE0K_SCREENSAVER_CIRCLES_H
#define NE0K_SCREENSAVER_CIRCLES_H

/* one ring to draw: centre cx, cy and radius r in the units sc_circles_update was given, colour 0xRRGGBB */
typedef void (*sc_ring_fn)(void *u, int cx, int cy, int r, unsigned long rgb);

void sc_circles_reset(void);
int  sc_circles_update(float w, float h, unsigned long now_ms);   /* 0 when the area is too small to show any */
void sc_circles_paint(sc_ring_fn ring, void *u);                  /* every circle, oldest first */

#endif
