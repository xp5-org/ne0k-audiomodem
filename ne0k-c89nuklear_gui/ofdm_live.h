/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

/* ofdm_live.h -- gate-free OFDM streaming receiver for the c89 GUI, C89.
 *
 * ofdm_rxs (the shared core) cuts the stream into bursts with a 50 ms RMS gate.  Near the room floor the
 * gate flickers and chops one transmission into 0.05-1 s pieces, none holding a whole OFDM frame, so
 * nothing is ever found.  Here the PREAMBLE decides where a transmission is, never the level:
 *
 *     every hop: ofdm_dx_find over the newest stretch (one frame of overlap)
 *     a frame start opens a burst (or extends the open one to that frame's end)
 *     after each new start: try the burst so far -> a complete link frame is delivered at once
 *     no new start within one frame + hang after the last frame: decode the burst once, report it
 *
 * Each link frame is delivered exactly once; frame starts that fall inside a delivered one are skipped.
 * Events use ofdm_rxs_event so the caller handles both receivers the same way.  Positions are samples
 * of the stream fed in, counted from ofl_new.
 */
#ifndef OFDM_LIVE_H
#define OFDM_LIVE_H
#include "ofdm_dx.h"
#include "ofdm_rxs.h"

typedef struct ofl ofl;

/* max_frame_samples: the longest link frame on the air (ofdm_dx_tx_samples of the biggest payload). */
ofl *ofl_new(ofdm_dx *dx, int fs, long max_frame_samples);
void ofl_free(ofl *r);
/* push n samples; returns the number of events queued */
int ofl_feed(ofl *r, const double *x, long n);
int ofl_pop(ofl *r, ofdm_rxs_event *ev);
/* a burst is open: OFDM frames are on the air by the preamble's measure (carrier sense) */
int ofl_busy(const ofl *r);
size_t ofl_bytes(const ofl *r);

#endif
