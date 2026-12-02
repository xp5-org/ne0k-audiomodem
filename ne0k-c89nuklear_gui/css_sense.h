/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_sense.h -- the CSS link's carrier sense, C89: the Qt app's CssLink._rx sense loop and channel_busy
 * in modemgui/engine/css_link.py, with LevelFloor from engine/levelfloor.py.
 *
 * The receive stream is cut into 50 ms windows.  Each window heard while we are not transmitting is judged busy by
 *   level   general.carrier_detect level: its RMS over max(css.carrier_db, room floor + css.carrier_margin_db), the
 *           floor a low percentile of the last 5 s of window levels that follows the room down at once and up slowly
 *   signal  general.carrier_detect signal: cca.c finds one of our signals in it, a CSS chirp, an OFDM cyclic prefix or
 *           one of our steady tones, so room noise of any loudness is never busy and a chirp under the noise is
 * A busy window opens a burst with the pre-roll before it; the burst closes after css.hang_s without a busy window.
 * channel_busy: the CSS receiver is inside a transmission or hears chirps, which the caller passes in, a burst is
 * open, or the last busy window was less than settle_s ago.
 * The level bursts are counted for the CW ident detector; nothing here decodes CSS.  Time is the samples fed,
 * our own transmission included. */
#ifndef NE0K_CSS_SENSE_H
#define NE0K_CSS_SENSE_H
#include "cca.h"

typedef struct {
    int      fs;
    int      signal;                 /* 1: carrier_detect signal, the cca detector; 0: level                   */
    double   carrier_db, margin_db;  /* css.carrier_db, css.carrier_margin_db: the level threshold             */
    double   hang_s;                 /* css.hang_s                                                              */
    double   symbol_dur, gap_frac;   /* css.symbol_dur, css.symbol_gap_frac: the pre-roll under signal sense   */
    cca_spec spec;                   /* signal sense: what is ours, cca_spec_make as apply_session builds it   */
} css_sense_cfg;

typedef struct {
    long   windows, busy_windows, bursts;   /* bursts: level bursts closed, handed to the CW ident detector    */
    int    busy, in_burst;                  /* the newest window                                               */
    double thr_db, floor_db;                /* level sense: the threshold and floor, floor_db -999 none yet    */
    double last_busy_age_s;                 /* since the newest busy window, 1e9 never                         */
} css_sense_stats;

typedef struct css_sense css_sense;

css_sense *css_sense_new(const css_sense_cfg *c);
void css_sense_free(css_sense *s);
/* the stream as the receiver gets it; muted: our own transmission, not heard: time passes, nothing is judged.
   Returns the windows judged. */
long css_sense_feed(css_sense *s, const float *x, long n, int muted);
int  css_sense_open(const css_sense *s);                    /* busy or a burst open, as of the newest window       */
int  css_sense_busy(const css_sense *s, int rx_busy, double settle_s);   /* CssLink.channel_busy                   */
void css_sense_stats_get(const css_sense *s, css_sense_stats *st);
/* CssLink.cs_state for INFO: "busy=1 trk=0 in_burst=1 last_busy_age=0.2s sense=signal ..." */
void css_sense_describe(const css_sense *s, int rx_busy, double settle_s, char *out, int cap);
/* per window, for the regression: the newest window's busy flag and RMS */
int  css_sense_last(const css_sense *s, double *rms);

#endif
