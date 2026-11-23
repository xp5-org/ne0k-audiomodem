/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dx_ec.h -- the Qt app's echo canceller for same-band full duplex (OfdmConfig.duplex = "ec"), C89.
 *
 * Port of modemgui/engine/ofdm_ec.py (EchoCanceller, _Ring):
 *   timebase   the raw receive stream's sample count: add_ref(idx, x) is every buffer we play, indexed at the RX
 *              sample count when it went to the sink (AudioPipe.tx_onset_hooks); add_raw(idx, x) every captured block
 *   rings      keep_s 90 s of each, by absolute index; never written / expired samples read as zeros; the last 64
 *              play buffers are remembered as (index, length)
 *   train      over the longest buffer we played (the BAT probe): bulk delay by FFT cross-correlation within
 *              max_delay_s 0.25, no echo path under min_corr 0.1 (stays off), delay backed off by min(taps/8, d),
 *              taps by least squares (Toeplitz normal equations, diagonal loading 1e-6 / 1e-12, Levinson as
 *              scipy.linalg.solve_toeplitz), on only when the training ERLE is over 3 dB; frozen afterwards
 *   cancel     x minus sum_k h[k] ref[n - delay - k] while on (h as float32), x unchanged while off or with no
 *              reference in reach
 * The caller (main.c) runs it on the raw capture before anything else sees it, as Qt's _collect does; hs_link trains
 * it when the link comes up (_setup_ec).
 */
#ifndef NE0K_DX_EC_H
#define NE0K_DX_EC_H

typedef struct dx_ec dx_ec;

typedef struct {
    int    on, have_corr, taps;
    double corr, delay_ms, erle_db;
    char   why[64];                          /* why it is off ("" when on) */
} dx_ec_stats;

dx_ec *dx_ec_new(int fs, int taps);           /* max_delay_s 0.25, keep_s 90, min_corr 0.1; 0 on no memory */
void   dx_ec_free(dx_ec *e);
void   dx_ec_add_ref(dx_ec *e, long idx, const float *x, long n);
void   dx_ec_add_raw(dx_ec *e, long idx, const float *x, long n);
int    dx_ec_train(dx_ec *e, dx_ec_stats *st);   /* returns st->on */
void   dx_ec_off(dx_ec *e);                       /* ec_taps <= 0: on = False */
int    dx_ec_on(const dx_ec *e);
/* x[0..n) captured at raw index idx, in place */
void   dx_ec_cancel(dx_ec *e, long idx, float *x, long n);

#endif
