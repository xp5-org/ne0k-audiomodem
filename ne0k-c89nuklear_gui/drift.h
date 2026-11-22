/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* drift.h -- sample-clock drift: a streaming resampler and a blind OFDM clock estimate, C89.
 *
 * Two sound cards never run at the same rate: tens of ppm between laptops, -530 ppm measured on the Bluetooth
 * FM transmitter link.  CSS rides it out (css_pll and css_trk track the chirp grid), but an OFDM frame is
 * demodulated on one FFT grid: over a 2 s frame 500 ppm is 48 samples of slip, far past the cyclic prefix.
 *
 * drift_rs   4-point (cubic Lagrange) fractional resampler.  ppm = how fast the PEER's clock runs against
 *            ours; its waveform arrives compressed by 1/(1 + ppm 1e-6), and the resampler reads the input at
 *            that step so the output is back on the peer's grid.
 * drift_sync blind estimate from one OFDM link frame: it is several OFDM frames (one per chunk) on a fixed
 *            nominal spacing; the Schmidl-Cox detector times each to a sample, and a line through those starts
 *            gives the spacing as received, hence the sender's clock against ours (about +-10 ppm over a 2 s
 *            frame).  Needs no decode: it works on the burst that failed BECAUSE of the drift, and on frames of
 *            three or more chunks. */
#ifndef NE0K_DRIFT_H
#define NE0K_DRIFT_H

typedef struct {
    double step;          /* input samples per output sample */
    double pos;           /* read position in the working buffer */
    float  hist[3];
    long   nin, nout;
} drift_rs;

void   drift_init(drift_rs *r, double ppm);
void   drift_set(drift_rs *r, double ppm);
double drift_ppm(const drift_rs *r);
/* n input samples -> at most cap outputs (cap >= n * 1.01 + 4 is always enough).  Returns outputs. */
int    drift_run(drift_rs *r, const float *in, int n, float *out, int cap);

/* one-shot resample of a whole buffer (re-decoding a burst): out[cap]; returns outputs */
long   drift_block(const double *in, long n, double ppm, double *out, long cap);

typedef struct {
    double ppm;           /* the sender against the stream the burst was taken from (+ = sender fast) */
    double resid_smp;     /* RMS residual of the start fit, samples */
    int    frames;        /* chunk frames used */
} drift_est;

#include "ofdm_cfg.h"
typedef struct drift_sync drift_sync;
drift_sync *drift_sync_new(const ofdm_cfg *c, const int *bat);   /* NULL on failure */
void   drift_sync_free(drift_sync *d);
long   drift_sync_spacing(const drift_sync *d);                  /* nominal chunk-frame spacing, samples */
/* x[n] one burst.  Returns 0 and fills e, or -1 (fewer than 3 chunk frames found). */
int    drift_sync_est(drift_sync *d, const double *x, long n, drift_est *e);

#endif
