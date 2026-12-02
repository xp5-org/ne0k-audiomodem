/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ofdmdet.h -- the passive OFDM detector, meshlib.detect_ofdm_activity in C89: "is anyone using OFDM nearby?", not a
 * decoder.  The Qt mesh node polls it every ofdm_detect_period_s while an OFDM upgrade has been given up on, and a hit
 * re-arms the upgrade: MeshNode._detect.
 *
 * Over the last 6 s of a capture of at least 1.5 s:
 *   energy gate     with an ambient RMS given: the band-limited RMS of the last 0.5 s must reach 3 x ambient.
 *   narrowband      2048-sample windows: when the median, over windows holding a quarter of the strongest window's
 *                   in-band energy, of the top 3 bins' share of the window's in-band energy exceeds 0.55, the energy is a
 *                   tone or a chirp sweep: no hit.
 *   coherence       at each candidate TX rate, 48000 then 44100, the capture resampled as scipy resample_poly does,
 *                   the sign-matched grid coherence scan of the mesh data frame geometry, step a quarter symbol:
 *                   the 8-symbol RobustLink key over 8 symbols, then the all-ones key over 16 symbols; the best of
 *                   them against thr, stopping at the first rate that reaches it.
 * The band is the handshake band, 400-4000 Hz; n_fft, cp_ratio and pilot_spacing are the OFDM page's, as Qt's
 * apply_phy overrides them. */
#ifndef NE0K_OFDMDET_H
#define NE0K_OFDMDET_H

typedef struct {
    int    n_fft, pilot_spacing;
    double cp_ratio;
    double thr;                          /* general.ofdm_detect_thr                                             */
} ofdet_cfg;

void ofdet_defaults(ofdet_cfg *c);
/* 1 OFDM on the air, 0 not, -1 out of memory or a bad geometry.  amb_rms < 0: no energy gate.  *best gets the best
   coherence rounded to 3 places, 0 when a stage before the scans said no. */
int  ofdet_detect(const ofdet_cfg *c, const float *x, long n, int fs, double amb_rms, double *best);
/* scipy.signal.resample_poly(x, up, down) with its default Kaiser window, beta 5, into y; returns the output length,
   ceil(n * up / down) after reduction by their gcd, or -1 out of memory.  y may be 0 to ask the length. */
long ofdet_resample(const double *x, long n, int fs_in, int fs_out, double *y);

/* MeshNode._detect's audio side: the last keep_s of what was heard, cleared whenever our own TX plays, and the Ambient
   estimate, the 20th percentile of the last 400 quiet 50 ms block levels once 20 are in. */
typedef struct {
    int    fs, win, acc_n;
    long   keep, n;                      /* ring size; samples in it, up to keep                               */
    long   head;
    float *ring;
    double acc, amb[400];
    int    amb_n, amb_i;
} ofdet_tap;

int    ofdet_tap_init(ofdet_tap *t, int fs, double keep_s);    /* 0 ok, -1 out of memory */
void   ofdet_tap_free(ofdet_tap *t);
/* tx: the block is our own transmission; busy: carrier sense says the channel is in use, so its levels are not
   ambient */
void   ofdet_tap_feed(ofdet_tap *t, const float *x, long n, int tx, int busy);
double ofdet_tap_amb(const ofdet_tap *t);                      /* -1 while fewer than 20 levels are in */
/* the held samples in time order into out (cap >= t->n); returns how many */
long   ofdet_tap_get(const ofdet_tap *t, float *out);

#endif
