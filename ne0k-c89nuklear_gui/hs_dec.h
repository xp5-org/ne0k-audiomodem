/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_dec.h -- the handshake receivers' decimating front end, C89.
 *
 * The handshake waveform sits below f_hi, so its receivers can run at fs / D with n_fft / D: the carrier spacing,
 * the bins and the symbol times are those of the full rate, and every FFT of the acquisition scan is D times shorter.
 * hsd_pick chooses D, the largest of 4, 3, 2 for which fs, n_fft and cp_len divide by D, the inner geometry keeps
 * the same carriers, and the band edge leaves an anti-alias transition of at least HSD_MIN_TW_HZ:
 * fs / D - 2 * f_hi >= HSD_MIN_TW_HZ.  1 when none does.
 *
 * hsd_run filters with a linear-phase Kaiser lowpass, 70 dB, cutoff fs / 2D, centred on its output sample, so the
 * output has no delay: decimated sample k is the full-rate stream sample D * k.  Only outputs whose whole filter
 * span lies inside the capture are made.  With org >= 0, the stream index of cap[0], the outputs of the previous
 * call that are still inside the capture are kept and only the new ones are filtered.
 */
#ifndef NE0K_HS_DEC_H
#define NE0K_HS_DEC_H

#define HSD_MIN_TW_HZ 1500.0
#ifndef HSD_MAX_D
#define HSD_MAX_D     4          /* the build sets 1 to receive at the full rate everywhere */
#endif

typedef struct {
    int     D, half;              /* taps = 2 * half + 1                                       */
    double *h, *y;
    long    ycap, y0, ny;         /* y[0..ny) are the decimated stream samples y0..y0 + ny - 1 */
} hsd;

/* D for this geometry, at most dmax */
int  hsd_pick(int fs, int n_fft, int cp_len, double f_hi, int dmax);
/* 0 ok, -1 out of memory; D == 1 needs no state and hsd_run is not used */
int  hsd_init(hsd *d, int D, int fs, double f_hi, long max_in);
void hsd_free(hsd *d);
/* decimates cap[0..n); returns the output count, *out the outputs, *k0 the decimated stream index of out[0].
   org < 0: cap[0] is stream sample 0 and nothing is kept */
long hsd_run(hsd *d, const double *cap, long n, long org, const double **out, long *k0);
/* the full-rate samples lost at each end of a capture */
long hsd_edge(const hsd *d);

#endif
