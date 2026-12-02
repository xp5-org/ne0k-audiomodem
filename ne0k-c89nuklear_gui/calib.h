/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* calib.h -- acoustic calibration, C89: the Qt app's engine/calibrate.py (same probe signal, same analysis, same
 * control-port rows), so CALIBRATE SEND on one app and LISTEN on the other measure each other.
 *
 * One probe does everything:
 *     [sync chirp] [level steps: multitone at -42 .. -6 dBFS peak] [AGC test: quiet / +30 dB / quiet]
 *     [log sweeps at -20 / -10 / -2 dBFS] [sync chirp]
 * The multitone's tone slots and phases come from numpy's default_rng with fixed seeds (nprng.c), so both apps
 * build the same samples.  The analysis (cal_analyse) finds the probe by its sync chirp, the clock offset by the
 * second one, then per level step SNR / SINAD / gain / clipping, the best TX level, per third-octave compression
 * from the steps and from the sweeps, the AGC, and the echo (impulse response, decay, ISI + ICI ceilings per
 * n_fft / cp_ratio and the recommended pair).  No I/O here: main.c records, plays and answers the control port. */
#ifndef NE0K_CALIB_H
#define NE0K_CALIB_H

#define CAL_NSTEP  7
#define CAL_NSWEEP 3

typedef struct { long s, e; double lv; } cal_seg;

typedef struct {
    float  *sig;                     /* what to play */
    long    n;
    int     fs, n_seg;
    double  band[2], css_band[2], sweep_range[2];
    int     have_css;
    int    *bins, nbins;             /* tone slots of the n_seg FFT */
    int    *empty, nempty;           /* grid slots with no tone: noise + distortion */
    double *sync;                    /* the sync chirp */
    long    nsync, sync2;            /* sync2: where the closing chirp starts */
    cal_seg steps[CAL_NSTEP], agc[3], sweeps[CAL_NSWEEP];
    double *sweep_sig;               /* unit-peak log sweep */
    long    nsweep;
} cal_probe;

/* css: the CSS band (lo, hi) or 0.  0 ok, -1 out of memory / bad band. */
int  cal_make_probe(cal_probe *p, int fs, double f0, double f1, const double *css);
void cal_free_probe(cal_probe *p);

/* Rows are "key=value\n" lines, prefix "cal."; they return the length written (truncated at cap). */
/* NOISE: the floor alone */
int  cal_noise_rows(const cal_probe *p, const float *x, long n, char *rows, int cap);
/* SELF / LISTEN: rec holds the probe, floor a stretch of noise.  cur_nfft / cur_cp: the current OFDM settings */
int  cal_analyse(const cal_probe *p, const float *rec, long nrec, const float *floor, long nfloor,
                 int cur_nfft, double cur_cp, char *rows, int cap);
/* LISTEN: the noise-only stretch [*a, *b) of rec (before the probe, else after it).  0 ok, -1 why says why. */
int  cal_split_floor(const cal_probe *p, const float *rec, long n, long *a, long *b, char *why, int whylen);

/* calibrate.py's sync_chirp; tone_grid at seed 5, fill 0.4, the caller frees bins and empty; multitone with its seed;
   xcorr_peak, 0 ok; seg_spectrum into out[n_seg / 2 + 1].  For volcal.c */
double *cal_sync_chirp(int fs, double f0, double f1, double a, long *n);
int     cal_tone_grid(int fs, double f0, double f1, int n_seg, int **bins, int *nbins, int **empty, int *nempty);
double *cal_multitone(int fs, const int *bins, int nb, int n_seg, double secs, double peak, unsigned long seed, long *nout);
int     cal_xcorr_peak(const double *x, long nx, const double *ref, long nref, double *lag, double *q);
int     cal_seg_spectrum(const double *x, long nx, int n_seg, double *out);

#endif
