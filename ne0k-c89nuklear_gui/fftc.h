/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* fftc.h -- double-precision FFTs for the C89 ports of the Qt app's numpy code (calib.c, cca.c): a radix-2 transform
 * and for any other length a mixed-radix transform when its prime factors are all 2, 3, 5 or 7 (a 50 ms block is 2400 or
 * 2205 samples, a CSS symbol 2400 or 7200), else Bluestein's chirp-z. */
#ifndef NE0K_FFTC_H
#define NE0K_FFTC_H

/* in place, n a power of two, unscaled; inv: e^{+i}, else e^{-i} (numpy's forward sign) */
void fftc_pow2(double *re, double *im, long n, int inv);

typedef struct {
    long    n, m;                      /* length; Bluestein: the power-of-two convolution size >= 2n - 1, 0 = mixed radix */
    int     nf, fac[40];               /* mixed radix: the factors of n                                                */
    double *cr, *ci;                   /* mixed radix: e^{-2 pi i j / n}, j < n                                        */
    double *wr, *wi;                   /* chirp e^{-i pi j^2 / n}, j < n */
    double *br, *bi;                   /* FFT of its conjugate, wrapped to m */
    double *tr, *ti;                   /* scratch, m */
} fftc_any;

int  fftc_any_init(fftc_any *f, long n);           /* 0 ok, -1 out of memory */
void fftc_any_free(fftc_any *f);
/* forward DFT of n complex samples (xi may be 0: a real input) into (yr, yi), unscaled, like numpy.fft.fft */
void fftc_any_run(fftc_any *f, const double *xr, const double *xi, double *yr, double *yi);

#endif
