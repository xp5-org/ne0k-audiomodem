/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_dec.c -- see hs_dec.h. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hs_dec.h"

#define ATTEN_DB 70.0

int hsd_pick(int fs, int n_fft, int cp_len, double f_hi, int dmax)
{
    int D;
    if (dmax > HSD_MAX_D) dmax = HSD_MAX_D;
    for (D = dmax; D > 1; D--)
        if (fs % D == 0 && n_fft % D == 0 && cp_len % D == 0 && (double)fs / D - 2.0 * f_hi >= HSD_MIN_TW_HZ) return D;
    return 1;
}

static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0, q = x * x / 4.0;
    int k;
    for (k = 1; k < 64; k++) { t *= q / ((double)k * k); s += t; if (t < 1e-12 * s) break; }
    return s;
}

int hsd_init(hsd *d, int D, int fs, double f_hi, long max_in)
{
    double tw, beta, fc, sum = 0.0, pi = 3.14159265358979323846;
    int L, i;
    memset(d, 0, sizeof *d);
    d->D = D;
    if (D <= 1) return 0;
    tw = (double)fs / D - 2.0 * f_hi;
    if (tw < HSD_MIN_TW_HZ) tw = HSD_MIN_TW_HZ;
    beta = 0.1102 * (ATTEN_DB - 8.7);
    L = (int)ceil((ATTEN_DB - 8.0) / (2.285 * 2.0 * pi * tw / fs)) + 1;
    d->half = L / 2;
    L = 2 * d->half + 1;
    fc = 0.5 / D;                                     /* cutoff fs / 2D, in cycles per sample */
    d->h = (double *)malloc(sizeof(double) * (size_t)L);
    d->ycap = max_in / D + 2;
    d->y = (double *)malloc(sizeof(double) * (size_t)d->ycap);
    if (!d->h || !d->y) { hsd_free(d); return -1; }
    for (i = 0; i < L; i++) {
        double t = i - d->half, r = t / d->half, w = bessel_i0(beta * sqrt(1.0 - r * r)) / bessel_i0(beta);
        double s = t == 0.0 ? 2.0 * fc : sin(2.0 * pi * fc * t) / (pi * t);
        d->h[i] = s * w; sum += d->h[i];
    }
    for (i = 0; i < L; i++) d->h[i] /= sum;           /* unit gain at DC */
    return 0;
}

void hsd_free(hsd *d)
{
    if (!d) return;
    free(d->h); free(d->y);
    d->h = 0; d->y = 0; d->ny = 0;
}

long hsd_edge(const hsd *d) { return d && d->D > 1 ? d->half + d->D : 0; }

long hsd_run(hsd *d, const double *cap, long n, long org, const double **out, long *k0)
{
    long kmin, kmax, nk, keep = 0, k;
    int D = d->D, i, L = 2 * d->half + 1;
    if (org < 0) { org = 0; d->ny = 0; }
    kmin = (org + d->half + D - 1) / D;
    kmax = (org + n - 1 - d->half) / D;
    nk = kmax >= kmin ? kmax - kmin + 1 : 0;
    if (nk > d->ycap) { kmin = kmax - d->ycap + 1; nk = d->ycap; }
    if (d->ny > 0 && kmin >= d->y0 && kmin < d->y0 + d->ny) {
        keep = d->y0 + d->ny - kmin;
        if (keep > nk) keep = nk;
        if (kmin > d->y0) memmove(d->y, d->y + (kmin - d->y0), sizeof(double) * (size_t)keep);
    }
    for (k = keep; k < nk; k++) {
        const double *x = cap + (kmin + k) * D - d->half - org;
        double s = 0.0;
        for (i = 0; i < L; i++) s += d->h[i] * x[i];
        d->y[k] = s;
    }
    d->y0 = kmin; d->ny = nk;
    *out = d->y; *k0 = kmin;
    return nk;
}
