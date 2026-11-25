/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* fftc.c -- see fftc.h */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "fftc.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void fftc_pow2(double *re, double *im, long n, int inv)
{
    long i, j, k, m, half;
    for (i = 1, j = 0; i < n; i++) {
        long bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { double t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (m = 2; m <= n; m <<= 1) {
        half = m >> 1;
        for (k = 0; k < half; k++) {
            double a = (inv ? 2.0 : -2.0) * M_PI * (double)k / (double)m, wr = cos(a), wi = sin(a);
            for (i = k; i < n; i += m) {
                long q = i + half;
                double tr = wr * re[q] - wi * im[q], ti = wr * im[q] + wi * re[q];
                re[q] = re[i] - tr; im[q] = im[i] - ti;
                re[i] += tr; im[i] += ti;
            }
        }
    }
}

void fftc_any_free(fftc_any *f)
{
    free(f->wr); free(f->wi); free(f->br); free(f->bi); free(f->tr); free(f->ti); free(f->cr); free(f->ci);
    memset(f, 0, sizeof *f);
}

int fftc_any_init(fftc_any *f, long n)
{
    long j, m = 1, r = n;
    static const int pr[4] = { 2, 3, 5, 7 };
    int i;
    memset(f, 0, sizeof *f);
    if (n < 1) return -1;
    for (i = 0; i < 4; i++) while (r % pr[i] == 0 && f->nf < 40) { f->fac[f->nf++] = pr[i]; r /= pr[i]; }
    if (r == 1 && (n & (n - 1)) != 0) {           /* mixed radix */
        f->n = n; f->m = 0;
        f->cr = (double *)malloc(sizeof(double) * (size_t)n); f->ci = (double *)malloc(sizeof(double) * (size_t)n);
        f->tr = (double *)malloc(sizeof(double) * (size_t)n); f->ti = (double *)malloc(sizeof(double) * (size_t)n);
        if (!f->cr || !f->ci || !f->tr || !f->ti) { fftc_any_free(f); return -1; }
        for (j = 0; j < n; j++) { double a = -2.0 * M_PI * (double)j / (double)n; f->cr[j] = cos(a); f->ci[j] = sin(a); }
        return 0;
    }
    f->nf = 0;
    while (m < 2 * n - 1) m <<= 1;
    f->n = n; f->m = m;
    f->wr = (double *)malloc(sizeof(double) * (size_t)n); f->wi = (double *)malloc(sizeof(double) * (size_t)n);
    f->br = (double *)calloc((size_t)m, sizeof(double)); f->bi = (double *)calloc((size_t)m, sizeof(double));
    f->tr = (double *)malloc(sizeof(double) * (size_t)m); f->ti = (double *)malloc(sizeof(double) * (size_t)m);
    if (!f->wr || !f->wi || !f->br || !f->bi || !f->tr || !f->ti) { fftc_any_free(f); return -1; }
    for (j = 0; j < n; j++) {
        double jj = fmod((double)j * (double)j, 2.0 * (double)n), a = -M_PI * jj / (double)n;   /* j^2 mod 2n keeps it exact */
        f->wr[j] = cos(a); f->wi[j] = sin(a);
    }
    f->br[0] = f->wr[0]; f->bi[0] = -f->wi[0];
    for (j = 1; j < n; j++) {
        f->br[j] = f->br[m - j] = f->wr[j];
        f->bi[j] = f->bi[m - j] = -f->wi[j];
    }
    fftc_pow2(f->br, f->bi, m, 0);
    return 0;
}

/* decimation in time over the factors: the DFT of n = p m points from p DFTs of m points at stride * p */
static void mixed(const fftc_any *f, const double *xr, const double *xi, long stride, double *yr, double *yi, long n, int lev)
{
    int p, q, r;
    long m, k, tw = f->n / n;
    double wr[7], wi[7];
    if (n == 1) { yr[0] = xr[0]; yi[0] = xi ? xi[0] : 0.0; return; }
    p = f->fac[lev]; m = n / p;
    if (m == 1)                                    /* the leaves: the inputs themselves */
        for (q = 0; q < p; q++) { yr[q] = xr[q * stride]; yi[q] = xi ? xi[q * stride] : 0.0; }
    else
        for (q = 0; q < p; q++) mixed(f, xr + q * stride, xi ? xi + q * stride : 0, stride * p, yr + q * m, yi + q * m, m, lev + 1);
    for (q = 0; q < p; q++) { wr[q] = f->cr[q * (f->n / p)]; wi[q] = f->ci[q * (f->n / p)]; }   /* W_p^q */
    for (k = 0; k < m; k++) {
        double tr[7], ti[7];
        long step = k * tw;                        /* twiddle W_n^{q k}: q k tw < n tw = N, no wrap */
        tr[0] = yr[k]; ti[0] = yi[k];
        for (q = 1; q < p; q++) {
            long w = q * step;
            double a = yr[q * m + k], b = yi[q * m + k];
            tr[q] = a * f->cr[w] - b * f->ci[w];
            ti[q] = a * f->ci[w] + b * f->cr[w];
        }
        if (p == 2) {
            yr[k] = tr[0] + tr[1]; yi[k] = ti[0] + ti[1];
            yr[k + m] = tr[0] - tr[1]; yi[k + m] = ti[0] - ti[1];
            continue;
        }
        for (r = 0; r < p; r++) {                  /* the p-point DFT */
            double sr = tr[0], si = ti[0];
            int idx = 0;
            for (q = 1; q < p; q++) {
                idx += r; if (idx >= p) idx -= p;
                sr += tr[q] * wr[idx] - ti[q] * wi[idx];
                si += tr[q] * wi[idx] + ti[q] * wr[idx];
            }
            yr[k + m * r] = sr; yi[k + m * r] = si;
        }
    }
}

void fftc_any_run(fftc_any *f, const double *xr, const double *xi, double *yr, double *yi)
{
    long j, n = f->n, m = f->m;
    double *tr = f->tr, *ti = f->ti;
    if (f->nf && !m) { mixed(f, xr, xi, 1, yr, yi, n, 0); return; }
    if ((n & (n - 1)) == 0) {                     /* a power of two: straight through */
        for (j = 0; j < n; j++) { yr[j] = xr[j]; yi[j] = xi ? xi[j] : 0.0; }
        fftc_pow2(yr, yi, n, 0);
        return;
    }
    for (j = 0; j < n; j++) {
        double a = xr[j], b = xi ? xi[j] : 0.0;
        tr[j] = a * f->wr[j] - b * f->wi[j];
        ti[j] = a * f->wi[j] + b * f->wr[j];
    }
    for (; j < m; j++) tr[j] = ti[j] = 0.0;
    fftc_pow2(tr, ti, m, 0);
    for (j = 0; j < m; j++) {
        double a = tr[j] * f->br[j] - ti[j] * f->bi[j], b = tr[j] * f->bi[j] + ti[j] * f->br[j];
        tr[j] = a; ti[j] = b;
    }
    fftc_pow2(tr, ti, m, 1);
    for (j = 0; j < n; j++) {
        double a = tr[j] / (double)m, b = ti[j] / (double)m;
        yr[j] = a * f->wr[j] - b * f->wi[j];
        yi[j] = a * f->wi[j] + b * f->wr[j];
    }
}
