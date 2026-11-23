/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dx_ec.c -- see dx_ec.h. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "dx_ec.h"
#include "ofdm_fft.h"

#define N_ONSETS 64

typedef struct { float *buf; long n, hi; } ring;   /* _Ring */

struct dx_ec {
    int fs, taps, max_delay, on, delay;
    double min_corr;
    ring ref, raw;
    long on_idx[N_ONSETS], on_len[N_ONSETS];
    int n_on;
    float *h;
    float *cr;                                      /* cancel scratch: the reference slice */
    long crcap;
};

static int ring_init(ring *r, long n) { r->n = n; r->hi = 0; r->buf = (float *)calloc((size_t)n, sizeof(float)); return r->buf != 0; }

static void ring_write(ring *r, long idx, const float *x, long n)
{
    long p = idx % r->n, k = n < r->n - p ? n : r->n - p;
    memcpy(r->buf + p, x, sizeof(float) * (size_t)k);
    if (k < n) memcpy(r->buf, x + k, sizeof(float) * (size_t)(n - k));
}

static void ring_put(ring *r, long idx, const float *x, long n)
{
    long lo;
    if (n >= r->n) { idx += n - r->n; x += n - r->n; n = r->n; }
    lo = r->hi - r->n;
    if (idx + n <= lo) return;
    if (idx < lo) { x += lo - idx; n -= lo - idx; idx = lo; }
    if (idx > r->hi) {                              /* a gap: clear what we skip */
        long g = idx - r->hi, p = r->hi;
        if (g > r->n) g = r->n;
        while (g > 0) {
            long q = p % r->n, k = g < r->n - q ? g : r->n - q;
            memset(r->buf + q, 0, sizeof(float) * (size_t)k);
            p += k; g -= k;
        }
    }
    ring_write(r, idx, x, n);
    if (idx + n > r->hi) r->hi = idx + n;
}

static void ring_get(const ring *r, long i0, long i1, float *out)
{
    long a = i0 > r->hi - r->n ? i0 : r->hi - r->n, b = i1 < r->hi ? i1 : r->hi;
    if (i1 > i0) memset(out, 0, sizeof(float) * (size_t)(i1 - i0));
    if (b > a) {
        long p = a % r->n, k = b - a < r->n - p ? b - a : r->n - p;
        memcpy(out + (a - i0), r->buf + p, sizeof(float) * (size_t)k);
        if (k < b - a) memcpy(out + (a - i0) + k, r->buf, sizeof(float) * (size_t)(b - a - k));
    }
}

dx_ec *dx_ec_new(int fs, int taps)
{
    dx_ec *e = (dx_ec *)calloc(1, sizeof *e);
    if (!e) return 0;
    e->fs = fs; e->taps = taps > 0 ? taps : 1; e->min_corr = 0.1;
    e->max_delay = (int)(0.25 * fs);
    if (!ring_init(&e->ref, (long)(90.0 * fs)) || !ring_init(&e->raw, (long)(90.0 * fs))) { dx_ec_free(e); return 0; }
    return e;
}

void dx_ec_free(dx_ec *e)
{
    if (!e) return;
    free(e->ref.buf); free(e->raw.buf); free(e->h); free(e->cr);
    free(e);
}

void dx_ec_add_ref(dx_ec *e, long idx, const float *x, long n)
{
    if (!e || n <= 0) return;
    ring_put(&e->ref, idx, x, n);
    if (e->n_on == N_ONSETS) {                      /* del onsets[:-64] */
        memmove(e->on_idx, e->on_idx + 1, sizeof(long) * (N_ONSETS - 1));
        memmove(e->on_len, e->on_len + 1, sizeof(long) * (N_ONSETS - 1));
        e->n_on--;
    }
    e->on_idx[e->n_on] = idx; e->on_len[e->n_on] = n; e->n_on++;
}

void dx_ec_add_raw(dx_ec *e, long idx, const float *x, long n) { if (e && n > 0) ring_put(&e->raw, idx, x, n); }
void dx_ec_off(dx_ec *e) { if (e) e->on = 0; }
int  dx_ec_on(const dx_ec *e) { return e && e->on && e->h; }

/* ---- FFT helpers (power-of-two real transforms, numpy scaling) ---- */

typedef struct { ofdm_fft f; void *mem; int n; } fftw_;

static int fft_new(fftw_ *w, int n)
{
    size_t need = ofdm_fft_workspace(n);
    w->n = n; w->mem = need ? malloc(need) : 0;
    return w->mem && ofdm_fft_init(&w->f, n, w->mem, need) == 0;
}

/* rfft of x[0..m) zero padded to w->n */
static int rfft_pad(fftw_ *w, const double *x, long m, ofdm_cpx *X, double *tmp)
{
    long i;
    for (i = 0; i < w->n; i++) tmp[i] = i < m ? x[i] : 0.0;
    ofdm_rfft(&w->f, tmp, X);
    return 0;
}

static int pow2_at_least(long n) { int k = 4; while (k < n) k <<= 1; return k; }

/* scipy.linalg.solve_toeplitz(c, b) for a symmetric T (c = r): Levinson recursion */
static int levinson(const double *t, const double *y, double *x, int n)
{
    double *f = (double *)malloc(sizeof(double) * (size_t)n), *b = (double *)malloc(sizeof(double) * (size_t)n);
    double *fn = (double *)malloc(sizeof(double) * (size_t)n);
    int k, i;
    if (!f || !b || !fn || t[0] == 0.0) { free(f); free(b); free(fn); return -1; }
    f[0] = 1.0 / t[0]; b[0] = f[0]; x[0] = y[0] / t[0];
    for (k = 1; k < n; k++) {
        double ef = 0.0, ex = 0.0, den;
        for (i = 0; i < k; i++) ef += t[k - i] * f[i];            /* error of the forward vector at row k */
        den = 1.0 - ef * ef;
        if (den == 0.0) { free(f); free(b); free(fn); return -1; }
        for (i = 0; i <= k; i++) {                                 /* symmetric: backward = reversed forward */
            double fi = i < k ? f[i] : 0.0, bi = i > 0 ? f[k - i] : 0.0;
            fn[i] = (fi - ef * bi) / den;
        }
        memcpy(f, fn, sizeof(double) * (size_t)(k + 1));
        for (i = 0; i <= k; i++) b[i] = f[k - i];
        for (i = 0; i < k; i++) ex += t[k - i] * x[i];
        for (i = 0; i < k; i++) x[i] += (y[k] - ex) * b[i];
        x[k] = (y[k] - ex) * b[k];
    }
    free(f); free(b); free(fn);
    return 0;
}

/* EchoCanceller._solve.  r[j] = ref at i0 - L + j (nr), y[m] = raw at i0 + m (ny). */
static int solve_(dx_ec *e, const double *r, long nr, const double *y, long ny, dx_ec_stats *st)
{
    int L = e->taps, D = e->max_delay, nfft, n2, d, k, delay, rc = -1;
    long m, nu, t;
    double er = 0.0, ey = 0.0, best = -1.0, corr, *tmp = 0, *c = 0, *u = 0, *acf = 0, *p = 0, *hh = 0, rr = 0.0;
    ofdm_cpx *Y = 0, *R = 0;
    fftw_ w1, w2;
    w1.mem = w2.mem = 0;
    for (m = 0; m < nr; m++) er += r[m] * r[m];
    for (m = 0; m < ny; m++) ey += y[m] * y[m];
    if (er <= 0 || ey <= 0) { strcpy(st->why, er <= 0 ? "nothing transmitted" : "no echo path"); st->corr = 0.0; st->have_corr = 1; return 1; }
    /* bulk delay: c[s] = sum_m y[m] r[m + s] */
    nfft = pow2_at_least(nr + ny);
    tmp = (double *)malloc(sizeof(double) * (size_t)nfft); c = (double *)malloc(sizeof(double) * (size_t)nfft);
    Y = (ofdm_cpx *)malloc(sizeof(ofdm_cpx) * (size_t)(nfft / 2 + 1)); R = (ofdm_cpx *)malloc(sizeof(ofdm_cpx) * (size_t)(nfft / 2 + 1));
    if (!tmp || !c || !Y || !R || !fft_new(&w1, nfft)) goto out;
    rfft_pad(&w1, y, ny, Y, tmp); rfft_pad(&w1, r, nr, R, tmp);
    for (k = 0; k <= nfft / 2; k++) {               /* conj(Y) R */
        double a = Y[k].re, b = -Y[k].im;
        double re = a * R[k].re - b * R[k].im, im = a * R[k].im + b * R[k].re;
        R[k].re = re; R[k].im = im;
    }
    ofdm_irfft(&w1.f, R, c);
    d = 0;
    for (k = 0; k <= D; k++) {
        double v = fabs(c[(((long)L - k) % nfft + nfft) % nfft]);
        if (v > best) { best = v; d = k; }
    }
    corr = best / sqrt(er * ey);
    st->corr = corr; st->have_corr = 1;
    if (corr < e->min_corr) { strcpy(st->why, "no echo path"); rc = 1; goto out; }
    delay = d - (L / 8 < d ? L / 8 : d);
    /* u[t] = r[t + 1 - delay] */
    nu = ny + L - 1;
    u = (double *)malloc(sizeof(double) * (size_t)nu);
    if (!u) goto out;
    for (t = 0; t < nu; t++) { long j = t + 1 - delay; u[t] = j >= 0 && j < nr ? r[j] : 0.0; }
    n2 = pow2_at_least(nu + ny);
    free(tmp); free(c); free(Y); free(R); free(w1.mem); w1.mem = 0;
    tmp = (double *)malloc(sizeof(double) * (size_t)n2); c = (double *)malloc(sizeof(double) * (size_t)n2);
    Y = (ofdm_cpx *)malloc(sizeof(ofdm_cpx) * (size_t)(n2 / 2 + 1)); R = (ofdm_cpx *)malloc(sizeof(ofdm_cpx) * (size_t)(n2 / 2 + 1));
    acf = (double *)malloc(sizeof(double) * (size_t)L); p = (double *)malloc(sizeof(double) * (size_t)L);
    hh = (double *)malloc(sizeof(double) * (size_t)L);
    if (!tmp || !c || !Y || !R || !acf || !p || !hh || !fft_new(&w2, n2)) goto out;
    rfft_pad(&w2, u, nu, R, tmp);                   /* U */
    {
        ofdm_cpx *P = (ofdm_cpx *)malloc(sizeof(ofdm_cpx) * (size_t)(n2 / 2 + 1));
        if (!P) goto out;
        for (k = 0; k <= n2 / 2; k++) { P[k].re = R[k].re * R[k].re + R[k].im * R[k].im; P[k].im = 0.0; }
        ofdm_irfft(&w2.f, P, c);
        for (k = 0; k < L; k++) acf[k] = c[k];
        rfft_pad(&w2, y, ny, Y, tmp);
        for (k = 0; k <= n2 / 2; k++) {             /* conj(Y) U */
            double a = Y[k].re, b = -Y[k].im;
            P[k].re = a * R[k].re - b * R[k].im; P[k].im = a * R[k].im + b * R[k].re;
        }
        ofdm_irfft(&w2.f, P, c);
        for (k = 0; k < L; k++) p[k] = c[L - 1 - k];
        free(P);
    }
    acf[0] = acf[0] * (1.0 + 1e-6) + 1e-12;
    if (levinson(acf, p, hh, L) != 0) { strcpy(st->why, "no echo path"); rc = 1; goto out; }
    for (m = 0; m < ny; m++) {                      /* res = y - convolve(u, h, valid) */
        double s = 0.0;
        for (k = 0; k < L; k++) s += hh[k] * u[m + L - 1 - k];
        s = y[m] - s;
        rr += s * s;
    }
    st->erle_db = 10.0 * log10(ey / (rr > 1e-30 ? rr : 1e-30));
    st->delay_ms = 1000.0 * delay / e->fs;
    if (!e->h) e->h = (float *)malloc(sizeof(float) * (size_t)L);
    if (!e->h) goto out;
    for (k = 0; k < L; k++) e->h[k] = (float)hh[k];
    e->delay = delay;
    rc = 0;
out:
    free(tmp); free(c); free(Y); free(R); free(u); free(acf); free(p); free(hh); free(w1.mem); free(w2.mem);
    return rc;
}

int dx_ec_train(dx_ec *e, dx_ec_stats *st)
{
    long i0, i1, n, nr, ny, k;
    int i, best = -1, rc;
    float *fb;
    double *r, *y;
    memset(st, 0, sizeof *st);
    st->taps = e ? e->taps : 0;
    if (!e) { strcpy(st->why, "no canceller"); return 0; }
    if (!e->n_on) { e->on = 0; strcpy(st->why, "nothing transmitted to train on"); return 0; }
    for (i = 0; i < e->n_on; i++) if (best < 0 || e->on_len[i] > e->on_len[best]) best = i;   /* max(): the first longest */
    i0 = e->on_idx[best]; n = e->on_len[best]; i1 = i0 + n;
    nr = i1 - (i0 - e->taps); ny = i1 + e->max_delay - i0;
    fb = (float *)malloc(sizeof(float) * (size_t)(nr > ny ? nr : ny));
    r = (double *)malloc(sizeof(double) * (size_t)nr); y = (double *)malloc(sizeof(double) * (size_t)ny);
    if (!fb || !r || !y) { free(fb); free(r); free(y); e->on = 0; strcpy(st->why, "out of memory"); return 0; }
    ring_get(&e->ref, i0 - e->taps, i1, fb); for (k = 0; k < nr; k++) r[k] = fb[k];
    ring_get(&e->raw, i0, i1 + e->max_delay, fb); for (k = 0; k < ny; k++) y[k] = fb[k];
    rc = solve_(e, r, nr, y, ny, st);
    free(fb); free(r); free(y);
    if (rc != 0) {                                  /* _fit: no path (or a failure): off */
        e->on = 0; free(e->h); e->h = 0;
        if (!st->why[0]) strcpy(st->why, "no echo path");
        return 0;
    }
    e->on = st->erle_db > 3.0;
    st->on = e->on;
    if (!e->on) sprintf(st->why, "training ERLE only %.1f dB", st->erle_db);
    return e->on;
}

void dx_ec_cancel(dx_ec *e, long idx, float *x, long n)
{
    int L, k;
    long t, nr;
    int any = 0;
    if (!dx_ec_on(e) || n <= 0) return;
    L = e->taps; nr = n + L - 1;
    if (nr > e->crcap) {
        float *c = (float *)realloc(e->cr, sizeof(float) * (size_t)nr);
        if (!c) return;
        e->cr = c; e->crcap = nr;
    }
    ring_get(&e->ref, idx - e->delay - (L - 1), idx - e->delay + n, e->cr);
    for (t = 0; t < nr && !any; t++) any = e->cr[t] != 0.0f;
    if (!any) return;
    for (t = 0; t < n; t++) {                       /* x - convolve(r, h, valid)[:n] */
        double s = 0.0;
        for (k = 0; k < L; k++) s += (double)e->h[k] * e->cr[t + L - 1 - k];
        x[t] = (float)(x[t] - s);
    }
}
