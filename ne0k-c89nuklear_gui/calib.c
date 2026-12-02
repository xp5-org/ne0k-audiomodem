/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* calib.c -- acoustic calibration, the C89 port of engine/calibrate.py; see calib.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "calib.h"
#include "nprng.h"
#include "fftc.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const double STEP_LV[CAL_NSTEP] = { -42.0, -36.0, -30.0, -24.0, -18.0, -12.0, -6.0 };
static const double SWEEP_LV[CAL_NSWEEP] = { -20.0, -10.0, -2.0 };
static const int    NFFT_CH[4] = { 512, 1024, 2048, 4096 };
static const double CP_CH[3] = { 0.25, 0.375, 0.5 };
#define STEP_S       0.6
#define STEP_GAP_S   0.15
#define AGC_QUIET_DB (-40.0)
#define AGC_LOUD_DB  (-10.0)
#define AGC_PART_S   1.0
#define SYNC_S       0.3
#define GAP_S        0.3
#define SWEEP_S      2.5
#define SWEEP_GAP_S  0.5
#define ECHO_SWEEP   1
#define COMP_DB      1.0
#define THD_MAX_DB   (-20.0)
#define SYNC_AMP_DB  (-15.0)
#define TAIL_S       0.6
#define TARGET_SIR   20.0
#define RX_PEAK_TGT  (-12.0)

static double dbp(double x) { return x > 1e-20 ? 10.0 * log10(x) : -200.0; }
static double amp(double db) { return pow(10.0, db / 20.0); }
static long   imin(long a, long b) { return a < b ? a : b; }
static long   imax(long a, long b) { return a > b ? a : b; }

/* Python round(): half to even */
static double pyround(double x)
{
    double r = floor(x + 0.5);
    if (r - x == 0.5 && fmod(r, 2.0) != 0.0) r -= 1.0;
    return r;
}

static long pow2ge(long v) { long n = 1; while (n < v) n <<= 1; return n; }

/* numpy.fft.rfftfreq(n, 1 / fs)[k] */
static double rfreq(long k, long n, int fs) { return (double)k * (1.0 / ((double)n * (1.0 / (double)fs))); }

/* the two real spectra packed in Z = FFT(a + i b), bin k (paired with n-k) */
static void unpack(const double *re, const double *im, long n, long k,
                   double *ar, double *ai, double *br, double *bi)
{
    long q = k ? n - k : 0;
    *ar = 0.5 * (re[k] + re[q]); *ai = 0.5 * (im[k] - im[q]);
    *br = 0.5 * (im[k] + im[q]); *bi = -0.5 * (re[k] - re[q]);
}

static int dcmp(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* np.median */
static double median(const double *a, long n)
{
    double *c, r;
    if (n <= 0) return 0.0;
    c = (double *)malloc(sizeof(double) * (size_t)n);
    if (!c) return 0.0;
    memcpy(c, a, sizeof(double) * (size_t)n);
    qsort(c, (size_t)n, sizeof(double), dcmp);
    r = n % 2 ? c[n / 2] : 0.5 * (c[n / 2 - 1] + c[n / 2]);
    free(c);
    return r;
}

static double sumsq(const double *x, long n) { double s = 0.0; long i; for (i = 0; i < n; i++) s += x[i] * x[i]; return s; }
static double meansq(const double *x, long n) { return n > 0 ? sumsq(x, n) / (double)n : 0.0; }

/* ---- signals ---- */

static void fade(double *x, long n, int fs, double s)
{
    long k = imin((long)(s * fs), n / 2), j;
    double *w;
    if (k <= 0 || !(w = (double *)malloc(sizeof(double) * (size_t)k))) return;
    for (j = 0; j < k; j++)                       /* 0.5 - 0.5 cos(linspace(0, pi, k)) */
        w[j] = 0.5 - 0.5 * cos(k == 1 ? 0.0 : j == k - 1 ? M_PI : (double)j * (M_PI / (double)(k - 1)));
    for (j = 0; j < k; j++) { x[j] *= w[j]; x[n - k + j] *= w[k - 1 - j]; }
    free(w);
}

static double *sync_chirp(int fs, double f0, double f1, double a, long *n)
{
    long k, len = (long)(SYNC_S * fs);
    double *x = (double *)malloc(sizeof(double) * (size_t)len);
    if (!x) return 0;
    for (k = 0; k < len; k++) {
        double t = (double)k / fs;
        x[k] = a * sin(2.0 * M_PI * (f0 * t + (f1 - f0) / (2.0 * SYNC_S) * t * t));
    }
    fade(x, len, fs, 0.01);
    *n = len;
    return x;
}

/* tone_grid: every other bin across the band, 40 % of them tones (numpy rng seed 5) */
static int tone_grid(int fs, double f0, double f1, int n_seg, cal_probe *p)
{
    double df = (double)fs / n_seg;
    long lo = (long)ceil(f0 / df) + 1, hi = (long)(f1 / df) - 1, n = 0, k, i, nt = 0, ne = 0;
    unsigned char *pick;
    nprng r;
    if (hi >= lo) n = (hi - lo) / 2 + 1;
    if (n < 2) return -1;
    pick = (unsigned char *)malloc((size_t)n);
    p->bins = (int *)malloc(sizeof(int) * (size_t)n);
    p->empty = (int *)malloc(sizeof(int) * (size_t)n);
    if (!pick || !p->bins || !p->empty) { free(pick); return -1; }
    k = (long)(0.4 * n); if (k < 2) k = 2;
    npr_seed(&r, 5);
    if (npr_choice_mask(&r, n, k, pick) != 0) { free(pick); return -1; }
    for (i = 0; i < n; i++) {
        if (pick[i]) p->bins[nt++] = (int)(lo + 2 * i);
        else p->empty[ne++] = (int)(lo + 2 * i);
    }
    p->nbins = (int)nt; p->nempty = (int)ne;
    free(pick);
    return 0;
}

/* multitone: tones exactly on the bins, random phases (rng seed), peak-normalised, tiled to secs, 5 ms fades */
static double *multitone(int fs, const int *bins, int nb, int n_seg, double secs, double peak, unsigned long seed, long *nout)
{
    double *re = (double *)calloc((size_t)n_seg, sizeof(double)), *im = (double *)calloc((size_t)n_seg, sizeof(double)), *x, mx = 0.0;
    long len = (long)(secs * fs), k;
    nprng r;
    int b;
    if (!re || !im) { free(re); free(im); return 0; }
    npr_seed(&r, seed);
    for (b = 0; b < nb; b++) {                       /* spec[bins] = exp(2j pi u), Hermitian for the inverse */
        double ph = 2.0 * M_PI * npr_random(&r);
        re[bins[b]] = cos(ph); im[bins[b]] = sin(ph);
        re[n_seg - bins[b]] = cos(ph); im[n_seg - bins[b]] = -sin(ph);
    }
    fftc_pow2(re, im, n_seg, 1);
    for (k = 0; k < n_seg; k++) { re[k] /= n_seg; if (fabs(re[k]) > mx) mx = fabs(re[k]); }
    x = (double *)malloc(sizeof(double) * (size_t)(len > 0 ? len : 1));
    if (!x) { free(re); free(im); return 0; }
    for (k = 0; k < len; k++) x[k] = peak * (re[k % n_seg] / mx);
    fade(x, len, fs, 0.005);
    free(re); free(im);
    *nout = len;
    return x;
}

static double *log_sweep(int fs, double f0, double f1, double secs, double a, long *nout)
{
    long len = (long)(secs * fs), k;
    double r = log(f1 / f0), *x = (double *)malloc(sizeof(double) * (size_t)len);
    if (!x) return 0;
    for (k = 0; k < len; k++) {
        double t = (double)k / fs;
        x[k] = a * sin(2.0 * M_PI * f0 * secs / r * (exp(t * r / secs) - 1.0));
    }
    fade(x, len, fs, 0.02);
    *nout = len;
    return x;
}

typedef struct { double *x; long n, cap; } dbuf;

static int dput(dbuf *b, const double *x, long n, double scale)
{
    long k;
    if (b->n + n > b->cap) {
        long c = (b->n + n) * 2;
        double *t = (double *)realloc(b->x, sizeof(double) * (size_t)c);
        if (!t) return -1;
        b->x = t; b->cap = c;
    }
    for (k = 0; k < n; k++) b->x[b->n + k] = x ? x[k] * scale : 0.0;
    b->n += n;
    return 0;
}

void cal_free_probe(cal_probe *p)
{
    free(p->sig); free(p->bins); free(p->empty); free(p->sync); free(p->sweep_sig);
    memset(p, 0, sizeof *p);
}

int cal_make_probe(cal_probe *p, int fs, double f0, double f1, const double *css)
{
    dbuf b;
    double *seg, lo, hi;
    long n, k;
    int i, bad = 0;
    memset(p, 0, sizeof *p);
    memset(&b, 0, sizeof b);
    if (fs <= 0 || !(f0 > 0.0) || !(f1 > f0)) return -1;
    p->fs = fs; p->n_seg = fs <= 48000 ? 4096 : 8192;
    p->band[0] = f0; p->band[1] = f1;
    if (css) { p->have_css = 1; p->css_band[0] = css[0]; p->css_band[1] = css[1]; }
    if (tone_grid(fs, f0, f1, p->n_seg, p) != 0) { cal_free_probe(p); return -1; }
    p->sync = sync_chirp(fs, f0, f1, amp(SYNC_AMP_DB), &p->nsync);
    if (!p->sync) { cal_free_probe(p); return -1; }
    bad |= dput(&b, p->sync, p->nsync, 1.0);
    bad |= dput(&b, 0, (long)(GAP_S * fs), 0.0);
    for (i = 0; i < CAL_NSTEP; i++) {
        p->steps[i].s = b.n;
        seg = multitone(fs, p->bins, p->nbins, p->n_seg, STEP_S, amp(STEP_LV[i]), 7, &n);
        if (!seg) { bad = 1; break; }
        bad |= dput(&b, seg, n, 1.0); free(seg);
        p->steps[i].e = b.n; p->steps[i].lv = STEP_LV[i];
        bad |= dput(&b, 0, (long)(STEP_GAP_S * fs), 0.0);
    }
    for (i = 0; i < 3 && !bad; i++) {
        double lv = i == 1 ? AGC_LOUD_DB : AGC_QUIET_DB;
        p->agc[i].s = b.n;
        seg = multitone(fs, p->bins, p->nbins, p->n_seg, AGC_PART_S, amp(lv), 11, &n);
        if (!seg) { bad = 1; break; }
        bad |= dput(&b, seg, n, 1.0); free(seg);
        p->agc[i].e = b.n; p->agc[i].lv = lv;
    }
    bad |= dput(&b, 0, (long)(GAP_S * fs), 0.0);
    lo = css && css[0] < f0 ? css[0] : f0;
    hi = css && css[1] > f1 ? css[1] : f1;
    p->sweep_range[0] = lo * 0.8 > 50.0 ? lo * 0.8 : 50.0;
    p->sweep_range[1] = hi * 1.15 < fs / 2.0 * 0.95 ? hi * 1.15 : fs / 2.0 * 0.95;
    p->sweep_sig = log_sweep(fs, p->sweep_range[0], p->sweep_range[1], SWEEP_S, 1.0, &p->nsweep);
    if (!p->sweep_sig) bad = 1;
    for (i = 0; i < CAL_NSWEEP && !bad; i++) {
        p->sweeps[i].s = b.n;
        bad |= dput(&b, p->sweep_sig, p->nsweep, amp(SWEEP_LV[i]));
        p->sweeps[i].e = b.n; p->sweeps[i].lv = SWEEP_LV[i];
        bad |= dput(&b, 0, (long)(SWEEP_GAP_S * fs), 0.0);
    }
    p->sync2 = b.n;
    if (!bad) bad |= dput(&b, p->sync, p->nsync, 1.0);
    bad |= dput(&b, 0, (long)(TAIL_S * fs), 0.0);
    if (bad) { free(b.x); cal_free_probe(p); return -1; }
    p->sig = (float *)malloc(sizeof(float) * (size_t)b.n);
    if (!p->sig) { free(b.x); cal_free_probe(p); return -1; }
    for (k = 0; k < b.n; k++) p->sig[k] = (float)b.x[k];
    p->n = b.n;
    free(b.x);
    return 0;
}

/* ---- analysis helpers ---- */

/* |cross-correlation| of ref against every lag of x holding all of it: out[nx - nref + 1] */
static int xcorr(const double *x, long nx, const double *ref, long nref, double *out)
{
    long n = pow2ge(nx + nref), k, L = nx - nref + 1;
    double *re, *im;
    if (L <= 0) return -1;
    re = (double *)calloc((size_t)n, sizeof(double)); im = (double *)calloc((size_t)n, sizeof(double));
    if (!re || !im) { free(re); free(im); return -1; }
    memcpy(re, x, sizeof(double) * (size_t)nx);
    memcpy(im, ref, sizeof(double) * (size_t)nref);
    fftc_pow2(re, im, n, 0);
    for (k = 0; k <= n / 2; k++) {                     /* P = X conj(R), Hermitian */
        double ar, ai, br, bi, pr, pi;
        unpack(re, im, n, k, &ar, &ai, &br, &bi);
        pr = ar * br + ai * bi; pi = ai * br - ar * bi;
        re[k] = pr; im[k] = pi;
        if (k && k != n / 2) { re[n - k] = pr; im[n - k] = -pi; }
        else im[k] = 0.0;
    }
    fftc_pow2(re, im, n, 1);
    for (k = 0; k < L; k++) out[k] = fabs(re[k] / (double)n);
    free(re); free(im);
    return 0;
}

static double frac_peak(const double *a, long n, long k)
{
    if (k > 0 && k < n - 1) {
        double y0 = a[k - 1], y1 = a[k], y2 = a[k + 1], d = y0 - 2.0 * y1 + y2;
        if (d != 0.0) return (double)k + 0.5 * (y0 - y2) / d;
    }
    return (double)k;
}

/* (sub-sample lag of ref in x, peak / median in dB); -1 on failure */
static int xcorr_peak(const double *x, long nx, const double *ref, long nref, double *lag, double *q)
{
    long L = nx - nref + 1, k, best = 0;
    double *a;
    if (L <= 0) return -1;
    a = (double *)malloc(sizeof(double) * (size_t)L);
    if (!a || xcorr(x, nx, ref, nref, a) != 0) { free(a); return -1; }
    for (k = 1; k < L; k++) if (a[k] > a[best]) best = k;
    *lag = frac_peak(a, L, best);
    *q = 20.0 * log10(a[best] / (median(a, L) + 1e-12) + 1e-12);
    free(a);
    return 0;
}

/* mean power spectrum over whole n_seg frames: out[n_seg / 2 + 1] */
static int seg_spectrum(const double *x, long nx, int n_seg, double *out)
{
    long m = nx / n_seg, f, k, nb = n_seg / 2 + 1;
    double *re, *im;
    for (k = 0; k < nb; k++) out[k] = 0.0;
    if (m == 0) return 0;
    re = (double *)malloc(sizeof(double) * (size_t)n_seg); im = (double *)malloc(sizeof(double) * (size_t)n_seg);
    if (!re || !im) { free(re); free(im); return -1; }
    for (f = 0; f < m; f++) {
        memcpy(re, x + f * n_seg, sizeof(double) * (size_t)n_seg);
        memset(im, 0, sizeof(double) * (size_t)n_seg);
        fftc_pow2(re, im, n_seg, 0);
        for (k = 0; k < nb; k++) out[k] += re[k] * re[k] + im[k] * im[k];
    }
    for (k = 0; k < nb; k++) out[k] = out[k] / (double)m / ((double)n_seg * (double)n_seg);
    free(re); free(im);
    return 0;
}

/* IR by regularised spectral division Y X* / (|X|^2 + eps) in the band, Tukey edges.  full: all n samples (negative
   times wrap to the end), else the first nrec.  Returns the array (*nout long) or 0. */
static double *impulse_response(const double *rec, long nrec, const double *sw, long nsw, double swa, int fs,
                                double blo, double bhi, int full, long *nout)
{
    long n = pow2ge(nrec + nsw), k, klo = -1, khi = -1, cnt, tk;
    double *re, *im, pmax = 0.0, eps, *ir;
    re = (double *)calloc((size_t)n, sizeof(double)); im = (double *)calloc((size_t)n, sizeof(double));
    if (!re || !im) { free(re); free(im); return 0; }
    for (k = 0; k < nsw; k++) re[k] = sw[k] * swa;
    memcpy(im, rec, sizeof(double) * (size_t)nrec);
    fftc_pow2(re, im, n, 0);
    for (k = 0; k <= n / 2; k++) {
        double f = rfreq(k, n, fs);
        if (f >= blo && f <= bhi) {
            double xr, xi, yr, yi, pw;
            unpack(re, im, n, k, &xr, &xi, &yr, &yi);
            pw = xr * xr + xi * xi;
            if (klo < 0 || pw > pmax) pmax = klo < 0 ? pw : (pw > pmax ? pw : pmax);
            if (klo < 0) klo = k;
            khi = k;
        }
    }
    cnt = klo < 0 ? 0 : khi - klo + 1;
    eps = cnt ? 1e-3 * pmax : 1e-9;
    tk = (long)(0.05 * cnt);
    for (k = 0; k <= n / 2; k++) {
        double xr, xi, yr, yi, hr = 0.0, hi = 0.0;
        unpack(re, im, n, k, &xr, &xi, &yr, &yi);
        if (cnt && k >= klo && k <= khi) {
            double pw = xr * xr + xi * xi, w = 1.0, d = pw + eps;
            long j = -1;
            if (tk > 1) {
                if (k - klo < tk) j = k - klo;
                else if (khi - k < tk) j = khi - k;
            }
            if (j >= 0) w = 0.5 - 0.5 * cos(j == tk - 1 ? M_PI : (double)j * (M_PI / (double)(tk - 1)));
            hr = (yr * xr + yi * xi) / d * w;           /* Y conj(X) */
            hi = (yi * xr - yr * xi) / d * w;
        }
        re[k] = hr; im[k] = hi;
        if (k && k != n / 2) { re[n - k] = hr; im[n - k] = -hi; }
        else im[k] = 0.0;
    }
    fftc_pow2(re, im, n, 1);
    *nout = full ? n : nrec;
    ir = (double *)malloc(sizeof(double) * (size_t)*nout);
    if (ir) for (k = 0; k < *nout; k++) ir[k] = re[k] / (double)n;
    free(re); free(im);
    return ir;
}

#define MAXB 48
typedef struct { double fc, a, b; } toct;

static int third_octaves(double lo, double hi, toct *o)
{
    int k, n = 0;
    for (k = -20; k < 20; k++) {
        double fc = 1000.0 * pow(2.0, (double)k / 3.0);
        if (lo <= fc && fc <= hi && n < MAXB) { o[n].fc = fc; o[n].a = fc * pow(2.0, -1.0 / 6.0); o[n].b = fc * pow(2.0, 1.0 / 6.0); n++; }
    }
    return n;
}

static void fcname(double fc, char *s)
{
    if (fc < 1000.0) { sprintf(s, "%.0f", fc); return; }
    sprintf(s, "%.1fk", fc / 1000.0);
    { char *d = strstr(s, ".0k"); if (d) strcpy(d, "k"); }
}

typedef struct {
    int    nb;
    toct   b[MAXB];
    double gain[MAXB][CAL_NSWEEP];
    int    have[MAXB][CAL_NSWEEP];
    double thd[CAL_NSWEEP];
} sweepst;

static int sweep_stats(const double *rec, long nrec, const cal_probe *p, long o, sweepst *st)
{
    int fs = p->fs, i, bi;
    double r = log(p->sweep_range[1] / p->sweep_range[0]);
    st->nb = third_octaves(p->sweep_range[0], p->sweep_range[1], st->b);
    memset(st->have, 0, sizeof st->have);
    for (i = 0; i < CAL_NSWEEP; i++) {
        long a0 = imax(0, o + p->sweeps[i].s - (long)(0.05 * fs)), e1 = imin(nrec, o + p->sweeps[i].e + (long)(0.4 * fs));
        long nseg = e1 - a0, n, pk = 0, k, l0, l1, nl, nf, kk;
        double *ir, *re, *im, eh = 0.0, el, dts[3];
        if (nseg <= 0) return -1;
        ir = impulse_response(rec + a0, nseg, p->sweep_sig, p->nsweep, amp(p->sweeps[i].lv), fs,
                              p->sweep_range[0], p->sweep_range[1], 1, &n);
        if (!ir) return -1;
        for (k = 1; k < nseg && k < n; k++) if (fabs(ir[k]) > fabs(ir[pk])) pk = k;
        l0 = imax(0, pk - (long)(0.002 * fs)); l1 = imin(n, pk + (long)(0.1 * fs)); nl = l1 - l0;
        nf = pow2ge(imax(nl, fs / 10));
        re = (double *)calloc((size_t)nf, sizeof(double)); im = (double *)calloc((size_t)nf, sizeof(double));
        if (!re || !im) { free(re); free(im); free(ir); return -1; }
        memcpy(re, ir + l0, sizeof(double) * (size_t)nl);
        fftc_pow2(re, im, nf, 0);
        for (bi = 0; bi < st->nb; bi++) {
            double s = 0.0;
            long c = 0;
            for (k = 0; k <= nf / 2; k++) {
                double f = rfreq(k, nf, fs);
                if (f >= st->b[bi].a && f < st->b[bi].b) { s += re[k] * re[k] + im[k] * im[k]; c++; }
            }
            if (c) { st->gain[bi][i] = dbp(s / (double)c); st->have[bi][i] = 1; }
        }
        el = sumsq(ir + l0, nl) + 1e-30;
        for (kk = 0; kk < 3; kk++) dts[kk] = SWEEP_S * log((double)(kk + 2)) / r;
        for (kk = 0; kk < 2; kk++) {
            double wd = (dts[kk + 1] - dts[kk]) / 2.0;
            long w = (long)((wd < 0.02 ? wd : 0.02) * fs), c = pk - (long)pyround(dts[kk] * fs), j;
            c = ((c % n) + n) % n;
            for (j = c - w / 4; j < c + w; j++) { double v = ir[((j % n) + n) % n]; eh += v * v; }
        }
        st->thd[i] = dbp(eh / el);
        free(re); free(im); free(ir);
    }
    return 0;
}

typedef struct {
    double delay_s, spread_ms, t20_ms, t30_ms, rt60_s, pre_db;
    int    have_rt60;
    double isi[4][3], ici[4][3], tot[4][3];
} echost;

static double r1(double x) { char s[64]; sprintf(s, "%.1f", x); return atof(s); }   /* Python round(x, 1) */

static void echo_stats(const double *ir, long n, int fs, double ppm, double f_hi, echost *es)
{
    double *e = (double *)malloc(sizeof(double) * (size_t)n), *sch, thr, tot = 0.0, pre = 0.0, mean = 0.0, var = 0.0;
    long pk = 0, on, look, k, nt, i5 = -1, i25 = -1, a20 = -1, a30 = -1;
    int a, c;
    memset(es, 0, sizeof *es);
    if (!e) return;
    for (k = 0; k < n; k++) { e[k] = ir[k] * ir[k]; if (e[k] > e[pk]) pk = k; }
    thr = e[pk] * 0.01;
    on = pk;
    look = imax(0, pk - (long)(0.003 * fs));
    for (k = look; k <= pk; k++) if (e[k] >= thr) { on = k; break; }
    on = imax(0, on - (long)(0.0005 * fs));
    nt = imin(n - on, (long)(1.0 * fs));
    for (k = 0; k < nt; k++) tot += e[on + k];
    tot += 1e-30;
    for (k = imax(0, on - (long)(0.05 * fs)); k < on; k++) pre += e[k];
    sch = (double *)malloc(sizeof(double) * (size_t)(nt > 0 ? nt : 1));
    if (!sch) { free(e); return; }
    { double acc = 0.0; for (k = nt - 1; k >= 0; k--) { acc += e[on + k]; sch[k] = acc / tot; } }
    for (k = 0; k < nt; k++) {
        if (a20 < 0 && sch[k] < 0.01) a20 = k;
        if (a30 < 0 && sch[k] < 0.001) a30 = k;
        mean += ((double)k / fs) * e[on + k];
    }
    es->t20_ms = (double)(a20 >= 0 ? a20 : nt - 1) / fs * 1000.0;
    es->t30_ms = (double)(a30 >= 0 ? a30 : nt - 1) / fs * 1000.0;
    mean /= tot;
    for (k = 0; k < nt; k++) { double t = (double)k / fs - mean; var += t * t * e[on + k]; }
    var /= tot;
    es->spread_ms = sqrt(var > 0.0 ? var : 0.0) * 1000.0;
    for (k = 0; k < nt; k++) {
        double s = 10.0 * log10(sch[k] + 1e-30);
        if (i5 < 0 && s < -5.0) i5 = k;
        if (i25 < 0 && s < -25.0) i25 = k;
    }
    if (i5 < 0) i5 = 0;
    if (i25 < 0) i25 = 0;
    if (i25 > i5 && i5 > 0) {
        double s5 = 10.0 * log10(sch[i5] + 1e-30), s25 = 10.0 * log10(sch[i25] + 1e-30);
        double slope = (s25 - s5) / ((double)i25 / fs - (double)i5 / fs);
        if (slope < 0) { es->rt60_s = -60.0 / slope; es->have_rt60 = 1; }
    }
    for (a = 0; a < 4; a++) {
        double df = (double)fs / NFFT_CH[a], ep = fabs(f_hi * ppm * 1e-6) / df;
        double ici = ep > 0 ? dbp(3.0 / ((M_PI * ep) * (M_PI * ep))) : 200.0;
        for (c = 0; c < 3; c++) {
            long L = (long)(CP_CH[c] * NFFT_CH[a]);
            double in = 0.0, out = 0.0, isi, total;
            for (k = 0; k < nt; k++) { if (k < L) in += e[on + k]; else out += e[on + k]; }
            isi = out > 0 ? dbp(in / out) : 200.0;
            total = -dbp(pow(10.0, -isi / 10.0) + pow(10.0, -ici / 10.0));
            es->isi[a][c] = r1(isi); es->ici[a][c] = r1(ici < 200.0 ? ici : 200.0); es->tot[a][c] = r1(total);
        }
    }
    es->delay_s = (double)on / fs;
    es->pre_db = pre > 0 ? dbp(pre / tot) : -200.0;
    free(e); free(sch);
}

/* ---- rows ---- */

typedef struct { char *s; int cap, len; } rowbuf;

static void row(rowbuf *b, const char *fmt, ...)
{
    char line[2048];
    int n;
    va_list ap;
    va_start(ap, fmt);
    vsprintf(line, fmt, ap);
    va_end(ap);
    n = (int)strlen(line);
    if (b->len + n + 2 > b->cap) return;
    memcpy(b->s + b->len, line, (size_t)n);
    b->len += n;
    b->s[b->len++] = '\n';
    b->s[b->len] = 0;
}

static double *tod(const float *x, long n)
{
    double *d = (double *)malloc(sizeof(double) * (size_t)(n > 0 ? n : 1));
    long k;
    if (d) for (k = 0; k < n; k++) d[k] = x[k];
    return d;
}

static void floor_vals(const cal_probe *p, const double *fl_x, long nfl, double *fl, double *rms, double *band)
{
    long k, nb = p->n_seg / 2 + 1;
    int any = 0;
    double s = 0.0;
    *rms = nfl ? dbp(meansq(fl_x, nfl)) : -200.0;
    seg_spectrum(fl_x, nfl, p->n_seg, fl);
    for (k = 0; k < nb; k++) {
        double f = rfreq(k, p->n_seg, p->fs);
        if (fl[k] != 0.0) any = 1;
        if (f >= p->band[0] && f <= p->band[1]) s += fl[k];
    }
    *band = any ? dbp(s) : -200.0;
}

int cal_noise_rows(const cal_probe *p, const float *x, long n, char *rows, int cap)
{
    rowbuf b;
    double *d = tod(x, n), *fl = (double *)malloc(sizeof(double) * (size_t)(p->n_seg / 2 + 1)), rms, band;
    b.s = rows; b.cap = cap; b.len = 0; rows[0] = 0;
    if (!d || !fl) { free(d); free(fl); row(&b, "cal.error=out of memory"); return b.len; }
    floor_vals(p, d, n, fl, &rms, &band);
    row(&b, "cal.floor_rms_dbfs=%.1f", rms);
    row(&b, "cal.floor_band_dbfs=%.1f", band);
    row(&b, "cal.band_hz=%g-%g", p->band[0], p->band[1]);
    free(d); free(fl);
    return b.len;
}

int cal_split_floor(const cal_probe *p, const float *rec, long n, long *a, long *b, char *why, int whylen)
{
    long nx = n - p->n + p->nsync, o, need, guard, end;
    double lag, q, *d;
    char s[300];
    why[0] = 0;
    if (n < p->n) {
        sprintf(s, "recording too short (%.1fs < probe %.1fs)", (double)n / p->fs, (double)p->n / p->fs);
        sprintf(why, "%.*s", whylen - 1, s);
        return -1;
    }
    d = tod(rec, nx);
    if (!d || xcorr_peak(d, nx, p->sync, p->nsync, &lag, &q) != 0) { free(d); sprintf(why, "%.*s", whylen - 1, "out of memory"); return -1; }
    free(d);
    if (q < 25) {
        sprintf(s, "probe not found in the recording (sync %.1f dB)", q);
        sprintf(why, "%.*s", whylen - 1, s);
        return -1;
    }
    o = (long)pyround(lag); need = (long)(0.8 * p->fs); guard = (long)(0.1 * p->fs);
    if (o - guard >= need) { *a = 0; *b = o - guard; return 0; }
    end = o + p->n + (long)(0.3 * p->fs);
    if (n - end >= need) { *a = end; *b = n; return 0; }
    sprintf(why, "%.*s", whylen - 1, "no 0.8s of quiet before or after the probe: start SEND at least 1s after LISTEN, or LISTEN longer");
    return -1;
}

typedef struct {
    double fc, snr;
    int    has_safe, has_mask, ncomp, nsw;
    double safe, mask, comp_lv[CAL_NSTEP], comp[CAL_NSTEP], sw_lv[CAL_NSWEEP], sw[CAL_NSWEEP];
} bandrow;

typedef struct { double lv, snr, sinad, gain, rx_peak, settle; long clipped; } steprow;

int cal_analyse(const cal_probe *p, const float *recf, long nrec, const float *floorf, long nfloor,
                int cur_nfft, double cur_cp, char *rows, int cap)
{
    rowbuf rb;
    int fs = p->fs, n_seg = p->n_seg, nb = p->n_seg / 2 + 1, nt = p->nbins, i, t, best = -1, start = 0, nbands = 0, ok = 0;
    double *rec = 0, *fl_x = 0, *fl = 0, *one = 0, *sp = 0, *tx_sp = 0, *G = 0, *S = 0, floor_rms = -200.0, floor_band = -200.0, crest = 10.0, k1 = 0.0, sync_db = 0.0;
    double ppm = 0.0, tx_tone = 0.0, best_lv = 0.0, css_lim = 0.0, attack = 0.0, q_ref = 0.0, rec_t = 0.0, rx_gate = 0.0, *lin = 0;
    int have_css_lim = 0, have_rec_t = 0, have_gate = 0, agc = 0, *ref_step = 0;
    unsigned char *heard = 0;
    long o, n1, k;
    steprow st[CAL_NSTEP];
    bandrow br[MAXB];
    toct ob[MAXB];
    sweepst *sws = 0;
    echost es;
    char why[200] = "", css_why[200] = "", err[200] = "", s[64], verdict[200] = "", rec_why[100] = "";
    int rec_a = 0, rec_c = 0;

    rb.s = rows; rb.cap = cap; rb.len = 0; rows[0] = 0;
    rec = tod(recf, nrec); fl_x = tod(floorf, nfloor);
    fl = (double *)malloc(sizeof(double) * (size_t)nb); sp = (double *)malloc(sizeof(double) * (size_t)nb);
    tx_sp = (double *)malloc(sizeof(double) * (size_t)nb);
    G = (double *)malloc(sizeof(double) * (size_t)(CAL_NSTEP * nt)); S = (double *)malloc(sizeof(double) * (size_t)(CAL_NSTEP * nt));
    ref_step = (int *)malloc(sizeof(int) * (size_t)nt); heard = (unsigned char *)malloc((size_t)nt);
    lin = (double *)malloc(sizeof(double) * (size_t)(nt > CAL_NSTEP ? nt : CAL_NSTEP));
    sws = (sweepst *)malloc(sizeof(sweepst));
    if (!rec || !fl_x || !fl || !sp || !tx_sp || !G || !S || !ref_step || !heard || !lin || !sws) { strcpy(err, "out of memory"); goto done; }
    floor_vals(p, fl_x, nfloor, fl, &floor_rms, &floor_band);
    one = multitone(fs, p->bins, nt, n_seg, 2.0 * n_seg / fs, 1.0, 7, &n1);
    if (!one || n1 < n_seg / 2 + n_seg) { strcpy(err, "out of memory"); goto done; }
    memmove(one, one + n_seg / 2, sizeof(double) * (size_t)n_seg);       /* one clean period */
    { double mx = 0.0; for (k = 0; k < n_seg; k++) if (fabs(one[k]) > mx) mx = fabs(one[k]);
      crest = 20.0 * log10(mx / sqrt(meansq(one, n_seg))); }
    if (nrec < p->n) { sprintf(err, "recording too short (%.1fs < probe %.1fs)", (double)nrec / fs, (double)p->n / fs); goto done; }
    if (xcorr_peak(rec, nrec - p->n + p->nsync, p->sync, p->nsync, &k1, &sync_db) != 0) { strcpy(err, "out of memory"); goto done; }
    o = (long)pyround(k1);
    if (sync_db < 25) { sprintf(err, "probe not found in the recording (sync %.1f dB)", sync_db); goto done; }
    if (o + p->n > nrec) { strcpy(err, "probe runs past the end of the recording"); goto done; }
    {
        long w0 = o + p->sync2 - (long)(0.05 * fs), a = imax(0, w0), e = imin(nrec, w0 + p->nsync + (long)(0.1 * fs));
        double k2, q2;
        if (e - a > p->nsync && xcorr_peak(rec + a, e - a, p->sync, p->nsync, &k2, &q2) == 0) {
            k2 += (double)a;
            ppm = ((k2 - k1) - (double)p->sync2) / (double)p->sync2 * 1e6;
        }
    }
    seg_spectrum(one, n_seg, n_seg, tx_sp);
    for (t = 0; t < nt; t++) tx_tone += tx_sp[p->bins[t]];
    tx_tone /= nt;
    for (i = 0; i < CAL_NSTEP; i++) {
        const cal_seg *g = &p->steps[i];
        long a = o + g->s + (long)(0.1 * fs), e = o + g->e - (long)(0.02 * fs), ea, ee, la, le;
        double a2 = amp(g->lv) * amp(g->lv), tsum = 0.0, nsum = 0.0, pk = 0.0;
        seg_spectrum(rec + a, e - a, n_seg, sp);
        for (t = 0; t < nt; t++) {
            double tp = sp[p->bins[t]];
            G[i * nt + t] = 10.0 * log10((tp + 1e-30) / (tx_sp[p->bins[t]] * a2));
            S[i * nt + t] = 10.0 * log10((tp + 1e-30) / (fl[p->bins[t]] + 1e-30));
            tsum += tp;
        }
        for (t = 0; t < p->nempty; t++) nsum += sp[p->empty[t]];
        st[i].lv = g->lv;
        st[i].snr = median(S + i * nt, nt);
        st[i].sinad = dbp((tsum / nt) / (nsum / p->nempty + 1e-30));
        st[i].gain = dbp((tsum / nt) / (tx_tone * a2));
        st[i].clipped = 0;
        for (k = o + g->s; k < o + g->e; k++) { double v = fabs(rec[k]); if (v > pk) pk = v; if (v >= 0.999) st[i].clipped++; }
        st[i].rx_peak = 20.0 * log10(pk + 1e-12);
        ea = o + g->s + (long)(0.02 * fs); ee = o + g->s + (long)(0.12 * fs);
        la = o + g->e - (long)(0.32 * fs); le = o + g->e - (long)(0.02 * fs);
        st[i].settle = dbp(meansq(rec + la, le - la)) - dbp(meansq(rec + ea, ee - ea));
    }
    /* best TX level: climb from the first step 10 dB over the floor while SINAD improves >= 1 dB and nothing clips */
    for (i = 0; i < CAL_NSTEP; i++) if (st[i].snr >= 10.0) { start = i; break; }
    for (i = 0; i < CAL_NSTEP; i++) {
        if (i < start && !st[i].clipped) continue;
        if (st[i].clipped) { sprintf(why, "mic clips at %.0f dBFS", st[i].lv); break; }
        if (best >= 0 && st[i].sinad < st[best].sinad + 1.0) { sprintf(why, "SINAD stops improving above %.0f dBFS", st[best].lv); break; }
        best = i;
    }
    if (i == CAL_NSTEP) strcpy(why, "loudest step still improving (more TX level may help)");
    if (best >= 0) best_lv = st[best].lv;
    /* per-band compression from the steps */
    for (t = 0; t < nt; t++) {
        ref_step[t] = 0; heard[t] = 0;
        for (i = 0; i < CAL_NSTEP; i++) if (S[i * nt + t] >= 15.0) { ref_step[t] = i; heard[t] = 1; break; }
    }
    if (sweep_stats(rec, nrec, p, o, sws) != 0) { strcpy(err, "out of memory"); goto done; }
    {
        int no = third_octaves(p->band[0], p->band[1], ob), bi, ref_i = 0;
        for (bi = 0; bi < no; bi++) {
            bandrow *r = &br[nbands];
            int m = 0, nok = 0, first = CAL_NSTEP, sel = best >= 0 ? best : CAL_NSTEP - 1, c, kk;
            double dmin = 1e300;
            for (t = 0; t < nt; t++) {
                double ft = (double)p->bins[t] * fs / n_seg;
                if (ft >= ob[bi].a && ft < ob[bi].b) {
                    lin[m++] = S[sel * nt + t];
                    if (heard[t]) { nok++; if (ref_step[t] < first) first = ref_step[t]; }
                }
            }
            if (!m) continue;
            memset(r, 0, sizeof *r);
            r->fc = ob[bi].fc;
            r->snr = median(lin, m);
            if (nok) {
                for (kk = first; kk < CAL_NSTEP; kk++) {
                    double cv;
                    int q = 0;
                    for (t = 0; t < nt; t++) {
                        double ft = (double)p->bins[t] * fs / n_seg;
                        if (ft >= ob[bi].a && ft < ob[bi].b && heard[t])
                            lin[q++] = G[kk * nt + t] - G[ref_step[t] * nt + t];
                    }
                    cv = median(lin, q);
                    r->comp_lv[r->ncomp] = STEP_LV[kk]; r->comp[r->ncomp++] = cv;
                    if (cv >= -COMP_DB) { r->safe = STEP_LV[kk]; r->has_safe = 1; }
                    else break;
                }
                if (r->has_safe && best >= 0) { r->mask = r->safe - best_lv < 0.0 ? r->safe - best_lv : 0.0; r->has_mask = 1; }
            }
            for (c = 0; c < sws->nb; c++) if (fabs(sws->b[c].fc - r->fc) < dmin) { dmin = fabs(sws->b[c].fc - r->fc); ref_i = c; }
            if (sws->nb && sws->have[ref_i][0])
                for (c = 0; c < CAL_NSWEEP; c++)
                    if (sws->have[ref_i][c]) { r->sw_lv[r->nsw] = SWEEP_LV[c]; r->sw[r->nsw++] = sws->gain[ref_i][c] - sws->gain[ref_i][0]; }
            nbands++;
        }
    }
    /* CSS: highest sweep level within COMP_DB of the quietest in every band of the CSS band, harmonics under THD_MAX_DB */
    {
        double cb0 = p->have_css ? p->css_band[0] : p->band[0], cb1 = p->have_css ? p->css_band[1] : p->band[1], lim = 0.0;
        int have_lim = 0, c, bi, broke = 0;
        for (c = 0; c < CAL_NSWEEP; c++) {
            double worst = 0.0, worst_fc = 0.0, thd = sws->thd[c];
            int any = 0;
            for (bi = 0; bi < sws->nb; bi++) {
                double fc = sws->b[bi].fc, d;
                if (!(cb0 * pow(2.0, -1.0 / 6.0) <= fc && fc <= cb1 * pow(2.0, 1.0 / 6.0))) continue;
                d = (sws->have[bi][c] ? sws->gain[bi][c] : 0.0) - (sws->have[bi][0] ? sws->gain[bi][0] : 0.0);
                if (!any || d < worst) { worst = d; worst_fc = fc; }
                any = 1;
            }
            if (worst < -COMP_DB) { fcname(worst_fc, s); sprintf(css_why, "chirp compresses %.1f dB at %s Hz by %.0f dBFS", worst, s, SWEEP_LV[c]); broke = 1; break; }
            if (thd > THD_MAX_DB) { sprintf(css_why, "chirp harmonics %.1f dB at %.0f dBFS", thd, SWEEP_LV[c]); broke = 1; break; }
            lim = SWEEP_LV[c]; have_lim = 1;
        }
        if (!broke) sprintf(css_why, "clean up to %.0f dBFS: the equal-RMS rule sets the CSS level", SWEEP_LV[CAL_NSWEEP - 1]);
        if (have_lim && lim != SWEEP_LV[CAL_NSWEEP - 1]) { css_lim = lim; have_css_lim = 1; }
        if (!have_lim) {
            sprintf(css_why + strlen(css_why), " (already at the quietest sweep, %.0f dBFS: keep CSS below it)", SWEEP_LV[0]);
            css_lim = SWEEP_LV[0] - 6.0; have_css_lim = 1;
        }
    }
    /* AGC */
    {
        long q1e = p->agc[0].e, ls = p->agc[1].s, le = p->agc[1].e, q2s = p->agc[2].s, q2e = p->agc[2].e, hop = (long)(0.05 * fs), kk;
#define LVL(a, b) dbp(meansq(rec + o + (a), (b) - (a)))
        attack = LVL(le - (long)(0.3 * fs), le - (long)(0.02 * fs)) - LVL(ls + (long)(0.02 * fs), ls + (long)(0.12 * fs));
        q_ref = LVL(q1e - (long)(0.4 * fs), q1e - (long)(0.02 * fs));
        for (kk = q2s + (long)(0.02 * fs); kk < q2e - hop; kk += hop)
            if (fabs(LVL(kk, kk + hop) - q_ref) <= 2.0) { rec_t = (double)(kk - q2s) / fs; have_rec_t = 1; break; }
#undef LVL
        agc = attack < -3.0 || (q_ref > floor_rms + 6 && (!have_rec_t || rec_t > 0.3));
    }
    /* echo */
    {
        const cal_seg *g = &p->sweeps[ECHO_SWEEP];
        long a0 = imax(0, o + g->s - (long)(0.05 * fs)), e1 = imin(nrec, o + g->e + (long)(0.4 * fs)), nir;
        double hi = p->band[1] * 1.1 < fs / 2.0 * 0.95 ? p->band[1] * 1.1 : fs / 2.0 * 0.95, *ir;
        int a, c, found = 0;
        ir = impulse_response(rec + a0, e1 - a0, p->sweep_sig, p->nsweep, amp(g->lv), fs, p->band[0], hi, 0, &nir);
        if (!ir) { strcpy(err, "out of memory"); goto done; }
        echo_stats(ir, nir, fs, ppm, p->band[1], &es);
        free(ir);
        for (c = 0; c < 3 && !found; c++)                   /* least CP, then the smaller FFT, clearing the target */
            for (a = 0; a < 4; a++) if (es.tot[a][c] >= TARGET_SIR) { rec_a = a; rec_c = c; found = 1; break; }
        if (!found) {
            double bv = -1e300;
            for (a = 0; a < 4; a++) for (c = 0; c < 3; c++) if (es.tot[a][c] > bv) { bv = es.tot[a][c]; rec_a = a; rec_c = c; }
        }
        if (found) sprintf(rec_why, "least overhead with ceiling >= %g dB", TARGET_SIR);
        else sprintf(rec_why, "no pair reaches %g dB; best available", TARGET_SIR);
    }
    /* input noise gate: SINAD short of SNR on linear steps well heard */
    {
        int m = 0, lim = best >= 0 ? best + 1 : CAL_NSTEP;
        for (i = 0; i < lim; i++) if (15.0 <= st[i].snr && !st[i].clipped) lin[m++] = st[i].snr - st[i].sinad;
        if (m >= 2) { rx_gate = median(lin, m); have_gate = 1; }
    }
    {
        double bsnr = best >= 0 ? st[best].snr : -99.0, bsin = best >= 0 ? st[best].sinad : -99.0;
        int bi, uneven = 0;
        if (best < 0 || bsnr < 6) strcat(verdict, "no-signal,");
        else if (bsin < 15) strcat(verdict, bsnr - bsin < 3 ? "environment-limited," : "distortion-limited,");
        if (agc) strcat(verdict, "agc-present,");
        if (have_gate && rx_gate > 6.0) strcat(verdict, "rx-noise-gate,");
        if (es.tot[rec_a][rec_c] < TARGET_SIR) strcat(verdict, "echo-limited,");
        for (bi = 0; bi < nbands; bi++) if (br[bi].has_mask && br[bi].mask <= -6) uneven = 1;
        if (uneven) strcat(verdict, "uneven-compression,");
        if (verdict[0]) verdict[strlen(verdict) - 1] = 0; else strcpy(verdict, "ok");
    }
    ok = 1;
done:
    row(&rb, "cal.ok=%s", ok ? "yes" : "no");
    if (!ok && err[0]) row(&rb, "cal.error=%s", err);
    {
        row(&rb, "cal.floor_rms_dbfs=%.1f", floor_rms);
        row(&rb, "cal.floor_band_dbfs=%.1f", floor_band);
    }
    if (ok) {
        int bi;
        row(&rb, "cal.sync_db=%.1f", sync_db);
        row(&rb, "cal.clock_ppm=%+.1f", ppm);
        for (i = 0; i < CAL_NSTEP; i++)
            row(&rb, "cal.step%d=snr=%.1f sinad=%.1f gain=%.1f rx_peak=%.1f clipped=%ld settle=%+.1f", (int)st[i].lv,
                st[i].snr, st[i].sinad, st[i].gain, st[i].rx_peak, st[i].clipped, st[i].settle);
        if (best >= 0) {
            double pk = amp(best_lv), rule = pk * (sqrt(2.0) / amp(crest)), css;
            if (rule > 1.0) rule = 1.0;
            css = have_css_lim && amp(css_lim) < rule ? amp(css_lim) : rule;
            row(&rb, "cal.best_tx_peak_dbfs=%.0f", best_lv);
            row(&rb, "cal.best_tx_reason=%s", why);
            row(&rb, "cal.ofdm_amplitude=%.2f", pk);
            row(&rb, "cal.css_amplitude=%.2f", css);
            row(&rb, "cal.css_amplitude_rms_rule=%.2f", rule);
            row(&rb, "cal.css_reason=%s", css_why);
        }
        for (bi = 0; bi < nbands; bi++) {
            char cs[400] = "", ws[200] = "", sa[32], ma[32];
            int c;
            for (c = 0; c < br[bi].ncomp; c++) sprintf(cs + strlen(cs), "%s%d:%+.1f", c ? " " : "", (int)br[bi].comp_lv[c], br[bi].comp[c]);
            for (c = 0; c < br[bi].nsw; c++) sprintf(ws + strlen(ws), "%s%d:%+.1f", c ? " " : "", (int)br[bi].sw_lv[c], br[bi].sw[c]);
            if (br[bi].has_safe) sprintf(sa, "%.1f", br[bi].safe); else strcpy(sa, "weak");
            if (br[bi].has_mask) sprintf(ma, "%.1f", br[bi].mask); else strcpy(ma, "n/a");
            fcname(br[bi].fc, s);
            row(&rb, "cal.band.%s=snr=%.1f safe=%s mask=%s steps[%s] sweep[%s]", s, br[bi].snr, sa, ma, cs, ws);
        }
        if (nbands) {
            char m[600] = "";
            for (bi = 0; bi < nbands; bi++)
                if (br[bi].has_mask && br[bi].mask < 0) { fcname(br[bi].fc, s); sprintf(m + strlen(m), "%s%s:%.1f", m[0] ? " " : "", s, br[bi].mask); }
            row(&rb, "cal.ofdm_tx_mask_db=%s", m[0] ? m : "flat");
        }
        row(&rb, "cal.sweep_thd_db=%d:%.1f %d:%.1f %d:%.1f", (int)SWEEP_LV[0], sws->thd[0], (int)SWEEP_LV[1], sws->thd[1],
            (int)SWEEP_LV[2], sws->thd[2]);
        if (have_gate) row(&rb, "cal.rx_gate_db=%+.1f", rx_gate);
        if (best >= 0) row(&rb, "cal.in_gain_change_db=%+.1f", RX_PEAK_TGT - st[best].rx_peak);
        row(&rb, "cal.agc=%s", agc ? "detected" : "none");
        row(&rb, "cal.agc_attack_db=%+.1f", attack);
        if (have_rec_t) row(&rb, "cal.agc_recovery_s=%.2f", rec_t); else row(&rb, "cal.agc_recovery_s=n/a");
        row(&rb, "cal.echo_delay_ms=%.1f", es.delay_s * 1000.0);
        row(&rb, "cal.echo_rms_spread_ms=%.2f", es.spread_ms);
        row(&rb, "cal.echo_t20_ms=%.1f", es.t20_ms);
        row(&rb, "cal.echo_t30_ms=%.1f", es.t30_ms);
        if (es.have_rt60) row(&rb, "cal.echo_rt60_s=%.2f", es.rt60_s); else row(&rb, "cal.echo_rt60_s=n/a");
        row(&rb, "cal.echo_pre_db=%.1f", es.pre_db);
        {
            int a, c;
            for (a = 0; a < 4; a++) for (c = 0; c < 3; c++)
                row(&rb, "cal.ceiling.%d.%g=isi=%.1f ici=%.1f total=%.1f", NFFT_CH[a], CP_CH[c], es.isi[a][c], es.ici[a][c], es.tot[a][c]);
            for (a = 0; a < 4; a++) for (c = 0; c < 3; c++)
                if (NFFT_CH[a] == cur_nfft && CP_CH[c] == cur_cp)
                    row(&rb, "cal.current_ceiling_db=%.1f (n_fft=%d cp_ratio=%g)", es.tot[a][c], cur_nfft, cur_cp);
        }
        row(&rb, "cal.rec_n_fft=%d", NFFT_CH[rec_a]);
        row(&rb, "cal.rec_cp_ratio=%g", CP_CH[rec_c]);
        row(&rb, "cal.rec_ceiling_db=%.1f", es.tot[rec_a][rec_c]);
        row(&rb, "cal.rec_reason=%s", rec_why);
        row(&rb, "cal.verdict=%s", verdict);
    }
    free(rec); free(fl_x); free(fl); free(one); free(sp); free(tx_sp); free(G); free(S); free(ref_step); free(heard); free(lin); free(sws);
    return rb.len;
}

/* ---- the calibrate.py helpers volcal.c shares: the same functions, nothing added ---- */
double *cal_sync_chirp(int fs, double f0, double f1, double a, long *n) { return sync_chirp(fs, f0, f1, a, n); }

int cal_tone_grid(int fs, double f0, double f1, int n_seg, int **bins, int *nbins, int **empty, int *nempty)
{
    cal_probe p;
    memset(&p, 0, sizeof p);
    if (tone_grid(fs, f0, f1, n_seg, &p) != 0) { free(p.bins); free(p.empty); return -1; }
    *bins = p.bins; *nbins = p.nbins; *empty = p.empty; *nempty = p.nempty;
    return 0;
}

double *cal_multitone(int fs, const int *bins, int nb, int n_seg, double secs, double peak, unsigned long seed, long *nout)
{
    return multitone(fs, bins, nb, n_seg, secs, peak, seed, nout);
}

int cal_xcorr_peak(const double *x, long nx, const double *ref, long nref, double *lag, double *q)
{
    return xcorr_peak(x, nx, ref, nref, lag, q);
}

int cal_seg_spectrum(const double *x, long nx, int n_seg, double *out) { return seg_spectrum(x, nx, n_seg, out); }
