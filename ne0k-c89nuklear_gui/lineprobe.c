/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* lineprobe.c -- the comb of engine/lineprobe.py in C89; see lineprobe.h.  The sweep is linesweep.c. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "lineprobe.h"
#include "lpmath.h"

#define PI 3.14159265358979323846
#define CREST_OVERSAMPLE 16

/* ---- shared numerics, lpmath.h ---- */
static int dcmp(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

double lpm_median(const double *x, long n)
{
    double *s, m;
    if (n <= 0) return 0.0;
    s = (double *)malloc(sizeof(double) * (size_t)n);
    if (!s) return 0.0;
    memcpy(s, x, sizeof(double) * (size_t)n);
    qsort(s, (size_t)n, sizeof(double), dcmp);
    m = n % 2 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    free(s);
    return m;
}

double lpm_percentile(const double *x, long n, double q)   /* numpy's default, linear */
{
    double *s, pos, r;
    long i;
    if (n <= 0) return 0.0;
    s = (double *)malloc(sizeof(double) * (size_t)n);
    if (!s) return 0.0;
    memcpy(s, x, sizeof(double) * (size_t)n);
    qsort(s, (size_t)n, sizeof(double), dcmp);
    pos = q / 100.0 * (double)(n - 1);
    i = (long)floor(pos);
    r = i + 1 < n ? s[i] + (pos - i) * (s[i + 1] - s[i]) : s[n - 1];
    free(s);
    return r;
}

/* solve the m x m symmetric positive system A c = b in place by Cholesky; 0 ok, -1 singular */
int lpm_chol_solve(double *A, double *b, int m)
{
    int i, j, k;
    for (j = 0; j < m; j++) {
        double d = A[j * m + j];
        for (k = 0; k < j; k++) d -= A[j * m + k] * A[j * m + k];
        if (d <= 0.0) return -1;
        d = sqrt(d);
        A[j * m + j] = d;
        for (i = j + 1; i < m; i++) {
            double s = A[i * m + j];
            for (k = 0; k < j; k++) s -= A[i * m + k] * A[j * m + k];
            A[i * m + j] = s / d;
        }
    }
    for (i = 0; i < m; i++) {
        double s = b[i];
        for (k = 0; k < i; k++) s -= A[i * m + k] * b[k];
        b[i] = s / A[i * m + i];
    }
    for (i = m - 1; i >= 0; i--) {
        double s = b[i];
        for (k = i + 1; k < m; k++) s -= A[k * m + i] * b[k];
        b[i] = s / A[i * m + i];
    }
    return 0;
}

/* numpy.polyfit(x, y, deg) coefficients, highest power first, into c[deg + 1]; x centred and scaled for conditioning */
int lpm_polyfit(const double *x, const double *y, long n, int deg, double *c)
{
    double A[16], b[4], mx = 0.0, sx = 0.0, p[4];
    long i;
    int j, k, m = deg + 1;
    if (deg < 0 || deg > 3 || n < m) return -1;
    for (i = 0; i < n; i++) mx += x[i];
    mx /= n;
    for (i = 0; i < n; i++) if (fabs(x[i] - mx) > sx) sx = fabs(x[i] - mx);
    if (sx == 0.0) sx = 1.0;
    memset(A, 0, sizeof A); memset(b, 0, sizeof b);
    for (i = 0; i < n; i++) {
        double u = (x[i] - mx) / sx, pw[4];
        pw[0] = 1.0;
        for (j = 1; j < m; j++) pw[j] = pw[j - 1] * u;
        for (j = 0; j < m; j++) { b[j] += pw[j] * y[i]; for (k = 0; k < m; k++) A[j * m + k] += pw[j] * pw[k]; }
    }
    if (lpm_chol_solve(A, b, m) != 0) return -1;
    /* b[j] multiplies ((x - mx) / sx)^j: expand into powers of x */
    memset(p, 0, sizeof p);
    for (j = 0; j < m; j++) {
        double binom = 1.0;
        for (k = 0; k <= j; k++) {          /* ((x - mx)/sx)^j = sum_k C(j,k) x^k (-mx)^(j-k) / sx^j */
            p[k] += b[j] * binom * pow(-mx, j - k) / pow(sx, j);
            binom = binom * (j - k) / (k + 1);
        }
    }
    for (j = 0; j < m; j++) c[j] = p[deg - j];
    return 0;
}

double lpm_polyval(const double *c, int deg, double x)
{
    double v = 0.0;
    int j;
    for (j = 0; j <= deg; j++) v = v * x + c[j];
    return v;
}

double lpm_db(double p) { return 10.0 * log10(p > 1e-300 ? p : 1e-300); }

/* ---- the plan ---- */
static long gcdl(long a, long b) { while (b) { long t = a % b; a = b; b = t; } return a; }

static int gcd_rate(const int *r, int n) { long g = r[0]; int i; for (i = 1; i < n; i++) g = gcdl(g, r[i]); return (int)g; }

int lp_period(const lp_plan *p, int fs)
{
    int i;
    for (i = 0; i < p->nrates; i++) if (p->rates[i] == fs) return p->periods[i];
    return 0;
}

double lp_tone_amplitude(const lp_plan *p, double peak) { return peak / (p->crest * sqrt(p->ntones / 2.0)); }

static double crest_of(const int *k, int K, const double *ph)
{
    int kmax = 0, i, j;
    long n;
    double mx = 0.0;
    for (i = 0; i < K; i++) if (k[i] > kmax) kmax = k[i];
    n = 64 > CREST_OVERSAMPLE * 2 * kmax ? 64 : CREST_OVERSAMPLE * 2 * kmax;
    for (j = 0; j < n; j++) {
        double t = (double)j / n, s = 0.0;
        for (i = 0; i < K; i++) s += cos(2 * PI * t * k[i] + ph[i]);
        if (fabs(s) > mx) mx = fabs(s);
    }
    return mx / sqrt(K / 2.0);
}

/* _polish: clip the waveform at 0.8 of its peak, keep the clipped wave's tone phases, 60 times; the best set seen */
static void polish(const int *k, int K, double *ph)
{
    int kmax = 0, i, it;
    long n, j;
    double *x, *cs, *sn, *best, bc, *cur;
    for (i = 0; i < K; i++) if (k[i] > kmax) kmax = k[i];
    n = 64 > CREST_OVERSAMPLE * 2 * kmax ? 64 : CREST_OVERSAMPLE * 2 * kmax;
    x = (double *)malloc(sizeof(double) * (size_t)n);
    cs = (double *)malloc(sizeof(double) * (size_t)n);
    sn = (double *)malloc(sizeof(double) * (size_t)n);
    best = (double *)malloc(sizeof(double) * (size_t)K);
    cur = (double *)malloc(sizeof(double) * (size_t)K);
    if (!x || !cs || !sn || !best || !cur) { free(x); free(cs); free(sn); free(best); free(cur); return; }
    for (j = 0; j < n; j++) { cs[j] = cos(2 * PI * j / n); sn[j] = sin(2 * PI * j / n); }
    memcpy(best, ph, sizeof(double) * (size_t)K); memcpy(cur, ph, sizeof(double) * (size_t)K);
    bc = crest_of(k, K, ph);
    for (it = 0; it < 60; it++) {
        double mx = 0.0, c, cr;
        for (j = 0; j < n; j++) {              /* irfft of e^{i ph} at the tone bins: (2/n) sum cos(2 pi k j / n + ph) */
            double s = 0.0;
            for (i = 0; i < K; i++) {
                long q = ((long)k[i] * j) % n;
                s += cs[q] * cos(cur[i]) - sn[q] * sin(cur[i]);
            }
            x[j] = 2.0 * s / n;
            if (fabs(x[j]) > mx) mx = fabs(x[j]);
        }
        c = 0.8 * mx;
        for (j = 0; j < n; j++) x[j] = x[j] > c ? c : x[j] < -c ? -c : x[j];
        for (i = 0; i < K; i++) {              /* rfft at the tone bins: sum y e^{-i 2 pi k j / n} */
            double re = 0.0, im = 0.0;
            for (j = 0; j < n; j++) { long q = ((long)k[i] * j) % n; re += x[j] * cs[q]; im -= x[j] * sn[q]; }
            cur[i] = atan2(im, re);
        }
        cr = crest_of(k, K, cur);
        if (cr < bc) { bc = cr; memcpy(best, cur, sizeof(double) * (size_t)K); }
    }
    memcpy(ph, best, sizeof(double) * (size_t)K);
    free(x); free(cs); free(sn); free(best); free(cur);
}

int lp_plan_comb(double lo, double hi, const int *rates, int nrates, double spacing, int window_periods, int omit_every,
                 int harmonic_refs, lp_plan *p, char *err, int errlen)
{
    int g, i, n, kmax, nslots, omit[LP_MAX_SLOTS], refs[8], nref, run;
    double nn;
    char e[400];
    memset(p, 0, sizeof *p);
    e[0] = 0;
    if (nrates < 1 || nrates > LP_MAX_RATES) { sprintf(e, "need 1..%d sample rates", LP_MAX_RATES); goto bad; }
    for (i = 0; i < nrates; i++) if (rates[i] <= 0) { strcpy(e, "need at least one positive sample rate"); goto bad; }
    if (window_periods < 1) { strcpy(e, "window_periods must be >= 1"); goto bad; }
    g = gcd_rate(rates, nrates);
    nn = g / spacing;
    if (spacing <= 0 || fabs(nn - floor(nn + 0.5)) > 1e-9 * (nn > 1.0 ? nn : 1.0)) {
        int k, c = 0;
        long n0 = (long)floor(g / (spacing > 0 ? spacing : 1.0) + 0.5);
        char *q;
        sprintf(e, "spacing %g Hz gives a non-integer period at ", spacing);
        for (i = 0; i < nrates; i++) sprintf(e + strlen(e), "%s%d", i ? ", " : "", rates[i]);
        strcat(e, " Hz (FFT bins would bleed); valid nearby: ");
        q = e + strlen(e);
        if (n0 < 1) n0 = 1;
        for (k = 0; k <= 4 && c < 4; k++) {    /* valid_spacings(rates, near): the closest g / n */
            long cand[2]; int t;
            cand[0] = n0 - k; cand[1] = n0 + k;
            for (t = 0; t < (k ? 2 : 1) && c < 4; t++) if (cand[t] >= 1) { q += sprintf(q, "%s%g", c ? ", " : "", (double)g / cand[t]); c++; }
        }
        strcat(e, " Hz");
        goto bad;
    }
    n = (int)floor(nn + 0.5);
    p->spacing_hz = (double)g / n;
    p->nrates = nrates;
    kmax = 1 << 30;
    for (i = 0; i < nrates; i++) {
        p->rates[i] = rates[i]; p->periods[i] = rates[i] / g * n;
        if (p->periods[i] / 2 - 1 < kmax) kmax = p->periods[i] / 2 - 1;
    }
    p->k_lo = (int)ceil(lo / p->spacing_hz - 1e-9); if (p->k_lo < 1) p->k_lo = 1;
    p->k_hi = (int)floor(hi / p->spacing_hz + 1e-9); if (p->k_hi > kmax) p->k_hi = kmax;
    if (p->k_hi < p->k_lo) {
        int mn = rates[0];
        for (i = 1; i < nrates; i++) if (rates[i] < mn) mn = rates[i];
        sprintf(e, "no %g Hz grid slot in %g-%g Hz (below Nyquist %g Hz); widen the band or use a finer spacing",
                p->spacing_hz, lo, hi, mn / 2.0);
        goto bad;
    }
    nslots = p->k_hi - p->k_lo + 1;
    if (nslots > LP_MAX_SLOTS) { sprintf(e, "%d grid slots in the band, at most %d: use a coarser spacing", nslots, LP_MAX_SLOTS); goto bad; }
    memset(omit, 0, sizeof omit);            /* omit[k - k_lo] */
    nref = harmonic_refs < 0 ? 0 : harmonic_refs > 8 ? 8 : harmonic_refs;
    if (nref > nslots) nref = nslots;
    for (i = 0; i < nref; i++) refs[i] = p->k_lo + i;
    for (i = 0; i < nref; i++) {
        int h, r = refs[i];
        for (h = 2; h <= 3; h++) {
            int j, isref = 0, k = h * r;
            for (j = 0; j < nref; j++) if (refs[j] == k) isref = 1;
            if (k >= p->k_lo && k <= p->k_hi && !isref) omit[k - p->k_lo] = 1;
        }
    }
    if (omit_every > 1 && nslots > 2) {
        run = 0;
        for (i = 1; i < nslots - 1; i++) {     /* keep the band edges as tones */
            int k = p->k_lo + i, j, isref = 0;
            for (j = 0; j < nref; j++) if (refs[j] == k) isref = 1;
            if (omit[i]) run = 0;
            else if (run >= omit_every - 1 && !isref) { omit[i] = 1; run = 0; }
            else run++;
        }
    }
    for (i = 0; i < nslots; i++) {
        if (omit[i]) p->omitted[p->nomit++] = p->k_lo + i;
        else p->tones[p->ntones++] = p->k_lo + i;
    }
    if (!p->ntones) { strcpy(e, "every slot in the band is omitted: no tone left"); goto bad; }
    if (!p->nomit && window_periods < 2) {
        strcpy(e, "no empty bin to measure noise in: widen the band (so a slot can be omitted) or set window_periods >= 2 (bins between the tones)");
        goto bad;
    }
    for (i = 0; i < p->ntones; i++) p->phases[i] = PI * (double)i * i / p->ntones;   /* _newman */
    polish(p->tones, p->ntones, p->phases);
    p->crest = crest_of(p->tones, p->ntones, p->phases);
    p->window_periods = window_periods;
    return 0;
bad:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    return -1;
}

void lp_describe(const lp_plan *p, char *out)
{
    int i;
    out += sprintf(out, "comb %g Hz x %d tones %g-%g Hz, %d empty slots, crest %.1f dB, period ", p->spacing_hz, p->ntones,
                   p->k_lo * p->spacing_hz, p->k_hi * p->spacing_hz, p->nomit, 20.0 * log10(p->crest));
    for (i = 0; i < p->nrates; i++) out += sprintf(out, "%s%d @ %d", i ? ", " : "", p->periods[i], p->rates[i]);
    sprintf(out, ", window %d period(s)", p->window_periods);
}

int lp_plan_rows(const lp_plan *p, char *out, int cap)
{
    char d[600];
    int len = 0, i;
    lp_describe(p, d);
    len += sprintf(out + len, "lp.plan=%s\nlp.tones_hz=", d);
    for (i = 0; i < p->ntones && len < cap - 32; i++) len += sprintf(out + len, "%s%g", i ? "," : "", p->tones[i] * p->spacing_hz);
    len += sprintf(out + len, "\nlp.empty_hz=");
    for (i = 0; i < p->nomit && len < cap - 32; i++) len += sprintf(out + len, "%s%g", i ? "," : "", p->omitted[i] * p->spacing_hz);
    len += sprintf(out + len, "\n");
    return len;
}

void lp_synth(const lp_plan *p, int fs, long n_periods, double peak, double *x)
{
    int P = lp_period(p, fs), i;
    long N = n_periods * P, j;
    double a = lp_tone_amplitude(p, peak);
    for (j = 0; j < N; j++) x[j] = 0.0;
    if (!P) return;
    for (i = 0; i < p->ntones; i++)            /* k * n mod P: periodic to the last bit */
        for (j = 0; j < N; j++) x[j] += a * cos(2 * PI * (double)(((long)p->tones[i] * j) % P) / P + p->phases[i]);
}

int lp_steady_span(const lp_plan *p, const double *x, long n, int fs, double trim_s, long *a, long *b, char *err, int errlen)
{
    long L = (long)p->window_periods * lp_period(p, fs), W, w, i, best = 0, run_start = -1, bs = 0, be = 0, trim;
    double *e, *nrm, *rho, thr;
    int *on;
    if (L <= 0) { sprintf(err, "%.*s", errlen - 1, "sample rate not in the comb's rates"); return -1; }
    W = n / L;
    if (W < 3) { char s[120]; sprintf(s, "recording too short: %ld samples, window %ld", n, L); sprintf(err, "%.*s", errlen - 1, s); return -1; }
    e = (double *)malloc(sizeof(double) * (size_t)W);
    nrm = (double *)malloc(sizeof(double) * (size_t)W);
    rho = (double *)malloc(sizeof(double) * (size_t)W);
    on = (int *)calloc((size_t)W + 1, sizeof(int));
    if (!e || !nrm || !rho || !on) { free(e); free(nrm); free(rho); free(on); sprintf(err, "%.*s", errlen - 1, "out of memory"); return -1; }
    for (w = 0; w < W; w++) {
        const double *xw = x + w * L;
        double s2 = 0.0, mu = 0.0, c2 = 0.0;
        for (i = 0; i < L; i++) { s2 += xw[i] * xw[i]; mu += xw[i]; }
        mu /= L;
        for (i = 0; i < L; i++) c2 += (xw[i] - mu) * (xw[i] - mu);
        e[w] = lpm_db(s2 / L);
        nrm[w] = sqrt(c2) + 1e-300;
    }
    for (w = 0; w + 1 < W; w++) {
        const double *x0 = x + w * L, *x1 = x0 + L;
        double m0 = 0.0, m1 = 0.0, s = 0.0;
        for (i = 0; i < L; i++) { m0 += x0[i]; m1 += x1[i]; }
        m0 /= L; m1 /= L;
        for (i = 0; i < L; i++) s += (x1[i] - m1) * (x0[i] - m0);
        rho[w] = s / (nrm[w + 1] * nrm[w]);
    }
    thr = lpm_percentile(e, W, 95.0) - 10.0;
    for (w = 0; w < W; w++) {
        int rep = (w + 1 < W && rho[w] > 0.5) || (w > 0 && rho[w - 1] > 0.5);
        on[w] = e[w] > thr && rep;
    }
    for (w = 0; w <= W; w++) {
        int v = w < W ? on[w] : 0;
        if (v && run_start < 0) run_start = w;
        else if (!v && run_start >= 0) { if (w - run_start > best) { best = w - run_start; bs = run_start; be = w; } run_start = -1; }
    }
    trim = (long)ceil(trim_s * fs / L);
    free(e); free(nrm); free(rho); free(on);
    if (be - trim - (bs + trim) < 3) {
        char s[200];
        sprintf(s, "no steady comb: loudest run is %ld windows of %ld samples (%.2f s)", best, L, (double)best * L / fs);
        sprintf(err, "%.*s", errlen - 1, s);
        return -1;
    }
    *a = (bs + trim) * L; *b = (be - trim) * L;
    return 0;
}

static double dirichlet(double d, long L)
{
    double s = sin(PI * d / L);
    return fabs(s) > 1e-15 ? fabs(sin(PI * d) / (L * s)) : 1.0;
}

/* analyze + report_rows */
int lp_analyze_rows(const lp_plan *p, const double *x, long n, int fs, const char *prefix, char *out, int cap, char *err, int errlen)
{
    int P = lp_period(p, fs), M = p->window_periods, K = p->ntones, E = p->nomit, G = 0, k;
    long L = (long)M * P, W, w, j, lo_b, hi_b, b;
    int *tb = 0, *eb = 0, *gb = 0;
    double *ct = 0, *st = 0, *Are = 0, *Aim = 0, *Cre = 0, *Cim = 0, *R = 0, *Xe = 0, *Re_ = 0, *Rg = 0, *tau = 0;
    double *tone_pow = 0, *spread = 0, *snr = 0, *wk = 0, *fk = 0, *dd = 0, *trend = 0, *Bm = 0, *AtA = 0, *rhs = 0;
    double eps, ref, top, timing_fraction, tot, resid, *empty_pow = 0, *gap_pow = 0, *raw_pow = 0;
    double floor_dbc = 0.0, jit, drift, tmin, tmax, *both = 0, *snr_db = 0, *tone_db = 0;
    int len = 0, rc = -1, have_floor;
    char d[600];
    if (!P) { sprintf(err, "%.*s", errlen - 1, "sample rate not in the comb's rates"); return -1; }
    W = n / L;
    if (W < 3) { char s[160]; sprintf(s, "need at least 3 windows of %ld samples, got %ld samples", L, n); sprintf(err, "%.*s", errlen - 1, s); return -1; }
    lo_b = (long)p->k_lo * M; hi_b = (long)p->k_hi * M;
    for (b = lo_b; b <= hi_b; b++) if (b % M) G++;
    tb = (int *)malloc(sizeof(int) * (size_t)(K + 1)); eb = (int *)malloc(sizeof(int) * (size_t)(E + 1));
    gb = (int *)malloc(sizeof(int) * (size_t)(G + 1));
    ct = (double *)malloc(sizeof(double) * (size_t)L); st = (double *)malloc(sizeof(double) * (size_t)L);
    Are = (double *)malloc(sizeof(double) * (size_t)(W * K)); Aim = (double *)malloc(sizeof(double) * (size_t)(W * K));
    Cre = (double *)malloc(sizeof(double) * (size_t)(W * K)); Cim = (double *)malloc(sizeof(double) * (size_t)(W * K));
    R = (double *)malloc(sizeof(double) * (size_t)L);
    Xe = (double *)calloc((size_t)(E + 1), sizeof(double)); Re_ = (double *)calloc((size_t)(E + 1), sizeof(double));
    Rg = (double *)calloc((size_t)(G + 1), sizeof(double));
    tau = (double *)malloc(sizeof(double) * (size_t)W); trend = (double *)calloc((size_t)W, sizeof(double));
    tone_pow = (double *)malloc(sizeof(double) * (size_t)K); spread = (double *)malloc(sizeof(double) * (size_t)K);
    snr = (double *)malloc(sizeof(double) * (size_t)K); wk = (double *)malloc(sizeof(double) * (size_t)K);
    fk = (double *)malloc(sizeof(double) * (size_t)K); dd = (double *)malloc(sizeof(double) * (size_t)(W * K));
    Bm = (double *)malloc(sizeof(double) * (size_t)(L * 2 * K)); AtA = (double *)malloc(sizeof(double) * (size_t)(4 * K * K));
    rhs = (double *)malloc(sizeof(double) * (size_t)(2 * K));
    empty_pow = (double *)calloc((size_t)(E + 1), sizeof(double)); gap_pow = (double *)calloc((size_t)(G + 1), sizeof(double));
    raw_pow = (double *)calloc((size_t)(E + 1), sizeof(double)); both = (double *)malloc(sizeof(double) * (size_t)(E + G + 1));
    snr_db = (double *)malloc(sizeof(double) * (size_t)K); tone_db = (double *)malloc(sizeof(double) * (size_t)K);
    if (!tb || !eb || !gb || !ct || !st || !Are || !Aim || !Cre || !Cim || !R || !Xe || !Re_ || !Rg || !tau || !trend ||
        !tone_pow || !spread || !snr || !wk || !fk || !dd || !Bm || !AtA || !rhs || !empty_pow || !gap_pow || !raw_pow || !both ||
        !snr_db || !tone_db) { sprintf(err, "%.*s", errlen - 1, "out of memory"); goto done; }
    for (k = 0; k < K; k++) { tb[k] = p->tones[k] * M; fk[k] = p->tones[k] * p->spacing_hz; }
    for (k = 0; k < E; k++) eb[k] = p->omitted[k] * M;
    G = 0;
    for (b = lo_b; b <= hi_b; b++) if (b % M) gb[G++] = (int)b;
    for (j = 0; j < L; j++) { ct[j] = cos(2 * PI * j / L); st[j] = sin(2 * PI * j / L); }
    /* raw tone phasors per window, X = rfft * 2 / L at the tone bins; the empty bins' raw power */
    for (w = 0; w < W; w++) {
        const double *xw = x + w * L;
        for (k = 0; k < K; k++) {
            double re = 0.0, im = 0.0;
            for (j = 0; j < L; j++) { long q = ((long)tb[k] * j) % L; re += xw[j] * ct[q]; im -= xw[j] * st[q]; }
            Are[w * K + k] = re * 2.0 / L; Aim[w * K + k] = im * 2.0 / L;
        }
        for (k = 0; k < E; k++) {
            double re = 0.0, im = 0.0;
            for (j = 0; j < L; j++) { long q = ((long)eb[k] * j) % L; re += xw[j] * ct[q]; im -= xw[j] * st[q]; }
            re *= 2.0 / L; im *= 2.0 / L;
            raw_pow[k] += (re * re + im * im) / W;
        }
    }
    /* clock offset: tone k advances 2 pi k M eps per window */
    {
        double num = 0.0, den = 0.0;
        for (k = 0; k < K; k++) {
            double ir = 0.0, ii = 0.0, th, wg, kf = p->tones[k];
            for (w = 1; w < W; w++) {
                double ar = Are[w * K + k], ai = Aim[w * K + k], br = Are[(w - 1) * K + k], bi = Aim[(w - 1) * K + k];
                ir += ar * br + ai * bi; ii += ai * br - ar * bi;
            }
            th = atan2(ii, ir); wg = sqrt(ir * ir + ii * ii);
            num += wg * kf * th; den += wg * kf * kf;
        }
        eps = num / (2 * PI * M * den + 1e-300);
    }
    /* per-window least-squares fit at the corrected frequencies, absolute time; residual spectrum at the empty and gap bins */
    for (w = 0; w < W; w++) {
        const double *xw = x + w * L;
        int m2 = 2 * K, r, c;
        for (j = 0; j < L; j++) {
            double t = (double)(w * L + j) / fs;
            for (k = 0; k < K; k++) {
                double arg = 2 * PI * t * (fk[k] * (1.0 + eps));
                Bm[j * m2 + k] = cos(arg); Bm[j * m2 + K + k] = -sin(arg);
            }
        }
        for (r = 0; r < m2; r++) {
            double s = 0.0;
            for (j = 0; j < L; j++) s += Bm[j * m2 + r] * xw[j];
            rhs[r] = s;
            for (c = 0; c <= r; c++) {
                double q = 0.0;
                for (j = 0; j < L; j++) q += Bm[j * m2 + r] * Bm[j * m2 + c];
                AtA[r * m2 + c] = AtA[c * m2 + r] = q;
            }
        }
        if (lpm_chol_solve(AtA, rhs, m2) != 0) { sprintf(err, "%.*s", errlen - 1, "the tone fit is singular"); goto done; }
        for (k = 0; k < K; k++) { Cre[w * K + k] = rhs[k]; Cim[w * K + k] = rhs[K + k]; }
        for (j = 0; j < L; j++) {
            double s = 0.0;
            for (r = 0; r < m2; r++) s += Bm[j * m2 + r] * rhs[r];
            R[j] = xw[j] - s;
        }
        for (k = 0; k < E; k++) {
            double re = 0.0, im = 0.0;
            for (j = 0; j < L; j++) { long q = ((long)eb[k] * j) % L; re += R[j] * ct[q]; im -= R[j] * st[q]; }
            re *= 2.0 / L; im *= 2.0 / L;
            empty_pow[k] += (re * re + im * im) / W;
        }
        for (k = 0; k < G; k++) {
            double re = 0.0, im = 0.0;
            for (j = 0; j < L; j++) { long q = ((long)gb[k] * j) % L; re += R[j] * ct[q]; im -= R[j] * st[q]; }
            re *= 2.0 / L; im *= 2.0 / L;
            gap_pow[k] += (re * re + im * im) / W;
        }
    }
    /* tone power, SNR from the spread between windows */
    ref = 0.0;
    for (k = 0; k < K; k++) {
        double mr = 0.0, mi = 0.0, vr = 0.0, vi = 0.0;
        for (w = 0; w < W; w++) { mr += Cre[w * K + k]; mi += Cim[w * K + k]; }
        mr /= W; mi /= W;
        for (w = 0; w < W; w++) { vr += (Cre[w * K + k] - mr) * (Cre[w * K + k] - mr); vi += (Cim[w * K + k] - mi) * (Cim[w * K + k] - mi); }
        spread[k] = (vr + vi) / (W - 1);
        tone_pow[k] = mr * mr + mi * mi;
        ref += tone_pow[k] / K;
        snr[k] = tone_pow[k] / (spread[k] > 1e-300 ? spread[k] : 1e-300);
        wk[k] = snr[k];
        for (w = 0; w < W; w++) {              /* d = angle(C conj(Cm)) */
            double cr = Cre[w * K + k], ci = Cim[w * K + k];
            dd[w * K + k] = atan2(ci * mr - cr * mi, cr * mr + ci * mi);
        }
        Are[k] = mr; Aim[k] = mi;               /* reuse: Cm */
    }
    for (w = 0; w < W; w++) {
        double s = 0.0, q = 0.0;
        for (k = 0; k < K; k++) { s += dd[w * K + k] * wk[k] * fk[k]; q += wk[k] * fk[k] * fk[k]; }
        tau[w] = s / (2 * PI * q + 1e-300);
    }
    if (W >= 4) {                               /* a drifting clock: a smooth curve in tau, reported apart */
        double *iw = (double *)malloc(sizeof(double) * (size_t)W), c[3];
        if (!iw) { sprintf(err, "%.*s", errlen - 1, "out of memory"); goto done; }
        for (w = 0; w < W; w++) iw[w] = w;
        if (lpm_polyfit(iw, tau, W, 2, c) == 0)
            for (w = 0; w < W; w++) trend[w] = lpm_polyval(c, 2, (double)w);
        free(iw);
        for (w = 0; w < W; w++) {
            tau[w] -= trend[w];
            for (k = 0; k < K; k++) {
                double v = dd[w * K + k] - 2 * PI * trend[w] * fk[k];
                dd[w * K + k] = atan2(sin(v), cos(v));
            }
        }
    }
    tot = 0.0; resid = 0.0;
    for (w = 0; w < W; w++)
        for (k = 0; k < K; k++) {
            double v = dd[w * K + k], m = 2 * PI * tau[w] * fk[k];
            tot += wk[k] * v * v; resid += wk[k] * (v - m) * (v - m);
        }
    timing_fraction = tot > 0 ? 1.0 - resid / tot : 0.0;
    /* the empty bins' coherent leakage bound from the clock offset */
    for (k = 0; k < E; k++) {
        double s = 0.0;
        int t;
        for (t = 0; t < K; t++) s += sqrt(tone_pow[t]) * dirichlet(eb[k] - tb[t] * (1.0 + eps), L);
        Xe[k] = s * s;
    }
    for (k = 0; k < E; k++) both[k] = empty_pow[k];
    for (k = 0; k < G; k++) both[E + k] = gap_pow[k];
    have_floor = E + G > 0;
    if (have_floor) floor_dbc = lpm_db(lpm_median(both, E + G) / ref);
    {
        double m = 0.0, v = 0.0;
        for (w = 0; w < W; w++) m += tau[w];
        m /= W;
        for (w = 0; w < W; w++) v += (tau[w] - m) * (tau[w] - m);
        jit = sqrt(v / W) * 1e6;
        tmin = tmax = trend[0];
        for (w = 1; w < W; w++) { if (trend[w] < tmin) tmin = trend[w]; if (trend[w] > tmax) tmax = trend[w]; }
        drift = (tmax - tmin) * 1e6;
    }
    /* report_rows */
    for (k = 0; k < K; k++) { tone_db[k] = lpm_db(tone_pow[k]); snr_db[k] = lpm_db(snr[k]); }
    top = tone_db[0];
    for (k = 1; k < K; k++) if (tone_db[k] > top) top = tone_db[k];
    lp_describe(p, d);
    len += sprintf(out + len, "%s.plan=%s\n", prefix, d);
    len += sprintf(out + len, "%s.windows=%ld x %ld samples (%g Hz bins)\n", prefix, W, L, (double)fs / L);
    len += sprintf(out + len, "%s.clock_ppm=%.2f\n%s.timing_jitter_us=%.2f\n%s.timing_fraction=%.2f\n%s.timing_drift_us=%.1f\n",
                   prefix, eps * 1e6, prefix, jit, prefix, timing_fraction, prefix, drift);
    if (have_floor) len += sprintf(out + len, "%s.floor_dbc=%.1f\n", prefix, floor_dbc);
    else len += sprintf(out + len, "%s.floor_dbc=-\n", prefix);
    len += sprintf(out + len, "%s.tone_level_dbfs_max=%.1f\n%s.snr_db_median=%.1f\n", prefix, top - 3.01, prefix, lpm_median(snr_db, K));
    if (E) {
        double *ed = (double *)malloc(sizeof(double) * (size_t)E);
        if (ed) {
            for (k = 0; k < E; k++) ed[k] = lpm_db(empty_pow[k] / ref);
            len += sprintf(out + len, "%s.empty_dbc_median=%.1f\n", prefix, lpm_median(ed, E));
            free(ed);
        }
    }
    for (k = 0; k < K && len < cap - 200; k++) {
        double gs = 0.0, ph = atan2(Aim[k], Are[k]) * 180.0 / PI;
        int gn = 0, t;
        for (t = 0; t < G; t++) {
            double gh = (double)gb[t] * fs / L;
            if (gh > fk[k] && gh < fk[k] + p->spacing_hz) { gs += lpm_db(gap_pow[t] / ref); gn++; }
        }
        len += sprintf(out + len, "%s.tone.%g=rel=%.1f snr=%.1f ph=%.0f", prefix, fk[k], tone_db[k] - top, snr_db[k], ph);
        if (gn) len += sprintf(out + len, " gap=%.1f", gs / gn);
        len += sprintf(out + len, "\n");
    }
    for (k = 0; k < E && len < cap - 120; k++)
        len += sprintf(out + len, "%s.empty.%g=dbc=%.1f raw=%.1f\n", prefix, p->omitted[k] * p->spacing_hz,
                       lpm_db(empty_pow[k] / ref), lpm_db(raw_pow[k] / ref));
    (void)Xe; (void)Re_; (void)Rg;
    rc = len;
done:
    free(tb); free(eb); free(gb); free(ct); free(st); free(Are); free(Aim); free(Cre); free(Cim); free(R); free(Xe); free(Re_);
    free(Rg); free(tau); free(trend); free(tone_pow); free(spread); free(snr); free(wk); free(fk); free(dd); free(Bm); free(AtA);
    free(rhs); free(empty_pow); free(gap_pow); free(raw_pow); free(both); free(snr_db); free(tone_db);
    return rc < 0 ? -1 : 0;
}
