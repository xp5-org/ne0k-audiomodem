/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* linesweep.c -- engine/linesweep.py in C89, line probe stages 0-2 and the classifier; see lineprobe.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "lineprobe.h"
#include "lpmath.h"
#include "fftc.h"

#define PI 3.14159265358979323846
#define GRID_HZ 150.0
#define BLOCK_HZ 300.0
#define SETTLE_S 0.08
#define TAIL_S 0.02
#define FADE_S 0.01
#define ZERO_RUN_MIN 16
#define MAXT 4                          /* fundamentals + extras in one fit */

static const char *KIND[] = { "wake", "chirp_up", "quiet", "tone", "level", "pair", "far", "chirp_down" };
const char *ls_kind_name(int kind) { return kind >= 0 && kind < 8 ? KIND[kind] : "?"; }

static double pyround(double x)          /* Python's round(): halves to even */
{
    double f = floor(x), d = x - f;
    if (d > 0.5) return f + 1.0;
    if (d < 0.5) return f;
    return fmod(f, 2.0) == 0.0 ? f : f + 1.0;
}
static double q300(double t) { return pyround(t * BLOCK_HZ) / BLOCK_HZ; }
static double grid(double f) { double k = pyround(f / GRID_HZ); return (k < 1 ? 1 : k) * GRID_HZ; }

static void add(ls_seq *s, double *t, int kind, double dur, int nt, const double *f, const double *a, const char *label)
{
    ls_segment *g = &s->seg[s->nseg++];
    int i;
    dur = q300(dur);
    g->kind = kind; g->start_s = *t; g->dur_s = dur; g->ntones = nt;
    for (i = 0; i < nt; i++) { g->f[i] = f[i]; g->amp[i] = a[i]; }
    sprintf(g->label, "%.47s", label);
    *t += dur;
}

int ls_plan_sweep(double lo, double hi, double peak, int n_tones, ls_seq *s, char *err, int errlen)
{
    double nyq = 0.5 * 44100, f_lo, f_hi, sweep[64], picks[3], d = 2 * GRID_HZ, t = 0.0, f[2], a[2], ls, le;
    int ns = 0, i, j;
    char lab[48];
    memset(s, 0, sizeof *s);
    f[0] = f[1] = a[0] = a[1] = 0.0;
    hi = hi < nyq - 2 * GRID_HZ ? hi : nyq - 2 * GRID_HZ;
    lo = lo > GRID_HZ ? lo : GRID_HZ;
    if (hi - lo < 4 * GRID_HZ) { char e[120]; sprintf(e, "band %g-%g Hz too narrow for a sweep (need %g Hz)", lo, hi, 4 * GRID_HZ); sprintf(err, "%.*s", errlen - 1, e); return -1; }
    if (!(peak >= 0.01 && peak <= 1.0) || n_tones < 3) { sprintf(err, "%.*s", errlen - 1, "peak 0.01..1, n_tones >= 3"); return -1; }
    if (n_tones > 40) n_tones = 40;
    f_lo = grid(ceil(lo / GRID_HZ) * GRID_HZ); f_hi = grid(floor(hi / GRID_HZ) * GRID_HZ);
    ls = log10(f_lo); le = log10(f_hi);
    for (i = 0; i < n_tones; i++) {           /* np.geomspace, endpoints exact; sorted set of grid slots in the band */
        double v = i == 0 ? f_lo : i == n_tones - 1 ? f_hi : pow(10.0, ls + i * ((le - ls) / (n_tones - 1)));
        double g = grid(v);
        int dup = 0;
        for (j = 0; j < ns; j++) if (sweep[j] == g) dup = 1;
        if (!dup && g >= f_lo && g <= f_hi) {
            for (j = ns++; j > 0 && sweep[j - 1] > g; j--) sweep[j] = sweep[j - 1];
            sweep[j] = g;
        }
    }
    picks[0] = sweep[0]; picks[1] = sweep[ns / 2]; picks[2] = sweep[ns - 1];
    add(s, &t, LS_WAKE, 0.6, 0, f, a, "wake the BT stream / AGC");
    add(s, &t, LS_CHIRP_UP, 0.3, 0, f, a, "sync");
    add(s, &t, LS_QUIET, 0.6, 0, f, a, "floor");
    for (i = 0; i < ns; i++) { f[0] = sweep[i]; a[0] = peak / 2; sprintf(lab, "%g", sweep[i]); add(s, &t, LS_TONE, 0.4, 1, f, a, lab); }
    for (i = 0; i < 3; i++) {
        static const double gs[3] = { 0.25, 0.5, 1.0 };
        for (j = 0; j < 3; j++) {
            f[0] = picks[i]; a[0] = peak * gs[j];
            sprintf(lab, "%g@%+.0fdB", picks[i], 20 * log10(gs[j]));
            add(s, &t, LS_LEVEL, 0.4, 1, f, a, lab);
        }
    }
    for (i = 0; i < 3; i++) {
        static const double gp[2] = { 0.25, 1.0 };
        double f1 = picks[i] != picks[2] ? (picks[i] - GRID_HZ > f_lo + d ? picks[i] - GRID_HZ : f_lo + d) : f_hi - d - GRID_HZ;
        f1 = grid(f1);
        for (j = 0; j < 2; j++) {
            f[0] = f1; f[1] = f1 + d; a[0] = a[1] = peak * gp[j] / 2;
            sprintf(lab, "%g+%g@%+.0fdB", f1, f1 + d, 20 * log10(gp[j]));
            add(s, &t, LS_PAIR, 0.4, 2, f, a, lab);
        }
    }
    f[0] = sweep[0]; f[1] = sweep[ns - 1]; a[0] = a[1] = peak / 2;
    sprintf(lab, "%g+%g", sweep[0], sweep[ns - 1]);
    add(s, &t, LS_FAR, 2.0, 2, f, a, lab);
    add(s, &t, LS_CHIRP_DOWN, 0.3, 0, f, a, "sync");
    s->lo = lo; s->hi = hi; s->peak = peak; s->chirp_lo = f_lo; s->chirp_hi = f_hi;
    return 0;
}

double ls_dur_s(const ls_seq *s) { return s->seg[s->nseg - 1].start_s + s->seg[s->nseg - 1].dur_s; }

static int count_kind(const ls_seq *s, int k) { int i, n = 0; for (i = 0; i < s->nseg; i++) n += s->seg[i].kind == k; return n; }

void ls_describe(const ls_seq *s, char *out)
{
    sprintf(out, "sweep %g-%g Hz peak %g: %d tones, %d level steps, %d close pairs, %d far pair, %.2f s", s->lo, s->hi, s->peak,
            count_kind(s, LS_TONE), count_kind(s, LS_LEVEL), count_kind(s, LS_PAIR), count_kind(s, LS_FAR), ls_dur_s(s));
}

int ls_plan_rows(const ls_seq *s, char *out, int cap)
{
    char d[300];
    int len, i;
    ls_describe(s, d);
    len = sprintf(out, "ls.plan=%s\n", d);
    for (i = 0; i < s->nseg && len < cap - 120; i++)
        len += sprintf(out + len, "ls.seg.%d=%s %.3f+%.3fs %s\n", i, KIND[s->seg[i].kind], s->seg[i].start_s, s->seg[i].dur_s, s->seg[i].label);
    return len;
}

long ls_len(const ls_seq *s, int fs) { return (long)pyround(ls_dur_s(s) * fs); }

/* _chirp: n samples, a raised-cosine taper over 5 % at each end */
static void chirp(int fs, double dur, double f0, double f1, double amp, double *y, long *n_out)
{
    long n = (long)pyround(dur * fs), r, i;
    r = (long)(0.05 * n); if (r < 1) r = 1;
    for (i = 0; i < n; i++) {
        double t = (double)i / fs;
        y[i] = amp * cos(2 * PI * (f0 * t + 0.5 * (f1 - f0) / dur * t * t));
    }
    for (i = 0; i < r; i++) {
        double w = 0.5 - 0.5 * cos(PI * i / r);
        y[i] *= w; y[n - 1 - i] *= w;
    }
    *n_out = n;
}

static unsigned long rs = 1234UL;
static double gauss(void)                 /* the wake noise only wakes the path: this file's own generator */
{
    double u, v;
    rs = rs * 1103515245UL + 12345UL; u = ((rs >> 8) & 0xFFFFFF) / 16777216.0 + 1e-12;
    rs = rs * 1103515245UL + 12345UL; v = ((rs >> 8) & 0xFFFFFF) / 16777216.0;
    return sqrt(-2.0 * log(u)) * cos(2 * PI * v);
}

void ls_synth(const ls_seq *s, int fs, double *x)
{
    long N = ls_len(s, fs), fade = (long)(FADE_S * fs), i;
    int k;
    double *ramp = (double *)malloc(sizeof(double) * (size_t)(fade + 1));
    for (i = 0; i < N; i++) x[i] = 0.0;
    if (!ramp) return;
    for (i = 0; i < fade; i++) ramp[i] = 0.5 - 0.5 * cos(PI * i / fade);
    rs = 1234UL;
    for (k = 0; k < s->nseg; k++) {
        const ls_segment *g = &s->seg[k];
        long a = (long)pyround(g->start_s * fs), n = (long)pyround(g->dur_s * fs), m = n;
        double *y;
        if (g->kind == LS_QUIET) continue;
        y = (double *)calloc((size_t)n + 1, sizeof(double));
        if (!y) break;
        if (g->kind == LS_CHIRP_UP) chirp(fs, g->dur_s, s->chirp_lo, s->chirp_hi, 0.7 * s->peak, y, &m);
        else if (g->kind == LS_CHIRP_DOWN) chirp(fs, g->dur_s, s->chirp_hi, s->chirp_lo, 0.7 * s->peak, y, &m);
        else if (g->kind == LS_WAKE) {
            fftc_any f;
            double *re = (double *)malloc(sizeof(double) * (size_t)n), *im = (double *)malloc(sizeof(double) * (size_t)n), mx = 0.0;
            if (re && im && fftc_any_init(&f, n) == 0) {
                for (i = 0; i < n; i++) y[i] = gauss();
                fftc_any_run(&f, y, 0, re, im);
                for (i = 0; i < n; i++) {         /* keep the chirp band, both halves of the spectrum */
                    long b = i <= n / 2 ? i : n - i;
                    double fr = (double)b * fs / n;
                    if (fr < s->chirp_lo || fr > s->chirp_hi) re[i] = im[i] = 0.0;
                }
                for (i = 0; i < n; i++) im[i] = -im[i];           /* inverse by the conjugate trick */
                fftc_any_run(&f, re, im, y, re);
                for (i = 0; i < n; i++) { y[i] /= n; if (fabs(y[i]) > mx) mx = fabs(y[i]); }
                for (i = 0; i < n; i++) y[i] *= 0.1 * s->peak / (mx + 1e-12);
                fftc_any_free(&f);
            }
            free(re); free(im);
        } else {
            int t;
            for (i = 0; i < n; i++) {
                double tt = (double)(a + i) / fs, v = 0.0;
                for (t = 0; t < g->ntones; t++) v += g->amp[t] * cos(2 * PI * g->f[t] * tt);
                y[i] = v;
            }
        }
        for (i = 0; i < fade && i < n; i++) { y[i] *= ramp[i]; y[n - 1 - i] *= ramp[i]; }
        for (i = 0; i < n && a + i < N; i++) x[a + i] = y[i];
        (void)m;
        free(y);
    }
    free(ramp);
}

/* ---- RX: sync ---- */
static int xcorr_peak(const double *x, long nx, const double *ref, long nr, double *pos, double *q)
{
    long n = 1, i, nc = nx - nr + 1, im = 0;
    double *ar, *ai, *br, *bi, *c, y0, y1, y2, den, frac = 0.0;
    if (nc < 3) return -1;
    while (n < nx + nr) n <<= 1;
    ar = (double *)calloc((size_t)n, sizeof(double)); ai = (double *)calloc((size_t)n, sizeof(double));
    br = (double *)calloc((size_t)n, sizeof(double)); bi = (double *)calloc((size_t)n, sizeof(double));
    c = (double *)malloc(sizeof(double) * (size_t)nc);
    if (!ar || !ai || !br || !bi || !c) { free(ar); free(ai); free(br); free(bi); free(c); return -1; }
    memcpy(ar, x, sizeof(double) * (size_t)nx); memcpy(br, ref, sizeof(double) * (size_t)nr);
    fftc_pow2(ar, ai, n, 0); fftc_pow2(br, bi, n, 0);
    for (i = 0; i < n; i++) {                  /* X conj(R) */
        double re = ar[i] * br[i] + ai[i] * bi[i], imv = ai[i] * br[i] - ar[i] * bi[i];
        ar[i] = re; ai[i] = imv;
    }
    fftc_pow2(ar, ai, n, 1);
    for (i = 0; i < nc; i++) { c[i] = fabs(ar[i] / n); if (c[i] > c[im]) im = i; }
    if (im > 0 && im < nc - 1) {
        y0 = c[im - 1]; y1 = c[im]; y2 = c[im + 1];
        den = y0 - 2 * y1 + y2;
        frac = den != 0.0 ? 0.5 * (y0 - y2) / den : 0.0;
    }
    *pos = im + frac;
    *q = c[im] / (lpm_median(c, nc) + 1e-30);
    free(ar); free(ai); free(br); free(bi); free(c);
    return 0;
}

static const ls_segment *first_kind(const ls_seq *s, int k) { int i; for (i = 0; i < s->nseg; i++) if (s->seg[i].kind == k) return &s->seg[i]; return 0; }

static int locate(const ls_seq *s, const double *x, long n, int fs, double *t0, double *r_out, char *err)
{
    const ls_segment *up = first_kind(s, LS_CHIRP_UP), *dn = first_kind(s, LS_CHIRP_DOWN);
    double lo = s->chirp_lo, hi = s->chirp_hi, nominal = (dn->start_s - up->start_s) * fs, r = 1.0, iu = 0, idn = 0, qu, qd;
    int it;
    for (it = 0; it < 3; it++) {
        long nu = (long)pyround(up->dur_s * r * fs) + 2, nd = (long)pyround(dn->dur_s * r * fs) + 2, mu, md;
        double *ru = (double *)malloc(sizeof(double) * (size_t)nu), *rd = (double *)malloc(sizeof(double) * (size_t)nd), r_new;
        int done;
        if (!ru || !rd) { free(ru); free(rd); strcpy(err, "out of memory"); return -1; }
        chirp(fs, up->dur_s * r, lo / r, hi / r, 1.0, ru, &mu);
        chirp(fs, dn->dur_s * r, hi / r, lo / r, 1.0, rd, &md);
        if (xcorr_peak(x, n, ru, mu, &iu, &qu) != 0 || xcorr_peak(x, n, rd, md, &idn, &qd) != 0) {
            free(ru); free(rd); strcpy(err, "recording too short for the sync chirps"); return -1;
        }
        free(ru); free(rd);
        if ((qu < qd ? qu : qd) < 8) {
            sprintf(err, "sync chirps not found (peak/median %.1f, %.1f): same args on both hosts? SEND inside the LISTEN window?", qu, qd);
            return -1;
        }
        r_new = (idn - iu) / nominal;
        if (!(r_new > 0.99 && r_new < 1.01)) { sprintf(err, "sync chirps %.0f samples apart, expected %.0f: wrong pairing", idn - iu, nominal); return -1; }
        done = fabs(r_new - r) < 1e-7;
        r = r_new;
        if (done) break;
    }
    *t0 = iu - up->start_s * fs * r; *r_out = r;
    return 0;
}

/* ---- RX: tone measurement ---- */
typedef struct {
    int    kind, nt;
    char   label[48];
    double f[2], tx_amp[2], ppm[2], pm_rms[2], am_rms[2], gain_db[2], level_dbfs[2];
    int    has_h2, has_h3, has_thd, has_imd;
    double h2, h3, thd, imd3, snr_db, skirt, rise;
    int    has_skirt, has_rise;
    long   *dip_at; int ndip, dropout_blocks, digital_dips;
    double dropout_ms;
    double *pm0, *pm1; long npm;          /* far pair: the detrended phase series */
    double pm_corr, pm_ratio, pm_want;    /* far pair: their correlation, std ratio, and the ratio pure timing gives */
    int    npk; double pk_f[10], pk_db[10];
} meas;

static void psd(const double *x, long n, int fs, long nper, double **fr_out, double **P_out, long *nb_out)
{
    long nb, i, k, nseg = 0;
    double *win, *P, *fr, *re, *im, *seg, sw2 = 0.0;
    fftc_any f;
    if (nper > n) nper = n;
    nb = nper / 2 + 1;
    win = (double *)malloc(sizeof(double) * (size_t)nper); P = (double *)calloc((size_t)nb, sizeof(double));
    fr = (double *)malloc(sizeof(double) * (size_t)nb); re = (double *)malloc(sizeof(double) * (size_t)nper);
    im = (double *)malloc(sizeof(double) * (size_t)nper); seg = (double *)malloc(sizeof(double) * (size_t)nper);
    *fr_out = fr; *P_out = P; *nb_out = nb;
    if (!win || !P || !fr || !re || !im || !seg || fftc_any_init(&f, nper) != 0) { free(win); free(re); free(im); free(seg); *nb_out = 0; return; }
    for (i = 0; i < nper; i++) { win[i] = nper > 1 ? 0.5 - 0.5 * cos(2 * PI * i / (nper - 1)) : 1.0; sw2 += win[i] * win[i]; }
    for (k = 0; k + nper <= n; k += nper / 2 > 0 ? nper / 2 : 1) {
        for (i = 0; i < nper; i++) seg[i] = x[k + i] * win[i];
        fftc_any_run(&f, seg, 0, re, im);
        for (i = 0; i < nb; i++) P[i] += re[i] * re[i] + im[i] * im[i];
        nseg++;
        if (nper / 2 == 0) break;
    }
    if (!nseg) {                               /* np.resize: x repeated to nper */
        for (i = 0; i < nper; i++) seg[i] = x[i % n] * win[i];
        fftc_any_run(&f, seg, 0, re, im);
        for (i = 0; i < nb; i++) P[i] += re[i] * re[i] + im[i] * im[i];
        nseg = 1;
    }
    for (i = 0; i < nb; i++) { P[i] = 2.0 * P[i] / nseg / (fs * sw2); fr[i] = (double)i * fs / nper; }
    fftc_any_free(&f);
    free(win); free(re); free(im); free(seg);
}

static double interp(double v, const double *xp, const double *fp, long n)
{
    long i;
    if (v <= xp[0]) return fp[0];
    if (v >= xp[n - 1]) return fp[n - 1];
    for (i = 1; i < n && xp[i] < v; i++) ;
    return fp[i - 1] + (fp[i] - fp[i - 1]) * (v - xp[i - 1]) / (xp[i] - xp[i - 1]);
}

/* least-squares fit of x (starting at absolute sample a0) to sum Re(c_k e^{j w_k t}): coef[2K], residual into res */
static int fit(const double *x, long n, double a0, int fs, const double *f, int K, double *cre, double *cim, double *res)
{
    double A[64], b[8], w[MAXT];
    long i;
    int r, c, m = 2 * K;
    memset(A, 0, sizeof A); memset(b, 0, sizeof b);
    for (r = 0; r < K; r++) w[r] = 2 * PI * f[r] / fs;
    for (i = 0; i < n; i++) {
        double row[8], t = a0 + i;
        for (r = 0; r < K; r++) { row[r] = cos(t * w[r]); row[K + r] = -sin(t * w[r]); }
        for (r = 0; r < m; r++) { b[r] += row[r] * x[i]; for (c = 0; c < m; c++) A[r * m + c] += row[r] * row[c]; }
    }
    if (lpm_chol_solve(A, b, m) != 0) return -1;
    for (r = 0; r < K; r++) { cre[r] = b[r]; cim[r] = b[K + r]; }
    if (res)
        for (i = 0; i < n; i++) {
            double t = a0 + i, s = 0.0;
            for (r = 0; r < K; r++) s += b[r] * cos(t * w[r]) - b[K + r] * sin(t * w[r]);
            res[i] = x[i] - s;
        }
    return 0;
}

static void detrend(double *p, long n)
{
    long i;
    if (n >= 4) {
        double *ix = (double *)malloc(sizeof(double) * (size_t)n), c[3];
        if (!ix) return;
        for (i = 0; i < n; i++) ix[i] = i;
        if (lpm_polyfit(ix, p, n, 2, c) == 0) for (i = 0; i < n; i++) p[i] -= lpm_polyval(c, 2, (double)i);
        free(ix);
    } else {
        double m = 0.0;
        for (i = 0; i < n; i++) m += p[i];
        if (n) m /= n;
        for (i = 0; i < n; i++) p[i] -= m;
    }
}

static int measure(const ls_segment *g, const double *x, long nx, int fs, double t0, double r, double blo, double bhi,
                   const double *qfr, const double *qP, long qn, meas *m)
{
    double a = t0 + (g->start_s + SETTLE_S) * fs * r, b = t0 + (g->start_s + g->dur_s - TAIL_S) * fs * r, mu = 0.0;
    long ia = (long)ceil(a), ib = (long)b, n, W, w, i, B = (long)pyround(fs / BLOCK_HZ), nb;
    int K = g->ntones, k, nf, ne = 0;
    double *y, frx[2], ffine[MAXT], ext[2], cre[MAXT], cim[MAXT], *res, *fr, *P, df, ref, *amp, *ph, *blk, AtA[16], Ab[4];
    double *bas;
    memset(m, 0, sizeof *m);
    m->kind = g->kind; m->nt = K; strcpy(m->label, g->label);
    if (ia < 0) ia = 0;
    if (ib > nx) ib = nx;
    n = ib - ia;
    if (n < 4 * B) return -1;
    y = (double *)malloc(sizeof(double) * (size_t)n); res = (double *)malloc(sizeof(double) * (size_t)n);
    W = n / B;
    amp = (double *)malloc(sizeof(double) * (size_t)(W * K)); ph = (double *)malloc(sizeof(double) * (size_t)(W * K));
    blk = (double *)malloc(sizeof(double) * (size_t)W); bas = (double *)malloc(sizeof(double) * (size_t)(B * 2 * K));
    m->dip_at = (long *)malloc(sizeof(long) * (size_t)(W + 1));
    if (!y || !res || !amp || !ph || !blk || !bas || !m->dip_at) { free(y); free(res); free(amp); free(ph); free(blk); free(bas); return -1; }
    for (i = 0; i < n; i++) mu += x[ia + i];
    mu /= n;
    for (i = 0; i < n; i++) y[i] = x[ia + i] - mu;
    for (k = 0; k < K; k++) { m->f[k] = g->f[k]; m->tx_amp[k] = g->amp[k]; frx[k] = g->f[k] / r; }
    /* _demod: per block, least squares on the local basis, rotated to absolute time */
    {
        int m2 = 2 * K, rr, cc;
        double wv[2];
        for (k = 0; k < K; k++) wv[k] = 2 * PI * frx[k] / fs;
        for (i = 0; i < B; i++) for (k = 0; k < K; k++) { bas[i * m2 + k] = cos(i * wv[k]); bas[i * m2 + K + k] = -sin(i * wv[k]); }
        for (w = 0; w < W; w++) {
            double t0b = (double)ia + (double)w * B;
            memset(AtA, 0, sizeof AtA); memset(Ab, 0, sizeof Ab);
            for (i = 0; i < B; i++)
                for (rr = 0; rr < m2; rr++) {
                    Ab[rr] += bas[i * m2 + rr] * y[w * B + i];
                    for (cc = 0; cc < m2; cc++) AtA[rr * m2 + cc] += bas[i * m2 + rr] * bas[i * m2 + cc];
                }
            lpm_chol_solve(AtA, Ab, m2);
            for (k = 0; k < K; k++) {
                double lr = Ab[k], li = Ab[K + k], c = cos(-wv[k] * t0b), s = sin(-wv[k] * t0b);
                double ar = lr * c - li * s, ai = lr * s + li * c;
                amp[w * K + k] = sqrt(ar * ar + ai * ai); ph[w * K + k] = atan2(ai, ar);
            }
        }
    }
    for (k = 0; k < K; k++) {                  /* np.unwrap along the blocks */
        double corr = 0.0, prev = ph[k];
        for (w = 1; w < W; w++) {
            double cur = ph[w * K + k], dd = cur - prev, dm = fmod(dd + PI, 2 * PI);
            if (dm < 0) dm += 2 * PI;
            dm -= PI;
            if (dm == -PI && dd > 0) dm = PI;
            if (fabs(dd) >= PI) corr += dm - dd;
            prev = cur;
            ph[w * K + k] = cur + corr;
        }
    }
    for (k = 0; k < K; k++) {
        double slope = 0.0, sm = 0.0, s2 = 0.0, me;
        for (w = 0; w < W; w++) blk[w] = ph[w * K + k];
        if (W >= 4) {
            double *ix = (double *)malloc(sizeof(double) * (size_t)W), c[2];
            if (ix) { for (w = 0; w < W; w++) ix[w] = w; if (lpm_polyfit(ix, blk, W, 1, c) == 0) slope = c[0]; free(ix); }
        }
        ffine[k] = frx[k] + slope * fs / (2 * PI * B);
        m->ppm[k] = (ffine[k] / m->f[k] - 1) * 1e6;
        detrend(blk, W);
        for (w = 0; w < W; w++) s2 += blk[w] * blk[w];
        m->pm_rms[k] = sqrt(s2 / W);
        if (g->kind == LS_FAR) {
            double **dst = k == 0 ? &m->pm0 : &m->pm1;
            *dst = (double *)malloc(sizeof(double) * (size_t)W);
            if (*dst) memcpy(*dst, blk, sizeof(double) * (size_t)W);
            m->npm = W;
        }
        for (w = 0; w < W; w++) sm += amp[w * K + k];
        me = sm / W; s2 = 0.0;
        for (w = 0; w < W; w++) s2 += (amp[w * K + k] - me) * (amp[w * K + k] - me);
        m->am_rms[k] = sqrt(s2 / W) / (me + 1e-30);
    }
    {
        double med[2];
        for (k = 0; k < K; k++) { for (w = 0; w < W; w++) blk[w] = amp[w * K + k]; med[k] = lpm_median(blk, W); }
        for (w = 0; w < W; w++) {
            int dip = 0;
            for (k = 0; k < K; k++) if (amp[w * K + k] < 0.5 * med[k]) dip = 1;
            if (dip) { m->dip_at[m->ndip++] = ia + w * B; m->dropout_blocks++; }
        }
        m->dropout_ms = 1000.0 * m->dropout_blocks / BLOCK_HZ;
    }
    /* segment-wide fit: fundamentals + 2nd / 3rd harmonics or IMD3, the residual */
    if (K == 1) { ext[0] = 2 * ffine[0]; ext[1] = 3 * ffine[0]; ne = 2; }
    else if (g->kind == LS_PAIR) { ext[0] = 2 * ffine[0] - ffine[1]; ext[1] = 2 * ffine[1] - ffine[0]; ne = 2; }
    nf = K;
    {
        int j = 0;
        for (k = 0; k < ne; k++) if (ext[k] > 0 && ext[k] < 0.5 * fs * 0.98) ext[j++] = ext[k];
        ne = j;
    }
    for (k = 0; k < ne; k++) ffine[nf + k] = ext[k];
    if (fit(y, n, (double)ia, fs, ffine, nf + ne, cre, cim, res) != 0) { free(y); free(res); free(amp); free(ph); free(blk); free(bas); return -1; }
    ref = 0.0;
    for (k = 0; k < nf; k++) {
        double p = (cre[k] * cre[k] + cim[k] * cim[k]) / 2;
        m->gain_db[k] = lpm_db(p / (m->tx_amp[k] * m->tx_amp[k] / 2));
        m->level_dbfs[k] = lpm_db(2 * p);
        ref += p / nf;
    }
    {
        double xp[2] = { 0, 0 }, sum = 0.0;
        for (k = 0; k < ne; k++) { xp[k] = (cre[nf + k] * cre[nf + k] + cim[nf + k] * cim[nf + k]) / 2; sum += xp[k]; }
        if (nf == 1) {
            if (ne > 0) { m->has_h2 = 1; m->h2 = lpm_db(xp[0] / ref); }
            if (ne > 1) { m->has_h3 = 1; m->h3 = lpm_db(xp[1] / ref); }
            if (ne) { m->has_thd = 1; m->thd = lpm_db(sum / ref); }
        } else if (g->kind == LS_PAIR && ne) { m->has_imd = 1; m->imd3 = lpm_db(sum / ne / ref); }
    }
    psd(res, n, fs, (long)(fs / 37.5), &fr, &P, &nb);
    if (nb > 1) {
        double sin_ = 0.0, ns = 0.0, *kv, *qv;
        long nk = 0, nn = 0;
        int nall = nf + ne;
        df = fr[1] - fr[0];
        kv = (double *)malloc(sizeof(double) * (size_t)nb); qv = (double *)malloc(sizeof(double) * (size_t)nb);
        for (i = 0; i < nb; i++) {
            int inb = fr[i] >= blo && fr[i] <= bhi, near = 0, keep = inb, t;
            for (t = 0; t < nall; t++) {
                double dv = fabs(fr[i] - ffine[t]);
                if (dv > 20 && dv <= 200) near = 1;
                if (!(dv > 200)) keep = 0;
            }
            if (inb) sin_ += P[i];
            if (near && inb) { ns += P[i]; nn++; }
            if (keep && kv && qv) { kv[nk] = P[i]; qv[nk] = interp(fr[i], qfr, qP, qn); nk++; }
        }
        m->snr_db = lpm_db(ref / (sin_ * df + 1e-30));
        if (nn) { m->has_skirt = 1; m->skirt = lpm_db(ns / nn / ref); }
        if (nk && kv && qv) { m->has_rise = 1; m->rise = lpm_db(lpm_median(kv, nk)) - lpm_db(lpm_median(qv, nk)); }
        free(kv); free(qv);
        for (i = 1; i + 1 < nb; i++) {         /* discrete residual peaks, the 10 strongest */
            double pb = P[i] * df / ref;
            int ok = (fr[i] >= blo && fr[i] <= bhi) || fr[i] > bhi, t;
            if (!ok || !(pb > 1e-5) || pb < P[i - 1] * df / ref || pb < P[i + 1] * df / ref) continue;
            for (t = 0; t < nall; t++) if (!(fabs(fr[i] - ffine[t]) > 60)) ok = 0;
            if (!ok) continue;
            {
                double lv = lpm_db((P[i - 1] + P[i] + P[i + 1]) * df / ref);
                int j = m->npk < 10 ? m->npk++ : 9;
                if (m->npk == 10 && j == 9 && lv <= m->pk_db[9]) continue;
                while (j > 0 && m->pk_db[j - 1] < lv) { m->pk_f[j] = m->pk_f[j - 1]; m->pk_db[j] = m->pk_db[j - 1]; j--; }
                m->pk_f[j] = fr[i]; m->pk_db[j] = lv;
            }
        }
    }
    free(fr); free(P);
    free(y); free(res); free(amp); free(ph); free(blk); free(bas);
    return 0;
}

/* ---- classifier ---- */
static double slope_of(const double *x, const double *y, int n)
{
    double c[2], mn, mx;
    int i;
    if (n < 2) return 0.0;
    mn = mx = x[0];
    for (i = 1; i < n; i++) { if (x[i] < mn) mn = x[i]; if (x[i] > mx) mx = x[i]; }
    if (!(mx - mn > 0)) return 0.0;
    return lpm_polyfit(x, y, n, 1, c) == 0 ? c[0] : 0.0;
}

static double ptp(const double *x, int n) { double a, b; int i; if (n < 1) return 0.0; a = b = x[0]; for (i = 1; i < n; i++) { if (x[i] < a) a = x[i]; if (x[i] > b) b = x[i]; } return b - a; }

static int finding(char *out, int len, int cap, const char *key, const char *sev, const char *sum, const char *fix)
{
    if (len > cap - 1200) return len;
    len += sprintf(out + len, "ls.finding.%s=[%s] %.700s", key, sev, sum);
    if (fix && fix[0]) len += sprintf(out + len, "  FIX: %.400s", fix);
    return len + sprintf(out + len, "\n");
}

static const long COMMON_RATES[] = { 250000, 240000, 256000, 200000, 192000, 170000, 171000, 1024000, 1200000, 1920000, 2048000,
                                     2400000, 2560000, 96000, 88200, 44100, 32000, 22050, 16000, 8000 };

/* _mixing: 1 and F, support, level, alias text, or 0 */
static int mixing(const meas *t, int nt, int fs, double *F_out, int *sup_out, double *lvl_out, char *alias)
{
    double vF[400], vf[400], vl[400], vG[400];
    int nv = 0, i, j, bestn = 0;
    double bestF = 0.0, bestL = 0.0;
    for (i = 0; i < nt; i++) {
        double f = t[i].f[0];
        for (j = 0; j < t[i].npk; j++) {
            double Fs[2];
            int z;
            Fs[0] = t[i].pk_f[j] + f; Fs[1] = fabs(t[i].pk_f[j] - f);
            for (z = 0; z < 2; z++) if (Fs[z] > 300 && nv < 400) {
                vF[nv] = pyround(Fs[z] / 75.0) * 75.0; vf[nv] = f; vl[nv] = t[i].pk_db[j]; vG[nv] = Fs[z]; nv++;
            }
        }
    }
    for (i = 0; i < nv; i++) {                 /* each vote bucket F, in first-seen order as the dict iterates */
        double Gs[400], Ls[400], tones[64];
        int ng = 0, ntn = 0, k, seen = 0;
        for (k = 0; k < i; k++) if (vF[k] == vF[i]) seen = 1;
        if (seen) continue;
        for (k = 0; k < nv; k++) if (fabs(vF[k] - vF[i]) <= 75) {
            int z, have = 0;
            Gs[ng] = vG[k]; Ls[ng] = vl[k]; ng++;
            for (z = 0; z < ntn; z++) if (tones[z] == vf[k]) have = 1;
            if (!have && ntn < 64) tones[ntn++] = vf[k];
        }
        if (ntn >= 3 && ntn > bestn) { bestn = ntn; bestF = lpm_median(Gs, ng); bestL = lpm_median(Ls, ng); }
    }
    if (!bestn || bestn < (nt / 2 > 3 ? nt / 2 : 3)) return 0;
    alias[0] = 0;
    for (i = 0; i < (int)(sizeof COMMON_RATES / sizeof COMMON_RATES[0]); i++) {
        long rr = COMMON_RATES[i], k = (long)pyround((double)rr / fs);
        if (k >= 1 && rr != fs && fabs(fabs((double)(rr - k * fs)) - bestF) <= 75) {
            sprintf(alias, "%ld -> %d Hz resampling folds at %ld - %ldx%d = %ld Hz", rr, fs, rr, k, fs, labs(rr - k * fs));
            if (rr == 250000)
                strcat(alias, " (rtl_fm -s 250k: captures at 1.25 MS/s, not an RTL-SDR streaming rate -- those are 250k, 900k, "
                              "1.2M, 2.4M; use -s 240k = 1.2 MS/s capture, an integer 5 x 48 kHz)");
            break;
        }
    }
    *F_out = bestF; *sup_out = bestn; *lvl_out = bestL;
    return 1;
}

static int classify(const meas *tn, int nt, const meas *lv, int nl, const meas *pr, int np, const meas *far, int fs, double clock_ppm,
                    double floor_band, int nspur, const double *spf, const double *spd, const long *run_a, const long *run_n, int nrun,
                    const meas *all[], int nall, char *out, int len, int cap)
{
    double f[64], gain[64], top, tppm[64], pm[64], uf[64], ug[64], upm[64], lgf[64], s1[256], s2[256];
    int usable[64], i, j, nu = 0, i_top = 0;
    char sum[1600], fix[1200], tmp[300];
    const char *sev;
    double F = 0, lvl = 0, span, per_dec;
    int sup = 0, mix;
    char alias[400];
    if (nt < 1 || nt > 64) return len;
    for (i = 0; i < nt; i++) { f[i] = tn[i].f[0]; gain[i] = tn[i].gain_db[0]; tppm[i] = tn[i].ppm[0]; pm[i] = tn[i].pm_rms[0]; }
    top = gain[0];
    for (i = 1; i < nt; i++) if (gain[i] > top) { top = gain[i]; }
    for (i = 0; i < nt; i++) if (gain[i] == top) { i_top = i; break; }
    /* clock */
    sev = fabs(clock_ppm) > 200 ? "warn" : fabs(clock_ppm) > 20 ? "info" : "ok";
    sprintf(sum, "TX/RX clock %+.1f ppm (per-tone spread %.1f ppm)", clock_ppm, ptp(tppm, nt));
    len = finding(out, len, cap, "clock", sev, sum, strcmp(sev, "ok") ? "receiver must track the offset (pilots / CSS PLL)" : "");
    /* quiet floor and spurs */
    sprintf(sum, "quiet floor %.1f dBFS in band", floor_band);
    if (nspur) {
        strcat(sum, "; spurs: ");
        for (i = 0; i < nspur; i++) { sprintf(tmp, "%s%g Hz +%.0f dB", i ? ", " : "", spf[i], spd[i]); strcat(sum, tmp); }
    }
    len = finding(out, len, cap, "floor", nspur ? "warn" : "ok", sum,
                  nspur ? "tonal spurs in the idle channel (hum, pilot, whine): notch or avoid those carriers" : "");
    /* band edge, then the tilt over the usable part */
    for (i = 0; i < nt; i++) usable[i] = gain[i] >= top - 30;
    for (i = i_top + 1; i < nt; i++)
        if ((gain[i - 1] - gain[i]) / (log(f[i] / f[i - 1]) / log(2.0)) > 12 && gain[i] < top - 6) { for (j = i; j < nt; j++) usable[j] = 0; break; }
    for (i = i_top - 1; i >= 0; i--)
        if ((gain[i + 1] - gain[i]) / (log(f[i + 1] / f[i]) / log(2.0)) > 12 && gain[i] < top - 6) { for (j = 0; j <= i; j++) usable[j] = 0; break; }
    {
        double dmax = -1e300, umax = 0, umin = 0;
        int nd = 0, first = 1;
        sum[0] = 0;
        for (i = 0; i < nt; i++) {
            if (!usable[i]) { sprintf(tmp, "%s%g", nd ? ", " : "", f[i]); strcat(sum, tmp); nd++; if (gain[i] > dmax) dmax = gain[i]; }
            else { if (first || f[i] > umax) umax = f[i]; if (first || f[i] < umin) umin = f[i]; first = 0; }
        }
        if (nd) {
            char s[1600];
            sprintf(s, "tones %s Hz are past a steep fall (cut-off, %.0f+ dB down)", sum, top - dmax);
            sprintf(fix, "keep the band below %g Hz / above %g Hz", umax, umin);
            len = finding(out, len, cap, "band_edge", "bad", s, fix);
        }
    }
    for (i = 0; i < nt; i++) if (usable[i]) { uf[nu] = f[i]; ug[nu] = gain[i]; lgf[nu] = log10(f[i]); upm[nu] = pm[i]; nu++; }
    span = ptp(ug, nu);
    per_dec = slope_of(lgf, ug, nu);
    sev = span > 6 ? "warn" : span > 3 ? "info" : "ok";
    sprintf(sum, "response spans %.1f dB over the usable band (%+.1f dB/decade)", span, per_dec);
    strcpy(fix, "TX EQ / pre-emphasis (Hz:dB) ");
    for (i = 0; i < nu; i++) { sprintf(tmp, "%s%g:%+.1f", i ? ", " : "", uf[i], top - ug[i]); strcat(fix, tmp); }
    len = finding(out, len, cap, "tilt", sev, sum, strcmp(sev, "ok") ? fix : "");
    /* images / mixing */
    mix = mixing(tn, nt, fs, &F, &sup, &lvl, alias);
    if (mix) {
        sprintf(sum, "each tone reappears mirrored around %.0f Hz (at %.0f-f and %.0f+f, ~%.0f dBc, %d tones agree)", F, F, F, lvl, sup);
        if (alias[0]) { strcat(sum, ": "); strcat(sum, alias); }
        sprintf(fix, "an image / mixing product, not noise: it caps every carrier's SNR near %.0f dB at any level. %s", -lvl - 3,
                alias[0] ? "Use an integer resampling ratio (or a proper anti-alias filter) on that stage"
                         : "Find the F Hz source (resampler ratio, switching supply, pilot) and remove it");
        len = finding(out, len, cap, "mixing", lvl > -40 ? "bad" : "warn", sum, fix);
    }
    /* noise mechanism from the level steps; groups in first-seen order */
    {
        double gf[8], sl[8], s, worst0 = 0.0, worst1 = -200.0, worst2 = -200.0;
        int gi[8][4], gn[8], ng = 0, k, nsat = 0;
        double sat_f[8], sat_c[8], sat_t[8], sat_m[8], sat_d[8];
        for (i = 0; i < nl; i++) {
            for (k = 0; k < ng && gf[k] != lv[i].f[0]; k++) ;
            if (k == ng) { if (ng == 8) continue; gf[ng] = lv[i].f[0]; gn[ng] = 0; ng++; }
            if (gn[k] < 4) gi[k][gn[k]++] = i;
        }
        for (k = 0; k < ng; k++) {
            for (j = 0; j < gn[k]; j++) { s1[j] = 20 * log10(lv[gi[k][j]].tx_amp[0]); s2[j] = lv[gi[k][j]].snr_db; }
            sl[k] = slope_of(s1, s2, gn[k]);
        }
        s = lpm_median(sl, ng);
        if (s <= 0.3 && mix) {
            sprintf(sum, "SNR does not follow the level (%.2f dB/dB), explained by the %.0f Hz images (finding 'mixing')", s, F);
            len = finding(out, len, cap, "noise", "warn", sum, "fix the images first, then re-probe");
        } else if (s > 0.7) {
            sprintf(sum, "SNR follows the level (%.2f dB/dB): additive noise", s);
            len = finding(out, len, cap, "noise", "info", sum, "more TX level helps until distortion starts");
        } else if (s > 0.3) {
            sprintf(sum, "SNR rises only %.2f dB per dB of level: part of the noise scales with the signal", s);
            len = finding(out, len, cap, "noise", "warn", sum, "level helps a little; budget bits on the measured SNR");
        } else {
            sprintf(sum, "SNR does not follow the level (%.2f dB/dB): the noise is signal-proportional (codec quantisation / multiplicative), or distortion", s);
            len = finding(out, len, cap, "noise", "bad", sum, "more level does not help; give high-noise carriers fewer bits");
        }
        /* nonlinearity per pick */
        for (k = 0; k < ng; k++) {
            const meas *hi_ = &lv[gi[k][gn[k] - 1]], *lo_ = &lv[gi[k][0]], *m2 = gn[k] >= 2 ? &lv[gi[k][gn[k] - 2]] : hi_;
            double comp = hi_->gain_db[0] - lo_->gain_db[0], drop = m2->snr_db - hi_->snr_db;
            double thd = hi_->has_thd ? hi_->thd : -200.0, imd = -200.0;
            if (2 * k + 1 < np && pr[2 * k + 1].has_imd) imd = pr[2 * k + 1].imd3;
            if (comp < worst0) worst0 = comp;
            if (thd > worst1) worst1 = thd;
            if (imd > worst2) worst2 = imd;
            if (comp < -1.0 || drop > 3.0 || thd > -35 || imd > -35) {
                sat_f[nsat] = gf[k]; sat_c[nsat] = comp; sat_t[nsat] = thd; sat_m[nsat] = imd; sat_d[nsat] = drop; nsat++;
            }
        }
        if (!nsat) {
            sprintf(sum, "no saturation over 12 dB of level (worst: gain %+.1f dB, THD %.1f dBc, IMD3 %.1f dBc)", worst0, worst1, worst2);
            len = finding(out, len, cap, "nonlinearity", "ok", sum, "");
        } else {
            int hf_only = nsat == 1 && ng > 0 && sat_f[0] == gf[ng - 1], lf_only = nsat == 1 && ng > 0 && sat_f[0] == gf[0];
            strcpy(sum, "saturates at full level: ");
            for (k = 0; k < nsat; k++) {
                sprintf(tmp, "%s%g Hz: gain %+.1f dB, SNR %+.1f dB at the top step", k ? "; " : "", sat_f[k], sat_c[k], -sat_d[k]);
                strcat(sum, tmp);
                if (sat_t[k] > -200) { sprintf(tmp, ", THD %.0f dBc", sat_t[k]); strcat(sum, tmp); }
                if (sat_m[k] > -200) { sprintf(tmp, ", IMD3 %.0f dBc", sat_m[k]); strcat(sum, tmp); }
            }
            len = finding(out, len, cap, "nonlinearity", "bad", sum,
                          hf_only ? "only the top of the band saturates: FM pre-emphasis drives the limiter there -- lower the level of the high carriers (TX de-emphasis / BAT power tilt), back off ~6 dB, or keep freq_hi lower"
                          : lf_only ? "only the low end saturates (transformer / speaker excursion): lower the low carriers"
                          : "back the TX level off (limiter / clipping); keep the crest factor down");
        }
        /* phase noise / timing jitter */
        {
            double lpm[64], jr[64], pm_slope, rho, ratio, want, jit, pmn, pmx;
            int timing;
            for (i = 0; i < nu; i++) { lpm[i] = log10(upm[i] + 1e-12); jr[i] = upm[i] / (2 * PI * uf[i]); }
            pm_slope = slope_of(lgf, lpm, nu);
            rho = far->pm_corr; ratio = far->pm_ratio; want = far->pm_want;
            timing = rho > 0.5 && pm_slope > 0.6;
            jit = lpm_median(jr, nu) * 1e6;
            pmn = pmx = pm[0];
            for (i = 1; i < nt; i++) { if (pm[i] < pmn) pmn = pm[i]; if (pm[i] > pmx) pmx = pm[i]; }
            if (timing) {
                sprintf(sum, "phase wander grows with f (slope %.2f) and is shared (far-pair correlation %.2f, ratio %.1f vs %.1f for pure timing): timing jitter ~%.2f us",
                        pm_slope, rho, ratio, want, jit);
                len = finding(out, len, cap, "phase", "warn", sum, "pilot common-phase / timing tracking, shorter symbols; EQ cannot fix it");
            } else {
                double pm_hi = nu ? upm[nu - 1] : 0.0;
                sev = pm_hi > 0.1 ? "warn" : "ok";
                sprintf(sum, "phase wander not timing-like (slope %.2f, far-pair correlation %.2f); PM rms %.3f-%.3f rad", pm_slope, rho, pmn, pmx);
                len = finding(out, len, cap, "phase", sev, sum, strcmp(sev, "ok") ? "independent per-tone noise: not fixed by pilot tracking" : "");
            }
        }
        /* noise beside a lone tone vs the quiet floor */
        {
            double rr[64], rmed;
            int nr = 0, clean = worst1 < -35;
            for (i = 0; i < nt; i++) if (tn[i].has_rise) rr[nr++] = tn[i].rise;
            if (nr) {
                rmed = lpm_median(rr, nr);
                sev = rmed > 15 && clean ? "bad" : rmed > 6 ? "warn" : "ok";
                sprintf(sum, "a lone tone raises the in-band noise %.1f dB above the quiet floor%s", rmed,
                        strcmp(sev, "ok") && clean ? " with clean harmonics: codec quantisation noise" : "");
                len = finding(out, len, cap, "codec", sev, sum, !strcmp(sev, "bad") ? "codec-limited: SNR is set by the codec at every level; fewer bits per carrier, or a better codec / wired path" : "");
            }
        }
    }
    /* RX zero-fill gaps vs analog dropouts */
    if (nrun) {
        long mn = run_n[0], mx = run_n[0], tot = 0;
        char every[64];
        for (i = 0; i < nrun; i++) { if (run_n[i] < mn) mn = run_n[i]; if (run_n[i] > mx) mx = run_n[i]; tot += run_n[i]; }
        every[0] = 0;
        if (nrun > 1) {
            double *gg = (double *)malloc(sizeof(double) * (size_t)nrun);
            if (gg) { for (i = 1; i < nrun; i++) gg[i - 1] = (double)(run_a[i] - run_a[i - 1]) / fs; sprintf(every, ", every ~%.2f s", lpm_median(gg, nrun - 1)); free(gg); }
        }
        sprintf(sum, "%d zero-filled gaps in the received audio (%ld-%ld samples, %.0f ms in all%s): an RX buffer underrun, not the radio. "
                     "The stream gains / loses samples around them, so the clock reading (%+.0f ppm) and per-tone ppm are not trustworthy in this run",
                nrun, mn, mx, 1000.0 * tot / fs, every, clock_ppm);
        len = finding(out, len, cap, "rx_gaps", "bad", sum,
                      "raise the RX audio bridge buffer (e.g. pacat --latency-msec=200) and run the SDR at a rate it streams cleanly "
                      "(RTL-SDR: 250k, 900k, 1.2M, 2.4M S/s; rtl_fm -s 240k captures at 1.2 MS/s = 25 x 48 kHz)");
    } else len = finding(out, len, cap, "rx_gaps", "ok", "no zero-filled gaps in the received audio", "");
    {
        long drop = 0;
        for (i = 0; i < nall; i++) drop += all[i]->dropout_blocks - all[i]->digital_dips;
        if (drop) {
            sprintf(sum, "%ld blocks (%.0f ms) with a tone >6 dB below its median, not explained by RX zero-fill", drop, 1000.0 * drop / BLOCK_HZ);
            len = finding(out, len, cap, "dropouts", "bad", sum, "analog gaps (BT packet loss, fades, limiter pumping): longer lead, ARQ, interleaving");
        } else len = finding(out, len, cap, "dropouts", "ok", "no analog tone dropouts", "");
    }
    return len;
}

static void f1(char *o, int has, double v) { if (has) sprintf(o, "%.1f", v); else strcpy(o, "-"); }

int ls_analyze_rows(const ls_seq *s, const double *x, long n, int fs, char *out, int cap)
{
    double t0, r, end, *qx = 0, *qfr = 0, *qP = 0, floor_ = 0, fband = 0, rms = 0, spf[6], spd[6];
    long qa, qb, qn, i, nb = 0, B = (long)pyround(fs / BLOCK_HZ), *ra = 0, *rn = 0;
    int len = 0, nm = 0, nspur = 0, k, nrun = 0;
    meas *ms = 0;
    const meas *all[LS_MAX_SEG];
    meas *tn = 0, *lv = 0, *pr = 0, *far = 0;
    int nt = 0, nl = 0, np = 0;
    char err[300], d[300];
    const ls_segment *q = first_kind(s, LS_QUIET);
    if (locate(s, x, n, fs, &t0, &r, err) != 0) return sprintf(out, "ls.ok=no\nls.error=%.280s\n", err);
    end = t0 + ls_dur_s(s) * fs * r;
    if (t0 < 0 || end > n) {
        sprintf(err, "burst runs off the recording (%.2f-%.2f s of %.2f s)", t0 / fs, end / fs, (double)n / fs);
        return sprintf(out, "ls.ok=no\nls.error=%.280s\n", err);
    }
    qa = (long)(t0 + (q->start_s + SETTLE_S) * fs * r); qb = (long)(t0 + (q->start_s + q->dur_s - TAIL_S) * fs * r);
    qn = qb - qa;
    qx = (double *)malloc(sizeof(double) * (size_t)(qn > 0 ? qn : 1));
    ms = (meas *)calloc(LS_MAX_SEG, sizeof(meas));
    ra = (long *)malloc(sizeof(long) * 4096); rn = (long *)malloc(sizeof(long) * 4096);
    if (!qx || !ms || !ra || !rn || qn < 64) { free(qx); free(ms); free(ra); free(rn); return sprintf(out, "ls.ok=no\nls.error=out of memory\n"); }
    {
        double mu = 0.0;
        for (i = 0; i < qn; i++) mu += x[qa + i];
        mu /= qn;
        for (i = 0; i < qn; i++) { qx[i] = x[qa + i] - mu; rms += qx[i] * qx[i]; }
        rms = lpm_db(2 * rms / qn);
    }
    psd(qx, qn, fs, (long)(fs / 37.5), &qfr, &qP, &nb);
    {
        double *bv = (double *)malloc(sizeof(double) * (size_t)nb), sb = 0.0;
        long nbv = 0;
        for (i = 0; i < nb; i++) if (qfr[i] >= s->chirp_lo && qfr[i] <= s->chirp_hi) { bv[nbv++] = qP[i]; sb += qP[i]; }
        floor_ = lpm_median(bv, nbv);
        fband = lpm_db(sb * (qfr[1] - qfr[0]));
        free(bv);
        for (i = 1; i + 1 < nb; i++)           /* spurs: in band, 30x the floor, a local peak; the 6 strongest */
            if (qfr[i] >= s->chirp_lo && qfr[i] <= s->chirp_hi && qP[i] > 30 * floor_ && qP[i] >= qP[i - 1] && qP[i] >= qP[i + 1]) {
                double lvv = lpm_db(qP[i] / floor_);
                int j = nspur < 6 ? nspur++ : 5;
                if (nspur == 6 && j == 5 && lvv <= spd[5]) continue;
                while (j > 0 && spd[j - 1] < lvv) { spf[j] = spf[j - 1]; spd[j] = spd[j - 1]; j--; }
                spf[j] = qfr[i]; spd[j] = lvv;
            }
    }
    for (k = 0; k < s->nseg; k++) {
        int kd = s->seg[k].kind;
        if (kd != LS_TONE && kd != LS_LEVEL && kd != LS_PAIR && kd != LS_FAR) continue;
        if (measure(&s->seg[k], x, n, fs, t0, r, s->chirp_lo, s->chirp_hi, qfr, qP, nb, &ms[nm]) != 0) {
            free(qx); free(ms); free(qfr); free(qP); free(ra); free(rn);
            return sprintf(out, "ls.ok=no\nls.error=segment %d too short to measure\n", k);
        }
        all[nm] = &ms[nm];
        nm++;
    }
    /* digital zero-fill: runs of exact 0.0 inside the burst */
    {
        long ia = (long)(t0 > 0 ? t0 : 0), ib = (long)(end < n ? end : n), st = -1;
        for (i = ia; i <= ib; i++) {
            int z = i < ib && x[i] == 0.0;
            if (z && st < 0) st = i;
            else if (!z && st >= 0) { if (i - st >= ZERO_RUN_MIN && nrun < 4096) { ra[nrun] = st; rn[nrun] = i - st; nrun++; } st = -1; }
        }
    }
    for (k = 0; k < nm; k++) {
        int j, z;
        for (j = 0; j < ms[k].ndip; j++)
            for (z = 0; z < nrun; z++) if (ra[z] - B <= ms[k].dip_at[j] && ms[k].dip_at[j] <= ra[z] + rn[z]) { ms[k].digital_dips++; break; }
    }
    for (k = 0; k < nm; k++) {                 /* by kind, contiguous in the plan's order */
        if (ms[k].kind == LS_TONE) { if (!tn) tn = &ms[k]; nt++; }
        else if (ms[k].kind == LS_LEVEL) { if (!lv) lv = &ms[k]; nl++; }
        else if (ms[k].kind == LS_PAIR) { if (!pr) pr = &ms[k]; np++; }
        else if (ms[k].kind == LS_FAR && !far) far = &ms[k];
    }
    /* the far pair: correlation of the two tones' phase wander */
    {
        double rho = 0.0, sl = 0.0, sh = 0.0, ml = 0.0, mh = 0.0, c = 0.0;
        long W = far->npm;
        for (i = 0; i < W; i++) { ml += far->pm0[i]; mh += far->pm1[i]; }
        if (W) { ml /= W; mh /= W; }
        for (i = 0; i < W; i++) { sl += (far->pm0[i] - ml) * (far->pm0[i] - ml); sh += (far->pm1[i] - mh) * (far->pm1[i] - mh); c += (far->pm0[i] - ml) * (far->pm1[i] - mh); }
        if (sl > 0 && sh > 0) rho = c / sqrt(sl * sh);
        far->pm_corr = rho;
        far->pm_ratio = W ? sqrt(sh / W) / (sqrt(sl / W) + 1e-30) : 0.0;
        far->pm_want = far->f[1] / far->f[0];
    }
    len += sprintf(out + len, "ls.ok=yes\n");
    ls_describe(s, d);
    len += sprintf(out + len, "ls.plan=%s\nls.found_at_s=%.3f\nls.clock_ppm=%.2f\n", d, t0 / fs, (1 / r - 1) * 1e6);
    {
        long zs = 0;
        for (i = 0; i < nrun; i++) zs += rn[i];
        len += sprintf(out + len, "ls.zero_runs=%d (%ld samples)\n", nrun, zs);
    }
    len += sprintf(out + len, "ls.quiet=floor %.1f dBFS rms %.1f dBFS spurs [", fband, rms);
    for (i = 0; i < nspur; i++) len += sprintf(out + len, "%s(%g, %g)", i ? ", " : "", spf[i], spd[i]);
    len += sprintf(out + len, "]\n");
    for (k = 0; k < nt && len < cap - 400; k++) {
        char th[16], ri[16], sk[16];
        f1(th, tn[k].has_thd, tn[k].thd); f1(ri, tn[k].has_rise, tn[k].rise); f1(sk, tn[k].has_skirt, tn[k].skirt);
        len += sprintf(out + len, "ls.tone.%g=gain=%.1f snr=%.1f pm=%.3f am=%.3f thd=%s rise=%s skirt=%s drop_ms=%.0f\n", tn[k].f[0],
                       tn[k].gain_db[0], tn[k].snr_db, tn[k].pm_rms[0], tn[k].am_rms[0], th, ri, sk, tn[k].dropout_ms);
    }
    for (k = 0; k < nl && len < cap - 200; k++) {
        char th[16];
        f1(th, lv[k].has_thd, lv[k].thd);
        len += sprintf(out + len, "ls.level.%s=gain=%.1f snr=%.1f thd=%s\n", lv[k].label, lv[k].gain_db[0], lv[k].snr_db, th);
    }
    for (k = 0; k < np && len < cap - 200; k++) {
        char im[16];
        f1(im, pr[k].has_imd, pr[k].imd3);
        len += sprintf(out + len, "ls.pair.%s=imd3=%s snr=%.1f\n", pr[k].label, im, pr[k].snr_db);
    }
    len += sprintf(out + len, "ls.far.%s=pm_corr=%.2f pm_ratio=%.2f timing_would_give=%.1f\n", far->label, far->pm_corr, far->pm_ratio, far->pm_want);
    len = classify(tn, nt, lv, nl, pr, np, far, fs, (1 / r - 1) * 1e6, fband, nspur, spf, spd, ra, rn, nrun, all, nm, out, len, cap);
    for (k = 0; k < nm; k++) { free(ms[k].dip_at); free(ms[k].pm0); free(ms[k].pm1); }
    free(qx); free(ms); free(qfr); free(qP); free(ra); free(rn);
    return len;
}
