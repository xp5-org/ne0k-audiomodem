/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ofdmdet.c -- the passive OFDM detector, meshlib.detect_ofdm_activity; see ofdmdet.h. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ofdmdet.h"
#include "fftc.h"
#include "ofdm_cfg.h"
#include "ofdm_acq.h"

#define HB_LO       400.0                /* hs_band_effective: freq_lo / freq_hi are never overridden          */
#define HB_HI       4000.0
#define MAX_S       6.0
#define MIN_S       1.5
#define TAIL_S      0.5
#define N1          2048
#define SEED_MD     0x4A21               /* mesh-data preamble carrier PN                                       */
#define COH_K       40                   /* _COH_CARRIERS                                                       */
#define N_PRE       8                    /* _RL_N_PRE                                                           */
#define MESH_CHUNK  48

static const double RL_Q[N_PRE] = { 1, 1, 1, -1, -1, 1, -1, 1 };
static const int RATES[2] = { 48000, 44100 };   /* ofdm_handshake.HS_RATES                                   */

void ofdet_defaults(ofdet_cfg *c)
{
    c->n_fft = 1024; c->pilot_spacing = 8; c->cp_ratio = 0.25; c->thr = 0.5;
}

static long gcdl(long a, long b) { while (b) { long t = a % b; a = b; b = t; } return a; }

static double bessel_i0(double x)                 /* the power series, to double precision */
{
    double s = 1.0, t = 1.0, q = x * x / 4.0;
    int k;
    for (k = 1; k < 500; k++) {
        t *= q / ((double)k * k);
        s += t;
        if (t < s * 1e-17) break;
    }
    return s;
}

/* resample_poly: firwin(2 * half + 1, 1 / max(up, down), window kaiser 5) * up, zero padded so the output lines up, then
   upfirdn, keeping n_out samples from n_pre_remove on */
long ofdet_resample(const double *x, long n, int fs_in, int fs_out, double *y)
{
    long g = gcdl(fs_in, fs_out), up = fs_out / g, down = fs_in / g, n_out, mx, half, nt, pre, post, rem, lh, k, i;
    double *h, fc, a, s, i0b;
    if (up == 1 && down == 1) {
        if (y) for (i = 0; i < n; i++) y[i] = x[i];
        return n;
    }
    n_out = n * up;
    n_out = n_out / down + (n_out % down != 0);
    if (!y) return n_out;
    mx = up > down ? up : down;
    fc = 1.0 / (double)mx;
    half = 10 * mx;
    nt = 2 * half + 1;
    pre = down - half % down;
    rem = (half + pre) / down;
    post = 0;
    while (((n - 1) * up + (nt + pre + post) - 1) / down + 1 < n_out + rem) post++;
    lh = pre + nt + post;
    h = (double *)calloc((size_t)lh, sizeof(double));
    if (!h) return -1;
    a = 0.5 * (nt - 1);
    i0b = bessel_i0(5.0);
    s = 0.0;
    for (i = 0; i < nt; i++) {
        double m = (double)i - a, sx = fc * m, sinc, r;
        sinc = sx == 0.0 ? 1.0 : sin(3.14159265358979323846 * sx) / (3.14159265358979323846 * sx);
        r = 2.0 * i / (double)(nt - 1) - 1.0;
        h[pre + i] = fc * sinc * bessel_i0(5.0 * sqrt(1.0 - r * r > 0.0 ? 1.0 - r * r : 0.0)) / i0b;
        s += h[pre + i];
    }
    for (i = 0; i < nt; i++) h[pre + i] = h[pre + i] / s * (double)up;
    for (k = 0; k < n_out; k++) {                 /* y[k] = sum_j x[j] h[(k + rem) * down - j * up] */
        long t = (k + rem) * down, j0, j1, j;
        double acc = 0.0;
        j1 = t / up;                              /* h index >= 0 */
        if (j1 > n - 1) j1 = n - 1;
        j0 = t - (lh - 1) <= 0 ? 0 : (t - (lh - 1) + up - 1) / up;
        for (j = j0; j <= j1; j++) acc += x[j] * h[t - j * up];
        y[k] = acc;
    }
    free(h);
    return n_out;
}

static int cmpd(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* stage 1: the band-limited RMS of the last 0.5 s, by Parseval over its real FFT */
static int energy_gate(const double *x, long n, int fs, double amb, int *pass)
{
    long nt = (long)(TAIL_S * fs), k, nb = 0;
    fftc_any f;
    double *yr, *yi, sum = 0.0;
    *pass = 1;
    if (nt > n) nt = n;
    if (nt <= 0) return 0;
    if (fftc_any_init(&f, nt) != 0) return -1;
    yr = (double *)malloc(sizeof(double) * (size_t)nt); yi = (double *)malloc(sizeof(double) * (size_t)nt);
    if (!yr || !yi) { free(yr); free(yi); fftc_any_free(&f); return -1; }
    fftc_any_run(&f, x + n - nt, 0, yr, yi);
    for (k = 0; k <= nt / 2; k++) {
        double fr = (double)k * fs / nt;
        if (fr >= HB_LO && fr <= HB_HI) { sum += yr[k] * yr[k] + yi[k] * yi[k]; nb++; }
    }
    free(yr); free(yi); fftc_any_free(&f);
    if (sqrt(2.0 * sum / ((double)nt * nt)) < 3.0 * amb) *pass = 0;
    return 0;
}

/* stage 1.5: narrowband rejection, a tone or sweep keeps its in-band energy in a few bins of a ~43 ms window */
static int narrowband(const double *x, long n, int fs, int *reject)
{
    long nwin = n / N1, w, k;
    int b0 = -1, b1 = -1, nb, i;
    double *e, *top, *re, *im, emax = 0.0, med;
    int ns = 0;
    *reject = 0;
    if (nwin <= 0) return 0;
    for (k = 0; k <= N1 / 2; k++) {
        double fr = (double)k * fs / N1;
        if (fr >= HB_LO && fr <= HB_HI) { if (b0 < 0) b0 = (int)k; b1 = (int)k; }
    }
    if (b0 < 0) return 0;
    nb = b1 - b0 + 1;
    e = (double *)malloc(sizeof(double) * (size_t)nwin);
    top = (double *)malloc(sizeof(double) * (size_t)nwin);
    re = (double *)malloc(sizeof(double) * N1); im = (double *)malloc(sizeof(double) * N1);
    if (!e || !top || !re || !im) { free(e); free(top); free(re); free(im); return -1; }
    for (w = 0; w < nwin; w++) {
        double t1 = 0.0, t2 = 0.0, t3 = 0.0, s = 0.0;
        for (k = 0; k < N1; k++) { re[k] = x[w * N1 + k]; im[k] = 0.0; }
        fftc_pow2(re, im, N1, 0);
        for (i = 0; i < nb; i++) {
            double p = re[b0 + i] * re[b0 + i] + im[b0 + i] * im[b0 + i];
            s += p;
            if (p > t1) { t3 = t2; t2 = t1; t1 = p; }
            else if (p > t2) { t3 = t2; t2 = p; }
            else if (p > t3) t3 = p;
        }
        e[w] = s;
        top[w] = t3 + t2 + t1;                    /* np.sort(...)[:, -3:].sum(): ascending order */
        if (s > emax) emax = s;
    }
    for (w = 0; w < nwin; w++)
        if (e[w] > 0.25 * (emax + 1e-30)) top[ns++] = top[w] / (e[w] + 1e-30);
    if (ns > 0) {
        qsort(top, (size_t)ns, sizeof(double), cmpd);
        med = ns % 2 ? top[ns / 2] : 0.5 * (top[ns / 2 - 1] + top[ns / 2]);
        if (med > 0.55) *reject = 1;
    }
    free(e); free(top); free(re); free(im);
    return 0;
}

/* _grid_coherence_scan's best metric, or -1 on an error */
static double coh_scan(const double *cap, long n, const ofdm_cfg *oc, const double *q, int nsyms, int step)
{
    int nocc = oc->n_occupied, i;
    double *kre, *kim, *met, best = 0.0;
    size_t need;
    void *mem;
    ofdm_acq *a;
    ofdm_acq_info inf;
    long mcap = n / step + 2;
    need = ofdm_acq_workspace(oc->n_fft, oc->cp_len, nocc, nsyms, step, COH_K);
    if (!need) return -1.0;
    kre = (double *)malloc(sizeof(double) * (size_t)nocc); kim = (double *)calloc((size_t)nocc, sizeof(double));
    met = (double *)malloc(sizeof(double) * (size_t)mcap); mem = malloc(need);
    if (!kre || !kim || !met || !mem) { free(kre); free(kim); free(met); free(mem); return -1.0; }
    ofdm_known_bpsk(kre, nocc, SEED_MD, 1.0 / sqrt(2.0));
    if (ofdm_acq_init(&a, mem, need, kre, kim, q, oc->n_fft, oc->cp_len, oc->bin_lo, nocc, nsyms, step, COH_K) != 0
        || ofdm_acq_run(a, cap, (int)n, met, (int)mcap, &inf) != 0) best = -1.0;
    else for (i = 0; i < inf.n_cand; i++) if (met[i] > best) best = met[i];
    free(kre); free(kim); free(met); free(mem);
    return best;
}

int ofdet_detect(const ofdet_cfg *c, const float *xin, long n, int fs, double amb_rms, double *best_out)
{
    double *x, *cap = 0, best = 0.0;
    long k, keep;
    int r, pass, reject, rc = 0;
    if (best_out) *best_out = 0.0;
    if (n < (long)(MIN_S * fs)) return 0;
    keep = (long)(MAX_S * fs);
    if (n > keep) { xin += n - keep; n = keep; }
    x = (double *)malloc(sizeof(double) * (size_t)n);
    if (!x) return -1;
    for (k = 0; k < n; k++) x[k] = xin[k];
    if (amb_rms > 0.0) {
        if (energy_gate(x, n, fs, amb_rms, &pass) != 0) { free(x); return -1; }
        if (!pass) { free(x); return 0; }
    }
    if (narrowband(x, n, fs, &reject) != 0) { free(x); return -1; }
    if (reject) { free(x); return 0; }
    for (r = 0; r < 2 && rc == 0; r++) {
        ofdm_cfg oc;
        long nc = ofdet_resample(x, n, fs, RATES[r], 0);
        int SYM, step;
        double b;
        if (ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, HB_LO, HB_HI, c->pilot_spacing, RATES[r], 16, MESH_CHUNK, 2,
                           2.0, 20.0, 32) != 0) { rc = -1; break; }
        cap = (double *)malloc(sizeof(double) * (size_t)(nc > 0 ? nc : 1));
        if (!cap || ofdet_resample(x, n, fs, RATES[r], cap) != nc) { rc = -1; break; }
        for (k = 0; k < nc; k++) cap[k] = (float)cap[k];      /* _resample hands back float32 */
        SYM = oc.n_fft + oc.cp_len;
        step = SYM / 4;
        while (SYM % step) step--;
        b = coh_scan(cap, nc, &oc, RL_Q, N_PRE, step);
        if (b < 0.0) { rc = -1; break; }
        if (b > best) best = b;
        b = coh_scan(cap, nc, &oc, 0, 2 * N_PRE, step);
        if (b < 0.0) { rc = -1; break; }
        if (b > best) best = b;
        free(cap); cap = 0;
        if (best >= c->thr) break;
    }
    free(cap); free(x);
    if (rc) return -1;
    if (best_out) *best_out = floor(best * 1000.0 + 0.5) / 1000.0;
    return best >= c->thr;
}

int ofdet_tap_init(ofdet_tap *t, int fs, double keep_s)
{
    memset(t, 0, sizeof *t);
    t->fs = fs; t->win = fs / 20; t->keep = (long)(keep_s * fs);
    if (t->keep < 1) t->keep = 1;
    t->ring = (float *)malloc(sizeof(float) * (size_t)t->keep);
    return t->ring ? 0 : -1;
}

void ofdet_tap_free(ofdet_tap *t) { free(t->ring); t->ring = 0; }

void ofdet_tap_feed(ofdet_tap *t, const float *x, long n, int tx, int busy)
{
    long k;
    if (!t->ring) return;
    if (tx) { t->n = 0; t->head = 0; t->acc = 0.0; t->acc_n = 0; return; }
    for (k = 0; k < n; k++) {
        t->ring[t->head] = x[k];
        t->head = (t->head + 1) % t->keep;
        if (t->n < t->keep) t->n++;
        t->acc += (double)x[k] * x[k];
        if (++t->acc_n == t->win) {
            if (!busy) {
                t->amb[t->amb_i] = sqrt(t->acc / t->win);
                t->amb_i = (t->amb_i + 1) % 400;
                if (t->amb_n < 400) t->amb_n++;
            }
            t->acc = 0.0; t->acc_n = 0;
        }
    }
}

double ofdet_tap_amb(const ofdet_tap *t)
{
    double s[400];
    int i;
    if (t->amb_n < 20) return -1.0;
    for (i = 0; i < t->amb_n; i++) s[i] = t->amb[i];
    qsort(s, (size_t)t->amb_n, sizeof(double), cmpd);
    return s[(int)(0.2 * (t->amb_n - 1))];
}

long ofdet_tap_get(const ofdet_tap *t, float *out)
{
    long k, a = (t->head - t->n + t->keep) % t->keep;
    for (k = 0; k < t->n; k++) out[k] = t->ring[(a + k) % t->keep];
    return t->n;
}
