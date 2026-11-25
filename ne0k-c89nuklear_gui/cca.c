/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* cca.c -- signal-detect carrier sense, the C89 port of engine/cca.py; see cca.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "cca.h"
#include "fftc.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define GATE_S          0.05
#define WIN_BLOCKS      4
#define NARROW_TOP3     0.55
#define TONE_SHARE      0.5
#define TONE_HOLD_S     0.1
#define WHITEN_NFFT     2048
#define WHITEN_NB       (WHITEN_NFFT / 2 + 1)
#define WHITEN_TAPS     1025
#define WHITEN_HOP      12000
#define WHITEN_SPECTRA  128
#define WHITEN_MIN      8
#define WHITEN_REFRESH  8
#define WHITEN_GUARD    10
#define WHITEN_STALE    240
#define OLS_MIN         2048                       /* overlap-save FFT sizes: the push's size, 2048 .. 16384 */
#define OLS_MAX         16384
#define OLS_NSZ         4

typedef struct { double e0, num[CCA_MAXG], el[CCA_MAXG]; } blksum;

struct cca {
    cca_spec sp;
    int      fs, blk, nlag, lags[CCA_MAXG];
    /* whitening */
    unsigned char band[WHITEN_NB];
    double  *psd;                                  /* WHITEN_SPECTRA x WHITEN_NB ring */
    int      psd_n, psd_head, psd_new, psd_dirty;
    double   seg[WHITEN_NFFT];
    long     g;                                    /* samples seen by the noise estimator */
    double   fir[WHITEN_TAPS], tail[WHITEN_TAPS - 1];
    double  *fhr[OLS_NSZ], *fhi[OLS_NSZ];          /* FIR spectrum per overlap-save size, 0 = not made since the redesign */
    double  *zr, *zi, *z;                          /* overlap-save scratch (OLS_MAX); z: tail + this push */
    long     zcap;
    int      whitened;
    long     last_flag;
    /* blocks */
    long     hist;
    double  *buf;                                  /* [history | pending] */
    long     nbuf, bufcap;
    blksum   sums[WIN_BLOCKS];
    int      nsums, sumhead;
    unsigned char *flags;
    long     nflags, nblk, n;
    unsigned char *out;
    long     outcap;
    double   metric, cad_peak;
    long     cnt_ofdm, cnt_tone, cnt_chirp, cnt_blocks;
    /* narrowband check */
    fftc_any nbf;
    double  *hann, *wr, *wi, *nbx;
    /* CSS CAD */
    long     sps, hop, hold, cad_last, chirp_until;
    double  *upr, *upi, *dnr, *dni, *cr, *ci, *Sr, *Si, *cadv;
    unsigned char *cadbin;
    fftc_any cadf;
    /* tones */
    double  *tc[CCA_MAXT], *ts[CCA_MAXT];
    long     tone_until;
};

static double pyround(double x)
{
    double r = floor(x + 0.5);
    if (r - x == 0.5 && fmod(r, 2.0) != 0.0) r -= 1.0;
    return r;
}

static long fdiv(long a, long b) { long q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q; }

static int dcmp(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static double median_inplace(double *a, long n)
{
    if (n <= 0) return 0.0;
    qsort(a, (size_t)n, sizeof(double), dcmp);
    return n % 2 ? a[n / 2] : 0.5 * (a[n / 2 - 1] + a[n / 2]);
}

static double hanning(long j, long m) { return m == 1 ? 1.0 : 0.5 - 0.5 * cos(2.0 * M_PI * (double)j / (double)(m - 1)); }

void cca_spec_make(cca_spec *s, int fs, int ofdm_n, double cp_ratio, double lo, double hi, int msg_nfft,
                   double css_lo, double css_hi, double css_sym, const double *tones, int ntones,
                   double ofdm_thr, double chirp_thr)
{
    int k, have = 0;
    double blo = 1e300, bhi = -1e300;
    memset(s, 0, sizeof *s);
    s->fs = fs; s->ofdm_thr = ofdm_thr; s->chirp_thr = chirp_thr;
    if (ofdm_n > 0) {
        int ns[2], m = 0, i;
        ns[m++] = ofdm_n;
        if (msg_nfft > 0 && msg_nfft != ofdm_n) ns[m++] = msg_nfft;
        if (m == 2 && ns[1] < ns[0]) { int t = ns[0]; ns[0] = ns[1]; ns[1] = t; }
        for (i = 0; i < m; i++) { s->ofdm_n[i] = ns[i]; s->ofdm_cp[i] = (int)pyround(ns[i] * cp_ratio); }
        s->nofdm = m;
        blo = lo; bhi = hi; have = 1;
    }
    if (css_sym > 0) {
        s->have_chirp = 1; s->chirp[0] = css_lo; s->chirp[1] = css_hi; s->chirp[2] = css_sym;
        if (!have || css_lo < blo) blo = css_lo;
        if (!have || css_hi > bhi) bhi = css_hi;
        have = 1;
    }
    s->band[0] = have ? blo : 300.0; s->band[1] = have ? bhi : 6000.0;
    for (k = 0; k < ntones && k < CCA_MAXT; k++) s->tones[s->ntones++] = tones[k];
}

void cca_spec_describe(const cca_spec *s, char *out)
{
    int k;
    char *o = out;
    o += sprintf(o, "ofdm ");
    for (k = 0; k < s->nofdm; k++) o += sprintf(o, "%s%d+%d", k ? "/" : "", s->ofdm_n[k], s->ofdm_cp[k]);
    if (!s->nofdm) o += sprintf(o, "-");
    o += sprintf(o, " thr %g%s", s->ofdm_thr, s->have_chirp ? " chirp" : "");
    if (s->ntones) {
        o += sprintf(o, " tones ");
        for (k = 0; k < s->ntones; k++) o += sprintf(o, "%s%g", k ? "/" : "", s->tones[k]);
    }
}

/* the whitening FIR: band-pass, divided by the noise spectrum when there is one */
static void design(cca *p, const double *psd)
{
    double g[WHITEN_NB], re[WHITEN_NFFT], im[WHITEN_NFFT], ss = 0.0, norm;
    long k, nb = 0;
    for (k = 0; k < WHITEN_NB; k++) {
        g[k] = p->band[k] ? (psd ? 1.0 / sqrt(psd[k] + 1e-30) : 1.0) : 0.0;
        if (p->band[k]) { ss += g[k] * g[k]; nb++; }
    }
    norm = sqrt(nb ? ss / nb : 0.0) + 1e-30;
    for (k = 0; k < WHITEN_NB; k++) g[k] /= norm;
    for (k = 0; k < WHITEN_NFFT; k++) { re[k] = 0.0; im[k] = 0.0; }
    for (k = 0; k < WHITEN_NB; k++) re[k] = g[k];
    for (k = 1; k < WHITEN_NFFT / 2; k++) re[WHITEN_NFFT - k] = g[k];
    fftc_pow2(re, im, WHITEN_NFFT, 1);                 /* irfft */
    for (k = 0; k < WHITEN_TAPS; k++) {                /* roll by TAPS / 2, first TAPS, Hann */
        long src = ((k - WHITEN_TAPS / 2) % WHITEN_NFFT + WHITEN_NFFT) % WHITEN_NFFT;
        p->fir[k] = re[src] / WHITEN_NFFT * hanning(k, WHITEN_TAPS);
    }
    for (k = 0; k < OLS_NSZ; k++) { free(p->fhr[k]); free(p->fhi[k]); p->fhr[k] = p->fhi[k] = 0; }
}

void cca_free(cca *p)
{
    int k;
    if (!p) return;
    for (k = 0; k < OLS_NSZ; k++) { free(p->fhr[k]); free(p->fhi[k]); }
    free(p->psd); free(p->zr); free(p->zi); free(p->z); free(p->buf); free(p->flags); free(p->out);
    free(p->hann); free(p->wr); free(p->wi); free(p->nbx);
    free(p->upr); free(p->upi); free(p->dnr); free(p->dni); free(p->cr); free(p->ci); free(p->Sr); free(p->Si); free(p->cadv); free(p->cadbin);
    fftc_any_free(&p->nbf); fftc_any_free(&p->cadf);
    for (k = 0; k < CCA_MAXT; k++) { free(p->tc[k]); free(p->ts[k]); }
    free(p);
}

cca *cca_new(const cca_spec *s, double keep_s)
{
    cca *p = (cca *)calloc(1, sizeof(cca));
    long k, j;
    int ok = 1;
    if (!p) return 0;
    p->sp = *s; p->fs = s->fs; p->blk = (int)(GATE_S * s->fs);
    for (k = 0; k < WHITEN_NB; k++) {
        double f = (double)k * (1.0 / ((double)WHITEN_NFFT * (1.0 / (double)p->fs)));
        double lo = s->band[0] * 0.8 > 20.0 ? s->band[0] * 0.8 : 20.0, hi = 0.48 * p->fs < s->band[1] * 1.15 ? 0.48 * p->fs : s->band[1] * 1.15;
        p->band[k] = f >= lo && f <= hi;
    }
    p->psd = (double *)malloc(sizeof(double) * WHITEN_SPECTRA * WHITEN_NB);
    p->zr = (double *)malloc(sizeof(double) * OLS_MAX); p->zi = (double *)malloc(sizeof(double) * OLS_MAX);
    p->last_flag = -1000000000L;
    for (k = 0; k < s->nofdm; k++) {                    /* sorted distinct lags */
        int L = s->ofdm_n[k], dup = 0;
        for (j = 0; j < p->nlag; j++) if (p->lags[j] == L) dup = 1;
        if (!dup) p->lags[p->nlag++] = L;
    }
    for (k = 1; k < p->nlag; k++) for (j = k; j > 0 && p->lags[j] < p->lags[j - 1]; j--) { int t = p->lags[j]; p->lags[j] = p->lags[j - 1]; p->lags[j - 1] = t; }
    p->sps = s->have_chirp ? (long)pyround(s->chirp[2] * p->fs) : 0;
    p->hist = p->blk;
    for (k = 0; k < p->nlag; k++) if (p->lags[k] > p->hist) p->hist = p->lags[k];
    if (p->sps > p->hist) p->hist = p->sps;
    p->bufcap = p->hist + 8 * p->blk;
    p->buf = (double *)calloc((size_t)p->bufcap, sizeof(double));
    p->nbuf = p->hist;
    p->nflags = (long)(keep_s / GATE_S) + 8;
    p->flags = (unsigned char *)calloc((size_t)p->nflags, 1);
    p->hann = (double *)malloc(sizeof(double) * (size_t)p->blk);
    p->wr = (double *)malloc(sizeof(double) * (size_t)p->blk); p->wi = (double *)malloc(sizeof(double) * (size_t)p->blk);
    p->nbx = (double *)malloc(sizeof(double) * (size_t)p->blk);
    if (!p->psd || !p->zr || !p->zi || !p->buf || !p->flags || !p->hann || !p->wr || !p->wi || !p->nbx ||
        fftc_any_init(&p->nbf, p->blk) != 0) ok = 0;
    if (ok) for (k = 0; k < p->blk; k++) p->hann[k] = hanning(k, p->blk);
    if (ok && p->sps) {
        double f0 = s->chirp[0], f1 = s->chirp[1], T = s->chirp[2];
        p->upr = (double *)malloc(sizeof(double) * (size_t)p->sps); p->upi = (double *)malloc(sizeof(double) * (size_t)p->sps);
        p->dnr = (double *)malloc(sizeof(double) * (size_t)p->sps); p->dni = (double *)malloc(sizeof(double) * (size_t)p->sps);
        p->cr = (double *)malloc(sizeof(double) * (size_t)p->sps); p->ci = (double *)malloc(sizeof(double) * (size_t)p->sps);
        p->Sr = (double *)malloc(sizeof(double) * (size_t)p->sps); p->Si = (double *)malloc(sizeof(double) * (size_t)p->sps);
        p->cadv = (double *)malloc(sizeof(double) * (size_t)p->sps); p->cadbin = (unsigned char *)malloc((size_t)p->sps);
        if (!p->upr || !p->upi || !p->dnr || !p->dni || !p->cr || !p->ci || !p->Sr || !p->Si || !p->cadv || !p->cadbin ||
            fftc_any_init(&p->cadf, p->sps) != 0) ok = 0;
        else {
            long half = (p->sps - 1) / 2 + 1;
            double val = 1.0 / ((double)p->sps * (1.0 / (double)p->fs));
            for (k = 0; k < p->sps; k++) {
                double t = (double)k / p->fs, ph = 2.0 * M_PI * (f0 * t + 0.5 * (f1 - f0) / T * t * t), fb;
                p->upr[k] = cos(ph); p->upi[k] = -sin(ph);
                p->dnr[p->sps - 1 - k] = cos(ph); p->dni[p->sps - 1 - k] = -sin(ph);
                fb = (k < half ? (double)k : (double)(k - p->sps)) * val;    /* fftfreq */
                p->cadbin[k] = fabs(fb) <= 0.5 * fabs(f1 - f0);
            }
            p->hop = (long)pyround((double)p->sps / 2.0 / p->blk); if (p->hop < 1) p->hop = 1;
            p->hold = (long)ceil(2.0 * p->sps / p->blk) + 1;
            p->cad_last = -1000000000L;
            p->chirp_until = -1;
        }
    }
    for (k = 0; ok && k < s->ntones; k++) {
        p->tc[k] = (double *)malloc(sizeof(double) * (size_t)p->blk); p->ts[k] = (double *)malloc(sizeof(double) * (size_t)p->blk);
        if (!p->tc[k] || !p->ts[k]) { ok = 0; break; }
        for (j = 0; j < p->blk; j++) { double a = -2.0 * M_PI * s->tones[k] / p->fs * (double)j; p->tc[k][j] = cos(a); p->ts[k][j] = sin(a); }
    }
    p->tone_until = -1;
    if (!ok) { cca_free(p); return 0; }
    design(p, 0);
    return p;
}

long cca_n(const cca *p) { return p->n; }
int  cca_blk(const cca *p) { return p->blk; }

/* the noise estimator's view of x: one Hann spectrum per WHITEN_HOP, kept while nothing is flagged */
static void learn(cca *p, const float *x, long n)
{
    long i, k;
    for (i = 0; i < n; i++, p->g++) {
        long ph = p->g % WHITEN_HOP;
        int busy, any = 0;
        if (ph >= WHITEN_NFFT) continue;
        p->seg[ph] = x[i];
        if (ph != WHITEN_NFFT - 1) continue;
        for (k = 0; k < WHITEN_NFFT; k++) if (p->seg[k] != 0.0) { any = 1; break; }
        if (!any) continue;                            /* our own transmission is fed as zeros: not the room */
        busy = p->nblk - p->last_flag <= WHITEN_GUARD;
        if (busy && p->psd_n >= WHITEN_MIN && p->psd_dirty < WHITEN_STALE) { p->psd_dirty++; continue; }
        if (!busy) p->psd_dirty = 0;
        {
            double re[WHITEN_NFFT], im[WHITEN_NFFT], *row;
            int slot;
            for (k = 0; k < WHITEN_NFFT; k++) { re[k] = p->seg[k] * hanning(k, WHITEN_NFFT); im[k] = 0.0; }
            fftc_pow2(re, im, WHITEN_NFFT, 0);
            if (p->psd_n < WHITEN_SPECTRA) slot = (p->psd_head + p->psd_n++) % WHITEN_SPECTRA;
            else { slot = p->psd_head; p->psd_head = (p->psd_head + 1) % WHITEN_SPECTRA; }
            row = p->psd + (long)slot * WHITEN_NB;
            for (k = 0; k < WHITEN_NB; k++) row[k] = re[k] * re[k] + im[k] * im[k];
            p->psd_new++;
        }
    }
    if (p->psd_new >= WHITEN_REFRESH && p->psd_n >= WHITEN_MIN) {
        double med[WHITEN_NB], col[WHITEN_SPECTRA];
        int s;
        p->psd_new = 0;
        for (k = 0; k < WHITEN_NB; k++) {
            for (s = 0; s < p->psd_n; s++) col[s] = p->psd[(long)((p->psd_head + s) % WHITEN_SPECTRA) * WHITEN_NB + k];
            med[k] = median_inplace(col, p->psd_n);
        }
        design(p, med);
        p->whitened = 1;
    }
}

/* y = FIR(tail + x), valid part: len n, TAPS / 2 samples late.  Overlap-save at the push's own FFT size (one
   transform pair for a CS_BATCH push), the FIR's spectrum kept per size, as Presence._whiten keeps it per nfft. */
static int whiten(cca *p, const float *x, long n, double *y)
{
    long T = WHITEN_TAPS - 1, nz = T + n, i0, k, N = OLS_MIN, L;
    int sz = 0;
    double *fr, *fi;
    while (N < T + (n + 1) / 2 && N < OLS_MAX) { N <<= 1; sz++; }   /* the push in two segments of one transform */
    L = N - T;
    if (!p->fhr[sz]) {
        p->fhr[sz] = (double *)malloc(sizeof(double) * (size_t)N); p->fhi[sz] = (double *)malloc(sizeof(double) * (size_t)N);
        if (!p->fhr[sz] || !p->fhi[sz]) { free(p->fhr[sz]); free(p->fhi[sz]); p->fhr[sz] = p->fhi[sz] = 0; return -1; }
        for (k = 0; k < N; k++) { p->fhr[sz][k] = k < WHITEN_TAPS ? p->fir[k] : 0.0; p->fhi[sz][k] = 0.0; }
        fftc_pow2(p->fhr[sz], p->fhi[sz], N, 0);
    }
    fr = p->fhr[sz]; fi = p->fhi[sz];
    if (nz > p->zcap) {
        double *t = (double *)realloc(p->z, sizeof(double) * (size_t)nz);
        if (!t) return -1;
        p->z = t; p->zcap = nz;
    }
    memcpy(p->z, p->tail, sizeof(double) * (size_t)T);
    for (k = 0; k < n; k++) p->z[T + k] = x[k];
    for (i0 = 0; i0 < n; i0 += 2 * L) {             /* two real segments per complex transform: z1 + i z2 */
        long m1 = n - i0 < L ? n - i0 : L, i1 = i0 + L, m2 = i1 < n ? (n - i1 < L ? n - i1 : L) : 0;
        for (k = 0; k < N; k++) {
            p->zr[k] = i0 + k < nz ? p->z[i0 + k] : 0.0;
            p->zi[k] = m2 && i1 + k < nz ? p->z[i1 + k] : 0.0;
        }
        fftc_pow2(p->zr, p->zi, N, 0);
        for (k = 0; k < N; k++) {                    /* the FIR is real: Z H filters both halves at once */
            double a = p->zr[k] * fr[k] - p->zi[k] * fi[k], b = p->zr[k] * fi[k] + p->zi[k] * fr[k];
            p->zr[k] = a; p->zi[k] = b;
        }
        fftc_pow2(p->zr, p->zi, N, 1);
        for (k = 0; k < m1; k++) y[i0 + k] = p->zr[T + k] / N;
        for (k = 0; k < m2; k++) y[i1 + k] = p->zi[T + k] / N;
    }
    memcpy(p->tail, p->z + nz - T, sizeof(double) * (size_t)T);
    return 0;
}

static int top3_cmp(const void *a, const void *b) { return dcmp(b, a); }

/* CP autocorrelation over the last WIN_BLOCKS blocks, best lag; narrowband candidates rejected */
static int ofdm_block(cca *p, const double *blk)
{
    double e0 = 0.0, best = 0.0;
    int s, L;
    long k, nb;
    for (s = 0; s < p->nsums; s++) e0 += p->sums[s].e0;
    if (e0 > 0) {
        for (L = 0; L < p->nlag; L++) {
            double num = 0.0, el = 0.0;
            for (s = 0; s < p->nsums; s++) { num += p->sums[s].num[L]; el += p->sums[s].el[L]; }
            if (el > 0) { double c = num / sqrt(e0 * el); if (c > best) best = c; }
        }
    }
    p->metric = best;
    if (best < p->sp.ofdm_thr) return 0;
    for (k = 0; k < p->blk; k++) p->nbx[k] = blk[k] * p->hann[k];
    fftc_any_run(&p->nbf, p->nbx, 0, p->wr, p->wi);
    nb = p->blk / 2 + 1;
    {
        double tot = 0.0, top = 0.0;
        for (k = 0; k < nb; k++) { p->nbx[k] = p->wr[k] * p->wr[k] + p->wi[k] * p->wi[k]; tot += p->nbx[k]; }
        qsort(p->nbx, (size_t)nb, sizeof(double), top3_cmp);
        for (k = 0; k < 3 && k < nb; k++) top += p->nbx[k];
        return tot > 0 && top / tot < NARROW_TOP3;
    }
}

/* channel activity detection on the last symbol of audio; two hits within three half-symbols count */
static void cad(cca *p, const double *win, long b, unsigned char *out, long j)
{
    long k, nbin;
    double peak = 0.0;
    int r, any = 0;
    for (k = 0; k < p->sps; k++) if (win[k] != 0.0) { any = 1; break; }
    if (!any) return;
    for (r = 0; r < 2; r++) {
        const double *fr = r ? p->dnr : p->upr, *fi = r ? p->dni : p->upi;
        double mx = 0.0, m;
        for (k = 0; k < p->sps; k++) { p->cr[k] = win[k] * fr[k]; p->ci[k] = win[k] * fi[k]; }
        fftc_any_run(&p->cadf, p->cr, p->ci, p->Sr, p->Si);
        nbin = 0;
        for (k = 0; k < p->sps; k++) if (p->cadbin[k]) {
            double v = p->Sr[k] * p->Sr[k] + p->Si[k] * p->Si[k];
            p->cadv[nbin++] = v;
            if (v > mx) mx = v;
        }
        m = median_inplace(p->cadv, nbin);
        if (m > 0) { double q = mx / (m / log(2.0)); if (q > peak) peak = q; }
    }
    p->cad_peak = peak;
    if (peak < p->sp.chirp_thr) return;
    if (b - p->cad_last <= 3 * p->hop) {
        long first = p->cad_last - (long)ceil((double)p->sps / p->blk), bb, lo;
        p->chirp_until = b + p->hold;
        lo = first;
        if (p->nblk - p->nflags + 1 > lo) lo = p->nblk - p->nflags + 1;
        if (lo < 0) lo = 0;
        for (bb = lo; bb < p->nblk; bb++) p->flags[bb % p->nflags] |= CCA_CHIRP;   /* the burst began before it was confirmed */
        for (bb = first - p->nblk > 0 ? first - p->nblk : 0; bb < j; bb++) out[bb] |= CCA_CHIRP;
    }
    p->cad_last = b;
}

void cca_push(cca *p, const float *x, long n)
{
    long k, j, H = p->hist, blk = p->blk;
    if (n <= 0) return;
    learn(p, x, n);
    if (p->nbuf + n > p->bufcap) {
        long c = (p->nbuf + n) * 2;
        double *t = (double *)realloc(p->buf, sizeof(double) * (size_t)c);
        if (!t) return;
        p->buf = t; p->bufcap = c;
    }
    if (whiten(p, x, n, p->buf + p->nbuf) != 0) return;
    p->nbuf += n;
    p->n += n;
    k = (p->nbuf - H) / blk;
    if (k <= 0) return;
    if (k > p->outcap) {
        unsigned char *t = (unsigned char *)realloc(p->out, (size_t)k);
        if (!t) return;
        p->out = t; p->outcap = k;
    }
    memset(p->out, 0, (size_t)k);
    for (j = 0; j < k; j++) {
        const double *cur = p->buf + H + j * blk;
        long b = p->nblk + j, i;
        int f = 0, L;
        blksum *sm = &p->sums[(p->sumhead + p->nsums) % WIN_BLOCKS];
        if (p->nsums == WIN_BLOCKS) { sm = &p->sums[p->sumhead]; p->sumhead = (p->sumhead + 1) % WIN_BLOCKS; }
        else p->nsums++;
        sm->e0 = 0.0;
        for (i = 0; i < blk; i++) sm->e0 += cur[i] * cur[i];
        for (L = 0; L < p->nlag; L++) {
            const double *prev = cur - p->lags[L];
            double num = 0.0, el = 0.0;
            for (i = 0; i < blk; i++) { num += cur[i] * prev[i]; el += prev[i] * prev[i]; }
            sm->num[L] = num; sm->el[L] = el;
        }
        if (p->nlag && ofdm_block(p, cur)) f |= CCA_OFDM;
        if (p->sp.ntones && sm->e0 > 0) {                 /* Goertzel: one bin per pitch */
            double share = 0.0;
            for (L = 0; L < p->sp.ntones; L++) {
                double re = 0.0, im = 0.0, v;
                for (i = 0; i < blk; i++) { re += cur[i] * p->tc[L][i]; im += cur[i] * p->ts[L][i]; }
                v = 2.0 * (re * re + im * im);
                if (v > share) share = v;
            }
            if (share / ((double)blk * sm->e0) > TONE_SHARE) p->tone_until = b + (long)(TONE_HOLD_S / GATE_S);
        }
        if (b <= p->tone_until) f |= CCA_TONE;
        if (p->sps) {
            if ((b + 1) % p->hop == 0) cad(p, p->buf + H + (j + 1) * blk - p->sps, b, p->out, j);
            if (b <= p->chirp_until) f |= CCA_CHIRP;
        }
        p->out[j] |= (unsigned char)f;
        if (p->out[j]) p->last_flag = b;
    }
    for (j = 0; j < k; j++) {
        unsigned char o = p->out[j];
        p->flags[(p->nblk + j) % p->nflags] = o;
        if (o & CCA_OFDM) p->cnt_ofdm++;
        if (o & CCA_TONE) p->cnt_tone++;
        if (o & CCA_CHIRP) p->cnt_chirp++;
    }
    p->nblk += k;
    p->cnt_blocks += k;
    memmove(p->buf, p->buf + k * blk, sizeof(double) * (size_t)(p->nbuf - k * blk));
    p->nbuf -= k * blk;
}

long cca_flags(cca *p, long i0, long i1, long blk, unsigned char *out, long cap)
{
    long k, j, lo;
    if (blk <= 0) blk = p->blk;
    k = (i1 - i0) / blk;
    if (k <= 0) return 0;
    if (k > cap) k = cap;
    lo = p->nblk - p->nflags > 0 ? p->nblk - p->nflags : 0;
    for (j = 0; j < k; j++) {
        long mid = fdiv(i0 + blk / 2 + j * blk, p->blk);
        out[j] = mid < p->nblk && mid >= lo ? p->flags[mid % p->nflags] : 0;
    }
    return k;
}

int cca_busy(cca *p, double look_s)
{
    unsigned char f[256];
    long i0 = p->n - (long)(look_s * p->fs) - p->blk, i1 = p->n, k, j;
    while (i0 < i1) {                               /* in chunks: look_s may be long */
        long e = i0 + 256L * p->blk < i1 ? i0 + 256L * p->blk : i1;
        k = cca_flags(p, i0, e, p->blk, f, 256);
        for (j = 0; j < k; j++) if (f[j]) return 1;
        if (e == i1) break;
        i0 = e;
    }
    return 0;
}

void cca_stats(const cca *p, char *out)
{
    sprintf(out, "sense%s blocks=%ld ofdm=%ld tone=%ld chirp=%ld corr=%.2f cad=%.0f", p->whitened ? "" : " (not whitened yet)",
            p->cnt_blocks, p->cnt_ofdm, p->cnt_tone, p->cnt_chirp, p->metric, p->cad_peak);
}
