/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_mfrx.c -- css_decoder.decode_longsym_mf in C89, push-driven.  See css_mfrx.h.
 *
 * Every comment that explains WHY a constant or gate is what it is lives in css_decoder.py next to the
 * Python original; this file names the Python variable each piece stands for so the two can be read side
 * by side.  Sample indices are "abs": samples pushed into this decoder since it was made. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "css_mfrx.h"
#include "css_mf.h"
#include "css_fft.h"
#include "css_dec.h"
#include "rs255.h"

#define R_NEED 0
#define R_CONT 1
#define R_STOP 2

#define ST_ACQ 0
#define ST_TRK 1

#define HMAX 64                    /* mf_grid_hist (24) fits */

typedef struct { int n; void *mem; css_fft f; } fplan;

typedef struct {
    int nf, nr; long use;          /* nr: templates made so far, of 4 */
    fplan p;
    css_cpx *R[4];                 /* up, quad(up), down, quad(down): reversed templates, nf/2+1 bins */
    unsigned char *band;
} envc;

/* NoiseWhitener */
typedef struct {
    int    on, fs, nfft, ntap, hop, k, hist_n, update_n, nbin, nfr, fr0, since, conv_n, hc_ok;
    double max_range;
    float *win, *frames, *pend, *h, *tail, *ptmp, *ztmp, *P, *col;
    long   npend;
    unsigned char *band;
    fplan  psd, conv;
    css_cpx *pX, *Hc, *Zc;
    long   updates;
} whit;

/* one per-symbol matched filter result, by the absolute start of its window on the whitened stream */
#define MEMO_N 1024
typedef struct { long abs, pk; double c, snr, wpk; } mfmemo;

typedef struct {
    int    ok, seq, grid_on, pts, dd;
    double g0, gs;
    char   how[48];
} rsres;

struct cmf {
    cmf_cfg c;
    cmf_cb  cb;
    size_t  bytes;
    int     sps, gap, sps_eff, P, fsy, train, fperiod, track, decide, seg_M, seg_trim, hist_len, refit_every;
    int     acq_guard, confirm_slots, confirm_min, lv_syms, cad_tol, cad_max_miss, cad_reset_weak, runin;
    double  chase_floor, chase_ratio;
    int     chase_max, chase_hot, lost_syms, fold_syms, off_pos, off_neg, noffs, maxwin, chunk, crcb;
    int    *offs;
    long    rh_keep, retro_cap;
    double  acq_ratio, contrast, lv_tol, relock_min, lv_min_dur, bark_thr, pre_strong_frac, post_gap_thr,
            cstr_floor, cstr_k, fold_z, fold_weak, fit_floor, r_lo, r_hi, acq_min_snr, noise_db;
    float  *up, *dn;
    css_mf *mf;
    void   *mfmem;
    /* whole-buffer correlate (ChirpCorrelator.correlate + spec clip) */
    fplan   cp;
    int     cnf;
    css_cpx *cFu, *cFd, *cX, *cY;
    float  *ctmp;
    unsigned char *cband;
    /* tier-3 envelope templates */
    double *qup, *qdn;
    envc    ec[3];
    long    euse;
    whit    w;
    /* frame pipeline */
    css_enc_cfg g;
    rs255  *rs;
    void   *rsmem, *decw;
    size_t  decw_len;
    unsigned char *rawb, *rsout;
    float  *bconf;
    /* audio, whitened: abs [rlo, rlo + rn); rring the same span before the whitener, or 0 with it off */
    float  *ring, *rring;
    long    rlo, rn, rcap;
    float  *inb, *blk;
    long    ninb, fed, total, blk_n;   /* total: the audio the decoder may read, one block at a time up to ing */
    long    ing;                       /* audio in the ring: blocks pushed while it was stopped wait past total */
    int     yld;                       /* run stopped at the deadline: cmf_resume carries on */
    int     eos, done;
    /* twin: lead gets the same pushes just before this one; its whitened block and stage-A scan are taken */
    const cmf *lead;
    mfmemo *memo;                  /* MEMO_N slots, abs -1 = empty; a twin reads its lead's too */
    size_t  wbytes;                /* the whitener's share of bytes: a twin has none */
    int     wdelay, acq_on;
    long    acq_bs, acq_tot, acq_pk;
    double  acq_mx, acq_nref;
    /* acquisition */
    int     st, cand_on;
    long    buf_start, retro_len, cand_abs;
    double  cand_ratio;
    /* tracking */
    double  grid_t0, grid_sps;
    long    sym;
    int     ph;
    double  hk[HMAX], hp[HMAX];
    int     hn;
    double  conf_bg;
    int     state, frame_doubt, lost_run, weak_run, weak_after_eos, lv_seen, lv_pend_on;
    double  lv_pend;
    int     post_gap, barker_seen, last_pre_on, last_fr_on, tx_frames;
    long    last_pre_sym, fold_ok, last_fr_end;
    unsigned char *sbits; float *sconf; int sn;           /* stream_bits / stream_confs (last runin + P) */
    float  *snr; int snr_n;                                /* snr_log (last fsy + P + 8) */
    unsigned char *pb; float *pc; int pn;                  /* payload_b / payload_c */
    /* the symbol in progress (phases 1..3 resume it) */
    long    cur_found, cur_pred;
    double  cur_c, cur_snr;
    int     cur_bit, cur_strong, l_done, l_on, f_done;
    double  l_res;
    /* frame end in progress */
    int     fe_pipe, fe_ok, fe_seq, fe_rsfail, fe_rs, fe_end_d, fe_prev, chase_skip, fe_alias;
    long    fe_chase_sym;
    double  fe_snr;
    char    fe_how[48];
    unsigned char *fe_dat, *tmpdat;
    /* the time budget: past dl_end by dl_now, a tier-3 rescan yields and is re-entered at a later push */
    double  dl_end;
    double (*dl_now)(void);
    float  *ev_buf;                /* the envelope of the rescan in progress, kept between its re-entries */
    long    ev_a, ev_n, ev_cap;
    int     ev_on;
    int     es;                    /* the envelope in progress: its next transform, 0 = none; its spectra and outputs */
    css_cpx *eX;
    float  *et;
    int     rs_on, rs_live, rs_gi; /* a rescan that yielded: which, the grids it has tried, and the history start */
    long    rs_sym, rs_pin;        /* it read, held while it is re-entered so it reads the same audio */
    long    rs_k, rs_cap;          /* the next symbol of grid rs_gi; its bits, have flags and confs so far */
    unsigned char *rs_buf;
};

/* past the deadline cmf_deadline set */
static int over(const cmf *d) { return d->dl_now && d->dl_end > 0.0 && d->dl_now() >= d->dl_end; }

/* ------------------------------------------------------------------ small helpers */
static void *xal(cmf *d, size_t n)
{
    void *p = calloc(1, n ? n : 1);
    if (p) d->bytes += n;
    return p;
}

static void dlog(cmf *d, int level, const char *fmt, ...)
{
    char s[600];
    va_list ap;
    if (!d->cb.on_log) return;
    va_start(ap, fmt);
    vsprintf(s, fmt, ap);
    va_end(ap);
    d->cb.on_log(d->cb.user, level, s);
}

/* Python round(): half to even */
static long pyround(double x)
{
    double f = floor(x), r = x - f;
    if (r > 0.5) return (long)f + 1;
    if (r < 0.5) return (long)f;
    return fmod(f, 2.0) == 0.0 ? (long)f : (long)f + 1;
}

static int bitlen(long v) { int b = 0; while (v > 0) { b++; v >>= 1; } return b; }
static int pow2ceil(long v) { int p = 1; while (p < v) p <<= 1; return p; }

static double qsel_d(double *a, int n, int k)
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        double pv = a[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < pv) i++;
            while (a[j] > pv) j--;
            if (i <= j) { double t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
        }
        if (k <= j) hi = j; else if (k >= i) lo = i; else break;
    }
    return a[k];
}

static float qsel_f(float *a, long n, long k)
{
    long lo = 0, hi = n - 1;
    while (lo < hi) {
        float pv = a[(lo + hi) >> 1];
        long i = lo, j = hi;
        while (i <= j) {
            while (a[i] < pv) i++;
            while (a[j] > pv) j--;
            if (i <= j) { float t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
        }
        if (k <= j) hi = j; else if (k >= i) lo = i; else break;
    }
    return a[k];
}

/* np.median; a is scratch (reordered) */
static double med_d(double *a, int n)
{
    double x, y;
    if (n <= 0) return 0.0;
    if (n & 1) return qsel_d(a, n, n / 2);
    x = qsel_d(a, n, n / 2 - 1);
    y = qsel_d(a, n, n / 2);
    return 0.5 * (x + y);
}

static double med_f(float *a, long n)
{
    double x, y;
    if (n <= 0) return 0.0;
    if (n & 1) return qsel_f(a, n, n / 2);
    x = qsel_f(a, n, n / 2 - 1);
    y = qsel_f(a, n, n / 2);
    return 0.5 * (x + y);
}

/* median of src[0..n) without touching it */
static double med_fc(const float *src, long n)
{
    float *t;
    double m;
    if (n <= 0) return 0.0;
    t = (float *)malloc(sizeof(float) * (size_t)n);
    if (!t) return 0.0;
    memcpy(t, src, sizeof(float) * (size_t)n);
    m = med_f(t, n);
    free(t);
    return m;
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static long argmax_f(const float *a, long lo, long hi)
{
    long i, j = lo;
    for (i = lo + 1; i < hi; i++) if (a[i] > a[j]) j = i;
    return j;
}

static int fplan_get(cmf *d, fplan *p, int n)
{
    size_t ws;
    if (p->n == n && p->mem) return 0;
    free(p->mem); p->mem = 0; p->n = 0;
    ws = css_fft_workspace(n);
    p->mem = malloc(ws);
    if (!p->mem || css_fft_init(&p->f, n, p->mem, ws) != 0) { free(p->mem); p->mem = 0; return -1; }
    (void)d;
    p->n = n;
    return 0;
}

/* css_decoder.spec_clip (bin_hz None -> 24000 / (nbin - 1), as Python) */
static void spec_clip(css_cpx *X, int nbin, const unsigned char *band, double k)
{
    int i, d, nb = 0, B, j0;
    float *mag, *bsc;
    double bin_hz;
    if (k <= 0.0 || !band) return;
    for (i = 0; i < nbin; i++) if (band[i]) nb++;
    if (nb < 4) return;
    mag = (float *)malloc(sizeof(float) * (size_t)nbin * 2);
    if (!mag) return;
    bsc = mag + nbin;
    for (i = 0; i < nbin; i++) mag[i] = (float)sqrt((double)X[i].re * X[i].re + (double)X[i].im * X[i].im);
    bin_hz = 24000.0 / (double)(nbin - 1);
    B = (int)(200.0 / bin_hz + 0.5);
    if (B < 8) B = 8;
    i = 0;
    while (i < nbin) {
        int cnt = 0, kk;
        double ref, lim;
        while (i < nbin && !band[i]) i++;
        j0 = i;
        for (kk = i; kk < nbin && cnt < B; kk++) if (band[kk]) bsc[cnt++] = mag[kk];
        if (cnt == 0) break;
        ref = med_f(bsc, cnt);
        lim = k * (ref + 1e-30);
        cnt = 0;
        for (kk = j0; kk < nbin && cnt < B; kk++) {
            double sm = 0.0;
            if (!band[kk]) continue;
            cnt++;
            for (d = -2; d <= 2; d++) {
                int j = kk - d;
                if (j < 0) j += nbin; else if (j >= nbin) j -= nbin;
                if (mag[j] > sm) sm = mag[j];
            }
            if (sm > lim) {
                float gg = (float)(lim / (sm + 1e-30));
                X[kk].re *= gg; X[kk].im *= gg;
            }
        }
        i = kk;
    }
    free(mag);
}

/* _band_bins: >= -20 dB of the template spectrum's peak */
static void band_bins(const css_cpx *F, int nbin, unsigned char *band)
{
    int i;
    double mx = 0.0, v;
    for (i = 0; i < nbin; i++) { v = (double)F[i].re * F[i].re + (double)F[i].im * F[i].im; if (v > mx) mx = v; }
    for (i = 0; i < nbin; i++) {
        v = (double)F[i].re * F[i].re + (double)F[i].im * F[i].im;
        band[i] = (unsigned char)(sqrt(v) >= 0.1 * sqrt(mx));
    }
}

/* ------------------------------------------------------------------ mixed-radix DFT (init only: _quad) */
typedef struct { double re, im; } dcpx;

static void dft_rec(const dcpx *in, long stride, dcpx *out, long n, int sgn)
{
    long p, m, r, k, q;
    dcpx *tmp;
    if (n == 1) { out[0] = in[0]; return; }
    for (p = 2; p * p <= n; p++) if (n % p == 0) break;
    if (n % p != 0) p = n;
    m = n / p;
    tmp = (dcpx *)malloc(sizeof(dcpx) * (size_t)n);
    if (!tmp) return;
    for (r = 0; r < p; r++) dft_rec(in + r * stride, stride * p, tmp + r * m, m, sgn);
    for (k = 0; k < m; k++)
        for (q = 0; q < p; q++) {
            long kk = k + q * m;
            double sr = 0.0, si = 0.0;
            for (r = 0; r < p; r++) {
                double a = sgn * 2.0 * 3.14159265358979323846 * (double)((r * kk) % n) / (double)n;
                double c = cos(a), s = sin(a);
                const dcpx *y = &tmp[r * m + k];
                sr += y->re * c - y->im * s;
                si += y->re * s + y->im * c;
            }
            out[kk].re = sr; out[kk].im = si;
        }
    free(tmp);
}

/* _quad(r): imag(ifft(fft(r) * h)), the analytic signal's quadrature */
static int quad(const float *r, long n, double *out)
{
    dcpx *a = (dcpx *)malloc(sizeof(dcpx) * (size_t)n * 2), *b;
    long i;
    if (!a) return -1;
    b = a + n;
    memset(a, 0, sizeof(dcpx) * (size_t)n * 2);
    for (i = 0; i < n; i++) { a[i].re = r[i]; a[i].im = 0.0; }
    dft_rec(a, 1, b, n, -1);
    for (i = 0; i < n; i++) {
        double hh = 0.0;
        if (i == 0) hh = 1.0;
        else if (i < (n + 1) / 2) hh = 2.0;
        else if ((n % 2) == 0 && i == n / 2) hh = 1.0;
        b[i].re *= hh; b[i].im *= hh;
    }
    dft_rec(b, 1, a, n, 1);
    for (i = 0; i < n; i++) out[i] = a[i].im / (double)n;
    free(a);
    return 0;
}

/* ------------------------------------------------------------------ NoiseWhitener */
static int wh_init(cmf *d, whit *w, int fs, double f_min, double f_max, double hist_s)
{
    int i;
    w->fs = fs; w->nfft = 2048; w->ntap = 513 | 1; w->hop = w->nfft / 2; w->nbin = w->nfft / 2 + 1;
    w->k = (int)pyround(100.0 / ((double)fs / w->nfft)); if (w->k < 1) w->k = 1;
    w->hist_n = (int)(hist_s * fs / w->hop); if (w->hist_n < 4) w->hist_n = 4;
    w->update_n = (int)(0.5 * fs / w->hop); if (w->update_n < 1) w->update_n = 1;
    w->max_range = pow(10.0, 40.0 / 20.0);
    w->win = (float *)xal(d, sizeof(float) * (size_t)w->nfft);
    w->band = (unsigned char *)xal(d, (size_t)w->nbin);
    w->frames = (float *)xal(d, sizeof(float) * (size_t)w->hist_n * w->nbin);
    w->pend = (float *)xal(d, sizeof(float) * (size_t)(w->nfft + 8));
    w->h = (float *)xal(d, sizeof(float) * (size_t)w->ntap);
    w->tail = (float *)xal(d, sizeof(float) * (size_t)w->ntap);
    w->ptmp = (float *)xal(d, sizeof(float) * (size_t)w->nfft);
    w->pX = (css_cpx *)xal(d, sizeof(css_cpx) * (size_t)w->nbin);
    w->P = (float *)xal(d, sizeof(float) * (size_t)w->nbin * 2);
    w->col = (float *)xal(d, sizeof(float) * (size_t)w->hist_n);
    if (!w->win || !w->band || !w->frames || !w->pend || !w->h || !w->tail || !w->ptmp || !w->pX || !w->P || !w->col)
        return -1;
    if (fplan_get(d, &w->psd, w->nfft) != 0) return -1;
    for (i = 0; i < w->nfft; i++) w->win[i] = (float)(0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * i / (w->nfft - 1)));
    for (i = 0; i < w->nbin; i++) {
        double f = (double)i * fs / w->nfft;
        w->band[i] = (unsigned char)(f >= f_min && f <= f_max);
    }
    w->h[w->ntap / 2] = 1.0f;
    w->on = 1;
    return 0;
}

static void wh_free(whit *w)
{
    free(w->win); free(w->band); free(w->frames); free(w->pend); free(w->h); free(w->tail); free(w->ptmp);
    free(w->pX); free(w->P); free(w->col); free(w->psd.mem); free(w->conv.mem); free(w->Hc); free(w->Zc); free(w->ztmp);
}

static void wh_update(whit *w)
{
    int b, i, j, nb = 0, any = 0, k = w->k, sh = (w->k - 1) / 2;
    float *P = w->P, *Ps = w->P + w->nbin;
    double mx = 0.0, sumP = 0.0, g, fl;
    css_cpx *H;
    float *hf;
    for (b = 0; b < w->nbin; b++) {
        for (i = 0; i < w->nfr; i++) w->col[i] = w->frames[(size_t)i * w->nbin + b];
        P[b] = (float)med_f(w->col, w->nfr);
    }
    for (i = 0; i < w->nbin; i++) {           /* np.convolve(P, ones(k)/k, mode="same") */
        double s = 0.0;
        for (j = 0; j < k; j++) { int q = i + sh - j; if (q >= 0 && q < w->nbin) s += P[q]; }
        Ps[i] = (float)(s / k);
    }
    for (b = 0; b < w->nbin; b++) if (w->band[b]) { nb++; if (Ps[b] > 0.0f) any = 1; if (Ps[b] > mx) mx = Ps[b]; }
    if (!any) return;                         /* digital silence: keep what we have */
    fl = mx / (w->max_range * w->max_range);
    H = (css_cpx *)calloc((size_t)w->nbin, sizeof(css_cpx));
    hf = (float *)malloc(sizeof(float) * (size_t)w->nfft);
    if (!H || !hf) { free(H); free(hf); return; }
    for (b = 0; b < w->nbin; b++) if (w->band[b]) { double pb = Ps[b] > fl ? Ps[b] : fl; sumP += pb; H[b].re = (float)(1.0 / sqrt(pb)); }
    g = sqrt(sumP / (double)nb);              /* sum(Pb * H^2) = number of band bins */
    for (b = 0; b < w->nbin; b++) H[b].re = (float)(H[b].re * g);
    css_irfft(&w->psd.f, H, hf);
    for (i = 0; i < w->ntap; i++) {
        int q = i - w->ntap / 2;
        double hw = 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * i / (w->ntap - 1));
        if (q < 0) q += w->nfft;
        w->h[i] = (float)(hf[q] * hw);
    }
    free(H); free(hf);
    w->hc_ok = 0;
    w->updates++;
}

/* the PSD half of NoiseWhitener.process: frames of nfft every hop, the filter redesigned every update_n */
static void wh_psd(whit *w, const float *x, long n)
{
    long i;
    int b, slot;
    while (n > 0 && w->npend + n >= w->nfft) {
        long take = w->nfft - w->npend;
        memcpy(w->pend + w->npend, x, sizeof(float) * (size_t)take);
        x += take; n -= take;
        for (i = 0; i < w->nfft; i++) w->ptmp[i] = w->pend[i] * w->win[i];
        css_rfft(&w->psd.f, w->ptmp, w->pX);
        if (w->nfr < w->hist_n) slot = (w->fr0 + w->nfr++) % w->hist_n;
        else { slot = w->fr0; w->fr0 = (w->fr0 + 1) % w->hist_n; }
        for (b = 0; b < w->nbin; b++)
            w->frames[(size_t)slot * w->nbin + b] = w->pX[b].re * w->pX[b].re + w->pX[b].im * w->pX[b].im;
        memmove(w->pend, w->pend + w->hop, sizeof(float) * (size_t)(w->nfft - w->hop));
        w->npend = w->nfft - w->hop;
        w->since++;
        if (w->since >= w->update_n && w->nfr >= (w->hist_n < w->fs / w->hop ? w->hist_n : w->fs / w->hop)) {
            w->since = 0;
            wh_update(w);
        }
    }
    if (n > 0) { memcpy(w->pend + w->npend, x, sizeof(float) * (size_t)n); w->npend += n; }
}

/* the FIR over one block (after wh_process has updated the PSD with it) */
static int wh_fir(cmf *d, whit *w, const float *x, long n, float *y)
{
    long zn = w->ntap - 1 + n, i;
    int cn = pow2ceil(zn + w->ntap);
    if (cn != w->conv_n) {
        free(w->Hc); free(w->Zc); free(w->ztmp);
        w->Hc = (css_cpx *)malloc(sizeof(css_cpx) * (size_t)(cn / 2 + 1));
        w->Zc = (css_cpx *)malloc(sizeof(css_cpx) * (size_t)(cn / 2 + 1));
        w->ztmp = (float *)malloc(sizeof(float) * (size_t)cn);
        if (!w->Hc || !w->Zc || !w->ztmp || fplan_get(d, &w->conv, cn) != 0) { w->conv_n = 0; return -1; }
        w->conv_n = cn; w->hc_ok = 0;
    }
    if (!w->hc_ok) {
        for (i = 0; i < cn; i++) w->ztmp[i] = i < w->ntap ? w->h[i] : 0.0f;
        css_rfft(&w->conv.f, w->ztmp, w->Hc);
        w->hc_ok = 1;
    }
    for (i = 0; i < cn; i++) w->ztmp[i] = i < w->ntap - 1 ? w->tail[i] : i < zn ? x[i - (w->ntap - 1)] : 0.0f;
    /* new tail: the last ntap-1 samples of z */
    for (i = 0; i < w->ntap - 1; i++) w->tail[i] = w->ztmp[zn - (w->ntap - 1) + i];
    css_rfft(&w->conv.f, w->ztmp, w->Zc);
    for (i = 0; i < cn / 2 + 1; i++) {
        float a = w->Zc[i].re, b = w->Zc[i].im, c = w->Hc[i].re, e = w->Hc[i].im;
        w->Zc[i].re = a * c - b * e; w->Zc[i].im = a * e + b * c;
    }
    css_irfft(&w->conv.f, w->Zc, w->ztmp);
    for (i = 0; i < n; i++) y[i] = w->ztmp[w->ntap - 1 + i];
    return 0;
}

/* ------------------------------------------------------------------ audio */
static long rh_lo(const cmf *d)
{
    long t = d->total - d->rh_keep;
    t = t > 0 ? (t / d->sps_eff) * d->sps_eff : 0;
    return d->rs_on && d->rs_pin < t ? d->rs_pin : t;
}

/* _rh_slice: [a, b) clipped to what the history holds; returns the length (0 = None), *a0 its start */
static long rh_slice(const cmf *d, long a, long b, long *a0, const float **x)
{
    long lo = rh_lo(d);
    if (a < lo) a = lo;
    if (a < d->rlo) a = d->rlo;
    if (b > d->total) b = d->total;
    *a0 = a;
    *x = 0;
    if (b <= a) return 0;
    *x = d->ring + (a - d->rlo);
    return b - a;
}

static const float *at(const cmf *d, long abs_) { return d->ring + (abs_ - d->rlo); }

/* _raw_slice: the audio before the whitener for [a, b) of the whitened stream, its delay taken out.  The
 * whitener's gain follows its own spectrum estimate, which changes as a burst fills its 8 s history (one clean
 * frame's whitened symbol energy climbs 4x after white noise, 22x after exact silence), so energy comparisons
 * across a frame are made here. */
static long raw_slice(const cmf *d, long a, long b, long *a0, const float **x)
{
    long dl, n;
    if (!d->rring) return rh_slice(d, a, b, a0, x);
    dl = d->wdelay;
    n = rh_slice(d, a - dl, b - dl, a0, x);
    if (n) *x = d->rring + (*a0 - d->rlo);
    *a0 += dl;
    return n;
}

static int ring_append(cmf *d, const float *x, const float *raw, long n)
{
    long keep = rh_lo(d), lo2 = d->buf_start - (d->st == ST_ACQ ? d->retro_len : 0);
    if (lo2 < keep) keep = lo2;
    if (keep > d->total) keep = d->total;
    if (d->rn + n > d->rcap && keep > d->rlo) {
        long drop = keep - d->rlo;
        if (drop > d->rn) drop = d->rn;
        memmove(d->ring, d->ring + drop, sizeof(float) * (size_t)(d->rn - drop));
        if (d->rring) memmove(d->rring, d->rring + drop, sizeof(float) * (size_t)(d->rn - drop));
        d->rn -= drop; d->rlo += drop;
    }
    if (d->rn + n > d->rcap) {
        long nc = d->rcap * 2 > d->rn + n ? d->rcap * 2 : d->rn + n + d->sps_eff;
        float *r = (float *)realloc(d->ring, sizeof(float) * (size_t)nc);
        if (!r) return -1;
        d->bytes += (size_t)(nc - d->rcap) * sizeof(float);
        d->ring = r;
        if (d->rring) {
            r = (float *)realloc(d->rring, sizeof(float) * (size_t)nc);
            if (!r) return -1;
            d->bytes += (size_t)(nc - d->rcap) * sizeof(float);
            d->rring = r;
        }
        d->rcap = nc;
    }
    memcpy(d->ring + d->rn, x, sizeof(float) * (size_t)n);
    if (d->rring) memcpy(d->rring + d->rn, raw, sizeof(float) * (size_t)n);
    d->rn += n;
    d->ing += n;
    return 0;
}

/* ------------------------------------------------------------------ matched filters */
static void mfsym(cmf *d, const float *win, double *c, long *pk, double *snr, double *wpk)
{
    css_mf_out o;
    if (css_mf_run(d->mf, win, d->sps + 2 * d->track, d->sps + d->track, &o) != 0) {
        *c = 0.0; *pk = d->sps + d->track; *snr = -60.0; *wpk = 0.0; return;
    }
    *c = o.conf; *pk = o.peak; *snr = o.snr_db; *wpk = o.winner_pk;
}

/* mfsym on the window starting at abs: the stream there never changes, so a result once made is kept, here or in
   the lead's memo, whose ring holds the same audio */
/* 1 = computed, 0 = read from a memo */
static int mfsym_at(cmf *d, long abs_, double *c, long *pk, double *snr, double *wpk)
{
    unsigned long h = ((unsigned long)abs_ * 2654435761UL) >> 7;
    const mfmemo *e = d->memo ? &d->memo[h % MEMO_N] : 0;
    if (!(e && e->abs == abs_) && d->lead && d->lead->memo) e = &d->lead->memo[h % MEMO_N];
    if (e && e->abs == abs_) { *c = e->c; *pk = e->pk; *snr = e->snr; *wpk = e->wpk; return 0; }
    mfsym(d, at(d, abs_), c, pk, snr, wpk);
    if (d->memo) {
        mfmemo *w = &d->memo[h % MEMO_N];
        w->abs = abs_; w->pk = *pk; w->c = *c; w->snr = *snr; w->wpk = *wpk;
    }
    return 1;
}

/* _correlate(x): max(|up MF|, |down MF|), spectrally clipped; returns the output length */
static long correlate(cmf *d, const float *x, long n, float *comb)
{
    long m = n < d->cnf ? n : d->cnf, i;
    int nb = d->cnf / 2 + 1;
    for (i = 0; i < d->cnf; i++) d->ctmp[i] = i < m ? x[i] : 0.0f;
    css_rfft(&d->cp.f, d->ctmp, d->cX);
    spec_clip(d->cX, nb, d->cband, 2.0);
    for (i = 0; i < nb; i++) {
        float a = d->cX[i].re, b = d->cX[i].im;
        d->cY[i].re = a * d->cFu[i].re - b * d->cFu[i].im; d->cY[i].im = a * d->cFu[i].im + b * d->cFu[i].re;
    }
    css_irfft(&d->cp.f, d->cY, d->ctmp);
    for (i = 0; i < m; i++) comb[i] = (float)fabs(d->ctmp[i]);
    for (i = 0; i < nb; i++) {
        float a = d->cX[i].re, b = d->cX[i].im;
        d->cY[i].re = a * d->cFd[i].re - b * d->cFd[i].im; d->cY[i].im = a * d->cFd[i].im + b * d->cFd[i].re;
    }
    css_irfft(&d->cp.f, d->cY, d->ctmp);
    for (i = 0; i < m; i++) { float v = (float)fabs(d->ctmp[i]); if (v > comb[i]) comb[i] = v; }
    return m;
}

/* CFAR noise reference: median of comb outside [peak - guard, peak + guard) */
static double cfar_ref(const float *comb, long n, long pk, int guard)
{
    float *t = (float *)malloc(sizeof(float) * (size_t)(n > 0 ? n : 1));
    long i, m = 0, lo = pk - guard > 0 ? pk - guard : 0, hi = pk + guard;
    double r;
    if (!t) return 1.0;
    for (i = 0; i < n; i++) if (i < lo || i >= hi) t[m++] = comb[i];
    if (m == 0) { memcpy(t, comb, sizeof(float) * (size_t)n); m = n; }
    r = med_f(t, m) + 1e-9;
    free(t);
    return r;
}

/* the template cache entry for nf, made or reused; its templates are made by env_tmpl */
static envc *env_slot(cmf *d, int nf)
{
    int i, j, best = 0;
    envc *e;
    for (i = 0; i < 3; i++) if (d->ec[i].nf == nf) { d->ec[i].use = ++d->euse; return &d->ec[i]; }
    for (i = 1; i < 3; i++) if (d->ec[i].use < d->ec[best].use) best = i;
    e = &d->ec[best];
    for (j = 0; j < 4; j++) { free(e->R[j]); e->R[j] = 0; }
    free(e->band); e->band = 0; e->nf = 0; e->nr = 0;
    if (fplan_get(d, &e->p, nf) != 0) return 0;
    e->band = (unsigned char *)malloc((size_t)(nf / 2 + 1));
    if (!e->band) return 0;
    e->nf = nf; e->use = ++d->euse;
    return e;
}

/* the next of e's 4 templates; the band comes from the first.  0 ok */
static int env_tmpl(cmf *d, envc *e)
{
    int i, j = e->nr, nf = e->nf, nb = nf / 2 + 1;
    float *tmp = (float *)malloc(sizeof(float) * (size_t)nf);
    e->R[j] = (css_cpx *)malloc(sizeof(css_cpx) * (size_t)nb);
    if (!tmp || !e->R[j]) { free(tmp); return -1; }
    for (i = 0; i < nf; i++) {
        float v = 0.0f;
        if (i < d->sps) {
            int q = d->sps - 1 - i;
            v = j == 0 ? d->up[q] : j == 1 ? (float)d->qup[q] : j == 2 ? d->dn[q] : (float)d->qdn[q];
        }
        tmp[i] = v;
    }
    css_rfft(&e->p.f, tmp, e->R[j]);
    if (j == 0) band_bins(e->R[0], nb, e->band);
    free(tmp);
    e->nr++;
    return 0;
}

static void env_drop(cmf *d) { free(d->eX); free(d->et); d->eX = 0; d->et = 0; d->es = 0; }

/* _envelope one transform a call: a template, the forward spectrum, or one of the 4 matched filters.  1 = env[n]
   done, 0 = call again with the same audio, -1 = out of memory.  Same arithmetic in the same order as one pass */
static int env_step(cmf *d, const float *x, long n, float *env)
{
    int nf = 1 << bitlen(n + d->sps - 1), nb = nf / 2 + 1, j, q;
    long i;
    envc *e = env_slot(d, nf);
    css_cpx *X, *Y;
    float *t0, *t1;
    if (!e) { env_drop(d); return -1; }
    if (e->nr < 4) { if (env_tmpl(d, e) != 0) { env_drop(d); return -1; } return 0; }
    if (d->es == 0) {
        env_drop(d);
        d->eX = (css_cpx *)malloc(sizeof(css_cpx) * (size_t)nb * 2);
        d->et = (float *)malloc(sizeof(float) * (size_t)nf * 2);
        if (!d->eX || !d->et) { env_drop(d); return -1; }
        for (i = 0; i < nf; i++) d->et[i] = i < n ? x[i] : 0.0f;
        css_rfft(&e->p.f, d->et, d->eX);
        spec_clip(d->eX, nb, e->band, 2.0);
        d->es = 1;
        return 0;
    }
    X = d->eX; Y = X + nb; t0 = d->et; t1 = t0 + nf;
    q = (d->es - 1) % 2; j = (d->es - 1) / 2 * 2;   /* es 1..4: up, quad(up), down, quad(down) */
    {
        const css_cpx *R = e->R[j + q];
        float *t = q ? t1 : t0;
        for (i = 0; i < nb; i++) {
            float a = X[i].re, b = X[i].im;
            Y[i].re = a * R[i].re - b * R[i].im; Y[i].im = a * R[i].im + b * R[i].re;
        }
        css_irfft(&e->p.f, Y, t);
    }
    if (q)
        for (i = 0; i < n; i++) {
            float v = (float)sqrt((double)t0[i] * t0[i] + (double)t1[i] * t1[i]);
            if (j == 0 || v > env[i]) env[i] = v;
        }
    if (++d->es < 5) return 0;
    env_drop(d);
    return 1;
}

/* _envelope(x) folded to max(|analytic up MF|, |analytic down MF|); env[n], in one go.  0 ok */
static int envelope(cmf *d, const float *x, long n, float *env)
{
    int r;
    while ((r = env_step(d, x, n, env)) == 0) ;
    return r < 0 ? -1 : 0;
}

/* ------------------------------------------------------------------ frame pipeline */
/* the frame pipeline for geometry g, whose CRC goes out XORed with xr, as css_fec.crc_mask */
static int pipe_geom(cmf *d, const css_enc_cfg *g, unsigned long xr, const unsigned char *bits, const float *conf,
                     int *seq, unsigned char *dat, int *rs_fail)
{
    int nraw, s = 0, ok, q, chunk = g->chunk_size, crcb = g->crc_bytes ? g->crc_bytes : 4, need = 1 + chunk + crcb;
    unsigned char *raw;
    *seq = 0; *rs_fail = 0;
    memset(dat, 0, (size_t)chunk);
    nraw = css_dec_raw(g, bits, conf, g->frame_symbols, d->c.pre[d->P - 1], d->decw, d->decw_len,
                       d->rawb, d->g.base_bits / 8 + 8, d->bconf);
    if (nraw < 0) return 0;
    raw = d->rawb;
    if (d->rs) {
        int errc = 0, got = rs255_decode(d->rs, d->rawb, nraw, d->rsout, d->g.base_bits / 8 + 8, &errc);
        if (got < 0) { *rs_fail = 1; return 0; }
        raw = d->rsout; nraw = got;
    }
    if (nraw < need) return 0;
    for (q = 0; q < crcb; q++) raw[1 + chunk + q] ^= (unsigned char)((xr >> (8 * (crcb - 1 - q))) & 0xFF);
    ok = css_check_crc_n(raw, nraw, chunk, crcb, &s) == 1;
    *seq = ok ? s : raw[0];
    memcpy(dat, raw + 1, (size_t)chunk);
    return ok;
}

static int pipeline(cmf *d, const unsigned char *bits, const float *conf, int *seq, unsigned char *dat, int *rs_fail)
{
    return pipe_geom(d, &d->g, d->c.crc_xor, bits, conf, seq, dat, rs_fail);
}

/* a failed frame whose head is a valid frame of the alias geometry, the short one: see cmf_cfg.alias_on */
static int alias_frame(cmf *d, const unsigned char *bits, const float *conf)
{
    int seq, rsf;
    unsigned char tmp[256];
    if (!d->c.alias_on || d->c.alias_xor == d->c.crc_xor || d->c.alias.frame_symbols >= d->fsy
        || d->c.alias.chunk_size > (int)sizeof tmp)
        return 0;
    return pipe_geom(d, &d->c.alias, d->c.alias_xor, bits, conf, &seq, tmp, &rsf);
}

/* ------------------------------------------------------------------ grid fits */
static void line_fit(const double *k, const double *p, const unsigned char *keep, int n, double *c0, double *c1)
{
    int i, m = 0;
    double km = 0.0, pm = 0.0, sxx = 0.0, sxy = 0.0;
    for (i = 0; i < n; i++) if (!keep || keep[i]) { km += k[i]; pm += p[i]; m++; }
    if (m == 0) { *c0 = 0.0; *c1 = 0.0; return; }
    km /= m; pm /= m;
    for (i = 0; i < n; i++) if (!keep || keep[i]) { sxx += (k[i] - km) * (k[i] - km); sxy += (k[i] - km) * (p[i] - pm); }
    *c1 = sxx > 0.0 ? sxy / sxx : 0.0;
    *c0 = pm - *c1 * km;
}

/* _robust_line: 0 = None; else c0, c1, se1, keep[] */
static int robust_line(const double *ks, const double *ps, int n, double floor_, int min_keep,
                       double *c0, double *c1, double *se1, unsigned char *keep)
{
    unsigned char nk[256];
    double r[256], t[256], med, mad, sxx = 0.0, km = 0.0, sig = 0.0;
    int i, it, cnt, m;
    if (n > 256 || n < 2) return 0;
    for (i = 0; i < n; i++) keep[i] = 1;
    for (it = 0; it < 4; it++) {
        line_fit(ks, ps, keep, n, c0, c1);
        for (i = 0; i < n; i++) r[i] = ps[i] - (*c0 + *c1 * ks[i]);
        for (i = 0, m = 0; i < n; i++) if (keep[i]) t[m++] = r[i];
        med = med_d(t, m);
        for (i = 0, m = 0; i < n; i++) if (keep[i]) t[m++] = fabs(r[i] - med);
        mad = 1.4826 * med_d(t, m);
        for (i = 0, cnt = 0; i < n; i++) { nk[i] = (unsigned char)(fabs(r[i] - med) <= (3.0 * mad > floor_ ? 3.0 * mad : floor_)); cnt += nk[i]; }
        if (cnt < min_keep) return 0;
        if (!memcmp(nk, keep, (size_t)n)) break;
        memcpy(keep, nk, (size_t)n);
    }
    line_fit(ks, ps, keep, n, c0, c1);
    for (i = 0, m = 0; i < n; i++) if (keep[i]) { km += ks[i]; m++; }
    km /= m;
    for (i = 0; i < n; i++) if (keep[i]) {
        double e = ps[i] - (*c0 + *c1 * ks[i]);
        sxx += (ks[i] - km) * (ks[i] - km); sig += e * e;
    }
    sxx += 1e-12;
    sig = sqrt(sig / (m - 2 > 1 ? m - 2 : 1));
    *se1 = (sig > 1.0 ? sig : 1.0) / sqrt(sxx);
    return 1;
}

static void hist_push(cmf *d, double k, double p)
{
    if (d->hn == d->hist_len) {
        memmove(d->hk, d->hk + 1, sizeof(double) * (size_t)(d->hn - 1));
        memmove(d->hp, d->hp + 1, sizeof(double) * (size_t)(d->hn - 1));
        d->hn--;
    }
    d->hk[d->hn] = k; d->hp[d->hn] = p; d->hn++;
}

static double clipd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

static void refit(cmf *d)
{
    double c0, c1, se, ks[HMAX], ps[HMAX];
    unsigned char kp[256];
    int n = d->hn, i;
    if (n < 2 || n > HMAX) return;
    for (i = 0; i < HMAX; i++) { ks[i] = i < n ? d->hk[i] : 0.0; ps[i] = i < n ? d->hp[i] : 0.0; }
    if (!robust_line(ks, ps, n, d->fit_floor, 4, &c0, &c1, &se, kp)) {
        double r[HMAX], mean = 0.0, sd = 0.0, thr;
        unsigned char km[HMAX];
        int cnt = 0;
        line_fit(ks, ps, 0, n, &c0, &c1);
        for (i = 0; i < n; i++) { r[i] = ps[i] - (c0 + c1 * ks[i]); mean += r[i]; }
        mean /= n;
        for (i = 0; i < n; i++) sd += (r[i] - mean) * (r[i] - mean);
        sd = sqrt(sd / n);
        thr = d->track * 0.5 > 3.0 * sd + 1.0 ? d->track * 0.5 : 3.0 * sd + 1.0;
        for (i = 0; i < n; i++) { km[i] = (unsigned char)(fabs(r[i]) <= thr); cnt += km[i]; }
        if (cnt >= 4) line_fit(ks, ps, km, n, &c0, &c1);
    }
    d->grid_sps = clipd(c1, d->sps_eff * 0.98, d->sps_eff * 1.02);
    d->grid_t0 = c0;
}

/* ------------------------------------------------------------------ re-phase scans */
static long lost_need(const cmf *d)
{
    return (long)(d->grid_t0 + d->sym * d->grid_sps) + d->sps_eff / 2;
}

/* _lost_scan: 1 and *delta when a strong, consistent train sits off the grid */
static int lost_scan(cmf *d, double *delta)
{
    long k0 = d->sym - d->lost_syms + 1, a, b, a0, n, k, half = d->sps_eff / 2;
    const float *x;
    float *env;
    double fl, ds[64], mn = 1e300, mx = -1e300, sum = 0.0;
    int nd = 0;
    a = (long)(d->grid_t0 + k0 * d->grid_sps) - d->sps - d->sps_eff;
    b = (long)(d->grid_t0 + d->sym * d->grid_sps) + half;
    n = rh_slice(d, a, b, &a0, &x);
    if (!n || n < (d->lost_syms + 1) * (long)d->sps_eff) return 0;
    env = (float *)malloc(sizeof(float) * (size_t)n);
    if (!env || envelope(d, x, n, env) != 0) { free(env); return 0; }
    fl = med_fc(env, n) + 1e-12;
    for (k = k0; k <= d->sym && nd < 64; k++) {
        long cpos = pyround(d->grid_t0 + k * d->grid_sps) - 1 - a0, lo, hi, j;
        lo = cpos - half > 0 ? cpos - half : 0;
        hi = cpos + half < n ? cpos + half : n;
        if (hi - lo < half) { free(env); return 0; }
        j = argmax_f(env, lo, hi);
        if (env[j] / fl < d->relock_min) { free(env); return 0; }
        ds[nd++] = (double)(j - cpos);
    }
    free(env);
    for (k = 0; k < nd; k++) { if (ds[k] < mn) mn = ds[k]; if (ds[k] > mx) mx = ds[k]; sum += ds[k]; }
    if (mx - mn > d->lv_tol * d->sps_eff) return 0;
    *delta = sum / nd;
    return fabs(*delta) > d->track;
}

static int fold_rates(const cmf *d, double *u)
{
    double rates[3];
    int nu = 0, i, j, ok;
    rates[0] = d->grid_sps;
    rates[1] = d->c.seed_sps > 0.0 ? d->c.seed_sps : (double)d->sps_eff;
    rates[2] = (double)d->sps_eff;
    for (i = 0; i < 3; i++) {
        ok = rates[i] >= d->r_lo && rates[i] <= d->r_hi;
        for (j = 0; j < nu && ok; j++) if (fabs(rates[i] - u[j]) <= 0.25) ok = 0;
        if (ok) u[nu++] = rates[i];
    }
    return nu;
}

static long fold_need(const cmf *d)
{
    return (long)(d->grid_t0 + d->sym * d->grid_sps) + d->sps_eff / 2 + 8;
}

/* _fold_scan: 1 and (delta, rate) for a weak but regular chirp train */
static int fold_scan(cmf *d, double *delta, double *rate)
{
    long half = d->sps_eff / 2, a, b, a0, n, i;
    double u[3], pred_now = d->grid_t0 + d->sym * d->grid_sps, mxr = 0.0, span, envmed;
    double bd = 0.0, br = 0.0, bz = 0.0, bpk = 0.0, ratio;
    int nu = fold_rates(d, u), q, bm = 0, have = 0;
    const float *x;
    float *env, *prof, *t;
    if (nu == 0) return 0;
    for (q = 0; q < nu; q++) if (u[q] > mxr) mxr = u[q];
    span = (d->fold_syms - 1) * mxr;
    a = (long)(pred_now - span) - 1 - half - 8;
    b = (long)pred_now + half + 8;
    n = rh_slice(d, a - d->sps, b, &a0, &x);
    if (!n || n < (long)d->fold_syms * d->sps_eff) return 0;
    env = (float *)malloc(sizeof(float) * (size_t)n);
    prof = (float *)malloc(sizeof(float) * (size_t)(4 * half + 2));
    if (!env || !prof || envelope(d, x, n, env) != 0) { free(env); free(prof); return 0; }
    t = prof + 2 * half;
    for (q = 0; q < nu; q++) {
        int m = 0;
        long j;
        double med, mad, z;
        for (i = 0; i < 2 * half; i++) prof[i] = 0.0f;
        for (i = 0; i < d->fold_syms; i++) {
            long lo = pyround(pred_now - i * u[q]) - 1 - a0 - half, k;
            if (lo < 0 || lo + 2 * half > n) continue;
            for (k = 0; k < 2 * half; k++) prof[k] += env[lo + k];
            m++;
        }
        if (m < (6 > d->fold_syms / 2 ? 6 : d->fold_syms / 2)) continue;
        memcpy(t, prof, sizeof(float) * (size_t)(2 * half));
        med = med_f(t, 2 * half);
        for (i = 0; i < 2 * half; i++) t[i] = (float)fabs(prof[i] - med);
        mad = 1.4826 * med_f(t, 2 * half) + 1e-12;
        j = argmax_f(prof, 0, 2 * half);
        z = (prof[j] - med) / mad;
        if (!have || z > bz) { have = 1; bd = (double)(j - half); br = u[q]; bz = z; bm = m; bpk = prof[j] / m; }
    }
    envmed = med_fc(env, n);
    free(env); free(prof);
    if (!have) return 0;
    ratio = bpk / (envmed + 1e-12);
    if (bz < d->fold_z || ratio >= d->fold_weak) return 0;
    if (fabs(bd) <= d->track) {
        d->fold_ok = d->sym;
        if (fabs(br - d->grid_sps) * d->fold_syms <= d->decide / 2.0) return 0;
    }
    dlog(d, 0, "MF_FOLD sym=%ld slots=%d z=%.1f delta=%dsmp ppm=%+.0f (grid %+.0f)", d->sym, bm, bz, (int)bd,
         (br / d->sps_eff - 1.0) * 1e6, (d->grid_sps / d->sps_eff - 1.0) * 1e6);
    *delta = bd; *rate = br;
    return 1;
}

/* ------------------------------------------------------------------ tier 3 */
#define CHASE_KEEP 1                /* least-confident symbols the chase keeps beside the impulse list */
static int chase(cmf *d, const unsigned char *bits, const float *confs, const int *hot, int nhot, rsres *out,
                 const char *tag)
{
    int order[16], no = 0, i, j, rest_n, r, ok, seq, rsf, lim;
    int idx[16];
    unsigned char *fb;
    int *rest;
    rest = (int *)malloc(sizeof(int) * (size_t)d->fsy);
    fb = (unsigned char *)malloc((size_t)d->fsy);
    if (!rest || !fb) { free(rest); free(fb); return 0; }
    /* rest: by |conf| ascending (stable), hot excluded */
    rest_n = 0;
    for (i = 0; i < d->fsy; i++) {
        int is_hot = 0;
        for (j = 0; j < nhot; j++) if (hot[j] == i) is_hot = 1;
        if (!is_hot) rest[rest_n++] = i;
    }
    for (i = 1; i < rest_n; i++) {           /* insertion sort: stable */
        int v = rest[i];
        double cv = fabs(confs[v]);
        j = i - 1;
        while (j >= 0 && fabs(confs[rest[j]]) > cv) { rest[j + 1] = rest[j]; j--; }
        rest[j + 1] = v;
    }
    for (i = 0; i < nhot && no < 16; i++) if (hot[i] < d->fsy) order[no++] = hot[i];
    lim = nhot ? (d->chase_max - nhot > CHASE_KEEP ? d->chase_max - nhot : CHASE_KEEP) : d->chase_max;
    for (i = 0; i < lim && i < rest_n && no < 16; i++) order[no++] = rest[i];
    /* the chase spends the CRC: only a frame clean apart from the chased symbols is chased, and a
       least-confident symbol only under chase_ratio of the median confidence of the symbols left alone,
       as mf_rescan_chase_floor and mf_rescan_chase_ratio */
    {
        double *lc = (double *)malloc(sizeof(double) * (size_t)d->fsy), m;
        int nl = 0, k, nh0 = 0;
        if (!lc) { free(rest); free(fb); return 0; }
        for (i = 0; i < d->fsy; i++) {
            int in = 0;
            for (k = 0; k < no; k++) if (order[k] == i) in = 1;
            if (!in) lc[nl++] = fabs(confs[i]);
        }
        m = nl ? med_d(lc, nl) : 0.0;
        free(lc);
        if (m < d->chase_floor) { free(rest); free(fb); return 0; }
        for (i = 0; i < nhot && nh0 < no; i++) if (hot[i] < d->fsy) nh0++;
        for (i = k = nh0; i < no; i++) if (fabs(confs[order[i]]) < d->chase_ratio * m) order[k++] = order[i];
        no = k;
    }
    free(rest);
    for (r = 1; r <= no; r++) {
        /* itertools.combinations(order, r), lexicographic */
        for (i = 0; i < r; i++) idx[i] = i;
        for (;;) {
            memcpy(fb, bits, (size_t)d->fsy);
            for (i = 0; i < r; i++) fb[order[idx[i]]] ^= 1;
            ok = pipeline(d, fb, confs, &seq, d->tmpdat, &rsf);
            if (ok) {
                out->ok = 1; out->seq = seq;
                memcpy(d->fe_dat, d->tmpdat, (size_t)d->chunk);
                sprintf(out->how, "%s_flip%d", tag, r);
                free(fb);
                return 1;
            }
            for (i = r - 1; i >= 0 && idx[i] == no - r + i; i--) ;
            if (i < 0) break;
            idx[i]++;
            for (j = i + 1; j < r; j++) idx[j] = idx[j - 1] + 1;
        }
    }
    free(fb);
    return 0;
}

static int hot_syms(cmf *d, long sym_end, int *hot)
{
    long pay0 = sym_end - d->fsy + 1, ea, eb, ea0, n, k;
    const float *ex;
    double *E, *T, med;
    int nh = 0, i, j, m;
    int *ord;
    ea = (long)(d->grid_t0 + (pay0 - 1) * d->grid_sps) - d->sps;
    eb = (long)(d->grid_t0 + sym_end * d->grid_sps);
    n = raw_slice(d, ea, eb, &ea0, &ex);
    if (!n || n < (long)d->fsy * d->sps_eff / 2) return 0;
    E = (double *)malloc(sizeof(double) * (size_t)d->fsy * 2);
    ord = (int *)malloc(sizeof(int) * (size_t)d->fsy);
    if (!E || !ord) { free(E); free(ord); return 0; }
    T = E + d->fsy;
    for (k = pay0, m = 0; k <= sym_end; k++, m++) {
        long p = pyround(d->grid_t0 + k * d->grid_sps) - ea0, s0 = p - d->sps > 0 ? p - d->sps : 0, s1 = p > 0 ? p : 0, q;
        double e = 0.0;
        if (s1 > n) s1 = n;
        if (s0 > n) s0 = n;
        for (q = s0; q < s1; q++) e += (double)ex[q] * ex[q];
        E[m] = s1 > s0 ? e / (double)(s1 - s0) : 0.0;
    }
    memcpy(T, E, sizeof(double) * (size_t)m);
    med = med_d(T, m);
    if (med > 0.0) {
        for (i = 0; i < m; i++) ord[i] = i;
        for (i = 1; i < m; i++) {            /* by E descending, stable */
            int v = ord[i];
            j = i - 1;
            while (j >= 0 && E[ord[j]] < E[v]) { ord[j + 1] = ord[j]; j--; }
            ord[j + 1] = v;
        }
        /* CHASE_KEEP of the chase_hot slots stay with the least-confident symbols, as mf_rescan_chase_keep */
        for (i = 0; i < m && nh < d->chase_hot - CHASE_KEEP; i++) if (E[ord[i]] > 2.0 * med) hot[nh++] = ord[i];
    }
    free(E); free(ord);
    return nh;
}

static long rescan_need(const cmf *d, long sym_end)
{
    long k_hi = sym_end + d->off_pos + 1;
    return (long)(d->grid_t0 + k_hi * d->grid_sps) + d->sps_eff + d->track;
}

/* _rescan.  -1: needs later audio, or past the deadline (nothing changed); 0: None (the audio is gone); 1: *o filled.
 * live_b / live_c NULL for the previous-frame look.  offs/noffs: the preamble offsets to try.
 * Past the deadline it yields after the envelope or after a symbol's matched filter, each made at least once per
 * call so every call gets further; a re-entry reads the kept envelope and the memo, so it repeats no transform. */
static int rescan(cmf *d, long sym_end, const unsigned char *live_b, const float *live_c, const int *offs, int noffs,
                  rsres *o)
{
    int hot[16], nh, ng = 0, gi, i, nks = 0, fresh = 0;
    long k_lo, k_hi, a, b, a0, n, k, half = d->sps_eff / 2, nk;
    const float *x;
    float *env = 0, *amps = 0, *cf = 0;
    double *ks = 0, *ps = 0, *kk = 0, *pp = 0, *sl = 0, *tt = 0;
    unsigned char *bits = 0, *have = 0, *fb = 0;
    float *fc = 0;
    unsigned char *fbm = 0;
    double gt0[2], gsp[2];
    int gpts[2], ret = 1, pay_ok;
    double *ptk = 0, *ptp = 0;
    int npt = 0;
    memset(o, 0, sizeof *o);
    strcpy(o->how, "lost");
    nh = hot_syms(d, sym_end, hot);
    if (live_b && d->fe_chase_sym != sym_end) {
        if (chase(d, live_b, live_c, hot, nh, o, "live")) return 1;
        d->fe_chase_sym = sym_end;            /* the live chase failed: never again for this frame */
        memset(o, 0, sizeof *o);
        strcpy(o->how, "lost");
    }
    k_lo = sym_end - d->fsy - d->P - (d->train > d->off_neg ? d->train : d->off_neg) - 1;
    k_hi = sym_end + d->off_pos + 1;
    a = (long)(d->grid_t0 + k_lo * d->grid_sps) - d->sps - d->sps_eff;
    b = rescan_need(d, sym_end);
    if (d->total < b + 8 && !d->eos) return -1;
    n = rh_slice(d, a, b, &a0, &x);
    if (!n || n < (long)(d->fsy + 2) * d->sps_eff) return 0;
    nk = k_hi - k_lo + 1;
    if (!(d->rs_on && d->rs_sym == sym_end && d->rs_live == (live_b != 0))) {
        d->rs_on = 1; d->rs_sym = sym_end; d->rs_live = live_b != 0; d->rs_gi = 0; d->rs_pin = a0; d->rs_k = k_lo;
    }
    if (d->rs_cap < nk) {
        free(d->rs_buf);
        d->rs_buf = (unsigned char *)malloc((size_t)nk * (2 + sizeof(float)));
        d->rs_cap = d->rs_buf ? nk : 0;
        if (!d->rs_buf) { ret = 0; goto out; }
    }
    if (!(d->ev_on && d->ev_a == a0 && d->ev_n == n)) {
        d->ev_on = 0;
        if (n > d->ev_cap) {
            free(d->ev_buf);
            d->ev_buf = (float *)malloc(sizeof(float) * (size_t)n);
            d->ev_cap = d->ev_buf ? n : 0;
        }
        if (!d->ev_buf) { ret = 0; goto out; }
        for (;;) {                            /* one transform at a time: past the deadline, the rest at re-entry */
            int er = env_step(d, x, n, d->ev_buf);
            if (er < 0) { ret = 0; goto out; }
            if (er) break;
            if (over(d)) { d->yld = 1; ret = -1; goto out; }
        }
        d->ev_on = 1; d->ev_a = a0; d->ev_n = n;
    }
    env = d->ev_buf;
    ks = (double *)malloc(sizeof(double) * (size_t)nk * 6);
    amps = (float *)malloc(sizeof(float) * (size_t)nk * 2);
    fbm = (unsigned char *)malloc((size_t)d->fsy);
    fc = (float *)malloc(sizeof(float) * (size_t)d->fsy);
    if (!ks || !amps || !fbm || !fc) { ret = 0; goto out; }
    ps = ks + nk; kk = ps + nk; pp = kk + nk; ptk = pp + nk; ptp = ptk + nk;
    cf = (float *)d->rs_buf; have = d->rs_buf + sizeof(float) * (size_t)nk; bits = have + nk; fb = fbm;
    for (k = k_lo; k <= k_hi; k++) {
        long cpos = pyround(d->grid_t0 + k * d->grid_sps) - 1 - a0, lo, hi, j;
        lo = cpos - half > 0 ? cpos - half : 0;
        hi = cpos + half < n ? cpos + half : n;
        if (hi - lo < half) continue;
        j = argmax_f(env, lo, hi);
        ks[nks] = (double)k; ps[nks] = (double)(a0 + j + 1); amps[nks] = env[j]; nks++;
    }
    if (nks < 6) goto out;
    {
        float *t = (float *)malloc(sizeof(float) * (size_t)nks);
        double am;
        int m = 0;
        if (!t) goto out;
        memcpy(t, amps, sizeof(float) * (size_t)nks);
        am = med_f(t, nks);
        free(t);
        for (i = 0; i < nks; i++) if (amps[i] >= 0.5 * am) { kk[m] = ks[i]; pp[m] = ps[i]; m++; }
        if (m >= 6) {
            long np_ = (long)m * (m - 1) / 2, q = 0;
            int j;
            double slope, t0n;
            sl = (double *)malloc(sizeof(double) * (size_t)(np_ > m ? np_ : m));
            tt = (double *)malloc(sizeof(double) * (size_t)m);
            if (!sl || !tt) goto out;
            for (i = 0; i < m; i++) for (j = i + 1; j < m; j++) sl[q++] = (pp[j] - pp[i]) / (kk[j] - kk[i]);
            slope = med_d(sl, (int)q);
            slope = clipd(slope, d->sps_eff * 0.98, d->sps_eff * 1.02);
            for (i = 0; i < m; i++) tt[i] = pp[i] - slope * kk[i];
            t0n = med_d(tt, m);
            npt = 0;
            for (i = 0; i < m; i++) if (fabs(pp[i] - (t0n + slope * kk[i])) <= d->track) { ptk[npt] = kk[i]; ptp[npt] = pp[i]; npt++; }
            if (npt >= 6 && npt >= 0.5 * m) {
                double c0, c1;
                line_fit(ptk, ptp, 0, npt, &c0, &c1);
                gt0[ng] = c0; gsp[ng] = clipd(c1, d->sps_eff * 0.98, d->sps_eff * 1.02); gpts[ng] = npt; ng++;
            }
        }
    }
    gt0[ng] = d->grid_t0; gsp[ng] = d->grid_sps; gpts[ng] = 0; ng++;
    for (gi = d->rs_gi; gi < ng; gi++) {
        int refit_g = gi == 0 && ng == 2;
        const char *tag = refit_g ? "refit" : "live";
        long pay0 = sym_end - d->fsy + 1;
        int oi;
        for (k = d->rs_k; k <= k_hi; k++) {    /* symbols done before a yield are kept in rs_buf */
            long pred = pyround(gt0[gi] + k * gsp[gi]), lo = pred - d->sps - d->track - a0, hi = pred + d->track - a0, pk;
            double c, snr, wpk;
            have[k - k_lo] = 0;
            d->rs_k = k + 1;
            if (lo < 0 || hi > n) continue;
            fresh += mfsym_at(d, a0 + lo, &c, &pk, &snr, &wpk);
            bits[k - k_lo] = (unsigned char)(c >= 0.0); cf[k - k_lo] = (float)c; have[k - k_lo] = 1;
            if (fresh && k < k_hi && over(d)) { d->yld = 1; ret = -1; goto out; }
        }
        for (oi = 0; oi < noffs; oi++) {
            int dd = offs[oi], ok, seq = 0, rsf;
            long s0 = pay0 + dd, s1 = sym_end + dd;
            pay_ok = 1;
            for (k = s0; k <= s1 && pay_ok; k++) if (k < k_lo || k > k_hi || !have[k - k_lo]) pay_ok = 0;
            if (!pay_ok) continue;
            if (dd >= 2 || dd <= -2) {
                int match = 0;
                for (k = s0 - d->P; k < s0 && pay_ok; k++) if (k < k_lo || k > k_hi || !have[k - k_lo]) pay_ok = 0;
                if (!pay_ok) continue;
                for (i = 0; i < d->P; i++)
                    if (bits[s0 - d->P + i - k_lo] == d->c.pre[i] && cf[s0 - d->P + i - k_lo] != 0.0f) match++;
                if ((double)match / d->P < d->bark_thr) continue;
            }
            for (i = 0; i < d->fsy; i++) { fb[i] = bits[s0 + i - k_lo]; fc[i] = cf[s0 + i - k_lo]; }
            if (!refit_g && dd == 0 && live_b) continue;   /* identical to the live decision (step 1) */
            ok = pipeline(d, fb, fc, &seq, d->fe_dat, &rsf);
            if (ok) { o->ok = 1; o->seq = seq; strcpy(o->how, tag); }
            if (!ok && dd == 0) {
                rsres g2;
                memset(&g2, 0, sizeof g2);
                if (chase(d, fb, fc, hot, nh, &g2, tag)) { ok = 1; o->ok = 1; o->seq = g2.seq; strcpy(o->how, g2.how); }
            }
            if (ok) {
                if (dd) sprintf(o->how + strlen(o->how), "_off%+d", dd);
                o->grid_on = 1; o->g0 = gt0[gi]; o->gs = gsp[gi]; o->pts = gpts[gi]; o->dd = dd;
                if (gpts[gi] && refit_g) {
                    int s = npt > d->hist_len ? npt - d->hist_len : 0;
                    d->grid_t0 = gt0[gi]; d->grid_sps = gsp[gi];
                    d->hn = 0;
                    for (i = s; i < npt; i++) hist_push(d, ptk[i], ptp[i]);
                }
                goto out;
            }
        }
        d->rs_gi = gi + 1; d->rs_k = k_lo;    /* every offset of this grid tried: a re-entry starts at the next */
    }
    if (ng == 2) { o->grid_on = 1; o->g0 = gt0[0]; o->gs = gsp[0]; o->pts = gpts[0]; }
out:
    free(ks); free(amps); free(fbm); free(fc); free(sl); free(tt);
    if (ret != -1) {                          /* kept only while it yields */
        free(d->ev_buf); d->ev_buf = 0; d->ev_cap = 0; d->ev_on = 0;
        free(d->rs_buf); d->rs_buf = 0; d->rs_cap = 0; d->rs_on = 0;
        env_drop(d);
    }
    return ret;
}

/* ------------------------------------------------------------------ events */
static void ev_emit(cmf *d, int kind, long sym, long end_sym, long abs_, int seq, int ok, double snr, const char *how,
                    long delta, int rs_fail)
{
    cmf_ev e;
    if (!d->cb.on_event) return;
    memset(&e, 0, sizeof e);
    e.kind = kind; e.sym = sym; e.end_sym = end_sym; e.abs = abs_; e.seq = seq; e.ok = ok; e.snr_db = snr;
    e.doubt = d->frame_doubt; e.delta = delta; e.grid_sps = d->grid_sps; e.rs_fail = rs_fail;
    if (how) sprintf(e.how, "%.47s", how);
    d->cb.on_event(d->cb.user, &e);
}

static void frame_emit(cmf *d, int seq, long at, double snr, const char *src, int doubt)
{
    cmf_frame f;
    if (!d->cb.on_frame) return;
    f.seq = seq; f.ndata = d->chunk; f.data = d->fe_dat; f.at_sample = at; f.grid_sps = d->grid_sps;
    f.snr_db = snr; f.doubt = doubt;
    sprintf(f.source, "%.47s", src);
    d->cb.on_frame(d->cb.user, &f);
}

/* ------------------------------------------------------------------ acquisition */
static int acq_step(cmf *d)
{
    long blen, pk, cand, need_abs, need_back, rt, ext0, half = d->sps_eff / 2;
    float *comb;
    double mx, nref;
    int accept, k, nconf = 0, ntest = 0, required;
    double son = 0.0, soff = 0.0, contrast;
    if (!d->cand_on) {
        if (d->total - d->buf_start < 3L * d->sps_eff && !d->eos) return R_NEED;
        blen = d->total - d->buf_start;
        if (blen < 2L * d->sps) return d->eos ? R_STOP : R_NEED;
        if (d->lead && d->lead->acq_on && d->lead->acq_bs == d->buf_start && d->lead->acq_tot == d->total) {
            pk = d->lead->acq_pk; mx = d->lead->acq_mx; nref = d->lead->acq_nref;
        } else {
            comb = (float *)malloc(sizeof(float) * (size_t)blen);
            if (!comb) return R_NEED;
            blen = correlate(d, at(d, d->buf_start), blen, comb);
            pk = blen > 0 ? argmax_f(comb, 0, blen) : 0;
            mx = blen > 0 ? comb[pk] : 0.0;
            nref = blen > 0 ? cfar_ref(comb, blen, pk, d->acq_guard) : 1.0;
            free(comb);
        }
        d->acq_on = 1; d->acq_bs = d->buf_start; d->acq_tot = d->total;
        d->acq_pk = pk; d->acq_mx = mx; d->acq_nref = nref;
        accept = mx > 1e-9 && mx / nref >= d->acq_ratio;
        if (accept && d->confirm_min > 0) {
            d->cand_on = 1; d->cand_abs = d->buf_start + pk; d->cand_ratio = mx / nref;
        } else if (!accept) goto reject;
        else { d->cand_abs = d->buf_start + pk; goto lock; }
    }
    /* stage B: grid-phase contrast */
    cand = d->cand_abs;
    need_abs = cand + (long)d->confirm_slots * d->sps_eff + half + d->track + 8;
    if (d->total < need_abs && !d->eos) return R_NEED;
    d->cand_on = 0;
    need_back = (long)(d->sps + d->track + d->confirm_slots * d->sps_eff) - (cand - d->buf_start);
    if (need_back < 0) need_back = 0;
    rt = need_back < d->retro_len ? need_back : d->retro_len;
    ext0 = d->buf_start - rt;
    for (k = -d->confirm_slots; k <= d->confirm_slots; k++) {
        long on_lo, off_lo, pkk;
        double c, snr_on, wpk_on, snr_off, wpk_off;
        if (k == 0) continue;
        on_lo = cand + (long)k * d->sps_eff - d->sps - d->track;
        off_lo = on_lo + half;
        if (on_lo < ext0 || on_lo + d->sps + 2 * d->track > d->total) continue;
        if (off_lo < ext0 || off_lo + d->sps + 2 * d->track > d->total) continue;
        mfsym_at(d, on_lo, &c, &pkk, &snr_on, &wpk_on);
        mfsym_at(d, off_lo, &c, &pkk, &snr_off, &wpk_off);
        ntest++; son += wpk_on; soff += wpk_off;
        if (snr_on >= d->acq_min_snr) nconf++;
    }
    required = d->confirm_min < ntest ? d->confirm_min : ntest;
    contrast = ntest ? son / (soff + 1e-12) : 0.0;
    accept = ntest == 0 || (nconf >= required && contrast >= d->contrast);
    dlog(d, 1, "MF_ACQ_CANDIDATE t=%.2fs ratio=%.1f confirms=%d/%d (need %d) contrast=%.2f (need %.2f) -> %s",
         (double)cand / d->c.fs, d->cand_ratio, nconf, ntest, required, contrast, d->contrast, accept ? "ACCEPT" : "REJECT");
    if (accept) goto lock;
reject:
    blen = d->total - d->buf_start;
    {
        long drop = blen - 2L * d->sps_eff;
        if (drop > 0) {
            if (d->retro_cap) { d->retro_len += drop; if (d->retro_len > d->retro_cap) d->retro_len = d->retro_cap; }
            d->buf_start += drop;
        }
    }
    return d->eos ? R_STOP : R_CONT;
lock:
    {
        double anchor = (double)d->cand_abs, seed;
        if (d->retro_len) {
            d->buf_start -= d->retro_len;
            dlog(d, 1, "MF_RETRO merged %ld smp (%.2fs) of pre-lock audio -> buf_start=%ld", d->retro_len,
                 (double)d->retro_len / d->c.fs, d->buf_start);
            d->retro_len = 0;
        }
        while (anchor - d->sps_eff >= d->buf_start + d->sps + d->track) anchor -= d->sps_eff;
        d->grid_t0 = anchor;
        seed = d->c.seed_sps > 0.0 ? d->c.seed_sps : (double)d->sps_eff;
        d->grid_sps = clipd(seed, d->sps_eff * 0.98, d->sps_eff * 1.02);
        dlog(d, 0, "MF_ACQUIRE chirp@%ld (%.2fs) grid_anchor=%ld sps_eff=%d", d->cand_abs, (double)d->cand_abs / d->c.fs,
             (long)anchor, d->sps_eff);
        ev_emit(d, CMF_EV_ACQUIRE, 0, 0, d->cand_abs, 0, 0, 0.0, 0, 0, 0);
        d->frame_doubt = 0; d->lost_run = 0; d->hn = 0; d->sn = 0;
        d->conf_bg = 0.25; d->state = CMF_SEARCH; d->pn = 0; d->weak_after_eos = 0;
        d->lv_seen = 0; d->lv_pend_on = 0; d->last_pre_on = 0; d->weak_run = 0; d->post_gap = 0; d->barker_seen = 0;
        d->sym = 0; d->ph = 0; d->st = ST_TRK;
    }
    return R_CONT;
}

/* ------------------------------------------------------------------ tracking: one symbol */
static void push_snr(cmf *d, double s)
{
    int cap = d->fsy + d->P + 8;
    d->snr[d->snr_n % cap] = (float)s;
    d->snr_n++;
}

static double snr_back(const cmf *d, int i)      /* snr_log[-1 - i] */
{
    int cap = d->fsy + d->P + 8;
    return d->snr[(d->snr_n - 1 - i) % cap];
}

static void push_bit(cmf *d, int bit, double c)
{
    if (d->sn == d->P + d->runin) {
        memmove(d->sbits, d->sbits + 1, (size_t)(d->P + d->runin - 1));
        memmove(d->sconf, d->sconf + 1, sizeof(float) * (size_t)(d->P + d->runin - 1));
        d->sn--;
    }
    d->sbits[d->sn] = (unsigned char)bit; d->sconf[d->sn] = (float)c; d->sn++;
}

static int frame_end(cmf *d);

static int trk_step(cmf *d)
{
    long pred, left, right, pk, found;
    double c, snr, wpk;
    int bit, strong, doubt;
    cmf_sym ss;
    switch (d->ph) { case 1: goto ph1; case 2: goto ph2; case 3: goto ph3; default: break; }

    pred = pyround(d->grid_t0 + d->sym * d->grid_sps);
    left = pred - d->sps - d->track;
    right = pred + d->track;
    if (d->total < right + 8) return d->eos ? R_STOP : R_NEED;
    if (left < 0) { d->sym++; return R_CONT; }
    if (d->buf_start < left - d->sps_eff) {
        long drop = (left - d->sps_eff) - d->buf_start;
        if (drop > 0 && drop < d->total - d->buf_start) d->buf_start += drop;
    }
    if (left < d->buf_start || left < d->rlo) { d->sym++; return R_CONT; }
    mfsym_at(d, left, &c, &pk, &snr, &wpk);
    bit = c >= 0.0;
    found = left + pk;
    strong = snr >= d->acq_min_snr;
    push_snr(d, snr);
    if (!strong) {
        d->conf_bg += 0.05 * (fabs(c) - d->conf_bg);
        d->weak_run++;
        if (d->last_pre_on && d->weak_run >= d->cad_reset_weak) {
            dlog(d, 1, "MF_CADENCE_DROP sym=%ld after %d weak symbols -- transmission ended, lattice dropped", d->sym, d->weak_run);
            d->last_pre_on = 0; d->post_gap = 1; d->tx_frames = 0;
            ev_emit(d, CMF_EV_CADENCE_DROP, d->sym, d->sym, pred, 0, 0, 0.0, 0, 0, 0);
        }
    } else d->weak_run = 0;
    if (d->eos && !strong) {
        if (++d->weak_after_eos >= 2) return R_STOP;
    } else d->weak_after_eos = 0;
    d->lv_seen++;
    if (strong && labs(found - pred) <= d->track) {
        hist_push(d, (double)d->sym, (double)found);
        if (d->hn >= 6 && d->sym % d->refit_every == 0) refit(d);
    }
    doubt = !strong || labs(found - pred) > 0.7 * d->track;
    if (d->state == CMF_COLLECT && doubt) d->frame_doubt++;
    if (d->cb.on_symbol) {
        ss.sym = d->sym; ss.abs = found; ss.pred = pred; ss.grid_t0 = d->grid_t0; ss.grid_sps = d->grid_sps;
        ss.snr_db = snr; ss.conf = c; ss.strong = strong; ss.bit = bit; ss.state = d->state; ss.doubt = doubt; ss.hist = d->hn;
        d->cb.on_symbol(d->cb.user, &ss);
    }
    d->cur_found = found; d->cur_pred = pred; d->cur_c = c; d->cur_snr = snr; d->cur_bit = bit; d->cur_strong = strong;
    d->lost_run = doubt ? d->lost_run + 1 : 0;
    if (!(d->lost_syms && d->lost_run >= d->lost_syms && d->rh_keep)) goto ph2;
    d->lost_run = 0;
    d->ph = 1; d->l_done = 0; d->f_done = 0; d->l_on = 0;
ph1:
    if (!d->l_done) {
        if (d->total < lost_need(d) + 8 && !d->eos) return R_NEED;
        d->l_on = lost_scan(d, &d->l_res);
        d->l_done = 1;
    }
    {
        int from_fold = 0;
        double fd = 0.0, fr = 0.0;
        if (!d->l_on && d->fold_syms && d->state == CMF_SEARCH && !d->f_done) {
            if (d->total < fold_need(d) + 8 && !d->eos) return R_NEED;
            d->f_done = 1;
            if (fold_scan(d, &fd, &fr)) { from_fold = 1; d->l_on = 1; d->l_res = fd; }
        }
        if (d->l_on) {
            if (from_fold) {
                double pn = d->grid_t0 + d->sym * d->grid_sps + d->l_res;
                d->grid_sps = fr; d->grid_t0 = pn - d->sym * d->grid_sps;
            } else d->grid_t0 += d->l_res;
            d->hn = 0; d->tx_frames = 0;
            if (d->state == CMF_SEARCH) d->sn = 0;
            d->last_pre_on = 0;
            dlog(d, 0, "MF_RELOCK sym=%ld lost delta=%ldsmp (%+.2fsym) state=%s", d->sym, (long)d->l_res,
                 d->l_res / d->sps_eff, d->state == CMF_SEARCH ? "SEARCH" : "COLLECT");
            ev_emit(d, CMF_EV_RELOCK, d->sym, d->sym, d->cur_pred, 0, 0, 0.0, "lost", (long)d->l_res, 0);
            d->ph = 0;
            return R_CONT;                     /* re-decode this symbol on the new phase */
        }
    }
    d->ph = 2;
ph2:
    c = d->cur_c; bit = d->cur_bit; strong = d->cur_strong; snr = d->cur_snr; pred = d->cur_pred;
    if (d->state == CMF_SEARCH && d->c.dur >= d->lv_min_dur && d->lv_seen >= d->lv_syms) {
        long blen = d->total - d->buf_start, m, rp;
        int have = 0;
        double dl = 0.0;
        d->lv_seen = 0;
        if (blen >= 2L * d->sps) {
            float *comb = (float *)malloc(sizeof(float) * (size_t)blen);
            if (comb) {
                m = correlate(d, at(d, d->buf_start), blen, comb);
                if (m > 0) {
                    double mx, nr;
                    rp = argmax_f(comb, 0, m);
                    mx = comb[rp];
                    nr = cfar_ref(comb, m, rp, d->acq_guard);
                    if (mx / nr >= (d->acq_ratio > d->relock_min ? d->acq_ratio : d->relock_min)) {
                        long q = (d->buf_start + rp - pred) % d->sps_eff;
                        if (q < 0) q += d->sps_eff;
                        dl = (double)q;
                        if (dl > d->sps_eff / 2.0) dl -= d->sps_eff;
                        have = 1;
                    }
                }
                free(comb);
            }
        }
        if (!have || fabs(dl) <= d->track) d->lv_pend_on = 0;
        else if (d->lv_pend_on && fabs(dl - d->lv_pend) <= d->lv_tol * d->sps_eff) {
            d->grid_t0 += dl;
            d->grid_sps = (double)d->sps_eff;
            d->hn = 0; d->tx_frames = 0; d->sn = 0;
            d->conf_bg = 0.25; d->lv_pend_on = 0; d->last_pre_on = 0;
            dlog(d, 0, "MF_RELOCK sym=%ld delta=%ldsmp (%+.2fsym) new_grid_t0=%.0f", d->sym, (long)dl, dl / d->sps_eff, d->grid_t0);
            ev_emit(d, CMF_EV_RELOCK, d->sym, d->sym, pred, 0, 0, 0.0, "verify", (long)dl, 0);
            d->ph = 0;
            return R_CONT;
        } else {
            d->lv_pend_on = 1; d->lv_pend = dl;
            dlog(d, 1, "MF_LOCK_SUSPECT sym=%ld delta=%ldsmp (%+.2fsym) -- awaiting confirmation", d->sym, (long)dl, dl / d->sps_eff);
        }
    }
    push_bit(d, bit, c);
    if (d->state == CMF_SEARCH) {
        if (d->sn >= d->P) {
            int i, match = 0, nstrong = 0, pre_ok, cad_ok = 1, post_ok, stale = 0, o = d->sn - d->P;
            double m, cstr = 0.0, gate, frac;
            char why[64];
            why[0] = 0;
            /* a symbol with no decision, conf exactly 0 as digital silence gives, matches nothing.  D2: silence
             * reads as 1s and Barker-13 opens with five, so silence then a run-in spelled 11/13 inside the run-in */
            for (i = 0; i < d->P; i++) {
                if (d->sbits[o + i] == d->c.pre[i] && d->sconf[o + i] != 0.0) match++;
                cstr += fabs(d->sconf[o + i]);
            }
            m = (double)match / d->P;
            cstr /= d->P;
            gate = d->cstr_k * d->conf_bg; if (gate > 0.40) gate = 0.40; if (gate < d->cstr_floor) gate = d->cstr_floor;
            if (d->snr_n >= d->P) {
                for (i = 0; i < d->P; i++) if (snr_back(d, i) >= d->acq_min_snr) nstrong++;
                frac = (double)nstrong / d->P;
            } else frac = 1.0;
            pre_ok = frac >= d->pre_strong_frac;
            if (!pre_ok && d->fold_syms && d->sym - d->fold_ok <= (d->fold_syms > d->fperiod ? d->fold_syms : d->fperiod)) {
                pre_ok = 1;
                if (m >= d->bark_thr)
                    dlog(d, 1, "MF_PRE_FOLD_OK sym=%ld strong=%.2f train confirmed at sym %ld", d->sym, frac, d->fold_ok);
            }
            if (d->last_pre_on && d->fperiod > 0) {
                long cd = d->sym - d->last_pre_sym, ck = pyround((double)cd / d->fperiod), coff = cd - ck * d->fperiod;
                if (ck < 1) { cad_ok = 0; sprintf(why, "early k=%ld", ck); }
                else if (labs(coff) <= d->cad_tol) cad_ok = 1;
                else if (ck > d->cad_max_miss) { cad_ok = 1; stale = 1; }
                else { cad_ok = 0; sprintf(why, "off_cadence k=%ld off=%+ld", ck, coff); }
            }
            /* mf_preamble_runin_syms: an off-lattice preamble still starts a frame when the run-in right before it is
             * the training train, alternating at preamble confidence, and the match is the post-gap one */
            if (!cad_ok && d->runin >= 4 && o >= d->runin && m >= d->post_gap_thr) {
                int nalt = 0;
                double rcs = 0.0, ralt;
                for (i = o - d->runin; i < o; i++) {
                    rcs += fabs(d->sconf[i]);
                    if (i > o - d->runin && (d->sconf[i] >= 0) != (d->sconf[i - 1] >= 0)) nalt++;
                }
                ralt = (double)nalt / (d->runin - 1);
                rcs /= d->runin;
                if (ralt >= 0.9 && rcs >= gate) {
                    dlog(d, 1, "MF_PRE_CADENCE_RUNIN sym=%ld %s runin alt=%.2f cstr=%.2f -- re-anchoring", d->sym, why, ralt, rcs);
                    cad_ok = 1;
                }
            }
            post_ok = !d->post_gap || m >= d->post_gap_thr;
            if (m >= d->bark_thr && cstr >= gate && cad_ok && pre_ok && !post_ok)
                dlog(d, 1, "MF_POST_GAP_REJECT sym=%ld match=%.2f < %.2f (first preamble after a pause)", d->sym, m, d->post_gap_thr);
            if (m >= d->bark_thr && cstr >= gate && cad_ok && !pre_ok)
                dlog(d, 1, "MF_PRE_WEAK_REJECT sym=%ld match=%.2f cstr=%.2f strong=%.2f (need %.2f) snr=%.1fdB -- Barker on noise",
                     d->sym, m, cstr, frac, d->pre_strong_frac, snr);
            if (m >= d->bark_thr && cstr >= gate && pre_ok && !cad_ok)
                dlog(d, 1, "MF_PRE_CADENCE_REJECT sym=%ld match=%.2f cstr=%.2f last_pre=%ld period=%d %s", d->sym, m, cstr,
                     d->last_pre_sym, d->fperiod, why);
            if (m >= d->bark_thr && cstr >= gate && cad_ok && pre_ok && post_ok) {
                d->last_pre_on = 1; d->last_pre_sym = d->sym; d->post_gap = 0; d->barker_seen = 1;
                if (stale) dlog(d, 1, "MF_PRE_CADENCE_RESET sym=%ld -- no lock for >%d periods; re-anchoring", d->sym, d->cad_max_miss);
                dlog(d, 1, "MF_PREAMBLE sym=%ld match=%.2f cstr=%.2f (gate=%.2f) grid_sps=%.1f snr=%.1fdB", d->sym, m, cstr, gate,
                     d->grid_sps, snr);
                d->state = CMF_COLLECT; d->pn = 0; d->frame_doubt = 0;
                ev_emit(d, CMF_EV_PREAMBLE, d->sym, d->sym, d->total, 0, 1, snr, 0, 0, 0);
            } else if (m >= d->bark_thr && cad_ok && pre_ok && post_ok)
                dlog(d, 1, "MF_PRE_REJECT sym=%ld match=%.2f cstr=%.2f < gate=%.2f (conf_bg=%.2f)", d->sym, m, cstr, gate, d->conf_bg);
        }
    } else {
        d->pb[d->pn] = (unsigned char)bit; d->pc[d->pn] = (float)c; d->pn++;
        if (d->pn >= d->fsy) {
            d->ph = 3; d->fe_pipe = 0;
ph3:
            if (frame_end(d) == R_NEED) return R_NEED;
        }
    }
    d->sym++;
    d->ph = 0;
    return R_CONT;
}

/* Index of the last symbol of the earliest preamble inside a lost frame's window pb/pc, or -1.  Held to the
 * post-gap bar, since nothing vouches for its cadence: a post_gap_thr match, the confidence gate, strong symbols,
 * and the training run-in in front of it alternating, which a sidelobe in payload chirps does not do.  A preamble
 * whose run-in is not in the window, or does not alternate, needs a full match: at long symbols the run-in is short,
 * 4 symbols at 1 s, and the relock at the onset of a transmission off the last one's grid can cost two of them. */
static int lost_window_preamble(const cmf *d)
{
    int j, i, n = d->pn, rn = d->runin, P = d->P, have_snr = d->snr_n >= d->pn;
    double gate = d->cstr_k * d->conf_bg;
    if (gate > 0.40) gate = 0.40;
    if (gate < d->cstr_floor) gate = d->cstr_floor;
    for (j = P - 1; j < n; j++) {
        int o = j - P + 1, match = 0, nstrong = 0, r0, nri, runin_ok = 0;
        double m, cstr = 0.0;
        for (i = 0; i < P; i++) { if (d->pb[o + i] == d->c.pre[i] && d->pc[o + i] != 0.0f) match++; cstr += fabs(d->pc[o + i]); }
        m = (double)match / P;
        if (m < d->post_gap_thr || cstr / P < gate) continue;
        if (have_snr) {
            for (i = 0; i < P; i++) if (snr_back(d, n - 1 - (o + i)) >= d->acq_min_snr) nstrong++;
            if ((double)nstrong / P < d->pre_strong_frac) continue;
        }
        r0 = o - rn < 0 ? 0 : o - rn;
        nri = o - r0;
        if (rn >= 4 && nri >= 4) {
            int nalt = 0;
            double rcs = 0.0;
            for (i = r0; i < o; i++) {
                rcs += fabs(d->pc[i]);
                if (i > r0 && (d->pc[i] >= 0) != (d->pc[i - 1] >= 0)) nalt++;
            }
            runin_ok = (double)nalt / (nri - 1) >= 0.9 && rcs / nri >= gate;
        }
        if (!runin_ok && match < P) continue;
        return j;
    }
    return -1;
}

static int frame_end(cmf *d)
{
    int i;
    if (!d->fe_pipe) {
        double s = 0.0;
        int n = d->snr_n < d->fsy ? d->snr_n : d->fsy;
        d->fe_ok = pipeline(d, d->pb, d->pc, &d->fe_seq, d->fe_dat, &d->fe_rsfail);
        for (i = 0; i < n; i++) s += snr_back(d, i);
        d->fe_snr = n ? s / n : 0.0;
        strcpy(d->fe_how, "live");
        d->fe_end_d = 0;
        d->fe_pipe = 1;
        d->fe_alias = !d->fe_ok && alias_frame(d, d->pb, d->pc);
        if (d->fe_alias) dlog(d, 1, "MF_FRAME_ALIAS sym=%ld: a short-geometry frame, no rescue", d->sym);
        d->fe_rs = !d->fe_ok && d->c.rescan && !d->fe_alias;
        d->fe_prev = 0;
        d->fe_chase_sym = -1;
    }
    if (d->fe_rs) {
        rsres o;
        int r = rescan(d, d->sym, d->pb, d->pc, d->offs, d->noffs, &o);
        if (r < 0) return R_NEED;
        d->fe_rs = 0;
        strcpy(d->fe_how, r == 0 ? "lost" : o.how);
        if (r && o.grid_on)
            dlog(d, 0, "MF_RESCAN sym=%ld result=%s grid_sps=%.2f pts=%d doubt=%d", d->sym, d->fe_how, o.gs, o.pts, d->frame_doubt);
        else dlog(d, 0, "MF_RESCAN sym=%ld result=%s doubt=%d", d->sym, d->fe_how, d->frame_doubt);
        ev_emit(d, CMF_EV_RESCAN, d->sym, d->sym, 0, o.seq, r == 1 && o.ok, 0.0, d->fe_how, 0, 0);
        if (r == 1 && o.ok) {
            d->fe_ok = 1; d->fe_seq = o.seq; d->fe_rsfail = 0;
            d->fe_end_d = o.dd;
            if (o.dd && d->last_pre_on) d->last_pre_sym += o.dd;
        } else if (d->last_pre_on) {
            d->last_pre_on = 0; d->post_gap = 1;
        }
    }
    if (d->fe_ok && d->c.prev_frame && d->c.rescan && !d->fe_prev) {
        long pe = d->sym + d->fe_end_d - d->fperiod;
        if (!d->last_fr_on || pe - d->last_fr_end > d->fperiod / 2) {
            static const int poffs[5] = { 0, -1, 1, -2, 2 };
            double sv0 = d->grid_t0, sv1 = d->grid_sps, hk[HMAX], hp[HMAX];
            int hn = d->hn, r;
            unsigned char keep[512];
            rsres o;
            memcpy(hk, d->hk, sizeof hk); memcpy(hp, d->hp, sizeof hp);
            /* the live frame's bytes are in fe_dat: the look reuses that buffer, so park them */
            memcpy(keep, d->fe_dat, (size_t)d->chunk);
            r = rescan(d, pe, 0, 0, poffs, 5, &o);
            if (r < 0) { memcpy(d->fe_dat, keep, (size_t)d->chunk); return R_NEED; }
            d->fe_prev = 1;
            d->grid_t0 = sv0; d->grid_sps = sv1; d->hn = hn;
            memcpy(d->hk, hk, sizeof hk); memcpy(d->hp, hp, sizeof hp);
            dlog(d, 0, "MF_PREV_FRAME sym=%ld result=%s", pe, r == 1 ? o.how : "lost");
            if (r == 1 && o.ok) {
                char src[64];
                sprintf(src, "mf_prev_%.40s", o.how);
                frame_emit(d, o.seq, pyround(d->grid_t0 + pe * d->grid_sps), d->fe_snr, src, 0);
                dlog(d, 1, "MF_FRAME seq=%d (previous frame, %s)", o.seq, o.how);
                {
                    int sv = d->frame_doubt;
                    d->frame_doubt = 0;
                    ev_emit(d, CMF_EV_FRAME, pe, pe + o.dd, pyround(d->grid_t0 + pe * d->grid_sps), o.seq, 1, d->fe_snr, src + 3, 0, 0);
                    d->frame_doubt = sv;
                }
            }
            memcpy(d->fe_dat, keep, (size_t)d->chunk);
        } else d->fe_prev = 1;
    }
    if (d->fe_ok) {
        char src[64];
        long at_ = pyround(d->grid_t0 + d->sym * d->grid_sps);
        if (!strcmp(d->fe_how, "live")) strcpy(src, "mf"); else sprintf(src, "mf_%.40s", d->fe_how);
        frame_emit(d, d->fe_seq, at_, d->fe_snr, src, d->frame_doubt);
        dlog(d, 1, "MF_FRAME seq=%d snr=%.1fdB at_sample=%ld grid_t0=%.0f grid_sps=%.2f", d->fe_seq, d->fe_snr, at_,
             d->grid_t0, d->grid_sps);
        ev_emit(d, CMF_EV_FRAME, d->sym, d->sym + d->fe_end_d, at_, d->fe_seq, 1, d->fe_snr, d->fe_how, 0, 0);
    } else {
        const char *why = d->fe_alias ? "alias" : d->fe_rsfail ? "rs" : "crc";
        dlog(d, 0, "MF_FRAME_ERROR reason=%s snr=%.1fdB", why, d->fe_snr);
        ev_emit(d, CMF_EV_FRAME_ERROR, d->sym, d->sym, pyround(d->grid_t0 + d->sym * d->grid_sps), d->fe_seq, 0, d->fe_snr,
                why, 0, d->fe_rsfail);
    }
    d->tx_frames++;
    d->last_fr_on = 1; d->last_fr_end = d->sym + d->fe_end_d;
    d->state = CMF_SEARCH;
    if (!d->fe_ok && d->c.lost_research) {
        /* A lost frame's window can hold the next frame's preamble: a false lock in the payload before it (a
         * DATA's last chirps spelling Barker) collected over it, and those symbols are never searched again.
         * Resume COLLECT after it. */
        int j = lost_window_preamble(d);
        if (j >= 0) {
            int rest = d->pn - (j + 1);
            d->last_pre_on = 1; d->last_pre_sym = d->sym - rest; d->post_gap = 0;
            memmove(d->pb, d->pb + j + 1, (size_t)rest);
            memmove(d->pc, d->pc + j + 1, sizeof(float) * (size_t)rest);
            d->pn = rest; d->frame_doubt = 0;
            d->state = CMF_COLLECT;
            dlog(d, 1, "MF_PREAMBLE sym=%ld in the lost frame's window (%d payload symbols already read)", d->last_pre_sym, rest);
            ev_emit(d, CMF_EV_PREAMBLE, d->last_pre_sym, d->last_pre_sym, d->total, 0, 1, 0.0, "lost_window", 0, 0);
        }
    }
    return R_CONT;
}

/* ------------------------------------------------------------------ driver */
/* the decoder's steps until one needs later audio; past the deadline it stops after a step and sets d->yld, at least one a
   call, and cmf_resume carries on from there with the same audio, so the decisions do not move */
static void run(cmf *d)
{
    int r, steps = 0;
    while (!d->done) {
        if (steps++ && over(d)) { d->yld = 1; return; }
        r = d->st == ST_ACQ ? acq_step(d) : trk_step(d);
        if (d->yld) return;                   /* a rescan stopped at the deadline */
        if (r == R_NEED) return;
        if (r == R_STOP) { d->done = 1; return; }
    }
}

/* the blocks stored while the decoder was stopped, one at a time, as cmf_push would have given them */
static void catch_up(cmf *d)
{
    while (!d->yld && !d->done && d->total < d->ing) {
        long k = d->ing - d->total;
        d->total += k < d->sps_eff ? k : d->sps_eff;
        run(d);
    }
}

static void read_block(cmf *d, const float *x, long n)
{
    if (d->lead && (d->lead->ing != d->ing + n || d->lead->blk_n != n)) {
        d->lead = 0;
        dlog(d, 1, "MF_TWIN lead pushed other audio at %ld: own whitener from here", d->total);
        if (d->c.whiten) {
            if (wh_init(d, &d->w, d->c.fs, d->c.f_min, d->c.f_max, 8.0) != 0) { d->done = 1; return; }
        }
    }
    if (d->lead) memcpy(d->blk, d->lead->blk, sizeof(float) * (size_t)n);
    else if (d->w.on) {
        wh_psd(&d->w, x, n);
        if (wh_fir(d, &d->w, x, n, d->blk) != 0) memcpy(d->blk, x, sizeof(float) * (size_t)n);
    } else memcpy(d->blk, x, sizeof(float) * (size_t)n);
    d->blk_n = n;
    if (ring_append(d, d->blk, x, n) != 0) { d->done = 1; return; }
    if (!d->yld) catch_up(d);
}

void cmf_push(cmf *d, const float *x, long n)
{
    long k;
    if (!d || n <= 0) return;
    d->fed += n;
    while (n > 0) {
        k = d->sps_eff - d->ninb;
        if (k > n) k = n;
        memcpy(d->inb + d->ninb, x, sizeof(float) * (size_t)k);
        d->ninb += k; x += k; n -= k;
        if (d->ninb == d->sps_eff) {
            d->ninb = 0;
            if (!d->done) read_block(d, d->inb, d->sps_eff);
        }
    }
}

void cmf_deadline(cmf *d, double t_end, double (*now)(void))
{
    if (d) { d->dl_end = t_end; d->dl_now = now; }
}

int cmf_yielded(const cmf *d) { return d && d->yld && !d->done; }

void cmf_resume(cmf *d)
{
    if (!d || d->done || !d->yld) return;
    d->yld = 0;
    run(d);
    catch_up(d);
}

void cmf_flush(cmf *d)
{
    double dl;
    if (!d || d->eos) return;
    dl = d->dl_end; d->dl_end = 0.0;                 /* the end of the audio runs out whatever the budget */
    cmf_resume(d);
    if (d->ninb > 0 && !d->done) read_block(d, d->inb, d->ninb);
    d->ninb = 0;
    d->eos = 1;
    if (!d->done) run(d);
    d->done = 1;
    d->dl_end = dl;
}

int cmf_twin(cmf *d, const cmf *lead)
{
    if (!d || !lead || d == lead || d->total || lead->total || lead->lead) return -1;
    if (d->c.fs != lead->c.fs || d->sps != lead->sps || d->sps_eff != lead->sps_eff || d->c.f_min != lead->c.f_min
        || d->c.f_max != lead->c.f_max || d->w.on != lead->w.on) return -1;
    d->lead = lead;
    if (d->w.on) { wh_free(&d->w); memset(&d->w, 0, sizeof d->w); d->bytes -= d->wbytes; }
    return 0;
}

long cmf_fed(const cmf *d) { return d ? d->fed : 0; }
long cmf_read(const cmf *d) { return d ? d->total : 0; }
int  cmf_acquired(const cmf *d) { return d && d->st == ST_TRK; }
int  cmf_sps_eff(const cmf *d) { return d ? d->sps_eff : 0; }
double cmf_grid_sps(const cmf *d) { return d ? d->grid_sps : 0.0; }
double cmf_strong_db(const cmf *d) { return d ? d->acq_min_snr : 0.0; }
size_t cmf_bytes(const cmf *d) { return d ? d->bytes : 0; }

/* ------------------------------------------------------------------ construction */
void cmf_defaults(cmf_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = 48000; c->seg_trim = 2; c->whiten = 1; c->rescan = 1; c->prev_frame = 1; c->lost_research = 1; c->max_ppm = 500.0;
}

/* measure_mf_noise_floor: p99 of the MF "snr" on white-noise windows.  Python draws 128 (numpy seed 0, whose
 * p99 sits anywhere in 11.4-12.3 dB across seeds at 0.05 s); more here, so the estimate is the
 * distribution's and not one seed's (512 at 0.05 s; 128 from 0.5 s up, as Python). */
static double noise_floor_db(cmf *d)
{
    int n, i, wl = d->sps + 2 * d->track;
    long j;
    float *win = (float *)malloc(sizeof(float) * (size_t)wl);
    double v[1024], idx, lo;
    unsigned long s1 = 0x9E3779B9UL, s2 = 0x243F6A88UL;
    if (!win) return 15.0;
    n = (int)(3000000L / wl);
    if (n < 128) n = 128;
    if (n > 1024) n = 1024;
    for (i = 0; i < n; i++) {
        double c, snr, wpk;
        long pk;
        for (j = 0; j < wl; j += 2) {
            double u1, u2, r, t;
            s1 = (s1 * 1103515245UL + 12345UL) & 0xFFFFFFFFUL;
            s2 = (s2 * 69069UL + 1UL) & 0xFFFFFFFFUL;
            u1 = ((double)(s1 >> 8) + 1.0) / 16777217.0;
            u2 = (double)((s2 >> 8) ^ (s1 & 0xFFFFFF)) / 16777216.0;
            r = sqrt(-2.0 * log(u1)); t = 2.0 * 3.14159265358979323846 * u2;
            win[j] = (float)(r * cos(t));
            if (j + 1 < wl) win[j + 1] = (float)(r * sin(t));
        }
        mfsym(d, win, &c, &pk, &snr, &wpk);
        v[i] = snr;
    }
    free(win);
    qsort(v, (size_t)n, sizeof(double), cmp_d);
    idx = 0.99 * (n - 1);
    lo = floor(idx);
    return v[(int)lo] + (idx - lo) * (v[(int)lo + 1] - v[(int)lo]);
}

/* noise_floor_db reads only the chirp, the MF window and the segment trim, so its value is kept per key: the
 * compiled-in table css_nf_tab.h, then the ones measured in this process, then the cache file, else measured and
 * kept in both.  A table value measured on another FPU differs from this one's in the last bits only. */
typedef struct { int fs, seg_trim; double dur, f_min, f_max, db; } cmf_nf;
#include "css_nf_tab.h"
#define CMF_NF_RAM 16
static cmf_nf nf_ram[CMF_NF_RAM];
static int nf_n;
static char nf_path[512];

void cmf_nf_cache_file(const char *path)
{
    if (!path) path = "";
    sprintf(nf_path, "%.*s", (int)sizeof nf_path - 1, path);
}

static int nf_same(const cmf_nf *a, const cmf_nf *b)
{
    return a->fs == b->fs && a->seg_trim == b->seg_trim && fabs(a->dur - b->dur) < 1e-9 &&
           fabs(a->f_min - b->f_min) < 1e-6 && fabs(a->f_max - b->f_max) < 1e-6;
}

static int nf_find(cmf_nf *k)
{
    int i;
    FILE *f;
    cmf_nf e;
    for (i = 0; i < (int)(sizeof CMF_NF_TAB / sizeof CMF_NF_TAB[0]); i++)
        if (CMF_NF_TAB[i].fs > 0 && nf_same(&CMF_NF_TAB[i], k)) { k->db = CMF_NF_TAB[i].db; return 1; }
    for (i = 0; i < nf_n; i++) if (nf_same(&nf_ram[i], k)) { k->db = nf_ram[i].db; return 1; }
    if (!nf_path[0] || !(f = fopen(nf_path, "r"))) return 0;
    while (fscanf(f, "%d %lf %lf %lf %d %lf", &e.fs, &e.dur, &e.f_min, &e.f_max, &e.seg_trim, &e.db) == 6)
        if (nf_same(&e, k)) { k->db = e.db; fclose(f); return 1; }
    fclose(f);
    return 0;
}

static void nf_keep(const cmf_nf *k, int to_file)
{
    FILE *f;
    nf_ram[nf_n < CMF_NF_RAM ? nf_n++ : CMF_NF_RAM - 1] = *k;
    if (to_file && nf_path[0] && (f = fopen(nf_path, "a")) != 0) {
        fprintf(f, "%d %.17g %.17g %.17g %d %.17g\n", k->fs, k->dur, k->f_min, k->f_max, k->seg_trim, k->db);
        fclose(f);
    }
}

static double noise_floor_kept(cmf *d)
{
    cmf_nf k;
    k.fs = d->c.fs; k.dur = d->c.dur; k.f_min = d->c.f_min; k.f_max = d->c.f_max; k.seg_trim = d->seg_trim;
    if (nf_find(&k)) { nf_keep(&k, 0); return k.db; }
    k.db = noise_floor_db(d);
    nf_keep(&k, 1);
    return k.db;
}

static void bad(char *err, int errlen, const char *m) { if (err && errlen > 0) sprintf(err, "%.*s", errlen - 1, m); }

cmf *cmf_new(const cmf_cfg *c, const cmf_cb *cb, char *err, int errlen)
{
    cmf *d;
    int i, j, nb;
    size_t ws;
    float *tmp;
    double seg_len_ms;
    if (c->npre < 2 || c->npre > CMF_MAX_PRE || c->g.frame_symbols < 8) { bad(err, errlen, "css mf: bad frame geometry"); return 0; }
    d = (cmf *)calloc(1, sizeof(cmf));
    if (!d) { bad(err, errlen, "css mf: out of memory"); return 0; }
    d->c = *c;
    if (cb) d->cb = *cb;
    d->bytes = sizeof(cmf);
    d->g = c->g;
    d->sps = (int)(c->fs * c->dur);
    d->gap = c->gap;
    d->sps_eff = d->sps + d->gap;
    d->P = c->npre; d->fsy = c->g.frame_symbols; d->train = c->train;
    d->runin = d->train < 8 ? d->train : 8;
    d->fperiod = d->train + d->P + d->fsy;
    d->chunk = c->g.chunk_size; d->crcb = c->g.crc_bytes ? c->g.crc_bytes : 4;
    if (d->sps < 64) { bad(err, errlen, "css mf: symbol too short"); cmf_free(d); return 0; }
    d->track = (int)(d->sps * 0.15) > 64 ? (int)(d->sps * 0.15) : 64;
    d->decide = (int)(d->sps * 0.06) > 48 ? (int)(d->sps * 0.06) : 48;
    d->seg_M = 12;
    seg_len_ms = c->dur * 1000.0 / d->seg_M;
    if (c->seg_trim >= 0) d->seg_trim = c->seg_trim;
    else {
        int t = (int)ceil(185.0 / seg_len_ms) + 1, cap = d->seg_M / 3 > 1 ? d->seg_M / 3 : 1;
        d->seg_trim = t < 1 ? 1 : t > cap ? cap : t;
    }
    d->acq_ratio = 6.0; d->acq_guard = d->sps / 8 > 16 ? d->sps / 8 : 16;
    d->confirm_slots = 3; d->confirm_min = 2; d->contrast = 1.25;
    d->hist_len = 24; d->refit_every = 4;
    d->lv_syms = 4; d->lv_tol = 0.08; d->relock_min = 10.0; d->lv_min_dur = 1.0;
    d->bark_thr = 0.80; d->cad_tol = 2; d->cad_max_miss = 3; d->cad_reset_weak = 3;
    d->pre_strong_frac = 0.6; d->post_gap_thr = 0.92; d->cstr_floor = 0.12; d->cstr_k = 1.30;
    d->retro_cap = (long)(d->train + d->P + d->fsy + 4) * d->sps_eff;
    d->off_pos = d->train + d->P; d->off_neg = d->fsy - 1;
    d->chase_floor = 0.6; d->chase_ratio = 0.5;
    d->chase_max = 3; d->chase_hot = c->chase_hot > 0 ? c->chase_hot : c->chase_hot < 0 ? 0 : 5; d->lost_syms = 3; d->fold_syms = 16; d->fold_z = 8.0; d->fold_weak = d->relock_min;
    d->fit_floor = 0.004 * d->sps > 8.0 ? 0.004 * d->sps : 8.0;
    if (c->max_ppm > 0.0) { d->r_lo = d->sps_eff * (1.0 - c->max_ppm * 1e-6); d->r_hi = d->sps_eff * (1.0 + c->max_ppm * 1e-6); }
    else { d->r_lo = d->sps_eff * 0.98; d->r_hi = d->sps_eff * 1.02; }
    d->rh_keep = c->rescan ? (long)(d->train + d->P + d->fsy + d->off_neg + d->off_pos + 8) * d->sps_eff + 2L * d->sps : 0;
    /* _rescan_offsets */
    j = d->off_pos > d->off_neg ? d->off_pos : d->off_neg;
    d->offs = (int *)xal(d, sizeof(int) * (size_t)(2 * j + 4));
    if (!d->offs) goto oom;
    d->offs[d->noffs++] = 0; d->offs[d->noffs++] = -1; d->offs[d->noffs++] = 1;
    for (i = 2; i <= j; i++) {
        if (i <= d->off_pos) d->offs[d->noffs++] = i;
        if (-i >= -d->off_neg) d->offs[d->noffs++] = -i;
    }
    /* chirps (generate_chirp) */
    d->up = (float *)xal(d, sizeof(float) * (size_t)d->sps * 2);
    if (!d->up) goto oom;
    d->dn = d->up + d->sps;
    for (i = 0; i < d->sps; i++) {
        double t = i * (c->dur / d->sps), k1 = (c->f_max - c->f_min) / c->dur, k2 = (c->f_min - c->f_max) / c->dur;
        d->up[i] = (float)sin(2.0 * 3.14159265358979323846 * (c->f_min * t + 0.5 * k1 * t * t));
        d->dn[i] = (float)sin(2.0 * 3.14159265358979323846 * (c->f_max * t + 0.5 * k2 * t * t));
    }
    /* per-symbol MF (css_mf.c = MFSymbolFilter) */
    d->maxwin = d->sps + 2 * d->track;
    ws = css_mf_workspace(d->sps, d->track, d->seg_M, d->seg_trim, d->maxwin);
    d->mfmem = ws ? xal(d, ws) : 0;
    if (!d->mfmem || css_mf_init(&d->mf, d->mfmem, ws, d->up, d->dn, d->sps, d->track, d->decide, d->seg_M,
                                 d->seg_trim, d->maxwin) != 0) { bad(err, errlen, "css mf: matched filter init failed"); cmf_free(d); return 0; }
    css_mf_set_clip(d->mf, 2.0f);
    /* whole-buffer correlator: ChirpCorrelator(buf_size = 4 * sps_eff) */
    d->cnf = 1 << bitlen(4L * d->sps_eff + d->sps - 1);
    nb = d->cnf / 2 + 1;
    if (fplan_get(d, &d->cp, d->cnf) != 0) goto oom;
    d->cFu = (css_cpx *)xal(d, sizeof(css_cpx) * (size_t)nb * 4);
    d->ctmp = (float *)xal(d, sizeof(float) * (size_t)d->cnf);
    d->cband = (unsigned char *)xal(d, (size_t)nb);
    if (!d->cFu || !d->ctmp || !d->cband) goto oom;
    d->cFd = d->cFu + nb; d->cX = d->cFd + nb; d->cY = d->cX + nb;
    tmp = d->ctmp;
    for (i = 0; i < d->cnf; i++) tmp[i] = i < d->sps ? d->up[d->sps - 1 - i] : 0.0f;
    css_rfft(&d->cp.f, tmp, d->cFu);
    for (i = 0; i < d->cnf; i++) tmp[i] = i < d->sps ? d->dn[d->sps - 1 - i] : 0.0f;
    css_rfft(&d->cp.f, tmp, d->cFd);
    band_bins(d->cFu, nb, d->cband);
    /* quadrature templates */
    d->qup = (double *)xal(d, sizeof(double) * (size_t)d->sps * 2);
    if (!d->qup) goto oom;
    d->qdn = d->qup + d->sps;
    if (quad(d->up, d->sps, d->qup) != 0 || quad(d->dn, d->sps, d->qdn) != 0) goto oom;
    /* frame pipeline */
    d->decw_len = css_dec_workspace(&d->g);
    d->decw = xal(d, d->decw_len + 16);
    d->rawb = (unsigned char *)xal(d, (size_t)d->g.base_bits / 8 + 16);
    d->rsout = (unsigned char *)xal(d, (size_t)d->g.base_bits / 8 + 16);
    d->bconf = (float *)xal(d, sizeof(float) * ((size_t)d->g.base_bits / 8 + 16));
    d->fe_dat = (unsigned char *)xal(d, (size_t)d->chunk + 16);
    d->tmpdat = (unsigned char *)xal(d, (size_t)d->chunk + 16);
    if (!d->decw || !d->rawb || !d->rsout || !d->bconf || !d->fe_dat || !d->tmpdat) goto oom;
    if (d->g.rs_parity > 0) {
        size_t w = rs255_workspace(d->g.rs_parity);
        d->rsmem = w ? xal(d, w) : 0;
        if (!d->rsmem || rs255_init(&d->rs, d->rsmem, w, d->g.rs_parity) != 0) { bad(err, errlen, "css mf: RS init failed"); cmf_free(d); return 0; }
    }
    /* per-symbol state */
    d->sbits = (unsigned char *)xal(d, (size_t)(d->P + d->runin) + 4);
    d->sconf = (float *)xal(d, sizeof(float) * (size_t)(d->P + d->runin + 4));
    d->snr = (float *)xal(d, sizeof(float) * (size_t)(d->fsy + d->P + 8));
    d->pb = (unsigned char *)xal(d, (size_t)d->fsy + 4);
    d->pc = (float *)xal(d, sizeof(float) * (size_t)(d->fsy + 4));
    d->inb = (float *)xal(d, sizeof(float) * (size_t)d->sps_eff * 2);
    if (!d->sbits || !d->sconf || !d->snr || !d->pb || !d->pc || !d->inb) goto oom;
    d->blk = d->inb + d->sps_eff;
    d->rcap = d->rh_keep + 8L * d->sps_eff + d->retro_cap;
    d->ring = (float *)xal(d, sizeof(float) * (size_t)d->rcap);
    d->memo = (mfmemo *)xal(d, sizeof(mfmemo) * MEMO_N);
    if (!d->ring || !d->memo) goto oom;
    for (i = 0; i < MEMO_N; i++) d->memo[i].abs = -1;
    if (c->whiten && c->rescan) {
        d->rring = (float *)xal(d, sizeof(float) * (size_t)d->rcap);
        if (!d->rring) goto oom;
    }
    d->wbytes = d->bytes;
    if (c->whiten && wh_init(d, &d->w, c->fs, c->f_min, c->f_max, 8.0) != 0) goto oom;
    d->wbytes = d->bytes - d->wbytes;
    d->wdelay = d->w.ntap / 2;
    d->fold_ok = -1000000000L;
    d->fe_chase_sym = -1;
    d->noise_db = c->min_snr_db > 0.0 ? c->min_snr_db : noise_floor_kept(d);
    d->acq_min_snr = d->noise_db;
    dlog(d, 1, "LISTENING_MF fs=%d sps=%d sps_eff=%d dur=%gs gap=%dsmp f=%.0f-%.0fHz pre=%d frame_symbols=%d train=%d "
         "seg=%d/%d strong>=%.1fdB", c->fs, d->sps, d->sps_eff, c->dur, d->gap, c->f_min, c->f_max, d->P, d->fsy, d->train,
         d->seg_trim, d->seg_M, d->acq_min_snr);
    return d;
oom:
    bad(err, errlen, "css mf: out of memory");
    cmf_free(d);
    return 0;
}

double cmf_noise_floor_for(int fs, double dur, double f_min, double f_max, int seg_trim)
{
    cmf_cfg c;
    cmf *d;
    double db;
    int i;
    cmf_defaults(&c);
    c.fs = fs; c.dur = dur; c.f_min = f_min; c.f_max = f_max; c.seg_trim = seg_trim;
    c.whiten = 0; c.rescan = 0; c.min_snr_db = 99.0;
    if (css_enc_geometry_crc(&c.g, 8, 0, 0, 1, 0, 2) != 0) return -1.0;
    c.train = 8; c.npre = 13;
    for (i = 0; i < 13; i++) c.pre[i] = (unsigned char)(i < 5 || i == 7 || i == 8 || i == 10 || i == 12);
    d = cmf_new(&c, 0, 0, 0);
    if (!d) return -1.0;
    db = noise_floor_db(d);
    cmf_free(d);
    return db;
}

void cmf_free(cmf *d)
{
    int i, j;
    if (!d) return;
    free(d->offs); free(d->up); free(d->mfmem); free(d->cp.mem); free(d->cFu); free(d->ctmp); free(d->cband);
    free(d->qup);
    for (i = 0; i < 3; i++) { free(d->ec[i].p.mem); free(d->ec[i].band); for (j = 0; j < 4; j++) free(d->ec[i].R[j]); }
    wh_free(&d->w);
    free(d->decw); free(d->rawb); free(d->rsout); free(d->bconf); free(d->fe_dat); free(d->tmpdat); free(d->rsmem);
    free(d->sbits); free(d->sconf); free(d->snr); free(d->pb); free(d->pc); free(d->inb); free(d->ring); free(d->rring);
    free(d->memo); free(d->ev_buf); free(d->rs_buf); env_drop(d);
    free(d);
}
