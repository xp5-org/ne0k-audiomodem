/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

/* ofdm_rl.c -- RobustLink frame walk.  See ofdm_rl.h; every constant below is
 * a copy of the _RL_* constant of the same name in ../ofdm_modem.py, where the
 * measurements behind it are written up. */

#include <math.h>
#include "ofdm_rl.h"
#include "ofdm_fft.h"
#include "ofdm_cfg.h"
#include "rs255.h"

#define RL_N_PRE      8
#define RL_RESYNC     24
#define RL_DD_ALPHA   0.15
#define RL_CC_K       7
#define RL_CC_P0      0133u
#define RL_CC_P1      0171u
#define RL_CC_DEPTH   8
#define RL_CC_HDR_AT  (2 * (16 + 32))
#define RL_CC_ITERS   3
#define RL_NW_BETA    0.05
#define RL_NW_SMOOTH  9
#define RL_CLK_N      61          /* np.arange(-3.0, 3.0001, 0.1)          */
#define RL_CLK_LO     (-3.0)
#define RL_CLK_STEP   0.1
#define RL_CLK_KP     0.4
#define RL_CLK_KI     0.04
#define RL_CLK_ALPHA  0.05
#define RL_PLEN_MAX   4096        /* header sanity bound, as the reference */
#define RL_NST        64

static const double RL_Q[RL_N_PRE] = { 1, 1, 1, -1, -1, 1, -1, 1 };

typedef struct { double re, im; } rlc;

struct ofdm_rl {
    int n_fft, cp_len, sym, bin_lo, n_occ, ecc, G, G_max;
    int track, fec, mrc, max_payload;
    int cap_bits;          /* uncoded walk: 16 + ecc*8 + 4096, as reference */
    int cap_sym;           /* coded walk: symbols of a max_payload frame    */
    int n_seq_max;         /* cap_sym + its re-sync symbols                 */
    int raw_cap;           /* bytes                                         */
    ofdm_fft  fft;
    rs255    *rs;
    ofdm_real *win;
    ofdm_cpx  *spec;
    rlc    *ikn;           /* 1/known                                       */
    double *theta;         /* 2*pi*(bin_lo+k)/N                             */
    rlc    *e0, *es;       /* clock search: exp(-j*g0*theta), exp(-j*dg*theta) */
    rlc    *Hb;            /* N_PRE x n_occ                                 */
    rlc    *H, *H0w, *Hs, *y, *Z, *T, *cH0;
    double *sgn, *sig2, *sig2r, *res2, *tmp, *srt;
    double *wn, *gpow0, *gerr;
    int    *gn;
    unsigned char *pn;     /* payload sign bits (0/1)                       */
    unsigned char *bits;   /* uncoded walk decisions                        */
    unsigned char *raw;
    /* coded walk */
    double *soft, *soft2, *cbuf, *txs, *tauv, *tfv;
    int    *seqi;
    rlc    *Ys, *rso, *Fs;
    unsigned char *info, *coded;
    unsigned long *vdec;
    double  pm[RL_NST], nm[RL_NST];
    unsigned char out0[1 << RL_CC_K], out1[1 << RL_CC_K];
    /* clock state */
    double tau, rho;
    /* last walk's per-group telemetry */
    int    last_G;
};

/* ---------------------------------------------------------------- helpers */

static size_t al8(size_t v) { return (v + 7u) & ~(size_t)7u; }

static rlc cmul(rlc a, rlc b)
{
    rlc r; r.re = a.re * b.re - a.im * b.im; r.im = a.re * b.im + a.im * b.re;
    return r;
}

static rlc cexpj(double ph) { rlc r; r.re = cos(ph); r.im = sin(ph); return r; }

static double cabs2(rlc a) { return a.re * a.re + a.im * a.im; }

static int parity7(unsigned v)
{
    v &= 0x7Fu; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return (int)(v & 1u);
}

/* np.convolve(v, ones(w), 'same') / np.convolve(ones(n), ones(w), 'same') */
static void fsmooth(const double *v, double *out, int n, int w)
{
    int i, j, h = w / 2;
    for (i = 0; i < n; i++) {
        double s = 0.0; int c = 0;
        for (j = i - h; j <= i - h + w - 1; j++)
            if (j >= 0 && j < n) { s += v[j]; c++; }
        out[i] = s / (double)c;
    }
}

/* Partial sort: afterwards a[k] is the k-th smallest, a[<k] <= a[k] <= a[>k]. */
static void select_kth(double *a, int n, int k)
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        double piv = a[(lo + hi) / 2], t;
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) { t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
        }
        if (k <= j) hi = j; else if (k >= i) lo = i; else return;
    }
}

static double median(const double *v, int n, double *scratch)
{
    int i; double lo, hi;
    for (i = 0; i < n; i++) scratch[i] = v[i];
    select_kth(scratch, n, n / 2);
    hi = scratch[n / 2];
    if (n & 1) return hi;
    lo = scratch[0];
    for (i = 1; i < n / 2; i++) if (scratch[i] > lo) lo = scratch[i];
    return 0.5 * (lo + hi);
}

/* least-squares line y = a1*x + a0 */
static void linfit(const double *x, const double *y, int n, double *a1, double *a0)
{
    double xm = 0, ym = 0, sxy = 0, sxx = 0; int i;
    for (i = 0; i < n; i++) { xm += x[i]; ym += y[i]; }
    xm /= n; ym /= n;
    for (i = 0; i < n; i++) {
        sxy += (x[i] - xm) * (y[i] - ym); sxx += (x[i] - xm) * (x[i] - xm);
    }
    *a1 = sxx > 0 ? sxy / sxx : 0.0;
    *a0 = ym - *a1 * xm;
}

static int pn_sign(const ofdm_rl *r, long k) { return r->pn[k] ? -1 : 1; }

/* one symbol's occupied carriers / known, FFT scaled by 1/sqrt(N) */
static void sym_fd(ofdm_rl *r, const double *rx, int pos, rlc *dst)
{
    int k, N = r->n_fft;
    double sc = 1.0 / sqrt((double)N);
    const double *s = rx + pos + r->cp_len;
    for (k = 0; k < N; k++) r->win[k] = (ofdm_real)s[k];
    ofdm_rfft(&r->fft, r->win, r->spec);
    for (k = 0; k < r->n_occ; k++) {
        rlc f; f.re = (double)r->spec[r->bin_lo + k].re * sc;
        f.im = (double)r->spec[r->bin_lo + k].im * sc;
        dst[k] = cmul(f, r->ikn[k]);
    }
}

static int block_H(ofdm_rl *r, const double *rx, int n, int start)
{
    int j;
    if (start < 0 || (long)start + (long)(RL_N_PRE - 1) * r->sym + r->cp_len
                     + r->n_fft > (long)n)
        return -1;
    for (j = 0; j < RL_N_PRE; j++)
        sym_fd(r, rx, start + j * r->sym, r->Hb + (size_t)j * r->n_occ);
    return 0;
}

static void wnorms(ofdm_rl *r, const rlc *H)
{
    int k, g;
    for (g = 0; g < r->G; g++) r->wn[g] = 0.0;
    for (k = 0; k < r->n_occ; k++) r->wn[k % r->G] += cabs2(H[k]) / r->sig2[k];
    for (g = 0; g < r->G; g++) r->wn[g] += 1e-12;
}

static void sig2_floor(ofdm_rl *r, double *s)
{
    int k; double fl = 1e-3 * median(s, r->n_occ, r->srt) + 1e-18;
    for (k = 0; k < r->n_occ; k++) if (s[k] < fl) s[k] = fl;
}

static void sig2_init(ofdm_rl *r)
{
    int j, k, n = r->n_occ;
    if (r->mrc != OFDM_RL_MRC_NOISE) {
        for (k = 0; k < n; k++) r->sig2[k] = 1.0;
        return;
    }
    for (k = 0; k < n; k++) {
        double s = 0.0;
        for (j = 0; j < RL_N_PRE; j++) {
            rlc d = r->Hb[(size_t)j * n + k];
            d.re = d.re * RL_Q[j] - r->H[k].re; d.im = d.im * RL_Q[j] - r->H[k].im;
            s += cabs2(d);
        }
        r->tmp[k] = s / (RL_N_PRE - 1);
    }
    fsmooth(r->tmp, r->sig2, n, RL_NW_SMOOTH);
    sig2_floor(r, r->sig2);
}

/* sig2 = (1-beta)*sig2 + beta*smooth(res2), mrc=noise only */
static void sig2_step(ofdm_rl *r)
{
    int k;
    if (r->mrc != OFDM_RL_MRC_NOISE) return;
    fsmooth(r->res2, r->tmp, r->n_occ, RL_NW_SMOOTH);
    for (k = 0; k < r->n_occ; k++)
        r->sig2[k] = (1.0 - RL_NW_BETA) * r->sig2[k] + RL_NW_BETA * r->tmp[k];
}

/* ------------------------------------------------------------ clock model */

/* Timing offset (samples) of observation Z relative to Href (_RLClock.delta). */
static double clk_delta(ofdm_rl *r, const rlc *Href, const rlc *Z, const double *s2)
{
    rlc acc[RL_CLK_N];
    double m[RL_CLK_N], off = 0.0;
    int j, k, best = 0;
    for (j = 0; j < RL_CLK_N; j++) acc[j].re = acc[j].im = 0.0;
    for (k = 0; k < r->n_occ; k++) {
        rlc x, ph = r->e0[k];
        x.re = (Href[k].re * Z[k].re + Href[k].im * Z[k].im) / s2[k];
        x.im = (Href[k].re * Z[k].im - Href[k].im * Z[k].re) / s2[k];
        for (j = 0; j < RL_CLK_N; j++) {
            rlc t = cmul(ph, x);
            acc[j].re += t.re; acc[j].im += t.im;
            ph = cmul(ph, r->es[k]);
        }
    }
    for (j = 0; j < RL_CLK_N; j++) {
        m[j] = sqrt(cabs2(acc[j]));
        if (m[j] > m[best]) best = j;
    }
    if (best > 0 && best < RL_CLK_N - 1) {
        double den = m[best - 1] - 2.0 * m[best] + m[best + 1];
        if (den < 0) off = 0.5 * (m[best - 1] - m[best + 1]) / den;
    }
    return RL_CLK_LO + best * RL_CLK_STEP + off * RL_CLK_STEP;
}

/* dst = src * exp(j*theta*tau) */
static void rotate(const ofdm_rl *r, const rlc *src, double tau, rlc *dst)
{
    int k;
    for (k = 0; k < r->n_occ; k++) dst[k] = cmul(src[k], cexpj(r->theta[k] * tau));
}

static void clk_init(ofdm_rl *r)
{
    int j, k, n = r->n_occ;
    double xs[RL_N_PRE], taus[RL_N_PRE], a0;
    rlc *Hm = r->T;                       /* = r->H: the preamble mean */
    for (k = 0; k < n; k++) Hm[k] = r->H[k];
    for (j = 0; j < RL_N_PRE; j++) {
        for (k = 0; k < n; k++) {
            r->Z[k].re = r->Hb[(size_t)j * n + k].re * RL_Q[j];
            r->Z[k].im = r->Hb[(size_t)j * n + k].im * RL_Q[j];
        }
        taus[j] = clk_delta(r, Hm, r->Z, r->sig2);
        xs[j] = (double)j;
    }
    linfit(xs, taus, RL_N_PRE, &r->rho, &a0);
    for (k = 0; k < n; k++) { r->cH0[k].re = 0.0; r->cH0[k].im = 0.0; }
    for (j = 0; j < RL_N_PRE; j++) {
        double t = (double)(j - (RL_N_PRE - 1)) * r->rho;
        for (k = 0; k < n; k++) {
            rlc hq = r->Hb[(size_t)j * n + k], v;
            hq.re *= RL_Q[j]; hq.im *= RL_Q[j];
            v = cmul(hq, cexpj(-r->theta[k] * t));
            r->cH0[k].re += v.re / RL_N_PRE; r->cH0[k].im += v.im / RL_N_PRE;
        }
    }
    r->tau = 0.0;
}

static void clk_predict(ofdm_rl *r)
{
    r->tau += r->rho;
    rotate(r, r->cH0, r->tau, r->H);
}

static void clk_update(ofdm_rl *r, const rlc *Z)
{
    int k; double e;
    rotate(r, r->cH0, r->tau, r->T);
    e = clk_delta(r, r->T, Z, r->sig2);
    r->tau += RL_CLK_KP * e;
    r->rho += RL_CLK_KI * e;
    for (k = 0; k < r->n_occ; k++) {
        rlc v = cmul(Z[k], cexpj(-r->theta[k] * r->tau));
        r->cH0[k].re = (1.0 - RL_CLK_ALPHA) * r->cH0[k].re + RL_CLK_ALPHA * v.re;
        r->cH0[k].im = (1.0 - RL_CLK_ALPHA) * r->cH0[k].im + RL_CLK_ALPHA * v.im;
    }
}

/* H = (1-a)*H + a*o */
static void ema(rlc *H, const rlc *o, int n, double a)
{
    int k;
    for (k = 0; k < n; k++) {
        H[k].re = (1.0 - a) * H[k].re + a * o[k].re;
        H[k].im = (1.0 - a) * H[k].im + a * o[k].im;
    }
}

/* Re-sync symbol: shared by both walks. */
static void resync_step(ofdm_rl *r)
{
    int k;
    if (r->track == OFDM_RL_TRACK_CLOCK) clk_predict(r);
    for (k = 0; k < r->n_occ; k++) {
        rlc d; d.re = r->Hs[k].re - r->H[k].re; d.im = r->Hs[k].im - r->H[k].im;
        r->res2[k] = cabs2(d);
    }
    sig2_step(r);
    if (r->track == OFDM_RL_TRACK_CLOCK) clk_update(r, r->Hs);
    else if (r->track == OFDM_RL_TRACK_DD) ema(r->H, r->Hs, r->n_occ, RL_DD_ALPHA);
    else ema(r->H, r->Hs, r->n_occ, 0.5);
    wnorms(r, r->H);
}

/* After a payload symbol's decisions (sgn): sig2, clock / dd update. */
static void payload_track(ofdm_rl *r)
{
    int k;
    for (k = 0; k < r->n_occ; k++) {
        r->Z[k].re = r->y[k].re * r->sgn[k]; r->Z[k].im = r->y[k].im * r->sgn[k];
    }
    if (r->mrc == OFDM_RL_MRC_NOISE) {
        for (k = 0; k < r->n_occ; k++) {
            rlc d; d.re = r->Z[k].re - r->H[k].re; d.im = r->Z[k].im - r->H[k].im;
            r->res2[k] = cabs2(d);
        }
        sig2_step(r);
    }
    if (r->track == OFDM_RL_TRACK_CLOCK) clk_update(r, r->Z);
    else if (r->track == OFDM_RL_TRACK_DD) ema(r->H, r->Z, r->n_occ, RL_DD_ALPHA);
}

static void preamble_mean(ofdm_rl *r)
{
    int j, k, n = r->n_occ;
    for (k = 0; k < n; k++) {
        double re = 0, im = 0;
        for (j = 0; j < RL_N_PRE; j++) {
            re += r->Hb[(size_t)j * n + k].re * RL_Q[j];
            im += r->Hb[(size_t)j * n + k].im * RL_Q[j];
        }
        r->H[k].re = re / RL_N_PRE; r->H[k].im = im / RL_N_PRE;
    }
}

static int bits_to_u16(const unsigned char *b)
{
    int v = 0, i;
    for (i = 0; i < 16; i++) v = (v << 1) | (b[i] & 1);
    return v;
}

static void pack_bits(const unsigned char *b, long nbits, unsigned char *out)
{
    long i;
    for (i = 0; i < (nbits + 7) / 8; i++) out[i] = 0;
    for (i = 0; i < nbits; i++)
        if (b[i] & 1) out[i >> 3] |= (unsigned char)(0x80u >> (i & 7));
}

static int rs_finish(ofdm_rl *r, int need_bytes, unsigned char *out, int out_cap)
{
    int err = 0, rc = rs255_decode(r->rs, r->raw, need_bytes, out, out_cap, &err);
    if (rc == -2) return OFDM_RL_ECAP;
    if (rc < 0) return OFDM_RL_ERS;
    return rc;
}

/* ------------------------------------------------------- convolutional code */

static long cc_encode(const ofdm_rl *r, const unsigned char *b, long n,
                      unsigned char *out)
{
    unsigned sr = 0, m = (1u << RL_CC_K) - 1u;
    long t, c = 0;
    for (t = 0; t < n + RL_CC_K - 1; t++) {
        sr = ((sr << 1) | (t < n ? (unsigned)(b[t] & 1u) : 0u)) & m;
        out[c++] = r->out0[sr]; out[c++] = r->out1[sr];
    }
    return c;
}

/* _viterbi: soft[k] > 0 = coded bit 0.  Writes nsoft/2 bits (tail included). */
static void viterbi(ofdm_rl *r, const double *soft, long nsoft, int terminated,
                    unsigned char *out)
{
    long n = nsoft / 2, t;
    int s, st;
    double *pm = r->pm, *nm = r->nm;
    for (s = 0; s < RL_NST; s++) pm[s] = -1e18;
    pm[0] = 0.0;
    for (t = 0; t < n; t++) {
        double a = soft[2 * t], b = soft[2 * t + 1], mx;
        unsigned long d0 = 0, d1 = 0;
        for (s = 0; s < RL_NST; s++) {
            int sr0 = s, sr1 = s | RL_NST;
            double c0 = pm[sr0 >> 1] + a * (1.0 - 2.0 * r->out0[sr0])
                                     + b * (1.0 - 2.0 * r->out1[sr0]);
            double c1 = pm[sr1 >> 1] + a * (1.0 - 2.0 * r->out0[sr1])
                                     + b * (1.0 - 2.0 * r->out1[sr1]);
            if (c1 > c0) {
                nm[s] = c1;
                if (s < 32) d0 |= 1ul << s; else d1 |= 1ul << (s - 32);
            } else nm[s] = c0;
        }
        r->vdec[2 * t] = d0; r->vdec[2 * t + 1] = d1;
        mx = nm[0];
        for (s = 1; s < RL_NST; s++) if (nm[s] > mx) mx = nm[s];
        for (s = 0; s < RL_NST; s++) pm[s] = nm[s] - mx;
    }
    st = 0;
    if (!terminated)
        for (s = 1; s < RL_NST; s++) if (pm[s] > pm[st]) st = s;
    for (t = n - 1; t >= 0; t--) {
        unsigned long w = st < 32 ? r->vdec[2 * t] : r->vdec[2 * t + 1];
        int d = (int)((w >> (st < 32 ? st : st - 32)) & 1ul);
        out[t] = (unsigned char)(st & 1);
        st = (st >> 1) | (d << (RL_CC_K - 2));
    }
}

/* _cc_block_map: coded bit k -> (symbol, group) */
static void cc_map(int G, long k, long *si, int *gi)
{
    long blk = (long)RL_CC_DEPTH * G, j = k % blk;
    *si = (k / blk) * RL_CC_DEPTH + j % RL_CC_DEPTH;
    *gi = (int)(j / RL_CC_DEPTH);
}

static long cc_nsym(int G, long n_coded)
{
    long blk = (long)RL_CC_DEPTH * G, nb = (n_coded + blk - 1) / blk;
    if (nb < 1) nb = 1;
    return nb * RL_CC_DEPTH;
}

static long n_info_of(const ofdm_rl *r, long plen) { return 16 + 8 * (plen + r->ecc); }

/* cbuf[k] = arr[si(k)*G + gi(k)], k < n */
static void cc_gather(ofdm_rl *r, const double *arr, long n)
{
    long k, si; int gi;
    for (k = 0; k < n; k++) { cc_map(r->G, k, &si, &gi); r->cbuf[k] = arr[si * r->G + gi]; }
}

/* ------------------------------------------------------------------- init */

static long info_len(int cap_sym, int G, int raw_cap)
{
    long a = 8L * raw_cap, b = (long)cap_sym * G / 2 + 8;
    return a > b ? a : b;
}

static int sizes(int n_fft, int n_occ, int ecc, int G, int fec, int max_payload,
                 int *cap_sym, int *n_seq, int *raw_cap, long *steps)
{
    long n_info;
    if (n_fft < 16 || n_occ < 1 || n_occ > n_fft / 2 || ecc < 1 || ecc > 254
        || G < 1 || G > n_occ || max_payload < 1 || max_payload > RL_PLEN_MAX
        || (fec != OFDM_RL_FEC_RS && fec != OFDM_RL_FEC_CC))
        return -1;
    n_info = 16 + 8L * (max_payload + ecc);
    *steps = n_info + RL_CC_K - 1;
    if (fec == OFDM_RL_FEC_CC) {
        long c = cc_nsym(G, 2 * *steps);
        /* the early header decode must fit too: first whole block past 96 */
        long h = cc_nsym(G, RL_CC_HDR_AT);
        *cap_sym = (int)(c > h ? c : h);
    } else {
        *cap_sym = 0;
    }
    *n_seq = *cap_sym + *cap_sym / RL_RESYNC + 1;
    *raw_cap = (max_payload > 512 ? max_payload : 512) + ecc + 2;
    {   /* the frame-bits encoder also needs rs255_encode's output */
        int blocks = (max_payload + 254 - ecc) / (255 - ecc) + 1;
        int enc = max_payload + blocks * ecc + 2;
        if (enc > *raw_cap) *raw_cap = enc;
    }
    return 0;
}

size_t ofdm_rl_workspace(int n_fft, int n_occupied, int ecc_bytes,
                         int n_groups, int fec, int max_payload)
{
    int cap_sym, n_seq, raw_cap, cap_bits;
    long steps;
    size_t n = (size_t)n_occupied, z, fw, rw;
    if (sizes(n_fft, n_occupied, ecc_bytes, n_groups, fec, max_payload,
              &cap_sym, &n_seq, &raw_cap, &steps))
        return 0;
    fw = ofdm_fft_workspace(n_fft);
    rw = rs255_workspace(ecc_bytes);
    if (!fw || !rw) return 0;
    cap_bits = 16 + ecc_bytes * 8 + 4096;
    z = al8(sizeof(struct ofdm_rl)) + al8(fw) + al8(rw)
      + al8((size_t)n_fft * sizeof(ofdm_real))
      + al8((size_t)(n_fft / 2 + 1) * sizeof(ofdm_cpx))
      + 3 * al8(n * sizeof(rlc))                         /* ikn e0 es       */
      + al8(n * sizeof(double))                          /* theta           */
      + al8((size_t)RL_N_PRE * n * sizeof(rlc))          /* Hb              */
      + 7 * al8(n * sizeof(rlc))                         /* H H0w Hs y Z T cH0 */
      + 6 * al8(n * sizeof(double))                      /* sgn sig2 sig2r res2 tmp srt */
      + 3 * al8((size_t)n_groups * sizeof(double))       /* wn gpow0 gerr   */
      + al8((size_t)n_groups * sizeof(int))
      + al8((size_t)(cap_bits + n_groups) > (size_t)cap_sym * n_groups
            ? (size_t)(cap_bits + n_groups) : (size_t)cap_sym * n_groups) /* pn */
      + al8((size_t)(cap_bits + n_groups))               /* bits            */
      + al8((size_t)raw_cap)                             /* raw             */
      + al8((size_t)info_len(cap_sym, n_groups, raw_cap)); /* info / encoder bits */
    if (fec == OFDM_RL_FEC_CC) {
        size_t ns = (size_t)cap_sym * n_groups;
        z += 4 * al8(ns * sizeof(double))                /* soft soft2 cbuf txs */
           + 2 * al8((size_t)n_seq * sizeof(double))     /* tauv tfv        */
           + al8((size_t)n_seq * sizeof(int))
           + al8((size_t)cap_sym * n * sizeof(rlc))      /* Ys              */
           + al8((size_t)(cap_sym / RL_RESYNC + 1) * n * sizeof(rlc))
           + al8((size_t)n_seq * n * sizeof(rlc))        /* Fs              */
           + al8((size_t)(2 * steps + 2 * RL_CC_DEPTH * n_groups)) /* coded */
           + al8((size_t)(ns / 2 + 1) * 2 * sizeof(unsigned long));
    }
    return z;
}

#define CARVE(ptr, type, count) do { ptr = (type *)p; \
    p += al8((size_t)(count) * sizeof(type)); } while (0)

int ofdm_rl_init(ofdm_rl **out, void *mem, size_t memlen,
                 int n_fft, int cp_len, int bin_lo, int n_occupied,
                 const double *known_re, const double *known_im,
                 unsigned sym_seed, int ecc_bytes, int n_groups,
                 int track, int fec, int mrc, int max_payload)
{
    ofdm_rl *r;
    unsigned char *p = (unsigned char *)mem;
    int cap_sym, n_seq, raw_cap, k;
    long steps, npn;
    size_t need, fw, rw, n = (size_t)n_occupied;
    if (!out || !mem || !known_re || cp_len < 0 || bin_lo < 0
        || bin_lo + n_occupied > n_fft / 2 + 1
        || track < OFDM_RL_TRACK_RESYNC || track > OFDM_RL_TRACK_CLOCK
        || (mrc != OFDM_RL_MRC_WHITE && mrc != OFDM_RL_MRC_NOISE))
        return -1;
    if (sizes(n_fft, n_occupied, ecc_bytes, n_groups, fec, max_payload,
              &cap_sym, &n_seq, &raw_cap, &steps))
        return -1;
    need = ofdm_rl_workspace(n_fft, n_occupied, ecc_bytes, n_groups, fec, max_payload);
    if (memlen < need) return -2;
    r = (ofdm_rl *)p; p += al8(sizeof(struct ofdm_rl));
    r->n_fft = n_fft; r->cp_len = cp_len; r->sym = n_fft + cp_len;
    r->bin_lo = bin_lo; r->n_occ = n_occupied; r->ecc = ecc_bytes;
    r->G = r->G_max = n_groups; r->track = track; r->fec = fec; r->mrc = mrc;
    r->max_payload = max_payload; r->cap_bits = 16 + ecc_bytes * 8 + 4096;
    r->cap_sym = cap_sym; r->n_seq_max = n_seq; r->raw_cap = raw_cap;
    r->last_G = 0;
    fw = ofdm_fft_workspace(n_fft);
    if (ofdm_fft_init(&r->fft, n_fft, p, fw)) return -3;
    p += al8(fw);
    rw = rs255_workspace(ecc_bytes);
    if (rs255_init(&r->rs, p, rw, ecc_bytes)) return -3;
    p += al8(rw);
    CARVE(r->win, ofdm_real, n_fft);
    CARVE(r->spec, ofdm_cpx, n_fft / 2 + 1);
    CARVE(r->ikn, rlc, n); CARVE(r->e0, rlc, n); CARVE(r->es, rlc, n);
    CARVE(r->theta, double, n);
    CARVE(r->Hb, rlc, (size_t)RL_N_PRE * n);
    CARVE(r->H, rlc, n); CARVE(r->H0w, rlc, n); CARVE(r->Hs, rlc, n);
    CARVE(r->y, rlc, n); CARVE(r->Z, rlc, n); CARVE(r->T, rlc, n);
    CARVE(r->cH0, rlc, n);
    CARVE(r->sgn, double, n); CARVE(r->sig2, double, n); CARVE(r->sig2r, double, n);
    CARVE(r->res2, double, n); CARVE(r->tmp, double, n); CARVE(r->srt, double, n);
    CARVE(r->wn, double, n_groups); CARVE(r->gpow0, double, n_groups);
    CARVE(r->gerr, double, n_groups); CARVE(r->gn, int, n_groups);
    npn = (long)r->cap_bits + n_groups;
    if ((long)cap_sym * n_groups > npn) npn = (long)cap_sym * n_groups;
    CARVE(r->pn, unsigned char, npn);
    CARVE(r->bits, unsigned char, r->cap_bits + n_groups);
    CARVE(r->raw, unsigned char, raw_cap);
    CARVE(r->info, unsigned char, info_len(cap_sym, n_groups, raw_cap));
    if (fec == OFDM_RL_FEC_CC) {
        size_t ns = (size_t)cap_sym * n_groups;
        CARVE(r->soft, double, ns); CARVE(r->soft2, double, ns);
        CARVE(r->cbuf, double, ns); CARVE(r->txs, double, ns);
        CARVE(r->tauv, double, n_seq); CARVE(r->tfv, double, n_seq);
        CARVE(r->seqi, int, n_seq);
        CARVE(r->Ys, rlc, (size_t)cap_sym * n);
        CARVE(r->rso, rlc, (size_t)(cap_sym / RL_RESYNC + 1) * n);
        CARVE(r->Fs, rlc, (size_t)n_seq * n);
        CARVE(r->coded, unsigned char, 2 * steps + 2 * RL_CC_DEPTH * n_groups);
        CARVE(r->vdec, unsigned long, (ns / 2 + 1) * 2);
    } else {
        r->soft = r->soft2 = r->cbuf = r->txs = r->tauv = r->tfv = 0;
        r->seqi = 0; r->Ys = r->rso = r->Fs = 0; r->coded = 0; r->vdec = 0;
    }
    for (k = 0; k < n_occupied; k++) {
        double re = known_re[k], im = known_im ? known_im[k] : 0.0;
        double m2 = re * re + im * im;
        if (m2 <= 0.0) return -1;
        r->ikn[k].re = re / m2; r->ikn[k].im = -im / m2;
        r->theta[k] = 2.0 * 3.14159265358979323846 * (double)(bin_lo + k) / n_fft;
        r->e0[k] = cexpj(-RL_CLK_LO * r->theta[k]);
        r->es[k] = cexpj(-RL_CLK_STEP * r->theta[k]);
    }
    ofdm_prbs(r->pn, (int)npn, sym_seed);
    for (k = 0; k < (1 << RL_CC_K); k++) {
        r->out0[k] = (unsigned char)parity7((unsigned)k & RL_CC_P0);
        r->out1[k] = (unsigned char)parity7((unsigned)k & RL_CC_P1);
    }
    *out = r;
    return 0;
}

int ofdm_rl_set_groups(ofdm_rl *r, int n_groups)
{
    if (!r || n_groups < 1 || n_groups > r->n_occ) return -1;
    if (n_groups > r->G_max) return -1;  /* group arrays and cc buffers sized at init */
    r->G = n_groups;
    return 0;
}

/* ---------------------------------------------------------- uncoded walk */

static int walk_rs(ofdm_rl *r, const double *rx, int n, int best,
                   unsigned char *out, int out_cap, ofdm_rl_stats *st)
{
    int G = r->G, N = r->n_fft, CP = r->cp_len, SYM = r->sym, g, k;
    int cap = r->cap_bits, need = cap, nb = 0, i = 0, pos, plen;
    int trk = r->track != OFDM_RL_TRACK_RESYNC || r->mrc == OFDM_RL_MRC_NOISE;
    double margin = 1e300, e2 = 0.0;
    pos = best + RL_N_PRE * SYM;
    sig2_init(r);
    wnorms(r, r->H);
    for (g = 0; g < G; g++) { r->gpow0[g] = r->wn[g]; r->gerr[g] = 0.0; r->gn[g] = 0; }
    if (r->track == OFDM_RL_TRACK_CLOCK) clk_init(r);

    while ((long)pos + CP + N <= (long)n && nb < (cap < need ? cap : need)) {
        if (i > 0 && i % RL_RESYNC == 0) {
            sym_fd(r, rx, pos, r->Hs);
            resync_step(r);
            pos += SYM;
            if ((long)pos + CP + N > (long)n) break;
        }
        sym_fd(r, rx, pos, r->y);
        if (r->track == OFDM_RL_TRACK_CLOCK) { clk_predict(r); wnorms(r, r->H); }
        for (g = 0; g < G; g++) {
            /* group g = carriers g, g+G, ... */
            rlc s; double sgnp = pn_sign(r, (long)i * G + g), dre, dim, dec;
            s.re = s.im = 0.0;
            for (k = g; k < r->n_occ; k += G) {
                s.re += (r->H[k].re * r->y[k].re + r->H[k].im * r->y[k].im) / r->sig2[k];
                s.im += (r->H[k].re * r->y[k].im - r->H[k].im * r->y[k].re) / r->sig2[k];
            }
            dre = s.re / r->wn[g] * sgnp; dim = s.im / r->wn[g] * sgnp;
            r->bits[nb++] = (unsigned char)(dre > 0 ? 0 : 1);
            dec = dre > 0 ? 1.0 : -1.0;
            r->gerr[g] += (dre - dec) * (dre - dec) + dim * dim;
            r->gn[g]++;
            if (fabs(dre) < margin) margin = fabs(dre);
            if (trk) for (k = g; k < r->n_occ; k += G) r->sgn[k] = dec * sgnp;
        }
        if (trk) {
            payload_track(r);
            wnorms(r, r->H);
            if (need == cap && nb >= 16) {
                plen = bits_to_u16(r->bits);
                if (plen > 0 && plen <= RL_PLEN_MAX) need = 16 + (plen + r->ecc) * 8;
                else break;
            }
        }
        i++;
        pos += SYM;
    }
    if (st) {
        int tot = 0;
        for (g = 0; g < G; g++) { tot += r->gn[g]; e2 += r->gerr[g]; }
        st->n_bits = tot; st->n_sym = i; st->cc_iters = -1;
        st->evm_pct = tot ? 100.0 * sqrt(e2 / tot) : -1.0;
        st->margin_min = margin == 1e300 ? -1.0 : margin;
        st->plen = nb >= 16 ? bits_to_u16(r->bits) : 0;
    }
    r->last_G = G;
    if (nb < 16) return OFDM_RL_ENOFRAME;
    plen = bits_to_u16(r->bits);
    {
        int need_bytes = plen + r->ecc, need_bits = 16 + need_bytes * 8;
        if (plen <= 0 || plen > RL_PLEN_MAX || nb < need_bits) return OFDM_RL_ENOFRAME;
        if (need_bytes > r->raw_cap) return OFDM_RL_EBIG;
        pack_bits(r->bits + 16, (long)need_bytes * 8, r->raw);
        return rs_finish(r, need_bytes, out, out_cap);
    }
}

/* ------------------------------------------------------------ coded walk */

/* observation k of the re-estimation sequence into dst (original frame) */
static void seq_obs(ofdm_rl *r, int k, rlc *dst)
{
    int i = r->seqi[k], c, n = r->n_occ, G = r->G;
    if (i < 0) {
        const rlc *o = r->rso + (size_t)(-i - 1) * n;
        for (c = 0; c < n; c++) dst[c] = o[c];
    } else {
        const rlc *Y = r->Ys + (size_t)i * n;
        const double *tx = r->txs + (size_t)i * G;
        for (c = 0; c < n; c++) {
            double s = tx[c % G];
            dst[c].re = Y[c].re * s; dst[c].im = Y[c].im * s;
        }
    }
}

/* _cc_reestimate: writes soft2[n_sym*G] */
static void cc_reestimate(ofdm_rl *r, long n_info, long n_sym, long n_coded)
{
    int G = r->G, n = r->n_occ, clk = r->track == OFDM_RL_TRACK_CLOCK;
    int n_seq = 0, k, c, pass;
    long i, j, si; int gi;
    double a = RL_DD_ALPHA, a1 = 0, a0 = 0;
    rlc *H0 = r->T, *F = r->Hs, *o = r->Z;

    cc_encode(r, r->info, n_info, r->coded);
    for (j = 0; j < n_sym * G; j++) r->txs[j] = 1.0;
    for (j = 0; j < n_coded; j++)
        if (r->coded[j]) { cc_map(G, j, &si, &gi); r->txs[si * G + gi] = -1.0; }
    for (j = 0; j < n_sym * G; j++) r->txs[j] *= pn_sign(r, j);
    for (i = 0; i < n_sym; i++) {
        if (i > 0 && i % RL_RESYNC == 0) r->seqi[n_seq++] = -(int)(i / RL_RESYNC);
        r->seqi[n_seq++] = (int)i;
    }
    for (k = 0; k < n_seq; k++) r->tfv[k] = 0.0;

    if (clk) {
        /* timing per observation against the walk's drift-free H0, a line
         * through it, H0 re-averaged on that line; twice */
        double *m = r->tauv;           /* tau per observation */
        for (c = 0; c < n; c++) H0[c] = r->cH0[c];
        for (pass = 0; pass < 2; pass++) {
            double sx = 0, sy = 0, sxy = 0, sxx = 0, xm, ym;
            for (k = 0; k < n_seq; k++) {
                double mk = (double)(k + 1);
                double tp = pass == 0 ? r->rho * mk : a1 * mk + a0;
                seq_obs(r, k, o);
                rotate(r, H0, tp, r->Fs);   /* Fs[0] row as scratch */
                m[k] = tp + clk_delta(r, r->Fs, o, r->sig2);
            }
            for (k = 0; k < n_seq; k++) { sx += k + 1; sy += m[k]; }
            xm = sx / n_seq; ym = sy / n_seq;
            for (k = 0; k < n_seq; k++) {
                sxy += (k + 1 - xm) * (m[k] - ym); sxx += (k + 1 - xm) * (k + 1 - xm);
            }
            a1 = sxx > 0 ? sxy / sxx : 0.0; a0 = ym - a1 * xm;
            for (c = 0; c < n; c++) H0[c].re = H0[c].im = 0.0;
            for (k = 0; k < n_seq; k++) {
                r->tfv[k] = a1 * (k + 1) + a0;
                seq_obs(r, k, o);
                for (c = 0; c < n; c++) {
                    rlc v = cmul(o[c], cexpj(-r->theta[c] * r->tfv[k]));
                    H0[c].re += v.re / n_seq; H0[c].im += v.im / n_seq;
                }
            }
        }
        a = RL_CLK_ALPHA;
    } else {
        for (c = 0; c < n; c++) H0[c] = r->H0w[c];
    }
    /* forward EMA: Fs[k] = state before observation k */
    for (c = 0; c < n; c++) F[c] = H0[c];
    for (k = 0; k < n_seq; k++) {
        rlc *row = r->Fs + (size_t)k * n;
        seq_obs(r, k, o);
        if (clk) rotate(r, o, -r->tfv[k], o);
        for (c = 0; c < n; c++) row[c] = F[c];
        ema(F, o, n, a);
    }
    /* backward EMA from the last forward state; Fs[k] <- 0.5*(F_k + B_k) */
    {
        rlc *B = r->y;
        const rlc *last = r->Fs + (size_t)(n_seq - 1) * n;
        for (c = 0; c < n; c++) B[c] = last[c];
        for (k = n_seq - 1; k >= 0; k--) {
            rlc *row = r->Fs + (size_t)k * n;
            seq_obs(r, k, o);
            if (clk) rotate(r, o, -r->tfv[k], o);
            for (c = 0; c < n; c++) {
                row[c].re = 0.5 * (row[c].re + B[c].re);
                row[c].im = 0.5 * (row[c].im + B[c].im);
            }
            ema(B, o, n, a);
        }
    }
    if (clk)
        for (k = 0; k < n_seq; k++) {
            rlc *row = r->Fs + (size_t)k * n;
            rotate(r, row, r->tfv[k], row);
        }
    if (r->mrc == OFDM_RL_MRC_NOISE) {
        int np = 0;
        for (c = 0; c < n; c++) r->tmp[c] = 0.0;
        for (k = 0; k < n_seq; k++) {
            const rlc *row = r->Fs + (size_t)k * n;
            if (r->seqi[k] < 0) continue;
            seq_obs(r, k, o);
            for (c = 0; c < n; c++) {
                rlc d; d.re = o[c].re - row[c].re; d.im = o[c].im - row[c].im;
                r->tmp[c] += cabs2(d);
            }
            np++;
        }
        for (c = 0; c < n; c++) r->res2[c] = r->tmp[c] / np;
        fsmooth(r->res2, r->sig2r, n, RL_NW_SMOOTH);
        sig2_floor(r, r->sig2r);
    } else {
        for (c = 0; c < n; c++) r->sig2r[c] = 1.0;
    }
    for (k = 0; k < n_seq; k++) {
        const rlc *row = r->Fs + (size_t)k * n, *Y;
        int g;
        i = r->seqi[k];
        if (i < 0) continue;
        Y = r->Ys + (size_t)i * n;
        for (g = 0; g < G; g++) {
            double sre = 0.0;
            for (c = g; c < n; c += G)
                sre += (row[c].re * Y[c].re + row[c].im * Y[c].im) / r->sig2r[c];
            r->soft2[i * G + g] = sre * pn_sign(r, i * G + g);
        }
    }
}

static int walk_cc(ofdm_rl *r, const double *rx, int n, int best,
                   unsigned char *out, int out_cap, ofdm_rl_stats *st)
{
    int G = r->G, D = RL_CC_DEPTH, N = r->n_fft, CP = r->cp_len, SYM = r->sym;
    int K1 = RL_CC_K - 1, g, k, it, plen = 0, rc = OFDM_RL_ERS;
    long need_sym = r->cap_sym, i = 0, n_coded, n_sym, n_info;
    int pos = best + RL_N_PRE * SYM;
    double err2 = 0.0;
    const double *arr;

    for (k = 0; k < r->n_occ; k++) r->H0w[k] = r->H[k];
    sig2_init(r);
    wnorms(r, r->H);
    for (g = 0; g < G; g++) r->gpow0[g] = r->wn[g];
    if (r->track == OFDM_RL_TRACK_CLOCK) clk_init(r);

    while ((long)pos + CP + N <= (long)n && i < need_sym) {
        if (i > 0 && i % RL_RESYNC == 0) {
            sym_fd(r, rx, pos, r->Hs);
            resync_step(r);
            for (k = 0; k < r->n_occ; k++)
                r->rso[(size_t)(i / RL_RESYNC - 1) * r->n_occ + k] = r->Hs[k];
            pos += SYM;
            if ((long)pos + CP + N > (long)n) break;
        }
        sym_fd(r, rx, pos, r->y);
        for (k = 0; k < r->n_occ; k++) r->Ys[(size_t)i * r->n_occ + k] = r->y[k];
        if (r->track == OFDM_RL_TRACK_CLOCK) { clk_predict(r); wnorms(r, r->H); }
        for (g = 0; g < G; g++) {
            double sre = 0.0, sim = 0.0, p = pn_sign(r, i * G + g), dre, dim, dec;
            for (k = g; k < r->n_occ; k += G) {
                sre += (r->H[k].re * r->y[k].re + r->H[k].im * r->y[k].im) / r->sig2[k];
                sim += (r->H[k].re * r->y[k].im - r->H[k].im * r->y[k].re) / r->sig2[k];
            }
            dre = sre / r->wn[g] * p; dim = sim / r->wn[g] * p;
            dec = dre > 0 ? 1.0 : -1.0;
            err2 += (dre - dec) * (dre - dec) + dim * dim;
            r->soft[i * G + g] = dre * r->wn[g];
            for (k = g; k < r->n_occ; k += G) r->sgn[k] = dec * p;
        }
        payload_track(r);
        wnorms(r, r->H);
        i++;
        pos += SYM;
        if (!plen && i % D == 0 && i * G >= RL_CC_HDR_AT) {
            long n_have = i * G;
            cc_gather(r, r->soft, n_have);
            viterbi(r, r->cbuf, n_have, 0, r->info);
            plen = bits_to_u16(r->info);
            if (plen <= 0 || plen > RL_PLEN_MAX) { plen = -1; break; }
            if (plen > r->max_payload) break;
            need_sym = cc_nsym(G, 2 * (n_info_of(r, plen) + K1));
        }
    }
    if (st) {
        st->n_bits = (int)(i * G); st->n_sym = (int)i; st->cc_iters = -1;
        st->evm_pct = i ? 100.0 * sqrt(err2 / (double)(i * G)) : -1.0;
        st->margin_min = -1.0;
    }
    r->last_G = G;
    for (g = 0; g < G; g++) { r->gerr[g] = 0.0; r->gn[g] = 0; }
    if (!plen && i >= D) {                 /* frame shorter than the early decode */
        long n_have = (i / D) * D * G;
        cc_gather(r, r->soft, n_have);
        viterbi(r, r->cbuf, n_have, 0, r->info);
        plen = bits_to_u16(r->info);
    }
    if (st) st->plen = plen > 0 ? plen : 0;
    if (plen <= 0 || plen > RL_PLEN_MAX) return OFDM_RL_ENOFRAME;
    if (plen > r->max_payload) return OFDM_RL_EBIG;
    n_info = n_info_of(r, plen);
    n_coded = 2 * (n_info + K1);
    n_sym = cc_nsym(G, n_coded);
    if (i < n_sym) return OFDM_RL_ENOFRAME;
    arr = r->soft;
    for (it = 0; it <= RL_CC_ITERS; it++) {
        cc_gather(r, arr, n_coded);
        viterbi(r, r->cbuf, n_coded, 1, r->info);
        if (st) st->cc_iters = it;
        if (bits_to_u16(r->info) == plen) {
            pack_bits(r->info + 16, n_info - 16, r->raw);
            rc = rs_finish(r, plen + r->ecc, out, out_cap);
            if (rc >= 0 || rc == OFDM_RL_ECAP) return rc;
        }
        if (it < RL_CC_ITERS) {
            cc_reestimate(r, n_info, n_sym, n_coded);
            arr = r->soft2;
        }
    }
    return OFDM_RL_ERS;
}

/* ------------------------------------------------------------------- API */

int ofdm_rl_walk(ofdm_rl *r, const double *rx, int n, int best,
                 unsigned char *out, int out_cap, ofdm_rl_stats *st)
{
    if (!r || !rx || !out || out_cap < 0) return OFDM_RL_EARGS;
    if (st) {
        st->evm_pct = -1.0; st->margin_min = -1.0; st->coherence = -1.0;
        st->n_bits = 0; st->n_sym = 0; st->plen = 0; st->cc_iters = -1;
    }
    if (block_H(r, rx, n, best)) return OFDM_RL_ENOFRAME;
    preamble_mean(r);
    if (r->fec == OFDM_RL_FEC_CC) return walk_cc(r, rx, n, best, out, out_cap, st);
    return walk_rs(r, rx, n, best, out, out_cap, st);
}

int ofdm_rl_group_stats(const ofdm_rl *r, double *evm_pct, double *pow_db, int cap)
{
    int g; double mx = 0.0;
    if (!r || cap < r->last_G) return -1;
    for (g = 0; g < r->last_G; g++) if (r->gpow0[g] > mx) mx = r->gpow0[g];
    for (g = 0; g < r->last_G; g++) {
        if (evm_pct) evm_pct[g] = r->gn[g] ? 100.0 * sqrt(r->gerr[g] / r->gn[g]) : -1.0;
        if (pow_db) pow_db[g] = r->gpow0[g] > 0 && mx > 0
                                ? 10.0 * log10(r->gpow0[g] / mx) : -999.0;
    }
    return r->last_G;
}

double ofdm_rl_q_coherence(ofdm_rl *r, const double *rx, int n, int start, int top_k)
{
    int j, k, nn;
    double acc = 0.0;
    if (!r || !rx || block_H(r, rx, n, start)) return 0.0;
    nn = r->n_occ;
    for (k = 0; k < nn; k++) {
        double sre = 0, sim = 0, p = 0, mag = 0;
        for (j = 0; j < RL_N_PRE; j++) {
            rlc h = r->Hb[(size_t)j * nn + k];
            sre += h.re * RL_Q[j]; sim += h.im * RL_Q[j];
            p += cabs2(h); mag += sqrt(cabs2(h));
        }
        r->tmp[k] = (sre * sre + sim * sim) / (RL_N_PRE * p + 1e-18);   /* c_k */
        r->srt[k] = mag / RL_N_PRE;                                       /* |H| */
    }
    if (top_k > nn) top_k = nn;
    if (top_k < 1) return 0.0;
    if (top_k == nn) {
        for (k = 0; k < nn; k++) acc += r->tmp[k];
        return acc / nn;
    }
    /* threshold = top_k-th largest magnitude; ties at the threshold are
     * resolved by index order, which is as arbitrary as argpartition's */
    for (k = 0; k < nn; k++) r->res2[k] = r->srt[k];
    select_kth(r->res2, nn, nn - top_k);
    {
        double thr = r->res2[nn - top_k];
        int above = 0, taken = 0;
        for (k = 0; k < nn; k++) if (r->srt[k] > thr) above++;
        for (k = 0; k < nn; k++) {
            if (r->srt[k] > thr || (r->srt[k] == thr && taken < top_k - above)) {
                acc += r->tmp[k];
                if (r->srt[k] == thr) taken++;
            }
        }
    }
    return acc / top_k;
}

long ofdm_rl_frame_bits(ofdm_rl *r, const unsigned char *payload, int len,
                        unsigned char *out, long out_cap)
{
    int enc, G;
    long nbits, n_sym, k, total;
    unsigned char *bits;
    if (!r || !payload || !out || len < 1 || len > r->max_payload || len > 0xFFFF)
        return -1;
    G = r->G;
    r->raw[0] = (unsigned char)(len >> 8); r->raw[1] = (unsigned char)(len & 0xFF);
    enc = rs255_encode(r->rs, payload, len, r->raw + 2, r->raw_cap - 2);
    if (enc < 0) return -1;
    nbits = 8L * (enc + 2);
    bits = r->info;
    for (k = 0; k < nbits; k++) bits[k] = (unsigned char)((r->raw[k >> 3] >> (7 - (k & 7))) & 1);
    if (r->fec == OFDM_RL_FEC_CC) {
        long n_coded = 2 * (nbits + RL_CC_K - 1), si; int gi;
        if (!r->coded || n_coded > 2 * (n_info_of(r, r->max_payload) + RL_CC_K - 1))
            return -1;
        cc_encode(r, bits, nbits, r->coded);
        n_sym = cc_nsym(G, n_coded);
        total = n_sym * G;
        if (total > out_cap) return -2;
        for (k = 0; k < total; k++) out[k] = 0;
        for (k = 0; k < n_coded; k++) {
            cc_map(G, k, &si, &gi);
            out[si * G + gi] = r->coded[k];
        }
        return total;
    }
    n_sym = (nbits + G - 1) / G;
    total = n_sym * G;
    if (total > out_cap) return -2;
    for (k = 0; k < total; k++) out[k] = k < nbits ? bits[k] : 0;
    return total;
}
