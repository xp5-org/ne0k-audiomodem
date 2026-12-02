/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_mary.c -- M-ary chirp spread spectrum, see css_mary.h.  C89. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "css_mary.h"
#include "css_enc.h"
#include "rs255.h"
#include "fftc.h"

#define CMY_PI 3.14159265358979323846
#define CMY_HDR_NSYM 6               /* header Reed-Solomon parity bytes: 3 bytes corrected, a chirp can touch 2 */
#define CMY_NCAND 3                  /* sync readings tried, best first, before a failed header gives the packet up */
#define CMY_PN_SEED 0x1FFu
#define CMY_Z_DET 12.0               /* preamble bar: mean + Z standard deviations of the summed noise spectrum */
#define CMY_Z_BUSY 9.0               /* carrier sense bar, the same way */
#ifndef CMY_SGN
#define CMY_SGN 1.0
#endif
#ifndef CMY_SNRK
#define CMY_SNRK 0.78
#endif
#define CMY_TRACK 0.1                /* share of a data chirp's peak offset taken into the frequency estimate */
#define CMY_PLL_KP 0.25              /* clock loop: share of a chirp's timing error taken into the timing */
#define CMY_PLL_KI 0.02              /* clock loop: share taken into the rate */
#define CMY_PLL_MAXPPM 300.0         /* clock loop: the widest rate it holds, ppm */
#define CMY_ROOM_SPAN 0.25           /* room read: echoes looked for up to this share of a symbol before and after the timing */
#define CMY_ROOM_MEM 16.0            /* room read: the most chirps the tracked response averages, so it follows a changing room */
#define CMY_DD_RATIO 2.0             /* room read: a decision is learned from when its tone beats the next best this many times */
#define CMY_ERA_HDR (CMY_HDR_NSYM - 2)   /* header bytes erased at most: 2 parity bytes stay to check the result */
#define CMY_SEED_T 5.9               /* clock seed: kept when it stands this many of its standard errors off the carried rate,
                                        the 0.1 % point of Student's t at the 5 degrees of freedom 8 preamble chirps leave */
#define CMY_SLIP 2                   /* a header that fails every effort is read again this many whole chirps early and late */
#define CMY_RESCAN_BAR 2.0           /* rescan: the best reading over the mean of every reading searched */

void cmy_defaults(cmy_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = 48000; c->f_min = 400.0; c->f_max = 2700.0; c->dur = 0.3;
    c->bits = 6; c->pre = 8; c->rs_t = 4; c->crc = 2; c->taper_cyc = 3.0;
    c->max_cfo = 0.0; c->effort = 3;
}

static void say(char *why, int cap, const char *s)
{
    if (why && cap > 0) { strncpy(why, s, (size_t)cap - 1); why[cap - 1] = 0; }
}

int cmy_geometry(const cmy_cfg *c, cmy_geom *g, char *why, int cap)
{
    double bw = c->f_max - c->f_min;
    int D, b;
    char m[240];
    memset(g, 0, sizeof *g);
    say(why, cap, "");
    g->sps = (int)(c->fs * c->dur);
    if (c->fs <= 0 || bw <= 0.0 || g->sps < 16) { say(why, cap, "css m-ary: no band or no symbol"); return -1; }
    g->T = (double)g->sps / c->fs;
    g->N = (int)floor(bw * g->T);
    if (g->N < 4) { say(why, cap, "css m-ary: the chirp spans fewer than 4 bins: a longer symbol or a wider band"); return -1; }
    g->bw = g->N / g->T;
    g->fc = 0.5 * (c->f_min + c->f_max);
    if (g->fc + 0.5 * g->bw >= 0.5 * c->fs) { say(why, cap, "css m-ary: the band reaches half the sample rate"); return -1; }
    D = (int)floor(c->fs / (1.5 * g->bw));
    if (D < 1) D = 1;
    while (D > 1 && g->sps % D) D--;
    g->D = D; g->Ns = g->sps / D; g->fs_d = (double)c->fs / D;
    b = c->bits < 1 ? 1 : c->bits > 12 ? 12 : c->bits;
    while (b > 1 && (1 << b) > g->N) b--;
    if (b != c->bits) {
        sprintf(m, "css m-ary: %d bits per chirp need %d bins and a %.3g s chirp over %.0f Hz spans %d: sending %d bits", c->bits,
                1 << (c->bits < 1 ? 1 : c->bits > 12 ? 12 : c->bits), g->T, bw, g->N, b);
        say(why, cap, m);
    }
    g->bits = b; g->M = 1 << b;
    return 0;
}

/* ---- framing */
static int crc_n(const cmy_cfg *c) { return c->crc == 4 ? 4 : 2; }
static int rs_len(int n, int nsym)
{
    int k = 255 - nsym;
    return nsym <= 0 ? n : n + ((n + k - 1) / k) * nsym;
}
static int hdr_syms(const cmy_geom *g) { return (CMY_HDR_BYTES * 8 + g->bits - 1) / g->bits; }
static int pay_bytes(const cmy_cfg *c, int n) { return rs_len(n + crc_n(c), 2 * c->rs_t); }
static int pay_syms(const cmy_cfg *c, const cmy_geom *g, int n) { return (pay_bytes(c, n) * 8 + g->bits - 1) / g->bits; }

int cmy_chirps(const cmy_cfg *c, int n)
{
    cmy_geom g;
    if (n < 1 || n > CMY_MAX_PKT || cmy_geometry(c, &g, 0, 0) != 0) return -1;
    return c->pre + CMY_NSYNC + hdr_syms(&g) + pay_syms(c, &g, n);
}

long cmy_tx_len(const cmy_cfg *c, int n)
{
    cmy_geom g;
    int k = cmy_chirps(c, n);
    if (k < 0 || cmy_geometry(c, &g, 0, 0) != 0) return -1;
    return (long)g.sps * (CMY_LEAD + CMY_TAIL + k);
}

/* PN9, x^9 + x^5 + 1: the whitening that keeps a run of equal bytes from reading as a preamble */
static void pn9(unsigned *st, unsigned char *b, int n)
{
    unsigned s = *st;
    int i, k;
    for (i = 0; i < n; i++) {
        unsigned m = 0;
        for (k = 0; k < 8; k++) {
            unsigned nb = (s ^ (s >> 5)) & 1u;
            m = (m << 1) | (s & 1u);
            s = (s >> 1) | (nb << 8);
        }
        b[i] ^= (unsigned char)m;
    }
    *st = s;
}

static void hdr_plain(int len, unsigned char *h)
{
    unsigned char t[2];
    t[0] = (unsigned char)(len & 0xFF); t[1] = (unsigned char)((len >> 8) & 1);
    h[0] = t[0];
    h[1] = (unsigned char)(t[1] | ((css_crc16(t, 2) & 0x7F) << 1));
}

static int hdr_len(const unsigned char *h)
{
    unsigned char t[2];
    int len = h[0] | ((h[1] & 1) << 8);
    t[0] = h[0]; t[1] = (unsigned char)(h[1] & 1);
    if ((int)((h[1] >> 1) & 0x7F) != (int)(css_crc16(t, 2) & 0x7F)) return -1;
    return len >= 1 && len <= CMY_MAX_PKT ? len : -1;
}

typedef struct { void *mem; rs255 *rs; } cmy_rs;

static int rs_open(cmy_rs *q, int nsym)
{
    size_t w;
    q->mem = 0; q->rs = 0;
    if (nsym <= 0) return 0;
    w = rs255_workspace(nsym);
    q->mem = w ? malloc(w) : 0;
    if (!q->mem || rs255_init(&q->rs, q->mem, w, nsym) != 0) { free(q->mem); q->mem = 0; q->rs = 0; return -1; }
    return 0;
}

static int get_sym(const unsigned char *by, int nby, int i, int b)
{
    long bit = (long)i * b;
    int v = 0, k;
    for (k = 0; k < b; k++, bit++) v = (v << 1) | (bit / 8 < nby ? (by[bit / 8] >> (7 - (int)(bit % 8))) & 1 : 0);
    return v;
}

static void put_sym(unsigned char *by, int nby, int i, int b, int v)
{
    long bit = (long)i * b;
    int k;
    for (k = b - 1; k >= 0; k--, bit++)
        if (bit / 8 < nby && ((v >> k) & 1)) by[bit / 8] |= (unsigned char)(0x80 >> (int)(bit % 8));
}

/* header then payload, whitened as one stream: hb[CMY_HDR_BYTES], pb[pay_bytes]; 0 ok */
static int frame_bytes(const cmy_cfg *c, const unsigned char *pkt, int n, unsigned char *hb, unsigned char *pb)
{
    unsigned char h[2], *tmp;
    unsigned st = CMY_PN_SEED;
    unsigned long crc;
    int k = crc_n(c), i, np = pay_bytes(c, n), rc = 0;
    cmy_rs rh, rp;
    tmp = (unsigned char *)malloc((size_t)n + 8);
    if (!tmp || rs_open(&rh, CMY_HDR_NSYM) != 0) { free(tmp); return -1; }
    if (rs_open(&rp, 2 * c->rs_t) != 0) { free(tmp); free(rh.mem); return -1; }
    hdr_plain(n, h);
    if (rs255_encode(rh.rs, h, 2, hb, CMY_HDR_BYTES) != CMY_HDR_BYTES) rc = -1;
    memcpy(tmp, pkt, (size_t)n);
    crc = k == 2 ? (unsigned long)css_crc16(pkt, n) : css_crc32(pkt, n);
    for (i = 0; i < k; i++) tmp[n + i] = (unsigned char)((crc >> (8 * (k - 1 - i))) & 0xFF);
    if (rp.rs) { if (rs255_encode(rp.rs, tmp, n + k, pb, np) != np) rc = -1; }
    else memcpy(pb, tmp, (size_t)np);
    pn9(&st, hb, CMY_HDR_BYTES);
    pn9(&st, pb, np);
    free(tmp); free(rh.mem); free(rp.mem);
    return rc;
}

long cmy_tx_build(const cmy_cfg *c, const unsigned char *pkt, int n, float *re, float *im, long cap, long *first_chirp)
{
    cmy_geom g;
    long total = cmy_tx_len(c, n), pos;
    int nsym, hs, s, i, nt, np;
    unsigned char hb[CMY_HDR_BYTES], *pb;
    double ph = 0.0, taper_s;
    if (total < 0 || total > cap || cmy_geometry(c, &g, 0, 0) != 0) return -1;
    np = pay_bytes(c, n);
    pb = (unsigned char *)malloc((size_t)np + 4);
    if (!pb) return -2;
    if (frame_bytes(c, pkt, n, hb, pb) != 0) { free(pb); return -3; }
    nsym = cmy_chirps(c, n); hs = hdr_syms(&g);
    memset(re, 0, sizeof(float) * (size_t)total);
    if (im) memset(im, 0, sizeof(float) * (size_t)total);
    taper_s = c->taper_cyc > 0.0 ? c->taper_cyc / c->f_max : 0.0;
    nt = (int)floor(taper_s * c->fs + 0.5);
    if (nt > g.sps / 2) nt = g.sps / 2;
    pos = (long)g.sps * CMY_LEAD;
    if (first_chirp) *first_chirp = pos;
    for (s = 0; s < nsym; s++) {
        int down = s >= c->pre && s < c->pre + CMY_NSYNC, v = 0;
        long k;
        if (s >= c->pre + CMY_NSYNC + hs) v = get_sym(pb, np, s - c->pre - CMY_NSYNC - hs, g.bits);
        else if (s >= c->pre + CMY_NSYNC) v = get_sym(hb, CMY_HDR_BYTES, s - c->pre - CMY_NSYNC, g.bits);
        k = (long)v * g.N / g.M;
        for (i = 0; i < g.sps; i++) {
            double t = (i + 0.5) / c->fs, f, u, a = 1.0;
            if (down) f = 0.5 * g.bw - g.bw * (t / g.T);
            else { u = t / g.T + (double)k / g.N; u -= floor(u); f = -0.5 * g.bw + g.bw * u; }
            ph += 2.0 * CMY_PI * (g.fc + f) / c->fs;
            if (ph > 2.0 * CMY_PI) ph -= 2.0 * CMY_PI * floor(ph / (2.0 * CMY_PI));
            if (nt >= 2 && s == 0 && i < nt) a = 0.5 - 0.5 * cos(CMY_PI * (i + 0.5) / nt);
            if (nt >= 2 && s == nsym - 1 && i >= g.sps - nt) a = 0.5 - 0.5 * cos(CMY_PI * (g.sps - i - 0.5) / nt);
            re[pos + i] = (float)(a * cos(ph));
            if (im) im[pos + i] = (float)(a * sin(ph));
        }
        pos += g.sps;
    }
    free(pb);
    return total;
}

/* ---- receiver */
enum { ST_SEARCH, ST_SYNC, ST_HDR, ST_PAY };

struct cmy_rx {
    cmy_cfg c;
    cmy_geom g;
    cmy_cb cb;
    int     K, R, span;
    double  thr, thr_busy;
    /* front end: mix to baseband, lowpass, keep every D-th sample */
    int     hh;
    double *h;
    double  nr, ni, rr, ri;          /* oscillator and its step */
    long    nco_n;
    float  *mr, *mi; long mb0, mbn, mbcap;   /* mixed device samples from device index mb0 */
    long    dk, dfed;                /* next receiver sample: centred on device sample D * dk; device samples taken */
    int     h2h;                     /* the band filter at the receiver rate: B' / 2, so a bin holds no noise from outside */
    double *h2;
    float  *sr1, *si1; long s1b0, s1n, s1cap, k2;   /* first-stage samples from index s1b0; k2: the next band-filtered one */
    float  *hr, *hi; long hb0, hbn, hbcap;   /* receiver samples from index hb0 */
    /* one symbol's spectrum */
    fftc_any fft;
    double *xr, *xi, *yr, *yi, *P, *cr, *ci;
    /* search and sync */
    double *ring, *sum, *gd, *tmp;
    long    ws, w0, q, jq;
    int     state;
    /* the packet */
    double  D0, fcT, snr_acc;
    double  cx[CMY_NCAND], cs[CMY_NCAND];   /* sync readings: frequency offset in bins, first down chirp */
    int     ncand, icand;
    int     snr_n, sym, hs, ps, len, rs_fixed;
    unsigned pn;
    unsigned char hb[CMY_HDR_BYTES], *pb, *out;
    int     pbcap;
    cmy_rs  rh, rp;
    cmy_stats st;
    /* clock loop, receiver samples: timing correction, its change per chirp, the change the last good packet ended with */
    double  tadj, drift, drift_carry;   /* drift: receiver samples each chirp comes later than the last; a fast sender is negative */
    double  sv_fcT, sv_tadj, sv_drift;   /* loop state at the payload's first chirp, for a payload read again */
    unsigned sv_pn;                   /* and the whitening's */
    /* effort */
    double  x0max;                    /* the widest sender offset considered, bins */
    double  bx, bs;                   /* the reading the packet is read at: offset in bins, first down chirp */
    double  px, pxs;                  /* the best reading found so far, which the room fit is made at */
    int     have_p;
    double  b0, b1;                   /* the span the fast sync searched for the down chirps: the rescan searches it too */
    double  keep0;                    /* the first receiver sample an escalation may read */
    int     tier, t2_done, t3_done, room;      /* room: 0 single path, 1 the room read, 2 the payload read again with the room learned */
    double  D0b;                      /* the data start the reading gave, before a whole-chirp slip was tried */
    double  drift_seed;               /* the rate the clock loop starts this reading from: the preamble's, see seed_rate */
    int     slip;                     /* slips tried on this reading: early 1, late 1, early 2, late 2 ... */
    /* room read: the response over taps at delays d0 .. d0 + nd - 1 receiver samples from the reading's timing */
    int     d0, nd;
    double *Hr, *Hi;                  /* the response as measured, averaged over neff chirps */
    double *Wr, *Wi;                  /* the taps the read uses: H shrunk by the noise in it, 0 below it */
    int     wlo, whi;                 /* the first and last tap of W that is not 0 */
    double  s2, neff;                 /* the noise power of one chirp's measurement of a tap; chirps averaged */
    double *ar, *ai;                  /* each preamble chirp's measurement, pre - 1 rows of nd */
    double *qr, *qi;                  /* one chirp's reference, Ns */
    float  *zr, *zi;                  /* the window through the room's matched filter, Ns */
    double *mg;                       /* each data chirp's margin, best tone over the next best: erasures */
    int     mgcap;
};

static void rlog(cmy_rx *r, const char *s) { if (r->cb.on_log) r->cb.on_log(r->cb.user, s); }
static long hb_end(const cmy_rx *r) { return r->hb0 + r->hbn; }

static void search_reset(cmy_rx *r, long ws)
{
    r->state = ST_SEARCH; r->ws = r->w0 = ws; r->q = 0;
    memset(r->sum, 0, sizeof(double) * (size_t)r->g.Ns);
}

cmy_rx *cmy_rx_new(const cmy_cfg *c, const cmy_cb *cb, char *err, int errlen)
{
    cmy_rx *r;
    char why[240], m[400];
    int Ns, n, j;
    double df, fco, sw = 0.0;
    r = (cmy_rx *)calloc(1, sizeof *r);
    if (!r) { say(err, errlen, "css m-ary rx: out of memory"); return 0; }
    r->c = *c;
    if (cb) r->cb = *cb;
    if (cmy_geometry(c, &r->g, why, sizeof why) != 0) { say(err, errlen, why); free(r); return 0; }
    if (why[0]) rlog(r, why);
    if (r->c.pre < 4) r->c.pre = 4;
    if (r->c.pre > 64) r->c.pre = 64;
    if (r->c.rs_t < 0) r->c.rs_t = 0;
    if (r->c.rs_t > 32) r->c.rs_t = 32;
    Ns = r->g.Ns;
    r->K = r->c.pre - 2 < 2 ? 2 : r->c.pre - 2;
    r->span = r->c.pre + 2;
    r->R = r->K + r->span + 6;
    r->thr = 1.0 + CMY_Z_DET / sqrt(2.0 * r->K);
    r->thr_busy = 1.0 + CMY_Z_BUSY / sqrt(2.0 * r->K);
    /* the lowpass: Blackman-windowed sinc, cut at fs_d / 2, its transition between B' / 2 and fs_d - B' / 2 */
    df = r->g.fs_d - r->g.bw;
    r->hh = r->g.D > 1 ? (int)ceil(2.75 * c->fs / df) : 0;
    r->h = (double *)malloc(sizeof(double) * (size_t)(2 * r->hh + 1));
    fco = 0.5 * r->g.fs_d / c->fs;
    if (r->h) {
        for (j = -r->hh; j <= r->hh; j++) {
            double x = j ? sin(2.0 * CMY_PI * fco * j) / (CMY_PI * j) : 2.0 * fco;
            double w = r->hh ? 0.42 + 0.5 * cos(CMY_PI * j / (r->hh + 1)) + 0.08 * cos(2.0 * CMY_PI * j / (r->hh + 1)) : 1.0;
            r->h[j + r->hh] = x * w; sw += x * w;
        }
        for (j = 0; j <= 2 * r->hh; j++) r->h[j] /= sw;
    }
    /* the band filter: Blackman-windowed sinc, flat to B' / 2, stopped 10 % of B' beyond it */
    r->h2h = (int)ceil(27.5 * r->g.fs_d / r->g.bw);
    r->h2 = (double *)malloc(sizeof(double) * (size_t)(2 * r->h2h + 1));
    fco = 0.55 * r->g.bw / r->g.fs_d;
    sw = 0.0;
    if (r->h2) {
        for (j = -r->h2h; j <= r->h2h; j++) {
            double x = j ? sin(2.0 * CMY_PI * fco * j) / (CMY_PI * j) : 2.0 * fco;
            double w = 0.42 + 0.5 * cos(CMY_PI * j / (r->h2h + 1)) + 0.08 * cos(2.0 * CMY_PI * j / (r->h2h + 1));
            r->h2[j + r->h2h] = x * w; sw += x * w;
        }
        for (j = 0; j <= 2 * r->h2h; j++) r->h2[j] /= sw;
    }
    r->s1cap = 2L * r->h2h + 8192;
    r->sr1 = (float *)calloc((size_t)r->s1cap, sizeof(float));
    r->si1 = (float *)calloc((size_t)r->s1cap, sizeof(float));
    r->s1b0 = -r->h2h; r->s1n = r->h2h; r->k2 = 0;
    r->rr = cos(-2.0 * CMY_PI * r->g.fc / c->fs); r->ri = sin(-2.0 * CMY_PI * r->g.fc / c->fs);
    r->nr = 1.0; r->ni = 0.0;
    r->mbcap = 2L * r->hh + 8192;
    r->mr = (float *)calloc((size_t)r->mbcap, sizeof(float));
    r->mi = (float *)calloc((size_t)r->mbcap, sizeof(float));
    r->mb0 = -r->hh; r->mbn = r->hh;
    r->hbcap = (long)(r->K + r->span + 16) * Ns;
    r->hr = (float *)malloc(sizeof(float) * (size_t)r->hbcap);
    r->hi = (float *)malloc(sizeof(float) * (size_t)r->hbcap);
    r->xr = (double *)malloc(sizeof(double) * 7 * (size_t)Ns);
    r->ring = (double *)calloc((size_t)(r->R + 3 + r->span + 2) * (size_t)Ns, sizeof(double));
    r->pbcap = pay_bytes(&r->c, CMY_MAX_PKT) + 8;
    r->pb = (unsigned char *)malloc((size_t)r->pbcap);
    r->out = (unsigned char *)malloc((size_t)r->pbcap);
    r->d0 = -(int)ceil(CMY_ROOM_SPAN * Ns); r->nd = 1 - 2 * r->d0;
    r->Hr = (double *)malloc(sizeof(double) * 4 * (size_t)r->nd);
    r->ar = (double *)malloc(sizeof(double) * 2 * (size_t)(r->c.pre - 1) * (size_t)r->nd);
    r->qr = (double *)malloc(sizeof(double) * 2 * (size_t)Ns);
    r->zr = (float *)malloc(sizeof(float) * 2 * (size_t)Ns);
    r->mgcap = hdr_syms(&r->g) + pay_syms(&r->c, &r->g, CMY_MAX_PKT) + 1;
    r->mg = (double *)malloc(sizeof(double) * (size_t)r->mgcap);
    if (r->c.effort < 1) r->c.effort = 1;
    if (r->c.effort > 3) r->c.effort = 3;
    r->x0max = r->c.max_cfo > 0.0 ? r->c.max_cfo * r->g.T : 0.25 * Ns;
    if (r->x0max > 0.25 * Ns) r->x0max = 0.25 * Ns;
    if (!r->h || !r->h2 || !r->sr1 || !r->si1 || !r->mr || !r->mi || !r->hr || !r->hi || !r->xr || !r->ring || !r->pb || !r->out || !r->Hr || !r->ar || !r->qr || !r->zr || !r->mg || fftc_any_init(&r->fft, Ns) != 0 ||
        rs_open(&r->rh, CMY_HDR_NSYM) != 0 || rs_open(&r->rp, 2 * r->c.rs_t) != 0) {
        say(err, errlen, "css m-ary rx: out of memory");
        cmy_rx_free(r);
        return 0;
    }
    r->Hi = r->Hr + r->nd; r->Wr = r->Hi + r->nd; r->Wi = r->Wr + r->nd;
    r->ai = r->ar + (size_t)(r->c.pre - 1) * r->nd; r->qi = r->qr + Ns; r->zi = r->zr + Ns;
    r->xi = r->xr + Ns; r->yr = r->xi + Ns; r->yi = r->yr + Ns; r->P = r->yi + Ns; r->cr = r->P + Ns; r->ci = r->cr + Ns;
    r->sum = r->ring + (size_t)r->R * Ns; r->tmp = r->sum + Ns; r->gd = r->tmp + 2 * (size_t)Ns;
    for (n = 0; n < Ns; n++) {                /* the base up chirp at the receiver's rate */
        double t = n / r->g.fs_d, p = 2.0 * CMY_PI * (-0.5 * r->g.bw * t + 0.5 * r->g.bw * t * t / r->g.T);
        r->cr[n] = cos(p); r->ci[n] = sin(p);
    }
    search_reset(r, 0);
    r->st.threshold = r->thr;
    r->st.bytes = sizeof *r + sizeof(double) * (2 * r->hh + 1 + 7 * (size_t)Ns + (size_t)(r->R + 3 + r->span + 2) * Ns) +
                  sizeof(float) * 2 * (size_t)(r->mbcap + r->hbcap + Ns) + 2 * (size_t)r->pbcap +
                  sizeof(double) * (4 * (size_t)r->nd + 2 * (size_t)(r->c.pre - 1) * r->nd + 2 * (size_t)Ns + (size_t)r->mgcap);
    sprintf(m, "css rx: M-ary chirps, %d bits per chirp over %.0f Hz around %.0f Hz, %.3g s, %d bins, receiver at %.0f Hz, "
            "preamble %d up + %d down, preamble bar %.2f, RS t %d, CRC-%d, filters %d + %d taps, sender offset up to %.0f Hz, effort %d",
            r->g.bits, r->g.bw, r->g.fc, r->g.T, r->g.N, r->g.fs_d, r->c.pre, CMY_NSYNC, r->thr, r->c.rs_t, 8 * crc_n(&r->c),
            2 * r->hh + 1, 2 * r->h2h + 1, r->x0max / r->g.T, r->c.effort);
    rlog(r, m);
    return r;
}

void cmy_rx_free(cmy_rx *r)
{
    if (!r) return;
    free(r->h); free(r->h2); free(r->sr1); free(r->si1); free(r->mr); free(r->mi); free(r->hr); free(r->hi); free(r->xr); free(r->ring); free(r->pb); free(r->out);
    free(r->Hr); free(r->ar); free(r->qr); free(r->zr); free(r->mg); fftc_any_free(&r->fft); free(r->rh.mem); free(r->rp.mem); free(r);
}

/* P = |FFT(z[0 .. Ns) * dechirp * e^{-i 2 pi off n / Ns})|^2; down: the down-chirp dechirp */
static void spec_of(cmy_rx *r, const float *zr, const float *zi, double off, int down)
{
    int Ns = r->g.Ns, n;
    double ar = 1.0, ai = 0.0, sr = cos(-2.0 * CMY_PI * off / Ns), si = sin(-2.0 * CMY_PI * off / Ns);
    for (n = 0; n < Ns; n++) {
        double fr = r->cr[n], fi = down ? r->ci[n] : -r->ci[n];
        double pr = zr[n] * fr - zi[n] * fi, pi = zr[n] * fi + zi[n] * fr, t;
        r->xr[n] = pr * ar - pi * ai; r->xi[n] = pr * ai + pi * ar;
        t = ar * sr - ai * si; ai = ar * si + ai * sr; ar = t;
        if ((n & 63) == 63) { t = 1.0 / sqrt(ar * ar + ai * ai); ar *= t; ai *= t; }
    }
    fftc_any_run(&r->fft, r->xr, r->xi, r->yr, r->yi);
    for (n = 0; n < Ns; n++) r->P[n] = r->yr[n] * r->yr[n] + r->yi[n] * r->yi[n];
}

/* the same for the history's window from receiver sample w */
static void spec(cmy_rx *r, long w, double off, int down)
{
    spec_of(r, r->hr + (w - r->hb0), r->hi + (w - r->hb0), off, down);
}

static long md(long a, long m) { a %= m; return a < 0 ? a + m : a; }

/* a chirp's energy at tone k: the part before its wrap at k, the part after at k - N, or k + N for a down chirp */
static double gval(const cmy_rx *r, long k, int down)
{
    return r->P[md(k, r->g.Ns)] + r->P[md(k + (down ? r->g.N : -r->g.N), r->g.Ns)];
}

static double parab(double a, double b, double c)
{
    double den = a - 2.0 * b + c, p = den < 0.0 ? 0.5 * (a - c) / den : 0.0;
    return p > 0.5 ? 0.5 : p < -0.5 ? -0.5 : p;
}

/* the peak of a circular spectrum, interpolated; *score: peak over mean */
static double peak(const double *s, int n, double *score)
{
    int v, best = 0;
    double tot = 0.0;
    for (v = 0; v < n; v++) { tot += s[v]; if (s[v] > s[best]) best = v; }
    *score = tot > 0.0 ? s[best] * n / tot : 0.0;
    return best + parab(s[(best + n - 1) % n], s[best], s[(best + 1) % n]);
}

static void window(cmy_rx *r)
{
    int Ns = r->g.Ns, N = r->g.N, v;
    long q = r->q;
    double *g = r->ring + (size_t)(q % r->R) * Ns, sc;
    spec(r, r->ws, 0.0, 0);
    for (v = 0; v < Ns; v++) g[v] = r->P[v] + r->P[(v + Ns - N) % Ns];
    if (q >= r->K) { const double *o = r->ring + (size_t)((q - r->K) % r->R) * Ns; for (v = 0; v < Ns; v++) r->sum[v] += g[v] - o[v]; }
    else for (v = 0; v < Ns; v++) r->sum[v] += g[v];
    if (r->state == ST_SYNC && q > r->jq && q <= r->jq + r->span + 2) {
        double *d = r->gd + (size_t)(q - r->jq - 1) * Ns;
        spec(r, r->ws, 0.0, 1);
        for (v = 0; v < Ns; v++) d[v] = r->P[v] + r->P[(v + N) % Ns];
    }
    r->q++; r->ws += Ns; r->st.windows++;
    if (q + 1 >= r->K) {
        peak(r->sum, Ns, &sc);
        r->st.last_score = sc;
        if (r->state == ST_SEARCH && sc >= r->thr) { r->state = ST_SYNC; r->jq = q; r->st.detects++; }
    }
}

/* the energy of a chirp that starts at x exactly, read at the offset the sync found */
static double aligned(cmy_rx *r, double x, int down)
{
    long w = (long)floor(x + 0.5);
    double dd = w - x, off = down ? r->fcT - r->g.N * dd / r->g.Ns : r->fcT + r->g.N * dd / r->g.Ns;
    if (w < r->hb0 || w + r->g.Ns > hb_end(r)) return 0.0;
    spec(r, w, off, down);
    return gval(r, 0, down);
}

/* a tone between bins: a, b, c the spectrum at bins -1, 0, +1; adds into p[0] and p[1] the numerator and denominator of
   its offset, Re((a - c) conj(2 b - a - c)) / |2 b - a - c|^2, which is exact for one tone in a rectangular window and
   sums over chirps whatever their phase */
static void tone_at(double *p, double ar, double ai, double br, double bi, double cr, double ci)
{
    double nr = ar - cr, ni = ai - ci, dr = 2.0 * br - ar - cr, di = 2.0 * bi - ai - ci;
    p[0] += nr * dr + ni * di;
    p[1] += dr * dr + di * di;
}

/* the offset sums of a chirp that starts at x, its whole sweep in one window, into p; 0 when x is outside the history */
static int near0(cmy_rx *r, double x, int down, double *p)
{
    long w = (long)floor(x + 0.5);
    double dd = w - x, off = down ? r->fcT - r->g.N * dd / r->g.Ns : r->fcT + r->g.N * dd / r->g.Ns;
    long a, c;
    if (w < r->hb0 || w + r->g.Ns > hb_end(r)) return 0;
    spec(r, w, off, down);
    a = md(-1, r->g.Ns); c = 1;
    tone_at(p, r->yr[a], r->yi[a], r->yr[0], r->yi[0], r->yr[c], r->yi[c]);
    return 1;
}

static double frac(const double *p)
{
    double f = p[1] > 0.0 ? p[0] / p[1] : 0.0;
    return f > 0.5 ? 0.5 : f < -0.5 ? -0.5 : f;
}

/* A sync reading's tones come from windows that cut the chirps in two, so their peaks are a fraction of a tone out,
   and the data chirps, all up chirps, read at the down tone's error.  With the chirp starts known, windows on the
   preamble's up chirps and on the down chirps hold each chirp whole: the up tone sits at the frequency error plus the
   timing error as a tone, the down tone at the frequency error less it.  Twice over, the reading takes half their sum
   into the frequency offset and half their difference into the timing. */
static void refine(cmy_rx *r, double *x0, double *s0)
{
    int Ns = r->g.Ns, N = r->g.N, it, k, nu, nd;
    for (it = 0; it < 2; it++) {
        double pu[2], pd[2], eu, ed;
        pu[0] = pu[1] = pd[0] = pd[1] = 0.0;
        r->fcT = *x0;
        for (k = 1, nu = 0; k < r->c.pre; k++) nu += near0(r, *s0 - (double)k * Ns, 0, pu);
        for (k = 0, nd = 0; k < CMY_NSYNC; k++) nd += near0(r, *s0 + (double)k * Ns, 1, pd);
        if (!nu || !nd) return;
        eu = frac(pu); ed = frac(pd);
        *x0 += 0.5 * (eu + ed);
        *s0 -= 0.5 * (eu - ed) * Ns / N;
    }
}

/* the header read at a sync reading: offset x0 in bins, first down chirp at s0; the clock loop starts from the carried rate */
static void hdr_start(cmy_rx *r)
{
    r->state = ST_HDR; r->sym = 0; r->hs = hdr_syms(&r->g); r->ps = 0; r->len = 0;
    r->snr_acc = 0.0; r->snr_n = 0; r->rs_fixed = 0;
    r->drift = r->drift_seed;
    r->tadj = floor((r->D0 - r->bs) / r->g.Ns + 0.5) * r->drift;   /* the sender's clock moved the data start this far over the chirps since the sync */
    memset(r->hb, 0, sizeof r->hb);
}

/* The sender's clock rate from the preamble, before any data chirp.  A clock off by rate samples per chirp starts each
   up chirp rate later than the one before, and its tone, read at a fixed spacing, steps by -rate N / Ns: the slope of
   the tones over the preamble is the rate, whatever the frequency offset or the room adds to all of them alike.  The
   loop starts from it, so a sender far off, or a device moving, is held from the first data chirp instead of being
   pulled in while the phase between a chirp's pieces wraps.  The slope is a fit to a few chirps, and a dense room
   scatters their tones, so it replaces the rate the last packet left only when it stands CMY_SEED_T of its own
   standard errors away from it */
static void seed_rate(cmy_rx *r)
{
    int Ns = r->g.Ns, N = r->g.N, i, n, it;
    double est = 0.0, var = 0.0, d, lim = CMY_PLL_MAXPPM * 1e-6 * Ns;
    char m[200];
    r->drift = r->drift_carry;
    for (it = 0; it < 2; it++) {          /* again at the chirp starts the first estimate predicts: no tone past half a bin */
        double sw = 0.0, si = 0.0, sf = 0.0, sii = 0.0, sif = 0.0, a, b, den, res = 0.0;
        for (i = 1, n = 0; i < r->c.pre; i++) {
            double p[2], x = r->bs - (double)(r->c.pre - i) * (Ns + est), fr;
            p[0] = p[1] = 0.0;
            if (!near0(r, x, 0, p) || p[1] <= 0.0) continue;
            fr = frac(p); n++;
            sw += p[1]; si += p[1] * i; sf += p[1] * fr; sii += p[1] * (double)i * i; sif += p[1] * i * fr;
        }
        den = sw * sii - si * si;
        if (n < 4 || den <= 0.0) return;
        b = (sw * sif - si * sf) / den; a = (sf - b * si) / sw;
        for (i = 1; i < r->c.pre; i++) {
            double p[2], x = r->bs - (double)(r->c.pre - i) * (Ns + est), e;
            p[0] = p[1] = 0.0;
            if (!near0(r, x, 0, p) || p[1] <= 0.0) continue;
            e = frac(p) - a - b * i; res += p[1] * e * e;
        }
        est += -b * Ns / N;
        var = res * sw / ((n - 2) * den) * (double)Ns * Ns / ((double)N * N);   /* the slope's variance, samples per chirp */
        if (est > lim) est = lim;
        if (est < -lim) est = -lim;
    }
    d = est - r->drift_carry;
    if (d * d > CMY_SEED_T * CMY_SEED_T * var) r->drift = est;
    sprintf(m, "css m-ary: clock from the preamble: %+.1f ppm, +- %.1f, starting the loop at %+.1f ppm", -1e6 * est / Ns, 1e6 * sqrt(var) / Ns, -1e6 * r->drift / Ns);
    rlog(r, m);
}

static void read_at(cmy_rx *r, double x0, double s0)
{
    r->bx = x0; r->bs = s0;
    r->fcT = x0; r->D0 = r->D0b = s0 + (double)CMY_NSYNC * r->g.Ns; r->slip = 0;
    hdr_start(r);
    seed_rate(r);
    r->drift_seed = r->drift;
    r->tadj = (double)CMY_NSYNC * r->drift;
}

/* A sync reading can be whole chirps out, its timing true within the chirp: in a dense room, or with a burst on the
   down chirps, the pairing it scores best can sit a chirp or two off, and every chirp then reads right at the wrong
   index.  The header's own check tells: once every effort has failed, the header is read again 1 .. CMY_SLIP chirps
   early and late.  1 when a slip is to be read */
static int slip_next(cmy_rx *r)
{
    int k;
    char m[160];
    if (r->c.effort < 2 || r->slip >= 2 * CMY_SLIP) return 0;   /* effort 1 keeps no history before the data */
    k = r->slip / 2 + 1;
    if (r->slip % 2 == 0) k = -k;
    r->slip++;
    r->fcT = r->bx; r->D0 = r->D0b + (double)k * r->g.Ns;
    hdr_start(r);
    sprintf(m, "css m-ary: header failed its check: read again %+d chirps from the reading", k);
    rlog(r, m);
    return 1;
}

/* the history from a to b, a + n = b, correlated with the base chirp, conj(up) when down; |c|^2 into p[0 .. n - Ns].
   z, w: scratch of L, L a power of two at least n + Ns */
static void corr_pow(cmy_rx *r, long a, long n, long L, int down, double *zr, double *zi, double *wr, double *wi, double *p)
{
    int Ns = r->g.Ns;
    long t;
    for (t = 0; t < L; t++) {
        zr[t] = t < n ? r->hr[a - r->hb0 + t] : 0.0; zi[t] = t < n ? r->hi[a - r->hb0 + t] : 0.0;
        wr[t] = t < Ns ? r->cr[t] : 0.0; wi[t] = t < Ns ? (down ? -r->ci[t] : r->ci[t]) : 0.0;
    }
    fftc_pow2(zr, zi, L, 0);
    fftc_pow2(wr, wi, L, 0);
    for (t = 0; t < L; t++) {
        double pr = zr[t] * wr[t] + zi[t] * wi[t], pi = zi[t] * wr[t] - zr[t] * wi[t];
        wr[t] = pr; wi[t] = pi;
    }
    fftc_pow2(wr, wi, L, 1);
    for (t = 0; t + Ns <= n; t++) p[t] = wr[t] * wr[t] + wi[t] * wi[t];
}

/* Tier 2, the preamble regenerated.  An up chirp read d receiver samples late shows its tone N d / Ns bins high, a down
   chirp N d / Ns low, so a sender off by x0 bins puts the up chirps' correlation peaks at s - i Ns - x0 Ns / N and the
   down chirps' at s + x0 Ns / N and s + Ns + x0 Ns / N, s the first down chirp's start.  U and V sum the up and down
   peaks over the chirps; the best s and shift over the span the fast sync searched wins when it stands CMY_RESCAN_BAR
   over the mean of every pair searched.  Each sum's peak is interpolated, and refine() polishes the reading. */
static int rescan(cmy_rx *r, double *x0, double *s0)
{
    int Ns = r->g.Ns, N = r->g.N, pre = r->c.pre, i;
    long dm = (long)ceil(r->x0max * Ns / N) + 1, lo, hi, a, b, n, L, t, d, bt = 0, bd = 0, u0, un;
    double *zr, *zi, *wr, *wi, *pu, *pd, *U, *V, best = -1.0, tot = 0.0, cnt = 0.0, tu, td;
    lo = (long)floor(r->b0); hi = (long)floor(r->b1);
    a = lo - (long)pre * Ns - dm - 2; b = hi + 2L * Ns + dm + 2;
    if (a < r->hb0) a = r->hb0;
    if (b > hb_end(r)) b = hb_end(r);
    n = b - a;
    if (n < (long)(pre + 3) * Ns) return -1;
    for (L = 1; L < n + Ns; L <<= 1) ;
    zr = (double *)malloc(sizeof(double) * 6 * (size_t)L);
    if (!zr) return -1;
    zi = zr + L; wr = zi + L; wi = wr + L; pu = wi + L; pd = pu + L;
    corr_pow(r, a, n, L, 0, zr, zi, wr, wi, pu);
    corr_pow(r, a, n, L, 1, zr, zi, wr, wi, pd);
    /* U[t - u0]: the up peaks for a first down chirp at a + t; V the down peaks; t over [u0, u0 + un) */
    u0 = lo - a - dm - 1; un = hi - lo + 2 * dm + 3;
    U = zr; V = zi;
    for (t = 0; t < un; t++) {
        long tt = u0 + t;
        double su = 0.0, sv = 0.0;
        int ok = tt - (long)pre * Ns >= 0 && tt + 2L * Ns <= n;
        for (i = 1; ok && i <= pre; i++) su += pu[tt - (long)i * Ns];
        if (ok) sv = pd[tt] + pd[tt + Ns];
        U[t] = ok ? su / pre : 0.0; V[t] = ok ? 0.5 * sv : 0.0;
    }
    for (t = lo - a; t <= hi - a; t++)
        for (d = -dm; d <= dm; d++) {
            long iu = t - d - u0, iv = t + d - u0;
            double m;
            if (iu < 1 || iu >= un - 1 || iv < 1 || iv >= un - 1 || U[iu] <= 0.0 || V[iv] <= 0.0) continue;
            m = U[iu] + V[iv];
            tot += m; cnt += 1.0;
            if (m > best) { best = m; bt = t; bd = d; }
        }
    if (best <= 0.0 || cnt < 1.0 || best < CMY_RESCAN_BAR * tot / cnt) { free(zr); return -1; }
    tu = (double)(bt - bd - u0) + parab(U[bt - bd - u0 - 1], U[bt - bd - u0], U[bt - bd - u0 + 1]);
    td = (double)(bt + bd - u0) + parab(V[bt + bd - u0 - 1], V[bt + bd - u0], V[bt + bd - u0 + 1]);
    free(zr);
    *s0 = (double)(a + u0) + 0.5 * (tu + td);
    *x0 = 0.5 * (td - tu) * N / Ns;
    refine(r, x0, s0);
    return fabs(*x0) <= r->x0max + 1.0 ? 0 : -1;
}

/* Tier 3, the room.  An echo delayed d receiver samples brings each chirp again from d later, so a window started d late
   reads that echo exactly as a window on time reads the direct sound.  The room's response h_d is measured that way on
   every preamble chirp after the first: the window from its start plus d, against the base up chirp at tone 0.  A data
   chirp at tone k is then read from the windows at every d, each weighted by conj(h_d), which is the room's matched
   filter: every echo's energy counts for the chirp that made it, the part past the chirp's own window included.  One
   window through that filter takes the place of the window on time, so the decision, the frequency tracking and the
   clock loop run unchanged on it.  The room is measured fresh on every packet, over a span of CMY_ROOM_SPAN of a symbol
   either side, and nothing about a room is assumed: the noise in the measurement is measured too, from how the
   preamble chirps differ, and only taps that stand clear of it are kept, see room_taps.  A single path leaves its
   own few taps and the read is the plain one. */

/* q = the reference a window is read against at tone k, both pieces of the chirp folded in: its dot with the window is
   cpair's value at k for a window turned by off and a second piece turned by e^{i th} */
static void ref_vec(cmy_rx *r, long k, double off, double ec, double es)
{
    int Ns = r->g.Ns, N = r->g.N, n;
    for (n = 0; n < Ns; n++) {
        double a1 = -2.0 * CMY_PI * (off + (double)k) * n / Ns, a2 = -2.0 * CMY_PI * (off + (double)(k - N)) * n / Ns;
        double er = cos(a1) + ec * cos(a2) - es * sin(a2), ei = sin(a1) + ec * sin(a2) + es * cos(a2);
        r->qr[n] = r->cr[n] * er + r->ci[n] * ei; r->qi[n] = r->cr[n] * ei - r->ci[n] * er;
    }
}

/* the history's window from w against q */
static void ref_dot(const cmy_rx *r, long w, double *re, double *im)
{
    int Ns = r->g.Ns, n;
    const float *zr = r->hr + (w - r->hb0), *zi = r->hi + (w - r->hb0);
    double sr = 0.0, si = 0.0;
    for (n = 0; n < Ns; n++) { sr += zr[n] * r->qr[n] - zi[n] * r->qi[n]; si += zr[n] * r->qi[n] + zi[n] * r->qr[n]; }
    *re = sr; *im = si;
}

/* W from H.  A tap that holds only noise has a power spread exponentially about the noise v left in the average, so it
   tops v ln nd in 1 of nd: a tap is kept above that, about one false tap over the whole span whatever the room, and
   shrunk by 1 - v / power.  -1 and W as it was when no tap stands above it */
static int room_taps(cmy_rx *r)
{
    int d;
    double v = r->neff > 0.0 ? r->s2 / r->neff : 0.0, keep = v * log((double)r->nd);
    for (d = 0; d < r->nd; d++) if (r->Hr[d] * r->Hr[d] + r->Hi[d] * r->Hi[d] > keep) break;
    if (d == r->nd) return -1;
    r->wlo = r->nd; r->whi = -1;
    for (d = 0; d < r->nd; d++) {
        double p = r->Hr[d] * r->Hr[d] + r->Hi[d] * r->Hi[d], g = p > keep ? 1.0 - v / p : 0.0;
        r->Wr[d] = g * r->Hr[d]; r->Wi[d] = g * r->Hi[d];
        if (g > 0.0) { if (d < r->wlo) r->wlo = d; r->whi = d; }
    }
    return r->whi >= r->wlo ? 0 : -1;
}

/* the window from w through the room's matched filter, into zr, zi */
static void room_window(cmy_rx *r, long w)
{
    int Ns = r->g.Ns, n, d;
    for (n = 0; n < Ns; n++) r->zr[n] = r->zi[n] = 0.0f;
    for (d = r->wlo; d <= r->whi; d++) {
        double wr = r->Wr[d], wi = -r->Wi[d];
        const float *yr = r->hr + (w + r->d0 + d - r->hb0), *yi = r->hi + (w + r->d0 + d - r->hb0);
        if (wr == 0.0 && wi == 0.0) continue;
        for (n = 0; n < Ns; n++) {
            r->zr[n] += (float)(wr * yr[n] - wi * yi[n]); r->zi[n] += (float)(wr * yi[n] + wi * yr[n]);
        }
    }
}

/* the turn cr + i ci that best lines measurement b up with H */
static void line_up(const cmy_rx *r, const double *br, const double *bi, double *cr, double *ci)
{
    int d;
    double sr = 0.0, si = 0.0, m;
    for (d = 0; d < r->nd; d++) { sr += r->Hr[d] * br[d] + r->Hi[d] * bi[d]; si += r->Hr[d] * bi[d] - r->Hi[d] * br[d]; }
    m = sqrt(sr * sr + si * si);
    if (m > 0.0) { *cr = sr / m; *ci = -si / m; } else { *cr = 1.0; *ci = 0.0; }
}

static int learn_room(cmy_rx *r)
{
    int Ns = r->g.Ns, N = r->g.N, pre = r->c.pre, nd = r->nd, i, d, c, it, cnt = 0;
    double sum = 0.0, pk = 0.0, e2 = 0.0;
    char m[240];
    for (i = 1; i < pre; i++) {
        double x = r->bs - (double)(pre - i) * Ns, th, off;
        long w = (long)floor(x + 0.5);
        double *br = r->ar + (size_t)cnt * nd, *bi = r->ai + (size_t)cnt * nd;
        if (w + r->d0 < r->hb0 || w + r->d0 + nd - 1 + Ns > hb_end(r)) continue;
        off = r->bx + N * (w - x) / Ns;
        th = CMY_SGN * 2.0 * CMY_PI * N * (w - x) / Ns;
        ref_vec(r, 0, off, cos(th), sin(th));
        for (d = 0; d < nd; d++) ref_dot(r, w + r->d0 + d, &br[d], &bi[d]);
        cnt++;
    }
    if (cnt < 2) return -1;
    /* the chirps differ by the turn the offset gives each: lined up on the first, then twice on their average */
    for (d = 0; d < nd; d++) { r->Hr[d] = r->ar[d]; r->Hi[d] = r->ai[d]; }
    for (it = 0; it < 3; it++) {
        double *sr = r->Wr, *si = r->Wi;
        for (d = 0; d < nd; d++) sr[d] = si[d] = 0.0;
        for (c = 0; c < cnt; c++) {
            const double *br = r->ar + (size_t)c * nd, *bi = r->ai + (size_t)c * nd;
            double cr, ci;
            line_up(r, br, bi, &cr, &ci);
            for (d = 0; d < nd; d++) { sr[d] += br[d] * cr - bi[d] * ci; si[d] += br[d] * ci + bi[d] * cr; }
            if (it == 2) for (d = 0; d < nd; d++) {
                double ur = br[d] * cr - bi[d] * ci - r->Hr[d], ui = br[d] * ci + bi[d] * cr - r->Hi[d];
                e2 += ur * ur + ui * ui;
            }
        }
        if (it < 2) for (d = 0; d < nd; d++) { r->Hr[d] = sr[d] / cnt; r->Hi[d] = si[d] / cnt; }
    }
    r->s2 = e2 / ((double)(cnt - 1) * nd);    /* one chirp's measurement of a tap, about the average */
    r->neff = cnt;
    if (room_taps(r) != 0) { rlog(r, "css m-ary: tier 3 room read: no echo stands above the noise"); return -1; }
    for (d = 0; d < nd; d++) { double q = r->Wr[d] * r->Wr[d] + r->Wi[d] * r->Wi[d]; sum += q; if (q > pk) pk = q; }
    for (c = 0, d = 0; d < nd; d++) if (r->Wr[d] != 0.0 || r->Wi[d] != 0.0) c++;
    sprintf(m, "css m-ary: tier 3 room read: %d taps from %+.1f to %+.1f ms, the strongest holds %.0f %% of the energy, from %d chirps",
            c, 1e3 * (r->d0 + r->wlo) / r->g.fs_d, 1e3 * (r->d0 + r->whi) / r->g.fs_d, sum > 0.0 ? 100.0 * pk / sum : 0.0, cnt);
    rlog(r, m);
    return 0;
}

/* a decided chirp at tone k read at every delay, folded into H: the room as it is now, so a device moved during the
   packet is followed.  The newest chirp weighs 1 / neff, neff growing to CMY_ROOM_MEM; the noise follows the same way */
static void room_learn(cmy_rx *r, long w, long k, double off, double ec, double es)
{
    int nd = r->nd, d;
    double *br = r->ar, *bi = r->ai, cr, ci, e2 = 0.0, mu;
    ref_vec(r, k, off, ec, es);
    for (d = 0; d < nd; d++) ref_dot(r, w + r->d0 + d, &br[d], &bi[d]);
    line_up(r, br, bi, &cr, &ci);
    r->neff = r->neff + 1.0 > CMY_ROOM_MEM ? CMY_ROOM_MEM : r->neff + 1.0;
    mu = 1.0 / r->neff;
    for (d = 0; d < nd; d++) {
        double ur = br[d] * cr - bi[d] * ci, ui = br[d] * ci + bi[d] * cr, er = ur - r->Hr[d], ei = ui - r->Hi[d];
        e2 += er * er + ei * ei;
        r->Hr[d] += mu * er; r->Hi[d] += mu * ei;
    }
    r->s2 += mu * (e2 / nd - r->s2);
    room_taps(r);
}

/* the next effort for a packet whose header failed every reading so far; 1 when the header is to be read again */
static int escalate(cmy_rx *r)
{
    double x0, s0;
    char m[200];
    if (r->c.effort >= 2 && !r->t2_done) {
        r->t2_done = 1;
        if (rescan(r, &x0, &s0) == 0) {
            r->st.rescans++; r->tier = 2; r->room = 0;
            read_at(r, x0, s0);
            r->px = x0; r->pxs = s0; r->have_p = 1;
            sprintf(m, "css m-ary: tier 2 rescan: offset %+.1f Hz, data from device sample %ld", x0 / r->g.T, (long)floor(r->D0 * r->g.D + 0.5));
            rlog(r, m);
            return 1;
        }
        rlog(r, "css m-ary: tier 2 rescan: no preamble stands out");
    }
    if (r->c.effort >= 3 && !r->t3_done && r->have_p) {
        r->t3_done = 1;
        read_at(r, r->px, r->pxs);
        if (learn_room(r) == 0) { r->room = 1; r->tier = 3; r->st.roomfits++; return 1; }
    }
    return 0;
}

static void finish_sync(cmy_rx *r)
{
    int Ns = r->g.Ns, N = r->g.N, ti, v, bm = 0, j, at;
    long t = 0, qq, B0;
    double best = -1.0, vd = 0.0, vu, sc, dd, d, S = 0.0, sc_up, ce[CMY_NCAND];
    char m[240];
    r->ncand = 0;
    for (ti = 0; ti < r->span; ti++) {         /* the three windows that hold the down chirps */
        const double *a = r->gd + (size_t)ti * Ns, *b = a + Ns, *c = b + Ns;
        double p;
        for (v = 0; v < Ns; v++) r->tmp[v] = a[v] + b[v] + c[v];
        p = peak(r->tmp, Ns, &sc);
        if (sc > best) { best = sc; vd = p; t = r->jq + 1 + ti; }
    }
    memset(r->tmp, 0, sizeof(double) * (size_t)Ns);  /* the up chirps before them */
    for (qq = t - r->K; qq < t; qq++) {
        const double *g;
        if (qq < 0 || qq < r->q - r->R) continue;
        g = r->ring + (size_t)(qq % r->R) * Ns;
        for (v = 0; v < Ns; v++) r->tmp[v] += g[v];
    }
    vu = peak(r->tmp, Ns, &sc_up);
    /* The frequency offset is half the sum of the two tones, within a quarter of the receiver rate; the timing is in
       their difference.  A window that starts well into a chirp holds most of it in one piece, so the summed spectrum
       peaks about as high one N away, on that piece alone: the up tone reads as vu, vu + N or vu - N, the down tone
       as vd, vd + N or vd - N.  Every pairing is tried, its timing taken from the up tone of that pairing, with each
       chirp start near the down chirps.  A reading scores the energy of the 2 up and 2 down chirps it lines up, less
       the down energy of the chirp before them and the up energy of the first down chirp, so a reading a chirp early
       or late, or one on the up chirps' time and frequency ridge, scores low. */
    B0 = (long)(r->w0 + t * Ns);
    for (ti = 0; ti < 9; ti++) {
        double u = vu + (double)(ti % 3 - 1) * N, x0 = fmod(0.5 * (u + vd + (double)(ti / 3 - 1) * N) + 2.0 * Ns, 0.5 * Ns);
        if (x0 > 0.25 * Ns) x0 -= 0.5 * Ns;
        if (fabs(x0) > r->x0max) continue;      /* a sender further off than max_cfo: the ridge, not a station */
        r->fcT = x0;
        dd = fmod(u - x0 + 4.0 * Ns, (double)Ns);   /* the window's distance past a chirp start, as a tone */
        d = dd < N ? dd * Ns / N : (dd - N < Ns - dd ? Ns - 1e-6 : 0.0);
        for (v = -1; v <= 1; v++) {
            double s0 = B0 - d + (d > 0.0 ? Ns : 0) + (double)v * Ns, e;
            for (j = 0; j < r->ncand; j++) if (fabs(r->cs[j] - s0) < 1.0 && fabs(r->cx[j] - x0) < 0.5) break;
            if (j < r->ncand) continue;          /* a reading already scored */
            e = aligned(r, s0 - 2.0 * Ns, 0) + aligned(r, s0 - Ns, 0) + aligned(r, s0, 1) + aligned(r, s0 + Ns, 1) -
                aligned(r, s0 - Ns, 1) - aligned(r, s0, 0);
            at = r->ncand;                       /* keep the best few, best first */
            while (at > 0 && ce[at - 1] < e) at--;
            if (at < CMY_NCAND) {
                for (j = r->ncand < CMY_NCAND ? r->ncand : CMY_NCAND - 1; j > at; j--) {
                    ce[j] = ce[j - 1]; r->cx[j] = r->cx[j - 1]; r->cs[j] = r->cs[j - 1];
                }
                ce[at] = e; r->cx[at] = x0; r->cs[at] = s0;
                if (r->ncand < CMY_NCAND) r->ncand++;
                if (at == 0) bm = v;
            }
        }
    }
    for (j = 0; j < r->ncand; j++) refine(r, &r->cx[j], &r->cs[j]);
    r->icand = 0;
    r->b0 = (double)(r->w0 + (r->jq - 1) * (long)Ns); r->b1 = (double)(r->w0 + (r->jq + r->span + 3) * (long)Ns);
    r->keep0 = r->b0 - (double)(r->c.pre + 2) * Ns - r->x0max * Ns / N - 4.0;
    r->tier = 1; r->t2_done = r->t3_done = 0; r->room = 0; r->have_p = r->ncand > 0;
    r->st.syncs++;
    if (!r->ncand) {
        sprintf(m, "css m-ary: sync at %.2f s: no reading within %.0f Hz", B0 * (double)r->g.D / r->c.fs, r->x0max / r->g.T);
        rlog(r, m);
        r->D0 = (double)B0; r->state = ST_HDR;
        if (escalate(r)) return;
        r->st.hdr_fail++;
        search_reset(r, (long)floor(r->b0) + 2L * Ns);
        return;
    }
    r->px = r->cx[0]; r->pxs = r->cs[0];
    read_at(r, r->cx[0], r->cs[0]);
    S = r->cs[0];
    r->st.cfo_hz = r->fcT / r->g.T;
    sprintf(m, "css m-ary: sync at %.2f s, data from device sample %ld, offset %+.1f Hz, preamble score %.1f, sync score %.1f, start %+d",
            S * r->g.D / r->c.fs, (long)floor(r->D0 * r->g.D + 0.5), r->st.cfo_hz, sc_up, best, bm);
    rlog(r, m);
}

/* Erasures.  A chirp whose best tone barely beats the next is likely wrong, and Reed-Solomon fills a byte it is told
   is unknown for one parity byte where an unknown error costs two.  A byte's margin is the least margin of the chirps
   that carry its bits; the bytes with the least are erased. */
static void byte_marg(const cmy_rx *r, const double *mg, int nchirp, int nby, double *bm)
{
    int b, s, bits = r->g.bits;
    for (b = 0; b < nby; b++) {
        double v = 1e30;
        for (s = 8 * b / bits; s <= (8 * b + 7) / bits && s < nchirp; s++) if (mg[s] < v) v = mg[s];
        bm[b] = v;
    }
}

/* the f bytes of bm[a .. a + n) with the least margin, into era */
static int least(const double *bm, int a, int n, int f, int *era)
{
    int i, j, got = 0;
    for (i = 0; i < f && i < n; i++) {
        int bj = -1;
        for (j = a; j < a + n; j++) {
            int k, used = 0;
            for (k = 0; k < got; k++) if (era[k] == j) used = 1;
            if (!used && (bj < 0 || bm[j] < bm[bj])) bj = j;
        }
        era[got++] = bj;
    }
    return got;
}

/* the header's length, or -1; plain first, then with 1 .. CMY_ERA_HDR bytes erased */
static int hdr_read(cmy_rx *r, int *fixed, int *erased)
{
    unsigned char h[CMY_HDR_BYTES], o[CMY_HDR_BYTES + 2];
    double bm[CMY_HDR_BYTES];
    int era[CMY_HDR_BYTES], f, n, len = -1, err = 0;
    memcpy(h, r->hb, CMY_HDR_BYTES);
    r->pn = CMY_PN_SEED;
    pn9(&r->pn, h, CMY_HDR_BYTES);
    *erased = 0;
    if (rs255_decode(r->rh.rs, h, CMY_HDR_BYTES, o, sizeof o, &err) == 2 && (len = hdr_len(o)) >= 0) { *fixed = err; return len; }
    byte_marg(r, r->mg, r->hs, CMY_HDR_BYTES, bm);
    for (f = 1; f <= CMY_ERA_HDR; f++) {
        n = least(bm, 0, CMY_HDR_BYTES, f, era);
        if (rs255_decode_era(r->rh.rs, h, CMY_HDR_BYTES, era, n, o, sizeof o, &err) == 2 && (len = hdr_len(o)) >= 0) {
            *fixed = err; *erased = n; return len;
        }
    }
    return -1;
}

static int pay_check(const cmy_rx *r, int n)
{
    int k = crc_n(&r->c), i;
    unsigned long crc, got = 0;
    if (n != r->len + k) return -1;
    crc = k == 2 ? (unsigned long)css_crc16(r->out, r->len) : css_crc32(r->out, r->len);
    for (i = 0; i < k; i++) got = (got << 8) | r->out[r->len + i];
    return crc == got ? 0 : -1;
}

/* 0 delivered; -1 failed.  final: count and log a failure, else another reading follows.  Reed-Solomon plain first,
   then with 1 .. 2 rs_t - 2 bytes erased in every block, so 2 parity bytes are left to check each block */
static int deliver(cmy_rx *r, int final)
{
    int np = pay_bytes(&r->c, r->len), nsym = 2 * r->c.rs_t, n = -1, err = 0, f, ok = -1, erased = 0;
    cmy_pkt p;
    char m[200];
    pn9(&r->pn, r->pb, np);
    if (r->rp.rs) {
        n = rs255_decode(r->rp.rs, r->pb, np, r->out, r->pbcap, &err);
        if (n >= 0) ok = pay_check(r, n);
        if (ok != 0 && nsym > 2) {
            double *bm = (double *)malloc(sizeof(double) * (size_t)np);
            int *era = (int *)malloc(sizeof(int) * (size_t)np);
            for (f = 1; bm && era && ok != 0 && f <= nsym - 2; f++) {
                int a, ne = 0;
                byte_marg(r, r->mg + r->hs, r->ps, np, bm);
                for (a = 0; a < np; a += 255) ne += least(bm, a, np - a < 255 ? np - a : 255, f, era + ne);
                n = rs255_decode_era(r->rp.rs, r->pb, np, era, ne, r->out, r->pbcap, &err);
                if (n >= 0 && pay_check(r, n) == 0) { ok = 0; erased = ne; }
            }
            free(bm); free(era);
        }
        if (ok != 0) {
            if (final) r->st.crc_fail++;
            sprintf(m, "css m-ary: %d B packet: Reed-Solomon and the CRC fail it, erasures tried too", r->len); rlog(r, m);
            return -1;
        }
    } else {
        memcpy(r->out, r->pb, (size_t)np); n = np;
        if (pay_check(r, n) != 0) { if (final) r->st.crc_fail++; sprintf(m, "css m-ary: %d B packet: CRC failed", r->len); rlog(r, m); return -1; }
    }
    if (erased) { sprintf(m, "css m-ary: %d B packet: read with %d bytes erased", r->len, erased); rlog(r, m); }
    memset(&p, 0, sizeof p);
    p.data = r->out; p.n = r->len; p.rs_fixed = err;
    p.snr_db = r->snr_n ? 10.0 * log10(r->snr_acc / r->snr_n > 1e-4 ? r->snr_acc / r->snr_n : 1e-4) : -40.0;
    p.cfo_hz = r->fcT / r->g.T;
    p.at_end = (long)((r->D0 + (double)(r->hs + r->ps) * r->g.Ns + r->tadj) * r->g.D);
    p.tier = r->tier; p.clock_ppm = -1e6 * r->drift / r->g.Ns;
    r->drift_carry = r->drift;
    r->st.packets++; r->st.snr_db = p.snr_db; r->st.cfo_hz = p.cfo_hz; r->st.rs_fixed += err; r->st.tier = r->tier;
    if (r->cb.on_pkt) r->cb.on_pkt(r->cb.user, &p);
    return 0;
}

/* an up chirp's two pieces added in phase: the part before its wrap at tone k, the part after at k - N.  The chirp runs on
   in phase across the wrap, so the second piece lags by 2 pi N dd / Ns, dd the window's start past the chirp's */
static void pieces(const cmy_rx *r, long k, double *ar, double *ai, double *br, double *bi)
{
    long a = md(k, r->g.Ns), b = md(k - r->g.N, r->g.Ns);
    *ar = r->yr[a]; *ai = r->yi[a]; *br = r->yr[b]; *bi = r->yi[b];
}

static void cpair(const cmy_rx *r, long k, double ec, double es, double *re, double *im)
{
    double ar, ai, br, bi;
    pieces(r, k, &ar, &ai, &br, &bi);
    *re = ar + br * ec - bi * es; *im = ai + br * es + bi * ec;
}

static double cval(const cmy_rx *r, long k, double ec, double es)
{
    double re, im;
    cpair(r, k, ec, es, &re, &im);
    return re * re + im * im;
}

/* the clock loop's step on a decided chirp at tone k: its two pieces add best turned by arg(A conj B); the window was
   turned by th, so the difference, wrapped, is the timing error in units of 2 pi N / Ns.  Weighted by how evenly the
   chirp splits, since a chirp nearly all on one side carries no phase between its pieces */
static void clock_step(cmy_rx *r, long k, double th)
{
    double ar, ai, br, bi, wa, wb, q, gq, ph, e, lim = CMY_PLL_MAXPPM * 1e-6 * r->g.Ns;
    pieces(r, k, &ar, &ai, &br, &bi);
    wa = ar * ar + ai * ai; wb = br * br + bi * bi; q = wa + wb;
    if (q <= 0.0) return;
    gq = 4.0 * wa * wb / (q * q);
    if (gq < 0.2) return;
    ph = atan2(ai * br - ar * bi, ar * br + ai * bi) - th;
    ph -= 2.0 * CMY_PI * floor(ph / (2.0 * CMY_PI) + 0.5);
    e = ph * r->g.Ns / (CMY_SGN * 2.0 * CMY_PI * r->g.N);   /* receiver samples the reading is late */
    r->tadj -= CMY_PLL_KP * gq * e;
    r->drift -= CMY_PLL_KI * gq * e;
    if (r->drift > lim) r->drift = lim;
    if (r->drift < -lim) r->drift = -lim;
}

static void symbol(cmy_rx *r, double x, long w)
{
    int N = r->g.N, M = r->g.M, s, best = 0;
    long k, kb = 0;
    double off = r->fcT + N * (w - x) / r->g.Ns, gb = -1.0, g2 = -1.0, tot = 0.0, mu, th = CMY_SGN * 2.0 * CMY_PI * N * (w - x) / r->g.Ns, ec, es;
    char m[200];
    ec = cos(th); es = sin(th);
    if (r->room) { room_window(r, w); spec_of(r, r->zr, r->zi, off, 0); }
    else spec(r, w, off, 0);
    for (k = 0; k < N; k++) tot += cval(r, k, ec, es);
    for (s = 0; s < M; s++) {
        double gv;
        k = (long)s * N / M;
        gv = cval(r, k, ec, es);
        if (gv > gb) { g2 = gb; gb = gv; best = s; kb = k; }
        else if (gv > g2) g2 = gv;
    }
    if (r->sym < r->mgcap) r->mg[r->sym] = g2 > 0.0 ? gb / g2 : 1e9;
    mu = (tot - gb) / (N - 1);                 /* the noise in one tone */
    if (mu > 0.0) { r->snr_acc += (gb - mu) / (CMY_SNRK * mu) / N > 0.0 ? (gb - mu) / (CMY_SNRK * mu) / N : 0.0; r->snr_n++; }
    if (mu > 0.0 && gb > 8.0 * mu) {           /* the decided chirp's tone offset, into the frequency estimate */
        double ar, ai, br, bi, cr, ci, p[2];
        cpair(r, kb - 1, ec, es, &ar, &ai); cpair(r, kb, ec, es, &br, &bi); cpair(r, kb + 1, ec, es, &cr, &ci);
        p[0] = p[1] = 0.0;
        tone_at(p, ar, ai, br, bi, cr, ci);
        r->fcT += CMY_TRACK * frac(p);
        if (r->room && gb >= CMY_DD_RATIO * g2) room_learn(r, w, kb, off, ec, es);
        clock_step(r, kb, th);
    }
    r->tadj += r->drift;
    if (r->state == ST_HDR) {
        put_sym(r->hb, CMY_HDR_BYTES, r->sym, r->g.bits, best);
        if (++r->sym == r->hs) {
            int err = 0, era = 0, len = hdr_read(r, &err, &era);
            if (len < 0 && !r->room && r->tier == 1 && r->icand + 1 < r->ncand) {
                r->icand++;
                read_at(r, r->cx[r->icand], r->cs[r->icand]);
                sprintf(m, "css m-ary: header failed its check: sync reading %d, offset %+.1f Hz, data from device sample %ld", r->icand + 1,
                        r->fcT / r->g.T, (long)floor(r->D0 * r->g.D + 0.5));
                rlog(r, m);
                return;
            }
            if (len < 0 && escalate(r)) return;
            if (len < 0 && slip_next(r)) return;
            if (len < 0) {
                r->st.hdr_fail++;
                rlog(r, "css m-ary: header failed its check: searching again");
                search_reset(r, (long)floor(r->b0) + 2L * r->g.Ns);   /* a preamble that began during the attempt is still kept */
                return;
            }
            r->st.hdr_ok++;
            r->len = len; r->ps = pay_syms(&r->c, &r->g, len); r->state = ST_PAY;
            memset(r->pb, 0, (size_t)r->pbcap);
            r->sv_fcT = r->fcT; r->sv_tadj = r->tadj; r->sv_drift = r->drift; r->sv_pn = r->pn;
            sprintf(m, "css m-ary: header: %d B, %d chirps follow, tier %d, %d bytes erased, clock %+.1f ppm", len, r->ps, r->tier, era, -1e6 * r->drift / r->g.Ns);
            rlog(r, m);
        }
        return;
    }
    put_sym(r->pb, pay_bytes(&r->c, r->len), r->sym - r->hs, r->g.bits, best);
    if (++r->sym == r->hs + r->ps) {
        int again = r->c.effort >= 3 && r->room < 2;
        /* tier 3: the payload read again through the room; read through it already, then again with the room as the
           packet's own chirps have refined it to the end */
        if (deliver(r, !again) != 0 && again && (r->room || learn_room(r) == 0)) {
            if (r->room) rlog(r, "css m-ary: payload read again through the room as its chirps refined it");
            else r->st.roomfits++;
            r->room++; r->tier = 3;
            r->sym = r->hs; r->fcT = r->sv_fcT; r->tadj = r->sv_tadj; r->drift = r->sv_drift; r->pn = r->sv_pn;
            r->snr_acc = 0.0; r->snr_n = 0;
            memset(r->pb, 0, (size_t)r->pbcap);
            return;
        }
        search_reset(r, w + r->g.Ns);
    }
}

static void trim(cmy_rx *r, long keep)
{
    long drop = keep - r->hb0;
    if (drop <= 0) return;
    if (drop > r->hbn) drop = r->hbn;
    memmove(r->hr, r->hr + drop, sizeof(float) * (size_t)(r->hbn - drop));
    memmove(r->hi, r->hi + drop, sizeof(float) * (size_t)(r->hbn - drop));
    r->hbn -= drop; r->hb0 += drop;
}

static void run(cmy_rx *r)
{
    int Ns = r->g.Ns;
    for (;;) {
        if (r->state == ST_SEARCH || r->state == ST_SYNC) {
            if (r->state == ST_SYNC && r->q > r->jq + r->span + 2) {
                if (r->w0 + (r->jq + r->span + 4) * (long)Ns + 1 > hb_end(r)) return;
                finish_sync(r);
                continue;
            }
            if (r->ws < r->hb0) r->ws = r->hb0;
            if (r->ws + Ns > hb_end(r)) return;
            window(r);
        } else {
            double x = r->D0 + (double)r->sym * Ns + r->tadj;
            long w = (long)floor(x + 0.5);
            if (w + (r->room ? r->d0 : 0) < r->hb0) w = r->hb0 - (r->room ? r->d0 : 0);
            if (w + Ns + (r->room ? r->d0 + r->nd - 1 : 0) > hb_end(r)) return;   /* the room read looks past the window */
            symbol(r, x, w);
        }
    }
}

static int hist_room(cmy_rx *r, long n)
{
    long keep;
    long dm = (long)ceil(r->x0max * r->g.Ns / r->g.N);
    if (r->state == ST_SEARCH) keep = r->ws - (long)(r->K + 10) * r->g.Ns - dm;
    else if (r->state == ST_SYNC) keep = r->w0 + (r->jq - r->K - 6) * (long)r->g.Ns - dm;
    else if (r->state == ST_HDR) {
        int i;
        keep = (long)floor(r->D0) - 2L * r->g.Ns;
        for (i = r->icand; i < r->ncand; i++) if ((long)floor(r->cs[i]) - (long)r->g.Ns < keep) keep = (long)floor(r->cs[i]) - (long)r->g.Ns;
        if (r->c.effort >= 2 && (long)floor(r->keep0) < keep) keep = (long)floor(r->keep0);   /* a rescan or a room fit reads the preamble */
    } else {
        keep = (long)floor(r->D0 + (double)r->sym * r->g.Ns + r->tadj) - 2L * r->g.Ns;
        if (r->c.effort >= 3 && r->room < 2 && (long)floor(r->keep0) < keep) keep = (long)floor(r->keep0);   /* the payload may be read again */
    }
    trim(r, keep);
    if (r->hbn + n > r->hbcap) {
        long nc = 2 * (r->hbn + n);
        float *a = (float *)realloc(r->hr, sizeof(float) * (size_t)nc), *b;
        if (!a) return -1;
        r->hr = a;
        b = (float *)realloc(r->hi, sizeof(float) * (size_t)nc);
        if (!b) return -1;
        r->hi = b; r->hbcap = nc;
    }
    return 0;
}

static void push_in(cmy_rx *r, const float *re, const float *im, long n)
{
    long i, L = 2L * r->hh + 1, drop;
    int D = r->g.D;
    if (r->mbn + n > r->mbcap) {
        long nc = 2 * (r->mbn + n);
        float *a = (float *)realloc(r->mr, sizeof(float) * (size_t)nc), *b;
        if (!a) return;
        r->mr = a;
        b = (float *)realloc(r->mi, sizeof(float) * (size_t)nc);
        if (!b) return;
        r->mi = b; r->mbcap = nc;
    }
    for (i = 0; i < n; i++) {
        double x = re ? re[i] : 0.0, y = im ? im[i] : 0.0, t;
        r->mr[r->mbn + i] = (float)(x * r->nr - y * r->ni);
        r->mi[r->mbn + i] = (float)(x * r->ni + y * r->nr);
        t = r->nr * r->rr - r->ni * r->ri; r->ni = r->nr * r->ri + r->ni * r->rr; r->nr = t;
        if ((++r->nco_n & 1023) == 0) { t = 1.0 / sqrt(r->nr * r->nr + r->ni * r->ni); r->nr *= t; r->ni *= t; }
    }
    r->mbn += n; r->dfed += n;
    while ((long)D * r->dk + r->hh < r->mb0 + r->mbn) {
        const float *a = r->mr + ((long)D * r->dk - r->hh - r->mb0), *b = r->mi + ((long)D * r->dk - r->hh - r->mb0);
        double sr = 0.0, si = 0.0;
        long j;
        if (r->s1n >= r->s1cap) {
            long nc = 2 * r->s1cap;
            float *p = (float *)realloc(r->sr1, sizeof(float) * (size_t)nc), *q;
            if (!p) return;
            r->sr1 = p;
            q = (float *)realloc(r->si1, sizeof(float) * (size_t)nc);
            if (!q) return;
            r->si1 = q; r->s1cap = nc;
        }
        for (j = 0; j < L; j++) { sr += r->h[j] * a[j]; si += r->h[j] * b[j]; }
        r->sr1[r->s1n] = (float)sr; r->si1[r->s1n] = (float)si; r->s1n++;
        r->dk++;
    }
    L = 2L * r->h2h + 1;
    while (r->k2 + r->h2h < r->s1b0 + r->s1n) {
        const float *a = r->sr1 + (r->k2 - r->h2h - r->s1b0), *b = r->si1 + (r->k2 - r->h2h - r->s1b0);
        double sr = 0.0, si = 0.0;
        long j;
        if (r->hbn >= r->hbcap && hist_room(r, 4096) != 0) return;
        for (j = 0; j < L; j++) { sr += r->h2[j] * a[j]; si += r->h2[j] * b[j]; }
        r->hr[r->hbn] = (float)sr; r->hi[r->hbn] = (float)si; r->hbn++;
        r->k2++;
    }
    drop = r->k2 - r->h2h - r->s1b0;
    if (drop > 0) {
        if (drop > r->s1n) drop = r->s1n;
        memmove(r->sr1, r->sr1 + drop, sizeof(float) * (size_t)(r->s1n - drop));
        memmove(r->si1, r->si1 + drop, sizeof(float) * (size_t)(r->s1n - drop));
        r->s1n -= drop; r->s1b0 += drop;
    }
    drop = (long)D * r->dk - r->hh - r->mb0;
    if (drop > 0) {
        if (drop > r->mbn) drop = r->mbn;
        memmove(r->mr, r->mr + drop, sizeof(float) * (size_t)(r->mbn - drop));
        memmove(r->mi, r->mi + drop, sizeof(float) * (size_t)(r->mbn - drop));
        r->mbn -= drop; r->mb0 += drop;
    }
    run(r);
}

void cmy_rx_push(cmy_rx *r, const float *re, const float *im, long n)
{
    long i, step = 1L << 16;
    if (!r || n <= 0) return;
    for (i = 0; i < n; i += step) {
        long m = n - i < step ? n - i : step;
        if (hist_room(r, m / r->g.D + 2) != 0) return;
        push_in(r, re + i, im ? im + i : 0, m);
    }
}

void cmy_rx_skip(cmy_rx *r, long n)
{
    long o;
    if (!r || n <= 0) return;
    o = r->dfed + n;
    r->dfed = o;
    r->dk = (o + r->g.D - 1) / r->g.D;
    r->mb0 = (long)r->g.D * r->dk - r->hh;
    r->mbn = o - r->mb0 > 0 && o - r->mb0 <= r->mbcap ? o - r->mb0 : 0;
    if (r->mbn) { memset(r->mr, 0, sizeof(float) * (size_t)r->mbn); memset(r->mi, 0, sizeof(float) * (size_t)r->mbn); }
    else r->mb0 = o;
    r->s1b0 = r->dk - r->h2h; r->s1n = r->h2h; r->k2 = r->dk;
    memset(r->sr1, 0, sizeof(float) * (size_t)r->s1n); memset(r->si1, 0, sizeof(float) * (size_t)r->s1n);
    r->hb0 = r->dk; r->hbn = 0;
    search_reset(r, r->dk);
}

void cmy_rx_flush(cmy_rx *r)
{
    float z[1024];
    long left;
    if (!r) return;
    memset(z, 0, sizeof z);
    left = r->hh + (long)r->h2h * r->g.D + (long)(CMY_TAIL + 2) * r->g.sps;
    while (left > 0) { long m = left < 1024 ? left : 1024; cmy_rx_push(r, z, 0, m); left -= m; }
}

int cmy_rx_busy(const cmy_rx *r) { return r && (r->state != ST_SEARCH || r->st.last_score >= r->thr_busy); }
int cmy_rx_open(const cmy_rx *r) { return r && r->state != ST_SEARCH; }
long cmy_rx_fed(const cmy_rx *r) { return r ? r->dfed : 0; }
double cmy_rx_frame_s(const cmy_rx *r, int n) { long t = r ? cmy_tx_len(&r->c, n) : -1; return t > 0 ? (double)t / r->c.fs : 0.0; }

void cmy_rx_stats(const cmy_rx *r, cmy_stats *s)
{
    memset(s, 0, sizeof *s);
    if (!r) return;
    *s = r->st;
    s->state = r->state;
    s->g = r->g;
    s->clock_ppm = -1e6 * r->drift / r->g.Ns;
}
