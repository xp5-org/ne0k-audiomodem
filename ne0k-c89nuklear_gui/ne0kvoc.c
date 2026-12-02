/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ne0kvoc.c -- the ne0k speech vocoder, C89, see ne0kvoc.h; each step repeats ne0kvoc.py's */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ne0kvoc.h"

#define PI 3.14159265358979323846
#define NOISE_SEED 0x2545F491UL
#define FADE_DB 3.0
#define HDR_BYTES 40                 /* "<4sHHHHHHHhhHHHBBBB4BI" */

static const int mode_stages[3][3] = { { 0, -1, -1 }, { 0, 1, -1 }, { 0, 2, 3 } };
static const char *const mode_names[3] = { "700b", "900b", "1200b" };

static unsigned rd16(const unsigned char *p) { return (unsigned)p[0] | ((unsigned)p[1] << 8); }
static int rds16(const unsigned char *p) { unsigned v = rd16(p); return v >= 32768u ? (int)v - 65536 : (int)v; }
static unsigned long rd32(const unsigned char *p)
{
    return (unsigned long)p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
}

static unsigned long crc32_of(const unsigned char *p, long n)          /* zlib.crc32 */
{
    unsigned long c = 0xFFFFFFFFUL;
    long i;
    int k;
    for (i = 0; i < n; i++) {
        c ^= p[i];
        for (k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320UL & (0UL - (c & 1UL)));
    }
    return (c ^ 0xFFFFFFFFUL) & 0xFFFFFFFFUL;
}

static void say(char *err, int cap, const char *s) { if (err && cap > 0) { strncpy(err, s, (size_t)cap - 1); err[cap - 1] = 0; } }

/* np.round: halves to even */
static long round_even(double v)
{
    double f = floor(v), r = v - f;
    if (r > 0.5) return (long)f + 1;
    if (r < 0.5) return (long)f;
    return ((long)f % 2 == 0) ? (long)f : (long)f + 1;
}

int nvc_book_load(nvc_book *b, const char *path, char *err, int cap)
{
    FILE *f;
    unsigned char h[HDR_BYTES];
    long size, nd, need = 0;
    unsigned hsize;
    int i;
    char m[300];
    memset(b, 0, sizeof *b);
    f = fopen(path, "rb");
    if (!f) { sprintf(m, "cannot open the codebook %.250s", path); say(err, cap, m); return -1; }
    if (fread(h, 1, HDR_BYTES, f) != HDR_BYTES || memcmp(h, "N0KV", 4) || rd16(h + 4) != 1) {
        fclose(f); sprintf(m, "%.250s is not a ne0k v1 codebook", path); say(err, cap, m); return -1;
    }
    hsize = rd16(h + 6);
    if (rd16(h + 8) != NVC_FS || rd16(h + 10) != NVC_ORDER || rd16(h + 12) != NVC_HOP || rd16(h + 14) != NVC_WIN) {
        fclose(f); say(err, cap, "the codebook's framing differs from the codec"); return -1;
    }
    b->preemph = rd16(h + 16) / 32768.0;
    b->gain_lo = rds16(h + 18) / 256.0; b->gain_hi = rds16(h + 20) / 256.0;
    b->lag_min = (int)rd16(h + 22); b->lag_max = (int)rd16(h + 24);
    b->min_gap = rd16(h + 26) / 8192.0;
    b->pitch_bits = h[28]; b->gain_bits = h[29]; b->mbest = h[30]; b->ncb = h[31];
    if (b->ncb < 1 || b->ncb > 4 || b->mbest < 1) { fclose(f); say(err, cap, "bad codebook header"); return -1; }
    if (b->mbest > NVC_MAX_MBEST) b->mbest = NVC_MAX_MBEST;
    for (i = 0; i < b->ncb; i++) {
        b->bits[i] = h[32 + i];
        if (b->bits[i] < 1 || b->bits[i] > 14) { fclose(f); say(err, cap, "bad codebook stage size"); return -1; }
        need += (1L << b->bits[i]) * NVC_ORDER;
    }
    if (b->lag_min < 2 || b->lag_max <= b->lag_min || b->lag_max >= NVC_WIN || b->pitch_bits < 1 || b->gain_bits < 1) {
        fclose(f); say(err, cap, "bad codebook pitch or gain range"); return -1;
    }
    fseek(f, 0, SEEK_END); size = ftell(f);
    nd = size - (long)hsize;
    if (nd < 2 * need) { fclose(f); say(err, cap, "the codebook file is short"); return -1; }
    {
        unsigned char *raw = (unsigned char *)malloc((size_t)nd);
        long k;
        if (!raw) { fclose(f); say(err, cap, "out of memory"); return -1; }
        fseek(f, (long)hsize, SEEK_SET);
        if (fread(raw, 1, (size_t)nd, f) != (size_t)nd) { free(raw); fclose(f); say(err, cap, "cannot read the codebook"); return -1; }
        fclose(f);
        if (crc32_of(raw, nd) != rd32(h + 36)) { free(raw); say(err, cap, "codebook CRC mismatch"); return -1; }
        b->data = (short *)malloc(sizeof(short) * (size_t)need);
        if (!b->data) { free(raw); say(err, cap, "out of memory"); return -1; }
        for (k = 0; k < need; k++) b->data[k] = (short)rds16(raw + 2 * k);
        free(raw);
    }
    {
        long off = 0;
        for (i = 0; i < b->ncb; i++) { b->cb[i] = b->data + off; off += (1L << b->bits[i]) * NVC_ORDER; }
    }
    return 0;
}

void nvc_book_free(nvc_book *b) { if (b) { free(b->data); memset(b, 0, sizeof *b); } }

int nvc_mode_num(const char *name)
{
    int i;
    for (i = 0; i < 3; i++) if (name && !strcmp(name, mode_names[i])) return i;
    return -1;
}

const char *nvc_mode_name(int mode) { return mode >= 0 && mode < 3 ? mode_names[mode] : "?"; }

static int n_stages(int mode) { int k = 0; while (k < 3 && mode_stages[mode][k] >= 0) k++; return k; }

static int group_bits(const nvc_book *b, int mode)
{
    int k, s = 0;
    for (k = 0; k < n_stages(mode); k++) s += b->bits[mode_stages[mode][k]];
    return s + b->pitch_bits + NVC_GROUP + NVC_GROUP * b->gain_bits;
}

int nvc_payload_bytes(const nvc_book *b, int mode)
{
    if (mode < 0 || mode > 2) return 0;
    return group_bits(b, mode) * NVC_SUPER / 8;
}

int nvc_sf_bytes(const nvc_book *b, int mode) { return 1 + nvc_payload_bytes(b, mode); }

/* ---------------------------------------------------------------- analysis */
static void lpc(const double *frame, double *a)
{
    double w[NVC_WIN], r[NVC_ORDER + 1], prev[NVC_ORDER + 1], e, k, t;
    int n, i, j;
    for (n = 0; n < NVC_WIN; n++) w[n] = frame[n] * (0.54 - 0.46 * cos(2.0 * PI * n / (NVC_WIN - 1)));
    for (i = 0; i <= NVC_ORDER; i++) {
        double s = 0.0;
        for (n = i; n < NVC_WIN; n++) s += w[n] * w[n - i];
        r[i] = s;
    }
    r[0] = r[0] * 1.0001 + 1e-9;
    for (i = 0; i <= NVC_ORDER; i++) { t = 2.0 * PI * 60.0 / NVC_FS * i; r[i] *= exp(-0.5 * t * t); }
    for (i = 0; i <= NVC_ORDER; i++) a[i] = 0.0;
    a[0] = 1.0;
    e = r[0];
    for (i = 1; i <= NVC_ORDER; i++) {
        double d = 0.0;
        for (j = 1; j < i; j++) d += a[j] * r[i - j];
        k = -(r[i] + d) / e;
        for (j = 0; j <= NVC_ORDER; j++) prev[j] = a[j];
        for (j = 1; j < i; j++) a[j] = prev[j] + k * prev[i - j];
        a[i] = k;
        e *= 1.0 - k * k;
    }
    t = 1.0;
    for (i = 0; i <= NVC_ORDER; i++) { a[i] *= t; t *= 0.994; }
}

/* a symmetric polynomial c[0..2h] on the unit circle, c[h] + 2 sum c[h-k] T_k(cos w) by Clenshaw: real, its zeros
   are the roots */
static double sym_eval(const double *c, int h, double w)
{
    double x = cos(w), b1 = 0.0, b2 = 0.0, t;
    int k;
    for (k = h; k >= 1; k--) { t = 2.0 * c[h - k] + 2.0 * x * b1 - b2; b2 = b1; b1 = t; }
    return c[h] + x * b1 - b2;
}

/* the roots of one degree-2h symmetric polynomial in (0, pi), at most h: a sign scan of steps cells, then bisection */
static int sym_roots(const double *c, int h, int steps, double *out)
{
    double w0 = 1e-6, f0 = sym_eval(c, h, w0);
    int s, n = 0;
    for (s = 1; s <= steps && n < h; s++) {
        double w1 = 1e-6 + (PI - 2e-6) * s / steps, f1 = sym_eval(c, h, w1);
        if ((f0 <= 0.0 && f1 > 0.0) || (f0 >= 0.0 && f1 < 0.0)) {
            double lo = w0, hi = w1, flo = f0;
            int it;
            for (it = 0; it < 52; it++) {
                double mid = 0.5 * (lo + hi), fm = sym_eval(c, h, mid);
                if ((flo <= 0.0) == (fm <= 0.0)) { lo = mid; flo = fm; } else hi = mid;
            }
            out[n++] = 0.5 * (lo + hi);
        }
        w0 = w1; f0 = f1;
    }
    return n;
}

/* lpc_to_lsp: the angles in (0, pi) of the roots of p = a + z^-11 a(1/z) and q = a - z^-11 a(1/z).  p has a root at
   z = -1 and q one at z = 1; divided out, each is symmetric of degree 10 with 5 roots on the upper circle, found by a
   sign scan and bisection.  Returns the count found */
static int lpc_to_lsp(const double *a, double *lsp)
{
    double p[NVC_ORDER + 2], q[NVC_ORDER + 2], pd[NVC_ORDER + 1], qd[NVC_ORDER + 1];
    int i, n = 0, pass;
    for (i = 0; i <= NVC_ORDER + 1; i++) {
        double x = i <= NVC_ORDER ? a[i] : 0.0, y = i >= 1 ? a[NVC_ORDER + 1 - i] : 0.0;
        p[i] = x + y; q[i] = x - y;
    }
    pd[0] = p[0]; qd[0] = q[0];                   /* p / (1 + z^-1), q / (1 - z^-1) */
    for (i = 1; i <= NVC_ORDER; i++) { pd[i] = p[i] - pd[i - 1]; qd[i] = q[i] + qd[i - 1]; }
    for (pass = 0; pass < 2; pass++) {           /* 512 cells; two roots inside one cell: again at 8192 */
        double r[NVC_ORDER / 2];
        int got = sym_roots(pass ? qd : pd, NVC_ORDER / 2, 512, r), k;
        if (got < NVC_ORDER / 2) got = sym_roots(pass ? qd : pd, NVC_ORDER / 2, 8192, r);
        for (k = 0; k < got; k++) lsp[n++] = r[k];
    }
    for (i = 1; i < n; i++) {                     /* np.sort */
        double t = lsp[i];
        int j = i;
        while (j > 0 && lsp[j - 1] > t) { lsp[j] = lsp[j - 1]; j--; }
        lsp[j] = t;
    }
    return n;
}

static void pitch(const double *res, int lag_min, int lag_max, int *lag, double *pk)
{
    double r0 = 0.0, seg[NVC_WIN], top = -1e300;
    int k, n, L = lag_max - lag_min + 1;
    for (n = 0; n < NVC_WIN; n++) r0 += res[n] * res[n];
    if (r0 <= 1e-9) { *lag = 0; *pk = 0.0; return; }
    for (k = 0; k < L; k++) {
        double s = 0.0;
        int d = lag_min + k;
        for (n = d; n < NVC_WIN; n++) s += res[n] * res[n - d];
        seg[k] = s / r0;
        if (seg[k] > top) top = seg[k];
    }
    for (k = 1; k < L - 1; k++)
        if (seg[k] >= 0.75 * top && seg[k] >= seg[k - 1] && seg[k] >= seg[k + 1]) { *lag = lag_min + k; *pk = seg[k]; return; }
    for (k = 0, n = 0; k < L; k++) if (seg[k] > seg[n]) n = k;
    *lag = lag_min + n; *pk = seg[n];
}

/* one frame of analyse(): x is the raw input from the frame start, xe0 the raw sample before it */
static void analyse_frame(nvc_enc *e, const double *x, double xe0)
{
    double xe[NVC_WIN], a[NVC_ORDER + 1], res[NVC_WIN], g = 0.0;
    int n, k, i = e->nf, lag;
    double pk;
    const int m0 = (NVC_WIN - NVC_HOP) / 2;
    xe[0] = x[0] - e->b->preemph * xe0;
    for (n = 1; n < NVC_WIN; n++) xe[n] = x[n] - e->b->preemph * x[n - 1];
    lpc(xe, a);
    if (lpc_to_lsp(a, e->lsp[i]) < NVC_ORDER) {   /* a root off the circle: keep the last frame's vector */
        if (i > 0) memcpy(e->lsp[i], e->lsp[i - 1], sizeof e->lsp[i]);
        else for (k = 0; k < NVC_ORDER; k++) e->lsp[i][k] = PI * (k + 1) / (NVC_ORDER + 1);
    }
    for (n = 0; n < NVC_WIN; n++) {               /* fir(a, xe): the residual */
        double s = 0.0;
        for (k = 0; k <= NVC_ORDER && k <= n; k++) s += a[k] * xe[n - k];
        res[n] = s;
    }
    pitch(res, e->b->lag_min, e->b->lag_max, &lag, &pk);
    e->lag[i] = lag;
    e->voiced[i] = pk > 0.3;
    for (n = 0; n < NVC_HOP; n++) g += x[m0 + n] * x[m0 + n];
    e->gain[i] = sqrt(g / NVC_HOP + 1e-9);
    e->nf++;
}

/* ---------------------------------------------------------------- quantizers */
static void lsp_weights(const double *v, double *w)
{
    double pad[NVC_ORDER + 2], d[NVC_ORDER + 1];
    int i;
    pad[0] = 0.0; pad[NVC_ORDER + 1] = PI;
    for (i = 0; i < NVC_ORDER; i++) pad[i + 1] = v[i];
    for (i = 0; i <= NVC_ORDER; i++) { d[i] = pad[i + 1] - pad[i]; if (d[i] < 1e-3) d[i] = 1e-3; }
    for (i = 0; i < NVC_ORDER; i++) w[i] = 1.0 / d[i] + 1.0 / d[i + 1];
}

/* the m smallest of d[0..n), ascending, earlier index first among equals */
static int smallest(const double *d, long n, int m, long *idx, double *val)
{
    long i;
    int c = 0, j;
    for (i = 0; i < n; i++) {
        if (c == m && d[i] >= val[c - 1]) continue;
        j = c < m ? c++ : c - 1;
        while (j > 0 && val[j - 1] > d[i]) { val[j] = val[j - 1]; idx[j] = idx[j - 1]; j--; }
        val[j] = d[i]; idx[j] = i;
    }
    return c;
}

/* lsp_indices for one vector: weighted search, M-best over the stages when there are several */
static void lsp_indices(const nvc_book *b, int mode, const double *v, int *out)
{
    static double dd[1L << 14];
    double w[NVC_ORDER], rec[NVC_MAX_MBEST][NVC_ORDER], nrec[NVC_MAX_MBEST * NVC_MAX_MBEST][NVC_ORDER];
    double err[NVC_MAX_MBEST * NVC_MAX_MBEST], tv[NVC_MAX_MBEST];
    int idx[NVC_MAX_MBEST][3], nidx[NVC_MAX_MBEST * NVC_MAX_MBEST][3];
    long top[NVC_MAX_MBEST], keep[NVC_MAX_MBEST];
    int ns = n_stages(mode), m = ns > 1 ? b->mbest : 1, nr = 1, st, j, t, k, nc;
    lsp_weights(v, w);
    memset(rec, 0, sizeof rec);
    for (st = 0; st < ns; st++) {
        const short *cb = b->cb[mode_stages[mode][st]];
        long rows = 1L << b->bits[mode_stages[mode][st]], r;
        nc = 0;
        for (j = 0; j < nr; j++) {
            double u[NVC_ORDER], wuu = 0.0;
            int got;
            for (k = 0; k < NVC_ORDER; k++) { u[k] = v[k] - rec[j][k]; wuu += w[k] * u[k] * u[k]; }
            for (r = 0; r < rows; r++) {     /* dist: (w u^2) - 2 (w u) . c + w . c^2 */
                double s1 = 0.0, s2 = 0.0;
                const short *c = cb + r * NVC_ORDER;
                for (k = 0; k < NVC_ORDER; k++) { double cv = c[k] / 8192.0; s1 += w[k] * u[k] * cv; s2 += w[k] * cv * cv; }
                dd[r] = wuu - 2.0 * s1 + s2;
            }
            got = smallest(dd, rows, m, top, tv);
            for (t = 0; t < got; t++) {
                const short *c = cb + top[t] * NVC_ORDER;
                for (k = 0; k < NVC_ORDER; k++) nrec[nc][k] = rec[j][k] + c[k] / 8192.0;
                for (k = 0; k < st; k++) nidx[nc][k] = idx[j][k];
                nidx[nc][st] = (int)top[t];
                err[nc] = tv[t];
                nc++;
            }
        }
        nr = smallest(err, nc, m, keep, tv);
        for (t = 0; t < nr; t++) {
            memcpy(rec[t], nrec[keep[t]], sizeof rec[t]);
            for (k = 0; k <= st; k++) idx[t][k] = nidx[keep[t]][k];
        }
    }
    for (k = 0; k < ns; k++) out[k] = idx[0][k];
}

static int lag_index(const nvc_book *b, double lag)
{
    double lo = log((double)b->lag_min), hi = log((double)b->lag_max), t;
    if (lag < b->lag_min) lag = b->lag_min;
    if (lag > b->lag_max) lag = b->lag_max;
    t = (log(lag) - lo) / (hi - lo);
    return (int)round_even(t * ((1 << b->pitch_bits) - 1));
}

static int lag_value(const nvc_book *b, int i)
{
    double lo = log((double)b->lag_min), hi = log((double)b->lag_max);
    return (int)round_even(exp(lo + (double)i / ((1 << b->pitch_bits) - 1) * (hi - lo)));
}

static double gain_step(const nvc_book *b) { return (b->gain_hi - b->gain_lo) / ((1 << b->gain_bits) - 1); }

static int gain_index(const nvc_book *b, double g)
{
    double db = 20.0 * log10(g + 1e-9);
    if (db < b->gain_lo) db = b->gain_lo;
    if (db > b->gain_hi) db = b->gain_hi;
    return (int)round_even((db - b->gain_lo) / gain_step(b));
}

static double gain_db(const nvc_book *b, int i) { return b->gain_lo + i * gain_step(b); }

/* ---------------------------------------------------------------- bitstream */
typedef struct { unsigned char *out; int acc, n, len; } bitw;
static void bw_put(bitw *w, unsigned v, int bits)
{
    int k;
    for (k = bits - 1; k >= 0; k--) {
        w->acc = (w->acc << 1) | (int)((v >> k) & 1u);
        if (++w->n == 8) { w->out[w->len++] = (unsigned char)w->acc; w->acc = 0; w->n = 0; }
    }
}
typedef struct { const unsigned char *d; long pos; } bitr;
static unsigned br_get(bitr *r, int bits)
{
    unsigned v = 0;
    int k;
    for (k = 0; k < bits; k++) { v = (v << 1) | ((r->d[r->pos >> 3] >> (7 - (r->pos & 7))) & 1u); r->pos++; }
    return v;
}

/* the 16 analysed frames as one superframe */
static int pack_sf(nvc_enc *e, unsigned char *out)
{
    const nvc_book *b = e->b;
    bitw w;
    int g, k, ns = n_stages(e->mode), st[3];
    w.out = out + 1; w.acc = 0; w.n = 0; w.len = 0;
    out[0] = (unsigned char)(NVC_SYNC + e->mode);
    for (g = 0; g < NVC_SUPER; g++) {
        int f0 = g * NVC_GROUP, nv = 0;
        double sum = 0.0, mean;
        lsp_indices(b, e->mode, e->lsp[f0 + 1], st);
        for (k = 0; k < NVC_GROUP; k++) if (e->voiced[f0 + k]) { sum += e->lag[f0 + k]; nv++; }
        mean = nv ? sum / nv : (double)b->lag_min;
        for (k = 0; k < ns; k++) bw_put(&w, (unsigned)st[k], b->bits[mode_stages[e->mode][k]]);
        bw_put(&w, (unsigned)lag_index(b, mean), b->pitch_bits);
        for (k = 0; k < NVC_GROUP; k++) bw_put(&w, (unsigned)(e->voiced[f0 + k] != 0), 1);
        for (k = 0; k < NVC_GROUP; k++) bw_put(&w, (unsigned)gain_index(b, e->gain[f0 + k]), b->gain_bits);
    }
    return 1 + w.len;
}

void nvc_enc_init(nvc_enc *e, const nvc_book *b, int mode)
{
    memset(e, 0, sizeof *e);
    e->b = b; e->mode = mode < 0 || mode > 2 ? 0 : mode;
}

/* analyse every frame whose window is held; a superframe goes out each 16 frames */
static int enc_run(nvc_enc *e, unsigned char *out, int cap, long frame_limit)
{
    int len = 0, sfb = nvc_sf_bytes(e->b, e->mode);
    while (e->nx >= NVC_WIN && (frame_limit < 0 || e->frames < frame_limit)) {
        analyse_frame(e, e->x, e->xe_prev);
        e->frames++;
        e->xe_prev = e->x[NVC_HOP - 1];
        memmove(e->x, e->x + NVC_HOP, sizeof(double) * (size_t)(e->nx - NVC_HOP));
        e->nx -= NVC_HOP;
        if (e->nf == NVC_FRAMES) {
            if (len + sfb > cap) return -1;
            len += pack_sf(e, out + len);
            e->nf = 0;
        }
    }
    return len;
}

int nvc_enc_push(nvc_enc *e, const double *x, long n, unsigned char *out, int cap)
{
    int len = 0, r;
    while (n > 0) {
        long room = (long)(sizeof e->x / sizeof e->x[0]) - e->nx, k = n < room ? n : room;
        memcpy(e->x + e->nx, x, sizeof(double) * (size_t)k);
        e->nx += k; e->total += k; x += k; n -= k;
        r = enc_run(e, out + len, cap - len, -1);
        if (r < 0) return -1;
        len += r;
    }
    return len;
}

int nvc_enc_flush(nvc_enc *e, unsigned char *out, int cap)
{
    /* pad_input: frames = max(1, ceil(((L - WIN) // HOP + 1) / 16)) * 16, zeros up to their windows */
    long L = e->total, fa, nfr, len = 0;
    long q = L - NVC_WIN;
    fa = (q >= 0 ? q / NVC_HOP : -((-q + NVC_HOP - 1) / NVC_HOP)) + 1;
    nfr = fa > 0 ? (fa + NVC_FRAMES - 1) / NVC_FRAMES : 0;
    if (nfr < 1) nfr = 1;
    nfr *= NVC_FRAMES;
    while (e->frames < nfr) {
        long room = (long)(sizeof e->x / sizeof e->x[0]) - e->nx, k = NVC_WIN - e->nx;
        int r;
        if (k < 1) k = 1;
        if (k > room) k = room;
        memset(e->x + e->nx, 0, sizeof(double) * (size_t)k);
        e->nx += k;
        r = enc_run(e, out + len, cap - (int)len, nfr);
        if (r < 0) return -1;
        len += r;
    }
    e->nx = 0; e->nf = 0;
    return (int)len;
}

/* ---------------------------------------------------------------- decoder */
static void stabilise(double *v, double gap)
{
    int i;
    for (i = 1; i < NVC_ORDER; i++) {
        double t = v[i];
        int j = i;
        while (j > 0 && v[j - 1] > t) { v[j] = v[j - 1]; j--; }
        v[j] = t;
    }
    if (v[0] < gap) v[0] = gap;
    for (i = 1; i < NVC_ORDER; i++) if (v[i] < v[i - 1] + gap) v[i] = v[i - 1] + gap;
    for (i = 0; i < NVC_ORDER; i++) { double c = PI - gap * (NVC_ORDER - i); if (v[i] > c) v[i] = c; }
}

static void lsp_to_lpc(const double *w, double *a)
{
    double p[NVC_ORDER + 2], q[NVC_ORDER + 2], t[NVC_ORDER + 3];
    int np = 1, nq = 1, i, k;
    p[0] = 1.0; q[0] = 1.0;
    for (i = 0; i < NVC_ORDER; i++) {
        double c = -2.0 * cos(w[i]), *s = i % 2 == 0 ? p : q;
        int *ns = i % 2 == 0 ? &np : &nq;
        for (k = 0; k < *ns + 2; k++) {
            double v = 0.0;
            if (k < *ns) v += s[k];
            if (k >= 1 && k - 1 < *ns) v += c * s[k - 1];
            if (k >= 2 && k - 2 < *ns) v += s[k - 2];
            t[k] = v;
        }
        *ns += 2;
        for (k = 0; k < *ns; k++) s[k] = t[k];
    }
    for (k = 0; k <= np; k++) t[k] = (k < np ? p[k] : 0.0) + (k >= 1 ? p[k - 1] : 0.0);   /* p * (1 + z^-1) */
    for (k = 0; k <= np; k++) p[k] = t[k];
    for (k = 0; k <= nq; k++) t[k] = (k < nq ? q[k] : 0.0) - (k >= 1 ? q[k - 1] : 0.0);   /* q * (1 - z^-1) */
    for (k = 0; k <= nq; k++) q[k] = t[k];
    for (k = 0; k <= NVC_ORDER; k++) a[k] = 0.5 * (p[k] + q[k]);
}

void nvc_dec_init(nvc_dec *d, const nvc_book *b, int mode)
{
    memset(d, 0, sizeof *d);
    d->b = b; d->mode = mode; d->fixed = mode >= 0;
    d->noise = NOISE_SEED;
}

/* one frame through synth: z out, its rms back */
static double synth_frame(nvc_dec *d, const double *lsp, int lag, int voiced, double *z)
{
    double a[NVC_ORDER + 1], e[NVC_HOP], s2 = 0.0;
    int k, j;
    lsp_to_lpc(lsp, a);
    for (k = 0; k < NVC_HOP; k++) e[k] = 0.0;
    if (voiced) {
        double amp = sqrt((double)lag);
        int pos = d->phase;
        while (pos < NVC_HOP) { e[pos] = amp; pos += lag; }
        d->phase = pos - NVC_HOP;
    } else {
        unsigned long s = d->noise;
        for (k = 0; k < NVC_HOP; k++) {
            s ^= (s << 13) & 0xFFFFFFFFUL;
            s ^= s >> 17;
            s ^= (s << 5) & 0xFFFFFFFFUL;
            e[k] = ((double)(s >> 8) / 16777216.0 * 2.0 - 1.0) * sqrt(3.0);
        }
        d->noise = s;
        d->phase = 0;
    }
    for (k = 0; k < NVC_HOP; k++) {
        double v = e[k];
        for (j = 0; j < NVC_ORDER; j++) v -= a[j + 1] * d->mem[j];
        for (j = NVC_ORDER - 1; j > 0; j--) d->mem[j] = d->mem[j - 1];
        d->mem[0] = v;
        d->zprev = v + d->b->preemph * d->zprev;
        z[k] = d->zprev;
        s2 += z[k] * z[k];
    }
    return sqrt(s2 / NVC_HOP + 1e-12);
}

static double clip1(double v) { return v > 1.0 ? 1.0 : v < -1.0 ? -1.0 : v; }

/* one frame into the output: its first half against the frame before, its second half held for the next.  The gain
   curve is np.interp between frame centres, flat before the first */
static long emit_frame(nvc_dec *d, const double *lsp, int lag, int voiced, double gain, double *out)
{
    double z[NVC_HOP], g, rms;
    long n = 0;
    int k;
    const int h = NVC_HOP / 2;
    rms = synth_frame(d, lsp, lag, voiced, z);
    g = gain / rms;
    if (d->have_hold) {                           /* the last frame's second half: from its centre to ours */
        double slope = (g - d->g_hold) / NVC_HOP;
        for (k = 0; k < h; k++) out[n++] = clip1(d->hold[k] * (slope * k + d->g_hold));        /* the centre is a sample */
        for (k = 0; k < h; k++) out[n++] = clip1(z[k] * (slope * (h + k) + d->g_hold));
    } else for (k = 0; k < h; k++) out[n++] = clip1(z[k] * g);
    for (k = 0; k < h; k++) d->hold[k] = z[h + k];
    d->g_hold = g; d->have_hold = 1;
    d->frames++;
    return n;
}

/* fields_to_frames for one group, then synth */
static long emit_group(nvc_dec *d, const double *vec, int lag, const int *vo, const double *gains, double *out)
{
    double first[NVC_ORDER];
    long n;
    int k;
    for (k = 0; k < NVC_ORDER; k++) first[k] = d->have_prev ? 0.5 * (d->prev[k] + vec[k]) : vec[k];
    n = emit_frame(d, first, lag, vo[0], gains[0], out);
    n += emit_frame(d, vec, lag, vo[1], gains[1], out + n);
    memcpy(d->prev, vec, sizeof d->prev); d->have_prev = 1;
    return n;
}

static long dec_sf(nvc_dec *d, const unsigned char *payload, double *out)
{
    const nvc_book *b = d->b;
    bitr r;
    int g, k, ns = n_stages(d->mode);
    long n = 0;
    r.d = payload; r.pos = 0;
    d->nlost = 0;
    for (g = 0; g < NVC_SUPER; g++) {
        double vec[NVC_ORDER], gains[2], db[2];
        int st[3], li, vo[2], gi[2];
        for (k = 0; k < ns; k++) st[k] = (int)br_get(&r, b->bits[mode_stages[d->mode][k]]);
        li = (int)br_get(&r, b->pitch_bits);
        vo[0] = (int)br_get(&r, 1); vo[1] = (int)br_get(&r, 1);
        gi[0] = (int)br_get(&r, b->gain_bits); gi[1] = (int)br_get(&r, b->gain_bits);
        for (k = 0; k < NVC_ORDER; k++) vec[k] = 0.0;
        for (k = 0; k < ns; k++) {
            const short *c = b->cb[mode_stages[d->mode][k]] + (long)st[k] * NVC_ORDER;
            int j;
            for (j = 0; j < NVC_ORDER; j++) vec[j] += c[j] / 8192.0;
        }
        stabilise(vec, b->min_gap);
        for (k = 0; k < 2; k++) { db[k] = gain_db(b, gi[k]); gains[k] = pow(10.0, db[k] / 20.0); }
        memcpy(d->last_vec, vec, sizeof vec); d->last_lag = lag_value(b, li);
        d->last_vo[0] = vo[0]; d->last_vo[1] = vo[1]; d->last_db[0] = db[0]; d->last_db[1] = db[1]; d->have_last = 1;
        n += emit_group(d, vec, d->last_lag, vo, gains, out + n);
    }
    return n;
}

long nvc_dec_push(nvc_dec *d, const unsigned char *data, int n, double *out, long cap)
{
    long got = 0;
    int i = 0;
    while (i < n || d->nin > 0) {
        int m, need, take;
        while (i < n && d->nin < (int)sizeof d->in) d->in[d->nin++] = data[i++];
        if (d->nin == 0) break;
        m = (int)d->in[0] - NVC_SYNC;
        if (m < 0 || m > 2 || (d->mode >= 0 && m != d->mode)) {   /* not a sync byte of our mode: skip it */
            memmove(d->in, d->in + 1, (size_t)--d->nin); d->skipped++;
            continue;
        }
        need = nvc_sf_bytes(d->b, m);
        if (d->nin < need) { if (i >= n) break; else continue; }
        if (got + NVC_SF_SAMPLES > cap) break;
        d->mode = m;
        got += dec_sf(d, d->in + 1, out + got);
        take = need;
        memmove(d->in, d->in + take, (size_t)(d->nin - take)); d->nin -= take;
    }
    return got;
}

long nvc_dec_lost(nvc_dec *d, int silence, double *out, long cap)
{
    long n = 0;
    int g;
    if (!d->have_last || cap < NVC_SF_SAMPLES) return 0;
    for (g = 0; g < NVC_SUPER; g++) {
        double gains[2];
        int k;
        d->nlost++;
        for (k = 0; k < 2; k++) gains[k] = silence ? 0.0 : pow(10.0, (d->last_db[k] - FADE_DB * d->nlost) / 20.0);
        n += emit_group(d, d->last_vec, d->last_lag, d->last_vo, gains, out + n);
    }
    return n;
}

long nvc_dec_flush(nvc_dec *d, double *out, long cap)
{
    long n = 0;
    int k;
    if (!d->have_hold || cap < NVC_HOP / 2) return 0;
    for (k = 0; k < NVC_HOP / 2; k++) out[n++] = clip1(d->hold[k] * d->g_hold);
    d->have_hold = 0;
    return n;
}
