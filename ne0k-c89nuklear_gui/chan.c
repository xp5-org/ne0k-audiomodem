/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* chan.c -- one channel of a wideband I/Q device at the session rate, see chan.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "chan.h"

#define PI 3.14159265358979323846
#define MAX_STAGES 8
#define MAX_R 10

typedef struct {
    int r, nt;                 /* factor, taps */
    float *h;                  /* nt taps, DC gain 1 */
    float *hi, *hq;            /* history, 2 * nt each: written at pos and pos + nt, read as one run */
    int pos, cnt;
} stage;

struct chan {
    double dev_rate, off, pass;
    int fs, D, ns;
    stage rx[MAX_STAGES], tx[MAX_STAGES];
    double rx_c, rx_s, tx_c, tx_s;     /* the mixers' phasors */
    long rx_k, tx_k;                   /* samples since the last renormalisation */
    float *b1, *b2;                    /* scratch, cap complex samples each */
    long cap;
};

/* D in stages of at most MAX_R, largest first; the count, or 0 when a prime factor is over MAX_R */
static int split(int D, int *st)
{
    int pf[32], np = 0, n = D, p, k, j, ns = 0;
    for (p = 2; p <= n && np < 32; p++) while (n % p == 0) { if (p > MAX_R) return 0; pf[np++] = p; n /= p; }
    if (n != 1 || np == 0) return D == 1 ? (st[0] = 1, 1) : 0;
    for (k = 0; k < np; k++)                     /* primes descending */
        for (j = k + 1; j < np; j++) if (pf[j] > pf[k]) { p = pf[k]; pf[k] = pf[j]; pf[j] = p; }
    for (k = 0; k < np; k++) {
        for (j = 0; j < ns; j++) if (st[j] * pf[k] <= MAX_R) { st[j] *= pf[k]; break; }
        if (j == ns) { if (ns == MAX_STAGES) return 0; st[ns++] = pf[k]; }
    }
    for (k = 0; k < ns; k++)                     /* stages descending: the cheap wide filter runs at the top rate */
        for (j = k + 1; j < ns; j++) if (st[j] > st[k]) { p = st[k]; st[k] = st[j]; st[j] = p; }
    return ns;
}

double chan_device_rate(int session_rate, double min_rate)
{
    int D, st[MAX_STAGES];
    if (session_rate <= 0) return 0.0;
    for (D = (int)ceil(min_rate / session_rate - 1e-9); D <= 4096; D++)
        if (D >= 1 && split(D, st)) return (double)D * session_rate;
    return 0.0;
}

static int design(stage *s, int r, double fs_in, double pb, double sb)
{
    int k, nt = (int)ceil(5.5 * fs_in / (sb - pb));
    double fc = 0.5 * (pb + sb) / fs_in, sum = 0.0;
    if (nt < 3) nt = 3;
    if (!(nt & 1)) nt++;
    s->r = r; s->nt = nt; s->pos = 0; s->cnt = 0;
    s->h = (float *)malloc(sizeof(float) * (size_t)nt);
    s->hi = (float *)calloc((size_t)(2 * nt), sizeof(float));
    s->hq = (float *)calloc((size_t)(2 * nt), sizeof(float));
    if (!s->h || !s->hi || !s->hq) return -1;
    for (k = 0; k < nt; k++) {
        double t = k - (nt - 1) / 2.0, x = 2.0 * PI * fc * t;
        double w = 0.42 - 0.5 * cos(2.0 * PI * k / (nt - 1)) + 0.08 * cos(4.0 * PI * k / (nt - 1));   /* Blackman */
        double v = (t == 0.0 ? 2.0 * fc : sin(x) / (PI * t)) * w;
        s->h[k] = (float)v; sum += v;
    }
    for (k = 0; k < nt; k++) s->h[k] = (float)(s->h[k] / sum);
    return 0;
}

static void stage_free(stage *s) { free(s->h); free(s->hi); free(s->hq); s->h = s->hi = s->hq = 0; }

static void push(stage *s, float i, float q)
{
    s->pos = s->pos == 0 ? s->nt - 1 : s->pos - 1;   /* newest first: hi[pos .. pos + nt) is x[n], x[n-1], .. */
    s->hi[s->pos] = s->hi[s->pos + s->nt] = i;
    s->hq[s->pos] = s->hq[s->pos + s->nt] = q;
}

void chan_free(chan *c)
{
    int k;
    if (!c) return;
    for (k = 0; k < c->ns; k++) { stage_free(&c->rx[k]); stage_free(&c->tx[k]); }
    free(c->b1); free(c->b2); free(c);
}

chan *chan_new(double dev_rate, int session_rate, double offset_hz, double pass_hz, char *err, int errlen)
{
    chan *c;
    int st[MAX_STAGES], ns, k, D;
    double fs_in, ratio;
    char e[200];
    e[0] = 0;
    if (session_rate <= 0 || dev_rate < session_rate) { sprintf(e, "device rate %.0f under the session rate %d", dev_rate, session_rate); goto bad; }
    ratio = dev_rate / session_rate;
    D = (int)floor(ratio + 0.5);
    if (fabs(ratio - D) > 1e-6 * ratio) { sprintf(e, "device rate %.0f is no whole multiple of the session rate %d", dev_rate, session_rate); goto bad; }
    ns = split(D, st);
    if (!ns) { sprintf(e, "device rate / session rate = %d has a prime factor over %d; chan_device_rate picks one", D, MAX_R); goto bad; }
    if (pass_hz <= 0.0) pass_hz = 0.43 * session_rate;
    if (pass_hz >= 0.5 * session_rate) { sprintf(e, "pass band +-%.0f Hz is not inside +-%d", pass_hz, session_rate / 2); goto bad; }
    if (fabs(offset_hz) + pass_hz > 0.45 * dev_rate) { sprintf(e, "channel at %+.0f Hz +-%.0f is outside the device window +-%.0f", offset_hz, pass_hz, 0.45 * dev_rate); goto bad; }
    c = (chan *)calloc(1, sizeof *c);
    if (!c) { strcpy(e, "out of memory"); goto bad; }
    c->dev_rate = dev_rate; c->fs = session_rate; c->D = D; c->pass = pass_hz; c->ns = ns;
    fs_in = dev_rate;
    for (k = 0; k < ns; k++) {
        double fs_out = fs_in / st[k];
        if (design(&c->rx[k], st[k], fs_in, pass_hz, fs_out - pass_hz) || design(&c->tx[k], st[k], fs_in, pass_hz, fs_out - pass_hz)) {
            c->ns = k + 1; chan_free(c); strcpy(e, "out of memory"); goto bad;
        }
        fs_in = fs_out;
    }
    c->rx_c = c->tx_c = 1.0;
    chan_set_offset(c, offset_hz);
    return c;
bad:
    if (err && errlen > 0) sprintf(err, "%.*s", errlen - 1, e);
    return 0;
}

int chan_factor(const chan *c) { return c ? c->D : 0; }
double chan_offset(const chan *c) { return c ? c->off : 0.0; }
void chan_set_offset(chan *c, double hz) { if (c) c->off = hz; }

double chan_delay(const chan *c)
{
    double d = 0.0, fs = c ? c->dev_rate : 0.0;
    int k;
    if (!c) return 0.0;
    for (k = 0; k < c->ns; k++) { d += (c->rx[k].nt - 1) / 2.0 / fs; fs /= c->rx[k].r; }
    return 2.0 * d * c->fs;
}

static int room(chan *c, long n)
{
    if (n <= c->cap) return 0;
    free(c->b1); free(c->b2);
    c->b1 = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    c->b2 = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    if (!c->b1 || !c->b2) { free(c->b1); free(c->b2); c->b1 = c->b2 = 0; c->cap = 0; return -1; }
    c->cap = n;
    return 0;
}

/* x[2n] times exp(sign j 2 pi off t), into y; the phasor carries on across calls */
static void mix(const chan *c, double *pc, double *ps, long *kk, int sign, const float *x, long n, float *y)
{
    double w = sign * 2.0 * PI * c->off / c->dev_rate, sc = cos(w), ss = sin(w), a = *pc, b = *ps, t;
    long k;
    for (k = 0; k < n; k++) {
        double xi = x[2 * k], xq = x[2 * k + 1];
        y[2 * k] = (float)(xi * a - xq * b);
        y[2 * k + 1] = (float)(xi * b + xq * a);
        t = a * sc - b * ss; b = a * ss + b * sc; a = t;
        if (++*kk >= 4096) { double m = sqrt(a * a + b * b); a /= m; b /= m; *kk = 0; }
    }
    *pc = a; *ps = b;
}

long chan_rx(chan *c, const float *iq, long n, float *oi, float *oq)
{
    long m, k, j;
    int s;
    float *x, *y, *t;
    if (!c || n <= 0 || room(c, n)) return 0;
    if (c->off != 0.0) mix(c, &c->rx_c, &c->rx_s, &c->rx_k, -1, iq, n, c->b1);
    else memcpy(c->b1, iq, sizeof(float) * 2 * (size_t)n);
    x = c->b1; y = c->b2; m = n;
    for (s = 0; s < c->ns; s++) {
        stage *g = &c->rx[s];
        long o = 0;
        for (k = 0; k < m; k++) {
            push(g, x[2 * k], x[2 * k + 1]);
            if (++g->cnt < g->r) continue;
            g->cnt = 0;
            {
                const float *hi = g->hi + g->pos, *hq = g->hq + g->pos;
                double ai = 0.0, aq = 0.0;
                for (j = 0; j < g->nt; j++) { ai += g->h[j] * hi[j]; aq += g->h[j] * hq[j]; }
                y[2 * o] = (float)ai; y[2 * o + 1] = (float)aq; o++;
            }
        }
        m = o; t = x; x = y; y = t;
    }
    for (k = 0; k < m; k++) { oi[k] = x[2 * k]; oq[k] = x[2 * k + 1]; }
    return m;
}

void chan_tx(chan *c, const float *i, const float *q, long n, float *out)
{
    long m = n, k, j, o;
    int s, p;
    float *x, *y, *t;
    if (!c || n <= 0 || room(c, n * c->D)) return;
    x = c->b1; y = c->b2;
    for (k = 0; k < n; k++) { x[2 * k] = i[k]; x[2 * k + 1] = q[k]; }
    for (s = c->ns - 1; s >= 0; s--) {               /* the narrow filter first, at the session side */
        stage *g = &c->tx[s];
        o = 0;
        for (k = 0; k < m; k++) {
            const float *hi, *hq;
            push(g, x[2 * k], x[2 * k + 1]);
            hi = g->hi + g->pos; hq = g->hq + g->pos;
            for (p = 0; p < g->r; p++) {             /* polyphase: x zero-stuffed by r, gain r */
                double ai = 0.0, aq = 0.0;
                for (j = 0; p + j * g->r < g->nt; j++) { ai += g->h[p + j * g->r] * hi[j]; aq += g->h[p + j * g->r] * hq[j]; }
                y[2 * o] = (float)(ai * g->r); y[2 * o + 1] = (float)(aq * g->r); o++;
            }
        }
        m = o; t = x; x = y; y = t;
    }
    if (c->off != 0.0) { mix(c, &c->tx_c, &c->tx_s, &c->tx_k, 1, x, m, y); x = y; }
    for (k = 0; k < 2 * m; k++) out[k] += x[k];
}
