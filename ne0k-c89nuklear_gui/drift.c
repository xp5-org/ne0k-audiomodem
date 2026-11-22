/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* drift.c -- see drift.h */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "drift.h"
#include "ofdm_mod.h"
#include "ofdm_sync.h"

void drift_init(drift_rs *r, double ppm)
{
    memset(r, 0, sizeof *r);
    r->pos = 1.0;
    drift_set(r, ppm);
}

void drift_set(drift_rs *r, double ppm) { r->step = 1.0 / (1.0 + ppm * 1e-6); }
double drift_ppm(const drift_rs *r) { return (1.0 / r->step - 1.0) * 1e6; }

static double lag4(double a, double b, double c, double d, double t)
{
    /* 4-point Lagrange through samples at -1, 0, 1, 2; t in [0, 1) */
    double c0 = b, c1 = c - a / 3.0 - b / 2.0 - d / 6.0, c2 = (a + c) / 2.0 - b, c3 = (d - a) / 6.0 + (b - c) / 2.0;
    return ((c3 * t + c2) * t + c1) * t + c0;
}

int drift_run(drift_rs *r, const float *in, int n, float *out, int cap)
{
    /* working buffer = hist[3] + in[n]; sample j of it is hist[j] (j < 3) or in[j - 3] */
    int no = 0, len = n + 3;
    double pos = r->pos;
#define W(j) ((j) < 3 ? r->hist[j] : in[(j) - 3])
    while (no < cap) {
        int i = (int)pos;
        double t = pos - i;
        if (i + 2 > len - 1) break;
        out[no++] = (float)lag4(W(i - 1), W(i), W(i + 1), W(i + 2), t);
        pos += r->step;
    }
    if (n >= 3) { r->hist[0] = in[n - 3]; r->hist[1] = in[n - 2]; r->hist[2] = in[n - 1]; }
    else {
        float h[6];
        int k;
        for (k = 0; k < 3; k++) h[k] = r->hist[k];
        for (k = 0; k < n; k++) h[3 + k] = in[k];
        for (k = 0; k < 3; k++) r->hist[k] = h[n + k];
    }
#undef W
    r->pos = pos - (double)n;
    r->nin += n; r->nout += no;
    return no;
}

long drift_block(const double *in, long n, double ppm, double *out, long cap)
{
    double step = 1.0 / (1.0 + ppm * 1e-6), pos = 1.0;
    long no = 0;
    while (no < cap) {
        long i = (long)pos;
        if (i + 2 > n - 1) break;
        out[no++] = lag4(in[i - 1], in[i], in[i + 1], in[i + 2], pos - (double)i);
        pos += step;
    }
    return no;
}

/* ---------------------------------------------------------------- chunk-frame timing */
struct drift_sync {
    ofdm_cfg  c;
    ofdm_mod *mod;
    ofdm_sync *sy;
    void     *mm, *sm;
    long      spacing;
    int       body;
};

drift_sync *drift_sync_new(const ofdm_cfg *c, const int *bat)
{
    drift_sync *d = (drift_sync *)calloc(1, sizeof(drift_sync));
    size_t wm, ws;
    if (!d) return 0;
    d->c = *c;
    wm = ofdm_mod_workspace(&d->c, bat);
    ws = ofdm_sync_workspace(&d->c);
    d->mm = wm ? malloc(wm) : 0;
    d->sm = ws ? malloc(ws) : 0;
    if (!d->mm || !d->sm || ofdm_mod_init(&d->mod, d->mm, wm, &d->c, bat) != 0 ||
        ofdm_sync_init(&d->sy, d->sm, ws, &d->c, ofdm_mod_sc_preamble(d->mod)) != 0) { drift_sync_free(d); return 0; }
    d->spacing = ofdm_mod_frame_samples(d->mod) + d->c.frame_gap_samples;
    d->body = ofdm_mod_body_syms(d->mod);
    return d;
}

void drift_sync_free(drift_sync *d) { if (d) { free(d->mm); free(d->sm); free(d); } }
long drift_sync_spacing(const drift_sync *d) { return d ? d->spacing : 0; }

#define DS_MAX 64
int drift_sync_est(drift_sync *d, const double *x, long n, drift_est *e)
{
    int st[DS_MAX], ns, i, pass, keep[DS_MAX];
    double idx[DS_MAX], a = 0.0, b = 0.0, rr = 0.0, S;
    memset(e, 0, sizeof *e);
    if (!d || n > 0x7fffffffL) return -1;
    ns = ofdm_sync_find(d->sy, x, (int)n, d->body, OFDM_SC_THRESHOLD, OFDM_SC_NCC_MIN, st, DS_MAX);
    if (ns < 3) return -1;
    S = (double)d->spacing;
    /* chunk index from position (a frame the detector missed must not shift the count); then a least-squares line,
       twice: the second pass drops starts more than 4 samples off the first (a false start, a multipath pick) */
    for (i = 0; i < ns; i++) { idx[i] = floor((double)(st[i] - st[0]) / S + 0.5); keep[i] = 1; }
    for (pass = 0; pass < 2; pass++) {
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, w = 0.0;
        for (i = 0; i < ns; i++) {
            if (pass) keep[i] = fabs((double)st[i] - (a + b * idx[i])) <= 4.0;
            if (!keep[i]) continue;
            sx += idx[i]; sy += st[i]; sxx += idx[i] * idx[i]; sxy += idx[i] * st[i]; w += 1.0;
        }
        if (w < 3.0 || w * sxx - sx * sx <= 0.0) return -1;
        b = (w * sxy - sx * sy) / (w * sxx - sx * sx);
        a = (sy - b * sx) / w;
        e->frames = (int)w;
    }
    for (i = 0; i < ns; i++) if (keep[i]) { double r0 = st[i] - (a + b * idx[i]); rr += r0 * r0; }
    e->resid_smp = sqrt(rr / e->frames);
    e->ppm = (S / b - 1.0) * 1e6;                /* frames arrive closer together when the sender runs fast */
    return 0;
}
