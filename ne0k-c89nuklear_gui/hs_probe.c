/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_probe.c -- see hs_probe.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hs_probe.h"
#include "ofdm_cfg.h"
#include "ofdm_probe.h"
#include "hs_dec.h"

#define ISI_MIN_SYMS 64      /* ofdm_modem._ISI_MIN_SYMS */
#define ISI_BETA_MAX 0.5     /* _ISI_BETA_MAX            */

struct hsp {
    hsp_cfg c;
    ofdm_cfg oc;
    ofdm_probe *pr;
    void *mem;
    int nps, nms;
    long max_cap;
    double *snr_db, *tmp, *h_re, *h_im, *snr_lin;   /* ofdm_probe_estimate needs all four outputs */
    int *fine;
    int D;
    hsp *rx;                                       /* D > 1: the receiver at fs / D that hsp_rx_at runs through dec */
    hsd dec;
    double *hist;                                  /* ofdm.snr_estimator percentile: the per-symbol H rows */
};

/* ofdm.snr_estimator, process-wide as Qt passes it to every probe: 0 mean, 1 percentile */
static int g_pct;
void hsp_set_snr_estimator(int percentile) { g_pct = percentile != 0; }

void hsp_defaults(hsp_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = 48000; c->n_fft = 1024; c->cp_ratio = 0.25; c->f_lo = 400.0; c->f_hi = 4000.0;
    c->pilot_spacing = 8; c->probe_s = 5.0; c->meas_syms = 32; c->margin_db = 9.0; c->max_bits = 2;
    c->isi_derate = 0.0;
}

static hsp *new_at(const hsp_cfg *c, long max_capture, char *err, int errlen)
{
    hsp *p;
    int cp_len, sym, nps, nms, rc;
    size_t need;
    if (err && errlen > 0) err[0] = 0;
    p = (hsp *)calloc(1, sizeof *p);
    if (!p) return 0;
    p->c = *c;
    /* build_config(...) with the ofdm_cfg_regress / probe_regress defaults for the fields the probe ignores */
    rc = ofdm_cfg_build(&p->oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs,
                        16, 256, 2, 2.0, 20.0, 32);
    if (rc != 0) { if (err) sprintf(err, "probe geometry rejected (%d)", rc); free(p); return 0; }
    cp_len = (int)floor(c->n_fft * c->cp_ratio + 0.5);
    if (cp_len < 1) cp_len = 1;
    sym = c->n_fft + cp_len;
    nps = (int)ceil(c->probe_s * c->fs / sym) - 2;
    if (nps < 8) nps = 8;
    nms = c->meas_syms < 0 ? 0 : c->meas_syms;
    if (nms > nps / 3) nms = nps / 3;
    nps -= nms;
    if (nps < 8) nps = 8;
    if (nps < ISI_MIN_SYMS) nps = ISI_MIN_SYMS;
    p->nps = nps; p->nms = nms; p->D = 1;
    p->max_cap = max_capture;
    need = ofdm_probe_workspace(&p->oc, nps, nms, (int)max_capture);
    p->mem = need ? malloc(need) : 0;
    p->snr_db = (double *)malloc(sizeof(double) * (size_t)p->oc.n_occupied);
    p->tmp = (double *)malloc(sizeof(double) * (size_t)p->oc.n_occupied);
    p->h_re = (double *)malloc(sizeof(double) * (size_t)p->oc.n_occupied);
    p->h_im = (double *)malloc(sizeof(double) * (size_t)p->oc.n_occupied);
    p->snr_lin = (double *)malloc(sizeof(double) * (size_t)p->oc.n_occupied);
    p->fine = (int *)malloc(sizeof(int) * (size_t)(p->oc.n_occupied + 1));
    if (!p->mem || !p->snr_db || !p->tmp || !p->fine || !p->h_re || !p->h_im || !p->snr_lin
        || ofdm_probe_init(&p->pr, p->mem, need, &p->oc, nps, nms, (int)max_capture) != 0) {
        if (err) sprintf(err, "probe init failed (workspace %lu)", (unsigned long)need);
        hsp_free(p);
        return 0;
    }
    if (g_pct) {                                   /* _probe_snr_lin percentile: pctile 15 over 8 sub-blocks, as Qt's */
        int rows = nps > nms ? nps : nms;
        p->hist = (double *)malloc(sizeof(double) * 2 * (size_t)rows * (size_t)p->oc.n_occupied);
        if (!p->hist || ofdm_probe_set_history(p->pr, p->hist, rows, 15.0, 8) != 0) {
            if (err) sprintf(err, "probe: no memory for the percentile estimator");
            hsp_free(p);
            return 0;
        }
    }
    if (p->oc.n_data_carriers > HSW_MAX_CARRIERS) {
        if (err) sprintf(err, "%d data carriers > %d", p->oc.n_data_carriers, HSW_MAX_CARRIERS);
        hsp_free(p);
        return 0;
    }
    return p;
}

hsp *hsp_new(const hsp_cfg *c, long max_capture, char *err, int errlen)
{
    return hsp_new_dec(c, max_capture, HSD_MAX_D, err, errlen);
}

hsp *hsp_new_dec(const hsp_cfg *c, long max_capture, int dmax, char *err, int errlen)
{
    hsp *p = new_at(c, max_capture, err, errlen), *r;
    hsp_cfg rc;
    int D;
    if (!p) return 0;
    D = hsd_pick(c->fs, c->n_fft, p->oc.cp_len, p->oc.freq_hi_hz, dmax);
    if (D <= 1) return p;
    rc = *c; rc.fs = c->fs / D; rc.n_fft = c->n_fft / D;
    r = new_at(&rc, max_capture / D + 2, 0, 0);
    /* the receiver at fs / D must hear the same carriers on the same symbol times, with the same probe length */
    if (!r || r->oc.bin_lo != p->oc.bin_lo || r->oc.n_occupied != p->oc.n_occupied || r->oc.cp_len * D != p->oc.cp_len
        || r->nps != p->nps || r->nms != p->nms || r->oc.n_data_carriers != p->oc.n_data_carriers
        || hsd_init(&p->dec, D, c->fs, p->oc.freq_hi_hz, max_capture) != 0) { hsp_free(r); return p; }
    p->rx = r; p->D = D;
    return p;
}

int hsp_rx_decim(const hsp *p) { return p ? p->D : 1; }

void hsp_free(hsp *p)
{
    if (!p) return;
    hsp_free(p->rx); hsd_free(&p->dec);
    free(p->mem); free(p->snr_db); free(p->tmp); free(p->fine); free(p->h_re); free(p->h_im); free(p->snr_lin); free(p->hist); free(p);
}

int  hsp_full_syms(const hsp *p) { return p ? p->nps : 0; }
int  hsp_n_data(const hsp *p) { return p ? p->oc.n_data_carriers : 0; }
long hsp_tx_len(const hsp *p) { return p ? ofdm_probe_build_samples(p->pr) : 0; }
long hsp_tx_build(hsp *p, double *out, long cap) { return p ? ofdm_probe_build(p->pr, out, cap) : -1; }

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

#define CLOCK_PPM_AGREE 10.0       /* ofdm_handshake.CLOCK_PPM_AGREE */

int hsp_clock_ppm(const hsp *p, const double *cap, long n, long start, int n_syms, double *ppm)
{
    int N = p->oc.n_fft, cp = p->oc.cp_len, lo = p->oc.bin_lo, nocc = p->oc.n_occupied, q = (n_syms - 2) / 4;
    long sym = (long)N + cp, base = start + sym, m_lo, m_hi, nm, m, j;
    int k, s, pr;
    double *w, *cs, *sn, *fr, *fi, d[2];
    if (q < 4 || base < 0 || base + 4L * q * sym > n) return 0;
    m_lo = (long)lo * sym / N;
    m_hi = ((long)(lo + nocc - 1) * sym + N - 1) / N;
    nm = m_hi - m_lo + 1;
    w = (double *)calloc((size_t)(6 * sym + 8 * nm), sizeof(double));
    if (!w) return 0;
    cs = w + 4 * sym; sn = cs + sym; fr = sn + sym; fi = fr + 4 * nm;
    for (j = 0; j < sym; j++) { cs[j] = cos(2.0 * 3.14159265358979323846 * (double)j / sym); sn[j] = sin(2.0 * 3.14159265358979323846 * (double)j / sym); }
    for (k = 0; k < 4; k++)                                              /* quarter k summed into one period */
        for (s = 0; s < q; s++) for (j = 0; j < sym; j++) w[k * sym + j] += cap[base + ((long)k * q + s) * sym + j];
    for (k = 0; k < 4; k++)
        for (m = 0; m < nm; m++) {
            double re = 0.0, im = 0.0;
            long mm = m_lo + m, t = 0;
            for (j = 0; j < sym; j++) { re += w[k * sym + j] * cs[t]; im -= w[k * sym + j] * sn[t]; t += mm; if (t >= sym) t %= sym; }
            fr[k * nm + m] = re; fi[k * nm + m] = im;
        }
    for (pr = 0; pr < 2; pr++) {
        int a = pr, b = pr + 2;
        double zr = 0.0, zi = 0.0, pxr = 0.0, pxi = 0.0;
        for (m = 0; m < nm; m++) {
            double ar = fr[a * nm + m], ai = fi[a * nm + m], br = fr[b * nm + m], bi = fi[b * nm + m];
            double xr = br * ar + bi * ai, xi = bi * ar - br * ai;     /* f[b] * conj(f[a]) */
            if (m) { zr += xr * pxr + xi * pxi; zi += xi * pxr - xr * pxi; }   /* x[m] * conj(x[m-1]) */
            pxr = xr; pxi = xi;
        }
        if (zr == 0.0 && zi == 0.0) { free(w); return 0; }
        d[pr] = -atan2(zi, zr) * sym / (2.0 * 3.14159265358979323846) / (2.0 * q * sym) * 1e6;
    }
    free(w);
    if (fabs(d[0] - d[1]) > CLOCK_PPM_AGREE) return 0;
    *ppm = floor(0.5 * (d[0] + d[1]) * 100.0 + 0.5) / 100.0;
    return 1;
}

long hsp_acq_step(const hsp *p) { return !p ? 1 : p->D > 1 ? hsp_acq_step(p->rx) * p->D : ofdm_probe_acq_step(p->pr); }

int hsp_rx(hsp *p, const double *cap, long n, int min_syms, hsp_result *r)
{
    return hsp_rx_at(p, cap, n, -1L, min_syms, r);
}

int hsp_rx_at(hsp *p, const double *cap, long n, long org, int min_syms, hsp_result *r)
{
    ofdm_probe_info inf;
    int nocc, nd, i, rc;
    long end, sym;
    double beta;
    if (!p || !cap || !r) return 0;
    if (n > p->max_cap) { cap += n - p->max_cap; if (org >= 0) org += n - p->max_cap; n = p->max_cap; }   /* the newest max_cap samples */
    if (p->D > 1) {
        const double *y;
        long k0, ny = hsd_run(&p->dec, cap, n, org, &y, &k0);
        rc = hsp_rx_at(p->rx, y, ny, org >= 0 ? k0 : -1L, min_syms, r);
        if (rc) r->start = (int)((k0 + r->start) * p->D - (org >= 0 ? org : 0));
        return rc;
    }
    memset(&inf, 0, sizeof inf);
    rc = ofdm_probe_estimate_at(p->pr, cap, (int)n, org, 0.25, p->h_re, p->h_im, p->snr_lin, p->snr_db, 0, &inf);
    if (rc != 0 || !inf.valid || inf.n_syms < min_syms) return 0;
    sym = p->oc.symbol_samples;
    end = inf.frame_start + (long)(inf.n_syms + 2) * sym;
    if (end > n) return 0;                                               /* still playing */
    nocc = p->oc.n_occupied;
    /* a beta over ISI_BETA_MAX is a tail longer than the estimator's window: it de-rates at the cap, never at 0 */
    beta = 0.0;
    if (inf.has_beta && p->c.isi_derate > 0)
        beta = p->c.isi_derate * (inf.isi_ratio < ISI_BETA_MAX ? inf.isi_ratio : ISI_BETA_MAX);
    nd = ofdm_allocate(p->snr_db, nocc, p->oc.pilot_spacing, p->c.margin_db, p->c.max_bits, beta,
                       p->fine, nocc + 1);
    if (nd <= 0) return 0;
    if (beta > 0) {                     /* an all-off table: the de-rating backs off until a carrier survives */
        static const double back[4] = {0.5, 0.25, 0.1, 0.0};
        int k, any = 0;
        for (k = 0; ; k++) {
            for (i = 0; i < nd && !any; i++) any = p->fine[i] > 0;
            if (any || k == 4) break;
            nd = ofdm_allocate(p->snr_db, nocc, p->oc.pilot_spacing, p->c.margin_db, p->c.max_bits, beta * back[k],
                               p->fine, nocc + 1);
        }
    }
    memset(r, 0, sizeof *r);
    hsw_bat_fit_wire(p->fine, nd, 0, r->bat);
    r->n_data = nd;
    r->n_bytes = hsw_bat_to_bytes(r->bat, nd, r->bytes, (int)sizeof r->bytes);
    for (i = 0; i < nd; i++) if (r->bat[i] > 0) r->n_active++;
    r->n_syms = inf.n_syms; r->n_meas = inf.n_meas_syms; r->start = inf.frame_start;
    r->coherence = inf.coherence;
    r->tail_s = (double)(n - end) / p->c.fs;
    r->has_beta = inf.has_beta; r->isi_ratio = inf.isi_ratio;
    r->has_ppm = hsp_clock_ppm(p, cap, n, inf.frame_start, inf.n_syms, &r->clock_ppm);
    memcpy(p->tmp, p->snr_db, sizeof(double) * (size_t)nocc);
    qsort(p->tmp, (size_t)nocc, sizeof(double), cmp_d);
    r->snr_median_db = nocc % 2 ? p->tmp[nocc / 2] : 0.5 * (p->tmp[nocc / 2 - 1] + p->tmp[nocc / 2]);
    r->snr_max_db = p->tmp[nocc - 1];
    return 1;
}

/* ---- the split probe: a probe in bursts shorter than the whole, joined at the receiver ---- */
int hsp_n_occupied(const hsp *p) { return !p ? 0 : p->D > 1 ? hsp_n_occupied(p->rx) : p->oc.n_occupied; }

const double *hsp_last_snr_db(const hsp *p) { return !p ? 0 : p->D > 1 ? hsp_last_snr_db(p->rx) : p->snr_db; }

int hsp_alloc(hsp *p, const double *snr_db, hsp_result *r)
{
    int nocc, nd, i;
    if (!p || !snr_db || !r) return 0;
    if (p->D > 1) return hsp_alloc(p->rx, snr_db, r);
    nocc = p->oc.n_occupied;
    nd = ofdm_allocate(snr_db, nocc, p->oc.pilot_spacing, p->c.margin_db, p->c.max_bits, 0.0, p->fine, nocc + 1);
    if (nd <= 0) return 0;
    hsw_bat_fit_wire(p->fine, nd, 0, r->bat);
    r->n_data = nd; r->n_active = 0;
    r->n_bytes = hsw_bat_to_bytes(r->bat, nd, r->bytes, (int)sizeof r->bytes);
    for (i = 0; i < nd; i++) if (r->bat[i] > 0) r->n_active++;
    memcpy(p->tmp, snr_db, sizeof(double) * (size_t)nocc);
    qsort(p->tmp, (size_t)nocc, sizeof(double), cmp_d);
    r->snr_median_db = nocc % 2 ? p->tmp[nocc / 2] : 0.5 * (p->tmp[nocc / 2 - 1] + p->tmp[nocc / 2]);
    r->snr_max_db = p->tmp[nocc - 1];
    r->has_beta = 0; r->isi_ratio = 0.0;
    return 1;
}

