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
};

void hsp_defaults(hsp_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = 48000; c->n_fft = 1024; c->cp_ratio = 0.25; c->f_lo = 400.0; c->f_hi = 4000.0;
    c->pilot_spacing = 8; c->probe_s = 5.0; c->meas_syms = 32; c->margin_db = 9.0; c->max_bits = 2;
    c->isi_derate = 0.0;
}

hsp *hsp_new(const hsp_cfg *c, long max_capture, char *err, int errlen)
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
    p->nps = nps; p->nms = nms;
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
    if (p->oc.n_data_carriers > HSW_MAX_CARRIERS) {
        if (err) sprintf(err, "%d data carriers > %d", p->oc.n_data_carriers, HSW_MAX_CARRIERS);
        hsp_free(p);
        return 0;
    }
    return p;
}

void hsp_free(hsp *p)
{
    if (!p) return;
    free(p->mem); free(p->snr_db); free(p->tmp); free(p->fine); free(p->h_re); free(p->h_im); free(p->snr_lin); free(p);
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

int hsp_rx(hsp *p, const double *cap, long n, int min_syms, hsp_result *r)
{
    ofdm_probe_info inf;
    int nocc, nd, i, rc;
    long end, sym;
    double beta;
    if (!p || !cap || !r) return 0;
    if (n > p->max_cap) { cap += n - p->max_cap; n = p->max_cap; }      /* the newest max_cap samples */
    memset(&inf, 0, sizeof inf);
    rc = ofdm_probe_estimate(p->pr, cap, (int)n, 0.25, p->h_re, p->h_im, p->snr_lin, p->snr_db, 0, &inf);
    if (rc != 0 || !inf.valid || inf.n_syms < min_syms) return 0;
    sym = p->oc.symbol_samples;
    end = inf.frame_start + (long)(inf.n_syms + 2) * sym;
    if (end > n) return 0;                                               /* still playing */
    nocc = p->oc.n_occupied;
    beta = (inf.has_beta && inf.isi_ratio <= ISI_BETA_MAX && p->c.isi_derate > 0) ? p->c.isi_derate * inf.isi_ratio : 0.0;
    nd = ofdm_allocate(p->snr_db, nocc, p->oc.pilot_spacing, p->c.margin_db, p->c.max_bits, beta,
                       p->fine, nocc + 1);
    if (nd <= 0) return 0;
    memset(r, 0, sizeof *r);
    hsw_bat_fit_wire(p->fine, nd, 0, r->bat);
    r->n_data = nd;
    r->n_bytes = hsw_bat_to_bytes(r->bat, nd, r->bytes, (int)sizeof r->bytes);
    for (i = 0; i < nd; i++) if (r->bat[i] > 0) r->n_active++;
    r->n_syms = inf.n_syms; r->n_meas = inf.n_meas_syms; r->start = inf.frame_start;
    r->coherence = inf.coherence;
    r->tail_s = (double)(n - end) / p->c.fs;
    r->has_beta = inf.has_beta; r->isi_ratio = inf.isi_ratio;
    memcpy(p->tmp, p->snr_db, sizeof(double) * (size_t)nocc);
    qsort(p->tmp, (size_t)nocc, sizeof(double), cmp_d);
    r->snr_median_db = nocc % 2 ? p->tmp[nocc / 2] : 0.5 * (p->tmp[nocc / 2 - 1] + p->tmp[nocc / 2]);
    r->snr_max_db = p->tmp[nocc - 1];
    return 1;
}
