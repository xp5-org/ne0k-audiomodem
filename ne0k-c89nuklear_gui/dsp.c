/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dsp.c -- loopback modem engine over the C89 cores.  See dsp.h. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "dsp.h"
#include "css_enc.h"

#define PI 3.14159265358979323846

static double rk_uniform(rk_engine *e)
{
    e->rng = e->rng * 1103515245UL + 12345UL;
    return (double)((e->rng >> 8) & 0xFFFFFFUL) / 16777216.0;
}

static double rk_gauss(rk_engine *e)
{
    double u1 = rk_uniform(e), u2 = rk_uniform(e);
    if (u1 < 1e-12) u1 = 1e-12;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

void rk_defaults(rk_params *p)
{
    p->n_fft = 1024; p->cp_ratio = 0.25; p->freq_lo = 200.0; p->freq_hi = 2700.0;
    p->pilot_spacing = 6; p->chunk_bytes = 32; p->bits_per_bin = 2;
}

int rk_open(rk_engine *e, int fs)
{
    rk_params p;
    rk_defaults(&p);
    return rk_open_p(e, fs, &p);
}

int rk_open_p(rk_engine *e, int fs, const rk_params *p)
{
    int i, rc;
    size_t need;

    memset(e, 0, sizeof(*e));
    e->fs = fs;
    e->par = *p;
    e->snr_db = 25.0;
    e->rng = 12345UL;
    e->bits_per_bin = p->bits_per_bin;             /* same bits on every data carrier */
    /* 200..2700 Hz: the ham/G.711 band every real-audio test in this project uses */
    rc = ofdm_cfg_build(&e->cfg, p->n_fft, p->cp_ratio, p->freq_lo, p->freq_hi,
                        p->pilot_spacing, fs, 16, p->chunk_bytes, 1, 1.0, 20.0, 32);
    if (rc != 0) return -1;
    e->n_bins = e->cfg.n_data_carriers;
    if (e->n_bins <= 0 || e->n_bins > RK_MAX_BINS) return -2;
    for (i = 0; i < e->n_bins; i++) e->bat[i] = e->bits_per_bin;
    e->prm.tx_cfg = e->cfg;                      /* same band both ways: half duplex */
    e->prm.rx_cfg = e->cfg;
    e->prm.tx_bat = e->bat;
    e->prm.rx_bat = e->bat;
    need = ofdm_dx_workspace(&e->prm);
    if (need == 0) return -3;
    e->mem = malloc(need);
    e->tx = (double *)malloc(sizeof(double) * RK_MAX_SAMPLES);
    e->ch = (double *)malloc(sizeof(double) * RK_MAX_SAMPLES);
    if (!e->mem || !e->tx || !e->ch) return -4;
    if (ofdm_dx_init(&e->dx, e->mem, need, &e->prm) != 0) return -5;
    e->cap_bytes = ofdm_dx_capacity(e->dx, 8);
    if (e->cap_bytes > RK_MAX_MSG) e->cap_bytes = RK_MAX_MSG;
    return 0;
}

void rk_close(rk_engine *e)
{
    free(e->mem); free(e->tx); free(e->ch);
    e->mem = 0; e->tx = 0; e->ch = 0; e->dx = 0;
}

void rk_spectrogram(rk_engine *e)
{
    /* nfft 512 radix-2 FFT per column; rows are 0..6 kHz */
    static double re[512], im[512], win[512];
    static int init = 0;
    int c, i, j, k, m, n = 512, hop;
    double ang, wr, wi, tr, ti, mag, db, v, maxdb, mindb;
    double col_db[RK_SPEC_COLS][RK_SPEC_ROWS];

    if (!init) {
        for (i = 0; i < n; i++) win[i] = 0.5 - 0.5 * cos(2.0 * PI * i / (n - 1));
        init = 1;
    }
    e->spec_cols = 0;
    if (e->n_ch < n) return;
    e->spec_cols = RK_SPEC_COLS;
    hop = (int)((e->n_ch - n) / (RK_SPEC_COLS - 1));
    if (hop < 1) hop = 1;
    maxdb = -200.0; mindb = 200.0;
    for (c = 0; c < RK_SPEC_COLS; c++) {
        long s0 = (long)c * hop;
        for (i = 0; i < n; i++) {
            re[i] = (s0 + i < e->n_ch) ? e->ch[s0 + i] * win[i] : 0.0;
            im[i] = 0.0;
        }
        for (i = 1, j = 0; i < n; i++) {             /* bit reversal */
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) { tr = re[i]; re[i] = re[j]; re[j] = tr;
                         ti = im[i]; im[i] = im[j]; im[j] = ti; }
        }
        for (m = 2; m <= n; m <<= 1) {
            ang = -2.0 * PI / m;
            for (i = 0; i < n; i += m) {
                for (k = 0; k < m / 2; k++) {
                    wr = cos(ang * k); wi = sin(ang * k);
                    tr = wr * re[i + k + m / 2] - wi * im[i + k + m / 2];
                    ti = wr * im[i + k + m / 2] + wi * re[i + k + m / 2];
                    re[i + k + m / 2] = re[i + k] - tr;
                    im[i + k + m / 2] = im[i + k] - ti;
                    re[i + k] += tr; im[i + k] += ti;
                }
            }
        }
        for (i = 0; i < RK_SPEC_ROWS; i++) {
            mag = re[i] * re[i] + im[i] * im[i] + 1e-12;
            db = 10.0 * log10(mag);
            col_db[c][i] = db;
            if (db > maxdb) maxdb = db;
            if (db < mindb) mindb = db;
        }
    }
    if (maxdb - mindb < 40.0) mindb = maxdb - 40.0;
    for (c = 0; c < RK_SPEC_COLS; c++)
        for (i = 0; i < RK_SPEC_ROWS; i++) {
            v = (col_db[c][i] - (maxdb - 60.0)) / 60.0;
            if (v < 0.0) v = 0.0;
            if (v > 1.0) v = 1.0;
            e->spec[c][i] = (unsigned char)(v * 255.0);
        }
}

static void rk_stats(rk_engine *e)
{
    long i;
    double pk = 0.0, a;
    e->clips = 0;
    for (i = 0; i < e->n_ch; i++) {
        a = fabs(e->ch[i]);
        if (a > pk) pk = a;
        if (a >= 0.999) e->clips++;
    }
    e->peak_db = pk > 1e-9 ? 20.0 * log10(pk) : -120.0;
}

int rk_ofdm_transfer(rk_engine *e, const char *msg)
{
    int n = (int)strlen(msg), lead, trail, rc;
    long i, nt, base;
    double pk = 0.0, rms = 0.0, sigma, scale, a;
    unsigned char data[RK_MAX_MSG + 8];

    if (n > e->cap_bytes) n = e->cap_bytes;
    if (n <= 0) return -1;
    memcpy(data, msg, (size_t)n);
    nt = ofdm_dx_tx_samples(e->dx, n);
    if (nt <= 0 || nt + 20000 > RK_MAX_SAMPLES) return -2;
    nt = ofdm_dx_tx_frame(e->dx, (int)(e->seq & 255u), 0, data, n, e->tx, RK_MAX_SAMPLES);
    if (nt <= 0) return -3;
    e->seq++;
    e->n_tx = nt;
    e->tx_msgs++;
    /* level: peak 0.5 FS (the cores give the raw, un-normalised signal) */
    for (i = 0; i < nt; i++) { a = fabs(e->tx[i]); if (a > pk) pk = a; }
    scale = pk > 1e-12 ? 0.5 / pk : 1.0;
    for (i = 0; i < nt; i++) { e->tx[i] *= scale; rms += e->tx[i] * e->tx[i]; }
    rms = sqrt(rms / (double)nt);
    sigma = rms / pow(10.0, e->snr_db / 20.0);

    lead = e->fs / 10; trail = e->fs / 10;
    base = lead;
    e->n_ch = lead + nt + trail;
    if (e->n_ch > RK_MAX_SAMPLES) return -4;
    for (i = 0; i < e->n_ch; i++) e->ch[i] = sigma * rk_gauss(e);
    for (i = 0; i < nt; i++) e->ch[base + i] += e->tx[i];
    rk_stats(e);
    e->air_s = (double)nt / (double)e->fs;

    memset(&e->info, 0, sizeof(e->info));
    rc = ofdm_dx_rx_frame(e->dx, e->ch, (int)e->n_ch, e->rx_msg, &e->info);
    e->rx_ok = (rc == 1);
    e->rx_len = e->rx_ok ? e->info.len : 0;
    if (e->rx_ok) {
        e->rx_msg[e->rx_len] = 0;
        e->rx_msgs++;
        e->net_bps = (double)e->rx_len * 8.0 / e->air_s;
    } else {
        e->retries++;
        e->net_bps = 0.0;
    }
    rk_spectrogram(e);
    return e->rx_ok;
}

long rk_css_burst(rk_engine *e)
{
    /* one 0.25 s up-chirp and one down-chirp over the ham band, as the CSS modem's symbols */
    int n = e->fs / 4;
    float *tmp;
    long i;

    tmp = (float *)malloc(sizeof(float) * (size_t)n);
    if (!tmp) return -1;
    if (css_enc_chirp(tmp, n, 400.0, 2700.0, 0.25) != 0) { free(tmp); return -2; }
    e->n_tx = 2L * n + e->fs / 5;
    if (e->n_tx > RK_MAX_SAMPLES) { free(tmp); return -3; }
    memset(e->tx, 0, sizeof(double) * (size_t)e->n_tx);
    for (i = 0; i < n; i++) e->tx[i + e->fs / 10] = 0.5 * tmp[i];
    if (css_enc_chirp(tmp, n, 2700.0, 400.0, 0.25) != 0) { free(tmp); return -2; }
    for (i = 0; i < n; i++) e->tx[n + i + e->fs / 10] = 0.5 * tmp[i];
    free(tmp);
    e->n_ch = e->n_tx;
    for (i = 0; i < e->n_ch; i++) e->ch[i] = e->tx[i];
    rk_stats(e);
    e->air_s = (double)e->n_tx / (double)e->fs;
    e->tx_msgs++;
    rk_spectrogram(e);
    return e->n_tx;
}

int rk_reopen(rk_engine *e, const rk_params *p)
{
    rk_params old = e->par;
    int fs = e->fs, rc, tm = e->tx_msgs, rm = e->rx_msgs, rt = e->retries;
    double snr = e->snr_db;
    unsigned seq = e->seq;

    rk_close(e);                                    /* the cores keep pointers into e: reopen in place */
    rc = rk_open_p(e, fs, p);
    if (rc != 0) { rk_close(e); rk_open_p(e, fs, &old); }
    e->snr_db = snr; e->seq = seq; e->tx_msgs = tm; e->rx_msgs = rm; e->retries = rt;
    return rc;
}
