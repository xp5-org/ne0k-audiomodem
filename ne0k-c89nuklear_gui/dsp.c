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
    free(e->mem); free(e->tx); free(e->ch); free(e->spec);
    e->mem = 0; e->tx = 0; e->ch = 0; e->dx = 0; e->spec = 0; e->spec_cap = 0; e->spec_cols = 0;
}

/* the spectrogram: a radix-2 FFT of spec_nfft points per column, the columns spread evenly over the samples; the rows
 * are the bins from 0 Hz to RK_SPEC_HZ, or to fs / 2.  The window, the bit-reversed order and the twiddles are tables
 * built when the size changes, so a column costs no libm call but its log10s.  The defaults, 160 columns of a
 * 512-point FFT, suit an i586; a faster machine can ask for up to RK_SPEC_COLS_MAX columns of RK_SPEC_NFFT_MAX points. */
static int sp_n;
static double *sp_re, *sp_im, *sp_win, *sp_twr, *sp_twi;
static int *sp_rev;

static int spec_tables(int n)
{
    int i, j, k;
    if (n == sp_n) return 0;
    free(sp_re); free(sp_im); free(sp_win); free(sp_twr); free(sp_twi); free(sp_rev);
    sp_n = 0;
    sp_re = (double *)malloc(sizeof(double) * (size_t)n); sp_im = (double *)malloc(sizeof(double) * (size_t)n);
    sp_win = (double *)malloc(sizeof(double) * (size_t)n);
    sp_twr = (double *)malloc(sizeof(double) * (size_t)(n / 2)); sp_twi = (double *)malloc(sizeof(double) * (size_t)(n / 2));
    sp_rev = (int *)malloc(sizeof(int) * (size_t)n);
    if (!sp_re || !sp_im || !sp_win || !sp_twr || !sp_twi || !sp_rev) {
        free(sp_re); free(sp_im); free(sp_win); free(sp_twr); free(sp_twi); free(sp_rev);
        sp_re = sp_im = sp_win = sp_twr = sp_twi = 0; sp_rev = 0;
        return -1;
    }
    for (i = 0; i < n; i++) sp_win[i] = 0.5 - 0.5 * cos(2.0 * PI * i / (n - 1));
    for (k = 0; k < n / 2; k++) { sp_twr[k] = cos(-2.0 * PI * k / n); sp_twi[k] = sin(-2.0 * PI * k / n); }
    for (i = 1, j = 0, sp_rev[0] = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        sp_rev[i] = j;
    }
    sp_n = n;
    return 0;
}

/* one column: the dB of the first rows bins of sp_n samples from xd, else xf */
static void spec_col(const double *xd, const float *xf, long avail, float *db_out, int rows)
{
    int i, k, m, n = sp_n, step;
    double tr, ti, mag, *re = sp_re, *im = sp_im;
    for (i = 0; i < n; i++) {                        /* windowed, straight into bit-reversed order */
        re[sp_rev[i]] = i < avail ? (xd ? xd[i] : (double)xf[i]) * sp_win[i] : 0.0;
        im[i] = 0.0;
    }
    for (m = 2, step = n / 2; m <= n; m <<= 1, step >>= 1) {
        int h2 = m / 2;
        for (i = 0; i < n; i += m) {
            for (k = 0; k < h2; k++) {
                double wr = sp_twr[k * step], wi = sp_twi[k * step];
                double *ar = re + i + k, *ai = im + i + k;
                tr = wr * ar[h2] - wi * ai[h2];
                ti = wr * ai[h2] + wi * ar[h2];
                ar[h2] = ar[0] - tr; ai[h2] = ai[0] - ti;
                ar[0] += tr; ai[0] += ti;
            }
        }
    }
    for (i = 0; i < rows; i++) {
        mag = re[i] * re[i] + im[i] * im[i] + 1e-12;
        db_out[i] = (float)(10.0 * log10(mag));
    }
}

/* room for need items of size sz at *p: 0 ok, -1 no memory (the old buffer stays) */
static int spec_grow(void **p, long *cap, long need, size_t sz)
{
    void *q;
    if (need <= *cap) return 0;
    q = realloc(*p, (size_t)need * sz);
    if (!q) return -1;
    *p = q; *cap = need;
    return 0;
}

/* the asked-for geometry and the tables and output it needs: 0 ok, -1 no memory (spec_cols stays 0) */
static int spec_setup(rk_engine *e, int *cols, int *n, int *rows)
{
    void *sp = e->spec;
    *cols = e->spec_want_cols >= 2 && e->spec_want_cols <= RK_SPEC_COLS_MAX ? e->spec_want_cols : RK_SPEC_COLS;
    *n = RK_SPEC_NFFT;
    if (e->spec_want_nfft >= 64 && e->spec_want_nfft <= RK_SPEC_NFFT_MAX && !(e->spec_want_nfft & (e->spec_want_nfft - 1)))
        *n = e->spec_want_nfft;
    *rows = e->fs > 0 ? (int)(RK_SPEC_HZ * *n / e->fs + 0.5) : *n / 2;
    if (*rows > *n / 2) *rows = *n / 2;
    if (*rows < 4) *rows = 4;
    if (spec_tables(*n) || spec_grow(&sp, &e->spec_cap, (long)*cols * *rows, 1)) return -1;
    e->spec = (unsigned char *)sp;
    e->spec_rows = *rows; e->spec_nfft = *n;
    e->spec_hz = e->fs > 0 ? (double)*rows * e->fs / *n : RK_SPEC_HZ;
    return 0;
}

/* the 8-bit plot from the columns' dB, col[c] the rows of column c: 60 dB under the loudest bin, at least 40 dB of range */
static void spec_norm(rk_engine *e, const float *const *col, int cols, int rows)
{
    int c, i;
    double v, maxdb = -200.0, mindb = 200.0;
    for (c = 0; c < cols; c++)
        for (i = 0; i < rows; i++) {
            if (col[c][i] > maxdb) maxdb = col[c][i];
            if (col[c][i] < mindb) mindb = col[c][i];
        }
    if (maxdb - mindb < 40.0) mindb = maxdb - 40.0;
    for (c = 0; c < cols; c++)
        for (i = 0; i < rows; i++) {
            v = (col[c][i] - (maxdb - 60.0)) / 60.0;
            if (v < 0.0) v = 0.0;
            if (v > 1.0) v = 1.0;
            e->spec[(long)c * rows + i] = (unsigned char)(v * 255.0);
        }
    e->spec_cols = cols;
}

static void spec_core(rk_engine *e, const double *xd, const float *xf, long nx)
{
    static float *db;
    static long db_cap;
    static const float *col[RK_SPEC_COLS_MAX];
    void *dp = db;
    int c, n, cols, rows;
    long hop;
    e->spec_cols = 0;
    e->spec_n = nx;
    if (spec_setup(e, &cols, &n, &rows) || nx < n) return;
    if (spec_grow(&dp, &db_cap, (long)cols * rows, sizeof(float))) return;
    db = (float *)dp;
    hop = (nx - n) / (cols - 1);
    if (hop < 1) hop = 1;
    e->spec_hop = hop;
    for (c = 0; c < cols; c++) {
        long s0 = (long)c * hop;
        col[c] = db + (long)c * rows;
        spec_col(xd ? xd + s0 : 0, xd ? 0 : xf + s0, nx - s0, db + (long)c * rows, rows);
    }
    spec_norm(e, col, cols, rows);
}

/* rk_spectrogram_at: the columns sit on a grid of absolute stream indices, multiples of hop, so a column computed once
 * is kept until it leaves the span; only the columns new since the last call are fetched and transformed.  A new hop,
 * a new geometry or a stream that went back, a reopened device, starts the grid over. */
void rk_spectrogram_at(rk_engine *e, long end, long span, long (*get)(long start, long n, float *out))
{
    static float *ring, *buf;
    static long *key, ring_cap, buf_cap, key_cap, last_end = -1, last_hop = -1;
    static int last_cols, last_rows, last_n;
    static const float *col[RK_SPEC_COLS_MAX];
    void *rp = ring, *bp = buf, *kp = key;
    long first, g, s0, hop;
    int c, n, cols, rows, slot;
    e->spec_cols = 0;
    e->spec_n = span;
    if (spec_setup(e, &cols, &n, &rows) || span < n) return;
    if (spec_grow(&rp, &ring_cap, (long)cols * rows, sizeof(float)) || spec_grow(&bp, &buf_cap, n, sizeof(float))
        || spec_grow(&kp, &key_cap, cols, sizeof(long))) return;
    ring = (float *)rp; buf = (float *)bp; key = (long *)kp;
    hop = (span - n) / (cols - 1);
    if (hop < 1) hop = 1;
    if (hop != last_hop || end < last_end || cols != last_cols || rows != last_rows || n != last_n) {
        for (c = 0; c < cols; c++) key[c] = -1;
        last_hop = hop; last_cols = cols; last_rows = rows; last_n = n;
    }
    last_end = end;
    first = (end - n) / hop - (cols - 1);            /* grid index of the oldest column */
    e->spec_n = (long)n + (long)(cols - 1) * hop;
    e->spec_hop = hop;
    for (c = 0; c < cols; c++) {
        g = first + c;
        slot = (int)(((g % cols) + cols) % cols);
        if (key[slot] != g) {
            s0 = g * hop;
            if (s0 < 0 || get(s0, n, buf) <= 0) memset(buf, 0, sizeof(float) * (size_t)n);
            spec_col(0, buf, n, ring + (long)slot * rows, rows);
            key[slot] = g;
        }
        col[c] = ring + (long)slot * rows;
    }
    spec_norm(e, col, cols, rows);
}

void rk_spectrogram(rk_engine *e) { spec_core(e, e->ch, 0, e->n_ch); }

void rk_spectrogram_f(rk_engine *e, const float *x, long n) { spec_core(e, 0, x, n); }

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
