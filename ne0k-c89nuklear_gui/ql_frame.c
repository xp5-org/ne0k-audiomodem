/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ql_frame.c -- see ql_frame.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ql_frame.h"
#include "hs_wire.h"
#include "ofdm_cfg.h"
#include "ofdm_mod.h"
#include "ofdm_dem.h"
#include "ofdm_sync.h"
#include "ofdm_frame.h"
#include "rs255.h"

#define PILOT_AMP 0.70710678118654752

struct qlf {
    qlf_cfg c, ct;                       /* receive / transmit geometry (the same band but in full duplex fdd)  */
    ofdm_cfg oc, ot;
    int n_data, n_data_tx, has_rx, tx_on, rx_on;
    int tx_bat[HSW_MAX_CARRIERS], rx_bat[HSW_MAX_CARRIERS];
    void *m_tx, *m_rxmod, *m_rs, *m_sync, *m_dem;
    ofdm_mod *tx, *rxmod;
    rs255 *rs;
    ofdm_sync *sync;
    ofdm_dem *dem;
    int r_depth, r_k, r_wire, r_body;
    int pilots[HSW_MAX_CARRIERS];
    double *ce_re, *ce_im;
    unsigned char *wire, *msg, *blk;
    int starts[QLF_MAX_STATS];
    double q_err[HSW_MAX_CARRIERS], q_ref[HSW_MAX_CARRIERS], q_snr[HSW_MAX_CARRIERS];
    unsigned char *big;                  /* qlf_set_big: the body of chunks over 256 B, the caller's buffer     */
    long big_cap;
    int big_used;                        /* the last decode wrote its body there                              */
};

static void seterr(char *err, int errlen, const char *s)
{
    if (err && errlen > 0) { strncpy(err, s, (size_t)errlen - 1); err[errlen - 1] = 0; }
}

static int count_on(const int *b, int n) { int i, k = 0; for (i = 0; i < n; i++) if (b[i] > 0) k++; return k; }
static int sum_bits(const int *b, int n) { int i, s = 0; for (i = 0; i < n; i++) s += b[i]; return s; }

qlf *qlf_new_bat(const qlf_cfg *tc, const int *tx_bat, const qlf_cfg *c, const int *rx_bat, char *err, int errlen)
{
    qlf *q;
    char e[160];
    size_t need;
    int rc;
    seterr(err, errlen, "");
    q = (qlf *)calloc(1, sizeof *q);
    if (!q) { seterr(err, errlen, "out of memory"); return 0; }
    q->c = *c; q->ct = *tc;
    /* hs_data_cfg: hs_cfg(fs, band, chunk_bytes=...) = build_config(**HS_BAND, page overrides, chunk) */
    rc = ofdm_cfg_build(&q->oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs,
                        16, c->chunk_bytes, 2, 2.0, 20.0, 32);
    if (rc != 0) { sprintf(e, "data geometry rejected (%d)", rc); goto fail; }
    rc = ofdm_cfg_build(&q->ot, tc->n_fft, tc->cp_ratio, tc->f_lo, tc->f_hi, tc->pilot_spacing, tc->fs,
                        16, tc->chunk_bytes, 2, 2.0, 20.0, 32);
    if (rc != 0) { sprintf(e, "data geometry rejected (%d)", rc); goto fail; }
    q->n_data = q->oc.n_data_carriers; q->n_data_tx = q->ot.n_data_carriers;
    if (q->n_data > HSW_MAX_CARRIERS || q->n_data_tx > HSW_MAX_CARRIERS) { strcpy(e, "too many data carriers"); goto fail; }
    memcpy(q->tx_bat, tx_bat, sizeof(int) * (size_t)q->n_data_tx);
    q->tx_on = count_on(q->tx_bat, q->n_data_tx);
    if (!q->tx_on) { strcpy(e, "my TX table is empty"); goto fail; }
    need = ofdm_mod_workspace(&q->ot, q->tx_bat);
    q->m_tx = need ? malloc(need) : 0;
    if (!q->m_tx || ofdm_mod_init(&q->tx, q->m_tx, need, &q->ot, q->tx_bat) != 0) { strcpy(e, "modulator init failed"); goto fail; }
    if (rx_bat) {
        int t, i, widths[8], n_w, tab_b[8], tab_n[8], n_pts = 0, n_bits = 0, r_ds, bps;
        double *pts_re = 0, *pts_im = 0;
        unsigned char *tab_bits = 0;
        memcpy(q->rx_bat, rx_bat, sizeof(int) * (size_t)q->n_data);
        q->rx_on = count_on(q->rx_bat, q->n_data);
        if (!q->rx_on) { strcpy(e, "peer TX table is empty"); goto fail; }
        bps = sum_bits(q->rx_bat, q->n_data);
        if (ofdm_interleave_geometry(&q->oc, bps, &q->r_depth, &q->r_k, &q->r_wire) != 0) { strcpy(e, "interleave geometry"); goto fail; }
        r_ds = ofdm_data_syms_per_pkt(&q->oc, bps);
        n_w = ofdm_bat_widths(q->rx_bat, q->n_data, widths, 8);
        t = 0;
        for (i = 0; i < n_w; i++) if (widths[i] > 0) widths[t++] = widths[i];
        n_w = t;
        for (i = 0; i < n_w; i++) { n_pts += 1 << widths[i]; n_bits += (1 << widths[i]) * widths[i]; }
        if (r_ds < 1 || n_w < 1 || n_pts > QLF_MAX_PTS || n_bits > QLF_MAX_PTBITS) { strcpy(e, "peer TX table unusable"); goto fail; }
        need = ofdm_mod_workspace(&q->oc, q->rx_bat);
        q->m_rxmod = need ? malloc(need) : 0;
        if (!q->m_rxmod || ofdm_mod_init(&q->rxmod, q->m_rxmod, need, &q->oc, q->rx_bat) != 0) { strcpy(e, "rx preamble init failed"); goto fail; }
        need = rs255_workspace(q->oc.ecc_bytes);
        q->m_rs = need ? malloc(need) : 0;
        if (!q->m_rs || rs255_init(&q->rs, q->m_rs, need, q->oc.ecc_bytes) != 0) { strcpy(e, "RS init failed"); goto fail; }
        need = ofdm_sync_workspace(&q->oc);
        q->m_sync = need ? malloc(need) : 0;
        if (!q->m_sync || ofdm_sync_init(&q->sync, q->m_sync, need, &q->oc, ofdm_mod_sc_preamble(q->rxmod)) != 0) {
            strcpy(e, "sync init failed"); goto fail;
        }
        q->ce_re = (double *)malloc(sizeof(double) * (size_t)q->oc.n_occupied);
        q->ce_im = (double *)calloc((size_t)q->oc.n_occupied, sizeof(double));
        q->wire = (unsigned char *)malloc((size_t)q->r_wire + 16);
        q->msg = (unsigned char *)malloc((size_t)(q->oc.seq_bytes + q->oc.chunk_bytes) + 16);
        q->blk = (unsigned char *)malloc((size_t)(q->r_k + q->oc.ecc_bytes) + 16);
        if (!q->ce_re || !q->ce_im || !q->wire || !q->msg || !q->blk) { strcpy(e, "out of memory"); goto fail; }
        ofdm_known_bpsk(q->ce_re, q->oc.n_occupied, OFDM_SEED_CE, OFDM_REF_SYM_BOOST / sqrt(2.0));
        for (i = 0; i < q->oc.n_pilots; i++) q->pilots[i] = i * q->oc.pilot_spacing;
        /* the dem copies the tables at init: these live only until it has */
        pts_re = (double *)malloc(sizeof(double) * (size_t)n_pts); pts_im = (double *)malloc(sizeof(double) * (size_t)n_pts);
        tab_bits = (unsigned char *)malloc((size_t)n_bits);
        if (!pts_re || !pts_im || !tab_bits
            || ofdm_mod_tables_flat(widths, n_w, tab_b, tab_n, pts_re, pts_im, tab_bits, n_pts, n_bits, &n_pts, &n_bits) != 0) {
            free(pts_re); free(pts_im); free(tab_bits); strcpy(e, "constellation tables"); goto fail;
        }
        need = ofdm_dem_workspace(q->oc.n_fft, q->oc.cp_len, q->oc.n_occupied, q->oc.n_pilots, q->n_data, r_ds,
                                  q->oc.sync_period, q->r_wire, n_pts, n_bits);
        q->m_dem = need ? malloc(need) : 0;
        if (!q->m_dem || ofdm_dem_init(&q->dem, q->m_dem, need, q->oc.n_fft, q->oc.cp_len, q->oc.bin_lo, q->oc.n_occupied,
                                       q->ce_re, q->ce_im, q->ce_re, q->ce_im, q->pilots, q->oc.n_pilots,
                                       PILOT_AMP, PILOT_AMP, q->rx_bat, q->n_data, r_ds, q->oc.sync_period, q->r_wire,
                                       OFDM_SEED_DATA, tab_b, tab_n, n_w, pts_re, pts_im, tab_bits) != 0) {
            free(pts_re); free(pts_im); free(tab_bits); strcpy(e, "demodulator init failed"); goto fail;
        }
        free(pts_re); free(pts_im); free(tab_bits);
        q->r_body = ofdm_mod_body_syms(q->rxmod);
        ofdm_dem_set_quality(q->dem, q->q_err, q->q_ref);
        q->has_rx = 1;
    }
    return q;
fail:
    seterr(err, errlen, e);
    qlf_free(q);
    return 0;
}

/* data_bat on both raw wire tables (one band both ways) */
qlf *qlf_new(const qlf_cfg *c, const unsigned char *tx_raw, int tx_len, const unsigned char *rx_raw, int rx_len,
             char *err, int errlen)
{
    return qlf_new_cb(c, c->chunk_bytes, c->chunk_bytes, tx_raw, tx_len, rx_raw, rx_len, err, errlen);
}

qlf *qlf_new_cb(const qlf_cfg *c, int tx_cb, int rx_cb, const unsigned char *tx_raw, int tx_len,
                const unsigned char *rx_raw, int rx_len, char *err, int errlen)
{
    static int tb[HSW_MAX_CARRIERS], rb[HSW_MAX_CARRIERS];
    ofdm_cfg oc;
    qlf_cfg tc, rc;
    int n;
    seterr(err, errlen, "");
    if (ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs, 16, c->chunk_bytes, 2, 2.0,
                       20.0, 32) != 0) { seterr(err, errlen, "data geometry rejected"); return 0; }
    n = oc.n_data_carriers;
    if (n > HSW_MAX_CARRIERS) { seterr(err, errlen, "too many data carriers"); return 0; }
    if (hsw_bytes_to_bat(tx_raw, tx_len, n, tb) < 0) { seterr(err, errlen, "my TX table does not fit the data carriers"); return 0; }
    if (rx_raw && hsw_bytes_to_bat(rx_raw, rx_len, n, rb) < 0) { seterr(err, errlen, "peer TX table does not fit the data carriers"); return 0; }
    tc = *c; tc.chunk_bytes = tx_cb; rc = *c; rc.chunk_bytes = rx_cb;
    return qlf_new_bat(&tc, tb, &rc, rx_raw ? rb : 0, err, errlen);
}

int qlf_bytes_for_ms(const qlf_cfg *c, int bits_per_sym, double frame_ms, int *n_syms)
{
    ofdm_cfg oc;
    int want, lo = QLF_MIN_CHUNK, hi = QLF_MAX_CHUNK, mid;
    if (n_syms) *n_syms = 0;
    if (!c || bits_per_sym < 1 || frame_ms <= 0.0
        || ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs, 16, QLF_MIN_CHUNK, 2,
                          2.0, 20.0, 32) != 0) return -1;
    want = (int)floor(frame_ms * 1e-3 * (double)c->fs / (double)oc.symbol_samples + 0.5);
    if (want < 1) want = 1;
    /* data symbols grow with the chunk, never shrink: the largest chunk that still fits is a bisection */
    if (ofdm_data_syms_per_pkt(&oc, bits_per_sym) > want) lo = hi = QLF_MIN_CHUNK;    /* the floor wins */
    while (lo < hi) {
        mid = lo + (hi - lo + 1) / 2;
        oc.chunk_bytes = mid;
        if (ofdm_data_syms_per_pkt(&oc, bits_per_sym) <= want) lo = mid; else hi = mid - 1;
    }
    oc.chunk_bytes = lo;
    if (n_syms) *n_syms = ofdm_data_syms_per_pkt(&oc, bits_per_sym);
    return lo;
}

double qlf_symbol_s(const qlf_cfg *c)
{
    ofdm_cfg oc;
    if (!c || ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs, 16, QLF_MIN_CHUNK, 2,
                             2.0, 20.0, 32) != 0) return 0.0;
    return (double)oc.symbol_samples / (double)c->fs;
}

int qlf_tx_chunk(const qlf *q) { return q ? q->ot.chunk_bytes : 0; }
int qlf_rx_chunk(const qlf *q) { return q ? q->oc.chunk_bytes : 0; }

int qlf_table_bits(const qlf_cfg *c, const unsigned char *raw, int len)
{
    static int b[HSW_MAX_CARRIERS];
    ofdm_cfg oc;
    if (ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs, 16, c->chunk_bytes, 2, 2.0,
                       20.0, 32) != 0) return -1;
    if (oc.n_data_carriers > HSW_MAX_CARRIERS || hsw_bytes_to_bat(raw, len, oc.n_data_carriers, b) < 0) return -1;
    return sum_bits(b, oc.n_data_carriers);
}

qlf *qlf_new_flat(const qlf_cfg *c, char *err, int errlen)
{
    static int b[HSW_MAX_CARRIERS];
    ofdm_cfg oc;
    int i;
    if (ofdm_cfg_build(&oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs, 16, c->chunk_bytes, 2, 2.0,
                       20.0, 32) != 0) { seterr(err, errlen, "data geometry rejected"); return 0; }
    if (oc.n_data_carriers > HSW_MAX_CARRIERS) { seterr(err, errlen, "too many data carriers"); return 0; }
    for (i = 0; i < oc.n_data_carriers; i++) b[i] = 1;
    return qlf_new_bat(c, b, c, b, err, errlen);
}

void qlf_free(qlf *q)
{
    if (!q) return;
    free(q->m_tx); free(q->m_rxmod); free(q->m_rs); free(q->m_sync); free(q->m_dem);
    free(q->ce_re); free(q->ce_im); free(q->wire); free(q->msg); free(q->blk);
    free(q);
}

int qlf_n_data(const qlf *q) { return q ? q->n_data : 0; }
int qlf_n_data_tx(const qlf *q) { return q ? q->n_data_tx : 0; }
int qlf_tx_carriers(const qlf *q) { return q ? q->tx_on : 0; }
int qlf_rx_carriers(const qlf *q) { return q ? q->rx_on : 0; }

unsigned qlf_crc16(const unsigned char *d, int n)
{
    unsigned crc = 0xFFFFu;
    int i, b;
    for (i = 0; i < n; i++) {
        crc ^= ((unsigned)d[i]) << 8;
        for (b = 0; b < 8; b++) crc = ((crc & 0x8000u) ? ((crc << 1) ^ 0x1021u) : (crc << 1)) & 0xFFFFu;
    }
    return crc;
}

int qlf_pack(int src, int dst, int seq, int ack, const unsigned char *data, int n, unsigned char *out)
{
    unsigned char tmp[4 + QLF_MAX_DATA];
    unsigned crc;
    int i;
    if (n < 0 || n > QLF_MAX_DATA || src < 0 || src > 15 || dst < 0 || dst > 15 || (n && !data) || !out) return -1;
    tmp[0] = (unsigned char)((src << 4) | dst); tmp[1] = (unsigned char)(seq & 0xFF);
    tmp[2] = (unsigned char)(ack & 0xFF); tmp[3] = (unsigned char)n;
    for (i = 0; i < n; i++) tmp[4 + i] = data[i];
    crc = qlf_crc16(tmp, 4 + n);
    for (i = 0; i < 4; i++) out[i] = tmp[i];
    out[4] = (unsigned char)(crc >> 8); out[5] = (unsigned char)(crc & 0xFF);
    for (i = 0; i < n; i++) out[QLF_HDR + i] = data[i];
    return QLF_HDR + n;
}

int qlf_unpack(const unsigned char *raw, int len, int *src, int *dst, int *seq, int *ack,
               const unsigned char **data, int *n)
{
    unsigned char tmp[4 + QLF_MAX_DATA];
    int k, i;
    if (!raw || len < QLF_HDR) return 0;
    k = raw[3];
    if (len < QLF_HDR + k) return 0;
    for (i = 0; i < 4; i++) tmp[i] = raw[i];
    for (i = 0; i < k; i++) tmp[4 + i] = raw[QLF_HDR + i];
    if (qlf_crc16(tmp, 4 + k) != (((unsigned)raw[4] << 8) | raw[5])) return 0;
    *src = raw[0] >> 4; *dst = raw[0] & 0xF; *seq = raw[1]; *ack = raw[2];
    *data = raw + QLF_HDR; *n = k;
    return 1;
}

/* v2, ofdm.frame_ms: [src<<4|dst][0x80|gen][seq][ack][len varint][crc16(head+data) u16 BE][data].  The varint is
   one byte under 128, else two: 0x80|len>>8, len&0xFF.  The 0x80 bit says v2; gen is the TX table generation */
int qlf_hdr2_len(int n) { return n < 128 ? QLF_HDR2 - 1 : QLF_HDR2; }

int qlf_pack2(int src, int dst, int gen, int seq, int ack, const unsigned char *data, int n, unsigned char *out)
{
    int h, i;
    unsigned crc;
    if (n < 0 || n > QLF_MAX_DATA2 || src < 0 || src > 15 || dst < 0 || dst > 15 || (n && !data) || !out) return -1;
    out[0] = (unsigned char)((src << 4) | dst); out[1] = (unsigned char)(0x80 | (gen & 0xF));
    out[2] = (unsigned char)(seq & 0xFF); out[3] = (unsigned char)(ack & 0xFF);
    if (n < 128) { out[4] = (unsigned char)n; h = 5; }
    else { out[4] = (unsigned char)(0x80 | (n >> 8)); out[5] = (unsigned char)(n & 0xFF); h = 6; }
    for (i = 0; i < n; i++) out[h + 2 + i] = data[i];
    /* the CRC runs over the head then the data, as v1's, with the data already in place after it */
    {
        unsigned c = 0xFFFFu;
        int b, k;
        for (k = 0; k < h + n; k++) {
            unsigned char v = k < h ? out[k] : out[h + 2 + (k - h)];
            c ^= ((unsigned)v) << 8;
            for (b = 0; b < 8; b++) c = ((c & 0x8000u) ? ((c << 1) ^ 0x1021u) : (c << 1)) & 0xFFFFu;
        }
        crc = c;
    }
    out[h] = (unsigned char)(crc >> 8); out[h + 1] = (unsigned char)(crc & 0xFF);
    return h + 2 + n;
}

int qlf_unpack2(const unsigned char *raw, long len, int *src, int *dst, int *gen, int *seq, int *ack,
                const unsigned char **data, int *n)
{
    int h, k, b;
    long i;
    unsigned c = 0xFFFFu;
    if (!raw || len < QLF_HDR2 - 1 || !(raw[1] & 0x80)) return 0;
    if (raw[4] & 0x80) { k = ((raw[4] & 0x7F) << 8) | raw[5]; h = 6; } else { k = raw[4]; h = 5; }
    if (k > QLF_MAX_DATA2 || len < h + 2 + k) return 0;
    for (i = 0; i < h + k; i++) {
        unsigned char v = i < h ? raw[i] : raw[h + 2 + (i - h)];
        c ^= ((unsigned)v) << 8;
        for (b = 0; b < 8; b++) c = ((c & 0x8000u) ? ((c << 1) ^ 0x1021u) : (c << 1)) & 0xFFFFu;
    }
    if (c != (((unsigned)raw[h] << 8) | raw[h + 1])) return 0;
    *src = raw[0] >> 4; *dst = raw[0] & 0xF; *gen = raw[1] & 0xF; *seq = raw[2]; *ack = raw[3];
    *data = raw + h + 2; *n = k;
    return 1;
}

void qlf_set_big(qlf *q, unsigned char *buf, long cap) { if (q) { q->big = buf; q->big_cap = buf ? cap : 0; } }
const unsigned char *qlf_rx_body(const qlf *q, const qlf_rx *r) { return q && q->big_used ? q->big : r->body; }

long qlf_tx_len(const qlf *q, int body_len)
{
    return q ? ofdm_mod_signal_samples(q->tx, body_len) : -1;
}

long qlf_tx(qlf *q, const unsigned char *body, int blen, double *out, long cap)
{
    if (!q) return -1;
    return ofdm_mod_encode(q->tx, body, blen, out, cap);
}

long qlf_tx_len_ex(const qlf *q, int body_len, int gap)
{
    return q ? ofdm_mod_signal_samples_ex(q->tx, body_len, gap) : -1;
}

long qlf_tx_ex(qlf *q, const unsigned char *body, int blen, unsigned long seq0, int gap, double *out, long cap)
{
    if (!q) return -1;
    return ofdm_mod_encode_ex(q->tx, body, blen, seq0, gap, out, cap);
}

long qlf_rx_frame_len(const qlf *q, int gap)          /* one chunk of the peer's, as its make_data_audio sizes it */
{
    return q && q->has_rx ? ofdm_mod_signal_samples_ex(q->rxmod, q->oc.chunk_bytes, gap) : -1;
}

long qlf_rx_frame_samples(const qlf *q) { return q && q->has_rx ? ofdm_mod_frame_samples(q->rxmod) : 0; }

/* ofdm_sync_find reports a start s with all its inputs once it holds s + 2 * SYM + cp_len: the metric's region runs one
   symbol past the rising edge and the refine reads one symbol past s + cp_len.  The edge may come cp_len early.  Three
   symbols cover both. */
long qlf_find_len(const qlf *q) { return q && q->has_rx ? 3L * q->oc.symbol_samples : 0; }

int qlf_find(qlf *q, const double *x, long n, long *starts, int max)
{
    int ns, i;
    if (!q || !q->has_rx || !x || n < 0 || !starts || max <= 0) return -1;
    if (n > 0x7FFFFFFFL) n = 0x7FFFFFFFL;
    ns = ofdm_sync_find(q->sync, x, (int)n, q->r_body, OFDM_SC_THRESHOLD, OFDM_SC_NCC_MIN, q->starts, QLF_MAX_STATS);
    if (ns < 0) return -1;
    if (ns > max) ns = max;
    for (i = 0; i < ns; i++) starts[i] = q->starts[i];
    return ns;
}

const int *qlf_rx_bat(const qlf *q) { return q ? q->rx_bat : 0; }
const int *qlf_tx_bat(const qlf *q) { return q ? q->tx_bat : 0; }

static int cmp_dbl(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y ? 1 : 0;
}

/* np.nanmedian of 10*log10(ref/err) over the live carriers of the peer table (the grader's "most like a frame") */
static double median_snr(qlf *q)
{
    int i, k = 0;
    for (i = 0; i < q->n_data; i++)
        if (q->rx_bat[i] > 0)
            q->q_snr[k++] = 10.0 * log10((q->q_ref[i] > 1e-20 ? q->q_ref[i] : 1e-20) / (q->q_err[i] > 1e-20 ? q->q_err[i] : 1e-20));
    if (!k) return -1e9;
    qsort(q->q_snr, (size_t)k, sizeof(double), cmp_dbl);
    return k % 2 ? q->q_snr[k / 2] : 0.5 * (q->q_snr[k / 2 - 1] + q->q_snr[k / 2]);
}

int qlf_decode(qlf *q, const double *x, long n, qlf_rx *r) { return qlf_decode_q(q, x, n, r, 0); }

int qlf_decode_q(qlf *q, const double *x, long n, qlf_rx *r, qlf_q *qq)
{
    int ns, s, i, rc, errata, seq, cb, maxseq = -1, ok;
    unsigned char seen[QLF_MAX_STATS];
    double evm_sum = 0.0, best_med = 0.0, head, cap;
    ofdm_dem_out di;
    if (!q || !q->has_rx || !x || n < 0 || !r) return -1;
    if (qq) { qq->n = q->n_data; qq->n_ok = qq->n_ok_kept = qq->have_fail = 0; qq->min_headroom = 100.0; }
    if (n > 0x7FFFFFFFL) n = 0x7FFFFFFFL;
    cb = q->oc.chunk_bytes;
    q->big_used = cb > 256 && q->big;
    r->n_stats = r->n_chunks = r->contiguous = r->body_len = 0;
    r->evm_pct = 0.0; r->first_start = r->last_start = -1;
    memset(seen, 0, sizeof seen);
    ns = ofdm_sync_find(q->sync, x, (int)n, q->r_body, OFDM_SC_THRESHOLD, OFDM_SC_NCC_MIN, q->starts, QLF_MAX_STATS);
    if (ns < 0) return -1;
    for (s = 0; s < ns; s++) {
        rc = ofdm_dem_frame(q->dem, x, (int)n, q->starts[s], q->wire, q->r_wire, &di);
        if (rc < 0) continue;
        rc = ofdm_frame_decode_il(q->rs, q->wire, q->r_wire, q->r_depth, q->r_k, q->oc.ecc_bytes,
                                  q->oc.seq_bytes + cb, q->msg, q->oc.seq_bytes + cb, q->blk, &errata);
        ok = rc >= q->oc.seq_bytes;
        if (qq && ok) {                                        /* frame_quality of a decoded frame */
            int slot;
            if (qq->n_ok_kept == QLFQ_KEEP) {                  /* keep the last QLFQ_KEEP: drop the oldest */
                for (slot = 1; slot < QLFQ_KEEP; slot++) {
                    memcpy(qq->ok_err[slot - 1], qq->ok_err[slot], sizeof(double) * (size_t)q->n_data);
                    memcpy(qq->ok_ref[slot - 1], qq->ok_ref[slot], sizeof(double) * (size_t)q->n_data);
                }
                qq->n_ok_kept--;
            }
            memcpy(qq->ok_err[qq->n_ok_kept], q->q_err, sizeof(double) * (size_t)q->n_data);
            memcpy(qq->ok_ref[qq->n_ok_kept], q->q_ref, sizeof(double) * (size_t)q->n_data);
            qq->n_ok_kept++; qq->n_ok++;
            cap = (double)(q->oc.ecc_bytes / 2);               /* _decode_frame's ecc_headroom_pct */
            head = cap > 0.0 ? (cap - errata) / cap * 100.0 : 0.0;
            if (head < 0.0) head = 0.0;
            head = floor(head * 10.0 + 0.5) / 10.0;            /* round(.., 1) */
            if (head < qq->min_headroom) qq->min_headroom = head;
            if (qq->n_ok <= QLF_MAX_STATS) qq->ok_head[qq->n_ok - 1] = head;
        } else if (qq && !ok) {                                /* a failed candidate: keep the most frame-like */
            double med = median_snr(q);
            if (!qq->have_fail || med > best_med) {
                best_med = med; qq->have_fail = 1;
                memcpy(qq->fail_err, q->q_err, sizeof(double) * (size_t)q->n_data);
                memcpy(qq->fail_ref, q->q_ref, sizeof(double) * (size_t)q->n_data);
            }
        }
        if (!ok) continue;
        seq = 0;
        for (i = 0; i < q->oc.seq_bytes; i++) seq = (seq << 8) | q->msg[i];
        r->n_stats++;
        evm_sum += di.evm * 100.0;
        if (r->first_start < 0) r->first_start = q->starts[s];
        r->last_start = q->starts[s];
        if (seq < QLF_MAX_STATS && cb <= 256) {      /* body holds 256 B chunks; a frame_ms stream reads qlf_decode_list */
            if (seen[seq]) continue;                           /* a duplicate: the first copy stays */
            seen[seq] = 1;
            memcpy(r->body + (size_t)seq * (size_t)cb, q->msg + q->oc.seq_bytes, (size_t)cb);
        } else if (seq < QLF_MAX_STATS && q->big_used && (long)(seq + 1) * cb <= q->big_cap) {   /* frame_ms chunks */
            if (seen[seq]) continue;
            seen[seq] = 1;
            memcpy(q->big + (size_t)seq * (size_t)cb, q->msg + q->oc.seq_bytes, (size_t)cb);
        }   /* else a number past what one capture can hold: _frame_from's 0..k-1 test fails on it either way */
        r->n_chunks++;
        if (seq > maxseq) maxseq = seq;
    }
    if (r->n_stats) r->evm_pct = evm_sum / r->n_stats;
    r->contiguous = r->n_chunks > 0 && maxseq == r->n_chunks - 1;
    if (r->contiguous) r->body_len = r->n_chunks * cb;
    return r->n_stats;
}

/* one candidate at start d: 1 decoded (seq, chunk, evm), 0 failed; fills qq like qlf_decode_q */
static int frame_at(qlf *q, const double *x, long n, int d, qlf_frm *f, qlf_q *qq, double *best_med)
{
    int rc, errata, i, ok, cb = q->oc.chunk_bytes;
    double head, cap;
    ofdm_dem_out di;
    rc = ofdm_dem_frame(q->dem, x, (int)n, d, q->wire, q->r_wire, &di);
    if (rc < 0) return 0;
    rc = ofdm_frame_decode_il(q->rs, q->wire, q->r_wire, q->r_depth, q->r_k, q->oc.ecc_bytes,
                              q->oc.seq_bytes + cb, q->msg, q->oc.seq_bytes + cb, q->blk, &errata);
    ok = rc >= q->oc.seq_bytes;
    if (qq && ok) {
        int slot;
        if (qq->n_ok_kept == QLFQ_KEEP) {
            for (slot = 1; slot < QLFQ_KEEP; slot++) {
                memcpy(qq->ok_err[slot - 1], qq->ok_err[slot], sizeof(double) * (size_t)q->n_data);
                memcpy(qq->ok_ref[slot - 1], qq->ok_ref[slot], sizeof(double) * (size_t)q->n_data);
            }
            qq->n_ok_kept--;
        }
        memcpy(qq->ok_err[qq->n_ok_kept], q->q_err, sizeof(double) * (size_t)q->n_data);
        memcpy(qq->ok_ref[qq->n_ok_kept], q->q_ref, sizeof(double) * (size_t)q->n_data);
        qq->n_ok_kept++; qq->n_ok++;
        cap = (double)(q->oc.ecc_bytes / 2);
        head = cap > 0.0 ? (cap - errata) / cap * 100.0 : 0.0;
        if (head < 0.0) head = 0.0;
        head = floor(head * 10.0 + 0.5) / 10.0;
        if (head < qq->min_headroom) qq->min_headroom = head;
        if (qq->n_ok <= QLF_MAX_STATS) qq->ok_head[qq->n_ok - 1] = head;
    } else if (qq && !ok) {
        double med = median_snr(q);
        if (!qq->have_fail || med > *best_med) {
            *best_med = med; qq->have_fail = 1;
            memcpy(qq->fail_err, q->q_err, sizeof(double) * (size_t)q->n_data);
            memcpy(qq->fail_ref, q->q_ref, sizeof(double) * (size_t)q->n_data);
        }
    }
    if (!ok) return 0;
    f->seq = 0;
    for (i = 0; i < q->oc.seq_bytes; i++) f->seq = (f->seq << 8) | q->msg[i];
    f->start = d; f->evm_pct = di.evm * 100.0; f->cb = cb;
    memcpy(f->chunk, q->msg + q->oc.seq_bytes, (size_t)(cb < 256 ? cb : 256));
    if (cb > 256 && f->big) memcpy(f->big, q->msg + q->oc.seq_bytes, (size_t)cb);
    return 1;
}

int qlf_decode_list(qlf *q, const double *x, long n, qlf_frm *out, int max, qlf_q *qq)
{
    int ns, s, k = 0;
    double best_med = 0.0;
    if (!q || !q->has_rx || !x || n < 0 || !out) return -1;
    if (qq) { qq->n = q->n_data; qq->n_ok = qq->n_ok_kept = qq->have_fail = 0; qq->min_headroom = 100.0; }
    if (n > 0x7FFFFFFFL) n = 0x7FFFFFFFL;
    ns = ofdm_sync_find(q->sync, x, (int)n, q->r_body, OFDM_SC_THRESHOLD, OFDM_SC_NCC_MIN, q->starts, QLF_MAX_STATS);
    if (ns < 0) return -1;
    for (s = 0; s < ns && k < max; s++) if (frame_at(q, x, n, q->starts[s], &out[k], qq, &best_med)) k++;
    return k;
}

int qlf_decode_at(qlf *q, const double *x, long n, int d, qlf_frm *f)
{
    int best = d;
    double score = 0.0, bm = 0.0;
    if (!q || !q->has_rx || !x || n <= 0 || !f) return -1;
    if (ofdm_sync_refine(q->sync, x, (int)n, d, &best, &score) < 0) best = d;     /* _sc_match */
    return frame_at(q, x, n, best, f, 0, &bm);
}
