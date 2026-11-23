/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_probe.h -- the Qt handshake's channel probe at one sample rate, C89.
 *
 * Geometry is ofdm_handshake.hs_cfg: HS_BAND overridden by the OFDM page (modemgui apply_phy) and the band, with
 * build_config's probe sizing (n_probe_syms from probe_duration_s, the measurement block taken out of it, the
 * ISI floor of 64 periodic symbols).  TX = ChannelProbe.build (ofdm_probe_build).  RX = try_decode_probe at one
 * rate: ofdm_probe_estimate at threshold 0.25, at least min_syms periodic symbols, the symbol run must end
 * before the capture does (a probe still playing is not measured), then Modem.allocate (margin, max bits,
 * isi_derate * beta when beta <= 0.5) -> bat_fit_wire -> bat_to_bytes.
 *
 * NOT ported: Modem.allocate's isi_derate back-off when the de-rated table comes out all-off (isi_derate is 0
 * by default, so the path is never taken there); the 44.1 kHz trial (c89 runs 48 kHz only).
 */
#ifndef NE0K_HS_PROBE_H
#define NE0K_HS_PROBE_H
#include "hs_wire.h"

typedef struct {
    int    fs, n_fft, pilot_spacing, max_bits, meas_syms;
    double cp_ratio, f_lo, f_hi, probe_s, margin_db, isi_derate;
} hsp_cfg;

typedef struct {
    int    n_syms, n_meas, start, n_active, n_data, has_beta;
    double coherence, tail_s, snr_median_db, snr_max_db, isi_ratio;
    int    bat[HSW_MAX_CARRIERS];              /* the wire table (after bat_fit_wire), n_data entries        */
    unsigned char bytes[HSW_MAX_BYTES];        /* bat_to_bytes of it                                           */
    int    n_bytes;
} hsp_result;

typedef struct hsp hsp;

void hsp_defaults(hsp_cfg *c);                /* HS_BAND at 48 kHz: 1024 / 0.25, 400-4000, pilot 8, 5 s, 32, 9 dB, 2 */
hsp *hsp_new(const hsp_cfg *c, long max_capture, char *err, int errlen);
void hsp_free(hsp *p);
int  hsp_full_syms(const hsp *p);             /* periodic probe symbols (hs_cfg n_probe_syms)                  */
int  hsp_n_data(const hsp *p);
long hsp_tx_len(const hsp *p);
long hsp_tx_build(hsp *p, double *out, long cap);   /* unscaled, as Modem.build_probe                          */
/* 1 = a complete probe (r filled), 0 = none / incomplete / too short */
int  hsp_rx(hsp *p, const double *cap, long n, int min_syms, hsp_result *r);

#endif
