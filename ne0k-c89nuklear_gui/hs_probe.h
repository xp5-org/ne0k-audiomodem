/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_probe.h -- the Qt handshake's channel probe at one sample rate, C89.
 *
 * Geometry is ofdm_handshake.hs_cfg: HS_BAND overridden by the OFDM page (modemgui apply_phy) and the band, with
 * build_config's probe sizing (n_probe_syms from probe_duration_s, the measurement block taken out of it, the
 * ISI floor of 64 periodic symbols).  TX = ChannelProbe.build (ofdm_probe_build).  RX = try_decode_probe at one
 * rate: ofdm_probe_estimate at threshold 0.25, at least min_syms periodic symbols, the symbol run must end
 * before the capture does (a probe still playing is not measured), then Modem.allocate (margin, max bits,
 * isi_derate * beta) -> bat_fit_wire -> bat_to_bytes.  A table the de-rating leaves all-off is allocated again at
 * 0.5, 0.25, 0.1 and 0 times beta until a carrier survives, as Modem.allocate does.
 * c89 rule, not yet in Python: a beta over 0.5 is a reverb tail longer than the estimator's window and de-rates at
 * 0.5; Python ignores it.  hs_probe_isi.py measured it: more frames decoded, net throughput up 3% at derate 1.
 *
 * The receive side runs at fs / D with n_fft / D through hs_dec.h, D from hsd_pick, as hs_msg.h does; the start is
 * reported in full-rate samples.
 * NOT ported: the 44.1 kHz trial; c89 runs 48 kHz only.
 */
#ifndef NE0K_HS_PROBE_H
#define NE0K_HS_PROBE_H
#include "hs_wire.h"

typedef struct {
    int    fs, n_fft, pilot_spacing, max_bits, meas_syms;
    double cp_ratio, f_lo, f_hi, probe_s, margin_db, isi_derate;
} hsp_cfg;

typedef struct {
    int    n_syms, n_meas, start, n_active, n_data, has_beta, has_ppm;
    double coherence, tail_s, snr_median_db, snr_max_db, isi_ratio;
    double clock_ppm;                          /* the sender's sample clock against ours, valid when has_ppm  */
    int    bat[HSW_MAX_CARRIERS];              /* the wire table (after bat_fit_wire), n_data entries        */
    unsigned char bytes[HSW_MAX_BYTES];        /* bat_to_bytes of it                                           */
    int    n_bytes;
} hsp_result;

typedef struct hsp hsp;

void hsp_defaults(hsp_cfg *c);                /* HS_BAND at 48 kHz: 1024 / 0.25, 400-4000, pilot 8, 5 s, 32, 9 dB, 2 */
hsp *hsp_new(const hsp_cfg *c, long max_capture, char *err, int errlen);   /* hsp_new_dec at HSD_MAX_D */
/* dmax caps the receive decimation; 1 receives at fs */
hsp *hsp_new_dec(const hsp_cfg *c, long max_capture, int dmax, char *err, int errlen);
int  hsp_rx_decim(const hsp *p);      /* the D the receiver runs at */
void hsp_free(hsp *p);
/* ofdm.snr_estimator for every probe made after it: 0 mean, the default, 1 percentile, ofdm_probe_set_history */
void hsp_set_snr_estimator(int percentile);
int  hsp_full_syms(const hsp *p);             /* periodic probe symbols (hs_cfg n_probe_syms)                  */
int  hsp_n_data(const hsp *p);
long hsp_tx_len(const hsp *p);
long hsp_tx_build(hsp *p, double *out, long cap);   /* unscaled, as Modem.build_probe                          */
/* 1 = a complete probe (r filled), 0 = none / incomplete / too short */
int  hsp_rx(hsp *p, const double *cap, long n, int min_syms, hsp_result *r);
/* hsp_rx on a capture that grows, org the stream index of cap[0]: the coarse scan of the audio an earlier hsp_rx_at
   on the same grid already searched is kept, through ofdm_probe_estimate_at.  org < 0 is hsp_rx. */
int  hsp_rx_at(hsp *p, const double *cap, long n, long org, int min_syms, hsp_result *r);
long hsp_acq_step(const hsp *p);                                   /* the coarse-scan grid, in samples */
/* try_decode_probe's clock_ppm, probe_clock_ppm: the delay between quarters of the periodic run on windows of one
   whole symbol, positive when the sender's symbols arrive longer than nominal.  1 = *ppm set, rounded to 0.01;
   0 = too short, or the two quarter pairs disagree by more than 10 ppm */
int  hsp_clock_ppm(const hsp *p, const double *cap, long n, long start, int n_syms, double *ppm);

/* The split probe, c89 only: a sender under a short TX burst limit plays the probe as several shorter probes, each its
   own burst; the receiver joins their per-carrier SNR, weighted by symbols, and allocates once.
   hsp_last_snr_db  the occupied carriers' SNR, dB, of the last hsp_rx that returned 1; hsp_n_occupied of them
   hsp_alloc        r's table, active count and SNR figures from snr_db, as hsp_rx allocates, no ISI de-rating.  1 ok */
int hsp_n_occupied(const hsp *p);
const double *hsp_last_snr_db(const hsp *p);
int hsp_alloc(hsp *p, const double *snr_db, hsp_result *r);
#endif
