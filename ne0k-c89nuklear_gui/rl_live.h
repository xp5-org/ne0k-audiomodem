/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* rl_live.h -- RobustLink (repetition BPSK + MRC) on a live stream, C89.
 *
 * TX: RobustLink.encode in ofdm_modem.py, sample for sample: [n_lead plain `known` symbols |
 * 8 Barker-keyed preamble symbols | payload symbols, a plain re-sync symbol every 24], each
 * symbol the PN carrier pattern times a per-symbol, per-group sign, overlap-added with the
 * W-OFDM taper.  The bits come from ofdm_rl_frame_bits ([len u16][RS(payload)], conv-coded and
 * interleaved for fec=cc).
 *
 * RX: no level gate.  The frame is meant to be heard 20+ dB under the room, so the receiver is a
 * continuous sign-matched acquisition scan (ofdm_acq, acq="wide": every occupied carrier, gate
 * 0.18) over the stream as it arrives, hop by hop.  Hit clusters (closer than 2 symbols) become
 * candidates; each gets the fine search (ofdm_rl_q_coherence over +-step) and is walked with
 * ofdm_rl_walk once the stream reaches its header, then again once it reaches the frame end the
 * header announces.  A decoded frame suppresses every candidate inside its own span (payload sign
 * collisions).  The receiver holds one ring of the stream long enough for the longest frame.
 *
 * Both ends must agree on n_fft, cp_ratio, band, groups, fec and ecc (no negotiation: it is the
 * one-way mode).  track / mrc / gate are receiver-only.
 */
#ifndef NE0K_RL_LIVE_H
#define NE0K_RL_LIVE_H
#include <stddef.h>

#define RLL_MAX_PAYLOAD 256

typedef struct {
    int    fs, n_fft;
    double cp_ratio, f_lo, f_hi;
    int    groups;          /* payload bits per symbol (carrier groups, interleaved)      */
    int    fec;             /* OFDM_RL_FEC_RS / OFDM_RL_FEC_CC                              */
    int    track;           /* OFDM_RL_TRACK_*                                               */
    int    mrc;             /* OFDM_RL_MRC_*                                                 */
    int    ecc;             /* RS parity bytes                                               */
    int    n_lead;          /* TX lead-in symbols (speaker / AGC wake-up)                    */
    double gate;            /* acquisition gate on the wide coherence metric                 */
} rll_cfg;

typedef struct {
    unsigned char data[RLL_MAX_PAYLOAD + 1];
    int    len;
    long   start, end;      /* stream index of the preamble / frame end                      */
    double evm_pct, coh;
    int    n_sym, cc_iters;
} rll_pkt;

typedef struct {
    long   scans, hits, walks, frames, bad, dropped;
    double last_coh, last_evm, peak_coh;   /* peak_coh: best metric of the last hop          */
    int    last_rc, pending;
    size_t workspace;
    int    n_occ, bin_lo, max_payload;
    double sym_s, max_frame_s;
} rll_stats;

typedef struct rll rll;

void rll_defaults(rll_cfg *c);     /* 4096 / 0.375, 400-9000 Hz, G16 cc, clock, noise, ecc 10, lead 6, gate 0.18 */
rll *rll_new(const rll_cfg *c, char *err, int errlen);
void rll_free(rll *r);
/* TX samples for a len-byte payload; -1 if len is out of range */
long rll_tx_len(rll *r, int len);
/* the waveform, peak-normalised to 1.0; returns samples written or -1 */
long rll_tx_build(rll *r, const unsigned char *p, int len, float *out, long cap);
/* payload bit rate (net of RS, header and preamble excluded) */
double rll_net_bps(const rll *r);
void rll_feed(rll *r, const float *x, int n);
long rll_fed(const rll *r);
/* scan / walk what has arrived; 1 when a frame decoded (pk filled), else 0.  log may be NULL */
int  rll_poll(rll *r, rll_pkt *pk, void (*log)(void *, const char *), void *u);
void rll_stats_get(const rll *r, rll_stats *s);

#endif
