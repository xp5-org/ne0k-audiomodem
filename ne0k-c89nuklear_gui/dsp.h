/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dsp.h -- the demo's modem engine: C89 DSP cores (ofdm_dx, css_enc) behind a
 * plain struct, no GUI, no Python.  Both the Xlib front end and --selftest use it.
 *
 * The engine is a LOOPBACK: TX waveform -> simulated channel (AWGN at a chosen SNR)
 * -> RX decode.  There is no sound card in the demo; the channel stands in for the
 * audio device so the whole TX/RX chain can be watched and measured.
 */
#ifndef NE0K_NUKLEAR_DSP_H
#define NE0K_NUKLEAR_DSP_H

#include "ofdm_dx.h"

#define RK_MAX_SAMPLES 400000L
#define RK_SPEC_COLS   160
#define RK_SPEC_ROWS   64          /* 0 .. 6 kHz at fs=48000, nfft=512 */
#define RK_MAX_MSG     200
#define RK_MAX_BINS    2048        /* data carriers: 8192 points reach 9 kHz */

typedef struct {                     /* the OFDM settings the engine really honours */
    int    n_fft;
    double cp_ratio, freq_lo, freq_hi;
    int    pilot_spacing, chunk_bytes, bits_per_bin;
} rk_params;

typedef struct {
    rk_params par;
    ofdm_dx  *dx;
    void     *mem;
    ofdm_dx_params prm;
    ofdm_cfg  cfg;
    int       bat[RK_MAX_BINS];
    int       n_bins;
    int       bits_per_bin;
    int       fs;
    int       cap_bytes;          /* largest link-frame payload at 8 chunks */
    double    snr_db;
    unsigned long rng;
    unsigned  seq;

    /* last transfer */
    double   *tx;                 /* RK_MAX_SAMPLES */
    double   *ch;                 /* what the receiver heard */
    long      n_tx, n_ch;
    unsigned char rx_msg[RK_MAX_MSG + 8];
    int       rx_len, rx_ok;
    ofdm_dx_rxinfo info;
    double    peak_db;
    int       clips;
    double    air_s;
    double    net_bps;            /* payload bits / airtime */
    int       tx_msgs, rx_msgs, retries;
    unsigned char spec[RK_SPEC_COLS][RK_SPEC_ROWS];
    int       spec_cols;
} rk_engine;

void rk_defaults(rk_params *p);                      /* 1024, 0.25, 200..2700 Hz, pilot 6, chunk 32, QPSK */
int  rk_open(rk_engine *e, int fs);                  /* defaults; 0 ok */
int  rk_open_p(rk_engine *e, int fs, const rk_params *p);   /* 0 ok, <0 bad config */
int  rk_reopen(rk_engine *e, const rk_params *p);    /* new params, keeps SNR; on failure the old ones stay */
void rk_close(rk_engine *e);
/* OFDM: message -> waveform -> channel -> decode.  Returns 1 decoded, 0 not, <0 error. */
int  rk_ofdm_transfer(rk_engine *e, const char *msg);
/* CSS: one chirp symbol burst only (the demo has no CSS receiver). Returns samples. */
long rk_css_burst(rk_engine *e);
void rk_spectrogram(rk_engine *e);                   /* fills e->spec from e->ch */
/* bench.c: probe -> BAT generate -> want_air_s of encode+decode loopback, CPU time per stage via out() */
int  rk_bench(int fs, double lo, double hi, double snr_db, double want_air_s, int nfft, int pilot, void (*out)(const char *));
/* bench_css.c: C CSS encode -> AWGN -> css_pll decode, streamed; dur 0.15 / 0.3 / 0.5 s, frames 1..16, trace = symbols to print */
int  rk_css_bench(double dur_s, int frames, double snr_db, int trace, void (*out)(const char *));

#endif
