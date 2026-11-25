/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* iq_link.h -- the complex-baseband OFDM link on an I/Q device: the Qt app's engine/iq_link.py IqLink, its
 * ofdm_cx.py CxReceiver / CxProber and the iq_phy.py peer link around it, non-blocking.  C89.
 *
 * The DSP is libofdm's ofdm_cx* cores, the same objects the Qt app calls through ctypes; this file carries
 * samples and runs the protocol:
 *
 *   negotiate   PING + PROBE -> BAT{table for the peer's TX} -> READY, each direction its own table, the
 *               round trip measured from the PING token the BAT echoes.  Control messages go at the base
 *               table, default_bits on every carrier, in short ctl_chunk_bytes frames; the receiver tries
 *               the base table and every table it handed out on every frame.
 *   send        selective-repeat ARQ: the message as frames, a POLL, the peer's STAT bitmap; the missing
 *               frames again at the table the STAT carries, until the STAT says complete or arq_rounds
 *               answered POLLs went by.  An unanswered POLL is re-sent and counts no round, up to twice
 *               arq_rounds in a row.
 *   responder   every frame that is not control is kept by sequence number; a POLL is answered with STAT,
 *               a whole message with a good CRC-32 is delivered, and the frames' per-carrier quality grades
 *               a new table for the peer's TX: dead carriers off, the rest to what their SNR carries.  A
 *               STAT flag asks for a probe every reprobe_s, and its table brings carriers back.
 *
 * Wire format, all big-endian, sample for sample the Qt app's: message = magic[4] len u32 data crc32 u32,
 * NUL-padded to whole frames; BAT = ver 2, flags, n u16, n bits, snr f32, cfo f32, echo token u16, held ms
 * u32; PING = token u16; POLL = id u16, first seq u32, frames u16, table id u32; STAT = id u16, first seq
 * u32, frames u16, flags u8, bitmap, then a table when flag 2 is set.  A table id is the CRC-32 of its bytes.
 *
 * Time is whatever the caller passes as now, in seconds; the RX sample index is the count iql_feed has
 * been given.  Not built: the narrowband tone exciser, listen-before-talk, the PAPR clip, CW station ID in
 * the I/Q stream, pipelined send_window, the mesh / hub MAC.  Defaults are the Qt GUI's iq_device_cfg.
 */
#ifndef NE0K_IQ_LINK_H
#define NE0K_IQ_LINK_H

typedef struct {
    int    node_id, peer_id;
    int    initiator;          /* 1: this end probes first (role auto: the lower node id) */
    double hs_timeout_s;       /* ofdm.hs_timeout_s: one negotiation's budget; a failed one starts again */
    /* IqConfig PHY: both ends must agree */
    int    fs;
    double band_lo, band_hi;
    int    n_fft;
    double cp_ratio, taper_ms;
    int    pilot_spacing, dc_null, sync_period, ecc_bytes, chunk_bytes, ctl_chunk_bytes, seq_bytes;
    double ctl_repeat_s, frame_gap_ms;
    int    gapless;
    int    fec;                /* 0 none, 1 1/2, 2 2/3, 3 3/4 */
    /* receive */
    int    max_cfo_bins;
    double sc_threshold, sc_ncc_min;
    int    window_late, track, iterate, iterate_win, erasures;
    /* bit loading */
    int    default_bits, max_bits, probe_syms, meas_syms;
    double snr_margin_db;
    /* link */
    double max_rtd_s, reprobe_s;
    int    arq_rounds;
    int    duplex_full;        /* 1: keep RX while we transmit */
    /* level */
    double tx_rms;
} iql_cfg;

/* IqConfig defaults, then iq_device_cfg(rate): the band 8 % inside +-rate/2 */
void iql_cfg_default(iql_cfg *c, int rate, int node_id, int peer_id);

typedef struct {
    void *u;
    /* queue n complex samples after whatever is queued; 0 ok */
    int  (*play)(void *u, const float *i, const float *q, long n);
    long (*tx_pending)(void *u);                           /* samples queued, not yet sounded */
    void (*log)(void *u, const char *msg);
    void (*deliver)(void *u, const unsigned char *d, long n);   /* a whole message the ARQ delivered */
    void (*sent)(void *u, int ok, const char *why);             /* iql_send finished */
} iql_io;

enum { IQL_IDLE, IQL_NEG, IQL_UP, IQL_FAILED };

typedef struct {
    int    state;
    char   fail_reason[160];
    int    tx_bits, rx_bits;   /* bits per symbol of the tables in use */
    double rtd_s;              /* -1 not measured */
    int    sending;
    long   frames_ok, frames_bad, arq_ok, arq_fail, delivered, tx_frames, tx_probes, table_updates;
    int    capacity;           /* largest message iql_send takes */
} iql_status;

typedef struct iql iql;

iql *iql_new(const iql_cfg *c, const iql_io *io, char *err, int errlen);
void iql_free(iql *h);
void iql_start(iql *h, double now);          /* negotiate now */
/* RX: n complex samples; muted: captured while we transmitted (zeroed on a half-duplex radio) */
void iql_feed(iql *h, const float *i, const float *q, long n, int muted);
int  iql_poll(iql *h, double now);           /* runs the protocol; returns the state */
int  iql_send(iql *h, const unsigned char *d, long n, char *why, int whylen);   /* 0 accepted */
void iql_get(const iql *h, iql_status *s);

#endif
