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
 * been given.  Defaults are the Qt GUI's iq_device_cfg, and what that GUI runs is all here.  Not built, as the GUI never
 * uses them either: listen-before-talk, the PAPR clip and the CW station ID, all off in iq_device_cfg; pipelined
 * send_window, which nothing calls; the mesh and hub MAC, which Qt's IqPhy.adapt refuses.  The tone exciser, on in
 * iq_device_cfg, needs RX blocks of its 1024-point spectrum or longer, and Qt's I/Q blocks are rate / 50, 960 at the
 * 48 kHz aio.c runs: there it never notches and only delays the stream by 256 samples.  It matters from 51.2 kHz up.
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
    /* ofdm.frame_ms, frame_max_ms, frame_min_bytes, c89 only: above 0 each table's data frames carry the largest chunk
       whose body fits frame_ms of symbols, grown to hold frame_min_bytes up to frame_max_ms, 16 .. 4080 B, in place of
       chunk_bytes.  Both ends derive it from the table, so both must set the same values.  A table the peer sends
       during a message is taken once that message is through.  Control frames keep ctl_chunk_bytes */
    double frame_ms, frame_max_ms;
    int    frame_min_bytes;
    /* mimo.rx_diversity, c89 only, this end only: 1x2 receive diversity.  0 off; 1 MRC, 2 selection: a second RX chain
       comes in through iql_feed_div, on the first chain's sample clock and LO, the other RX chain of the same radio or
       a radio on the same reference clock.  div_max_skew_s: how far apart the two streams may start, mimo.max_skew_ms */
    int    div_mode;
    double div_max_skew_s;
    /* mimo.tx_diversity, c89 only, both ends must agree: 1 sends every frame Alamouti coded on two TX chains that share
       a sample clock and LO, through io.play2, each chain at tx_rms; 0 one chain.  The receiver decodes it on one RX
       chain, 2x1, or with div_mode on two, 2x2.  The probe goes out on TX chain 1 alone, chain 2 silent, so the first
       table fits chain 1's channel; the tables graded from data frames fit the two chains combined */
    int    tx_div;
    /* c89 only, Settings > Link bond: a one-way leg with no return channel.  0 off, 1 send only, 2 receive only.  No
       negotiation: the link is up at once on default_bits on every carrier, both ways; a message goes out as its frames
       once, with no POLL, and the receiver delivers it when every frame is in and its CRC-32 checks.  Both ends must
       set the same default_bits and geometry */
    int    oneway;
} iql_cfg;

/* IqConfig defaults, then iq_device_cfg(rate): the band 8 % inside +-rate/2 */
void iql_cfg_default(iql_cfg *c, int rate, int node_id, int peer_id);

typedef struct {
    void *u;
    /* queue n complex samples after whatever is queued; 0 ok */
    int  (*play)(void *u, const float *i, const float *q, long n);
    /* tx_div on: queue n samples on each of the two TX chains, interleaved alike in time; 0 ok */
    int  (*play2)(void *u, const float *i0, const float *q0, const float *i1, const float *q1, long n);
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
    /* data frames on the tables in use: bytes and air time a frame, TX and the preferred RX table.  With frame_ms off
       both are chunk_bytes.  tx_held: a table the peer sent during a message waits for the message to end */
    int    tx_chunk, rx_chunk, tx_held;
    double tx_frame_s, rx_frame_s;
    /* receive diversity: the mode, chain 2 lined up and its skew in samples, frames combined, frames only chain 2's
       sync found, frames chain 2 was left out of as too weak, each chain's SNR in the last combined frame, -99 none,
       the chain selection took, chain-2 samples fed and how far chain 2 is behind chain 1 */
    int    div_mode, div_locked, div_pick;
    long   div_skew, div_frames, div_rescued, div_dropped, div_fed, div_lag;
    double div_snr0, div_snr1;
    /* transmit diversity: on, frames Alamouti decoded, and in the last one each TX chain's channel power over the band
       in dB, the RX chains summed, -99 none: a TX chain far under the other has no antenna or no path */
    int    tx_div;
    long   stbc_frames;
    double stbc_p1_db, stbc_p2_db;
} iql_status;

typedef struct iql iql;

#define IQL_CAPACITY 65536L  /* largest message iql_send takes */
iql *iql_new(const iql_cfg *c, const iql_io *io, char *err, int errlen);
void iql_free(iql *h);
void iql_start(iql *h, double now);          /* negotiate now */
/* RX: n complex samples; muted: captured while we transmitted (zeroed on a half-duplex radio) */
void iql_feed(iql *h, const float *i, const float *q, long n, int muted);
/* RX chain 2, div_mode on: its n complex samples in order, counted from the last iql_div_reset; the link lines it up
   with chain 1 from a frame both decode.  Port 0 only: chain 2 is not muted while this end transmits */
void iql_feed_div(iql *h, const float *i, const float *q, long n);
void iql_div_reset(iql *h);                  /* chain 2 restarted: its count from 0, the line-up found again */
int  iql_poll(iql *h, double now);           /* runs the protocol; returns the state */
int  iql_send(iql *h, const unsigned char *d, long n, char *why, int whylen);   /* 0 accepted */
void iql_get(const iql *h, iql_status *s);
/* a one-way sender's next iql_send: the bytes that fill whole frames on the TX table, as many frames as make about
   IQL_OW_SEND_S of air, 1 .. IQL_OW_FRAMES; 0 while a message is in flight or the link is not up */
#define IQL_OW_SEND_S 0.1
#define IQL_OW_FRAMES 16
int  iql_oneway_room(const iql *h);

#endif
