/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_live.h -- the CSS modem on a live audio stream, C89.
 *
 * TX: a css_modem packet ([src:4|dst:4][type:4|seq:4] + payload) laid out exactly as
 * css_encoder.encode() does for the Qt app's CssLink (lead silence, per-frame training + Barker-13,
 * seq|chunk|CRC body through css_enc_inner / [rs255] / css_enc_bits, symbol gap, raised-cosine edge
 * taper, tail), so the two GUIs decode each other.  Header-only packets go out in the short 2-byte
 * geometry when css.short_frames is on.
 *
 * RX: the Qt app's CssLongRx (engine/css_longrx.py) in C, the continuous multi-tier matched-filter receiver
 * at every symbol length: every sample goes to one css_mfrx scanner per frame geometry (main and, with
 * short_frames, the 2-byte header-only one) and to css_trk (the chirp-grid bank: OWN / PEER / ECHO labels,
 * carrier sense, the peer's clock).  No level gate: our own transmission is fed as silence unless hear_own.
 * The scanners decide where a transmission starts and ends; its chunks become packets by chunk number
 * (chunk 0 starts one); tier 4 re-scans a transmission with a missing chunk; tier 5 reports the loss.
 * css_pll (decode()) stays for CSSBENCH; csl_pll_cfg is its configuration.
 *
 * mary_bits > 0 swaps the binary chirps for M-ary ones, css_mary.h: one frame per packet, mary_bits bits per chirp, its
 * own preamble and receiver.  The calls below are the same, so every link type runs on either; chunk, short_frames,
 * last_flag, short_crc, diff, rs_t, conv, ilv, gap_frac and rx_fs are binary only, and so are the tracker's OWN / PEER
 * labels and the peer clock. */
#ifndef CSS_LIVE_H
#define CSS_LIVE_H
#include "css_pll.h"
#include "css_mfrx.h"
#include "css_mary.h"

#define CSL_MAX_PKT 512
#define CSL_SEQ_LAST 0x80         /* seq bit 7: the packet's last chunk */
#define CSL_SEQ_CHUNKS 128        /* chunk numbers beside the mark: a packet's frame limit */

typedef struct {
    int    fs;
    double f_min, f_max, dur, gap_frac, taper_cyc;
    int    chunk, crc, diff, rs_t, conv, ilv, short_frames, hear_own;
    int    last_flag;            /* mark each packet's last chunk (seq bit 7); a packet without the mark is cut */
    double hang_s;
    int    short_crc;            /* header-only frames' CRC carries css_fec.SHORT_CRC_XOR: the geometries part by CRC */
    int    chase_hot;            /* tier 3 high-energy symbols chased first: 0 = 5, < 0 = none, as mf_rescan_chase_hot */
    int    rx_fs;                /* the receiver's rate: fs / D through a lowpass; 0 = fs.  Same on every PHY path */
    int    mary_bits;            /* 0: binary chirps; else M-ary, this many bits per chirp */
    int    mary_pre;             /* M-ary preamble up chirps */
    int    mary_rs_t;            /* M-ary Reed-Solomon bytes corrected per 255-byte block */
    double mary_max_cfo;         /* M-ary receiver: the widest sender offset its sync considers, Hz; 0 = a quarter of the receiver rate */
    int    mary_effort;          /* M-ary receiver: 1 fast sync, 2 and the rescan, 3 and the room fit */
} csl_cfg;

/* the M-ary layer's configuration from this one */
void csl_mary_cfg(const csl_cfg *c, cmy_cfg *out);

typedef struct {
    int    src, dst, type, seq, len, frames, rs_errors, decoder;   /* decoder 0 main, 1 short */
    int    errored;              /* live CRC failures tier 4 did not make up for (tier 5: may be short) */
    double snr_db, sync_score;
    int    have_ppm;
    double ppm;                  /* the sender's clock against ours (its chirp grid), when tracked */
    long   abs_end;              /* RX index (fed samples) at the last frame */
    unsigned char data[CSL_MAX_PKT];
} csl_packet;

const char *csl_type_name(int t);
int  csl_pack(int src, int dst, int type, int seq, const unsigned char *pl, int n, unsigned char *out);

/* decode() configuration for this geometry (short: the 2-byte chunk); 0 ok */
int  csl_pll_cfg(const csl_cfg *c, int short_geom, css_pll_cfg *out);
/* the multi-tier MF receiver's configuration for this geometry; 0 ok */
int  csl_mf_cfg(const csl_cfg *c, int short_geom, cmf_cfg *out);

/* TX.  Samples for an n-byte packet; build fills out[cap] (unit peak; the caller scales), the offset of
 * the first chirp and up to dircap chirp directions (1 up / 0 down) for the tracker.  <0 on error. */
long csl_tx_len(const csl_cfg *c, int n);
long csl_tx_build(const csl_cfg *c, const unsigned char *raw, int n, float *out, long cap,
                  long *first_chirp, unsigned char *dirs, int dircap, int *ndirs);
int  csl_sps_eff(const csl_cfg *c);

/* RX */
typedef struct csl_rx csl_rx;
typedef void (*csl_pkt_fn)(void *user, const csl_packet *p);
typedef void (*csl_log_fn)(void *user, const char *s);
csl_rx *csl_rx_new(const csl_cfg *c, int node_id, csl_pkt_fn on_pkt, csl_log_fn on_log, void *user,
                   char *err, int errlen);
void csl_rx_free(csl_rx *r);
/* feed, skip, tx and abs count device samples, at fs, whatever rx_fs is; so does a packet's abs_end */
void csl_rx_feed(csl_rx *r, const float *x, int n, int tx_active);
void csl_rx_skip(csl_rx *r, long n);         /* n samples never fed (power save): the timebase jumps over them */
void csl_rx_tx(csl_rx *r, long abs_first, int nsym, const unsigned char *dirs);   /* our TX, RX timebase */
long csl_rx_abs(const csl_rx *r);            /* samples fed so far */
int  csl_rx_busy(const csl_rx *r);           /* carrier sense: chirps tracked, or a scanner inside a transmission */
int  csl_rx_main_open(const csl_rx *r);      /* the main-geometry scanner is inside a transmission: _main_open */
double csl_rx_frame_s(const csl_rx *r);      /* one main frame period, seconds */
void csl_rx_drain(csl_rx *r);                /* end of the audio (offline replays): close, run tier 4, deliver */
/* a time budget for the receive work of one poll: once now() reaches t_end, a tier-3 rescan or tier-4 pass stops at
 * its next safe point, and later feeds and skips wait in a queue, whole and in order, so the decisions are the same.
 * Each call still does some work, so nothing starves.  t_end <= 0 or now 0: none, the default.  Drain runs it all. */
void csl_rx_deadline(csl_rx *r, double t_end, double (*now)(void));
long csl_rx_pump(csl_rx *r);                 /* run what waits while the budget lasts; csl_rx_pending after it */
long csl_rx_pending(const csl_rx *r);        /* device samples queued; 1 with only a stopped rescan left; 0 none */

typedef struct {
    long   skipped;              /* samples power save never fed */
    long   syncs, frames, frame_errors, packets, own, peer, echo, unknown;
    long   bursts, tier4, rescued, relocks;
    int    synced, grids, busy, acquired, in_burst, tier4_pending;
    double last_sync_score, peer_ppm, own_lag_s, grid_ppm, strong_db;
    int    have_peer_ppm;
    size_t workspace;
    int    rx_fs;                /* the rate the receiver runs at */
    long   pending;              /* device samples waiting for the budget */
} csl_stats;
void csl_rx_stats(const csl_rx *r, csl_stats *s);
int  csl_rx_mary(const csl_rx *r, cmy_stats *m);  /* 1 and the M-ary receiver's own counters when it runs M-ary, else 0 */

#endif
