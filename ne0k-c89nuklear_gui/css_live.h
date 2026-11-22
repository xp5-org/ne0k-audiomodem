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
 * RX: the Qt app's CssStreamRx (engine/css_stream.py) in C: every sample goes to css_pll (the C port of
 * css_decoder.decode()) and, for short frames, a second css_pll on the 2-byte geometry, plus css_trk
 * (the running chirp-grid bank: OWN / PEER / ECHO labels, the peer's clock in ppm).  No level gate: our
 * own transmission is fed as silence unless hear_own.  Frames are reassembled into packets by their
 * chunk seq (chunk 0 starts one); a packet ends at the next chunk 0 or when the decoder reads hang_s of
 * weak symbols, which also re-arms it.  The decoder configuration is css_pll_c.build_cfg()'s, worked out
 * here from the CSS settings (css_live_cfg). */
#ifndef CSS_LIVE_H
#define CSS_LIVE_H
#include "css_pll.h"

#define CSL_MAX_PKT 512

typedef struct {
    int    fs;
    double f_min, f_max, dur, gap_frac, taper_cyc;
    int    chunk, crc, diff, rs_t, conv, ilv, short_frames, hear_own;
    double hang_s;
} csl_cfg;

typedef struct {
    int    src, dst, type, seq, len, frames, rs_errors, decoder;   /* decoder 0 main, 1 short */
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
void csl_rx_feed(csl_rx *r, const float *x, int n, int tx_active);
void csl_rx_tx(csl_rx *r, long abs_first, int nsym, const unsigned char *dirs);   /* our TX, RX timebase */
long csl_rx_abs(const csl_rx *r);            /* samples fed so far */
int  csl_rx_busy(const csl_rx *r);           /* chirp carrier sense */

typedef struct {
    long   syncs, frames, frame_errors, packets, own, peer, echo, unknown;
    int    synced, grids, busy;
    double last_sync_score, peer_ppm, own_lag_s;
    int    have_peer_ppm;
    size_t workspace;
} csl_stats;
void csl_rx_stats(const csl_rx *r, csl_stats *s);

#endif
