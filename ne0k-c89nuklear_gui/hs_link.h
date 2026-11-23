/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_link.h -- the Qt app's OFDM handshake driver (OfdmLink._handshake), C89, non-blocking.
 *
 * Port of modemgui/engine/ofdm_link.py:
 *   role          auto = initiator when node_id < peer_id
 *   band          ofdmgrid.snap on the probe grid (freq_lo / freq_hi moved onto the carriers)
 *   _handshake    HandshakeSM (C: ofdm_hs, skip_fin) with wait_probe_s >= 20, wait_msg_s >= 20 (+10 responder);
 *                 the initiator waits 3 s before it starts; listening starts 20 s back (the peer may have probed
 *                 already); runs until done / failed / hs_timeout_s, or for the responder until r_linger once
 *                 its GO is out
 *   _send_hs      probe (ChannelProbe) or message (hs_msg: make_msg_audio with my_tx_bat), scale_hs_tx, up to
 *                 15 s carrier sense (last 0.4 s RMS over carrier_db unless ignore_busy), keyup (1 kHz lead tone
 *                 of keyup_lead_s at the burst's peak when keyup_tone, 1.2 s least gap after our previous burst),
 *                 play, wait for the TX to drain + 0.3 s, then hold_off(the whole turn); listening restarts after it
 *   _attempt_rx   every poll_s: what the SM expects, over the capture since `listen` (newest 60 s, more than 4 s):
 *                 msg -> try_decode_msg (hs_msg), probe -> try_decode_probe (hs_probe) at min_syms 12, or 60 % of a
 *                 full probe in r_wait_ack; a short run with < 6 s tail is still playing; a hit with no active
 *                 carrier is a message lead-in: retry on the capture before it
 *   BAT bodies    the C SM carries raw tables: BAT_REPORT / BAT_ACK bodies are bat_rle_pack'ed on the way out and
 *                 bat_rle_unpack'ed on the way in, as HandshakeSM._bat_body / _bat_from_body do (HS_BAT_RLE)
 * The caller feeds the receive stream with its own transmission muted (Qt's _collect: tx_active -> zeros), plays
 * what the play callback hands it, and reports whether its TX is still draining.  Time is the caller's monotonic
 * clock in seconds.
 * Once up (OfdmLink._finish_up): data_bat on both tables, capacity, epoch (responder: when its GO went out,
 * initiator: when the handshake ended), then
 *   half          _windows: alternate window_s windows from the epoch (initiator even ones); _tx_window sends the
 *                 resent GO, else _next_frame (the frame in flight, resent up to `retries`, else an owed ACK);
 *                 _rx_window decodes [w0 - guard/2, w0 + window + guard/2] when a burst is in it, _on_frame takes
 *                 the ACK and delivers new data, _maybe_msg (responder) resends GO when the window held the
 *                 initiator's RETRY / BAT_ACK
 *   oneway        _send_oneway (sender, or both: turn-taking first) frames of capacity bytes, gap_s apart;
 *                 _listen (listener, or both): 50 ms level bursts merged over hang_s, a closed burst decoded from
 *                 0.2 s before to 0.3 s after (_oneway_rx), duplicates dropped, gaps counted as lost frames
 *   DATA TX       _defer_for_air (busy 0.6 s -> wait; node_id % 8 * 0.25 s, busy again -> wait; 40 s at most),
 *                 keyup, play, drain + 0.3 s.  ACKs skip the defer, as in Qt.
 *   station ID    _play -> session.play(audio, ident): the play callback's ident flag is 1 for a oneway frame
 *                 (ident.wrap inline: the ID rides on the frame when due) and 0 for every handshake burst, half
 *                 window frame and resent GO (inline=False: owed only if the ID is due).  The caller (main.c hs_play)
 *                 does the wrap, and puts a due ID on its own in front of a handshake burst (_send_hs: the start ID
 *                 before our first burst, which starts the id_interval_s timer).
 *   table change  (half, 2026-11-22) the receiver grades the peer's TX table from the frames it demodulates (Qt
 *                 linktable.py: only lowers; on a decoded frame with < 50 % RS headroom, or two failed windows in a
 *                 row, the better figure per carrier) and sends it as a TBL1 control frame (the data of an ACK-type
 *                 frame); the peer switches at its next frame; the receiver tries the new table first and takes the
 *                 first frame that decodes at it as the confirmation; resent up to 4 times; the link stays up.
 *                 Per-carrier figures from ofdm_dem_set_quality (ql_frame qlf_decode_q).
 *   full          (2026-11-23) OfdmLink mode full, duplex fdd and ec: _setup_duplex (plan_duplex_bands split by
 *                 bits or Hz, sub-band tables by _sub_bat, the elliptic own-band filter dx_filt) / _setup_ec (the
 *                 canceller trained on our probe's echo, the data duty from responder_share), then _run_ec: one
 *                 chunk kept queued ahead of the sink (_ec_tx: a 16-bit chunk counter, DATA when due else a filler,
 *                 every chunk our ack), the listener follows the far chunk counter (_ec_listen / _ec_decode /
 *                 _ec_fill), LAPM-style sliding window (ec_window, resend timer srtt + 4 rttvar, Karn), receive window
 *                 past gaps; table change on the stream (TBL1 or TBF1 fragments in fillers) and the PRQ1 re-probe
 *                 (FRAME_TIMING.md 3.7a).  Not ported: backend cdx (the C engine's stop-and-wait fdd).
 * NOT ported in the data plane: stream / arq / bcast (handshake only), the station-ID window slot
 * (_window_id) and _is_ident (c89 hears IDs in main.c), the carrier schedule.
 * NOT ported: MSG_BAND renegotiation (off by default in Qt, absent from ofdm_hs); the 44.1 kHz trials; the
 * signal-sense (cca) carrier detect (level sense only); snr_estimator "percentile" (mean only).
 */
#ifndef NE0K_HS_LINK_H
#define NE0K_HS_LINK_H
#include "hs_probe.h"

#define HSL_KEEP_S 64.0                  /* capture held (60 s decoded + the 4 s floor)                     */

typedef struct {
    hsp_cfg probe;                       /* the OFDM page: n_fft, cp, band (asked), pilot, probe s, meas, margin, bits */
    int     initiator;                   /* 1 initiator, 0 responder (resolve auto with hsl_role_auto)     */
    int     hs_retries;
    double  wait_probe_s, wait_msg_s, hs_timeout_s, poll_s;
    double  amplitude, carrier_db;
    int     ignore_busy, keyup_tone;
    double  keyup_lead_s;
    /* the data plane once up (OfdmConfig link fields) */
    int     mode;                        /* HSL_MODE_*                                                      */
    int     sender;                      /* oneway: 0 initiator, 1 responder, 2 both                        */
    int     node_id, peer_id, chunk_bytes, retries;
    double  window_s, guard_s, gap_s, hang_s;
    int     table_adapt;                 /* half: grade the peer's TX table while the link runs (ofdm.table_adapt) */
    double  carrier_margin_db;           /* level carrier sense: max(carrier_db, room floor + this); 0 = fixed (ofdm.carrier_margin_db) */
    double  table_fall_s, table_rise_s;  /* half: least time since the last change before a step down / up (ofdm.*) */
    /* full duplex (mode HSL_MODE_FULL; OfdmConfig "Full duplex" fields) */
    int     duplex;                      /* 0 fdd (band split), 1 ec (echo cancelled, the whole band)             */
    int     ec_taps, ec_window, duplex_split;   /* duplex_split: 0 bits, 1 hz                                    */
    double  duplex_guard_hz;
    double  share;                       /* responder_share(): the responder's share (dl_frac, or from ratio)     */
    int     share_strict;                /* 1 = it came from ratio (0.5 enforced too); -1 = ratio unreadable     */
    double  ack_wait_s, stream_poll_s;
    double  reprobe_s, reprobe_off_s;    /* re-probe interval, and while a loaded carrier is at 0 (0 = reprobe_s) */
    int     reprobe_bits;
} hsl_cfg;

#define HSL_MODE_HALF   0
#define HSL_MODE_ONEWAY 1
#define HSL_MODE_OTHER  2                /* stream / arq / bcast: handshake only, no data plane here            */
#define HSL_MODE_FULL   3                /* full duplex: fdd or ec, the continuous carrier and sliding window   */
#define HSL_MAX_SEND    4096             /* one send() payload (oneway splits it into frames of capacity bytes) */

typedef struct {
    int  (*play)(void *u, const float *x, long n, int ident);   /* queue a burst (copy it): 0 ok, > 0 not now, < 0
                                                                   failed; ident = session.play's inline-ID flag */
    int  (*tx_busy)(void *u);                         /* our TX still draining                                 */
    void (*log)(void *u, const char *s);
    void (*deliver)(void *u, const unsigned char *d, int n, int seq, double evm_pct);   /* on_data              */
    void (*sent)(void *u, int ok);                    /* a send() finished: half = ACKed / gave up, oneway = aired */
    void *u;
    /* full duplex: session.play(audio, ident=False) back to back after what is queued (no gap), and the samples
       queued not yet played (AudioPipe.tx_pending) */
    int  (*stream)(void *u, const float *x, long n);
    long (*tx_pending)(void *u);
} hsl_io;

#define HSL_RUNNING 0
#define HSL_UP      1
#define HSL_FAILED  2

typedef struct {
    int    state, sm_state, retries, n_tx, n_probe_rx, n_msg_rx, n_decodes;
    double started, finished, decode_s;              /* decode_s: CPU wall time spent in _attempt_rx          */
    char   fail_reason[64];
    /* when up: the negotiated RAW wire tables (bat_to_bytes) and their carrier counts */
    unsigned char my_tx_bat[HSW_MAX_BYTES], peer_tx_bat[HSW_MAX_BYTES];
    int    my_tx_len, peer_tx_len, n_data;
    double f_lo, f_hi;                               /* the snapped band                                      */
    /* data plane */
    int    capacity, tx_frames, rx_frames, rx_errors, lost_frames, retry_count, fail_count, foreign_frames, sending;
    int    tx_gen, rx_gen, table_changes_tx, table_changes_rx;   /* table change during the link (half)        */
    double carrier_thr_db, carrier_floor_db;   /* level carrier sense now: threshold, room floor (-120 = not measured yet) */
    /* full duplex */
    long   dx_chunks, dx_underruns, dx_resends, dx_acked_bytes, dx_rx_bytes, dx_refilled, dx_probes;
    double tx_lo, tx_hi, rx_lo, rx_hi;          /* the bands in use (fdd: the sub-bands)                         */
} hsl_status;

typedef struct hsl hsl;

void hsl_defaults(hsl_cfg *c);                       /* the Qt OfdmConfig defaults                             */
int  hsl_role_auto(int node_id, int peer_id);       /* 1 = initiator                                          */
hsl *hsl_new(const hsl_cfg *c, const hsl_io *io, char *err, int errlen);
void hsl_free(hsl *h);
void hsl_start(hsl *h, double now);
void hsl_feed(hsl *h, const float *x, long n, int muted);  /* receive stream; muted: this block is our own TX, muted */
int  hsl_poll(hsl *h, double now);                  /* HSL_RUNNING / HSL_UP / HSL_FAILED                      */
void hsl_get(const hsl *h, hsl_status *s);
const char *hsl_state_name(int sm_state);
/* OfdmLink.send once up: 0 taken (io.sent reports the end), -1 refused (why says it) */
int  hsl_send(hsl *h, const unsigned char *d, int n, char *why, int whylen);
/* duplex ec: the caller's echo canceller (dx_ec.h), fed and applied by the caller on the raw capture; the link trains
   it when it comes up (_setup_ec).  Not owned. */
struct dx_ec;
void hsl_set_ec(hsl *h, struct dx_ec *e);

#endif
