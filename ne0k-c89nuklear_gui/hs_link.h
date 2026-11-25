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
 *   stream        2026-11-23, _send_oneway's stream branch: one burst [len u32 BE][data][crc16 u16 BE] over chunks
 *                 numbered from 0, ident=True; the listener, _listen(stream=True) / _stream_step, follows the growing
 *                 burst, where quiet up to max(hang_s, 3 s) is not its end; it decodes every stream_poll_s from inside
 *                 the last delivered chunk, hands contiguous bytes on per poll, checks the length and CRC at the end.
 *                 One c89 send is at most HSL_MAX_SEND bytes; the receiver takes any length Qt sends, CRC kept running.
 *   arq           2026-11-23, _send_arq: stop-and-wait, one burst per frame, DATA after _defer_for_air, resent after
 *                 ack_wait_s up to `retries` times; sender both: carrier sense before each try, a resend backed off by
 *                 uniform(0, 2 * gap_s + 1).  Both ends listen through _listen_full / _full_rx: deliver takes the ACK
 *                 and owes an ACK for every DATA frame, sent at once without a defer.  Every frame holds the TX for
 *                 gap_s after it.  tx_window_chunks > 0 (_send_rsv): the payload goes in windows of up
 *                 to that many chunks; RSV1 [wid, chunks, first step, bytes, crc16] reserves one, the receiver answers
 *                 STA1 with the chunk numbers it still needs, the sender streams those back to back in one burst
 *                 (chunk k numbered k, each led by its frame gap), until the status is empty or `retries` rounds make
 *                 no progress.  The receiver reads an armed window's burst (rx_window) and delivers the window once
 *                 whole and its crc16 checks.  RSV1 / STA1 ride as ordinary DATA frames, deferred for the air; they
 *                 owe no ACK.  Not ported: the mesh shared-receiver arq.
 *   schedule      (2026-11-25, carrier_schedule.py via mel.c) ofdm.schedule_tx: each new DATA frame takes the next
 *                 score steps, one per chunk (resends repeat theirs), on mel_bat's table with the note carriers
 *                 schedule_boost_db over the pilots; window slot k plays step first + k.  ACKs and RSV1 / STA1 keep the
 *                 full table.  ofdm.schedule_rx: a burst is decoded as a phrase (_PhraseDem: chunk k on step start + k,
 *                 from where chunk k-1 was found plus its air) from the step after the last new frame, then from the
 *                 step that frame began on, then on the full table; an armed window is read slot by slot on its steps.
 *                 The scores load when the link comes up, on its snapped band; arq only (other modes log it off).
 *   hub           bcast_rx (hub.c): a client's link to the hub ignores frames to 0xF (1); its broadcast receiver, a
 *                 link preset on the hub's BTAB table, takes only those and hands them to io.bcast unacked (2).
 *                 hsl_send_once keys one frame (the hub's broadcast, dst = peer_id 0xF) without awaiting an ACK.
 *   bcast         _bcast_tx / _listen_bcast: a continuous broadcast, only the sender (role == sender) keys up; one chunk
 *                 kept queued ahead of the sink, [len u16 BE][data][zero pad] per chunk_bytes, a 16-bit chunk counter,
 *                 empty chunks as filler while nothing is fed, unkeyed after BCAST_IDLE_S with nothing queued; the first
 *                 chunk of a keying (or after an underrun) has its gap and the key-up tone.  A send is fed to the carrier
 *                 at once (sent reports ok); fed faster than the air, the oldest bytes past BCAST_BACKLOG_S of air go.
 *                 The listener locks on whichever chunk it hears first, delivers every newer one in counter order, counts
 *                 gaps as lost frames, and re-acquires after a stall.  hsl_preset brings it up from a saved BAT with no
 *                 handshake (udpbridge: _preset_up).  Chunks after the first are queued back to back (io.stream), so a
 *                 due station ID is owed there rather than sent inline.
 * NOT ported in the data plane: the station-ID window slot
 * (_window_id) and _is_ident: c89 hears IDs in main.c; a MSG_IDENT in a handshake listen or an undecodable window goes
 * to io.ident.
 * Carrier sense (_Capture): general.carrier_sense symbol (the Qt default) answers "may I key up?" with cca.c, our own
 * symbols on the air (OFDM cyclic prefix, the key-up tone, the CW ID tone) at any level; level uses the 50 ms RMS over
 * carrier_db raised to the room floor + carrier_margin_db.  general.carrier_detect signal also finds received bursts
 * by the detector instead of by carrier_db.  The room floor is fed only when neither uses the detector, as in Qt.
 * NOT ported: MSG_BAND renegotiation (off by default in Qt, absent from ofdm_hs); the 44.1 kHz trials;
 * snr_estimator "percentile" (mean only).
 */
#ifndef NE0K_HS_LINK_H
#define NE0K_HS_LINK_H
#include "hs_probe.h"
#include "cca.h"
#include "hs_msg.h"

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
    int     sender;                      /* oneway / stream / arq: 0 initiator, 1 responder, 2 both         */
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
    /* carrier sense (GeneralConfig carrier_sense / carrier_detect, cca.spec_from_config) */
    int     cs_symbol;                   /* 1: carrier sense by our symbols (cca), 0: by level and the room floor  */
    int     sense_signal;                /* 1: received bursts found by cca too (carrier_detect signal)           */
    cca_spec sense;
    int     tx_window_chunks;            /* arq: chunks per reserved TX window (RSV1 / STA1), 0 = stop-and-wait     */
    /* carrier schedule (ofdm.schedule_*, mel.h): arq DATA frames and window slots play a score */
    char    schedule_tx[260], schedule_rx[260];   /* score JSON for frames we send / the peer's, "" = off         */
    int     schedule_step_carriers;
    double  schedule_boost_db;
    /* hub & spoke (hub.c): 1 = frames to 0xF are not ours (a client's link to its hub ignores the broadcasts),
       2 = only frames to 0xF, handed to io.bcast with no ACK (the client's broadcast receiver), 3 = never listens (the
       hub's broadcast sender, peer_id 0xF, keyed by hsl_send_once) */
    int     bcast_rx;
} hsl_cfg;

#define HSL_MODE_HALF   0
#define HSL_MODE_ONEWAY 1
#define HSL_MODE_OTHER  2                /* a link type the c89 build does not have: handshake only            */
#define HSL_MODE_FULL   3                /* full duplex: fdd or ec, the continuous carrier and sliding window   */
#define HSL_MODE_STREAM 4                /* one burst per send, length + CRC, delivered while it plays          */
#define HSL_MODE_ARQ    5                /* stop-and-wait bursts, ACK frames                                    */
#define HSL_MODE_BCAST  6                /* continuous broadcast carrier, one sender, lossy                     */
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
    /* hsl_cfg.bcast_rx 2: a broadcast frame (dst 0xF) from the peer, not ACKed */
    void (*bcast)(void *u, int src, int seq, const unsigned char *d, int n);
    /* another station's OFDM station ID (MSG_IDENT) out of a handshake listen or an undecodable half window: the
       callsign; never handed to the handshake.  main.c's level-burst listener hears the rest */
    void (*ident)(void *u, const char *call);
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
    char   carrier[200];                 /* carrier_state(): "level: thr .. floor .." or "symbol: ofdm 1024+256 thr 0.12 .." */
    char   sense_stats[200];             /* the detector's Presence.stats(), "" without one                       */
    /* full duplex */
    long   dx_chunks, dx_underruns, dx_resends, dx_acked_bytes, dx_rx_bytes, dx_refilled, dx_probes;
    double tx_lo, tx_hi, rx_lo, rx_hi;          /* the bands in use (fdd: the sub-bands)                         */
    /* bcast: chunks aired (sender) / delivered (listener), payload bytes, backlog bytes dropped (sender) */
    long   bcast_chunks, bcast_bytes, bcast_dropped;
    /* arq with tx_window_chunks: windows reserved (sender) / taken (receiver), chunks streamed again */
    long   rsv_windows, rsv_resent;
    /* carrier schedule: scores loaded, the next step of each direction, frames decoded on a score step */
    int    mel_tx_on, mel_rx_on, mel_tx_len, mel_rx_len;
    long   mel_tx_n, mel_rx_n, mel_rx_frames;
    double last_activity;                /* the last frame from the peer (hub polls: an answering client)        */
} hsl_status;

typedef struct hsl hsl;

void hsl_defaults(hsl_cfg *c);                       /* the Qt OfdmConfig defaults                             */
int  hsl_role_auto(int node_id, int peer_id);       /* 1 = initiator                                          */
hsl *hsl_new(const hsl_cfg *c, const hsl_io *io, char *err, int errlen);
/* the link's handshake-message geometry, which id_mode ofdm builds and hears MSG_IDENT on, and scale_hs_tx of a
   message burst at the link's amplitude */
hsm *hsl_msgs(hsl *h);
void hsl_msg_scale(hsl *h, double *d, long n);
void hsl_free(hsl *h);
void hsl_start(hsl *h, double now);
void hsl_feed(hsl *h, const float *x, long n, int muted);  /* receive stream; muted: this block is our own TX, muted */
int  hsl_poll(hsl *h, double now);                  /* HSL_RUNNING / HSL_UP / HSL_FAILED                      */
void hsl_get(const hsl *h, hsl_status *s);
const char *hsl_state_name(int sm_state);
/* OfdmLink._preset_up: up on saved wire tables with no handshake on the air (bcast from udp.bat_file) */
int  hsl_preset(hsl *h, const unsigned char *my_tx, int my_len, const unsigned char *peer_tx, int peer_len, double now);
/* OfdmLink.send once up: 0 taken (io.sent reports the end), -1 refused (why says it) */
int  hsl_send(hsl *h, const unsigned char *d, int n, char *why, int whylen);
/* hub broadcast: one DATA frame [me -> peer_id] with the given seq / ack, deferred for the air, no ACK awaited;
   io.sent(1) once it has played.  0 taken, -1 refused */
int  hsl_send_once(hsl *h, int seq, int ack, const unsigned char *d, int n, char *why, int whylen);
/* duplex ec: the caller's echo canceller (dx_ec.h), fed and applied by the caller on the raw capture; the link trains
   it when it comes up (_setup_ec).  Not owned. */
struct dx_ec;
void hsl_set_ec(hsl *h, struct dx_ec *e);

#endif
