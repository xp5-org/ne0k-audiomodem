/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_link.h -- the Qt app's OFDM handshake driver (OfdmLink._handshake), C89, non-blocking.
 *
 * Port of modemgui/engine/ofdm_link.py:
 *   role          auto = initiator when node_id < peer_id; main.c's ad hoc pair picks the role itself, learn_peer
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
 *                 owe no ACK.  A responder that hears the initiator's RETRY or BAT_ACK in a burst with no frame in it
                 sends GO again as soon as its TX is free, as a half link's window does: the initiator missed GO and
                 is still in its handshake.  Not ported: the mesh shared-receiver arq.
 *   schedule      carrier_schedule.py via mel.c.  ofdm.schedule_tx: each new DATA frame is one phrase frame,
 *                 mel_phrase_tx: one preamble and CE, then the score steps from the next one on, each step its
 *                 beats at the score's bpm in whole symbols on mel_bat's table, the note carriers schedule_boost_db
 *                 over the pilots, until the frame's chunks are out and the step sounding then has played.  The next
 *                 frame starts on the step after; a resend repeats its frame's steps.  Window slot k still plays one
 *                 chunk on step first + k.  ACKs and RSV1 / STA1 keep the full table.  ofdm.schedule_rx: a burst is
 *                 demodulated as a phrase frame, mel_phrase_rx, from the step after the last new frame, then from the
 *                 step that frame began on, then on the full table; an armed window is read slot by slot on its steps.
 *                 The scores load when the link comes up, on its snapped band; arq only, other modes log it off.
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
 *   rate cap      c89 only, ofdm.rate_cap robustlink: the handshake runs as usual but every message goes at G = 1; once
 *                 up, an arq link packs each frame [src<<4|dst][seq][ack][len][crc16][data] into a RobustLink message,
 *                 type 14, G = 1, and decodes bursts with the message receiver.  Capacity is chunk_bytes - 6.  Both ends
 *                 must set it.  The tables are still measured and exchanged, and INFO shows them.  Other link types
 *                 keep the tables and log that the cap applies to arq only.
 *   station ID    half: _window_id via hsl_set_ident, the plain slot or IDX1 + an extended slot.  The slot never
 *                 takes two of our windows in a row while a frame waits: the frame goes, the due ID stays owed and
 *                 main.c's end-of-transmission timer sends it.  _is_ident is hsl_set_is_ident: an undecodable
 *                 window that holds the peer's ID is not graded.  c89 logs the IDs it hears in main.c; a MSG_IDENT in
 *                 a handshake listen, an undecodable window or the peer's extended slot goes to io.ident.
 * Receive tiers (ofdm.power_save, hsl_cfg.power_save): off, the default, the data plane's listeners search every sample
 *                 for the plane's preamble (qlf_find, or hsm_find on the RobustLink plane) at any level, and decode what
 *                 they find; a RobustLink frame is tried once an ACK's air has passed and again at a full frame's.  On:
 *                 the level bursts over carrier_db, the squelch for LINE connections.  The handshake listens gate-free
 *                 either way.
 * Carrier sense (_Capture): general.carrier_sense symbol (the Qt default) answers "may I key up?" with cca.c, our own
 * symbols on the air (OFDM cyclic prefix, the key-up tone, the CW ID tone) at any level; level uses the 50 ms RMS over
 * carrier_db raised to the room floor + carrier_margin_db.  general.carrier_detect signal also finds received bursts
 * by the detector instead of by carrier_db.  The room floor is fed only when neither uses the detector, as in Qt.
 * ofdm.snr_estimator percentile grades every probe on its worst sub-block, hsp_set_snr_estimator.  Not here, and not in
 * Qt's live link either: MSG_BAND renegotiation, off by default and absent from ofdm_hs, and the trial at 44.1 kHz, as
 * Qt's link probes at its own rate only.
 */
#ifndef NE0K_HS_LINK_H
#define NE0K_HS_LINK_H
#include "hs_probe.h"
#include "cca.h"
#include "hs_msg.h"

typedef struct {
    hsp_cfg probe;                       /* the OFDM page: n_fft, cp, band (asked), pilot, probe s, meas, margin, bits */
    int     initiator;                   /* 1 initiator, 0 responder (resolve auto with hsl_role_auto)     */
    int     hs_retries;
    double  wait_probe_s, wait_msg_s, hs_timeout_s, poll_s;
    double  amplitude, carrier_db;
    int     ignore_busy, keyup_tone;
    double  keyup_lead_s, keyup_hz;      /* general.keyup_lead_s, general.keyup_tone_hz                     */
    /* the data plane once up (OfdmConfig link fields) */
    int     mode;                        /* HSL_MODE_*                                                      */
    int     sender;                      /* oneway / stream / arq: 0 initiator, 1 responder, 2 both         */
    int     node_id, peer_id, chunk_bytes, retries;
    /* 1: an ad hoc pair, peer_id 15 until the peer is heard: the first good frame from another station, to us or to
       anyone, sets peer_id to its sender; from then on our frames go to it and frames from other stations are ignored */
    int     learn_peer;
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
    /* ofdm.rate_cap robustlink: every handshake message at G = 1, and an arq link carries each frame as one RobustLink
       message (hs_msg type 14, G = 1) of at most chunk_bytes instead of OFDM chunks on the negotiated tables.  c89 only */
    int     rl_cap;
    /* ofdm.power_save: 1 = the data plane's listeners decode only the level bursts over carrier_db, the squelch for LINE
       connections; 0 = they search every sample for the plane's preamble, at any level */
    int     power_save;
    /* ofdm.rate_cap auto: an arq link whose weaker negotiated table carries fewer than rl_auto_bits bits a data symbol,
       or holds no carrier at all, comes up on the RobustLink plane as rl_cap does; a richer one keeps the tables.
       Both ends hold the same two tables, so both decide alike.  Handshake messages keep the rate ladder */
    int     rl_auto, rl_auto_bits;
    /* ofdm.fade_misses, with rl_auto: an arq link on the tables whose DATA frame goes fade_misses sends without an ACK
       moves to the RobustLink plane for the rest of the link and polls the peer with a fallback frame; an end on the
       tables also searches for RobustLink preambles and follows when it hears its peer there.  0 = off.  Links with
       tx_window_chunks stay on the tables */
    int     fade_misses;
    /* ofdm.frame_ms, FRAME_TIMING.md 3.2: above 0 the link sizes each direction's chunks to this much data-symbol air
       from the agreed tables instead of chunk_bytes, both ends alike with no message, again at every table change.
       Half, oneway and arq links then carry the v2 frame header, ql_frame.h qlf_pack2, up to QLF_MAX_DATA2 a frame;
       a stream link keeps its own body.  Full duplex and bcast keep their frames and size their chunks, chunk_bytes
       to FD_MAX_CHUNK 4096 B, again at every table change; a full chunk packs as many frames as fit, so a queued
       piece still fits after a table change.  An arq link with a carrier schedule or tx_window_chunks sizes each
       direction's chunk once on its table, at most 256 B, frames keeping the 6-byte header.  Both ends must set the
       same value; c89 only.  0 = chunk_bytes */
    double  frame_ms;
    /* ofdm.frame_max_ms / frame_min_bytes, with frame_ms: a chunk grows up to frame_max_ms to carry frame_min_bytes
       of data after its header; past that the floor loses and the log says so.  A half window caps both */
    double  frame_max_ms;
    int     frame_min_bytes;
    /* the split probe, PLUTO_ISM.md option 1, c89 only: above 0 and under the whole probe's air, the handshake probe
       goes as several shorter probes of at most this many seconds each, lead included, each its own burst, together
       at least probe_duration_s of measurement.  main.c sets it from the TX rules' burst limit.  A receiver joins short
       probes by itself whatever this is, so it needs no setting.  0 = the whole probe in one burst */
    double  probe_burst_s;
    /* ofdm.half_reprobe, c89 only, both ends: a half link's receiver asks with PRQ1 for a probe every reprobe_s, or
       reprobe_off_s while a carrier the handshake loaded is at 0; the sender gives its next windows to the probe in
       parts that each fit a window, and the receiver joins them, takes their value only for carriers now at 0, at
       most reprobe_bits, and sends that as the next TBL1.  The way back up for carriers the data can no longer
       measure.  0 = off, half keeps raising loaded carriers from the data only */
    int     half_reprobe;
} hsl_cfg;

#define HSL_MODE_HALF   0
#define HSL_MODE_ONEWAY 1
#define HSL_MODE_OTHER  2                /* a link type the c89 build does not have: handshake only            */
#define HSL_MODE_FULL   3                /* full duplex: fdd or ec, the continuous carrier and sliding window   */
#define HSL_MODE_STREAM 4                /* one burst per send, length + CRC, delivered while it plays          */
#define HSL_MODE_ARQ    5                /* stop-and-wait bursts, ACK frames                                    */
#define HSL_MODE_BCAST  6                /* continuous broadcast carrier, one sender, lossy                     */
#define HSL_MAX_SEND    4096             /* one send() payload (oneway splits it into frames of capacity bytes) */
#define HSL_MAX_STREAM  65536L           /* one send() on a stream link: one burst with a 4-byte length, any size */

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
    /* bcast sender: bytes fed and not yet in a chunk, and the payload one chunk carries; 0 before the link is up */
    long   bcast_backlog;
    int    bcast_chunk;
    /* arq with tx_window_chunks: windows reserved (sender) / taken (receiver), chunks streamed again */
    long   rsv_windows, rsv_resent;
    /* carrier schedule: scores loaded, the next step of each direction, frames decoded on a score step */
    int    mel_tx_on, mel_rx_on, mel_tx_len, mel_rx_len;
    long   mel_tx_n, mel_rx_n, mel_rx_frames;
    double last_activity;                /* the last frame from the peer (hub polls: an answering client)        */
    int    rl_plane;                     /* 1: data frames ride RobustLink messages: rl_cap on an arq link         */
    long   peer_frames;                  /* good frames from the peer, to us or to anyone: the peer is on the air  */
    int    probe_n;                      /* the peer's handshake probes graded here; the newest one's figures:     */
    int    probe_active, probe_data;     /* usable carriers of the data carriers                                   */
    double probe_snr_db, probe_isi_db;   /* median SNR; ISI ceiling, -999 when the probe gave none                 */
    int    probe_has_ppm;                /* the newest probe's clock offset: hsp_clock_ppm gave one                */
    double probe_ppm;                    /* the peer's sample clock against ours, ppm                              */
    int    tx_active, rx_active;         /* once up: carriers our TX table and the peer's load                     */
    double capture_s;                    /* the capture window: the longest span a decode reads, s                 */
    /* re-probe, full duplex and half with half_reprobe.  As receiver: requests sent, repeats included; probes heard
       and merged; requests given up after PRQ_SENDS tries; carriers the probes brought back.  As sender: requests
       answered with a whole probe, and the window parts played on a half link */
    long   reprobe_asks, reprobe_heard, reprobe_lost, reprobe_back, reprobe_answered, reprobe_parts_tx;
    int    reprobe_out;                  /* 1: a request of ours waits for its probe                               */
    int    reprobe_tx_left;              /* half: parts of the peer's request still to play                        */
} hsl_status;

typedef struct hsl hsl;

void hsl_defaults(hsl_cfg *c);                       /* the Qt OfdmConfig defaults                             */
int  hsl_role_auto(int node_id, int peer_id);       /* 1 = initiator                                          */
hsl *hsl_new(const hsl_cfg *c, const hsl_io *io, char *err, int errlen);
void hsl_set_ram(long bytes);                       /* physical memory, for hsl_new's check; 0 = no check        */
/* the link's handshake-message geometry, which id_mode ofdm builds and hears MSG_IDENT on, and scale_hs_tx of a
   message burst at the link's amplitude */
hsm *hsl_msgs(hsl *h);
void hsl_msg_scale(hsl *h, double *d, long n);
void hsl_free(hsl *h);
void hsl_start(hsl *h, double now);
void hsl_feed(hsl *h, const float *x, long n, int muted);  /* receive stream; muted: this block is our own TX, muted */
int  hsl_poll(hsl *h, double now);                  /* HSL_RUNNING / HSL_UP / HSL_FAILED                      */
void hsl_get(const hsl *h, hsl_status *s);
int  hsl_peer(const hsl *h);               /* the peer id: c.peer_id, or the one learn_peer heard; 15 = none yet */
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
/* half: the station ID's window slot (_window_id).  slot(u, &n) hands over the ID on its own, malloc'd, levelled, with
   no key-up lead, when one is due, else 0; sent(u, n, why) books it as sent.  An ID longer than one window's slot goes
   as an IDX1 control frame, then the ID over the windows it names; the peer skips them.  Unset: no window ID. */
void hsl_set_ident(hsl *h, float *(*slot)(void *u, long *n), void (*sent)(void *u, long n, const char *why), void *u);
/* the in-frame station ID, ham.link_id frame: due(u, call, 0) > 0 with the callsign in call when one is due, and
   due(u, call, 1) once the link has framed it; heard(u, call) for an IDN1 frame from the peer.  NULL due = none */
void hsl_set_ident_frame(hsl *h, int (*due)(void *u, char *call, int take), void (*heard)(void *u, const char *call), void *u);
/* half, _is_ident: heard(u, x, n) is 1 when an undecodable window's capture x[n] holds another station's ID burst, CW,
   ASCII or the OFDM ID, behind a key-up lead or none; that window is then neither graded nor logged as a failed
   frame.  Unset: every undecodable window is graded. */
void hsl_set_is_ident(hsl *h, int (*heard)(void *u, const double *x, long n), void *u);
/* the ISM TX rules, asked before every burst keys up, as Session.tx_hold_s: clear(u, dur, &wait, why, cap) returns 1
   with wait = 0 to go or the hold in s, 0 when the rules refuse it outright.  A hold waits off every airtime timer
   and a half window it would overrun is skipped; a refused frame is never counted as sent.  Unset: no rules. */
void hsl_set_gate(hsl *h, int (*clear)(void *u, double dur, double *wait, char *why, int cap), void *u);
long hsl_tx_refused(const hsl *h);
/* ofdm.frame_ms on an up link: the chunk bytes each direction derived and its rate, bit/s: of the data symbols before
   the preamble and gaps, or on full, bcast, schedule and window links the payload over the chunk's whole air.  0 when
   frame_ms is off or the link is not up */
int  hsl_frame_info(const hsl *h, int *tx_bytes, int *rx_bytes, double *tx_bps, double *rx_bps);
/* responder: may(u) says whether a probe heard now belongs to this link, OfdmLink.rx_gate.  Probes carry no node id, so
   while it says no the responder discards what it heard waiting for the probe.  Unset: every probe is ours. */
void hsl_set_rx_gate(hsl *h, int (*may)(void *u), void *u);
/* SerialBridge: the data port's serial.retries in place of ofdm.retries while it is open, from the next send on */
void hsl_set_retries(hsl *h, int n);
int  hsl_id_ext_windows(double need, double window_s, double guard_s);   /* windows an ID slot adds */

/* the call-state trace, for the event log's call flow and state chart: every link, made before or after the call,
   reports to fn with its node id, peer id and role.  kind and a, b:
     HSL_TR_START    a "initiator" or "responder"           the handshake begins
     HSL_TR_STATE    a the state left, b the state entered    hsl_state_name names, then "done" or "failed"
     HSL_TR_TIMEOUT  a the state whose timer ran out
     HSL_TR_TX       a what keyed up: PROBE, a message name, or a data frame as the log names it
     HSL_TR_RX       a what was decoded from the peer
     HSL_TR_UP       a "" or "preset": the data plane is up
     HSL_TR_FAIL     a the reason
   NULL fn turns it off. */
#define HSL_TR_START   'B'
#define HSL_TR_STATE   'S'
#define HSL_TR_TIMEOUT 'O'
#define HSL_TR_TX      'T'
#define HSL_TR_RX      'R'
#define HSL_TR_UP      'U'
#define HSL_TR_FAIL    'F'
typedef void (*hsl_trace_fn)(void *u, int node, int peer, int initiator, int kind, const char *a, const char *b);
void hsl_set_trace(hsl_trace_fn fn, void *u);

#endif
