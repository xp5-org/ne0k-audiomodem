/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_link.c -- see hs_link.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "hs_link.h"
#include "batstore.h"
#include "hs_msg.h"
#include "ofdm_hs.h"
#include "ql_frame.h"
#include "dx_filt.h"
#include "dx_ec.h"
#include "ofdm_cfg.h"
#include "ofdm_fdd.h"
#include "mel.h"

#if OFDM_HS_BAT_MAX < HSW_MAX_BYTES
#error "build with -DOFDM_HS_BAT_MAX=1544 (HSW_MAX_BYTES): ofdm_hs.c must hold a raw table of every geometry"
#endif

#define OWN_GAP_S     1.2        /* ofdm_link.OWN_GAP_S  */
#define TX_TAIL_S     0.3        /* _play: sink tail     */
#define DEFER_S       15.0       /* _send_hs: never talk over the peer's tail */
#define BUSY_LOOK_S   0.4        /* _air_busy            */
#define CS_BATCH      4096       /* session.CS_BATCH: samples per carrier-sense detector push */
#define MAX_DECODE_S  60.0       /* the capture window at most: a 245 B message at G = 1 and its lead */
#define MIN_DECODE_S  4.0
#define NQ            8
#define DEFER_AIR_S   40.0       /* _defer_for_air max_s */
#define LV_HIST       100        /* LevelFloor: hist_s 5 / win_s 0.05 */
#define LV_WARM       20         /* 1 s of room before the floor counts */
#define LV_HOLD       240        /* LEVEL_HOLD_S 12 / 0.05: over the threshold longer than any burst = the room (hold_s) */
#define DEFER_LOOK_S  0.6
#define LISTEN_S      0.25       /* _listen's poll       */
#define BLK_S         0.05       /* _bursts: 50 ms RMS gate */
#define GF_MAX        64         /* preamble starts the gate-free scan keeps */
#define FB_MAX        8          /* RobustLink starts the table plane's fade search keeps */
#define FBK_LEN       6          /* the fallback poll: "FBK1", the cut frame's seq, the seq xor 0xA5 */
/* table change during the link (ofdm_link.py TABLE_SENDS / TBL_MAGIC, linktable.py) */
#define TABLE_SENDS   4
#define MEL_CACHE     8          /* score steps with a receive decoder kept                                   */
#define MEL_LEAD_S    0.015      /* _PhraseDem.LEAD_S: a chunk's decode opens this far before its preamble    */
#define TABLE_KEEP    3          /* tables sent, not yet seen in use: decode candidates (ofdm_link.TABLE_KEEP) */
#define TBL_HDR       7          /* "TBL1" + gen u8 + crc16 of the replaced table u16 BE */
/* half: a station ID longer than one window's slot, ofdm_link.py IDX_MAGIC: the sender's window carries an IDX1
   control frame, the data of an ACK-type frame: "IDX1" + windows added u8 + crc16 of both u16 BE.  The ID follows
   OWN_GAP_S after it and runs on through that many windows, as few as hold it; both ends skip them.  The turn after
   the slot follows from the window parity: an odd count costs the peer one turn and the sender keeps its next window. */
#define IDX_LEN         7
#define IDX_MAX_WINDOWS 8
/* a station ID inside the link's own framing, ham.link_id frame: a control frame whose data is "IDN1" + the callsign,
   1-12 of A-Z 0-9 / -, + crc16 of the callsign u16 BE.  It rides the negotiated tables in every link type: half sends
   it as its window frame, carrying our ACK as a TBL1 does; full puts it in a chunk in place of a filler; arq sends it
   as a frame of its own before the next DATA, with no ACK awaited; bcast sends it as a chunk whose length field has
   BCAST_ID set.  The receiver logs the callsign and never delivers the frame. */
#define IDN_MAX   (4 + HSM_IDENT_MAX + 2)
#define BCAST_ID  0x8000
#define TRK_MARGIN_DB 3.0        /* linktable.MARGIN_DB    */
#define TRK_HEADROOM  50.0       /* linktable.HEADROOM_PCT */
#define TRK_HISTORY   4          /* linktable.HISTORY      */
#define TRK_UP_HYST_DB 3.0       /* linktable.UP_HYST_DB: a step up clears the next floor by this much more */
/* full duplex (ofdm_link.py) */
#define EC_LOG_S       10.0      /* one progress line per this long        */
#define STREAM_STALL_S 3.0       /* quiet that ends a stream               */
#define TBF_HDR        6         /* "TBF1" + gen + index << 4 | count      */
#define TBF_MAX        15
#define PRQ_SENDS      3         /* a re-probe request, this many times while no probe is heard */
#define DX_WIN         64        /* ec_window at most                      */
#define DX_Q           (HSL_MAX_SEND / 4 + 8)   /* pieces queued, not numbered yet */
#define DX_MAX_FRM     64
#define STA_MAX        100       /* RSV1 / STA1: chunk numbers per status, chunks per window at most */
#define RSV_LEN        18        /* "RSV1" + <HHIIH> wid, chunks, first step, bytes, crc16 of the bytes */
#define BCAST_HDR      2         /* bcast chunk length prefix              */
#define FD_MAX_CHUNK   4096      /* frame_ms on a full or bcast link: the longest chunk, bytes */
#define BCAST_IDLE_S   10.0      /* bcast sender: unkey after this long with nothing queued */
#define BCAST_BACKLOG_S 20.0     /* bcast sender: older queued bytes beyond this much air time are dropped */
#define BCAST_LOG_S    10.0      /* bcast: one progress line per this long */

/* data TX engine phases (_defer_for_air, keyup, _play) */
#define DP_NONE  0
#define DP_DEFER 1
#define DP_GAP   2
#define DP_PLAY  3
#define DP_TAIL  4
/* oneway sender steps (_send_oneway) */
#define OW_PRE0  1
#define OW_PRE1  2
#define OW_PRE2  3
#define OW_PIECE 4
#define OW_AFTER 5
#define OW_TX    6

#define PH_NONE  0
#define PH_DEFER 1
#define PH_PLAY  2
#define PH_TAIL  3

typedef struct { int kind, mtype; unsigned proof; int blen; unsigned char body[OFDM_HS_BAT_MAX]; } hsl_act;

struct hsl {
    hsl_cfg c;
    hsl_io io;
    cca    *cs;                          /* the signal detector (carrier_sense symbol / carrier_detect signal), or 0 */
    unsigned char *cs_fl;                /* bursts(): one flag per 50 ms block of the capture                  */
    float  *cs_buf;                      /* Session CS_BATCH: the detector is fed in pushes of >= 4096 samples */
    long    cs_n, cs_cap;
    /* level carrier sense: Qt LevelFloor(0.05, carrier_db, carrier_margin_db) fed by _Capture._level_feed */
    double lv_hist[LV_HIST], lv_floor, lv_acc;
    int lv_n, lv_pos, lv_have, lv_busy, lv_win, lv_cnt, lv_muted, lv_run;
    hsp *pr;
    hsp *pr_seg;                                        /* the split probe: one part, seg_k of them, seg_i the next */
    int seg_k, seg_i;
    double *acc_lin;                                    /* the receiver's join: linear SNR x symbols, per carrier  */
    int acc_syms, acc_n;
    long acc_last;                                      /* the stream index where the last joined part ended       */
    hsm *ms;
    ofdm_hs sm;
    int tr_last;                         /* the handshake state the trace last reported, -1 none */
    int fs, started, state, phase, sensed;
    double t0, start_at, last_poll, t_turn, defer_until, tail_until, go_end, own_end;
    long listen, n, keep;
    long cwin;                           /* samples a decode reads at most: the window; keep is cwin + MIN_DECODE_S */
    int win_msg;                         /* the longest handshake message hsl_new sized the window and txbuf for, B */
    double win_want;                     /* seconds asked for by data_up or a reservation, applied in hsl_poll */
    const char *win_why;
    float *ring;
    double *lin;
    float *txbuf;
    long txcap;
    hsl_act q[NQ];
    int nq;
    hsl_status st;
    double probe_ratio;
    long   id_end;                  /* capture index past the last MSG_IDENT logged: the same ID is never logged twice */
    /* data plane (OfdmLink once up) */
    qlf *qf;
    qlf_rx rx;
    double epoch, ref_t;
    long ref_n, hs_rx_end;
    int dph, dfa_stage, tx_defer, tx_kind;
    double dfa_end, dfa_until, d_tail_until;
    long tx_n;
    char tx_what[240];
    int tx_seq, rx_next;
    /* oneway */
    unsigned char sbuf[HSL_MAX_STREAM];                 /* the send: HSL_MAX_SEND, a stream link HSL_MAX_STREAM */
    int slen, spos, ow;
    double ow_until;
    long scan;
    double last_listen;
    /* gate-free receive, ofdm.power_save off: preamble starts found on the data plane, the end of what was searched,
       the plane they belong to; on the RobustLink plane, each start's decode attempts so far */
    long gf_st[GF_MAX];
    int gf_try[GF_MAX], gf_n, gf_rl;
    long gf_scanned;
    long gf_pend[GF_MAX];                               /* data plane: starts found whole whose chunk is not all heard */
    int gf_np;
    const void *gf_plane;
    int listener;
    /* half */
    int k, mine, owe_ack, resend_go, pend, pend_len, inflight, if_seq, if_sends, if_len, if_ack, tx_seq_shown, tx_len_shown;
    unsigned char pend_data[QLF_MAX_DATA2], if_data[QLF_MAX_DATA2];
    /* table change during the link (half): the grader (RxTableTracker), our update for the peer's TX not seen in
       use yet (its table, wire bytes, generation, sends, and a decoder for it), the rest of a split payload */
    qlf_cfg qc;
    int trk, n_hist, have_prev, tbl_due, tail_len, n_pend, tx_tbl;
    int p_gen[TABLE_KEEP], p_sent[TABLE_KEEP], p_len[TABLE_KEEP];          /* the candidates, newest first */
    int p_bat[TABLE_KEEP][HSW_MAX_CARRIERS];
    unsigned char p_wire[TABLE_KEEP][HSW_MAX_BYTES];
    qlf *p_qf[TABLE_KEEP];
    int trk_bat[HSW_MAX_CARRIERS], trk_new[HSW_MAX_CARRIERS];              /* RxTableTracker.bat, a new table */
    unsigned char tail_data[QLF_MAX_DATA2];
    qlf_q *qq;
    double *hist_err, *hist_ref, *prev_snr, *trk_snr;    /* TRK_HISTORY x n, TRK_HISTORY x n, n, n */
    double t_change;                                    /* RxTableTracker.t_change: the last table asked for (ramp) */
    int prev_lost;                                      /* RxTableTracker._prev_lost (full duplex: chunks lost) */
    double p_t[TABLE_KEEP];                             /* full duplex: when the candidate was last sent, -1 none */
    /* ---- full duplex (mode full): _setup_duplex / _setup_ec, _ec_tx, _ec_listen ---- */
    qlf_cfg qc_tx, qc_rx;                               /* our TX band / the peer's (fdd: the sub-bands)      */
    int have_filt;                                      /* fdd: _filt (own band rejected before decoding)      */
    dxf filt;
    double *fwork;
    long fwcap;
    struct dx_ec *ec;
    hsp *pr_tx, *pr_rx;                                 /* the probe on our TX band / on the peer's (re-probe) */
    double probe_ratio_tx;
    double duty_mine;                                   /* _ec_duty_mine                                       */
    /* _ec_tx */
    int dx_started, cseq, dx_gen;
    long n_one;
    double credit, duty, t_txlog;
    long tot_data, tot_fill, tot_table;
    /* the sliding window: queued pieces, then numbered and in flight (oldest first) */
    struct dxp { int seq, len, sends, box; double sent; unsigned char d[QLF_MAX_DATA]; } dq[DX_Q], win[DX_WIN];
    int dq_head, dq_n, nwin, box_id, box_left, box_ok, box_open;
    int have_rtt;
    double srtt, rttvar;
    unsigned char rxb_have[256];
    int rxb_len[256];
    double rxb_t[256];
    unsigned char rxb[256][QLF_MAX_DATA];
    /* TBL1 pieces still to go, one per chunk; TBF1 reassembly (the newest 4 generations) */
    unsigned char tblq[TBF_MAX][QLF_MAX_DATA];
    int tblq_len[TBF_MAX], n_tblq, tblq_pos;
    char tbl_what[64];
    struct { int gen, n, cnt, len[TBF_MAX]; unsigned char have[TBF_MAX]; unsigned char part[TBF_MAX][QLF_MAX_DATA]; } tbf[4];
    int n_tbf;
    /* _ec_listen */
    int ls_on, ls_last;
    long ls_frm, ls_scan, ls_chunks, ls_data, ls_lost, rx_len;
    double ls_tpoll, ls_tgot, ls_tlog, last_ls;
    qlf_frm *frm;                                       /* DX_MAX_FRM per table, plus the refills              */
    /* re-probe (PRQ1) */
    int prq_on, prq_req, prq_sends, prq_due, prq_id, probe_go, probe_done;
    hsp *pr_win;                                        /* half re-probe: one part that fits a window, 0 = the whole */
    int hp_k, hp_i, hp_rid, hp_ready;                   /* its parts, the next one, the request id it answers     */
    double prq_t, prq_tried, probe_t, hold_until;
    long prq_i0;
    int neg_rx[HSW_MAX_CARRIERS];
    /* ---- stream (_listen(stream=True) / _stream_step) ---- */
    int st_on, st_next, st_bad;
    long st_a, st_frm, st_total, st_got, st_sent;      /* total: 4 + len + 2 once the length is in, else -1 */
    unsigned st_crc;
    unsigned char st_hdr[4], st_tail[2];
    double st_tpoll;
    long rxf_until;                                     /* _Capture.rx_until: decoding a frame of ours up to here */
    qlf_frm *sfrm;
    unsigned char *sout;                                /* one poll's new bytes: the on_data piece            */
    unsigned char *sbig;                                /* frame_ms chunks over 256 B: SFRM_MAX of rx_cb each   */
    int rx_cb, tx_cb, s_cap;                            /* the data plane's chunk sizes; sout / sbig sized for */
    int fm_tx_syms, fm_rx_syms;                         /* frame_ms: data symbols of each direction's chunk, 0 off */
    int fm;                                             /* frame_ms on a half, oneway or arq link: v2 frames      */
    int fd;                                             /* frame_ms on a full or bcast link: chunks sized in time,
                                                           a full chunk packing as many frames as fit           */
    int fsch;                                           /* frame_ms on an arq link with a carrier schedule or
                                                           tx_window_chunks: each direction's chunk sized once  */
    unsigned char *fd_big;                              /* their RX chunks over 256 B, FD_MAX_CHUNK a slot       */
    int fd_slots;
    unsigned char fd_body[FD_MAX_CHUNK], fd_pad[FD_MAX_CHUNK];   /* one TX chunk: its frames, then padded */
    unsigned char *fm_big;                              /* their RX body when the RX chunk is over 256 B          */
    long fm_big_cap;
    const unsigned char *rx_from;                       /* where the last decode left the frame body, 0 rx.body    */
    double fm_sym_s;                                    /* one OFDM symbol, s                                  */
    /* ---- arq: _send_arq stop-and-wait, _listen_full, deliver ---- */
    int aq, aq_attempt, aq_seq, aq_len, aq_acked, aq_owe, aq_acking;
    double aq_until, aq_gap_until;
    unsigned long aq_rng;
    /* ofdm.fade_misses: the RobustLink starts the table plane's listener also found, the end of that search and of the
       last frame decoded from it; fb_heard: the last decode was a frame from the peer to us; fb_poll: the frame in
       flight is longer than a RobustLink frame, so the fallback poll goes in its place; fb_lack: the peer's ACK says
       that frame never arrived */
    long fb_st[FB_MAX], fb_scanned, fb_done;
    int fb_try[FB_MAX], fb_n, fb_heard, fb_poll, fb_lack;
    /* ---- bcast: _bcast_tx (the feed, the keying) / _listen_bcast (the ls_* fields above) ---- */
    unsigned char *bfeed;
    long bfeed_n, bfeed_max, bfeed_cap, bc_n1;
    int bc_keyed, bc_seq, bc_dfa;
    double bc_tdata, bc_tlog, bc_dfa_end, bc_dfa_until;
    long bc_tot_data, bc_tot_fill, bc_tot_chunks;
    /* ---- arq TX window reservation (tx_window_chunks): _send_rsv / _rsv_window (sender), _on_rsv_ctrl / rx_window
       (receiver), the control frame queued for the TX (_rsv_send_ctrl) ---- */
    int rv_id, rv_wid, rv_n, rv_tries, rv_reserved, rv_sta_have, rv_sta_n, rv_ntodo, rv_first;
    int rv_sta[STA_MAX], rv_todo[STA_MAX];
    long rv_len, rv_step0;
    unsigned rv_crc;
    double rv_until, rv_air;
    int rr_on, rr_wid, rr_n, rr_done, rr_nexp;
    int rr_exp[STA_MAX];
    long rr_nbytes;
    unsigned long rr_step0;
    unsigned rr_crc;
    unsigned char rr_have[STA_MAX];
    unsigned char *rr_got;                              /* STA_MAX chunks of chunk_bytes                        */
    int rc_pend, rc_len, rc_txing;
    unsigned char rc_buf[64 + 2 * STA_MAX];
    /* ---- carrier schedule (mel.h): the two scores, the step counters (_mel_tx_n / _mel_rx_n / _mel_rx_prev), the
       step a frame in flight began on, and receive decoders per score step (_mel_dems) ---- */
    mel *mtx, *mrx;
    long mel_tx_n, mel_rx_n, mel_rx_prev, aq_step, mel_air;  /* mel_air: the longest receive-score chunk  */
    long mel_rx_hit;                     /* the step the phrase frame just decoded began on, or -1          */
    struct { long step; qlf *q; long air; } mc[MEL_CACHE];
    int mc_next;
    qlf_frm *mfrm;
    /* ---- hsl_send_once ---- */
    int once, once_seq, once_ack, once_len, rx_src, rx_dst;
    unsigned char once_d[QLF_MAX_DATA2];
    /* ---- the station ID's window slot, _window_id, and the TX rules: hsl_set_ident, hsl_set_gate ---- */
    float *(*id_slot)(void *u, long *n);
    void (*id_sent)(void *u, long n, const char *why);
    void *id_u;
    int (*gate_clear)(void *u, double dur, double *wait, char *why, int cap);
    void *gate_u;
    int (*rx_may)(void *u);                            /* hsl_set_rx_gate                                    */
    void *rx_may_u;
    float *id_pcm;                                      /* the ID to play once the IDX1 frame is out          */
    long id_n, tx_refused;
    int id_phase, id_ext, id_refused, id_warned, ext_rx, ext_wait, gate_said, last_refused;
    int id_prev;                                        /* an ID slot since our last window frame             */
    int (*id_frame)(void *u, char *call, int take);     /* hsl_set_ident_frame: an in-frame ID is due         */
    void (*id_frame_heard)(void *u, const char *call);
    void *id_fu;
    int (*is_ident)(void *u, const double *x, long n);  /* hsl_set_is_ident                                   */
    void *is_ident_u;
    double ext_from, ext_end;
    long mem;                                           /* counted in hsl_live_bytes                          */
};

/* hsl_set_ram: links started together may fill at most three quarters of it; 0 = unknown, no limit */
static long hsl_ram, hsl_live_bytes;
void hsl_set_ram(long bytes) { hsl_ram = bytes; }

static void lg(hsl *h, const char *s) { if (h->io.log) h->io.log(h->io.u, s); }

static hsl_trace_fn tr_fn;                       /* hsl_set_trace: one hook for every link */
static void *tr_u;
void hsl_set_trace(hsl_trace_fn fn, void *u) { tr_fn = fn; tr_u = u; }
static void tr(hsl *h, int kind, const char *a, const char *b)
{
    if (tr_fn) tr_fn(tr_u, h->c.node_id, hsl_peer(h), h->c.initiator, kind, a ? a : "", b ? b : "");
}

/* room around a burst in the window: the peer's keyup lead, the floor a decode waits for, a poll or two of lag */
static double win_pad(const hsl *h) { return (h->c.keyup_lead_s > 0.0 ? h->c.keyup_lead_s : 0.0) + MIN_DECODE_S + 2.0; }

/* the capture window: a decode reads at most win samples, the ring keeps win plus the MIN_DECODE_S floor.  hsl_new
   sizes it to the longest burst the handshake can bring; win_want asks for more and hsl_poll applies it, since a
   caller may still be reading h->lin; never more than MAX_DECODE_S */
static void win_want(hsl *h, double secs, const char *why)
{
    if (secs > MAX_DECODE_S) secs = MAX_DECODE_S;
    if ((long)(secs * h->fs) + 16 > h->cwin && secs > h->win_want) { h->win_want = secs; h->win_why = why; }
}

/* widen the window to secs, the ring keeping its history; when memory does not allow it the window stays, and a
   decode sees the newest part of a longer span, as it sees the newest MAX_DECODE_S */
static void win_apply(hsl *h)
{
    double secs = h->win_want;
    long w = (long)(secs * h->fs) + 16, nk, extra, k, lo;
    float *r;
    double *l;
    unsigned char *f = 0;
    char s[260];
    h->win_want = 0.0;
    if (w <= h->cwin) return;
    nk = w + (long)(MIN_DECODE_S * h->fs);
    extra = (nk - h->keep) * (long)sizeof(float) + (w - h->cwin) * (long)sizeof(double);
    if (hsl_ram > 0 && hsl_live_bytes + extra > hsl_ram / 4 * 3) {
        sprintf(s, "capture window stays at %.1f s: %.1f s for %s needs %.1f MB more, over 3/4 of this machine's %.0f MB",
                (double)(h->cwin - 16) / h->fs, secs, h->win_why, extra / 1048576.0, hsl_ram / 1048576.0);
        lg(h, s);
        return;
    }
    r = (float *)calloc((size_t)nk, sizeof(float));
    l = (double *)malloc(sizeof(double) * (size_t)w);
    if (h->cs_fl) f = (unsigned char *)malloc((size_t)(nk / h->lv_win + 2));
    if (!r || !l || (h->cs_fl && !f)) {
        free(r); free(l); free(f);
        sprintf(s, "capture window stays at %.1f s: out of memory for %.1f s", (double)(h->cwin - 16) / h->fs, secs);
        lg(h, s);
        return;
    }
    lo = h->n - h->keep;
    if (lo < 0) lo = 0;
    for (k = lo; k < h->n; k++) r[k % nk] = h->ring[k % h->keep];
    sprintf(s, "capture window %.1f -> %.1f s: %s", (double)(h->cwin - 16) / h->fs, secs, h->win_why);
    free(h->ring); free(h->lin);
    h->ring = r; h->lin = l;
    if (f) { free(h->cs_fl); h->cs_fl = f; }
    h->keep = nk; h->cwin = w;
    h->mem += extra; hsl_live_bytes += extra;
    h->st.capture_s = secs;
    lg(h, s);
}

void hsl_defaults(hsl_cfg *c)
{
    memset(c, 0, sizeof *c);
    hsp_defaults(&c->probe);
    c->initiator = 1; c->hs_retries = 2;
    c->wait_probe_s = 40.0; c->wait_msg_s = 40.0; c->hs_timeout_s = 300.0; c->poll_s = 0.5;
    c->amplitude = 0.3; c->carrier_db = -55.0; c->ignore_busy = 0; c->keyup_tone = 0; c->keyup_lead_s = 2.0; c->keyup_hz = 1000.0;
    c->mode = HSL_MODE_HALF; c->sender = 0; c->node_id = 1; c->peer_id = 15; c->learn_peer = 0; c->chunk_bytes = 32; c->retries = 3;
    c->window_s = 5.0; c->guard_s = 1.0; c->gap_s = 1.0; c->hang_s = 0.6; c->table_adapt = 1;
    c->table_fall_s = 0.0; c->table_rise_s = 10.0;
    c->carrier_margin_db = 10.0;
    c->duplex = 0; c->ec_taps = 256; c->ec_window = 32; c->duplex_split = 0; c->duplex_guard_hz = 600.0;
    c->share = 0.5; c->share_strict = 0; c->ack_wait_s = 8.0; c->stream_poll_s = 1.0;
    c->reprobe_s = 60.0; c->reprobe_off_s = 15.0; c->reprobe_bits = 6;
    c->schedule_step_carriers = 4; c->schedule_boost_db = 12.0;
    c->rl_auto_bits = 32; c->fade_misses = 2; c->frame_ms = 0.0; c->frame_max_ms = 4000.0; c->frame_min_bytes = 16;
}

int hsl_role_auto(int node_id, int peer_id) { return node_id < peer_id; }
int hsl_peer(const hsl *h) { return h ? h->c.peer_id : 15; }

const char *hsl_state_name(int s)
{
    static const char *nm[] = { "idle", "i_wait_probe", "r_wait_probe", "r_wait_ack", "i_wait_bat", "i_wait_go",
                                "r_linger", "done", "failed" };
    return s >= 0 && s <= 8 ? nm[s] : "?";
}

static const char *msg_name(int t)
{
    static const char *nm[] = { "?", "BAT_REPORT", "BAT_ACK", "GO", "RETRY", "FIN", "BAND", "ANNOUNCE", "BLOCKOUT_REQ",
                                "BLOCKOUT_END", "BAT_TABLES", "BEACON", "HUB", "IDENT" };
    return t >= 1 && t <= 13 ? nm[t] : "?";
}

/* the trace: the handshake state now, when it differs from the last one reported */
static void tr_sync(hsl *h)
{
    if ((int)h->sm.state == h->tr_last) return;
    tr(h, HSL_TR_STATE, h->tr_last >= 0 ? hsl_state_name(h->tr_last) : "", hsl_state_name((int)h->sm.state));
    h->tr_last = (int)h->sm.state;
}

/* PLUTO_ISM.md option 1: the whole probe's air over probe_burst_s splits it into parts that each fit, every part a
   whole short probe with its own preamble, enough parts for probe_duration_s of measurement in all */
static void split_probe_setup(hsl *h)
{
    double lead = h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? h->c.keyup_lead_s : 0.0, room, ps;
    long full = hsp_tx_len(h->pr);
    char e[200], s[300];
    hsp_cfg pc;
    int k, n;
    h->pr_seg = 0; h->seg_k = 0; h->seg_i = 0;
    if (h->c.probe_burst_s <= 0.0 || (double)full / h->fs + lead <= h->c.probe_burst_s) return;
    room = h->c.probe_burst_s - lead - 0.05;
    pc = h->c.probe;
    for (ps = room, k = 0; ps > 0.05 && k < 400; ps -= 0.05, k++) {   /* the longest part that fits the burst */
        pc.probe_s = ps;
        hsp_free(h->pr_seg);
        h->pr_seg = hsp_new(&pc, h->cwin, e, (int)sizeof e);
        if (h->pr_seg && (double)hsp_tx_len(h->pr_seg) / h->fs <= room) break;
    }
    n = h->pr_seg ? hsp_full_syms(h->pr_seg) : 0;
    if (!h->pr_seg || n < 12 || (double)hsp_tx_len(h->pr_seg) / h->fs > room) {
        sprintf(s, "split probe: a burst of %.2f s holds too few probe symbols; the whole probe goes, the TX rules may refuse it",
                h->c.probe_burst_s);
        lg(h, s);
        hsp_free(h->pr_seg); h->pr_seg = 0;
        return;
    }
    h->seg_k = (hsp_full_syms(h->pr) + n - 1) / n;
    sprintf(s, "split probe: %d parts of %d symbols, %.2f s each, for a burst limit of %.2f s", h->seg_k, n,
            (double)hsp_tx_len(h->pr_seg) / h->fs + lead, h->c.probe_burst_s);
    lg(h, s);
}

/* the receiver's join of short probes: 1 and r the joined table once they hold a whole probe's symbols, or once the
   channel stays quiet SEG_QUIET_S after a part; 0 meanwhile.  abs_end is where this part ended in the stream */
#define SEG_TAIL_S  0.3         /* quiet after a short probe before it counts as a whole part */
#define SEG_QUIET_S 6.0         /* no next part this long: the parts held so far are the probe */
#define SEG_JOIN_S  30.0        /* a part this long after the last starts a new join */
static int seg_join(hsl *h, hsp_result *r, long abs_end, int near_full)
{
    int nocc = hsp_n_occupied(h->pr), i;
    const double *sd = hsp_last_snr_db(h->pr);
    char s[200];
    if (!sd || nocc <= 0) return 0;
    if (h->acc_n && abs_end <= h->acc_last + h->fs / 10) return 0;          /* the same part again */
    if (h->acc_n && abs_end - h->acc_last > (long)(SEG_JOIN_S * h->fs)) { h->acc_n = 0; h->acc_syms = 0; }
    if (!h->acc_n) for (i = 0; i < nocc; i++) h->acc_lin[i] = 0.0;
    for (i = 0; i < nocc; i++) h->acc_lin[i] += pow(10.0, sd[i] / 10.0) * r->n_syms;
    h->acc_syms += r->n_syms; h->acc_n++; h->acc_last = abs_end;
    sprintf(s, "hs rx probe part %d: %d symbols, %d of %d joined", h->acc_n, r->n_syms, h->acc_syms, near_full); lg(h, s);
    if (h->acc_syms < near_full && r->tail_s < SEG_QUIET_S) return 0;
    {
        static double db[HSW_MAX_CARRIERS * 2];
        hsp_result j = *r;
        for (i = 0; i < nocc && i < HSW_MAX_CARRIERS * 2; i++) {
            double v = h->acc_lin[i] / h->acc_syms;
            db[i] = 10.0 * log10(v > 1e-12 ? v : 1e-12);
        }
        if (!hsp_alloc(h->pr, db, &j)) { h->acc_n = 0; h->acc_syms = 0; return 0; }
        j.n_syms = h->acc_syms;
        *r = j;
    }
    h->acc_n = 0; h->acc_syms = 0;
    return 1;
}

hsl *hsl_new(const hsl_cfg *c, const hsl_io *io, char *err, int errlen)
{
    hsl *h;
    hsm_cfg mc;
    double sp, lo, hi;
    int blo, bhi, N = c->probe.n_fft;
    long ntx;
    char e[200];
    e[0] = 0;
    h = (hsl *)calloc(1, sizeof *h);
    if (!h) { if (err && errlen > 0) { strncpy(err, "out of memory", (size_t)errlen - 1); err[errlen - 1] = 0; } return 0; }
    h->tr_last = -1;
    h->c = *c; h->io = *io; h->fs = c->probe.fs;
    /* ofdmgrid.snap on the probe grid */
    sp = (double)h->fs / N;
    blo = (int)ceil(c->probe.f_lo / sp); if (blo < 1) blo = 1;
    bhi = (int)floor(c->probe.f_hi / sp); if (bhi > N / 2 - 1) bhi = N / 2 - 1;
    if (bhi < blo) { sprintf(e, "band %g-%g Hz holds no carrier at n_fft %d", c->probe.f_lo, c->probe.f_hi, N); goto fail; }
    lo = blo * sp; hi = bhi * sp;
    h->c.probe.f_lo = lo; h->c.probe.f_hi = hi;
    h->st.f_lo = lo; h->st.f_hi = hi;
    h->lv_win = (int)(0.05 * h->fs);
    hsm_defaults(&mc);
    mc.fs = h->fs; mc.pilot_spacing = c->probe.pilot_spacing; mc.cp_ratio = c->probe.cp_ratio; mc.f_lo = lo; mc.f_hi = hi;
    mc.robust_only = c->rl_cap;
    h->ms = hsm_new(&mc, (long)(MAX_DECODE_S * h->fs) + 16, e, (int)sizeof e);
    if (!h->ms) goto fail;
    {   /* the window for the handshake: find_probe's look-back, and the longest message at G = 1, the count a thin
           table's fast groups may come to.  A BAT_REPORT or BAT_ACK body packs to the raw table of our probe grid
           at most; RETRY, BAND, ANNOUNCE, BLOCKOUT and IDENT stay under 32 B.  rate_cap robustlink or auto adds a
           data frame as one RobustLink message.  data_up widens it for the data plane */
        double w = c->probe.probe_s + 12.0, m;
        int nc = bhi - blo + 1, bl = 5 + 1 + (3 * nc + 7) / 8, rl = 5 + c->chunk_bytes;
        if (bl < 5 + 32) bl = 5 + 32;
        if (bl > HSM_MAX_MSG) bl = HSM_MAX_MSG;
        if (rl > HSM_MAX_MSG) rl = HSM_MAX_MSG;
        h->win_msg = bl;
        m = (double)hsm_tx_len(h->ms, bl, 1) / h->fs + win_pad(h);
        if (m > w) w = m;
        if (c->rl_cap || c->rl_auto) { m = (double)hsm_tx_len(h->ms, rl, 1) / h->fs + win_pad(h); if (m > w) w = m; }
        if (w > MAX_DECODE_S) w = MAX_DECODE_S;
        h->cwin = (long)(w * h->fs) + 16;
        h->keep = h->cwin + (long)(MIN_DECODE_S * h->fs);
        h->st.capture_s = w;
    }
    if (c->cs_symbol || c->sense_signal) {          /* cca.cs_for / for_session: one detector serves both */
        h->cs = cca_new(&c->sense, 130.0);
        h->cs_fl = (unsigned char *)malloc((size_t)(h->keep / h->lv_win + 2));
        if (!h->cs || !h->cs_fl) { strcpy(e, "out of memory (carrier detector)"); goto fail; }
    }
    h->pr = hsp_new(&h->c.probe, h->cwin, e, (int)sizeof e);
    if (!h->pr) goto fail;
    h->st.n_data = hsp_n_data(h->pr);
    /* TX scratch: the longer of the probe and the longest handshake message at G = 1, plus the lead tone; stage and
       need_txbuf grow it for anything longer */
    ntx = hsp_tx_len(h->pr);
    { long m = hsm_tx_len(h->ms, h->win_msg, 1); if (m > ntx) ntx = m; }
    h->txcap = ntx + (long)(5.0 * h->fs) + 16;
    {   /* what listening and sending fill: the capture ring, its decode copy, the TX scratch.  The longest message at
           G = 1 sets all three, so a machine short of memory refuses here instead of running out later */
        long need = h->keep * (long)sizeof(float) + h->cwin * (long)sizeof(double) + h->txcap * (long)sizeof(float);
        if (hsl_ram > 0 && hsl_live_bytes + need > hsl_ram / 4 * 3) {
            sprintf(e, "not enough memory: the link fills %.0f MB at %d Hz for %.0f s of capture, %.0f MB already in use by links,"
                    " and links may use 3/4 of this machine's %.0f MB", need / 1048576.0, (int)h->fs, (double)(h->cwin - 16) / h->fs,
                    hsl_live_bytes / 1048576.0, hsl_ram / 1048576.0);
            goto fail;
        }
        h->mem = need; hsl_live_bytes += need;
    }
    h->ring = (float *)calloc((size_t)h->keep, sizeof(float));
    h->lin = (double *)malloc(sizeof(double) * (size_t)h->cwin);
    h->txbuf = (float *)malloc(sizeof(float) * (size_t)h->txcap);
    if (!h->ring || !h->lin || !h->txbuf) { strcpy(e, "out of memory"); goto fail; }
    {   /* probe_rms_ratio: the probe's RMS / peak, what messages are levelled against */
        long np = hsp_tx_len(h->pr);
        double *pb = (double *)malloc(sizeof(double) * (size_t)np);
        if (!pb) { strcpy(e, "out of memory"); goto fail; }
        hsp_tx_build(h->pr, pb, np);
        h->probe_ratio = hsm_rms_peak_ratio(pb, np);
        free(pb);
    }
    h->acc_lin = (double *)calloc((size_t)(hsp_n_occupied(h->pr) + 1), sizeof(double));
    if (!h->acc_lin) { strcpy(e, "out of memory"); goto fail; }
    split_probe_setup(h);
    if (ofdm_hs_init(&h->sm, c->initiator ? OFDM_HS_ROLE_INITIATOR : OFDM_HS_ROLE_RESPONDER, c->hs_retries,
                     c->wait_probe_s > 20.0 ? c->wait_probe_s : 20.0,
                     (c->wait_msg_s > 20.0 ? c->wait_msg_s : 20.0) + (c->initiator ? 0.0 : 10.0), 0.0, 1) != 0) {
        strcpy(e, "handshake state machine init failed"); goto fail;
    }
    return h;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    hsl_free(h);
    return 0;
}

hsm *hsl_msgs(hsl *h) { return h ? h->ms : 0; }

void hsl_msg_scale(hsl *h, double *d, long n)
{
    int clamped = 0;
    hsm_scale_tx(d, n, h->c.amplitude, h->probe_ratio, 0, &clamped);
}

/* a MSG_IDENT the receiver decoded out of the capture from index base: to io.ident, once per ID; returns the samples
   from base to past the frame */
static long heard_ident(hsl *h, long base, const unsigned char *msg, int ml, const hsm_rx_info *inf)
{
    char call[HSM_IDENT_MAX + 1], s[80];
    long air = hsm_tx_len(h->ms, ml, 1);
    if (air < 0) air = 0;
    if (base + inf->start + air > h->id_end && hsm_ident_call(msg + 5, ml - 5, call) == 0) {
        h->id_end = base + inf->start + air;
        sprintf(s, "hs rx IDENT DE %s (G=%d)", call, inf->groups);
        lg(h, s);
        if (h->io.ident) h->io.ident(h->io.u, call);
    }
    return inf->start + air;
}

void hsl_free(hsl *h)
{
    if (!h) return;
    hsp_free(h->pr); hsp_free(h->pr_seg); hsp_free(h->pr_win); free(h->acc_lin); hsm_free(h->ms); qlf_free(h->qf);
    { int i; for (i = 0; i < h->n_pend; i++) qlf_free(h->p_qf[i]); }
    free(h->ring); free(h->lin); free(h->txbuf); free(h->fm_big); free(h->fd_big);
    free(h->qq); free(h->hist_err); free(h->hist_ref); free(h->prev_snr); free(h->trk_snr);
    free(h->fwork); free(h->frm); hsp_free(h->pr_tx); hsp_free(h->pr_rx);
    free(h->sfrm); free(h->sout); free(h->sbig); free(h->bfeed); free(h->rr_got);
    mel_free(h->mtx); mel_free(h->mrx); free(h->mfrm);
    { int i; for (i = 0; i < MEL_CACHE; i++) qlf_free(h->mc[i].q); }
    cca_free(h->cs); free(h->cs_fl); free(h->cs_buf);
    free(h->id_pcm);
    hsl_live_bytes -= h->mem;
    free(h);
}

static double hs_now(const hsl *h, double now) { return now - h->t0; }

static void take(hsl *h, const ofdm_hs_action *a, int n)
{
    int i;
    char s[160];
    for (i = 0; i < n; i++) {
        if (a[i].kind == OFDM_HS_ACT_SEND_PROBE || a[i].kind == OFDM_HS_ACT_SEND_MSG) {
            hsl_act *q;
            if (h->nq >= NQ) { lg(h, "hs: action queue full (dropped)"); continue; }
            q = &h->q[h->nq++];
            q->kind = a[i].kind; q->mtype = a[i].mtype; q->proof = a[i].proof_crc; q->blen = 0;
            if (a[i].kind == OFDM_HS_ACT_SEND_MSG && a[i].body_len) {
                if ((q->mtype == OFDM_HS_MSG_BAT_REPORT || q->mtype == OFDM_HS_MSG_BAT_ACK)) {
                    q->blen = hsw_rle_pack(a[i].body, (int)a[i].body_len, q->body, (int)sizeof q->body);   /* _bat_body */
                    if (q->blen < 0) { lg(h, "hs: BAT body does not pack"); h->nq--; continue; }
                } else {
                    q->blen = (int)a[i].body_len;
                    memcpy(q->body, a[i].body, a[i].body_len);
                }
            }
        } else if (a[i].kind == OFDM_HS_ACT_FAIL) {
            if (a[i].fail_reason == OFDM_HS_FAIL_PEER_RESTARTING) strcpy(h->st.fail_reason, "peer_restarting");
            else sprintf(h->st.fail_reason, "timeout_%s", hsl_state_name((int)a[i].fail_state));
            sprintf(s, "hs: fail %s", h->st.fail_reason);
            lg(h, s);
        }
    }
}

void hsl_start(hsl *h, double now)
{
    char s[200];
    h->t0 = now; h->started = 0; h->state = HSL_RUNNING; h->phase = PH_NONE; h->nq = 0;
    h->go_end = -1.0; h->last_poll = -1e9; h->own_end = -1e9;
    h->start_at = now + (h->c.initiator ? 3.0 : 0.0);        /* let the responder get its capture running */
    h->listen = h->n - (long)(20.0 * h->fs);                 /* peer may have probed already */
    if (h->listen < 0) h->listen = 0;
    h->st.started = now;
    h->tr_last = (int)h->sm.state;
    tr(h, HSL_TR_START, h->c.initiator ? "initiator" : "responder", 0);
    sprintf(s, "hs: %s, band %.1f-%.1f Hz (snapped), probe n_fft %d cp %g, %d data carriers, %.1f s probe; messages n_fft %d,"
            " %d carriers, bootstrap G %d", h->c.initiator ? "initiator" : "responder", h->st.f_lo, h->st.f_hi,
            h->c.probe.n_fft, h->c.probe.cp_ratio, h->st.n_data, (double)hsp_tx_len(h->pr) / h->fs, HSM_MSG_NFFT,
            hsm_n_occupied(h->ms), hsm_bootstrap_groups(h->ms));
    lg(h, s);
}

/* LevelFloor.threshold_db with the fixed part taken from the config now (Qt _Capture.thr) */
static double lv_thr_db(const hsl *h)
{
    double t = h->c.carrier_db;
    if (h->c.carrier_margin_db > 0.0 && h->lv_have && h->lv_floor + h->c.carrier_margin_db > t)
        t = h->lv_floor + h->c.carrier_margin_db;
    return t;
}
static double lv_thr(const hsl *h) { return pow(10.0, lv_thr_db(h) / 20.0); }

/* LevelFloor.update: one window's RMS; returns the threshold from before the window.  frame: the receiver is decoding a
   frame of ours in this window, so it is not the room however long it runs: no hold jump, the in-burst rise only */
static double lv_update(hsl *h, double rms, int in_burst, int frame)
{
    double thr = lv_thr(h), v[LV_HIST], pos, target, lim;
    int i, j, lo;
    if (h->c.carrier_margin_db <= 0.0) return thr;
    h->lv_hist[h->lv_pos] = 20.0 * log10(rms > 1e-10 ? rms : 1e-10);
    h->lv_pos = (h->lv_pos + 1) % LV_HIST;
    if (h->lv_n < LV_HIST) h->lv_n++;
    if (h->lv_n < LV_WARM) return thr;
    for (i = 0; i < h->lv_n; i++) {                       /* np.percentile(hist, 10), linear */
        double t = h->lv_hist[i];
        for (j = i; j > 0 && v[j - 1] > t; j--) v[j] = v[j - 1];
        v[j] = t;
    }
    pos = 0.10 * (h->lv_n - 1); lo = (int)pos;
    target = lo + 1 < h->lv_n ? v[lo] + (v[lo + 1] - v[lo]) * (pos - lo) : v[lo];
    h->lv_run = in_burst && !frame ? h->lv_run + 1 : 0;
    in_burst = in_burst || frame;
    if (!h->lv_have || target <= h->lv_floor || h->lv_run >= LV_HOLD) h->lv_floor = target;
    else {
        lim = h->lv_floor + (in_burst ? 0.02 : 0.5) * 0.05;
        h->lv_floor = target < lim ? target : lim;
    }
    h->lv_have = 1;
    return thr;
}

void hsl_feed(hsl *h, const float *x, long n, int muted)
{
    long k;
    if (!h) return;
    for (k = 0; k < n; k++) {
        float v = x[k];
        h->ring[(h->n + k) % h->keep] = v;
        /* _Capture._level_feed: 50 ms windows; one holding any of our own muted TX is skipped (not the room); digital
           silence is the room.  Only without a detector: then the level is the carrier sense. */
        if (h->cs) continue;
        h->lv_acc += (double)v * v; h->lv_muted += muted != 0; h->lv_cnt++;
        if (h->lv_cnt == h->lv_win) {
            if (!h->lv_muted) {
                double rms = sqrt(h->lv_acc / h->lv_win);
                h->lv_busy = rms > lv_update(h, rms, h->lv_busy, h->n + k + 1 <= h->rxf_until);
            }
            h->lv_acc = 0.0; h->lv_cnt = 0; h->lv_muted = 0;
        }
    }
    h->n += n;
    if (h->cs) {                                    /* stage 1 on every sample, our own TX as the zeros it was fed as, */
        if (h->cs_n + n > h->cs_cap) {              /* in pushes of >= CS_BATCH as Qt's session feeds cs_presence  */
            long c = h->cs_n + n + CS_BATCH;
            float *t = (float *)realloc(h->cs_buf, sizeof(float) * (size_t)c);
            if (!t) return;
            h->cs_buf = t; h->cs_cap = c;
        }
        memcpy(h->cs_buf + h->cs_n, x, sizeof(float) * (size_t)n);
        h->cs_n += n;
        if (h->cs_n >= CS_BATCH) { cca_push(h->cs, h->cs_buf, h->cs_n); h->cs_n = 0; }
    }
}

/* capture [a, b) as double into h->lin; returns the count */
static long cap_get(hsl *h, long a, long b)
{
    long k;
    if (a < h->n - h->keep) a = h->n - h->keep;
    if (a < 0) a = 0;
    if (b > h->n) b = h->n;
    if (b - a > h->cwin) a = b - h->cwin;
    for (k = a; k < b; k++) h->lin[k - a] = h->ring[k % h->keep];
    return b > a ? b - a : 0;
}

static int gf_busy(hsl *h);

static int air_busy_s(hsl *h, double look_s)
{
    long n = (long)(look_s * h->fs), k, a = h->n - n;
    double ss = 0.0;
    if (h->c.ignore_busy) return 0;
    if (h->n <= h->rxf_until) return 1;            /* decoding a frame of ours still on the air: a stream outlasts hold_s */
    if (!h->c.power_save && gf_busy(h)) return 1;  /* a preamble at any level: the frame behind it may still be on air */
    if (h->cs && h->c.cs_symbol) return cca_busy(h->cs, look_s);   /* _Capture.cs_busy: our symbols, not the level */
    if (a < 0) a = 0;
    if (a < h->n - h->keep) a = h->n - h->keep;
    if (h->n - a <= 0) return 0;
    for (k = a; k < h->n; k++) { double v = h->ring[k % h->keep]; ss += v * v; }
    return sqrt(ss / (double)(h->n - a)) > lv_thr(h);
}
static int air_busy(hsl *h) { return air_busy_s(h, BUSY_LOOK_S); }

/* _bursts: busy spans (50 ms RMS over carrier_db) in capture [i0, i1), merged across gaps of int(gap_s / 0.05) blocks.
   Returns the count; the first span in (*a0, *b0), the last in (*aL, *bL). */
static int bursts(hsl *h, long i0, long i1, double gap_s, long *a0, long *b0, long *aL, long *bL)
{
    long win = (long)(BLK_S * h->fs), base = i0, nb, j, k, ca = -1, cb = -1;
    int gap = (int)(gap_s / 0.05), cnt = 0;
    double thr = pow(10.0, h->c.carrier_db / 20.0);   /* receive: carrier_db; the floor is carrier sense only */
    if (base < h->n - h->keep) base = h->n - h->keep;
    if (base < 0) base = 0;
    if (i1 > h->n) i1 = h->n;
    nb = i1 > base ? (i1 - base) / win : 0;
    if (h->cs && h->c.sense_signal) nb = cca_flags(h->cs, base, base + nb * win, win, h->cs_fl, h->keep / h->lv_win + 2);
    for (j = 0; j < nb; j++) {
        if (h->cs && h->c.sense_signal) {          /* busy_blocks: one of our signals in the block (signal sense) */
            if (!h->cs_fl[j]) continue;
        } else {
            double ss = 0.0;
            for (k = 0; k < win; k++) { double v = h->ring[(base + j * win + k) % h->keep]; ss += v * v; }
            if (!(sqrt(ss / (double)win) > thr)) continue;
        }
        if (cnt && j - cb <= gap) cb = j;
        else { ca = cb = j; cnt++; }
        if (cnt == 1 && a0) { *a0 = base + ca * win; *b0 = base + (cb + 1) * win; }
    }
    if (cnt && aL) { *aL = base + ca * win; *bL = base + (cb + 1) * win; }
    return cnt;
}

/* The receive tiers on the data plane.  ofdm.power_save off, the default: the light tier searches every sample for the
   plane's preamble with no level threshold, and a preamble found opens a span for the full decode; frames far under
   carrier_db are found as well as loud ones.  ofdm.power_save on: bursts(), the level squelch at carrier_db, for LINE
   connections, where quiet is silence. */
static long rx_get(hsl *h, long a, long b, long *base);

/* the least capture one preamble needs to be found whole: the search overlaps the last one by this much */
static long gf_find_len(hsl *h) { return h->st.rl_plane ? hsm_find_len(h->ms) : qlf_find_len(h->qf); }
/* how much must be heard after a start before it is listed: the RobustLink plane lists a start at once, the data
   plane once its whole chunk is in */
static long gf_list_len(hsl *h) { return h->st.rl_plane ? hsm_find_len(h->ms) : qlf_rx_frame_samples(h->qf); }

static void gf_add(hsl *h, long s0, long ll)
{
    int j;
    for (j = 0; j < h->gf_n; j++) if (labs(h->gf_st[j] - s0) < ll / 2) return;     /* found again */
    if (h->gf_n == GF_MAX) {
        memmove(h->gf_st, h->gf_st + 1, sizeof(long) * (GF_MAX - 1));
        memmove(h->gf_try, h->gf_try + 1, sizeof(int) * (GF_MAX - 1));
        h->gf_n--;
    }
    for (j = h->gf_n; j > 0 && h->gf_st[j - 1] > s0; j--) { h->gf_st[j] = h->gf_st[j - 1]; h->gf_try[j] = h->gf_try[j - 1]; }
    h->gf_st[j] = s0; h->gf_try[j] = 0; h->gf_n++;
}

/* the light tier: the capture since the last search, one find length of overlap, searched for preambles.  A start
   found whole whose chunk is still arriving waits in gf_pend and is listed once the chunk is in. */
static void gf_update(hsl *h)
{
    const void *plane = h->st.rl_plane ? (const void *)h->ms : (const void *)h->qf;
    long fl, ll, w0, base, x, st[GF_MAX], s0, n = h->n;
    int ns = 0, k, j;
    if (!plane) return;
    if (plane != h->gf_plane || h->gf_rl != h->st.rl_plane) {
        h->gf_plane = plane; h->gf_rl = h->st.rl_plane; h->gf_n = 0; h->gf_np = 0; h->gf_scanned = -1;
    }
    fl = gf_find_len(h); ll = gf_list_len(h);
    if (fl <= 0 || ll <= 0) return;
    if (h->gf_scanned >= 0 && n - h->gf_scanned < h->fs / 10) return;
    w0 = h->gf_scanned < 0 ? 0 : h->gf_scanned - fl;
    x = rx_get(h, w0, n, &base);
    if (x > fl) ns = h->st.rl_plane ? hsm_find(h->ms, h->lin, x, st, GF_MAX) : qlf_find(h->qf, h->lin, x, st, GF_MAX);
    for (j = k = 0; k < h->gf_n; k++)                   /* starts older than the capture are gone */
        if (h->gf_st[k] >= h->n - h->keep) { h->gf_st[j] = h->gf_st[k]; h->gf_try[j++] = h->gf_try[k]; }
    h->gf_n = j;
    for (k = 0; k < ns; k++) {
        s0 = base + st[k];
        if (s0 + fl > n) continue;                      /* not found whole yet: the next search sees it again */
        for (j = 0; j < h->gf_np; j++) if (labs(h->gf_pend[j] - s0) < ll / 2) break;
        if (j < h->gf_np) continue;                     /* already waiting */
        if (h->gf_np == GF_MAX) { memmove(h->gf_pend, h->gf_pend + 1, sizeof(long) * (GF_MAX - 1)); h->gf_np--; }
        h->gf_pend[h->gf_np++] = s0;
    }
    for (j = k = 0; k < h->gf_np; k++) {                /* a start is listed once ll has been heard after it */
        s0 = h->gf_pend[k];
        if (s0 + ll <= n) gf_add(h, s0, ll);
        else h->gf_pend[j++] = s0;
    }
    h->gf_np = j;
    h->gf_scanned = n;
}

/* carrier sense from the light tier: busy while a found frame may still be on the air.  RobustLink, one preamble
   per frame: until the longest frame after it, or the end of the frame it decoded to; data plane, a preamble per
   chunk: one chunk and hang_s after it */
static long rx_chunk_len(hsl *h);
/* how far back a listener with nothing found keeps searching: 1 s, or one whole chunk and a quarter second when
   chunks are longer.  The gate-free scan lists a chunk's start only once the whole chunk is heard, so a shorter look
   back drops the first chunk of a burst whose chunks outlast it: frame_ms chunks of a second or more */
static long look_back(hsl *h)
{
    long c = h->qf ? rx_chunk_len(h) + h->fs / 4 : 0;
    return c > h->fs ? c : h->fs;
}
static int gf_busy(hsl *h)
{
    long until;
    int k;
    gf_update(h);
    for (k = 0; k < h->gf_n; k++) {
        long s0 = h->gf_st[k];
        if (h->st.rl_plane) {
            until = s0 - hsm_lead_len(h->ms) + hsm_tx_len(h->ms, 5 + h->c.chunk_bytes, 1);
            if (h->gf_try[k] >= 2 && h->scan > s0 && h->scan < until) until = h->scan;
        } else until = s0 + rx_chunk_len(h) + (long)(h->c.hang_s * h->fs);
        if (until > h->n) return 1;
    }
    return 0;
}

/* one chunk's air on the data plane: a receive score's chunks ride cut-down step tables and run longer */
static long rx_chunk_len(hsl *h)
{
    long F = qlf_rx_frame_samples(h->qf);
    return h->mrx && h->mel_air > F ? h->mel_air : F;
}

/* the spans a listener decodes, bursts()'s contract: power save on, the level squelch; off, every OFDM chunk whose
   preamble starts in [i0, i1) spans one chunk, merged across gaps of gap_s */
static int rx_spans(hsl *h, long i0, long i1, double gap_s, long *a0, long *b0, long *aL, long *bL)
{
    long F, ca = -1, cb = -1, gap = (long)(gap_s * h->fs);
    int k, cnt = 0;
    if (h->c.power_save || h->st.rl_plane || !h->qf) return bursts(h, i0, i1, gap_s, a0, b0, aL, bL);
    gf_update(h);
    F = rx_chunk_len(h);
    for (k = 0; k < h->gf_n; k++) {
        long s0 = h->gf_st[k];
        if (s0 < i0 || s0 >= i1) continue;
        if (cnt && s0 - cb <= gap) cb = s0 + F;
        else {
            if (cnt == 1 && a0) { *a0 = ca; *b0 = cb; }
            ca = s0; cb = s0 + F; cnt++;
        }
    }
    if (cnt == 1 && a0) { *a0 = ca; *b0 = cb; }
    if (cnt && aL) { *aL = ca; *bL = cb; }
    return cnt;
}

/* how long after a span's end it is closed: hang_s of quiet; gate-free, one chunk more, since a chunk's preamble is
   found only once the whole chunk is heard */
static long rx_hang(hsl *h, double hang_s)
{
    long q = (long)(hang_s * h->fs);
    if (h->c.power_save || h->st.rl_plane || !h->qf) return q;
    return q + rx_chunk_len(h) + (long)(BLK_S * h->fs);
}

static long idx_of(const hsl *h, double t) { return (long)(h->ref_n - (h->ref_t - t) * h->fs); }

static int need_txbuf(hsl *h, long n);

/* scale_hs_tx + keyup() into txbuf: returns lead + n, or -1 when it does not fit */
static long stage(hsl *h, double *d, long n, int is_probe, int *clamped)
{
    long i, nl = 0;
    double pk = 0.0;
    hsm_scale_tx(d, n, h->c.amplitude, h->probe_ratio, is_probe, clamped);
    if (h->c.keyup_tone && h->c.keyup_lead_s > 0.0) nl = (long)(h->c.keyup_lead_s * h->fs);   /* KEYUP_IDLE_S 0: every burst */
    if (!need_txbuf(h, nl + n)) return -1;
    for (i = 0; i < n; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    for (i = 0; i < nl; i++) h->txbuf[i] = (float)(pk * sin(2.0 * 3.14159265358979323846 * h->c.keyup_hz * i / h->fs));
    for (i = 0; i < n; i++) h->txbuf[nl + i] = (float)d[i];
    return nl + n;
}

/* builds the burst for q[0] into txbuf (scaled, keyup added later); returns its length or -1 */
static long build(hsl *h, long *lead)
{
    hsl_act *a = &h->q[0];
    double *d;
    long n, nl = 0;
    int clamped = 0, G = 0;
    char s[200];
    if (a->kind == OFDM_HS_ACT_SEND_PROBE) n = hsp_tx_len(h->pr_seg ? h->pr_seg : h->pr);
    else {
        unsigned char msg[HSM_MAX_MSG + 8];
        int ml = hsm_pack(a->mtype, a->proof, a->body, a->blen, msg, (int)sizeof msg);
        if (ml < 0) { lg(h, "hs: message too long"); return -1; }
        G = hsm_groups_for(h->ms, a->mtype, h->sm.has_my_tx_bat ? h->sm.my_tx_bat : 0,
                           h->sm.has_my_tx_bat ? (int)h->sm.my_tx_bat_len : 0);
        n = hsm_tx_len(h->ms, ml, G);
        if (n <= 0) return -1;
        d = (double *)malloc(sizeof(double) * (size_t)n);
        if (!d || hsm_tx_build(h->ms, msg, ml, G, d, n) != n) { free(d); return -1; }
        goto have;
    }
    d = (double *)malloc(sizeof(double) * (size_t)n);
    if (!d || hsp_tx_build(h->pr_seg ? h->pr_seg : h->pr, d, n) != n) { free(d); return -1; }
have:
    nl = stage(h, d, n, a->kind == OFDM_HS_ACT_SEND_PROBE, &clamped);
    free(d);
    if (nl < 0) return -1;
    nl -= n;
    *lead = nl;
    if (a->kind == OFDM_HS_ACT_SEND_PROBE && h->pr_seg)
        sprintf(s, "hs tx probe part %d/%d (%.1f s)", h->seg_i + 1, h->seg_k, (double)(nl + n) / h->fs);
    else if (a->kind == OFDM_HS_ACT_SEND_PROBE) sprintf(s, "hs tx probe (%.1f s)", (double)(nl + n) / h->fs);
    else sprintf(s, "hs tx %s (%d B body, G=%d, %.1f s%s)", msg_name(a->mtype), a->blen, G, (double)(nl + n) / h->fs,
                 clamped ? ", peak-clamped" : "");
    lg(h, s);
    return nl + n;
}

/* the least common multiple of the message and probe receivers' acquisition grids */
static long slide_step(hsl *h)
{
    long a = hsm_acq_step(h->ms), b = h->pr ? hsp_acq_step(h->pr) : 1, x = a, y = b, t;
    while (y) { t = x % y; x = y; y = t; }
    return x > 0 ? a / x * b : 1;
}

static void attempt_rx(hsl *h, double now)
{
    int ex = ofdm_hs_expecting(&h->sm), i, na;
    long n, org;
    char s[240];
    ofdm_hs_action acts[OFDM_HS_MAX_ACTIONS];
    clock_t c0;
    if (!ex) return;
    if (h->sm.state == OFDM_HS_R_WAIT_PROBE && h->rx_may && !h->rx_may(h->rx_may_u)) {
        h->listen = h->n;                               /* a probe outside our pair's window is some other link's */
        return;
    }
    if (h->n - h->listen > h->cwin - 16) {             /* the window slides in whole steps of both acquisition grids:
                                                          the scans of the audio still in it are kept */
        long st = slide_step(h), d = h->n - (h->cwin - 16) - h->listen;
        h->listen += (d + st - 1) / st * st;
    }
    if (h->n - h->listen <= (long)(MIN_DECODE_S * h->fs)) return;
    c0 = clock();
    org = h->listen;
    if (org < h->n - h->keep) org = h->n - h->keep;
    if (org < 0) org = 0;
    if (h->n - org > h->cwin) org = h->n - h->cwin;
    n = cap_get(h, org, h->n);
    h->st.n_decodes++;
    if (ex & OFDM_HS_EXPECT_MSG) {
        unsigned char msg[300];
        hsm_rx_info inf;
        int ml = hsm_rx_at(h->ms, h->lin, n, org, 1, msg, (int)sizeof msg, &inf);
        if (ml > 0 && inf.mtype == HSM_MSG_IDENT) {      /* the peer's start ID: logged, the listen start moves past it */
            h->listen += heard_ident(h, h->listen, msg, ml, &inf);
            if (h->listen > h->n) h->listen = h->n;
            h->st.decode_s += (double)(clock() - c0) / CLOCKS_PER_SEC;
            return;
        }
        if (ml > 0) {
            const unsigned char *body = msg + 5;
            static unsigned char raw[HSW_MAX_BYTES];
            int bl = ml - 5;
            if ((inf.mtype == OFDM_HS_MSG_BAT_REPORT || inf.mtype == OFDM_HS_MSG_BAT_ACK) && bl > 0) {
                int rl = hsw_rle_unpack(body, bl, raw, (int)sizeof raw);              /* _bat_from_body */
                if (rl < 0) { lg(h, "hs rx: BAT body does not unpack (ignored)"); goto msg_done; }
                body = raw; bl = rl;
            }
            sprintf(s, "hs rx %s (G=%d, coherence %.2f, EVM %.0f%%, %d B)", msg_name(inf.mtype), inf.groups, inf.coherence,
                    inf.evm_pct, ml);
            lg(h, s);
            h->st.n_msg_rx++;
            if (!h->c.power_save)                       /* _mark_rx: the decoded message's own end, at any level */
                h->hs_rx_end = h->n - n + inf.start - hsm_lead_len(h->ms) + hsm_tx_len(h->ms, ml, inf.groups);
            else { long a0, b0, aL, bL; if (bursts(h, h->listen, h->n, 0.5, &a0, &b0, &aL, &bL)) h->hs_rx_end = bL; }
            tr(h, HSL_TR_RX, msg_name(inf.mtype), 0);
            na = ofdm_hs_heard_msg(&h->sm, inf.mtype, inf.proof, body, (size_t)bl, hs_now(h, now), acts, OFDM_HS_MAX_ACTIONS);
            if (na > 0) take(h, acts, na);
            else if (na == -2) lg(h, "hs rx: BAT larger than OFDM_HS_BAT_MAX");
            tr_sync(h);
            h->listen = h->n;
            h->st.decode_s += (double)(clock() - c0) / CLOCKS_PER_SEC;
            return;
        }
    }
msg_done:
    if (ex & OFDM_HS_EXPECT_PROBE) {
        static hsp_result r, r2;
        int full = hsp_full_syms(h->pr), near_full = (int)(0.6 * full), got, min_syms;
        if (near_full < 12) near_full = 12;
        min_syms = h->sm.state == OFDM_HS_R_WAIT_ACK ? near_full : 12;
        got = hsp_rx_at(h->pr, h->lin, n, org, min_syms, &r);
        if (got && r.n_syms < near_full && r.n_active > 0) {         /* a short probe: one part of a split probe, joined */
            long abs_end = org + n - (long)(r.tail_s * h->fs);
            got = r.tail_s >= SEG_TAIL_S && seg_join(h, &r, abs_end, near_full);
            if (!got && r.tail_s >= SEG_TAIL_S && abs_end > h->listen) h->listen = abs_end;   /* the next part is new air */
        } else if (got && r.n_syms < near_full && r.tail_s < 6.0) got = 0;               /* still playing */
        if (got && r.n_active == 0) {                                                    /* a message's lead-in */
            long cut = r.start;
            got = 0;
            if (cut > (long)(MIN_DECODE_S * h->fs) && hsp_rx_at(h->pr, h->lin, cut, org, min_syms, &r2) && r2.n_active > 0) {
                r = r2; got = 1;
            }
        }
        if (got) {
            sprintf(s, "hs rx probe: %d symbols, %d/%d carriers active, snr median %.1f dB max %.1f dB, %d B table",
                    r.n_syms, r.n_active, r.n_data, r.snr_median_db, r.snr_max_db, r.n_bytes);
            lg(h, s);
            h->st.n_probe_rx++;
            h->st.probe_n++; h->st.probe_active = r.n_active; h->st.probe_data = r.n_data;
            h->st.probe_snr_db = r.snr_median_db;
            h->st.probe_isi_db = r.isi_ratio > 0.0 ? -10.0 * log10(r.isi_ratio > 1e-9 ? r.isi_ratio : 1e-9) : -999.0;
            h->st.probe_has_ppm = r.has_ppm; h->st.probe_ppm = r.clock_ppm;
            bats_record(h->c.peer_id, h->c.node_id, r.bytes, r.n_bytes, &h->c.probe, r.snr_median_db, r.snr_max_db,
                        r.n_active, r.n_data);                /* BAT GET on the control port: the table for a one-way sender */
            { long a0, b0, aL, bL; if (bursts(h, h->listen, h->n, 0.5, &a0, &b0, &aL, &bL)) h->hs_rx_end = bL; }   /* _mark_rx */
            tr(h, HSL_TR_RX, "PROBE", 0);
            na = ofdm_hs_heard_probe(&h->sm, r.bytes, (size_t)r.n_bytes, hs_now(h, now), acts, OFDM_HS_MAX_ACTIONS);
            if (na > 0) take(h, acts, na);
            else if (na == -2) lg(h, "hs rx: probe table larger than OFDM_HS_BAT_MAX");
            tr_sync(h);
        }
    }
    (void)i;
    h->st.decode_s += (double)(clock() - c0) / CLOCKS_PER_SEC;
}

/* ======================= the data plane (OfdmLink once up) ======================= */

#define TXK_DATA 1               /* a oneway frame               */
#define TXK_WIN  2               /* a half-duplex window's frame */
#define TXK_GO   3               /* GO (resent)                  */
#define TXK_ID   4               /* a half window's station ID   */

/* _frame_audio + _play's front half: level, keyup, then (defer) _defer_for_air before keying */
static int dtx_start2(hsl *h, double *d, long n, int defer, int kind, const char *what, int is_probe)
{
    int clamped = 0;
    long m = stage(h, d, n, is_probe, &clamped);
    if (m < 0) { lg(h, "tx: burst does not fit the TX buffer"); return -1; }
    h->tx_n = m; h->tx_defer = defer; h->tx_kind = kind;
    strncpy(h->tx_what, what, sizeof h->tx_what - 1); h->tx_what[sizeof h->tx_what - 1] = 0;
    h->dph = defer ? DP_DEFER : DP_GAP;
    h->dfa_stage = 0; h->dfa_end = -1.0; h->last_refused = 0;
    return 0;
}
static int dtx_start(hsl *h, double *d, long n, int defer, int kind, const char *what)
{
    return dtx_start2(h, d, n, defer, kind, what, 0);
}

static int need_txbuf(hsl *h, long n);

/* a burst already levelled, the station ID: keyup lead + x[n] into txbuf, no scaling */
static int dtx_start_raw(hsl *h, const float *x, long n, int kind, const char *what)
{
    long i, nl = h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? (long)(h->c.keyup_lead_s * h->fs) : 0;
    double pk = 0.0;
    if (!need_txbuf(h, nl + n)) { lg(h, "tx: burst does not fit the TX buffer"); return -1; }
    for (i = 0; i < n; i++) if (fabs(x[i]) > pk) pk = fabs(x[i]);
    for (i = 0; i < nl; i++) h->txbuf[i] = (float)(pk * sin(2.0 * 3.14159265358979323846 * h->c.keyup_hz * i / h->fs));
    memcpy(h->txbuf + nl, x, sizeof(float) * (size_t)n);
    h->tx_n = nl + n; h->tx_defer = 0; h->tx_kind = kind;
    strncpy(h->tx_what, what, sizeof h->tx_what - 1); h->tx_what[sizeof h->tx_what - 1] = 0;
    h->dph = DP_GAP; h->dfa_stage = 0; h->dfa_end = -1.0; h->last_refused = 0;
    return 0;
}

/* _gate_wait without the sleep: ask the TX rules before keying air s.  1 go now; 2 held, ask again next poll;
   0 not clear by latest, nothing sent, and latest < 0 sets no deadline; -1 refused outright */
static int gate_ok(hsl *h, double air, double latest, double now, const char *what)
{
    double w = 0.0;
    char why[200], s[400];
    if (!h->gate_clear) return 1;
    if (!h->gate_clear(h->gate_u, air, &w, why, (int)sizeof why)) {
        h->tx_refused++;
        sprintf(s, "tx %.60s: refused by the TX rules, a %.2fs burst can never comply: %.200s", what, air, why); lg(h, s);
        return -1;
    }
    if (w <= 0.0) { h->gate_said = 0; return 1; }
    if (!h->gate_said) {
        h->gate_said = 1;
        sprintf(s, "tx %.60s: TX rules hold %.1fs%s", what, w, latest >= 0.0 && now + w > latest ? ", not inside this window" : "");
        lg(h, s);
    }
    return latest >= 0.0 && now + w > latest ? 0 : 2;
}

/* returns 1 once the burst has played out (TX drained + the 0.3 s sink tail) */
static int dtx_poll(hsl *h, double now)
{
    char s[300];
    if (h->dph == DP_DEFER) {                    /* _defer_for_air(40 s) */
        if (h->dfa_end < 0.0) h->dfa_end = now + DEFER_AIR_S;
        if (now >= h->dfa_end) {
            sprintf(s, "carrier sense: channel still busy after %.0f s (thr %.1f dBFS floor %.1f dBFS), sending anyway",
                    DEFER_AIR_S, lv_thr_db(h), h->lv_have ? h->lv_floor : -120.0);
            lg(h, s);
            h->dph = DP_GAP;
        } else if (h->dfa_stage == 0) {
            if (air_busy_s(h, DEFER_LOOK_S) && !h->c.ignore_busy) return 0;
            h->dfa_until = now + (h->c.node_id % 8) * 0.25; h->dfa_stage = 1;
            return 0;
        } else {
            if (now < h->dfa_until) return 0;
            if (air_busy_s(h, DEFER_LOOK_S) && !h->c.ignore_busy) { h->dfa_stage = 0; return 0; }
            h->dph = DP_GAP;
        }
    }
    if (h->dph == DP_GAP) {                      /* keyup(): OWN_GAP_S after our previous burst, then play */
        int rc;
        if (now < h->own_end + OWN_GAP_S) return 0;
        if (h->io.tx_busy && h->io.tx_busy(h->io.u)) return 0;
        /* the TX rules, before keying: a hold waits here, off every airtime timer; a refusal never goes out, and the
           frame its caller counted on staging is taken off again */
        rc = gate_ok(h, (double)h->tx_n / h->fs, -1.0, now, h->tx_what);
        if (rc == 2) return 0;
        if (rc < 0) goto refused;
        sprintf(s, "tx %.240s (%.1fs)", h->tx_what, (double)h->tx_n / h->fs);
        rc = h->io.play(h->io.u, h->txbuf, h->tx_n, h->tx_kind == TXK_DATA);   /* _send_oneway: ident=True */
        if (rc > 0) return 0;
        if (rc == -2) { h->tx_refused++; lg(h, "tx: refused by the TX rules at the sink"); goto refused; }
        lg(h, s);
        if (rc < 0) lg(h, "tx: play failed");
        else { h->st.n_tx++; tr(h, HSL_TR_TX, h->tx_what, 0); }
        h->own_end = now + (double)h->tx_n / h->fs;
        h->dph = DP_PLAY;
        return 0;
    }
    if (h->dph == DP_PLAY) {
        if (h->io.tx_busy && h->io.tx_busy(h->io.u)) return 0;
        h->d_tail_until = now + TX_TAIL_S; h->dph = DP_TAIL;
        return 0;
    }
    if (h->dph == DP_TAIL) {
        if (now < h->d_tail_until) return 0;
        h->own_end = now - TX_TAIL_S;
        h->dph = DP_NONE;
        return 1;
    }
    return 0;
refused:
    if (h->tx_kind != TXK_GO && h->tx_kind != TXK_ID && h->st.tx_frames > 0) h->st.tx_frames--;
    h->last_refused = 1;
    h->dph = DP_NONE;
    return 1;
}

/* frame body -> raw audio -> dtx_start */
static int dtx_frame(hsl *h, int seq, int ack, const unsigned char *data, int n, int defer, int kind, const char *what)
{
    static unsigned char body[QLF_HDR2 + QLF_MAX_DATA2];
    unsigned char msg[HSM_MAX_MSG + 8];
    int bl = h->fm ? qlf_pack2(h->c.node_id & 0xF, h->c.peer_id & 0xF, h->st.tx_gen, seq, ack, data, n, body)   /* v2 */
                   : qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, seq, ack, data, n, body);    /* _pack */
    long m;
    double *d;
    int rc, ml;
    if (bl < 0) return -1;
    if (h->st.rl_plane) {                        /* the frame as one RobustLink message at G = 1 */
        ml = hsm_pack(HSM_MSG_RLDATA, 0, body, bl, msg, (int)sizeof msg);
        m = ml > 0 ? hsm_tx_len(h->ms, ml, 1) : -1;
        d = m > 0 ? (double *)malloc(sizeof(double) * (size_t)m) : 0;
        if (!d || hsm_tx_build(h->ms, msg, ml, 1, d, m) != m) { free(d); lg(h, "tx: RobustLink frame encode failed"); return -1; }
        rc = dtx_start(h, d, m, defer, kind, what);
        free(d);
        return rc;
    }
    m = qlf_tx_len(h->qf, bl);
    d = m > 0 ? (double *)malloc(sizeof(double) * (size_t)m) : 0;
    if (!d || qlf_tx(h->qf, body, bl, d, m) != m) { free(d); lg(h, "tx: data encode failed"); return -1; }
    rc = dtx_start(h, d, m, defer, kind, what);
    free(d);
    return rc;
}

/* learn_peer: the first good frame from another station, to us or to anyone, names the peer */
static void learn_peer(hsl *h, int src, int dst)
{
    char s[120];
    if (!h->c.learn_peer || h->c.peer_id < 15 || src < 0 || src >= 15 || src == h->c.node_id) return;
    if (dst != h->c.node_id && dst != 15) return;
    h->c.peer_id = src;
    sprintf(s, "peer: station %d, from its first frame; frames from other stations are ignored", src); lg(h, s);
}

static int for_us(const hsl *h, int src, int dst)
{
    int me = h->c.node_id, peer = h->c.peer_id;
    if (!(me >= 0 && me < 15 && peer >= 0 && peer < 15) || me == peer) return 1;
    return src == peer && (dst == me || dst == 15);
}

/* _frame_from over h->rx: 1 = a frame for us, 0 = undecodable, -1 = a good frame between other stations */
static int frame_from(hsl *h, int *seq, int *ack, const unsigned char **data, int *n)
{
    int src, dst;
    char s[200];
    if (h->st.rl_plane) {                        /* rl_rx left the message body in rx.body */
        if (h->rx.body_len <= 0) return 0;
    } else if (!(h->rx.n_chunks > 0 && h->rx.contiguous)) return 0;
    if (h->fm) {
        int gen;
        if (!qlf_unpack2(h->rx_from ? h->rx_from : h->rx.body, h->rx.body_len, &src, &dst, &gen, seq, ack, data, n)) {
            lg(h, "rx frame CRC fail"); return 0;
        }
    } else if (!qlf_unpack(h->rx.body, h->rx.body_len, &src, &dst, seq, ack, data, n)) { lg(h, "rx frame CRC fail"); return 0; }
    h->rx_src = src; h->rx_dst = dst;
    learn_peer(h, src, dst);
    if (src == h->c.peer_id) h->st.peer_frames++;
    if (!for_us(h, src, dst)) {
        h->st.foreign_frames++;
        sprintf(s, "rx frame %d->%d seq=%d ack=%d %dB: not for this link (%d->%d), ignored", src, dst, *seq, *ack, *n,
                h->c.peer_id, h->c.node_id);
        lg(h, s);
        return -1;
    }
    sprintf(s, "rx frame ok seq=%d ack=%d %dB (%d->%d)", *seq, *ack, *n, src, dst);
    lg(h, s);
    return 1;
}

static void complete(hsl *h, int ok)            /* _complete_locked */
{
    h->tail_len = 0;
    if (!h->pend) return;
    h->pend = 0; h->st.sending = 0;
    if (h->io.sent) h->io.sent(h->io.u, ok);
}

/* ---- oneway ---- */

static void oneway_rx(hsl *h, long a, long b)
{
    long i0 = a - (long)(0.2 * h->fs), n;
    int seq, ack, len, fr, gap;
    const unsigned char *data;
    char s[200];
    if (i0 < 0) i0 = 0;
    n = cap_get(h, i0, b + (long)(0.3 * h->fs));
    qlf_decode(h->qf, h->lin, n, &h->rx); h->rx_from = qlf_rx_body(h->qf, &h->rx);
    fr = frame_from(h, &seq, &ack, &data, &len);
    if (fr < 0) return;
    if (fr == 0) {
        h->st.rx_errors++;
        sprintf(s, "rx burst undecodable (%d chunks)", h->rx.n_chunks); lg(h, s);
        return;
    }
    if (seq == ((h->rx_next - 1) & 0xFF)) return;
    gap = (seq - h->rx_next) & 0xFF;
    h->rx_next = (seq + 1) & 0xFF;
    if (gap) { h->st.lost_frames += gap; sprintf(s, "rx: %d frame(s) lost before seq=%d", gap, seq); lg(h, s); }
    h->st.rx_frames++;
    sprintf(s, "rx seq=%d %dB evm=%.1f%%", seq, len, h->rx.evm_pct); lg(h, s);
    sprintf(s, "DATA seq=%d %dB", seq, len); tr(h, HSL_TR_RX, s, 0);
    if (len && h->io.deliver) h->io.deliver(h->io.u, data, len, seq, h->rx.evm_pct);
}

static void listen_step(hsl *h, double now)     /* _listen (not stream), every 0.25 s */
{
    long n = h->n, a, b;
    if (now - h->last_listen < LISTEN_S) return;
    h->last_listen = now;
    if (!rx_spans(h, h->scan, n, h->c.hang_s, &a, &b, 0, 0)) {
        if (h->scan < n - look_back(h)) h->scan = n - look_back(h);  /* a burst may be starting right now */
        return;
    }
    if ((n - b) >= rx_hang(h, h->c.hang_s)) { oneway_rx(h, a, b); h->scan = b; }
}

static int need_txbuf(hsl *h, long n);

/* _send_oneway's stream branch: body = 4-byte BE length + data + crc16 as 2 BE bytes; _frame_audio, i.e. make_data_audio
   with chunks numbered from 0; played "STREAM nB" with ident=True, so _defer_for_air comes first */
static int stream_tx(hsl *h)
{
    int bl = 4 + h->slen + 2;
    unsigned crc = qlf_crc16(h->sbuf, h->slen);
    unsigned char *body = (unsigned char *)malloc((size_t)bl);
    long m, lead = h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? (long)(h->c.keyup_lead_s * h->fs) : 0;
    double *d;
    char what[40];
    if (!body) return -1;
    body[0] = (unsigned char)((unsigned long)h->slen >> 24); body[1] = (unsigned char)((h->slen >> 16) & 0xFF);
    body[2] = (unsigned char)((h->slen >> 8) & 0xFF); body[3] = (unsigned char)(h->slen & 0xFF);
    memcpy(body + 4, h->sbuf, (size_t)h->slen);
    body[4 + h->slen] = (unsigned char)(crc >> 8); body[5 + h->slen] = (unsigned char)(crc & 0xFF);
    m = qlf_tx_len(h->qf, bl);
    d = m > 0 && need_txbuf(h, m + lead + 16) ? (double *)malloc(sizeof(double) * (size_t)m) : 0;
    if (!d || qlf_tx(h->qf, body, bl, d, m) != m) { free(d); free(body); lg(h, "tx: stream encode failed"); return -1; }
    free(body);
    sprintf(what, "STREAM %dB", h->slen);
    if (dtx_start(h, d, m, 1, TXK_DATA, what) != 0) { free(d); return -1; }
    free(d);
    return 0;
}

static void oneway_tx_step(hsl *h, double now)  /* _send_oneway */
{
    char s[80];
    if (!h->ow) return;
    if (h->ow == OW_TX) {
        if (dtx_poll(h, now)) {
            if (h->last_refused) {                   /* never aired: the send fails, nothing counts as sent */
                h->ow = 0; h->st.sending = 0;
                if (h->io.sent) h->io.sent(h->io.u, 0);
                return;
            }
            h->ow_until = now + h->c.gap_s; h->ow = OW_AFTER;   /* silence so the listener sees separate bursts */
        }
        return;
    }
    if (h->ow == OW_PRE0) {
        if (h->c.sender == 2 && !h->c.initiator && now < h->epoch + 4.0) return;      /* the initiator is still decoding our GO */
        h->ow_until = now + 30.0; h->ow = OW_PRE1;
    }
    if (h->ow == OW_PRE1) {
        if (h->c.sender == 2) {                                                         /* turn-taking: let the peer's burst end */
            if (air_busy_s(h, h->c.hang_s) && !h->c.ignore_busy && now < h->ow_until) return;
            if (air_busy_s(h, 1.5) && !h->c.ignore_busy) { h->ow_until = now + 0.6; h->ow = OW_PRE2; return; }
        }
        h->ow = OW_PIECE;
    }
    if (h->ow == OW_PRE2) { if (now < h->ow_until) return; h->ow = OW_PIECE; }
    if (h->ow == OW_AFTER) { if (now < h->ow_until) return; h->ow = OW_PIECE; }
    if (h->ow == OW_PIECE) {
        int piece, seq;
        if (h->spos >= h->slen) {
            h->ow = 0; h->st.sending = 0;
            if (h->io.sent) h->io.sent(h->io.u, 1);
            return;
        }
        if (h->c.mode == HSL_MODE_STREAM) {          /* one burst: [len u32 BE][data][crc16 u16 BE] over the chunks */
            if (stream_tx(h) != 0) {
                h->ow = 0; h->st.sending = 0;
                if (h->io.sent) h->io.sent(h->io.u, 0);
                return;
            }
            h->st.tx_frames++;
            h->spos = h->slen;
            h->ow = OW_TX;
            return;
        }
        piece = h->slen - h->spos; if (piece > h->st.capacity) piece = h->st.capacity;
        seq = h->tx_seq; h->tx_seq = (h->tx_seq + 1) & 0xFF;
        sprintf(s, "DATA seq=%d %dB", seq, piece);
        if (dtx_frame(h, seq, 0, h->sbuf + h->spos, piece, 1, TXK_DATA, s) != 0) {
            h->ow = 0; h->st.sending = 0;
            if (h->io.sent) h->io.sent(h->io.u, 0);
            return;
        }
        h->st.tx_frames++;
        h->spos += piece;
        h->ow = OW_TX;
    }
}

/* ---- half: table change during the link (ofdm_link.py "table change", linktable.py RxTableTracker) ---- */

static const double TRK_FLOOR[11] = { 0.0, 4.0, 7.0, 12.5, 14.0, 0.0, 21.0, 0.0, 27.0, 0.0, 33.0 };   /* SNR_FLOOR_DB by bits */

static int level_for(double snr_db)                /* the highest level whose floor the SNR clears; only ever lowers */
{
    static const int lv[7] = { 10, 8, 6, 4, 3, 2, 1 };
    int i;
    for (i = 0; i < 7; i++) if (snr_db - TRK_MARGIN_DB >= TRK_FLOOR[lv[i]]) return lv[i];
    return 0;
}

static int next_level(int b, int max_bits)       /* the next VALID level above b, 0 = none (<= max_bits) */
{
    static const int lv[7] = { 1, 2, 3, 4, 6, 8, 10 };
    int i;
    for (i = 0; i < 7; i++) if (lv[i] > b && lv[i] <= max_bits) return lv[i];
    return 0;
}

static double snr_db(double err, double ref)
{
    return 10.0 * log10((ref > 1e-20 ? ref : 1e-20) / (err > 1e-20 ? err : 1e-20));
}

/* take_payload: the part of a payload that fits the window now into the frame in flight; the rest waits in the tail */
static void take_payload(hsl *h, const unsigned char *d, int n)
{
    int cap = h->st.capacity > 1 ? h->st.capacity : 1;
    char s[120];
    if (n > cap) {
        static unsigned char rest[2 * QLF_MAX_DATA2];
        int r = n - cap, t = h->tail_len;
        memcpy(rest, d + cap, (size_t)r); memcpy(rest + r, h->tail_data, (size_t)t);
        if (r + t > QLF_MAX_DATA2) t = QLF_MAX_DATA2 - r;
        memcpy(h->tail_data, rest, (size_t)(r + t)); h->tail_len = r + t;
        sprintf(s, "table: payload split, %d B now and %d B in the next frame", cap, h->tail_len); lg(h, s);
        n = cap;
    }
    if (d != h->if_data) memmove(h->if_data, d, (size_t)n);
    h->if_len = n;
}

/* describe_change: 'carriers 12,13 -> 0; 20 4->2; 61 carriers 214 -> 196 bits/symbol' (cut at cap) */
static void describe_change(const int *old, const int *nw, int n, char *o, int cap)
{
    int i, on = 0, so = 0, sn = 0, first = 1, any_off = 0;
    char t[32];
    o[0] = 0;
#define APP(str) do { if ((int)(strlen(o) + strlen(str)) < cap - 48) strcat(o, str); } while (0)
    for (i = 0; i < n; i++) if (old[i] != nw[i] && nw[i] == 0) {
        sprintf(t, "%s%d", first ? "carriers " : ",", i); APP(t); first = 0; any_off = 1;
    }
    if (any_off) APP(" -> 0");
    first = 1;
    for (i = 0; i < n; i++) if (old[i] != nw[i] && nw[i] != 0) {
        sprintf(t, "%s%d %d->%d", first ? (any_off ? "; " : "") : ", ", i, old[i], nw[i]); APP(t); first = 0;
    }
#undef APP
    for (i = 0; i < n; i++) { so += old[i]; sn += nw[i]; on += nw[i] > 0; }
    sprintf(o + strlen(o), "; %d carriers %d -> %d bits/symbol", on, so, sn);
}

static int tbl_payload(hsl *h, unsigned char *out)        /* _tbl_payload */
{
    unsigned crc = qlf_crc16(h->st.peer_tx_bat, h->st.peer_tx_len);
    int n = 0;
    out[n++] = 'T'; out[n++] = 'B'; out[n++] = 'L'; out[n++] = '1';
    out[n++] = (unsigned char)h->p_gen[0];
    out[n++] = (unsigned char)(crc >> 8); out[n++] = (unsigned char)(crc & 0xFF);
    memcpy(out + n, h->p_wire[0], (size_t)h->p_len[0]); n += h->p_len[0];
    crc = qlf_crc16(out, n);
    out[n++] = (unsigned char)(crc >> 8); out[n++] = (unsigned char)(crc & 0xFF);
    return n;
}

static int tbl_parse(const unsigned char *d, int n, int *gen, unsigned *proof, const unsigned char **wire, int *wl)
{
    if (n < TBL_HDR + 1 + 2 || memcmp(d, "TBL1", 4)) return 0;
    if (qlf_crc16(d, n - 2) != (((unsigned)d[n - 2] << 8) | d[n - 1])) return 0;
    *gen = d[4]; *proof = ((unsigned)d[5] << 8) | d[6];
    *wire = d + TBL_HDR; *wl = n - TBL_HDR - 2;
    return 1;
}

/* ---- frames sized in time, FRAME_TIMING.md 3.2, on every link type that can: the chunk bytes of each direction from
   its own table, at both ends alike, again at every table change ---- */
#define HDRL(h) ((h)->fm ? QLF_HDR2 : QLF_HDR)      /* the data frame header this link sends */
/* an arq link with a carrier schedule or reserved TX windows: both count chunks of one size, so the size comes from
   frame_ms once on the direction's own table, at most 256 B, and the frames keep the 6-byte header */
static int sch_eligible(const hsl *h)
{
    return h->c.mode == HSL_MODE_ARQ && (h->c.schedule_tx[0] || h->c.schedule_rx[0] || h->c.tx_window_chunks > 0);
}
static int fm_eligible(const hsl *h)            /* the v2 frame on this link: half, oneway, arq; no schedule or window */
{
    return h->c.mode == HSL_MODE_HALF || h->c.mode == HSL_MODE_ONEWAY || (h->c.mode == HSL_MODE_ARQ && !sch_eligible(h));
}
static int fd_eligible(const hsl *h)            /* chunks sized in time, frames as now: full and bcast; no schedule or window */
{
    return (h->c.mode == HSL_MODE_FULL || h->c.mode == HSL_MODE_BCAST)
        && !h->c.schedule_tx[0] && !h->c.schedule_rx[0] && h->c.tx_window_chunks <= 0;
}
static int fm_sized(const hsl *h)
{
    return h->c.frame_ms > 0.0 && (h->c.mode == HSL_MODE_STREAM || fm_eligible(h) || fd_eligible(h) || sch_eligible(h));
}
/* the chunk for one table: frame_ms of data symbols, grown to hold frame_min_bytes after the header up to frame_max_ms;
   a half window caps the time.  -1 when the table carries nothing; *syms its data symbols */
static int fm_chunk_b(const hsl *h, const qlf_cfg *qc, int b, int *syms, int *floor_lost)
{
    int c, sy = 0, want = h->c.frame_min_bytes + (h->fd || h->fsch ? QLF_HDR : QLF_HDR2);
    double ms = h->c.frame_ms, mx = h->c.frame_max_ms > ms ? h->c.frame_max_ms : ms, sym_ms = 1000.0 * qlf_symbol_s(qc);
    if (floor_lost) *floor_lost = 0;
    if (b < 1 || sym_ms <= 0.0) return -1;
    if (h->c.mode == HSL_MODE_HALF) {            /* one chunk at least must fit the window, preamble and lead included */
        double lead = h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? h->c.keyup_lead_s : 0.0;
        double win = 1000.0 * (h->c.window_s - 2 * h->c.guard_s - lead) - 4.0 * sym_ms;
        if (win < sym_ms) win = sym_ms;
        if (mx > win) mx = win;
        if (ms > mx) ms = mx;
    }
    c = qlf_bytes_for_ms(qc, b, ms, &sy);
    while (c > 0 && c < want && ms + sym_ms <= mx + 1e-9) { ms += sym_ms; c = qlf_bytes_for_ms(qc, b, ms, &sy); }
    if (c > 0 && c < want && floor_lost) *floor_lost = 1;
    if (c > 0 && h->fd) {                        /* full and bcast: never under chunk_bytes, so a queued piece always fits */
        if (c < h->c.chunk_bytes) c = h->c.chunk_bytes;
        if (c > FD_MAX_CHUNK) c = FD_MAX_CHUNK;
    }
    if (c > 256 && h->fsch) c = 256;             /* schedule and window chunks are read from qlf_frm.chunk */
    if (syms) *syms = sy;
    return c;
}
static int fm_chunk(const hsl *h, const qlf_cfg *qc, const unsigned char *raw, int len, int *syms, int *floor_lost)
{
    return fm_chunk_b(h, qc, qlf_table_bits(qc, raw, len), syms, floor_lost);
}
static void fm_sizes(hsl *h, const qlf_cfg *qc, const unsigned char *tx, int txl, const unsigned char *rx, int rxl,
                     int *tc, int *rc, const char *why)
{
    int ts = 0, rs = 0, tl = 0, rl = 0, a, b;
    char s[300];
    a = fm_chunk(h, qc, tx, txl, &ts, &tl); b = fm_chunk(h, qc, rx, rxl, &rs, &rl);
    *tc = a > 0 ? a : h->c.chunk_bytes; *rc = b > 0 ? b : h->c.chunk_bytes;
    h->fm_tx_syms = a > 0 ? ts : 0; h->fm_rx_syms = b > 0 ? rs : 0;
    h->fm_sym_s = qlf_symbol_s(qc);
    sprintf(s, "frame_ms %g%s: tx %d B in %d data symbols, rx %d B in %d%s", h->c.frame_ms, why, *tc, ts, *rc, rs,
            tl || rl ? "; frame_min_bytes does not fit frame_max_ms, the floor loses" : "");
    lg(h, s);
}
static void fm_big_for(hsl *h, qlf *q)          /* chunks over 256 B: the frame body goes to fm_big */
{
    if (!h->fm || !q) return;
    if (!h->fm_big) {
        h->fm_big_cap = QLF_HDR2 + QLF_MAX_DATA2 + QLF_MAX_CHUNK;
        h->fm_big = (unsigned char *)malloc((size_t)h->fm_big_cap);
        if (!h->fm_big) { h->fm_big_cap = 0; lg(h, "frame_ms: out of memory for the RX body"); return; }
    }
    qlf_set_big(q, h->fm_big, h->fm_big_cap);
}
static int fm_cap(const hsl *h)                 /* one chunk a frame: oneway and arq */
{
    int c = qlf_tx_chunk(h->qf) - QLF_HDR2;
    return c > QLF_MAX_DATA2 ? QLF_MAX_DATA2 : c;
}

/* a new data plane on these raw tables; 0 = kept the old one (err logged) */
static qlf *new_plane(hsl *h, const unsigned char *tx, int txl, const unsigned char *rx, int rxl)
{
    char e[200], s[260];
    qlf *q;
    if (h->fm) {                                 /* the sizes follow the new tables */
        int tc, rc;
        fm_sizes(h, &h->qc, tx, txl, rx, rxl, &tc, &rc, " at the table change");
        q = qlf_new_cb(&h->qc, tc, rc, tx, txl, rx, rxl, e, (int)sizeof e);
        fm_big_for(h, q);
    } else q = qlf_new(&h->qc, tx, txl, rx, rxl, e, (int)sizeof e);
    if (!q) { sprintf(s, "table: data plane rebuild failed: %.200s", e); lg(h, s); }
    return q;
}

static void trk_reset(hsl *h, const int *bat)      /* RxTableTracker.reset(bat) */
{
    memcpy(h->trk_bat, bat, sizeof(int) * (size_t)qlf_n_data(h->qf));
    h->n_hist = 0; h->have_prev = 0;
}

static void pend_cut(hsl *h, int i)                /* del _rx_pend[i:] */
{
    int k;
    for (k = i; k < h->n_pend; k++) { qlf_free(h->p_qf[k]); h->p_qf[k] = 0; }
    if (i < h->n_pend) h->n_pend = i;
}

/* _grade: RxTableTracker.observe over this window's decode at the newest candidate (h->qq), then queue the update.
   The base is the lowest of the current table and every candidate: the peer may be on any of them.  Down on trouble
   (_lowered, held table_fall_s after the last change); on clean frames with nothing out, a loaded carrier one level
   up when it clears the next floor by margin + TRK_UP_HYST_DB over TRK_HISTORY frames (_raised, held table_rise_s). */
static qlf *plane_dx(hsl *h, const int *txb, const int *rxb);
static double ec_rto(hsl *h);
static void dx_rates(hsl *h);

/* _ask_table: queue `nw` for the peer's TX as the next generation (half's update, also full duplex's stream) */
static void ask_table(hsl *h, const int *base, const int *nw, const char *why, const char *how)
{
    int n = qlf_n_data(h->qf), wl, k, size, room = h->st.capacity > 0 ? h->st.capacity : 0;
    unsigned char w[HSW_MAX_BYTES];
    char d[1200], s[1400];
    qlf *pq;
    wl = hsw_bat_to_bytes(nw, n, w, (int)sizeof w);
    size = TBL_HDR + wl + 2;
    if (wl <= 0 || (size > room && !(h->c.mode == HSL_MODE_FULL && room > TBF_HDR
                                     && (size + room - TBF_HDR - 1) / (room - TBF_HDR) <= TBF_MAX))) {
        sprintf(s, "table: a %d B table does not fit one of our frames (%d B a window): table change off for this link",
                wl, h->st.capacity); lg(h, s);
        h->trk = 0;
        return;
    }
    pq = h->c.mode == HSL_MODE_FULL ? plane_dx(h, qlf_tx_bat(h->qf), nw) : new_plane(h, h->st.my_tx_bat, h->st.my_tx_len, w, wl);
    if (!pq) return;
    if (h->n_pend == TABLE_KEEP) pend_cut(h, TABLE_KEEP - 1);         /* del _rx_pend[TABLE_KEEP:] after the insert */
    for (k = h->n_pend; k > 0; k--) {                                 /* insert(0, ...) */
        h->p_gen[k] = h->p_gen[k - 1]; h->p_sent[k] = h->p_sent[k - 1]; h->p_len[k] = h->p_len[k - 1];
        memcpy(h->p_bat[k], h->p_bat[k - 1], sizeof(int) * (size_t)n);
        memcpy(h->p_wire[k], h->p_wire[k - 1], (size_t)h->p_len[k - 1]);
        h->p_qf[k] = h->p_qf[k - 1]; h->p_t[k] = h->p_t[k - 1];
    }
    h->p_gen[0] = ((h->n_pend ? h->p_gen[1] : h->st.rx_gen) + 1) & 0xFF;
    h->p_sent[0] = 0; h->p_len[0] = wl; h->p_qf[0] = pq; h->p_t[0] = -1.0;
    memcpy(h->p_bat[0], nw, sizeof(int) * (size_t)n);
    memcpy(h->p_wire[0], w, (size_t)wl);
    h->n_pend++;
    h->tbl_due = 1;
    h->t_change = h->ref_t;                                  /* tracker.changed() */
    describe_change(base, h->p_bat[0], n, d, (int)sizeof d);
    sprintf(s, "table: frames from %d %s (%s); asking for gen %d: %s", h->c.peer_id, how, why, h->p_gen[0], d); lg(h, s);
}

static void grade(hsl *h, int lost)
{
    const int *cur = qlf_rx_bat(h->qf);
    int n = qlf_n_data(h->qf), i, j, k, trouble = 0, changed = 0, any = 0, same = 1, wl, raise = 0;
    int base[HSW_MAX_CARRIERS], lost_twice;
    double low = 0.0;
    char why[64], d[1200], s[1400];
    qlf_q *q = h->qq;
    qlf *pq;
    if (!h->trk || (!q->n_ok && !q->have_fail)) return;
    lost_twice = lost > 0 && h->prev_lost;                   /* observe(): full duplex, chunks lost in two polls */
    h->prev_lost = lost > 0;
    for (i = 0; i < n; i++) {
        base[i] = cur[i];
        for (k = 0; k < h->n_pend; k++) if (h->p_bat[k][i] < base[i]) base[i] = h->p_bat[k][i];
        same &= base[i] == h->trk_bat[i];
    }
    if (!same) trk_reset(h, base);
    if (q->n_ok) {
        h->have_prev = 0;
        for (i = 0; i < q->n_ok && i < QLF_MAX_STATS; i++) if (q->ok_head[i] < TRK_HEADROOM) { trouble = 1; low = q->ok_head[i]; }
        for (j = 0; j < q->n_ok_kept; j++) {                 /* _hist.append, keep the last TRK_HISTORY */
            if (h->n_hist == TRK_HISTORY) {
                memmove(h->hist_err, h->hist_err + n, sizeof(double) * (size_t)n * (TRK_HISTORY - 1));
                memmove(h->hist_ref, h->hist_ref + n, sizeof(double) * (size_t)n * (TRK_HISTORY - 1));
                h->n_hist--;
            }
            memcpy(h->hist_err + (size_t)h->n_hist * n, q->ok_err[j], sizeof(double) * (size_t)n);
            memcpy(h->hist_ref + (size_t)h->n_hist * n, q->ok_ref[j], sizeof(double) * (size_t)n);
            h->n_hist++;
        }
        for (i = 0; i < n; i++) {
            double e = 0.0, r = 0.0;
            for (k = 0; k < h->n_hist; k++) { e += h->hist_err[(size_t)k * n + i]; r += h->hist_ref[(size_t)k * n + i]; }
            h->trk_snr[i] = snr_db(e, r);
        }
        if (!trouble && lost_twice) { trouble = 2; sprintf(why, "%d chunk(s) lost, and in the poll before", lost); }
        if (!trouble) {                                      /* frames clean: only a step up (_raised) */
            int mb = h->c.probe.max_bits > 0 ? h->c.probe.max_bits : 6;
            /* up only from a settled table: nothing out for the peer's TX, no probe asked for */
            if (h->n_pend || h->prq_on || h->n_hist < TRK_HISTORY || h->ref_t - h->t_change < h->c.table_rise_s) return;
            for (i = 0; i < n; i++) {
                int b0 = h->trk_bat[i], nx = b0 > 0 ? next_level(b0, mb) : 0;
                h->trk_new[i] = nx && h->trk_snr[i] - TRK_MARGIN_DB - TRK_UP_HYST_DB >= TRK_FLOOR[nx] ? nx : b0;
                raise += h->trk_new[i] != b0;
            }
            if (!raise) return;
            sprintf(why, "frames clean, %d carrier(s) clear the next floor + %g dB", raise, TRK_MARGIN_DB + TRK_UP_HYST_DB);
            changed = any = 1;
        } else if (trouble == 1) sprintf(why, "RS headroom %.0f%%", low);
    } else {
        for (i = 0; i < n; i++) h->trk_snr[i] = snr_db(q->fail_err[i], q->fail_ref[i]);
        if (!h->have_prev) {                                 /* graded on the second in a row */
            memcpy(h->prev_snr, h->trk_snr, sizeof(double) * (size_t)n); h->have_prev = 1;
            return;
        }
        for (i = 0; i < n; i++) {                            /* np.fmax(prev, snr); _prev_fail = snr */
            double now = h->trk_snr[i];
            if (h->prev_snr[i] > now) h->trk_snr[i] = h->prev_snr[i];
            h->prev_snr[i] = now;
        }
        strcpy(why, "2 frames failed in a row");
    }
    if (!raise) {
        if (h->ref_t - h->t_change < h->c.table_fall_s) return;          /* step down held */
        for (i = 0; i < n; i++) {                            /* _lowered, against the tracker's table */
            int b0 = h->trk_bat[i], lv = b0 > 0 ? level_for(h->trk_snr[i]) : 0;
            h->trk_new[i] = b0 > 0 && lv < b0 ? lv : b0;
            changed |= h->trk_new[i] != b0;
            any |= h->trk_new[i] > 0;
        }
    }
    if (!changed) return;
    if (!any) { sprintf(s, "table: %s: every carrier under its floor, no table left to send on", why); lg(h, s); return; }
    ask_table(h, h->trk_bat, h->trk_new, why, raise ? "show room" : "in trouble");
    (void)wl; (void)pq; (void)d;
}

static void table_confirmed(hsl *h, int i)         /* _table_confirmed(_rx_pend[i]) */
{
    int k, on = 0, bits = 0, gen = h->p_gen[i];
    char s[200];
    qlf *q = h->c.mode == HSL_MODE_FULL ? plane_dx(h, qlf_tx_bat(h->qf), h->p_bat[i])
           : new_plane(h, h->st.my_tx_bat, h->st.my_tx_len, h->p_wire[i], h->p_len[i]);   /* our TX table may have
                                                                       changed since the candidate's plane was built */
    if (!q) return;
    qlf_free(h->qf); h->qf = q;
    memcpy(h->st.peer_tx_bat, h->p_wire[i], (size_t)h->p_len[i]); h->st.peer_tx_len = h->p_len[i];
    h->st.rx_gen = gen; h->st.table_changes_rx++;
    pend_cut(h, i);                                  /* it and the older ones; newer ones may still come */
    h->tbl_due = h->n_pend > 0 && h->p_sent[0] < TABLE_SENDS;
    trk_reset(h, qlf_rx_bat(h->qf));
    if (h->c.mode == HSL_MODE_FULL) { h->rx_len = 0; dx_rates(h); }   /* _ec_fill sizes the peer's chunks from its table */
    for (k = 0; k < qlf_n_data(h->qf); k++) { on += qlf_rx_bat(h->qf)[k] > 0; bits += qlf_rx_bat(h->qf)[k]; }
    sprintf(s, "table: %d is sending at gen %d (%d carriers, %d bits/symbol); link stays up", h->c.peer_id, gen, on, bits);
    lg(h, s);
}

static void table_unseen2(hsl *h, int decoded, int settled)   /* _table_unseen: decoded = a frame came at the current
                                                                  table; settled = 0 (full duplex): our last send is
                                                                  still within a round trip, keep it */
{
    char s[200];
    if (decoded && !settled) return;
    if (decoded) pend_cut(h, 1);                     /* the peer moves forward only: the older ones never landed */
    if (h->p_sent[0] < TABLE_SENDS) h->tbl_due = h->p_sent[0] > 0;
    else if (decoded) {
        sprintf(s, "table: gen %d not taken up after %d sends (frames still come at gen %d), dropped; graded again on trouble",
                h->p_gen[0], h->p_sent[0], h->st.rx_gen); lg(h, s);
        pend_cut(h, 0); h->tbl_due = 0;
    } else h->tbl_due = 0;                           /* stop sending; still a decode candidate */
}
static void table_unseen(hsl *h, int decoded) { table_unseen2(h, decoded, 1); }

/* _capacity at the current TX table (data_up's loop); 0 = not one frame fits */
static int half_capacity(hsl *h)
{
    double lead = h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? h->c.keyup_lead_s : 0.0;   /* keyup_lead() */
    double usable = h->c.window_s - 2 * h->c.guard_s - lead;   /* the lead tone sits inside our window, before the frame */
    int n = 0, cap, cb = qlf_tx_chunk(h->qf), mx = h->fm ? QLF_MAX_DATA2 : 255;
    while (n < 64 && (double)qlf_tx_len(h->qf, (n + 1) * cb) / h->fs <= usable) n++;
    if (!n) return 0;
    cap = n * cb - HDRL(h);
    return cap > mx ? mx : cap;
}

static void on_table(hsl *h, int gen, unsigned proof, const unsigned char *wire, int wl)   /* _on_table */
{
    int nb[HSW_MAX_CARRIERS], i, any = 0, cap, old_cap = h->st.capacity;
    int old[HSW_MAX_CARRIERS];
    char d[1200], s[1400];
    qlf *q;
    (void)proof;                                     /* not checked: see _on_table */
    { int dg = (gen - h->st.tx_gen) & 0xFF; if (dg == 0 || dg >= 128) return; }   /* the one we are on, or older */
    if (h->c.mode == HSL_MODE_FULL) {                /* data_bat(wire, fs, our TX band); capacity stays */
        int ntx = qlf_n_data_tx(h->qf);
        if (wl > HSW_MAX_BYTES || hsw_bytes_to_bat(wire, wl, ntx, nb) < 0) {
            sprintf(s, "table: TBL1 gen %d unreadable, ignored", gen); lg(h, s); return;
        }
        for (i = 0; i < ntx; i++) any |= nb[i] > 0;
        if (!any) { sprintf(s, "table: TBL1 gen %d has no carriers, ignored", gen); lg(h, s); return; }
        q = plane_dx(h, nb, qlf_rx_bat(h->qf));
        if (!q) return;
        memcpy(old, qlf_tx_bat(h->qf), sizeof(int) * (size_t)ntx);
        qlf_free(h->qf); h->qf = q;
        memcpy(h->st.my_tx_bat, wire, (size_t)wl); h->st.my_tx_len = wl;
        h->st.tx_gen = gen; h->st.table_changes_tx++;
        dx_rates(h);                                 /* chunk airtime and the ec duty follow the table */
        describe_change(old, nb, ntx, d, (int)sizeof d);
        sprintf(s, "table: %d graded our TX, now gen %d: %s", h->c.peer_id, gen, d);
        lg(h, s);
        return;
    }
    if (wl > HSW_MAX_BYTES || hsw_bytes_to_bat(wire, wl, qlf_n_data(h->qf), nb) < 0) {
        sprintf(s, "table: TBL1 gen %d unreadable, ignored", gen); lg(h, s); return;
    }
    for (i = 0; i < qlf_n_data(h->qf); i++) any |= nb[i] > 0;
    if (!any) { sprintf(s, "table: TBL1 gen %d has no carriers, ignored", gen); lg(h, s); return; }
    q = new_plane(h, wire, wl, h->st.peer_tx_bat, h->st.peer_tx_len);
    if (!q) return;
    memcpy(old, qlf_tx_bat(h->qf), sizeof(int) * (size_t)qlf_n_data(h->qf));
    { qlf *o = h->qf; h->qf = q; cap = half_capacity(h);
      if (!cap) {
          h->qf = o; qlf_free(q);
          sprintf(s, "table: TBL1 gen %d refused: window_s=%g guard_s=%g keyup_lead_s=%g leaves no room for one %d-byte frame",
                  gen, h->c.window_s, h->c.guard_s, h->c.keyup_tone ? h->c.keyup_lead_s : 0.0, h->c.chunk_bytes); lg(h, s);
          return;
      }
      qlf_free(o); }
    h->st.capacity = cap;
    memcpy(h->st.my_tx_bat, wire, (size_t)wl); h->st.my_tx_len = wl;
    h->st.tx_gen = gen; h->st.table_changes_tx++;
    if (h->inflight) {
        h->if_sends = h->if_sends > 0 ? h->if_sends - 1 : 0;      /* the peer spent that window on the update */
        take_payload(h, h->if_data, h->if_len);
    }
    describe_change(old, nb, qlf_n_data(h->qf), d, (int)sizeof d);
    if (h->st.capacity != old_cap) sprintf(s, "table: %d graded our TX, now gen %d: %s; capacity %d -> %d B", h->c.peer_id, gen, d, old_cap, h->st.capacity);
    else sprintf(s, "table: %d graded our TX, now gen %d: %s", h->c.peer_id, gen, d);
    lg(h, s);
}

/* ---- half: the windows ---- */

/* _next_frame: 1 and (seq, ack, data, n) for this window, 0 to stay silent */
static int next_frame(hsl *h, int *seq, int *ack, const unsigned char **data, int *n)
{
    char s[80];
    if (!h->inflight && h->pend) {
        h->inflight = 1; h->if_seq = h->tx_seq; take_payload(h, h->pend_data, h->pend_len);    /* a table change may have shrunk the window */
        h->if_sends = 0; h->tx_seq = (h->tx_seq + 1) & 0xFF;
    }
    if (h->inflight && h->if_sends > h->c.retries) {
        h->st.fail_count++;
        sprintf(s, "no ACK after %d retries", h->c.retries); lg(h, s);
        h->inflight = 0;
        complete(h, 0);
    }
    if (h->inflight) {
        h->if_sends++;
        if (h->if_sends > 1) { h->st.retry_count++; sprintf(s, "retry: attempt %d", h->if_sends - 1); lg(h, s); }
        h->owe_ack = 0;
        *seq = h->if_seq; *ack = h->rx_next; *data = h->if_data; *n = h->if_len;
        return 1;
    }
    if (h->owe_ack) {
        h->owe_ack = 0;
        *seq = (h->tx_seq - 1) & 0xFF; *ack = h->rx_next; *data = 0; *n = 0;
        return 1;
    }
    return 0;
}

int hsl_id_ext_windows(double need, double window_s, double guard_s)    /* ofdm_link.id_ext_windows */
{
    double over = need - (window_s - 2.0 * guard_s);
    return over <= 1e-9 ? 0 : (int)ceil(over / window_s - 1e-9);
}

static void idx_payload(int windows, unsigned char *p)
{
    unsigned c;
    memcpy(p, "IDX1", 4); p[4] = (unsigned char)windows;
    c = hsm_crc16(p, 5); p[5] = (unsigned char)(c >> 8); p[6] = (unsigned char)(c & 0xFF);
}

static int idx_parse(const unsigned char *d, int n)    /* _idx_parse: the windows, 0 = not an IDX1 frame */
{
    if (n != IDX_LEN || memcmp(d, "IDX1", 4) || hsm_crc16(d, 5) != (((unsigned)d[5] << 8) | d[6])) return 0;
    return d[4] >= 1 && d[4] <= IDX_MAX_WINDOWS ? d[4] : 0;
}

static double lead_s(const hsl *h) { return h->c.keyup_tone && h->c.keyup_lead_s > 0.0 ? h->c.keyup_lead_s : 0.0; }

/* the IDN1 payload of callsign call into out[IDN_MAX]; its length, or 0 when call is not one it carries */
static int idn_payload(const char *call, unsigned char *out)
{
    int n = hsm_ident_body(call, out + 4);
    unsigned c;
    if (n <= 0) return 0;
    memcpy(out, "IDN1", 4);
    c = hsm_crc16(out + 4, n);
    out[4 + n] = (unsigned char)(c >> 8); out[5 + n] = (unsigned char)c;
    return n + 6;
}

/* 1 and the callsign into call[HSM_IDENT_MAX + 1] when d is an IDN1 payload, else 0 */
static int idn_parse(const unsigned char *d, int n, char *call)
{
    unsigned c;
    if (n < 7 || n > IDN_MAX || memcmp(d, "IDN1", 4)) return 0;
    c = hsm_crc16(d + 4, n - 6);
    if (d[n - 2] != (unsigned char)(c >> 8) || d[n - 1] != (unsigned char)c) return 0;
    return hsm_ident_call(d + 4, n - 6, call) == 0;
}

/* an in-frame station ID: its IDN1 payload into pl when one is due, 0 when none; take 1 marks it sent */
static int idn_due(hsl *h, unsigned char *pl, int take)
{
    char call[HSM_IDENT_MAX + 8];
    if (!h->id_frame || h->id_frame(h->id_fu, call, 0) <= 0) return 0;
    if (!idn_payload(call, pl)) return 0;
    if (take) h->id_frame(h->id_fu, call, 1);
    return idn_payload(call, pl);
}

static void idn_heard(hsl *h, const char *call)
{
    char s[80];
    sprintf(s, "rx IDN DE %s", call); lg(h, s);
    if (h->id_frame_heard) h->id_frame_heard(h->id_fu, call);
}

/* _window_id: a due station ID takes this window's slot; one longer than the slot gets IDX1 + the ID over added
   windows.  prev: an ID slot went out since our last window frame, so this window goes to the frame, or to giving up
   on one out of retries.  1 a burst started, 0 none: none due, too long, refused or the frame's turn; 2 held by the
   TX rules: ask again next poll. */
static int window_id_go(hsl *h, double now, double w_end, int prev)
{
    double W = h->c.window_s, g = h->c.guard_s, lead = lead_s(h), air, f_air;
    unsigned char pl[IDX_LEN];
    char s[200];
    float *pcm;
    long n;
    int r, ext, seq, ack;
    if (!h->id_slot || h->id_refused || h->id_phase) return 0;
    if (prev && (h->inflight || h->pend || h->owe_ack || (h->tbl_due && h->n_pend))) return 0;
    pcm = h->id_slot(h->id_u, &n);
    if (!pcm) return 0;
    air = (double)n / h->fs;
    if (air <= W - 2.0 * g - lead) {
        r = gate_ok(h, air + lead, w_end - air - lead, now, "ID");
        h->id_refused = r < 0;
        if (r != 1) { free(pcm); return r == 2 ? 2 : 0; }
        if (h->id_sent) h->id_sent(h->id_u, n, "window slot");
        r = dtx_start_raw(h, pcm, n, TXK_ID, "ID");
        free(pcm);
        if (r) return 0;
        h->id_phase = 2; h->id_ext = 0;
        return 1;
    }
    f_air = (double)qlf_tx_len(h->qf, HDRL(h) + IDX_LEN) / h->fs + lead;
    ext = hsl_id_ext_windows(f_air + OWN_GAP_S + lead + air, W, g);
    if (ext > IDX_MAX_WINDOWS) {
        if (!h->id_warned) {
            h->id_warned = 1;
            sprintf(s, "ident: %.1fs needs %d more windows, over %d; lengthen window_s or rely on the end-of-transmission ID", air, ext, IDX_MAX_WINDOWS);
            lg(h, s);
        }
        free(pcm);
        return 0;
    }
    /* cleared on the ID, the longer burst, before either keys: the slot must end by the extended window's end */
    r = gate_ok(h, air + lead, w_end + ext * W - (f_air + OWN_GAP_S + air + lead), now, "ID slot");
    h->id_refused = r < 0;
    if (r != 1) { free(pcm); return r == 2 ? 2 : 0; }
    idx_payload(ext, pl);
    seq = (h->tx_seq - 1) & 0xFF; ack = h->rx_next;
    sprintf(s, "IDX windows=%d ack=%d", ext, ack);
    if (dtx_frame(h, seq, ack, pl, IDX_LEN, 0, TXK_WIN, s) != 0) { free(pcm); return 0; }
    h->owe_ack = 0; h->if_ack = ack; h->tx_tbl = 1;                     /* the IDX1 frame carries our ACK */
    h->st.tx_frames++;
    sprintf(s, "window slot, %d window%s added", ext, ext == 1 ? "" : "s");
    if (h->id_sent) h->id_sent(h->id_u, n, s);
    h->id_pcm = pcm; h->id_n = n; h->id_ext = ext; h->id_phase = 1;
    sprintf(s, "ident: %.1fs ID in an extended slot, %d window%s added", air, ext, ext == 1 ? "" : "s"); lg(h, s);
    return 1;
}

/* the ID slot never takes two of our windows in a row while a frame waits: an id_interval_s shorter than our window
   cycle would otherwise starve the frame for good, so the frame goes and the due ID is owed, for main.c's
   end-of-transmission timer */
static int window_id(hsl *h, double now, double w_end)
{
    int r = window_id_go(h, now, w_end, h->id_prev);
    if (r == 1) h->id_prev = 1;                        /* cleared when a window frame starts, in tx_window */
    return r;
}

/* the data bytes the next window frame carries, without taking it: -1 = nothing to send (_peek_len) */
static int peek_len(hsl *h)
{
    if (h->inflight) return h->if_sends <= h->c.retries ? h->if_len : -1;
    if (h->pend) return h->pend_len < (h->st.capacity > 0 ? h->st.capacity : 1) ? h->pend_len : (h->st.capacity > 0 ? h->st.capacity : 1);
    return h->owe_ack ? 0 : -1;
}

static void refused_frame(hsl *h)                /* _refused_frame: the send fails now, not in a retry loop */
{
    if (h->inflight || h->pend) { h->st.fail_count++; h->inflight = 0; complete(h, 0); }
    h->owe_ack = 0;
}

/* _tx_window: 1 when a burst was started, 0 for a silent or skipped window, 2 while the TX rules hold it inside the
   window.  Every frame is cleared with the gate before anything is taken or counted. */
/* ---- half re-probe, ofdm.half_reprobe: FRAME_TIMING.md 3.7a B2 on half windows, the probe in window-sized parts ---- */
static int prq_payload(int rid, unsigned char *o);
static int prq_parse(const unsigned char *d, int n);
static void probe_merge(hsl *h, const hsp_result *r);

static int hp_setup(hsl *h)                     /* the sender's parts: 0 when no part holds enough symbols */
{
    double room = h->c.window_s - 2.0 * h->c.guard_s - lead_s(h) - 0.3, ps;
    hsp_cfg pc;
    char e[200], s[200];
    int k, n;
    if (h->hp_ready) return h->hp_k;
    h->hp_ready = 1; h->hp_k = 0;
    if (room < 0.3) { lg(h, "re-probe: the window leaves no room for a probe part"); return 0; }
    if ((double)hsp_tx_len(h->pr) / h->fs <= room) { h->hp_k = 1; return 1; }
    pc = h->c.probe;
    for (ps = room, k = 0; ps > 0.05 && k < 400; ps -= 0.05, k++) {
        pc.probe_s = ps;
        hsp_free(h->pr_win);
        h->pr_win = hsp_new(&pc, h->cwin, e, (int)sizeof e);
        if (h->pr_win && (double)hsp_tx_len(h->pr_win) / h->fs <= room) break;
    }
    n = h->pr_win ? hsp_full_syms(h->pr_win) : 0;
    if (!h->pr_win || n < 12 || (double)hsp_tx_len(h->pr_win) / h->fs > room) {
        hsp_free(h->pr_win); h->pr_win = 0;
        lg(h, "re-probe: a window holds too few probe symbols; no probe goes");
        return 0;
    }
    h->hp_k = (hsp_full_syms(h->pr) + n - 1) / n;
    sprintf(s, "re-probe: %d parts of %d symbols, %.2f s each, one a window", h->hp_k, n, (double)hsp_tx_len(h->pr_win) / h->fs);
    lg(h, s);
    return h->hp_k;
}

/* the sender: this window carries the next part, in place of a frame.  1 sent, 0 not this window, 2 held */
static int hp_tx_part(hsl *h, double now, double w_end)
{
    hsp *pr = h->pr_win ? h->pr_win : h->pr;
    long n = hsp_tx_len(pr);
    double *d, air = (double)n / h->fs + lead_s(h);
    char s[120];
    int r = gate_ok(h, air, w_end - air, now, "re-probe part");
    if (r == 2) return 2;
    if (r < 0) { h->hp_rid = -1; lg(h, "re-probe: the TX rules refused the probe; the request is dropped"); return 0; }
    if (r == 0) return 0;
    d = n > 0 ? (double *)malloc(sizeof(double) * (size_t)n) : 0;
    if (!d || hsp_tx_build(pr, d, n) != n) { free(d); h->hp_rid = -1; return 0; }
    sprintf(s, "re-probe id %d part %d/%d", h->hp_rid, h->hp_i + 1, h->hp_k);
    r = dtx_start2(h, d, n, 0, TXK_WIN, s, 1);
    free(d);
    if (r != 0) { h->hp_rid = -1; return 0; }
    h->tx_tbl = 1; h->id_prev = 0;                  /* no frame: windows_step logs it as a control burst */
    sprintf(s, "window %d tx re-probe id %d part %d/%d", h->k, h->hp_rid, h->hp_i + 1, h->hp_k); lg(h, s);
    h->st.reprobe_parts_tx++;
    if (++h->hp_i >= h->hp_k) { h->probe_done = h->hp_rid; h->hp_rid = -1; h->st.reprobe_answered++; }
    return 1;
}

/* the receiver: ask, every reprobe_s or reprobe_off_s while a loaded carrier is at 0; ask again when no probe came */
static void hp_ask_step(hsl *h, double now)
{
    double every = h->c.reprobe_s, due, wait;
    char s[200];
    int zeroed = 0, i, n;
    const int *cur;
    if (!h->c.half_reprobe || !h->trk || every <= 0.0) return;
    if (h->prq_on) {
        /* the peer's parts take its next windows: one round trip, then two windows a part, then the join's quiet */
        wait = 4.0 * h->c.window_s * ((h->hp_k > 0 ? h->hp_k : 2) + 1) + SEG_QUIET_S;
        if (h->prq_t < 0.0 || now - h->prq_t < wait) return;
        if (h->prq_sends < PRQ_SENDS) {
            h->prq_id = (h->prq_id + 1) & 0xFF; h->prq_req = h->prq_id; h->prq_t = -1.0; h->prq_due = 1;
            h->st.reprobe_asks++;
            sprintf(s, "re-probe: no probe heard, asking again (id %d)", h->prq_req); lg(h, s);
        } else {
            sprintf(s, "re-probe: no probe heard after %d requests; the next follows the re-probe interval", h->prq_sends); lg(h, s);
            h->st.reprobe_lost++;
            h->prq_on = 0; h->probe_t = now; h->acc_n = 0; h->acc_syms = 0;
        }
        return;
    }
    if (h->n_pend) return;                          /* an update is out: probe once the peer is on it */
    n = qlf_n_data(h->qf); cur = qlf_rx_bat(h->qf);
    for (i = 0; i < n; i++) zeroed |= cur[i] == 0 && h->neg_rx[i] > 0;
    due = zeroed ? (h->c.reprobe_off_s != 0.0 ? h->c.reprobe_off_s : every) : every;
    if (now - h->probe_t < due) return;
    h->prq_id = (h->prq_id + 1) & 0xFF;
    h->prq_on = 1; h->prq_req = h->prq_id; h->prq_sends = 0; h->prq_t = -1.0; h->prq_due = 1;
    h->acc_n = 0; h->acc_syms = 0; h->st.reprobe_asks++;
    sprintf(s, "re-probe: asking %d for a probe (id %d, %s, every %.0f s)", h->c.peer_id, h->prq_id,
            zeroed ? "carriers at 0" : "routine", due);
    lg(h, s);
}

/* the receiver: a window of the peer's holding a probe part, joined; 1 = it was one, the window is not graded */
static int hp_rx(hsl *h, long i0, long n)
{
    static hsp_result r;
    int full = hsp_full_syms(h->pr), near_full = (int)(0.6 * full);
    long abs_end;
    if (near_full < 12) near_full = 12;
    if (!hsp_rx(h->pr, h->lin, n, 12, &r) || r.n_active == 0) return 0;
    abs_end = i0 + n - (long)(r.tail_s * h->fs);
    if (r.n_syms >= near_full) { h->acc_n = 0; h->acc_syms = 0; }    /* a whole probe in one window */
    else if (!seg_join(h, &r, abs_end, near_full)) return 1;
    h->prq_on = 0; h->probe_t = h->ref_t; h->hold_until = 0.0;
    probe_merge(h, &r);
    return 1;
}

static int tx_window(hsl *h, double now, double w_end)
{
    int seq, ack, n, r;
    const unsigned char *data;
    char s[80];
    if (h->resend_go) {
        unsigned char msg[16];
        int ml, G;
        long m;
        double *d;
        ml = hsm_pack(OFDM_HS_MSG_GO, hsm_crc16(h->st.my_tx_bat, h->st.my_tx_len), 0, 0, msg, (int)sizeof msg);
        G = hsm_groups_for(h->ms, OFDM_HS_MSG_GO, h->st.my_tx_bat, h->st.my_tx_len);
        m = hsm_tx_len(h->ms, ml, G);
        r = gate_ok(h, (double)m / h->fs + lead_s(h), w_end - (double)m / h->fs - lead_s(h), now, "GO (resent)");
        if (r == 2) return 2;
        if (r == 0) return 0;
        h->resend_go = 0;
        if (r < 0) return 0;
        d = m > 0 ? (double *)malloc(sizeof(double) * (size_t)m) : 0;
        if (!d || hsm_tx_build(h->ms, msg, ml, G, d, m) != m) { free(d); return 0; }
        n = dtx_start(h, d, m, 0, TXK_GO, "GO (resent)");
        free(d);
        return n == 0;
    }
    r = window_id(h, now, w_end);
    if (r) return r;
    if (h->hp_rid >= 0 && hp_setup(h) > 0) { r = hp_tx_part(h, now, w_end); if (r) return r; }
    if (h->prq_due && !(h->tbl_due && h->n_pend)) {   /* our re-probe request takes this window's frame, ACK included */
        unsigned char pl[8];
        int pn = prq_payload(h->prq_req, pl);
        double air = (double)qlf_tx_len(h->qf, HDRL(h) + pn) / h->fs + lead_s(h);
        r = gate_ok(h, air, w_end - air, now, "PRQ1");
        if (r == 2) return 2;
        if (r == 0) return 0;
        h->prq_due = 0;
        if (r < 0) return 0;
        seq = (h->tx_seq - 1) & 0xFF; ack = h->rx_next; h->owe_ack = 0; h->if_ack = ack;
        sprintf(s, "PRQ1 id=%d ack=%d", h->prq_req, ack);
        if (dtx_frame(h, seq, ack, pl, pn, 0, TXK_WIN, s) != 0) return 0;
        h->prq_sends++; h->prq_t = now;
        h->st.tx_frames++; h->id_prev = 0;
        h->tx_seq_shown = seq; h->tx_len_shown = pn; h->tx_tbl = 1;
        sprintf(s, "window %d tx PRQ1 id=%d ack=%d (send %d)", h->k, h->prq_req, ack, h->prq_sends); lg(h, s);
        return 1;
    }
    if (!(h->tbl_due && h->n_pend) && !(h->id_prev && peek_len(h) > 0)) {
        /* an in-frame ID takes this window's frame and carries our ACK; a payload waits one window, never two */
        unsigned char pl[IDN_MAX];
        int pn = idn_due(h, pl, 0);
        if (pn) {
            double air = (double)qlf_tx_len(h->qf, HDRL(h) + pn) / h->fs + lead_s(h);
            r = gate_ok(h, air, w_end - air, now, "ID frame");
            if (r == 2) return 2;
            if (r <= 0) return 0;
            pn = idn_due(h, pl, 1);
            seq = (h->tx_seq - 1) & 0xFF; ack = h->rx_next; h->owe_ack = 0; h->if_ack = ack;
            sprintf(s, "IDN ack=%d", ack);
            if (dtx_frame(h, seq, ack, pl, pn, 0, TXK_WIN, s) != 0) return 0;
            h->st.tx_frames++; h->id_prev = 1;
            h->tx_seq_shown = seq; h->tx_len_shown = pn; h->tx_tbl = 1;
            sprintf(s, "window %d tx IDN ack=%d", h->k, ack); lg(h, s);
            return 1;
        }
    }
    if (h->tbl_due && h->n_pend) {
        /* our update for the peer's TX takes this window's frame (it carries our ACK too); our payload waits */
        unsigned char pl[TBL_HDR + HSW_MAX_BYTES + 2];
        int pn = tbl_payload(h, pl);
        double air = (double)qlf_tx_len(h->qf, HDRL(h) + pn) / h->fs + lead_s(h);
        r = gate_ok(h, air, w_end - air, now, "TABLE");
        if (r == 2) return 2;
        if (r == 0) return 0;
        h->p_sent[0]++; h->tbl_due = 0;
        if (r < 0) return 0;
        seq = (h->tx_seq - 1) & 0xFF; ack = h->rx_next; h->owe_ack = 0;
        h->if_ack = ack;
        sprintf(s, "TABLE gen=%d ack=%d", h->p_gen[0], ack);
        if (dtx_frame(h, seq, ack, pl, pn, 0, TXK_WIN, s) != 0) return 0;
        h->st.tx_frames++; h->id_prev = 0;
        h->tx_seq_shown = seq; h->tx_len_shown = pn; h->tx_tbl = 1;
        sprintf(s, "window %d tx TABLE gen=%d ack=%d (send %d)", h->k, h->p_gen[0], ack, h->p_sent[0]); lg(h, s);
        return 1;
    }
    n = peek_len(h);
    if (n >= 0) {
        double air = (double)qlf_tx_len(h->qf, HDRL(h) + n) / h->fs + lead_s(h);
        r = gate_ok(h, air, w_end - air, now, "window frame");
        if (r == 2) return 2;
        if (r < 0) { refused_frame(h); return 0; }
        if (r == 0) return 0;
    }
    if (!next_frame(h, &seq, &ack, &data, &n)) return 0;
    h->if_ack = ack; h->tx_tbl = 0;
    if (n) sprintf(s, "DATA seq=%d ack=%d %dB", seq, ack, n); else sprintf(s, "ACK ack=%d", ack);
    if (dtx_frame(h, seq, ack, data, n, n > 0, TXK_WIN, s) != 0) return 0;         /* an ACK is not deferred (_play: DATA only) */
    h->st.tx_frames++; h->id_prev = 0;
    h->tx_seq_shown = seq; h->tx_len_shown = n;
    return 1;
}

static void on_frame(hsl *h, int seq, int ack, const unsigned char *data, int n, double evm)
{
    char s[120];
    int tg = 0, tl = 0, tbl = 0;
    unsigned tp = 0;
    const unsigned char *tw = 0;
    char call[HSM_IDENT_MAX + 1];
    if (h->c.mode == HSL_MODE_HALF && n && tbl_parse(data, n, &tg, &tp, &tw, &tl)) {
        tbl = 1; n = 0;                              /* a control frame: its ACK counts, its data is not ours to deliver */
    } else if (n && idn_parse(data, n, call)) {
        idn_heard(h, call); n = 0;
    } else if (h->c.mode == HSL_MODE_HALF && h->c.half_reprobe && n && prq_parse(data, n) >= 0) {
        int rid = prq_parse(data, n);                /* the peer asks for a probe: our next windows carry it */
        if (rid != h->probe_done && rid != h->hp_rid) {
            h->hp_rid = rid; h->hp_i = 0;
            sprintf(s, "rx PRQ1 id=%d: the probe goes in our next windows", rid); lg(h, s);
        }
        n = 0;
    } else if (h->c.mode == HSL_MODE_HALF && n && idx_parse(data, n)) {
        h->ext_rx = idx_parse(data, n);              /* windows_step skips the windows the peer's ID slot runs into */
        sprintf(s, "rx IDX: the peer's station ID slot adds %d window%s", h->ext_rx, h->ext_rx == 1 ? "" : "s"); lg(h, s);
        n = 0;
    }
    if (h->inflight && ack == ((h->if_seq + 1) & 0xFF)) {
        sprintf(s, "ack seq=%d", h->if_seq); lg(h, s);
        h->inflight = 0;
        if (h->tail_len) {                           /* the rest of a payload a table change split */
            static unsigned char rest[QLF_MAX_DATA2];
            int r = h->tail_len;
            memcpy(rest, h->tail_data, (size_t)r); h->tail_len = 0;
            h->inflight = 1; h->if_seq = h->tx_seq; h->if_sends = 0; h->tx_seq = (h->tx_seq + 1) & 0xFF;
            take_payload(h, rest, r);
        } else complete(h, 1);
    }
    if (tbl) { unsigned char w[HSW_MAX_BYTES]; memcpy(w, tw, (size_t)(tl < HSW_MAX_BYTES ? tl : HSW_MAX_BYTES)); on_table(h, tg, tp, w, tl); }
    if (n) {
        h->owe_ack = 1;                                                   /* also for a duplicate: our ACK may be the lost one */
        if (seq == ((h->rx_next - 1) & 0xFF)) { sprintf(s, "rx duplicate seq=%d dropped", seq); lg(h, s); }
        else {
            if (seq != h->rx_next) { sprintf(s, "rx seq gap: expected %d got %d (resync)", h->rx_next, seq); lg(h, s); }
            h->rx_next = (seq + 1) & 0xFF;
            if (h->io.deliver) h->io.deliver(h->io.u, data, n, seq, evm);
        }
    }
}

/* an undecodable window may be a station ID (MSG_IDENT), or, at the responder, the initiator re-asking for GO */
static void maybe_msg(hsl *h, long base, long n)
{
    unsigned char msg[300];
    hsm_rx_info inf;
    int ml = hsm_rx(h->ms, h->lin, n, 1, msg, (int)sizeof msg, &inf);
    if (ml > 0 && inf.mtype == HSM_MSG_IDENT) { heard_ident(h, base, msg, ml, &inf); return; }
    if (h->c.initiator) return;
    if (ml > 0 && (inf.mtype == OFDM_HS_MSG_RETRY || inf.mtype == OFDM_HS_MSG_BAT_ACK)) {
        lg(h, "initiator missed GO -- resending in the next window");
        tr(h, HSL_TR_RX, msg_name(inf.mtype), 0);
        h->resend_go = 1;
    }
}

static void rx_window(hsl *h, double t_from, double t_to)
{
    long i0 = idx_of(h, t_from), i1 = idx_of(h, t_to), a, b, aL, bL, n;
    int seq, ack, len, fr;
    const unsigned char *data;
    char s[160];
    int at = -1, t;
    if (!rx_spans(h, i0, i1, 0.5, &a, &b, &aL, &bL)) return;
    n = cap_get(h, i0, i1);
    if (h->prq_on && h->prq_t >= 0.0 && hp_rx(h, i0, n)) return;   /* our re-probe's part, not a frame */
    /* table change: while updates for the peer's TX are out, its frames may come at any of them or the current table,
       newest first (decoding at one is the peer's confirmation); the newest candidate's figures are graded */
    fr = 0;
    if (h->qq) h->qq->n_ok = h->qq->have_fail = 0;
    for (t = 0; t <= h->n_pend && !fr; t++) {
        qlf *dq = t < h->n_pend ? h->p_qf[t] : h->qf;
        qlf_decode_q(dq, h->lin, n, &h->rx, h->trk && t == 0 ? h->qq : 0); h->rx_from = qlf_rx_body(dq, &h->rx);
        fr = frame_from(h, &seq, &ack, &data, &len);
        if (fr) at = t < h->n_pend ? t : -1;
    }
    if (fr < 0) return;
    if (fr == 0 && h->is_ident && h->is_ident(h->is_ident_u, h->lin, n)) return;
    if (fr == 0) {
        if (h->n_pend) table_unseen(h, 0);
        if (!(h->prq_on && h->prq_t >= 0.0)) grade(h, 0);   /* while a re-probe is out a window may be a part we missed */
        sprintf(s, "rx window undecodable (%d chunks; burst at %+.2f..%+.2f s of the %.2f s window)", h->rx.n_chunks,
                (double)(a - i0) / h->fs, (double)(bL - i0) / h->fs, (double)(i1 - i0) / h->fs); lg(h, s);
        maybe_msg(h, i0, n);
        return;
    }
    if (at >= 0) table_confirmed(h, at);
    else if (h->n_pend) table_unseen(h, 1);
    else grade(h, 0);
    h->st.rx_frames++;
    sprintf(s, "rx seq=%d ack=%d %dB evm=%.1f%%", seq, ack, len, h->rx.evm_pct); lg(h, s);
    if (len) sprintf(s, "DATA seq=%d ack=%d %dB", seq, ack, len); else sprintf(s, "ACK ack=%d", ack);
    tr(h, HSL_TR_RX, s, 0);
    on_frame(h, seq, ack, data, len, h->rx.evm_pct);
}

/* the peer's extended ID slot is over: a MSG_IDENT in it goes to io.ident (_hear_id_span) */
static void hear_id_span(hsl *h, double t_from, double t_to)
{
    unsigned char msg[300];
    hsm_rx_info inf;
    long i0 = idx_of(h, t_from), i1 = idx_of(h, t_to), n = cap_get(h, i0, i1);
    int ml = n > 0 ? hsm_rx(h->ms, h->lin, n, 1, msg, (int)sizeof msg, &inf) : 0;
    if (ml > 0 && inf.mtype == HSM_MSG_IDENT) heard_ident(h, i0, msg, ml, &inf);
    else lg(h, "the peer's ID slot held no OFDM ID this end could read");
}

static void windows_step(hsl *h, double now)    /* _windows */
{
    double W = h->c.window_s, g = h->c.guard_s, w0 = h->epoch + h->k * W;
    char s[120];
    int r;
    hp_ask_step(h, now);
    if (h->k % 2 == h->mine) {
        if (h->dph != DP_NONE) {
            if (dtx_poll(h, now)) {
                if (h->last_refused && h->tx_kind == TXK_WIN && !h->tx_tbl) refused_frame(h);
                if (h->id_phase == 1) {              /* the IDX1 frame is out: the ID next, OWN_GAP_S after it */
                    h->id_phase = 2;
                    if (!h->last_refused && dtx_start_raw(h, h->id_pcm, h->id_n, TXK_ID, "ID") == 0) { free(h->id_pcm); h->id_pcm = 0; return; }
                    free(h->id_pcm); h->id_pcm = 0;
                }
                if (h->id_phase == 2) {
                    h->id_phase = 0;
                    h->k += 1 + h->id_ext; h->id_ext = 0;
                    return;
                }
                if (h->tx_kind == TXK_WIN && !h->tx_tbl && !h->last_refused) { sprintf(s, "window %d tx seq=%d ack=%d %dB", h->k, h->tx_seq_shown, h->if_ack, h->tx_len_shown); lg(h, s); }
                h->k++;
            }
            return;
        }
        if (now < w0 + g) return;
        r = tx_window(h, now, w0 + W - g);
        if (r == 2 && now < w0 + W - g) return;                         /* held: ask again next poll */
        if (r != 1) h->k++;
        return;
    }
    if (h->ext_wait) {                                                 /* the peer's ID slot runs on */
        if (now < h->ext_end) return;
        hear_id_span(h, h->ext_from, h->ext_end);
        h->ext_wait = 0; h->k += 1 + h->ext_rx; h->ext_rx = 0;
        return;
    }
    if (now < w0 + W + g / 2) return;
    rx_window(h, w0 - g / 2, w0 + W + g / 2);
    if (h->ext_rx) {
        h->ext_from = w0 - g / 2; h->ext_end = w0 + (h->ext_rx + 1) * W + g / 2; h->ext_wait = 1;
        sprintf(s, "window %d: the peer's station ID runs %d windows on, to window %d", h->k, h->ext_rx, h->k + h->ext_rx); lg(h, s);
        return;
    }
    h->k++;
}

/* ======================= full duplex (mode full): the continuous carrier (V.34 style) =======================
   ofdm_link.py _setup_duplex / _setup_ec / _run_ec: once up each end keeps its carrier on for good, one chunk queued
   ahead of the sink at all times; every chunk is one frame [src|dst, seq, ack, len, crc] on its own preamble with a
   running 16-bit chunk counter, carrying the DATA due or a filler, and always our current ack. */

void hsl_set_ec(hsl *h, struct dx_ec *e) { if (h) h->ec = e; }
void hsl_set_ident(hsl *h, float *(*slot)(void *u, long *n), void (*sent)(void *u, long n, const char *why), void *u)
{
    if (h) { h->id_slot = slot; h->id_sent = sent; h->id_u = u; }
}
void hsl_set_ident_frame(hsl *h, int (*due)(void *u, char *call, int take), void (*heard)(void *u, const char *call), void *u)
{
    if (h) { h->id_frame = due; h->id_frame_heard = heard; h->id_fu = u; }
}
void hsl_set_is_ident(hsl *h, int (*heard)(void *u, const double *x, long n), void *u)
{
    if (h) { h->is_ident = heard; h->is_ident_u = u; }
}
void hsl_set_gate(hsl *h, int (*clear)(void *u, double dur, double *wait, char *why, int cap), void *u)
{
    if (h) { h->gate_clear = clear; h->gate_u = u; }
}
long hsl_tx_refused(const hsl *h) { return h ? h->tx_refused : 0; }
void hsl_set_rx_gate(hsl *h, int (*may)(void *u), void *u) { if (h) { h->rx_may = may; h->rx_may_u = u; } }
void hsl_set_retries(hsl *h, int n) { if (h && n >= 0) h->c.retries = n; }

static const char *dtag(const hsl *h) { return h->c.duplex ? "ec" : "fdd"; }      /* _tag */

static int bat_sum(const int *b, int n);
static qlf *plane_dx(hsl *h, const int *txb, const int *rxb)
{
    char e[200], s[260];
    qlf *q = qlf_new_bat(&h->qc_tx, txb, &h->qc_rx, rxb, e, (int)sizeof e);
    if (q && h->fd) {                            /* frame_ms: each direction's chunk from its own table on its own band */
        qlf_cfg tc = h->qc_tx, rc = h->qc_rx;
        int ts = 0, rs = 0, a, b;
        a = fm_chunk_b(h, &h->qc_tx, bat_sum(qlf_tx_bat(q), qlf_n_data_tx(q)), &ts, 0);
        b = fm_chunk_b(h, &h->qc_rx, bat_sum(qlf_rx_bat(q), qlf_n_data(q)), &rs, 0);
        tc.chunk_bytes = a > 0 ? a : h->c.chunk_bytes; rc.chunk_bytes = b > 0 ? b : h->c.chunk_bytes;
        qlf_free(q);
        q = qlf_new_bat(&tc, txb, &rc, rxb, e, (int)sizeof e);
        if (q) {
            sprintf(s, "frame_ms %g: tx %d B chunks in %d data symbols, rx %d B in %d, frames packed", h->c.frame_ms,
                    tc.chunk_bytes, ts, rc.chunk_bytes, rs);
            lg(h, s);
        }
    }
    if (!q) { sprintf(s, "table: data plane rebuild failed: %.200s", e); lg(h, s); }
    return q;
}

/* frame_ms RX chunks over 256 B: slot i of fd_big for qlf_frm.big, 0 without frame_ms */
static unsigned char *fd_slot(hsl *h, int i) { return h->fd_big && i < h->fd_slots ? h->fd_big + (size_t)i * FD_MAX_CHUNK : 0; }
static const unsigned char *frm_body(const qlf_frm *f) { return f->cb > 256 && f->big ? f->big : f->chunk; }
static int frm_len(const hsl *h, const qlf_frm *f)
{
    int c = f->cb > 0 ? f->cb : h->c.chunk_bytes;
    return c > 256 && !f->big ? 256 : c;
}
/* *d = *s, d keeping its own slot: the body is copied into it */
static void frm_move(qlf_frm *d, const qlf_frm *s)
{
    unsigned char *b = d->big;
    *d = *s;
    if (b && s->big && b != s->big && s->cb > 256) memcpy(b, s->big, (size_t)s->cb);
    if (b) d->big = b;
}

static double pyround(double x)                     /* Python round(): half to even */
{
    double f = floor(x), r = x - f;
    if (r > 0.5) return f + 1.0;
    if (r < 0.5) return f;
    return fmod(f, 2.0) == 0.0 ? f : f + 1.0;
}
static double round1(double x) { return floor(x * 10.0 + 0.5) / 10.0; }

/* _rx_get: capture [a, b) into h->lin as the demodulator should see it (fdd: own band removed); *base = where it starts */
static long rx_get(hsl *h, long a, long b, long *base)
{
    long n, lo = h->n - h->keep;
    if (a < lo) a = lo;
    if (a < 0) a = 0;
    if (b > h->n) b = h->n;
    if (b - a > h->cwin) a = b - h->cwin;
    if (base) *base = a;
    n = cap_get(h, a, b);
    if (h->have_filt && n > 64) {
        long need = dxf_work_len(&h->filt, n);
        if (need > h->fwcap) {
            double *w = (double *)realloc(h->fwork, sizeof(double) * (size_t)need);
            if (!w) return n;
            h->fwork = w; h->fwcap = need;
        }
        dxf_filtfilt(&h->filt, h->lin, n, h->lin, h->fwork);   /* shorter than the pad: the raw slice, as the reference */
    }
    return n;
}

/* _bursts: the first busy span (50 ms RMS over carrier_db) in [i0, i1); fdd judges the filtered capture */
static int dx_bursts(hsl *h, long i0, long i1, double gap_s, long *a0, long *b0)
{
    long win = (long)(BLK_S * h->fs), base, n, j, k, ca = -1, cb = -1;
    int gap = (int)(gap_s / 0.05), cnt = 0;
    double thr = pow(10.0, h->c.carrier_db / 20.0);
    if (!h->c.power_save) return rx_spans(h, i0, i1, gap_s, a0, b0, 0, 0);   /* rx_get filters the gate-free search too */
    if (!h->have_filt) return bursts(h, i0, i1, gap_s, a0, b0, 0, 0);
    n = rx_get(h, i0, i1, &base);
    for (j = 0; j < n / win; j++) {
        double ss = 0.0;
        for (k = 0; k < win; k++) { double v = h->lin[j * win + k]; ss += v * v; }
        if (!(sqrt(ss / (double)win) > thr)) continue;
        if (cnt && j - cb <= gap) cb = j;
        else { if (cnt) break; ca = cb = j; cnt++; }
    }
    if (cnt) { *a0 = base + ca * win; *b0 = base + (cb + 1) * win; }
    return cnt;
}

/* _far_busy: the peer's carrier on the line (fdd: the own-band-filtered capture) */
static int far_busy(hsl *h, double look_s)
{
    long n, k;
    double ss = 0.0;
    if (h->c.ignore_busy) return 0;
    n = rx_get(h, h->n - (long)(look_s * h->fs), h->n, 0);
    if (n <= 0) return 0;
    for (k = 0; k < n; k++) ss += h->lin[k] * h->lin[k];
    return sqrt(ss / (double)n) > pow(10.0, h->c.carrier_db / 20.0);
}

static long chunk_len(hsl *h) { return qlf_tx_len_ex(h->qf, qlf_tx_chunk(h->qf), 0); }   /* len(_ec_chunk_audio(b"", 0)) */

static int need_txbuf(hsl *h, long n)
{
    if (n <= h->txcap) return 1;
    {
        float *t = (float *)realloc(h->txbuf, sizeof(float) * (size_t)n);
        if (!t) return 0;
        h->txbuf = t; h->txcap = n;
    }
    return 1;
}

/* _ec_chunk_audio: one stream chunk on our TX band, levelled (scale_hs_tx, is_probe False) into txbuf */
static long chunk_audio(hsl *h, const unsigned char *body, int bl, int cseq)
{
    unsigned char *b = h->fd_pad;
    long m = chunk_len(h), i;
    double *d;
    int clamped = 0, cb = qlf_tx_chunk(h->qf);
    if (cb > FD_MAX_CHUNK || bl > cb) return -1;
    memset(b, 0, (size_t)cb);
    memcpy(b, body, (size_t)bl);
    if (m <= 0 || !need_txbuf(h, m)) return -1;
    d = (double *)malloc(sizeof(double) * (size_t)m);
    if (!d || qlf_tx_ex(h->qf, b, cb, (unsigned long)cseq, 0, d, m) != m) { free(d); return -1; }
    hsm_scale_tx(d, m, h->c.amplitude, h->probe_ratio_tx, 0, &clamped);
    for (i = 0; i < m; i++) h->txbuf[i] = (float)d[i];
    free(d);
    return m;
}

/* _ec_duty: (duty_initiator, duty_responder) */
static void ec_duty(double rate_i, double rate_r, double dl_frac, int strict, double *d_i, double *d_r)
{
    double fr, f, mine, other, duty;
    int capped_r;
    *d_i = *d_r = 1.0;
    if (rate_i <= 0 || rate_r <= 0 || (fabs(dl_frac - 0.5) < 1e-9 && !strict)) return;
    fr = rate_r / (rate_i + rate_r);
    if (fabs(fr - dl_frac) < 1e-9) return;
    capped_r = fr > dl_frac;
    f = capped_r ? dl_frac : 1.0 - dl_frac;
    mine = capped_r ? rate_r : rate_i; other = capped_r ? rate_i : rate_r;
    duty = f * other / ((1.0 - f) * mine);
    if (duty > 1.0) duty = 1.0;
    if (capped_r) *d_r = duty; else *d_i = duty;
}

/* _ec_rates: payload bytes/s of each direction's carrier and the data duty they set (fdd: duty 1) */
static void dx_rates2(hsl *h, double *ri, double *rr, double *di, double *dr, double *share)
{
    double ctx = (double)(qlf_tx_chunk(h->qf) - QLF_HDR), crx = (double)(qlf_rx_chunk(h->qf) - QLF_HDR);
    double r_tx, r_rx, rate_i, rate_r, d_i = 1.0, d_r = 1.0;
    r_tx = ctx * h->fs / (double)chunk_len(h);
    r_rx = crx * h->fs / (double)qlf_rx_frame_len(h->qf, 0);
    rate_i = h->c.initiator ? r_tx : r_rx; rate_r = h->c.initiator ? r_rx : r_tx;
    if (h->c.duplex == 1) {
        ec_duty(rate_i, rate_r, h->c.share, h->c.share_strict == 1, &d_i, &d_r);
        h->duty_mine = h->c.initiator ? d_i : d_r;
        *share = rate_r * d_r / (rate_i * d_i + rate_r * d_r);
    } else *share = rate_r / (rate_i + rate_r);
    *ri = rate_i; *rr = rate_r; *di = d_i; *dr = d_r;
}
static void dx_rates(hsl *h) { double a, b, c, d, e; dx_rates2(h, &a, &b, &c, &d, &e); }

static double ec_rto(hsl *h)                      /* _ec_rto */
{
    double r;
    if (!h->have_rtt) return h->c.ack_wait_s;
    r = h->srtt + 4.0 * h->rttvar;
    if (r < 2.0 * h->c.stream_poll_s) r = 2.0 * h->c.stream_poll_s;
    return r < h->c.ack_wait_s ? r : h->c.ack_wait_s;
}

static int bat_sum(const int *b, int n) { int i, s = 0; for (i = 0; i < n; i++) s += b[i]; return s; }

static void sub_cfg(hsl *h, double lo, double hi, qlf_cfg *q, ofdm_cfg *oc)
{
    *q = h->qc; q->f_lo = lo; q->f_hi = hi;
    ofdm_cfg_build(oc, q->n_fft, q->cp_ratio, lo, hi, q->pilot_spacing, q->fs, 16, q->chunk_bytes, 2, 2.0, 20.0, 32);
}

static hsp *probe_on(hsl *h, double lo, double hi)   /* hs_cfg(fs, band): the probe on a sub-band */
{
    hsp_cfg pc = h->c.probe;
    char e[200], s[260];
    hsp *p;
    pc.f_lo = lo; pc.f_hi = hi;
    p = hsp_new(&pc, h->cwin, e, (int)sizeof e);
    if (!p) { sprintf(s, "duplex: probe on %.0f-%.0f Hz not built: %.200s", lo, hi, e); lg(h, s); }
    return p;
}

/* _bits_dl_frac: the Hz share that gives the responder its share of the capacity (full-band tables) */
static double bits_dl_frac(hsl *h, const ofdm_cfg *full, double min_bw, int *ubo, int *dbo)
{
    const int *txb = qlf_tx_bat(h->qf), *rxb = qlf_rx_bat(h->qf), *ul, *dl;
    int n = qlf_n_data(h->qf), i, k = 0, have = 0, bub = 0, bdb = 0;
    double hz[HSW_MAX_CARRIERS], lo = h->st.f_lo, hi = h->st.f_hi, guard = h->c.duplex_guard_hz, usable, step, ul_bw;
    double best_err = 0.0, best_bw = 0.0;
    ul = h->c.initiator ? txb : rxb; dl = h->c.initiator ? rxb : txb;
    for (i = 0; i < full->n_occupied; i++) if (i % full->pilot_spacing) { if (k < HSW_MAX_CARRIERS) hz[k] = (double)(full->bin_lo + i) * h->fs / full->n_fft; k++; }
    *ubo = *dbo = 0;
    if (k != n || !bat_sum(ul, n) || !bat_sum(dl, n)) return h->c.share;
    usable = hi - lo - guard;
    step = (double)h->fs / full->n_fft;
    for (ul_bw = min_bw; ul_bw <= usable - min_bw + 1e-9; ul_bw += step) {
        double edge = lo + ul_bw;
        int ub = 0, db = 0;
        for (i = 0; i < n; i++) { if (hz[i] <= edge) ub += ul[i]; if (hz[i] >= edge + guard) db += dl[i]; }
        if (ub + db) {
            double err = fabs((double)db / (ub + db) - h->c.share);
            if (!have || err < best_err - 1e-9) { have = 1; best_err = err; best_bw = ul_bw; bub = ub; bdb = db; }
        }
    }
    if (!have) return h->c.share;
    *ubo = bub; *dbo = bdb;
    return (usable - best_bw) / usable;
}

/* _setup_duplex (fdd) / _setup_ec: 0 ok, -1 the link cannot run (fail_reason set) */
static int dx_setup(hsl *h)
{
    char s[600];
    double ri, rr, di, dr, share;
    h->qc_tx = h->qc_rx = h->qc;
    h->have_filt = 0;
    h->probe_ratio_tx = h->probe_ratio;
    if (h->c.share_strict < 0) {
        strcpy(h->st.fail_reason, "ofdm.ratio unreadable");
        lg(h, "duplex: ofdm.ratio: want initiator/responder, e.g. 90/10"); return -1;
    }
    if (h->c.duplex == 1) {                                   /* _setup_ec */
        dx_ec_stats es;
        char echo[200];
        if (h->fd) {                                          /* frame_ms: the plane again at the sized chunks */
            qlf *q = plane_dx(h, qlf_tx_bat(h->qf), qlf_rx_bat(h->qf));
            if (!q) { strcpy(h->st.fail_reason, "duplex data plane"); return -1; }
            qlf_free(h->qf); h->qf = q;
        }
        dx_rates2(h, &ri, &rr, &di, &dr, &share);
        memset(&es, 0, sizeof es);
        if (h->ec && h->c.ec_taps > 0) dx_ec_train(h->ec, &es);
        else { strcpy(es.why, h->ec ? "ec_taps=0" : "no canceller"); if (h->ec) dx_ec_off(h->ec); }
        if (es.on) sprintf(echo, "canceller on: delay %g ms, %d taps, training ERLE %g dB, corr %g", floor(es.delay_ms * 100 + 0.5) / 100,
                           es.taps, round1(es.erle_db), floor(es.corr * 1000 + 0.5) / 1000);
        else if (es.have_corr) sprintf(echo, "canceller off (%s, corr %g)", es.why, floor(es.corr * 1000 + 0.5) / 1000);
        else sprintf(echo, "canceller off (%s)", es.why);
        sprintf(s, "duplex tx %.0f-%.0f Hz rx %.0f-%.0f Hz tx_bits=%d rx_bits=%d (ec: %s; data duty initiator %.2f responder %.2f, "
                "window %d, carriers %.0f/%.0f bit/s, responder share %.2f)", h->st.f_lo, h->st.f_hi, h->st.f_lo, h->st.f_hi,
                bat_sum(qlf_tx_bat(h->qf), qlf_n_data_tx(h->qf)), bat_sum(qlf_rx_bat(h->qf), qlf_n_data(h->qf)), echo, di, dr,
                h->c.ec_window, ri * 8, rr * 8, share);
        lg(h, s);
    } else {                                                  /* _setup_duplex: fdd */
        ofdm_cfg full, mc, fc;
        ofdm_fdd_plan p;
        double frac, ul_lo, ul_hi, dl_lo, dl_hi, my_lo, my_hi, far_lo, far_hi, min_bw;
        int ub = 0, db = 0, rc, txb[HSW_MAX_CARRIERS], rxb[HSW_MAX_CARRIERS];
        qlf *q;
        ofdm_cfg_build(&full, h->qc.n_fft, h->qc.cp_ratio, h->qc.f_lo, h->qc.f_hi, h->qc.pilot_spacing, h->fs, 16,
                       h->qc.chunk_bytes, 2, 2.0, 20.0, 32);
        rc = ofdm_fdd_plan_bands(&p, h->st.f_lo, h->st.f_hi, 0.5, h->c.duplex_guard_hz, full.n_fft, full.cp_ratio, h->fs,
                                 full.pilot_spacing, 100.0, OFDM_FDD_SIDE_HIGH);
        if (rc != 0) {
            sprintf(h->st.fail_reason, "duplex band plan failed (%d)", rc);
            sprintf(s, "duplex: plan_duplex_bands %.0f-%.0f Hz guard %.0f Hz: %s", h->st.f_lo, h->st.f_hi, h->c.duplex_guard_hz,
                    rc == -2 ? "the guard consumes the whole band" : rc == -3 ? "band too narrow for duplex" : "bad arguments");
            lg(h, s); return -1;
        }
        min_bw = round1(p.min_bw_hz);
        frac = h->c.duplex_split == 0 ? bits_dl_frac(h, &full, min_bw, &ub, &db) : h->c.share;
        ofdm_fdd_plan_bands(&p, h->st.f_lo, h->st.f_hi, frac, h->c.duplex_guard_hz, full.n_fft, full.cp_ratio, h->fs,
                            full.pilot_spacing, 100.0, OFDM_FDD_SIDE_HIGH);
        if (ub + db) {
            sprintf(s, "duplex split by bits: responder share %.2f of %d bits/symbol (initiator %d, responder %d) -> %.2f of the band in Hz",
                    h->c.share, ub + db, ub, db, floor(p.dl_frac_actual * 1000 + 0.5) / 1000);
            lg(h, s);
        }
        ul_lo = round1(p.ul_lo); ul_hi = round1(p.ul_hi); dl_lo = round1(p.dl_lo); dl_hi = round1(p.dl_hi);
        my_lo = h->c.initiator ? ul_lo : dl_lo; my_hi = h->c.initiator ? ul_hi : dl_hi;
        far_lo = h->c.initiator ? dl_lo : ul_lo; far_hi = h->c.initiator ? dl_hi : ul_hi;
        sub_cfg(h, my_lo, my_hi, &h->qc_tx, &mc);
        sub_cfg(h, far_lo, far_hi, &h->qc_rx, &fc);
        if (ofdm_fdd_sub_bat(&full, qlf_tx_bat(h->qf), &mc, txb) != 0 || ofdm_fdd_sub_bat(&full, qlf_rx_bat(h->qf), &fc, rxb) != 0) {
            strcpy(h->st.fail_reason, "sub-band table"); lg(h, "duplex: sub-band tables failed"); return -1;
        }
        q = plane_dx(h, txb, rxb);
        if (!q) { strcpy(h->st.fail_reason, "duplex data plane"); return -1; }
        qlf_free(h->qf); h->qf = q;
        h->have_filt = dxf_design(&h->filt, h->fs, fc.freq_lo_hz, fc.freq_hi_hz, mc.freq_lo_hz, mc.freq_hi_hz, 0.05, 50.0) == 1;
        h->pr_tx = probe_on(h, my_lo, my_hi); h->pr_rx = probe_on(h, far_lo, far_hi);
        if (!h->pr_tx || !h->pr_rx) { strcpy(h->st.fail_reason, "duplex probe"); return -1; }
        {   /* probe_rms_ratio of our TX band's probe: what our chunks are levelled against */
            long np = hsp_tx_len(h->pr_tx);
            double *pb = (double *)malloc(sizeof(double) * (size_t)np);
            if (pb && hsp_tx_build(h->pr_tx, pb, np) == np) h->probe_ratio_tx = hsm_rms_peak_ratio(pb, np);
            free(pb);
        }
        h->st.tx_lo = my_lo; h->st.tx_hi = my_hi; h->st.rx_lo = far_lo; h->st.rx_hi = far_hi;
        sprintf(s, "duplex tx %.0f-%.0f Hz rx %.0f-%.0f Hz tx_bits=%d rx_bits=%d%s%s%s", my_lo, my_hi, far_lo, far_hi,
                bat_sum(qlf_tx_bat(h->qf), qlf_n_data_tx(h->qf)), bat_sum(qlf_rx_bat(h->qf), qlf_n_data(h->qf)),
                p.harm2_overlap || p.harm3_overlap ? " (harmonics overlap:" : "", p.harm2_overlap ? " 2nd" : "",
                p.harm2_overlap || p.harm3_overlap ? (p.harm3_overlap ? " 3rd)" : ")") : "");
        lg(h, s);
        if (h->have_filt) { sprintf(s, "fdd rx filter: %s", h->filt.desc); lg(h, s); }
        return 0;
    }
    h->st.tx_lo = h->st.rx_lo = h->st.f_lo; h->st.tx_hi = h->st.rx_hi = h->st.f_hi;
    return 0;
}

/* ---- the sliding window (LAPM style, k = ec_window) ---- */

static void win_del(hsl *h, int i)
{
    if (i < h->nwin - 1) memmove(&h->win[i], &h->win[i + 1], sizeof(h->win[0]) * (size_t)(h->nwin - 1 - i));
    h->nwin--;
}

static void box_end(hsl *h, int ok)                /* the send's box event: send() returns */
{
    if (!h->box_open) return;
    h->box_open = 0; h->st.sending = 0;
    if (h->io.sent) h->io.sent(h->io.u, ok);
}

/* _ec_pick_locked: number queued pieces into the window and pick the frame this chunk carries (NULL = a filler) */
/* the frame to send now, at most maxlen data bytes; 0 for none or when the next one in order is longer */
static struct dxp *ec_pick(hsl *h, double now, double t_end, int maxlen)
{
    int k = h->c.ec_window > 1 ? (h->c.ec_window < DX_WIN ? h->c.ec_window : DX_WIN) : 1, i;
    struct dxp *old, *pick = 0;
    char s[120];
    while (h->dq_n && h->nwin < k) {
        h->win[h->nwin] = h->dq[h->dq_head];
        h->dq_head = (h->dq_head + 1) % DX_Q; h->dq_n--;
        h->win[h->nwin].seq = h->tx_seq; h->tx_seq = (h->tx_seq + 1) & 0xFF;
        h->nwin++;
    }
    for (;;) {
        if (!h->nwin) return 0;
        old = &h->win[0];
        if (old->sent >= 0.0 && now < h->hold_until && now > old->sent) old->sent = now;   /* the peer is probing for us */
        if (old->sent >= 0.0 && now >= old->sent + ec_rto(h)) {
            if (old->sends > h->c.retries) {
                int box = old->box, seq = old->seq;
                win_del(h, 0);
                h->st.fail_count++;
                sprintf(s, "%s: seq=%d failed after %d retries", dtag(h), seq, h->c.retries); lg(h, s);
                if (box == h->box_id) { h->box_ok = 0; box_end(h, 0); }
                continue;
            }
            pick = old;
        } else for (i = 0; i < h->nwin; i++) if (h->win[i].sent < 0.0) { pick = &h->win[i]; break; }
        break;
    }
    if (pick && pick->len > maxlen) return 0;
    if (pick) { pick->sends++; pick->sent = t_end; }
    return pick;
}

static void ec_acked(hsl *h, int ack, double now)  /* _ec_acked_locked */
{
    int i, clean = 1, any = 0, first = 1;
    char s[64];
    for (i = 0; i < h->nwin; i++) {
        int d = (ack - h->win[i].seq) & 0xFF;
        if (d >= 1 && d <= 128) { any = 1; if (h->win[i].sends != 1) clean = 0; }
    }
    if (!any) return;
    for (i = 0; i < h->nwin; ) {
        int d = (ack - h->win[i].seq) & 0xFF;
        if (!(d >= 1 && d <= 128)) { i++; continue; }
        if (clean && first && h->win[i].sent >= 0.0) {          /* one RTT sample, from the oldest frame acked */
            double r = now - h->win[i].sent;
            if (r < 0) r = 0;
            if (!h->have_rtt) { h->srtt = r; h->rttvar = r / 2; h->have_rtt = 1; }
            else { h->rttvar = 0.75 * h->rttvar + 0.25 * fabs(h->srtt - r); h->srtt = 0.875 * h->srtt + 0.125 * r; }
        }
        first = 0;
        h->st.dx_acked_bytes += h->win[i].len;
        if (h->win[i].box == h->box_id && h->box_open) {
            h->box_left--;
            if (h->box_left <= 0) box_end(h, h->box_ok);
        }
        (void)s;
        win_del(h, i);
    }
}

/* ---- control frames on the stream: TBL1 / TBF1 fragments, PRQ1 ---- */

static int prq_payload(int rid, unsigned char *o)
{
    unsigned crc;
    o[0] = 'P'; o[1] = 'R'; o[2] = 'Q'; o[3] = '1'; o[4] = (unsigned char)(rid & 0xFF);
    crc = qlf_crc16(o, 5);
    o[5] = (unsigned char)(crc >> 8); o[6] = (unsigned char)(crc & 0xFF);
    return 7;
}
static int prq_parse(const unsigned char *d, int n)
{
    if (n != 7 || memcmp(d, "PRQ1", 4)) return -1;
    return qlf_crc16(d, 5) == (((unsigned)d[5] << 8) | d[6]) ? d[4] : -1;
}

/* _tbl_split into h->tblq: the TBL1 itself when it fits the room, else TBF1 fragments */
static void tbl_split(hsl *h, const unsigned char *body, int bl, int gen, int room)
{
    int step, k, np;
    h->n_tblq = h->tblq_pos = 0;
    if (bl <= room) { memcpy(h->tblq[0], body, (size_t)bl); h->tblq_len[0] = bl; h->n_tblq = 1; return; }
    step = room - TBF_HDR;
    np = (bl + step - 1) / step;
    if (np > TBF_MAX) return;
    for (k = 0; k < np; k++) {
        int len = bl - k * step < step ? bl - k * step : step;
        unsigned char *o = h->tblq[k];
        o[0] = 'T'; o[1] = 'B'; o[2] = 'F'; o[3] = '1'; o[4] = (unsigned char)(gen & 0xFF); o[5] = (unsigned char)((k << 4) | np);
        memcpy(o + TBF_HDR, body + k * step, (size_t)len);
        h->tblq_len[k] = TBF_HDR + len;
    }
    h->n_tblq = np;
}

/* _tbf_take: the whole TBL1 into out once every piece of its generation is in (returns its length), else 0 */
static int tbf_take(hsl *h, const unsigned char *d, int n, unsigned char *out)
{
    int gen, i, np, e = -1, k, tot = 0;
    if (n < TBF_HDR + 1 || memcmp(d, "TBF1", 4)) return 0;
    gen = d[4]; i = d[5] >> 4; np = d[5] & 0xF;
    if (np < 1 || np > TBF_MAX || i >= np) return 0;
    for (k = 0; k < h->n_tbf; k++) if (h->tbf[k].gen == gen) e = k;
    if (e < 0 || h->tbf[e].n != np) {
        if (e >= 0) {                                   /* re-created: it moves to the newest place */
            for (k = e; k < h->n_tbf - 1; k++) h->tbf[k] = h->tbf[k + 1];
            h->n_tbf--;
        }
        if (h->n_tbf == 4) { for (k = 0; k < 3; k++) h->tbf[k] = h->tbf[k + 1]; h->n_tbf--; }   /* keep the newest 4 */
        e = h->n_tbf++;
        h->tbf[e].gen = gen; h->tbf[e].n = np; h->tbf[e].cnt = 0;
        memset(h->tbf[e].have, 0, sizeof h->tbf[e].have);
    }
    if (!h->tbf[e].have[i]) { h->tbf[e].have[i] = 1; h->tbf[e].cnt++; }
    h->tbf[e].len[i] = n - TBF_HDR;
    memcpy(h->tbf[e].part[i], d + TBF_HDR, (size_t)(n - TBF_HDR));
    if (h->tbf[e].cnt < np) return 0;
    for (k = 0; k < np; k++) { memcpy(out + tot, h->tbf[e].part[k], (size_t)h->tbf[e].len[k]); tot += h->tbf[e].len[k]; }
    for (k = e; k < h->n_tbf - 1; k++) h->tbf[k] = h->tbf[k + 1];
    h->n_tbf--;
    return tot;
}

/* _ec_table_due_locked: our update for the peer's TX, when this chunk should carry it */
static int ec_table_due(hsl *h, double now)
{
    if (!(h->tbl_due && h->n_pend)) return 0;
    if (h->p_t[0] >= 0.0 && now - h->p_t[0] < ec_rto(h)) return 0;
    h->p_sent[0]++; h->p_t[0] = now; h->tbl_due = 0;
    return 1;
}

/* _on_frame_ec: a chunk from the peer's stream */
static void on_frame_ec(hsl *h, int seq, int ack, const unsigned char *data, int n, double now, double evm)
{
    unsigned char whole[TBL_HDR + HSW_MAX_BYTES + 2 + 16];
    int tbl = 0, tg = 0, tl = 0, d, wl = 0;
    unsigned tp = 0;
    const unsigned char *tw = 0;
    char s[160];
    double skip_s = (h->c.retries + 2) * h->c.ack_wait_s;
    char call[HSM_IDENT_MAX + 1];
    if (n >= 4 && !memcmp(data, "TBF1", 4)) {
        wl = tbf_take(h, data, n, whole);
        n = 0;
        tbl = wl > 0 && tbl_parse(whole, wl, &tg, &tp, &tw, &tl);
    } else if (n >= 4 && !memcmp(data, "PRQ1", 4) && prq_parse(data, n) >= 0) {
        int rid = prq_parse(data, n);
        n = 0;
        if (rid != h->probe_done) h->probe_go = rid;    /* the next chunk boundary plays our probe (_ec_tx) */
    } else if (n && idn_parse(data, n, call)) {
        idn_heard(h, call); n = 0;
    } else if (n) {
        if (tbl_parse(data, n, &tg, &tp, &tw, &tl)) { tbl = 1; n = 0; }
    }
    if (tbl) { unsigned char w[HSW_MAX_BYTES]; memcpy(w, tw, (size_t)(tl < HSW_MAX_BYTES ? tl : HSW_MAX_BYTES)); on_table(h, tg, tp, w, tl); }
    ec_acked(h, ack, now);
    if (n) {
        d = (seq - h->rx_next) & 0xFF;
        if (d >= 128) { /* a resend of what we already have */ }
        else if (d == 0) {
            h->st.dx_rx_bytes += n;
            if (h->io.deliver) h->io.deliver(h->io.u, data, n, seq, evm);
            h->rx_next = (seq + 1) & 0xFF;
        } else if (!h->rxb_have[seq]) {
            h->rxb_have[seq] = 1; h->rxb_len[seq] = n; h->rxb_t[seq] = now; memcpy(h->rxb[seq], data, (size_t)n);
        }
    }
    {   /* a hole the sender gave up on: skip it rather than hold the rest for good */
        int any = 0, k, nxt = -1;
        double oldest = 1e300;
        for (k = 0; k < 256; k++) if (h->rxb_have[k]) { any = 1; if (h->rxb_t[k] < oldest) oldest = h->rxb_t[k]; }
        if (any && !h->rxb_have[h->rx_next] && now - oldest > skip_s) {
            int bd = 999;
            for (k = 0; k < 256; k++) if (h->rxb_have[k] && ((k - h->rx_next) & 0xFF) < bd) { bd = (k - h->rx_next) & 0xFF; nxt = k; }
            sprintf(s, "%s rx: gap %d..%d never filled, skipped", dtag(h), h->rx_next, (nxt - 1) & 0xFF); lg(h, s);
            h->rx_next = nxt;
        }
        while (h->rxb_have[h->rx_next]) {
            int q = h->rx_next;
            h->rxb_have[q] = 0;
            h->st.dx_rx_bytes += h->rxb_len[q];
            h->rx_next = (q + 1) & 0xFF;
            if (h->io.deliver) h->io.deliver(h->io.u, h->rxb[q], h->rxb_len[q], q, evm);
        }
        for (k = 0; k < 256; k++) if (h->rxb_have[k] && ((k - h->rx_next) & 0xFF) >= 128) h->rxb_have[k] = 0;
    }
}

/* ---- _ec_tx: one chunk queued ahead of the sink at all times ---- */

static void dx_tx_start(hsl *h, double now)
{
    char s[200];
    h->n_one = chunk_len(h);
    h->duty = h->duty_mine < 1e-3 ? 1e-3 : h->duty_mine > 1.0 ? 1.0 : h->duty_mine;
    h->credit = 1.0; h->cseq = 0; h->dx_gen = h->st.tx_gen; h->t_txlog = now;
    sprintf(s, "%s carrier up: continuous, %.2f s per %d B chunk, %.0f bit/s payload, window %d", dtag(h),
            (double)h->n_one / h->fs, qlf_tx_chunk(h->qf), (double)(qlf_tx_chunk(h->qf) - QLF_HDR) * 8 * h->fs / h->n_one,
            h->c.ec_window);
    lg(h, s);
    if (h->duty < 1.0) {
        sprintf(s, "%s data duty: %.2f of chunks may carry data (responder share %.2f)", dtag(h), h->duty, h->c.share); lg(h, s);
    }
    h->dx_started = 1;
}

static void dx_tx_step(hsl *h, double now)
{
    long pending, m;
    double t0;
    int nxt, last, inflight, sent_data = 0;
    unsigned char frag[QLF_MAX_DATA], *body = h->fd_body;
    int flen = 0, bl, more = 0;
    struct dxp *send = 0;
    char what[120], s[300];
    if (!h->io.stream || !h->io.tx_pending) return;
    if (h->st.tx_gen != h->dx_gen) {                        /* the peer graded our TX: chunks are a new length */
        h->dx_gen = h->st.tx_gen;
        h->n_one = chunk_len(h);
        h->duty = h->duty_mine < 1e-3 ? 1e-3 : h->duty_mine > 1.0 ? 1.0 : h->duty_mine;
        sprintf(s, "%s carrier at gen %d: %.2f s per chunk, %.0f bit/s payload, data duty %.2f", dtag(h), h->dx_gen,
                (double)h->n_one / h->fs, (double)(qlf_tx_chunk(h->qf) - QLF_HDR) * 8 * h->fs / h->n_one, h->duty);
        lg(h, s);
    }
    if (h->probe_go >= 0) {                                 /* the peer asked for a probe (PRQ1): between two chunks */
        hsp *pr = h->pr_tx ? h->pr_tx : h->pr;
        long np = hsp_tx_len(pr), i;
        int rid = h->probe_go, clamped = 0;
        double *pb = (double *)malloc(sizeof(double) * (size_t)np);
        h->probe_go = -1; h->probe_done = rid;
        if (pb && need_txbuf(h, np) && hsp_tx_build(pr, pb, np) == np) {
            hsm_scale_tx(pb, np, h->c.amplitude, h->probe_ratio_tx, 1, &clamped);
            for (i = 0; i < np; i++) h->txbuf[i] = (float)pb[i];
            h->io.stream(h->io.u, h->txbuf, np);
            h->st.dx_probes++; h->st.reprobe_answered++;
            sprintf(s, "%s tx probe for re-probe id=%d: %.1f s on %.0f-%.0f Hz, stream resumes after it", dtag(h), rid,
                    (double)np / h->fs, h->qc_tx.f_lo, h->qc_tx.f_hi);
            lg(h, s);
        }
        free(pb);
        return;
    }
    pending = h->io.tx_pending(h->io.u);
    if (pending > h->n_one / 2) return;                     /* one chunk ahead is enough */
    if (pending == 0 && h->st.dx_chunks) h->st.dx_underruns++;   /* the carrier broke: we were late */
    t0 = now + (double)pending / h->fs;
    h->credit = h->credit + h->duty < 1.0 ? h->credit + h->duty : 1.0;
    nxt = h->rx_next; last = (h->tx_seq - 1) & 0xFF;
    if (h->tblq_pos >= h->n_tblq && ec_table_due(h, now)) {
        unsigned char pl[TBL_HDR + HSW_MAX_BYTES + 2];
        int pn = tbl_payload(h, pl);
        tbl_split(h, pl, pn, h->p_gen[0], h->c.chunk_bytes - QLF_HDR);
        sprintf(h->tbl_what, "TBL1 gen=%d (send %d)", h->p_gen[0], h->p_sent[0]);
    }
    if (h->tblq_pos < h->n_tblq) {
        flen = h->tblq_len[h->tblq_pos]; memcpy(frag, h->tblq[h->tblq_pos], (size_t)flen); h->tblq_pos++;
    } else if (h->prq_due && h->prq_on) {
        h->prq_due = 0; h->prq_sends++;
        h->prq_t = now; h->prq_i0 = h->n;
        /* the peer's probe starts at most a chunk + a poll from now and lasts probe_duration_s; its ACKs pause that long */
        h->hold_until = now + ec_rto(h) + h->c.probe.probe_s + 2 * h->c.stream_poll_s;
        flen = prq_payload(h->prq_req, frag);
        sprintf(h->tbl_what, "PRQ1 id=%d (send %d)", h->prq_req, h->prq_sends);
    } else if (IDN_MAX <= h->c.chunk_bytes - QLF_HDR && (flen = idn_due(h, frag, 1)) > 0) {
        strcpy(h->tbl_what, "IDN1");                 /* the chunk a filler would have been, or the next DATA's */
    }
    if (!flen && h->credit >= 1.0 - 1e-9) send = ec_pick(h, now, t0 + (double)h->n_one / h->fs, QLF_MAX_DATA);
    inflight = h->nwin;
    if (flen) {
        bl = qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, last, nxt, frag, flen, body);
        h->tot_table++;
        if (!memcmp(frag, "TBF1", 4)) sprintf(what, "%s piece %d/%d", h->tbl_what, frag[5] >> 4, frag[5] & 0xF);
        else strcpy(what, h->tbl_what);
        sprintf(s, "tx %s (stream chunk %d)", what, h->cseq); lg(h, s);
    } else if (send) {
        h->credit -= 1.0;
        bl = qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, send->seq, nxt, send->d, send->len, body);
        sprintf(what, "DATA seq=%d ack=%d %dB", send->seq, nxt, send->len);
        h->tot_data++; sent_data = 1;
        if (send->sends > 1) { h->st.dx_resends++; h->st.retry_count++; }
    } else {
        bl = qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, last, nxt, 0, 0, body);
        h->tot_fill++;
    }
    if (h->fd && bl > 0) {             /* frame_ms: more DATA frames while the chunk has room, one credit for the chunk */
        int tcb = qlf_tx_chunk(h->qf), charged = send != 0;
        int may = send != 0 || (flen && h->credit >= 1.0 - 1e-9);
        while (may && tcb - bl - QLF_HDR >= 1) {
            struct dxp *p = ec_pick(h, now, t0 + (double)h->n_one / h->fs, tcb - bl - QLF_HDR);
            int b2;
            if (!p) break;
            b2 = qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, p->seq, nxt, p->d, p->len, body + bl);
            if (b2 <= 0) break;
            if (!charged) { h->credit -= 1.0; charged = 1; }
            bl += b2; more++; h->tot_data++; sent_data = 1;
            if (p->sends > 1) { h->st.dx_resends++; h->st.retry_count++; }
        }
        if (more) sprintf(what + strlen(what), " + %d DATA", more);
    }
    m = bl > 0 ? chunk_audio(h, body, bl, h->cseq) : -1;
    if (m <= 0) { lg(h, "tx: stream chunk encode failed"); return; }
    h->io.stream(h->io.u, h->txbuf, m);
    h->st.tx_frames++; h->st.dx_chunks++;
    if (sent_data) { sprintf(s, "tx %s (stream chunk %d, %.2fs, %d in flight)", what, h->cseq, (double)m / h->fs, inflight); lg(h, s); }
    h->cseq = (h->cseq + 1) & 0xFFFF;
    if (now - h->t_txlog >= EC_LOG_S) {
        h->t_txlog = now;
        sprintf(s, "%s tx: chunks=%ld data=%ld filler=%ld resends=%ld underruns=%ld acked_bytes=%ld tables=%ld probes=%ld "
                "in_flight=%d queued=%d rto=%.1f", dtag(h), h->st.dx_chunks, h->tot_data, h->tot_fill, h->st.dx_resends,
                h->st.dx_underruns, h->st.dx_acked_bytes, h->tot_table, h->st.dx_probes, inflight, h->dq_n, ec_rto(h));
        lg(h, s);
    }
}

/* ---- re-probe (FRAME_TIMING 3.7a B2): PRQ1, the peer's probe on our RX band, merged into the next TBL1 ---- */

static int find_probe(hsl *h, long i0, hsp_result *r)       /* _ec_find_probe */
{
    hsp *pr = h->pr_rx ? h->pr_rx : h->pr;
    long base, n = rx_get(h, i0, h->n, &base), keep = (long)((h->c.probe.probe_s + 12.0) * h->fs), off = 0;
    int full = hsp_full_syms(pr), near_full = (int)(0.6 * full);
    if (near_full < 12) near_full = 12;
    if (n > keep) off = n - keep;
    if (!hsp_rx(pr, h->lin + off, n - off, near_full, r)) return 0;
    if (r->n_active == 0) return 0;
    if (r->tail_s < 0.5) return 0;                          /* still playing */
    return 1;
}

static void probe_merge(hsl *h, const hsp_result *r)      /* _probe_merge */
{
    int n = qlf_n_data(h->qf), pb[HSW_MAX_CARRIERS], nw[HSW_MAX_CARRIERS], i, cap, back = 0, same = 1;
    const int *cur = qlf_rx_bat(h->qf);
    const char *tag = h->c.mode == HSL_MODE_FULL ? dtag(h) : "half";
    char s[300], why[64];
    if (r->n_data != n) { sprintf(s, "%s re-probe: probe table has %d carriers, ours %d: ignored", tag, r->n_data, n); lg(h, s); return; }
    if (hsw_bytes_to_bat(r->bytes, r->n_bytes, n, pb) < 0) { sprintf(s, "%s re-probe: probe table unreadable", tag); lg(h, s); return; }
    sprintf(s, "%s re-probe: probe from %d heard: %d/%d carriers active, snr median %.1f dB", tag, h->c.peer_id, r->n_active,
            r->n_data, r->snr_median_db);
    lg(h, s);
    h->st.reprobe_heard++;
    if (h->c.mode == HSL_MODE_FULL) memcpy(h->neg_rx, pb, sizeof(int) * (size_t)n);   /* half keeps the handshake's */
    cap = h->c.reprobe_bits < h->c.probe.max_bits ? h->c.reprobe_bits : h->c.probe.max_bits;
    for (i = 0; i < n; i++) {
        nw[i] = cur[i] > 0 ? cur[i] : (pb[i] < cap ? pb[i] : cap);
        if (nw[i] != cur[i]) same = 0;
        back += cur[i] == 0 && nw[i] > 0;
    }
    if (same) { sprintf(s, "%s re-probe: nothing to bring back", tag); lg(h, s); return; }
    h->st.reprobe_back += back;
    sprintf(why, "re-probe, %d carrier(s) back", back);
    { int base[HSW_MAX_CARRIERS]; memcpy(base, cur, sizeof(int) * (size_t)n); ask_table(h, base, nw, why, "re-probed"); }
}

static void ec_reprobe(hsl *h, double now)                 /* _ec_reprobe, each stream poll */
{
    double every = h->c.reprobe_s;
    char s[200];
    if (!h->trk || every <= 0) return;
    if (!h->prq_on) {
        int zeroed = 0, i, n = qlf_n_data(h->qf);
        const int *cur = qlf_rx_bat(h->qf);
        double due;
        if (h->n_pend) return;                               /* an update is out: probe once the peer is on it */
        for (i = 0; i < n; i++) zeroed |= cur[i] == 0 && h->neg_rx[i] > 0;
        due = zeroed ? (h->c.reprobe_off_s != 0.0 ? h->c.reprobe_off_s : every) : every;
        if (now - h->probe_t < due) return;
        h->prq_id = (h->prq_id + 1) & 0xFF;
        h->prq_on = 1; h->prq_req = h->prq_id; h->prq_sends = 0; h->prq_t = -1.0; h->prq_i0 = -1; h->prq_tried = 0.0;
        h->prq_due = 1; h->st.reprobe_asks++;
        sprintf(s, "%s re-probe: asking %d for a probe (id %d, %s, every %.0f s)", dtag(h), h->c.peer_id, h->prq_id,
                zeroed ? "carriers at 0" : "routine", due);
        lg(h, s);
        return;
    }
    if (h->prq_t < 0.0) return;                              /* not on the air yet */
    {
        long n_probe = (long)(h->c.probe.probe_s * h->fs), have = h->n - h->prq_i0;
        if (have >= n_probe + h->fs && now - h->prq_tried >= 2.0) {
            static hsp_result r;
            h->prq_tried = now;
            if (find_probe(h, h->prq_i0, &r)) {
                h->prq_on = 0; h->probe_t = now; h->hold_until = 0.0;
                probe_merge(h, &r);
                return;
            }
        }
    }
    if (now - h->prq_t > h->c.probe.probe_s + 2 * ec_rto(h) + 2 * h->c.stream_poll_s + 2.0) {
        if (h->prq_sends < PRQ_SENDS) {                      /* ask again under a NEW id: the peer plays one probe per id */
            h->prq_id = (h->prq_id + 1) & 0xFF;
            h->prq_req = h->prq_id; h->prq_t = -1.0;
            h->prq_due = 1; h->st.reprobe_asks++;
            sprintf(s, "%s re-probe: no probe heard, asking again (id %d)", dtag(h), h->prq_req); lg(h, s);
        } else {
            sprintf(s, "%s re-probe: no probe heard after %d requests; the next request follows the re-probe interval", dtag(h),
                    h->prq_sends); lg(h, s);
            h->st.reprobe_lost++;
            h->prq_on = 0; h->probe_t = now;
        }
    }
}

/* _ec_table_rx: table bookkeeping after a stream poll (half's rules, chunks for frames, a poll for a window) */
static void ec_table_rx(hsl *h, int any_chunks, int at, int cur, int lost, double now)
{
    if (!h->trk) return;
    if (at >= 0) table_confirmed(h, at);
    else if (h->n_pend) {
        if (cur) table_unseen2(h, 1, h->p_t[0] >= 0.0 && now - h->p_t[0] >= 2 * ec_rto(h));
        else if (!any_chunks) { table_unseen2(h, 0, 1); grade(h, lost); }
    } else grade(h, lost);
}

/* _frame_from({0: chunk}) for one frame of a stream chunk, clen bytes left in it: 1 for us, 0 undecodable, -1 between
   other stations.  quiet: a later frame of a packed chunk, where the padding after the last one fails quietly */
static int frame_from_chunk(hsl *h, const unsigned char *chunk, int clen, int quiet, int *seq, int *ack,
                            const unsigned char **data, int *n)
{
    int src, dst;
    char s[200];
    if (!qlf_unpack(chunk, clen, &src, &dst, seq, ack, data, n)) { if (!quiet) lg(h, "rx frame CRC fail"); return 0; }
    learn_peer(h, src, dst);
    if (src == h->c.peer_id) h->st.peer_frames++;
    if (!for_us(h, src, dst)) {
        h->st.foreign_frames++;
        sprintf(s, "rx frame %d->%d seq=%d ack=%d %dB: not for this link (%d->%d), ignored", src, dst, *seq, *ack, *n,
                h->c.peer_id, h->c.node_id);
        lg(h, s);
        return -1;
    }
    sprintf(s, "rx frame ok seq=%d ack=%d %dB (%d->%d)", *seq, *ack, *n, src, dst);
    lg(h, s);
    return 1;
}

static int cmp_frm(const void *a, const void *b)
{
    const qlf_frm *x = (const qlf_frm *)a, *y = (const qlf_frm *)b;
    if (x->start != y->start) return x->start < y->start ? -1 : 1;
    return x->seq < y->seq ? -1 : x->seq > y->seq;
}

/* _ec_fill: a chunk missing between two decoded ones sits at a known place: demodulate it there (got sorted by start) */
static int ec_fill(hsl *h, qlf_frm *got, int ng, int cap)
{
    int k, j, ng0 = ng;
    long L, pad = h->fs / 50;
    if (!h->rx_len) h->rx_len = qlf_rx_frame_len(h->qf, 0);
    L = h->rx_len;
    for (k = 0; k + 1 < ng0; k++) {
        long s1 = got[k].start, s2 = got[k + 1].start;
        int c1 = got[k].seq, dk = (got[k + 1].seq - c1) & 0xFFFF;
        if (!(dk >= 2 && dk <= 16) || labs((s2 - s1) - dk * L) > L / 20) continue;
        for (j = 1; j < dk && ng < cap; j++) {
            int cs = (c1 + j) & 0xFFFF;
            long pos = s1 + (long)pyround((double)j * (double)(s2 - s1) / dk), nb, bb;
            qlf_frm fr;
            nb = rx_get(h, pos - pad, pos + L + pad, &bb);
            if (nb < L + pad) continue;
            fr.big = fd_slot(h, ng);
            if (qlf_decode_at(h->qf, h->lin, nb, (int)pad, &fr) != 1 || fr.seq != cs) continue;
            fr.start = pos - pad + fr.start;
            got[ng++] = fr;
        }
    }
    if (ng > ng0) { h->st.dx_refilled += ng - ng0; qsort(got, (size_t)ng, sizeof(qlf_frm), cmp_frm); }
    return ng;
}

/* ---- _ec_listen: lock on the peer's carrier once and follow its chunk counter ---- */
static void dx_listen_step(hsl *h, double now)
{
    long n = h->n, base, nx, i0;
    int t, k, j, ng = 0, at = -1, cur = 0, ntab = h->n_pend + 1, lost0;
    static unsigned char seen[65536];
    char s[300];
    qlf_frm *got;
    if (now - h->last_ls < LISTEN_S) return;
    h->last_ls = now;
    if (!h->ls_on) {
        long a, b;
        if (!dx_bursts(h, h->ls_scan, n, h->c.hang_s > 0.5 ? h->c.hang_s : 0.5, &a, &b)) {
            if (h->ls_scan < n - h->fs) h->ls_scan = n - h->fs;
            return;
        }
        h->ls_on = 1; h->ls_frm = a; h->ls_last = -1; h->ls_tpoll = 0.0; h->ls_tgot = now;
        h->ls_chunks = h->ls_data = h->ls_lost = 0; h->ls_tlog = now;
        sprintf(s, "%s: far carrier heard, acquiring", dtag(h)); lg(h, s);
    }
    if (now - h->ls_tpoll < h->c.stream_poll_s) return;
    h->ls_tpoll = now;
    if (!h->frm) h->frm = (qlf_frm *)malloc(sizeof(qlf_frm) * (size_t)(DX_MAX_FRM * (TABLE_KEEP + 1) + 64));
    if (!h->frm) return;
    got = h->frm;
    /* _ec_decode: each table, newest first (the candidates, then the current one), chunks merged by counter */
    i0 = h->ls_frm - (long)(0.2 * h->fs);
    nx = rx_get(h, i0, n, &base);
    if (h->qq) h->qq->n_ok = h->qq->have_fail = 0;
    for (t = 0; t < ntab; t++) {
        qlf *dq = t < h->n_pend ? h->p_qf[t] : h->qf;
        qlf_frm *f = got + ng;
        int nf, m = 0, newc = 0;
        for (j = 0; j < DX_MAX_FRM; j++) f[j].big = fd_slot(h, ng + j);
        nf = qlf_decode_list(dq, h->lin, nx, f, DX_MAX_FRM, h->trk && t == 0 ? h->qq : 0);
        if (nf < 0) nf = 0;
        /* first copy of each counter in this table; keep only counters no earlier table gave */
        for (k = 0; k < nf; k++) {
            int dup_new = 0;
            if (seen[f[k].seq] == 1) continue;              /* an earlier table had it */
            if (seen[f[k].seq] == 2) {                       /* this table, again: the first copy's chunk */
                for (j = 0; j < m; j++) if (f[j].seq == f[k].seq) {
                    memcpy(f[k].chunk, f[j].chunk, sizeof f[k].chunk);
                    if (f[k].big && f[j].big && f[j].cb > 256) memcpy(f[k].big, f[j].big, (size_t)f[j].cb);
                    break;
                }
                dup_new = 1;
            } else { seen[f[k].seq] = 2; newc = 1; }
            if (k != m) frm_move(&f[m], &f[k]);
            f[m].start += base; m++;
            (void)dup_new;
        }
        for (k = 0; k < m; k++) seen[f[k].seq] = 1;
        if (newc) { if (t == h->n_pend) cur = 1; else if (at < 0) at = t; }
        ng += m;
    }
    for (k = 0; k < ng; k++) seen[got[k].seq] = 0;
    qsort(got, (size_t)ng, sizeof(qlf_frm), cmp_frm);
    ng = ec_fill(h, got, ng, DX_MAX_FRM * (TABLE_KEEP + 1) + 64);
    lost0 = (int)h->ls_lost;
    for (k = 0; k < ng; k++) {
        int seq, ack, len, fr, cs = got[k].seq;
        const unsigned char *data;
        if (h->ls_last < 0) {
            sprintf(s, "%s: lock at chunk %d", dtag(h), cs); lg(h, s);
        } else {
            int d = (cs - h->ls_last) & 0xFFFF;
            if (d == 0 || d >= 0x8000) continue;
            if (d > 1) {
                h->ls_lost += d - 1; h->st.lost_frames += d - 1;
                sprintf(s, "%s: %d chunk(s) lost before chunk %d (total lost=%ld)", dtag(h), d - 1, cs, h->ls_lost); lg(h, s);
            }
        }
        h->ls_last = cs; h->ls_frm = got[k].start + 1; h->ls_tgot = now;
        h->ls_chunks++;
        {   /* one frame a chunk; with frame_ms as many as the sender packed, up to the first that does not check */
            const unsigned char *cbody = frm_body(&got[k]);
            int clen = frm_len(h, &got[k]), off = 0, nfr = 0;
            while (clen - off >= QLF_HDR) {
                fr = frame_from_chunk(h, cbody + off, clen - off, nfr > 0, &seq, &ack, &data, &len);
                if (fr == 0) { if (!nfr) h->st.rx_errors++; break; }
                off += QLF_HDR + len; nfr++;
                if (fr > 0) {
                    /* a PRQ1 / TBF1 / TBL1 is a control frame, the rest with data is a DATA frame */
                    int tg, tl; unsigned tp; const unsigned char *tw;
                    if (len >= 4 && !memcmp(data, "PRQ1", 4) && prq_parse(data, len) >= 0) { }
                    else if (len >= TBF_HDR && !memcmp(data, "TBF1", 4)) { }
                    else if (len >= 4 && !memcmp(data, "IDN1", 4)) { }
                    else if (len && tbl_parse(data, len, &tg, &tp, &tw, &tl)) { }
                    else if (len) { h->st.rx_frames++; h->ls_data++; }
                    on_frame_ec(h, seq, ack, data, len, now, got[k].evm_pct);
                }
                if (!h->fd) break;
            }
        }
    }
    ec_table_rx(h, ng > 0, at, cur, (int)h->ls_lost - lost0, now);
    ec_reprobe(h, now);
    if (!ng) {
        if (n - h->ls_frm > 6L * h->fs) h->ls_frm = n - 2L * h->fs;
        if (now - h->ls_tgot > STREAM_STALL_S + 2 * h->c.stream_poll_s && !far_busy(h, STREAM_STALL_S)) {
            sprintf(s, "%s: far carrier lost after chunk %d: chunks=%ld data=%ld lost=%ld", dtag(h), h->ls_last, h->ls_chunks,
                    h->ls_data, h->ls_lost);
            lg(h, s);
            h->ls_on = 0; h->ls_scan = n;
            return;
        }
    }
    if (now - h->ls_tlog >= EC_LOG_S) {
        int held = 0;
        for (k = 0; k < 256; k++) held += h->rxb_have[k];
        h->ls_tlog = now;
        sprintf(s, "%s rx: chunk=%d chunks=%ld data=%ld lost=%ld bytes=%ld held=%d refilled=%ld", dtag(h), h->ls_last, h->ls_chunks,
                h->ls_data, h->ls_lost, h->st.dx_rx_bytes, held, h->st.dx_refilled);
        lg(h, s);
    }
}

/* _send_ec: queue the pieces for the window; io.sent reports once the peer has acked all of them (0 as soon as one
   fails after its retries) */
static int dx_send(hsl *h, const unsigned char *d, int n, char *e)
{
    int room = h->c.chunk_bytes - QLF_HDR, np, k;
    if (room < 1) { strcpy(e, "chunk_bytes leaves no room for data"); return -1; }
    if (!n) { if (h->io.sent) h->io.sent(h->io.u, 1); return 0; }
    if (h->box_open) { strcpy(e, "a payload is already in flight"); return -1; }
    np = (n + room - 1) / room;
    if (np > DX_Q - h->dq_n) { strcpy(e, "send queue full"); return -1; }
    h->box_id++; h->box_left = np; h->box_ok = 1; h->box_open = 1; h->st.sending = 1;
    for (k = 0; k < np; k++) {
        struct dxp *p = &h->dq[(h->dq_head + h->dq_n) % DX_Q];
        int len = n - k * room < room ? n - k * room : room;
        memcpy(p->d, d + k * room, (size_t)len);
        p->len = len; p->sends = 0; p->sent = -1.0; p->box = h->box_id; p->seq = 0;
        h->dq_n++;
    }
    return 0;
}

/* ---- stream: _listen(stream=True) / _stream_step / _stream_end; the sender is oneway_tx_step + stream_tx ---- */

#define STREAM_MAX_CHUNKS 65535L      /* ofdm_link.MAX_CHUNKS: the chunk counter is 2 bytes */
#define SFRM_MAX          QLF_MAX_STATS

static void stream_end(hsl *h, int ok, const char *why, long scan)
{
    char s[200];
    h->rxf_until = 0;
    if (ok) h->st.rx_frames++;
    else h->st.rx_errors++;
    sprintf(s, "stream end ok=%s %ldB %.120s", ok ? "True" : "False", h->st_sent, why); lg(h, s);
    h->st_on = 0;
    h->scan = scan;
}

static long after_frame(hsl *h, long i0, long n)  /* _after_frame: the end of the burst in progress at i0 */
{
    long a, b;
    return rx_spans(h, i0, n, 0.1, &a, &b, 0, 0) ? b : n;
}

/* one chunk's bytes onto the stream: [len u32 BE][data][crc16 u16 BE], padding past it ignored; data bytes go to sout */
static int stream_take(hsl *h, const unsigned char *c, int cb, int *np)
{
    int i;
    for (i = 0; i < cb; i++) {
        long p = h->st_got;
        if (h->st_total >= 0 && p >= h->st_total) break;
        if (p < 4) {
            h->st_hdr[p] = c[i];
            if (p == 3) {
                unsigned long len = ((unsigned long)h->st_hdr[0] << 24) | ((unsigned long)h->st_hdr[1] << 16)
                                  | ((unsigned long)h->st_hdr[2] << 8) | h->st_hdr[3];
                if (len > (unsigned long)(STREAM_MAX_CHUNKS * cb)) return -1;
                h->st_total = 4 + (long)len + 2;
                if (h->st_total > STREAM_MAX_CHUNKS * cb) return -1;
            }
        } else if (p < h->st_total - 2) {
            int b;
            h->st_crc ^= ((unsigned)c[i]) << 8;
            for (b = 0; b < 8; b++) h->st_crc = ((h->st_crc & 0x8000u) ? ((h->st_crc << 1) ^ 0x1021u) : (h->st_crc << 1)) & 0xFFFFu;
            h->sout[(*np)++] = c[i];
        } else h->st_tail[p - (h->st_total - 2)] = c[i];
        h->st_got++;
    }
    return 0;
}

static void stream_step(hsl *h, long a, long n, int closed, double now)
{
    long base, m, after, half;
    int nf, j, np = 0, bad = 0;
    double evm = 0.0;
    char s[200];
    if (!h->st_on) {
        h->st_on = 1; h->st_a = a; h->st_frm = a; h->st_next = 0; h->st_total = -1; h->st_got = 0; h->st_sent = 0;
        h->st_crc = 0xFFFFu; h->st_tpoll = -1e9;
        lg(h, "rx stream start");
    }
    if (!closed && now - h->st_tpoll < h->c.stream_poll_s) return;
    h->st_tpoll = now;
    m = rx_get(h, h->st_frm - (long)(0.2 * h->fs), h->n, &base);
    for (j = 0; j < SFRM_MAX; j++) h->sfrm[j].big = h->sbig ? h->sbig + (size_t)j * (size_t)h->rx_cb : 0;
    nf = m > 0 ? qlf_decode_list(h->qf, h->lin, m, h->sfrm, SFRM_MAX, 0) : 0;
    if (nf < 0) nf = 0;
    /* while next in chunks: the first copy's bytes, the last copy's start.  Every chunk after the first must start after
       the one before it, and the copies of one chunk lie within half a chunk of each other: messages sent back to back
       each number their chunks from 0, so a chunk number alone would take chunk 1 of an earlier message, still in the
       window, after chunk 0 of a later one */
    after = h->st_next ? h->st_frm - base : -1L;
    half = qlf_rx_frame_len(h->qf, 0) / 2;
    for (;;) {
        int first = -1, last = -1;
        for (j = 0; j < nf; j++)
            if (h->sfrm[j].seq == (h->st_next & 0xFFFF) && h->sfrm[j].start >= after
                && (first < 0 || h->sfrm[j].start - h->sfrm[first].start < half)) { if (first < 0) first = j; last = j; }
        if (first < 0) break;
        after = h->sfrm[last].start + 1;
        if (!bad && stream_take(h, h->sbig ? h->sfrm[first].big : h->sfrm[first].chunk, h->rx_cb, &np) != 0) bad = 1;
        evm = h->sfrm[first].evm_pct;
        h->st_next++;
        h->st_frm = base + h->sfrm[last].start + 1;     /* resume inside the last delivered frame */
    }
    if (bad) { stream_end(h, 0, "bad stream length", n); return; }
    /* the peer's stream is on the air and we are decoding it: carrier sense says busy and the room floor does not take it
       for the room however long it plays, until the next poll plus a stall, or its end */
    if (h->st_next) h->rxf_until = h->n + (long)((h->c.stream_poll_s + STREAM_STALL_S) * h->fs);
    if (np) {
        h->st_sent += np;
        if (h->io.deliver) h->io.deliver(h->io.u, h->sout, np, -1, evm);
    }
    if (h->st_total >= 0 && h->st_got >= h->st_total) {
        unsigned want = ((unsigned)h->st_tail[0] << 8) | h->st_tail[1];
        int ok = (h->st_crc & 0xFFFFu) == want;
        stream_end(h, ok, ok ? "" : "crc mismatch", ok ? after_frame(h, h->st_frm, n) : n);
        return;
    }
    if (closed) {
        if (h->st_total >= 0) sprintf(s, "truncated: %ld of %ld bytes", h->st_sent, h->st_total - 6);
        else sprintf(s, "truncated: %ld bytes", h->st_sent);
        stream_end(h, 0, s, n);
    }
}

static void stream_listen_step(hsl *h, double now)
{
    long n = h->n, a, b;
    /* a stream is one long burst played chunk by chunk: quiet inside it is not its end, it ends on its length */
    double hang = h->c.hang_s > STREAM_STALL_S ? h->c.hang_s : STREAM_STALL_S;
    if (now - h->last_listen < LISTEN_S) return;
    h->last_listen = now;
    if (!rx_spans(h, h->scan, n, hang, &a, &b, 0, 0)) {
        if (h->scan < n - look_back(h)) h->scan = n - look_back(h);  /* a burst may be starting right now */
        return;
    }
    stream_step(h, a, n, (n - b) >= rx_hang(h, hang), now);
}

/* ---- carrier schedule (carrier_schedule.py, mel.c) ---- */

static void mel_clear_cache(hsl *h)
{
    int i;
    for (i = 0; i < MEL_CACHE; i++) { qlf_free(h->mc[i].q); h->mc[i].q = 0; h->mc[i].step = -1; }
    h->mc_next = 0;
}

static void mel_setup(hsl *h)                         /* _setup_schedule, once the link is up */
{
    int d;
    char e[200], s[400];
    for (d = 0; d < 2; d++) {
        const char *path = d ? h->c.schedule_rx : h->c.schedule_tx;
        mel *m = 0;
        if (path[0]) {
            if (h->c.mode != HSL_MODE_ARQ) {
                sprintf(s, "schedule %s: %.200s: arq links only -- off", d ? "rx" : "tx", path);
                lg(h, s);
            } else {
                m = mel_load(path, h->fs, h->c.probe.n_fft, h->c.probe.cp_ratio, h->st.f_lo, h->st.f_hi,
                             h->c.probe.pilot_spacing, d ? h->rx_cb : h->tx_cb, h->c.schedule_step_carriers, e, (int)sizeof e);
                if (m && mel_n_data(m) != qlf_n_data(h->qf)) { mel_free(m); m = 0; strcpy(e, "data carriers disagree"); }
                if (m) { char t[300]; mel_summary(m, t, (int)sizeof t); sprintf(s, "schedule %s: %.300s", d ? "rx" : "tx", t); }
                else sprintf(s, "schedule %s: %.200s: %.150s -- off", d ? "rx" : "tx", path, e);
                lg(h, s);
            }
        }
        if (d) { mel_free(h->mrx); h->mrx = m; } else { mel_free(h->mtx); h->mtx = m; }
    }
    h->mel_tx_n = h->mel_rx_n = h->mel_rx_prev = 0;
    mel_clear_cache(h);
    h->mel_air = 0;
    if (h->mrx) {
        static int sb[HSW_MAX_CARRIERS];
        long s, m;
        for (s = 0; s < mel_len(h->mrx); s++) {
            mel_bat(h->mrx, qlf_rx_bat(h->qf), s, sb);
            m = mel_chunk_len(h->mrx, sb);
            if (m > h->mel_air) h->mel_air = m;
        }
        /* a phrase frame is one preamble for the whole link frame: the longest one is the window */
        m = mel_phrase_max_len(h->mrx, qlf_rx_bat(h->qf), (QLF_HDR + QLF_MAX_DATA + h->rx_cb - 1) / h->rx_cb);
        if (m > h->mel_air) h->mel_air = m;
    }
    h->mel_rx_hit = -1;
    if (h->mrx && !h->mfrm) h->mfrm = (qlf_frm *)malloc(sizeof(qlf_frm) * (size_t)(QLF_MAX_STATS + 16));
}

static int chunks_of(const hsl *h, int n)            /* _chunks_of: chunks one link frame carrying n bytes takes */
{
    int k = (n + QLF_HDR + h->tx_cb - 1) / h->tx_cb;
    return k > 1 ? k : 1;
}

/* the receive decoder of score step `step` (_mel_dem) and its air, preamble to the next chunk's (_mel_chunk_air) */
static qlf *mel_q(hsl *h, long step, long *air)
{
    static int sb[HSW_MAX_CARRIERS];
    long s = step % mel_len(h->mrx);
    int i;
    char e[160];
    qlf *q;
    qlf_cfg rc = h->qc;
    rc.chunk_bytes = h->rx_cb;                       /* the peer's chunk size, frame_ms or chunk_bytes */
    for (i = 0; i < MEL_CACHE; i++) if (h->mc[i].q && h->mc[i].step == s) { *air = h->mc[i].air; return h->mc[i].q; }
    mel_bat(h->mrx, qlf_rx_bat(h->qf), s, sb);
    q = qlf_new_bat(&rc, sb, &rc, sb, e, (int)sizeof e);
    if (!q) { char t[220]; sprintf(t, "schedule rx: step %ld: %.150s", s, e); lg(h, t); return 0; }
    i = h->mc_next; h->mc_next = (h->mc_next + 1) % MEL_CACHE;
    qlf_free(h->mc[i].q);
    h->mc[i].q = q; h->mc[i].step = s;
    h->mc[i].air = (qlf_rx_frame_len(q, 1) + qlf_rx_frame_len(q, 0)) / 2;      /* [gap, frame, gap] -> frame + gap */
    *air = h->mc[i].air;
    return q;
}

/* a phrase frame from score step `start` in x[0..n): every preamble found, demodulated on the score from start,
   the shortest frame its chunks hold unpacked.  Fills h->rx as qlf_decode does; 1 = a whole frame, 0 = none */
static int mel_phrase(hsl *h, long start, const double *x, long n)
{
    int cb = h->rx_cb, kmax = (QLF_HDR + QLF_MAX_DATA + cb - 1) / cb, ns, i, k, got;
    long st[QLF_MAX_STATS];
    double evm = 0.0;
    ns = qlf_find(h->qf, x, n, st, QLF_MAX_STATS);
    for (i = 0; i < ns; i++) {
        got = mel_phrase_rx(h->mrx, qlf_rx_bat(h->qf), start, x, n, st[i], kmax, h->rx.body, (long)sizeof h->rx.body, &evm);
        for (k = 1; k <= got; k++) {
            int src, dst, sq, ak, ln;
            const unsigned char *dd;
            if (!qlf_unpack(h->rx.body, k * cb, &src, &dst, &sq, &ak, &dd, &ln)) continue;
            h->rx.n_stats = k; h->rx.n_chunks = k; h->rx.contiguous = 1; h->rx.body_len = k * cb;
            h->rx.evm_pct = evm; h->rx.first_start = h->rx.last_start = st[i];
            h->mel_rx_hit = start;
            return 1;
        }
    }
    return 0;
}

/* one DATA frame as a phrase frame from score step `step`: one preamble, then the notes symbol by symbol */
static int dtx_frame_mel(hsl *h, int seq, int ack, const unsigned char *data, int n, long step, const char *what)
{
    unsigned char body[QLF_HDR + QLF_MAX_DATA + 256];
    int bl = qlf_pack(h->c.node_id & 0xF, h->c.peer_id & 0xF, seq, ack, data, n, body), cb = h->tx_cb, nch, rc;
    long tot, got, steps = 0, L = mel_len(h->mtx), k, syms;
    double *d;
    char w[300], notes[200], t[64];
    if (bl < 0) return -1;
    nch = (bl + cb - 1) / cb;
    memset(body + bl, 0, (size_t)(nch * cb - bl));
    tot = mel_phrase_len(h->mtx, qlf_tx_bat(h->qf), step, nch, &steps);
    syms = mel_phrase_syms(h->mtx, qlf_tx_bat(h->qf), step, nch);
    if (tot <= 0) { lg(h, "tx: schedule step table unusable"); return -1; }
    d = (double *)malloc(sizeof(double) * (size_t)tot);
    if (!d) return -1;
    got = mel_phrase_tx(h->mtx, qlf_tx_bat(h->qf), step, body, nch, h->c.schedule_boost_db, d, tot, &steps);
    if (got <= 0) { free(d); lg(h, "tx: schedule encode failed"); return -1; }
    notes[0] = 0;
    for (k = 0; k < steps; k++) {
        mel_describe(h->mtx, step + k, t, (int)sizeof t);
        if (strlen(notes) + strlen(t) + 12 >= sizeof notes) { strcat(notes, " ..."); break; }
        if (k) strcat(notes, " | ");
        strcat(notes, t);
    }
    sprintf(w, "%.60s phrase steps %ld-%ld/%ld, %ld symbols, %d chunk(s) [%.120s]", what, step % L, (step + steps - 1) % L,
            L, syms, nch, notes);
    rc = dtx_start(h, d, got, 1, TXK_DATA, w);
    free(d);
    return rc;
}

/* rx_window with a receive score: every expected slot decoded on its own step, from where the schedule puts it.
   Returns as rsv_rx_window; x / n the burst from 0.2 s before it */
static int rsv_rx_mel(hsl *h, const double *x, long n, int *got_n)
{
    long at = -1, skipped = 0, lead = (long)(MEL_LEAD_S * h->fs), air, y0, yl;
    int j, i, ng, cb = h->rx_cb, got = 0;
    *got_n = 0;
    if (!h->mfrm) return 0;
    for (j = 0; j < h->rr_nexp; j++) {
        int k = h->rr_exp[j];
        qlf_frm *f = 0;
        qlf *q = mel_q(h, (long)h->rr_step0 + k, &air);
        if (!q) return 0;
        if (at < 0) { y0 = 0; yl = skipped + air + (long)((2.0 + h->c.keyup_lead_s) * h->fs); }
        else { y0 = at - lead > 0 ? at - lead : 0; yl = at + air + lead - y0; }
        if (y0 >= n) break;
        if (y0 + yl > n) yl = n - y0;
        ng = qlf_decode_list(q, x + y0, yl, h->mfrm, QLF_MAX_STATS + 16, 0);
        for (i = 0; i < ng; i++) if (h->mfrm[i].seq == k) { f = &h->mfrm[i]; break; }
        if (f) {
            if (!got) {                                 /* a control frame, not the stream */
                int src, dst, sq, ak, ln;
                const unsigned char *dd;
                if (qlf_unpack(f->chunk, cb, &src, &dst, &sq, &ak, &dd, &ln) && ln >= 4
                    && (!memcmp(dd, "RSV1", 4) || !memcmp(dd, "STA1", 4))) return 0;
            }
            if (!h->rr_have[k]) { memcpy(h->rr_got + (size_t)k * (size_t)cb, f->chunk, (size_t)cb); h->rr_have[k] = 1; }
            got++;
            at = y0 + f->start + air;
        } else if (at >= 0) at += air;                  /* the slot is lost; the next one starts where the schedule says */
        else skipped += air;
    }
    *got_n = got;
    return got > 0;
}

/* ---- arq: _send_arq, stop-and-wait with one burst per frame; _listen_full / _full_rx, deliver / _on_frame ---- */

#define AQ_PIECE   1
#define AQ_ATTEMPT 2
#define AQ_BACKOFF 3
#define AQ_CS      4
#define AQ_TX      5
#define AQ_PLAY    6
#define AQ_GAPW    7
#define AQ_WAIT    8
#define AQ_IDPLAY  9                                /* an IDN1 frame plays before the DATA attempt */
#define RV_RES     9             /* window: queue the reserve frame        */
#define RV_RESW    10            /* window: reserve on the air, then gap_s */
#define RV_WAIT    11            /* window: waiting for the peer's status  */
#define RV_STR     12            /* window: the chunks to (re)send         */
#define RV_SPLAY   13
#define RV_SGAP    14

static double aq_uniform(hsl *h, double hi)        /* random.uniform(0, hi) */
{
    h->aq_rng = (h->aq_rng * 1103515245UL + 12345UL) & 0xFFFFFFFFUL;
    return hi * (double)((h->aq_rng >> 8) & 0xFFFFUL) / 65536.0;
}

static int aq_inflight(const hsl *h) { return h->aq >= AQ_ATTEMPT && !h->aq_acked; }

/* the mid-link fallback runs on an arq link with rate cap auto and fade_misses, outside reserved windows */
static int fade_on(const hsl *h)
{
    return h->c.rl_auto && !h->c.rl_cap && h->c.fade_misses > 0 && h->c.mode == HSL_MODE_ARQ && h->c.tx_window_chunks <= 0;
}

static void fbk_payload(int seq, unsigned char *p) { memcpy(p, "FBK1", 4); p[4] = (unsigned char)seq; p[5] = (unsigned char)(seq ^ 0xA5); }
static int fbk_frame(const unsigned char *d, int n) { return n == FBK_LEN && !memcmp(d, "FBK1", 4) && (d[4] ^ 0xA5) == d[5]; }

/* the move to the RobustLink plane for the rest of the link: frames of at most chunk_bytes, one message each, no score.
   A frame in flight that is longer than that cannot go again as it is: the fallback poll goes in its place, and the
   peer's ACK says whether it arrived */
static void fade_switch(hsl *h, const char *why)
{
    char s[220];
    if (h->st.rl_plane) return;
    h->st.rl_plane = 1;
    h->st.capacity = h->c.chunk_bytes - HDRL(h);
    mel_free(h->mtx); mel_free(h->mrx); h->mtx = h->mrx = 0;
    mel_clear_cache(h);
    h->c.schedule_tx[0] = 0; h->c.schedule_rx[0] = 0;
    h->st.mel_tx_on = h->st.mel_rx_on = 0;
    h->fb_lack = 0;
    h->fb_poll = aq_inflight(h) && h->aq_len > h->st.capacity;
    sprintf(s, "fade fallback: %.120s: RobustLink G=1 for the rest of the link, capacity=%dB", why, h->st.capacity);
    lg(h, s);
}

static void arq_on_frame(hsl *h, int seq, int ack, const unsigned char *data, int n, double evm)   /* _on_frame */
{
    char s[120];
    if (aq_inflight(h) && ack == ((h->aq_seq + 1) & 0xFF)) {
        sprintf(s, "ack seq=%d", h->aq_seq); lg(h, s);
        h->aq_acked = 1;
    } else if (h->fb_poll && aq_inflight(h) && ack == h->aq_seq) h->fb_lack = 1;
    if (!n) return;
    {
        char call[HSM_IDENT_MAX + 1];
        if (idn_parse(data, n, call)) { idn_heard(h, call); return; }   /* no ACK owed: the sender awaits none */
    }
    if (fbk_frame(data, n) && h->st.rl_plane && fade_on(h)) {   /* the poll: our ACK says what we hold */
        h->aq_owe = 1;
        sprintf(s, "rx fallback poll for seq=%d: answering ack=%d", data[4], h->rx_next); lg(h, s);
        return;
    }
    h->aq_owe = 1;                                  /* also for a duplicate: our ACK may be the lost one */
    if (seq == ((h->rx_next - 1) & 0xFF)) { sprintf(s, "rx duplicate seq=%d dropped", seq); lg(h, s); return; }
    if (seq != h->rx_next) { sprintf(s, "rx seq gap: expected %d got %d (resync)", h->rx_next, seq); lg(h, s); }
    h->rx_next = (seq + 1) & 0xFF;
    /* schedule: the peer's next new frame starts on the step after the last one this frame played */
    if (h->mrx) {
        long s0 = h->mel_rx_hit >= 0 ? h->mel_rx_hit : h->mel_rx_n, st = 0;
        if (mel_phrase_len(h->mrx, qlf_rx_bat(h->qf), s0, (n + QLF_HDR + h->rx_cb - 1) / h->rx_cb, &st) <= 0) st = 1;
        h->mel_rx_prev = s0;
        h->mel_rx_n = s0 + st;
    }
    if (h->io.deliver) h->io.deliver(h->io.u, data, n, seq, evm);
}

static int on_rsv_ctrl(hsl *h, const unsigned char *d, int n);
static int rsv_rx_window(hsl *h, long a, long b);

/* rate cap: the burst in h->lin through the message receiver; a type 14 message's body goes to rx.body, else
   rx.body_len stays 0.  h->rx's other fields are cleared so the undecodable log reads 0 chunks.  Returns 1 for a type
   14 message, 2 for another message, such as a handshake message or a station ID, which is not a frame and not an
   error (rx.body_len and rx.first_start then place it), 0 for none */
static int rl_rx(hsl *h, long n)
{
    unsigned char msg[HSM_MAX_MSG + 8];
    const unsigned char *body;
    int ml, mt, bl;
    unsigned proof;
    hsm_rx_info inf;
    memset(&h->rx, 0, sizeof h->rx); h->rx_from = 0;
    ml = hsm_rx(h->ms, h->lin, n, 0, msg, (int)sizeof msg, &inf);
    if (ml <= 0 || hsm_unpack(msg, ml, &mt, &proof, &body, &bl) != 0) return 0;
    h->rx.first_start = h->rx.last_start = inf.start;
    if (mt != HSM_MSG_RLDATA) { h->rx.body_len = bl; return 2; }
    if (bl > (int)sizeof h->rx.body) return 0;
    memcpy(h->rx.body, body, (size_t)bl);
    h->rx.body_len = bl; h->rx.n_chunks = 1; h->rx.n_stats = 1; h->rx.contiguous = 1; h->rx.evm_pct = inf.evm_pct;
    return 1;
}

/* arq responder: a burst no frame decoded from that holds the initiator's RETRY or BAT_ACK means it missed our GO and
   is still in its handshake; arq_ack_step sends GO again.  The capture is in h->lin[0..n) */
static void arq_go_asked(hsl *h, long n)
{
    unsigned char msg[300];
    hsm_rx_info inf;
    int ml;
    if (h->c.initiator || h->resend_go) return;
    ml = hsm_rx(h->ms, h->lin, n, 1, msg, (int)sizeof msg, &inf);
    if (ml > 0 && (inf.mtype == OFDM_HS_MSG_RETRY || inf.mtype == OFDM_HS_MSG_BAT_ACK)) {
        lg(h, "initiator missed GO -- resending it");
        tr(h, HSL_TR_RX, msg_name(inf.mtype), 0);
        h->resend_go = 1;
    }
}

/* _full_rx -> deliver.  Returns 1 when a frame decoded, else 0; quiet: an undecodable burst is not logged or counted,
   since the caller will try it again longer */
static int arq_rx(hsl *h, long a, long b, int quiet)
{
    long i0 = a - (long)(0.2 * h->fs), n;
    int seq, ack, len, fr;
    const unsigned char *data;
    char s[200];
    int phrase = 0;
    if (i0 < 0) i0 = 0;
    n = cap_get(h, i0, b + (long)(0.3 * h->fs));
    /* rx_demods_for: with a receive score, the peer's next new frame, a resend of its last, then the full table */
    h->mel_rx_hit = -1;
    if (h->mrx) {
        h->rx_from = 0;
        phrase = mel_phrase(h, h->mel_rx_n, h->lin, n);
        if (!phrase && h->mel_rx_prev != h->mel_rx_n) phrase = mel_phrase(h, h->mel_rx_prev, h->lin, n);
    }
    if (h->st.rl_plane) { if (rl_rx(h, n) == 2) { h->rx.n_chunks = 0; arq_go_asked(h, n); return 1; } }   /* a message, no frame */
    else if (!phrase) { qlf_decode(h->qf, h->lin, n, &h->rx); h->rx_from = qlf_rx_body(h->qf, &h->rx); }
    fr = frame_from(h, &seq, &ack, &data, &len);
    if (fr < 0) return 1;                           /* a frame, for another link */
    if (fr == 0) {
        if (h->c.bcast_rx == 2 || quiet) return 0;             /* the broadcast receiver: the hub's unicast bursts are not its table */
        h->st.rx_errors++;
        sprintf(s, "rx frame undecodable: %d chunk(s) from %d demodulated frame(s)%s", h->rx.n_chunks, h->rx.n_stats,
                h->rx.n_stats ? "" : " (no frame in the burst demodulated)");
        lg(h, s);
        arq_go_asked(h, n);
        return 0;
    }
    h->fb_heard = 1;
    if (h->c.bcast_rx == 2 || (h->c.bcast_rx == 1 && h->rx_dst == 15)) {
        char call[HSM_IDENT_MAX + 1];
        if (h->rx_dst == 15 && idn_parse(data, len, call)) { idn_heard(h, call); return 1; }   /* a broadcast ID frame */
        if (h->c.bcast_rx == 2 && h->rx_dst == 15 && h->io.bcast) {
            h->st.rx_frames++;
            h->io.bcast(h->io.u, h->rx_src, seq, data, len);
        }
        return 1;                                   /* broadcasts are the broadcast receiver's, unicasts the link's */
    }
    if (phrase) h->st.mel_rx_frames++;
    h->st.last_activity = h->ref_t;
    h->st.rx_frames++;
    if (len) sprintf(s, "rx DATA seq=%d ack=%d %dB evm=%.1f%%", seq, ack, len, h->rx.evm_pct);
    else sprintf(s, "rx ACK ack=%d evm=%.1f%%", ack, h->rx.evm_pct);
    lg(h, s);
    tr(h, HSL_TR_RX, s + 3, 0);
    /* a window reservation's control frame, whatever our own tx_window_chunks (the reserve frame carries the window's
       length); a payload that only starts with the magic is data */
    if (len >= 4 && (!memcmp(data, "RSV1", 4) || !memcmp(data, "STA1", 4)) && on_rsv_ctrl(h, data, len)) return 1;
    arq_on_frame(h, seq, ack, data, len, h->rx.evm_pct);
    return 1;
}

/* the RobustLink plane gate-free: each preamble the light tier found is decoded once an ACK's air has passed after it,
   quietly, then once a full frame's has; a frame decoded retires every start inside it */
static void rl_listen(hsl *h)
{
    long lead = hsm_lead_len(h->ms), tail = (long)(0.3 * h->fs);
    long ack_air = hsm_tx_len(h->ms, 5 + HDRL(h), 1), max_air = hsm_tx_len(h->ms, 5 + h->c.chunk_bytes, 1);
    int k = 0, j, ok;
    gf_update(h);
    while (k < h->gf_n) {
        long s0 = h->gf_st[k], a = s0 - lead, end;
        int last;
        if (h->gf_try[k] >= 2 || s0 < h->scan) { k++; continue; }
        end = h->gf_try[k] == 0 ? a + ack_air : a + max_air;
        if (h->n < end + tail) break;                  /* starts are in time order: the later ones wait too */
        last = h->gf_try[k] == 1;
        if (!last && max_air <= ack_air) { h->gf_try[k] = 1; last = 1; end = a + max_air; }
        h->gf_try[k]++;
        ok = arq_rx(h, a, end, !last);
        if (!ok) { k++; continue; }
        {   /* the frame decoded: retire the starts inside it, ours included */
            long at = a - (long)(0.2 * h->fs), s1 = at + (h->rx.first_start > 0 ? h->rx.first_start : 0);
            long fe;
            if (s1 < s0) s1 = s0;
            fe = s1 - lead + hsm_tx_len(h->ms, 5 + h->rx.body_len, 1);
            for (j = 0; j < h->gf_n; j++) if (h->gf_st[j] >= s0 - gf_find_len(h) / 2 && h->gf_st[j] < fe) h->gf_try[j] = 2;
            if (fe > h->scan) h->scan = fe;
        }
        k++;
    }
}

/* burst [a, b) read as a RobustLink frame while the link is on the tables: a frame from the peer to us means the peer
   has fallen back, so this end follows, and the frame counts as heard on the new plane.  1 = followed */
static int fb_try(hsl *h, long a, long b)
{
    h->fb_heard = 0; h->st.rl_plane = 1;
    arq_rx(h, a, b, 1);
    h->st.rl_plane = 0;
    if (!h->fb_heard) return 0;
    fade_switch(h, "heard the peer on RobustLink");
    {   /* the RobustLink listener starts after the frame just taken */
        long at = a - (long)(0.2 * h->fs), fe = at + (h->rx.first_start > 0 ? h->rx.first_start : 0) - hsm_lead_len(h->ms)
                  + hsm_tx_len(h->ms, 5 + h->rx.body_len, 1);
        if (fe > h->scan) h->scan = fe;
        if (fe > h->fb_done) h->fb_done = fe;
    }
    return 1;
}

/* the fade search beside the gate-free table listener: RobustLink preambles in the new capture, each read once a
   fallback poll's air has passed after it, quietly, then once a longest frame's has */
static void fb_listen(hsl *h)
{
    long fl = hsm_find_len(h->ms), lead = hsm_lead_len(h->ms), tail = (long)(0.3 * h->fs);
    long max_air = hsm_tx_len(h->ms, 5 + h->c.chunk_bytes, 1), poll_air = hsm_tx_len(h->ms, 5 + HDRL(h) + FBK_LEN, 1);
    long w0, x, base, st[FB_MAX], s0;
    int ns = 0, k, j;
    if (fl <= 0) return;
    if (h->n - h->fb_scanned >= h->fs / 10) {
        w0 = h->fb_scanned - fl;
        x = rx_get(h, w0, h->n, &base);
        if (x > fl) ns = hsm_find(h->ms, h->lin, x, st, FB_MAX);
        for (k = 0; k < ns; k++) {
            s0 = base + st[k];
            if (s0 + fl > h->n || s0 < h->fb_done) continue;    /* not all heard yet: the next search sees it whole */
            for (j = 0; j < h->fb_n; j++) if (labs(h->fb_st[j] - s0) < fl / 2) break;
            if (j < h->fb_n || h->fb_n == FB_MAX) continue;
            h->fb_try[h->fb_n] = 0; h->fb_st[h->fb_n++] = s0;
        }
        h->fb_scanned = h->n;
    }
    for (k = 0; k < h->fb_n; ) {
        long a = h->fb_st[k] - lead, air = h->fb_try[k] == 0 && poll_air < max_air ? poll_air : max_air;
        if (h->fb_st[k] < h->n - h->keep) { h->fb_n--; h->fb_st[k] = h->fb_st[h->fb_n]; h->fb_try[k] = h->fb_try[h->fb_n]; continue; }
        if (h->n < a + air + tail) { k++; continue; }
        if (fb_try(h, a, a + air)) { h->fb_n = 0; return; }
        if (air < max_air) { h->fb_try[k] = 1; k++; continue; }
        h->fb_n--; h->fb_st[k] = h->fb_st[h->fb_n]; h->fb_try[k] = h->fb_try[h->fb_n];
    }
}

static void arq_listen_step(hsl *h, double now)  /* _listen_full, every 0.25 s */
{
    long n = h->n, a, b;
    int fade = 0;
    if (h->c.bcast_rx == 3) return;
    if (now - h->last_listen < LISTEN_S) return;
    h->last_listen = now;
    if (h->st.rl_plane && !h->c.power_save) { rl_listen(h); return; }
    if (!h->st.rl_plane && fade_on(h)) {
        fade = 1;
        if (!h->c.power_save) { fb_listen(h); if (h->st.rl_plane) return; }
    }
    if (!rx_spans(h, h->scan, n, h->c.hang_s, &a, &b, 0, 0)) {
        if (h->scan < n - look_back(h)) h->scan = n - look_back(h);
        return;
    }
    if ((n - b) >= rx_hang(h, h->c.hang_s)) {
        /* an armed window's burst is its stream; with power_save, a burst the tables cannot read may be the peer's
           fallback */
        if (!rsv_rx_window(h, a, b) && !arq_rx(h, a, b, 0) && fade && h->c.power_save) fb_try(h, a, b);
        h->scan = b;
    }
}

/* deliver's "ACK at once": an owed ACK keys up as soon as the TX is free, Qt's _txlock, with no carrier-sense defer;
   _tx_frame_full holds the TX for gap_s after every frame.  Returns 1 while an ACK owns the TX. */
static int arq_go_start(hsl *h)                  /* the resent GO into the TX path, as an owed ACK goes: no defer */
{
    unsigned char msg[16];
    int ml, G, rc;
    long m;
    double *d;
    h->resend_go = 0;
    ml = hsm_pack(OFDM_HS_MSG_GO, hsm_crc16(h->st.my_tx_bat, h->st.my_tx_len), 0, 0, msg, (int)sizeof msg);
    G = hsm_groups_for(h->ms, OFDM_HS_MSG_GO, h->st.my_tx_bat, h->st.my_tx_len);
    m = ml > 0 ? hsm_tx_len(h->ms, ml, G) : -1;
    d = m > 0 ? (double *)malloc(sizeof(double) * (size_t)m) : 0;
    if (!d || hsm_tx_build(h->ms, msg, ml, G, d, m) != m) { free(d); lg(h, "tx: GO does not build"); return 0; }
    rc = dtx_start(h, d, m, 0, TXK_GO, "GO (resent)");
    free(d);
    return rc == 0;
}

static int arq_ack_step(hsl *h, double now)
{
    if (h->aq_acking) {
        if (dtx_poll(h, now)) { h->aq_acking = 0; h->aq_gap_until = now + h->c.gap_s; }
        return 1;
    }
    if (h->resend_go && h->dph == DP_NONE && h->aq != AQ_PLAY && h->aq != RV_SPLAY && !h->rc_txing && now >= h->aq_gap_until) {
        if (arq_go_start(h)) { h->aq_acking = 1; return 1; }   /* aq_acking: the TX is ours until GO has played */
    }
    if (h->aq_owe && h->dph == DP_NONE && h->aq != AQ_PLAY && h->aq != RV_SPLAY && !h->rc_txing && now >= h->aq_gap_until) {
        unsigned char z = 0;
        char w[40];
        h->aq_owe = 0;
        sprintf(w, "ACK ack=%d", h->rx_next);
        if (dtx_frame(h, (h->tx_seq - 1) & 0xFF, h->rx_next, &z, 0, 0, TXK_DATA, w) == 0) {
            h->aq_acking = 1; h->st.tx_frames++;
            return 1;
        }
    }
    return 0;
}

static void arq_done(hsl *h, int ok)
{
    h->aq = 0; h->st.sending = 0;
    if (h->io.sent) h->io.sent(h->io.u, ok);
}


/* ---- arq TX window reservation (OfdmConfig.tx_window_chunks): RSV1 / STA1 control frames as ordinary frame data ---- */
static void put16(unsigned char *p, unsigned v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); }
static unsigned get16(const unsigned char *p) { return (unsigned)p[0] | (unsigned)p[1] << 8; }
static void put32(unsigned char *p, unsigned long v) { put16(p, (unsigned)(v & 0xFFFF)); put16(p + 2, (unsigned)(v >> 16 & 0xFFFF)); }
static unsigned long get32(const unsigned char *p) { return (unsigned long)get16(p) | (unsigned long)get16(p + 2) << 16; }

static void rsv_send_ctrl(hsl *h, const unsigned char *d, int n)    /* _rsv_send_ctrl: the next free TX, deferred */
{
    memcpy(h->rc_buf, d, (size_t)n); h->rc_len = n; h->rc_pend = 1;
}

static void rsv_reply(hsl *h)                         /* _rsv_reply: STA1, the chunks still missing ([] = all in) */
{
    unsigned char b[8 + 2 * STA_MAX];
    int k, m = h->rr_done ? 0 : h->rr_nexp;
    memcpy(b, "STA1", 4); put16(b + 4, (unsigned)h->rr_wid); put16(b + 6, (unsigned)m);
    for (k = 0; k < m; k++) put16(b + 8 + 2 * k, (unsigned)h->rr_exp[k]);
    rsv_send_ctrl(h, b, 8 + 2 * m);
}

static int rsv_ctrl_ok(const hsl *h, const unsigned char *d, int n)   /* _rsv_ctrl_ok */
{
    if (n >= 8 && !memcmp(d, "STA1", 4)) { int k = (int)get16(d + 6); return k <= STA_MAX && n == 8 + 2 * k; }
    if (n == RSV_LEN && !memcmp(d, "RSV1", 4)) {
        long cnt = (long)get16(d + 6), nb = (long)get32(d + 12);
        return cnt >= 1 && cnt <= STA_MAX && (cnt - 1) * h->rx_cb < nb && nb <= cnt * h->rx_cb;   /* the peer's chunks */
    }
    return 0;
}

static int on_rsv_ctrl(hsl *h, const unsigned char *d, int n)       /* _on_rsv_ctrl: 0 = not one (deliver as data) */
{
    char s[160];
    int k;
    if (!rsv_ctrl_ok(h, d, n)) return 0;
    if (!memcmp(d, "STA1", 4)) {
        int wid = (int)get16(d + 4), m = (int)get16(d + 6);
        if (!(h->aq >= RV_RES && h->aq <= RV_SGAP) || wid != h->rv_wid) return 1;   /* a stale status */
        for (k = 0; k < m; k++) h->rv_sta[k] = (int)get16(d + 8 + 2 * k);
        h->rv_sta_n = m; h->rv_sta_have = 1;
        if (m) sprintf(s, "window %d: status %d chunk(s) to send again", wid, m);
        else sprintf(s, "window %d: status all in", wid);
        lg(h, s);
    } else {
        int wid = (int)get16(d + 4);
        if (!h->rr_on || h->rr_wid != wid) {
            if (!h->rr_got) h->rr_got = (unsigned char *)malloc((size_t)STA_MAX * 256);
            if (!h->rr_got) return 1;
            h->rr_on = 1; h->rr_wid = wid; h->rr_n = (int)get16(d + 6); h->rr_step0 = get32(d + 8);
            h->rr_nbytes = (long)get32(d + 12); h->rr_crc = get16(d + 16); h->rr_done = 0;
            memset(h->rr_have, 0, sizeof h->rr_have);
            h->rr_nexp = h->rr_n < STA_MAX ? h->rr_n : STA_MAX;
            for (k = 0; k < h->rr_nexp; k++) h->rr_exp[k] = k;
            h->st.rsv_windows++;
            sprintf(s, "window %d: reserved %d chunks (%ld B) from step %lu", wid, h->rr_n, h->rr_nbytes, h->rr_step0); lg(h, s);
            /* the window's chunks come back to back as one burst: the capture window holds all of them */
            win_want(h, (double)h->rr_nexp * (double)qlf_rx_frame_len(h->qf, 1) / h->fs + win_pad(h), "a reserved window");
        }
        rsv_reply(h);
    }
    return 1;
}

/* rx_window: the reserved stream in burst [a, b): the expected chunks (numbered 0..n-1, window bytes), then our
   status.  0 when the burst is not the stream (the ordinary frame decode takes it).  On one table every slot decodes
   in one pass, in chunk-counter order; with a receive score each slot is read on its own step (rsv_rx_mel). */
static int rsv_rx_window(hsl *h, long a, long b)
{
    long i0 = a - (long)(0.2 * h->fs), n;
    int ng, k, j, got = 0, miss[STA_MAX], nm = 0, cb = h->rx_cb;
    char s[160];
    if (!h->rr_on || h->rr_done || !h->rr_nexp) return 0;
    if (i0 < 0) i0 = 0;
    if (!h->frm) h->frm = (qlf_frm *)malloc(sizeof(qlf_frm) * (size_t)(DX_MAX_FRM * (TABLE_KEEP + 1) + 64));
    if (!h->frm) return 0;
    n = cap_get(h, i0, b + (long)(0.3 * h->fs));
    if (h->mrx) {
        if (!h->rr_got) return 0;
        if (!rsv_rx_mel(h, h->lin, n, &got)) return 0;
        ng = 0;
    } else {
        ng = qlf_decode_list(h->qf, h->lin, n, h->frm, STA_MAX + 16, 0);
        if (ng <= 0) return 0;
        qsort(h->frm, (size_t)ng, sizeof(qlf_frm), cmp_frm);
    }
    for (k = 0; k < ng; k++) {
        int c = h->frm[k].seq, want = 0;
        for (j = 0; j < h->rr_nexp; j++) if (h->rr_exp[j] == c) { want = 1; break; }
        if (!want || h->rr_have[c]) continue;
        if (!got) {                                 /* a control frame, not the stream */
            int src, dst, sq, ak, ln;
            const unsigned char *dd;
            if (qlf_unpack(h->frm[k].chunk, cb, &src, &dst, &sq, &ak, &dd, &ln) && ln >= 4
                && (!memcmp(dd, "RSV1", 4) || !memcmp(dd, "STA1", 4))) return 0;
        }
        memcpy(h->rr_got + (size_t)c * (size_t)cb, h->frm[k].chunk, (size_t)cb);
        h->rr_have[c] = 1; got++;
    }
    if (!got) return 0;
    for (k = 0; k < h->rr_n && k < STA_MAX; k++) if (!h->rr_have[k]) miss[nm++] = k;
    sprintf(s, "window %d: %d/%d chunks this burst, %d/%d in", h->rr_wid, got, h->rr_nexp, h->rr_n - nm, h->rr_n); lg(h, s);
    if (!nm) {
        if (qlf_crc16(h->rr_got, (int)h->rr_nbytes) == h->rr_crc) {
            h->rr_done = 1; h->rr_nexp = 0;
            h->st.rx_frames++;
            h->st.last_activity = h->ref_t;
            if (h->mrx) h->st.mel_rx_frames++;
            if (h->io.deliver) h->io.deliver(h->io.u, h->rr_got, (int)h->rr_nbytes, h->rr_wid, h->mrx ? 0.0 : h->frm[0].evm_pct);
        } else {
            sprintf(s, "window %d: crc mismatch -- every chunk again", h->rr_wid); lg(h, s);
            memset(h->rr_have, 0, sizeof h->rr_have);
            for (k = 0; k < h->rr_n && k < STA_MAX; k++) miss[k] = k;
            nm = k;
        }
    }
    if (!h->rr_done) { h->rr_nexp = nm; memcpy(h->rr_exp, miss, sizeof(int) * (size_t)nm); }
    rsv_reply(h);
    return 1;
}

/* the queued control frame: _tx_frame_full(seq, 0, payload), deferred for the air like any DATA, gap_s after it */
static int arq_ctrl_step(hsl *h, double now)
{
    if (h->rc_txing) {
        if (dtx_poll(h, now)) { h->rc_txing = 0; h->aq_gap_until = now + h->c.gap_s; }
        return 1;
    }
    if (h->rc_pend && h->dph == DP_NONE && !h->aq_acking && h->aq != AQ_PLAY && h->aq != RV_SPLAY && now >= h->aq_gap_until) {
        char w[60];
        int seq = h->tx_seq;
        h->tx_seq = (h->tx_seq + 1) & 0xFF;
        h->rc_pend = 0;
        sprintf(w, "DATA seq=%d ack=0 %dB", seq, h->rc_len);
        if (dtx_frame(h, seq, 0, h->rc_buf, h->rc_len, 1, TXK_DATA, w) == 0) { h->rc_txing = 1; h->st.tx_frames++; return 1; }
    }
    return 0;
}

/* _rsv_stream: chunks rv_todo of the window, back to back in one burst (chunk k numbered k) */
static int rsv_stream(hsl *h)
{
    int i, cb = h->tx_cb, nb;
    long tot = 0, off = 0, full, fgap;
    double *d;
    char w[120];
    const unsigned char *win = h->sbuf + h->spos;
    static int sb[HSW_MAX_CARRIERS];
    /* encode_bytes(body, seq0=k): [gap][frame][gap]; every part but the last loses its trailing gap.  With a score,
       chunk k plays step step0 + k (its own length) */
    full = qlf_tx_len_ex(h->qf, cb, 1); fgap = (full - qlf_tx_len_ex(h->qf, cb, 0)) / 2;
    for (i = 0; i < h->rv_ntodo; i++) {
        long m = full;
        if (h->mtx) { mel_bat(h->mtx, qlf_tx_bat(h->qf), h->rv_step0 + h->rv_todo[i], sb); m = mel_chunk_len(h->mtx, sb); }
        if (m <= 0) return -1;
        tot += m - (i == h->rv_ntodo - 1 ? 0 : fgap);
    }
    if (tot <= 0) return -1;
    d = (double *)malloc(sizeof(double) * (size_t)tot);
    if (!d) return -1;
    for (i = 0; i < h->rv_ntodo; i++) {
        unsigned char body[256];
        int k = h->rv_todo[i], last = i == h->rv_ntodo - 1;
        long have = h->rv_len - (long)k * cb, m;
        memset(body, 0, sizeof body);
        if (have > 0) memcpy(body, win + (size_t)k * (size_t)cb, (size_t)(have < cb ? have : cb));
        if (h->mtx) {
            mel_bat(h->mtx, qlf_tx_bat(h->qf), h->rv_step0 + k, sb);
            m = mel_chunk(h->mtx, sb, (unsigned)k, body, h->c.schedule_boost_db, d + off, tot - off);
        } else m = qlf_tx_ex(h->qf, body, cb, (unsigned long)k, 1, d + off, full) == full ? full : -1;
        if (m <= 0) { free(d); return -1; }
        off += m - (last ? 0 : fgap);
    }
    nb = (int)(h->rv_len < (long)h->rv_ntodo * cb ? h->rv_len : (long)h->rv_ntodo * cb);
    sprintf(w, "DATA seq=%d ack=0 %dB window %d: %d chunks%s", h->rv_wid, nb, h->rv_wid, h->rv_ntodo, h->rv_first ? "" : " (again)");
    if (h->mtx) {
        char t[60];
        long L = mel_len(h->mtx);
        if (h->rv_first) sprintf(t, " schedule steps %ld+%d/%ld", h->rv_step0 % L, h->rv_ntodo, L);
        else sprintf(t, " schedule resend from step %ld", (h->rv_step0 + h->rv_todo[0]) % L);
        strcat(w, t);
    }
    i = dtx_start(h, d, off, 1, TXK_DATA, w);
    free(d);
    return i;
}

static void rsv_fail(hsl *h)
{
    char s[120];
    h->st.fail_count++;
    sprintf(s, "window %d: no progress after %d retries", h->rv_wid, h->c.retries); lg(h, s);
    arq_done(h, 0);
}

static void rsv_step(hsl *h, double now)          /* _send_rsv / _rsv_window */
{
    char s[160];
    int cb = h->tx_cb;
    if (h->aq == AQ_PIECE) {
        int per = h->c.tx_window_chunks < STA_MAX ? h->c.tx_window_chunks : STA_MAX;
        if (h->spos >= h->slen) { arq_done(h, 1); return; }
        h->rv_len = h->slen - h->spos;
        if (h->rv_len > (long)per * cb) h->rv_len = (long)per * cb;
        h->rv_n = (int)((h->rv_len + cb - 1) / cb);
        h->rv_wid = h->rv_id; h->rv_id = (h->rv_id + 1) & 0xFFFF;
        h->rv_crc = qlf_crc16(h->sbuf + h->spos, (int)h->rv_len);
        h->rv_tries = 0; h->rv_reserved = 0; h->rv_sta_have = 0;
        h->rv_step0 = h->mel_tx_n; h->mel_tx_n += h->rv_n;    /* step0 = _mel_tx_n; _mel_tx_n += n */
        h->st.rsv_windows++;
        h->aq = RV_RES;
    }
    if (h->aq == RV_RES) {
        unsigned char r[RSV_LEN];
        if (h->rc_pend || h->rc_txing) return;
        sprintf(s, "window %d: reserve %d chunks (%ld B)", h->rv_wid, h->rv_n, h->rv_len); lg(h, s);
        memcpy(r, "RSV1", 4); put16(r + 4, (unsigned)h->rv_wid); put16(r + 6, (unsigned)h->rv_n);
        put32(r + 8, (unsigned long)h->rv_step0); put32(r + 12, (unsigned long)h->rv_len); put16(r + 16, h->rv_crc);
        rsv_send_ctrl(h, r, RSV_LEN);
        h->rv_sta_have = 0;
        h->aq = RV_RESW;
        return;
    }
    if (h->aq == RV_RESW) {                          /* the reserve played, its gap_s held: then ack_wait_s for the status */
        if (h->rc_pend || h->rc_txing || now < h->aq_gap_until) return;
        h->rv_until = now + h->c.ack_wait_s;
        h->aq = RV_WAIT;
        return;
    }
    if (h->aq == RV_WAIT) {
        int k, j;
        if (h->rv_sta_have) {
            h->rv_sta_have = 0;
            if (!h->rv_reserved) {
                h->rv_reserved = 1;
                h->rv_ntodo = h->rv_sta_n; memcpy(h->rv_todo, h->rv_sta, sizeof(int) * (size_t)h->rv_sta_n);
                h->rv_first = h->rv_ntodo == h->rv_n;
            } else {
                int none = 1;                          /* set(status) >= set(todo): nothing got through */
                for (k = 0; k < h->rv_ntodo && none; k++) {
                    int in = 0;
                    for (j = 0; j < h->rv_sta_n; j++) if (h->rv_sta[j] == h->rv_todo[k]) { in = 1; break; }
                    if (!in) none = 0;
                }
                if (none) { if (++h->rv_tries > h->c.retries) { rsv_fail(h); return; } }
                else h->rv_tries = 0;
                h->rv_ntodo = h->rv_sta_n; memcpy(h->rv_todo, h->rv_sta, sizeof(int) * (size_t)h->rv_sta_n);
                h->rv_first = 0;
            }
            if (!h->rv_ntodo) {
                sprintf(s, "window %d: all %d chunks in", h->rv_wid, h->rv_n); lg(h, s);
                h->spos += (int)h->rv_len;
                h->aq = AQ_PIECE;
                return;
            }
            h->aq = RV_STR;
        } else if (now >= h->rv_until) {
            h->rv_reserved = 0;                       /* status lost: reserve again, the receiver repeats it */
            if (++h->rv_tries > h->c.retries) { rsv_fail(h); return; }
            h->aq = RV_RES;
            return;
        } else return;
    }
    if (h->aq == RV_STR) {
        if (h->aq_acking || h->rc_pend || h->rc_txing || h->dph != DP_NONE || now < h->aq_gap_until) return;
        if (!h->rv_first) h->st.rsv_resent += h->rv_ntodo;
        if (rsv_stream(h) != 0) { lg(h, "tx: window encode failed"); arq_done(h, 0); return; }
        h->st.tx_frames++;
        h->rv_air = (double)h->tx_n / h->fs;
        h->aq = RV_SPLAY;
        return;
    }
    if (h->aq == RV_SPLAY) { if (!dtx_poll(h, now)) return; h->aq_gap_until = now + h->c.gap_s; h->aq = RV_SGAP; }
    if (h->aq == RV_SGAP) {
        if (now < h->aq_gap_until) return;
        h->rv_until = now + h->c.ack_wait_s + 0.25 * h->rv_ntodo + h->rv_air * 0.05;
        h->aq = RV_WAIT;
    }
}

/* hsl_send_once: one frame keyed after the carrier-sense defer, gap_s held after it, no ACK awaited */
static int once_step(hsl *h, double now)
{
    if (h->once == 3) {                              /* an IDN1 frame played ahead of the frame: then the frame */
        if (!dtx_poll(h, now)) return 1;
        h->once = 1; h->aq_gap_until = now + h->c.gap_s;
        return 1;
    }
    if (h->once == 2) {
        if (!dtx_poll(h, now)) return 1;
        h->once = 0; h->aq_gap_until = now + h->c.gap_s;
        if (h->io.sent) h->io.sent(h->io.u, 1);
        return 0;
    }
    if (h->once == 1 && h->dph == DP_NONE && !h->aq_acking && !h->rc_txing && h->aq != AQ_PLAY && h->aq != RV_SPLAY
        && now >= h->aq_gap_until) {
        char w[60];
        unsigned char pl[IDN_MAX];
        int pn = h->id_prev || h->mtx ? 0 : idn_due(h, pl, 1);
        if (pn) {                                    /* the frame after an ID frame is always this one */
            sprintf(w, "IDN ack=%d (once)", h->once_ack);
            if (dtx_frame(h, (h->once_seq - 1) & 0xFF, h->once_ack, pl, pn, 1, TXK_WIN, w) == 0) {
                h->st.tx_frames++; h->id_prev = 1; h->once = 3;
                return 1;
            }
        }
        h->id_prev = 0;
        sprintf(w, "DATA seq=%d ack=%d %dB (once)", h->once_seq, h->once_ack, h->once_len);
        if (dtx_frame(h, h->once_seq, h->once_ack, h->once_d, h->once_len, 1, TXK_WIN, w) != 0) {   /* ident=False, as _key */
            h->once = 0;
            if (h->io.sent) h->io.sent(h->io.u, 0);
            return 0;
        }
        h->st.tx_frames++;
        h->once = 2;
        return 1;
    }
    return 0;
}

static void arq_step(hsl *h, double now)          /* _send_arq */
{
    char s[120];
    if (h->once && once_step(h, now)) return;
    arq_ctrl_step(h, now);
    arq_ack_step(h, now);
    if (!h->aq) return;
    if (h->c.tx_window_chunks > 0) { rsv_step(h, now); return; }   /* _send_rsv */
    if (h->aq == AQ_PIECE) {
        if (h->spos >= h->slen) { arq_done(h, 1); return; }
        h->aq_len = h->slen - h->spos; if (h->aq_len > h->st.capacity) h->aq_len = h->st.capacity;
        h->aq_seq = h->tx_seq; h->tx_seq = (h->tx_seq + 1) & 0xFF;
        h->aq_acked = 0; h->aq_attempt = 0; h->fb_poll = h->fb_lack = 0;
        h->aq_step = h->mel_tx_n;                     /* the phrase starts here; the next one after its last step */
        if (h->mtx) {
            long st = 0;
            if (mel_phrase_len(h->mtx, qlf_tx_bat(h->qf), h->aq_step, chunks_of(h, h->aq_len), &st) <= 0) st = 1;
            h->mel_tx_n += st;
        }
        h->aq = AQ_ATTEMPT;
    }
    if (h->aq == AQ_ATTEMPT) {
        if (h->aq_attempt) {
            h->st.retry_count++;
            sprintf(s, "retry seq=%d attempt %d", h->aq_seq, h->aq_attempt); lg(h, s);
        }
        if (h->c.sender == 2) {
            /* both ends may send DATA: listen before talking, and back a resend off by a random fraction of a frame gap */
            h->aq_until = now + (h->aq_attempt ? aq_uniform(h, 2.0 * h->c.gap_s + 1.0) : 0.0);
            h->aq = AQ_BACKOFF;
        } else h->aq = AQ_TX;
    }
    if (h->aq == AQ_BACKOFF) { if (now < h->aq_until) return; h->aq_until = now + 30.0; h->aq = AQ_CS; }
    if (h->aq == AQ_CS) { if (air_busy_s(h, h->c.hang_s) && now < h->aq_until) return; h->aq = AQ_TX; }
    if (h->aq == AQ_TX) {
        if (h->aq_acking || h->dph != DP_NONE || now < h->aq_gap_until) return;
        if (h->fb_poll) {
            unsigned char p[FBK_LEN];
            fbk_payload(h->aq_seq, p);
            sprintf(s, "fallback poll seq=%d ack=%d", h->aq_seq, h->rx_next);
            if (dtx_frame(h, h->aq_seq, h->rx_next, p, FBK_LEN, 1, TXK_DATA, s) != 0) { arq_done(h, 0); return; }
            h->st.tx_frames++;
            h->aq = AQ_PLAY;
            return;
        }
        if (!h->aq_attempt && !h->mtx && !h->id_prev) {  /* the frame after an ID frame is always the DATA */
            unsigned char pl[IDN_MAX];
            int pn = idn_due(h, pl, 1);
            if (pn) {
                sprintf(s, "IDN ack=%d", h->rx_next);
                if (dtx_frame(h, (h->aq_seq - 1) & 0xFF, h->rx_next, pl, pn, 1, TXK_WIN, s) == 0) {
                    h->st.tx_frames++; h->id_prev = 1;
                    h->aq = AQ_IDPLAY;
                    return;
                }
            }
        }
        h->id_prev = 0;
        sprintf(s, "DATA seq=%d ack=%d %dB", h->aq_seq, h->rx_next, h->aq_len);
        if ((h->mtx ? dtx_frame_mel(h, h->aq_seq, h->rx_next, h->sbuf + h->spos, h->aq_len, h->aq_step, s)
                    : dtx_frame(h, h->aq_seq, h->rx_next, h->sbuf + h->spos, h->aq_len, 1, TXK_DATA, s)) != 0) { arq_done(h, 0); return; }
        h->st.tx_frames++;
        h->aq = AQ_PLAY;
        return;
    }
    if (h->aq == AQ_IDPLAY) {
        if (!dtx_poll(h, now)) return;
        h->aq_gap_until = now + h->c.gap_s; h->aq = AQ_TX;
        return;
    }
    if (h->aq == AQ_PLAY) {
        if (!dtx_poll(h, now)) return;
        if (h->last_refused) { arq_done(h, 0); return; }   /* never aired: no ACK wait, no retry, not sent */
        h->aq_gap_until = now + h->c.gap_s; h->aq = AQ_GAPW;
    }
    if (h->aq == AQ_GAPW) {
        double w = h->c.ack_wait_s;
        if (now < h->aq_gap_until) return;
        if (h->st.rl_plane) {
            /* a RobustLink frame shorter than the longest is read only once the longest one's air has passed, then the
               ACK takes its own air: the wait covers both */
            long ml = hsm_tx_len(h->ms, 5 + h->c.chunk_bytes, 1), fl = hsm_tx_len(h->ms, 5 + HDRL(h) + (h->fb_poll ? FBK_LEN : h->aq_len), 1);
            double need = (double)(ml - fl + hsm_tx_len(h->ms, 5 + HDRL(h), 1)) / h->fs + h->c.gap_s + 1.0;
            if (need > w) w = need;
        }
        h->aq_until = now + w; h->aq = AQ_WAIT;
    }
    if (h->aq == AQ_WAIT) {
        if (h->aq_acked) {
            if (h->fb_poll) { h->fb_poll = 0; sprintf(s, "fallback poll: the peer holds seq=%d", h->aq_seq); lg(h, s); }
            h->spos += h->aq_len; h->aq = AQ_PIECE; return;
        }
        if (h->fb_poll && h->fb_lack) {               /* cut the frame again into RobustLink frames, from its seq */
            h->fb_poll = h->fb_lack = 0;
            sprintf(s, "fallback poll: the peer lacks seq=%d: sending its %dB again in RobustLink frames", h->aq_seq, h->aq_len);
            lg(h, s);
            h->tx_seq = h->aq_seq; h->aq = AQ_PIECE;
            return;
        }
        if (now < h->aq_until) return;
        if (!h->st.rl_plane && fade_on(h) && h->aq_attempt + 1 >= h->c.fade_misses) {
            sprintf(s, "no ACK for seq=%d after %d send(s)", h->aq_seq, h->aq_attempt + 1);
            fade_switch(h, s);
            h->aq_attempt = 0; h->aq = AQ_ATTEMPT;
            return;
        }
        if (++h->aq_attempt > h->c.retries) {
            h->st.fail_count++;
            sprintf(s, "no ACK after %d retries", h->c.retries); lg(h, s);
            arq_done(h, 0);
            return;
        }
        h->aq = AQ_ATTEMPT;
    }
}

/* ---- bcast (continuous broadcast): _bcast_tx, _listen_bcast, feed ---- */
static int bc_sender(const hsl *h) { return h->c.sender == (h->c.initiator ? 0 : 1); }   /* role == cfg.sender */

/* _bcast_audio: one chunk [len u16 BE][piece][zero pad] numbered cseq, levelled; gap (and the key-up tone) for the
   first chunk of a keying.  flag BCAST_ID marks an IDN1 chunk in the length field.  Into txbuf; its length, or -1 */
static long bc_audio(hsl *h, const unsigned char *piece, int n, int cseq, int gap, unsigned flag)
{
    unsigned char *b = h->fd_pad;
    long m, r;
    double *d;
    int clamped = 0, cb = qlf_tx_chunk(h->qf);
    if (cb > FD_MAX_CHUNK || n + BCAST_HDR > cb) return -1;
    memset(b, 0, (size_t)cb);
    b[0] = (unsigned char)((n | flag) >> 8); b[1] = (unsigned char)n;
    if (n) memcpy(b + BCAST_HDR, piece, (size_t)n);
    m = qlf_tx_len_ex(h->qf, cb, gap);
    if (m <= 0) return -1;
    d = (double *)malloc(sizeof(double) * (size_t)m);
    if (!d || qlf_tx_ex(h->qf, b, cb, (unsigned long)cseq, gap, d, m) != m) { free(d); return -1; }
    if (gap) {                                       /* keyup(): lead-in tone, then the silence, then the chunk */
        if (!need_txbuf(h, m + (long)(h->c.keyup_lead_s * h->fs) + 16)) { free(d); return -1; }
        r = stage(h, d, m, 0, &clamped);
    } else {
        long i;
        if (!need_txbuf(h, m)) { free(d); return -1; }
        hsm_scale_tx(d, m, h->c.amplitude, h->probe_ratio, 0, &clamped);
        for (i = 0; i < m; i++) h->txbuf[i] = (float)d[i];
        r = m;
    }
    free(d);
    return r;
}

static void bc_feed(hsl *h, const unsigned char *d, int n)    /* feed(): the oldest bytes go past the backlog cap */
{
    long over;
    if (n <= 0) return;
    if (h->bfeed_n + n > h->bfeed_cap) {
        long cap = h->bfeed_n + n + 4096;
        unsigned char *b = (unsigned char *)realloc(h->bfeed, (size_t)cap);
        if (!b) { h->st.bcast_dropped += n; return; }
        h->bfeed = b; h->bfeed_cap = cap;
    }
    memcpy(h->bfeed + h->bfeed_n, d, (size_t)n);
    h->bfeed_n += n;
    over = h->bfeed_n - h->bfeed_max;
    if (h->bfeed_max > 0 && over > 0) {
        memmove(h->bfeed, h->bfeed + over, (size_t)(h->bfeed_n - over));
        h->bfeed_n -= over;
        h->st.bcast_dropped += over;
    }
}

static void bc_tx_start(hsl *h)
{
    char s[200];
    double rate;
    h->bc_n1 = qlf_tx_len_ex(h->qf, qlf_tx_chunk(h->qf), 0);
    rate = h->bc_n1 > 0 ? (double)(qlf_tx_chunk(h->qf) - BCAST_HDR) * h->fs / h->bc_n1 : 0.0;
    h->bfeed_max = (long)(BCAST_BACKLOG_S * rate);
    h->bc_keyed = 0; h->bc_seq = 0; h->bc_tdata = 0.0; h->bc_dfa = 0; h->bc_dfa_end = -1.0;
    h->bc_tot_data = h->bc_tot_fill = h->bc_tot_chunks = 0;
    sprintf(s, "bcast ready: %.2f s per %d B chunk, %.0f bit/s payload, backlog cap %ld B", (double)h->bc_n1 / h->fs,
            qlf_tx_chunk(h->qf), rate * 8, h->bfeed_max);
    lg(h, s);
}

static void bc_tx_step(hsl *h, double now)
{
    long pending, m;
    int room = qlf_tx_chunk(h->qf) - BCAST_HDR, n, first, idn;
    unsigned char idp[IDN_MAX];
    char s[200];
    if (!h->io.stream || !h->io.tx_pending || h->bc_n1 <= 0) return;
    if (h->bfeed_n) h->bc_tdata = now;
    if (!h->bc_keyed) {
        if (!h->bfeed_n) return;
        /* _defer_for_air: busy -> wait; node_id % 8 * 0.25 s, busy again -> wait; DEFER_AIR_S at most */
        if (h->bc_dfa_end < 0.0) { h->bc_dfa_end = now + DEFER_AIR_S; h->bc_dfa = 0; }
        if (now < h->bc_dfa_end && !h->c.ignore_busy) {
            if (h->bc_dfa == 0) {
                if (air_busy_s(h, DEFER_LOOK_S)) return;
                h->bc_dfa_until = now + (h->c.node_id % 8) * 0.25; h->bc_dfa = 1;
                return;
            }
            if (now < h->bc_dfa_until) return;
            if (air_busy_s(h, DEFER_LOOK_S)) { h->bc_dfa = 0; return; }
        }
        h->bc_keyed = 1; h->bc_dfa_end = -1.0;
        sprintf(s, "bcast carrier up at seq=%d", h->bc_seq); lg(h, s);
    } else if (!h->bfeed_n && now - h->bc_tdata > BCAST_IDLE_S) {
        if (h->io.tx_pending(h->io.u)) return;
        h->bc_keyed = 0;
        sprintf(s, "bcast carrier down at seq=%d: nothing queued for %.0f s", h->bc_seq, BCAST_IDLE_S); lg(h, s);
        return;
    }
    pending = h->io.tx_pending(h->io.u);
    if (pending > h->bc_n1 / 2) return;                     /* one chunk ahead is enough; wait for it to drain */
    first = pending == 0;                                   /* first chunk of a keying (or after an underrun) */
    if (IDN_MAX <= room && (idn = idn_due(h, idp, 0)) > 0) {
        m = bc_audio(h, idp, idn, h->bc_seq, first, BCAST_ID);   /* the stream's in-frame ID: this chunk, no data */
        if (m < 0) { lg(h, "bcast: ID chunk encode failed"); return; }
        if ((first ? h->io.play(h->io.u, h->txbuf, m, 0) : h->io.stream(h->io.u, h->txbuf, m)) != 0) return;
        idn_due(h, idp, 1);
        sprintf(s, "bcast tx IDN at seq=%d", h->bc_seq); lg(h, s);
        h->st.n_tx++; h->st.tx_frames++; h->st.bcast_chunks++; h->bc_tot_chunks++;
        h->bc_seq = (h->bc_seq + 1) & 0xFFFF;
        h->own_end = now + (double)(pending + m) / h->fs;
        return;
    }
    n = h->bfeed_n < room ? (int)h->bfeed_n : room;
    m = bc_audio(h, h->bfeed, n, h->bc_seq, first, 0);
    if (m < 0) { lg(h, "bcast: chunk encode failed"); return; }
    if ((first ? h->io.play(h->io.u, h->txbuf, m, 1) : h->io.stream(h->io.u, h->txbuf, m)) != 0) return;
    if (n) { memmove(h->bfeed, h->bfeed + n, (size_t)(h->bfeed_n - n)); h->bfeed_n -= n; }
    h->st.n_tx++; h->st.tx_frames++;
    h->st.bcast_chunks++; h->st.bcast_bytes += n;
    h->bc_tot_chunks++;
    if (n) h->bc_tot_data += n; else h->bc_tot_fill++;
    h->bc_seq = (h->bc_seq + 1) & 0xFFFF;
    h->own_end = now + (double)(pending + m) / h->fs;
    if (now - h->bc_tlog >= BCAST_LOG_S) {
        h->bc_tlog = now;
        sprintf(s, "bcast tx: chunks=%ld data=%ldB filler=%ld backlog=%ldB dropped=%ldB", h->bc_tot_chunks, h->bc_tot_data,
                h->bc_tot_fill, h->bfeed_n, h->st.bcast_dropped);
        lg(h, s);
    }
}

static void bc_listen_step(hsl *h, double now)
{
    long n = h->n, base, nx;
    int k, ng;
    long n_one;
    char s[260];
    qlf_frm *got;
    if (now - h->last_ls < LISTEN_S) return;
    h->last_ls = now;
    if (!h->ls_on) {
        long a, b;
        if (!rx_spans(h, h->ls_scan, n, h->c.hang_s > 0.5 ? h->c.hang_s : 0.5, &a, &b, 0, 0)) {
            if (h->ls_scan < n - h->fs) h->ls_scan = n - h->fs;
            return;
        }
        h->ls_on = 1; h->ls_frm = a; h->ls_last = -1; h->ls_tpoll = 0.0; h->ls_tgot = now;
        h->ls_chunks = h->ls_data = h->ls_lost = 0; h->ls_tlog = now;
        lg(h, "bcast carrier heard, acquiring");
    }
    if (now - h->ls_tpoll < h->c.stream_poll_s) return;
    h->ls_tpoll = now;
    if (!h->frm) h->frm = (qlf_frm *)malloc(sizeof(qlf_frm) * (size_t)(DX_MAX_FRM * (TABLE_KEEP + 1) + 64));
    if (!h->frm) return;
    got = h->frm;
    nx = rx_get(h, h->ls_frm - (long)(0.2 * h->fs), n, &base);
    for (k = 0; k < DX_MAX_FRM; k++) got[k].big = fd_slot(h, k);
    ng = qlf_decode_list(h->qf, h->lin, nx, got, DX_MAX_FRM, 0);
    if (ng < 0) ng = 0;
    for (k = 0; k < ng; k++) got[k].start += base;
    qsort(got, (size_t)ng, sizeof(qlf_frm), cmp_frm);
    ng = ec_fill(h, got, ng, DX_MAX_FRM * (TABLE_KEEP + 1) + 64);
    if (!h->rx_len) h->rx_len = qlf_rx_frame_len(h->qf, 0);
    n_one = h->rx_len;
    for (k = 0; k < ng; k++) {
        int cs = got[k].seq, ln;
        const unsigned char *body = frm_body(&got[k]);
        int room = frm_len(h, &got[k]) - BCAST_HDR;
        if (h->ls_last < 0) {
            sprintf(s, "bcast lock at seq=%d", cs); lg(h, s);
        } else {
            int d = (cs - h->ls_last) & 0xFFFF;
            if (d == 0 || d >= 0x8000) continue;            /* already delivered (or a stale echo) */
            if (d > 1) {
                h->ls_lost += d - 1; h->st.lost_frames += d - 1;
                sprintf(s, "bcast gap: %d chunk(s) lost before seq=%d (total lost=%ld)", d - 1, cs, h->ls_lost); lg(h, s);
            }
        }
        h->ls_last = cs; h->ls_frm = got[k].start + 1; h->ls_tgot = now;
        h->ls_chunks++; h->st.bcast_chunks++;
        ln = body[0] << 8 | body[1];
        if (ln & BCAST_ID) {
            char call[HSM_IDENT_MAX + 1];
            if ((ln & ~BCAST_ID) <= room && idn_parse(body + BCAST_HDR, ln & ~BCAST_ID, call))
                idn_heard(h, call);
            else { h->st.rx_errors++; sprintf(s, "bcast seq=%d bad ID chunk", cs); lg(h, s); }
            continue;
        }
        if (ln > room) {
            h->st.rx_errors++;
            sprintf(s, "bcast seq=%d bad length %d", cs, ln); lg(h, s);
            continue;
        }
        if (ln) {
            h->st.rx_frames++; h->st.bcast_bytes += ln; h->ls_data += ln;
            if (h->io.deliver) h->io.deliver(h->io.u, body + BCAST_HDR, ln, cs, got[k].evm_pct);
        }
    }
    (void)n_one;
    if (!ng) {
        if (n - h->ls_frm > 6L * h->fs) h->ls_frm = n - 2L * h->fs;   /* several chunks' worth that will not decode */
        if (now - h->ls_tgot > STREAM_STALL_S + 2 * h->c.stream_poll_s && !air_busy_s(h, STREAM_STALL_S)) {
            sprintf(s, "bcast carrier lost after seq=%d: chunks=%ld data=%ldB lost=%ld", h->ls_last, h->ls_chunks, h->ls_data,
                    h->ls_lost);
            lg(h, s);
            h->ls_on = 0; h->ls_scan = n;
            return;
        }
    }
    if (now - h->ls_tlog >= BCAST_LOG_S) {
        h->ls_tlog = now;
        sprintf(s, "bcast rx: seq=%d chunks=%ld data=%ldB lost=%ld", h->ls_last, h->ls_chunks, h->ls_data, h->ls_lost);
        lg(h, s);
    }
}

static void data_poll(hsl *h, double now)
{
    if (!h->qf) return;
    if (h->c.mode == HSL_MODE_ONEWAY) {
        if (h->listener) listen_step(h, now);
        oneway_tx_step(h, now);
    } else if (h->c.mode == HSL_MODE_STREAM) {
        if (h->listener) stream_listen_step(h, now);
        oneway_tx_step(h, now);
    } else if (h->c.mode == HSL_MODE_ARQ) {
        arq_listen_step(h, now);
        arq_step(h, now);
    } else if (h->c.mode == HSL_MODE_HALF) windows_step(h, now);
    else if (h->c.mode == HSL_MODE_BCAST) {                /* _bcast_tx() if role == cfg.sender else _listen_bcast() */
        if (bc_sender(h)) bc_tx_step(h, now);
        else bc_listen_step(h, now);
    } else if (h->c.mode == HSL_MODE_FULL) {                 /* _run_ec: the TX loop and the listener */
        if (!h->dx_started) dx_tx_start(h, now);
        dx_tx_step(h, now);
        dx_listen_step(h, now);
    }
}

/* _finish_up: data_bat both ways, capacity, epoch; 0 ok, -1 the link cannot carry data (state failed) */
static int data_up(hsl *h, double now)
{
    qlf_cfg qc;
    char e[200], s[260];
    long need;
    int fall;
    static const char *mn[] = { "half", "oneway", "other", "full", "stream", "arq", "bcast" };
    qc.fs = h->fs; qc.n_fft = h->c.probe.n_fft; qc.pilot_spacing = h->c.probe.pilot_spacing; qc.chunk_bytes = h->c.chunk_bytes;
    qc.cp_ratio = h->c.probe.cp_ratio; qc.f_lo = h->st.f_lo; qc.f_hi = h->st.f_hi;
    h->qc = qc;
    fall = 0;
    if (h->c.rl_auto && !h->c.rl_cap) {
        int tb = qlf_table_bits(&qc, h->st.my_tx_bat, h->st.my_tx_len), rb = qlf_table_bits(&qc, h->st.peer_tx_bat, h->st.peer_tx_len);
        int thin = tb < 1 || rb < 1 || tb < h->c.rl_auto_bits || rb < h->c.rl_auto_bits;
        if (h->c.mode != HSL_MODE_ARQ) {
            if (thin) lg(h, "rate cap auto: the tables are thin, but only an arq link can fall back; this link keeps them");
        } else if (thin) {
            fall = 1;
            sprintf(s, "rate cap auto: tables carry tx=%d rx=%d bits a symbol, under %d: falling back to RobustLink G=1", tb, rb,
                    h->c.rl_auto_bits);
            lg(h, s);
        } else {
            sprintf(s, "rate cap auto: tables carry tx=%d rx=%d bits a symbol, at least %d: OFDM on the tables", tb, rb,
                    h->c.rl_auto_bits);
            lg(h, s);
        }
    }
    h->tx_cb = h->rx_cb = h->c.chunk_bytes;
    h->fm_tx_syms = h->fm_rx_syms = 0;
    h->fm = h->fd = h->fsch = 0;
    if (h->c.frame_ms > 0.0 && !fall) {                 /* frames sized in time: each direction from its own table */
        if (fd_eligible(h)) {                           /* full and bcast: the frames as they are, the chunks longer */
            h->fd = 1;
            if (h->c.mode == HSL_MODE_BCAST)            /* full: dx_setup sizes them on its own bands */
                fm_sizes(h, &qc, h->st.my_tx_bat, h->st.my_tx_len, h->st.peer_tx_bat, h->st.peer_tx_len, &h->tx_cb,
                         &h->rx_cb, ", frames packed in chunks");
        } else if (sch_eligible(h)) {
            h->fsch = 1;
            fm_sizes(h, &qc, h->st.my_tx_bat, h->st.my_tx_len, h->st.peer_tx_bat, h->st.peer_tx_len, &h->tx_cb, &h->rx_cb,
                     h->c.tx_window_chunks > 0 ? ", window chunks up to 256 B" : ", schedule chunks up to 256 B");
        } else if (!fm_sized(h)) {
            sprintf(s, "frame_ms %g: this %s link%s keeps chunk_bytes %d", h->c.frame_ms,
                    mn[h->c.mode >= 0 && h->c.mode <= 6 ? h->c.mode : 2],
                    h->c.schedule_tx[0] || h->c.schedule_rx[0] ? " with a carrier schedule"
                    : h->c.tx_window_chunks > 0 ? " with tx_window_chunks" : "", h->c.chunk_bytes);
            lg(h, s);
        } else {
            h->fm = h->c.mode != HSL_MODE_STREAM;       /* a stream keeps its own body; the rest carry the v2 header */
            fm_sizes(h, &qc, h->st.my_tx_bat, h->st.my_tx_len, h->st.peer_tx_bat, h->st.peer_tx_len, &h->tx_cb, &h->rx_cb,
                     h->fm ? ", v2 frames" : "");
        }
    }
    h->qf = qlf_new_cb(&qc, h->tx_cb, h->rx_cb, h->st.my_tx_bat, h->st.my_tx_len, h->st.peer_tx_bat, h->st.peer_tx_len, e,
                       (int)sizeof e);
    fm_big_for(h, h->qf);
    if (!h->qf && fall) h->qf = qlf_new_flat(&qc, e, (int)sizeof e);      /* an empty table: the RobustLink plane needs none */
    if (!h->qf) { sprintf(h->st.fail_reason, "%.60s", e); sprintf(s, "data plane: %.200s", e); lg(h, s); return -1; }
    /* the TX buffer: the longest data frame or a GO, plus the lead tone */
    h->st.rl_plane = (h->c.rl_cap || fall) && h->c.mode == HSL_MODE_ARQ;
    if (h->c.rl_cap && !h->st.rl_plane) lg(h, "rate cap robustlink: arq links only; this link keeps the negotiated tables");
    need = h->fm ? qlf_tx_len(h->qf, QLF_HDR2 + QLF_MAX_DATA2) : qlf_tx_len(h->qf, QLF_HDR + QLF_MAX_DATA);
    { long m = hsm_tx_len(h->ms, 16, 1); if (m > need) need = m; }
    if (h->st.rl_plane || fade_on(h)) { long m = hsm_tx_len(h->ms, 5 + h->c.chunk_bytes, 1); if (m > need) need = m; }
    need += (long)(5.0 * h->fs) + 16;
    if (need > h->txcap) {
        float *t = (float *)realloc(h->txbuf, sizeof(float) * (size_t)need);
        if (!t) { strcpy(h->st.fail_reason, "out of memory"); return -1; }
        h->txbuf = t; h->txcap = need;
    }
    {   /* the window for the data plane: the peer's longest frame on our RX table, a half window, a stream poll and
           three frames.  A receive score sets a frame's length per step, so it takes MAX_DECODE_S */
        double fr = (double)qlf_rx_frame_len(h->qf, 1) / h->fs, w = fr + win_pad(h), v;
        if (h->c.mode == HSL_MODE_HALF && (v = h->c.window_s + h->c.guard_s + win_pad(h)) > w) w = v;
        if ((h->c.mode == HSL_MODE_STREAM || h->c.mode == HSL_MODE_FULL || h->c.mode == HSL_MODE_BCAST)
            && (v = 3.0 * fr + h->c.stream_poll_s + win_pad(h)) > w) w = v;
        if (h->c.schedule_rx[0]) w = MAX_DECODE_S;
        win_want(h, w, "the data plane");
    }
    if (h->c.mode == HSL_MODE_HALF) {                                         /* _capacity */
        h->st.capacity = half_capacity(h);
        if (!h->st.capacity) {
            sprintf(h->st.fail_reason, "window_s leaves no room for a frame");
            sprintf(s, "window_s=%g guard_s=%g keyup_lead_s=%g leaves no room for one %d-byte frame", h->c.window_s,
                    h->c.guard_s, h->c.keyup_tone ? h->c.keyup_lead_s : 0.0, h->c.chunk_bytes);
            lg(h, s); return -1;
        }
    } else if (h->c.mode == HSL_MODE_ONEWAY) h->st.capacity = h->fm ? fm_cap(h) : 255 - QLF_HDR;
    else if (h->c.mode == HSL_MODE_FULL) h->st.capacity = h->c.chunk_bytes - QLF_HDR;
    else if (h->c.mode == HSL_MODE_ARQ) h->st.capacity = h->st.rl_plane ? h->c.chunk_bytes - HDRL(h) : h->fm ? fm_cap(h) : 255 - QLF_HDR;
    else if (h->c.mode == HSL_MODE_BCAST) {
        h->st.capacity = h->c.chunk_bytes - BCAST_HDR;
        h->ls_on = 0; h->last_ls = -1e9; h->bc_tlog = now;
        if (bc_sender(h)) bc_tx_start(h);
    }
    else if (h->c.mode == HSL_MODE_STREAM) {
        /* Qt: MAX_CHUNKS * chunk_bytes - 6; one c89 send is at most HSL_MAX_STREAM, the receiver takes any length */
        long q = STREAM_MAX_CHUNKS * h->tx_cb - 6;
        int cap = h->rx_cb > 256 ? h->rx_cb : 256;
        h->st.capacity = q < HSL_MAX_STREAM ? (int)q : (int)HSL_MAX_STREAM;
        if (!h->sfrm) h->sfrm = (qlf_frm *)malloc(sizeof(qlf_frm) * SFRM_MAX);
        if (cap > h->s_cap) { free(h->sout); free(h->sbig); h->sout = 0; h->sbig = 0; h->s_cap = cap; }   /* both s_cap long */
        if (!h->sout) h->sout = (unsigned char *)malloc((size_t)SFRM_MAX * (size_t)h->s_cap);
        if (h->rx_cb > 256 && !h->sbig) h->sbig = (unsigned char *)malloc((size_t)SFRM_MAX * (size_t)h->s_cap);
        if (h->rx_cb <= 256) { free(h->sbig); h->sbig = 0; }
        if (!h->sfrm || !h->sout || (h->rx_cb > 256 && !h->sbig)) { strcpy(h->st.fail_reason, "out of memory"); return -1; }
        h->st_on = 0;
    }
    else h->st.capacity = 0;
    h->rxf_until = 0;
    h->aq = 0; h->aq_owe = 0; h->aq_acking = 0; h->aq_gap_until = -1e9; h->resend_go = 0;
    h->rv_id = 0; h->rr_on = 0; h->rc_pend = h->rc_txing = 0;
    h->aq_rng = (unsigned long)(h->c.node_id + 1) * 2654435761UL ^ (unsigned long)time(0);
    h->st.tx_gen = h->st.rx_gen = 0;
    h->trk = 0;
    h->probe_go = h->probe_done = -1;
    h->hp_rid = -1; h->hp_i = 0; h->prq_on = h->prq_due = 0; h->probe_t = now;
    h->duty_mine = 1.0;                                      /* _ec_duty_mine: fdd keeps 1 (each end has its own band) */
    if (h->c.mode == HSL_MODE_FULL && dx_setup(h) != 0) {
        sprintf(s, "data plane: %s", h->st.fail_reason); lg(h, s); return -1;
    }
    if (h->fd) {   /* longer chunks: the window holds three of the peer's at frame_max_ms, the RX slots their bodies */
        double mx = (h->c.frame_max_ms > h->c.frame_ms ? h->c.frame_max_ms : h->c.frame_ms) / 1000.0;
        double fr = (double)qlf_rx_frame_len(h->qf, 1) / h->fs;
        int slots = h->c.mode == HSL_MODE_FULL ? DX_MAX_FRM * (TABLE_KEEP + 1) + 64 : DX_MAX_FRM * (TABLE_KEEP + 1) + 64;
        if (fr < mx + 0.5) fr = mx + 0.5;
        win_want(h, 3.0 * fr + h->c.stream_poll_s + win_pad(h), "frame_ms chunks");
        if (!h->fd_big) {
            h->fd_big = (unsigned char *)malloc((size_t)slots * FD_MAX_CHUNK);
            h->fd_slots = h->fd_big ? slots : 0;
            if (!h->fd_big) { strcpy(h->st.fail_reason, "out of memory"); lg(h, "frame_ms: out of memory for the RX chunks"); return -1; }
        }
    }
    if ((h->c.mode == HSL_MODE_HALF || h->c.mode == HSL_MODE_FULL) && h->c.table_adapt) {
        if (!h->qq) h->qq = (qlf_q *)malloc(sizeof(qlf_q));
        if (!h->hist_err) h->hist_err = (double *)malloc(sizeof(double) * (size_t)TRK_HISTORY * HSW_MAX_CARRIERS);
        if (!h->hist_ref) h->hist_ref = (double *)malloc(sizeof(double) * (size_t)TRK_HISTORY * HSW_MAX_CARRIERS);
        if (!h->prev_snr) h->prev_snr = (double *)malloc(sizeof(double) * HSW_MAX_CARRIERS);
        if (!h->trk_snr) h->trk_snr = (double *)malloc(sizeof(double) * HSW_MAX_CARRIERS);
        h->trk = h->qq && h->hist_err && h->hist_ref && h->prev_snr && h->trk_snr;
        if (!h->trk) lg(h, "table: out of memory, table change off");
        trk_reset(h, qlf_rx_bat(h->qf));
        h->t_change = now;                                   /* the handshake is the first change */
        memcpy(h->neg_rx, qlf_rx_bat(h->qf), sizeof(int) * (size_t)qlf_n_data(h->qf));   /* what the handshake loaded */
        if (h->c.mode == HSL_MODE_FULL) {                    /* the update rides our stream (_ec_tx) */
            h->probe_t = now;
            memcpy(h->neg_rx, qlf_rx_bat(h->qf), sizeof(int) * (size_t)qlf_n_data(h->qf));
        }
    }
    if (h->st.rl_plane) {                                    /* one message per frame: no score, no reserved windows */
        h->c.tx_window_chunks = 0; h->c.schedule_tx[0] = 0; h->c.schedule_rx[0] = 0;
    }
    mel_setup(h);
    h->epoch = !h->c.initiator && h->go_end >= 0.0 ? h->go_end : now;
    h->mine = h->c.initiator ? 0 : 1; h->k = 0;
    h->listener = h->c.mode == HSL_MODE_ARQ || h->c.sender == 2 || h->c.sender != (h->c.initiator ? 0 : 1);
    h->scan = !h->c.initiator && h->go_end >= 0.0 ? idx_of(h, h->go_end) : h->hs_rx_end;
    if (h->scan < h->n - h->keep) h->scan = h->n - h->keep;
    if (h->scan < 0) h->scan = 0;
    h->fb_scanned = h->fb_done = h->scan; h->fb_n = 0; h->fb_poll = h->fb_lack = 0;
    if (h->c.rl_auto && h->c.fade_misses > 0 && h->c.mode == HSL_MODE_ARQ && !h->st.rl_plane) {
        if (fade_on(h)) {
            sprintf(s, "fade fallback armed: %d send(s) without an ACK move the link to RobustLink", h->c.fade_misses);
            lg(h, s);
        } else lg(h, "fade fallback: off on a link with tx_window_chunks");
    }
    h->ls_scan = h->hs_rx_end;                               /* _ec_listen: max(_hs_rx_end, cap._start) */
    if (h->ls_scan < h->n - h->keep) h->ls_scan = h->n - h->keep;
    if (h->ls_scan < 0) h->ls_scan = 0;
    h->st.tx_active = qlf_tx_carriers(h->qf); h->st.rx_active = qlf_rx_carriers(h->qf);
    sprintf(s, "bat exchanged tx=%d carriers rx=%d carriers capacity=%dB (%s%s)", qlf_tx_carriers(h->qf), qlf_rx_carriers(h->qf),
            h->st.capacity, mn[h->c.mode < 0 || h->c.mode > 6 ? 2 : h->c.mode], h->st.rl_plane ? ", robustlink G=1" : "");
    lg(h, s);
    if (h->c.mode == HSL_MODE_OTHER) lg(h, "data plane: this link type is not in the c89 build (half, oneway, stream, full and arq are): handshake only");
    return 0;
}

int hsl_send(hsl *h, const unsigned char *d, int n, char *why, int whylen)
{
    char e[160];
    e[0] = 0;
    if (!h || h->state != HSL_UP || !h->qf) strcpy(e, "OFDM link not up");
    else if (n < 0 || n > (h->c.mode == HSL_MODE_STREAM ? (int)HSL_MAX_STREAM : HSL_MAX_SEND))
        sprintf(e, "%d bytes is over the %d-byte send limit", n, h->c.mode == HSL_MODE_STREAM ? (int)HSL_MAX_STREAM : HSL_MAX_SEND);
    else if (h->c.mode == HSL_MODE_HALF) {
        if (n > (h->st.capacity > 1 ? h->st.capacity : 1)) sprintf(e, "%d bytes exceeds the window capacity %d", n, h->st.capacity);
        else if (h->pend || h->inflight) strcpy(e, "a payload is already in flight");
        else { h->pend = 1; h->pend_len = n; memcpy(h->pend_data, d, (size_t)n); h->st.sending = 1; }
    } else if (h->c.mode == HSL_MODE_ONEWAY || h->c.mode == HSL_MODE_STREAM) {
        if (h->c.sender != 2 && h->c.sender != (h->c.initiator ? 0 : 1))
            sprintf(e, "mode %s: this end (%s) only listens", h->c.mode == HSL_MODE_STREAM ? "stream" : "oneway",
                    h->c.initiator ? "initiator" : "responder");
        else if (h->ow) strcpy(e, "TX busy: the previous send is still on the air");
        else if (!n) { if (h->io.sent) h->io.sent(h->io.u, 1); }
        else { memcpy(h->sbuf, d, (size_t)n); h->slen = n; h->spos = 0; h->ow = OW_PRE0; h->st.sending = 1; }
    } else if (h->c.mode == HSL_MODE_ARQ) {
        if (h->c.sender != 2 && h->c.sender != (h->c.initiator ? 0 : 1))
            sprintf(e, "mode arq: this end (%s) only listens", h->c.initiator ? "initiator" : "responder");
        else if (h->aq) strcpy(e, "a payload is already in flight");
        else if (!n) { if (h->io.sent) h->io.sent(h->io.u, 1); }
        else { memcpy(h->sbuf, d, (size_t)n); h->slen = n; h->spos = 0; h->aq = AQ_PIECE; h->st.sending = 1; }
    } else if (h->c.mode == HSL_MODE_FULL) dx_send(h, d, n, e);
    else if (h->c.mode == HSL_MODE_BCAST) {                 /* bcast: queue for the running broadcast; True at once */
        if (!bc_sender(h)) sprintf(e, "mode bcast: this end (%s) only listens", h->c.initiator ? "initiator" : "responder");
        else { bc_feed(h, d, n); if (h->io.sent) h->io.sent(h->io.u, 1); }
    }
    else strcpy(e, "this link type is not in the c89 build (half, oneway, stream, full and arq are)");
    if (why && whylen > 0) { strncpy(why, e, (size_t)whylen - 1); why[whylen - 1] = 0; }
    return e[0] ? -1 : 0;
}

int hsl_send_once(hsl *h, int seq, int ack, const unsigned char *d, int n, char *why, int whylen)
{
    char e[160];
    e[0] = 0;
    if (!h || h->state != HSL_UP || !h->qf) strcpy(e, "OFDM link not up");
    else if (h->c.mode != HSL_MODE_ARQ) strcpy(e, "one frame without an ACK: arq links only");
    else if (n < 0 || n > QLF_MAX_DATA) sprintf(e, "%d bytes is over one frame", n);
    else if (h->once) strcpy(e, "the previous frame is still on the air");
    else { h->once = 1; h->once_seq = seq & 0xFF; h->once_ack = ack & 0xFF; h->once_len = n; memcpy(h->once_d, d, (size_t)n); }
    if (why && whylen > 0) { strncpy(why, e, (size_t)whylen - 1); why[whylen - 1] = 0; }
    return e[0] ? -1 : 0;
}

static void finish(hsl *h, double now, int ok)
{
    char s[200];
    h->state = ok ? HSL_UP : HSL_FAILED;
    h->st.finished = now;
    if (ok) {
        int i, a = 0, b = 0;
        static int bat[HSW_MAX_CARRIERS];
        memcpy(h->st.my_tx_bat, h->sm.my_tx_bat, h->sm.my_tx_bat_len); h->st.my_tx_len = (int)h->sm.my_tx_bat_len;
        memcpy(h->st.peer_tx_bat, h->sm.peer_tx_bat, h->sm.peer_tx_bat_len); h->st.peer_tx_len = (int)h->sm.peer_tx_bat_len;
        hsw_bytes_to_bat(h->st.my_tx_bat, h->st.my_tx_len, h->st.n_data, bat);
        for (i = 0; i < h->st.n_data; i++) if (bat[i] > 0) a++;
        hsw_bytes_to_bat(h->st.peer_tx_bat, h->st.peer_tx_len, h->st.n_data, bat);
        for (i = 0; i < h->st.n_data; i++) if (bat[i] > 0) b++;
        sprintf(s, "hs: BAT exchanged in %.1f s: tx=%d carriers rx=%d carriers (of %d)", now - h->st.started, a, b, h->st.n_data);
        lg(h, s);
        if (h->tr_last != OFDM_HS_DONE) { tr(h, HSL_TR_STATE, h->tr_last >= 0 ? hsl_state_name(h->tr_last) : "", "done"); h->tr_last = OFDM_HS_DONE; }
        if (data_up(h, now) != 0) { h->state = HSL_FAILED; sprintf(s, "link failed (%s)", h->st.fail_reason); }
        else { tr(h, HSL_TR_UP, "", 0); return; }
    } else {
        if (!h->st.fail_reason[0]) strcpy(h->st.fail_reason, hsl_state_name((int)h->sm.state));
        sprintf(s, "hs: handshake failed (%s) after %.1f s", h->st.fail_reason, now - h->st.started);
        if (h->tr_last != OFDM_HS_FAILED) { tr(h, HSL_TR_STATE, h->tr_last >= 0 ? hsl_state_name(h->tr_last) : "", "failed"); h->tr_last = OFDM_HS_FAILED; }
    }
    tr(h, HSL_TR_FAIL, h->st.fail_reason, 0);
    lg(h, s);
}

int hsl_preset(hsl *h, const unsigned char *my_tx, int my_len, const unsigned char *peer_tx, int peer_len, double now)
{
    char s[200];
    if (!h || my_len <= 0 || peer_len <= 0 || my_len > HSW_MAX_BYTES || peer_len > HSW_MAX_BYTES) return -1;
    h->t0 = now; h->started = 1; h->go_end = -1.0; h->own_end = -1e9; h->last_poll = -1e9;
    h->st.started = now; h->st.finished = now;
    memcpy(h->st.my_tx_bat, my_tx, (size_t)my_len); h->st.my_tx_len = my_len;
    memcpy(h->st.peer_tx_bat, peer_tx, (size_t)peer_len); h->st.peer_tx_len = peer_len;
    h->hs_rx_end = h->n;
    h->ref_t = now; h->ref_n = h->n;
    lg(h, "link up from a saved BAT: no handshake on the air");
    if (data_up(h, now) != 0) {
        h->state = HSL_FAILED;
        sprintf(s, "link failed (%s)", h->st.fail_reason); lg(h, s);
        return -1;
    }
    h->state = HSL_UP;
    h->tr_last = OFDM_HS_DONE;
    tr(h, HSL_TR_UP, "preset", 0);
    return 0;
}

int hsl_poll(hsl *h, double now)
{
    ofdm_hs_action acts[OFDM_HS_MAX_ACTIONS];
    int na;
    if (!h) return HSL_FAILED;
    if (h->win_want > 0.0) win_apply(h);
    h->ref_t = now; h->ref_n = h->n;                 /* _Capture._ref: the newest sample is now */
    if (h->state == HSL_UP) { data_poll(h, now); return h->state; }
    if (h->state != HSL_RUNNING) return h->state;
    if (!h->started) {
        if (now < h->start_at) return h->state;
        h->started = 1;
        na = ofdm_hs_start(&h->sm, hs_now(h, now), acts, OFDM_HS_MAX_ACTIONS);
        if (na > 0) take(h, acts, na);
        tr_sync(h);
    }
    /* _send_hs: one burst at a time; the Qt loop blocks while it runs (no RX attempt, no tick) */
    if (h->phase == PH_DEFER) {
        if (!h->sensed) {                                       /* _send_hs: carrier sense, at most DEFER_S */
            if (air_busy(h) && now < h->defer_until) return h->state;
            h->sensed = 1;
        }
        if (now < h->own_end + OWN_GAP_S) return h->state;     /* then keyup(): OWN_GAP_S after our last burst */
        {
            long lead = 0, n;
            int rc;
            if (h->io.tx_busy && h->io.tx_busy(h->io.u)) return h->state;      /* something else of ours on the air */
            n = build(h, &lead);
            rc = n > 0 ? h->io.play(h->io.u, h->txbuf, n, 0) : -1;         /* _send_hs -> _play: ident=False */
            if (rc > 0) return h->state;                                        /* the sink cannot take it yet */
            if (rc == -2) lg(h, "hs: TX refused by the TX rules: this burst can never comply");
            else if (rc < 0) lg(h, "hs: TX failed");
            else {
                h->st.n_tx++;
                tr(h, HSL_TR_TX, h->q[0].kind == OFDM_HS_ACT_SEND_PROBE ? "PROBE" : msg_name(h->q[0].mtype), 0);
            }
            h->own_end = now + (double)(n > 0 ? n : 0) / h->fs;
            h->phase = PH_PLAY;
        }
        return h->state;
    }
    if (h->phase == PH_PLAY) {
        if (h->io.tx_busy && h->io.tx_busy(h->io.u)) return h->state;
        h->tail_until = now + TX_TAIL_S; h->phase = PH_TAIL;
        return h->state;
    }
    if (h->phase == PH_TAIL) {
        int i;
        if (now < h->tail_until) return h->state;
        h->own_end = now - TX_TAIL_S;
        if (h->q[0].kind == OFDM_HS_ACT_SEND_MSG && h->q[0].mtype == OFDM_HS_MSG_GO) h->go_end = now;
        ofdm_hs_hold_off(&h->sm, now - h->t_turn);
        h->listen = h->n;
        if (h->q[0].kind == OFDM_HS_ACT_SEND_PROBE && h->pr_seg && ++h->seg_i < h->seg_k) {   /* the next part */
            h->phase = PH_NONE;
            return h->state;
        }
        h->seg_i = 0;
        for (i = 1; i < h->nq; i++) h->q[i - 1] = h->q[i];
        h->nq--;
        h->phase = PH_NONE;
        return h->state;
    }
    if (h->nq > 0) { h->t_turn = now; h->defer_until = now + DEFER_S; h->phase = PH_DEFER; h->sensed = 0; return h->state; }
    if (h->sm.done || h->sm.failed || (!h->c.initiator && h->sm.state == OFDM_HS_R_LINGER && h->go_end >= 0.0)) {
        finish(h, now, h->sm.done || (!h->c.initiator && h->sm.state == OFDM_HS_R_LINGER && h->go_end >= 0.0));
        return h->state;
    }
    if (hs_now(h, now) >= h->c.hs_timeout_s) {
        if (!h->st.fail_reason[0]) sprintf(h->st.fail_reason, "%s", hsl_state_name((int)h->sm.state));
        finish(h, now, 0);
        return h->state;
    }
    if (now - h->last_poll >= h->c.poll_s) { h->last_poll = now; attempt_rx(h, now); }
    {   /* ofdm_hs_tick acts when the deadline has passed: a timeout, whether or not it sends */
        int was = (int)h->sm.state, due = h->sm.deadline != OFDM_HS_TIME_UNSET && hs_now(h, now) >= h->sm.deadline;
        na = ofdm_hs_tick(&h->sm, hs_now(h, now), acts, OFDM_HS_MAX_ACTIONS);
        if (due) tr(h, HSL_TR_TIMEOUT, hsl_state_name(was), 0);
        if (na > 0) take(h, acts, na);
        tr_sync(h);
    }
    return h->state;
}

void hsl_get(const hsl *h, hsl_status *s)
{
    if (!h) { memset(s, 0, sizeof *s); return; }
    *s = h->st;
    s->state = h->state; s->sm_state = (int)h->sm.state; s->retries = h->sm.retries;
    s->carrier_thr_db = lv_thr_db(h); s->carrier_floor_db = h->lv_have ? h->lv_floor : -120.0;
    s->mel_tx_on = h->mtx != 0; s->mel_rx_on = h->mrx != 0;
    s->bcast_backlog = h->bfeed_n;
    s->bcast_chunk = h->qf ? qlf_tx_chunk(h->qf) - BCAST_HDR : 0;
    s->mel_tx_len = mel_len(h->mtx); s->mel_rx_len = mel_len(h->mrx);
    s->mel_tx_n = h->mel_tx_n; s->mel_rx_n = h->mel_rx_n;
    s->reprobe_out = h->prq_on != 0;
    s->reprobe_tx_left = h->hp_rid >= 0 && h->hp_k > h->hp_i ? h->hp_k - h->hp_i : 0;
    s->sense_stats[0] = 0;
    if (h->cs && h->c.cs_symbol) {                  /* carrier_state() */
        char d[160];
        cca_spec_describe(&h->c.sense, d);
        sprintf(s->carrier, "%s: %.180s", h->c.sense_signal ? "signal" : "symbol", d);
    } else sprintf(s->carrier, "level: thr %.1f dBFS floor %.1f dBFS", s->carrier_thr_db, s->carrier_floor_db);
    if (h->cs) cca_stats(h->cs, s->sense_stats);
}

int hsl_frame_info(const hsl *h, int *tx_bytes, int *rx_bytes, double *tx_bps, double *rx_bps)
{
    int tc, rc, ts = 0, rs = 0;
    if (!h || h->st.state != HSL_UP || !h->qf || !fm_sized(h)) return 0;
    tc = qlf_tx_chunk(h->qf); rc = qlf_rx_chunk(h->qf);  /* the tables in use now, after any change */
    if (h->fd || h->fsch) {                              /* the chunk's payload over its airtime */
        long ta = qlf_tx_len_ex(h->qf, tc, 0), ra = qlf_rx_frame_len(h->qf, 0);
        int hd = h->c.mode == HSL_MODE_BCAST ? BCAST_HDR : QLF_HDR;
        if (tx_bytes) *tx_bytes = tc;
        if (rx_bytes) *rx_bytes = rc;
        if (tx_bps) *tx_bps = ta > 0 ? 8.0 * (tc - hd) * h->fs / ta : 0.0;
        if (rx_bps) *rx_bps = ra > 0 ? 8.0 * (rc - hd) * h->fs / ra : 0.0;
        return 1;
    }
    if (h->fm_sym_s <= 0.0) return 0;
    if (fm_chunk(h, &h->qc, h->st.my_tx_bat, h->st.my_tx_len, &ts, 0) < 1) ts = 0;
    if (fm_chunk(h, &h->qc, h->st.peer_tx_bat, h->st.peer_tx_len, &rs, 0) < 1) rs = 0;
    if (tx_bytes) *tx_bytes = tc;
    if (rx_bytes) *rx_bytes = rc;
    if (tx_bps) *tx_bps = ts ? 8.0 * (tc - HDRL(h)) / (ts * h->fm_sym_s) : 0.0;
    if (rx_bps) *rx_bps = rs ? 8.0 * (rc - HDRL(h)) / (rs * h->fm_sym_s) : 0.0;
    return 1;
}
