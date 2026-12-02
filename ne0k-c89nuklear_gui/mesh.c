/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* mesh.c -- the Qt app's ofdm_only mesh node, C89 (see mesh.h). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "mesh.h"
#include "hs_msg.h"
#include "hs_probe.h"

#define MSG_BEACON     11
#define MSG_BO_REQ     8         /* MSG_BLOCKOUT_REQ: [announcer u8][peer u8][duration u16 LE, BO_DUR_SCALE units]    */
#define MSG_BO_END     9         /* MSG_BLOCKOUT_END: [announcer u8]                                                  */
#define BO_DUR_SCALE   0.1
#define BO_DUR_MAX     65535
#define BO_ANNOUNCES   3         /* BLOCKOUT_REQ at most this often while the peer answers none of our probes         */
#define BO_REANNOUNCE_MIN_S 60.0 /* and only while this much of the window is left                                    */
#define BO_GO_WAIT_S   300.0     /* the go-file wait gives up after this                                              */
#define BO_GO_POLL_S   0.2
#define STAGGER_MOD    16
#define KEEP_S         20.0      /* receive ring                                                              */
#define MAX_MSG_S      12.0      /* longest stretch one message decode looks at                               */
#define BURST_END_S    0.8       /* mesh_rx: quiet that closes a burst                                        */
#define MSG_PRE_S      1.5       /* the decode looks this far back (the gate opens late on a slow ramp)       */
#define POST_S         0.3
#define BUSY_S         0.6       /* carrier sense: a loud block this recently                                 */
#define KEEPER_S       2.0
#define AMB_N          400
#define ANSWER_BEACON_S 1.0      /* a new neighbour's beacon is answered this long after, plus 0.25 s per id     */
#define ANSWER_HOLD_S  7.0       /* an initiator starts no handshake this soon after its own beacon ends: the     */
                                 /* peer's answer has begun by then (1 s + 15 * 0.25 s + ~2 s decode)            */
#define PI             3.14159265358979323846
#define RETRY_S        4.0       /* a peer whose link failed gets no new one before this, so the next peer has a turn */
#define BC_HDR         5         /* broadcast plane frame: [origin][dst][seq][flags][via]                         */
#define BC_ACK         1         /* flags bit 0: an ACK; bits 4-6: hops left                                      */
#define BC_OQ          16        /* frames waiting for the air: our own, relays, ACKs                             */
#define BC_SEEN        128       /* frames already heard, by origin, seq and ACK bit                              */
#define BC_SEEN_S      600.0     /* a seen entry is forgotten after this, before the 8-bit seq comes round        */
#define BC_SLACK_S     3.0       /* the receiver's decode lag on top of the airtimes in the ACK wait              */
#define MSG_GO         3
#define MSG_ANNOUNCE   7         /* the announce round: [id u8][heard mask u16 LE][flags u8]                     */
#define MSG_BAT_TABLES 10        /* the broadcast BAT round: [kind][from][flags][n] + n x ([src:4|dst:4][len][RLE]) */
#define AN_FLAG_CATCHUP   1
#define AN_FLAG_PASS      2      /* my turn is done, nothing to train: advances everyone's turn like a GO          */
#define AN_FLAG_HANDSHAKE 4      /* broadcast BAT: a pairwise handshake of mine follows                            */
#define AN_TAB_REPORT  0
#define AN_TAB_CONFIRM 1
#define AN_TAB_COMPLETE 1
#define AN_TAB_MAX     240       /* a message body: HSM_MAX_MSG less its 5-byte header                            */
#define AN_QUIET_S     0.8       /* _clear: the air quiet this long                                               */
#define AN_GUARD_S     1.0
#define AN_LISTEN_S    1.5
#define AN_NEED_S      12.0      /* a send waits for its data turn with this much of it left                     */
#define AN_DATA_TURN_S 24.0
#define AN_BACKOFF_CAP 8
enum { AN_OFF, AN_LISTEN, AN_ROUND, AN_CATCHUP, AN_BCAST, AN_BAT, AN_DATA, AN_IDLE };
enum { AN_SEQ_NONE, AN_SEQ_PROBE, AN_SEQ_REPORT };
enum { AN_BRES_COMPLETE, AN_BRES_INCOMPLETE, AN_BRES_MISSED };
enum { OQ_OWN = 1, OQ_RELAY, OQ_ACK, OQ_BEACON };

typedef struct {                 /* a frame waiting for the air                                                   */
    int     kind, bl;
    unsigned long key;
    unsigned char b[BC_HDR + MSH_FRAME_DATA];
    double  not_before, bo_left; /* earliest start, then seconds of quiet channel still owed                      */
} oqe;

typedef struct {                 /* one peer's OFDM link                                                          */
    struct msh *m;
    hsl    *lk;                  /* 0: the slot is free                                                           */
    hsl_io  io;                  /* the node in front of the link's deliver / sent, u = this slot                 */
    int     peer, initiator;
    double  last_act;            /* last open, delivery or send end: the idle clock                               */
} mlk;

struct msh {
    msh_cfg c;
    hsl_io  io;                  /* the caller's                                                              */
    int   (*id_frame)(void *u, char *call, int take);   /* *_set_ident_frame: every link it opens takes them  */
    void  (*id_heard)(void *u, const char *call);
    void   *id_u;
    int   (*gate)(void *u, double dur, double *wait, char *why, int cap);   /* msh_set_gate: every link and plane frame */
    void   *gate_u;
    void  (*heard)(void *u, const unsigned char *frame, int bl);   /* msh_set_heard: a broadcast-plane frame not for us */
    void   *heard_u;
    int     fs;
    mlk     L[MSH_MAX_LINKS];    /* one OFDM link per peer                                                    */
    int     links_made;
    int     pend_dst;            /* where the queued send goes                                                */
    int     send_peer;           /* the peer whose link carries the send in flight, 0 none                    */
    double  next_try[16];        /* per peer id: no new link before this                                      */
    unsigned air_said;           /* per peer id bit: the airtime wait is logged once per wait                 */
    hsm    *ms;                  /* beacon codec on the OFDM page's band                                      */
    double  probe_ratio;
    float  *ring;
    long    keep, n;             /* ring size, samples fed                                                    */
    double *lin;
    long    lin_cap;
    int     win;                 /* 50 ms                                                                     */
    double  acc;
    int     acc_n, acc_muted;
    double  amb[AMB_N];
    int     amb_n, amb_i;
    long    last_loud;           /* sample index after the newest loud block, -1 never                        */
    long    burst_a, burst_b;    /* the open burst, -1 none                                                   */
    long    due_a, due_b;        /* a closed burst waiting for msh_poll                                       */
    hsm_gf  gf;                  /* ofdm.power_save off: the preamble starts found, the light tier            */
    double  thr_db, margin_db;
    double  t0, next_beacon, next_keep, now;
    unsigned long rs;
    int     started;
    int     n_nb, nb_id[MSH_MAX_NB];
    double  nb_t[MSH_MAX_NB];
    int     beacons_tx, beacons_rx, bursts, msgs, tx_count, rx_count;
    int     beacon_owed;         /* a new neighbour was heard, our answering beacon is not out yet             */
    double  beacon_end;          /* when our last beacon leaves the radio                                      */
    unsigned char *pend;
    int     pend_n;
    double  pend_t;
    int     sending;
    long    rx_from[256];        /* payload bytes delivered, per peer                                          */
    /* mesh_mac.Blockout */
    double  bo_until;            /* deadline, participant or muted; < 0 none                                    */
    int     bo_part, bo_peer;
    /* the settings-driven trial, MainWindow._schedule_blockout */
    int     bo_ph;               /* BO_* below                                                                  */
    double  bo_t0, bo_deadline, bo_next_go;
    int     bo_attempt, bo_rx0, bo_res, bo_own_send, bo_tx0;
    double  bo_t_ack;
    long    bo_b0;
    char    bo_fail[64];
    int     bo_end_owed;
    int     bo_req_tx, bo_end_tx, bo_req_rx, bo_end_rx;
    /* the broadcast plane */
    oqe     oq[BC_OQ];
    unsigned long seen_k[BC_SEEN];
    double  seen_t[BC_SEEN];
    int     seen_i, own_seq;
    int     bc_off, bc_len, bc_try, bc_cw, bc_dst, bc_queued;   /* the send in flight: piece, tries, window, where to */
    int     bc_orig;                                            /* its origin: us, or the node a bridge carries it for */
    double  bc_wait;             /* the ACK for the piece is due by this, 0 not waiting                           */
    double  bc_last;             /* the previous poll, for the backoff countdown                                  */
    double  bc_last_tx;          /* when our last frame went out, -1e9 none                                       */
    double  tail_until;          /* the broadcast plane's backoff stays frozen until our frame's tail is over     */
    int     bc_tx, bc_rx, bc_relayed, bc_acks_tx, bc_acks_rx, bc_retries, bc_dups, bc_cancelled;
    /* the announce round, ofdm_announce.AnnounceRound */
    int     an_ph, an_st;        /* phase AN_*, the step inside it                                                 */
    unsigned an_known;           /* ids heard of, a bit each                                                       */
    double  an_heard_end[16];    /* when each id's last announce ended, 0 never                                    */
    unsigned an_mask[16];        /* the mask each id announced                                                     */
    double  an_own_start, an_slot, an_t0, an_tx_until, an_r_last, an_cycle_t0, an_last_go, an_hs_hold;
    int     an_missed, an_unconf, an_skip, an_announced, an_go, an_base, an_tx_count, an_rx_count;
    int     an_first, an_c_flag, an_c_skip;
    double  an_c_t0, an_c_end, an_c_at;
    int     an_np, an_pa[120], an_pb[120], an_idx, an_turn_open, an_hs_flagged, an_solo, an_turn_was_up;
    double  an_turn_t, an_rearm;
    int     an_data_next, an_data_who;
    double  an_data_end, an_data_since;
    double  an_msg_end;          /* when the message decode_span found last left the air                          */
    double  pend_win;            /* the announce round: when the send's data turn opened, 0 not yet             */
    /* the broadcast BAT round */
    hsp    *an_hsp;
    int     an_min_syms;
    unsigned char *an_tab[16][16];
    int     an_tab_n[16][16];
    int     an_seq_kind, an_seq_ids[16], an_seq_n, an_seq_pos, an_tk, an_conf, an_conf_complete, an_bres;
    double  an_seq_slot, an_seq_last, an_slot_p, an_slot_r, an_b_t0, an_b_deadline;
};

enum { BO_IDLE, BO_A_WAIT, BO_A_REQ, BO_A_REQ_AIR, BO_A_SEND, BO_A_AWAIT, BO_R_WAIT, BO_R_RECV, BO_R_ACK, BO_R_SEND, BO_DONE };
static const char *bo_phase_name[] = { "off", "waiting to announce", "announcing", "announcing", "sending",
                                       "waiting for the reply", "waiting to be named", "receiving", "acknowledging",
                                       "replying", "done" };
#define BO_ACK_WAIT_S 15.0       /* the replier's ACK of the announcer's payload: out of the radio before the link goes */

static void lg(msh *m, const char *s) { if (m->io.log) m->io.log(m->io.u, s); }

/* the announce round, below msh_poll's other helpers */
static void an_on_msg(msh *m, int mt, const unsigned char *body, int bl, double end_t);
static int an_rsp_may(const msh *m, int peer);
static int an_init_may(const msh *m);
static int an_data_ok(const msh *m);
static void an_step(msh *m, double now);
static void an_start(msh *m, double now);
static void an_probe_burst(msh *m, long a, long b);
static void an_turn_note(msh *m);

static double urand(msh *m)                       /* uniform [0, 1): a 32-bit LCG, enough for jitter         */
{
    m->rs = (m->rs * 1664525UL + 1013904223UL) & 0xFFFFFFFFUL;
    return (double)(m->rs >> 8) / 16777216.0;
}

void msh_defaults(msh_cfg *c)
{
    memset(c, 0, sizeof *c);
    hsl_defaults(&c->link);
    c->node_id = 1; c->role = -1;
    c->beacon = 1; c->auto_link = 1;
    c->beacon_min_s = 20.0; c->beacon_max_s = 300.0; c->first_beacon_s = 20.0;
    c->hs_window_s = 150.0; c->hs_slots = 4; c->hs_guard_s = 45.0; c->hs_init_offset_s = 6.0;
    c->plane = MSH_PLANE_LINKS; c->hop_limit = 3; c->retries = 3;
    c->cw_slots = 8; c->cw_max_slots = 16; c->slot_s = 2.5; c->ack_stagger_s = 0.5; c->id_slot_s = 0.1;
    c->tx_tail_s = 2.0; c->settle_s = BUSY_S; c->link_idle_s = 90.0;
    c->announce_round = 0; c->announce_bat_mode = MSH_BAT_PAIRWISE; c->announce_bat_turn_s = 60.0; c->announce_cycle_s = 180.0;
}

/* link io: the node sits in front of deliver / sent; u is the link's slot */
static int  l_play(void *u, const float *x, long n, int id) { msh *m = ((mlk *)u)->m; return m->io.play(m->io.u, x, n, id); }
static int  l_busy(void *u) { msh *m = ((mlk *)u)->m; return m->io.tx_busy(m->io.u); }
static void l_log(void *u, const char *s)
{
    mlk *l = (mlk *)u;
    char o[300];
    sprintf(o, "ofdm[%d] %.280s", l->peer, s);
    lg(l->m, o);
}
static void l_deliver(void *u, const unsigned char *d, int n, int seq, double evm)
{
    mlk *l = (mlk *)u;
    msh *m = l->m;
    char o[80];
    m->rx_count++;
    l->last_act = m->now;
    m->rx_from[l->peer & 255] += n;
    sprintf(o, "ofdm rx %dB from %d", n, l->peer);
    lg(m, o);
    if (m->io.deliver) m->io.deliver(m->io.u, d, n, seq, evm);
}
static void l_sent(void *u, int ok)
{
    mlk *l = (mlk *)u;
    msh *m = l->m;
    if (l->peer != m->send_peer) return;
    l->last_act = m->now;
    m->sending = 0; m->send_peer = 0;
    if (ok) m->tx_count++;
    if (m->bo_own_send) { m->bo_own_send = 0; m->bo_res = ok != 0; if (!ok) strcpy(m->bo_fail, "not acknowledged"); return; }
    if (m->io.sent) m->io.sent(m->io.u, ok);
}
static int  l_stream(void *u, const float *x, long n) { msh *m = ((mlk *)u)->m; return m->io.stream ? m->io.stream(m->io.u, x, n) : -1; }
static long l_pending(void *u) { msh *m = ((mlk *)u)->m; return m->io.tx_pending ? m->io.tx_pending(m->io.u) : 0; }

msh *msh_new(const msh_cfg *c, const hsl_io *io, char *err, int errlen)
{
    msh *m = (msh *)calloc(1, sizeof *m);
    hsm_cfg mc;
    hsp *pr;
    char e[200];
    e[0] = 0;
    if (!m) { strcpy(e, "out of memory"); goto fail; }
    m->c = *c; m->io = *io; m->fs = c->link.probe.fs;
    if (m->c.settle_s <= 0.0) m->c.settle_s = BUSY_S;
    if (m->c.plane == MSH_PLANE_BCAST) m->c.announce_round = 0;      /* the broadcast plane makes no links to train */
    {
        int i;
        for (i = 0; i < MSH_MAX_LINKS; i++) {
            mlk *l = &m->L[i];
            l->m = m;
            l->io.play = l_play; l->io.tx_busy = l_busy; l->io.log = l_log; l->io.deliver = l_deliver; l->io.sent = l_sent;
            l->io.stream = l_stream; l->io.tx_pending = l_pending; l->io.u = l;
        }
    }
    hsm_defaults(&mc);                    /* make_msg_audio(fs, MSG_BEACON, 0, body, (freq_lo, freq_hi))                  */
    mc.fs = m->fs; mc.pilot_spacing = c->link.probe.pilot_spacing; mc.cp_ratio = c->link.probe.cp_ratio;
    mc.f_lo = c->link.probe.f_lo; mc.f_hi = c->link.probe.f_hi;
    mc.robust_only = c->link.rl_cap;
    m->lin_cap = (long)(MAX_MSG_S * m->fs) + 16;
    m->ms = hsm_new(&mc, m->lin_cap, e, (int)sizeof e);
    if (!m->ms) goto fail;
    pr = hsp_new(&c->link.probe, (long)((c->link.probe.probe_s + 4.0) * m->fs), e, (int)sizeof e);  /* probe_rms_ratio: messages are levelled against the probe */
    if (!pr) goto fail;
    {
        long np = hsp_tx_len(pr);
        double *pb = (double *)malloc(sizeof(double) * (size_t)np);
        if (!pb) { hsp_free(pr); strcpy(e, "out of memory"); goto fail; }
        hsp_tx_build(pr, pb, np);
        m->probe_ratio = hsm_rms_peak_ratio(pb, np);
        free(pb);
    }
    if (c->announce_round && c->announce_bat_mode == MSH_BAT_BROADCAST) {   /* the broadcast BAT round sends and measures probes */
        m->an_hsp = pr;
        m->an_min_syms = (int)(0.6 * hsp_full_syms(pr));
        if (m->an_min_syms < 12) m->an_min_syms = 12;
    } else hsp_free(pr);
    m->keep = (long)(KEEP_S * m->fs);
    m->ring = (float *)calloc((size_t)m->keep, sizeof(float));
    m->lin = (double *)malloc(sizeof(double) * (size_t)m->lin_cap);
    if (!m->ring || !m->lin) { strcpy(e, "out of memory"); goto fail; }
    m->win = m->fs / 20;
    m->thr_db = c->link.carrier_db; m->margin_db = c->link.carrier_margin_db;
    m->beacon_end = -1e9;
    m->last_loud = -1; m->burst_a = m->burst_b = -1; m->due_a = m->due_b = -1;
    hsm_gf_reset(&m->gf);
    m->rs = c->seed ? c->seed : 0xBEAC04UL ^ (unsigned long)c->node_id;
    m->bo_until = -1.0; m->bo_res = -1;
    m->bc_last_tx = -1e9;
    return m;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    msh_free(m);
    return 0;
}

void msh_free(msh *m)
{
    int i;
    if (!m) return;
    for (i = 0; i < MSH_MAX_LINKS; i++) hsl_free(m->L[i].lk);
    hsm_free(m->ms);
    hsp_free(m->an_hsp);
    { int a, b; for (a = 0; a < 16; a++) for (b = 0; b < 16; b++) free(m->an_tab[a][b]); }
    free(m->ring); free(m->lin); free(m->pend);
    free(m);
}

static mlk *find(const msh *m, int peer)
{
    int i;
    for (i = 0; i < MSH_MAX_LINKS; i++) if (m->L[i].lk && m->L[i].peer == peer) return (mlk *)&m->L[i];
    return 0;
}

static int lstate(const mlk *l)
{
    hsl_status q;
    if (!l || !l->lk) return -1;
    hsl_get(l->lk, &q);
    return q.state;
}

/* the link INFO and the status line follow: the send's, then the pinned destination's, then the first up, then any */
static mlk *prim(const msh *m)
{
    mlk *l = 0;
    int i;
    if (m->send_peer) l = find(m, m->send_peer);
    if (!l && m->pend) l = find(m, m->pend_dst);
    if (!l && m->c.mesh_dst) l = find(m, m->c.mesh_dst);
    for (i = 0; !l && i < MSH_MAX_LINKS; i++) if (lstate(&m->L[i]) == HSL_UP) l = (mlk *)&m->L[i];
    for (i = 0; !l && i < MSH_MAX_LINKS; i++) if (m->L[i].lk) l = (mlk *)&m->L[i];
    return l;
}

void msh_set_ident_frame(msh *m, int (*due)(void *u, char *call, int take), void (*heard)(void *u, const char *call), void *u)
{
    if (m) { m->id_frame = due; m->id_heard = heard; m->id_u = u; }
}

void msh_set_heard(msh *m, void (*heard)(void *u, const unsigned char *frame, int bl), void *u)
{
    if (m) { m->heard = heard; m->heard_u = u; }
}

void msh_set_gate(msh *m, int (*clear)(void *u, double dur, double *wait, char *why, int cap), void *u)
{
    int k;
    if (!m) return;
    m->gate = clear; m->gate_u = u;
    for (k = 0; k < MSH_MAX_LINKS; k++) if (m->L[k].lk) hsl_set_gate(m->L[k].lk, clear, u);
}

/* a frame the node keys itself, broadcast plane or announce probe: 0 go, 1 held for now, -1 refused by the rules */
static int gate_ask(msh *m, double dur)
{
    double wait = 0.0;
    char why[160], s[220];
    if (!m->gate) return 0;
    why[0] = 0;
    if (!m->gate(m->gate_u, dur, &wait, why, (int)sizeof why)) { sprintf(s, "txrules: frame refused: %.150s", why); lg(m, s); return -1; }
    return wait > 0.0 ? 1 : 0;
}

hsl *msh_link(msh *m) { mlk *l = prim(m); return l ? l->lk : 0; }
hsl *msh_link_to(msh *m, int peer) { mlk *l = find(m, peer); return l ? l->lk : 0; }

void msh_start(msh *m, double now)
{
    char s[260];
    m->t0 = now; m->started = 1;
    if (m->c.announce_round) an_start(m, now);
    /* Rechirp: an id-proportional first beacon plus a random listen window */
    m->next_beacon = now + (m->c.node_id % STAGGER_MOD) * 1.0 + urand(m) * m->c.first_beacon_s;
    m->next_keep = now + KEEPER_S;
    sprintf(s, "mesh node %d started (ofdm_only, beacons %s, %s%s)", m->c.node_id,
            m->c.beacon && !m->c.announce_round ? "on" : "off",
            m->c.plane == MSH_PLANE_BCAST ? "broadcast plane" : "links per peer", m->c.announce_round ? ", announce round" : "");
    lg(m, s);
    m->bo_t0 = now;
    if (m->c.blockout_role == MSH_BO_ANNOUNCE) {
        m->bo_ph = BO_A_WAIT;
        m->bo_deadline = now + (m->c.blockout_go_file[0] ? BO_GO_WAIT_S : m->c.blockout_at_s);
        if (m->c.blockout_go_file[0]) sprintf(s, "blockout: announce with %d once %.150s exists", m->c.blockout_peer, m->c.blockout_go_file);
        else sprintf(s, "blockout: announce with %d in %.0fs", m->c.blockout_peer, m->c.blockout_at_s);
        lg(m, s);
    } else if (m->c.blockout_role == MSH_BO_REPLY) {
        m->bo_ph = BO_R_WAIT;
        m->bo_deadline = now + m->c.blockout_duration_s + m->c.blockout_at_s + 60.0;
    }
}

/* mesh_mac.Blockout: muted is true only for a bystander, and a lost END self-expires at the deadline */
static int bo_muted(msh *m, double now)
{
    if (m->bo_part || m->bo_until < 0.0) return 0;
    if (now >= m->bo_until) { m->bo_until = -1.0; return 0; }
    return 1;
}
static int bo_active(msh *m, double now) { return m->bo_part || bo_muted(m, now); }

/* Ambient: the low percentile of recent quiet-ish block levels */
static double amb_rms(const msh *m)
{
    double s[AMB_N], t;
    int i, j, n = m->amb_n;
    if (n < 20) return -1.0;
    for (i = 0; i < n; i++) s[i] = m->amb[i];
    for (i = 1; i < n; i++) { t = s[i]; for (j = i; j > 0 && s[j - 1] > t; j--) s[j] = s[j - 1]; s[j] = t; }
    return s[(int)(0.2 * (n - 1))];
}

static void block_done(msh *m, double rms, int muted)
{
    long end = m->n;                              /* sample index just after this block */
    double thr = pow(10.0, m->thr_db / 20.0), fl;
    if (muted) {                                  /* our own TX: neither loud nor quiet for the floor */
        if (m->burst_a >= 0 && end - m->burst_b > (long)(BURST_END_S * m->fs)) {
            m->due_a = m->burst_a; m->due_b = m->burst_b; m->burst_a = m->burst_b = -1;
        }
        return;
    }
    fl = amb_rms(m);
    if (m->margin_db > 0.0 && fl > 0.0 && fl * pow(10.0, m->margin_db / 20.0) > thr) thr = fl * pow(10.0, m->margin_db / 20.0);
    if (rms > thr) {
        m->last_loud = end;
        if (m->burst_a < 0) m->burst_a = end - m->win;
        m->burst_b = end;
    } else {
        m->amb[m->amb_i] = rms; m->amb_i = (m->amb_i + 1) % AMB_N; if (m->amb_n < AMB_N) m->amb_n++;
        if (m->burst_a >= 0 && end - m->burst_b >= (long)(BURST_END_S * m->fs)) {
            m->due_a = m->burst_a; m->due_b = m->burst_b; m->burst_a = m->burst_b = -1;
        }
    }
}

void msh_feed(msh *m, const float *x, long n, int muted)
{
    long k;
    int i;
    for (i = 0; i < MSH_MAX_LINKS; i++) if (m->L[i].lk) hsl_feed(m->L[i].lk, x, n, muted);
    for (k = 0; k < n; k++) {
        m->ring[m->n % m->keep] = x[k];
        m->n++;
        m->acc += (double)x[k] * x[k];
        if (muted) m->acc_muted = 1;
        if (++m->acc_n == m->win) {
            block_done(m, sqrt(m->acc / m->win), m->acc_muted);
            m->acc = 0.0; m->acc_n = 0; m->acc_muted = 0;
        }
    }
}

static void heard(msh *m, int id, double now)
{
    int i;
    char s[80];
    int fresh = 0;
    for (i = 0; i < m->n_nb; i++) if (m->nb_id[i] == id) break;
    if (i == m->n_nb) {
        if (m->n_nb == MSH_MAX_NB) return;
        m->nb_id[m->n_nb++] = id;
        fresh = 1;
    }
    m->nb_t[i] = now;
    m->beacons_rx++;
    sprintf(s, "heard OFDM beacon from %d", id);
    lg(m, s);
    if (fresh && m->c.beacon && m->c.plane != MSH_PLANE_BCAST) {   /* _answer_beacon, for a handshake: answer once */
        double at = now + ANSWER_BEACON_S + (m->c.node_id % STAGGER_MOD) * 0.25;
        m->beacon_owed = 1;
        if (at < m->next_beacon) m->next_beacon = at;
    }
}

static void bo_on_req(msh *m, int src, int peer_b, double dur, double now);
static void bc_rx(msh *m, const unsigned char *b, int bl, double now);
static int bc_own_open(const msh *m);

/* one message decode over ring samples [a, b): 1 and *end, the sample its air ends at, when a message decoded */
static int decode_span(msh *m, long a, long b, double now, long *end)
{
    unsigned char out[HSM_MAX_MSG + 8];
    hsm_rx_info inf;
    long i;
    int len;
    if (b > m->n) b = m->n;
    if (a < m->n - m->keep) a = m->n - m->keep;
    if (a < 0) a = 0;
    if (b - a > m->lin_cap) a = b - m->lin_cap;
    if (b - a < m->win) return 0;
    for (i = a; i < b; i++) m->lin[i - a] = m->ring[i % m->keep];
    len = hsm_rx(m->ms, m->lin, b - a, 1, out, (int)sizeof out, &inf);
    if (len <= 0) return 0;
    {
        long e = a + inf.start - hsm_lead_len(m->ms) + hsm_tx_len(m->ms, inf.len, inf.groups);
        if (end) *end = e;
        m->an_msg_end = now - (double)(m->n - e) / m->fs;
    }
    m->msgs++;
    {
        int mt;
        unsigned pf;
        const unsigned char *body;
        int bl;
        if (hsm_unpack(out, len, &mt, &pf, &body, &bl) != 0) return 1;
        if (mt == MSG_GO || mt == MSG_ANNOUNCE || mt == MSG_BAT_TABLES) an_on_msg(m, mt, body, bl, m->an_msg_end);
        else if (mt == MSG_BEACON && bl >= 1 && body[0] != m->c.node_id) heard(m, body[0], now);
        else if (mt == HSM_MSG_MDATA && bl >= BC_HDR && m->c.plane == MSH_PLANE_BCAST) bc_rx(m, body, bl, now);
        else if (mt == MSG_BO_REQ && bl >= 4 && body[0] != m->c.node_id)
            bo_on_req(m, body[0], body[1], (body[2] | (body[3] << 8)) * BO_DUR_SCALE, now);
        else if (mt == MSG_BO_END && bl >= 1 && body[0] != m->c.node_id) {
            int was = bo_active(m, now);
            char s[80];
            m->bo_end_rx++;
            m->bo_until = -1.0; m->bo_part = 0; m->bo_peer = 0;
            if (was) { sprintf(s, "blockout end (from %d): resuming", body[0]); lg(m, s); }
        }
    }
    return 1;
}

/* ofdm.power_save on: the burst the level squelch closed */
static void decode_burst(msh *m, double now)
{
    long a = m->due_a - (long)(MSG_PRE_S * m->fs), b = m->due_b + (long)(POST_S * m->fs);
    m->due_a = m->due_b = -1;
    m->bursts++;
    decode_span(m, a, b, now, 0);
}

static long msg_air(msh *m, int mtype, int bl)
{
    unsigned char body[HSM_MAX_MSG], msg[HSM_MAX_MSG + 8];
    int ml;
    if (bl > HSM_MAX_MSG - 5) bl = HSM_MAX_MSG - 5;
    memset(body, 0, sizeof body);
    ml = hsm_pack(mtype, 0, body, bl, msg, (int)sizeof msg);
    return ml > 0 ? hsm_tx_len(m->ms, ml, hsm_groups_for(m->ms, mtype, 0, 0)) : 0;
}

/* ofdm.power_save off: every preamble the light tier finds, at any level, decoded once a beacon's air has passed,
   then once the longest message's has */
static void gf_listen(msh *m, double now)
{
    long a, b, e, sh = msg_air(m, MSG_BEACON, 1), mx = msg_air(m, MSG_BO_REQ, 4);
    int k, last;
    if (m->c.plane == MSH_PLANE_BCAST) {          /* first try at an ACK's air, the last at the longest frame's */
        long d = msg_air(m, HSM_MSG_MDATA, BC_HDR + MSH_FRAME_DATA), a = msg_air(m, HSM_MSG_MDATA, BC_HDR);
        if (d > mx) mx = d;
        if (a > sh) sh = a;
    }
    if (m->c.announce_round && m->c.announce_bat_mode == MSH_BAT_BROADCAST) {
        long t = msg_air(m, MSG_BAT_TABLES, AN_TAB_MAX);
        if (t > mx) mx = t;
    }
    if (mx < sh) mx = sh;
    hsm_gf_scan(m->ms, &m->gf, m->ring, m->keep, m->n, m->lin, m->lin_cap);
    while (hsm_gf_due(m->ms, &m->gf, m->n, sh, mx, &a, &b, &k, &last)) {
        if (m->gf.tries[k] == 1 || sh >= mx) m->bursts++;      /* a start's first decode */
        if (decode_span(m, a, b, now, &e)) hsm_gf_retire(&m->gf, k, e);
    }
}

/* appconfig.mesh_dst: the first neighbour heard within 3 * beacon_max_s, all OFDM beacons being 0 dB, else the one
   heard last, so a listed neighbour is always a destination; -1 only while the table is empty, node 0 being valid */
int msh_best_neighbor(const msh *m, double now)
{
    int i, last = -1;
    for (i = 0; i < m->n_nb; i++) {
        if (now - m->nb_t[i] < 3.0 * m->c.beacon_max_s) return m->nb_id[i];
        if (last < 0 || m->nb_t[i] > m->nb_t[last]) last = i;
    }
    return last < 0 ? -1 : m->nb_id[last];
}

/* a handshake of ours is past its listening start: we initiated it, or the peer's probe reached our responder */
static int hs_active(const msh *m)
{
    int i;
    for (i = 0; i < MSH_MAX_LINKS; i++) {
        hsl_status q;
        if (!m->L[i].lk) continue;
        hsl_get(m->L[i].lk, &q);
        if (q.state == HSL_RUNNING && (m->L[i].initiator || q.n_probe_rx > 0)) return 1;
    }
    return 0;
}

/* _channel_busy: a burst on the air, our TX draining, or a handshake of ours past its listening start */
static int channel_busy(msh *m)
{
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return 1;
    if (bo_muted(m, m->now)) return 1;           /* someone else's blockout window: TX-silent, still listening */
    if (!m->c.link.ignore_busy && m->last_loud >= 0 && m->n - m->last_loud < (long)(m->c.settle_s * m->fs)) return 1;
    if (!m->c.link.ignore_busy && !m->c.link.power_save && hsm_gf_busy(&m->gf, m->n)) return 1;
    return hs_active(m);
}

/* make_msg_audio + scale_hs_tx + keyup, played with ident 0: 0 played, 1 the TX is not ready, -1 encode failed;
   *air gets the seconds on air, *groups the G it went at */
static int send_msg(msh *m, int mtype, const unsigned char *body, int bl, double *air, int *groups)
{
    unsigned char msg[HSM_MAX_MSG + 8];
    double *d;
    float *x;
    long n, nl = 0, i;
    int ml, G, clamped = 0, rc;
    double pk = 0.0;
    ml = hsm_pack(mtype, 0, body, bl, msg, (int)sizeof msg);
    G = hsm_groups_for(m->ms, mtype, 0, 0);
    n = ml > 0 ? hsm_tx_len(m->ms, ml, G) : -1;
    if (n <= 0) return -1;
    d = (double *)malloc(sizeof(double) * (size_t)n);
    if (!d || hsm_tx_build(m->ms, msg, ml, G, d, n) != n) { free(d); return -1; }
    hsm_scale_tx(d, n, m->c.link.amplitude, m->probe_ratio, 0, &clamped);
    if (m->c.link.keyup_tone && m->c.link.keyup_lead_s > 0.0) nl = (long)(m->c.link.keyup_lead_s * m->fs);
    x = (float *)malloc(sizeof(float) * (size_t)(nl + n));
    if (!x) { free(d); return -1; }
    for (i = 0; i < n; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    for (i = 0; i < nl; i++) x[i] = (float)(pk * sin(2.0 * PI * m->c.link.keyup_hz * i / m->fs));
    for (i = 0; i < n; i++) x[nl + i] = (float)d[i];
    free(d);
    rc = gate_ask(m, (double)(nl + n) / m->fs);
    if (rc == 0) rc = m->io.play(m->io.u, x, nl + n, 0) == 0 ? 0 : 1;
    free(x);
    if (air) *air = (double)(nl + n) / m->fs;
    if (groups) *groups = G;
    return rc;
}

static void send_beacon(msh *m)
{
    unsigned char body[1];
    double air = 0.0;
    int G = 0, rc;
    char s[120];
    m->beacon_owed = 0;                           /* never hold the handshake on a beacon that cannot go out */
    body[0] = (unsigned char)m->c.node_id;
    rc = send_msg(m, MSG_BEACON, body, 1, &air, &G);
    if (rc == 0) {
        m->beacon_end = m->now + air;
        m->beacons_tx++;
        sprintf(s, "tx OFDM beacon (%.1f s, G=%d)", air, G);
        lg(m, s);
    } else lg(m, rc < 0 ? "OFDM beacon tx failed: encode" : "OFDM beacon tx failed: TX not ready");
}

static void drop_link(msh *m, mlk *l)
{
    if (!l || !l->lk) return;
    hsl_free(l->lk); l->lk = 0;
    if (l->peer == m->send_peer) { m->sending = 0; m->send_peer = 0; }
    l->peer = 0; l->initiator = 0;
}

/* a send that will not complete: the host's, or the blockout trial's own */
static void pend_fail(msh *m, const char *why)
{
    free(m->pend); m->pend = 0; m->sending = 0; m->send_peer = 0;
    if (m->bo_own_send) { m->bo_own_send = 0; m->bo_res = 0; sprintf(m->bo_fail, "%.60s", why); return; }
    if (m->io.sent) m->io.sent(m->io.u, 0);
}

/* mesh_mac.Airtime: the a-b link's slot, and how far into it the wall clock is */
static int air_slot(const msh *m, int a, int b)
{
    int lo = a < b ? a : b, hi = a < b ? b : a, n = m->c.hs_slots > 0 ? m->c.hs_slots : 1;
    return (lo * STAGGER_MOD + hi) % n;
}
static double air_cycle(const msh *m) { return m->c.hs_window_s * (m->c.hs_slots > 0 ? m->c.hs_slots : 1); }
static double air_into(const msh *m, int a, int b, double now)
{
    double cy = air_cycle(m), t = now + m->c.wall_off;
    return t - floor(t / cy) * cy - air_slot(m, a, b) * m->c.hs_window_s;
}
/* Airtime.open: the a-b link may use the air */
static int air_open(const msh *m, int a, int b, double now)
{
    double into;
    if (!m->c.airtime_windows) return 1;
    into = air_into(m, a, b, now);
    return into >= 0.0 && into < m->c.hs_window_s;
}
/* Airtime.hs_open: a handshake may start only early in the window, the initiator once the responder listens */
static int air_hs_open(const msh *m, int a, int b, int init, double now)
{
    double into, lim = m->c.hs_window_s - m->c.hs_guard_s;
    if (!m->c.airtime_windows) return 1;
    into = air_into(m, a, b, now);
    if (lim < 1.0) lim = 1.0;
    if (!(into >= 0.0 && into < lim)) return 0;
    return init ? into >= m->c.hs_init_offset_s : 1;
}
/* Airtime.wait_s: seconds until air_hs_open turns true */
static double air_wait(const msh *m, int a, int b, int init, double now)
{
    double cy = air_cycle(m), st, t;
    if (air_hs_open(m, a, b, init, now)) return 0.0;
    st = air_slot(m, a, b) * m->c.hs_window_s + (init ? m->c.hs_init_offset_s : 0.0);
    t = st - (now + m->c.wall_off);
    return t - floor(t / cy) * cy;
}
static int rx_gate(void *u)
{
    mlk *l = (mlk *)u;
    if (l->m->c.airtime_windows && !air_open(l->m, l->m->c.node_id, l->peer, l->m->now)) return 0;
    return !l->m->c.announce_round || an_rsp_may(l->m, l->peer);     /* the announce round: our pair's turn only */
}

/* MeshNode._new_link for one peer: the arq link, sender both; init 1 = the requester, the initiator.  A link already kept
   for the peer is replaced. */
static mlk *open_link(msh *m, int peer, int init, double now, const char *why)
{
    char s[200], err[200];
    hsl_cfg lc;
    mlk *l = find(m, peer);
    int i;
    if (l) drop_link(m, l);
    for (i = 0; !l && i < MSH_MAX_LINKS; i++) if (!m->L[i].lk) l = &m->L[i];
    if (!l) { sprintf(s, "%s link to %d: no free link slot, %d links kept", why, peer, MSH_MAX_LINKS); lg(m, s); return 0; }
    lc = m->c.link;
    lc.initiator = init; lc.mode = HSL_MODE_ARQ; lc.sender = 2;
    lc.node_id = m->c.node_id; lc.peer_id = peer;
    if (lc.ack_wait_s < MSH_ACK_WAIT_S) lc.ack_wait_s = MSH_ACK_WAIT_S;
    l->peer = peer; l->initiator = init; l->last_act = now;
    l->lk = hsl_new(&lc, &l->io, err, (int)sizeof err);
    if (!l->lk) { sprintf(s, "%s link to %d: %.120s", why, peer, err); lg(m, s); l->peer = 0; return 0; }
    if (!init && (m->c.airtime_windows || m->c.announce_round)) hsl_set_rx_gate(l->lk, rx_gate, l);
    if (m->id_frame) hsl_set_ident_frame(l->lk, m->id_frame, m->id_heard, m->id_u);
    if (m->gate) hsl_set_gate(l->lk, m->gate, m->gate_u);
    m->links_made++;
    sprintf(s, "%s link to %d: %s", why, peer, init ? "initiator, handshaking" : "responder, listening");
    lg(m, s);
    hsl_start(l->lk, now);
    return l;
}

/* _send_ofdm for the blockout trial: our payload on a link we initiate to peer; its end lands in bo_res */
static void bo_send_payload(msh *m, double now)
{
    int n = (int)strlen(m->c.blockout_payload);
    m->bo_res = -1; m->bo_fail[0] = 0;
    if (n <= 0) { m->bo_res = 1; return; }
    if (n > HSL_MAX_SEND) n = HSL_MAX_SEND;
    if (m->pend) pend_fail(m, "replaced by the blockout send");
    if (!open_link(m, m->c.blockout_peer, 1, now, "blockout")) { m->bo_res = 0; strcpy(m->bo_fail, "link"); return; }
    m->pend = (unsigned char *)malloc((size_t)n);
    m->pend_dst = m->c.blockout_peer;
    if (!m->pend) { m->bo_res = 0; strcpy(m->bo_fail, "out of memory"); return; }
    memcpy(m->pend, m->c.blockout_payload, (size_t)n); m->pend_n = n; m->pend_t = now;
    m->bo_own_send = 1;
}

/* _announce_blockout: Blockout.request, then BLOCKOUT_REQ naming peer and what is left of the window */
static int bo_announce(msh *m, double left, double now)
{
    unsigned char body[4];
    long ds = (long)floor(left / BO_DUR_SCALE + 0.5);
    char s[160];
    int rc;
    if (ds < 0) ds = 0;
    if (ds > BO_DUR_MAX) ds = BO_DUR_MAX;
    body[0] = (unsigned char)m->c.node_id; body[1] = (unsigned char)m->c.blockout_peer;
    body[2] = (unsigned char)(ds & 255); body[3] = (unsigned char)(ds >> 8);
    rc = send_msg(m, MSG_BO_REQ, body, 4, 0, 0);
    if (rc != 0) return rc;
    m->bo_part = 1; m->bo_peer = m->c.blockout_peer; m->bo_until = now + left;
    m->bo_req_tx++;
    sprintf(s, "blockout window with %d: %.0fs%s", m->c.blockout_peer, left,
            m->bo_attempt ? " (again: no answer to our probes)" : "");
    lg(m, s);
    return 0;
}

/* end_blockout: BLOCKOUT_END, then our own state cleared; owed while the TX is not ready */
static void bo_end(msh *m)
{
    unsigned char body[1];
    int rc;
    body[0] = (unsigned char)m->c.node_id;
    rc = send_msg(m, MSG_BO_END, body, 1, 0, 0);
    if (rc == 1) { m->bo_end_owed = 1; return; }
    m->bo_end_owed = 0;
    if (rc < 0) { lg(m, "blockout end tx failed: encode"); return; }
    m->bo_end_tx++;
    lg(m, "blockout end sent");
    m->bo_until = -1.0; m->bo_part = 0; m->bo_peer = 0;
}

/* _apply_blockout_req: join as participant when named, else mute for the window */
static void bo_on_req(msh *m, int src, int peer_b, double dur, double now)
{
    char s[120];
    m->bo_req_rx++;
    if (m->c.node_id == src || m->c.node_id == peer_b) {
        m->bo_part = 1;
        m->bo_peer = src == m->c.node_id ? peer_b : src;
        m->bo_until = now + dur;
        sprintf(s, "blockout with %d: window %.0fs", m->bo_peer, dur);
        lg(m, s);
        if (!(find(m, src) && lstate(find(m, src)) != HSL_FAILED)) open_link(m, src, 0, now, "blockout");   /* _ensure_rx_link */
    } else {
        m->bo_until = now + dur;
        sprintf(s, "overheard blockout %d<->%d: muting %.0fs", src, peer_b, dur);
        lg(m, s);
    }
}

static int go_file_there(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    fclose(f);
    return 1;
}

/* the settings-driven trial: send_blockout(announce_end False) + _await_reply, or wait_and_reply */
static void bo_step(msh *m, double now)
{
    int peer = m->c.blockout_peer, n = (int)strlen(m->c.blockout_payload);
    mlk *bl = find(m, peer);
    int st = lstate(bl);
    char s[260];
    if (m->bo_end_owed) { bo_end(m); return; }
    if (bl && st == HSL_FAILED && m->bo_ph != BO_A_AWAIT) {
        hsl_status q;
        hsl_get(bl->lk, &q);
        if (m->pend || m->sending) pend_fail(m, q.fail_reason);
    }
    switch (m->bo_ph) {
    case BO_A_WAIT:
        if (m->c.blockout_go_file[0]) {
            if (now < m->bo_next_go) break;
            m->bo_next_go = now + BO_GO_POLL_S;
            if (!go_file_there(m->c.blockout_go_file)) {
                if (now > m->bo_deadline) {
                    sprintf(s, "mesh: blockout go-file %.150s never appeared -- giving up", m->c.blockout_go_file);
                    lg(m, s); m->bo_ph = BO_DONE;
                }
                break;
            }
        } else if (now < m->bo_deadline) break;
        m->bo_t0 = now; m->bo_attempt = 0; m->bo_rx0 = m->rx_count;
        m->bo_ph = BO_A_REQ;
        /* fall through */
    case BO_A_REQ:
        if (m->io.tx_busy && m->io.tx_busy(m->io.u)) break;
        {
            double left = m->c.blockout_duration_s - (now - m->bo_t0);
            int rc = bo_announce(m, left, now);
            if (rc < 0) { lg(m, "blockout: BLOCKOUT_REQ encode failed"); m->bo_ph = BO_DONE; break; }
            if (rc == 0) m->bo_ph = BO_A_REQ_AIR;
        }
        break;
    case BO_A_REQ_AIR:                            /* pipe.wait_tx: the REQ off the air before the handshake */
        if (m->io.tx_busy && m->io.tx_busy(m->io.u)) break;
        bo_send_payload(m, now);
        m->bo_ph = BO_A_SEND;
        break;
    case BO_A_SEND:
        if (m->bo_res < 0) break;
        if (m->bo_res == 1 || strcmp(m->bo_fail, "timeout_i_wait_probe") != 0 || m->bo_attempt + 1 >= BO_ANNOUNCES
            || m->c.blockout_duration_s - (now - m->bo_t0) < BO_REANNOUNCE_MIN_S) {
            if (m->bo_res != 1) { sprintf(s, "blockout send to %d failed: %.60s", peer, m->bo_fail); lg(m, s); }
            drop_link(m, bl);                     /* release_link: free the channel for the peer's reply */
            open_link(m, peer, 0, now, "blockout");   /* two-way: the reply is a fresh handshake, peer initiating */
            m->bo_ph = BO_A_AWAIT;
        } else {
            m->bo_attempt++;
            m->bo_ph = BO_A_REQ;
        }
        break;
    case BO_A_AWAIT:
        if (!bo_active(m, now) || m->rx_count > m->bo_rx0) { m->bo_ph = BO_DONE; break; }
        if (!bl || st == HSL_FAILED) {
            if (bo_active(m, now) && m->rx_count == m->bo_rx0) {
                sprintf(s, "blockout: no reply from %d -- ending the window", peer);
                lg(m, s);
                bo_end(m);
            }
            m->bo_ph = BO_DONE;
        }
        break;
    case BO_R_WAIT:
        if (!m->bo_part) {
            if (now > m->bo_deadline) { lg(m, "mesh: blockout reply gave up -- never saw the announce"); m->bo_ph = BO_DONE; }
            break;
        }
        m->bo_rx0 = m->rx_count; m->bo_b0 = m->rx_from[peer & 255];
        m->bo_ph = BO_R_RECV;
        /* fall through */
    case BO_R_RECV:                               /* the announcer's whole payload on our listener first */
        if (now < m->bo_deadline && !(m->rx_count > m->bo_rx0 && m->rx_from[peer & 255] - m->bo_b0 >= n)) break;
        m->bo_tx0 = -1;
        if (bl) { hsl_status q; hsl_get(bl->lk, &q); m->bo_tx0 = q.tx_frames; }
        m->bo_t_ack = now + BO_ACK_WAIT_S;
        m->bo_ph = BO_R_ACK;
        /* fall through */
    case BO_R_ACK:                                /* our link ACKs that payload; the ACK leaves the radio before release_link */
        if (bl && m->bo_tx0 >= 0 && st != HSL_FAILED && now < m->bo_t_ack) {
            hsl_status q;
            hsl_get(bl->lk, &q);
            if (q.tx_frames <= m->bo_tx0 || (m->io.tx_busy && m->io.tx_busy(m->io.u))) break;
        }
        drop_link(m, bl);
        bo_send_payload(m, now);
        m->bo_ph = BO_R_SEND;
        break;
    case BO_R_SEND:
        if (m->bo_res < 0) break;
        if (m->bo_res != 1) { sprintf(s, "blockout reply to %d failed: %.60s", peer, m->bo_fail); lg(m, s); }
        drop_link(m, find(m, peer));
        if (m->io.tx_busy && m->io.tx_busy(m->io.u)) { m->bo_end_owed = 1; m->bo_ph = BO_DONE; break; }
        bo_end(m);
        m->bo_ph = BO_DONE;
        break;
    default:
        break;
    }
}

/* where a send goes, appconfig.mesh_dst: the caller's choice, else the pinned peer, else the best neighbour, else the
   peer of a link already kept, else serial.rx_host; -1 none */
int msh_dst(const msh *m, int want, double now)
{
    int d = want >= 0 ? want : m->c.mesh_dst ? m->c.mesh_dst : m->c.plane == MSH_PLANE_BCAST ? MSH_TO_ALL : msh_best_neighbor(m, now), i;
    for (i = 0; d < 0 && i < MSH_MAX_LINKS; i++) if (m->L[i].lk) d = m->L[i].peer;
    if (d < 0 && m->c.rx_host) d = m->c.rx_host;
    return d;
}

static int is_init(const msh *m, int peer) { return m->c.role < 0 ? m->c.node_id < peer : m->c.role; }

/* every 2 s: one link per peer, kept trained.  The peers are the queued send's destination, the pinned one, and with
   auto_link every neighbour heard within 3 * beacon_max_s; serial.rx_host when none is known.  The lower id initiates.
   Handshake messages name no node, so a node takes part in one handshake at a time: no new link while a handshake of
   ours is past its listening start.  With airtime windows every responder hears only its own pair's window, so a
   responder is kept for every peer that initiates to us; without them one responder listens at a time, for the
   lowest-id peer that initiates to us, and it gives way when we have a handshake of our own to start. */
static void keeper(msh *m, double now)
{
    int cand[MSH_MAX_NB + 3], nc = 0, i, k, me = m->c.node_id;
    mlk *idle_rsp = 0;
    int running = 0;
    char s[200];
    if (m->c.blockout_role != MSH_BO_OFF || m->bo_part) return;       /* the blockout trial sequences its own links */
    if (m->c.plane == MSH_PLANE_BCAST) return;                        /* the broadcast plane makes no links */
    for (i = 0; i < MSH_MAX_LINKS; i++) {
        mlk *l = &m->L[i];
        hsl_status q;
        if (!l->lk) continue;
        hsl_get(l->lk, &q);
        if (q.state == HSL_FAILED) {
            sprintf(s, "closing idle/failed link to %d (%.60s)", l->peer, q.fail_reason);
            lg(m, s);
            if (m->sending && m->send_peer == l->peer && !m->bo_own_send && m->io.sent) m->io.sent(m->io.u, 0);
            m->next_try[l->peer & 15] = now + RETRY_S;
            drop_link(m, l);
        } else if (q.state == HSL_UP && !m->c.auto_link && m->c.link_idle_s > 0.0 && l->peer != m->send_peer
                   && !(m->pend && m->pend_dst == l->peer) && now - l->last_act > m->c.link_idle_s) {
            sprintf(s, "closing idle/failed link to %d (quiet %.0fs)", l->peer, now - l->last_act);   /* _reap */
            lg(m, s);
            drop_link(m, l);
        } else if (q.state == HSL_RUNNING) {
            running++;
            if (!l->initiator && q.n_probe_rx == 0) idle_rsp = l;
        }
    }
    if (m->c.announce_round) {                   /* the round's BAT turns train the links; a send in its data turn may */
        if (m->pend && m->pend_win > 0.0 && an_init_may(m) && !find(m, m->pend_dst) && !hs_active(m)
            && m->pend_dst > 0 && m->pend_dst <= 14 && now >= m->next_try[m->pend_dst & 15])
            open_link(m, m->pend_dst, is_init(m, m->pend_dst), now, "send");
        return;
    }
    if (m->pend) cand[nc++] = m->pend_dst;
    if (m->c.auto_link) {
        if (m->c.mesh_dst) cand[nc++] = m->c.mesh_dst;
        for (i = 0; i < m->n_nb; i++) if (now - m->nb_t[i] < 3.0 * m->c.beacon_max_s) {
            int j = nc++;                         /* by id: every node walks its pairs in the same order */
            while (j > 0 && cand[j - 1] > m->nb_id[i] && cand[j - 1] != m->pend_dst && cand[j - 1] != m->c.mesh_dst) { cand[j] = cand[j - 1]; j--; }
            cand[j] = m->nb_id[i];
        }
        if (!m->c.mesh_dst && m->n_nb && nc == (m->pend ? 1 : 0)) cand[nc++] = msh_best_neighbor(m, now);
        if (nc == 0 && m->c.rx_host) cand[nc++] = m->c.rx_host;       /* _listen_rx_host: wait for the ring peer */
    }
    if (hs_active(m)) return;                     /* one handshake at a time */
    for (k = 0; k < nc; k++) {
        int p = cand[k], init, j, dup = 0;
        for (j = 0; j < k; j++) if (cand[j] == p) dup = 1;
        if (dup || p <= 0 || p == me || p > 14 || find(m, p) || now < m->next_try[p & 15]) continue;
        init = p == m->c.rx_host && !m->n_nb ? 0 : is_init(m, p);
        if (init) {
            if (m->beacon_owed || now < m->beacon_end + ANSWER_HOLD_S)
                return;                           /* _hs_hold: the peer may not have heard us, or is answering our beacon */
            if (!air_hs_open(m, me, p, 1, now)) { /* _hs_gate: inside the link's airtime window */
                if (!(m->air_said & (1u << (p & 15)))) {
                    sprintf(s, "airtime: handshake with %d waits %.0fs for its window (slot %d)", p,
                            air_wait(m, me, p, 1, now), air_slot(m, me, p));
                    lg(m, s);
                    m->air_said |= 1u << (p & 15);
                }
                continue;
            }
            m->air_said &= ~(1u << (p & 15));
            if (channel_busy(m)) return;          /* _hs_gate: the initiator starts on a quiet channel */
            if (idle_rsp && !m->c.airtime_windows) {
                sprintf(s, "responder for %d gives way to our handshake with %d", idle_rsp->peer, p);
                lg(m, s);
                drop_link(m, idle_rsp);
            }
            open_link(m, p, 1, now, "auto");
            return;
        }
        if (running && !m->c.airtime_windows) continue;
        if (open_link(m, p, 0, now, "auto")) running++;
    }
}

/* ---- the broadcast plane: addressed frames on RobustLink, no links ---- */
/* a frame's identity: origin, destination, seq and the ACK bit; an ACK's seq is the data's, so its destination tells
   one node's ACKs to different senders apart */
static unsigned long bc_key(int orig, int dst, int seq, int ack)
{
    return ((unsigned long)(orig & 0xFF) << 17) | ((unsigned long)(dst & 0xFF) << 9) | ((unsigned long)(seq & 0xFF) << 1)
           | (unsigned long)(ack & 1);
}

/* 1 when the frame was heard before; else it is remembered */
static int bc_seen(msh *m, unsigned long k, double now)
{
    int i;
    for (i = 0; i < BC_SEEN; i++) if (m->seen_t[i] > 0.0 && m->seen_k[i] == k && now - m->seen_t[i] < BC_SEEN_S) return 1;
    m->seen_k[m->seen_i] = k; m->seen_t[m->seen_i] = now; m->seen_i = (m->seen_i + 1) % BC_SEEN;
    return 0;
}

/* a node heard on the broadcast plane joins the neighbour table quietly: no answering beacon */
static void nb_touch(msh *m, int id, double now)
{
    int i;
    if (id < 0 || id >= MSH_TO_ALL || id == m->c.node_id) return;
    for (i = 0; i < m->n_nb; i++) if (m->nb_id[i] == id) { m->nb_t[i] = now; return; }
    if (m->n_nb < MSH_MAX_NB) { m->nb_id[m->n_nb] = id; m->nb_t[m->n_nb] = now; m->n_nb++; }
}

static int is_nb(const msh *m, int id, double now)
{
    int i;
    for (i = 0; i < m->n_nb; i++) if (m->nb_id[i] == id && now - m->nb_t[i] < 3.0 * m->c.beacon_max_s) return 1;
    return 0;
}

/* quiet time owed before a frame: slot_s for the channel to settle, a random count of slot_s below the window, and the
   per-id phase, so two nodes that draw the same count never key up in the same instant.  The window is at least the
   number of neighbours heard, each a likely contender */
static double bc_backoff(msh *m, int cw)
{
    int w = cw > 0 ? cw : 1;
    if (m->n_nb + 1 > w) w = m->n_nb + 1 < m->c.cw_max_slots ? m->n_nb + 1 : m->c.cw_max_slots;
    if (cw > w) w = cw;
    return m->c.slot_s * (1.0 + (double)(int)(urand(m) * w)) + (m->c.node_id % STAGGER_MOD) * m->c.id_slot_s;
}

static long bc_frame_air(msh *m, int dl) { return msg_air(m, HSM_MSG_MDATA, BC_HDR + dl); }

static double bc_lead_s(const msh *m) { return m->c.link.keyup_tone ? m->c.link.keyup_lead_s : 0.0; }

/* how long after a data frame ends its ACK can still come from a node that heard it directly: the receiver's decode,
   which waits out the longest frame, its stagger, one other frame holding the channel, the ACK on the air */
static double bc_direct_wait(msh *m)
{
    double full = (double)bc_frame_air(m, MSH_FRAME_DATA) / m->fs, ack = (double)bc_frame_air(m, 0) / m->fs;
    return BC_SLACK_S + full + m->c.ack_stagger_s + bc_lead_s(m) + ack + full + bc_lead_s(m);
}

/* the ACK wait for try number tries: a destination not heard directly may be one more hop away with every try, up
   to hop_limit, and each hop adds a relay's hold, backoff and air both ways */
static double bc_ack_wait(msh *m, int dst, int tries, double now)
{
    double full = (double)bc_frame_air(m, MSH_FRAME_DATA) / m->fs, w = bc_direct_wait(m);
    int hops = tries + 1 < m->c.hop_limit ? tries + 1 : m->c.hop_limit;
    if (hops > 0 && !is_nb(m, dst, now))
        w += 2.0 * hops * (bc_direct_wait(m) + full + bc_lead_s(m) + m->c.slot_s * (1 + m->c.cw_slots));
    return w;
}

static oqe *bc_push(msh *m, int kind, const unsigned char *b, int bl, double not_before, double bo)
{
    int i;
    for (i = 0; i < BC_OQ; i++) if (!m->oq[i].kind) {
        oqe *q = &m->oq[i];
        q->kind = kind; q->bl = bl; memcpy(q->b, b, (size_t)bl);
        q->key = bc_key(b[0], b[1], b[2], b[3] & BC_ACK);
        q->not_before = not_before; q->bo_left = bo;
        return q;
    }
    lg(m, "broadcast plane: TX queue full, frame dropped");
    return 0;
}

/* drop the relays of frame k: another node carried it, or its ACK came */
static void bc_cancel(msh *m, unsigned long k)
{
    int i;
    for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind == OQ_RELAY && m->oq[i].key == k) { m->oq[i].kind = 0; m->bc_cancelled++; }
}

static void bc_done(msh *m, int ok, const char *why)
{
    char s[160];
    int i;
    for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind == OQ_OWN) m->oq[i].kind = 0;
    if (!ok) { sprintf(s, "send to %d failed: %.100s", m->bc_dst, why); lg(m, s); }
    else m->tx_count++;
    free(m->pend); m->pend = 0; m->pend_n = 0; m->sending = 0; m->bc_wait = 0.0; m->bc_queued = 0;
    if (m->io.sent) m->io.sent(m->io.u, ok);
}

/* the next piece of the send onto the TX queue */
static void bc_next(msh *m, double now)
{
    unsigned char b[BC_HDR + MSH_FRAME_DATA];
    int n = m->pend_n - m->bc_off;
    if (n <= 0) { bc_done(m, 1, ""); return; }
    if (n > MSH_FRAME_DATA) n = MSH_FRAME_DATA;
    m->own_seq = (m->own_seq + 1) & 0xFF;
    b[0] = (unsigned char)m->bc_orig; b[1] = (unsigned char)m->bc_dst; b[2] = (unsigned char)m->own_seq;
    b[3] = (unsigned char)((m->c.hop_limit & 7) << 4); b[4] = (unsigned char)m->c.node_id;
    memcpy(b + BC_HDR, m->pend + m->bc_off, (size_t)n);
    m->bc_len = n; m->bc_try = 0; m->bc_cw = m->c.cw_slots;
    bc_seen(m, bc_key(b[0], b[1], b[2], 0), now);       /* our own frame relayed back is a duplicate */
    if (bc_push(m, OQ_OWN, b, BC_HDR + n, now, bc_backoff(m, m->bc_cw))) m->bc_queued = 1;
    else bc_done(m, 0, "TX queue full");
}

static void bc_rx(msh *m, const unsigned char *b, int bl, double now)
{
    int orig = b[0], dst = b[1], seq = b[2], ack = b[3] & BC_ACK, hops = (b[3] >> 4) & 7, via = b[4], me = m->c.node_id, i;
    unsigned long k = bc_key(orig, dst, seq, ack);
    char s[200];
    nb_touch(m, via, now);
    if (orig == via) nb_touch(m, orig, now);
    bc_cancel(m, k);                              /* someone else carried this frame */
    if (ack) bc_cancel(m, bc_key(dst, orig, seq, 0));   /* the data it answers needs no relay now */
    if (orig == me) { m->bc_dups++; return; }
    if (ack && m->pend && m->bc_orig != me && dst == m->bc_orig && orig == m->bc_dst && seq == m->own_seq
        && bc_own_open(m) && !bc_seen(m, k, now)) {      /* the ACK of a frame we carry for a bridge: ours to take */
        for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind == OQ_OWN) m->oq[i].kind = 0;
        m->bc_acks_rx++;
        sprintf(s, "ACK from %d for seq %d, sent for %d", orig, seq, dst); lg(m, s);
        m->bc_wait = 0.0; m->bc_off += m->bc_len;
        bc_next(m, now);
        return;
    }
    if (bc_seen(m, k, now)) {
        m->bc_dups++;
        if (!ack && dst == me && (via == orig || !is_nb(m, orig, now))) {   /* sent again: our ACK was lost */
            unsigned char a[BC_HDR];
            a[0] = (unsigned char)me; a[1] = (unsigned char)orig; a[2] = (unsigned char)seq;
            a[3] = (unsigned char)(BC_ACK | (m->c.hop_limit & 7) << 4); a[4] = (unsigned char)me;
            bc_push(m, OQ_ACK, a, BC_HDR, now + m->c.ack_stagger_s, 0.0);
        }
        return;
    }
    if (dst != me && m->heard) m->heard(m->heard_u, b, bl);   /* a bridge may carry it to another port */
    if (ack) {
        if (dst == me) {
            if (m->pend && orig == m->bc_dst && seq == m->own_seq && bc_own_open(m)) {   /* late is fine before the retry airs */
                for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind == OQ_OWN) m->oq[i].kind = 0;
                m->bc_acks_rx++;
                sprintf(s, "ACK from %d for seq %d%s", orig, seq, via != orig ? " (relayed)" : "");
                lg(m, s);
                m->bc_wait = 0.0; m->bc_off += m->bc_len;
                bc_next(m, now);
            } else {
                sprintf(s, "ACK from %d for seq %d not awaited (waiting %d for seq %d)", orig, seq,
                        m->bc_wait > 0.0 ? m->bc_dst : -1, m->own_seq);
                lg(m, s);
            }
            return;
        }
    } else if (dst == me || dst == MSH_TO_ALL) {
        int n = bl - BC_HDR;
        sprintf(s, "rx %d B from %d to %s, seq %d%s", n, orig, dst == me ? "us" : "all", seq,
                via != orig ? " (relayed)" : "");
        lg(m, s);
        m->rx_count++; m->bc_rx++; m->rx_from[orig & 0xFF] += n;
        if (m->io.bcast) m->io.bcast(m->io.u, orig, seq, b + BC_HDR, n);
        else if (m->io.deliver) m->io.deliver(m->io.u, b + BC_HDR, n, seq, 0.0);
        if (dst == me) {
            unsigned char a[BC_HDR];
            a[0] = (unsigned char)me; a[1] = (unsigned char)orig; a[2] = (unsigned char)seq;
            a[3] = (unsigned char)(BC_ACK | (m->c.hop_limit & 7) << 4); a[4] = (unsigned char)me;
            bc_seen(m, bc_key(me, orig, seq, 1), now);
            bc_push(m, OQ_ACK, a, BC_HDR, now + m->c.ack_stagger_s, 0.0);
            return;
        }
    }
    if (hops > 0 && dst != me) {                  /* the managed flood: once, unless another copy is heard first */
        unsigned char r[BC_HDR + MSH_FRAME_DATA];
        double hold = 0.0;
        memcpy(r, b, (size_t)bl);
        r[3] = (unsigned char)((b[3] & 0x0F) | ((hops - 1) << 4)); r[4] = (unsigned char)me;
        if (!ack && dst != MSH_TO_ALL) hold = bc_direct_wait(m);   /* a unicast: give its ACK time to come first */
        bc_push(m, OQ_RELAY, r, bl, now + hold, bc_backoff(m, m->c.cw_slots));
    }
}

/* the ACK's carrier sense: our TX, a blockout, energy on the air, or a frame decoded whose air is not over; not a
   preamble still waiting for its decode, which holds the channel for the longest frame's air */
static int ack_busy(msh *m)
{
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return 1;
    if (bo_muted(m, m->now)) return 1;
    if (!m->c.link.ignore_busy && m->last_loud >= 0 && m->n - m->last_loud < (long)(m->c.settle_s * m->fs)) return 1;
    return !m->c.link.ignore_busy && m->gf.on_air_until > m->n;
}

/* our send's frame now: the one awaiting its ACK, or its retry still queued */
static int bc_own_open(const msh *m)
{
    int i;
    if (m->bc_wait > 0.0) return 1;
    for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind == OQ_OWN) return 1;
    return 0;
}

static void bc_step(msh *m, double now)
{
    double dt = m->bc_last > 0.0 ? now - m->bc_last : 0.0;
    int busy, i, rc, G = 0;
    oqe *q = 0;
    char s[200];
    m->bc_last = now;
    if (m->pend && !m->bc_queued && m->bc_wait == 0.0) { m->bc_off = 0; bc_next(m, now); }
    if (m->bc_wait > 0.0 && now > m->bc_wait) {   /* no ACK: again, the window doubled, or give up */
        m->bc_wait = 0.0;
        if (m->bc_try >= m->c.retries) {
            sprintf(s, "no ACK from %d after %d tries", m->bc_dst, m->bc_try + 1);
            bc_done(m, 0, s);
        } else {
            unsigned char b[BC_HDR + MSH_FRAME_DATA];
            int n = m->bc_len;
            m->bc_try++; m->bc_retries++;
            m->bc_cw = m->bc_cw * 2 > m->c.cw_max_slots ? m->c.cw_max_slots : m->bc_cw * 2;
            b[0] = (unsigned char)m->bc_orig; b[1] = (unsigned char)m->bc_dst; b[2] = (unsigned char)m->own_seq;
            b[3] = (unsigned char)((m->c.hop_limit & 7) << 4); b[4] = (unsigned char)m->c.node_id;
            memcpy(b + BC_HDR, m->pend + m->bc_off, (size_t)n);
            sprintf(s, "no ACK from %d for seq %d: try %d, window %d slots", m->bc_dst, m->own_seq, m->bc_try + 1, m->bc_cw);
            lg(m, s);
            if (!bc_push(m, OQ_OWN, b, BC_HDR + n, now, bc_backoff(m, m->bc_cw))) bc_done(m, 0, "TX queue full");
        }
    }
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return;
    busy = channel_busy(m) || now < m->tail_until;   /* Csma.tx_done: the listeners count slots from our tail */
    if (now >= m->next_beacon && m->c.beacon) {  /* the beacon takes the backoff like any frame */
        double iv = m->c.beacon_max_s * (1.0 + m->n_nb / 2.0);   /* N nodes beaconing share the channel */
        if (now - m->bc_last_tx >= 0.7 * iv) {    /* a frame of ours in the interval already told the neighbours */
            unsigned char d[BC_HDR];
            memset(d, 0, sizeof d);
            for (i = 0; i < BC_OQ && m->oq[i].kind != OQ_BEACON; i++) ;
            if (i == BC_OQ) bc_push(m, OQ_BEACON, d, BC_HDR, now, bc_backoff(m, m->c.cw_slots));
        }
        m->next_beacon = now + iv * (0.7 + 0.3 * urand(m));
    }
    for (i = 0; i < BC_OQ && !ack_busy(m); i++)   /* ACKs: a quiet channel and their stagger, no backoff */
        if (m->oq[i].kind == OQ_ACK && now >= m->oq[i].not_before) { q = &m->oq[i]; break; }
    if (!q) for (i = 0; i < BC_OQ; i++) {
        oqe *e = &m->oq[i];
        if (!e->kind || e->kind == OQ_ACK || now < e->not_before) continue;
        if (m->bc_wait > 0.0) continue;          /* waiting for our ACK: stay listening, only ACKs go out */
        if (!busy) e->bo_left -= dt;              /* the countdown freezes while the channel is busy */
        if (!busy && e->bo_left <= 0.0 && !q) q = e;
    }
    if (!q) return;
    if (q->kind == OQ_BEACON) {
        q->kind = 0;
        send_beacon(m);
        if (m->beacon_end > now) m->tail_until = m->beacon_end + (m->c.tx_tail_s > m->c.settle_s ? m->c.tx_tail_s : m->c.settle_s);
        return;
    }
    {
        double air = 0.0;
        int kind = q->kind, dl = q->bl - BC_HDR;
        rc = send_msg(m, HSM_MSG_MDATA, q->b, q->bl, &air, &G);
        if (rc > 0) return;                       /* TX not ready: next poll */
        if (rc == 0) {
            m->bc_last_tx = now;
            m->tail_until = now + air + (m->c.tx_tail_s > m->c.settle_s ? m->c.tx_tail_s : m->c.settle_s);
        }
        if (rc == 0) {
            if (kind == OQ_ACK) { m->bc_acks_tx++; sprintf(s, "tx ACK to %d for seq %d (%.1f s)", q->b[1], q->b[2], air); }
            else if (kind == OQ_RELAY) {
                m->bc_relayed++;
                sprintf(s, "relay %s from %d to %d seq %d, %d hops left (%.1f s)", q->b[3] & BC_ACK ? "ACK" : "frame",
                        q->b[0], q->b[1], q->b[2], (q->b[3] >> 4) & 7, air);
            } else {
                char to[8];
                m->bc_tx++;
                if (m->bc_dst == MSH_TO_ALL) strcpy(to, "all"); else sprintf(to, "%d", m->bc_dst);
                sprintf(s, "tx %d B to %s seq %d, try %d (%.1f s, G=%d)", dl, to, q->b[2], m->bc_try + 1, air, G);
            }
            lg(m, s);
        } else lg(m, "broadcast plane: frame encode failed");
        q->kind = 0;
        if (kind == OQ_OWN) {
            if (rc != 0) { bc_done(m, 0, "encode failed"); return; }
            if (m->bc_dst == MSH_TO_ALL) { m->bc_off += m->bc_len; bc_next(m, now); }
            else m->bc_wait = now + air + bc_ack_wait(m, m->bc_dst, m->bc_try, now);
        }
    }
}

/* ---- the announce round: ofdm_announce.AnnounceRound, a step machine run by msh_poll ---- */
/* turns go by pair, lower ids first, as this node keeps one link per peer: in the turn of pair (a, b) the end is_init
   names starts the handshake, or announces a pass when the link is up, and the other end keeps a responder waiting */
static const char *an_phase_name[] = { "off", "listen", "round", "catchup", "bcast", "bat", "data", "idle" };

static double an_t_of(const msh *m, long sample) { return m->now - (double)(m->n - sample) / m->fs; }

static int an_order(const msh *m, int *ids)            /* known ids, ours included, ascending */
{
    int i, n = 0;
    for (i = 0; i < 16; i++) if ((m->an_known | (1u << m->c.node_id)) & (1u << i)) ids[n++] = i;
    return n;
}

static int an_rank(const msh *m, int id)
{
    int ids[16], n = an_order(m, ids), i;
    for (i = 0; i < n; i++) if (ids[i] == id) return i;
    return 0;
}

/* a burst on the air or not yet decoded: it may be a lower id's announce */
static int an_pending(const msh *m)
{
    if (m->burst_a >= 0 || m->due_a >= 0) return 1;
    return !m->c.link.power_save && hsm_gf_busy(&m->gf, m->n);
}

/* _clear: our TX over and the air quiet for 0.8 s */
static int an_clear(msh *m)
{
    if (m->now < m->an_tx_until) return 0;
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return 0;
    if (m->c.link.ignore_busy) return 1;
    return !(m->last_loud >= 0 && m->n - m->last_loud < (long)(AN_QUIET_S * m->fs));
}

static unsigned an_mask_now(const msh *m)
{
    unsigned k = 1u << m->c.node_id;
    int i;
    for (i = 0; i < 16; i++) if (m->an_heard_end[i] > 0.0) k |= 1u << i;
    return k;
}

static long an_ann_air(msh *m) { return msg_air(m, MSG_ANNOUNCE, 4); }

/* _announce: [id u8][heard mask u16 LE][flags u8], keyed like a beacon */
static void an_announce(msh *m, int flags)
{
    unsigned char b[4];
    unsigned k = an_mask_now(m);
    double air = 0.0;
    char s[120];
    b[0] = (unsigned char)m->c.node_id; b[1] = (unsigned char)(k & 0xFF); b[2] = (unsigned char)(k >> 8); b[3] = (unsigned char)flags;
    m->an_own_start = m->now;
    if (send_msg(m, MSG_ANNOUNCE, b, 4, &air, 0) != 0) { lg(m, "announce: tx failed"); m->an_tx_until = m->now + 1.0; return; }
    m->an_tx_until = m->now + air + 0.5;
    m->an_tx_count++;
    sprintf(s, "announce: tx id=%d mask=%#06x flags=%d (%.1fs)", m->c.node_id, k, flags, air);
    lg(m, s);
}

/* _count_go: one BAT turn ends with one GO, seen on the air, as our own link coming up, or sent: counted once */
static int an_count_go(msh *m)
{
    if (m->now - m->an_last_go < 5.0) return 0;
    m->an_last_go = m->now;
    m->an_go++;
    m->an_hs_hold = 0.0;
    return 1;
}

static int an_link_up(const msh *m, int peer) { return lstate(find(m, peer)) == HSL_UP; }

/* _tx_link_needed: a known peer this end initiates to has no up link */
static int an_link_needed(const msh *m)
{
    int ids[16], n = an_order(m, ids), i;
    for (i = 0; i < n; i++) if (ids[i] != m->c.node_id && is_init(m, ids[i]) && !an_link_up(m, ids[i])) return 1;
    return 0;
}

/* _flagged: we missed our turn, or a mask that ended after our own announce began lacks our bit */
static int an_flagged(const msh *m)
{
    int i;
    if (m->an_missed) return 1;
    for (i = 0; i < 16; i++)
        if (m->an_heard_end[i] > m->an_own_start && !(m->an_mask[i] & (1u << m->c.node_id))) return 1;
    return 0;
}

static void an_set(msh *m, int ph)
{
    m->an_ph = ph; m->an_st = 0;
    if (ph == AN_DATA && m->an_data_since == 0.0) m->an_data_since = m->now;
}

/* the BAT pairs in turn order: (a, b), a < b, every pair of known ids */
static int an_pairs(const msh *m, int *pa, int *pb)
{
    int ids[16], n = an_order(m, ids), i, j, k = 0;
    for (i = 0; i < n; i++) for (j = i + 1; j < n; j++) { pa[k] = ids[i]; pb[k] = ids[j]; k++; }
    return k;
}

/* responder_may_listen: only in the turn of our pair with that initiator; free in catch-up, data and idle */
static int an_rsp_may(const msh *m, int peer)
{
    int me = m->c.node_id, a = m->an_pa[m->an_idx < m->an_np ? m->an_idx : 0], b = m->an_pb[m->an_idx < m->an_np ? m->an_idx : 0];
    if (m->an_ph == AN_CATCHUP || m->an_ph == AN_DATA || m->an_ph == AN_IDLE) return 1;
    if (m->an_ph != AN_BAT || m->an_idx >= m->an_np) return 0;
    return (a == me && b == peer) || (b == me && a == peer);
}

/* initiator_may_start: free in data and idle; otherwise only the turn this node runs */
static int an_init_may(const msh *m) { return m->an_ph == AN_DATA || m->an_ph == AN_IDLE; }

/* wait_data_window: our data turn with need_s of it left, and no announced handshake pending its GO */
static int an_data_ok(const msh *m)
{
    return m->an_ph == AN_DATA && m->an_data_who == m->c.node_id && m->an_data_end - m->now >= AN_NEED_S
           && m->now >= m->an_hs_hold;
}

/* a responder kept waiting for peer's probe: a failed one goes, a missing one is opened */
static void an_arm_responder(msh *m, int peer, double now)
{
    mlk *l = find(m, peer);
    int st = lstate(l);
    if (st == HSL_RUNNING || st == HSL_UP) return;
    if (l) drop_link(m, l);
    open_link(m, peer, 0, now, "announce turn");
}

/* ---- the broadcast BAT round: tables and the probe/report sequence ---- */
static void an_tab_put(msh *m, int src, int dst, const unsigned char *b, int n)
{
    if (src < 0 || src > 15 || dst < 0 || dst > 15 || n <= 0 || n > HSW_MAX_BYTES) return;
    if (!m->an_tab[src][dst]) m->an_tab[src][dst] = (unsigned char *)malloc(HSW_MAX_BYTES);
    if (!m->an_tab[src][dst]) return;
    memcpy(m->an_tab[src][dst], b, (size_t)n); m->an_tab_n[src][dst] = n;
}

static void an_tab_clear(msh *m)
{
    int i, j;
    for (i = 0; i < 16; i++) for (j = 0; j < 16; j++) m->an_tab_n[i][j] = 0;
}

/* pack_tables, as many tables as fit one message from table index *k on: [kind][from][flags][n] + n x
   ([src:4|dst:4][len][RLE table]); the complete flag rides on the last message only.  Returns the body length */
static int an_pack(msh *m, int kind, int only_dst, int complete, int *k, unsigned char *out)
{
    static unsigned char blob[HSW_MAX_BYTES * 2 + 16];
    int n = 4, cnt = 0, idx = 0, s, d, bl;
    for (s = 0; s < 16; s++) for (d = 0; d < 16; d++) {
        if (!m->an_tab_n[s][d] || (only_dst >= 0 && d != only_dst)) continue;
        if (idx++ < *k) continue;
        bl = hsw_rle_pack(m->an_tab[s][d], m->an_tab_n[s][d], blob, (int)sizeof blob);
        if (bl < 0 || bl > 255) { (*k)++; continue; }
        if (n + 2 + bl > AN_TAB_MAX) goto full;
        out[n] = (unsigned char)((s << 4) | d); out[n + 1] = (unsigned char)bl; memcpy(out + n + 2, blob, (size_t)bl);
        n += 2 + bl; cnt++; (*k)++;
    }
    out[2] = (unsigned char)(complete ? AN_TAB_COMPLETE : 0);
    goto done;
full:
    out[2] = 0;
done:
    out[0] = (unsigned char)kind; out[1] = (unsigned char)m->c.node_id; out[3] = (unsigned char)cnt;
    return n;
}

static int an_tab_count(const msh *m, int only_dst)
{
    int s, d, c = 0;
    for (s = 0; s < 16; s++) for (d = 0; d < 16; d++) if (m->an_tab_n[s][d] && (only_dst < 0 || d == only_dst)) c++;
    return c;
}

/* one BAT_TABLES message after another until every table is out: 1 while some are left */
static int an_send_tables(msh *m, int kind, int only_dst, int complete)
{
    unsigned char body[AN_TAB_MAX + 8];
    double air = 0.0;
    int k0 = m->an_tk, bl, last;
    char s[160];
    bl = an_pack(m, kind, only_dst, 0, &m->an_tk, body);
    last = m->an_tk >= an_tab_count(m, only_dst);
    if (last && complete) body[2] = AN_TAB_COMPLETE;
    if (send_msg(m, MSG_BAT_TABLES, body, bl, &air, 0) != 0) { lg(m, "announce: BAT tables tx failed"); m->an_tk = 1 << 20; return 0; }
    m->an_tx_until = m->now + air + 0.5;
    sprintf(s, "announce: tx BAT %s, tables %d-%d of %d%s (%.1fs)", kind == AN_TAB_REPORT ? "report" : "confirm", k0 + 1,
            m->an_tk, an_tab_count(m, only_dst), last && complete ? ", complete" : "", air);
    lg(m, s);
    return !last;
}

static void an_seq_start(msh *m, int kind, const int *ids, int n, double slot)
{
    int i;
    m->an_seq_kind = kind; m->an_seq_n = n; m->an_seq_pos = 0; m->an_seq_slot = slot;
    for (i = 0; i < n; i++) m->an_seq_ids[i] = ids[i];
    m->an_seq_last = m->now - AN_GUARD_S;
}

static void an_seq_heard(msh *m, int kind, int who, double end_t)
{
    int r;
    if (m->an_seq_kind != kind) return;
    for (r = 0; r < m->an_seq_n && m->an_seq_ids[r] != who; r++) ;
    if (r < m->an_seq_n && r >= m->an_seq_pos) { m->an_seq_pos = r + 1; m->an_seq_last = end_t; }
}

/* _seq_attribute: the next expected sender, never us, or a later one when the burst began a whole slot late */
static int an_seq_attr(msh *m, int kind, double start_t, double end_t)
{
    int cand[16], nc = 0, i, late;
    if (m->an_seq_kind != kind) return -1;
    for (i = m->an_seq_pos; i < m->an_seq_n; i++) if (m->an_seq_ids[i] != m->c.node_id) cand[nc++] = i;
    if (!nc) return -1;
    late = (int)floor((start_t - m->an_seq_last - AN_GUARD_S) / m->an_seq_slot);
    if (late < 0) late = 0;
    i = cand[late < nc ? late : nc - 1];
    m->an_seq_pos = i + 1; m->an_seq_last = end_t;
    return m->an_seq_ids[i];
}

/* _seq_my_turn: 1 go now, 0 wait, -1 our slot is gone */
static int an_seq_mine(msh *m)
{
    int r;
    double target;
    for (r = 0; r < m->an_seq_n && m->an_seq_ids[r] != m->c.node_id; r++) ;
    if (r >= m->an_seq_n || m->an_seq_pos > r) return -1;
    target = m->an_seq_last + AN_GUARD_S + (r - m->an_seq_pos) * m->an_seq_slot;
    return an_clear(m) && !an_pending(m) && m->now >= target;
}

/* _seq_wait_done */
static int an_seq_done(msh *m)
{
    int left = m->an_seq_n - m->an_seq_pos;
    double due = m->an_seq_last + AN_GUARD_S + left * m->an_seq_slot + 2.0;
    return !an_pending(m) && (left == 0 || m->now >= due);
}

static void an_send_probe(msh *m)
{
    long n = m->an_hsp ? hsp_tx_len(m->an_hsp) : 0, nl = 0, i;
    double *d, pk = 0.0;
    float *x;
    int clamped = 0;
    char s[100];
    if (n <= 0) return;
    d = (double *)malloc(sizeof(double) * (size_t)n);
    if (!d) return;
    hsp_tx_build(m->an_hsp, d, n);
    hsm_scale_tx(d, n, m->c.link.amplitude, m->probe_ratio, 1, &clamped);
    if (m->c.link.keyup_tone && m->c.link.keyup_lead_s > 0.0) nl = (long)(m->c.link.keyup_lead_s * m->fs);
    x = (float *)malloc(sizeof(float) * (size_t)(nl + n));
    if (!x) { free(d); return; }
    for (i = 0; i < n; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    for (i = 0; i < nl; i++) x[i] = (float)(pk * sin(2.0 * PI * m->c.link.keyup_hz * i / m->fs));
    for (i = 0; i < n; i++) x[nl + i] = (float)d[i];
    free(d);
    if (gate_ask(m, (double)(nl + n) / m->fs) != 0) lg(m, "announce: BAT probe held by the TX rules");
    else if (m->io.play(m->io.u, x, nl + n, 0) == 0) {
        m->an_tx_until = m->now + (double)(nl + n) / m->fs + 0.5;
        an_seq_heard(m, AN_SEQ_PROBE, m->c.node_id, m->now + (double)(nl + n) / m->fs);
        sprintf(s, "announce: tx BAT probe (%.1fs)", (double)(nl + n) / m->fs);
        lg(m, s);
    } else lg(m, "announce: BAT probe tx failed");
    free(x);
}

/* rx_probe: a closed burst in the probe sequence; the table it measured is the slot owner's to us */
static void an_probe_burst(msh *m, long a, long b)
{
    hsp_result r;
    long i;
    int who, got;
    char s[200];
    if (!m->an_hsp) return;
    if (b > m->n) b = m->n;
    if (a < m->n - m->keep) a = m->n - m->keep;
    if (a < 0) a = 0;
    if (b - a > m->lin_cap) a = b - m->lin_cap;
    for (i = a; i < b; i++) m->lin[i - a] = m->ring[i % m->keep];
    memset(&r, 0, sizeof r);
    got = hsp_rx(m->an_hsp, m->lin, b - a, m->an_min_syms, &r) == 0 && r.n_active > 0;
    if (!got) {
        long e = 0;
        if (!decode_span(m, a, b, m->now, &e)) {
            who = an_seq_attr(m, AN_SEQ_PROBE, an_t_of(m, a), an_t_of(m, b));
            if (who >= 0) { sprintf(s, "announce: undecodable burst in the probe slot of %d", who); lg(m, s); }
        }
        return;
    }
    who = an_seq_attr(m, AN_SEQ_PROBE, an_t_of(m, a), an_t_of(m, b));
    if (who < 0) { lg(m, "announce: probe heard outside any probe slot -- ignored"); return; }
    an_tab_put(m, who, m->c.node_id, r.bytes, r.n_bytes);
    sprintf(s, "announce: probe of %d: %d carriers live, snr median %.1f dB max %.1f dB", who, r.n_active,
            r.snr_median_db, r.snr_max_db);
    lg(m, s);
}

/* _links_from_tables: every known peer with both tables in the confirm gets a link preset on them, no handshake */
static int an_links_from_tables(msh *m, double now)
{
    int ids[16], n = an_order(m, ids), i, ok = 1, me = m->c.node_id;
    char s[160];
    for (i = 0; i < n; i++) {
        int p = ids[i];
        mlk *l;
        if (p == me) continue;
        if (!m->an_tab_n[me][p] || !m->an_tab_n[p][me]) {
            sprintf(s, "broadcast BAT: no table pair with %d -- pairwise handshake needed", p); lg(m, s);
            ok = 0;
            continue;
        }
        l = open_link(m, p, is_init(m, p), now, "broadcast BAT");
        if (!l) { ok = 0; continue; }
        if (hsl_preset(l->lk, m->an_tab[me][p], m->an_tab_n[me][p], m->an_tab[p][me], m->an_tab_n[p][me], now) != 0
            || lstate(l) != HSL_UP) {
            sprintf(s, "broadcast BAT: link to %d did not come up on the tables", p); lg(m, s);
            drop_link(m, l);
            ok = 0;
        }
    }
    return ok;
}

/* the message path: GO, ANNOUNCE and BAT_TABLES from the shared receiver */
static void an_on_msg(msh *m, int mt, const unsigned char *body, int bl, double end_t)
{
    char s[200];
    if (!m->c.announce_round) return;
    if (mt == MSG_GO) {
        int fresh = an_count_go(m);
        sprintf(s, "announce: heard GO (turn %d, go_count=%d%s)", m->an_idx, m->an_go, fresh ? "" : ", dup");
        lg(m, s);
    } else if (mt == MSG_ANNOUNCE && bl >= 4) {
        int id = body[0] & 15, flags = body[3], i;
        unsigned k = (unsigned)body[1] | ((unsigned)body[2] << 8);
        if (id == m->c.node_id) return;
        m->an_known |= 1u << id;
        for (i = 0; i < 16; i++) if ((k & (1u << i)) && i != m->c.node_id) m->an_known |= 1u << i;
        m->an_heard_end[id] = end_t; m->an_mask[id] = k;
        m->an_rx_count++;
        nb_touch(m, id, m->now);                 /* a node heard announcing is a neighbour, a send's destination */
        if ((m->an_ph == AN_LISTEN || m->an_ph == AN_ROUND) && id > m->c.node_id && !m->an_announced) m->an_missed = 1;
        if (flags & AN_FLAG_PASS) an_count_go(m);
        sprintf(s, "announce: rx id=%d mask=%#06x flags=%d known=%#06x", id, k, flags, m->an_known | (1u << m->c.node_id));
        lg(m, s);
        if (flags & AN_FLAG_HANDSHAKE) {           /* _peer_handshake: a fresh responder for it, data held until its GO */
            mlk *l = find(m, id);
            m->an_hs_hold = m->now + m->c.announce_bat_turn_s;
            if (!is_init(m, id) && !(l && lstate(l) == HSL_RUNNING)) { if (l) drop_link(m, l); open_link(m, id, 0, m->now, "announce turn"); }
        }
    } else if (mt == MSG_BAT_TABLES && bl >= 4) {
        int kind = body[0], frm = body[1] & 15, complete = (body[2] & AN_TAB_COMPLETE) != 0, n = body[3], i, k = 4;
        static unsigned char bb[HSW_MAX_BYTES + 8];
        if (frm == m->c.node_id) return;
        for (i = 0; i < n; i++) {
            int src, dst, ln, w;
            if (k + 2 > bl) { lg(m, "announce: malformed BAT_TABLES -- ignored"); return; }
            src = body[k] >> 4; dst = body[k] & 15; ln = body[k + 1];
            if (k + 2 + ln > bl) { lg(m, "announce: malformed BAT_TABLES -- ignored"); return; }
            w = hsw_rle_unpack(body + k + 2, ln, bb, (int)sizeof bb);
            if (w > 0 && (kind == AN_TAB_CONFIRM || dst == frm)) an_tab_put(m, src, dst, bb, w);  /* a report speaks for its sender */
            k += 2 + ln;
        }
        if (kind == AN_TAB_REPORT) {
            an_seq_heard(m, AN_SEQ_REPORT, frm, end_t);
            sprintf(s, "announce: rx BAT report from %d: %d tables", frm, n);
        } else {
            m->an_conf = 1; if (complete) m->an_conf_complete = 1;
            sprintf(s, "announce: rx BAT confirm from %d complete=%d: %d tables", frm, complete, n);
        }
        lg(m, s);
    }
}

static void an_start(msh *m, double now)
{
    char s[120];
    m->an_slot = (double)an_ann_air(m) / m->fs + AN_GUARD_S;
    m->an_t0 = now; m->an_last_go = -100.0; m->an_own_start = -1e9; m->an_tk = 0;
    an_set(m, AN_LISTEN);
    sprintf(s, "announce: id=%d slot=%.1fs (frame %.1fs), BAT %s", m->c.node_id, m->an_slot, m->an_slot - AN_GUARD_S,
            m->c.announce_bat_mode == MSH_BAT_BROADCAST ? "broadcast" : "pairwise");
    lg(m, s);
}

static void an_bat_begin(msh *m)
{
    m->an_np = an_pairs(m, m->an_pa, m->an_pb);
    m->an_idx = 0; m->an_base = m->an_go; m->an_turn_t = m->now; m->an_rearm = 0.0; m->an_turn_open = 0;
    an_set(m, AN_BAT);
    an_turn_note(m);
    {
        char s[80];
        sprintf(s, "announce: BAT turns, %d pairs, order %#06x", m->an_np, m->an_known | (1u << m->c.node_id));
        lg(m, s);
    }
}

static void an_turn_note(msh *m)
{
    int me = m->c.node_id;
    m->an_turn_was_up = 0;
    if (m->an_idx < m->an_np && (m->an_pa[m->an_idx] == me || m->an_pb[m->an_idx] == me))
        m->an_turn_was_up = an_link_up(m, m->an_pa[m->an_idx] == me ? m->an_pb[m->an_idx] : m->an_pa[m->an_idx]);
}

static void an_next_turn(msh *m)
{
    m->an_idx++; m->an_base = m->an_go; m->an_turn_t = m->now; m->an_rearm = 0.0; m->an_turn_open = 0;
    an_turn_note(m);
}

/* after the BAT phase: data turns until the cycle ends */
static void an_data_begin(msh *m)
{
    int ids[16], n = an_order(m, ids);
    char s[120];
    an_set(m, AN_DATA);
    m->an_data_who = ids[m->an_data_next % n];
    m->an_data_next = (m->an_data_next + 1) % n;
    m->an_data_end = m->now + AN_DATA_TURN_S;
    sprintf(s, "announce: data turns, %d nodes, window %.0fs", n, AN_DATA_TURN_S);
    lg(m, s);
}

static void an_catchup_begin(msh *m, int first)
{
    int ids[16], n = an_order(m, ids);
    m->an_first = first;
    m->an_c_t0 = m->now;
    m->an_c_flag = an_flagged(m);
    m->an_c_skip = m->an_c_flag && !first && m->an_skip > 0;
    if (m->an_c_skip) m->an_skip--;
    m->an_c_end = m->now + m->an_slot * n;      /* fixed: every node leaves catch-up together */
    m->an_c_at = m->now + an_rank(m, m->c.node_id) * m->an_slot;
    an_set(m, AN_CATCHUP);
}

static void an_after_catchup(msh *m)
{
    if (m->c.announce_bat_mode == MSH_BAT_BROADCAST && m->an_first) {
        int ids[16], n = an_order(m, ids);
        an_set(m, AN_BCAST);
        an_tab_clear(m); m->an_conf = 0; m->an_conf_complete = 0; m->an_b_t0 = m->now;
        if (n < 2) { an_data_begin(m); return; }
        {
            char s[100];
            long np = m->an_hsp ? hsp_tx_len(m->an_hsp) : 0;
            m->an_slot_p = (double)np / m->fs + (m->c.link.keyup_tone ? m->c.link.keyup_lead_s : 0.0) + AN_GUARD_S + 2.0;
            an_seq_start(m, AN_SEQ_PROBE, ids, n, m->an_slot_p);
            sprintf(s, "announce: broadcast BAT, %d nodes, probe slot %.1fs", n, m->an_slot_p);
            lg(m, s);
        }
    } else an_bat_begin(m);
}

static void an_step(msh *m, double now)
{
    int ids[16], n, me = m->c.node_id;
    char s[200];
    if (!m->c.announce_round || m->an_ph == AN_OFF) return;
    if (m->c.blockout_role != MSH_BO_OFF || bo_active(m, now)) return;
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return;          /* our burst is still playing */
    n = an_order(m, ids);
    switch (m->an_ph) {
    case AN_LISTEN:
        if (now - m->an_t0 >= AN_LISTEN_S) an_set(m, AN_ROUND);
        break;
    case AN_ROUND:
        if (m->an_st == 0) {                     /* our slot: after the highest lower id heard, an empty slot per id between */
            int j, lo = -1;
            double target;
            for (j = 0; j < me; j++) if (m->an_heard_end[j] > 0.0) lo = j;
            target = lo >= 0 ? m->an_heard_end[lo] + AN_GUARD_S + (me - lo - 1) * m->an_slot
                             : m->an_t0 + AN_LISTEN_S + (me > 1 ? me - 1 : 0) * m->an_slot;
            if (an_clear(m) && !an_pending(m) && now >= target) {
                m->an_announced = 1;
                an_announce(m, 0);
                m->an_r_last = now;
                m->an_st = 1;
            }
        } else {                                 /* the round ends after one slot quiet of announces */
            int j;
            double recent = m->an_r_last;
            if (m->last_loud >= 0 && an_t_of(m, m->last_loud) > recent) recent = an_t_of(m, m->last_loud);
            for (j = 0; j < 16; j++) if (m->an_heard_end[j] > recent) recent = m->an_heard_end[j];
            if (now - recent > m->an_slot && !an_pending(m)) {
                sprintf(s, "announce: round done known=%#06x missed_turn=%d", m->an_known | (1u << me), m->an_missed);
                lg(m, s);
                m->an_cycle_t0 = now;
                an_catchup_begin(m, 1);
            }
        }
        break;
    case AN_CATCHUP:
        if (m->an_st == 0 && m->an_c_flag && !m->an_c_skip) {
            if (now >= m->an_c_at && an_clear(m)) {
                an_announce(m, AN_FLAG_CATCHUP);
                m->an_unconf++;
                {   /* 1, 3, 7 .. cycles off */
                    int p = 1 << (m->an_unconf > 4 ? 4 : m->an_unconf);
                    m->an_skip = (p < AN_BACKOFF_CAP ? p : AN_BACKOFF_CAP) - 1;
                }
                m->an_missed = 0;
                m->an_st = 1;
            }
        } else if (m->an_st == 0) {
            if (!m->an_c_flag) { m->an_unconf = 0; m->an_skip = 0; }
            m->an_st = 1;
        }
        if (m->an_st == 1 && now >= m->an_c_end) {
            sprintf(s, "announce: catch-up done flagged=%d skipped=%d known=%#06x", m->an_c_flag, m->an_c_skip, m->an_known | (1u << me));
            lg(m, s);
            an_after_catchup(m);
        }
        break;
    case AN_BCAST:
        switch (m->an_st) {
        case 0:                                  /* probes, one each in id order */
            {
                int r = an_seq_mine(m);
                if (r > 0) { an_send_probe(m); m->an_st = 1; }
                else if (r < 0) { lg(m, "announce: our probe slot passed -- no probe from us this round"); m->an_st = 1; }
            }
            break;
        case 1:
            if (an_seq_done(m)) {                /* reports from everyone but the coordinator, the lowest id */
                m->an_slot_r = (double)msg_air(m, MSG_BAT_TABLES, AN_TAB_MAX) / m->fs
                               + (m->c.link.keyup_tone ? m->c.link.keyup_lead_s : 0.0) + AN_GUARD_S + 2.0;
                an_seq_start(m, AN_SEQ_REPORT, ids + 1, n - 1, m->an_slot_r);
                m->an_tk = 0;
                m->an_st = me == ids[0] ? 3 : 2;
            }
            break;
        case 2:
            {
                int r = an_seq_mine(m);
                if (r > 0) {
                    if (!an_send_tables(m, AN_TAB_REPORT, me, 0)) { an_seq_heard(m, AN_SEQ_REPORT, me, m->an_tx_until - 0.5); m->an_st = 3; }
                } else if (r < 0) m->an_st = 3;
            }
            break;
        case 3:
            if (an_seq_done(m)) {
                m->an_seq_kind = AN_SEQ_NONE;
                m->an_tk = 0;
                m->an_b_deadline = now + 3.0 * (double)msg_air(m, MSG_BAT_TABLES, AN_TAB_MAX) / m->fs
                                   + 3 * AN_GUARD_S + m->an_slot_r + 8.0 + n * n * 1.5;
                m->an_st = me == ids[0] ? 4 : 5;
            }
            break;
        case 4:                                  /* the coordinator's confirm: every table it has */
            if (an_clear(m)) {
                int complete = 1, a, b;
                for (a = 0; a < n; a++) for (b = 0; b < n; b++) if (a != b && !m->an_tab_n[ids[a]][ids[b]]) complete = 0;
                if (!an_send_tables(m, AN_TAB_CONFIRM, -1, complete)) {
                    m->an_conf = 1; m->an_conf_complete = complete; m->an_st = 5;   /* incomplete: leave with the others */
                }
            }
            break;
        case 5:
            if ((m->an_conf_complete || (m->an_conf && now > m->an_b_deadline - 4.0)) && !an_pending(m)) m->an_st = 6;
            else if (now >= m->an_b_deadline) {
                if (m->an_conf) m->an_st = 6;
                else {
                    sprintf(s, "announce: broadcast BAT: no confirm heard (%.0fs)", now - m->an_b_t0); lg(m, s);
                    m->an_bres = AN_BRES_MISSED; m->an_st = 7;
                }
            }
            break;
        case 6:
            {
                int ok = an_links_from_tables(m, now);
                sprintf(s, "announce: broadcast BAT done in %.0fs complete=%d my links %s", now - m->an_b_t0, m->an_conf_complete, ok ? "up" : "missing");
                lg(m, s);
                m->an_bres = !m->an_conf_complete ? AN_BRES_INCOMPLETE : ok ? AN_BRES_COMPLETE : AN_BRES_MISSED;
                m->an_st = 7;
            }
            break;
        default:
            if (m->an_bres == AN_BRES_COMPLETE) an_data_begin(m);
            else if (m->an_bres == AN_BRES_INCOMPLETE) an_bat_begin(m);
            else { an_bat_begin(m); m->an_solo = 1; }      /* _bat_solo: our own turns, nobody else's to wait for */
            break;
        }
        break;
    case AN_BAT:
        if (m->an_idx >= m->an_np) { lg(m, "announce: BAT turns done"); m->an_solo = 0; an_data_begin(m); break; }
        {
            int a = m->an_pa[m->an_idx], b = m->an_pb[m->an_idx], other = a == me ? b : a;
            int mine = a == me || b == me;
            if (mine && is_init(m, other)) {     /* our turn: handshake, or pass when the link is up */
                if (!m->an_turn_open) {
                    if (an_link_up(m, other)) {
                        if (an_clear(m)) { an_announce(m, AN_FLAG_PASS); an_next_turn(m); }
                    } else if (an_clear(m) && !an_pending(m)) {
                        if (m->c.announce_bat_mode == MSH_BAT_BROADCAST && !m->an_hs_flagged) {
                            an_announce(m, AN_FLAG_HANDSHAKE);   /* the peer replaces the link it holds with a responder */
                            m->an_hs_flagged = 1;
                            break;
                        }
                        m->an_hs_flagged = 0;
                        if (open_link(m, other, 1, now, "announce turn")) m->an_turn_open = 1;
                        else an_next_turn(m);
                        m->an_turn_t = now;
                    }
                } else {
                    int st = lstate(find(m, other));
                    if (st == HSL_UP) {
                        an_count_go(m);
                        sprintf(s, "announce: BAT turn with %d -> link up", other); lg(m, s);
                        an_next_turn(m);
                    } else if (st != HSL_RUNNING || now - m->an_turn_t > m->c.announce_bat_turn_s) {
                        sprintf(s, "announce: BAT turn with %d -> failed", other); lg(m, s);
                        an_next_turn(m);
                    }
                }
            } else if (m->an_solo) an_next_turn(m);     /* alone in the BAT phase: only our own turns */
            else {
                if (mine && now - m->an_rearm > 3.0) { m->an_rearm = now; an_arm_responder(m, other, now); }
                if (mine && !m->an_turn_was_up && an_link_up(m, other)) an_count_go(m);   /* our GO went out: muted here */
                if (m->an_go > m->an_base) an_next_turn(m);
                else if (now - m->an_turn_t > m->c.announce_bat_turn_s) {
                    sprintf(s, "announce: turn of %d-%d timed out", a, b); lg(m, s);
                    an_next_turn(m);
                }
            }
        }
        break;
    case AN_DATA:
        if (now >= m->an_cycle_t0 + m->c.announce_cycle_s) {
            an_set(m, AN_IDLE);
            m->an_cycle_t0 = now;
            if (!an_flagged(m) && !an_link_needed(m)) { lg(m, "announce: all links up, nobody flagged -- no new cycle"); an_data_begin(m); }
            else an_catchup_begin(m, 0);
        } else if (now >= m->an_data_end) {
            m->an_data_who = ids[m->an_data_next % n];
            m->an_data_next = (m->an_data_next + 1) % n;
            m->an_data_end = now + AN_DATA_TURN_S;
        }
        break;
    default:
        break;
    }
}

void msh_poll(msh *m, double now)
{
    int i;
    if (!m->started) return;
    m->now = now;
    if (m->an_seq_kind == AN_SEQ_PROBE && m->due_a >= 0) {   /* the broadcast BAT round: a probe slot's burst */
        long a = m->due_a - (long)(0.5 * m->fs), b = m->due_b + (long)(POST_S * m->fs);
        m->due_a = m->due_b = -1;
        m->bursts++;
        an_probe_burst(m, a, b);
    }
    if (m->c.link.power_save) { if (m->due_a >= 0) decode_burst(m, now); }
    else { m->due_a = m->due_b = -1; gf_listen(m, now); }
    for (i = 0; i < MSH_MAX_LINKS; i++) if (m->L[i].lk) hsl_poll(m->L[i].lk, now);
    if (now >= m->next_keep) { m->next_keep = now + KEEPER_S; keeper(m, now); }
    an_step(m, now);
    if (m->c.announce_round && m->c.plane != MSH_PLANE_BCAST && m->pend && !m->sending && m->pend_win == 0.0) {
        /* wait_data_window: a send goes in this node's data turn, the link clock starting there */
        if (an_data_ok(m)) { m->pend_win = now; m->pend_t = now; m->next_keep = now; }
        else if (now - m->pend_t > m->c.announce_cycle_s + 120.0) {
            lg(m, "ofdm send: no data window (round / BAT turns still running)");
            pend_fail(m, "no data window");
        }
    }
    if (m->c.plane == MSH_PLANE_BCAST) bc_step(m, now);
    else if (m->pend && !bo_muted(m, now) && (!m->c.announce_round || m->pend_win > 0.0)) {
        char why[160], s[220];
        mlk *l = find(m, m->pend_dst);
        int st = lstate(l);
        if (st == HSL_UP && !m->sending) {
            if (hsl_send(l->lk, m->pend, m->pend_n, why, (int)sizeof why) == 0) {
                m->sending = 1; m->send_peer = l->peer; l->last_act = now; free(m->pend); m->pend = 0;
            } else { sprintf(s, "ofdm send: %.150s", why); lg(m, s); pend_fail(m, why); }
        } else if (now - m->pend_t > m->c.link.hs_timeout_s
                   + (m->c.airtime_windows && st != HSL_RUNNING ? air_cycle(m) : 0.0)) {
            sprintf(s, "ofdm send: the link to %d did not come up within %.0fs", m->pend_dst, m->c.link.hs_timeout_s);
            lg(m, s);
            pend_fail(m, "link did not come up");
        }
    }
    if (m->bo_ph != BO_IDLE || m->bo_end_owed) bo_step(m, now);
    if (m->c.plane != MSH_PLANE_BCAST && m->c.beacon && !m->c.announce_round && now >= m->next_beacon && !channel_busy(m)) {
        m->next_beacon = now + m->c.beacon_max_s * (0.7 + 0.3 * urand(m));
        send_beacon(m);
    }
}

/* a broadcast-plane frame heard on another port, header and all: out once as a relay of ours, origin, destination
   and seq as they were, one hop spent and the via ours.  The frame is marked seen so its copies here are not taken */
int msh_relay(msh *m, const unsigned char *frame, int bl, double now)
{
    unsigned char r[BC_HDR + MSH_FRAME_DATA];
    int hops;
    if (!m || m->c.plane != MSH_PLANE_BCAST || bl < BC_HDR || bl > BC_HDR + MSH_FRAME_DATA) return -1;
    hops = (frame[3] >> 4) & 7;
    if (hops < 1 || frame[0] == m->c.node_id) return -1;
    memcpy(r, frame, (size_t)bl);
    r[3] = (unsigned char)((frame[3] & 0x0F) | ((hops - 1) << 4)); r[4] = (unsigned char)m->c.node_id;
    bc_seen(m, bc_key(r[0], r[1], r[2], r[3] & BC_ACK), now);
    m->now = now;
    return bc_push(m, OQ_RELAY, r, bl, now, bc_backoff(m, m->c.cw_slots)) ? 0 : -1;
}

int msh_send(msh *m, int dst, const unsigned char *d, int n, double now, char *why, int whylen)
{
    return msh_send_from(m, -1, dst, d, n, now, why, whylen);
}

int msh_send_from(msh *m, int origin, int dst, const unsigned char *d, int n, double now, char *why, int whylen)
{
    char e[160];
    int bp = m->c.plane == MSH_PLANE_BCAST;
    int to = msh_dst(m, dst, now);
    e[0] = 0;
    if (n <= 0 || n > HSL_MAX_SEND) sprintf(e, "payload of %d B (1..%d)", n, HSL_MAX_SEND);
    else if (m->pend || m->sending) strcpy(e, "a send is still in progress");
    else if (to < 0) strcpy(e, "no mesh neighbour heard yet");
    else if (to == m->c.node_id || to > (bp ? MSH_TO_ALL : 14)) sprintf(e, "node %d is not a mesh peer", to);
    if (e[0]) { if (why && whylen > 0) { strncpy(why, e, (size_t)whylen - 1); why[whylen - 1] = 0; } return -1; }
    m->pend = (unsigned char *)malloc((size_t)n);
    if (!m->pend) { if (why && whylen > 0) strncpy(why, "out of memory", (size_t)whylen); return -1; }
    memcpy(m->pend, d, (size_t)n); m->pend_n = n; m->pend_t = now; m->pend_dst = to; m->pend_win = 0.0;
    m->bc_dst = to; m->bc_queued = 0; m->bc_wait = 0.0;
    m->bc_orig = bp && origin >= 0 && origin <= 14 ? origin : m->c.node_id;   /* the links plane has no origin field */
    m->next_try[to & 15] = 0.0;                   /* a send does not wait out an earlier failure */
    msh_poll(m, now);
    return 0;
}

void msh_get(const msh *m, double now, msh_status *s)
{
    int i;
    mlk *pl = prim(m);
    memset(s, 0, sizeof *s);
    s->n_nb = m->n_nb;
    for (i = 0; i < m->n_nb; i++) { s->nb_id[i] = m->nb_id[i]; s->nb_t[i] = m->nb_t[i]; }
    s->beacons_tx = m->beacons_tx; s->beacons_rx = m->beacons_rx; s->bursts = m->bursts; s->msgs = m->msgs;
    s->peer = pl ? pl->peer : 0; s->link_state = lstate(pl); s->initiator = pl ? pl->initiator : 0;
    s->links_made = m->links_made;
    s->tx_count = m->tx_count; s->rx_count = m->rx_count; s->pending = m->pend != 0 || m->sending;
    s->next_beacon_in = m->next_beacon - now;
    s->bo_participant = m->bo_part; s->bo_peer = m->bo_peer;
    s->bo_muted = !m->bo_part && m->bo_until >= 0.0 && now < m->bo_until;
    s->bo_active = m->bo_part || s->bo_muted;
    s->bo_left = m->bo_until >= 0.0 && now < m->bo_until ? m->bo_until - now : 0.0;
    s->bo_req_tx = m->bo_req_tx; s->bo_end_tx = m->bo_end_tx; s->bo_req_rx = m->bo_req_rx; s->bo_end_rx = m->bo_end_rx;
    s->bo_phase = bo_phase_name[m->bo_ph];
    s->air_slot = -1;
    if (m->c.airtime_windows) {
        int dst = pl ? pl->peer : msh_dst(m, -1, now);
        if (dst > 0) {
            int init = pl ? pl->initiator : is_init(m, dst);
            s->air_slot = air_slot(m, m->c.node_id, dst);
            s->air_open = air_open(m, m->c.node_id, dst, now);
            s->air_wait_s = air_wait(m, m->c.node_id, dst, init, now);
        }
    }
    for (i = 0; i < MSH_MAX_LINKS; i++) {
        const mlk *l = &m->L[i];
        if (!l->lk) continue;
        s->lk_peer[s->n_links] = l->peer; s->lk_init[s->n_links] = l->initiator; s->lk_state[s->n_links] = lstate(l);
        s->n_links++;
    }
    s->plane = m->c.plane;
    s->bc_tx = m->bc_tx; s->bc_rx = m->bc_rx; s->bc_relayed = m->bc_relayed; s->bc_acks_tx = m->bc_acks_tx;
    s->bc_acks_rx = m->bc_acks_rx; s->bc_retries = m->bc_retries; s->bc_dups = m->bc_dups; s->bc_cancelled = m->bc_cancelled;
    for (i = 0; i < BC_OQ; i++) if (m->oq[i].kind) s->bc_queued++;
    s->an_phase = an_phase_name[m->c.announce_round ? m->an_ph : AN_OFF];
    s->an_known = (int)(m->an_known | (m->c.announce_round ? 1u << m->c.node_id : 0u));
    s->an_go = m->an_go; s->an_tx = m->an_tx_count; s->an_rx = m->an_rx_count;
    s->an_turn = m->an_ph == AN_BAT && m->an_idx < m->an_np ? m->an_pa[m->an_idx] * 16 + m->an_pb[m->an_idx] : -1;
    s->an_data_who = m->an_ph == AN_DATA ? m->an_data_who : -1;
    s->an_data_left = m->an_ph == AN_DATA ? m->an_data_end - now : 0.0;
}
