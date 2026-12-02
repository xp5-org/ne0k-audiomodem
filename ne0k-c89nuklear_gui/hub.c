/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hub.c -- the Qt app's hub & spoke MAC, C89 (see hub.h). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hub.h"
#include "hs_msg.h"
#include "hs_probe.h"
#include "hs_wire.h"

#define MSG_HUB        12
#define K_BEACON       0
#define K_JOIN         1
#define K_POLL         2
#define K_DONE         3
#define K_BACK         4
#define K_BTAB         5
#define K_TRAIN        6
#define K_DLVR         7
#define F_JOIN_OPEN    1         /* BEACON flags                                                              */
#define F_RELAY        2
#define D_NEED_TRAIN   1         /* DONE flags: no links here (retrain me) / a page is still waiting           */
#define D_MORE         2
#define PAGE_HDR       3
#define LAST           0x80
#define KEY_TAIL_S     0.3
#define BCAST_ROOM     249
#define ACK_WAIT_S     15.0      /* MESH_ACK_WAIT_S                                                           */
/* the message receiver, as mesh.c */
#define KEEP_S         20.0
#define MAX_MSG_S      12.0
#define BURST_END_S    0.8
#define MSG_PRE_S      1.5
#define POST_S         0.3
#define BUSY_S         0.4       /* channel_busy(settle_s=0.4)                                                */
#define AMB_N          400
#define PI             3.14159265358979323846
#define NJOB           16
#define NREASM         8
#define NSEEN          64

static const char *KN[8] = { "BEACON", "JOIN", "POLL", "DONE", "BACK", "BTAB", "TRAIN", "DLVR" };

struct hub;
typedef struct {
    int    id, trained, missed, fails, used;
    hsl   *lk;
    hsl_io io;
    struct hub *h;
    int    sent_ok, sent_done;           /* the last hsl_send's io.sent                                             */
} slot;

typedef struct {
    int    used, origin, dst, pid, local, len, waiting;
    long   ord;
    double t;
    unsigned char *d;
} page;

typedef struct { int used, src, route, pid, n, len; unsigned char d[HUB_MAX_PAGE]; } reasm;

typedef struct { int used, kind, an; double at, end; unsigned char a[8]; } job;
#define J_MSG   1                /* a[0] = kind, a[1..] args, to the hub                                       */
#define J_TRAIN 2
#define J_TURN  3

/* hub schedule steps */
enum { HS_START, HS_CYCLE, HS_BEACON_TX, HS_BEACON_WAIT, HS_TRAIN_NEXT, HS_TRAIN_MSG, HS_TRAIN_HS, HS_BTAB_TX,
       HS_TURN_START, HS_TURN_NEXT, HS_PAGE_DONE, HS_DLVR_TX, HS_UNI, HS_BC_START, HS_BC_PIECE, HS_BC_ATTEMPT, HS_BC_BTAB,
       HS_BC_KEY, HS_BC_WAIT, HS_BC_FINISH, HS_POLL_NEXT, HS_POLL_TX, HS_POLL_WAIT, HS_IDLE };
/* what HS_UNI returns to */
enum { UR_PAGE, UR_BC_FALLBACK, UR_BC_MISSING };

struct hub {
    hub_cfg c;
    hub_io  io;
    int   (*id_frame)(void *u, char *call, int take);   /* *_set_ident_frame: every link it opens takes them  */
    void  (*id_heard)(void *u, const char *call);
    void   *id_u;
    int   (*gate)(void *u, double dur, double *wait, char *why, int cap);   /* hub_set_gate: every link takes it */
    void   *gate_u;
    int     fs, me, is_hub;
    hsm    *ms;
    double  probe_ratio, msg_air_s, slot_s;
    /* receiver */
    float  *ring;
    long    keep, n;
    double *lin;
    long    lin_cap;
    int     win;
    double  acc;
    int     acc_n, acc_muted;
    double  amb[AMB_N];
    int     amb_n, amb_i;
    long    last_loud, burst_a, burst_b, due_a, due_b;
    hsm_gf  gf;                          /* ofdm.power_save off: the preamble starts found, the light tier          */
    double  thr_db, margin_db;
    double  now, t_start;
    unsigned long rs;
    int     started;
    /* one HUB message (or the hub's broadcast frame) on the air at a time: _key */
    int     mt;                          /* 0 idle, 1 carrier sense, 2 playing, 3 tail                              */
    float  *mbuf;
    long    mlen;
    double  m_until;
    char    m_what[80];
    /* links: the hub's clients, or the client's one link to its hub (sl[0]) */
    slot    sl[HUB_MAX_NODES];
    hsl    *bk;                          /* hub: broadcast sender; client: broadcast receiver                       */
    hsl_io  bio;
    int     bk_sent, bk_ok;
    unsigned char btab[HSW_MAX_BYTES];
    int     btab_len, bcast_bits, bcast_car;
    /* pages */
    page    pg[HUB_MAX_PAGES];
    long    ord;
    reasm   ra[NREASM];
    int     pid;
    /* hub schedule */
    int     hs, cycle, joins, train_i, changed, poll_i, polled, done_from, done_flags, backs, back_seq, bseq;
    double  t0, until, a0;
    int     turn_list[HUB_MAX_PAGES], n_turn, turn_i, held, short_handed;
    int     cur;                         /* the page in the hub's hands, index into pg, -1 none                     */
    int     cur_ok;
    char    cur_why[120];
    int     uni_targets, uni_bad, uni_i, uni_ret, uni_c, uni_piece, uni_npieces, uni_ok;
    int     bc_clients, bc_want, bc_missing, bc_piece, bc_npieces, bc_attempt;
    /* client */
    int     registered, join_tries, contact;
    double  train_until, beacon_seen, last_poll, last_watch, hub_frames_seen;
    long    hub_frames;
    job     jq[NJOB];
    int     job_on;                      /* index of the job running, -1 none                                       */
    int     jstep, j_flags, j_sent, j_page, j_piece, j_npieces;
    double  j_until;
    int     seen[NSEEN], n_seen, seen_i;
    /* counts */
    long    tx_msgs, rx_msgs, page_ok, page_fail, page_rx, relay_in, relay_ok, relay_fail, bcast_tx, overheard;
    long    origin_refused_rx, origin_refused_tx;
    char    phase[16];
};

static void lg(hub *h, const char *s) { if (h->io.link.log) h->io.link.log(h->io.link.u, s); }

static double urand(hub *h)
{
    h->rs = (h->rs * 1664525UL + 1013904223UL) & 0xFFFFFFFFUL;
    return (double)(h->rs >> 8) / 16777216.0;
}

void hub_defaults(hub_cfg *c)
{
    memset(c, 0, sizeof *c);
    hsl_defaults(&c->link);
    c->node_id = 1; c->hub_id = 1; c->n_nodes = 3; c->relay = 0;
    c->turn_s = 60.0; c->cycle_s = 15.0; c->page_timeout_s = 300.0; c->bat_turn_s = 90.0;
    c->guard_s = 1.0; c->decode_s = 2.5; c->key_cs_s = 20.0; c->lost_s = 180.0;
    c->miss_limit = 3; c->bcast_retries = 2; c->min_bcast_bits = 8;
}

/* ---- links ---- */

static void s_log(void *u, const char *s)
{
    slot *q = (slot *)u;
    char o[320];
    sprintf(o, "ofdm[%d] %.300s", q->id, s);
    lg(q->h, o);
}
static int  s_play(void *u, const float *x, long n, int id) { slot *q = (slot *)u; return q->h->io.link.play(q->h->io.link.u, x, n, id); }
static int  s_busy(void *u) { slot *q = (slot *)u; return q->h->io.link.tx_busy(q->h->io.link.u); }
static void s_sent(void *u, int ok) { slot *q = (slot *)u; q->sent_done = 1; q->sent_ok = ok; }
static void on_link_data(hub *h, int src, const unsigned char *d, int n);
static void s_deliver(void *u, const unsigned char *d, int n, int seq, double evm)
{
    slot *q = (slot *)u;
    char o[80];
    (void)seq; (void)evm;
    sprintf(o, "ofdm rx %dB from %d", n, q->id);
    lg(q->h, o);
    on_link_data(q->h, q->id, d, n);
}

static void b_log(void *u, const char *s)
{
    hub *h = (hub *)u;
    char o[320];
    sprintf(o, "ofdm[bcast] %.300s", s);
    lg(h, o);
}
static int  b_play(void *u, const float *x, long n, int id) { hub *h = (hub *)u; return h->io.link.play(h->io.link.u, x, n, id); }
static int  b_busy(void *u) { hub *h = (hub *)u; return h->io.link.tx_busy(h->io.link.u); }
static void b_sent(void *u, int ok) { hub *h = (hub *)u; h->bk_sent = 1; h->bk_ok = ok; }
static void on_bcast(void *u, int src, int seq, const unsigned char *d, int n);

static void drop_link(slot *q)
{
    hsl_free(q->lk); q->lk = 0;
    q->sent_done = 0;
}

static int link_state(const slot *q)
{
    hsl_status st;
    if (!q->lk) return -1;
    hsl_get(q->lk, &st);
    return st.state;
}

static hsl_cfg link_cfg(hub *h, int peer, int initiator)
{
    hsl_cfg lc = h->c.link;
    lc.initiator = initiator; lc.mode = HSL_MODE_ARQ; lc.sender = 2;
    lc.node_id = h->me; lc.peer_id = peer;
    if (lc.ack_wait_s < ACK_WAIT_S) lc.ack_wait_s = ACK_WAIT_S;
    lc.tx_window_chunks = 0;
    lc.bcast_rx = h->is_hub ? 0 : 1;                 /* a client's link to its hub leaves the broadcasts to bk */
    return lc;
}

static int open_link(hub *h, slot *q, int initiator)
{
    hsl_cfg lc = link_cfg(h, q->id, initiator);
    char err[200], s[260];
    drop_link(q);
    q->io.play = s_play; q->io.tx_busy = s_busy; q->io.log = s_log; q->io.deliver = s_deliver; q->io.sent = s_sent;
    q->io.stream = 0; q->io.tx_pending = 0; q->io.bcast = 0; q->io.u = q;
    q->lk = hsl_new(&lc, &q->io, err, (int)sizeof err);
    if (!q->lk) { sprintf(s, "hub: link to %d: %.200s", q->id, err); lg(h, s); return -1; }
    if (h->id_frame) hsl_set_ident_frame(q->lk, h->id_frame, h->id_heard, h->id_u);
    if (h->gate) hsl_set_gate(q->lk, h->gate, h->gate_u);
    hsl_start(q->lk, h->now);
    return 0;
}

static slot *slot_of(hub *h, int id)
{
    int i;
    for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used && h->sl[i].id == id) return &h->sl[i];
    return 0;
}

static slot *slot_add(hub *h, int id)
{
    int i;
    slot *q = slot_of(h, id);
    if (q) return q;
    for (i = 0; i < HUB_MAX_NODES; i++)
        if (!h->sl[i].used) {
            q = &h->sl[i];
            memset(q, 0, sizeof *q);
            q->used = 1; q->id = id; q->h = h;
            return q;
        }
    return 0;
}

static void slot_del(hub *h, slot *q) { (void)h; drop_link(q); q->used = 0; }

static int n_clients(const hub *h)
{
    int i, k = 0;
    for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used) k++;
    return k;
}

static int trained_mask(const hub *h)       /* bit id: registered and trained */
{
    int i, m = 0;
    for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used && h->sl[i].trained) m |= 1 << h->sl[i].id;
    return m;
}

static int popcount(int m) { int k = 0; while (m) { k += m & 1; m >>= 1; } return k; }

static void mask_str(int m, char *o)          /* "[2, 3]" */
{
    int i, first = 1;
    strcpy(o, "[");
    for (i = 0; i < 16; i++) if (m >> i & 1) { char t[8]; sprintf(t, "%s%d", first ? "" : ", ", i); strcat(o, t); first = 0; }
    strcat(o, "]");
}

/* ---- construction ---- */

hub *hub_new(const hub_cfg *c, const hub_io *io, char *err, int errlen)
{
    hub *h = (hub *)calloc(1, sizeof *h);
    hsm_cfg mc;
    hsp *pr;
    char e[200];
    e[0] = 0;
    if (!h) { strcpy(e, "out of memory"); goto fail; }
    if (c->hub_id < 0 || c->hub_id >= 15) { strcpy(e, "hub_id must be 0..14"); goto fail; }
    if (c->n_nodes < 2 || c->n_nodes > 15) { strcpy(e, "hub_nodes must be 2..15 (hub included)"); goto fail; }
    h->c = *c; h->io = *io; h->fs = c->link.probe.fs; h->me = c->node_id; h->is_hub = c->node_id == c->hub_id;
    hsm_defaults(&mc);
    mc.fs = h->fs; mc.pilot_spacing = c->link.probe.pilot_spacing; mc.cp_ratio = c->link.probe.cp_ratio;
    mc.f_lo = c->link.probe.f_lo; mc.f_hi = c->link.probe.f_hi;
    mc.robust_only = c->link.rl_cap;
    h->lin_cap = (long)(MAX_MSG_S * h->fs) + 16;
    h->ms = hsm_new(&mc, h->lin_cap, e, (int)sizeof e);
    if (!h->ms) goto fail;
    pr = hsp_new(&c->link.probe, (long)((c->link.probe.probe_s + 4.0) * h->fs), e, (int)sizeof e);
    if (!pr) goto fail;
    {
        long np = hsp_tx_len(pr);
        double *pb = (double *)malloc(sizeof(double) * (size_t)np);
        if (!pb) { hsp_free(pr); strcpy(e, "out of memory"); goto fail; }
        hsp_tx_build(pr, pb, np);
        h->probe_ratio = hsm_rms_peak_ratio(pb, np);
        free(pb);
    }
    hsp_free(pr);
    {   /* msg_air_s: a DLVR message with its 4 bytes of args, no key-up lead (start: make_msg_audio) */
        unsigned char body[7] = { K_DLVR, 0, 0, 0, 0, 0, 0 }, msg[32];
        int ml = hsm_pack(MSG_HUB, 0, body, 7, msg, (int)sizeof msg);
        long m = ml > 0 ? hsm_tx_len(h->ms, ml, hsm_groups_for(h->ms, MSG_HUB, 0, 0)) : -1;
        if (m <= 0) { strcpy(e, "hub message geometry"); goto fail; }
        h->msg_air_s = (double)m / h->fs;
        h->slot_s = h->msg_air_s + h->c.guard_s + h->c.decode_s;
    }
    h->keep = (long)(KEEP_S * h->fs);
    h->ring = (float *)calloc((size_t)h->keep, sizeof(float));
    h->lin = (double *)malloc(sizeof(double) * (size_t)h->lin_cap);
    if (!h->ring || !h->lin) { strcpy(e, "out of memory"); goto fail; }
    h->win = h->fs / 20;
    h->thr_db = c->link.carrier_db; h->margin_db = c->link.carrier_margin_db;
    h->last_loud = -1; h->burst_a = h->burst_b = -1; h->due_a = h->due_b = -1;
    hsm_gf_reset(&h->gf);
    h->rs = c->seed ? c->seed : 0x4B0BUL ^ (unsigned long)c->node_id;
    h->pid = (int)(urand(h) * 256.0) & 0xFF;
    h->bseq = (int)(urand(h) * 256.0) & 0xFF;
    h->back_seq = -1; h->cur = -1; h->job_on = -1; h->polled = -1; h->done_from = -1;
    strcpy(h->phase, "listen");
    if (!h->is_hub) { slot *q = slot_add(h, c->hub_id); (void)q; }
    return h;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    hub_free(h);
    return 0;
}

void hub_free(hub *h)
{
    int i;
    if (!h) return;
    for (i = 0; i < HUB_MAX_NODES; i++) drop_link(&h->sl[i]);
    for (i = 0; i < HUB_MAX_PAGES; i++) free(h->pg[i].d);
    hsl_free(h->bk); hsm_free(h->ms);
    free(h->ring); free(h->lin); free(h->mbuf);
    free(h);
}

void hub_set_ident_frame(hub *h, int (*due)(void *u, char *call, int take), void (*heard)(void *u, const char *call), void *u)
{
    if (h) { h->id_frame = due; h->id_heard = heard; h->id_u = u; }
}

void hub_set_gate(hub *h, int (*clear)(void *u, double dur, double *wait, char *why, int cap), void *u)
{
    int k;
    if (!h) return;
    h->gate = clear; h->gate_u = u;
    for (k = 0; k < HUB_MAX_NODES; k++) if (h->sl[k].lk) hsl_set_gate(h->sl[k].lk, clear, u);
    if (h->bk) hsl_set_gate(h->bk, clear, u);
}

hsl *hub_link(hub *h, int peer)
{
    slot *q = slot_of(h, h->is_hub ? peer : h->c.hub_id);
    return q ? q->lk : 0;
}

void hub_start(hub *h, double now)
{
    char s[200];
    h->now = now; h->t_start = now; h->started = 1; h->last_watch = now;
    h->hs = HS_START;
    if (!h->is_hub) strcpy(h->phase, "data");
    sprintf(s, "hub: %s id=%d hub=%d nodes=%d relay=%s msg=%.1fs slot=%.1fs", h->is_hub ? "HUB" : "client", h->me,
            h->c.hub_id, h->c.n_nodes, h->c.relay ? "True" : "False", h->msg_air_s, h->slot_s);
    lg(h, s);
}

/* ---- the message receiver (mesh.c's) ---- */

static double amb_rms(const hub *h)
{
    double s[AMB_N], t;
    int i, j, n = h->amb_n;
    if (n < 20) return -1.0;
    for (i = 0; i < n; i++) s[i] = h->amb[i];
    for (i = 1; i < n; i++) { t = s[i]; for (j = i; j > 0 && s[j - 1] > t; j--) s[j] = s[j - 1]; s[j] = t; }
    return s[(int)(0.2 * (n - 1))];
}

static void block_done(hub *h, double rms, int muted)
{
    long end = h->n;
    double thr = pow(10.0, h->thr_db / 20.0), fl;
    if (muted) {
        if (h->burst_a >= 0 && end - h->burst_b > (long)(BURST_END_S * h->fs)) {
            h->due_a = h->burst_a; h->due_b = h->burst_b; h->burst_a = h->burst_b = -1;
        }
        return;
    }
    fl = amb_rms(h);
    if (h->margin_db > 0.0 && fl > 0.0 && fl * pow(10.0, h->margin_db / 20.0) > thr) thr = fl * pow(10.0, h->margin_db / 20.0);
    if (rms > thr) {
        h->last_loud = end;
        if (h->burst_a < 0) h->burst_a = end - h->win;
        h->burst_b = end;
    } else {
        h->amb[h->amb_i] = rms; h->amb_i = (h->amb_i + 1) % AMB_N; if (h->amb_n < AMB_N) h->amb_n++;
        if (h->burst_a >= 0 && end - h->burst_b >= (long)(BURST_END_S * h->fs)) {
            h->due_a = h->burst_a; h->due_b = h->burst_b; h->burst_a = h->burst_b = -1;
        }
    }
}

void hub_feed(hub *h, const float *x, long n, int muted)
{
    long k;
    int i;
    for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used && h->sl[i].lk) hsl_feed(h->sl[i].lk, x, n, muted);
    if (h->bk) hsl_feed(h->bk, x, n, muted);
    for (k = 0; k < n; k++) {
        h->ring[h->n % h->keep] = x[k];
        h->n++;
        h->acc += (double)x[k] * x[k];
        if (muted) h->acc_muted = 1;
        if (++h->acc_n == h->win) {
            block_done(h, sqrt(h->acc / h->win), h->acc_muted);
            h->acc = 0.0; h->acc_n = 0; h->acc_muted = 0;
        }
    }
}

/* _air_busy: rx.channel_busy() (a loud block within 0.4 s) or a burst still open / not decoded yet (_pending) */
static int rx_pending(const hub *h)
{
    if (!h->c.link.power_save) return hsm_gf_busy(&h->gf, h->n);   /* a found preamble not decoded yet, or its message on air */
    return h->burst_a >= 0 || h->due_a >= 0;
}
static int air_busy(const hub *h)
{
    if (h->last_loud >= 0 && h->n - h->last_loud < (long)(BUSY_S * h->fs)) return 1;
    return rx_pending(h);
}

static void hub_msg(hub *h, int kind, int frm, const unsigned char *a, int an);
static void client_msg(hub *h, int kind, int frm, const unsigned char *a, int an);

/* one message decode over ring samples [a, b): 1 and *end, the sample its air ends at, when a message decoded */
static int decode_span(hub *h, long a, long b, long *end)
{
    unsigned char out[HSM_MAX_MSG + 8];
    hsm_rx_info inf;
    int len, mt, bl;
    unsigned pf;
    const unsigned char *body;
    long i;
    if (b > h->n) b = h->n;
    if (a < h->n - h->keep) a = h->n - h->keep;
    if (a < 0) a = 0;
    if (b - a > h->lin_cap) a = b - h->lin_cap;
    if (b - a < h->win) return 0;
    for (i = a; i < b; i++) h->lin[i - a] = h->ring[i % h->keep];
    len = hsm_rx(h->ms, h->lin, b - a, 1, out, (int)sizeof out, &inf);
    if (len <= 0) return 0;
    if (end) *end = a + inf.start - hsm_lead_len(h->ms) + hsm_tx_len(h->ms, inf.len, inf.groups);
    if (hsm_unpack(out, len, &mt, &pf, &body, &bl) != 0 || mt != MSG_HUB) return 1;
    if (bl < 3 || body[0] > K_DLVR) { lg(h, "hub: malformed HUB message -- ignored"); return 1; }
    {
        int kind = body[0], frm = body[1], to = body[2];
        char s[200], d[64];
        if (frm == h->me || (to != h->me && to != 15)) {
            if ((kind == K_POLL || kind == K_TRAIN) && !h->is_hub) h->overheard++;
            return 1;
        }
        h->rx_msgs++;
        d[0] = 0;
        if (bl > 3 && kind != K_BTAB) {
            int k;
            strcpy(d, " ");
            for (k = 3; k < bl && k < 3 + 24; k++) sprintf(d + strlen(d), "%02x", body[k]);
        }
        sprintf(s, "hub: rx %s from=%d to=%d%s", KN[kind], frm, to, d);
        lg(h, s);
        if (h->is_hub) hub_msg(h, kind, frm, body + 3, bl - 3);
        else client_msg(h, kind, frm, body + 3, bl - 3);
    }
    return 1;
}

/* ofdm.power_save on: the burst the level squelch closed */
static void decode_burst(hub *h)
{
    long a = h->due_a - (long)(MSG_PRE_S * h->fs), b = h->due_b + (long)(POST_S * h->fs);
    h->due_a = h->due_b = -1;
    decode_span(h, a, b, 0);
}

static long hub_msg_air(hub *h, int an)
{
    unsigned char body[8 + HSM_MAX_MSG], msg[16 + HSM_MAX_MSG];
    int ml;
    memset(body, 0, sizeof body);
    ml = hsm_pack(MSG_HUB, 0, body, 3 + an, msg, (int)sizeof msg);
    return ml > 0 ? hsm_tx_len(h->ms, ml, hsm_groups_for(h->ms, MSG_HUB, 0, 0)) : 0;
}

/* ofdm.power_save off: every preamble the light tier finds, at any level, decoded once the longest fixed-size
   message's air has passed, DLVR, then once the longest the decode window holds, a broadcast table */
static void gf_listen(hub *h)
{
    long a, b, e, sh = hub_msg_air(h, 4), mx = hub_msg_air(h, HSM_MAX_MSG - 3), cap = h->lin_cap - h->fs;
    int k, last;
    if (mx <= 0 || mx > cap) mx = cap;
    if (mx < sh) mx = sh;
    hsm_gf_scan(h->ms, &h->gf, h->ring, h->keep, h->n, h->lin, h->lin_cap);
    while (hsm_gf_due(h->ms, &h->gf, h->n, sh, mx, &a, &b, &k, &last))
        if (decode_span(h, a, b, &e)) hsm_gf_retire(&h->gf, k, e);
}

/* ---- transmit: one HUB message at a time (_key) ---- */

static int msg_start(hub *h, int kind, int to, const unsigned char *args, int an)
{
    unsigned char body[8 + HSM_MAX_MSG], msg[16 + HSM_MAX_MSG];
    double *d;
    long n, nl = 0, i;
    int ml, G, clamped = 0;
    double pk = 0.0;
    char s[200], t[64];
    if (h->mt) return -1;
    if (!h->is_hub && to != h->c.hub_id) {
        sprintf(s, "hub client %d: refusing to address %d (clients only answer the hub)", h->me, to); lg(h, s); return -1;
    }
    body[0] = (unsigned char)kind; body[1] = (unsigned char)h->me; body[2] = (unsigned char)to;
    if (an > 0) memcpy(body + 3, args, (size_t)an);
    ml = hsm_pack(MSG_HUB, 0, body, 3 + an, msg, (int)sizeof msg);
    G = hsm_groups_for(h->ms, MSG_HUB, 0, 0);
    n = ml > 0 ? hsm_tx_len(h->ms, ml, G) : -1;
    if (n <= 0) { lg(h, "hub: message encode failed"); return -1; }
    d = (double *)malloc(sizeof(double) * (size_t)n);
    if (!d || hsm_tx_build(h->ms, msg, ml, G, d, n) != n) { free(d); lg(h, "hub: message encode failed"); return -1; }
    hsm_scale_tx(d, n, h->c.link.amplitude, h->probe_ratio, 0, &clamped);
    if (h->c.link.keyup_tone && h->c.link.keyup_lead_s > 0.0) nl = (long)(h->c.link.keyup_lead_s * h->fs);
    free(h->mbuf);
    h->mbuf = (float *)malloc(sizeof(float) * (size_t)(nl + n));
    if (!h->mbuf) { free(d); return -1; }
    for (i = 0; i < n; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    for (i = 0; i < nl; i++) h->mbuf[i] = (float)(pk * sin(2.0 * PI * h->c.link.keyup_hz * i / h->fs));
    for (i = 0; i < n; i++) h->mbuf[nl + i] = (float)d[i];
    free(d);
    h->mlen = nl + n;
    t[0] = 0;
    if (an > 0 && kind != K_BTAB) { int k; strcpy(t, " "); for (k = 0; k < an && k < 24; k++) sprintf(t + strlen(t), "%02x", args[k]); }
    sprintf(s, "hub: tx %s to=%d%s", KN[kind], to, t);
    lg(h, s);
    sprintf(h->m_what, "%s", KN[kind]);
    h->tx_msgs++;
    h->mt = 1; h->m_until = h->now + h->c.key_cs_s;
    return 0;
}

/* 1 once the message is off the air (and the 0.3 s after it) */
static int msg_step(hub *h)
{
    if (h->mt == 1) {
        int rc;
        if (!h->c.link.ignore_busy && air_busy(h) && h->now < h->m_until) return 0;
        if (h->io.link.tx_busy(h->io.link.u)) return 0;
        rc = h->io.link.play(h->io.link.u, h->mbuf, h->mlen, 0);
        if (rc > 0) return 0;
        if (rc < 0) lg(h, "hub: message TX failed");
        h->mt = 2;
        return 0;
    }
    if (h->mt == 2) {
        if (h->io.link.tx_busy(h->io.link.u)) return 0;
        h->m_until = h->now + KEY_TAIL_S; h->mt = 3;
        return 0;
    }
    if (h->mt == 3) {
        if (h->now < h->m_until) return 0;
        h->mt = 0;
        return 1;
    }
    return 1;
}

static int client_rank(const hub *h)        /* this client's slot among the hub_nodes - 1, from its own id alone */
{
    int r = h->me - (h->me > h->c.hub_id ? 1 : 0), m = h->c.n_nodes - 1 > 1 ? h->c.n_nodes - 1 : 1;
    return r % m;
}

/* ---- pages ---- */

static int next_pid(hub *h) { h->pid = (h->pid + 1) & 0xFF; return h->pid; }

static int page_add(hub *h, int origin, int dst, int pid, const unsigned char *d, int n, int local)
{
    int i;
    for (i = 0; i < HUB_MAX_PAGES; i++)
        if (!h->pg[i].used) {
            page *p = &h->pg[i];
            free(p->d);
            p->d = (unsigned char *)malloc((size_t)(n > 0 ? n : 1));
            if (!p->d) return -1;
            if (n > 0) memcpy(p->d, d, (size_t)n);
            p->used = 1; p->origin = origin; p->dst = dst; p->pid = pid; p->local = local; p->len = n; p->waiting = 0;
            p->ord = h->ord++; p->t = h->now;
            return i;
        }
    return -1;
}

static void page_drop(hub *h, int i) { free(h->pg[i].d); h->pg[i].d = 0; h->pg[i].used = 0; }

static void finish(hub *h, int i, int ok, const char *why)   /* _finish: a host page's end */
{
    page *p = &h->pg[i];
    char s[260];
    if (ok) h->page_ok++; else h->page_fail++;
    sprintf(s, "hub: page id=%d from=%d to=%d %dB %s%s%.120s%s", p->pid, p->origin, p->dst, p->len, ok ? "DELIVERED" : "FAILED",
            why && why[0] ? " (" : "", why ? why : "", why && why[0] ? ")" : "");
    lg(h, s);
    page_drop(h, i);
    if (h->io.link.sent) h->io.link.sent(h->io.link.u, ok);
}

static void deliver_up(hub *h, int origin, const unsigned char *d, int n, const char *how)
{
    char s[200];
    h->page_rx++;
    sprintf(s, "hub: page rx from=%d %dB (%.100s)", origin, n, how);
    lg(h, s);
    if (h->io.page) h->io.page(h->io.link.u, origin, d, n);
}

/* Reassembly.add: (origin, dst, pid, page) once whole; frames of a page arrive in order */
static int reasm_add(hub *h, int src, const unsigned char *p, int n, int *origin, int *dst, int *pid, const unsigned char **out, int *len)
{
    int route, id, idx, i, free_i = -1;
    reasm *r = 0;
    if (n < PAGE_HDR) return 0;
    route = p[0]; id = p[1]; idx = p[2] & 0x7F;
    for (i = 0; i < NREASM; i++) {
        if (h->ra[i].used && h->ra[i].src == src && h->ra[i].route == route && h->ra[i].pid == id) { r = &h->ra[i]; break; }
        if (!h->ra[i].used && free_i < 0) free_i = i;
    }
    if (idx == 0) {
        if (!r) { if (free_i < 0) free_i = 0; r = &h->ra[free_i]; }
        r->used = 1; r->src = src; r->route = route; r->pid = id; r->n = 0; r->len = 0;
    }
    if (!r || r->n != idx) { if (r) r->used = 0; return 0; }
    if (r->len + n - PAGE_HDR > HUB_MAX_PAGE) { r->used = 0; return 0; }
    memcpy(r->d + r->len, p + PAGE_HDR, (size_t)(n - PAGE_HDR)); r->len += n - PAGE_HDR; r->n++;
    if (!(p[2] & LAST)) return 0;
    r->used = 0;
    *origin = route >> 4; *dst = route & 0xF; *pid = id; *out = r->d; *len = r->len;
    return 1;
}

/* split_page: the frame payloads of a page, piece k into out; returns its length (0 = no such piece) */
static int n_pieces(int len, int room) { int step = room - PAGE_HDR > 1 ? room - PAGE_HDR : 1, k = (len + step - 1) / step; return k > 0 ? k : 1; }
static int piece(const page *p, int dst, int room, int k, unsigned char *out)
{
    int step = room - PAGE_HDR > 1 ? room - PAGE_HDR : 1, np = n_pieces(p->len, room), a = k * step, m;
    if (k >= np) return 0;
    m = p->len - a < step ? p->len - a : step;
    if (m < 0) m = 0;
    out[0] = (unsigned char)(((p->origin & 0xF) << 4) | (dst & 0xF)); out[1] = (unsigned char)p->pid;
    out[2] = (unsigned char)((k == np - 1 ? LAST : 0) | (k & 0x7F));
    if (m) memcpy(out + PAGE_HDR, p->d + a, (size_t)m);
    return PAGE_HDR + m;
}

static void hub_page_in(hub *h, int src, int origin, int dst, int pid, const unsigned char *d, int n)
{
    char s[200];
    if (origin != src && (slot_of(h, origin) || origin == h->me)) {   /* a node of this cell is never spoken for */
        sprintf(s, "hub: page from link %d claims origin %d -- taken as %d", src, origin, src); lg(h, s); origin = src;
        h->origin_refused_rx++;
    } else if (origin != src) {                                        /* a bridge, ports.c, carrying another cell's */
        sprintf(s, "hub: page from link %d carried for node %d of another cell", src, origin); lg(h, s);
    }
    if (dst == h->me) { deliver_up(h, origin, d, n, "to the hub"); return; }
    if (!h->c.relay) { sprintf(s, "hub: page from %d for %d dropped: topology hub (no relay)", origin, dst); lg(h, s); return; }
    if (page_add(h, origin, dst, pid, d, n, 0) < 0) { lg(h, "hub: relay store full -- page dropped"); return; }
    h->relay_in++;
    sprintf(s, "hub: page id=%d from=%d for %d %dB stored for relay", pid, origin, dst, n);
    lg(h, s);
}

static void on_link_data(hub *h, int src, const unsigned char *d, int n)
{
    int origin, dst, pid, len;
    const unsigned char *pg;
    char how[60];
    if (!reasm_add(h, src, d, n, &origin, &dst, &pid, &pg, &len)) return;
    if (h->is_hub) { hub_page_in(h, src, origin, dst, pid, pg, len); return; }
    if (dst == h->me || dst == 15) {
        if (origin != src) sprintf(how, "unicast via %d", src); else strcpy(how, "unicast");
        deliver_up(h, origin, pg, len, how);
    }
}

/* ---- client ---- */

static void job_add(hub *h, double at, int kind, const unsigned char *a, int an, double end)
{
    int i;
    for (i = 0; i < NJOB; i++)
        if (!h->jq[i].used) {
            h->jq[i].used = 1; h->jq[i].at = at; h->jq[i].kind = kind; h->jq[i].an = an; h->jq[i].end = end;
            if (an) memcpy(h->jq[i].a, a, (size_t)an);
            return;
        }
    lg(h, "hub: job queue full -- dropped");
}

static void client_drop_links(hub *h)
{
    slot *q = &h->sl[0];
    drop_link(q);
}

static void on_bcast(void *u, int src, int seq, const unsigned char *d, int n)    /* a broadcast frame from the hub */
{
    hub *h = (hub *)u;
    char s[200];
    int i, dup = 0, origin, dst, pid, len;
    const unsigned char *pg;
    unsigned char a[2];
    if (h->is_hub || src != h->c.hub_id) return;
    sprintf(s, "rx frame ok seq=%d %dB (%d->15) -> broadcast", seq, n, src);
    lg(h, s);
    if (!h->registered) { sprintf(s, "hub: broadcast seq=%d heard before registering -- not acked", seq); lg(h, s); return; }
    a[0] = K_BACK; a[1] = (unsigned char)seq;
    job_add(h, h->now + h->c.guard_s + client_rank(h) * h->slot_s, J_MSG, a, 2, 0.0);
    for (i = 0; i < h->n_seen; i++) if (h->seen[i] == seq) dup = 1;
    if (dup) { sprintf(s, "hub: broadcast seq=%d duplicate (our BACK was lost) -- acked again", seq); lg(h, s); return; }
    h->seen[h->seen_i] = seq; h->seen_i = (h->seen_i + 1) % NSEEN; if (h->n_seen < NSEEN) h->n_seen++;
    if (!reasm_add(h, 15, d, n, &origin, &dst, &pid, &pg, &len)) return;
    if (origin == h->me) { sprintf(s, "hub: broadcast of our own relayed page (%dB) -- not handed up", len); lg(h, s); return; }
    if (origin == h->c.hub_id) deliver_up(h, origin, pg, len, "broadcast");
    else { char how[60]; sprintf(how, "broadcast relayed from %d", origin); deliver_up(h, origin, pg, len, how); }
}

static void client_register(hub *h, const char *why)
{
    char s[120];
    h->contact = 1;
    if (!h->registered) { h->registered = 1; sprintf(s, "hub: registered with hub %d (%s)", h->c.hub_id, why); lg(h, s); }
}

static void client_btab(hub *h, const unsigned char *a, int an)
{
    unsigned char wire[HSW_MAX_BYTES];
    int wl = hsw_rle_unpack(a, an, wire, (int)sizeof wire), i, car = 0, bits = 0;
    static int bat[HSW_MAX_CARRIERS];
    hsl_cfg lc;
    hsl_status st;
    char err[200], s[260];
    if (wl <= 0) { lg(h, "hub: bad broadcast table: RLE"); return; }
    hsl_free(h->bk); h->bk = 0;
    lc = link_cfg(h, h->c.hub_id, 0);
    lc.bcast_rx = 2;
    h->bio.play = b_play; h->bio.tx_busy = b_busy; h->bio.log = b_log; h->bio.deliver = 0; h->bio.sent = b_sent;
    h->bio.stream = 0; h->bio.tx_pending = 0; h->bio.bcast = on_bcast; h->bio.u = h;
    h->bk = hsl_new(&lc, &h->bio, err, (int)sizeof err);
    if (!h->bk) { sprintf(s, "hub: bad broadcast table: %.200s", err); lg(h, s); return; }
    if (h->id_frame) hsl_set_ident_frame(h->bk, h->id_frame, h->id_heard, h->id_u);
    if (h->gate) hsl_set_gate(h->bk, h->gate, h->gate_u);
    hsl_get(h->bk, &st);
    if (st.n_data <= 0 || hsw_bytes_to_bat(wire, wl, st.n_data, bat) < 0) { hsl_free(h->bk); h->bk = 0; lg(h, "hub: bad broadcast table: size"); return; }
    for (i = 0; i < st.n_data; i++) { if (bat[i] > 0) car++; bits += bat[i]; }
    if (hsl_preset(h->bk, wire, wl, wire, wl, h->now) != 0) { hsl_free(h->bk); h->bk = 0; lg(h, "hub: bad broadcast table: preset"); return; }
    memcpy(h->btab, wire, (size_t)wl); h->btab_len = wl; h->bcast_bits = bits; h->bcast_car = car;
    sprintf(s, "hub: broadcast table %d carriers %d bits", car, bits);
    lg(h, s);
}

static void client_msg(hub *h, int kind, int frm, const unsigned char *a, int an)
{
    char s[200];
    if (frm != h->c.hub_id) return;                  /* only the hub talks to a client */
    if (kind == K_BEACON) {
        int contact = h->contact, n = an >= 3 ? a[0] : 0, flags = an >= 3 ? a[2] : 0;
        h->beacon_seen = h->now;
        h->contact = 0;
        if (h->registered && !contact && an >= 3 && (a[2] & F_JOIN_OPEN)) {
            lg(h, "hub: no poll since the last beacon -- the hub dropped us, joining again");
            h->registered = 0; h->join_tries = 0;
            client_drop_links(h);
        }
        if (n && n != h->c.n_nodes) { sprintf(s, "hub: beacon says %d nodes, we are set up for %d", n, h->c.n_nodes); lg(h, s); }
        if (((flags & F_RELAY) != 0) != (h->c.relay != 0)) {
            sprintf(s, "hub: beacon relay=%s, ours relay=%s", flags & F_RELAY ? "True" : "False", h->c.relay ? "True" : "False"); lg(h, s);
        }
        if ((flags & F_JOIN_OPEN) && !h->registered) {
            int m = h->c.n_nodes - 1 > 1 ? h->c.n_nodes - 1 : 1;
            int rank = h->join_tries == 0 ? client_rank(h) : (int)(urand(h) * m) % m;
            unsigned char j[1];
            h->join_tries++;
            j[0] = K_JOIN;
            job_add(h, h->now + h->c.guard_s + rank * h->slot_s, J_MSG, j, 1, 0.0);
        }
    } else if (kind == K_TRAIN) {
        client_register(h, "train");
        h->train_until = h->now + h->c.bat_turn_s;
        job_add(h, h->now, J_TRAIN, 0, 0, 0.0);
    } else if (kind == K_POLL) {
        double turn = an >= 2 ? ((a[0] << 8) | a[1]) / 10.0 : h->c.turn_s;
        client_register(h, "poll");
        h->last_poll = h->now;
        job_add(h, h->now, J_TURN, 0, 0, h->now + turn);
    } else if (kind == K_BTAB) client_btab(h, a, an);
    else if (kind == K_DLVR && an >= 3) {
        int pid = a[0], dst = a[1], ok = a[2] != 0, i;
        for (i = 0; i < HUB_MAX_PAGES; i++)
            if (h->pg[i].used && h->pg[i].waiting && h->pg[i].pid == pid) {
                char why[80];
                if (ok) sprintf(why, "relayed to %d", dst); else sprintf(why, "hub could not deliver to %d", dst);
                finish(h, i, ok, why);
                break;
            }
    }
}

static int client_queue_head(const hub *h)    /* the oldest page waiting for our turn, -1 none */
{
    int i, best = -1;
    for (i = 0; i < HUB_MAX_PAGES; i++)
        if (h->pg[i].used && !h->pg[i].waiting && (best < 0 || h->pg[i].ord < h->pg[best].ord)) best = i;
    return best;
}

/* the job running: 1 when it is finished */
static int job_step(hub *h, job *j)
{
    slot *q = &h->sl[0];
    char s[200];
    if (j->kind == J_MSG) {
        if (h->jstep == 0) { if (msg_start(h, j->a[0], h->c.hub_id, j->a + 1, j->an - 1) != 0) return 1; h->jstep = 1; }
        return msg_step(h);
    }
    if (j->kind == J_TRAIN) {                        /* _client_train: a fresh responder for the hub's probe */
        if (h->jstep == 0) {
            client_drop_links(h);
            if (open_link(h, q, 0) != 0) { lg(h, "hub: training with the hub failed: no responder"); return 1; }
            h->j_until = h->now + h->c.bat_turn_s;
            h->jstep = 1;
            return 0;
        }
        {
            int st = link_state(q);
            if (st == HSL_UP) { h->train_until = 0.0; lg(h, "hub: trained with the hub (both directions)"); return 1; }
            if (st == HSL_FAILED || h->now >= h->j_until) {
                hsl_status x;
                hsl_get(q->lk, &x);
                sprintf(s, "hub: training with the hub failed: %.100s", st == HSL_FAILED ? x.fail_reason : "not settled");
                lg(h, s);
                return 1;
            }
            return 0;
        }
    }
    if (j->kind == J_TURN) {                         /* _client_turn: our page on the link to the hub, then DONE */
        unsigned char a[2], pc[260];
        hsl_status x;
        for (;;) {
            if (h->jstep == 0) {                     /* start */
                h->j_flags = 0; h->j_sent = 0; h->j_page = -1;
                if (link_state(q) != HSL_UP) { h->j_flags = D_NEED_TRAIN; h->j_sent = 0; h->jstep = 9; continue; }
                h->jstep = 1;
            }
            if (h->jstep == 1) {                     /* the next page */
                int p = client_queue_head(h);
                if (p < 0) { h->jstep = 9; continue; }
                if (j->end - h->now < 15.0) { h->j_flags |= D_MORE; h->jstep = 9; continue; }
                hsl_get(q->lk, &x);
                h->j_page = p; h->j_piece = 0; h->j_npieces = n_pieces(h->pg[p].len, x.capacity > 0 ? x.capacity : 249);
                h->jstep = 2;
            }
            if (h->jstep == 2) {                     /* the next frame */
                page *p = &h->pg[h->j_page];
                int n, room;
                char why[160];
                hsl_get(q->lk, &x);
                room = x.capacity > 0 ? x.capacity : 249;
                if (h->j_piece >= h->j_npieces) {    /* the whole page is with the hub */
                    if (p->dst == h->c.hub_id) finish(h, h->j_page, 1, "");
                    else {
                        p->waiting = 1;
                        sprintf(s, "hub: page id=%d with the hub for relay to %d: waiting for its delivery report", p->pid, p->dst);
                        lg(h, s);
                    }
                    h->jstep = 1; continue;
                }
                n = piece(p, p->dst, room, h->j_piece, pc);
                sprintf(s, "hub: page id=%d to=%d frame %dB to the hub", p->pid, p->dst, n); lg(h, s);
                q->sent_done = 0;
                if (hsl_send(q->lk, pc, n, why, (int)sizeof why) != 0) { q->sent_done = 1; q->sent_ok = 0; }
                h->jstep = 3;
                return 0;
            }
            if (h->jstep == 3) {                     /* the frame's ACK, or the retries' end */
                int st;
                if (!q->sent_done) { if (link_state(q) == HSL_UP) return 0; q->sent_ok = 0; }
                if (q->sent_ok) { h->j_sent++; h->j_piece++; h->jstep = 2; continue; }
                finish(h, h->j_page, 0, "no ACK from the hub");
                st = link_state(q);
                if (st != HSL_UP) h->j_flags |= D_NEED_TRAIN;
                h->jstep = 9; continue;
            }
            if (h->jstep == 9) {                     /* DONE */
                a[0] = (unsigned char)h->j_flags; a[1] = (unsigned char)(h->j_sent & 0xFF);
                if (msg_start(h, K_DONE, h->c.hub_id, a, 2) != 0) return 1;
                h->jstep = 10;
                return 0;
            }
            if (h->jstep == 10) return msg_step(h);
            return 1;
        }
    }
    return 1;
}

static void client_poll(hub *h)
{
    int i, best;
    if (h->job_on < 0) {                             /* the earliest due job */
        best = -1;
        for (i = 0; i < NJOB; i++) if (h->jq[i].used && (best < 0 || h->jq[i].at < h->jq[best].at)) best = i;
        if (best >= 0 && h->jq[best].at <= h->now) { h->job_on = best; h->jstep = 0; }
    }
    if (h->job_on >= 0 && job_step(h, &h->jq[h->job_on])) { h->jq[h->job_on].used = 0; h->job_on = -1; }
    if (h->now - h->last_watch >= 2.0) {             /* _run_client: a silent hub */
        double lost = 4.0 * h->c.cycle_s, heard;
        char s[160];
        long nf = 0;
        h->last_watch = h->now;
        /* the hub is heard while any frame from it decodes, a page to another station included: a RobustLink page
           to one station can outlast the timeout below */
        for (i = 0; i < HUB_MAX_NODES; i++)
            if (h->sl[i].used && h->sl[i].lk) { hsl_status st; hsl_get(h->sl[i].lk, &st); nf += st.peer_frames; }
        if (nf != h->hub_frames) { h->hub_frames = nf; h->hub_frames_seen = h->now; }
        heard = h->last_poll > h->beacon_seen ? h->last_poll : h->beacon_seen;
        if (h->hub_frames_seen > heard) heard = h->hub_frames_seen;
        if (3.0 * h->c.turn_s > lost) lost = 3.0 * h->c.turn_s;
        if (lost < h->c.lost_s) lost = h->c.lost_s;
        if (h->registered && heard > 0.0 && h->now - heard > lost) {
            sprintf(s, "hub: nothing from the hub for %.0fs -- unregistered, waiting for its beacon", lost); lg(h, s);
            h->registered = 0; h->join_tries = 0;
            client_drop_links(h);
        }
    }
}

/* ---- hub ---- */

static void hub_msg(hub *h, int kind, int frm, const unsigned char *a, int an)
{
    if (kind == K_JOIN) { if (frm >= 0 && frm < 16) h->joins |= 1 << frm; }
    else if (kind == K_DONE) { h->done_from = frm; h->done_flags = an ? a[0] : 0; }
    else if (kind == K_BACK && an) { if (a[0] == h->back_seq && frm >= 0 && frm < 16) h->backs |= 1 << frm; }
}

/* _send_btab: per carrier the least bits any trained client's hub -> client table allows */
static int send_btab(hub *h)
{
    static int bat[HSW_MAX_CARRIERS], b1[HSW_MAX_CARRIERS];
    unsigned char rle[HSM_MAX_MSG];
    int i, k, nb = 0, n = 0, bits = 0, car = 0, rl;
    hsl_status st;
    hsl_cfg lc;
    char err[200], s[260];
    for (i = 0; i < HUB_MAX_NODES; i++) {
        slot *q = &h->sl[i];
        if (!q->used || !q->trained || link_state(q) != HSL_UP) continue;
        hsl_get(q->lk, &st);
        n = st.n_data;
        hsw_bytes_to_bat(st.my_tx_bat, st.my_tx_len, n, b1);
        for (k = 0; k < n; k++) bat[k] = nb ? (b1[k] < bat[k] ? b1[k] : bat[k]) : b1[k];
        nb++;
    }
    if (!nb) return 0;
    h->btab_len = hsw_bat_to_bytes(bat, n, h->btab, (int)sizeof h->btab);
    for (k = 0; k < n; k++) { bits += bat[k]; if (bat[k] > 0) car++; }
    h->bcast_bits = bits; h->bcast_car = car;
    sprintf(s, "hub: broadcast table over %d clients: %d carriers %d bits%s", nb, car, bits,
            bits < h->c.min_bcast_bits ? " -- too few, broadcasts go unicast" :
            h->c.link.rl_cap ? " -- rate cap robustlink, broadcasts go unicast" : "");
    lg(h, s);
    hsl_free(h->bk); h->bk = 0;
    if (bits >= h->c.min_bcast_bits && !h->c.link.rl_cap) {   /* rate cap robustlink: a table-plane broadcast would pass the cap */                    /* the broadcast sender: frames to 0xF on this table, never listens */
        lc = link_cfg(h, 15, 1);
        lc.bcast_rx = 3;
        h->bio.play = b_play; h->bio.tx_busy = b_busy; h->bio.log = b_log; h->bio.deliver = 0; h->bio.sent = b_sent;
        h->bio.stream = 0; h->bio.tx_pending = 0; h->bio.bcast = 0; h->bio.u = h;
        h->bk = hsl_new(&lc, &h->bio, err, (int)sizeof err);
        if (h->bk && hsl_preset(h->bk, h->btab, h->btab_len, h->btab, h->btab_len, h->now) != 0) { hsl_free(h->bk); h->bk = 0; }
        if (h->bk && h->id_frame) hsl_set_ident_frame(h->bk, h->id_frame, h->id_heard, h->id_u);
        if (h->bk && h->gate) hsl_set_gate(h->bk, h->gate, h->gate_u);
        if (!h->bk) { sprintf(s, "hub: broadcast sender: %.200s", err); lg(h, s); }
    }
    strcpy(h->phase, "data");
    rl = hsw_rle_pack(h->btab, h->btab_len, rle, (int)sizeof rle - 8);
    if (rl <= 0) { lg(h, "hub: broadcast table too long for a message"); return 0; }
    return msg_start(h, K_BTAB, 15, rle, rl) == 0;
}

static int resend_btab(hub *h)
{
    unsigned char rle[HSM_MAX_MSG];
    int rl = hsw_rle_pack(h->btab, h->btab_len, rle, (int)sizeof rle - 8);
    return rl > 0 && msg_start(h, K_BTAB, 15, rle, rl) == 0;
}

static void uni_begin(hub *h, int targets, int ret)
{
    h->uni_targets = targets; h->uni_bad = 0; h->uni_i = 0; h->uni_ret = ret; h->uni_c = -1;
    h->hs = HS_UNI;
}

/* _unicast_page to each target in turn: 1 when all are done (uni_bad = the ones that failed), cur_why the last reason */
static int uni_step(hub *h)
{
    page *p = &h->pg[h->cur];
    char s[200], why[160];
    unsigned char pc[260];
    for (;;) {
        slot *q;
        if (h->uni_c < 0) {                          /* the next target */
            while (h->uni_i < 16 && !(h->uni_targets >> h->uni_i & 1)) h->uni_i++;
            if (h->uni_i >= 16) return 1;
            h->uni_c = h->uni_i++;
            q = slot_of(h, h->uni_c);
            if (!q || !q->trained) {
                sprintf(h->cur_why, "%d is not a registered, trained client", h->uni_c);
                h->uni_bad |= 1 << h->uni_c; h->uni_c = -1; continue;
            }
            if (link_state(q) != HSL_UP) { sprintf(h->cur_why, "no link to %d", h->uni_c); h->uni_bad |= 1 << h->uni_c; h->uni_c = -1; continue; }
            h->uni_piece = 0; h->uni_npieces = n_pieces(p->len, 249); h->uni_ok = -1;
            {
                hsl_status x;
                hsl_get(q->lk, &x);
                if (x.capacity > 0) h->uni_npieces = n_pieces(p->len, x.capacity);
            }
        }
        q = slot_of(h, h->uni_c);
        if (!q) { h->uni_bad |= 1 << h->uni_c; h->uni_c = -1; continue; }
        if (h->uni_ok < 0) {                         /* key the next frame */
            hsl_status x;
            int n;
            if (h->uni_piece >= h->uni_npieces) { h->uni_c = -1; continue; }
            hsl_get(q->lk, &x);
            n = piece(p, p->dst, x.capacity > 0 ? x.capacity : 249, h->uni_piece, pc);
            sprintf(s, "hub: page id=%d frame %dB to %d", p->pid, n, h->uni_c); lg(h, s);
            q->sent_done = 0;
            if (hsl_send(q->lk, pc, n, why, (int)sizeof why) != 0) { q->sent_done = 1; q->sent_ok = 0; }
            h->uni_ok = 0;
            return 0;
        }
        if (!q->sent_done) { if (link_state(q) == HSL_UP) return 0; q->sent_ok = 0; }
        if (q->sent_ok) { h->uni_piece++; h->uni_ok = -1; continue; }
        q->trained = 0;
        sprintf(h->cur_why, "no ACK from %d", h->uni_c);
        h->uni_bad |= 1 << h->uni_c; h->uni_c = -1;
    }
}

static int queue_order(const void *a, const void *b, const hub *h)
{
    long x = h->pg[*(const int *)a].ord, y = h->pg[*(const int *)b].ord;
    return x < y ? -1 : x > y;
}

static void hub_poll_sched(hub *h)
{
    char s[300], m1[64], m2[64];
    int i;
    for (;;) {
        switch (h->hs) {
        case HS_START:
            if (h->now < h->t_start + 1.5) return;
            h->hs = HS_CYCLE;
            break;
        case HS_CYCLE:
            h->cycle++; h->t0 = h->now;
            if (n_clients(h) < h->c.n_nodes - 1) {
                unsigned char a[3];
                strcpy(h->phase, "join");
                h->joins = 0;
                a[0] = (unsigned char)h->c.n_nodes; a[1] = (unsigned char)(h->cycle & 0xFF);
                a[2] = (unsigned char)(F_JOIN_OPEN | (h->c.relay ? F_RELAY : 0));
                if (msg_start(h, K_BEACON, 15, a, 3) != 0) return;
                h->hs = HS_BEACON_TX;
            } else { h->train_i = 0; h->changed = 0; h->hs = HS_TRAIN_NEXT; }
            break;
        case HS_BEACON_TX:
            if (!msg_step(h)) return;
            h->until = h->now + h->c.guard_s + (h->c.n_nodes - 1) * h->slot_s + h->c.decode_s;
            h->hs = HS_BEACON_WAIT;
            break;
        case HS_BEACON_WAIT: {
            int newm = 0;
            if ((h->now < h->until || rx_pending(h) || air_busy(h)) && h->now <= h->until + 20.0) return;
            for (i = 0; i < 16; i++)
                if ((h->joins >> i & 1) && i != h->me && !slot_of(h, i)) {
                    newm |= 1 << i;
                    if (n_clients(h) < h->c.n_nodes - 1) slot_add(h, i);
                }
            {
                int all = 0;
                for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used) all |= 1 << h->sl[i].id;
                mask_str(newm, m1); mask_str(all, m2);
            }
            sprintf(s, "hub: join window closed: new=%s clients=%s", m1, m2); lg(h, s);
            h->train_i = 0; h->changed = 0; h->hs = HS_TRAIN_NEXT;
            break;
        }
        case HS_TRAIN_NEXT: {
            slot *q = 0;
            int best = -1;
            for (i = 0; i < HUB_MAX_NODES; i++)       /* untrained clients in id order, those after train_i */
                if (h->sl[i].used && !h->sl[i].trained && h->sl[i].id >= h->train_i && (best < 0 || h->sl[i].id < h->sl[best].id)) best = i;
            if (best < 0) {
                if (h->changed && send_btab(h)) { h->hs = HS_BTAB_TX; break; }
                h->hs = HS_TURN_START;
                break;
            }
            q = &h->sl[best];
            h->train_i = q->id + 1;
            strcpy(h->phase, "bat");
            drop_link(q);
            if (msg_start(h, K_TRAIN, q->id, 0, 0) != 0) return;
            h->polled = q->id;                        /* the client being trained (HS_TRAIN_*) */
            h->hs = HS_TRAIN_MSG;
            break;
        }
        case HS_TRAIN_MSG: {
            slot *q = slot_of(h, h->polled);
            if (!msg_step(h)) return;
            if (!q || open_link(h, q, 1) != 0) { h->hs = HS_TRAIN_NEXT; break; }
            h->hs = HS_TRAIN_HS;
            break;
        }
        case HS_TRAIN_HS: {
            slot *q = slot_of(h, h->polled);
            int st = q ? link_state(q) : HSL_FAILED;
            if (st == HSL_RUNNING) return;
            if (q && st == HSL_UP) {
                q->trained = 1; q->fails = 0; h->changed = 1;
                sprintf(s, "hub: trained with %d (both directions)", q->id); lg(h, s);
            } else if (q) {
                hsl_status x;
                hsl_get(q->lk, &x);
                sprintf(s, "hub: training with %d failed (%.100s)", q->id, q->lk ? x.fail_reason : "no link"); lg(h, s);
                q->trained = 0; q->fails++;
                drop_link(q);
                if (q->fails >= h->c.miss_limit) {
                    sprintf(s, "hub: training with %d failed %d times -- dropped, join reopens", q->id, q->fails); lg(h, s);
                    slot_del(h, q);
                }
            }
            h->polled = -1;
            h->hs = HS_TRAIN_NEXT;
            break;
        }
        case HS_BTAB_TX:
            if (!msg_step(h)) return;
            h->hs = HS_TURN_START;
            break;
        case HS_TURN_START: {
            int k;
            strcpy(h->phase, "data");
            h->polled = -1; h->n_turn = 0; h->held = 0;
            for (i = 0; i < HUB_MAX_PAGES; i++) if (h->pg[i].used) h->turn_list[h->n_turn++] = i;
            for (i = 1; i < h->n_turn; i++)            /* oldest first */
                for (k = i; k > 0 && queue_order(&h->turn_list[k], &h->turn_list[k - 1], h) < 0; k--) {
                    int t = h->turn_list[k]; h->turn_list[k] = h->turn_list[k - 1]; h->turn_list[k - 1] = t;
                }
            h->short_handed = popcount(trained_mask(h)) < h->c.n_nodes - 1;
            h->turn_i = 0;
            h->hs = HS_TURN_NEXT;
            break;
        }
        case HS_TURN_NEXT: {
            page *p;
            if (h->turn_i >= h->n_turn) {
                if (h->held) {
                    sprintf(s, "hub: %d broadcast page(s) held: %d of %d stations trained", h->held, popcount(trained_mask(h)),
                            h->c.n_nodes - 1);
                    lg(h, s);
                }
                h->poll_i = 0; h->hs = HS_POLL_NEXT;
                break;
            }
            h->cur = h->turn_list[h->turn_i++];
            p = &h->pg[h->cur];
            if (!p->used) { h->cur = -1; break; }
            if (p->dst == 15 && h->short_handed && h->now - p->t < h->c.page_timeout_s / 2.0) { h->held++; h->cur = -1; break; }
            h->cur_ok = 0; h->cur_why[0] = 0;
            if (p->dst == 15) h->hs = HS_BC_START;
            else uni_begin(h, 1 << p->dst, UR_PAGE);
            break;
        }
        case HS_UNI:
            if (!uni_step(h)) return;
            if (h->uni_ret == UR_PAGE) { h->cur_ok = h->uni_bad == 0; if (h->cur_ok) h->cur_why[0] = 0; h->hs = HS_PAGE_DONE; }
            else if (h->uni_ret == UR_BC_FALLBACK) {
                int cl = h->bc_clients;
                if (h->uni_bad) { mask_str(h->uni_bad, m1); sprintf(h->cur_why, "unicast fallback missed %s", m1); h->cur_ok = 0; }
                else if (popcount(cl) < h->c.n_nodes - 1) { sprintf(h->cur_why, "reached %d of %d stations", popcount(cl), h->c.n_nodes - 1); h->cur_ok = 0; }
                else { h->cur_ok = 1; h->cur_why[0] = 0; }
                h->hs = HS_PAGE_DONE;
            } else {                                  /* UR_BC_MISSING */
                if (h->uni_bad) { mask_str(h->uni_bad, m1); sprintf(h->cur_why, "no broadcast ACK and no unicast to %s", m1); h->cur_ok = 0; h->hs = HS_PAGE_DONE; }
                else {
                    mask_str(h->bc_missing, m1);
                    sprintf(s, "hub: broadcast id=%d completed by unicast to %s", h->pg[h->cur].pid, m1); lg(h, s);
                    h->bc_missing = 0;
                    h->hs = HS_BC_FINISH;
                }
            }
            break;
        case HS_PAGE_DONE: {
            page *p = &h->pg[h->cur];
            if (p->local) { finish(h, h->cur, h->cur_ok, h->cur_why); h->cur = -1; h->hs = HS_TURN_NEXT; break; }
            if (h->cur_ok) h->relay_ok++; else h->relay_fail++;
            sprintf(s, "hub: relay id=%d %d->%d %s%s%.120s%s", p->pid, p->origin, p->dst, h->cur_ok ? "DELIVERED" : "FAILED",
                    h->cur_ok ? "" : " (", h->cur_ok ? "" : h->cur_why, h->cur_ok ? "" : ")");
            lg(h, s);
            if (slot_of(h, p->origin)) {
                unsigned char a[4];
                a[0] = (unsigned char)p->pid; a[1] = (unsigned char)(p->dst & 0xFF); a[2] = (unsigned char)h->cur_ok; a[3] = 0;
                if (msg_start(h, K_DLVR, p->origin, a, 4) == 0) { page_drop(h, h->cur); h->cur = -1; h->hs = HS_DLVR_TX; break; }
            }
            page_drop(h, h->cur); h->cur = -1;
            h->hs = HS_TURN_NEXT;
            break;
        }
        case HS_DLVR_TX:
            if (!msg_step(h)) return;
            h->hs = HS_TURN_NEXT;
            break;
        case HS_BC_START:
            h->bc_clients = trained_mask(h);
            if (!h->bc_clients) { strcpy(h->cur_why, "no trained clients"); h->cur_ok = 0; h->hs = HS_PAGE_DONE; break; }
            if (!h->bk || h->bcast_bits < h->c.min_bcast_bits) { uni_begin(h, h->bc_clients, UR_BC_FALLBACK); break; }
            h->bc_missing = 0; h->bc_piece = 0; h->bc_npieces = n_pieces(h->pg[h->cur].len, BCAST_ROOM);
            h->hs = HS_BC_PIECE;
            break;
        case HS_BC_PIECE:
            if (h->bc_piece >= h->bc_npieces) {
                if (h->bc_missing) { uni_begin(h, h->bc_missing, UR_BC_MISSING); break; }
                h->hs = HS_BC_FINISH;
                break;
            }
            h->bseq = (h->bseq + 1) & 0xFF;
            h->back_seq = h->bseq; h->backs = 0;
            h->bc_want = h->bc_clients; h->bc_attempt = 0;
            h->hs = HS_BC_ATTEMPT;
            break;
        case HS_BC_ATTEMPT:
            if (h->bc_attempt == h->c.bcast_retries && h->btab_len > 0 && resend_btab(h)) { h->hs = HS_BC_BTAB; break; }
            h->hs = HS_BC_KEY; h->bk_sent = -1;
            break;
        case HS_BC_BTAB:
            if (!msg_step(h)) return;
            h->hs = HS_BC_KEY; h->bk_sent = -1;
            break;
        case HS_BC_KEY:
            if (h->bk_sent == -1) {                   /* key the frame once */
                unsigned char pc[260];
                char why[160];
                page *p = &h->pg[h->cur];
                int n = piece(p, 15, BCAST_ROOM, h->bc_piece, pc);
                h->bcast_tx++;
                mask_str(h->bc_want, m1);
                sprintf(s, "hub: broadcast id=%d seq=%d %dB attempt %d waiting for %s", p->pid, h->back_seq, n, h->bc_attempt + 1, m1);
                lg(h, s);
                h->bk_sent = 0;
                if (!h->bk || hsl_send_once(h->bk, h->back_seq, 0, pc, n, why, (int)sizeof why) != 0) {
                    sprintf(s, "hub: broadcast frame refused: %.120s", h->bk ? why : "no broadcast sender"); lg(h, s);
                    h->bk_sent = 1;
                }
                return;
            }
            if (!h->bk_sent) return;
            h->until = h->now + h->c.decode_s + h->c.guard_s + (h->c.n_nodes - 1) * h->slot_s + 3.0;
            h->hs = HS_BC_WAIT;
            break;
        case HS_BC_WAIT: {
            int got = h->backs;
            page *p = &h->pg[h->cur];
            if (!((h->bc_want & ~got) == 0 && !rx_pending(h))
                && !(h->now > h->until && !rx_pending(h) && !air_busy(h)) && !(h->now > h->until + 30.0)) return;
            h->bc_want &= ~h->backs;
            if (h->bc_want && h->bc_attempt < h->c.bcast_retries) { h->bc_attempt++; h->hs = HS_BC_ATTEMPT; break; }
            mask_str(h->bc_clients & ~h->bc_want, m1); mask_str(h->bc_want, m2);
            sprintf(s, "hub: broadcast id=%d seq=%d acked by %s%s%s", p->pid, h->back_seq, m1, h->bc_want ? ", missing " : "", h->bc_want ? m2 : "");
            lg(h, s);
            h->bc_missing |= h->bc_want;
            h->bc_piece++;
            h->hs = HS_BC_PIECE;
            break;
        }
        case HS_BC_FINISH:
            if (popcount(h->bc_clients) < h->c.n_nodes - 1) {
                sprintf(h->cur_why, "reached %d of %d stations", popcount(h->bc_clients), h->c.n_nodes - 1); h->cur_ok = 0;
            } else { h->cur_ok = 1; h->cur_why[0] = 0; }
            h->hs = HS_PAGE_DONE;
            break;
        case HS_POLL_NEXT: {
            int best = -1;
            unsigned char a[2];
            int turn10 = (int)(h->c.turn_s * 10.0);
            for (i = 0; i < HUB_MAX_NODES; i++)
                if (h->sl[i].used && h->sl[i].trained && h->sl[i].id >= h->poll_i && (best < 0 || h->sl[i].id < h->sl[best].id)) best = i;
            if (best < 0) { strcpy(h->phase, "idle"); h->hs = HS_IDLE; break; }
            h->poll_i = h->sl[best].id + 1;
            strcpy(h->phase, "data");
            h->polled = h->sl[best].id; h->done_from = -1;
            a[0] = (unsigned char)(turn10 >> 8 & 0xFF); a[1] = (unsigned char)(turn10 & 0xFF);
            if (msg_start(h, K_POLL, h->polled, a, 2) != 0) return;
            h->hs = HS_POLL_TX;
            break;
        }
        case HS_POLL_TX: {
            slot *q = slot_of(h, h->polled);
            hsl_status x;
            if (!msg_step(h)) return;
            h->a0 = 0.0;
            if (q && q->lk) { hsl_get(q->lk, &x); h->a0 = x.last_activity; }
            h->until = h->now + h->c.turn_s + h->c.decode_s + h->c.guard_s + 5.0;
            h->hs = HS_POLL_WAIT;
            break;
        }
        case HS_POLL_WAIT: {
            slot *q = slot_of(h, h->polled);
            int got = h->done_from == h->polled, active = 0, drop = 0;
            if (!got && h->now < h->until) return;
            if (q) {
                hsl_status x;
                if (q->lk) { hsl_get(q->lk, &x); active = x.last_activity > h->a0; }
                if (!got && !active) {
                    q->missed++;
                    sprintf(s, "hub: no answer from %d to its poll (%d/%d)", q->id, q->missed, h->c.miss_limit); lg(h, s);
                    if (q->missed >= h->c.miss_limit) {
                        sprintf(s, "hub: %d dropped after %d silent polls -- join reopens", q->id, h->c.miss_limit); lg(h, s);
                        drop = 1;
                    }
                } else {
                    q->missed = 0;
                    if (got && (h->done_flags & D_NEED_TRAIN)) { q->trained = 0; sprintf(s, "hub: %d asks to be trained again", q->id); lg(h, s); }
                }
                if (drop) slot_del(h, q);
            }
            h->polled = -1;
            h->hs = HS_POLL_NEXT;
            break;
        }
        case HS_IDLE:
            if (h->now - h->t0 < h->c.cycle_s) return;
            h->hs = HS_CYCLE;
            break;
        default:
            return;
        }
    }
}

void hub_poll(hub *h, double now)
{
    int i;
    char s[200];
    if (!h->started) return;
    h->now = now;
    if (h->c.link.power_save) { if (h->due_a >= 0) decode_burst(h); }
    else { h->due_a = h->due_b = -1; gf_listen(h); }
    for (i = 0; i < HUB_MAX_NODES; i++) if (h->sl[i].used && h->sl[i].lk) hsl_poll(h->sl[i].lk, now);
    if (h->bk) hsl_poll(h->bk, now);
    for (i = 0; i < HUB_MAX_PAGES; i++) {            /* send_page's wait: a host page not done within the timeout */
        page *p = &h->pg[i];
        if (p->used && p->local && now - p->t > h->c.page_timeout_s && i != h->cur && !(h->job_on >= 0 && h->j_page == i)) {
            sprintf(s, "hub: page id=%d to=%d timed out after %.0fs", p->pid, p->dst, h->c.page_timeout_s); lg(h, s);
            page_drop(h, i);
            if (h->io.link.sent) h->io.link.sent(h->io.link.u, 0);
        }
    }
    if (h->is_hub) hub_poll_sched(h);
    else client_poll(h);
}

int hub_send(hub *h, int dst, const unsigned char *d, int n, double now, char *why, int whylen)
{
    return hub_send_from(h, -1, dst, d, n, now, why, whylen);
}

int hub_send_from(hub *h, int origin, int dst, const unsigned char *d, int n, double now, char *why, int whylen)
{
    char e[160], s[160];
    int from = origin >= 0 && origin <= 14 && origin != h->me && !slot_of(h, origin) ? origin : h->me;
    int i;
    e[0] = 0;
    h->now = now;
    if (origin >= 0 && from != origin) {
        h->origin_refused_tx++;
        sprintf(s, "hub: bridged page claims origin %d, a node of this cell or no station id -- sent as %d", origin, from); lg(h, s);
    }
    {
        int nl = 0;
        for (i = 0; i < HUB_MAX_PAGES; i++) if (h->pg[i].used && h->pg[i].local) nl++;
        if (n < 0 || n > HUB_MAX_PAGE) sprintf(e, "page of %d B (0..%d)", n, HUB_MAX_PAGE);
        else if (nl >= HUB_MAX_LOCAL) sprintf(e, "a page is still in progress: %d of ours waiting", nl);
    }
    if (e[0]) { /* refused above */ }
    else if (!h->is_hub && dst != h->c.hub_id && !h->c.relay) {
        sprintf(s, "hub: page to %d refused -- topology hub (no relay): a client sends to the hub only", dst); lg(h, s);
        sprintf(e, "topology hub (no relay): a client sends to the hub only");
    } else if (h->is_hub && dst == h->me) { lg(h, "hub: page to ourselves refused"); strcpy(e, "a page to ourselves"); }
    if (!e[0]) {
        int pid = next_pid(h);
        if (page_add(h, from, dst, pid, d, n, 1) < 0) strcpy(e, "page store full");
        else if (from != h->me) { sprintf(s, "hub: page queued id=%d to=%d %dB for node %d", pid, dst, n, from); lg(h, s); }
        else { sprintf(s, "hub: page queued id=%d to=%d %dB", pid, dst, n); lg(h, s); }
    }
    if (why && whylen > 0) { strncpy(why, e, (size_t)whylen - 1); why[whylen - 1] = 0; }
    return e[0] ? -1 : 0;
}

void hub_get(const hub *h, hub_status *s)
{
    int i;
    memset(s, 0, sizeof *s);
    s->is_hub = h->is_hub; s->registered = h->registered; s->cycle = h->cycle; s->bcast_bits = h->bcast_bits;
    strcpy(s->phase, h->is_hub ? h->phase : (h->registered ? "data" : "listen"));
    for (i = 0; i < HUB_MAX_NODES; i++)
        if (h->sl[i].used) {
            if (h->is_hub) { s->client[s->n_clients] = h->sl[i].id; s->trained[s->n_clients] = h->sl[i].trained; s->n_clients++; }
            else s->link_state = link_state(&h->sl[i]);
        }
    if (h->is_hub) s->link_state = -1;
    for (i = 0; i < HUB_MAX_PAGES; i++)
        if (h->pg[i].used) { if (h->pg[i].waiting) s->waiting++; else s->held++; if (h->pg[i].local) s->pending = 1; }
    s->tx_msgs = h->tx_msgs; s->rx_msgs = h->rx_msgs; s->page_ok = h->page_ok; s->page_fail = h->page_fail;
    s->page_rx = h->page_rx; s->relay_in = h->relay_in; s->relay_ok = h->relay_ok; s->relay_fail = h->relay_fail;
    s->bcast_tx = h->bcast_tx; s->overheard = h->overheard; s->msg_air_s = h->msg_air_s; s->slot_s = h->slot_s;
    s->origin_refused_rx = h->origin_refused_rx; s->origin_refused_tx = h->origin_refused_tx;
}
