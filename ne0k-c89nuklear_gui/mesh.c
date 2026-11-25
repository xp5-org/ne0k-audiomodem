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
#define STAGGER_MOD    16
#define KEEP_S         20.0      /* receive ring                                                              */
#define MAX_MSG_S      12.0      /* longest stretch one message decode looks at                               */
#define BURST_END_S    0.8       /* mesh_rx: quiet that closes a burst                                        */
#define MSG_PRE_S      1.5       /* the decode looks this far back (the gate opens late on a slow ramp)       */
#define POST_S         0.3
#define BUSY_S         0.6       /* carrier sense: a loud block this recently                                 */
#define KEEPER_S       2.0
#define AMB_N          400
#define KEYUP_TONE_HZ  1000.0
#define ANSWER_BEACON_S 1.0      /* a new neighbour's beacon is answered this long after, plus 0.25 s per id     */
#define ANSWER_HOLD_S  7.0       /* an initiator starts no handshake this soon after its own beacon ends: the     */
                                 /* peer's answer has begun by then (1 s + 15 * 0.25 s + ~2 s decode)            */
#define PI             3.14159265358979323846

struct msh {
    msh_cfg c;
    hsl_io  io, lio;             /* the caller's, and the one the link gets (this node in front)              */
    int     fs;
    hsl    *lk;
    int     peer, initiator, links_made;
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
};

static void lg(msh *m, const char *s) { if (m->io.log) m->io.log(m->io.u, s); }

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
}

/* link io: the node sits in front of deliver / sent */
static int  l_play(void *u, const float *x, long n, int id) { msh *m = (msh *)u; return m->io.play(m->io.u, x, n, id); }
static int  l_busy(void *u) { msh *m = (msh *)u; return m->io.tx_busy(m->io.u); }
static void l_log(void *u, const char *s)
{
    msh *m = (msh *)u;
    char o[300];
    sprintf(o, "ofdm[%d] %.280s", m->peer, s);
    lg(m, o);
}
static void l_deliver(void *u, const unsigned char *d, int n, int seq, double evm)
{
    msh *m = (msh *)u;
    char o[80];
    m->rx_count++;
    sprintf(o, "ofdm rx %dB from %d", n, m->peer);
    lg(m, o);
    if (m->io.deliver) m->io.deliver(m->io.u, d, n, seq, evm);
}
static void l_sent(void *u, int ok)
{
    msh *m = (msh *)u;
    m->sending = 0;
    if (ok) m->tx_count++;
    if (m->io.sent) m->io.sent(m->io.u, ok);
}
static int  l_stream(void *u, const float *x, long n) { msh *m = (msh *)u; return m->io.stream ? m->io.stream(m->io.u, x, n) : -1; }
static long l_pending(void *u) { msh *m = (msh *)u; return m->io.tx_pending ? m->io.tx_pending(m->io.u) : 0; }

msh *msh_new(const msh_cfg *c, const hsl_io *io, char *err, int errlen)
{
    msh *m = (msh *)calloc(1, sizeof *m);
    hsm_cfg mc;
    hsp *pr;
    char e[200];
    e[0] = 0;
    if (!m) { strcpy(e, "out of memory"); goto fail; }
    m->c = *c; m->io = *io; m->fs = c->link.probe.fs;
    m->lio.play = l_play; m->lio.tx_busy = l_busy; m->lio.log = l_log; m->lio.deliver = l_deliver; m->lio.sent = l_sent;
    m->lio.stream = l_stream; m->lio.tx_pending = l_pending; m->lio.u = m;
    hsm_defaults(&mc);                    /* make_msg_audio(fs, MSG_BEACON, 0, body, (freq_lo, freq_hi))                  */
    mc.fs = m->fs; mc.pilot_spacing = c->link.probe.pilot_spacing; mc.cp_ratio = c->link.probe.cp_ratio;
    mc.f_lo = c->link.probe.f_lo; mc.f_hi = c->link.probe.f_hi;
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
    hsp_free(pr);
    m->keep = (long)(KEEP_S * m->fs);
    m->ring = (float *)calloc((size_t)m->keep, sizeof(float));
    m->lin = (double *)malloc(sizeof(double) * (size_t)m->lin_cap);
    if (!m->ring || !m->lin) { strcpy(e, "out of memory"); goto fail; }
    m->win = m->fs / 20;
    m->thr_db = c->link.carrier_db; m->margin_db = c->link.carrier_margin_db;
    m->beacon_end = -1e9;
    m->last_loud = -1; m->burst_a = m->burst_b = -1; m->due_a = m->due_b = -1;
    m->rs = c->seed ? c->seed : 0xBEAC04UL ^ (unsigned long)c->node_id;
    return m;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    msh_free(m);
    return 0;
}

void msh_free(msh *m)
{
    if (!m) return;
    hsl_free(m->lk); hsm_free(m->ms);
    free(m->ring); free(m->lin); free(m->pend);
    free(m);
}

hsl *msh_link(msh *m) { return m->lk; }

void msh_start(msh *m, double now)
{
    char s[120];
    m->t0 = now; m->started = 1;
    /* Rechirp: an id-proportional first beacon plus a random listen window */
    m->next_beacon = now + (m->c.node_id % STAGGER_MOD) * 1.0 + urand(m) * m->c.first_beacon_s;
    m->next_keep = now + KEEPER_S;
    sprintf(s, "mesh node %d started (ofdm_only, beacons %s)", m->c.node_id, m->c.beacon ? "on" : "off");
    lg(m, s);
}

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
    if (m->lk) hsl_feed(m->lk, x, n, muted);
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
    if (fresh && m->c.beacon) {                   /* _answer_beacon: it may not have heard ours, answer once */
        double at = now + ANSWER_BEACON_S + (m->c.node_id % STAGGER_MOD) * 0.25;
        m->beacon_owed = 1;
        if (at < m->next_beacon) m->next_beacon = at;
    }
}

static void decode_burst(msh *m, double now)
{
    long a = m->due_a - (long)(MSG_PRE_S * m->fs), b = m->due_b + (long)(POST_S * m->fs), i;
    unsigned char out[HSM_MAX_MSG + 8];
    hsm_rx_info inf;
    int len;
    m->due_a = m->due_b = -1;
    m->bursts++;
    if (b > m->n) b = m->n;
    if (a < m->n - m->keep) a = m->n - m->keep;
    if (a < 0) a = 0;
    if (b - a > m->lin_cap) a = b - m->lin_cap;
    if (b - a < m->win) return;
    for (i = a; i < b; i++) m->lin[i - a] = m->ring[i % m->keep];
    len = hsm_rx(m->ms, m->lin, b - a, 1, out, (int)sizeof out, &inf);
    if (len <= 0) return;
    m->msgs++;
    {
        int mt;
        unsigned pf;
        const unsigned char *body;
        int bl;
        if (hsm_unpack(out, len, &mt, &pf, &body, &bl) != 0) return;
        if (mt == MSG_BEACON && bl >= 1 && body[0] != m->c.node_id) heard(m, body[0], now);
    }
}

int msh_best_neighbor(const msh *m, double now)
{
    int i;
    for (i = 0; i < m->n_nb; i++)                 /* all OFDM beacons are 0 dB: the first heard wins */
        if (now - m->nb_t[i] < 3.0 * m->c.beacon_max_s) return m->nb_id[i];
    return 0;
}

static int link_state(const msh *m)
{
    hsl_status q;
    if (!m->lk) return -1;
    hsl_get(m->lk, &q);
    return q.state;
}

/* _channel_busy: a burst on the air, our TX draining, or a handshake of ours past its listening start */
static int channel_busy(msh *m)
{
    if (m->io.tx_busy && m->io.tx_busy(m->io.u)) return 1;
    if (!m->c.link.ignore_busy && m->last_loud >= 0 && m->n - m->last_loud < (long)(BUSY_S * m->fs)) return 1;
    if (m->lk) {
        hsl_status q;
        hsl_get(m->lk, &q);
        if (q.state == HSL_RUNNING && (m->initiator || q.n_probe_rx > 0)) return 1;
    }
    return 0;
}

static void send_beacon(msh *m)
{
    unsigned char msg[16], body[1];
    double *d;
    float *x;
    long n, nl = 0, i;
    int ml, G, clamped = 0;
    double pk = 0.0;
    char s[120];
    m->beacon_owed = 0;                           /* never hold the handshake on a beacon that cannot go out */
    body[0] = (unsigned char)m->c.node_id;
    ml = hsm_pack(MSG_BEACON, 0, body, 1, msg, (int)sizeof msg);
    G = hsm_groups_for(m->ms, MSG_BEACON, 0, 0);
    n = ml > 0 ? hsm_tx_len(m->ms, ml, G) : -1;
    if (n <= 0) { lg(m, "OFDM beacon tx failed: encode"); return; }
    d = (double *)malloc(sizeof(double) * (size_t)n);
    if (!d || hsm_tx_build(m->ms, msg, ml, G, d, n) != n) { free(d); lg(m, "OFDM beacon tx failed: encode"); return; }
    hsm_scale_tx(d, n, m->c.link.amplitude, m->probe_ratio, 0, &clamped);
    if (m->c.link.keyup_tone && m->c.link.keyup_lead_s > 0.0) nl = (long)(m->c.link.keyup_lead_s * m->fs);
    x = (float *)malloc(sizeof(float) * (size_t)(nl + n));
    if (!x) { free(d); return; }
    for (i = 0; i < n; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    for (i = 0; i < nl; i++) x[i] = (float)(pk * sin(2.0 * PI * KEYUP_TONE_HZ * i / m->fs));
    for (i = 0; i < n; i++) x[nl + i] = (float)d[i];
    free(d);
    if (m->io.play(m->io.u, x, nl + n, 0) == 0) {
        m->beacon_end = m->now + (double)(nl + n) / m->fs;
        m->beacons_tx++;
        sprintf(s, "tx OFDM beacon (%.1f s, G=%d)", (double)(nl + n) / m->fs, G);
        lg(m, s);
    } else lg(m, "OFDM beacon tx failed: TX not ready");
    free(x);
}

static void drop_link(msh *m)
{
    hsl_free(m->lk); m->lk = 0; m->peer = 0; m->sending = 0;
}

static void keeper(msh *m, double now)
{
    int dst = m->c.mesh_dst ? m->c.mesh_dst : msh_best_neighbor(m, now), init, st = link_state(m);
    char s[160], err[200];
    hsl_cfg lc;
    if (!dst && m->c.rx_host) { dst = m->c.rx_host; init = 0; }     /* _listen_rx_host: wait for the ring peer */
    else init = m->c.role < 0 ? m->c.node_id < dst : m->c.role;
    if (st == HSL_FAILED) {
        hsl_status q;
        hsl_get(m->lk, &q);
        sprintf(s, "closing idle/failed link to %d (%.60s)", m->peer, q.fail_reason);
        lg(m, s);
        if (m->sending && m->io.sent) m->io.sent(m->io.u, 0);
        drop_link(m);
        st = -1;
    }
    if (!dst || (!m->c.auto_link && !m->pend)) return;
    if (st >= 0 && m->peer == dst) return;
    if (st >= 0) {                                /* the destination moved on: one link per node */
        sprintf(s, "link to %d dropped: the destination is now %d", m->peer, dst);
        lg(m, s);
        if (m->sending && m->io.sent) m->io.sent(m->io.u, 0);
        drop_link(m);
    }
    if (init && (m->beacon_owed || now < m->beacon_end + ANSWER_HOLD_S))
        return;                                   /* _hs_hold: the peer may not have heard us, or is answering our beacon */
    if (init && channel_busy(m)) return;          /* _hs_gate: the initiator starts on a quiet channel */
    lc = m->c.link;
    lc.initiator = init; lc.mode = HSL_MODE_ARQ; lc.sender = 2;
    lc.node_id = m->c.node_id; lc.peer_id = dst;
    if (lc.ack_wait_s < MSH_ACK_WAIT_S) lc.ack_wait_s = MSH_ACK_WAIT_S;
    m->peer = dst; m->initiator = init;
    m->lk = hsl_new(&lc, &m->lio, err, (int)sizeof err);
    if (!m->lk) { sprintf(s, "auto link to %d: %.120s", dst, err); lg(m, s); m->peer = 0; return; }
    m->links_made++;
    sprintf(s, "auto link to %d: %s", dst, init ? "initiator, handshaking" : "responder, listening");
    lg(m, s);
    hsl_start(m->lk, now);
}

void msh_poll(msh *m, double now)
{
    int st;
    if (!m->started) return;
    m->now = now;
    if (m->due_a >= 0) decode_burst(m, now);
    if (m->lk) hsl_poll(m->lk, now);
    if (now >= m->next_keep) { m->next_keep = now + KEEPER_S; keeper(m, now); }
    st = link_state(m);
    if (m->pend) {
        char why[160], s[220];
        if (st == HSL_UP && !m->sending) {
            if (hsl_send(m->lk, m->pend, m->pend_n, why, (int)sizeof why) == 0) m->sending = 1;
            else { sprintf(s, "ofdm send: %.150s", why); lg(m, s); if (m->io.sent) m->io.sent(m->io.u, 0); }
            free(m->pend); m->pend = 0;
        } else if (now - m->pend_t > m->c.link.hs_timeout_s) {
            sprintf(s, "ofdm send: the link to %d did not come up within %.0fs", m->peer, m->c.link.hs_timeout_s);
            lg(m, s);
            free(m->pend); m->pend = 0;
            if (m->io.sent) m->io.sent(m->io.u, 0);
        }
    }
    if (m->c.beacon && now >= m->next_beacon && !channel_busy(m)) {
        m->next_beacon = now + m->c.beacon_max_s * (0.7 + 0.3 * urand(m));
        send_beacon(m);
    }
}

int msh_send(msh *m, const unsigned char *d, int n, double now, char *why, int whylen)
{
    char e[160];
    e[0] = 0;
    if (n <= 0 || n > HSL_MAX_SEND) sprintf(e, "payload of %d B (1..%d)", n, HSL_MAX_SEND);
    else if (m->pend || m->sending) strcpy(e, "a send is still in progress");
    else if (!m->c.mesh_dst && !msh_best_neighbor(m, now) && !m->lk) strcpy(e, "no mesh neighbour heard yet");
    if (e[0]) { if (why && whylen > 0) { strncpy(why, e, (size_t)whylen - 1); why[whylen - 1] = 0; } return -1; }
    m->pend = (unsigned char *)malloc((size_t)n);
    if (!m->pend) { if (why && whylen > 0) strncpy(why, "out of memory", (size_t)whylen); return -1; }
    memcpy(m->pend, d, (size_t)n); m->pend_n = n; m->pend_t = now;
    msh_poll(m, now);
    return 0;
}

void msh_get(const msh *m, double now, msh_status *s)
{
    int i;
    memset(s, 0, sizeof *s);
    s->n_nb = m->n_nb;
    for (i = 0; i < m->n_nb; i++) { s->nb_id[i] = m->nb_id[i]; s->nb_t[i] = m->nb_t[i]; }
    s->beacons_tx = m->beacons_tx; s->beacons_rx = m->beacons_rx; s->bursts = m->bursts; s->msgs = m->msgs;
    s->peer = m->peer; s->link_state = link_state(m); s->initiator = m->initiator; s->links_made = m->links_made;
    s->tx_count = m->tx_count; s->rx_count = m->rx_count; s->pending = m->pend != 0 || m->sending;
    s->next_beacon_in = m->next_beacon - now;
}
