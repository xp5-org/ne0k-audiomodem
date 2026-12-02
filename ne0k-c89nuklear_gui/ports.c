/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ports.c -- one node on several channels and devices at once; see ports.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ports.h"
#include "iq_link.h"
#include "hs_wire.h"
#include "bond.h"

/* the port keys this file builds at run time, key() and iso(), for gen_keys_read.sh */
/* KEYS_READ_BY: ports.p1_enabled ports.p1_rx ports.p1_tx ports.p1_topology ports.p1_link_type ports.p1_role
   KEYS_READ_BY: ports.p1_node_id ports.p1_peer_id ports.p1_hub_id ports.p2_enabled ports.p2_rx ports.p2_tx
   KEYS_READ_BY: ports.p2_topology ports.p2_link_type ports.p2_role ports.p2_node_id ports.p2_peer_id ports.p2_hub_id
   KEYS_READ_BY: ports.p3_enabled ports.p3_rx ports.p3_tx ports.p3_topology ports.p3_link_type ports.p3_role
   KEYS_READ_BY: ports.p3_node_id ports.p3_peer_id ports.p3_hub_id ports.iso_01 ports.iso_02 ports.iso_03
   KEYS_READ_BY: ports.iso_12 ports.iso_13 ports.iso_23
   KEYS_READ_BY: ports.backbone_port ports.bridge
   KEYS_READ_BY: bond.enabled bond.p1_leg bond.p2_leg bond.p3_leg bond.peer_id bond.spread bond.seg_bytes bond.arq
   KEYS_READ_BY: bond.ack_wait_s bond.retries bond.hold_s bond.leg_bits bond.max_msg_bytes bond.tx_queue_msgs
   KEYS_READ_BY: bond.rx_msgs */

#define RXB      8192           /* samples a read */
#define DUP_N    64
#define DUP_S    60.0
#define HOT_DB   10.0           /* a block this far over the floor is a burst heard: turns */
#define HOT_S    0.5

enum { XK_P2P, XK_MESH, XK_HUB, XK_CX };

typedef struct {
    int on, k, kind, last;
    const aio_ops *A;
    hsl *hk;
    msh *mk;
    hub *bk;
    iql *qk;
    float *fi, *fq;
    double hot_until, floor_db, own_until;
    int have_floor, node, peer, hub_id, bplane;   /* bplane: a mesh port on the broadcast plane */
    int leg;                                      /* Settings > Link bond: BOND_LEG_TX / RX, or off */
    long rx_msgs, tx_frames;
    char status[120];
} xport;

static xport X[AIO_PORTS];
static ports_host H;
static int have_host;
static double g_now;
static struct { unsigned long h; double t; } dup[DUP_N];
static bond *BD;                                  /* Settings > Link bond over the ports that are its legs */
static int dup_i;

static double mono(void) { if (have_host && H.now) g_now = H.now(); return g_now; }

static const char *key(int k, const char *f)
{
    static char b[4][64];
    static int i;
    i = (i + 1) & 3;
    sprintf(b[i], "ports.p%d_%s", k, f);
    return b[i];
}
static int on_bool(const char *v) { return !strcmp(v, "True") || !strcmp(v, "true") || !strcmp(v, "1"); }
/* port k's part in Settings > Link bond: BOND_LEG_TX, BOND_LEG_RX, 0 */
static int bond_leg(int k)
{
    char kk[24];
    const char *v;
    if (!have_host || k < 1 || k > BOND_LEGS || !on_bool(H.sv("bond.enabled", "False"))) return 0;
    sprintf(kk, "bond.p%d_leg", k);
    v = H.sv(kk, "off");
    return !strcmp(v, "tx") ? BOND_LEG_TX : !strcmp(v, "rx") ? BOND_LEG_RX : 0;
}
static int leg_bits(void)
{
    int b = (int)H.num("bond.leg_bits");
    return b == 1 || b == 2 || b == 3 || b == 4 || b == 6 ? b : 2;
}

static void plog(int k, const char *s)
{
    char m[400];
    sprintf(m, "port %d: %.380s", k, s);
    if (H.log) H.log(m);
}

void ports_init(const ports_host *h) { H = *h; have_host = 1; }

int ports_on(int k)
{
    if (k == 0) return aio_port_ops(0)->is_open();
    return k > 0 && k < AIO_PORTS && X[k].on;
}

/* ---- isolation, ports.iso_AB */
static int iso(int a, int b)
{
    char kk[32];
    const char *v;
    if (a == b || !have_host) return 0;
    if (a > 0 && b > 0 && X[a].leg && X[b].leg) return 0;   /* bond legs: each on its own frequency, full duplex */
    sprintf(kk, "ports.iso_%d%d", a < b ? a : b, a < b ? b : a);
    v = H.sv(kk, "mute");
    return !strcmp(v, "turns") ? 2 : !strcmp(v, "independent") ? 0 : 1;
}
static int tx_active(int j)
{
    if (j == 0) return aio_port_ops(0)->is_open() && aio_port_ops(0)->tx_pending() > 0;
    return X[j].on && (X[j].A->tx_pending() > 0 || X[j].own_until > g_now);
}
int ports_tx_active(int k) { return have_host && k >= 0 && k < AIO_PORTS ? tx_active(k) : 0; }

static int rx_hot(int j)
{
    if (j == 0) return H.rx_busy0 ? H.rx_busy0() : 0;
    return X[j].on && X[j].hot_until > g_now;
}
int ports_rx_muted(int k)
{
    int j;
    for (j = 0; j < AIO_PORTS; j++) if (j != k && ports_on(j) && iso(k, j) >= 1 && tx_active(j)) return 1;
    return 0;
}
int ports_tx_blocked(int k)
{
    int j;
    for (j = 0; j < AIO_PORTS; j++) if (j != k && ports_on(j) && iso(k, j) == 2 && (tx_active(j) || rx_hot(j))) return 1;
    return 0;
}

/* ---- the link's callbacks, u = the port */
static int x_play(void *u, const float *x, long n, int ident)
{
    xport *p = (xport *)u;
    double w;
    char why[200];
    (void)ident;
    if (!p->on) return -1;
    if (ports_tx_blocked(p->k)) return 1;
    if (!p->A->tx_clearance((double)n / p->A->rate(), &w, why, (int)sizeof why)) { plog(p->k, why); return -2; }
    if (w > 0.0) return 1;
    p->A->tx_frame(n, 0);
    if (p->A->tx_push(x, 0, n) != n) return -1;
    p->tx_frames++;
    p->own_until = g_now + (double)(n + p->A->tx_latency()) / p->A->rate() + 0.3;
    return 0;
}
static int x_busy(void *u) { xport *p = (xport *)u; return p->A->tx_pending() > 0 || ports_tx_blocked(p->k); }
static int x_stream(void *u, const float *x, long n)
{
    xport *p = (xport *)u;
    if (!p->on || p->A->tx_push(x, 0, n) != n) return -1;
    p->own_until = g_now + (double)(n + p->A->tx_latency()) / p->A->rate() + 0.3;
    return 0;
}
static long x_pending(void *u) { return ((xport *)u)->A->tx_pending(); }
static void x_log(void *u, const char *s) { plog(((xport *)u)->k, s); }
static void got(xport *p, int origin, const unsigned char *d, int n)
{
    p->rx_msgs++;
    if (p->leg) { if (BD && p->leg == BOND_LEG_RX) bond_rx(BD, p->k, d, n, mono()); return; }
    if (H.deliver) H.deliver(p->k, origin, d, n);
    ports_bridge(p->k, origin, d, n);
}
static void x_deliver(void *u, const unsigned char *d, int n, int seq, double evm)
{
    xport *p = (xport *)u;
    (void)seq; (void)evm;
    got(p, p->peer, d, n);
}
static void x_sent(void *u, int ok) { if (!ok) plog(((xport *)u)->k, "send failed"); }
static void x_bcast(void *u, int src, int seq, const unsigned char *d, int n) { (void)seq; got((xport *)u, src, d, n); }
static void x_page(void *u, int origin, const unsigned char *d, int n) { got((xport *)u, origin, d, n); }
static void x_heard(void *u, const unsigned char *frame, int bl) { ports_mesh_heard(((xport *)u)->k, frame, bl); }
static int x_gate(void *u, double dur, double *wait, char *why, int cap)
{
    return ((xport *)u)->A->tx_clearance(dur, wait, why, cap);
}
/* the complex link */
static int cx_play(void *u, const float *i, const float *q, long n)
{
    xport *p = (xport *)u;
    if (!p->on || ports_tx_blocked(p->k)) return -1;
    p->A->tx_frame(n, 1);
    if (p->A->tx_push(i, q, n) != n) return -1;
    p->tx_frames++;
    p->own_until = g_now + (double)(n + p->A->tx_latency()) / p->A->rate() + 0.3;
    return 0;
}
static long cx_pending(void *u) { return ((xport *)u)->A->tx_pending(); }
static void cx_deliver(void *u, const unsigned char *d, long n) { xport *p = (xport *)u; got(p, p->peer, d, (int)n); }
static void cx_sent(void *u, int ok, const char *why) { if (!ok) plog(((xport *)u)->k, why ? why : "send failed"); }

static void port_stop(int k)
{
    xport *p = &X[k];
    if (!p->A) p->A = aio_port_ops(k);
    hub_free(p->bk); msh_free(p->mk); hsl_free(p->hk); iql_free(p->qk);
    p->bk = 0; p->mk = 0; p->hk = 0; p->qk = 0;
    if (p->on) { if (H.gate_close) H.gate_close(k); p->A->close(); plog(k, "closed"); }
    free(p->fi); free(p->fq); p->fi = p->fq = 0;
    p->on = 0; p->last = -1; p->leg = 0;
    strcpy(p->status, "off");
}

/* a bond leg: port k one way on its own device, TX only or RX only, up at once with no handshake.  An I/Q device runs
   the complex link one way, iq_link.h oneway; audio runs the OFDM broadcast carrier preset on bond.leg_bits on every
   carrier.  Both ends must have the same OFDM page and bond.leg_bits */
static int leg_start(int k, char *err, int errlen)
{
    xport *p = &X[k];
    int leg = bond_leg(k), tx = leg == BOND_LEG_TX, iq;
    const char *dev = H.sv(key(k, tx ? "tx" : "rx"), "");
    char e[400], s[600];
    if (!dev[0]) {
        sprintf(err, "port %d: bond %s leg: no %s device; give the port an %s slot or a radio with the role Port %d", k, tx ? "TX" : "RX",
                tx ? "TX" : "RX", tx ? "Output" : "Input", k);
        return -1;
    }
    if (p->A->addr_rate(dev) && p->A->addr_rate(dev) != H.rate) {
        sprintf(err, "port %d: @RATE must be the session rate %d on a port", k, H.rate); return -1;
    }
    if (p->A->open(tx ? "none" : dev, tx ? dev : "none", H.rate, e, (int)sizeof e) != 0) {
        sprintf(err, "port %d: %.*s", k, errlen - 20, e); return -1;
    }
    p->on = 1; p->leg = leg;
    if (tx && H.gate_open && H.gate_open(k, e, (int)sizeof e) != 0) { sprintf(err, "port %d: %.*s", k, errlen - 20, e); port_stop(k); return -1; }
    p->fi = (float *)malloc(sizeof(float) * RXB); p->fq = (float *)malloc(sizeof(float) * RXB);
    if (!p->fi || !p->fq) { sprintf(err, "port %d: out of memory", k); port_stop(k); return -1; }
    p->node = (int)H.num("general.node_id");
    p->peer = tx ? 15 : (int)H.num("bond.peer_id");
    p->have_floor = 0; p->hot_until = 0.0; p->own_until = 0.0; p->rx_msgs = p->tx_frames = 0;
    iq = tx ? p->A->tx_iq() : p->A->rx_iq();
    if (iq) {
        iql_cfg c;
        iql_io io;
        iql_cfg_default(&c, p->A->rate(), p->node, p->peer);
        c.oneway = tx ? 1 : 2;
        c.default_bits = leg_bits();
        c.frame_ms = H.num("ofdm.frame_ms"); c.frame_max_ms = H.num("ofdm.frame_max_ms");
        c.frame_min_bytes = (int)H.num("ofdm.frame_min_bytes");
        memset(&io, 0, sizeof io);
        io.u = p; io.play = cx_play; io.tx_pending = cx_pending; io.log = x_log; io.deliver = cx_deliver; io.sent = cx_sent;
        p->qk = iql_new(&c, &io, e, (int)sizeof e);
        if (!p->qk) { sprintf(err, "port %d: complex leg: %.*s", k, errlen - 40, e); port_stop(k); return -1; }
        p->kind = XK_CX;
        iql_start(p->qk, mono());
    } else {
        hsl_cfg c;
        hsl_io io;
        hsl_status st;
        static int bat[HSW_MAX_CARRIERS];
        unsigned char wire[HSW_MAX_BYTES];
        int i, wl;
        H.link_cfg(&c, tx ? "initiator" : "responder", "half");
        c.mode = HSL_MODE_BCAST; c.sender = 0; c.initiator = tx;
        c.node_id = p->node; c.peer_id = p->peer;
        c.probe.fs = p->A->rate();
        memset(&io, 0, sizeof io);
        io.play = x_play; io.tx_busy = x_busy; io.log = x_log; io.deliver = x_deliver; io.sent = x_sent; io.u = p;
        io.stream = x_stream; io.tx_pending = x_pending;
        p->hk = hsl_new(&c, &io, e, (int)sizeof e);
        if (!p->hk) { sprintf(err, "port %d: audio leg: %.*s", k, errlen - 40, e); port_stop(k); return -1; }
        hsl_set_gate(p->hk, x_gate, p);
        hsl_get(p->hk, &st);
        for (i = 0; i < st.n_data && i < HSW_MAX_CARRIERS; i++) bat[i] = leg_bits();
        wl = st.n_data > 0 ? hsw_bat_to_bytes(bat, st.n_data, wire, (int)sizeof wire) : -1;
        if (wl <= 0 || hsl_preset(p->hk, wire, wl, wire, wl, mono()) != 0) {
            sprintf(err, "port %d: audio leg: the fixed table of %d carriers was refused", k, st.n_data); port_stop(k); return -1;
        }
        p->kind = XK_P2P;
    }
    sprintf(s, "bond %s leg open: %.300s, %s, %d bits a carrier, node %d%s", tx ? "TX" : "RX", tx ? p->A->tx_addr() : p->A->rx_addr(),
            iq ? "complex one-way" : "OFDM broadcast carrier", leg_bits(), p->node, tx ? "" : ", from the peer");
    plog(k, s);
    strcpy(p->status, "bond leg");
    return 0;
}

/* ---- the bond's legs, bond.h */
static int b_room(void *u, int leg)
{
    xport *p = &X[leg];
    (void)u;
    if (!p->on || p->leg != BOND_LEG_TX) return 0;
    if (p->qk) return iql_oneway_room(p->qk);    /* whole frames, about IQL_OW_SEND_S of air */
    if (p->hk) {                                 /* one chunk of whole segments once the last went into a chunk */
        hsl_status q;
        hsl_get(p->hk, &q);
        return q.state == HSL_UP && q.bcast_backlog == 0 && q.bcast_chunk > 0 ? q.bcast_chunk : 0;
    }
    return 0;
}
static int b_send(void *u, int leg, const unsigned char *d, int n)
{
    char why[200];
    xport *p = &X[leg];
    (void)u;
    if (!p->on) return -1;
    if (p->qk ? iql_send(p->qk, d, n, why, (int)sizeof why) : p->hk ? hsl_send(p->hk, d, n, why, (int)sizeof why) : -1) {
        plog(leg, why); return -1;
    }
    return 0;
}
static int b_idle(void *u, int leg)
{
    xport *p = &X[leg];
    (void)u;
    if (!p->on) return 1;
    if (p->qk) { iql_status q; iql_get(p->qk, &q); return !q.sending; }
    if (p->hk) { hsl_status q; hsl_get(p->hk, &q); return q.bcast_backlog == 0; }
    return 1;
}
static void b_deliver(void *u, int origin, const unsigned char *d, int n)
{
    (void)u;
    if (H.deliver_bond) H.deliver_bond(origin, d, n);
    else if (H.deliver) H.deliver(0, origin, d, n);
}
static void b_sent(void *u, int ok, const char *why) { (void)u; if (H.bond_sent) H.bond_sent(ok, why); }
static void b_log(void *u, const char *s) { (void)u; if (H.log) H.log(s); }

static int bond_start(char *err, int errlen)
{
    bond_cfg c;
    bond_io io;
    const char *v;
    char e[200], s[300];
    int k, seg = 1024, any = 0;
    bond_free(BD); BD = 0;
    if (!have_host || !on_bool(H.sv("bond.enabled", "False"))) return 0;
    bond_cfg_default(&c);
    c.node_id = (int)H.num("general.node_id"); c.peer_id = (int)H.num("bond.peer_id");
    for (k = 1; k <= BOND_LEGS; k++) c.leg[k] = X[k].on && X[k].leg ? X[k].leg : BOND_LEG_OFF;
    v = H.sv("bond.spread", "stripe");
    c.spread = !strcmp(v, "parity") ? BOND_PARITY : !strcmp(v, "mirror") ? BOND_MIRROR : BOND_STRIPE;
    c.arq = strcmp(H.sv("bond.arq", "auto"), "off") != 0;
    if (H.num("bond.ack_wait_s") > 0.0) c.ack_wait_s = H.num("bond.ack_wait_s");
    if (H.num("bond.retries") > 0.0) c.retries = (int)H.num("bond.retries");
    if (H.num("bond.hold_s") > 0.0) c.hold_s = H.num("bond.hold_s");
    if (H.num("bond.max_msg_bytes") > 0.0) c.max_msg = (int)H.num("bond.max_msg_bytes");
    if (H.num("bond.tx_queue_msgs") > 0.0) c.tx_msgs = (int)H.num("bond.tx_queue_msgs");
    if (H.num("bond.rx_msgs") > 0.0) c.rx_msgs = (int)H.num("bond.rx_msgs");
    c.seg_bytes = (int)H.num("bond.seg_bytes");
    if (c.seg_bytes <= 0) {                      /* auto: a segment fills one chunk of the smallest broadcast TX leg */
        for (k = 1; k <= BOND_LEGS; k++) if (c.leg[k] == BOND_LEG_TX && X[k].hk) {
            hsl_status q;
            hsl_get(X[k].hk, &q);
            if (q.bcast_chunk > 0 && q.bcast_chunk - 17 < seg) seg = q.bcast_chunk - 17;
            any = 1;
        }
        c.seg_bytes = any ? (seg < 16 ? 16 : seg) : 240;
    }
    memset(&io, 0, sizeof io);
    io.room = b_room; io.send = b_send; io.idle = b_idle; io.deliver = b_deliver; io.sent = b_sent; io.log = b_log;
    BD = bond_new(&c, &io, e, (int)sizeof e);
    if (!BD) { sprintf(err, "bond: %.*s", errlen - 10, e); return -1; }
    {
        bond_status st;
        bond_get(BD, &st);
        sprintf(s, "bond: %d TX and %d RX leg(s), %s, %d B segments, %s, peer %d", st.tx_legs, st.rx_legs, v, c.seg_bytes,
                st.arq ? "the far end's status repeats what is lost" : "one way, nothing comes back", c.peer_id);
        if (H.log) H.log(s);
    }
    return 0;
}

int ports_bond_on(void) { return BD != 0; }
int ports_bond_max(void) { bond_status st; if (!BD) return 0; bond_get(BD, &st); return st.max_msg; }
int ports_bond_send(const unsigned char *d, int n, char *why, int whylen)
{
    if (!BD) { sprintf(why, "%.*s", whylen - 1, "no bond"); return -1; }
    return bond_send(BD, d, n, mono(), why, whylen);
}
int ports_bond_info(char *out, int cap) { return BD ? bond_info(BD, out, cap) : 0; }
int ports_bond_reset(void) { if (!BD) return -1; bond_reset_stats(BD); return 0; }

static int port_start(int k, char *err, int errlen)
{
    xport *p = &X[k];
    const char *rx, *tx, *tp, *lt, *role;
    char e[400], s[600];
    int ra, rb;
    port_stop(k);
    p->k = k; p->A = aio_port_ops(k);
    if (bond_leg(k)) return leg_start(k, err, errlen);
    if (!on_bool(H.sv(key(k, "enabled"), "False"))) return 0;
    rx = H.sv(key(k, "rx"), ""); tx = H.sv(key(k, "tx"), "");
    if (!rx[0] && !tx[0]) { sprintf(err, "%.*s", errlen - 1, "a port needs an RX or a TX device"); return -1; }
    ra = p->A->addr_rate(rx); rb = p->A->addr_rate(tx);
    if ((ra && ra != H.rate) || (rb && rb != H.rate)) {
        sprintf(e, "port %d: @RATE must be the session rate %d on a port", k, H.rate); sprintf(err, "%.*s", errlen - 1, e); return -1;
    }
    if (p->A->open(rx[0] ? rx : "none", tx[0] ? tx : "none", H.rate, e, (int)sizeof e) != 0) {
        sprintf(err, "port %d: %.*s", k, errlen - 20, e); return -1;
    }
    p->on = 1;
    if (H.gate_open && H.gate_open(k, e, (int)sizeof e) != 0) { sprintf(err, "port %d: %.*s", k, errlen - 20, e); port_stop(k); return -1; }
    p->fi = (float *)malloc(sizeof(float) * RXB); p->fq = (float *)malloc(sizeof(float) * RXB);
    if (!p->fi || !p->fq) { sprintf(err, "port %d: out of memory", k); port_stop(k); return -1; }
    tp = H.sv(key(k, "topology"), "p2p"); lt = H.sv(key(k, "link_type"), "half"); role = H.sv(key(k, "role"), "auto");
    p->node = (int)H.num(key(k, "node_id")); if (p->node <= 0) p->node = (int)H.num("general.node_id");
    p->peer = (int)H.num(key(k, "peer_id")); p->hub_id = (int)H.num(key(k, "hub_id"));
    p->have_floor = 0; p->hot_until = 0.0; p->own_until = 0.0; p->rx_msgs = p->tx_frames = 0;
    if (p->A->rx_iq() && p->A->tx_iq()) {      /* I/Q both sides: the complex link, point to point */
        iql_cfg c;
        iql_io io;
        iql_cfg_default(&c, p->A->rate(), p->node, p->peer);
        c.initiator = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : p->node < p->peer;
        c.hs_timeout_s = H.num("ofdm.hs_timeout_s");
        if ((int)H.num("ofdm.max_bits_per_bin") >= 8) c.max_bits = (int)H.num("ofdm.max_bits_per_bin");
        c.frame_ms = H.num("ofdm.frame_ms"); c.frame_max_ms = H.num("ofdm.frame_max_ms");
        c.frame_min_bytes = (int)H.num("ofdm.frame_min_bytes");
        memset(&io, 0, sizeof io);
        io.u = p; io.play = cx_play; io.tx_pending = cx_pending; io.log = x_log; io.deliver = cx_deliver; io.sent = cx_sent;
        p->qk = iql_new(&c, &io, e, (int)sizeof e);
        if (!p->qk) { sprintf(err, "port %d: complex link: %.*s", k, errlen - 40, e); port_stop(k); return -1; }
        p->kind = XK_CX;
        iql_start(p->qk, mono());
    } else {
        hsl_cfg c;
        hsl_io io;
        double mb;
        H.link_cfg(&c, role, lt);
        c.node_id = p->node; c.peer_id = p->peer;
        c.probe.fs = p->A->rate();
        c.initiator = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : hsl_role_auto(p->node, p->peer);
        c.probe_burst_s = p->A->gate_max_burst(&mb) ? mb - 0.1 : 0.0;
        memset(&io, 0, sizeof io);
        io.play = x_play; io.tx_busy = x_busy; io.log = x_log; io.deliver = x_deliver; io.sent = x_sent; io.u = p;
        io.stream = x_stream; io.tx_pending = x_pending;
        if (!strcmp(tp, "mesh")) {
            msh_cfg mc;
            H.mesh_cfg(&mc, &c, role);
            mc.node_id = p->node;
            if (mc.plane == MSH_PLANE_BCAST) io.bcast = x_bcast;
            p->bplane = mc.plane == MSH_PLANE_BCAST;
            p->mk = msh_new(&mc, &io, e, (int)sizeof e);
            if (!p->mk) { sprintf(err, "port %d: mesh: %.*s", k, errlen - 30, e); port_stop(k); return -1; }
            msh_set_gate(p->mk, x_gate, p);
            if (p->bplane) msh_set_heard(p->mk, x_heard, p);
            msh_start(p->mk, mono());
            p->kind = XK_MESH;
        } else if (!strcmp(tp, "hub") || !strcmp(tp, "hub_relay")) {
            hub_cfg hc;
            hub_io hio;
            H.hub_cfg(&hc, &c, tp);
            hc.node_id = p->node; hc.hub_id = p->hub_id;
            hio.link = io; hio.link.deliver = 0; hio.page = x_page;
            p->bk = hub_new(&hc, &hio, e, (int)sizeof e);
            if (!p->bk) { sprintf(err, "port %d: hub: %.*s", k, errlen - 30, e); port_stop(k); return -1; }
            hub_set_gate(p->bk, x_gate, p);
            hub_start(p->bk, mono());
            p->kind = XK_HUB;
        } else {
            p->hk = hsl_new(&c, &io, e, (int)sizeof e);
            if (!p->hk) { sprintf(err, "port %d: link: %.*s", k, errlen - 30, e); port_stop(k); return -1; }
            hsl_set_gate(p->hk, x_gate, p);
            hsl_start(p->hk, mono());
            p->kind = XK_P2P;
        }
    }
    sprintf(s, "open: rx %.200s, tx %.200s, %s %s, node %d", p->A->rx_addr(), p->A->tx_addr(),
            p->kind == XK_CX ? "complex" : tp, p->kind == XK_CX ? "p2p" : lt, p->node);
    plog(k, s);
    strcpy(p->status, "starting");
    return 0;
}

int ports_start(char *err, int errlen)
{
    int k, rc = 0;
    char e[400];
    if (!have_host) return 0;
    err[0] = 0;
    for (k = 1; k < AIO_PORTS; k++) {
        e[0] = 0;
        if (port_start(k, e, (int)sizeof e) != 0) { plog(k, e); if (!rc) sprintf(err, "%.*s", errlen - 1, e); rc = -1; }
    }
    e[0] = 0;
    if (bond_start(e, (int)sizeof e) != 0 && !rc) { sprintf(err, "%.*s", errlen - 1, e); rc = -1; }
    return rc;
}

void ports_stop(void) { int k; bond_free(BD); BD = 0; for (k = 1; k < AIO_PORTS; k++) port_stop(k); }

static const char *state_name(int st) { return st == HSL_UP ? "up" : st == HSL_FAILED ? "failed" : "handshake"; }

static int link_state(xport *p)
{
    if (p->hk) return hsl_poll(p->hk, g_now);
    if (p->qk) { int st = iql_poll(p->qk, g_now); return st == IQL_UP ? HSL_UP : st == IQL_FAILED ? HSL_FAILED : HSL_RUNNING; }
    if (p->mk) { msh_status ms; msh_poll(p->mk, g_now); msh_get(p->mk, g_now, &ms); return ms.plane == MSH_PLANE_BCAST || ms.link_state == HSL_UP ? HSL_UP : HSL_RUNNING; }
    if (p->bk) { hub_status hs; hub_poll(p->bk, g_now); hub_get(p->bk, &hs); return hs.is_hub ? (hs.n_clients ? HSL_UP : HSL_RUNNING) : hs.link_state; }
    return HSL_FAILED;
}

void ports_poll(double now)
{
    int k;
    char e[620];
    g_now = now;
    for (k = 1; k < AIO_PORTS; k++) {
        xport *p = &X[k];
        long n;
        int st;
        if (!p->on) continue;
        if (p->A->error()[0]) { sprintf(e, "device: %.500s", p->A->error()); if (strcmp(p->status, "device error")) plog(k, e); strcpy(p->status, "device error"); }
        while (p->A->gate_event(e, 600)) { char m[640]; sprintf(m, strncmp(e, "sdr:", 4) ? "txrules: %.600s" : "%.600s", e); plog(k, m); }
        while ((n = p->A->rx_read(p->fi, p->fq, RXB)) > 0) {
            double pw = 0.0, db;
            long j;
            int muted = ports_rx_muted(k) || p->own_until > now;
            for (j = 0; j < n; j++) pw += (double)p->fi[j] * p->fi[j] + (double)p->fq[j] * p->fq[j];
            db = 10.0 * log10(pw / n > 1e-20 ? pw / n : 1e-20);
            if (!muted) {                        /* the room floor, slow up and quick down; a burst for turns */
                if (!p->have_floor || db < p->floor_db) { p->floor_db = db; p->have_floor = 1; }
                else p->floor_db += 0.01 * (db - p->floor_db);
                if (db > p->floor_db + HOT_DB) p->hot_until = now + HOT_S;
            }
            if (muted) for (j = 0; j < n; j++) { p->fi[j] = 0.0f; p->fq[j] = 0.0f; }
            if (p->qk) iql_feed(p->qk, p->fi, p->fq, n, muted);
            else if (p->bk) hub_feed(p->bk, p->fi, n, muted);
            else if (p->mk) msh_feed(p->mk, p->fi, n, muted);
            else if (p->hk) hsl_feed(p->hk, p->fi, n, muted);
        }
        st = link_state(p);
        if (st != p->last) {
            sprintf(e, "link %s", state_name(st)); plog(k, e);
            sprintf(p->status, "%s %s", p->leg ? "bond leg" : "link", state_name(st));
            p->last = st;
        }
    }
    if (BD) bond_poll(BD, now);
}

/* ---- bridges, ports.bridge */
static unsigned long fnv(const unsigned char *d, int n)
{
    unsigned long h = 2166136261UL;
    int i;
    for (i = 0; i < n; i++) h = ((h ^ d[i]) * 16777619UL) & 0xFFFFFFFFUL;
    return h;
}
static int seen(unsigned long h)
{
    int i;
    for (i = 0; i < DUP_N; i++) if (dup[i].h == h && g_now - dup[i].t < DUP_S) return 1;
    dup[dup_i].h = h; dup[dup_i].t = g_now; dup_i = (dup_i + 1) % DUP_N;
    return 0;
}
static int topo_of(int j)                       /* 1 mesh, 2 hub, 0 else */
{
    const char *t;
    if (j == 0) t = H.sv("general.topology", "p2p");
    else return X[j].kind == XK_MESH ? 1 : X[j].kind == XK_HUB ? 2 : 0;
    return !strcmp(t, "mesh") ? 1 : !strcmp(t, "hub") || !strcmp(t, "hub_relay") ? 2 : 0;
}
static int bplane_of(int j)                     /* a mesh on the broadcast plane: frames carry their origin */
{
    if (j == 0) return topo_of(0) == 1 && !strcmp(H.sv("general.mesh_plane", "links"), "broadcast");
    return X[j].kind == XK_MESH && X[j].bplane;
}
/* a message out on port j for origin: the mesh broadcast plane and hub pages carry it; a point-to-point link, the
   complex link and the mesh links plane have no origin field and carry our id */
static int out_on(int j, int origin, int dst, const unsigned char *d, int n)
{
    char why[200];
    if (j == 0) return H.send0_from ? H.send0_from(origin, dst, d, n) : H.send0 ? H.send0(dst, d, n) : -1;
    return ports_send_from(j, origin, dst, d, n, why, (int)sizeof why);
}
static int page_dst(const unsigned char *d, int n)    /* "@N:" in front, N hex; -1 none */
{
    int v;
    if (n < 3 || d[0] != '@' || d[2] != ':') return -1;
    v = d[1] >= '0' && d[1] <= '9' ? d[1] - '0' : d[1] >= 'A' && d[1] <= 'F' ? d[1] - 'A' + 10 : d[1] >= 'a' && d[1] <= 'f' ? d[1] - 'a' + 10 : -1;
    return v;
}

void ports_bridge(int from, int origin, const unsigned char *d, int n)
{
    const char *mode;
    int j, bb, dst;
    char s[200];
    if (!have_host || n <= 0 || (from > 0 && from < AIO_PORTS && X[from].leg)) return;
    mode = H.sv("ports.bridge", "off");
    if (!strcmp(mode, "off")) return;
    if (!strcmp(mode, "mesh") && bplane_of(from)) return;   /* its frames cross whole, ports_mesh_heard */
    if (seen(fnv(d, n))) return;
    if (!strcmp(mode, "repeat")) {
        for (j = 0; j < AIO_PORTS; j++) if (j != from && ports_on(j) && out_on(j, origin, 15, d, n) == 0) {
            sprintf(s, "bridge: %d B from node %d on port %d repeated on port %d", n, origin, from, j); plog(j, s);
        }
    } else if (!strcmp(mode, "mesh")) {
        if (topo_of(from) != 1) return;
        for (j = 0; j < AIO_PORTS; j++) if (j != from && ports_on(j) && topo_of(j) == 1 && out_on(j, origin, 15, d, n) == 0) {
            sprintf(s, "bridge: mesh frame of %d B from node %d on port %d relayed", n, origin, from); plog(j, s);
        }
    } else if (!strcmp(mode, "hub_backbone")) {
        bb = (int)H.num("ports.backbone_port");
        dst = page_dst(d, n);
        if (dst < 0) return;
        if (from == bb) {                        /* down: to a spoke of a cell this node runs */
            for (j = 0; j < AIO_PORTS; j++) if (j != bb && ports_on(j) && topo_of(j) == 2 && out_on(j, origin, dst, d, n) == 0) {
                sprintf(s, "bridge: page from node %d for node %d down from the backbone", origin, dst); plog(j, s);
            }
        } else if (ports_on(bb)) {               /* up: to the backbone's hub */
            int hub_id = bb == 0 ? (int)H.num("general.hub_id") : X[bb].hub_id;
            if (out_on(bb, origin, hub_id, d, n) == 0) {
                sprintf(s, "bridge: page from node %d for node %d up the backbone", origin, dst); plog(bb, s);
            }
        }
    }
}

/* ports.bridge mesh: a broadcast-plane frame on port `from`, header included, data or ACK, not for this node.  To the
   other broadcast-plane ports whole, origin, destination and seq kept, so the far node's ACK finds its way back the
   same way; to a links-plane mesh port its data only, under our id */
void ports_mesh_heard(int from, const unsigned char *frame, int bl)
{
    unsigned long hk;
    int j, ack;
    char s[200];
    if (!have_host || bl < 5 || strcmp(H.sv("ports.bridge", "off"), "mesh")) return;
    ack = frame[3] & 1;
    hk = fnv(frame, 3) ^ (fnv(frame + 5, bl - 5) * 31UL) ^ (unsigned long)(ack ? 0x5A5A5A5AUL : 0UL);
    if (seen(hk)) return;
    for (j = 0; j < AIO_PORTS; j++) {
        if (j == from || !ports_on(j) || topo_of(j) != 1) continue;
        if (bplane_of(j)) {
            int rc = j == 0 ? (H.relay0 ? H.relay0(frame, bl) : -1) : msh_relay(X[j].mk, frame, bl, g_now);
            if (rc == 0) {
                sprintf(s, "bridge: %s %d -> %d seq %d from port %d relayed whole", ack ? "ACK" : "frame", frame[0], frame[1],
                        frame[2], from);
                plog(j, s);
            }
        } else if (!ack && bl > 5 && out_on(j, frame[0], 15, frame + 5, bl - 5) == 0) {
            sprintf(s, "bridge: frame of %d B from node %d on port %d relayed on the links plane, under our id", bl - 5,
                    frame[0], from);
            plog(j, s);
        }
    }
}

int ports_send(int k, int dst, const unsigned char *d, int n, char *why, int whylen)
{
    return ports_send_from(k, -1, dst, d, n, why, whylen);
}

int ports_send_from(int k, int origin, int dst, const unsigned char *d, int n, char *why, int whylen)
{
    xport *p;
    if (k <= 0 || k >= AIO_PORTS || !X[k].on) { sprintf(why, "%.*s", whylen - 1, "port not open"); return -1; }
    p = &X[k];
    why[0] = 0;
    if (p->leg) { sprintf(why, "%.*s", whylen - 1, "a bond leg: send through the bond"); return -1; }
    if (p->hk) return hsl_send(p->hk, d, n, why, whylen);
    if (p->qk) return iql_send(p->qk, d, n, why, whylen);
    if (p->mk) return msh_send_from(p->mk, origin, dst >= 0 ? dst : msh_dst(p->mk, -1, g_now), d, n, g_now, why, whylen);
    if (p->bk) return hub_send_from(p->bk, origin, dst >= 0 ? dst : p->hub_id, d, n, g_now, why, whylen);
    sprintf(why, "%.*s", whylen - 1, "no link on this port");
    return -1;
}

int ports_info(int k, char *out, int cap)
{
    xport *p;
    int l = 0;
    char g[1100];
    if (k <= 0 || k >= AIO_PORTS || cap < 600) return 0;
    p = &X[k];
    if (!p->A) p->A = aio_port_ops(k);
    l += sprintf(out + l, "port=%d on=%d status=%.100s\n", k, p->on, p->on ? p->status : "off");
    if (!p->on) return l;
    l += sprintf(out + l, "port.rx=%.200s port.tx=%.200s rate=%d\n", p->A->rx_addr(), p->A->tx_addr(), p->A->rate());
    l += sprintf(out + l, "port.kind=%s node=%d peer=%d rx_msgs=%ld tx_frames=%ld floor_db=%.1f muted=%d blocked=%d\n",
                 p->kind == XK_CX ? "complex" : p->kind == XK_MESH ? "mesh" : p->kind == XK_HUB ? "hub" : "p2p", p->node, p->peer,
                 p->rx_msgs, p->tx_frames, p->have_floor ? p->floor_db : -200.0, ports_rx_muted(k), ports_tx_blocked(k));
    p->A->gate_status(g, (int)sizeof g);
    if (g[0] && l + (int)strlen(g) + 20 < cap) l += sprintf(out + l, "port.tx_rules=%s\n", g);
    if (p->leg && l < cap - 120)                 /* Settings > Link bond: this port is a one-way leg */
        l += sprintf(out + l, "port.bond_leg=%s phy=%s\n", p->leg == BOND_LEG_TX ? "tx" : "rx", p->qk ? "complex" : "ofdm_bcast");
    if (p->hk && l < cap - 300) {
        hsl_status q;
        hsl_get(p->hk, &q);
        l += sprintf(out + l, "port.link=%s capacity=%d tx_frames=%d rx_frames=%d rx_errors=%d\n", state_name(q.state), q.capacity,
                     q.tx_frames, q.rx_frames, q.rx_errors);
        if (p->leg) l += sprintf(out + l, "port.bcast=chunks %ld bytes %ld dropped %ld backlog %ld chunk_bytes %d\n", q.bcast_chunks,
                                 q.bcast_bytes, q.bcast_dropped, q.bcast_backlog, q.bcast_chunk);
    }
    if (p->qk && l < cap - 300) {
        iql_status q;
        iql_get(p->qk, &q);
        l += sprintf(out + l, "port.link=%s tx_bits=%d rx_bits=%d capacity=%d tx_frames=%ld frames_ok=%ld frames_bad=%ld delivered=%ld "
                     "sending=%d\n", q.state == IQL_UP ? "up" : q.state == IQL_FAILED ? "failed" : "handshake", q.tx_bits, q.rx_bits,
                     q.capacity, q.tx_frames, q.frames_ok, q.frames_bad, q.delivered, q.sending);
    }
    return l;
}

int ports_ctl(int k, const char *cmd, void (*out)(const char *line))
{
    char line[1400], why[200];
    const char *rest;
    int l, i;
    if (k <= 0 || k >= AIO_PORTS) { out("ERR ports are @1 .. @3"); return 0; }
    rest = strchr(cmd, ' '); rest = rest ? rest + 1 : "";
    if (!strncmp(cmd, "STATUS", 6) || !strncmp(cmd, "INFO", 4)) {
        char buf[4000], *a, *b;
        l = ports_info(k, buf, (int)sizeof buf);
        for (a = buf; l > 0 && *a; a = b + 1) { b = strchr(a, '\n'); if (!b) break; *b = 0; out(a); }
        out("OK");
    } else if (!strncmp(cmd, "SEND ", 5) || !strncmp(cmd, "SENDHEX ", 8)) {
        static unsigned char d[4096];
        int n = 0;
        if (cmd[4] == 'H') {
            for (i = 0; rest[i] && rest[i + 1] && n < (int)sizeof d; i += 2) {
                int a = rest[i], b = rest[i + 1];
                a = a <= '9' ? a - '0' : (a | 32) - 'a' + 10; b = b <= '9' ? b - '0' : (b | 32) - 'a' + 10;
                if (a < 0 || a > 15 || b < 0 || b > 15) { out("ERR bad hex"); return 0; }
                d[n++] = (unsigned char)(a * 16 + b);
            }
        } else { n = (int)strlen(rest); if (n > (int)sizeof d) n = (int)sizeof d; memcpy(d, rest, (size_t)n); }
        if (ports_send(k, -1, d, n, why, (int)sizeof why) != 0) { sprintf(line, "ERR %.180s", why); out(line); }
        else out("OK queued");
    } else if (!strncmp(cmd, "RESTART", 7)) {
        char e[400];
        if (port_start(k, e, (int)sizeof e) != 0) { sprintf(line, "ERR %.390s", e); out(line); } else out("OK");
    } else if (!strncmp(cmd, "CLOSE", 5)) { port_stop(k); out("OK"); }
    else out("ERR @k STATUS | INFO | SEND <text> | SENDHEX <hex> | RESTART | CLOSE");
    return 0;
}
