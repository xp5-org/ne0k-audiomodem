/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* promote.c -- css_promote_ofdm (promote.h): MeshNode's send / _open_tx_link / _request / _on_req / _send_ofdm /
 * _send_css / _on_css / _reap / _keeper / _mac, mesh_mac.Csma and Rechirp as one state machine run by pmc_poll. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "promote.h"

#define NJOB 8
#define NSEND 8
#define STAGGER_MOD 16

enum { OP_NONE, OP_GATE, OP_REQ, OP_REQ_ACK, OP_HS, OP_LSEND, OP_DATA, OP_DATA_ACK };
static const char *OPN[] = { "idle", "gate", "req", "req_ack", "handshake", "ofdm_send", "css_data", "css_ack" };

typedef struct {
    int    used, id, type, dst, seq, n;
    char   kind;                     /* 'A' ack (no contention), 'R' req, 'D' data, 'B' beacon */
    double ready;
    unsigned char pl[256];
} job;

struct pmc {
    pmc_cfg c;
    job    q[NJOB];
    int    next_id;
    /* mesh_mac.Csma */
    int    cw, has_bo, has_last, awaiting, has_idle;
    double bo, last, tail_until, idle_since;
    unsigned long rng;
    /* the packet on the air */
    int    airing, air_id;
    double air_t;
    /* payloads waiting for the radio (MeshNode.send callers) */
    unsigned char sq[NSEND][256];
    int    sqn[NSEND], sqd[NSEND], sq_head, sq_cnt;   /* sqd: the destination, -1 msh_dst's choice at its turn */
    /* the transfer in progress */
    int    op, has_pl, pln, attempt, seq, wait_id, wait_aired, sent_res, link_init;
    int    dst;                      /* the transfer's peer                                                       */
    int    lpeer;                    /* the peer of the one OFDM link, 0 none known                               */
    int    resp_src;                 /* the REQ whose ACK opens a responder link                                   */
    unsigned char pl[256];
    double end, hard, gate_end, hs_end;
    /* the rest of MeshNode */
    int    want[16], seqc, last_rx[16], resp_id;   /* want: MeshNode.want_ofdm per peer                       */
    int    heard[16], detector_hits;   /* heard: a CSS packet from it (MeshNode.neighbors)                       */
    int    acks[16][16];             /* by source and seq                                                         */
    double nb_snr[16], nb_t[16];     /* the neighbour table: the last SNR and when, 0 never                        */
    /* mesh_mac.Rechirp, topology mesh */
    double next_beacon, interval, drift[16];
    int    has_drift[16], beacons_tx;
    double dh[16][5];                /* the last 5 grid reads per peer: Rechirp's median                           */
    int    dn[16];
    double keeper_t, last_act, now;
    double hold_until;           /* a REQ between two other nodes was overheard: nothing of ours starts before this */
    int    ack_held;             /* the ACK in the outbox is waiting for the main scanner                          */
    int    gate_held;            /* the packet at the head waits for the TX rules: logged once                    */
    long   tx_count, rx_count, css_fallbacks, reqs, ofdm_rx_bytes;
};

static void plog(pmc *p, const char *s)
{
    char m[400];
    if (!p->c.log) return;
    sprintf(m, "mesh: %.380s", s);
    p->c.log(p->c.u, m);
}

static unsigned long rnd(pmc *p) { p->rng = p->rng * 1103515245UL + 12345UL; return (p->rng >> 8) & 0xFFFFFFUL; }

pmc *pmc_new(const pmc_cfg *c)
{
    pmc *p = (pmc *)calloc(1, sizeof *p);
    char s[300];
    if (!p) return 0;
    p->c = *c;
    if (p->c.cw_slots < 1) p->c.cw_slots = 1;
    if (p->c.cw_max_slots < p->c.cw_slots) p->c.cw_max_slots = p->c.cw_slots;
    if (p->c.hs_gate_s <= 0.0) p->c.hs_gate_s = 60.0;
    p->cw = p->c.cw_slots;
    p->rng = c->seed ^ (unsigned long)(c->me * 2654435761UL);
    {
        int k;
        for (k = 0; k < 16; k++) { p->want[k] = 1; p->last_rx[k] = -1; }
    }
    p->sent_res = -1;
    p->next_id = 1;
    p->dst = p->lpeer = c->mesh ? 0 : c->peer;
    p->next_beacon = -1.0;                       /* Rechirp: placed at the first poll */
    p->interval = c->beacon_max_s;
    if (c->mesh)
        sprintf(s, "css_promote_ofdm: node %d, topology mesh, CSS control plane, OFDM (arq) on demand to one peer at a time; "
                "beacons %s, auto_link %s, slot %.1fs cw %d..%d", c->me, c->beacon ? "on" : "off", c->auto_link ? "on" : "off",
                c->slot_s, c->cw_slots, c->cw_max_slots);
    else
        sprintf(s, "css_promote_ofdm: node %d <-> %d, CSS control plane, OFDM (arq) on demand; %s, auto_link %s, slot %.1fs cw %d..%d",
                c->me, c->peer, c->initiator ? "initiator" : "responder", c->auto_link ? "on" : "off", c->slot_s, c->cw_slots, c->cw_max_slots);
    plog(p, s);
    return p;
}

void pmc_free(pmc *p) { free(p); }

/* ---- the outbox (Csma) */
static int enqueue(pmc *p, char kind, int type, int dst, int seq, const unsigned char *pl, int n, double ready)
{
    int i, f = -1;
    for (i = 0; i < NJOB; i++) {
        if (p->q[i].used && kind == 'A' && p->q[i].kind == 'A' && p->q[i].dst == dst && p->q[i].seq == seq) return 0;  /* same tag */
        if (!p->q[i].used && f < 0) f = i;
    }
    if (f < 0) { plog(p, "css outbox full: packet dropped"); return 0; }
    p->q[f].used = 1; p->q[f].id = p->next_id++; p->q[f].kind = kind; p->q[f].type = type; p->q[f].dst = dst;
    p->q[f].seq = seq; p->q[f].ready = ready; p->q[f].n = n > 256 ? 256 : n;
    if (n > 0) memcpy(p->q[f].pl, pl, (size_t)p->q[f].n);
    return p->q[f].id;
}

static void drop_kind(pmc *p, char kind) { int i; for (i = 0; i < NJOB; i++) if (p->q[i].used && p->q[i].kind == kind) p->q[i].used = 0; }

static int pick(const pmc *p, double now)    /* Csma._next: an ACK first (none other while one waits), oldest ready */
{
    int i, best = -1, acks = 0;
    for (i = 0; i < NJOB; i++)
        if (p->q[i].used && p->q[i].kind == 'A') {
            acks = 1;
            if (p->q[i].ready <= now && (best < 0 || p->q[i].id < p->q[best].id)) best = i;
        }
    if (acks) return best;
    if (p->awaiting) return -1;
    {
        int beacon = -1, others = 0;
        for (i = 0; i < NJOB; i++) {
            if (!p->q[i].used) continue;
            if (p->q[i].kind == 'B') { if (p->q[i].ready <= now) beacon = i; continue; }
            others++;
            if (p->q[i].ready <= now && (best < 0 || p->q[i].id < p->q[best].id)) best = i;
        }
        if (best < 0 && !others) best = beacon;  /* a lone beacon, nothing else queued */
    }
    return best;
}

static int csma_poll(pmc *p, double now, int chan_busy)
{
    double last = p->has_last ? p->last : now, difs_end, start;
    int busy = chan_busy || now < p->tail_until, i, k, other = 0;
    p->last = now; p->has_last = 1;
    if (busy) p->has_idle = 0;
    else if (!p->has_idle) { p->idle_since = now; p->has_idle = 1; }
    i = pick(p, now);
    if (i < 0) {
        for (k = 0; k < NJOB; k++) if (p->q[k].used && p->q[k].kind != 'A') other = 1;
        if (!other) p->has_bo = 0;               /* held: a queued packet keeps its countdown, frozen */
        return -1;
    }
    if (busy) return -1;
    if (p->q[i].kind == 'A') {                   /* no contention for an ACK: its id stagger was the hold */
        double cap = p->c.rx_open ? p->c.rx_open(p->c.u) : 0.0;
        if (cap > 0.0 && now - p->q[i].ready < cap) {
            if (!p->ack_held) { plog(p, "css ACK held: the receiver is inside a transmission"); p->ack_held = 1; }
            return -1;
        }
        if (p->ack_held) plog(p, cap > 0.0 ? "css ACK sent anyway: the transmission is still open"
                                                      : "css ACK released");
        p->ack_held = 0;
        return i;
    }
    if (!p->has_bo) { p->bo = (double)(rnd(p) % (unsigned long)p->cw) * p->c.slot_s + (p->c.me % STAGGER_MOD) * p->c.id_slot_s; p->has_bo = 1; }
    difs_end = p->idle_since + p->c.slot_s;      /* everyone but an ACK first waits one idle slot */
    start = last > difs_end ? last : difs_end;
    if (now > start) p->bo -= now - start;
    if (now >= difs_end && p->bo <= 0.0) { p->has_bo = 0; return i; }
    return -1;
}

static double ack_wait(const pmc *p)
{
    if (p->c.ack_wait_s > 0.0) return p->c.ack_wait_s;
    return p->c.ack_air_s + 2.0 * p->c.hang_s + p->c.settle_s + (p->dst % STAGGER_MOD) * p->c.ack_stagger_s + 10.0;
}

static int next_seq(pmc *p) { p->seqc = (p->seqc + 1) % 16; return p->seqc; }

/* ---- the transfer */
static void start_data(pmc *p, int fresh)
{
    unsigned char f[257];
    if (fresh) { p->seq = next_seq(p); p->attempt = 0; }
    f[0] = (unsigned char)p->pln; memcpy(f + 1, p->pl, (size_t)p->pln);   /* _frame: CSS pads to its chunk, carry the length */
    p->wait_id = enqueue(p, 'D', PMC_TYPE_DATA, p->dst, p->seq, f, p->pln + 1, 0.0);
    p->wait_aired = 0; p->acks[p->dst & 15][p->seq] = 0;
    p->op = OP_DATA;
}

static void start_req(pmc *p)
{
    char s[120];
    p->seq = next_seq(p); p->reqs++;
    p->acks[p->dst & 15][p->seq] = 0;
    p->wait_id = enqueue(p, 'R', PMC_TYPE_REQ, p->dst, p->seq, 0, 0, 0.0);
    p->wait_aired = 0;
    p->op = OP_REQ;
    sprintf(s, "OFDM_HS_REQ seq=%d to %d (attempt %d)", p->seq, p->dst, p->attempt + 1); plog(p, s);
}

static void done(pmc *p) { p->op = OP_NONE; p->has_pl = 0; }

static void open_failed(pmc *p)
{
    char s[120];
    if (!p->has_pl) { p->op = OP_NONE; return; }
    p->css_fallbacks++;
    p->want[p->dst & 15] = 0;                    /* no timed re-upgrade: a peer REQ re-arms it */
    sprintf(s, "OFDM to %d failed -- falling back to CSS", p->dst); plog(p, s);
    start_data(p, 1);
}

static void after_up(pmc *p)
{
    p->last_act = p->now;
    if (!p->has_pl) { p->op = OP_NONE; return; }
    p->sent_res = -1;
    if (p->c.link_send(p->c.u, p->pl, p->pln) != 0) { plog(p, "ofdm send: refused by the link"); p->c.link_drop(p->c.u); open_failed(p); return; }
    p->op = OP_LSEND;
}

/* the one OFDM link, to peer: the host's link_new_to, or link_new point to point */
static int link_open(pmc *p, int init, int peer)
{
    int rc = p->c.link_new_to ? p->c.link_new_to(p->c.u, init, peer) : p->c.link_new(p->c.u, init);
    if (rc == 0) p->lpeer = peer;
    return rc;
}

static int is_init(const pmc *p, int peer)
{
    if (!p->c.mesh) return p->c.initiator;
    return p->c.role < 0 ? p->c.me < peer : p->c.role;
}

/* best_neighbor: the strongest node heard within 3 * beacon_max_s; -1 none */
int pmc_best_neighbor(const pmc *p, double now)
{
    int i, best = -1;
    for (i = 0; i < 16; i++)
        if (i != p->c.me && p->nb_t[i] > 0.0 && now - p->nb_t[i] < 3.0 * p->c.beacon_max_s && (best < 0 || p->nb_snr[i] > p->nb_snr[best]))
            best = i;
    return best;
}

/* appconfig.mesh_dst: the caller's, else the pinned peer, else the best neighbour; point to point the peer */
int pmc_dst(const pmc *p, int want, double now)
{
    if (!p->c.mesh) return p->c.peer;
    if (want >= 0 && want < 15) return want;
    if (p->c.mesh_dst > 0) return p->c.mesh_dst;
    return pmc_best_neighbor(p, now);
}

int pmc_send_to(pmc *p, int dst, const unsigned char *d, int n, char *why, int whylen)
{
    int k;
    if (n > 250) { sprintf(why, "%.*s", whylen - 1, "mesh payload over 250 bytes"); return -1; }
    if (p->sq_cnt == NSEND) { sprintf(why, "%.*s", whylen - 1, "send queue full"); return -1; }
    if (p->c.mesh && dst < 0 && pmc_dst(p, -1, p->now) < 0) { sprintf(why, "%.*s", whylen - 1, "no mesh neighbour heard yet"); return -1; }
    if (p->c.mesh && dst == p->c.me) { sprintf(why, "%.*s", whylen - 1, "a send to ourselves"); return -1; }
    k = (p->sq_head + p->sq_cnt) % NSEND;
    memcpy(p->sq[k], d, (size_t)n); p->sqn[k] = n; p->sqd[k] = dst; p->sq_cnt++;
    return 0;
}

int pmc_send(pmc *p, const unsigned char *d, int n, char *why, int whylen) { return pmc_send_to(p, -1, d, n, why, whylen); }

/* Rechirp.heard: the grid of a packet from src, the drift-driven beacon interval; and the neighbour table */
void pmc_css_heard(pmc *p, int src, double snr_db, int has_ppm, double ppm, double now)
{
    int i;
    double worst = 0.0;
    if (src < 0 || src > 15 || src == p->c.me) return;
    p->nb_snr[src] = snr_db; p->nb_t[src] = now; p->heard[src] = 1;
    if (!has_ppm || ppm > 500.0 || ppm < -500.0) return;
    {                                            /* median-smoothed: one bad read cannot floor the interval */
        double t[5];
        int n, a, b;
        p->dh[src][p->dn[src] % 5] = ppm; p->dn[src]++;
        n = p->dn[src] < 5 ? p->dn[src] : 5;
        for (a = 0; a < n; a++) t[a] = p->dh[src][a];
        for (a = 1; a < n; a++) { double v = t[a]; b = a; while (b > 0 && t[b - 1] > v) { t[b] = t[b - 1]; b--; } t[b] = v; }
        p->drift[src] = n % 2 ? t[n / 2] : 0.5 * (t[n / 2 - 1] + t[n / 2]);
    }
    p->has_drift[src] = 1;
    for (i = 0; i < 16; i++) if (p->has_drift[i] && (p->drift[i] < 0 ? -p->drift[i] : p->drift[i]) > worst) worst = p->drift[i] < 0 ? -p->drift[i] : p->drift[i];
    if (worst <= 1e-6 || p->c.fs <= 0) p->interval = p->c.beacon_max_s;
    else {
        double iv = 0.5 * p->c.sps_eff / (worst * 1e-6 * p->c.fs);
        p->interval = iv < p->c.beacon_min_s ? p->c.beacon_min_s : iv > p->c.beacon_max_s ? p->c.beacon_max_s : iv;
    }
}

int pmc_busy(const pmc *p) { return p->sq_cnt > 0 || p->has_pl; }

static void aired(pmc *p, int id)
{
    char s[120];
    if (id == p->wait_id) p->wait_aired = 1;
    if (id == p->resp_id) {                      /* _on_req: once the ACK has aired, the responder end of the link */
        int st = p->c.link_state(p->c.u);
        p->resp_id = 0;
        if (st == PMC_LINK_RUNNING || st == PMC_LINK_UP) return;
        if (st == PMC_LINK_FAILED) p->c.link_drop(p->c.u);
        if (link_open(p, 0, p->resp_src) == 0) { p->link_init = 0; p->last_act = p->now; sprintf(s, "OFDM link from %d: responder", p->resp_src); plog(p, s); }
    }
}

void pmc_poll(pmc *p, double now)
{
    int st = p->c.link_state(p->c.u), busy, i;
    char s[200];
    p->now = now;
    /* the radio: one outbox packet at a time; the channel counts busy for CSS heard, our own TX, and a handshake we lead */
    if (p->airing) {
        if (p->c.tx_idle(p->c.u)) {
            if (p->air_t == 0.0) p->air_t = now + 0.3;
            else if (now >= p->air_t) {
                p->airing = 0;
                p->tail_until = now + (p->c.tx_tail_s > p->c.settle_s ? p->c.tx_tail_s : p->c.settle_s);
                aired(p, p->air_id);
            }
        }
    } else {
        busy = p->c.css_busy(p->c.u) || !p->c.tx_idle(p->c.u) || (st == PMC_LINK_RUNNING && p->link_init);
        i = csma_poll(p, now, busy);
        if (i >= 0 && p->c.tx_clear) {           /* the TX rules: a hold puts the packet back, its timers untouched */
            double wait = 0.0;
            char why[160];
            why[0] = 0;
            if (!p->c.tx_clear(p->c.u, p->q[i].n, &wait, why, (int)sizeof why)) {
                sprintf(s, "css %c refused by the TX rules: %.150s", p->q[i].kind, why); plog(p, s);
                p->q[i].used = 0;
                if (p->q[i].id == p->wait_id) {      /* the transfer's own packet: it ends, no retry spent on it */
                    if (p->op == OP_REQ) open_failed(p);
                    else { sprintf(s, "css: %d B to %d not delivered", p->pln, p->dst); plog(p, s); done(p); }
                }
                i = -1;
            } else if (wait > 0.0) {
                if (!p->gate_held) { sprintf(s, "css %c held %.1fs by the TX rules", p->q[i].kind, wait); plog(p, s); }
                p->gate_held = 1;
                p->q[i].ready = now + wait; i = -1;
            } else p->gate_held = 0;
        }
        if (i >= 0) {
            job j = p->q[i];
            p->q[i].used = 0;
            p->airing = 1; p->air_id = j.id; p->air_t = 0.0;
            if (j.kind == 'B') { p->beacons_tx++; plog(p, "tx CSS beacon"); }
            if (p->c.css_send(p->c.u, j.type, j.dst, j.seq, j.pl, j.n) != 0) { plog(p, "css tx failed"); p->air_t = now; }
        }
    }
    /* _reap: a failed link goes; with auto_link off, an idle one too */
    if (st == PMC_LINK_FAILED && p->op != OP_HS && p->op != OP_LSEND) {
        sprintf(s, "closing idle/failed link to %d", p->lpeer); plog(p, s);
        p->c.link_drop(p->c.u); st = PMC_LINK_NONE;
    } else if (st == PMC_LINK_UP && !p->c.auto_link && p->op == OP_NONE && now - p->last_act > p->c.link_idle_s) {
        sprintf(s, "closing idle/failed link to %d", p->lpeer); plog(p, s);
        p->c.link_drop(p->c.u); st = PMC_LINK_NONE;
    }
    /* _mac, topology mesh: the CSS beacon when Rechirp says it is due, never over someone else's handshake */
    if (p->c.mesh && p->c.beacon) {
        if (p->next_beacon < 0.0) p->next_beacon = now + (p->c.me % STAGGER_MOD) * 1.0 + (double)(rnd(p) % 1000UL) / 1000.0 * p->c.first_beacon_s;
        else if (now >= p->next_beacon && now >= p->hold_until) {
            int k, queued = 0;
            for (k = 0; k < NJOB; k++) if (p->q[k].used && p->q[k].kind == 'B') queued = 1;
            p->next_beacon = now + p->interval * (0.7 + 0.3 * (double)(rnd(p) % 1000UL) / 1000.0);
            if (!queued) { plog(p, "queueing CSS beacon"); enqueue(p, 'B', PMC_TYPE_BEACON, 15, 0, 0, 0, 0.0); }
        }
    }
    switch (p->op) {
    case OP_NONE:
        if (now < p->hold_until) break;          /* someone else's handshake is on the air */
        if (p->sq_cnt) {                             /* MeshNode.send */
            int d = pmc_dst(p, p->sqd[p->sq_head], now);
            p->pln = p->sqn[p->sq_head]; memcpy(p->pl, p->sq[p->sq_head], (size_t)p->pln);
            p->sq_head = (p->sq_head + 1) % NSEND; p->sq_cnt--;
            if (d < 0 || d == p->c.me) { sprintf(s, "send: no mesh neighbour heard yet, %d B not sent", p->pln); plog(p, s); break; }
            p->dst = d; p->has_pl = 1;
            if (st != PMC_LINK_NONE && p->lpeer != d) {   /* one radio: the link to another peer gives way */
                sprintf(s, "OFDM link to %d gives way to a send to %d", p->lpeer, d); plog(p, s);
                p->c.link_drop(p->c.u); st = PMC_LINK_NONE;
            }
            if (p->want[d & 15] || st != PMC_LINK_NONE) {
                if (st == PMC_LINK_UP) after_up(p);
                else { p->gate_end = now + p->c.hs_gate_s; p->op = OP_GATE; }
            } else start_data(p, 1);
        } else if (p->c.auto_link && (st == PMC_LINK_NONE || st == PMC_LINK_FAILED) && !p->resp_id && now >= p->keeper_t) {
            int d = pmc_dst(p, -1, now);         /* _keeper: powered on = trained, the ring peer's link */
            p->keeper_t = now + 2.0;
            if (d >= 0 && d != p->c.me && is_init(p, d) && p->want[d & 15]) {
                p->dst = d; p->has_pl = 0; p->gate_end = now + p->c.hs_gate_s; p->op = OP_GATE;
            }
        }
        break;
    case OP_GATE:                                    /* _hs_gate: a quiet channel before we lead a handshake */
        if (st == PMC_LINK_UP && p->lpeer == p->dst) { after_up(p); break; }
        if (st == PMC_LINK_RUNNING && !p->link_init && p->lpeer == p->dst) { p->hs_end = now + p->c.hs_timeout_s; p->op = OP_HS; break; }   /* the peer's REQ made one */
        if (!p->c.css_busy(p->c.u) && !p->airing) {
            if (st == PMC_LINK_FAILED) p->c.link_drop(p->c.u);
            p->attempt = 0; start_req(p);
        } else if (now >= p->gate_end) {
            sprintf(s, "no handshake slot with %d within %.0fs", p->dst, p->c.hs_gate_s); plog(p, s);
            open_failed(p);
        }
        break;
    case OP_REQ:
    case OP_DATA:
        if (p->wait_aired) {
            double w = ack_wait(p);
            p->awaiting++; p->end = now + w; p->hard = p->end + w;
            p->op = p->op == OP_REQ ? OP_REQ_ACK : OP_DATA_ACK;
        }
        break;
    case OP_REQ_ACK:
    case OP_DATA_ACK:
        if (p->acks[p->dst & 15][p->seq]) {
            p->acks[p->dst & 15][p->seq] = 0; p->awaiting--; p->cw = p->c.cw_slots;
            if (p->op == OP_DATA_ACK) { p->tx_count++; done(p); break; }
            drop_kind(p, 'R');                       /* a still-queued REQ is pointless now */
            if (st == PMC_LINK_RUNNING || st == PMC_LINK_UP) { p->hs_end = now + p->c.hs_timeout_s; p->op = OP_HS; break; }
            if (st == PMC_LINK_FAILED) p->c.link_drop(p->c.u);
            if (link_open(p, 1, p->dst) != 0) { plog(p, "OFDM link did not start"); open_failed(p); break; }
            p->link_init = 1;
            p->hs_end = now + p->c.hs_timeout_s; p->op = OP_HS;
            sprintf(s, "REQ seq=%d ACKed by %d: OFDM handshake, initiator", p->seq, p->dst); plog(p, s);
        } else if (now >= p->end) {
            if (now < p->hard && p->c.css_busy(p->c.u)) { p->end = now + 0.5; break; }   /* a burst still coming in may be the ACK */
            p->awaiting--;
            p->cw = p->cw * 2 > p->c.cw_max_slots ? p->c.cw_max_slots : p->cw * 2;
            p->attempt++;
            if (p->op == OP_REQ_ACK) {
                sprintf(s, "REQ to %d unanswered (attempt %d)", p->dst, p->attempt); plog(p, s);
                if (p->attempt <= p->c.req_retries) start_req(p);
                else open_failed(p);
            } else {
                sprintf(s, "css DATA seq=%d to %d unanswered: contention window now %d slots", p->seq, p->dst, p->cw); plog(p, s);
                if (p->attempt <= p->c.data_retries) start_data(p, 0);
                else { sprintf(s, "css: no ACK from %d, %d B not delivered", p->dst, p->pln); plog(p, s); done(p); }
            }
        }
        break;
    case OP_HS:                                      /* wait_settled(hs_timeout_s) */
        if (st == PMC_LINK_UP) { after_up(p); break; }
        if (st == PMC_LINK_FAILED || st == PMC_LINK_NONE || now >= p->hs_end) {
            sprintf(s, "handshake with %d failed%s", p->dst, now >= p->hs_end ? " (hs_timeout_s)" : ""); plog(p, s);
            p->c.link_drop(p->c.u);
            open_failed(p);
        }
        break;
    case OP_LSEND:
        if (p->sent_res == 1) { p->tx_count++; p->last_act = now; done(p); break; }
        if (p->sent_res == 0 || st != PMC_LINK_UP) {
            sprintf(s, "ofdm send to %d: not ACKed", p->dst); plog(p, s);
            p->c.link_drop(p->c.u);
            open_failed(p);
        }
        break;
    }
}

void pmc_link_sent(pmc *p, int ok) { p->sent_res = ok ? 1 : 0; }

void pmc_link_rx(pmc *p, const unsigned char *d, int n)
{
    char s[100];
    p->rx_count++; p->ofdm_rx_bytes += n; p->last_act = p->now;
    sprintf(s, "ofdm rx %dB from %d", n, p->lpeer); plog(p, s);
    p->c.deliver(p->c.u, p->lpeer, d, n, 1);
}

void pmc_css_rx(pmc *p, int src, int dst, int type, int seq, const unsigned char *pl, int n, double now)
{
    char s[160];
    int me = p->c.me, st;
    p->now = now;
    if (src == me) return;
    if (!p->c.mesh && p->c.peer >= 15 && src >= 0 && src < 15 && (dst == me || dst == 15)) {
        /* an ad hoc pair: the first station heard is the peer; what we were sending to anyone now goes to it */
        p->c.peer = src;
        if (p->dst >= 15) p->dst = src;
        sprintf(s, "peer: station %d, from its first CSS packet", src); plog(p, s);
    }
    if (src >= 0 && src < 16) p->heard[src] = 1;
    if (src >= 0 && src < 16 && p->nb_t[src] <= 0.0) { p->nb_t[src] = now; }   /* the neighbour table, pmc_css_heard has the SNR */
    st = p->c.link_state(p->c.u);
    if ((type == PMC_TYPE_DATA || type == PMC_TYPE_ACK) && (dst == me || dst == 15) && st != PMC_LINK_NONE && src == p->lpeer) {
        /* _peer_on_css: the peer is back on CSS, so drop our end and let our own ACK ride CSS too */
        sprintf(s, "CSS packet from %d while OFDM linked: dropping the OFDM link", src); plog(p, s);
        p->c.link_drop(p->c.u);
    }
    if (dst != me && dst != 15) {
        if (type == PMC_TYPE_REQ) {               /* two other nodes are about to handshake */
            p->hold_until = now + p->c.hold_s;
            sprintf(s, "overheard REQ %d->%d: holding off %.0fs", src, dst, p->c.hold_s); plog(p, s);
        }
        return;
    }
    if (type == PMC_TYPE_ACK) {
        p->acks[src & 15][seq & 15] = 1;
    } else if (type == PMC_TYPE_REQ && (dst == me || (!p->c.mesh && src == p->c.peer))) {
        sprintf(s, "REQ from %d", src); plog(p, s);
        p->want[src & 15] = 1;                       /* commanded by the peer over CSS */
        st = p->c.link_state(p->c.u);
        if (st == PMC_LINK_RUNNING || st == PMC_LINK_UP) {
            sprintf(s, "REQ from %d: channel busy with an existing link -- not acking yet", src); plog(p, s);
            return;
        }
        {
            int id = enqueue(p, 'A', PMC_TYPE_ACK, src, seq, 0, 0, now + (me % STAGGER_MOD) * p->c.ack_stagger_s);
            if (id) { p->resp_id = id; p->resp_src = src; }
        }
    } else if (type == PMC_TYPE_DATA && (dst == me || (!p->c.mesh && src == p->c.peer))) {
        enqueue(p, 'A', PMC_TYPE_ACK, src, seq, 0, 0, now + (me % STAGGER_MOD) * p->c.ack_stagger_s);
        if (p->last_rx[src & 15] == seq) { sprintf(s, "css rx duplicate seq=%d from %d", seq, src); plog(p, s); return; }
        p->last_rx[src & 15] = seq;
        p->rx_count++;
        {
            int m = n > 0 ? pl[0] : 0;               /* _unframe */
            if (m > n - 1) m = n - 1 < 0 ? 0 : n - 1;
            sprintf(s, "css rx %dB from %d", m, src); plog(p, s);
            p->c.deliver(p->c.u, src, pl + 1, m, 0);
        }
    }
}

void pmc_status(const pmc *p, double now, char *out, int cap)
{
    char s[400], q[160] = "";
    int i;
    for (i = 0; i < NJOB; i++)
        if (p->q[i].used && strlen(q) < 120)
            sprintf(q + strlen(q), "%s%c%d@%.1fs", q[0] ? "," : "", p->q[i].kind, p->q[i].seq, p->q[i].ready > now ? p->q[i].ready - now : 0.0);
    {
        char nb[100] = "";
        for (i = 0; i < 16; i++)
            if (p->nb_t[i] > 0.0 && now - p->nb_t[i] < 3.0 * p->c.beacon_max_s && strlen(nb) < 80)
                sprintf(nb + strlen(nb), "%s%d (%.0f dB)", nb[0] ? ", " : "", i, p->nb_snr[i]);
        sprintf(s, "op=%s dst=%d link_peer=%d want_ofdm=%d tx=%ld rx=%ld ofdm_rx=%ldB css_fallbacks=%ld reqs=%ld detector_hits=%d cw=%d "
                "beacons=%d neighbours=[%s] outbox=[%s]%s", OPN[p->op], p->dst, p->lpeer, p->want[p->dst & 15], p->tx_count, p->rx_count,
                p->ofdm_rx_bytes, p->css_fallbacks, p->reqs, p->detector_hits, p->cw, p->beacons_tx, nb, q, p->airing ? " airing" : "");
    }
    sprintf(out, "%.*s", cap - 1, s);
}

/* MeshNode._detect: something given up on, and no link in the way */
int pmc_detect_wanted(const pmc *p)
{
    int i;
    if (p->c.link_state(p->c.u) != PMC_LINK_NONE) return 0;
    for (i = 0; i < 16; i++) if (p->heard[i] && !p->want[i]) return 1;
    return 0;
}

void pmc_detect_hit(pmc *p, double coherence)
{
    char s[120];
    p->detector_hits++;
    sprintf(s, "OFDM activity on the air (coherence %.3f): re-arming the upgrade", coherence);
    plog(p, s);
    {
        int i;
        for (i = 0; i < 16; i++) p->want[i] = 1;
    }
}
