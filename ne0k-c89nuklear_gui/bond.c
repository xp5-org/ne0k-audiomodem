/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* bond.c -- Settings > Link bond; see bond.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bond.h"

#define M0       0xB5
#define M1       0x4E
#define T_DATA   0
#define T_PAR    1
#define T_STAT   2
#define HDR      15                     /* magic .. payload bytes */
#define SHDR     10                     /* a status before its bitmap */
#define MAXSEG   1024
#define MAXK     255
#define QCAP     1100                   /* segments a queue holds */
#define NDONE    64                     /* messages delivered lately, for duplicates */
#define RXCAP    (4 * (HDR + 2 + MAXSEG))
#define PACK     32768                  /* one leg send at most */

typedef struct {
    unsigned char *d;                   /* the message and its CRC-32 */
    int m, k, s, w;                     /* bytes with the CRC, data segments, segment bytes, row width */
    unsigned id;
    unsigned char acked[32];
} out_t;

typedef struct {
    int used, src, m, k, s, w;
    unsigned id;
    unsigned char *data, *par;
    unsigned char have[32], phave[32];
    double t_last, t_stat;
} in_t;

typedef struct { int q[QCAP]; int h, n; } queue_t;

struct bond {
    bond_cfg c;
    bond_io io;
    int tx[BOND_LEGS], ntx, rx[BOND_LEGS], nrx, arq;
    out_t *out;                         /* c.tx_msgs */
    int nout;
    int phase;                          /* head: 0 none, 1 airing, 2 waiting for the status */
    int rounds;
    double idle_at;                     /* -1: the legs have not drained since the head was last aired */
    unsigned next_id;
    queue_t lq[BOND_LEGS + 1], sq;      /* per leg, and the shared one; code = type << 12 | index */
    unsigned char ctl[8][SHDR + 32 + 2];/* statuses waiting for a TX leg */
    int nctl, ctl_len[8];
    in_t *in;                           /* c.rx_msgs */
    struct { int src; unsigned id; double t, t_stat; } done[NDONE];
    int ndone, done_i;
    unsigned char rb[BOND_LEGS + 1][RXCAP];
    int rbn[BOND_LEGS + 1];
    unsigned char seg[HDR + 2 + MAXSEG], pk[PACK];
    bond_status st;
    double now, big_at;                 /* big_at: when an over-size message was last logged */
    double t_rx[BOND_LEGS + 1], t_seg[BOND_LEGS + 1], t_tx[BOND_LEGS + 1];   /* per leg, see bond_status; -1 never */
};

static void lg(bond *b, const char *s) { if (b->io.log) b->io.log(b->io.u, s); }
static void put16(unsigned char *p, unsigned v) { p[0] = (unsigned char)(v >> 8); p[1] = (unsigned char)v; }
static unsigned get16(const unsigned char *p) { return (unsigned)p[0] << 8 | p[1]; }

static unsigned crc16(const unsigned char *d, int n)               /* CCITT, 0xFFFF */
{
    unsigned c = 0xFFFF;
    int i, k;
    for (i = 0; i < n; i++) {
        c ^= (unsigned)d[i] << 8;
        for (k = 0; k < 8; k++) c = c & 0x8000 ? ((c << 1) ^ 0x1021) & 0xFFFF : (c << 1) & 0xFFFF;
    }
    return c;
}
static unsigned long crc32b(const unsigned char *p, long n)
{
    unsigned long c = 0xFFFFFFFFUL;
    long i;
    int k;
    for (i = 0; i < n; i++) {
        c ^= p[i];
        for (k = 0; k < 8; k++) c = c & 1 ? (c >> 1) ^ 0xEDB88320UL : c >> 1;
    }
    return c ^ 0xFFFFFFFFUL;
}
static int bit(const unsigned char *m, int i) { return m[i >> 3] >> (7 - (i & 7)) & 1; }
static void setbit(unsigned char *m, int i) { m[i >> 3] |= (unsigned char)(0x80 >> (i & 7)); }

void bond_cfg_default(bond_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->node_id = 1; c->peer_id = 15;
    c->spread = BOND_STRIPE; c->seg_bytes = 96; c->arq = 1;
    c->ack_wait_s = 8.0; c->retries = 8; c->hold_s = 120.0;
    c->max_msg = BOND_MAX_MSG; c->tx_msgs = 8; c->rx_msgs = 8;
}

bond *bond_new(const bond_cfg *c, const bond_io *io, char *err, int errlen)
{
    bond *b = (bond *)calloc(1, sizeof *b);
    int k;
    if (!b) { if (err) sprintf(err, "%.*s", errlen - 1, "out of memory"); return 0; }
    b->c = *c; b->io = *io;
    if (b->c.seg_bytes < 16) b->c.seg_bytes = 16;
    if (b->c.seg_bytes > MAXSEG) b->c.seg_bytes = MAXSEG;
    if (b->c.max_msg <= 0) b->c.max_msg = BOND_MAX_MSG;
    if (b->c.max_msg < 64) b->c.max_msg = 64;
    if (b->c.max_msg > BOND_MSG_LIMIT) b->c.max_msg = BOND_MSG_LIMIT;
    b->c.tx_msgs = b->c.tx_msgs < 1 ? 8 : b->c.tx_msgs > BOND_QMAX ? BOND_QMAX : b->c.tx_msgs;
    b->c.rx_msgs = b->c.rx_msgs < 1 ? 8 : b->c.rx_msgs > BOND_QMAX ? BOND_QMAX : b->c.rx_msgs;
    b->out = (out_t *)calloc((size_t)b->c.tx_msgs, sizeof(out_t));
    b->in = (in_t *)calloc((size_t)b->c.rx_msgs, sizeof(in_t));
    b->big_at = -1e9;
    for (k = 0; k <= BOND_LEGS; k++) b->t_rx[k] = b->t_seg[k] = b->t_tx[k] = -1.0;
    if (!b->out || !b->in) {
        if (err) sprintf(err, "%.*s", errlen - 1, "out of memory");
        free(b->out); free(b->in); free(b); return 0;
    }
    for (k = 1; k <= BOND_LEGS; k++) {
        if (c->leg[k] == BOND_LEG_TX) b->tx[b->ntx++] = k;
        else if (c->leg[k] == BOND_LEG_RX) b->rx[b->nrx++] = k;
    }
    if (!b->ntx && !b->nrx) {
        if (err) sprintf(err, "%.*s", errlen - 1, "no leg is TX or RX");
        free(b->out); free(b->in); free(b); return 0;
    }
    b->arq = c->arq && b->ntx && b->nrx;
    b->idle_at = -1.0;
    b->next_id = (unsigned)(c->node_id * 4099 + 1) & 0xFFFF;
    return b;
}

void bond_free(bond *b)
{
    int k;
    if (!b) return;
    for (k = 0; k < b->nout; k++) free(b->out[k].d);
    for (k = 0; k < b->c.rx_msgs; k++) { free(b->in[k].data); free(b->in[k].par); }
    free(b->out); free(b->in); free(b);
}

/* ---- sending */
static void q_put(queue_t *q, int code) { if (q->n < QCAP) { q->q[(q->h + q->n) % QCAP] = code; q->n++; } }
static int q_get(queue_t *q) { int c = q->q[q->h]; q->h = (q->h + 1) % QCAP; q->n--; return c; }
static void q_clear(queue_t *q) { q->h = q->n = 0; }

static int seg_len(const out_t *o, int i) { int r = o->m - i * o->s; return r < o->s ? r : o->s; }

/* segment `code` of the head into b->seg; its length */
static int build(bond *b, int code)
{
    out_t *o = &b->out[0];
    int type = code >> 12, idx = code & 0xFFF, n, j, i;
    unsigned char *p = b->seg;
    p[0] = M0; p[1] = M1; p[2] = (unsigned char)type;
    p[3] = (unsigned char)((b->c.node_id & 15) << 4 | (b->c.peer_id & 15));
    put16(p + 4, o->id); put16(p + 6, (unsigned)o->m);
    p[8] = (unsigned char)o->k; p[9] = (unsigned char)o->w; p[10] = (unsigned char)idx;
    if (type == T_DATA) {
        n = seg_len(o, idx);
        memcpy(p + HDR, o->d + idx * o->s, (size_t)n);
    } else {                                            /* the XOR of row idx, each segment padded to s */
        n = o->s;
        memset(p + HDR, 0, (size_t)n);
        for (j = idx * o->w; j < o->k && j < (idx + 1) * o->w; j++)
            for (i = 0; i < seg_len(o, j); i++) p[HDR + i] ^= o->d[j * o->s + i];
    }
    put16(p + 11, (unsigned)o->s); put16(p + 13, (unsigned)n);
    put16(p + HDR + n, crc16(p + 2, HDR - 2 + n));
    return HDR + n + 2;
}
static int code_len(const bond *b, int code)
{
    const out_t *o = &b->out[0];
    return HDR + 2 + ((code >> 12) == T_DATA ? seg_len(o, code & 0xFFF) : o->s);
}

/* the head's segments onto the queues: every one of them, or only those the far end lacks */
static void plan(bond *b, int resend)
{
    out_t *o = &b->out[0];
    int L = b->ntx, j, k, r, rows;
    if (resend) {
        for (j = 0; j < o->k; j++) if (!bit(o->acked, j)) { q_put(&b->sq, T_DATA << 12 | j); b->st.tx_resent++; }
        return;
    }
    if (b->c.spread == BOND_MIRROR && L > 1) {
        for (j = 0; j < o->k; j++) for (k = 0; k < L; k++) q_put(&b->lq[b->tx[k]], T_DATA << 12 | j);
    } else if (b->c.spread == BOND_PARITY && L > 1) {
        rows = (o->k + o->w - 1) / o->w;
        for (r = 0; r < rows; r++) {
            for (j = r * o->w; j < o->k && j < (r + 1) * o->w; j++) q_put(&b->lq[b->tx[(j - r * o->w + r) % L]], T_DATA << 12 | j);
            q_put(&b->lq[b->tx[(o->w + r) % L]], T_PAR << 12 | r);
        }
    } else for (j = 0; j < o->k; j++) q_put(&b->sq, T_DATA << 12 | j);
}

static void head_start(bond *b)
{
    int k;
    for (k = 1; k <= BOND_LEGS; k++) q_clear(&b->lq[k]);
    q_clear(&b->sq);
    b->rounds = 0; b->idle_at = -1.0;
    if (!b->nout) { b->phase = 0; return; }
    plan(b, 0);
    b->phase = 1;
}

static void head_done(bond *b, int ok, const char *why)
{
    char s[200];
    out_t *o = &b->out[0];
    if (ok) b->st.tx_ok++; else b->st.tx_fail++;
    sprintf(s, "bond: msg %u %s: %d B in %d segment(s)%s%.100s", o->id, ok ? "done" : "given up", o->m - 4, o->k, why ? ": " : "",
            why ? why : "");
    lg(b, s);
    free(o->d);
    memmove(b->out, b->out + 1, sizeof(out_t) * (size_t)(b->nout - 1));
    b->nout--;
    if (b->io.sent) b->io.sent(b->io.u, ok, why);
    head_start(b);
}

int bond_send(bond *b, const unsigned char *d, int n, double now, char *why, int whylen)
{
    out_t *o;
    unsigned long c;
    int L = b->ntx;
    b->now = now;
    if (!b->ntx) { sprintf(why, "%.*s", whylen - 1, "the bond has no TX leg here"); return -1; }
    if (n <= 0) { sprintf(why, "%.*s", whylen - 1, "message empty"); return -1; }
    if (n > b->c.max_msg) { sprintf(why, "message of %d B over bond.max_msg_bytes %d", n, b->c.max_msg); return -1; }
    if (b->nout >= b->c.tx_msgs) { sprintf(why, "bond queue full: %d message(s), bond.tx_queue_msgs", b->nout); return -1; }
    o = &b->out[b->nout];
    memset(o, 0, sizeof *o);
    if (!(o->d = (unsigned char *)malloc((size_t)n + 4))) { sprintf(why, "%.*s", whylen - 1, "out of memory"); return -1; }
    memcpy(o->d, d, (size_t)n);
    c = crc32b(d, n);
    o->d[n] = (unsigned char)(c >> 24); o->d[n + 1] = (unsigned char)(c >> 16); o->d[n + 2] = (unsigned char)(c >> 8); o->d[n + 3] = (unsigned char)c;
    o->m = n + 4;
    o->s = b->c.seg_bytes;
    if ((o->m + o->s - 1) / o->s > MAXK) o->s = (o->m + MAXK - 1) / MAXK;
    o->k = (o->m + o->s - 1) / o->s;
    o->w = b->c.spread == BOND_PARITY && L > 1 ? L - 1 : 0;
    o->id = b->next_id; b->next_id = (b->next_id + 1) & 0xFFFF;
    b->nout++;
    b->st.tx_msgs++;
    if (b->nout == 1) head_start(b);
    return 0;
}

static void send_status(bond *b, in_t *m, int complete, int src, unsigned id, int mm, int k)
{
    unsigned char *p;
    int nb = (k + 7) / 8, l;
    if (!b->arq || b->nctl >= 8) return;
    p = b->ctl[b->nctl];
    p[0] = M0; p[1] = M1; p[2] = T_STAT; p[3] = (unsigned char)((b->c.node_id & 15) << 4 | (src & 15));
    put16(p + 4, id); put16(p + 6, (unsigned)mm); p[8] = (unsigned char)k; p[9] = (unsigned char)(complete ? 1 : 0);
    if (complete) memset(p + SHDR, 0xFF, (size_t)nb); else memcpy(p + SHDR, m->have, (size_t)nb);
    l = SHDR + nb;
    put16(p + l, crc16(p + 2, l - 2));
    b->ctl_len[b->nctl++] = l + 2;
    b->st.st_tx++;
}

/* fill every TX leg that has room: statuses first, then its own queue, then the shared one */
static void pump(bond *b)
{
    int i, leg, room, n, code, any;
    for (i = 0; i < b->ntx; i++) {
        leg = b->tx[i];
        room = b->io.room ? b->io.room(b->io.u, leg) : PACK;
        if (room > PACK - HDR - 2 - MAXSEG) room = PACK - HDR - 2 - MAXSEG;
        n = 0;
        while (b->nctl && n + b->ctl_len[0] <= room) {
            memcpy(b->pk + n, b->ctl[0], (size_t)b->ctl_len[0]); n += b->ctl_len[0];
            memmove(b->ctl, b->ctl + 1, sizeof b->ctl[0] * (size_t)(b->nctl - 1));
            memmove(b->ctl_len, b->ctl_len + 1, sizeof(int) * (size_t)(b->nctl - 1));
            b->nctl--;
        }
        for (any = 1; any && b->phase == 1;) {
            queue_t *q = b->lq[leg].n ? &b->lq[leg] : b->sq.n ? &b->sq : 0;
            any = 0;
            if (!q) break;
            code = q->q[q->h];
            if (n + code_len(b, code) > room && (n || room <= 0)) break;   /* longer than any room: alone, across chunks */
            q_get(q);
            {
                int l = build(b, code);
                memcpy(b->pk + n, b->seg, (size_t)l); n += l;
            }
            b->st.tx_segs++;
            any = 1;
        }
        if (n && b->io.send(b->io.u, leg, b->pk, n) == 0) { b->st.tx_bytes[leg] += n; b->t_tx[leg] = b->now; }
    }
}

static int queues_empty(const bond *b)
{
    int k;
    if (b->sq.n) return 0;
    for (k = 1; k <= BOND_LEGS; k++) if (b->lq[k].n) return 0;
    return 1;
}
static int legs_idle(const bond *b)
{
    int i;
    if (!b->io.idle) return 1;
    for (i = 0; i < b->ntx; i++) if (!b->io.idle(b->io.u, b->tx[i])) return 0;
    return 1;
}

static void head_step(bond *b)
{
    char s[160];
    if (!b->nout || !b->phase) return;
    if (b->phase == 1 && queues_empty(b)) {
        if (!b->arq) { head_done(b, 1, 0); return; }
        b->phase = 2; b->idle_at = -1.0;
    }
    if (b->phase != 2) return;
    if (!legs_idle(b)) { b->idle_at = -1.0; return; }
    if (b->idle_at < 0.0) { b->idle_at = b->now; return; }
    if (b->now - b->idle_at < b->c.ack_wait_s) return;
    if (++b->rounds > b->c.retries) { head_done(b, 0, "no complete status from the far end"); return; }
    sprintf(s, "bond: msg %u: no status in %.0f s, every segment not yet confirmed again, round %d", b->out[0].id, b->c.ack_wait_s,
            b->rounds);
    lg(b, s);
    plan(b, 1);
    b->phase = 1;
}

static void on_status(bond *b, const unsigned char *p, int src)
{
    out_t *o;
    int k, nb, j, miss = 0;
    char s[160];
    unsigned id = get16(p + 4);
    b->st.st_rx++;
    if (!b->nout || b->phase == 0 || b->out[0].id != id || (b->c.peer_id != 15 && src != b->c.peer_id)) return;
    o = &b->out[0];
    k = p[8];
    if (k != o->k || (int)get16(p + 6) != o->m) return;
    if (p[9] & 1) { head_done(b, 1, 0); return; }
    nb = (k + 7) / 8;
    for (j = 0; j < nb; j++) o->acked[j] |= p[SHDR + j];
    for (j = 0; j < k; j++) miss += !bit(o->acked, j);
    if (!miss) { head_done(b, 1, 0); return; }
    if (b->phase != 2) return;                          /* still airing: the rest may fill the gaps */
    if (++b->rounds > b->c.retries) { head_done(b, 0, "segments still missing after the last round"); return; }
    sprintf(s, "bond: msg %u: the far end lacks %d of %d segment(s), round %d", id, miss, k, b->rounds); lg(b, s);
    plan(b, 1);
    b->phase = 1;
}

/* ---- receiving */
static in_t *in_find(bond *b, int src, unsigned id, int m, int k, int s, int w)
{
    int i, old = 0;
    in_t *x;
    for (i = 0; i < b->c.rx_msgs; i++) if (b->in[i].used && b->in[i].src == src && b->in[i].id == id) {
        x = &b->in[i];
        return x->m == m && x->k == k && x->w == w && x->s == s ? x : 0;
    }
    for (i = 0; i < b->c.rx_msgs; i++) if (!b->in[i].used) break;
    if (i == b->c.rx_msgs) {                            /* full: the one heard from longest ago goes */
        for (i = 1; i < b->c.rx_msgs; i++) if (b->in[i].t_last < b->in[old].t_last) old = i;
        i = old; b->st.rx_dropped++;
    }
    x = &b->in[i];
    free(x->data); free(x->par);
    memset(x, 0, sizeof *x);
    x->data = (unsigned char *)calloc((size_t)k, (size_t)s);
    x->par = w ? (unsigned char *)calloc((size_t)((k + w - 1) / w), (size_t)s) : 0;
    if (!x->data || (w && !x->par)) { free(x->data); free(x->par); x->data = x->par = 0; return 0; }
    x->used = 1; x->src = src; x->id = id; x->m = m; x->k = k; x->s = s; x->w = w;
    x->t_stat = b->now;
    return x;
}
static int in_seg_len(const in_t *x, int i) { int r = x->m - i * x->s; return r < x->s ? r : x->s; }

static int was_done(bond *b, int src, unsigned id, int mark)
{
    int i;
    for (i = 0; i < b->ndone; i++) if (b->done[i].src == src && b->done[i].id == id) return i + 1;
    if (mark) {
        b->done[b->done_i].src = src; b->done[b->done_i].id = id; b->done[b->done_i].t = b->now; b->done[b->done_i].t_stat = b->now;
        b->done_i = (b->done_i + 1) % NDONE;
        if (b->ndone < NDONE) b->ndone++;
    }
    return 0;
}

static void rebuild(bond *b, in_t *x)
{
    int r, rows = x->w ? (x->k + x->w - 1) / x->w : 0, j, miss, nm, i;
    for (r = 0; r < rows; r++) {
        if (!bit(x->phave, r)) continue;
        for (j = r * x->w, nm = 0, miss = -1; j < x->k && j < (r + 1) * x->w; j++) if (!bit(x->have, j)) { nm++; miss = j; }
        if (nm != 1) continue;
        memcpy(x->data + miss * x->s, x->par + r * x->s, (size_t)x->s);
        for (j = r * x->w; j < x->k && j < (r + 1) * x->w; j++)
            if (j != miss) for (i = 0; i < x->s; i++) x->data[miss * x->s + i] ^= x->data[j * x->s + i];
        setbit(x->have, miss);
        b->st.rx_rebuilt++;
    }
}

static void try_deliver(bond *b, in_t *x)
{
    int j, n = x->m - 4;
    unsigned long c;
    char s[160];
    const unsigned char *t;
    rebuild(b, x);
    for (j = 0; j < x->k; j++) if (!bit(x->have, j)) return;
    t = x->data + n;
    c = (unsigned long)t[0] << 24 | (unsigned long)t[1] << 16 | (unsigned long)t[2] << 8 | t[3];
    if (crc32b(x->data, n) != c) {
        sprintf(s, "bond: msg %u from node %d: CRC-32 failed, collected again", x->id, x->src); lg(b, s);
        memset(x->have, 0, sizeof x->have); memset(x->phave, 0, sizeof x->phave);
        b->st.rx_bad++;
        return;
    }
    was_done(b, x->src, x->id, 1);
    b->st.rx_msgs++;
    sprintf(s, "bond: msg %u from node %d delivered: %d B in %d segment(s)", x->id, x->src, n, x->k); lg(b, s);
    send_status(b, x, 1, x->src, x->id, x->m, x->k);
    if (b->io.deliver) b->io.deliver(b->io.u, x->src, x->data, n);
    free(x->data); free(x->par);
    memset(x, 0, sizeof *x);
}

static void on_seg(bond *b, int leg, const unsigned char *p, int src)
{
    int type = p[2], m = (int)get16(p + 6), k = p[8], w = p[9], idx = p[10], s = (int)get16(p + 11), n = (int)get16(p + 13), d;
    unsigned id = get16(p + 4);
    in_t *x;
    b->st.rx_segs++; b->st.rx_segs_leg[leg]++; b->t_seg[leg] = b->now;
    if (k < 1 || m < 5 || s < 1 || s > MAXSEG || (k - 1) * s >= m || k * s < m) return;
    if (m - 4 > b->c.max_msg) {                          /* the sender's bond.max_msg_bytes is bigger than ours */
        b->st.rx_big++;
        if (b->now - b->big_at > 10.0) {
            char t[160];
            b->big_at = b->now;
            sprintf(t, "bond: msg %u from node %d is %d B, over bond.max_msg_bytes %d: dropped", id, src, m - 4, b->c.max_msg);
            lg(b, t);
        }
        return;
    }
    if ((d = was_done(b, src, id, 0)) != 0) {            /* our status was lost, or a mirror's late copy */
        b->st.rx_dup++;
        if (b->arq && b->now - b->done[d - 1].t_stat > b->c.ack_wait_s * 0.5) {
            b->done[d - 1].t_stat = b->now;
            send_status(b, 0, 1, src, id, m, k);
        }
        return;
    }
    if (!(x = in_find(b, src, id, m, k, s, w))) return;
    x->t_last = b->now;
    if (type == T_DATA) {
        if (idx >= k || n != in_seg_len(x, idx)) return;
        memcpy(x->data + idx * s, p + HDR, (size_t)n);
        setbit(x->have, idx);
    } else {
        if (!w || idx >= (k + w - 1) / w || n != s) return;
        memcpy(x->par + idx * s, p + HDR, (size_t)n);
        setbit(x->phave, idx);
    }
    try_deliver(b, x);
}

void bond_rx(bond *b, int leg, const unsigned char *d, int n, double now)
{
    unsigned char *r;
    int i, len, type, src, dst, take;
    b->now = now;
    if (leg < 1 || leg > BOND_LEGS) return;
    r = b->rb[leg];
    if (n > 0) { b->st.rx_bytes_leg[leg] += n; b->t_rx[leg] = now; }
    while (n > 0) {
        take = n < RXCAP - b->rbn[leg] ? n : RXCAP - b->rbn[leg];
        memcpy(r + b->rbn[leg], d, (size_t)take); b->rbn[leg] += take; d += take; n -= take;
        for (i = 0;;) {                                 /* segments out of the stream; a bad CRC moves on a byte */
            int rest;
            while (i + 1 < b->rbn[leg] && !(r[i] == M0 && r[i + 1] == M1)) i++;
            rest = b->rbn[leg] - i;
            if (rest < SHDR) break;
            type = r[i + 2];
            if (type == T_STAT) len = SHDR + (r[i + 8] + 7) / 8 + 2;
            else if (type == T_DATA || type == T_PAR) {
                if (rest < HDR) break;
                len = (int)get16(r + i + 13);
                len = len > MAXSEG ? -1 : HDR + len + 2;
            } else len = -1;
            if (len < 0) { i++; continue; }
            if (rest < len) break;
            if (crc16(r + i + 2, len - 4) != get16(r + i + len - 2)) { b->st.rx_bad++; b->st.rx_bad_leg[leg]++; i++; continue; }
            src = r[i + 3] >> 4; dst = r[i + 3] & 15;
            if (src != (b->c.node_id & 15) && (dst == (b->c.node_id & 15) || dst == 15) && (b->c.peer_id == 15 || src == b->c.peer_id)) {
                if (type == T_STAT) on_status(b, r + i, src);
                else on_seg(b, leg, r + i, src);
            }
            i += len;
        }
        if (i > 0) { memmove(r, r + i, (size_t)(b->rbn[leg] - i)); b->rbn[leg] -= i; }
        if (b->rbn[leg] >= RXCAP) { memmove(r, r + 1, (size_t)(RXCAP - 1)); b->rbn[leg]--; }   /* never a whole segment */
    }
}

void bond_poll(bond *b, double now)
{
    int i;
    char s[160];
    b->now = now;
    for (i = 0; i < b->c.rx_msgs; i++) {                 /* quiet: say what is missing, or give it up */
        in_t *x = &b->in[i];
        if (!x->used) continue;
        if (now - x->t_last > b->c.hold_s) {
            sprintf(s, "bond: msg %u from node %d dropped incomplete after %.0f s", x->id, x->src, b->c.hold_s); lg(b, s);
            free(x->data); free(x->par); memset(x, 0, sizeof *x);
            b->st.rx_dropped++;
            continue;
        }
        if (b->arq && now - x->t_last > b->c.ack_wait_s * 0.5 && now - x->t_stat > b->c.ack_wait_s) {
            x->t_stat = now;
            send_status(b, x, 0, x->src, x->id, x->m, x->k);
        }
    }
    pump(b);
    head_step(b);
    pump(b);
}

void bond_get(const bond *b, bond_status *s)
{
    int k;
    *s = b->st;
    s->tx_legs = b->ntx; s->rx_legs = b->nrx; s->arq = b->arq; s->queued = b->nout; s->max_msg = b->c.max_msg;
    for (k = 0; k <= BOND_LEGS; k++) {
        s->rx_age_s[k] = b->t_rx[k] < 0.0 ? -1.0 : b->now - b->t_rx[k];
        s->seg_age_s[k] = b->t_seg[k] < 0.0 ? -1.0 : b->now - b->t_seg[k];
        s->tx_age_s[k] = b->t_tx[k] < 0.0 ? -1.0 : b->now - b->t_tx[k];
    }
}

void bond_reset_stats(bond *b) { memset(&b->st, 0, sizeof b->st); }

int bond_info(const bond *b, char *out, int cap)
{
    static const char *sp[] = { "stripe", "parity", "mirror" };
    int l = 0, k;
    bond_status g;
    const bond_status *t = &g;
    if (cap < 400 + 160 * BOND_LEGS) return 0;
    bond_get(b, &g);
    l += sprintf(out + l, "bond.legs=");
    for (k = 1; k <= BOND_LEGS; k++) l += sprintf(out + l, "%s%d:%s", k > 1 ? "," : "", k,
                                                 b->c.leg[k] == BOND_LEG_TX ? "tx" : b->c.leg[k] == BOND_LEG_RX ? "rx" : "off");
    l += sprintf(out + l, " spread=%s seg_bytes=%d arq=%d peer=%d queued=%d/%d rx_slots=%d max_msg=%d\n", sp[b->c.spread % 3],
                 b->c.seg_bytes, b->arq, b->c.peer_id, b->nout, b->c.tx_msgs, b->c.rx_msgs, b->c.max_msg);
    l += sprintf(out + l, "bond.tx msgs=%ld ok=%ld failed=%ld segs=%ld resent=%ld bytes=%ld,%ld,%ld status_out=%ld\n", t->tx_msgs,
                 t->tx_ok, t->tx_fail, t->tx_segs, t->tx_resent, t->tx_bytes[1], t->tx_bytes[2], t->tx_bytes[3], t->st_tx);
    l += sprintf(out + l, "bond.rx msgs=%ld segs=%ld per_leg=%ld,%ld,%ld rebuilt=%ld bad_crc=%ld dropped=%ld dup=%ld big=%ld status_in=%ld\n",
                 t->rx_msgs, t->rx_segs, t->rx_segs_leg[1], t->rx_segs_leg[2], t->rx_segs_leg[3], t->rx_rebuilt, t->rx_bad,
                 t->rx_dropped, t->rx_dup, t->rx_big, t->st_rx);
    for (k = 1; k <= BOND_LEGS; k++) {                  /* one line a leg: a leg gone quiet shows as its age growing */
        if (b->c.leg[k] == BOND_LEG_TX)
            l += sprintf(out + l, "bond.leg%d=tx bytes=%ld last_tx_s=%.1f\n", k, t->tx_bytes[k], t->tx_age_s[k]);
        else if (b->c.leg[k] == BOND_LEG_RX)
            l += sprintf(out + l, "bond.leg%d=rx bytes=%ld segs=%ld bad_crc=%ld last_rx_s=%.1f last_seg_s=%.1f\n", k,
                         t->rx_bytes_leg[k], t->rx_segs_leg[k], t->rx_bad_leg[k], t->rx_age_s[k], t->seg_age_s[k]);
    }
    return l;
}
