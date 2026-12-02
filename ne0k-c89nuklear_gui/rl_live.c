/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* rl_live.c -- RobustLink TX + gate-free live RX (see rl_live.h). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "rl_live.h"
#include "ofdm_cfg.h"
#include "ofdm_sym.h"
#include "ofdm_acq.h"
#include "ofdm_rl.h"

#define RLL_SEED_PRE 0x51C7u     /* _SEED_RL_PRE: the carrier PN pattern       */
#define RLL_SEED_PN  0x2E8Bu     /* _SEED_RL_PN: the per-symbol sign PRBS      */
#define RLL_N_PRE    8
#define RLL_RESYNC   24
#define RLL_CC_DEPTH 8
#define RLL_MAXPEND  8
#define RLL_FINE_ROWS 3          /* _RL_FINE_ROWS: rows of a cluster fine-searched and walked */
#define RLL_TOPROWS  8           /* hit rows kept per cluster: enough for RLL_FINE_ROWS picks */
#define RLL_MAX_FRAME_S 60.0     /* longest frame the ring holds              */
#define RLL_MARGIN   64          /* samples kept ahead of a candidate (clock search) */

static const double RLL_Q[RLL_N_PRE] = { 1, 1, 1, -1, -1, 1, -1, 1 };

/* one cluster of hit rows: its strongest hits, coherence descending and earliest first on ties; after fine(), its
   locks in the order they are walked, li the one being walked, best and coh that lock */
typedef struct {
    long row[RLL_TOPROWS]; double rcoh[RLL_TOPROWS]; int nrow;
    long lk[RLL_FINE_ROWS]; double lc[RLL_FINE_ROWS]; int nl, li;
    long best; double coh; long try_at; int fined;
} rll_cand;

struct rll {
    rll_cfg c;
    ofdm_cfg oc;
    int N, CP, SYM, T, n_occ, step, max_payload;
    double *kre, *kim;
    void *rl_mem, *acq_mem, *sym_mem;
    ofdm_rl *rl;
    ofdm_acq *acq;
    ofdm_sym *sym;
    size_t ws;
    /* TX scratch */
    unsigned char *bits;
    long bits_cap;
    double *ore, *oim, *tsym;
    /* RX */
    double *ring, *lin, *metric;
    long cap, fed, next_cand, hop, mcap, busy_until;
    int open; long op_last; rll_cand op;
    rll_cand pend[RLL_MAXPEND];
    int npend;
    rll_stats st;
};

static int gcd_i(int a, int b) { while (b) { int t = a % b; a = b; b = t; } return a; }

void rll_defaults(rll_cfg *c)
{
    c->fs = 48000; c->n_fft = 4096; c->cp_ratio = 0.375; c->f_lo = 400.0; c->f_hi = 9000.0;
    c->groups = 16; c->fec = OFDM_RL_FEC_CC; c->track = OFDM_RL_TRACK_CLOCK; c->mrc = OFDM_RL_MRC_NOISE;
    c->ecc = 10; c->n_lead = 6; c->gate = 0.18;
}

/* payload symbols (no lead, preamble or re-sync) for a plen-byte payload */
static long pay_syms(const rll *r, long plen)
{
    long G = r->c.groups, nbits = 16 + 8 * (plen + r->c.ecc);
    if (r->c.fec == OFDM_RL_FEC_CC) {
        long nc = 2 * (nbits + 6), blk = (long)RLL_CC_DEPTH * G, nb = (nc + blk - 1) / blk;
        if (nb < 1) nb = 1;
        return nb * RLL_CC_DEPTH;
    }
    return (nbits + G - 1) / G;
}

static long with_resync(long n_sym) { return n_sym + (n_sym > 0 ? (n_sym - 1) / RLL_RESYNC : 0); }

/* samples from the preamble start to the frame end */
static long frame_len(const rll *r, long plen)
{
    return (RLL_N_PRE + with_resync(pay_syms(r, plen))) * (long)r->SYM + 2L * r->T;
}

/* samples from the preamble start the walk needs before it can read the length field */
static long header_len(const rll *r)
{
    long G = r->c.groups, s;
    if (r->c.fec == OFDM_RL_FEC_CC) {
        s = (96 + G - 1) / G;                                   /* RL_CC_HDR_AT coded bits ... */
        s = (s + RLL_CC_DEPTH - 1) / RLL_CC_DEPTH * RLL_CC_DEPTH;   /* ... at a whole interleaver block */
    } else s = (16 + G - 1) / G;
    return (RLL_N_PRE + with_resync(s) + 1) * (long)r->SYM + r->N;
}

rll *rll_new(const rll_cfg *c, char *err, int errlen)
{
    rll *r;
    size_t need;
    int rc, topk;
    char e[200];
    e[0] = 0;
    r = (rll *)calloc(1, sizeof *r);
    if (!r) { strncpy(err, "out of memory", (size_t)errlen); return 0; }
    r->c = *c;
    if (r->c.groups < 1) r->c.groups = 1;
    if (ofdm_cfg_build(&r->oc, c->n_fft, c->cp_ratio, c->f_lo, c->f_hi, 8, c->fs, 16, 256, 2, 2.0, 20.0, 32) != 0) {
        sprintf(e, "band / geometry does not build (n_fft %d, cp %g, %g-%g Hz)", c->n_fft, c->cp_ratio, c->f_lo, c->f_hi);
        goto fail;
    }
    r->N = r->oc.n_fft; r->CP = r->oc.cp_len; r->SYM = r->oc.symbol_samples; r->T = r->oc.taper_samples;
    r->n_occ = r->oc.n_occupied;
    if (r->c.groups > r->n_occ) r->c.groups = r->n_occ;
    r->step = gcd_i(r->SYM, r->CP / 4 > 8 ? r->CP / 4 : 8);
    /* the longest payload whose frame still fits RLL_MAX_FRAME_S */
    for (r->max_payload = RLL_MAX_PAYLOAD; r->max_payload > 1; r->max_payload--)
        if ((double)frame_len(r, r->max_payload) / c->fs <= RLL_MAX_FRAME_S) break;
    r->kre = (double *)calloc((size_t)r->n_occ, sizeof(double));
    r->kim = (double *)calloc((size_t)r->n_occ, sizeof(double));
    r->ore = (double *)calloc((size_t)r->n_occ, sizeof(double));
    r->oim = (double *)calloc((size_t)r->n_occ, sizeof(double));
    if (!r->kre || !r->kim || !r->ore || !r->oim) { strcpy(e, "out of memory"); goto fail; }
    ofdm_known_bpsk(r->kre, r->n_occ, RLL_SEED_PRE, 1.0 / sqrt(2.0));

    need = ofdm_rl_workspace(r->N, r->n_occ, c->ecc, r->c.groups, c->fec, r->max_payload);
    r->rl_mem = need ? malloc(need) : 0;
    if (!r->rl_mem) { strcpy(e, "RobustLink workspace rejected / out of memory"); goto fail; }
    r->ws = need;
    rc = ofdm_rl_init(&r->rl, r->rl_mem, need, r->N, r->CP, r->oc.bin_lo, r->n_occ, r->kre, r->kim, RLL_SEED_PN,
                      c->ecc, r->c.groups, c->track, c->fec, c->mrc, r->max_payload);
    if (rc) { sprintf(e, "ofdm_rl_init rc=%d", rc); goto fail; }

    topk = r->n_occ;                                            /* acq="wide" */
    need = ofdm_acq_workspace(r->N, r->CP, r->n_occ, RLL_N_PRE, r->step, topk);
    r->acq_mem = need ? malloc(need) : 0;
    if (!r->acq_mem) { strcpy(e, "acquisition workspace rejected / out of memory"); goto fail; }
    r->ws += need;
    rc = ofdm_acq_init(&r->acq, r->acq_mem, need, r->kre, r->kim, RLL_Q, r->N, r->CP, r->oc.bin_lo, r->n_occ,
                       RLL_N_PRE, r->step, topk);
    if (rc) { sprintf(e, "ofdm_acq_init rc=%d", rc); goto fail; }

    need = ofdm_sym_workspace(&r->oc);
    r->sym_mem = need ? malloc(need) : 0;
    if (!r->sym_mem || ofdm_sym_init(&r->sym, r->sym_mem, need, &r->oc) != 0) { strcpy(e, "symbol builder init failed"); goto fail; }
    r->tsym = (double *)malloc(sizeof(double) * (size_t)ofdm_sym_max_len(r->sym));
    r->bits_cap = (pay_syms(r, r->max_payload) + 1) * r->c.groups;
    r->bits = (unsigned char *)malloc((size_t)r->bits_cap);
    if (!r->tsym || !r->bits) { strcpy(e, "out of memory"); goto fail; }

    /* RX ring: the longest frame + a scan hop + the preamble span, one second spare */
    r->hop = c->fs;
    r->cap = frame_len(r, r->max_payload) + 2 * r->hop + (long)RLL_N_PRE * r->SYM + c->fs + RLL_MARGIN;
    r->ring = (double *)calloc((size_t)r->cap, sizeof(double));
    r->lin = (double *)malloc(sizeof(double) * (size_t)r->cap);
    r->mcap = r->cap / r->step + 2;
    r->metric = (double *)malloc(sizeof(double) * (size_t)r->mcap);
    if (!r->ring || !r->lin || !r->metric) { strcpy(e, "out of memory (RX ring)"); goto fail; }
    r->ws += sizeof(double) * (size_t)(2 * r->cap + r->mcap);
    r->busy_until = -1;
    r->st.n_occ = r->n_occ; r->st.bin_lo = r->oc.bin_lo; r->st.max_payload = r->max_payload;
    r->st.sym_s = (double)r->SYM / c->fs;
    r->st.max_frame_s = (double)frame_len(r, r->max_payload) / c->fs;
    r->st.last_rc = 0; r->st.last_coh = r->st.last_evm = -1.0;
    return r;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    rll_free(r);
    return 0;
}

void rll_free(rll *r)
{
    if (!r) return;
    free(r->kre); free(r->kim); free(r->ore); free(r->oim);
    free(r->rl_mem); free(r->acq_mem); free(r->sym_mem);
    free(r->tsym); free(r->bits); free(r->ring); free(r->lin); free(r->metric);
    free(r);
}

long rll_tx_len(rll *r, int len)
{
    if (!r || len < 1 || len > r->max_payload) return -1;
    return (r->c.n_lead + RLL_N_PRE + with_resync(pay_syms(r, len))) * (long)r->SYM + 2L * r->T;
}

double rll_net_bps(const rll *r)
{
    /* 8 payload bits of every (8 + 8*ecc/plen) at a 64-byte payload, re-syncs included */
    long plen = 64, ns;
    if (!r) return 0.0;
    ns = with_resync(pay_syms(r, plen));
    return 8.0 * plen / ((double)ns * r->SYM / r->c.fs);
}

/* one symbol (carriers in ore/oim) overlap-added at out[at] */
static void put_sym(rll *r, float *out, long at)
{
    int n = ofdm_sym_make(r->sym, r->ore, r->oim, 1, r->tsym), k;
    for (k = 0; k < n; k++) out[at + k] += (float)r->tsym[k];
}

long rll_tx_build(rll *r, const unsigned char *p, int len, float *out, long cap)
{
    long nt = rll_tx_len(r, len), nb, ns, s, at = 0, i;
    int G, g, k;
    unsigned char *pn;
    double pk = 0.0;
    if (nt < 0 || nt > cap || !out) return -1;
    G = r->c.groups;
    nb = ofdm_rl_frame_bits(r->rl, p, len, r->bits, r->bits_cap);
    if (nb <= 0) return -1;
    ns = nb / G;
    pn = (unsigned char *)malloc((size_t)nb);
    if (!pn) return -1;
    ofdm_prbs(pn, (int)nb, RLL_SEED_PN);
    for (i = 0; i < nt; i++) out[i] = 0.0f;
    for (k = 0; k < r->n_occ; k++) { r->ore[k] = r->kre[k]; r->oim[k] = r->kim[k]; }
    for (i = 0; i < r->c.n_lead; i++, at += r->SYM) put_sym(r, out, at);
    for (i = 0; i < RLL_N_PRE; i++, at += r->SYM) {
        for (k = 0; k < r->n_occ; k++) { r->ore[k] = RLL_Q[i] * r->kre[k]; r->oim[k] = RLL_Q[i] * r->kim[k]; }
        put_sym(r, out, at);
    }
    for (s = 0; s < ns; s++) {
        if (s > 0 && s % RLL_RESYNC == 0) {
            for (k = 0; k < r->n_occ; k++) { r->ore[k] = r->kre[k]; r->oim[k] = r->kim[k]; }
            put_sym(r, out, at); at += r->SYM;
        }
        for (k = 0; k < r->n_occ; k++) {
            long j;
            double sg;
            g = k % G;                                          /* group g = carriers g, g+G, ... */
            j = s * G + g;
            sg = (1.0 - 2.0 * r->bits[j]) * (pn[j] ? -1.0 : 1.0);
            r->ore[k] = sg * r->kre[k]; r->oim[k] = sg * r->kim[k];
        }
        put_sym(r, out, at); at += r->SYM;
    }
    free(pn);
    for (i = 0; i < nt; i++) if (fabs(out[i]) > pk) pk = fabs(out[i]);
    if (pk > 0.0) for (i = 0; i < nt; i++) out[i] = (float)(out[i] / pk);
    return nt;
}

void rll_feed(rll *r, const float *x, int n)
{
    int k;
    if (!r) return;
    for (k = 0; k < n; k++) r->ring[(r->fed + k) % r->cap] = x[k];
    r->fed += n;
}

long rll_fed(const rll *r) { return r ? r->fed : 0; }

/* stream [a, b) out of the ring into r->lin; 0 if no longer held */
static int copy_out(rll *r, long a, long b)
{
    long k;
    if (a < 0 || b > r->fed || b <= a || r->fed - a > r->cap) return 0;
    for (k = a; k < b; k++) r->lin[k - a] = r->ring[k % r->cap];
    return 1;
}

/* insert a hit row into a cluster's top rows: coherence descending, a tie after the earlier rows */
static void top_row(rll_cand *c, long at, double m)
{
    int k = c->nrow < RLL_TOPROWS ? c->nrow : RLL_TOPROWS - 1, j;
    if (c->nrow == RLL_TOPROWS && m <= c->rcoh[k]) return;
    for (j = k; j > 0 && c->rcoh[j - 1] < m; j--) { c->row[j] = c->row[j - 1]; c->rcoh[j] = c->rcoh[j - 1]; }
    c->row[j] = at; c->rcoh[j] = m;
    if (c->nrow < RLL_TOPROWS) c->nrow++;
}

static void add_cand(rll *r, const rll_cand *op)
{
    int i, w = -1;
    long best = op->row[0];
    double coh = op->rcoh[0];
    if (best < r->busy_until) return;
    if (r->npend < RLL_MAXPEND) w = r->npend++;
    else {                                                      /* full: replace the weakest if weaker */
        for (i = 0; i < r->npend; i++) if (w < 0 || r->pend[i].coh < r->pend[w].coh) w = i;
        if (r->pend[w].coh >= coh) { r->st.dropped++; return; }
        r->st.dropped++;
    }
    r->pend[w] = *op;
    r->pend[w].best = best; r->pend[w].coh = coh; r->pend[w].fined = 0; r->pend[w].nl = r->pend[w].li = 0;
    r->pend[w].try_at = best + header_len(r) + RLL_MARGIN;
}

static void drop_cand(rll *r, int i) { r->pend[i] = r->pend[--r->npend]; }

static void scan(rll *r)
{
    long a = r->next_cand, b = r->fed, i;
    ofdm_acq_info info;
    double pk = 0.0;
    if (a < r->fed - r->cap + 1) a = r->fed - r->cap + 1;       /* fell behind: skip ahead */
    if (a < 0) a = 0;
    if (!copy_out(r, a, b)) return;
    if (ofdm_acq_run(r->acq, r->lin, (int)(b - a), r->metric, (int)r->mcap, &info) != 0 || info.n_cand <= 0) return;
    r->st.scans++;
    for (i = 0; i < info.n_cand; i++) {
        long at = a + i * info.start_step;
        double m = r->metric[i];
        if (m > pk) pk = m;
        if (r->open && at - r->op_last >= 2L * r->SYM) { add_cand(r, &r->op); r->open = 0; }
        if (m < r->c.gate) continue;
        r->st.hits++;
        if (!r->open) { r->open = 1; r->op.nrow = 0; }
        r->op_last = at;
        top_row(&r->op, at, m);
    }
    r->next_cand = a + info.n_cand * (long)info.start_step;
    if (r->open && r->next_cand - r->op_last >= 2L * r->SYM) { add_cand(r, &r->op); r->open = 0; }
    r->st.peak_coh = pk;
}

/* RobustLink._fine_locks: the RLL_FINE_ROWS strongest hit rows more than one step apart, each fine-searched over
   [max(0, row-step), row+step) at stride 4, first maximum; a lock equal to an earlier one is dropped.  Returns 0
   while the audio the searches need has not all arrived, with try_at moved to when it will have. */
static int fine(rll *r, rll_cand *c)
{
    long rows[RLL_FINE_ROWS], a, b, s, best, need = 0;
    long span = (long)(RLL_N_PRE - 1) * r->SYM + r->CP + r->N;
    double m, bm;
    int nr = 0, i, k, j;
    for (i = 0; i < c->nrow && nr < RLL_FINE_ROWS; i++) {
        for (k = 0; k < nr; k++) { long d = c->row[i] - rows[k]; if (d < 0) d = -d; if (d <= r->step) break; }
        if (k == nr) rows[nr++] = c->row[i];
    }
    for (k = 0; k < nr; k++) if (rows[k] + r->step + span > need) need = rows[k] + r->step + span;
    if (need > r->fed) { c->try_at = need; return 0; }
    c->nl = 0;
    for (k = 0; k < nr; k++) {
        a = rows[k] - r->step;
        if (a < 0) a = 0;
        b = rows[k] + r->step + span;
        if (!copy_out(r, a, b)) continue;
        best = rows[k]; bm = -1.0;
        for (s = a; s < rows[k] + r->step; s += 4) {
            m = ofdm_rl_q_coherence(r->rl, r->lin, (int)(b - a), (int)(s - a), r->n_occ);
            if (m > bm) { bm = m; best = s; }
        }
        for (j = 0; j < c->nl; j++) if (c->lk[j] == best) break;
        if (j == c->nl) { c->lk[c->nl] = best; c->lc[c->nl] = bm; c->nl++; }
    }
    c->fined = 1; c->li = 0;
    if (c->nl > 0) { c->best = c->lk[0]; c->coh = c->lc[0]; }
    return 1;
}

int rll_poll(rll *r, rll_pkt *pk, void (*log)(void *, const char *), void *u)
{
    char s[240];
    int i, rc;
    long need;
    ofdm_rl_stats st;
    if (!r) return 0;
    need = (long)RLL_N_PRE * r->SYM + r->N;
    if (r->fed - r->next_cand >= r->hop + need) scan(r);
    r->st.pending = r->npend;
    for (i = 0; i < r->npend; i++) {
        rll_cand *c = &r->pend[i];
        long a, plen;
        if (r->fed < c->try_at) continue;
        if (c->best < r->busy_until) { drop_cand(r, i); i--; continue; }
        if (!c->fined && !fine(r, c)) continue;
        a = c->best - RLL_MARGIN;
        if (a < 0) a = 0;
        if (!copy_out(r, a, r->fed)) { r->st.dropped++; drop_cand(r, i); i--; continue; }
        r->st.walks++;
        rc = ofdm_rl_walk(r->rl, r->lin, (int)(r->fed - a), (int)(c->best - a), pk->data, RLL_MAX_PAYLOAD, &st);
        r->st.last_rc = rc; r->st.last_coh = c->coh; r->st.last_evm = st.evm_pct;
        if (rc >= 0) {
            pk->len = rc; pk->data[rc] = 0;
            pk->start = c->best; pk->end = c->best + frame_len(r, rc);
            pk->evm_pct = st.evm_pct; pk->coh = c->coh; pk->n_sym = st.n_sym; pk->cc_iters = st.cc_iters;
            r->busy_until = pk->end;
            r->st.frames++;
            drop_cand(r, i);
            for (i = 0; i < r->npend; i++) if (r->pend[i].best < r->busy_until) { drop_cand(r, i); i--; }
            return 1;
        }
        plen = st.plen;
        if (rc == OFDM_RL_ENOFRAME) {
            if (plen > 0 && plen <= r->max_payload && r->fed < c->best + frame_len(r, plen) + RLL_MARGIN) {
                c->try_at = c->best + frame_len(r, plen) + RLL_MARGIN;      /* header read: wait for the end */
                continue;
            }
            if (plen == 0 && r->fed < c->best + header_len(r) + 2L * r->SYM) { c->try_at = r->fed + r->SYM; continue; }
        }
        r->st.bad++;
        if (log) {
            sprintf(s, "rl rx: lock at coherence %.3f did not decode (%s, len field %ld, EVM %.0f%%, %d symbols)", c->coh,
                    rc == OFDM_RL_ERS ? "RS rejected" : rc == OFDM_RL_EBIG ? "too long" : "no valid header",
                    plen, st.evm_pct, st.n_sym);
            log(u, s);
        }
        if (c->li + 1 < c->nl) {                                /* the next lock of the cluster */
            c->li++; c->best = c->lk[c->li]; c->coh = c->lc[c->li];
            c->try_at = c->best + header_len(r) + RLL_MARGIN;
            continue;
        }
        drop_cand(r, i); i--;
    }
    r->st.pending = r->npend;
    return 0;
}

void rll_stats_get(const rll *r, rll_stats *s)
{
    if (!r) { memset(s, 0, sizeof *s); return; }
    *s = r->st;
    s->workspace = r->ws;
    s->pending = r->npend;
}
