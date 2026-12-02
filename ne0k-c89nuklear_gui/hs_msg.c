/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_msg.c -- see hs_msg.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hs_msg.h"
#include "ofdm_cfg.h"
#include "ofdm_sym.h"
#include "ofdm_acq.h"
#include "ofdm_rl.h"
#include "hs_dec.h"

#define SEED_PRE 0x51C7u        /* _SEED_RL_PRE */
#define SEED_PN  0x2E8Bu        /* _SEED_RL_PN  */
#define N_PRE    8
#define RESYNC   24
#define GATE     0.60           /* _RL_GATE      */
#define CLUSTERS 3              /* _RL_CLUSTERS  */
#define FINE_ROWS 3             /* _RL_FINE_ROWS */
#define COH_TOPK 40             /* _COH_CARRIERS */
#define MAX_STEP 3              /* HS_RL_MAX_STEP        */
#define BOOT_STEP 2             /* HS_RL_BOOTSTRAP_STEP  */
#define MIN_PER_GROUP 6         /* HS_FAST_MIN_PER_GROUP */
#define N_STEPS  6

static const int STEPS[N_STEPS] = { 1, 2, 4, 8, 16, 32 };      /* HS_RL_STEPS */
static const double Q[N_PRE] = { 1, 1, 1, -1, -1, 1, -1, 1 };

struct hsm {
    hsm_cfg c;
    ofdm_cfg oc;
    int N, CP, SYM, T, n_occ, step, topk, step_cap, fstride, D;
    hsm *rx;                     /* D > 1: the receiver at fs / D that hsm_rx_at, hsm_find run through dec */
    hsd dec;
    double *kre, *kim, *ore, *oim, *tsym, *metric;
    unsigned char *bits, *pn;
    long bits_cap, max_cap, mcap;
    long m_org, m_nc;            /* metric[0..m_nc) holds the scan of a capture whose sample 0 is m_org; m_nc 0: none */
    void *rl_mem, *acq_mem, *sym_mem;
    ofdm_rl *rl;
    ofdm_acq *acq;
    ofdm_sym *sym;
};

unsigned hsm_crc16(const unsigned char *d, int n)
{
    unsigned crc = 0xFFFF;
    int i, k;
    for (i = 0; i < n; i++) {
        crc ^= (unsigned)d[i] << 8;
        for (k = 0; k < 8; k++) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
    }
    return crc;
}

int hsm_pack(int mtype, unsigned proof, const unsigned char *body, int blen, unsigned char *out, int cap)
{
    unsigned c;
    if (blen < 0 || 5 + blen > cap) return -1;
    c = hsm_crc16(body, blen);
    out[0] = (unsigned char)mtype;
    out[1] = (unsigned char)(proof >> 8); out[2] = (unsigned char)proof;
    out[3] = (unsigned char)(c >> 8); out[4] = (unsigned char)c;
    if (blen) memcpy(out + 5, body, (size_t)blen);
    return 5 + blen;
}

int hsm_unpack(const unsigned char *msg, int len, int *mtype, unsigned *proof, const unsigned char **body, int *blen)
{
    unsigned bc;
    if (len < 5) return -1;
    bc = ((unsigned)msg[3] << 8) | msg[4];
    if (msg[0] < 1 || msg[0] > HSM_MSG_MDATA || hsm_crc16(msg + 5, len - 5) != bc) return -1;   /* _MSG_NAMES + RLDATA, MDATA */
    if (mtype) *mtype = msg[0];
    if (proof) *proof = ((unsigned)msg[1] << 8) | msg[2];
    if (body) *body = msg + 5;
    if (blen) *blen = len - 5;
    return 0;
}

static int ident_char(int c) { return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '/' || c == '-'; }

int hsm_ident_body(const char *call, unsigned char *out)
{
    int n = 0, e;
    while (*call == ' ') call++;
    e = (int)strlen(call);
    while (e > 0 && call[e - 1] == ' ') e--;
    if (e < 1 || e > HSM_IDENT_MAX) return -1;
    for (n = 0; n < e; n++) {
        int c = (unsigned char)call[n];
        if (c >= 'a' && c <= 'z') c -= 32;
        if (!ident_char(c)) return -1;
        out[n] = (unsigned char)c;
    }
    return n;
}

int hsm_ident_call(const unsigned char *body, int len, char *call)
{
    int i;
    if (len < 1 || len > HSM_IDENT_MAX) return -1;
    for (i = 0; i < len; i++) if (!ident_char(body[i])) return -1;
    memcpy(call, body, (size_t)len);
    call[len] = 0;
    return 0;
}

void hsm_defaults(hsm_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = 48000; c->pilot_spacing = 8; c->cp_ratio = 0.25; c->f_lo = 400.0; c->f_hi = 4000.0;
}

/* Python round() (half to even) */
static int round_even(double x)
{
    double f = floor(x), d = x - f;
    if (d > 0.5) return (int)f + 1;
    if (d < 0.5) return (int)f;
    return ((long)f % 2 == 0) ? (int)f : (int)f + 1;
}

/* geometry_step_cap: against HS_BAND at HS_MSG_NFFT, referenced to the ceiling step */
static int calc_step_cap(const hsm *m)
{
    ofdm_cfg ref;
    double ref_cp_s, cp_s, g_spread, g_cp, g_max, base;
    int ref_occ, occ, idx;
    if (ofdm_cfg_build(&ref, HSM_MSG_NFFT, 0.25, 400.0, 4000.0, 8, m->c.fs, 16, 256, 2, 2.0, 20.0, 32) != 0)
        return N_STEPS - 1;
    ref_occ = ref.n_occupied > 1 ? ref.n_occupied : 1;
    ref_cp_s = (double)ref.cp_len / (ref.sample_rate > 1 ? ref.sample_rate : 1);
    occ = m->n_occ > 1 ? m->n_occ : 1;
    cp_s = (double)m->CP / (m->c.fs > 1 ? m->c.fs : 1);
    base = STEPS[MAX_STEP];
    g_spread = occ / (ref_occ / base);
    g_cp = ref_cp_s > 0 ? base * (cp_s / ref_cp_s) : base;
    g_max = g_spread < g_cp ? g_spread : g_cp;
    if (g_max <= 1.0) return 0;
    idx = round_even(log(g_max) / log(2.0));
    return idx < 0 ? 0 : idx > N_STEPS - 1 ? N_STEPS - 1 : idx;
}

static hsm *new_at(const hsm_cfg *c, int nfft, long max_capture, char *err, int errlen)
{
    hsm *m;
    size_t need;
    int rc, maxg = STEPS[MAX_STEP];
    char e[200];
    e[0] = 0;
    m = (hsm *)calloc(1, sizeof *m);
    if (!m) { if (err && errlen > 0) { strncpy(err, "out of memory", (size_t)errlen - 1); err[errlen - 1] = 0; } return 0; }
    m->c = *c;
    if (ofdm_cfg_build(&m->oc, nfft, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs,
                       16, 256, 2, 2.0, 20.0, 32) != 0) {
        sprintf(e, "message geometry does not build (cp %g, %g-%g Hz)", c->cp_ratio, c->f_lo, c->f_hi);
        goto fail;
    }
    m->N = m->oc.n_fft; m->CP = m->oc.cp_len; m->SYM = m->oc.symbol_samples; m->T = m->oc.taper_samples;
    m->n_occ = m->oc.n_occupied;
    /* _acq_grid_step(SYM, 5 * CP // 8): the largest divisor of SYM not above max(8, 5*CP/8) */
    { int d = 5 * m->CP / 8 > 8 ? 5 * m->CP / 8 : 8; if (d > m->SYM) d = m->SYM; while (d > 1 && m->SYM % d) d--; m->step = d; }
    m->fstride = 4 * c->fs / 48000 > 1 ? 4 * c->fs / 48000 : 1;   /* the fine search's 4 samples at 48 kHz, in time */
    m->D = 1;
    m->topk = COH_TOPK < m->n_occ ? COH_TOPK : m->n_occ;
    m->step_cap = calc_step_cap(m);
    m->max_cap = max_capture;
    m->kre = (double *)calloc((size_t)m->n_occ, sizeof(double));
    m->kim = (double *)calloc((size_t)m->n_occ, sizeof(double));
    m->ore = (double *)calloc((size_t)m->n_occ, sizeof(double));
    m->oim = (double *)calloc((size_t)m->n_occ, sizeof(double));
    if (!m->kre || !m->kim || !m->ore || !m->oim) { strcpy(e, "out of memory"); goto fail; }
    ofdm_known_bpsk(m->kre, m->n_occ, SEED_PRE, 1.0 / sqrt(2.0));

    if (maxg > m->n_occ) maxg = m->n_occ;
    need = ofdm_rl_workspace(m->N, m->n_occ, HSM_ECC, maxg, OFDM_RL_FEC_RS, HSM_MAX_MSG);
    m->rl_mem = need ? malloc(need) : 0;
    if (!m->rl_mem) { strcpy(e, "RobustLink workspace rejected / out of memory"); goto fail; }
    rc = ofdm_rl_init(&m->rl, m->rl_mem, need, m->N, m->CP, m->oc.bin_lo, m->n_occ, m->kre, m->kim, SEED_PN,
                      HSM_ECC, maxg, OFDM_RL_TRACK_RESYNC, OFDM_RL_FEC_RS, OFDM_RL_MRC_WHITE, HSM_MAX_MSG);
    if (rc) { sprintf(e, "ofdm_rl_init rc=%d", rc); goto fail; }

    need = ofdm_acq_workspace(m->N, m->CP, m->n_occ, N_PRE, m->step, m->topk);
    m->acq_mem = need ? malloc(need) : 0;
    if (!m->acq_mem) { strcpy(e, "acquisition workspace rejected / out of memory"); goto fail; }
    rc = ofdm_acq_init(&m->acq, m->acq_mem, need, m->kre, m->kim, Q, m->N, m->CP, m->oc.bin_lo, m->n_occ,
                       N_PRE, m->step, m->topk);
    if (rc) { sprintf(e, "ofdm_acq_init rc=%d", rc); goto fail; }

    need = ofdm_sym_workspace(&m->oc);
    m->sym_mem = need ? malloc(need) : 0;
    if (!m->sym_mem || ofdm_sym_init(&m->sym, m->sym_mem, need, &m->oc) != 0) { strcpy(e, "symbol builder init failed"); goto fail; }
    m->tsym = (double *)malloc(sizeof(double) * (size_t)ofdm_sym_max_len(m->sym));
    m->bits_cap = (long)(16 + 8 * (HSM_MAX_MSG + 64)) + 64;     /* G=1 bit count of the largest payload */
    m->bits = (unsigned char *)malloc((size_t)m->bits_cap);
    m->pn = (unsigned char *)malloc((size_t)m->bits_cap);
    m->mcap = max_capture / m->step + 2;
    m->metric = (double *)malloc(sizeof(double) * (size_t)m->mcap);
    if (!m->tsym || !m->bits || !m->pn || !m->metric) { strcpy(e, "out of memory"); goto fail; }
    return m;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    hsm_free(m);
    return 0;
}

hsm *hsm_new(const hsm_cfg *c, long max_capture, char *err, int errlen)
{
    return hsm_new_dec(c, max_capture, HSD_MAX_D, err, errlen);
}

hsm *hsm_new_dec(const hsm_cfg *c, long max_capture, int dmax, char *err, int errlen)
{
    hsm *m = new_at(c, HSM_MSG_NFFT, max_capture, err, errlen), *r;
    hsm_cfg rc;
    int D;
    if (!m) return 0;
    D = hsd_pick(c->fs, m->N, m->CP, m->oc.freq_hi_hz, dmax);
    if (D <= 1) return m;
    rc = *c; rc.fs = c->fs / D;
    r = new_at(&rc, HSM_MSG_NFFT / D, max_capture / D + 2, 0, 0);
    /* the receiver at fs / D must hear the same carriers on the same symbol times */
    if (!r || r->oc.bin_lo != m->oc.bin_lo || r->n_occ != m->n_occ || r->CP * D != m->CP || r->step * D != m->step
        || hsd_init(&m->dec, D, c->fs, m->oc.freq_hi_hz, max_capture) != 0) { hsm_free(r); return m; }
    m->rx = r; m->D = D;
    return m;
}

int hsm_rx_decim(const hsm *m) { return m ? m->D : 1; }

void hsm_free(hsm *m)
{
    if (!m) return;
    hsm_free(m->rx); hsd_free(&m->dec);
    free(m->kre); free(m->kim); free(m->ore); free(m->oim); free(m->tsym); free(m->metric);
    free(m->bits); free(m->pn); free(m->rl_mem); free(m->acq_mem); free(m->sym_mem);
    free(m);
}

int hsm_n_occupied(const hsm *m) { return m ? m->n_occ : 0; }
int hsm_step_cap(const hsm *m) { return m ? m->step_cap : 0; }

int hsm_bootstrap_groups(const hsm *m)
{
    int step = BOOT_STEP, cap, g;
    if (step > MAX_STEP) step = MAX_STEP;
    if (step > m->step_cap) step = m->step_cap;
    if (step < 0) step = 0;
    cap = m->n_occ / MIN_PER_GROUP;
    if (cap < 1) cap = 1;
    g = STEPS[step] < cap ? STEPS[step] : cap;
    return g < 1 ? 1 : g;
}

int hsm_fast_groups(const hsm *m, const unsigned char *b, int len)
{
    int n, i, k, gi, best = 1, g_cap, any = 0;
    int counts[32];
    if (!b || len <= 0) return 1;
    n = len * 8 / 3;                                            /* _codes_of: padding codes included */
    if (n <= 0) return 1;
    g_cap = m->n_occ / MIN_PER_GROUP;
    if (g_cap < 1) g_cap = 1;
    if (g_cap > STEPS[m->step_cap]) g_cap = STEPS[m->step_cap];
    for (gi = 0; gi <= MAX_STEP; gi++) {                        /* rl_ladder() */
        int G = STEPS[gi], mn;
        if (G > g_cap) break;
        for (k = 0; k < G; k++) counts[k] = 0;
        any = 0;
        for (i = 0; i < n; i++) {
            int c = 0, j;
            for (j = 0; j < 3; j++) { int bit = i * 3 + j; c = (c << 1) | ((b[bit >> 3] >> (7 - (bit & 7))) & 1); }
            if (c > 0) { counts[i % G]++; any = 1; }
        }
        if (!any) return 1;
        mn = counts[0];
        for (k = 1; k < G; k++) if (counts[k] < mn) mn = counts[k];
        if (mn >= MIN_PER_GROUP) best = G;
    }
    return best;
}

int hsm_groups_for(const hsm *m, int mtype, const unsigned char *bat_raw, int len)
{
    if (m->c.robust_only) return 1;
    if (mtype == 4 || mtype == 6 || mtype == 7 || mtype == 8 || mtype == 9 || mtype == HSM_MSG_IDENT) return 1;   /* HS_RL_ALWAYS_ROBUST */
    if (bat_raw && len > 0) return hsm_fast_groups(m, bat_raw, len);
    return hsm_bootstrap_groups(m);
}

static long pay_syms(int len, int G) { long nb = 16 + 8L * (len + HSM_ECC); return (nb + G - 1) / G; }
static long with_resync(long ns) { return ns + (ns > 0 ? (ns - 1) / RESYNC : 0); }

long hsm_tx_len(hsm *m, int len, int G)
{
    if (!m || len < 1 || len > HSM_MAX_MSG || G < 1) return -1;
    return (HSM_N_LEAD + N_PRE + with_resync(pay_syms(len, G))) * (long)m->SYM + 2L * m->T;
}

static void put_sym(hsm *m, double *out, long at)
{
    int n = ofdm_sym_make(m->sym, m->ore, m->oim, 1, m->tsym), k;
    for (k = 0; k < n; k++) out[at + k] += m->tsym[k];
}

long hsm_tx_build(hsm *m, const unsigned char *p, int len, int G, double *out, long cap)
{
    long nt = hsm_tx_len(m, len, G), nb, ns, s, at = 0, i;
    int k;
    if (nt < 0 || nt > cap || !out || G > m->n_occ) return -1;
    if (ofdm_rl_set_groups(m->rl, G) != 0) return -1;
    nb = ofdm_rl_frame_bits(m->rl, p, len, m->bits, m->bits_cap);
    if (nb <= 0) return -1;
    ns = nb / G;
    ofdm_prbs(m->pn, (int)nb, SEED_PN);
    for (i = 0; i < nt; i++) out[i] = 0.0;
    for (k = 0; k < m->n_occ; k++) { m->ore[k] = m->kre[k]; m->oim[k] = m->kim[k]; }
    for (i = 0; i < HSM_N_LEAD; i++, at += m->SYM) put_sym(m, out, at);
    for (i = 0; i < N_PRE; i++, at += m->SYM) {
        for (k = 0; k < m->n_occ; k++) { m->ore[k] = Q[i] * m->kre[k]; m->oim[k] = Q[i] * m->kim[k]; }
        put_sym(m, out, at);
    }
    for (s = 0; s < ns; s++) {
        if (s > 0 && s % RESYNC == 0) {
            for (k = 0; k < m->n_occ; k++) { m->ore[k] = m->kre[k]; m->oim[k] = m->kim[k]; }
            put_sym(m, out, at); at += m->SYM;
        }
        for (k = 0; k < m->n_occ; k++) {
            long j = s * G + k % G;                             /* _rl_groups: interleaved, stride G */
            double sg = (1.0 - 2.0 * m->bits[j]) * (m->pn[j] ? -1.0 : 1.0);
            m->ore[k] = sg * m->kre[k]; m->oim[k] = sg * m->kim[k];
        }
        put_sym(m, out, at); at += m->SYM;
    }
    return nt;
}

/* RobustLink._fine_locks: the FINE_ROWS strongest grid rows of h0..h1-1 more than one step apart, strongest and
   then earliest first, each fine-searched over arange(max(0, row-step), row+step, 4), first maximum; a lock equal to
   an earlier one is dropped.  The locks come back in row order, the order they are walked. */
static int fine_locks(hsm *m, const double *cap, long n, long h0, long h1, long sst, long *lk, double *lc)
{
    long rows[FINE_ROWS], i, s;
    int nr = 0, nl = 0, k, j;
    while (nr < FINE_ROWS) {
        long bi = -1;
        for (i = h0; i < h1; i++) {
            for (k = 0; k < nr; k++) { long d = (i - rows[k]) * sst; if (d < 0) d = -d; if (d <= m->step) break; }
            if (k < nr) continue;
            if (bi < 0 || m->metric[i] > m->metric[bi]) bi = i;
        }
        if (bi < 0) break;
        rows[nr++] = bi;
    }
    for (k = 0; k < nr; k++) {
        long c = rows[k] * sst, b0 = c - m->step < 0 ? 0 : c - m->step, fb = c;
        double bm = -1.0, fc;
        for (s = b0; s < c + m->step; s += m->fstride) {
            fc = ofdm_rl_q_coherence(m->rl, cap, (int)n, (int)s, m->topk);
            if (fc > bm) { bm = fc; fb = s; }
        }
        for (j = 0; j < nl; j++) if (lk[j] == fb) break;
        if (j == nl) { lk[nl] = fb; lc[nl] = bm; nl++; }
    }
    return nl;
}

int hsm_rx(hsm *m, const double *cap, long n, int fast_ok, unsigned char *out, int out_cap, hsm_rx_info *inf)
{
    return hsm_rx_at(m, cap, n, -1, fast_ok, out, out_cap, inf);
}

int hsm_rx_at(hsm *m, const double *cap, long n, long org, int fast_ok, unsigned char *out, int out_cap, hsm_rx_info *inf)
{
    ofdm_acq_info ai;
    long span, nc, h0, h1, i, best, nxt, c0 = 0, lk[FINE_ROWS];
    double lc[FINE_ROWS];
    int *hits = 0, nh = 0, pos = 0, tried = 0, gi, ng, rc, mt, bl, nl, li;
    unsigned pf;
    const unsigned char *body;
    double bm;
    ofdm_rl_stats st;
    if (inf) memset(inf, 0, sizeof *inf);
    if (!m || !cap || !out) return 0;
    if (n > m->max_cap) { cap += n - m->max_cap; if (org >= 0) org += n - m->max_cap; n = m->max_cap; }
    if (m->D > 1) {
        const double *y;
        long k0, ny = hsd_run(&m->dec, cap, n, org, &y, &k0);
        rc = hsm_rx_at(m->rx, y, ny, org >= 0 ? k0 : -1L, fast_ok, out, out_cap, inf);
        if (rc > 0 && inf) inf->start = (k0 + inf->start) * m->D - (org >= 0 ? org : 0);
        return rc;
    }
    span = (long)(N_PRE - 1) * m->SYM + m->CP + m->N;
    if (n < span + m->SYM) { m->m_nc = 0; return 0; }
    /* the candidates of an earlier scan on the same grid keep their values: only the new ones are computed */
    if (org >= 0 && m->m_nc > 0 && org >= m->m_org && (org - m->m_org) % m->step == 0) {
        long sh = (org - m->m_org) / m->step;
        if (sh < m->m_nc) {
            c0 = m->m_nc - sh;
            if (sh > 0) memmove(m->metric, m->metric + sh, sizeof(double) * (size_t)c0);
        }
    }
    m->m_nc = 0;
    if (ofdm_acq_run_from(m->acq, cap, (int)n, m->metric, (int)m->mcap, &ai, (int)c0) != 0 || ai.n_cand <= 0) return 0;
    if (org >= 0) { m->m_org = org; m->m_nc = ai.n_cand > c0 ? ai.n_cand : c0; }
    nc = ai.n_cand;
    hits = (int *)malloc(sizeof(int) * (size_t)nc);
    if (!hits) return 0;
    for (i = 0; i < nc; i++) if (m->metric[i] >= GATE) hits[nh++] = (int)i;
    ng = fast_ok ? MAX_STEP + 1 : 1;
    while (tried < CLUSTERS && pos < nh) {
        long w = (2L * m->SYM) / ai.start_step;
        h0 = hits[pos];
        h1 = h0 + (w > 1 ? w : 1);
        if (h1 > nc) h1 = nc;
        nl = fine_locks(m, cap, n, h0, h1, ai.start_step, lk, lc);
        for (li = 0; li < nl; li++) {
            best = lk[li]; bm = lc[li];
            for (gi = 0; gi < ng; gi++) {
                int G = STEPS[gi];
                if (G > m->n_occ || ofdm_rl_set_groups(m->rl, G) != 0) continue;
                rc = ofdm_rl_walk(m->rl, cap, (int)n, (int)best, out, out_cap, &st);
                if (rc < 0) continue;
                /* RobustLink.decode returns the payload; try_decode_msg then unpacks (a bad unpack ends the rate) */
                free(hits);
                if (hsm_unpack(out, rc, &mt, &pf, &body, &bl) != 0) return 0;
                if (inf) {
                    inf->mtype = mt; inf->proof = pf; inf->len = rc; inf->groups = G; inf->n_sym = st.n_sym;
                    inf->cluster = tried; inf->start = best; inf->coherence = bm; inf->evm_pct = st.evm_pct;
                }
                return rc;
            }
        }
        tried++;
        nxt = (long)hits[pos] * ai.start_step + 2L * m->SYM;
        while (pos < nh && (long)hits[pos] * ai.start_step < nxt) pos++;
    }
    free(hits);
    return 0;
}

long hsm_lead_len(const hsm *m) { return m ? (long)HSM_N_LEAD * m->SYM + m->T : 0; }
long hsm_acq_step(const hsm *m) { return m ? m->step : 1; }
long hsm_find_len(const hsm *m) { return m ? (long)(N_PRE + 1) * m->SYM + m->N + 2L * hsd_edge(&m->dec) : 0; }

int hsm_find(hsm *m, const double *cap, long n, long *starts, int max)
{
    ofdm_acq_info ai;
    long i, best, nxt, w, h1, off = 0;
    int ns = 0;
    if (!m || !cap || !starts || max <= 0) return 0;
    if (n > m->max_cap) { off = n - m->max_cap; cap += off; n = m->max_cap; }
    if (n < hsm_find_len(m)) return 0;
    m->m_nc = 0;
    if (m->D > 1) {
        const double *y;
        long k0, ny = hsd_run(&m->dec, cap, n, -1L, &y, &k0);
        ns = hsm_find(m->rx, y, ny, starts, max);
        for (i = 0; i < ns; i++) starts[i] = off + (k0 + starts[i]) * m->D;
        return ns;
    }
    if (ofdm_acq_run(m->acq, cap, (int)n, m->metric, (int)m->mcap, &ai) != 0 || ai.n_cand <= 0) return 0;
    w = (2L * m->SYM) / ai.start_step;
    if (w < 1) w = 1;
    for (i = 0; i < ai.n_cand && ns < max; ) {
        if (m->metric[i] < GATE) { i++; continue; }
        h1 = i + w < ai.n_cand ? i + w : ai.n_cand;
        for (best = i, nxt = i + 1; nxt < h1; nxt++) if (m->metric[nxt] > m->metric[best]) best = nxt;
        starts[ns++] = off + best * ai.start_step;
        nxt = i * ai.start_step + 2L * m->SYM;
        while (i < ai.n_cand && i * ai.start_step < nxt) i++;
    }
    return ns;
}

void hsm_gf_reset(hsm_gf *g) { memset(g, 0, sizeof *g); g->scanned = -1; g->on_air_until = -1; }

void hsm_gf_scan(hsm *m, hsm_gf *g, const float *ring, long keep, long n, double *lin, long lin_cap)
{
    long fl = hsm_find_len(m), w0, i, s0, st[HSM_GF_MAX];
    int ns, k, j;
    if (!m || fl <= 0) return;
    if (g->scanned >= 0 && n - g->scanned < m->c.fs / 10) return;
    w0 = g->scanned < 0 ? 0 : g->scanned - fl;
    if (w0 < n - keep) w0 = n - keep;
    if (w0 < n - lin_cap) w0 = n - lin_cap;
    if (w0 < 0) w0 = 0;
    for (j = k = 0; k < g->n; k++)                      /* starts older than the ring are gone */
        if (g->st[k] >= n - keep) { g->st[j] = g->st[k]; g->tries[j++] = g->tries[k]; }
    g->n = j;
    g->scanned = n;
    if (n - w0 <= fl) return;
    for (i = w0; i < n; i++) lin[i - w0] = ring[i % keep];
    ns = hsm_find(m, lin, n - w0, st, HSM_GF_MAX);
    for (k = 0; k < ns; k++) {
        s0 = w0 + st[k];
        if (s0 + fl > n) continue;                      /* not all heard yet: the next search sees it whole */
        for (j = 0; j < g->n; j++) if (labs(g->st[j] - s0) < fl / 2) break;
        if (j < g->n) continue;                         /* found again */
        if (s0 < g->on_air_until) continue;             /* inside a message already decoded */
        if (g->n == HSM_GF_MAX) {
            memmove(g->st, g->st + 1, sizeof(long) * (HSM_GF_MAX - 1));
            memmove(g->tries, g->tries + 1, sizeof(int) * (HSM_GF_MAX - 1));
            g->n--;
        }
        for (j = g->n; j > 0 && g->st[j - 1] > s0; j--) { g->st[j] = g->st[j - 1]; g->tries[j] = g->tries[j - 1]; }
        g->st[j] = s0; g->tries[j] = 0; g->n++;
    }
}

int hsm_gf_due(hsm *m, hsm_gf *g, long n, long short_air, long max_air, long *a, long *b, int *k, int *last)
{
    long lead = hsm_lead_len(m), tail = m->c.fs * 3 / 10, e;
    int i;
    for (i = 0; i < g->n; i++) {
        if (g->tries[i] >= 2) continue;
        *a = g->st[i] - lead - m->c.fs / 5;
        e = g->st[i] - lead + (g->tries[i] == 0 && short_air < max_air ? short_air : max_air);
        if (n < e + tail) return 0;                     /* starts are in time order: the later ones wait too */
        *last = g->tries[i] == 1 || short_air >= max_air;
        g->tries[i] = *last ? 2 : 1;
        *b = e + tail;
        *k = i;
        return 1;
    }
    return 0;
}

void hsm_gf_retire(hsm_gf *g, int k, long e)
{
    int j;
    for (j = 0; j < g->n; j++) if (j == k || (g->st[j] >= g->st[k] && g->st[j] < e)) g->tries[j] = 2;
    if (e > g->on_air_until) g->on_air_until = e;
}

int hsm_gf_busy(const hsm_gf *g, long n)
{
    int j;
    if (g->on_air_until > n) return 1;
    for (j = 0; j < g->n; j++) if (g->tries[j] < 2) return 1;
    return 0;
}

double hsm_rms_peak_ratio(const double *a, long n)
{
    double pk = 0.0, ss = 0.0;
    long i;
    for (i = 0; i < n; i++) { double v = fabs(a[i]); if (v > pk) pk = v; ss += a[i] * a[i]; }
    if (n <= 0) return 0.0;
    return sqrt(ss / n) / (pk > 1e-9 ? pk : 1e-9);
}

double hsm_scale_tx(double *a, long n, double amplitude, double probe_ratio, int is_probe, int *clamped)
{
    double pk = 0.0, ss = 0.0, rms, scale;
    long i;
    if (clamped) *clamped = 0;
    for (i = 0; i < n; i++) { double v = fabs(a[i]); if (v > pk) pk = v; ss += a[i] * a[i]; }
    if (pk <= 0.0 || n <= 0) return 0.0;
    rms = sqrt(ss / n);
    if (is_probe) scale = amplitude / pk;
    else {
        scale = amplitude * probe_ratio / (rms > 1e-12 ? rms : 1e-12);
        if (pk * scale > 0.9) { scale = 0.9 / pk; if (clamped) *clamped = 1; }
    }
    for (i = 0; i < n; i++) a[i] *= scale;
    return scale;
}
