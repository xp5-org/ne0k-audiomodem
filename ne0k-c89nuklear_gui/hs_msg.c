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

#define SEED_PRE 0x51C7u        /* _SEED_RL_PRE */
#define SEED_PN  0x2E8Bu        /* _SEED_RL_PN  */
#define N_PRE    8
#define RESYNC   24
#define GATE     0.60           /* _RL_GATE      */
#define CLUSTERS 3              /* _RL_CLUSTERS  */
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
    int N, CP, SYM, T, n_occ, step, topk, step_cap;
    double *kre, *kim, *ore, *oim, *tsym, *metric;
    unsigned char *bits, *pn;
    long bits_cap, max_cap, mcap;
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
    if (msg[0] < 1 || msg[0] > 13 || hsm_crc16(msg + 5, len - 5) != bc) return -1;      /* _MSG_NAMES */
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

hsm *hsm_new(const hsm_cfg *c, long max_capture, char *err, int errlen)
{
    hsm *m;
    size_t need;
    int rc, maxg = STEPS[MAX_STEP];
    char e[200];
    e[0] = 0;
    m = (hsm *)calloc(1, sizeof *m);
    if (!m) { if (err && errlen > 0) { strncpy(err, "out of memory", (size_t)errlen - 1); err[errlen - 1] = 0; } return 0; }
    m->c = *c;
    if (ofdm_cfg_build(&m->oc, HSM_MSG_NFFT, c->cp_ratio, c->f_lo, c->f_hi, c->pilot_spacing, c->fs,
                       16, 256, 2, 2.0, 20.0, 32) != 0) {
        sprintf(e, "message geometry does not build (cp %g, %g-%g Hz)", c->cp_ratio, c->f_lo, c->f_hi);
        goto fail;
    }
    m->N = m->oc.n_fft; m->CP = m->oc.cp_len; m->SYM = m->oc.symbol_samples; m->T = m->oc.taper_samples;
    m->n_occ = m->oc.n_occupied;
    { int a = m->SYM, b = m->CP / 4 > 8 ? m->CP / 4 : 8; while (b) { int t = a % b; a = b; b = t; } m->step = a; }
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

void hsm_free(hsm *m)
{
    if (!m) return;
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

int hsm_rx(hsm *m, const double *cap, long n, int fast_ok, unsigned char *out, int out_cap, hsm_rx_info *inf)
{
    ofdm_acq_info ai;
    long span, nc, h0, h1, i, best, s, nxt;
    int *hits = 0, nh = 0, pos = 0, tried = 0, gi, ng, rc, mt, bl;
    unsigned pf;
    const unsigned char *body;
    double bm, fc;
    ofdm_rl_stats st;
    if (inf) memset(inf, 0, sizeof *inf);
    if (!m || !cap || !out) return 0;
    if (n > m->max_cap) { cap += n - m->max_cap; n = m->max_cap; }
    span = (long)(N_PRE - 1) * m->SYM + m->CP + m->N;
    if (n < span + m->SYM) return 0;
    if (ofdm_acq_run(m->acq, cap, (int)n, m->metric, (int)m->mcap, &ai) != 0 || ai.n_cand <= 0) return 0;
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
        best = h0;
        for (i = h0 + 1; i < h1; i++) if (m->metric[i] > m->metric[best]) best = i;
        best *= ai.start_step;
        /* fine search: arange(max(0, best-step), best+step, 4), first maximum */
        bm = -1.0;
        {
            long b0 = best - m->step < 0 ? 0 : best - m->step, fb = b0;
            for (s = b0; s < best + m->step; s += 4) {
                fc = ofdm_rl_q_coherence(m->rl, cap, (int)n, (int)s, m->topk);
                if (fc > bm) { bm = fc; fb = s; }
            }
            best = fb;
        }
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
        tried++;
        nxt = (long)hits[pos] * ai.start_step + 2L * m->SYM;
        while (pos < nh && (long)hits[pos] * ai.start_step < nxt) pos++;
    }
    free(hits);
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
