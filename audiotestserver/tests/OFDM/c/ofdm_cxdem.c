/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

#include "ofdm_cxdem.h"
#include "ofdm_fft.h"
#include "ofdm_frame.h"
#include "rs255.h"
#include "ofdm_cxfec.h"
#include <math.h>

#define CX_PI 3.14159265358979323846
/* As ofdm_mod.c / ofdm_cxmod.c: the pilot (1+1j)/sqrt(2). */
#define CX_PILOT_RE 0.70710678118654752
#define CX_PILOT_IM 0.70710678118654752
/* As ofdm_dem.c: a dead carrier passes unequalised; +eps under the EVM ratio. */
#define CXDEM_H_EPS   1e-9
#define CXDEM_REF_EPS 1e-20
/* Erasure decoding (GMD).  Cell score r = squared decision distance over
 * (d_min/2)^2 of its constellation: 0 on the point, 1 on the boundary.  A
 * carrier whose mean |H|^2 is CXDEM_DEAD_DB below the loaded carriers' mean is
 * dead (a notch, a blocked slot) and every cell on it scores CXDEM_DEAD_SCORE.
 * A byte scores its worst bit's cell (or that cell's carrier mean, if worse).
 * Only bytes above CXDEM_ERA_FLOOR are erasure candidates; a GMD decode with E
 * erasures and e errors is accepted only when 2e + E <= ecc - CXDEM_ERA_SLACK,
 * so SLACK parity bytes stay unused as a check (a miscorrection then needs a
 * random word to land within the reduced radius: ~255^-SLACK). */
#define CXDEM_DEAD_RATIO 0.01
#define CXDEM_DEAD_SCORE 4.0f
#define CXDEM_ERA_FLOOR  0.25f
#define CXDEM_ERA_SLACK  4
/* Tracking (ofdm_cxdem_set_tracking, all off by default so the oracles hold):
 * pilots whose weighted phase coherence is under CXDEM_PILOT_COH are not
 * trusted and the previous symbol's a, b are used instead; the decision-
 * directed pass refines a, b from cells under CXDEM_DD_R; the channel update
 * moves H toward Y / decision by CXDEM_TRACK_MU on cells under CXDEM_TRACK_R. */
#define CXDEM_PILOT_COH  0.6
#define CXDEM_DD_R       0.5
#define CXDEM_TRACK_R    0.3
#define CXDEM_TRACK_MU   0.15

struct ofdm_cxdem {
    ofdm_cxcfg x;
    int        N, CP, SS, O, nd, np, w0;
    int        bps, ds, n_syncs, body, depth, k, wire_len, msg_len;
    ofdm_cfft  fft;
    rs255     *rs;
    ofdm_cpx  *X;        /* N: one window's spectrum                        */
    ofdm_cpx  *H;        /* O: live channel estimate                        */
    double    *ref;      /* O: known CE/SYNC values (real BPSK)             */
    int       *fidx;     /* O: natural-order FFT index of occupied i        */
    int       *sbin;     /* O: signed bin of occupied i                     */
    unsigned char *pmask;/* O                                               */
    int       *pilots;   /* np: occupied indices of the pilots              */
    int       *bpb;      /* nd                                              */
    unsigned char *bits; /* ds * bps                                        */
    unsigned char *wire; /* wire_len                                        */
    unsigned char *blk;  /* k + ecc                                         */
    unsigned char *msg;  /* msg_len                                         */
    /* erasure decoding */
    int        nld, era_on, erased;
    double     dmin2[11]; /* by bit width: squared min distance of the table */
    int       *ld;       /* nld: data index of each loaded carrier, in order */
    float     *cscore;   /* ds * nld: cell score, data symbol major          */
    double    *cmean;    /* nld: mean cell score per loaded carrier          */
    double    *chpow;    /* nld: mean |H|^2 per loaded carrier               */
    float     *bscore;   /* wire_len                                         */
    int       *cand;     /* k + ecc: erasure candidates, worst first         */
    unsigned char *blk2; /* k + ecc                                          */
    /* tracking */
    int        track;    /* OFDM_CXDEM_TRACK_* flags                         */
    double     a_prev, b_prev, coh;
    ofdm_real *eqr, *eqi, *hp; /* nld: equalised point, |He|^2 per loaded col */
    int       *dec;      /* nld: decided point index                         */
    int       *colof;    /* bps: bit offset in a symbol -> loaded col        */
    int       *didx;     /* nd: data carrier -> occupied index               */
    int        n_pilot_fallback;
    /* inner FEC */
    int        fec;
    long       ncod, pstep;
    float     *llr;      /* ds * bps, frame order                            */
    float     *llrc;     /* ncod, coded order                                */
    unsigned char *ibits;/* wire_len * 8                                     */
    void      *fw;       size_t fwlen;
    /* decoder-aided re-estimation (ofdm_cxdem_set_iterate; FEC frames only) */
    int        it_passes, it_win, it_used;
    ofdm_cpx  *Ys;       /* body * O: every window's Y / sqrt(N), CE first   */
    ofdm_cpx  *Xs;       /* body * O: known / re-encoded cell, 0 = unknown   */
    unsigned char *fbits;/* ds * bps: re-encoded frame bits                 */
    unsigned char *icod; /* ncod                                             */
    unsigned short inv[11][1024]; /* by width: bit value -> table point    */
    /* receive diversity, ofdm_cxdem_set_diversity; its own caller memory */
    int        div, dpick, off1;      /* OFDM_CXDEM_DIV_*; chain the selection took; chain 2's start - chain 1's */
    int        use0, use1;            /* chains the fold takes                                             */
    const double *rx1;                /* chain 2 of the frame being demodulated, 0 = one chain              */
    long       n1;
    ofdm_cpx  *X1;                    /* N: chain 2's window spectrum                                      */
    ofdm_cpx  *Hc0, *Hc1, *Ce0, *Ce1; /* O each: each chain's channel estimate and its CE's               */
    ofdm_cpx  *S0, *S1;               /* O each: each chain's first SYNC                                    */
    double     v0, v1, g, dsnr0, dsnr1; /* each chain's noise in H units, the fold's scale, per-chain SNR dB */
    long       ndiv;                  /* frames combined                                                   */
    int        dlast;                 /* the last frame was combined                                       */
    /* transmit diversity, ntx 2: per RX chain r the channel of TX chain 1 and 2, the last SYNC, the pair's A */
    int        ntx;
    ofdm_cpx  *Ha[2], *Hb[2], *Pv[2], *Q[2], *Yb[2];  /* O each; Q the pair's A, Yb its B, derotated        */
    ofdm_cpx  *Sa, *Sb, *Zt;          /* O each: the pair's decided points, 0 where not reliable; scratch  */
    double     p1db, p2db;            /* the last frame's mean power of each TX chain, dB, RX chains summed */
    int        slast;                 /* the last frame was Alamouti decoded                               */
};

static size_t al8(size_t v) { return (v + 7u) & ~(size_t)7u; }

static int width_ok(int b)
{
    return b == 0 || b == 1 || b == 2 || b == 3 || b == 4 || b == 6 || b == 8 || b == 10;
}

/* 256 / 1024-QAM: the square grid's nearest point per axis, as ofdm_dem.c decides it: I slowest, Q fastest.  The
 * same decision as a scan except on an exact midpoint, where this rounds up. */
static int sq_slice(const double *pr, const double *pim, int bv, double er, double ei)
{
    int side = 1 << (bv / 2), ii, qq;
    double str = pr[side] - pr[0], sti = pim[1] - pim[0];
    ii = (int)floor((er - pr[0]) / str + 0.5);
    qq = (int)floor((ei - pim[0]) / sti + 0.5);
    if (ii < 0) ii = 0; else if (ii >= side) ii = side - 1;
    if (qq < 0) qq = 0; else if (qq >= side) qq = side - 1;
    return ii * side + qq;
}

/* Same plan as ofdm_cxmod: the frame arithmetic only reads counts. */
static int cxdem_plan(const ofdm_cfg *c, const int *bpb, int fec, int ntx, int *bps, int *depth,
                      int *k, int *wire, int *ds, int *body)
{
    int i;
    if (!c || !bpb || c->n_occupied < 1 || c->pilot_spacing < 1) return -1;
    *bps = 0;
    for (i = 0; i < c->n_data_carriers; i++) {
        if (!width_ok(bpb[i])) return -1;
        *bps += bpb[i];
    }
    if (*bps < 1) return -1;
    if (ofdm_interleave_geometry(c, *bps, depth, k, wire) != 0) return -1;
    if (!ofdm_cxfec_valid(fec)) return -1;
    if (fec != OFDM_CXFEC_NONE) {
        long nc = ofdm_cxfec_coded_bits(fec, (long)*wire * 8);
        if (nc < 1) return -1;
        *ds = (int)((nc + *bps - 1) / *bps);
    } else
        *ds = ofdm_data_syms_per_pkt(c, *bps);
    if (*ds < 1) return -1;
    if (ntx != 1 && ntx != 2) return -1;
    if (ntx == 2) {                    /* as ofdm_cxmod: pairs of data symbols, SYNCs required */
        if (c->sync_period < 1) return -1;
        *ds += *ds & 1;
    }
    *body = 1 + *ds + ofdm_n_syncs(c, *ds);
    return 0;
}

static int n_pilots_of(const ofdm_cfg *c)
{
    return (c->n_occupied + c->pilot_spacing - 1) / c->pilot_spacing;
}

/* Term-for-term the carving in ofdm_cxdem_init.  Edit the two together. */
size_t ofdm_cxdem_workspace(const ofdm_cxcfg *x, const int *bits_per_bin)
{
    return ofdm_cxdem_workspace_fec(x, bits_per_bin, OFDM_CXFEC_NONE);
}

size_t ofdm_cxdem_workspace_fec(const ofdm_cxcfg *x, const int *bits_per_bin, int fec)
{
    return ofdm_cxdem_workspace_tx(x, bits_per_bin, fec, 1);
}

size_t ofdm_cxdem_workspace_tx(const ofdm_cxcfg *x, const int *bits_per_bin, int fec, int ntx)
{
    const ofdm_cfg *c;
    size_t fftw, rsw, O;
    int    bps, depth, k, wire, ds, body, np;

    if (!x) return 0;
    c = &x->c;
    if (cxdem_plan(c, bits_per_bin, fec, ntx, &bps, &depth, &k, &wire, &ds, &body) != 0)
        return 0;
    fftw = ofdm_cfft_workspace(c->n_fft);
    rsw  = rs255_workspace(c->ecc_bytes);
    if (fftw == 0 || rsw == 0) return 0;
    O  = (size_t)c->n_occupied;
    np = n_pilots_of(c);

    return al8(sizeof(struct ofdm_cxdem))
         + al8(fftw)
         + al8(rsw)
         + al8((size_t)c->n_fft * sizeof(ofdm_cpx))             /* X      */
         + al8(O * sizeof(ofdm_cpx))                            /* H      */
         + al8(O * sizeof(double))                              /* ref    */
         + al8(O * sizeof(int))                                 /* fidx   */
         + al8(O * sizeof(int))                                 /* sbin   */
         + al8(O)                                               /* pmask  */
         + al8((size_t)np * sizeof(int))                        /* pilots */
         + al8((size_t)c->n_data_carriers * sizeof(int))        /* bpb    */
         + al8((size_t)ds * bps)                                /* bits   */
         + al8((size_t)wire)                                    /* wire   */
         + al8((size_t)(k + c->ecc_bytes))                      /* blk    */
         + al8((size_t)(c->seq_bytes + c->chunk_bytes))         /* msg    */
         + al8((size_t)c->n_data_carriers * sizeof(int))        /* ld     */
         + al8((size_t)ds * c->n_data_carriers * sizeof(float)) /* cscore */
         + al8((size_t)c->n_data_carriers * sizeof(double))     /* cmean  */
         + al8((size_t)c->n_data_carriers * sizeof(double))     /* chpow  */
         + al8((size_t)wire * sizeof(float))                    /* bscore */
         + al8((size_t)(k + c->ecc_bytes) * sizeof(int))        /* cand   */
         + al8((size_t)(k + c->ecc_bytes))                      /* blk2   */
         + 3 * al8((size_t)c->n_data_carriers * sizeof(ofdm_real)) /* eqr eqi hp */
         + al8((size_t)c->n_data_carriers * sizeof(int))        /* dec    */
         + al8((size_t)bps * sizeof(int))                       /* colof  */
         + al8((size_t)c->n_data_carriers * sizeof(int))        /* didx   */
         + (fec ? al8((size_t)ds * bps * sizeof(float))         /* llr    */
                + al8((size_t)ofdm_cxfec_coded_bits(fec, (long)wire * 8) * sizeof(float))
                + al8((size_t)wire * 8)                         /* ibits  */
                + al8(ofdm_cxfec_workspace((long)wire * 8))
                + 2 * al8((size_t)body * O * sizeof(ofdm_cpx))  /* Ys Xs  */
                + al8((size_t)ds * bps)                         /* fbits  */
                + al8((size_t)ofdm_cxfec_coded_bits(fec, (long)wire * 8)) /* icod */
                : 0)
         + (ntx == 2 ? 13 * al8(O * sizeof(ofdm_cpx)) : 0);   /* Ha Hb Pv Q Yb per RX chain, Sa Sb Zt */
}

int ofdm_cxdem_init(ofdm_cxdem **dp, void *mem, size_t memlen,
                    const ofdm_cxcfg *x, const int *bits_per_bin)
{
    return ofdm_cxdem_init_fec(dp, mem, memlen, x, bits_per_bin, OFDM_CXFEC_NONE);
}

int ofdm_cxdem_init_fec(ofdm_cxdem **dp, void *mem, size_t memlen,
                        const ofdm_cxcfg *x, const int *bits_per_bin, int fec)
{
    return ofdm_cxdem_init_tx(dp, mem, memlen, x, bits_per_bin, fec, 1);
}

int ofdm_cxdem_init_tx(ofdm_cxdem **dp, void *mem, size_t memlen,
                       const ofdm_cxcfg *x, const int *bits_per_bin, int fec, int ntx)
{
    struct ofdm_cxdem *d;
    const ofdm_cfg *c;
    unsigned char *p = (unsigned char *)mem;
    size_t need, fftw, rsw;
    int    i, j, sum = 0, bps, depth, k, wire, ds, body, O, b;

    if (!dp || !mem || !x || !bits_per_bin) return -1;
    c = &x->c;
    for (i = 0; i < c->n_data_carriers; i++) {
        if (!width_ok(bits_per_bin[i])) return -4;
        sum += bits_per_bin[i];
    }
    if (sum < 1) return -5;
    if (cxdem_plan(c, bits_per_bin, fec, ntx, &bps, &depth, &k, &wire, &ds, &body) != 0)
        return -1;
    need = ofdm_cxdem_workspace_tx(x, bits_per_bin, fec, ntx);
    if (need == 0) return -1;
    if (memlen < need) return -2;
    fftw = ofdm_cfft_workspace(c->n_fft);
    rsw  = rs255_workspace(c->ecc_bytes);
    O    = c->n_occupied;

    d = (struct ofdm_cxdem *)p; p += al8(sizeof(struct ofdm_cxdem));
    d->x  = *x;
    d->N  = c->n_fft;  d->CP = c->cp_len;  d->SS = c->symbol_samples;
    /* FFT window offset in the symbol: the middle of the ISI-free stretch.
     * Symbol s is [CP+T | body | T] overlap-added at s*SS, so the previous
     * symbol's fall ends at 2T and the next symbol's rise starts at SS: a
     * window start in [2T, CP] sees one clean cyclic period, and 2T is what
     * the taper costs out of the prefix.  The real path's cp_len is that
     * range's RIGHT edge; with the taper at its cp_len/2 clamp the range is
     * that single point and any echo is ISI. */
    d->w0 = 2 * c->taper_samples <= c->cp_len
          ? c->taper_samples + c->cp_len / 2 : c->cp_len;
    d->O  = O;         d->nd = c->n_data_carriers;  d->np = n_pilots_of(c);
    d->bps = bps; d->ds = ds; d->n_syncs = ofdm_n_syncs(c, ds); d->body = body;
    d->depth = depth; d->k = k; d->wire_len = wire;
    d->msg_len = c->seq_bytes + c->chunk_bytes;

    if (ofdm_cfft_init(&d->fft, d->N, p, fftw) != 0) return -3;
    p += al8(fftw);
    if (rs255_init(&d->rs, p, rsw, c->ecc_bytes) != 0) return -6;
    p += al8(rsw);
    d->X      = (ofdm_cpx *)p; p += al8((size_t)d->N * sizeof(ofdm_cpx));
    d->H      = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
    d->ref    = (double *)p;   p += al8((size_t)O * sizeof(double));
    d->fidx   = (int *)p;      p += al8((size_t)O * sizeof(int));
    d->sbin   = (int *)p;      p += al8((size_t)O * sizeof(int));
    d->pmask  = p;             p += al8((size_t)O);
    d->pilots = (int *)p;      p += al8((size_t)d->np * sizeof(int));
    d->bpb    = (int *)p;      p += al8((size_t)d->nd * sizeof(int));
    d->bits   = p;             p += al8((size_t)ds * bps);
    d->wire   = p;             p += al8((size_t)wire);
    d->blk    = p;             p += al8((size_t)(k + c->ecc_bytes));
    d->msg    = p;             p += al8((size_t)d->msg_len);
    d->ld     = (int *)p;      p += al8((size_t)d->nd * sizeof(int));
    d->cscore = (float *)p;    p += al8((size_t)ds * d->nd * sizeof(float));
    d->cmean  = (double *)p;   p += al8((size_t)d->nd * sizeof(double));
    d->chpow  = (double *)p;   p += al8((size_t)d->nd * sizeof(double));
    d->bscore = (float *)p;    p += al8((size_t)wire * sizeof(float));
    d->cand   = (int *)p;      p += al8((size_t)(k + c->ecc_bytes) * sizeof(int));
    d->blk2   = p;             p += al8((size_t)(k + c->ecc_bytes));
    d->eqr    = (ofdm_real *)p; p += al8((size_t)d->nd * sizeof(ofdm_real));
    d->eqi    = (ofdm_real *)p; p += al8((size_t)d->nd * sizeof(ofdm_real));
    d->hp     = (ofdm_real *)p; p += al8((size_t)d->nd * sizeof(ofdm_real));
    d->dec    = (int *)p;      p += al8((size_t)d->nd * sizeof(int));
    d->colof  = (int *)p;      p += al8((size_t)bps * sizeof(int));
    d->didx   = (int *)p;      p += al8((size_t)d->nd * sizeof(int));
    d->n_pilot_fallback = 0;
    d->fec = fec; d->ncod = 0; d->pstep = 1;
    d->llr = d->llrc = 0; d->ibits = 0; d->fw = 0; d->fwlen = 0;
    if (fec) {
        d->ncod  = ofdm_cxfec_coded_bits(fec, (long)wire * 8);
        d->pstep = ofdm_cxfec_perm_step(d->ncod, bps);
        d->llr   = (float *)p;  p += al8((size_t)ds * bps * sizeof(float));
        d->llrc  = (float *)p;  p += al8((size_t)d->ncod * sizeof(float));
        d->ibits = p;           p += al8((size_t)wire * 8);
        d->fw    = p;           d->fwlen = ofdm_cxfec_workspace((long)wire * 8);
        p += al8(d->fwlen);
        d->Ys    = (ofdm_cpx *)p; p += al8((size_t)body * O * sizeof(ofdm_cpx));
        d->Xs    = (ofdm_cpx *)p; p += al8((size_t)body * O * sizeof(ofdm_cpx));
        d->fbits = p;           p += al8((size_t)ds * bps);
        d->icod  = p;           p += al8((size_t)d->ncod);
    } else {
        d->Ys = d->Xs = 0; d->fbits = d->icod = 0;
    }
    d->ntx = ntx; d->p1db = d->p2db = -99.0; d->slast = 0;
    d->Sa = d->Sb = d->Zt = 0;
    if (ntx == 2) {
        d->Sa = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Sb = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Zt = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
    }
    for (i = 0; i < 2; i++) {
        d->Ha[i] = d->Hb[i] = d->Pv[i] = d->Q[i] = d->Yb[i] = 0;
        if (ntx != 2) continue;
        d->Ha[i] = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Hb[i] = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Pv[i] = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Q[i]  = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
        d->Yb[i] = (ofdm_cpx *)p; p += al8((size_t)O * sizeof(ofdm_cpx));
    }
    d->it_passes = 0; d->it_win = 2; d->it_used = 0;
    for (b = 0; b <= 10; b++) {
        const double *pr, *pim;
        const unsigned char *bt;
        int np_, u, q, v;
        for (u = 0; u < 1024; u++) d->inv[b][u] = 0;
        if (!width_ok(b) || b == 0 || ofdm_mod_table(b, &pr, &pim, &bt, &np_) != 0) continue;
        for (u = 0; u < np_ && u < 1024; u++) {
            for (v = 0, q = 0; q < b; q++) v = (v << 1) | bt[u * b + q];
            d->inv[b][v] = (unsigned short)u;
        }
    }
    d->track = 0; d->a_prev = d->b_prev = 0.0; d->coh = 1.0;
    d->era_on = 1;
    d->erased = 0;

    /* CE and SYNC: ofdm_cxmod's known BPSK. */
    ofdm_known_bpsk(d->ref, O, OFDM_SEED_CE, OFDM_REF_SYM_BOOST / sqrt(2.0));
    for (i = 0, j = 0; i < O; i++) {
        b = ofdm_cx_bin(&d->x, i);
        d->sbin[i] = b;
        d->fidx[i] = b < 0 ? b + d->N : b;
        d->pmask[i] = (unsigned char)(i % c->pilot_spacing == 0);
        if (d->pmask[i]) d->pilots[j++] = i;
    }
    for (i = 0; i < d->nd; i++) d->bpb[i] = bits_per_bin[i];
    for (i = 0; i < d->nd; i++)
        if (d->bpb[i] && ofdm_mod_table(d->bpb[i], 0, 0, 0, 0) != 0) return -4;
    for (d->nld = 0, i = 0; i < d->nd; i++)
        if (d->bpb[i]) d->ld[d->nld++] = i;
    for (j = 0, i = 0; i < d->nld; i++)
        for (b = 0; b < d->bpb[d->ld[i]]; b++) d->colof[j++] = i;
    for (j = 0, i = 0; i < O; i++)
        if (!d->pmask[i]) d->didx[j++] = i;
    for (b = 0; b <= 10; b++) {
        const double *pr, *pim;
        const unsigned char *bt;
        int np_, u, v;
        double m = 0.0;
        d->dmin2[b] = 1.0;
        if (!width_ok(b) || b == 0 || ofdm_mod_table(b, &pr, &pim, &bt, &np_) != 0) continue;
        if (b >= 8) {                            /* square grid: neighbours on one axis are the closest pair */
            double dr = pr[1 << (b / 2)] - pr[0];
            d->dmin2[b] = dr * dr;
            continue;
        }
        for (u = 0; u < np_; u++)
            for (v = u + 1; v < np_; v++) {
                double dr = pr[u] - pr[v], dq = pim[u] - pim[v], e = dr * dr + dq * dq;
                if (m == 0.0 || e < m) m = e;
            }
        if (m > 0.0) d->dmin2[b] = m;
    }

    *dp = d;
    return 0;
}

int  ofdm_cxdem_data_syms(const ofdm_cxdem *d)     { return d ? d->ds : 0; }
int  ofdm_cxdem_body_syms(const ofdm_cxdem *d)     { return d ? d->body : 0; }
int  ofdm_cxdem_payload_bytes(const ofdm_cxdem *d) { return d ? d->wire_len : 0; }
long ofdm_cxdem_frame_samples(const ofdm_cxdem *d)
{
    return d ? (long)d->SS * d->body + d->w0 + d->N : 0;
}
const unsigned char *ofdm_cxdem_wire(const ofdm_cxdem *d) { return d ? d->wire : 0; }

/* numpy's complex divide (Smith), as ofdm_dem.c. */
static void cdiv(ofdm_real ar, ofdm_real ai, ofdm_real br, ofdm_real bi,
                 ofdm_real *qr, ofdm_real *qi)
{
    ofdm_real r, den;
    if (fabs((double)br) >= fabs((double)bi)) {
        r = bi / br; den = br + bi * r;
        *qr = (ar + ai * r) / den;
        *qi = (ai - ar * r) / den;
    } else {
        r = br / bi; den = br * r + bi;
        *qr = (ar * r + ai) / den;
        *qi = (ai * r - ar) / den;
    }
}

/* Window [pos + w0, + N) derotated by cfo (phase 0 at frame_start), FFT'd
 * into d->X.  fmod keeps the phase argument small, as ofdm_cx_derotate. */
static void win_fft_to(ofdm_cxdem *d, ofdm_cpx *X, const double *rx, long pos, long frame_start, double cfo)
{
    int    t;
    long   a = (long)pos + d->w0;
    double w = -2.0 * CX_PI / (double)d->N, ph, cs, sn, re, im;
    for (t = 0; t < d->N; t++) {
        ph = w * fmod(cfo * (double)(a + t - frame_start), (double)d->N);
        cs = cos(ph);
        sn = sin(ph);
        re = rx[2 * (a + t)];
        im = rx[2 * (a + t) + 1];
        X[t].re = (ofdm_real)(re * cs - im * sn);
        X[t].im = (ofdm_real)(re * sn + im * cs);
    }
    ofdm_cfft_fwd(&d->fft, X);
}

static int div_on(const ofdm_cxdem *d) { return d->div != OFDM_CXDEM_DIV_OFF && d->rx1 != 0; }

/* Chain 1's window into d->X and, with a second chain, chain 2's into d->X1, read at the same place of its own frame:
 * the chains share the sample clock and the LO, so one CFO and one phase reference serve both. */
static void win_fft(ofdm_cxdem *d, const double *rx, int pos, int frame_start, double cfo)
{
    win_fft_to(d, d->X, rx, pos, frame_start, cfo);
    if (div_on(d)) win_fft_to(d, d->X1, d->rx1, (long)pos + d->off1, (long)frame_start + d->off1, cfo);
}

/* Per chain H = (X / sqrt(N)) / ref of a CE or SYNC window. */
static void div_h(const ofdm_cxdem *d, ofdm_cpx *H, const ofdm_cpx *X, ofdm_real sc)
{
    int i;
    for (i = 0; i < d->O; i++) {
        H[i].re = X[d->fidx[i]].re * sc / (ofdm_real)d->ref[i];
        H[i].im = X[d->fidx[i]].im * sc / (ofdm_real)d->ref[i];
    }
}

/* The two chains as one, per occupied carrier: z = g (conj(H0) y0 / v0 + conj(H1) y1 / v1) / sqrt(S),
 * S = |H0|^2 / v0 + |H1|^2 / v1, g = sqrt(the smaller v).  z sees the channel g sqrt(S), real, and noise of
 * variance g^2 on every carrier, so the one-chain equaliser, pilots, LLRs and erasures run on it unchanged and
 * |H|^2 / noise is the sum of the chains' ratios: maximum ratio combining.  Selection keeps the chain the
 * whole band hears better: its weight alone.  MRC leaves out a chain under DIV_DROP of the other's SNR or under
 * DIV_FLOOR, a dead or unplugged antenna, whose channel estimate is noise and would only add it.  A carrier both
 * chains lose keeps chain 1's value. */
#define DIV_DROP  0.1
#define DIV_FLOOR 0.25
static void div_fold1(const ofdm_cxdem *d, int i, ofdm_real ar, ofdm_real ai, ofdm_real br, ofdm_real bi,
                      ofdm_real *zr, ofdm_real *zi)
{
    double h0r = d->Hc0[i].re, h0i = d->Hc0[i].im, h1r = d->Hc1[i].re, h1i = d->Hc1[i].im;
    double w0 = d->use0 ? 1.0 / d->v0 : 0.0, w1 = d->use1 ? 1.0 / d->v1 : 0.0;
    double S = (h0r * h0r + h0i * h0i) * w0 + (h1r * h1r + h1i * h1i) * w1, k;
    if (S < 1e-30) { *zr = ar; *zi = ai; return; }
    k = d->g / sqrt(S);
    *zr = (ofdm_real)(k * (w0 * (h0r * ar + h0i * ai) + w1 * (h1r * br + h1i * bi)));
    *zi = (ofdm_real)(k * (w0 * (h0r * ai - h0i * ar) + w1 * (h1r * bi - h1i * br)));
}

static void div_fold(ofdm_cxdem *d)
{
    int i;
    for (i = 0; i < d->O; i++) {
        int k = d->fidx[i];
        ofdm_real zr, zi;
        div_fold1(d, i, d->X[k].re, d->X[k].im, d->X1[k].re, d->X1[k].im, &zr, &zi);
        d->X[k].re = zr; d->X[k].im = zi;
    }
}

static double div_pow(const ofdm_cpx *H, int O)
{
    double a = 0.0;
    int i;
    for (i = 0; i < O; i++) a += (double)H[i].re * H[i].re + (double)H[i].im * H[i].im;
    return O > 0 ? a / O : 0.0;
}

/* Noise of each chain from its CE against the first SYNC, the same sequence: var(CE - SYNC) / 2 in H units; then
 * each chain's H is their mean, the selection's pick and the fold's scale follow.  ce_only: no SYNC to compare,
 * equal noise assumed. */
static void div_weights(ofdm_cxdem *d, const ofdm_cpx *Hs0, const ofdm_cpx *Hs1)
{
    int i;
    double p0, p1;
    if (Hs0) {
        double a0 = 0.0, a1 = 0.0;
        for (i = 0; i < d->O; i++) {
            double r0 = d->Ce0[i].re - Hs0[i].re, i0 = d->Ce0[i].im - Hs0[i].im;
            double r1 = d->Ce1[i].re - Hs1[i].re, i1 = d->Ce1[i].im - Hs1[i].im;
            a0 += r0 * r0 + i0 * i0; a1 += r1 * r1 + i1 * i1;
            d->Hc0[i].re = (ofdm_real)0.5 * (d->Ce0[i].re + Hs0[i].re); d->Hc0[i].im = (ofdm_real)0.5 * (d->Ce0[i].im + Hs0[i].im);
            d->Hc1[i].re = (ofdm_real)0.5 * (d->Ce1[i].re + Hs1[i].re); d->Hc1[i].im = (ofdm_real)0.5 * (d->Ce1[i].im + Hs1[i].im);
        }
        d->v0 = a0 / (2.0 * d->O); d->v1 = a1 / (2.0 * d->O);
    } else {
        for (i = 0; i < d->O; i++) { d->Hc0[i] = d->Ce0[i]; d->Hc1[i] = d->Ce1[i]; }
        d->v0 = d->v1 = 0.0;
    }
    p0 = div_pow(d->Hc0, d->O); p1 = div_pow(d->Hc1, d->O);
    d->use0 = d->use1 = 1;
    if (d->v0 <= 0.0 || d->v1 <= 0.0) {             /* no SYNC: equal noise, both chains */
        d->v0 = d->v1 = 1e-3 * (p0 + p1 + 1e-30);
        d->dsnr0 = d->dsnr1 = -99.0;
        d->dpick = p1 > p0;
    } else {
        /* the mean of two estimates carries v / 2 of noise: take it out of the power before the ratio */
        double q0 = (p0 - 0.5 * d->v0) / d->v0, q1 = (p1 - 0.5 * d->v1) / d->v1;
        if (q0 < 1e-6) q0 = 1e-6;
        if (q1 < 1e-6) q1 = 1e-6;
        d->dsnr0 = 10.0 * log10(q0); d->dsnr1 = 10.0 * log10(q1);
        d->dpick = q1 > q0;
        if (q1 < DIV_FLOOR || q1 < DIV_DROP * q0) d->use1 = 0;
        if (q0 < DIV_FLOOR || q0 < DIV_DROP * q1) d->use0 = 0;
        if (!d->use0 && !d->use1) { d->use0 = !d->dpick; d->use1 = d->dpick; }
    }
    if (d->v0 < 1e-9 * (p0 + 1e-30)) d->v0 = 1e-9 * (p0 + 1e-30);
    if (d->v1 < 1e-9 * (p1 + 1e-30)) d->v1 = 1e-9 * (p1 + 1e-30);
    if (d->div == OFDM_CXDEM_DIV_SELECT) { d->use0 = !d->dpick; d->use1 = d->dpick; }
    d->g = sqrt(d->use0 && d->use1 ? (d->v0 < d->v1 ? d->v0 : d->v1) : d->use1 ? d->v1 : d->v0);
}

/* The CE and the first SYNC folded with the final weights: H from their mean, both stored for the re-estimation. */
static void it_store(ofdm_cxdem *d, int t, int known_all, ofdm_real sc);
static void div_first_sync(ofdm_cxdem *d, int s, int store, ofdm_real sc)
{
    int i;
    div_h(d, d->S0, d->X, sc);
    div_h(d, d->S1, d->X1, sc);
    div_weights(d, d->S0, d->S1);
    for (i = 0; i < d->O; i++) {              /* folded CE into Ce0, folded SYNC into S0 */
        ofdm_real cr, ci, yr, yi;
        div_fold1(d, i, d->Ce0[i].re, d->Ce0[i].im, d->Ce1[i].re, d->Ce1[i].im, &cr, &ci);
        div_fold1(d, i, d->S0[i].re, d->S0[i].im, d->S1[i].re, d->S1[i].im, &yr, &yi);
        d->Ce0[i].re = cr; d->Ce0[i].im = ci; d->S0[i].re = yr; d->S0[i].im = yi;
        d->H[i].re = (ofdm_real)0.5 * (cr + yr); d->H[i].im = (ofdm_real)0.5 * (ci + yi);
    }
    if (!store) return;
    for (i = 0; i < d->O; i++) {
        d->X[d->fidx[i]].re = d->Ce0[i].re * (ofdm_real)d->ref[i] / sc;
        d->X[d->fidx[i]].im = d->Ce0[i].im * (ofdm_real)d->ref[i] / sc;
    }
    it_store(d, 0, 1, sc);
    for (i = 0; i < d->O; i++) {
        d->X[d->fidx[i]].re = d->S0[i].re * (ofdm_real)d->ref[i] / sc;
        d->X[d->fidx[i]].im = d->S0[i].im * (ofdm_real)d->ref[i] / sc;
    }
    it_store(d, 1 + s, 1, sc);
}

/* H = (X / sqrt(N)) / ref, or the mean with the H already there (blend). */
static void estimate_h(ofdm_cxdem *d, int blend)
{
    int i;
    ofdm_real sc = (ofdm_real)(1.0 / sqrt((double)d->N));
    for (i = 0; i < d->O; i++) {
        ofdm_cpx  Y = d->X[d->fidx[i]];
        ofdm_real nr = Y.re * sc / (ofdm_real)d->ref[i];
        ofdm_real ni = Y.im * sc / (ofdm_real)d->ref[i];
        if (blend) {
            d->H[i].re = (ofdm_real)0.5 * (d->H[i].re + nr);
            d->H[i].im = (ofdm_real)0.5 * (d->H[i].im + ni);
        } else {
            d->H[i].re = nr;
            d->H[i].im = ni;
        }
    }
}

/* r = (X/sqrt(N)) / (H * pilot) and weight |H|^2 for occupied index i.
 * 0 if the carrier is dead. */
static int pilot_resid(ofdm_cxdem *d, int i, double *rr, double *ri, double *w)
{
    ofdm_cpx  Hk = d->H[i], Y = d->X[d->fidx[i]];
    ofdm_real sc = (ofdm_real)(1.0 / sqrt((double)d->N));
    ofdm_real dr, di, qr, qi;
    *w = (double)Hk.re * (double)Hk.re + (double)Hk.im * (double)Hk.im;
    if (*w < CXDEM_H_EPS * CXDEM_H_EPS) return 0;
    dr = Hk.re * (ofdm_real)CX_PILOT_RE - Hk.im * (ofdm_real)CX_PILOT_IM;
    di = Hk.re * (ofdm_real)CX_PILOT_IM + Hk.im * (ofdm_real)CX_PILOT_RE;
    cdiv(Y.re * sc, Y.im * sc, dr, di, &qr, &qi);
    *rr = (double)qr;
    *ri = (double)qi;
    return 1;
}

/* Pilot phase a + b * signed_bin; see the header (step 3) and ofdm_dem.c's
 * estimate_cpe_ramp, of which this is the signed-bin form. */
static void cpe_ramp(ofdm_cxdem *d, double *a_out, double *b_out)
{
    int    j, prev = 0, have = 0, gap = 0;
    double rr, ri, w, prr = 0.0, pri = 0.0, pw = 0.0;
    double accr = 0.0, acci = 0.0, ss = 0.0, cs = 0.0, b = 0.0, e, c, s;

    *a_out = 0.0; *b_out = 0.0;
    for (j = 0; j < d->np; j++) {                    /* smallest usable gap */
        int bin = d->sbin[d->pilots[j]];
        if (!pilot_resid(d, d->pilots[j], &rr, &ri, &w)) continue;
        if (have && (gap == 0 || bin - prev < gap)) gap = bin - prev;
        prev = bin; have = 1;
    }
    if (gap > 0) {                                   /* slope at that gap  */
        have = 0;
        for (j = 0; j < d->np; j++) {
            int bin = d->sbin[d->pilots[j]];
            if (!pilot_resid(d, d->pilots[j], &rr, &ri, &w)) continue;
            if (have && bin - prev == gap) {
                double t = w * pw;
                accr += t * (rr * prr + ri * pri);
                acci += t * (ri * prr - rr * pri);
            }
            prev = bin; prr = rr; pri = ri; pw = w; have = 1;
        }
        if (accr != 0.0 || acci != 0.0) b = atan2(acci, accr) / (double)gap;
    }
    for (j = 0; j < d->np; j++) {                    /* intercept          */
        int bin = d->sbin[d->pilots[j]];
        if (!pilot_resid(d, d->pilots[j], &rr, &ri, &w)) continue;
        c = cos(b * (double)bin);
        s = -sin(b * (double)bin);
        e = atan2(ri * c + rr * s, rr * c - ri * s);
        ss += w * sin(e);
        cs += w * cos(e);
    }
    if (ss != 0.0 || cs != 0.0) *a_out = atan2(ss, cs);
    *b_out = b;
    {   /* weighted phase coherence of the pilots after a + b*bin (1 = all agree) */
        double tw = 0.0;
        for (j = 0; j < d->np; j++)
            if (pilot_resid(d, d->pilots[j], &rr, &ri, &w)) tw += w;
        d->coh = tw > 0.0 ? sqrt(ss * ss + cs * cs) / tw : 0.0;
    }
}

/* Per wire byte reliability (higher = worse) from the cell scores of the
 * frame just demodulated; see CXDEM_* at the top. */
static void byte_scores(ofdm_cxdem *d, int data_cnt)
{
    int    s, col, t, bit = 0, nb = d->wire_len * 8;
    double avg = 0.0;
    for (col = 0; col < d->nld; col++) {
        d->cmean[col] /= (double)data_cnt;
        d->chpow[col] /= (double)data_cnt;
        avg += d->chpow[col];
    }
    if (d->nld > 0) avg /= (double)d->nld;
    for (t = 0; t < d->wire_len; t++) d->bscore[t] = 0.0f;
    if (d->fec) {                 /* info bit j -> the cell of its first coded bit */
        long j, nw = (long)d->wire_len * 8, pci = 0, ppos = 0;
        for (j = 0; j < nw; j++) {
            long ci = ofdm_cxfec_coded_index(d->fec, j), pos;
            int  sy, cl;
            float v;
            if (ci < 0 || ci >= d->ncod) continue;
            /* pos = ci * pstep mod ncod, stepped from the last one: ci rises by a few from one bit to the next and no
               product can overflow */
            if (ci >= pci && ci - pci < 8) {
                pos = ppos;
                for (; pci < ci; pci++) { pos += d->pstep; while (pos >= d->ncod) pos -= d->ncod; }
            } else pos = (long)((ci * (double)d->pstep) - (double)d->ncod * floor((ci * (double)d->pstep) / (double)d->ncod));
            pci = ci; ppos = pos;
            sy = (int)(pos / d->bps);
            cl = d->colof[pos % d->bps];
            if (sy >= data_cnt) continue;
            v = d->cscore[(size_t)sy * d->nld + cl];
            if ((float)d->cmean[cl] > v) v = (float)d->cmean[cl];
            if (d->chpow[cl] < CXDEM_DEAD_RATIO * avg) v = CXDEM_DEAD_SCORE;
            if (v > d->bscore[j >> 3]) d->bscore[j >> 3] = v;
        }
        return;
    }
    for (s = 0; s < data_cnt; s++)
        for (col = 0; col < d->nld; col++) {
            int   bv = d->bpb[d->ld[col]];
            float v  = d->cscore[(size_t)s * d->nld + col];
            if ((float)d->cmean[col] > v) v = (float)d->cmean[col];
            if (d->chpow[col] < CXDEM_DEAD_RATIO * avg) v = CXDEM_DEAD_SCORE;
            for (t = 0; t < bv; t++, bit++)
                if (bit < nb && v > d->bscore[bit >> 3]) d->bscore[bit >> 3] = v;
        }
}

/* De-interleave + RS like ofdm_frame_decode_il, but a codeword that fails the
 * errors-only decode is retried with erasures: the E least reliable bytes
 * (above the floor), E = 1, 2, ... while 2e + E <= ecc - SLACK can hold.
 * Returns msg_len on success, -3 if a codeword stays uncorrectable. */
static int cx_decode(ofdm_cxdem *d, int *errata)
{
    const int ecc = d->x.c.ecc_bytes, L = d->k + ecc, depth = d->depth;
    int i, j, got, err, total = 0, written = 0, failed = 0;

    for (i = 0; i < depth; i++) {
        for (j = 0; j < L; j++) d->blk[j] = d->wire[j * depth + i];
        err = 0;
        got = rs255_decode(d->rs, d->blk, L, d->blk, L, &err);
        if (got < 0 && d->era_on) {
            int nc = 0, E, a, b;
            for (j = 0; j < L; j++) {                /* candidates, worst first */
                float v = d->bscore[j * depth + i];
                if (v <= CXDEM_ERA_FLOOR) continue;
                for (a = nc; a > 0 && d->bscore[d->cand[a - 1] * depth + i] < v; a--)
                    d->cand[a] = d->cand[a - 1];
                d->cand[a] = j;
                nc++;
            }
            for (E = 1; E <= nc && E <= ecc - CXDEM_ERA_SLACK; E++) {
                int er = 0;
                for (j = 0; j < L; j++) d->blk2[j] = d->wire[j * depth + i];
                b = rs255_decode_era(d->rs, d->blk2, L, d->cand, E, d->blk, L, &er);
                if (b < 0) continue;
                if (2 * (er - E) + E > ecc - CXDEM_ERA_SLACK) continue;
                got = b; err = er; d->erased += E;
                break;
            }
        }
        if (got < 0) {
            if (!d->it_passes) return -3;
            failed = 1;                              /* keep going: the codewords */
            continue;                                /* that decode are references */
        }
        if (d->it_passes && d->fec && err > 0
            && rs255_encode(d->rs, d->blk, d->k, d->blk2, L) == L)
            for (j = 0; j < L; j++) d->wire[j * depth + i] = d->blk2[j];
        total += err;
        for (j = 0; j < got; j++) {
            int at = i * d->k + j;
            if (at < d->msg_len) {
                d->msg[at] = d->blk[j];
                if (at + 1 > written) written = at + 1;
            }
        }
    }
    *errata = total;
    if (failed) return -3;
    return written < d->msg_len ? written : d->msg_len;
}

/* Equalise and hard-decide every loaded carrier of the symbol in d->X with
 * phase a + b*bin: d->eqr/eqi (equalised), d->hp (|He|^2), d->dec (point). */
static void decide_sym(ofdm_cxdem *d, double a, double b, ofdm_real sc)
{
    int col;
    for (col = 0; col < d->nld; col++) {
        const double *pr, *pim;
        const unsigned char *bt;
        int i = d->didx[d->ld[col]], bv = d->bpb[d->ld[col]], np_, kk, best = 0;
        double ph, bestd = 0.0, dr, dq, e2;
        ofdm_cpx Y, He;
        ofdm_real cr, ci, eqr, eqi;
        ofdm_mod_table(bv, &pr, &pim, &bt, &np_);
        ph = a + b * (double)d->sbin[i];
        cr = (ofdm_real)cos(ph);
        ci = (ofdm_real)sin(ph);
        Y  = d->X[d->fidx[i]];
        He.re = d->H[i].re * cr - d->H[i].im * ci;
        He.im = d->H[i].re * ci + d->H[i].im * cr;
        d->hp[col] = (ofdm_real)((double)He.re * He.re + (double)He.im * He.im);
        if ((double)d->hp[col] > CXDEM_H_EPS * CXDEM_H_EPS)
            cdiv(Y.re * sc, Y.im * sc, He.re, He.im, &eqr, &eqi);
        else { eqr = Y.re * sc; eqi = Y.im * sc; }
        if (bv >= 8) best = sq_slice(pr, pim, bv, (double)eqr, (double)eqi);
        else for (kk = 0; kk < np_; kk++) {          /* ascending, strict < */
            dr = (double)eqr - pr[kk];
            dq = (double)eqi - pim[kk];
            e2 = dr * dr + dq * dq;
            if (kk == 0 || e2 < bestd) { bestd = e2; best = kk; }
        }
        d->eqr[col] = eqr; d->eqi[col] = eqi; d->dec[col] = best;
    }
}

/* Residual phase of the decided cells as da + db*bin (|He|^2 |pt|^2 weighted
 * least squares on cells under CXDEM_DD_R).  0 if too few cells. */
static int dd_phase(ofdm_cxdem *d, double *da, double *db)
{
    int col, n = 0;
    double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, ssn = 0, scs = 0;
    for (col = 0; col < d->nld; col++) {
        const double *pr, *pim;
        int i = d->didx[d->ld[col]], bv = d->bpb[d->ld[col]], np_, k = d->dec[col];
        double dr, dq, r, w, e, x, pr2, er, ei;
        ofdm_mod_table(bv, &pr, &pim, 0, &np_);
        dr = (double)d->eqr[col] - pr[k];
        dq = (double)d->eqi[col] - pim[k];
        r = (dr * dr + dq * dq) / (0.25 * d->dmin2[bv]);
        if (r > CXDEM_DD_R) continue;
        pr2 = pr[k] * pr[k] + pim[k] * pim[k];
        if (pr2 <= 0.0) continue;
        /* angle(eq * conj(pt)) */
        er = (double)d->eqr[col] * pr[k] + (double)d->eqi[col] * pim[k];
        ei = (double)d->eqi[col] * pr[k] - (double)d->eqr[col] * pim[k];
        e = atan2(ei, er);
        w = (double)d->hp[col] * pr2;
        x = (double)d->sbin[i];
        sw += w; sx += w * x; sy += w * e; sxx += w * x * x; sxy += w * x * e;
        ssn += w * sin(e); scs += w * cos(e);
        n++;
    }
    if (n < 8 || sw <= 0.0) return 0;
    {
        double den = sw * sxx - sx * sx;
        *db = fabs(den) > 1e-12 ? (sw * sxy - sx * sy) / den : 0.0;
        *da = (sy - *db * sx) / sw;
    }
    if (fabs(*da) < 1e-4 && fabs(*db) < 1e-6) return 0;
    return 1;
}

/* Move H toward Y / (decision e^{j(a+b bin)}) on reliable data cells and on
 * the pilots (known), so a fade between SYNCs is followed. */
static void track_h(ofdm_cxdem *d, double a, double b, ofdm_real sc)
{
    int col, j;
    const double mu = CXDEM_TRACK_MU;
    for (col = 0; col < d->nld; col++) {
        const double *pr, *pim;
        int i = d->didx[d->ld[col]], bv = d->bpb[d->ld[col]], np_, k = d->dec[col];
        double dr, dq, r, ph, xr, xi, den, yr, yi, hr, hi;
        ofdm_cpx Y = d->X[d->fidx[i]];
        ofdm_mod_table(bv, &pr, &pim, 0, &np_);
        dr = (double)d->eqr[col] - pr[k];
        dq = (double)d->eqi[col] - pim[k];
        r = (dr * dr + dq * dq) / (0.25 * d->dmin2[bv]);
        if (r > CXDEM_TRACK_R || d->hp[col] <= (ofdm_real)0) continue;
        ph = a + b * (double)d->sbin[i];
        xr = pr[k] * cos(ph) - pim[k] * sin(ph);     /* decision with the phase */
        xi = pr[k] * sin(ph) + pim[k] * cos(ph);
        den = xr * xr + xi * xi;
        if (den <= 0.0) continue;
        yr = (double)Y.re * sc; yi = (double)Y.im * sc;
        hr = (yr * xr + yi * xi) / den;
        hi = (yi * xr - yr * xi) / den;
        d->H[i].re = (ofdm_real)((1.0 - mu) * d->H[i].re + mu * hr);
        d->H[i].im = (ofdm_real)((1.0 - mu) * d->H[i].im + mu * hi);
    }
    for (j = 0; j < d->np; j++) {
        int i = d->pilots[j];
        double ph = a + b * (double)d->sbin[i], xr, xi, yr, yi, hr, hi, hw;
        ofdm_cpx Y = d->X[d->fidx[i]];
        hw = (double)d->H[i].re * d->H[i].re + (double)d->H[i].im * d->H[i].im;
        if (hw < CXDEM_H_EPS * CXDEM_H_EPS) continue;
        xr = CX_PILOT_RE * cos(ph) - CX_PILOT_IM * sin(ph);
        xi = CX_PILOT_RE * sin(ph) + CX_PILOT_IM * cos(ph);
        yr = (double)Y.re * sc; yi = (double)Y.im * sc;
        hr = yr * xr + yi * xi;                      /* |pilot| = 1 */
        hi = yi * xr - yr * xi;
        d->H[i].re = (ofdm_real)((1.0 - mu) * d->H[i].re + mu * hr);
        d->H[i].im = (ofdm_real)((1.0 - mu) * d->H[i].im + mu * hi);
    }
}

void ofdm_cxdem_set_tracking(ofdm_cxdem *d, int flags) { if (d) d->track = flags; }
int  ofdm_cxdem_pilot_fallbacks(const ofdm_cxdem *d) { return d ? d->n_pilot_fallback : 0; }

int ofdm_cxdem_set_window(ofdm_cxdem *d, int w0)
{
    const ofdm_cfg *c;
    if (!d) return -1;
    c = &d->x.c;
    if (w0 < 0)
        d->w0 = 2 * c->taper_samples <= c->cp_len ? c->taper_samples + c->cp_len / 2 : c->cp_len;
    else if (w0 > c->cp_len)
        return -1;
    else
        d->w0 = w0;
    return d->w0;
}

void ofdm_cxdem_set_erasures(ofdm_cxdem *d, int on) { if (d) d->era_on = on ? 1 : 0; }

int ofdm_cxdem_carrier_quality(const ofdm_cxdem *d, double *score, double *hrel)
{
    int i, col;
    double avg = 0.0;
    if (!d || !score || !hrel) return -1;
    for (col = 0; col < d->nld; col++) avg += d->chpow[col];
    if (d->nld > 0) avg /= (double)d->nld;
    for (i = 0; i < d->nd; i++) { score[i] = -1.0; hrel[i] = -1.0; }
    for (col = 0; col < d->nld; col++) {
        score[d->ld[col]] = d->cmean[col];
        hrel[d->ld[col]]  = avg > 0.0 ? d->chpow[col] / avg : 0.0;
    }
    return d->nld;
}

/* For the symbol decided in d->eqr/eqi/hp/dec: LLRs (inner code), hard bits,
 * cell scores, EVM terms.  *nbits advances past the symbol's bits. */
/* A table whose points are the full grid of its distinct I and Q levels, each bit set by one axis alone, splits the
 * max-log search: the nearest point with a bit at b is the nearest I level with it plus the nearest Q level, and as
 * rounded addition is monotonic in each term that sum is the same double the search over every point finds.  Found
 * once a table; 8-PSK and any other table keep the search over every point. */
#define SEP_LV 32
typedef struct {
    int    tried, ok, nx, ny;
    double xs[SEP_LV], ys[SEP_LV];
    signed char axis[10];                            /* 0: the bit follows I, 1: Q */
    unsigned char bx[10][SEP_LV];                    /* the bit at each level of its axis */
} sep_tab;
static sep_tab SEP[11];

static int lv_find(const double *v, int n, double x) { int i; for (i = 0; i < n; i++) if (v[i] == x) return i; return -1; }

static const sep_tab *sep_get(int bv)
{
    sep_tab *t;
    const double *pr, *pim;
    const unsigned char *bt;
    int np_, k, q, ix, iy;
    unsigned char seen[SEP_LV][SEP_LV];
    if (bv < 1 || bv > 10) return 0;
    t = &SEP[bv];
    if (t->tried) return t->ok ? t : 0;
    t->tried = 1;
    if (ofdm_mod_table(bv, &pr, &pim, &bt, &np_) != 0) return 0;
    for (k = 0; k < np_; k++) {
        if (lv_find(t->xs, t->nx, pr[k]) < 0) { if (t->nx == SEP_LV) return 0; t->xs[t->nx++] = pr[k]; }
        if (lv_find(t->ys, t->ny, pim[k]) < 0) { if (t->ny == SEP_LV) return 0; t->ys[t->ny++] = pim[k]; }
    }
    if (t->nx * t->ny != np_) return 0;
    for (ix = 0; ix < SEP_LV; ix++) for (iy = 0; iy < SEP_LV; iy++) seen[ix][iy] = 0;
    for (q = 0; q < bv; q++) t->axis[q] = -1;
    for (q = 0; q < bv; q++) {
        int okx = 1, oky = 1;
        signed char vx[SEP_LV], vy[SEP_LV];
        for (k = 0; k < SEP_LV; k++) vx[k] = vy[k] = -1;
        for (k = 0; k < np_; k++) {
            int b = bt[k * bv + q];
            ix = lv_find(t->xs, t->nx, pr[k]); iy = lv_find(t->ys, t->ny, pim[k]);
            seen[ix][iy] = 1;
            if (vx[ix] < 0) vx[ix] = (signed char)b; else if (vx[ix] != b) okx = 0;
            if (vy[iy] < 0) vy[iy] = (signed char)b; else if (vy[iy] != b) oky = 0;
        }
        if (okx) { t->axis[q] = 0; for (ix = 0; ix < t->nx; ix++) t->bx[q][ix] = (unsigned char)vx[ix]; }
        else if (oky) { t->axis[q] = 1; for (iy = 0; iy < t->ny; iy++) t->bx[q][iy] = (unsigned char)vy[iy]; }
        else return 0;
    }
    for (ix = 0; ix < t->nx; ix++) for (iy = 0; iy < t->ny; iy++) if (!seen[ix][iy]) return 0;
    t->ok = 1;
    return t;
}

static int emit_cells(ofdm_cxdem *d, int data_cnt, int *nbits, double *err, double *ref)
{
    int col, cnt = 0;
    for (col = 0; col < d->nld; col++) {
        const double *pr, *pim;
        const unsigned char *bt;
        int bv = d->bpb[d->ld[col]], np_, kk, best = d->dec[col];
        double dr, dq, bestd, r2;
        const sep_tab *sp;
        ofdm_mod_table(bv, &pr, &pim, &bt, &np_);
        dr = (double)d->eqr[col] - pr[best];
        dq = (double)d->eqi[col] - pim[best];
        bestd = dr * dr + dq * dq;
        if (d->fec && (sp = sep_get(bv)) != 0) {     /* max-log LLRs, |He|^2 weighted, an axis at a time */
            double m0[10], m1[10], dI[SEP_LV], dQ[SEP_LV], aI = 1e30, aQ = 1e30;
            int l;
            for (l = 0; l < sp->nx; l++) { dr = (double)d->eqr[col] - sp->xs[l]; dI[l] = dr * dr; if (dI[l] < aI) aI = dI[l]; }
            for (l = 0; l < sp->ny; l++) { dq = (double)d->eqi[col] - sp->ys[l]; dQ[l] = dq * dq; if (dQ[l] < aQ) aQ = dQ[l]; }
            for (kk = 0; kk < bv; kk++) {
                const double *dv = sp->axis[kk] ? dQ : dI;
                int nl = sp->axis[kk] ? sp->ny : sp->nx;
                double b0 = 1e30, b1 = 1e30;
                for (l = 0; l < nl; l++) {
                    if (sp->bx[kk][l]) { if (dv[l] < b1) b1 = dv[l]; }
                    else if (dv[l] < b0) b0 = dv[l];
                }
                m0[kk] = sp->axis[kk] ? aI + b0 : b0 + aQ;   /* dr * dr + dq * dq, in that order */
                m1[kk] = sp->axis[kk] ? aI + b1 : b1 + aQ;
            }
            for (kk = 0; kk < bv; kk++)
                d->llr[*nbits + kk] = (float)((double)d->hp[col] * (m1[kk] - m0[kk]));
        } else if (d->fec) {                         /* max-log LLRs, |He|^2 weighted */
            double m0[10], m1[10];
            for (kk = 0; kk < bv; kk++) { m0[kk] = 1e30; m1[kk] = 1e30; }
            for (kk = 0; kk < np_; kk++) {
                int q;
                double e2;
                dr = (double)d->eqr[col] - pr[kk];
                dq = (double)d->eqi[col] - pim[kk];
                e2 = dr * dr + dq * dq;
                for (q = 0; q < bv; q++) {
                    if (bt[kk * bv + q]) { if (e2 < m1[q]) m1[q] = e2; }
                    else if (e2 < m0[q]) m0[q] = e2;
                }
            }
            for (kk = 0; kk < bv; kk++)
                d->llr[*nbits + kk] = (float)((double)d->hp[col] * (m1[kk] - m0[kk]));
        }
        for (kk = 0; kk < bv; kk++) d->bits[(*nbits)++] = bt[best * bv + kk];
        r2 = pr[best] * pr[best] + pim[best] * pim[best];
        {
            float rs_ = (float)(bestd / (0.25 * d->dmin2[bv]));
            d->cscore[(size_t)data_cnt * d->nld + col] = rs_;
            d->cmean[col] += rs_;
            d->chpow[col] += d->hp[col];
        }
        *err += bestd;
        *ref += r2;
        cnt++;
    }
    return cnt;
}

/* Inner code: de-interleave the LLRs, Viterbi, descramble (the scrambler sits
 * under the code), pack into d->wire. */
static int fec_to_wire(ofdm_cxdem *d)
{
    long ii, pp = 0, nw = (long)d->wire_len * 8;
    unsigned state;
    int i, t;
    for (ii = 0; ii < d->ncod; ii++) {
        d->llrc[ii] = d->llr[pp];
        pp += d->pstep;
        if (pp >= d->ncod) pp -= d->ncod;
    }
    if (ofdm_cxfec_decode(d->fec, d->llrc, nw, d->ibits, d->fw, d->fwlen) != 0) return -3;
    state = OFDM_SEED_DATA & 0xFFFFu;
    for (ii = 0; ii < nw; ii++) {
        unsigned fb = ((state >> 15) ^ (state >> 14) ^ (state >> 12) ^ (state >> 3)) & 1u;
        d->ibits[ii] ^= (unsigned char)((state >> 15) & 1u);
        state = ((state << 1) | fb) & 0xFFFFu;
    }
    for (i = 0; i < d->wire_len; i++) {
        unsigned char v = 0;
        for (t = 0; t < 8; t++) v = (unsigned char)((v << 1) | d->ibits[i * 8 + t]);
        d->wire[i] = v;
    }
    return 0;
}

static int is_sync(const ofdm_cxdem *d, int s)
{
    return d->x.c.sync_period > 0 && s % (d->x.c.sync_period + 1) == 0;
}

/* The transmitted data cells rebuilt from d->wire exactly as ofdm_cxmod_frame
 * does (scramble, encode, interleave, scrambler continuation past the code,
 * map) into d->Xs.  CE / SYNC / pilot cells were stored by the first pass. */
static void reencode(ofdm_cxdem *d)
{
    long nw = (long)d->wire_len * 8, nb = (long)d->ds * d->bps, ii, pos = 0, bit = 0;
    unsigned state = OFDM_SEED_DATA & 0xFFFFu;
    int s, col;
    for (ii = 0; ii < nw; ii++) {
        unsigned fb = ((state >> 15) ^ (state >> 14) ^ (state >> 12) ^ (state >> 3)) & 1u;
        d->ibits[ii] = (unsigned char)(((d->wire[ii / 8] >> (7 - ii % 8)) & 1u) ^ ((state >> 15) & 1u));
        state = ((state << 1) | fb) & 0xFFFFu;
    }
    ofdm_cxfec_encode(d->fec, d->ibits, nw, d->icod);
    for (ii = 0; ii < d->ncod; ii++) {
        d->fbits[pos] = d->icod[ii];
        pos += d->pstep;
        if (pos >= d->ncod) pos -= d->ncod;
    }
    for (ii = d->ncod; ii < nb; ii++) {
        unsigned fb = ((state >> 15) ^ (state >> 14) ^ (state >> 12) ^ (state >> 3)) & 1u;
        d->fbits[ii] = (unsigned char)((state >> 15) & 1u);
        state = ((state << 1) | fb) & 0xFFFFu;
    }
    for (s = 0; s < d->ds + d->n_syncs; s++) {
        ofdm_cpx *X = d->Xs + (size_t)(1 + s) * d->O;
        if (is_sync(d, s)) continue;
        for (col = 0; col < d->nld; col++) {
            const double *pr, *pim;
            int bv = d->bpb[d->ld[col]], v = 0, q, np_, k;
            for (q = 0; q < bv; q++) v = (v << 1) | d->fbits[bit++];
            k = d->inv[bv][v];
            ofdm_mod_table(bv, &pr, &pim, 0, &np_);
            X[d->didx[d->ld[col]]].re = (ofdm_real)pr[k];
            X[d->didx[d->ld[col]]].im = (ofdm_real)pim[k];
        }
    }
}

/* One decoder-aided pass: per loaded carrier, H at symbol t is the least-
 * squares fit sum Y X* / sum |X|^2 over the carrier's known or re-encoded cells
 * in symbols t-W..t+W, t itself left out (its own, possibly wrong, decision
 * must not vouch for itself); then one common phase per symbol from all its
 * cells against the rebuilt references.  Re-decide, LLRs, Viterbi.  The pass
 * replaces cscore / cmean / chpow, so the GMD retry and carrier_quality see it. */
static int iter_pass(ofdm_cxdem *d, int *data_cnt_out)
{
    const int O = d->O, body = d->body, W = d->it_win;
    int s, col, nbits = 0, data_cnt = 0;
    ofdm_cpx *G = d->X;                             /* nld <= N scratch */
    reencode(d);
    for (col = 0; col < d->nld; col++) { d->cmean[col] = 0.0; d->chpow[col] = 0.0; }
    for (s = 0; s < d->ds + d->n_syncs; s++) {
        const int t = 1 + s;
        const ofdm_cpx *Y = d->Ys + (size_t)t * O, *Xt = d->Xs + (size_t)t * O;
        double cr = 0.0, ci = 0.0, ph, c_, s_, er = 0.0, rf = 0.0;
        int u;
        if (is_sync(d, s)) continue;
        for (col = 0; col < d->nld; col++) {
            int i = d->didx[d->ld[col]];
            double nr = 0.0, ni = 0.0, den = 0.0;
            for (u = t - W; u <= t + W; u++) {
                const ofdm_cpx *yu, *xu;
                if (u < 0 || u >= body || u == t) continue;
                yu = d->Ys + (size_t)u * O + i;
                xu = d->Xs + (size_t)u * O + i;
                nr  += (double)yu->re * xu->re + (double)yu->im * xu->im;
                ni  += (double)yu->im * xu->re - (double)yu->re * xu->im;
                den += (double)xu->re * xu->re + (double)xu->im * xu->im;
            }
            G[col].re = (ofdm_real)(den > 0.0 ? nr / den : 0.0);
            G[col].im = (ofdm_real)(den > 0.0 ? ni / den : 0.0);
            {   /* common phase: Y (G X)* */
                double gr = G[col].re, gi = G[col].im, xr = Xt[i].re, xi = Xt[i].im;
                double pr_ = gr * xr - gi * xi, pi_ = gr * xi + gi * xr;
                cr += (double)Y[i].re * pr_ + (double)Y[i].im * pi_;
                ci += (double)Y[i].im * pr_ - (double)Y[i].re * pi_;
            }
        }
        ph = (cr != 0.0 || ci != 0.0) ? atan2(ci, cr) : 0.0;
        c_ = cos(ph); s_ = sin(ph);
        for (col = 0; col < d->nld; col++) {
            const double *pr, *pim;
            int i = d->didx[d->ld[col]], bv = d->bpb[d->ld[col]], np_, kk, best = 0;
            double bestd = 0.0, dr, dq, e2;
            ofdm_real hr = (ofdm_real)(G[col].re * c_ - G[col].im * s_);
            ofdm_real hi = (ofdm_real)(G[col].re * s_ + G[col].im * c_);
            ofdm_real eqr, eqi;
            d->hp[col] = (ofdm_real)((double)hr * hr + (double)hi * hi);
            if ((double)d->hp[col] > CXDEM_H_EPS * CXDEM_H_EPS)
                cdiv(Y[i].re, Y[i].im, hr, hi, &eqr, &eqi);
            else { eqr = Y[i].re; eqi = Y[i].im; }
            ofdm_mod_table(bv, &pr, &pim, 0, &np_);
            if (bv >= 8) best = sq_slice(pr, pim, bv, (double)eqr, (double)eqi), np_ = 0;
            for (kk = 0; kk < np_; kk++) {
                dr = (double)eqr - pr[kk];
                dq = (double)eqi - pim[kk];
                e2 = dr * dr + dq * dq;
                if (kk == 0 || e2 < bestd) { bestd = e2; best = kk; }
            }
            d->eqr[col] = eqr; d->eqi[col] = eqi; d->dec[col] = best;
        }
        emit_cells(d, data_cnt, &nbits, &er, &rf);
        data_cnt++;
    }
    *data_cnt_out = data_cnt;
    return data_cnt > 0 ? fec_to_wire(d) : -3;
}

void ofdm_cxdem_set_iterate(ofdm_cxdem *d, int passes, int half_win)
{
    if (!d) return;
    d->it_passes = (d->fec && passes > 0) ? (passes > 8 ? 8 : passes) : 0;
    d->it_win = half_win < 1 ? 1 : (half_win > 16 ? 16 : half_win);
}
int ofdm_cxdem_iter_passes(const ofdm_cxdem *d) { return d ? d->it_used : 0; }

/* First pass: keep every window's Y and the cells known before decoding. */
static void it_store(ofdm_cxdem *d, int t, int known_all, ofdm_real sc)
{
    int i;
    ofdm_cpx *Y = d->Ys + (size_t)t * d->O, *X = d->Xs + (size_t)t * d->O;
    for (i = 0; i < d->O; i++) {
        Y[i].re = d->X[d->fidx[i]].re * sc;
        Y[i].im = d->X[d->fidx[i]].im * sc;
        if (known_all) { X[i].re = (ofdm_real)d->ref[i]; X[i].im = 0; }
        else if (d->pmask[i]) { X[i].re = (ofdm_real)CX_PILOT_RE; X[i].im = (ofdm_real)CX_PILOT_IM; }
        else { X[i].re = 0; X[i].im = 0; }
    }
}

/* Transmit diversity, ntx 2: the body after the SC preamble, Alamouti decoded on one RX chain, or two with the
 * second chain in d->X1.  Per RX chain r, Ha is TX chain 1's channel and Hb TX chain 2's, its cyclic delay included.
 * The CE is Ha + Hb; SYNC j is Ha + sj Hb, sj = (-1)^(j+1), so a SYNC Z and the one before it, or the CE, P give
 * Ha = (Z + P) / 2 and Hb = sj (Z - P) / 2.  After each pair Ha, Hb and P are turned by the phase the pair's B measured
 * against them, so a residual CFO between two SYNCs does not mix the two channels.
 * A data symbol's pilots see Ha + Hb, which gives its phase a + b * bin on the RX chain the two TX chains reach the
 * stronger, cpe_ramp's estimate refined by a line through every pilot; every RX chain is derotated by it, since they
 * share the LO.  The first of a pair waits in Q; with the
 * second, per carrier and RX chain, q = Ha A + Hb B and y = -Ha conj(B) + Hb conj(A), so
 *     sum_r w_r (conj(Ha) q + Hb conj(y)) = G A,   sum_r w_r (conj(Hb) q - Ha conj(y)) = G B,
 *     G = sum_r w_r (|Ha|^2 + |Hb|^2).
 * Each becomes a one-chain symbol for the decider with H = sqrt(G) and noise as one chain's, so LLRs and erasures
 * read G as they read |H|^2.  An RX chain under STBC_DROP of the other's power is left out; equal noise on the RX
 * chains is assumed.  With TRACK_H, every cell of a pair both of whose points were decided reliably gives Ha and
 * Hb exactly, and each moves toward it by CXDEM_TRACK_MU.  With TRACK_PILOTS the pair is decided once, each slot's
 * phase is refit from every cell decided under CXDEM_DD_R against what the channels predict, and the pair is folded
 * and decided again: the pilots alone leave a slope error that the conjugated cells turn into crosstalk between A
 * and B.  The decoder-aided re-estimation does not run here. */
#define STBC_DROP 0.1
/* Each estimate from a CE or SYNC pair is smoothed over the carriers within STBC_SMOOTH bins, after its mean phase
 * slope across bins, the delay of its strongest paths, is taken out and before it is put back: two channels from
 * two symbols carry twice the noise of one, and the smoothing wins that back while the delay spread stays small
 * against n_fft. */
#define STBC_SMOOTH 2
/* The decision-directed refit leaves out a cell whose residual angle is over this many radians: a wrong decision. */
#define STBC_DD_MAXPH 0.8
static void stbc_smooth(ofdm_cxdem *d, ofdm_cpx *H, ofdm_cpx *tmp)
{
    int i, j, lo = 0;
    double ar = 0.0, ai = 0.0, th;
    for (i = 0; i + 1 < d->O; i++) {
        if (d->sbin[i + 1] - d->sbin[i] != 1) continue;
        ar += (double)H[i].re * H[i + 1].re + (double)H[i].im * H[i + 1].im;     /* conj(H[i]) H[i+1] */
        ai += (double)H[i].re * H[i + 1].im - (double)H[i].im * H[i + 1].re;
    }
    th = (ar != 0.0 || ai != 0.0) ? atan2(ai, ar) : 0.0;
    for (i = 0; i < d->O; i++) {
        double c = cos(th * d->sbin[i]), sn = -sin(th * d->sbin[i]);
        tmp[i].re = (ofdm_real)(H[i].re * c - H[i].im * sn);
        tmp[i].im = (ofdm_real)(H[i].re * sn + H[i].im * c);
    }
    for (i = 0; i < d->O; i++) {
        double sr = 0.0, si = 0.0, c, sn;
        int cnt = 0;
        while (d->sbin[lo] < d->sbin[i] - STBC_SMOOTH) lo++;
        for (j = lo; j < d->O && d->sbin[j] <= d->sbin[i] + STBC_SMOOTH; j++) { sr += tmp[j].re; si += tmp[j].im; cnt++; }
        sr /= cnt; si /= cnt;
        c = cos(th * d->sbin[i]); sn = sin(th * d->sbin[i]);
        H[i].re = (ofdm_real)(sr * c - si * sn);
        H[i].im = (ofdm_real)(sr * sn + si * c);
    }
}
static void stbc_pow(ofdm_cxdem *d, int nr, double *pw, int *use)
{
    int r, i;
    double pa = 0.0, pb = 0.0;
    for (r = 0; r < nr; r++) {
        double ar = 0.0, br = 0.0;
        for (i = 0; i < d->O; i++) {
            ar += (double)d->Ha[r][i].re * d->Ha[r][i].re + (double)d->Ha[r][i].im * d->Ha[r][i].im;
            br += (double)d->Hb[r][i].re * d->Hb[r][i].re + (double)d->Hb[r][i].im * d->Hb[r][i].im;
        }
        ar /= d->O; br /= d->O;
        pw[r] = ar + br; pa += ar; pb += br;
        use[r] = 1;
    }
    if (nr == 2) {
        if (pw[1] < STBC_DROP * pw[0]) use[1] = 0;
        else if (pw[0] < STBC_DROP * pw[1]) use[0] = 0;
    }
    d->p1db = pa > 1e-30 ? 10.0 * log10(pa) : -99.0;
    d->p2db = pb > 1e-30 ? 10.0 * log10(pb) : -99.0;
}

/* The pair in Q and Yb folded: A as a one-chain symbol into d->X, B into Sb, d->H = sqrt(G). */
static void stbc_fold(ofdm_cxdem *d, int nr, const int *use, ofdm_real sc)
{
    int i, r;
    for (i = 0; i < d->O; i++) {
        double ar_ = 0.0, ai_ = 0.0, br_ = 0.0, bi_ = 0.0, G = 0.0, g;
        for (r = 0; r < nr; r++) {
            double yr = d->Yb[r][i].re, yi = d->Yb[r][i].im, qr = d->Q[r][i].re, qi = d->Q[r][i].im;
            double h1r = d->Ha[r][i].re, h1i = d->Ha[r][i].im, h2r = d->Hb[r][i].re, h2i = d->Hb[r][i].im;
            if (!use[r]) continue;
            /* conj(Ha) q + Hb conj(y) */
            ar_ += h1r * qr + h1i * qi + h2r * yr + h2i * yi;
            ai_ += h1r * qi - h1i * qr + h2i * yr - h2r * yi;
            /* conj(Hb) q - Ha conj(y) */
            br_ += h2r * qr + h2i * qi - (h1r * yr + h1i * yi);
            bi_ += h2r * qi - h2i * qr - (h1i * yr - h1r * yi);
            G += h1r * h1r + h1i * h1i + h2r * h2r + h2i * h2i;
        }
        g = sqrt(G);
        d->H[i].re = (ofdm_real)g; d->H[i].im = 0;
        if (g > 1e-15) { ar_ /= g; ai_ /= g; br_ /= g; bi_ /= g; }
        else ar_ = ai_ = br_ = bi_ = 0.0;
        d->X[d->fidx[i]].re = (ofdm_real)(ar_ / sc); d->X[d->fidx[i]].im = (ofdm_real)(ai_ / sc);
        d->Sb[i].re = (ofdm_real)br_; d->Sb[i].im = (ofdm_real)bi_;
    }
}

/* The decisions of the symbol just decided into S, 0 on every cell whose score is over rmax. */
static void stbc_keep(ofdm_cxdem *d, ofdm_cpx *S, double rmax)
{
    int i, col;
    for (i = 0; i < d->O; i++) { S[i].re = 0; S[i].im = 0; }
    for (col = 0; col < d->nld; col++) {
        const double *pr, *pim;
        int ii = d->didx[d->ld[col]], bv = d->bpb[d->ld[col]], np_, kk = d->dec[col];
        double dr, dq;
        ofdm_mod_table(bv, &pr, &pim, 0, &np_);
        dr = (double)d->eqr[col] - pr[kk];
        dq = (double)d->eqi[col] - pim[kk];
        if ((dr * dr + dq * dq) / (0.25 * d->dmin2[bv]) > rmax) continue;
        S[ii].re = (ofdm_real)pr[kk]; S[ii].im = (ofdm_real)pim[kk];
    }
}

/* Slot 0 or 1 of the pair against what the decisions Sa, Sb and the channels predict for it, q = Ha A + Hb B or
 * y = -Ha conj(B) + Hb conj(A): the phase left as da + db * bin, a least-squares line weighted by |pred|^2 through
 * every cell both decisions hold, then taken out of Q or Yb.  0 when fewer than 8 cells hold both. */
static int stbc_dd(ofdm_cxdem *d, int nr, const int *use, int slot)
{
    int i, r, n = 0;
    double db = 0.0, da = 0.0;
    for (i = 0; i < d->O; i++) {
        double zr = 0.0, zi = 0.0, Ar = d->Sa[i].re, Ai = d->Sa[i].im, Br = d->Sb[i].re, Bi = d->Sb[i].im;
        d->Zt[i].re = 0; d->Zt[i].im = 0;
        if ((Ar == 0 && Ai == 0) || (Br == 0 && Bi == 0)) continue;
        for (r = 0; r < nr; r++) {
            double h1r = d->Ha[r][i].re, h1i = d->Ha[r][i].im, h2r = d->Hb[r][i].re, h2i = d->Hb[r][i].im;
            double pr_, pi_, or_, oi_;
            if (!use[r]) continue;
            if (slot == 0) {
                pr_ = h1r * Ar - h1i * Ai + h2r * Br - h2i * Bi;
                pi_ = h1r * Ai + h1i * Ar + h2r * Bi + h2i * Br;
                or_ = d->Q[r][i].re; oi_ = d->Q[r][i].im;
            } else {
                pr_ = -(h1r * Br + h1i * Bi) + h2r * Ar + h2i * Ai;
                pi_ = -(h1i * Br - h1r * Bi) + h2i * Ar - h2r * Ai;
                or_ = d->Yb[r][i].re; oi_ = d->Yb[r][i].im;
            }
            zr += or_ * pr_ + oi_ * pi_;             /* obs conj(pred) */
            zi += oi_ * pr_ - or_ * pi_;
        }
        d->Zt[i].re = (ofdm_real)zr; d->Zt[i].im = (ofdm_real)zi;
        n++;
    }
    if (n < 8) return 0;
    {   /* weighted least squares of the residual angle on bin: the pilots took out all but a small remainder */
        double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, den;
        for (i = 0; i < d->O; i++) {
            double zr = d->Zt[i].re, zi = d->Zt[i].im, w = sqrt(zr * zr + zi * zi), ph, xb = (double)d->sbin[i];
            if (w <= 0.0) continue;
            ph = atan2(zi, zr);
            if (fabs(ph) > STBC_DD_MAXPH) continue;
            sw += w; sx += w * xb; sy += w * ph; sxx += w * xb * xb; sxy += w * xb * ph;
        }
        den = sw * sxx - sx * sx;
        if (sw <= 0.0 || den <= 0.0) return 0;
        db = (sw * sxy - sx * sy) / den;
        da = (sy - db * sx) / sw;
    }
    for (r = 0; r < nr; r++) {
        ofdm_cpx *Y = slot ? d->Yb[r] : d->Q[r];
        for (i = 0; i < d->O; i++) {
            double ph = -(da + db * d->sbin[i]), c = cos(ph), sn = sin(ph), yr = Y[i].re, yi = Y[i].im;
            Y[i].re = (ofdm_real)(yr * c - yi * sn);
            Y[i].im = (ofdm_real)(yr * sn + yi * c);
        }
    }
    return 1;
}

/* The pilots' phase after cpe_ramp's a + b * bin, refined by a least-squares line weighted by |H|^2 through every
 * pilot's residual angle: across the whole band the slope is far better held than from neighbouring pilots. */
static void stbc_pilot_ls(ofdm_cxdem *d, double *a, double *b)
{
    int j;
    double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, den;
    for (j = 0; j < d->np; j++) {
        double rr, ri, w, xb = (double)d->sbin[d->pilots[j]], ph, c, sn;
        if (!pilot_resid(d, d->pilots[j], &rr, &ri, &w)) continue;
        ph = *a + *b * xb; c = cos(ph); sn = -sin(ph);
        ph = atan2(rr * sn + ri * c, rr * c - ri * sn);
        if (fabs(ph) > STBC_DD_MAXPH) continue;
        sw += w; sx += w * xb; sy += w * ph; sxx += w * xb * xb; sxy += w * xb * ph;
    }
    den = sw * sxx - sx * sx;
    if (sw <= 0.0 || den <= 0.0) return;
    {
        double db = (sw * sxy - sx * sy) / den;
        *a += (sy - db * sx) / sw;
        *b += db;
    }
}

/* Ha, Hb and the held SYNC of every RX chain turned by a + b * bin: the phase a pair measured against them, so they
 * describe the channel as it is now and the next SYNC pairs with a held one on the same phase. */
static void stbc_turn(ofdm_cxdem *d, int nr, double a, double b)
{
    int i, r;
    for (i = 0; i < d->O; i++) {
        double ph = a + b * (double)d->sbin[i], c = cos(ph), sn = sin(ph);
        for (r = 0; r < nr; r++) {
            ofdm_cpx *A[3];
            int k;
            A[0] = &d->Ha[r][i]; A[1] = &d->Hb[r][i]; A[2] = &d->Pv[r][i];
            for (k = 0; k < 3; k++) {
                double xr = A[k]->re, xi = A[k]->im;
                A[k]->re = (ofdm_real)(xr * c - xi * sn);
                A[k]->im = (ofdm_real)(xr * sn + xi * c);
            }
        }
    }
}

static int stbc_body(ofdm_cxdem *d, const double *rx, int frame_start, double cfo, ofdm_real sc,
                     int *nbits, int *data_cnt, double *evm_acc)
{
    int    nr = div_on(d) ? 2 : 1, r, s, i, pos, have_a = 0, use[2] = { 1, 1 }, rb = 0, nsync = 0;
    double pw[2] = { 0.0, 0.0 };

    pos = frame_start + d->SS;                       /* the CE */
    win_fft(d, rx, pos, frame_start, cfo);
    for (r = 0; r < nr; r++) div_h(d, d->Pv[r], r ? d->X1 : d->X, sc);
    d->a_prev = d->b_prev = 0.0;
    pos += d->SS;

    for (s = 0; s < d->ds + d->n_syncs; s++, pos += d->SS) {
        double a, b, err, ref;
        int    cnt, v;
        win_fft(d, rx, pos, frame_start, cfo);
        if (is_sync(d, s)) {
            double sj = (nsync++ & 1) ? 1.0 : -1.0;
            for (r = 0; r < nr; r++) {
                const ofdm_cpx *X = r ? d->X1 : d->X;
                for (i = 0; i < d->O; i++) {
                    ofdm_real zr = X[d->fidx[i]].re * sc / (ofdm_real)d->ref[i];
                    ofdm_real zi = X[d->fidx[i]].im * sc / (ofdm_real)d->ref[i];
                    ofdm_cpx  P = d->Pv[r][i];
                    d->Ha[r][i].re = (ofdm_real)0.5 * (zr + P.re);
                    d->Ha[r][i].im = (ofdm_real)0.5 * (zi + P.im);
                    d->Hb[r][i].re = (ofdm_real)(0.5 * sj) * (zr - P.re);
                    d->Hb[r][i].im = (ofdm_real)(0.5 * sj) * (zi - P.im);
                    d->Pv[r][i].re = zr; d->Pv[r][i].im = zi;
                }
                stbc_smooth(d, d->Ha[r], d->Sa);
                stbc_smooth(d, d->Hb[r], d->Sa);
            }
            stbc_pow(d, nr, pw, use);
            rb = nr == 2 && use[1] && (!use[0] || pw[1] > pw[0]);
            continue;
        }
        /* the phase from the stronger RX chain's pilots against Ha + Hb */
        for (i = 0; i < d->O; i++) {
            d->H[i].re = d->Ha[rb][i].re + d->Hb[rb][i].re;
            d->H[i].im = d->Ha[rb][i].im + d->Hb[rb][i].im;
        }
        if (rb) { ofdm_cpx *t = d->X; d->X = d->X1; d->X1 = t; }
        cpe_ramp(d, &a, &b);
        stbc_pilot_ls(d, &a, &b);
        if (rb) { ofdm_cpx *t = d->X; d->X = d->X1; d->X1 = t; }
        if ((d->track & OFDM_CXDEM_TRACK_PILOTS) && d->coh < CXDEM_PILOT_COH) {
            a = d->a_prev; b = d->b_prev;
            d->n_pilot_fallback++;
        }
        d->a_prev = a; d->b_prev = b;
        if (!have_a) {                               /* A: derotated into Q, decoded with B */
            for (r = 0; r < nr; r++) {
                const ofdm_cpx *X = r ? d->X1 : d->X;
                for (i = 0; i < d->O; i++) {
                    double ph = -(a + b * (double)d->sbin[i]), cs = cos(ph), sn = sin(ph);
                    double xr = X[d->fidx[i]].re * sc, xi = X[d->fidx[i]].im * sc;
                    d->Q[r][i].re = (ofdm_real)(xr * cs - xi * sn);
                    d->Q[r][i].im = (ofdm_real)(xr * sn + xi * cs);
                }
            }
            have_a = 1;
            continue;
        }
        have_a = 0;
        for (r = 0; r < nr; r++) {                   /* B derotated into Yb */
            const ofdm_cpx *X = r ? d->X1 : d->X;
            for (i = 0; i < d->O; i++) {
                double ph = -(a + b * (double)d->sbin[i]), cs = cos(ph), sn = sin(ph);
                double xr = X[d->fidx[i]].re * sc, xi = X[d->fidx[i]].im * sc;
                d->Yb[r][i].re = (ofdm_real)(xr * cs - xi * sn);
                d->Yb[r][i].im = (ofdm_real)(xr * sn + xi * cs);
            }
        }
        stbc_fold(d, nr, use, sc);
        if (d->track & OFDM_CXDEM_TRACK_PILOTS) {    /* decision-directed phase of each slot, then fold again */
            decide_sym(d, 0.0, 0.0, sc);
            stbc_keep(d, d->Sa, CXDEM_DD_R);
            for (i = 0; i < d->O; i++) {
                d->X[d->fidx[i]].re = d->Sb[i].re / sc; d->X[d->fidx[i]].im = d->Sb[i].im / sc;
            }
            decide_sym(d, 0.0, 0.0, sc);
            stbc_keep(d, d->Sb, CXDEM_DD_R);
            stbc_dd(d, nr, use, 0);
            stbc_dd(d, nr, use, 1);
            stbc_fold(d, nr, use, sc);
        }
        for (v = 0; v < 2; v++) {
            ofdm_cpx *S = v ? d->Sb : d->Sa;
            if (v) for (i = 0; i < d->O; i++) {
                d->X[d->fidx[i]].re = d->Sb[i].re / sc; d->X[d->fidx[i]].im = d->Sb[i].im / sc;
            }
            err = ref = 0.0;
            decide_sym(d, 0.0, 0.0, sc);
            cnt = emit_cells(d, *data_cnt, nbits, &err, &ref);
            if (cnt > 0) *evm_acc += sqrt((err / cnt) / ((ref / cnt) + CXDEM_REF_EPS));
            (*data_cnt)++;
            if (d->track & OFDM_CXDEM_TRACK_H) stbc_keep(d, S, CXDEM_TRACK_R);
        }
        if (d->track & OFDM_CXDEM_TRACK_H)           /* q = Ha A + Hb B, y = -Ha conj(B) + Hb conj(A): solved per cell */
            for (i = 0; i < d->O; i++) {
                double Ar = d->Sa[i].re, Ai = d->Sa[i].im, Br = d->Sb[i].re, Bi = d->Sb[i].im;
                double E = Ar * Ar + Ai * Ai + Br * Br + Bi * Bi, mu = CXDEM_TRACK_MU;
                if (Ar * Ar + Ai * Ai <= 0.0 || Br * Br + Bi * Bi <= 0.0) continue;
                for (r = 0; r < nr; r++) {
                    double qr = d->Q[r][i].re, qi = d->Q[r][i].im, yr = d->Yb[r][i].re, yi = d->Yb[r][i].im;
                    /* Ha = (conj(A) q - B y) / E, Hb = (conj(B) q + A y) / E */
                    double har = (Ar * qr + Ai * qi - (Br * yr - Bi * yi)) / E;
                    double hai = (Ar * qi - Ai * qr - (Br * yi + Bi * yr)) / E;
                    double hbr = (Br * qr + Bi * qi + (Ar * yr - Ai * yi)) / E;
                    double hbi = (Br * qi - Bi * qr + (Ar * yi + Ai * yr)) / E;
                    d->Ha[r][i].re = (ofdm_real)((1.0 - mu) * d->Ha[r][i].re + mu * har);
                    d->Ha[r][i].im = (ofdm_real)((1.0 - mu) * d->Ha[r][i].im + mu * hai);
                    d->Hb[r][i].re = (ofdm_real)((1.0 - mu) * d->Hb[r][i].re + mu * hbr);
                    d->Hb[r][i].im = (ofdm_real)((1.0 - mu) * d->Hb[r][i].im + mu * hbi);
                }
            }
        stbc_turn(d, nr, a, b);
        d->a_prev = d->b_prev = 0.0;                 /* the fallback phase is now relative to the turned channels */
    }
    d->slast = 1;
    return 0;
}

static int frame_core(ofdm_cxdem *d, const double *rx_iq, int n, int frame_start,
                      double cfo, unsigned char *chunk_out, int out_cap,
                      ofdm_cxdem_out *info)
{
    const ofdm_cfg *c;
    int    pos, s, i, t, nbits = 0, data_cnt = 0, rc, errata = 0, store;
    double evm_acc = 0.0;
    ofdm_real sc;
    unsigned state, seq;

    if (!d || !rx_iq || !chunk_out || !info || frame_start < 0) return -1;
    c = &d->x.c;
    if (out_cap < c->chunk_bytes) return -4;
    if ((long)frame_start + ofdm_cxdem_frame_samples(d) > (long)n) return -2;
    sc = (ofdm_real)(1.0 / sqrt((double)d->N));
    info->evm = 0.0; info->data_syms = 0; info->errata = 0; info->seq = 0;
    info->erased = 0;
    d->erased = 0;
    d->it_used = 0;
    store = d->it_passes > 0 && d->fec && d->ntx == 1;
    d->slast = 0;
    for (i = 0; i < d->nld; i++) { d->cmean[i] = 0.0; d->chpow[i] = 0.0; }

    if (d->ntx == 2) {
        stbc_body(d, rx_iq, frame_start, cfo, sc, &nbits, &data_cnt, &evm_acc);
        goto decode;
    }
    pos = frame_start + d->SS;                       /* skip the SC preamble */
    win_fft(d, rx_iq, pos, frame_start, cfo);
    if (div_on(d)) {                                 /* per chain; folded at the first SYNC, or now without one */
        div_h(d, d->Ce0, d->X, sc);
        div_h(d, d->Ce1, d->X1, sc);
        if (!is_sync(d, 0)) {
            div_weights(d, 0, 0);
            div_fold(d);
            estimate_h(d, 0);
            if (store) it_store(d, 0, 1, sc);
        }
    } else {
        estimate_h(d, 0);
        if (store) it_store(d, 0, 1, sc);
    }
    d->a_prev = d->b_prev = 0.0;
    pos += d->SS;

    for (s = 0; s < d->ds + d->n_syncs; s++, pos += d->SS) {
        double a, b, err = 0.0, ref = 0.0;
        int    cnt;

        win_fft(d, rx_iq, pos, frame_start, cfo);
        /* SYNC at every (sync_period+1)-th body index after the CE */
        if (is_sync(d, s)) {
            if (div_on(d)) {
                if (s == 0) { div_first_sync(d, s, store, sc); continue; }
                div_h(d, d->Hc0, d->X, sc);          /* a later SYNC replaces each chain's H, noise kept */
                div_h(d, d->Hc1, d->X1, sc);
                div_fold(d);
            }
            if (store) it_store(d, 1 + s, 1, sc);
            estimate_h(d, s == 0);
            continue;
        }
        if (div_on(d)) div_fold(d);
        if (store) it_store(d, 1 + s, 0, sc);
        /* SIGN, as ofdm_dem: the residual has angle +phase, so H_eff =
         * H e^{+j phase} divides it out. */
        cpe_ramp(d, &a, &b);
        if ((d->track & OFDM_CXDEM_TRACK_PILOTS) && d->coh < CXDEM_PILOT_COH) {
            a = d->a_prev;                           /* pilots not trusted */
            b = d->b_prev;
            d->n_pilot_fallback++;
        }
        decide_sym(d, a, b, sc);
        if (d->track & OFDM_CXDEM_TRACK_PILOTS) {    /* decision-directed a, b */
            double da, db;
            if (dd_phase(d, &da, &db)) {
                a += da; b += db;
                decide_sym(d, a, b, sc);
            }
        }
        d->a_prev = a; d->b_prev = b;
        cnt = emit_cells(d, data_cnt, &nbits, &err, &ref);
        if (d->track & OFDM_CXDEM_TRACK_H) track_h(d, a, b, sc);
        if (cnt > 0) evm_acc += sqrt((err / cnt) / ((ref / cnt) + CXDEM_REF_EPS));
        data_cnt++;
    }
decode:
    if (data_cnt == 0) return -3;

    if (d->fec) {
        if (fec_to_wire(d) != 0) return -3;
    } else {
        /* descramble (ofdm_cxmod's scrambler, self-inverse), pack MSB-first */
        state = OFDM_SEED_DATA & 0xFFFFu;
        for (i = 0; i < nbits; i++) {
            unsigned fb = ((state >> 15) ^ (state >> 14)
                         ^ (state >> 12) ^ (state >> 3)) & 1u;
            d->bits[i] ^= (unsigned char)((state >> 15) & 1u);
            state = ((state << 1) | fb) & 0xFFFFu;
        }
        for (i = 0; i < d->wire_len; i++) {
            unsigned char v = 0;
            for (t = 0; t < 8; t++)
                v = (unsigned char)((v << 1) | (i * 8 + t < nbits ? d->bits[i * 8 + t] : 0));
            d->wire[i] = v;
        }
    }
    info->evm       = evm_acc / data_cnt;
    info->data_syms = data_cnt;

    byte_scores(d, data_cnt);
    rc = cx_decode(d, &errata);
    while (rc != d->msg_len && store && d->it_used < d->it_passes) {
        int dc = 0;
        d->it_used++;
        d->erased = 0;
        if (iter_pass(d, &dc) != 0) break;
        byte_scores(d, dc);
        rc = cx_decode(d, &errata);
    }
    info->erased = d->erased;
    if (rc != d->msg_len) return -5;
    seq = 0;
    for (i = 0; i < c->seq_bytes; i++) seq = (seq << 8) | d->msg[i];
    for (i = 0; i < c->chunk_bytes; i++) chunk_out[i] = d->msg[c->seq_bytes + i];
    info->seq    = seq;
    info->errata = errata;
    return 0;
}

int ofdm_cxdem_frame(ofdm_cxdem *d, const double *rx_iq, int n, int frame_start,
                     double cfo, unsigned char *chunk_out, int out_cap,
                     ofdm_cxdem_out *info)
{
    return ofdm_cxdem_frame_div(d, rx_iq, n, frame_start, 0, 0, 0, cfo, chunk_out, out_cap, info);
}

int ofdm_cxdem_frame_div(ofdm_cxdem *d, const double *rx_iq, int n, int frame_start,
                         const double *rx1_iq, long n1, long start1, double cfo,
                         unsigned char *chunk_out, int out_cap, ofdm_cxdem_out *info)
{
    int rc;
    if (!d) return -1;
    d->rx1 = 0;
    d->dlast = 0;
    if (rx1_iq && d->div != OFDM_CXDEM_DIV_OFF && d->X1 && start1 >= 0
        && start1 + ofdm_cxdem_frame_samples(d) <= n1 && start1 - frame_start < 0x7FFFFFFFL
        && start1 - frame_start > -0x7FFFFFFFL) {
        d->rx1 = rx1_iq;
        d->n1 = n1;
        d->off1 = (int)(start1 - frame_start);
    }
    rc = frame_core(d, rx_iq, n, frame_start, cfo, chunk_out, out_cap, info);
    if (d->rx1) { d->dlast = 1; d->ndiv++; }
    d->rx1 = 0;
    return rc;
}

size_t ofdm_cxdem_div_workspace(const ofdm_cxcfg *x)
{
    if (!x || x->c.n_fft <= 0 || x->c.n_occupied <= 0) return 0;
    return al8((size_t)x->c.n_fft * sizeof(ofdm_cpx)) + 6 * al8((size_t)x->c.n_occupied * sizeof(ofdm_cpx));
}

int ofdm_cxdem_set_diversity(ofdm_cxdem *d, int mode, void *mem, size_t memlen)
{
    unsigned char *p = (unsigned char *)mem;
    if (!d || mode < OFDM_CXDEM_DIV_OFF || mode > OFDM_CXDEM_DIV_SELECT) return -1;
    if (mode == OFDM_CXDEM_DIV_OFF) { d->div = mode; d->X1 = 0; return 0; }
    if (!mem || memlen < ofdm_cxdem_div_workspace(&d->x)) return -2;
    d->X1  = (ofdm_cpx *)p; p += al8((size_t)d->N * sizeof(ofdm_cpx));
    d->Hc0 = (ofdm_cpx *)p; p += al8((size_t)d->O * sizeof(ofdm_cpx));
    d->Hc1 = (ofdm_cpx *)p; p += al8((size_t)d->O * sizeof(ofdm_cpx));
    d->Ce0 = (ofdm_cpx *)p; p += al8((size_t)d->O * sizeof(ofdm_cpx));
    d->Ce1 = (ofdm_cpx *)p; p += al8((size_t)d->O * sizeof(ofdm_cpx));
    d->S0  = (ofdm_cpx *)p; p += al8((size_t)d->O * sizeof(ofdm_cpx));
    d->S1  = (ofdm_cpx *)p;
    d->div = mode;
    d->v0 = d->v1 = 1.0; d->g = 1.0; d->dsnr0 = d->dsnr1 = -99.0; d->dpick = 0; d->use0 = d->use1 = 1;
    return 0;
}

int ofdm_cxdem_stbc_info(const ofdm_cxdem *d, double *p1_db, double *p2_db)
{
    if (!d) return -1;
    if (p1_db) *p1_db = d->p1db;
    if (p2_db) *p2_db = d->p2db;
    return d->slast;
}

int ofdm_cxdem_ntx(const ofdm_cxdem *d) { return d ? d->ntx : 0; }

int ofdm_cxdem_div_info(const ofdm_cxdem *d, double *snr0_db, double *snr1_db, int *pick, long *frames)
{
    if (!d) return -1;
    if (snr0_db) *snr0_db = d->dsnr0;
    if (snr1_db) *snr1_db = d->dsnr1;
    if (pick) *pick = d->dpick;
    if (frames) *frames = d->ndiv;
    return d->dlast;
}
