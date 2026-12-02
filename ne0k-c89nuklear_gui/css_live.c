/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_live.c -- the CSS modem on a live stream.  See css_live.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include "css_live.h"
#include "css_enc.h"
#include "css_trk.h"
#include "rs255.h"
#include "hs_dec.h"

#define CSL_PI 3.14159265358979323846
#define CSL_LEAD 4                     /* css_encoder lead_silence_syms */
#define CSL_TAIL 10                    /* tail silence, symbols */
#define CSL_NPRE 13
static const unsigned char csl_pre[CSL_NPRE] = { 1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1 };

static const char *TYPEN[10] = { "BEACON", "DATA", "ACK", "RANGE_REQ", "RANGE_REPLY", "FWD", "OFDM_HS_REQ",
                                 "BLOCKOUT_REQ", "BLOCKOUT_END", "TIME" };

const char *csl_type_name(int t) { return t >= 0 && t < 10 ? TYPEN[t] : "TYPE?"; }

int csl_pack(int src, int dst, int type, int seq, const unsigned char *pl, int n, unsigned char *out)
{
    out[0] = (unsigned char)(((src & 15) << 4) | (dst & 15));
    out[1] = (unsigned char)(((type & 15) << 4) | (seq & 15));
    if (n > 0) memcpy(out + 2, pl, (size_t)n);
    return n + 2;
}

/* shared.default_training_symbols(dur, lead_silence_syms=4) */
static int csl_training(double dur)
{
    double r = floor(5.0 / (dur > 1e-6 ? dur : 1e-6) + 0.5);
    int runin = (int)(r < 8.0 ? 8.0 : r > 20.0 ? 20.0 : r);
    return runin - CSL_LEAD > 0 ? runin - CSL_LEAD : 0;
}

static int csl_chunk(const csl_cfg *c, int short_geom) { return short_geom ? 2 : c->chunk; }

static int csl_geom(const csl_cfg *c, int short_geom, css_enc_cfg *g)
{
    return css_enc_geometry_crc(g, csl_chunk(c, short_geom), c->rs_t, c->conv, c->diff, c->ilv, c->crc);
}

static int csl_sps(const csl_cfg *c) { return (int)(c->fs * c->dur); }

/* css_fec.SHORT_CRC_XOR: the short geometry's own CRC mask */
static unsigned long csl_short_xor(const csl_cfg *c) { return c->crc == 2 ? 0x5A3CUL : 0x5A3CC3A5UL; }
static int csl_gap(const csl_cfg *c)
{
    double f = c->gap_frac < 0.0 ? 0.0 : c->gap_frac > 0.5 ? 0.5 : c->gap_frac;
    return (int)(csl_sps(c) * f);
}
int csl_sps_eff(const csl_cfg *c) { return c->mary_bits > 0 ? csl_sps(c) : csl_sps(c) + csl_gap(c); }

void csl_mary_cfg(const csl_cfg *c, cmy_cfg *m)
{
    cmy_defaults(m);
    m->fs = c->fs; m->f_min = c->f_min; m->f_max = c->f_max; m->dur = c->dur; m->taper_cyc = c->taper_cyc;
    m->bits = c->mary_bits; m->pre = c->mary_pre > 0 ? c->mary_pre : 8; m->rs_t = c->mary_rs_t; m->crc = c->crc;
    m->max_cfo = c->mary_max_cfo > 0.0 ? c->mary_max_cfo : 0.0; m->effort = c->mary_effort > 0 ? c->mary_effort : 3;
}

/* css_pll_c.build_cfg() with decode()'s defaults, from the encoder's geometry */
int csl_pll_cfg(const csl_cfg *c, int sh, css_pll_cfg *o)
{
    css_enc_cfg g;
    int sps = csl_sps(c), gap = csl_gap(c), sps_eff, train = csl_training(c->dur), fsy, i, sr, rl, ahl;
    double alpha = 0.10, eff;
    if (sps < 64 || csl_geom(c, sh, &g) != 0) return -1;
    memset(o, 0, sizeof *o);
    sps_eff = sps + gap;
    fsy = g.frame_symbols;
    o->fs = c->fs; o->dur = c->dur; o->f_min = c->f_min; o->f_max = c->f_max;
    o->sps = sps; o->gap_samps = gap; o->sps_eff = sps_eff; o->buf_size = 3 * sps;
    o->mf_hann = 0; o->search_frac = 0.25;
    o->silence_thr = 0.002; o->sync_threshold = 0.65;
    eff = (double)sps_eff / c->fs;
    if (eff > 0.25) { alpha = alpha * (0.25 / eff); if (alpha < 0.005) alpha = 0.005; }
    o->alpha = alpha; o->alpha_acq = 0.25; o->nread_revert = 0.05;
    o->rate_refine_alpha = 0.02; o->retro_rate_adopt_inlier = 1.01;
    o->wpk_track_enable = 1; o->wpk_track_k = 3.0; o->wpk_track_alpha = 0.05;
    o->agc_target = 0.4; o->agc_attack = 0.8; o->agc_release = 0.02; o->agc_max = 200.0;
    o->resync_after = 3; o->min_tim_conf = 0.10;
    o->max_terr_smp = sps / 2;
    o->presync_max_terr_smp = (int)(sps * 0.02) > 1 ? (int)(sps * 0.02) : 1;
    o->tim_track_alpha = 0.05;
    o->impulse_blank_enable = 1; o->impulse_blank_k = 6.0; o->impulse_clip_floor = 0.98;
    o->impulse_blank_max_frac = 0.08; o->impulse_bg_alpha = 0.05;
    o->whiten_enable = 1; o->whiten_stft_win_s = 0.05; o->whiten_bg_alpha = 0.10;
    o->whiten_redesign_every = 4; o->whiten_taps = 2047; o->whiten_max_gain_db = 18.0;
    o->timing_min_snr_db = 3.0; o->timing_acq_symbols = 20; o->timing_median_n = 3; o->timing_max_step_frac = 0.10;
    o->pll_weight = 0.30; o->era_thr = 0.25;
    o->post_acq_search_smp = (int)(sps * 0.04) > 16 ? (int)(sps * 0.04) : 16;
    o->chunk_size = csl_chunk(c, sh); o->rs_t = c->rs_t; o->interleave_rows = c->ilv;
    o->conv_k7 = c->conv; o->diff_enc = c->diff; o->rs_enabled = c->rs_t > 0;
    o->base_bits = (1 + o->chunk_size + c->crc + 2 * c->rs_t) * 8;
    o->frame_symbols = fsy; o->crc_bytes = c->crc;
    o->preamble_per_frame = 1;
    o->n_preamble = CSL_NPRE;
    for (i = 0; i < CSL_NPRE; i++) o->preamble[i] = csl_pre[i];
    o->training_symbols = train;
    o->syndet_lookback = 3 * CSL_NPRE > fsy + 2 * CSL_NPRE + train ? 3 * CSL_NPRE : fsy + 2 * CSL_NPRE + train;
    o->syndet_min_snr_db = 0.0; o->syndet_snr_ref_db = 12.0; o->syndet_lag_guard = 1; o->syndet_alt_thr = 0.85;
    o->syndet_max_lag = train + CSL_NPRE + 4 > 2 * CSL_NPRE + 8 ? train + CSL_NPRE + 4 : 2 * CSL_NPRE + 8;
    o->syndet_bg_alpha = 0.02; o->syndet_margin = 0.15; o->syndet_thr_floor = 0.45;
    o->syndet_flush_terr = sps / 2;
    o->max_retro_smp = 24L * sps_eff > 4000000L ? 24L * sps_eff : 4000000L;
    o->anchor_lookahead = 8;
    ahl = fsy + train + CSL_NPRE + 8 + 8;
    o->retro_anchor_max_shift = ahl - fsy;
    o->nr_max = 0;
    o->syndet_conf_floor = 0.50; o->syndet_cov_knee = 1.00; o->syndet_mask_ineligible = 1;
    o->impulse_silence_floor = 1e-6;
    o->whiten_stft_win_max = sps_eff / 7;
    sr = (int)(sps * 0.25) > 16 ? (int)(sps * 0.25) : 16;
    rl = gap > sr ? gap : sr;
    i = 3 * sps - 1 - sps - sr; if (i < gap) i = gap;
    o->ring_lookahead = rl < i ? rl : i;
    o->presync_full_period = 1; o->onset_guard_silence_syms = 2;
    o->onset_rel_db = 6.0; o->onset_floor_rise_db = 0.2; o->onset_floor_rise_busy_db = 0.02; o->onset_sustain_syms = 2;
    o->step_recover = 1; o->step_drop_db = 10.0; o->step_accept_db = 6.0; o->step_min_conf = 0.5;
    o->step_tol_smp = o->post_acq_search_smp / 2 > 16 ? o->post_acq_search_smp / 2 : 16;
    return 0;
}

/* the MF receiver's configuration for this geometry (css_longrx._Scanner.cfg: seg trim 2, no dedupe) */
int csl_mf_cfg(const csl_cfg *c, int sh, cmf_cfg *o)
{
    css_enc_cfg g;
    int i;
    if (csl_sps(c) < 64 || csl_geom(c, sh, &g) != 0) return -1;
    cmf_defaults(o);
    o->fs = c->fs; o->dur = c->dur; o->f_min = c->f_min; o->f_max = c->f_max; o->gap = csl_gap(c);
    o->g = g; o->train = csl_training(c->dur); o->npre = CSL_NPRE;
    for (i = 0; i < CSL_NPRE; i++) o->pre[i] = csl_pre[i];
    o->chase_hot = c->chase_hot;
    if (c->short_crc && c->short_frames && c->chunk > 2) {
        if (sh) o->crc_xor = csl_short_xor(c);
        else if (csl_geom(c, 1, &o->alias) == 0) { o->alias_on = 1; o->alias_xor = csl_short_xor(c); }
    }
    return 0;
}

/* ------------------------------------------------------------------ TX */
static int csl_frames(const csl_cfg *c, int n, int *sh)
{
    *sh = c->short_frames && c->chunk > 2 && n <= 2;
    return n <= 0 ? 1 : (n + csl_chunk(c, *sh) - 1) / csl_chunk(c, *sh);
}

long csl_tx_len(const csl_cfg *c, int n)
{
    css_enc_cfg g;
    int sh, nf = csl_frames(c, n, &sh);
    if (c->mary_bits > 0) { cmy_cfg m; csl_mary_cfg(c, &m); return cmy_tx_len(&m, n); }
    if (nf > CSL_SEQ_CHUNKS) return -8;            /* bit 7 of the seq byte is the last-chunk mark */
    if (csl_geom(c, sh, &g) != 0) return -1;
    return (long)csl_sps(c) * (CSL_LEAD + CSL_TAIL) +
           (long)nf * (csl_training(c->dur) + CSL_NPRE + g.frame_symbols) * csl_sps_eff(c);
}

long csl_tx_build(const csl_cfg *c, const unsigned char *raw, int n, float *out, long cap,
                  long *first_chirp, unsigned char *dirs, int dircap, int *ndirs)
{
    css_enc_cfg g;
    int sh, nf = csl_frames(c, n, &sh), sps = csl_sps(c), gap = csl_gap(c), train = csl_training(c->dur), ch;
    int f, i, k, nt, scap, nb, nframe;
    long total = csl_tx_len(c, n), pos = 0;
    float *up = 0, *dn = 0;
    unsigned char *scr = 0, *bits = 0, *inner = 0, *frame = 0, chunk[256];
    void *rsm = 0;
    rs255 *rs = 0;
    double taper_s;
    if (c->mary_bits > 0) {
        cmy_cfg m;
        csl_mary_cfg(c, &m);
        if (ndirs) *ndirs = 0;
        (void)dirs; (void)dircap;
        return cmy_tx_build(&m, raw, n, out, 0, cap, first_chirp);
    }
    if (total < 0 || total > cap || csl_geom(c, sh, &g) != 0) return -1;
    ch = csl_chunk(c, sh);
    up = (float *)malloc(sizeof(float) * 2 * (size_t)sps);
    scap = css_enc_scratch(&g) + 16;
    scr = (unsigned char *)malloc((size_t)scap);
    bits = (unsigned char *)malloc((size_t)g.frame_symbols + 16);
    inner = (unsigned char *)malloc((size_t)(1 + ch + 4 + 16));
    frame = (unsigned char *)malloc((size_t)(1 + ch + 4 + 2 * c->rs_t + 16));
    if (!up || !scr || !bits || !inner || !frame) { total = -2; goto out; }
    dn = up + sps;
    if (c->rs_t > 0) {
        size_t w = rs255_workspace(2 * c->rs_t);
        rsm = w ? malloc(w) : 0;
        if (!rsm || rs255_init(&rs, rsm, w, 2 * c->rs_t) != 0) { total = -3; goto out; }
    }
    if (css_enc_chirp(up, sps, c->f_min, c->f_max, c->dur) || css_enc_chirp(dn, sps, c->f_max, c->f_min, c->dur)) { total = -4; goto out; }
    taper_s = c->taper_cyc > 0.0 ? c->taper_cyc / (c->f_max > c->f_min ? c->f_max : c->f_min) : 0.0;
    nt = (int)floor(taper_s * c->fs + 0.5);                  /* round(); .5 ties never land on a whole sample here */
    if (nt > sps / 2) nt = sps / 2;
    if (nt >= 2)
        for (i = 0; i < nt; i++) {
            float r = (float)(0.5 - 0.5 * cos(CSL_PI * ((double)i + 0.5) / (double)nt));
            up[i] *= r; up[sps - 1 - i] *= r; dn[i] *= r; dn[sps - 1 - i] *= r;
        }
    memset(out, 0, sizeof(float) * (size_t)total);
    pos = (long)sps * CSL_LEAD;
    if (first_chirp) *first_chirp = pos;
    if (ndirs) *ndirs = 0;
#define CSL_SYM(b) do { const float *s_ = (b) ? up : dn; for (k = 0; k < sps; k++) out[pos + k] = s_[k]; pos += sps + gap; \
                        if (dirs && ndirs && *ndirs < dircap) dirs[(*ndirs)++] = (unsigned char)((b) ? 1 : 0); } while (0)
    for (f = 0; f < nf; f++) {
        memset(chunk, 0, sizeof chunk);
        for (i = 0; i < ch && f * ch + i < n; i++) chunk[i] = raw[f * ch + i];
        for (i = 0; i < train; i++) CSL_SYM(i % 2 == 0);
        for (i = 0; i < CSL_NPRE; i++) CSL_SYM(csl_pre[i]);
        if (css_enc_inner(&g, f | (c->last_flag && f == nf - 1 ? CSL_SEQ_LAST : 0), chunk, inner) < 0) { total = -5; goto out; }
        nframe = 1 + ch + c->crc;
        if (sh && c->short_crc)
            for (i = 0; i < c->crc; i++) inner[1 + ch + i] ^= (unsigned char)((csl_short_xor(c) >> (8 * (c->crc - 1 - i))) & 0xFF);
        if (rs) {
            nframe = rs255_encode(rs, inner, nframe, frame, 1 + ch + 4 + 2 * c->rs_t + 16);
            if (nframe < 0) { total = -6; goto out; }
        } else memcpy(frame, inner, (size_t)nframe);
        nb = css_enc_bits(&g, frame, nframe, c->diff ? csl_pre[CSL_NPRE - 1] : 0, bits, g.frame_symbols + 16, scr, scap);
        if (nb != g.frame_symbols) { total = -7; goto out; }
        for (i = 0; i < nb; i++) CSL_SYM(bits[i]);
    }
#undef CSL_SYM
out:
    free(up); free(scr); free(bits); free(inner); free(frame); free(rsm);
    return total;
}

/* ------------------------------------------------------------------ RX
 * css_longrx.CssLongRx without threads: one css_mfrx scanner per frame geometry (main, short) and the chirp
 * tracker get every sample.  A scanner's hooks cut the stream into transmissions (_Burst: opened by two
 * strong symbols, a preamble or a frame; closed by hang_s of weak symbols, the frame-aware _ended rule).  A
 * finished transmission's chunks become packets by chunk number; one with a failed chunk, a gap, too few
 * chunks for its length or no frame at all is re-scanned whole (tier 4: fresh decoders over its audio, both
 * geometries, grid phase 0 and 1/2 symbol), run a slice per feed call so audio keeps flowing, and merged by
 * chunk number; what is still missing is tier 5 (lost / delivered marked errored). */
#define CSL_MAX_CHUNKS 256
/* After a frame, a symbol this far under that frame's SNR is weak to the end rule and to the chunk count.  The
 * room whitener's 8 s median PSD is mostly the sender's chirp for a few seconds after a loud burst, and the noise
 * it shapes reads strong just over the floor.  The sender's next frame does not arrive 10 dB under the one just
 * read, and when the frame itself is within 10 dB of the floor the rule changes nothing. */
#define CSL_END_DROP_DB 10.0
#define CSL_DELIV 64
#define CSL_MAX_ERRS 32
#define CSL_FRAME_PRE 256
#define CSL_FRAME_END 64
#define CSL_SEED_MAX_S 1800.0
#define CSL_AUDIO_CAP_S 1200.0

typedef struct {
    int    seq, src_short;           /* seq: chunk number; src_short: read by the short-geometry scanner */
    int    last, raw;                /* last: bit 7 of the seq byte, the packet's last chunk; raw: the byte on the air */
    unsigned char data[256];
    int    n;
    long   g;                        /* RX index of the frame */
    double snr, grid;
    char   source[48];
} csl_rec;

typedef struct {
    int    n_id;
    long   a0, a1;
    csl_rec *recs; int nrec, caprec;
    int    errors, rescue_ok, rescue_lost, strong, preambles, tier4_added;
    long   eg[CSL_MAX_ERRS], epre[CSL_MAX_ERRS];   /* each live CRC failure: frame end, its preamble's start */
    int    neg;
    double grid;
} csl_burst;

typedef struct {
    csl_rec *r[CSL_MAX_CHUNKS];      /* by chunk number */
    int    have[CSL_MAX_CHUNKS], maxs, n;
    csl_rec *recs[CSL_MAX_CHUNKS]; int nrecs;
} csl_pk;

struct csl_rx;
typedef struct {
    struct csl_rx *rx;
    cmf   *d;
    int    sh, primary, frame_syms, chunk, train;
    long   base;
    csl_burst *burst;
    int    strong_run, weak_run, frame_end_on;
    long   weak_from, weak_from_g, frame_end;   /* weak_from_g: RX index the weak run started at */
    double frame_snr;                /* the last frame's SNR, dB: the end rule's reference (CSL_END_DROP_DB) */
    double grid;
    double strong_db;
} csl_scan;

typedef struct {                     /* a tier-4 job */
    int    sc;                       /* scanner index that closed the burst */
    csl_burst *b;
    float *x; long nx, start;        /* the transmission's audio, padded on both sides by fs */
    int    pass, npass;
    cmf   *d;
    long   pos, off;
    csl_rec *got; int ngot, capgot;
    long   found_total;
    double t0;
} csl_job;

struct csl_rx {
    csl_cfg   c;
    int       node, nscan, sps_eff, head, frame_syms, hang_syms, end_syms, short_chunk, crc;
    long      lead_n, fed, bursts_n, tier4_runs, rescued;
    csl_scan  s[2];
    css_trk  *t;
    void     *tmem;
    size_t    tws;
    float    *zero;
    int       zcap;
    float    *aud; long aud_lo, aud_n, aud_cap;
    struct { long g0, g1; int n; unsigned char k[CSL_MAX_PKT + 2]; } dl[CSL_DELIV];
    int       ndl, dl0;
    long      fpre[CSL_FRAME_PRE];   /* preamble start of every frame either scanner read, a ring */
    int       nfpre;
    long      fend[CSL_FRAME_END];   /* RX index every frame either scanner read ended at, a ring ... */
    int       fend_sh[CSL_FRAME_END], nfend;   /* ... and the geometry that read it */
    struct { double sps; long t; int on; } peer[16], lastc;
    double    trk_x; int trk_on;
    csl_job  *jobs[8]; int njobs;
    int       gap, dead;             /* skip(): scanners are rebuilt at the next feed; dead = a rebuild failed */
    /* the receive rate: c.fs = fs / D.  The API counts device samples; everything inside counts receiver samples */
    int       D, dhalf;              /* device samples per receiver sample; the lowpass has 2 * dhalf + 1 taps */
    long      ofed;                  /* device samples fed or skipped */
    float    *dh, *dbuf, *dout;      /* the lowpass; device samples from stream index db0; receiver samples made */
    long      db0, dbn, dbcap, dk, doutcap;   /* dk: the next receiver sample, centred on device sample D * dk */
    csl_pkt_fn on_pkt;
    csl_log_fn on_log;
    void     *user;
    csl_stats st;
    /* the time budget, csl_rx_deadline: past dl_end, feeds and skips wait in a queue, whole and in order */
    double    dl_end;
    double  (*dl_now)(void);
    long      afed;                  /* device samples fed or skipped through the API, the queue included */
    float    *qx; long qxn, qxcap;   /* queued device samples */
    struct { long n, at; int tx, skip; } *qe;
    int       qe0, qen, qecap;       /* queued calls: qe[qe0 .. qen) */
    long      qpend;                 /* device samples queued, skips included */
    cmy_rx   *my;                    /* the M-ary receiver, when c.mary_bits; then no scanner, tracker or tier 4 */
};

static int rx_over(const csl_rx *r) { return r->dl_now && r->dl_end > 0.0 && r->dl_now() >= r->dl_end; }

/* a scanner stopped inside a rescan at the deadline: no new audio until it is resumed and done */
static int rx_yielded(const csl_rx *r)
{
    int k;
    for (k = 0; k < r->nscan; k++) if (cmf_yielded(r->s[k].d)) return 1;
    return 0;
}

static void rlog(csl_rx *r, const char *s) { if (r->on_log) r->on_log(r->user, s); }

static double rx_ppm(const csl_rx *r, double grid) { return grid > 0.0 ? (grid / r->sps_eff - 1.0) * 1e6 : 0.0; }

static double rx_seed(const csl_rx *r)
{
    long best_t = -1;
    double best = 0.0;
    int i;
    long maxage = (long)(CSL_SEED_MAX_S * r->c.fs);
    for (i = 0; i < 16; i++)
        if (r->peer[i].on && r->fed - r->peer[i].t < maxage && r->peer[i].t > best_t) { best_t = r->peer[i].t; best = r->peer[i].sps; }
    if (r->lastc.on && r->fed - r->lastc.t < maxage && r->lastc.t > best_t) { best_t = r->lastc.t; best = r->lastc.sps; }
    if (best_t >= 0) return best;
    if (r->trk_on) return r->sps_eff * (1.0 + r->trk_x * 1e-6);
    return 0.0;
}

/* ---- packets from chunk records (_packets / _gaps / _merge) */
static void rc_seq(csl_rec *rc, int raw)
{
    rc->raw = raw & 255; rc->seq = raw & (CSL_SEQ_LAST - 1); rc->last = (raw & CSL_SEQ_LAST) != 0;
}

/* the chunk that carries the last-chunk mark, or -1: the sender does not mark or that chunk was not read */
static int pk_last(const csl_pk *p)
{
    int i, l = -1;
    for (i = 0; i < p->nrecs; i++) if (p->recs[i]->last && p->recs[i]->seq > l) l = p->recs[i]->seq;
    return l;
}

static int pk_split(csl_rec *recs, int n, csl_pk *out, int maxp)
{
    int np = 0, i;
    for (i = 0; i < n; i++) {
        int s = recs[i].seq;
        csl_pk *p = np ? &out[np - 1] : 0;
        if (s < 0 || s >= CSL_MAX_CHUNKS) continue;
        if (!p || s == 0 || p->have[s] || s < p->maxs || pk_last(p) >= 0) {
            if (np == maxp) break;
            p = &out[np++];
            memset(p, 0, sizeof *p);
        }
        if (!p->have[s]) p->n++;
        p->have[s] = 1; p->r[s] = &recs[i];
        if (s > p->maxs) p->maxs = s;
        if (p->nrecs < CSL_MAX_CHUNKS) p->recs[p->nrecs++] = &recs[i];
    }
    return np;
}

static int pk_gaps(const csl_pk *p)
{
    int s, g = 0;
    if (!p->n) return 1;
    for (s = 0; s <= p->maxs; s++) if (!p->have[s]) g++;
    return g;
}

static int pk_merge(csl_pk *pk, int np, csl_pk *bt, int nb)
{
    int added = 0, i, j, s;
    for (i = 0; i < np; i++) {
        csl_pk *p = &pk[i], *best = 0;
        int score = -1;
        for (j = 0; j < nb; j++) {
            int same = 0, diff = 0;
            for (s = 0; s <= p->maxs; s++) {
                if (!p->have[s] || !bt[j].have[s]) continue;
                if (bt[j].r[s]->n == p->r[s]->n && !memcmp(bt[j].r[s]->data, p->r[s]->data, (size_t)p->r[s]->n)) same++;
                else diff++;
            }
            if (diff == 0 && same > score) { best = &bt[j]; score = same; }
        }
        if (!best) continue;
        for (s = 0; s <= best->maxs; s++)
            if (best->have[s] && !p->have[s]) {
                p->have[s] = 1; p->r[s] = best->r[s]; p->n++;
                if (s > p->maxs) p->maxs = s;
                if (p->nrecs < CSL_MAX_CHUNKS) p->recs[p->nrecs++] = best->r[s];
                added++;
            }
    }
    return added;
}

/* ---- delivery (_deliver) */
static int rx_covered(const csl_rx *r, long a0, long a1)
{
    long tol = (long)r->frame_syms * r->sps_eff;
    int i;
    for (i = 0; i < r->ndl; i++) if (r->dl[i].g1 >= a0 - tol && r->dl[i].g0 <= a1 + tol) return 1;
    return 0;
}

/* the chunk passed its CRC only through a rescue: flipped symbols, a refit, a previous-frame or tier 4
 * re-read.  Each rescue tries many readings, so its CRC-16 pass is far weaker evidence than a clean one. */
static int rec_rescued(const csl_rec *c) { return strcmp(c->source, "mf") && strcmp(c->source, "tier4_mf"); }

/* _misfits: drop rescued chunks whose arrival does not fit their number.  A packet's frames go out back to
 * back, so chunk s arrives s - r frame periods after chunk r; a clean chunk of the packet is the reference.
 * A rescue's false CRC pass on the next transmission's audio carries a number unrelated to its time. */
static void pk_drop_misfits(csl_rx *r, int sc, const csl_burst *b, csl_pk *p)
{
    const csl_rec *ref = 0, *c;
    double period = (double)r->s[sc].frame_syms * r->sps_eff, span;
    int i, j, s;
    char m[200];
    for (i = 0; i < p->nrecs && !ref; i++) if (!rec_rescued(p->recs[i])) ref = p->recs[i];
    if (!ref) return;
    for (i = 0; i < p->nrecs; ) {
        c = p->recs[i];
        span = (double)(c->seq - ref->seq) * period;
        if (!rec_rescued(c) || fabs((double)(c->g - ref->g) - span) <= period / 2 + 1e-3 * fabs(span)) { i++; continue; }
        s = c->seq;
        sprintf(m, "css mf[%s]: chunk %d via %.47s dropped: it arrived %.1fs into the transmission, off the packet's frame timing",
                sc ? "short" : "main", s, c->source, (double)(c->g - b->a0) / r->c.fs);
        rlog(r, m);
        for (j = i; j + 1 < p->nrecs; j++) p->recs[j] = p->recs[j + 1];
        p->nrecs--;
        if (s >= 0 && s < CSL_MAX_CHUNKS && p->have[s] && p->r[s] == c) {
            p->have[s] = 0; p->r[s] = 0; p->n--;
            p->maxs = 0;
            for (j = 0; j < CSL_MAX_CHUNKS; j++) if (p->have[j]) p->maxs = j;
        }
    }
}

/* Live CRC failures of b whose frame ended in (lo, hi] and that no frame accounts for.  A frame read by either
 * scanner whose preamble starts inside a failed frame's span is what the failed read was: a header-only frame read
 * through the main geometry, which locks on the same preamble, or the real frame the decoder found in a lost
 * frame's window.  The frame before it ends where it starts and the frame after it starts after it ends, so
 * neither counts.  Failures past CSL_MAX_ERRS have no position and always count. */
static int b_errors(const csl_rx *r, const csl_burst *b, long lo, long hi)
{
    long m = 3L * r->sps_eff;
    int i, q, n = b->errors - b->neg, nf = r->nfpre < CSL_FRAME_PRE ? r->nfpre : CSL_FRAME_PRE;
    if (n < 0) n = 0;
    for (i = 0; i < b->neg; i++) {
        int seen = 0;
        if (b->eg[i] <= lo || b->eg[i] > hi) continue;
        for (q = 0; q < nf && !seen; q++) if (r->fpre[q] >= b->epre[i] - m && r->fpre[q] <= b->eg[i] - m) seen = 1;
        if (!seen) n++;
    }
    return n;
}

static void rx_deliver(csl_rx *r, int sc, const csl_burst *b, csl_pk *p)
{
    unsigned char raw[CSL_MAX_PKT + 260];
    int n = 0, s, i, gaps, unresolved, rescued = 0;
    long g0 = 0, g1 = 0, tol = (long)r->frame_syms * r->sps_eff;
    double snr = 0.0, grid;
    csl_packet pk;
    char m[300];
    pk_drop_misfits(r, sc, b, p);
    if (!p->n) return;
    gaps = pk_gaps(p);
    for (i = 0; i < p->nrecs; i++) if (rec_rescued(p->recs[i])) rescued = 1;
    if (gaps) {
        if (r->s[sc].primary) {
            int k = 0;
            sprintf(m, "css mf[main]: tier5 packet lost: chunks ");
            for (s = 0; s <= p->maxs && k < 12; s++) if (!p->have[s]) { sprintf(m + strlen(m), "%s%d", k ? "," : "", s); k++; }
            sprintf(m + strlen(m), " missing of 0..%d", p->maxs);
            rlog(r, m);
        }
        return;
    }
    if (r->c.last_flag && pk_last(p) < 0) {
        /* the network marks last chunks, so a packet without one was cut: its sender was still on the air */
        if (r->s[sc].primary) {
            sprintf(m, "css mf[main]: tier5 packet cut: chunks 0..%d read, no last-chunk mark", p->maxs);
            rlog(r, m);
        }
        return;
    }
    for (s = 0; s <= p->maxs; s++) {
        const csl_rec *c = p->r[s];
        int len = c->n;
        unsigned char tmp[260];
        memcpy(tmp, c->data, (size_t)len);
        if (r->short_chunk && !r->c.short_crc && p->n == 1 && len > r->short_chunk + r->crc) {
            /* _unpad_short: a header-only frame read through the main geometry.  The bytes after its CRC
             * are zero, or anything when a rescue passed the chunk: the rescue tries many readings of the
             * noise after the short frame, and a valid short frame at its head is that short frame. */
            int nn = r->short_chunk, k = r->crc, z = 1, q;
            for (q = nn + k; q < len; q++) if (tmp[q]) z = 0;
            if (z || rescued) {
                unsigned char h[260];
                unsigned long crc;
                int match = 1;
                h[0] = (unsigned char)c->raw; memcpy(h + 1, tmp, (size_t)nn);
                crc = k == 2 ? (unsigned long)css_crc16(h, nn + 1) : css_crc32(h, nn + 1);
                for (q = 0; q < k; q++) if (tmp[nn + q] != (unsigned char)((crc >> (8 * (k - 1 - q))) & 0xFF)) match = 0;
                if (match) len = nn;
            }
        }
        if (n + len > (int)sizeof raw) break;
        memcpy(raw + n, tmp, (size_t)len); n += len;
    }
    while (n > 2 && raw[n - 1] == 0) n--;     /* padding only: never the 2-byte header (a BEACON seq 0 ends in 0x00) */
    if (n < 2) {
        if (r->s[sc].primary) { sprintf(m, "css mf[%s]: %d chunk(s) did not form a packet", sc ? "short" : "main", p->n); rlog(r, m); }
        return;
    }
    if (n > CSL_MAX_PKT + 2) n = CSL_MAX_PKT + 2;
    for (i = 0; i < p->nrecs; i++) {
        if (!i || p->recs[i]->g < g0) g0 = p->recs[i]->g;
        if (!i || p->recs[i]->g > g1) g1 = p->recs[i]->g;
        snr += p->recs[i]->snr;
    }
    if (!p->nrecs) { g0 = b->a0; g1 = b->a1; }
    for (i = 0; i < r->ndl; i++)
        if (r->dl[i].n == n && !memcmp(r->dl[i].k, raw, (size_t)n) && r->dl[i].g1 >= g0 - tol && r->dl[i].g0 <= g1 + tol) return;
    {
        int slot = r->ndl < CSL_DELIV ? r->ndl++ : (r->dl0++ % CSL_DELIV);
        r->dl[slot].g0 = g0; r->dl[slot].g1 = g1; r->dl[slot].n = n; memcpy(r->dl[slot].k, raw, (size_t)n);
    }
    /* a live CRC failure tier 4 did not make up for may be this packet's trailing chunk (no gap shows it): only a
       failure where that chunk would be, a frame period after the packet's last chunk, marks it */
    unresolved = r->s[sc].primary ? b_errors(r, b, g1, g1 + tol + 3L * r->sps_eff) - b->tier4_added : 0;
    if (unresolved < 0) unresolved = 0;
    snr = p->nrecs ? snr / p->nrecs : 0.0;
    grid = p->nrecs && p->recs[p->nrecs - 1]->grid > 0.0 ? p->recs[p->nrecs - 1]->grid : b->grid;
    memset(&pk, 0, sizeof pk);
    pk.src = raw[0] >> 4; pk.dst = raw[0] & 15; pk.type = raw[1] >> 4; pk.seq = raw[1] & 15;
    pk.len = n - 2; memcpy(pk.data, raw + 2, (size_t)pk.len); pk.data[pk.len < CSL_MAX_PKT ? pk.len : CSL_MAX_PKT - 1] = 0;
    pk.frames = p->nrecs; pk.errored = unresolved; pk.snr_db = snr; pk.sync_score = 1.0; pk.decoder = sc;
    pk.abs_end = g1 * r->D; pk.rs_errors = 0;
    if (grid > 0.0) {
        pk.have_ppm = 1; pk.ppm = ((double)r->sps_eff / grid - 1.0) * 1e6;      /* the sender fast = positive */
        r->st.have_peer_ppm = 1; r->st.peer_ppm = pk.ppm;
        if (pk.src != r->node) { r->peer[pk.src & 15].sps = grid; r->peer[pk.src & 15].t = r->fed; r->peer[pk.src & 15].on = 1; }
    }
    {
        int nl = 0, nt3 = 0, nt4 = 0, np = 0;
        for (i = 0; i < p->nrecs; i++) {
            const char *so = p->recs[i]->source;
            if (!strncmp(so, "tier4", 5)) nt4++; else if (strstr(so, "prev")) np++; else if (strcmp(so, "mf")) nt3++; else nl++;
        }
        sprintf(m, "css rx src=%d seq=%d %s ok=%d snr=%.1fdB frames=%d/%derr grid %+.1f ppm via live %d tier3 %d prev %d tier4 %d [%s] %dB",
                pk.src, pk.seq, csl_type_name(pk.type), unresolved == 0, snr, pk.frames, unresolved, rx_ppm(r, grid), nl, nt3, np, nt4,
                sc ? "short" : "main", n);
        rlog(r, m);
    }
    r->st.packets++;
    if (r->on_pkt) r->on_pkt(r->user, &pk);
}

/* ---- tier 4 (_tier4 / _finish), a slice at a time */
static void job_free(csl_job *j)
{
    if (!j) return;
    cmf_free(j->d);
    if (j->b) free(j->b->recs);
    free(j->b); free(j->x); free(j->got); free(j);
}

static void b_add(csl_burst *b, const csl_rec *rc)
{
    if (b->nrec == b->caprec) {
        int nc = b->caprec ? 2 * b->caprec : 8;
        csl_rec *q = (csl_rec *)realloc(b->recs, sizeof(csl_rec) * (size_t)nc);
        if (!q) return;
        b->recs = q; b->caprec = nc;
    }
    b->recs[b->nrec++] = *rc;
}

/* a tier-4 chunk joins the burst in stream order (by RX index), so the chunk-number split sees one packet */
static void b_insert(csl_burst *b, const csl_rec *rc)
{
    int i;
    b_add(b, rc);
    if (b->nrec < 2 || b->recs[b->nrec - 1].seq != rc->seq) return;
    for (i = b->nrec - 1; i > 0 && b->recs[i - 1].g > b->recs[i].g; i--) {
        csl_rec t = b->recs[i - 1];
        b->recs[i - 1] = b->recs[i]; b->recs[i] = t;
    }
}

static void finish(csl_rx *r, csl_job *j, int tier4_done)
{
    csl_pk *pk = (csl_pk *)calloc(16, sizeof(csl_pk));
    int np, i;
    char m[200];
    csl_burst *b = j->b;
    if (!pk) return;
    np = pk_split(b->recs, b->nrec, pk, 16);
    if (tier4_done) {
        sprintf(m, "css mf[%s]: tier4 re-scan of %.0fs: %ld chunk(s) read, live had %d, %d failed live, %d added",
                j->sc ? "short" : "main", (double)j->nx / r->c.fs, j->found_total, b->nrec - b->tier4_added, b->errors, b->tier4_added);
        rlog(r, m);
    }
    for (i = 0; i < np; i++) rx_deliver(r, j->sc, b, &pk[i]);
    if (!np && j->x && !rx_covered(r, b->a0, b->a1)) {
        sprintf(m, "css mf[%s]: transmission %.1fs, %d strong symbols, %d preamble(s): no chunks decoded (tier 5)",
                j->sc ? "short" : "main", (double)(b->a1 - b->a0) / r->c.fs, b->strong, b->preambles);
        rlog(r, m);
    }
    free(pk);
}

static void job_frame(void *u, const cmf_frame *f)
{
    csl_job *j = (csl_job *)u;
    csl_rec rc;
    if (j->ngot == j->capgot) {
        int nc = j->capgot ? 2 * j->capgot : 16;
        csl_rec *q = (csl_rec *)realloc(j->got, sizeof(csl_rec) * (size_t)nc);
        if (!q) return;
        j->got = q; j->capgot = nc;
    }
    memset(&rc, 0, sizeof rc);
    rc_seq(&rc, f->seq); rc.n = f->ndata > 256 ? 256 : f->ndata; memcpy(rc.data, f->data, (size_t)rc.n);
    rc.g = j->off + f->at_sample; rc.snr = f->snr_db; rc.grid = f->grid_sps;
    sprintf(rc.source, "tier4_%.40s", f->source);
    j->got[j->ngot++] = rc;
}

static int job_start_pass(csl_rx *r, csl_job *j)
{
    cmf_cfg mc;
    cmf_cb cb;
    char err[160];
    int geo = j->pass / 2, shift = j->pass % 2, sh = geo == 0 ? 0 : 1;
    if (csl_mf_cfg(&r->c, sh, &mc) != 0) return -1;
    mc.seed_sps = j->b->grid > 0.0 ? j->b->grid : rx_seed(r);
    mc.min_snr_db = r->s[geo < r->nscan ? geo : 0].strong_db;     /* the filter's own floor, measured once per geometry */
    memset(&cb, 0, sizeof cb);
    cb.user = j; cb.on_frame = job_frame;
    j->d = cmf_new(&mc, &cb, err, sizeof err);
    if (!j->d) return -1;
    cmf_deadline(j->d, r->dl_end, r->dl_now);
    j->ngot = 0; j->pos = 0;
    j->off = j->start - r->c.fs - (shift ? r->sps_eff / 2 : 0);
    if (shift) {
        float *z = (float *)calloc((size_t)(r->sps_eff / 2), sizeof(float));
        if (z) { cmf_push(j->d, z, r->sps_eff / 2); free(z); }
    }
    return 0;
}

/* one pass ended: merge, decide whether another is worth it.  1 = the job is done */
static int job_pass_done(const csl_rx *r, csl_job *j)
{
    csl_pk *pk = (csl_pk *)calloc(32, sizeof(csl_pk)), *bt;
    int np, nb, i, done = 0, gaps = 0;
    csl_burst *b = j->b;
    if (!pk) return 1;
    bt = pk + 16;
    j->found_total += j->ngot;
    np = pk_split(b->recs, b->nrec, pk, 16);
    if (!np) {
        if (j->ngot) {
            for (i = 0; i < j->ngot; i++) b_add(b, &j->got[i]);
            b->tier4_added += j->ngot;
            done = 1;
        }
    } else {
        int added, s, nadd = 0;
        const csl_rec *add[CSL_MAX_CHUNKS];
        nb = pk_split(j->got, j->ngot, bt, 16);
        added = pk_merge(pk, np, bt, nb);
        /* the merged chunks are the ones that now point into this pass's records: copy them into the burst */
        for (i = 0; i < np; i++)
            for (s = 0; s <= pk[i].maxs; s++)
                if (pk[i].have[s] && pk[i].r[s] >= j->got && pk[i].r[s] < j->got + j->ngot && nadd < CSL_MAX_CHUNKS)
                    add[nadd++] = pk[i].r[s];
        for (i = 0; i < nadd; i++) b_insert(b, add[i]);
        b->tier4_added += added;
        np = pk_split(b->recs, b->nrec, pk, 16);
        for (i = 0; i < np; i++) gaps += pk_gaps(&pk[i]);
        if (!gaps && b->tier4_added >= b_errors(r, b, LONG_MIN, LONG_MAX)) done = 1;
    }
    free(pk);
    cmf_free(j->d); j->d = 0;
    j->pass++;
    return done || j->pass >= j->npass;
}

/* run queued tier-4 work for up to budget samples of decoding; past the deadline, one symbol block a call */
static void jobs_run(csl_rx *r, long budget)
{
    if (r->njobs && rx_over(r) && budget > r->sps_eff) budget = r->sps_eff;
    while (r->njobs && budget > 0) {
        csl_job *j = r->jobs[0];
        if (!j->d && job_start_pass(r, j) != 0) j->pass = j->npass;
        if (j->d && cmf_yielded(j->d)) {      /* finish its rescan before it gets more audio */
            cmf_resume(j->d);
            budget -= r->sps_eff;
            if (cmf_yielded(j->d)) return;
            continue;
        }
        if (j->d) {
            long k = j->nx - j->pos;
            if (k > budget) k = budget;
            if (k > 0) { cmf_push(j->d, j->x + j->pos, k); j->pos += k; budget -= k; }
            if (j->pos < j->nx) continue;
            cmf_flush(j->d);
            if (!job_pass_done(r, j)) continue;
        }
        finish(r, j, 1);
        memmove(r->jobs, r->jobs + 1, sizeof(csl_job *) * (size_t)(r->njobs - 1));
        r->njobs--;
        job_free(j);
    }
}

static int want_tier4(const csl_rx *r, const csl_burst *b)
{
    csl_pk *pk = (csl_pk *)calloc(16, sizeof(csl_pk));
    int np, i, w = 0;
    long expected = b->strong / (r->frame_syms > 1 ? r->frame_syms : 1);
    if (!pk) return 0;
    np = pk_split(b->recs, b->nrec, pk, 16);
    if (b_errors(r, b, LONG_MIN, LONG_MAX)) w = 1;
    for (i = 0; i < np; i++) if (pk_gaps(&pk[i])) w = 1;
    if (!w) {
        if (!np) w = b->preambles > 0 || b->strong >= r->head;
        else w = b->nrec < expected;
    }
    free(pk);
    return w;
}

static void burst_done(csl_rx *r, int sc, csl_burst *b)
{
    csl_scan *s = &r->s[sc];
    csl_job *j = (csl_job *)calloc(1, sizeof(csl_job));
    int t4;
    if (!j) { free(b->recs); free(b); return; }
    j->sc = sc; j->b = b;
    if (b->grid > 0.0 && s->primary) { r->lastc.sps = b->grid; r->lastc.t = r->fed; r->lastc.on = 1; }
    t4 = s->primary && want_tier4(r, b);
    if (t4) {
        long a0 = b->a0, a1 = b->a1 + r->sps_eff, i, k;
        if (a0 < r->aud_lo) a0 = r->aud_lo;
        if (a1 > r->aud_lo + r->aud_n) a1 = r->aud_lo + r->aud_n;
        if (a1 > a0) {
            j->nx = (a1 - a0) + 2L * r->c.fs;
            j->x = (float *)calloc((size_t)j->nx, sizeof(float));
            if (j->x) {
                for (i = a0, k = r->c.fs; i < a1; i++, k++) j->x[k] = r->aud[i - r->aud_lo];
                j->start = a0;
            }
        }
    }
    if (j->x) {
        csl_pk *pk = (csl_pk *)calloc(16, sizeof(csl_pk));
        int np = pk ? pk_split(b->recs, b->nrec, pk, 16) : 0;
        free(pk);
        if (!np && rx_covered(r, b->a0, b->a1)) { free(j->x); j->x = 0; j->nx = 0; }
    }
    if (j->x && r->njobs < 8) {
        j->npass = 2 * r->nscan;
        r->tier4_runs++; r->st.tier4++;
        r->jobs[r->njobs++] = j;
        return;
    }
    finish(r, j, 0);
    job_free(j);
}

/* ---- scanner hooks (css_longrx._Scanner) */
static csl_burst *sc_open(csl_scan *s, long abs_)
{
    csl_rx *r = s->rx;
    if (!s->burst) {
        long a0 = s->base + abs_ - r->lead_n;
        s->burst = (csl_burst *)calloc(1, sizeof(csl_burst));
        if (!s->burst) return 0;
        r->bursts_n++; r->st.bursts++;
        s->burst->n_id = (int)r->bursts_n;
        s->burst->a0 = a0 > 0 ? a0 : 0; s->burst->a1 = s->burst->a0;
        if (s->primary) {
            char m[120];
            sprintf(m, "css rx: chirps found, grid %+.0f ppm", rx_ppm(r, s->grid));
            rlog(r, m);
        }
    }
    return s->burst;
}

static void sc_close(csl_scan *s, long abs_)
{
    csl_burst *b = s->burst;
    if (!b) return;
    b->a1 = s->base + abs_;
    s->burst = 0;
    s->frame_end_on = 0;
    burst_done(s->rx, (int)(s - s->rx->s), b);
}

/* a frame read by the other geometry's scanner ended within 3 symbols of RX index g */
static int other_frame_ended(const csl_rx *r, int sh, long g)
{
    long m = 3L * r->sps_eff;
    int i, n = r->nfend < CSL_FRAME_END ? r->nfend : CSL_FRAME_END;
    for (i = 0; i < n; i++)
        if (r->fend_sh[i] != sh && r->fend[i] >= g - m && r->fend[i] <= g + m) return 1;
    return 0;
}

static int sc_ended(csl_scan *s, const cmf_sym *y)
{
    csl_rx *r = s->rx;
    if (s->weak_run >= r->hang_syms + s->frame_syms) return 1;
    /* the other geometry read a frame that ended where these weak symbols began: that frame was the
       transmission's last, read here through this geometry's layout (an ACK sent right behind a DATA keeps
       the main scanner collecting a frame far longer than the ACK, never in reach of the rule below) */
    if (s->weak_run >= r->end_syms && other_frame_ended(r, s->sh, s->weak_from_g)) return 1;
    if (!s->frame_end_on) return s->burst->preambles == 0;
    return y->state != CMF_COLLECT && s->weak_from - s->frame_end <= 2 && s->weak_run >= r->end_syms;
}

static void sc_symbol(void *u, const cmf_sym *y)
{
    csl_scan *s = (csl_scan *)u;
    csl_rx *r = s->rx;
    s->grid = y->grid_sps;
    if (y->strong && !(s->frame_end_on && y->snr_db < s->frame_snr - CSL_END_DROP_DB)) {
        s->strong_run++; s->weak_run = 0;
        if (!s->burst && s->strong_run >= 2) sc_open(s, y->abs - (long)r->sps_eff);
        if (s->burst) { s->burst->strong++; s->burst->grid = y->grid_sps; }
    } else {
        s->strong_run = 0; s->weak_run++;
        if (s->weak_run == 1) { s->weak_from = y->sym; s->weak_from_g = s->base + y->abs; }
        if (s->burst && s->weak_run >= r->hang_syms && sc_ended(s, y)) sc_close(s, y->abs);
    }
    if (s->primary) r->st.synced = s->burst != 0 && y->strong;
}

static void sc_event(void *u, const cmf_ev *e)
{
    csl_scan *s = (csl_scan *)u;
    csl_rx *r = s->rx;
    char m[200];
    csl_burst *b;
    switch (e->kind) {
    case CMF_EV_PREAMBLE:
        b = sc_open(s, e->abs);
        if (b) b->preambles++;
        if (s->primary) { r->st.syncs++; r->st.last_sync_score = 1.0; }
        break;
    case CMF_EV_FRAME:
        s->frame_end_on = 1; s->frame_end = e->end_sym; s->frame_snr = e->snr_db;
        break;
    case CMF_EV_FRAME_ERROR:
        s->frame_end_on = 1; s->frame_end = e->end_sym; s->frame_snr = e->snr_db;
        if (!strcmp(e->how, "alias")) break;      /* a short frame read through this geometry: the short scanner has it */
        if (s->burst) {
            csl_burst *eb = s->burst;
            if (eb->neg < CSL_MAX_ERRS) {
                eb->eg[eb->neg] = s->base + e->abs;
                eb->epre[eb->neg] = s->base + e->abs - (long)(s->frame_syms - s->train) * r->sps_eff;
                eb->neg++;
            }
            eb->errors++;
        }
        if (s->primary) r->st.frame_errors++;
        break;
    case CMF_EV_RESCAN:
        if (s->burst) { if (e->ok) s->burst->rescue_ok++; else s->burst->rescue_lost++; }
        if (s->primary && e->ok) { r->rescued++; r->st.rescued++; sprintf(m, "css rx: tier3 rescan recovered chunk (%s)", e->how); rlog(r, m); }
        break;
    case CMF_EV_RELOCK:
        if (s->primary) r->st.relocks++;
        break;
    default: break;
    }
}

static void sc_frame(void *u, const cmf_frame *f)
{
    csl_scan *s = (csl_scan *)u;
    csl_rx *r = s->rx;
    csl_rec rc;
    csl_burst *b;
    char m[260];
    memset(&rc, 0, sizeof rc);
    rc_seq(&rc, f->seq); rc.n = f->ndata > 256 ? 256 : f->ndata; memcpy(rc.data, f->data, (size_t)rc.n);
    rc.g = s->base + f->at_sample; rc.snr = f->snr_db; rc.grid = f->grid_sps; rc.src_short = s->sh;
    r->fpre[r->nfpre++ % CSL_FRAME_PRE] = rc.g - (long)(s->frame_syms - s->train) * r->sps_eff;
    r->fend[r->nfend % CSL_FRAME_END] = rc.g; r->fend_sh[r->nfend % CSL_FRAME_END] = s->sh;
    if (++r->nfend >= 2 * CSL_FRAME_END) r->nfend -= CSL_FRAME_END;
    sprintf(rc.source, "%.47s", f->source);
    if (s->primary && rc.seq == 0 && s->burst && s->burst->nrec > 0) {
        /* chunk 0 starts a packet, so the chunks the open transmission holds are whole packets: close it where
           this frame began and open a new one for this packet.  Packets aired back to back with short gaps, a CSS
           broadcast stream, never show hang_s of weak symbols in a row and would stay one transmission. */
        long start = f->at_sample - (long)s->frame_syms * r->sps_eff;
        int moved = s->burst->strong < s->frame_syms ? s->burst->strong : s->frame_syms;   /* this frame's, counted before it read */
        if (start < s->burst->a0 - s->base) start = s->burst->a0 - s->base;
        s->burst->strong -= moved;
        sc_close(s, start);
        b = sc_open(s, start);
        if (b) b->strong += moved;
    } else
        b = sc_open(s, f->at_sample);
    if (!b) return;
    b_add(b, &rc);
    if (s->primary) r->st.frames++;
    sprintf(m, "css rx chunk %d [%s] via %s snr=%.1fdB grid %+.1f ppm doubt=%d", rc.seq, s->sh ? "short" : "main", f->source,
            f->snr_db, rx_ppm(r, f->grid_sps), f->doubt);
    rlog(r, m);
    if (s->primary && rc.last) {
        /* the marked last chunk completes its packet: hand it up now, not at the end of the transmission.
           The burst keeps the chunks; delivering them again at close is a duplicate the registry drops. */
        csl_pk *pk = (csl_pk *)calloc(16, sizeof(csl_pk));
        int np = pk ? pk_split(b->recs, b->nrec, pk, 16) : 0;
        if (np && !pk_gaps(&pk[np - 1])) rx_deliver(r, 0, b, &pk[np - 1]);
        free(pk);
    }
    if (!s->primary && rc.seq == 0) {
        /* a header-only frame is a whole packet: hand it up now, not at the end of the transmission */
        csl_pk p;
        memset(&p, 0, sizeof p);
        p.have[0] = 1; p.r[0] = &b->recs[b->nrec - 1]; p.n = 1; p.maxs = 0; p.recs[0] = p.r[0]; p.nrecs = 1;
        rx_deliver(r, 1, b, &p);
    }
}

static void sc_log(void *u, int level, const char *str)
{
    csl_scan *s = (csl_scan *)u;
    char m[700];
#ifndef CSL_LOG_ALL                  /* defined: every level from every scanner, for regress/css_rx_bench.py */
    if (level != 0 || !s->primary) return;
#endif
    sprintf(m, "css mf[%s]: %.600s", s->sh ? "short" : "main", str);
    rlog(s->rx, m);
}

/* ---- tracker */
static void cb_chirp(void *u, const css_trk_chirp *c)
{
    csl_rx *r = (csl_rx *)u;
    if (c->label == CSS_TRK_OWN) r->st.own++;
    else if (c->label == CSS_TRK_PEER) r->st.peer++;
    else if (c->label == CSS_TRK_ECHO) r->st.echo++;
    else r->st.unknown++;
}

static void cb_trk(void *u, int kind, long abs, int a, int b, double x, double y)
{
    csl_rx *r = (csl_rx *)u;
    char s[200];
    (void)abs;
    s[0] = 0;
    switch (kind) {
    case CSS_TRK_EV_LOCK: r->trk_x = x; r->trk_on = 1; sprintf(s, "css pll: grid %d locked, %+.0f ppm (sender vs our clock)", a, -x); break;
    case CSS_TRK_EV_LOST: sprintf(s, "css pll: grid %d lost after %d chirps", a, b); break;
    case CSS_TRK_EV_PHASE_STEP: sprintf(s, "css pll: grid %d phase step %+.0f smp (%+.2f ms)", a, x, y * 1e3); break;
    case CSS_TRK_EV_COLLISION: sprintf(s, "css pll: COLLISION grids %d and %d (%+.1f dB)", a, b, x); break;
    case CSS_TRK_EV_ECHO: sprintf(s, "css pll: grid %d is an echo of grid %d: %.1f ms, %+.1f dB", a, b, x * 1e3, y); break;
    case CSS_TRK_EV_OWN_LAG: r->st.own_lag_s = x; sprintf(s, "css pll: our own chirps return after %.1f ms", x * 1e3); break;
    case CSS_TRK_EV_PEER: sprintf(s, "css pll: grid %d is node %d", a, b); break;
    case CSS_TRK_EV_BUSY: sprintf(s, "css pll: carrier %s (score %.3f)", a ? "BUSY" : "idle", x); break;
    default: break;
    }
    if (s[0]) rlog(r, s);
}

/* ---- construction / feeding */
static int sc_init(csl_rx *r, int k, int sh, char *err, int errlen)
{
    csl_scan *s = &r->s[k];
    cmf_cfg mc;
    cmf_cb cb;
    memset(s, 0, sizeof *s);
    s->rx = r; s->sh = sh; s->primary = k == 0; s->base = r->fed;
    if (csl_mf_cfg(&r->c, sh, &mc) != 0) { sprintf(err, "%.*s", errlen - 1, "css rx: bad geometry"); return -1; }
    mc.seed_sps = rx_seed(r);
    if (k > 0) mc.min_snr_db = r->s[0].strong_db;   /* the same filter (sps, track, segments): its floor once */
    s->frame_syms = mc.train + mc.npre + mc.g.frame_symbols;
    s->train = mc.train;
    s->chunk = mc.g.chunk_size;
    memset(&cb, 0, sizeof cb);
    cb.user = s; cb.on_symbol = sc_symbol; cb.on_event = sc_event; cb.on_frame = sc_frame; cb.on_log = sc_log;
    s->d = cmf_new(&mc, &cb, err, errlen);
    if (!s->d) return -1;
    cmf_deadline(s->d, r->dl_end, r->dl_now);
    s->strong_db = cmf_strong_db(s->d);
    return 0;
}

/* D for c->rx_fs: fs a whole multiple of it, the band below its Nyquist with HSD_MIN_TW_HZ to spare, and the symbol
   and its gap whole receiver samples, so the grids keep their rate.  1 = the device rate; why goes to msg, else "" */
static int rx_decim(const csl_cfg *c, char *msg)
{
    csl_cfg ci;
    int D;
    msg[0] = 0;
    if (c->rx_fs <= 0 || c->rx_fs >= c->fs) return 1;
    ci = *c; ci.fs = c->rx_fs;
    D = c->fs / c->rx_fs;
    if (c->fs % c->rx_fs) sprintf(msg, "css rx: %d Hz is not a whole fraction of %d Hz: receiving at %d Hz", c->rx_fs, c->fs, c->fs);
    else if ((double)c->rx_fs - 2.0 * c->f_max < HSD_MIN_TW_HZ)
        sprintf(msg, "css rx: the band reaches %.0f Hz, too close to %d Hz / 2: receiving at %d Hz", c->f_max, c->rx_fs, c->fs);
    else if (csl_sps(c) != D * csl_sps(&ci) || csl_gap(c) != D * csl_gap(&ci) || csl_sps(&ci) < 64)
        sprintf(msg, "css rx: a %.4g s symbol is not whole samples at %d Hz: receiving at %d Hz", c->dur, c->rx_fs, c->fs);
    else return D;
    return 1;
}

/* an M-ary packet: the same csl_packet as a binary one, read in one frame */
static void my_pkt(void *u, const cmy_pkt *p)
{
    csl_rx *r = (csl_rx *)u;
    csl_packet pk;
    char m[200];
    if (p->n < 2) return;
    memset(&pk, 0, sizeof pk);
    pk.src = p->data[0] >> 4; pk.dst = p->data[0] & 15; pk.type = p->data[1] >> 4; pk.seq = p->data[1] & 15;
    pk.len = p->n - 2 < CSL_MAX_PKT ? p->n - 2 : CSL_MAX_PKT - 1;
    memcpy(pk.data, p->data + 2, (size_t)pk.len); pk.data[pk.len] = 0;
    pk.frames = 1; pk.snr_db = p->snr_db; pk.sync_score = 1.0; pk.rs_errors = p->rs_fixed; pk.abs_end = p->at_end;
    pk.have_ppm = 1; pk.ppm = p->clock_ppm;                                   /* the sender fast = positive */
    r->st.have_peer_ppm = 1; r->st.peer_ppm = pk.ppm;
    sprintf(m, "css rx src=%d seq=%d %s ok=1 snr=%.1fdB M-ary, offset %+.1f Hz, RS fixed %d, %dB, tier %d, clock %+.1f ppm", pk.src, pk.seq,
            csl_type_name(pk.type), p->snr_db, p->cfo_hz, p->rs_fixed, p->n, p->tier, p->clock_ppm);
    rlog(r, m);
    r->st.packets++; r->st.frames++;
    if (r->on_pkt) r->on_pkt(r->user, &pk);
}
static void my_log(void *u, const char *s) { rlog((csl_rx *)u, s); }

csl_rx *csl_rx_new(const csl_cfg *c, int node_id, csl_pkt_fn on_pkt, csl_log_fn on_log, void *user, char *err, int errlen)
{
    csl_rx *r = (csl_rx *)calloc(1, sizeof(csl_rx));
    css_trk_cfg tc;
    css_trk_cb tb;
    css_enc_cfg g;
    char m[300];
    csl_cfg ci;
    if (!r) { sprintf(err, "%.*s", errlen - 1, "css rx: out of memory"); return 0; }
    r->on_log = on_log; r->user = user;
    if (c->mary_bits > 0) {
        cmy_cfg mc;
        cmy_cb cb;
        csl_mary_cfg(c, &mc);
        cb.user = r; cb.on_pkt = my_pkt; cb.on_log = my_log;
        r->c = *c; r->node = node_id; r->on_pkt = on_pkt; r->D = 1; r->sps_eff = csl_sps(c);
        r->my = cmy_rx_new(&mc, &cb, err, errlen);
        if (!r->my) { free(r); return 0; }
        return r;
    }
    r->D = rx_decim(c, m);
    if (m[0]) rlog(r, m);
    ci = *c;
    if (r->D > 1) {
        hsd h;
        int j;
        ci.fs = c->fs / r->D;
        if (hsd_init(&h, r->D, c->fs, c->f_max, r->D) != 0) { sprintf(err, "%.*s", errlen - 1, "css rx: out of memory"); free(r); return 0; }
        r->dhalf = h.half;
        r->dh = (float *)malloc(sizeof(float) * (size_t)(2 * h.half + 1));
        r->dbcap = 2L * h.half + 8L * c->fs / 20;
        r->dbuf = (float *)calloc((size_t)r->dbcap, sizeof(float));
        if (!r->dh || !r->dbuf) { hsd_free(&h); free(r->dh); free(r->dbuf); free(r); sprintf(err, "%.*s", errlen - 1, "css rx: out of memory"); return 0; }
        for (j = 0; j < 2 * h.half + 1; j++) r->dh[j] = (float)h.h[j];
        hsd_free(&h);
        r->db0 = -r->dhalf; r->dbn = r->dhalf;          /* silence before the stream */
    }
    c = &ci;
    r->c = *c; r->node = node_id; r->on_pkt = on_pkt; r->on_log = on_log; r->user = user;
    if (csl_geom(c, 0, &g) != 0 || csl_sps(c) < 64) { sprintf(err, "%.*s", errlen - 1, "css rx: bad geometry"); free(r->dh); free(r->dbuf); free(r); return 0; }
    r->sps_eff = csl_sps_eff(c);
    r->crc = c->crc;
    r->head = csl_training(c->dur) + CSL_NPRE;
    r->frame_syms = r->head + g.frame_symbols;
    r->hang_syms = (int)ceil(c->hang_s * c->fs / r->sps_eff); if (r->hang_syms < 3) r->hang_syms = 3;
    r->end_syms = r->hang_syms > csl_training(c->dur) ? r->hang_syms : csl_training(c->dur);
    r->lead_n = (long)(r->head + 2) * r->sps_eff + c->fs / 2;
    if (sc_init(r, 0, 0, err, errlen) != 0) { free(r->dh); free(r->dbuf); free(r); return 0; }
    r->nscan = 1;
    if (c->short_frames && c->chunk > 2) {
        if (sc_init(r, 1, 1, err, errlen) == 0) { r->nscan = 2; r->short_chunk = 2; cmf_twin(r->s[1].d, r->s[0].d); }
    }
    css_trk_defaults(&tc, c->fs, c->dur, c->f_min, c->f_max, csl_sps(c) ? (double)csl_gap(c) / csl_sps(c) : 0.0);
    r->tws = css_trk_workspace(&tc);
    r->tmem = r->tws ? malloc(r->tws) : 0;
    memset(&tb, 0, sizeof tb);
    tb.user = r; tb.on_chirp = cb_chirp; tb.on_event = cb_trk;
    if (!r->tmem || css_trk_init(&r->t, r->tmem, r->tws, &tc, &tb) != 0) { free(r->tmem); r->tmem = 0; r->t = 0; }
    r->st.workspace = cmf_bytes(r->s[0].d) + (r->nscan > 1 ? cmf_bytes(r->s[1].d) : 0) + r->tws;
    sprintf(m, "css rx: continuous multi-tier MF receiver (tiers 1-5, no level gate) at %d Hz on %d geometr%s + chirp tracker, sps_eff=%d, "
            "frame %.1fs, end after %d weak symbols, strong >= %.1f dB", c->fs, r->nscan, r->nscan == 1 ? "y" : "ies", r->sps_eff,
            (double)r->frame_syms * r->sps_eff / c->fs, r->end_syms, r->s[0].strong_db);
    rlog(r, m);
    return r;
}

void csl_rx_free(csl_rx *r)
{
    int i;
    if (!r) return;
    for (i = 0; i < r->nscan; i++) {
        cmf_free(r->s[i].d);
        if (r->s[i].burst) { free(r->s[i].burst->recs); free(r->s[i].burst); }
    }
    for (i = 0; i < r->njobs; i++) job_free(r->jobs[i]);
    cmy_rx_free(r->my);
    free(r->tmem); free(r->zero); free(r->aud); free(r->dh); free(r->dbuf); free(r->dout); free(r->qx); free(r->qe); free(r);
}

static void aud_append(csl_rx *r, const float *y, int n)
{
    long keep = r->fed - (r->lead_n > 2L * r->c.fs ? r->lead_n : 2L * r->c.fs), capk;
    int i;
    for (i = 0; i < r->nscan; i++) if (r->s[i].burst && r->s[i].burst->a0 < keep) keep = r->s[i].burst->a0;
    capk = r->fed + n - (long)(CSL_AUDIO_CAP_S * r->c.fs);
    if (keep < capk) keep = capk;
    if (keep > r->aud_lo) {
        long drop = keep - r->aud_lo;
        if (drop > r->aud_n) drop = r->aud_n;
        memmove(r->aud, r->aud + drop, sizeof(float) * (size_t)(r->aud_n - drop));
        r->aud_n -= drop; r->aud_lo += drop;
    }
    if (r->aud_n == 0) r->aud_lo = r->fed;
    if (r->aud_n + n > r->aud_cap) {
        long nc = r->aud_cap ? 2 * r->aud_cap : 8L * r->c.fs;
        float *q;
        while (nc < r->aud_n + n) nc *= 2;
        q = (float *)realloc(r->aud, sizeof(float) * (size_t)nc);
        if (!q) return;
        r->aud = q; r->aud_cap = nc;
    }
    memcpy(r->aud + r->aud_n, y, sizeof(float) * (size_t)n);
    r->aud_n += n;
}

static void rx_feed_in(csl_rx *r, const float *x, int n, int tx_active)
{
    const float *in = x;
    int k;
    if (n <= 0) return;
    if (r->gap) {                    /* audio resumes after a skip: fresh scanners on the new timebase */
        char err[120];
        for (k = 0; k < r->nscan; k++) {
            cmf_free(r->s[k].d); r->s[k].d = 0;
            if (sc_init(r, k, k > 0, err, sizeof err) != 0) { r->dead = 1; rlog(r, "css rx: rebuild after skip failed"); return; }
        }
        if (r->nscan > 1) cmf_twin(r->s[1].d, r->s[0].d);
        r->gap = 0;
    }
    if (r->t) css_trk_push(r->t, x, n);
    if (tx_active && !r->c.hear_own) {
        if (r->zcap < n) { free(r->zero); r->zero = (float *)calloc((size_t)n, sizeof(float)); r->zcap = r->zero ? n : 0; }
        if (r->zero) in = r->zero;
    }
    for (k = 0; k < r->nscan; k++) cmf_push(r->s[k].d, in, n);
    aud_append(r, in, n);
    r->fed += n;
    /* tier 4: a few times real time per call, so a re-scan finishes in a fraction of its transmission's length */
    if (r->njobs) jobs_run(r, 6L * n + r->sps_eff);
}

/* n samples this receiver never gets (css.power_save): the timebase jumps, the tracker and the scanners start
 * over at the next feed, a transmission that was open is closed (and its tier 4 run) first. */
static void rx_skip_in(csl_rx *r, long n)
{
    int k;
    if (n <= 0) return;
    if (!r->gap) {
        for (k = 0; k < r->nscan; k++) {
            cmf_flush(r->s[k].d);
            if (r->s[k].burst) sc_close(&r->s[k], cmf_read(r->s[k].d));
        }
        r->gap = 1;
    }
    if (r->t) css_trk_skip(r->t, n);
    r->fed += n;
    r->aud_n = 0;                    /* the history ends at the gap; aud_append restarts it at fed */
    if (r->njobs) jobs_run(r, 6L * n);
}

/* the lowpass in front of a receiver at fs / D, centred on its output: receiver sample k is device sample D * k, no
   delay.  It makes a receiver sample once the device samples half its span past it have come. */
static void feed_now(csl_rx *r, const float *x, int n, int tx_active)
{
    long m = 0, i, need, drop;
    int L, j;
    if (r->dead) return;
    r->ofed += n;
    if (r->my) {                     /* our own transmission is silence to it, as to the scanners */
        const float *in = x;
        if (tx_active && !r->c.hear_own) {
            if (r->zcap < n) { free(r->zero); r->zero = (float *)calloc((size_t)n, sizeof(float)); r->zcap = r->zero ? n : 0; }
            if (r->zero) in = r->zero;
        }
        cmy_rx_push(r->my, in, 0, n);
        r->fed += n;
        return;
    }
    if (r->D <= 1) { rx_feed_in(r, x, n, tx_active); return; }
    L = 2 * r->dhalf + 1;
    if (r->dbn + n > r->dbcap) {
        long nc = (r->dbn + n) * 2;
        float *q = (float *)realloc(r->dbuf, sizeof(float) * (size_t)nc);
        if (!q) { r->dead = 1; rlog(r, "css rx: out of memory in the decimator"); return; }
        r->dbuf = q; r->dbcap = nc;
    }
    memcpy(r->dbuf + r->dbn, x, sizeof(float) * (size_t)n);
    r->dbn += n;
    need = (r->db0 + r->dbn - r->dhalf) / r->D - r->dk + 1;   /* receiver samples this feed completes */
    if (need > r->doutcap) {
        float *q = (float *)realloc(r->dout, sizeof(float) * (size_t)need);
        if (!q) { r->dead = 1; rlog(r, "css rx: out of memory in the decimator"); return; }
        r->dout = q; r->doutcap = need;
    }
    while (r->D * r->dk + r->dhalf < r->db0 + r->dbn) {
        const float *w = r->dbuf + (r->D * r->dk - r->dhalf - r->db0);
        double acc = 0.0;
        for (j = 0; j < L; j++) acc += (double)r->dh[j] * w[j];
        r->dout[m++] = (float)acc;
        r->dk++;
    }
    drop = r->D * r->dk - r->dhalf - r->db0;
    if (drop > 0) {
        memmove(r->dbuf, r->dbuf + drop, sizeof(float) * (size_t)(r->dbn - drop));
        r->dbn -= drop; r->db0 += drop;
    }
    for (i = 0; i < m; i += 1L << 20) rx_feed_in(r, r->dout + i, (int)(m - i < (1L << 20) ? m - i : 1L << 20), tx_active);
}

/* the receiver samples centred inside the gap are never made: the lowpass starts over after it, on silence */
static void skip_now(csl_rx *r, long n)
{
    long o, k1;
    if (r->dead) return;
    o = r->ofed + n;
    r->ofed = o; r->st.skipped += n;
    if (r->my) { cmy_rx_skip(r->my, n); r->fed += n; return; }
    if (r->D <= 1) { rx_skip_in(r, n); return; }
    k1 = (o + r->D - 1) / r->D;
    rx_skip_in(r, k1 - r->dk);
    r->dk = k1;
    r->db0 = r->D * k1 - r->dhalf;
    r->dbn = o - r->db0 > 0 ? o - r->db0 : 0;
    if (r->dbn > r->dbcap) r->dbn = 0;
    if (r->dbn) memset(r->dbuf, 0, sizeof(float) * (size_t)r->dbn);
    else r->db0 = o;
}

/* the queued calls, oldest first, while the budget lasts; at least one a call, so the queue always drains */
long csl_rx_pump(csl_rx *r)
{
    int first = 1, k;
    if (!r) return 0;
    while (rx_yielded(r) && (first || !rx_over(r))) {     /* a stopped rescan first: it needs no new audio */
        for (k = 0; k < r->nscan; k++) if (cmf_yielded(r->s[k].d)) cmf_resume(r->s[k].d);
        first = 0;
    }
    if (rx_yielded(r)) return r->qpend ? r->qpend : 1;
    while (r->qe0 < r->qen && (first || !rx_over(r))) {
        long n = r->qe[r->qe0].n, at = r->qe[r->qe0].at;
        int tx = r->qe[r->qe0].tx, sk = r->qe[r->qe0].skip;
        r->qe0++; r->qpend -= n; first = 0;
        if (sk) skip_now(r, n); else feed_now(r, r->qx + at, (int)n, tx);
        if (rx_yielded(r)) break;
    }
    if (r->qe0 >= r->qen) { r->qe0 = r->qen = 0; r->qxn = 0; r->qpend = 0; }
    return r->qpend ? r->qpend : rx_yielded(r);
}

static int q_add(csl_rx *r, const float *x, long n, int tx, int sk)
{
    if (r->qen >= r->qecap) {
        int nc = r->qecap ? 2 * r->qecap : 16;
        void *q = realloc(r->qe, sizeof(*r->qe) * (size_t)nc);
        if (!q) return -1;
        r->qe = q; r->qecap = nc;
    }
    if (x && r->qxn + n > r->qxcap) {
        long nc = r->qxcap ? 2 * r->qxcap : 8192;
        float *q;
        while (nc < r->qxn + n) nc *= 2;
        q = (float *)realloc(r->qx, sizeof(float) * (size_t)nc);
        if (!q) return -1;
        r->qx = q; r->qxcap = nc;
    }
    r->qe[r->qen].n = n; r->qe[r->qen].tx = tx; r->qe[r->qen].skip = sk; r->qe[r->qen].at = r->qxn;
    if (x) { memcpy(r->qx + r->qxn, x, sizeof(float) * (size_t)n); r->qxn += n; }
    r->qen++; r->qpend += n;
    return 0;
}

/* with nothing queued and the budget left, a call runs at once, as it always did; else it waits its turn */
void csl_rx_feed(csl_rx *r, const float *x, int n, int tx_active)
{
    if (!r || n <= 0 || r->dead) return;
    r->afed += n;
    if (r->qen == 0 && !rx_over(r) && !rx_yielded(r)) { feed_now(r, x, n, tx_active); return; }
    if (q_add(r, x, n, tx_active, 0) != 0) { r->dead = 1; rlog(r, "css rx: out of memory in the input queue"); return; }
    csl_rx_pump(r);
}

void csl_rx_skip(csl_rx *r, long n)
{
    if (!r || n <= 0 || r->dead) return;
    r->afed += n;
    if (r->qen == 0 && !rx_over(r) && !rx_yielded(r)) { skip_now(r, n); return; }
    if (q_add(r, 0, n, 0, 1) != 0) { r->dead = 1; rlog(r, "css rx: out of memory in the input queue"); return; }
    csl_rx_pump(r);
}

void csl_rx_deadline(csl_rx *r, double t_end, double (*now)(void))
{
    int k;
    if (!r) return;
    r->dl_end = t_end; r->dl_now = now;
    for (k = 0; k < r->nscan; k++) cmf_deadline(r->s[k].d, t_end, now);
    for (k = 0; k < r->njobs; k++) cmf_deadline(r->jobs[k]->d, t_end, now);
}

long csl_rx_pending(const csl_rx *r) { return !r ? 0 : r->qpend ? r->qpend : rx_yielded(r); }

void csl_rx_tx(csl_rx *r, long abs_first, int nsym, const unsigned char *dirs)
{
    if (r && r->t && nsym > 0) css_trk_tx(r->t, (abs_first + r->D / 2) / r->D, nsym, dirs);
}

void csl_rx_drain(csl_rx *r)
{
    int k;
    if (!r) return;
    csl_rx_deadline(r, 0.0, 0);
    csl_rx_pump(r);
    if (r->my) cmy_rx_flush(r->my);
    for (k = 0; k < r->nscan; k++) {
        cmf_flush(r->s[k].d);
        if (r->s[k].burst) sc_close(&r->s[k], cmf_read(r->s[k].d));
    }
    while (r->njobs) jobs_run(r, 1L << 30);
}

long csl_rx_abs(const csl_rx *r) { return r ? r->afed : 0; }
int  csl_rx_busy(const csl_rx *r)
{
    int k;
    if (!r) return 0;
    if (r->my) return cmy_rx_busy(r->my);
    if (r->t && css_trk_busy(r->t)) return 1;
    for (k = 0; k < r->nscan; k++) if (r->s[k].burst) return 1;
    return 0;
}

int csl_rx_main_open(const csl_rx *r)
{
    int k;
    if (!r) return 0;
    if (r->my) return cmy_rx_open(r->my);
    for (k = 0; k < r->nscan; k++) if (r->s[k].primary && !r->s[k].sh && r->s[k].burst) return 1;
    return 0;
}

double csl_rx_frame_s(const csl_rx *r)
{
    int k;
    if (!r) return 0.0;
    if (r->my) return cmy_rx_frame_s(r->my, 16);    /* a 16-byte packet: an ACK hold's yardstick */
    for (k = 0; k < r->nscan; k++) if (r->s[k].primary && !r->s[k].sh) return (double)r->s[k].frame_syms * r->sps_eff / r->c.fs;
    return 0.0;
}

int csl_rx_mary(const csl_rx *r, cmy_stats *m)
{
    if (!r || !r->my) return 0;
    cmy_rx_stats(r->my, m);
    return 1;
}

void csl_rx_stats(const csl_rx *r, csl_stats *s)
{
    int k;
    css_trk_grid g;
    memset(s, 0, sizeof *s);
    if (!r) return;
    *s = r->st;
    if (r->my) {
        cmy_stats m;
        cmy_rx_stats(r->my, &m);
        s->syncs = m.syncs; s->frame_errors = m.hdr_fail + m.crc_fail; s->busy = cmy_rx_busy(r->my);
        s->acquired = s->synced = s->in_burst = m.state != 0; s->last_sync_score = m.last_score; s->strong_db = 0.0;
        s->workspace = m.bytes; s->rx_fs = (int)(m.g.fs_d + 0.5); s->pending = r->qpend;
        return;
    }
    s->busy = csl_rx_busy(r);
    s->acquired = cmf_acquired(r->s[0].d);
    s->grid_ppm = rx_ppm(r, cmf_grid_sps(r->s[0].d));
    s->in_burst = r->s[0].burst != 0;
    s->tier4_pending = r->njobs;
    s->strong_db = r->s[0].strong_db;
    s->rx_fs = r->c.fs;
    s->pending = r->qpend;
    if (r->t) for (k = 0; k < CSS_TRK_MAX_GRIDS; k++) if (css_trk_get_grid(r->t, k, &g) == 0 && g.active) s->grids++;
}
