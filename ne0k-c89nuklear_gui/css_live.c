/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_live.c -- the CSS modem on a live stream.  See css_live.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "css_live.h"
#include "css_enc.h"
#include "css_trk.h"
#include "rs255.h"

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
static int csl_gap(const csl_cfg *c)
{
    double f = c->gap_frac < 0.0 ? 0.0 : c->gap_frac > 0.5 ? 0.5 : c->gap_frac;
    return (int)(csl_sps(c) * f);
}
int csl_sps_eff(const csl_cfg *c) { return csl_sps(c) + csl_gap(c); }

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
        if (css_enc_inner(&g, f & 255, chunk, inner) < 0) { total = -5; goto out; }
        nframe = 1 + ch + c->crc;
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

/* ------------------------------------------------------------------ RX */
typedef struct csl_dec {
    css_pll *p;
    void    *mem;
    size_t   ws;
    int      quiet, chunk, sps_eff, buf_size, synced, rearm_due;
    long     weak_run;
    double   sync_score;
    unsigned char pkt[CSL_MAX_PKT];
    int      pkt_on, pkt_len, pkt_last, pkt_frames, pkt_rs, pkt_have_ppm;
    double   pkt_snr, pkt_ppm;
    long     pkt_abs;
    struct csl_rx *rx;
} csl_dec;

struct csl_rx {
    csl_cfg   c;
    int       node, nd;
    csl_dec   d[2];
    css_trk  *t;
    void     *tmem;
    size_t    tws;
    long      fed, hang;
    float    *zero;
    int       zcap;
    csl_pkt_fn on_pkt;
    csl_log_fn on_log;
    void     *user;
    csl_stats st;
    unsigned char last_hdr[2 + CSL_MAX_PKT];
    int       last_len;
    long      last_abs;
};

static void rlog(csl_rx *r, const char *s) { if (r->on_log) r->on_log(r->user, s); }

static void dec_finish(csl_dec *d)
{
    csl_rx *r = d->rx;
    csl_packet pk;
    char s[200];
    int n, k;
    if (!d->pkt_on) return;
    d->pkt_on = 0;
    n = d->pkt_len;
    while (n > 2 && d->pkt[n - 1] == 0) n--;                  /* padding only; the header may end in 0x00 */
    if (n < 2) {
        if (!d->quiet) { sprintf(s, "css rx: %d frame(s) did not form a packet", d->pkt_frames); rlog(r, s); }
        return;
    }
    if (r->last_len == n && !memcmp(r->last_hdr, d->pkt, (size_t)n) && d->pkt_abs - r->last_abs < 3L * r->c.fs) return;
    memcpy(r->last_hdr, d->pkt, (size_t)n); r->last_len = n; r->last_abs = d->pkt_abs;
    memset(&pk, 0, sizeof pk);
    pk.src = d->pkt[0] >> 4; pk.dst = d->pkt[0] & 15; pk.type = d->pkt[1] >> 4; pk.seq = d->pkt[1] & 15;
    pk.len = n - 2; memcpy(pk.data, d->pkt + 2, (size_t)pk.len); pk.data[pk.len] = 0;
    pk.frames = d->pkt_frames; pk.rs_errors = d->pkt_rs; pk.snr_db = d->pkt_frames ? d->pkt_snr / d->pkt_frames : 0.0;
    pk.sync_score = d->sync_score; pk.decoder = d->quiet; pk.abs_end = d->pkt_abs;
    pk.have_ppm = d->pkt_have_ppm; pk.ppm = d->pkt_ppm;
    (void)k;
    r->st.packets++;
    if (r->on_pkt) r->on_pkt(r->user, &pk);
}

static void cb_sym(void *u, const css_pll_sym *s)
{
    csl_dec *d = (csl_dec *)u;
    csl_rx *r = d->rx;
    /* weak = no chirp decision: |conf| (up vs down MF energy) sits near 0 on noise and ~0.9 on a chirp.
       The MF "snr" is no use here: on whitened noise its peak still reads ~12 dB. */
    int weak = fabs(s->conf) < 0.35;
    if (!d->quiet && s->sync_found && r->t) css_trk_decoder_peak(r->t, s->abs_start + s->nr - d->buf_size + s->found_peak);
    d->weak_run = weak ? d->weak_run + s->nr : 0;
    if (d->weak_run >= r->hang && (d->pkt_on || d->synced)) { d->rearm_due = 1; d->weak_run = 0; }
}

static void cb_frame(void *u, const css_pll_frame *f)
{
    csl_dec *d = (csl_dec *)u;
    csl_rx *r = d->rx;
    char s[160];
    if (!d->quiet) r->st.frames++;
    if (f->seq == 0 || !d->pkt_on || f->seq != d->pkt_last + 1) {
        if (f->seq != 0) {
            if (d->pkt_on && !d->quiet) { sprintf(s, "css rx: chunk gap (got %d after %d) -- partial dropped", f->seq, d->pkt_last); rlog(r, s); }
            d->pkt_on = 0;
            return;
        }
        dec_finish(d);
        d->pkt_on = 1; d->pkt_len = 0; d->pkt_frames = 0; d->pkt_rs = 0; d->pkt_snr = 0.0; d->pkt_last = -1; d->pkt_have_ppm = 0; d->pkt_ppm = 0.0;
    }
    if (d->pkt_len + f->ndata <= CSL_MAX_PKT - 1) { memcpy(d->pkt + d->pkt_len, f->data, (size_t)f->ndata); d->pkt_len += f->ndata; }
    d->pkt_frames++; d->pkt_rs += f->rs_errors; d->pkt_snr += f->snr_db; d->pkt_last = f->seq;
    d->pkt_abs = r->fed;
    /* the header (chunk 0) names the sender: label the decoder's grid now, while it is still tracked (with short
       symbols the grid retires before the quiet that ends the packet), and read the sender's clock off it */
    if (d->pkt_len >= 1 && (d->pkt[0] >> 4) != r->node && r->t) {
        css_trk_grid gr;
        int k, src = d->pkt[0] >> 4;
        css_trk_decoder_frame(r->t, src);
        for (k = 0; k < CSS_TRK_MAX_GRIDS; k++)
            if (css_trk_get_grid(r->t, k, &gr) == 0 && gr.active && gr.label == CSS_TRK_PEER && gr.peer == src && gr.period > 0.0) {
                d->pkt_have_ppm = 1; d->pkt_ppm = ((double)d->sps_eff / gr.period - 1.0) * 1e6;   /* the sender fast = positive */
                r->st.have_peer_ppm = 1; r->st.peer_ppm = d->pkt_ppm;
            }
    }
}

static void cb_event(void *u, int kind, long sym, int a, int b, double x, double y)
{
    csl_dec *d = (csl_dec *)u;
    csl_rx *r = d->rx;
    char s[200];
    (void)sym;
    if (kind == CSS_EV_SYNC_ACQUIRED) { d->synced = 1; d->sync_score = x; }
    if (kind == CSS_EV_RESYNC) d->synced = 0;
    if (d->quiet) return;
    switch (kind) {
    case CSS_EV_SYNC_ACQUIRED:
        r->st.syncs++; r->st.last_sync_score = x;
        sprintf(s, "css rx: preamble sync score %.2f lag %d", x, a); rlog(r, s); break;
    case CSS_EV_FRAME_ERROR:
        r->st.frame_errors++;
        sprintf(s, "css rx: frame %d failed (%s) snr %.1f dB", a, b ? "RS" : "CRC", x); rlog(r, s); break;
    case CSS_EV_PHASE_STEP:
        if (b) { sprintf(s, "css rx: phase step %+d smp (%+.2f ms), snr %.1f -> %.1f dB", a, a * 1e3 / r->c.fs, y, x); rlog(r, s); }
        break;
    case CSS_EV_RETRO_GATE: rlog(r, "css rx: retro timing gate tripped, re-acquiring"); break;
    default: break;
    }
}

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
    case CSS_TRK_EV_LOCK: sprintf(s, "css pll: grid %d locked, %+.0f ppm (sender vs our clock)", a, -x); break;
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

static int dec_init(csl_rx *r, csl_dec *d, int sh, char *err, int errlen)
{
    css_pll_cfg pc;
    css_pll_cb cb;
    char m[160];
    memset(d, 0, sizeof *d);
    d->rx = r; d->quiet = sh;
    if (csl_pll_cfg(&r->c, sh, &pc) != 0) { sprintf(m, "css rx: bad geometry (symbol %.3f s at %d Hz)", r->c.dur, r->c.fs); goto bad; }
    d->chunk = pc.chunk_size; d->sps_eff = pc.sps_eff; d->buf_size = pc.buf_size;
    d->ws = css_pll_workspace(&pc);
    d->mem = d->ws ? malloc(d->ws) : 0;
    memset(&cb, 0, sizeof cb);
    cb.user = d; cb.on_symbol = cb_sym; cb.on_frame = cb_frame; cb.on_event = cb_event;
    if (!d->mem || css_pll_init(&d->p, d->mem, d->ws, &pc, &cb) != 0) {
        sprintf(m, "css rx: decoder init failed (workspace %lu bytes)", (unsigned long)d->ws); goto bad;
    }
    return 0;
bad:
    free(d->mem); d->mem = 0; d->p = 0;
    sprintf(err, "%.*s", errlen - 1, m);
    return -1;
}

csl_rx *csl_rx_new(const csl_cfg *c, int node_id, csl_pkt_fn on_pkt, csl_log_fn on_log, void *user, char *err, int errlen)
{
    csl_rx *r = (csl_rx *)calloc(1, sizeof(csl_rx));
    css_trk_cfg tc;
    css_trk_cb tb;
    long minh;
    if (!r) { sprintf(err, "%.*s", errlen - 1, "css rx: out of memory"); return 0; }
    r->c = *c; r->node = node_id; r->on_pkt = on_pkt; r->on_log = on_log; r->user = user;
    if (dec_init(r, &r->d[0], 0, err, errlen) != 0) { free(r); return 0; }
    r->nd = 1;
    if (c->short_frames && c->chunk > 2 && dec_init(r, &r->d[1], 1, err, errlen) == 0) r->nd = 2;
    r->hang = (long)(c->hang_s * c->fs);
    minh = 3L * csl_sps_eff(c);
    if (r->hang < minh) r->hang = minh;
    css_trk_defaults(&tc, c->fs, c->dur, c->f_min, c->f_max, csl_sps(c) ? (double)csl_gap(c) / csl_sps(c) : 0.0);
    r->tws = css_trk_workspace(&tc);
    r->tmem = r->tws ? malloc(r->tws) : 0;
    memset(&tb, 0, sizeof tb);
    tb.user = r; tb.on_chirp = cb_chirp; tb.on_event = cb_trk;
    if (!r->tmem || css_trk_init(&r->t, r->tmem, r->tws, &tc, &tb) != 0) { free(r->tmem); r->tmem = 0; r->t = 0; }
    r->st.workspace = r->d[0].ws + (r->nd > 1 ? r->d[1].ws : 0) + r->tws;
    return r;
}

void csl_rx_free(csl_rx *r)
{
    if (!r) return;
    free(r->d[0].mem); free(r->d[1].mem); free(r->tmem); free(r->zero); free(r);
}

void csl_rx_feed(csl_rx *r, const float *x, int n, int tx_active)
{
    const float *in = x;
    int k;
    if (!r || n <= 0) return;
    if (r->t) css_trk_push(r->t, x, n);
    if (tx_active && !r->c.hear_own) {
        if (r->zcap < n) { free(r->zero); r->zero = (float *)calloc((size_t)n, sizeof(float)); r->zcap = r->zero ? n : 0; }
        if (r->zero) in = r->zero;
    }
    r->fed += n;
    for (k = 0; k < r->nd; k++) {
        csl_dec *d = &r->d[k];
        css_pll_push(d->p, in, n);
        if (d->rearm_due) { d->rearm_due = 0; dec_finish(d); css_pll_rearm(d->p); d->synced = 0; }
    }
}

void csl_rx_tx(csl_rx *r, long abs_first, int nsym, const unsigned char *dirs)
{
    if (r && r->t && nsym > 0) css_trk_tx(r->t, abs_first, nsym, dirs);
}

long csl_rx_abs(const csl_rx *r) { return r ? r->fed : 0; }
int  csl_rx_busy(const csl_rx *r) { return r && r->t ? css_trk_busy(r->t) : 0; }

void csl_rx_stats(const csl_rx *r, csl_stats *s)
{
    int k;
    css_trk_grid g;
    memset(s, 0, sizeof *s);
    if (!r) return;
    *s = r->st;
    s->synced = r->d[0].synced;
    if (r->t) {
        s->busy = css_trk_busy(r->t);
        for (k = 0; k < CSS_TRK_MAX_GRIDS; k++) if (css_trk_get_grid(r->t, k, &g) == 0 && g.active) s->grids++;
    }
}
