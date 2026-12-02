/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* bench_css.c -- can this CPU run the CSS modem in real time?  C encode -> AWGN -> css_pll decode, streamed.
 *
 * Encode is css_encoder.encode()'s layout in C (lead silence, per-frame training + Barker preamble, frame body from
 * css_enc_inner / css_enc_bits, 3-cycle raised-cosine edge taper, tail), generated one block at a time so a long
 * transmission never sits in memory.  Decode is css_pll (the C port of css_decoder.decode(), the whole receiver:
 * whitening, MF, timing PLL, preamble detector, retro timing, CRC-anchored shift search), configured from
 * css_bench_tab.h, which gen_css_bench.py writes from the Python reference.  Times are wall clock around each side.
 * Used by --cssbench and the console CSSBENCH command. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "css_enc.h"
#include "css_bench_tab.h"

#define CB_BLOCK 1024
#define CB_MAX_FRAMES 16
#define CB_MAX_SYMS 4096

typedef struct timespec cb_tick;
static cb_tick cb_now(void) { cb_tick t; clock_gettime(CLOCK_MONOTONIC, &t); return t; }
static double cb_secs(cb_tick a, cb_tick b) { return (double)(b.tv_sec - a.tv_sec) + (double)(b.tv_nsec - a.tv_nsec) / 1e9; }

static unsigned long cb_rng;
static double cb_u(void) { cb_rng = cb_rng * 1103515245UL + 12345UL; return (double)((cb_rng >> 8) & 0xFFFFFFUL) / 16777216.0; }
static double cb_g(void) { double a = cb_u(), b = cb_u(); if (a < 1e-12) a = 1e-12; return sqrt(-2.0 * log(a)) * cos(6.283185307179586 * b); }

typedef struct {
    /* transmit plan: one entry per chirp slot (1 up / 0 down), plus leading / trailing silence */
    unsigned char dir[CB_MAX_SYMS];
    int nsym, sps, gap, lead, tail;
    float *up, *dn;
    long pos, total;             /* sample position in the whole transmission */
    /* expected payloads and what came back */
    unsigned char want[CB_MAX_FRAMES][CSSB_CHUNK];
    int nframes, got[CB_MAX_FRAMES], wrong, dup, frames_cb;
    int ev_sync, ev_resync, ev_retro_sync, ev_retro_anchor, ev_frame_err, ev_step, ev_too_early;
    long syms;
    int trace;                   /* print the first `trace` symbols (host vs guest comparison) */
    void (*out)(const char *);
} cb_state;

/* sample i of the transmission (before the channel) */
static void cb_fill(cb_state *s, float *out, int n)
{
    int i;
    long slot = (long)s->sps + s->gap, body0 = (long)s->lead * s->sps;
    for (i = 0; i < n; i++, s->pos++) {
        long t = s->pos - body0, k, r;
        float v = 0.0f;
        if (t >= 0 && t < (long)s->nsym * slot) {
            k = t / slot; r = t - k * slot;
            if (r < s->sps) v = (float)CSSB_AMP * (s->dir[k] ? s->up[r] : s->dn[r]);
        }
        out[i] = v;
    }
}

static void cb_on_frame(void *u, const css_pll_frame *f)
{
    cb_state *s = (cb_state *)u;
    s->frames_cb++;
    if (f->seq < 0 || f->seq >= s->nframes || f->ndata != CSSB_CHUNK || memcmp(f->data, s->want[f->seq], CSSB_CHUNK)) { s->wrong++; return; }
    if (s->got[f->seq]) s->dup++;
    s->got[f->seq] = 1;
}

static void cb_on_event(void *u, int kind, long sym, int a, int b, double x, double y)
{
    cb_state *s = (cb_state *)u;
    (void)sym; (void)a; (void)b; (void)x; (void)y;
    switch (kind) {
    case CSS_EV_SYNC_ACQUIRED: s->ev_sync++; break;
    case CSS_EV_RESYNC: s->ev_resync++; break;
    case CSS_EV_RETRO_SYNC: s->ev_retro_sync++; break;
    case CSS_EV_RETRO_ANCHOR: s->ev_retro_anchor++; break;
    case CSS_EV_FRAME_ERROR: s->ev_frame_err++; break;
    case CSS_EV_PHASE_STEP: s->ev_step++; break;
    case CSS_EV_SYNC_TOO_EARLY: s->ev_too_early++; break;
    default: break;
    }
}

static void cb_on_symbol(void *u, const css_pll_sym *y)
{
    cb_state *s = (cb_state *)u;
    s->syms = y->sym;
    if (y->sym <= s->trace) {
        char m[200];
        sprintf(m, "  sym %ld @%ld nr %d pk %d bit %d conf %.4f snr %.2f terr %d pe %d set %d sync %d agc %.3f wh %d",
                y->sym, y->abs_start, y->nr, y->found_peak, y->bit, y->conf, y->snr_db, y->timing_err, y->peak_est,
                y->settled, y->sync_found, y->agc_gain, y->whitened);
        s->out(m);
    }
}

/* the table's own plan in words, for Help > Calibrate: symbol length, frames x chunk, seconds of audio, rate; the
 * dialog shows 38 characters */
void rk_css_bench_desc(char *s)
{
    const cssb_geom *g = &cssb_geoms[0];
    sprintf(s, "sym %.2f s %dx%d B %.1f s %g kHz 10dB", g->dur, g->frames, CSSB_CHUNK, (double)g->nref / CSSB_FS, CSSB_FS / 1000.0);
}

/* dur_s picks the geometry, nearest table entry; frames 1..CB_MAX_FRAMES, below 1 the table's count; snr_db over the
 * chirp RMS, full band */
int rk_css_bench(double dur_s, int frames, double snr_db, int trace, void (*out)(const char *))
{
    static cb_state s;
    char m[220];
    const cssb_geom *g = &cssb_geoms[0];
    css_pll_cfg cfg;
    css_pll_cb cb;
    css_pll *p = 0;
    css_enc_cfg eg;
    void *mem = 0;
    unsigned char inner[1 + CSSB_CHUNK + 4], bits[CB_MAX_SYMS], *scr = 0;
    float blk[CB_BLOCK];
    size_t need;
    int i, f, nb, ntaper, ok = 0;
    double sigma, rms, t_enc = 0.0, t_dec = 0.0, air;
    cb_tick c0, c1;

    for (i = 1; i < CSSB_NGEOM; i++) if (fabs(cssb_geoms[i].dur - dur_s) < fabs(g->dur - dur_s)) g = &cssb_geoms[i];
    if (frames < 1) frames = g->frames;
    if (frames > CB_MAX_FRAMES) frames = CB_MAX_FRAMES;
    memset(&s, 0, sizeof s);
    s.trace = trace; s.out = out;
    cb_rng = 13579UL;
    memset(&cfg, 0, sizeof cfg);
    g->cfg(&cfg);

    /* ---- encode plan (css_encoder.encode layout, preamble_mode per_frame) ---- */
    c0 = cb_now();
    s.sps = g->sps; s.gap = g->gap; s.lead = CSSB_LEAD_SYMS; s.tail = 10; s.nframes = frames;
    s.up = (float *)malloc(sizeof(float) * (size_t)s.sps * 2);
    if (!s.up) { out("FAIL out of memory (chirps)"); return 1; }
    s.dn = s.up + s.sps;
    if (css_enc_chirp(s.up, s.sps, CSSB_F_MIN, CSSB_F_MAX, g->dur) || css_enc_chirp(s.dn, s.sps, CSSB_F_MAX, CSSB_F_MIN, g->dur)) {
        out("FAIL chirp"); free(s.up); return 1;
    }
    ntaper = (int)floor(CSSB_TAPER_CYC / (CSSB_F_MAX > CSSB_F_MIN ? CSSB_F_MAX : CSSB_F_MIN) * CSSB_FS + 0.5);
    if (ntaper > s.sps / 2) ntaper = s.sps / 2;
    if (ntaper >= 2)
        for (i = 0; i < ntaper; i++) {
            float r = (float)(0.5 - 0.5 * cos(3.14159265358979323846 * ((double)i + 0.5) / (double)ntaper));
            s.up[i] *= r; s.up[s.sps - 1 - i] *= r; s.dn[i] *= r; s.dn[s.sps - 1 - i] *= r;
        }
    if (css_enc_geometry_crc(&eg, CSSB_CHUNK, 0, 0, CSSB_DIFF, 0, CSSB_CRC) != 0) { out("FAIL css_enc_geometry"); free(s.up); return 1; }
    scr = (unsigned char *)malloc((size_t)css_enc_scratch(&eg) + 1);
    for (f = 0; f < frames; f++) {
        const char *msg = CSSB_MSG;
        int ml = (int)strlen(msg), nbits;
        if (s.nsym + g->train + CSSB_NPRE + eg.frame_symbols > CB_MAX_SYMS) { out("FAIL plan too long"); free(s.up); free(scr); return 1; }
        for (i = 0; i < g->train; i++) s.dir[s.nsym++] = (unsigned char)(i % 2 == 0);
        for (i = 0; i < CSSB_NPRE; i++) s.dir[s.nsym++] = cssb_pre[i];
        for (i = 0; i < CSSB_CHUNK; i++) {               /* the message; at the table's frame count zero padded like encode() */
            long at = (long)f * CSSB_CHUNK + i;
            s.want[f][i] = frames == g->frames ? (unsigned char)(at < ml ? msg[at] : 0) : (unsigned char)msg[at % ml];
        }
        if (css_enc_inner(&eg, f & 255, s.want[f], inner) < 0) { out("FAIL css_enc_inner"); free(s.up); free(scr); return 1; }
        nbits = css_enc_bits(&eg, inner, 1 + CSSB_CHUNK + CSSB_CRC, CSSB_DIFF ? cssb_pre[CSSB_NPRE - 1] : 0,
                             bits, CB_MAX_SYMS, scr, css_enc_scratch(&eg) + 1);
        if (nbits != eg.frame_symbols) { out("FAIL css_enc_bits"); free(s.up); free(scr); return 1; }
        memcpy(s.dir + s.nsym, bits, (size_t)nbits); s.nsym += nbits;
    }
    free(scr);
    s.total = (long)s.lead * s.sps + (long)s.nsym * (s.sps + s.gap) + (long)s.tail * s.sps;
    c1 = cb_now(); t_enc += cb_secs(c0, c1);
    air = (double)s.total / (double)CSSB_FS;
    for (i = 0, rms = 0.0; i < s.sps; i++) rms += (double)s.up[i] * s.up[i];
    rms = CSSB_AMP * sqrt(rms / (double)s.sps);
    sigma = rms / pow(10.0, snr_db / 20.0);

    /* ---- decoder ---- */
    need = css_pll_workspace(&cfg);
    mem = need ? malloc(need) : 0;
    memset(&cb, 0, sizeof cb);
    cb.user = &s; cb.on_frame = cb_on_frame; cb.on_event = cb_on_event; cb.on_symbol = cb_on_symbol;
    if (!mem || css_pll_init(&p, mem, need, &cfg, &cb) != 0) {
        sprintf(m, "FAIL css_pll_init (workspace %lu bytes)", (unsigned long)need); out(m); free(s.up); free(mem); return 1;
    }
    sprintf(m, "config: CSS %.2f s symbols, fs %d Hz, %.0f-%.0f Hz, chunk %d B, CRC-%d, %d frames x %d symbols "
               "(training %d + preamble %d + body %d), SNR %.0f dB, decoder workspace %.1f MB",
            g->dur, CSSB_FS, CSSB_F_MIN, CSSB_F_MAX, CSSB_CHUNK, CSSB_CRC * 8, frames,
            g->train + CSSB_NPRE + eg.frame_symbols, g->train, CSSB_NPRE, eg.frame_symbols, snr_db, (double)need / 1048576.0);
    out(m);
    if (trace > 0) {                                    /* fingerprints of the inputs both sides must agree on */
        double cs = 0.0;
        for (i = 0; i < s.sps; i++) cs += (double)s.up[i] * (double)(i % 97 + 1);
        sprintf(m, "  chirp checksum %.9e  sigma %.9e  sin(1)=%.17g  exp(-1)=%.17g  log(3)=%.17g  atan2(1,3)=%.17g",
                cs, sigma, sin(1.0), exp(-1.0), log(3.0), atan2(1.0, 3.0));
        out(m);
    }
    if (frames == g->frames && s.total != g->nref) {
        sprintf(m, "WARN encoded %ld samples, Python reference %ld", s.total, g->nref); out(m);
    }

    /* ---- stream: encode a block, channel, decode it ---- */
    while (s.pos < s.total) {
        nb = s.total - s.pos < CB_BLOCK ? (int)(s.total - s.pos) : CB_BLOCK;
        c0 = cb_now();
        cb_fill(&s, blk, nb);
        c1 = cb_now(); t_enc += cb_secs(c0, c1);
        for (i = 0; i < nb; i++) blk[i] += (float)(sigma * cb_g());
        c0 = cb_now();
        css_pll_push(p, blk, nb);
        c1 = cb_now(); t_dec += cb_secs(c0, c1);
    }
    for (f = 0; f < frames; f++) ok += s.got[f];
    sprintf(m, "loopback: %.1f s of audio (%ld samples), %ld symbols decoded, %d/%d frames correct, %d wrong, %d repeats",
            air, s.total, s.syms, ok, frames, s.wrong, s.dup);
    out(m);
    sprintf(m, "  events: sync %d, too-early %d, resync %d, retro-sync %d, retro-anchor %d, frame errors %d, phase steps %d",
            s.ev_sync, s.ev_too_early, s.ev_resync, s.ev_retro_sync, s.ev_retro_anchor, s.ev_frame_err, s.ev_step);
    out(m);
    sprintf(m, "  time: encode %.2f s (%.3fx real time), decode %.2f s (%.2fx real time)", t_enc, t_enc / air, t_dec, t_dec / air);
    out(m);
    out(ok == frames && t_dec / air <= 1.0 ? "RESULT: real time OK (decode keeps up)"
        : ok == frames ? "RESULT: decodes, but too slow for real time on this CPU"
        : "RESULT: FAIL (frames lost)");
    free(mem); free(s.up);
    return ok == frames ? 0 : 1;
}
