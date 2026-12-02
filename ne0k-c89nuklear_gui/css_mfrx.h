/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_mfrx.h -- the multi-tier CSS matched-filter receiver, C89.
 *
 * A port of css_decoder.decode_longsym_mf as the Qt app's live receiver runs it (css_longrx._Scanner.cfg:
 * mf_continuous, mf_dedupe_seqs off, mf_seg_trim 2, mf_grid_sps_seed), turned inside out: Python pulls
 * read_n = sps_eff samples whenever it needs more, this takes pushes of any size, cuts them into the same
 * sps_eff blocks and runs the decoder state machine after each block until it needs a later sample.  Every
 * read-ahead point of the Python loop is a resumable step here, so the decisions see the same audio.
 *
 *   - pre-whitening against the room's noise spectrum (NoiseWhitener, mf_whiten)
 *   - two-stage acquisition: whole-buffer MF peak vs a CFAR median, then grid-phase contrast over +-3 slots;
 *     the audio before the lock (one frame) is merged back so the grid reaches back over a skipped frame
 *   - tier 1/2: every symbol on the historic grid fit (robust line over the last 24 strong peaks), the
 *     12-segment trimmed matched filter in +-track_search (css_mf.c)
 *   - PLL lost: whole-symbol re-phase onto a strong train, else the integrated fold over 16 slots
 *   - lock-verify watchdog (symbols >= 1 s)
 *   - Barker preamble: bit match, noise-referenced |conf| gate, strong-symbol fraction (fold waiver),
 *     frame-cadence lattice, post-gap 12/13 bar
 *   - tier 3 on a CRC failure: impulse-hot + least-confident chase, local grid refit (Theil-Sen), every
 *     preamble offset the run-in / payload allow (Barker-gated beyond +-1); the previous-frame look
 *
 * Not ported: wake-word preamble mode (the GUIs never send it), mf_grid_lt (default off in Python),
 * mf_blind_acq_s (default off), telemetry.  The noise-floor percentile uses this file's own Gaussian draws,
 * not numpy's, so the strong/weak threshold can differ from Python's by a few tenths of a dB.
 */
#ifndef CSS_MFRX_H
#define CSS_MFRX_H
#include <stddef.h>
#include "css_enc.h"

#define CMF_MAX_PRE 32

typedef struct {
    int    fs;
    double dur, f_min, f_max;
    int    gap;                 /* inter-symbol gap, samples                                           */
    css_enc_cfg g;              /* the frame geometry the sender used (chunk, rs, conv, diff, ilv, crc) */
    int    train;               /* training run-in symbols before each preamble                        */
    int    npre;
    unsigned char pre[CMF_MAX_PRE];
    double seed_sps;            /* the sender's samples/symbol as a host measured it; 0 = nominal       */
    int    seg_trim;            /* matched-filter segments trimmed of 12; < 0 = the decoder's own auto  */
    int    whiten, rescan, prev_frame;
    int    lost_research;       /* a lost frame's window is searched for a real preamble (mf_lost_window_research) */
    double max_ppm;             /* clock rates beyond this are not clocks (fold / rate list); 500       */
    double min_snr_db;          /* strong-symbol threshold; 0 = the filter's measured noise p99 (mf_min_snr_db) */
    unsigned long crc_xor;      /* this geometry's CRC mask, css_fec.SHORT_CRC_XOR; 0 = the plain CRC          */
    int    alias_on;            /* mf_alias_info: alias is a shorter geometry this preamble also locks on, the */
    css_enc_cfg alias;          /* header-only short frames.  A failed frame whose head passes alias_xor's     */
    unsigned long alias_xor;    /* check is one of them: no tier 3 rescue.  Used only when alias_xor != crc_xor */
    int    chase_hot;           /* tier 3: high-energy symbols chased first, mf_rescan_chase_hot: 0 = 5, < 0 = none */
} cmf_cfg;

void cmf_defaults(cmf_cfg *c);

/* decoder states (cmf_sym.state) */
#define CMF_SEARCH  0
#define CMF_COLLECT 1

typedef struct {
    long   sym, abs, pred;
    double grid_t0, grid_sps, snr_db, conf;
    int    strong, bit, state, doubt, hist;
} cmf_sym;

enum { CMF_EV_ACQUIRE, CMF_EV_PREAMBLE, CMF_EV_FRAME, CMF_EV_FRAME_ERROR, CMF_EV_RESCAN, CMF_EV_RELOCK,
       CMF_EV_CADENCE_DROP };

typedef struct {
    int    kind;
    long   sym, end_sym, abs;   /* abs: the decoder's read position (preamble), the frame's grid position */
    int    seq, ok, doubt, rs_fail;
    long   delta;
    double snr_db, grid_sps;
    char   how[48];
} cmf_ev;

typedef struct {
    int    seq, ndata, doubt;
    const unsigned char *data;
    long   at_sample;           /* the frame's last symbol on the decoder's grid, in samples pushed       */
    double grid_sps, snr_db;
    char   source[48];
} cmf_frame;

typedef struct {
    void  *user;
    void (*on_symbol)(void *u, const cmf_sym *s);
    void (*on_event)(void *u, const cmf_ev *e);
    void (*on_frame)(void *u, const cmf_frame *f);
    void (*on_log)(void *u, int level, const char *s);   /* level 0: the lines a GUI log shows; 1: debug */
} cmf_cb;

typedef struct cmf cmf;

cmf *cmf_new(const cmf_cfg *c, const cmf_cb *cb, char *err, int errlen);
void cmf_free(cmf *d);
void cmf_push(cmf *d, const float *x, long n);
/* d gets the same pushes as lead, each right after lead's, from the first: d takes lead's whitened audio and, while
   both search the same window, lead's acquisition scan, so the decisions are those d makes alone.  Same fs, symbol,
   gap and band; before any push.  0 ok, -1 not twins.  Audio that differs ends it: d whitens its own from there */
int  cmf_twin(cmf *d, const cmf *lead);
void cmf_flush(cmf *d);          /* end of the audio: the last short block, then the decoder runs out */
/* a time budget: once now() reaches t_end, a tier-3 rescan stops at its next safe point and resumes at a later push,
   with the same decisions.  t_end <= 0 or now 0: none, the default.  cmf_flush always runs out */
void cmf_deadline(cmf *d, double t_end, double (*now)(void));
/* a rescan stopped at the deadline: push nothing more until cmf_resume, with the budget renewed, has finished it, so
   the decoder never trails the pushes.  cmf_resume runs the decoder on the audio it has */
int  cmf_yielded(const cmf *d);
void cmf_resume(cmf *d);
long cmf_fed(const cmf *d);      /* samples pushed */
long cmf_read(const cmf *d);     /* samples the decoder has read (it trails the push by < one block) */
int  cmf_acquired(const cmf *d);
int  cmf_sps_eff(const cmf *d);
double cmf_grid_sps(const cmf *d);
double cmf_strong_db(const cmf *d);   /* the noise-referenced strong-symbol threshold */
size_t cmf_bytes(const cmf *d);
/* the file noise-floor values are kept in between runs; "" keeps them in this process only */
void cmf_nf_cache_file(const char *path);
/* noise_floor_db measured, never looked up: for gen_css_nf.py.  seg_trim < 0 = the decoder's auto */
double cmf_noise_floor_for(int fs, double dur, double f_min, double f_max, int seg_trim);

#endif
