/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* lineprobe.h -- the Qt app's line probe in C89: engine/lineprobe.py, stage 3, the periodic multi-tone comb, and
 * engine/linesweep.py, stages 0-2, the tone sweep and its classifier, function for function.
 *
 * The comb: cosines on a grid of spacing Hz whose period P = fs / spacing is an integer at every rate the path touches
 * (spacing = gcd(rates) / n), some slots left empty, Newman phases polished by iterative clipping.  An analysis window
 * of M * P samples holds whole cycles of every tone, so tone k sits on bin k * M with no leakage; the clock offset comes
 * from each tone's phase drift between windows, a least-squares fit at the corrected frequencies leaves a residual of
 * noise and distortion, and each tone's phase wander is fitted to one common timing error.
 *
 * The sweep: one burst built from the same arguments on both hosts, wake noise, an up chirp, quiet, single tones, level
 * steps, close pairs, a far pair, a down chirp.  The two chirps find the burst and the TX / RX clock ratio; each segment
 * is measured at its scheduled time, each tone demodulated per 1/300 s block by least squares; the classifier turns the
 * measurements into findings.  The wake noise is this file's own: it only wakes the path and is never correlated, so a
 * c89 burst and a Qt burst analyse alike.
 *
 * Rows are "key=value\n" lines, as the Qt control host prints them. */
#ifndef NE0K_LINEPROBE_H
#define NE0K_LINEPROBE_H

#define LP_MAX_RATES 8
#define LP_MAX_SLOTS 512

typedef struct {
    double spacing_hz;
    int    nrates, rates[LP_MAX_RATES], periods[LP_MAX_RATES];
    int    k_lo, k_hi;
    int    ntones, tones[LP_MAX_SLOTS];
    int    nomit, omitted[LP_MAX_SLOTS];
    double phases[LP_MAX_SLOTS];
    double crest;
    int    window_periods;
} lp_plan;

/* plan_comb with Qt's defaults otherwise: 0 ok, -1 with err */
int  lp_plan_comb(double lo, double hi, const int *rates, int nrates, double spacing, int window_periods, int omit_every,
                  int harmonic_refs, lp_plan *p, char *err, int errlen);
int  lp_period(const lp_plan *p, int fs);                      /* P at fs, 0 when fs is not one of the plan's rates */
double lp_tone_amplitude(const lp_plan *p, double peak);
void lp_describe(const lp_plan *p, char *out);                 /* out >= 400 B */
/* PLAN rows: lp.plan, lp.tones_hz, lp.empty_hz */
int  lp_plan_rows(const lp_plan *p, char *out, int cap);
/* n_periods periods at fs, peak at peak, into x: n_periods * P samples */
void lp_synth(const lp_plan *p, int fs, long n_periods, double peak, double *x);
/* steady_span: 0 ok and [*a, *b), -1 with err */
int  lp_steady_span(const lp_plan *p, const double *x, long n, int fs, double trim_s, long *a, long *b, char *err, int errlen);
/* analyze + report_rows: rows appended to out; 0 ok, -1 with err, such as a capture too short */
int  lp_analyze_rows(const lp_plan *p, const double *x, long n, int fs, const char *prefix, char *out, int cap, char *err, int errlen);

/* -- the sweep -- */
#define LS_MAX_SEG 64
typedef struct {
    int    kind;                           /* LS_* */
    double start_s, dur_s;
    int    ntones;
    double f[2], amp[2];
    char   label[48];
} ls_segment;

enum { LS_WAKE, LS_CHIRP_UP, LS_QUIET, LS_TONE, LS_LEVEL, LS_PAIR, LS_FAR, LS_CHIRP_DOWN };

typedef struct {
    double lo, hi, peak;
    int    nseg;
    ls_segment seg[LS_MAX_SEG];
    double chirp_lo, chirp_hi;
} ls_seq;

int    ls_plan_sweep(double lo, double hi, double peak, int n_tones, ls_seq *s, char *err, int errlen);
double ls_dur_s(const ls_seq *s);
void   ls_describe(const ls_seq *s, char *out);              /* out >= 200 B */
const char *ls_kind_name(int kind);
int    ls_plan_rows(const ls_seq *s, char *out, int cap);      /* ls.plan, ls.seg.N */
long   ls_len(const ls_seq *s, int fs);
void   ls_synth(const ls_seq *s, int fs, double *x);           /* ls_len samples */
/* analyze + classify + report_rows: "ls.ok=yes" and the rows, or "ls.ok=no" and ls.error; returns the length */
int    ls_analyze_rows(const ls_seq *s, const double *x, long n, int fs, char *out, int cap);

#endif
