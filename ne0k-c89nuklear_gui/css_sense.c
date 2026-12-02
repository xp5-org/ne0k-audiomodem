/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_sense.c -- the CSS link's carrier sense, C89; css_sense.h says what it does. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "css_sense.h"

#define LF_HIST_S   5.0          /* LevelFloor defaults: hist_s, pct, rise_db_s, rise_busy_db_s */
#define LF_PCT      10.0
#define LF_RISE     0.5
#define LF_RISE_B   0.02
#define LF_MAXH     256
#define CCA_KEEP_S  130.0

struct css_sense {
    css_sense_cfg c;
    int     win;
    cca    *det;
    float  *rem;                 /* a window being filled                                          */
    int     rem_n;
    long    t;                   /* samples fed, muted included                                    */
    long    last_busy;           /* t after the newest busy window, -1 never                       */
    /* LevelFloor */
    double  hist[LF_MAXH];
    int     hn, hi, hmax, warm;
    double  floor_db;
    int     have_floor;
    double  rise, rise_busy;
    /* the burst: pre-roll windows, then the open burst */
    int     late, pre_n, buf_n;  /* windows held, as counts: only their number matters here        */
    long    quiet;
    int     busy, in_burst;
    double  last_rms;
    long    windows, busy_windows, bursts;
};

static double db(double rms) { return 20.0 * log10(rms > 1e-10 ? rms : 1e-10); }

static double lf_thr_db(const css_sense *s)
{
    if (s->c.margin_db <= 0.0 || !s->have_floor) return s->c.carrier_db;
    return s->floor_db + s->c.margin_db > s->c.carrier_db ? s->floor_db + s->c.margin_db : s->c.carrier_db;
}

/* np.percentile, linear */
static double pctl(const double *h, int n, double pct)
{
    double v[LF_MAXH], t, pos;
    int i, j, lo;
    for (i = 0; i < n; i++) v[i] = h[i];
    for (i = 1; i < n; i++) { t = v[i]; for (j = i; j > 0 && v[j - 1] > t; j--) v[j] = v[j - 1]; v[j] = t; }
    pos = pct / 100.0 * (n - 1);
    lo = (int)floor(pos);
    if (lo >= n - 1) return v[n - 1];
    return v[lo] + (pos - lo) * (v[lo + 1] - v[lo]);
}

/* LevelFloor.update: the threshold from before this window, then the floor moves */
static double lf_update(css_sense *s, double rms, int in_burst)
{
    double thr = pow(10.0, lf_thr_db(s) / 20.0), target;
    if (s->c.margin_db > 0.0) {
        s->hist[s->hi] = db(rms); s->hi = (s->hi + 1) % s->hmax; if (s->hn < s->hmax) s->hn++;
        if (s->hn >= s->warm) {
            target = pctl(s->hist, s->hn, LF_PCT);
            if (!s->have_floor || target <= s->floor_db) s->floor_db = target;
            else {
                double up = s->floor_db + (in_burst ? s->rise_busy : s->rise);
                s->floor_db = target < up ? target : up;
            }
            s->have_floor = 1;
        }
    }
    return thr;
}

css_sense *css_sense_new(const css_sense_cfg *c)
{
    css_sense *s = (css_sense *)calloc(1, sizeof *s);
    double ws;
    if (!s) return 0;
    s->c = *c;
    s->win = c->fs / 20;
    ws = (double)s->win / c->fs;
    s->rem = (float *)malloc(sizeof(float) * (size_t)s->win);
    if (!s->rem) { free(s); return 0; }
    if (c->signal) {
        s->det = cca_new(&c->spec, CCA_KEEP_S);
        if (!s->det) { free(s->rem); free(s); return 0; }
    }
    s->hmax = (int)floor(LF_HIST_S / ws + 0.5); if (s->hmax < 4) s->hmax = 4; if (s->hmax > LF_MAXH) s->hmax = LF_MAXH;
    s->warm = (int)floor(1.0 / ws + 0.5); if (s->warm < 4) s->warm = 4;
    s->rise = LF_RISE * ws; s->rise_busy = LF_RISE_B * ws;
    s->late = s->det ? 4 + (int)ceil(3.0 * c->symbol_dur * (1.0 + c->gap_frac) / 0.05) : 4;
    s->last_busy = -1;
    return s;
}

void css_sense_free(css_sense *s)
{
    if (!s) return;
    cca_free(s->det); free(s->rem); free(s);
}

static void window(css_sense *s, const float *seg)
{
    double acc = 0.0, lvl;
    int i, busy;
    for (i = 0; i < s->win; i++) acc += (double)seg[i] * seg[i];
    lvl = sqrt(acc / s->win);
    s->last_rms = lvl;
    if (!s->det) busy = lvl > lf_update(s, lvl, s->buf_n > 0);
    else {
        unsigned char f[1];
        long n;
        cca_push(s->det, seg, s->win);
        n = cca_n(s->det);
        f[0] = 0;
        busy = cca_flags(s->det, n - s->win, n, s->win, f, 1) > 0 && f[0] != 0;
    }
    s->windows++;
    if (busy) { s->last_busy = s->t; s->busy_windows++; }
    if (busy && !s->buf_n) { s->buf_n = s->pre_n; s->pre_n = 0; }
    s->in_burst = busy || s->buf_n > 0;
    s->busy = busy;
    if (busy || s->buf_n) {
        s->buf_n++;
        s->quiet = busy ? 0 : s->quiet + s->win;
        if (s->quiet >= (long)(s->c.hang_s * s->c.fs)) { s->buf_n = 0; s->quiet = 0; s->bursts++; }
    } else if (s->pre_n < s->late) s->pre_n++;
}

long css_sense_feed(css_sense *s, const float *x, long n, int muted)
{
    long done = 0;
    if (!s) return 0;
    if (muted) { s->t += n; return 0; }     /* CssLink._rx: an own-TX block is skipped whole, the remainder kept */
    while (n > 0) {
        int k = s->win - s->rem_n < n ? s->win - s->rem_n : (int)n;
        memcpy(s->rem + s->rem_n, x, sizeof(float) * (size_t)k);
        s->rem_n += k; x += k; n -= k; s->t += k;
        if (s->rem_n == s->win) { window(s, s->rem); s->rem_n = 0; done++; }
    }
    return done;
}

int css_sense_open(const css_sense *s) { return s && (s->busy || s->in_burst); }

int css_sense_busy(const css_sense *s, int rx_busy, double settle_s)
{
    if (rx_busy) return 1;
    if (!s) return 0;
    return s->in_burst || (s->last_busy >= 0 && (double)(s->t - s->last_busy) / s->c.fs < settle_s);
}

void css_sense_stats_get(const css_sense *s, css_sense_stats *st)
{
    memset(st, 0, sizeof *st);
    if (!s) return;
    st->windows = s->windows; st->busy_windows = s->busy_windows; st->bursts = s->bursts;
    st->busy = s->busy; st->in_burst = s->in_burst;
    st->thr_db = lf_thr_db(s); st->floor_db = s->have_floor ? s->floor_db : -999.0;
    st->last_busy_age_s = s->last_busy < 0 ? 1e9 : (double)(s->t - s->last_busy) / s->c.fs;
}

void css_sense_describe(const css_sense *s, int rx_busy, double settle_s, char *out, int cap)
{
    css_sense_stats st;
    char b[400], fl[32];
    css_sense_stats_get(s, &st);
    if (st.floor_db > -998.0) sprintf(fl, "%.1f", st.floor_db); else strcpy(fl, "-");
    if (!s) sprintf(b, "busy=%d trk=%d in_burst=0 sense=none", rx_busy, rx_busy);
    else if (s->det) {
        char d[200];
        cca_spec_describe(&s->c.spec, d);
        sprintf(b, "busy=%d trk=%d in_burst=%d last_busy_age=%.1fs sense=signal (%.150s) windows=%ld busy_windows=%ld",
                css_sense_busy(s, rx_busy, settle_s), rx_busy, st.in_burst, st.last_busy_age_s > 1e8 ? -1.0 : st.last_busy_age_s,
                d, st.windows, st.busy_windows);
    } else
        sprintf(b, "busy=%d trk=%d in_burst=%d last_busy_age=%.1fs sense=level lvl_thr=%.1fdB floor=%sdB windows=%ld busy_windows=%ld",
                css_sense_busy(s, rx_busy, settle_s), rx_busy, st.in_burst, st.last_busy_age_s > 1e8 ? -1.0 : st.last_busy_age_s,
                st.thr_db, fl, st.windows, st.busy_windows);
    strncpy(out, b, (size_t)cap - 1); out[cap - 1] = 0;
}

int css_sense_last(const css_sense *s, double *rms)
{
    if (rms) *rms = s ? s->last_rms : 0.0;
    return s ? s->busy : 0;
}
