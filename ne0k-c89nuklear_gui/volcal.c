/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* volcal.c -- the OS output-volume sweep, C89; volcal.h says what it does. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "volcal.h"
#include "calib.h"
#include "fftc.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SYNC_DB        -15.0
#define MT_S           0.8
#define TONE_S         0.6
#define GAP_S          0.15
#define TAIL_S         0.35
#define SINAD_TOL_DB   1.0
#define THD_MAX_DB     -20.0
#define COMP_DB        1.5
#define THD_RISE_DB    3.0
#define REF_SNR_DB     20.0
#define MIN_CONTROL_DB 6.0
#define SYNC_MIN_DB    25.0

static double vdb(double x) { return x > 1e-20 ? 10.0 * log10(x) : -200.0; }       /* calibrate._db */
static double amp(double db) { return pow(10.0, db / 20.0); }                       /* calibrate._a */

static double pyround(double x)                  /* Python round(): halves to even */
{
    double r = floor(x + 0.5);
    if (r - x == 0.5 && fmod(r, 2.0) != 0.0) r -= 1.0;
    return r;
}

static double meansq_d(const double *x, long n)
{
    double s = 0.0;
    long i;
    if (n <= 0) return 0.0;
    for (i = 0; i < n; i++) s += x[i] * x[i];
    return s / (double)n;
}

/* the fundamental and harmonics 2..5 of a pure tone on bin tb: Hann frames, each summed over its lobe */
static void tone_powers(const double *x, long nx, int n_seg, int tb, double *fund, double *harm)
{
    long m = nx / n_seg, f, k, nb = n_seg / 2 + 1;
    double *re, *im, *P, *win;
    int h;
    *fund = *harm = 0.0;
    if (m == 0) return;
    re = (double *)malloc(sizeof(double) * (size_t)n_seg); im = (double *)malloc(sizeof(double) * (size_t)n_seg);
    P = (double *)calloc((size_t)nb, sizeof(double)); win = (double *)malloc(sizeof(double) * (size_t)n_seg);
    if (!re || !im || !P || !win) { free(re); free(im); free(P); free(win); return; }
    for (k = 0; k < n_seg; k++) win[k] = 0.5 - 0.5 * cos(2.0 * M_PI * (double)k / (double)(n_seg - 1));   /* np.hanning */
    for (f = 0; f < m; f++) {
        for (k = 0; k < n_seg; k++) { re[k] = x[f * n_seg + k] * win[k]; im[k] = 0.0; }
        fftc_pow2(re, im, n_seg, 0);
        for (k = 0; k < nb; k++) P[k] += re[k] * re[k] + im[k] * im[k];
    }
    for (k = 0; k < nb; k++) P[k] /= (double)m;
#define BAND(b, out) do { long a_ = (b) - 3 < 0 ? 0 : (b) - 3, e_ = (b) + 4 > nb ? nb : (b) + 4, j_; out = 0.0; \
                          for (j_ = a_; j_ < e_; j_++) out += P[j_]; } while (0)
    BAND(tb, *fund);
    for (h = 2; h < 6; h++) if ((long)h * tb + 4 < nb) { double v; BAND((long)h * tb, v); *harm += v; }
#undef BAND
    free(re); free(im); free(P); free(win);
}

void vc_free_burst(vc_burst *b)
{
    if (!b) return;
    free(b->sig); free(b->bins); free(b->empty); free(b->sync);
    memset(b, 0, sizeof *b);
}

int vc_make_burst(vc_burst *b, int fs, double f0, double f1, double level_db)
{
    double pk = amp(level_db), rms, *one = 0, *mt = 0, *tone = 0, *sp = 0, *ref = 0, fu, ha;
    long none = 0, nmt = 0, ntone = (long)(TONE_S * fs), ngap = (long)(GAP_S * fs), ntail = (long)(TAIL_S * fs), w, k, at;
    int tb, n_seg;
    memset(b, 0, sizeof *b);
    n_seg = fs <= 48000 ? 4096 : 8192;
    b->fs = fs; b->n_seg = n_seg; b->band[0] = f0; b->band[1] = f1; b->level_db = level_db;
    if (cal_tone_grid(fs, f0, f1, n_seg, &b->bins, &b->nbins, &b->empty, &b->nempty) != 0) return -1;
    one = cal_multitone(fs, b->bins, b->nbins, n_seg, 2.0 * n_seg / fs, 1.0, 7, &none);
    if (!one || none < n_seg / 2 + n_seg) goto fail;
    rms = sqrt(meansq_d(one + n_seg / 2, n_seg));
    b->tone_peak = pk * rms * sqrt(2.0); if (b->tone_peak > 1.0) b->tone_peak = 1.0;
    tb = (int)pyround((f0 * 1.5 > 600.0 ? f0 * 1.5 : 600.0) * n_seg / fs);
    while (tb * 5 >= n_seg / 2 && tb > 1) tb /= 2;
    b->tone_bin = tb;
    b->sync = cal_sync_chirp(fs, f0, f1, amp(SYNC_DB), &b->nsync);
    mt = cal_multitone(fs, b->bins, b->nbins, n_seg, MT_S, pk, 7, &nmt);
    tone = (double *)malloc(sizeof(double) * (size_t)ntone);
    if (!b->sync || !mt || !tone) goto fail;
    for (k = 0; k < ntone; k++) tone[k] = b->tone_peak * sin(2.0 * M_PI * tb * (double)k / n_seg);
    w = (long)(0.01 * fs);
    for (k = 0; k < w; k++) {                    /* 0.5 - 0.5 cos(linspace(0, pi, w)) */
        double r = 0.5 - 0.5 * cos(w == 1 ? 0.0 : k == w - 1 ? M_PI : (double)k * (M_PI / (double)(w - 1)));
        tone[k] *= r; tone[ntone - 1 - k] *= r;
    }
    b->n = b->nsync + ngap + nmt + ngap + ntone + ntail;
    b->sig = (float *)calloc((size_t)b->n, sizeof(float));
    if (!b->sig) goto fail;
    at = 0;
    for (k = 0; k < b->nsync; k++) b->sig[at + k] = (float)b->sync[k];
    at += b->nsync + ngap; b->mt[0] = at;
    for (k = 0; k < nmt; k++) b->sig[at + k] = (float)mt[k];
    at += nmt; b->mt[1] = at; at += ngap; b->tone[0] = at;
    for (k = 0; k < ntone; k++) b->sig[at + k] = (float)tone[k];
    b->tone[1] = at + ntone;
    /* sent power per multitone bin and in the pure tone's bin */
    sp = (double *)malloc(sizeof(double) * (size_t)(n_seg / 2 + 1));
    ref = (double *)malloc(sizeof(double) * (size_t)(2 * n_seg));
    if (!sp || !ref) goto fail;
    for (k = 0; k < n_seg; k++) ref[k] = one[n_seg / 2 + k] * pk;
    cal_seg_spectrum(ref, n_seg, n_seg, sp);
    b->tx_bin_p = 0.0;
    for (k = 0; k < b->nbins; k++) b->tx_bin_p += sp[b->bins[k]];
    b->tx_bin_p /= b->nbins;
    for (k = 0; k < 2 * n_seg; k++) ref[k] = b->tone_peak * sin(2.0 * M_PI * tb * (double)k / n_seg);
    tone_powers(ref, 2L * n_seg, n_seg, tb, &fu, &ha);
    b->tx_tone_p = fu;
    free(one); free(mt); free(tone); free(sp); free(ref);
    return 0;
fail:
    free(one); free(mt); free(tone); free(sp); free(ref);
    vc_free_burst(b);
    return -1;
}

static long clampl(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }

void vc_measure_step(const vc_burst *b, const float *rec32, long nrec, const float *idle32, long nidle,
                     double volume, int have_vdb, double volume_db, vc_step *st)
{
    int fs = b->fs, n_seg = b->n_seg;
    long k, o, edge = (long)(0.1 * fs), a, e, nb = n_seg / 2 + 1;
    double *rec = 0, *idle = 0, *sp = 0, *fl = 0, lag = 0.0, tone_p, s, mx;
    memset(st, 0, sizeof *st);
    st->volume = volume; st->have_vdb = have_vdb; st->volume_db = volume_db;
    st->gain_db = st->snr_db = st->sinad_db = st->tone_gain_db = st->rx_peak_db = -200.0;
    rec = (double *)malloc(sizeof(double) * (size_t)(nrec > 0 ? nrec : 1));
    idle = (double *)malloc(sizeof(double) * (size_t)(nidle > 0 ? nidle : 1));
    sp = (double *)malloc(sizeof(double) * (size_t)nb); fl = (double *)malloc(sizeof(double) * (size_t)nb);
    if (!rec || !idle || !sp || !fl) { strcpy(st->error, "out of memory"); goto done; }
    for (k = 0; k < nrec; k++) rec[k] = rec32[k];
    for (k = 0; k < nidle; k++) idle[k] = idle32[k];
    st->idle_rms_db = nidle ? vdb(meansq_d(idle, nidle)) : -200.0;
    if (nrec < b->n) { strcpy(st->error, "recording shorter than the burst"); goto done; }
    if (cal_xcorr_peak(rec, nrec - b->n + b->nsync, b->sync, b->nsync, &lag, &st->sync_db) != 0) {
        strcpy(st->error, "recording shorter than the burst"); goto done;
    }
    if (st->sync_db < SYNC_MIN_DB) { sprintf(st->error, "burst not heard (sync %.1f dB)", st->sync_db); goto done; }
    o = (long)pyround(lag);
    if (o + b->n - (long)(TAIL_S * fs) > nrec) { strcpy(st->error, "burst ran past the end of the recording"); goto done; }
    st->heard = 1;
    a = clampl(o + b->mt[0] + edge, 0, nrec); e = clampl(o + b->mt[1] - (long)(0.02 * fs), a, nrec);
    cal_seg_spectrum(rec + a, e - a, n_seg, sp);
    if (nidle >= n_seg) cal_seg_spectrum(idle, nidle, n_seg, fl);
    else for (k = 0; k < nb; k++) fl[k] = 1e-30;
    tone_p = 0.0; for (k = 0; k < b->nbins; k++) tone_p += sp[b->bins[k]]; tone_p /= b->nbins;
    st->gain_db = vdb(tone_p / b->tx_bin_p);
    s = 0.0; for (k = 0; k < b->nbins; k++) s += fl[b->bins[k]]; s /= b->nbins;
    st->snr_db = vdb(tone_p / (s + 1e-30));
    s = 0.0; for (k = 0; k < b->nempty; k++) s += sp[b->empty[k]]; s /= b->nempty;
    st->sinad_db = vdb(tone_p / (s + 1e-30));
    a = clampl(o + b->mt[0], 0, nrec); e = clampl(o + b->tone[1], a, nrec);
    mx = 0.0;
    for (k = a; k < e; k++) { double v = fabs(rec[k]); if (v > mx) mx = v; if (v >= 0.999) st->clipped++; }
    st->rx_peak_db = 20.0 * log10(mx + 1e-12);
    {
        long ea = clampl(o + b->mt[0] + (long)(0.02 * fs), 0, nrec), ee = clampl(o + b->mt[0] + (long)(0.12 * fs), ea, nrec);
        long la = clampl(o + b->mt[1] - (long)(0.32 * fs), 0, nrec), le = clampl(o + b->mt[1] - (long)(0.02 * fs), la, nrec);
        st->settle_db = vdb(meansq_d(rec + la, le - la)) - vdb(meansq_d(rec + ea, ee - ea));
    }
    a = clampl(o + b->tone[0] + edge, 0, nrec); e = clampl(o + b->tone[1] - (long)(0.02 * fs), a, nrec);
    {
        double fu, ha;
        tone_powers(rec + a, e - a, n_seg, b->tone_bin, &fu, &ha);
        if (fu > 0.0) { st->thd_db = vdb(ha / fu); st->tone_gain_db = vdb(fu / b->tx_tone_p); }
    }
done:
    free(rec); free(idle); free(sp); free(fl);
}

int vc_volume_grid(double lo, double hi, int n, double *out)
{
    int i;
    if (n < 2) n = 2;
    if (n > VC_MAX_STEPS) n = VC_MAX_STEPS;
    for (i = 0; i < n; i++) out[i] = pyround((lo + (hi - lo) * i / (n - 1)) * 1000.0) / 1000.0;
    return n;
}

int vc_past_knee(const vc_step *steps, int n)
{
    int i, heard = 0;
    double best = -1e9;
    const vc_step *s = n > 0 ? &steps[n - 1] : 0;
    for (i = 0; i < n; i++) if (steps[i].heard) { heard++; if (steps[i].sinad_db > best) best = steps[i].sinad_db; }
    if (!s || !s->heard || heard < 3) return 0;
    return s->clipped || (s->sinad_db < best - 8.0 && s->thd_db > -15.0);
}

typedef struct { char *p; int cap, len; } rowbuf;

static void row(rowbuf *r, const char *k, const char *v)
{
    int n;
    if (r->len >= r->cap - 1) return;
    n = (int)strlen(k) + (int)strlen(v) + 6;
    if (r->len + n >= r->cap) return;
    r->len += sprintf(r->p + r->len, "vol.%s=%s\n", k, v);
}

int vc_analyse(const vc_step *steps, int n, double level_db, char *rows, int cap, double *rec_volume)
{
    rowbuf R;
    char v[400], k[40], why_stop[300], reason[400], verdict[200];
    int heard[VC_MAX_STEPS], nh = 0, i, j, control_ok, have_line = 0, have_comp[VC_MAX_STEPS], best, thd_min, ncand = 0;
    int cand[VC_MAX_STEPS], stopped = 0, pick = -1;
    double control_db = 0.0, comp[VC_MAX_STEPS], slope = 0.0, icpt = 0.0, idle_change = 0.0, stop_v = 0.0;
    R.p = rows; R.cap = cap; R.len = 0; rows[0] = 0;
    *rec_volume = -1.0;
    if (n > VC_MAX_STEPS) n = VC_MAX_STEPS;
    for (i = 0; i < n; i++) if (steps[i].heard) heard[nh++] = i;
    if (!nh) {
        row(&R, "ok", "no");
        row(&R, "error", "the burst was not heard at any volume (speaker muted / wrong device / mic dead?)");
        sprintf(v, "%.0f", level_db); row(&R, "level_dbfs", v);
        for (i = 0; i < n; i++) {
            const vc_step *s = &steps[i];
            sprintf(k, "step%03d", (int)pyround(s->volume * 100.0));
            sprintf(v, "vol=%.2f os_db=%s heard=no idle=%.1f %s", s->volume, "?", s->idle_rms_db, s->error);
            if (s->have_vdb) sprintf(v, "vol=%.2f os_db=%.1f heard=no idle=%.1f %s", s->volume, s->volume_db, s->idle_rms_db, s->error);
            row(&R, k, v);
        }
        row(&R, "control_db", "0.0"); row(&R, "control", "no"); row(&R, "slider_slope", "n/a");
        row(&R, "idle_change_db", "+0.0"); row(&R, "best_sinad_db", "-200.0"); row(&R, "peak_volume", "n/a");
        row(&R, "rec_reason", ""); row(&R, "verdict", "not-heard");
        return R.len;
    }
    control_db = nh > 1 ? steps[heard[nh - 1]].gain_db - steps[heard[0]].gain_db : 0.0;
    control_ok = control_db >= MIN_CONTROL_DB;
    {   /* compression: gain against a line fitted through the first well-heard steps the OS reports a dB for */
        double x[3], y[3];
        int nf = 0;
        for (i = 0; i < n && nf < 3; i++)
            if (steps[i].heard && steps[i].snr_db >= REF_SNR_DB && steps[i].have_vdb) { x[nf] = steps[i].volume_db; y[nf] = steps[i].gain_db; nf++; }
        if (nf >= 2) {
            double lo = x[0], hi = x[0], mx = 0.0, my = 0.0, sxx = 0.0, sxy = 0.0;
            for (i = 1; i < nf; i++) { if (x[i] < lo) lo = x[i]; if (x[i] > hi) hi = x[i]; }
            if (hi - lo > 1.0) {
                for (i = 0; i < nf; i++) { mx += x[i]; my += y[i]; }
                mx /= nf; my /= nf;
                for (i = 0; i < nf; i++) { sxx += (x[i] - mx) * (x[i] - mx); sxy += (x[i] - mx) * (y[i] - my); }
                slope = sxy / sxx; icpt = my - slope * mx; have_line = 1;
            }
        }
    }
    for (i = 0; i < n; i++) {
        have_comp[i] = have_line && steps[i].heard && steps[i].have_vdb;
        comp[i] = have_comp[i] ? steps[i].gain_db - (slope * steps[i].volume_db + icpt) : 0.0;
    }
    {
        int first = -1, last = -1;
        for (i = 0; i < n; i++) if (steps[i].idle_rms_db > -200.0) { if (first < 0) first = i; last = i; }
        idle_change = first >= 0 && last != first ? steps[last].idle_rms_db - steps[first].idle_rms_db : 0.0;
    }
    best = heard[0];
    for (j = 1; j < nh; j++) if (steps[heard[j]].sinad_db > steps[best].sinad_db) best = heard[j];
    {   /* thd_min over the well-heard steps, else over all heard */
        int ng = 0;
        thd_min = -1;
        for (j = 0; j < nh; j++) if (steps[heard[j]].snr_db >= REF_SNR_DB) {
            ng++;
            if (thd_min < 0 || steps[heard[j]].thd_db < steps[thd_min].thd_db) thd_min = heard[j];
        }
        if (!ng) { thd_min = heard[0]; for (j = 1; j < nh; j++) if (steps[heard[j]].thd_db < steps[thd_min].thd_db) thd_min = heard[j]; }
    }
    why_stop[0] = 0;
    for (j = 0; j < nh; j++) {
        const vc_step *s = &steps[heard[j]];
        stop_v = s->volume;
        if (s->clipped) { sprintf(why_stop, "mic clips at volume %.2f", s->volume); stopped = 1; break; }
        if (s->volume > steps[thd_min].volume && s->thd_db > steps[thd_min].thd_db + THD_RISE_DB) {
            sprintf(why_stop, "tone THD+N up %.1f dB at volume %.2f (speaker distortion onset; best %.1f dB at %.2f)",
                    s->thd_db - steps[thd_min].thd_db, s->volume, steps[thd_min].thd_db, steps[thd_min].volume);
            stopped = 1; break;
        }
        if (s->thd_db > THD_MAX_DB && s->volume > steps[best].volume) {
            sprintf(why_stop, "tone THD+N %.1f dB at volume %.2f", s->thd_db, s->volume); stopped = 1; break;
        }
        if (have_comp[heard[j]] && comp[heard[j]] < -COMP_DB) {
            sprintf(why_stop, "gain %+.1f dB below the slider's line at volume %.2f (compression)", comp[heard[j]], s->volume);
            stopped = 1; break;
        }
        if (s->sinad_db >= steps[best].sinad_db - SINAD_TOL_DB && s->thd_db <= THD_MAX_DB) cand[ncand++] = heard[j];
    }
    if (!ncand && why_stop[0]) {                 /* stopped before the SINAD plateau: the last clean step before the stop */
        for (j = 0; j < nh; j++) {
            const vc_step *s = &steps[heard[j]];
            if (stopped && s->volume < stop_v && s->thd_db <= THD_MAX_DB && !s->clipped) { cand[0] = heard[j]; ncand = 1; }
        }
    }
    verdict[0] = 0;
#define VADD(t) do { if (verdict[0]) strcat(verdict, ","); strcat(verdict, t); } while (0)
    if (!control_ok) VADD("no-volume-control");
    if (ncand) {
        const vc_step *top = &steps[heard[nh - 1]];
        pick = cand[ncand - 1];
        *rec_volume = steps[pick].volume;
        if (pick == heard[nh - 1] && !why_stop[0]) {
            sprintf(reason, "still clean at the loudest volume tried (%.2f): SINAD %.1f dB%s", top->volume,
                    steps[pick].sinad_db, top->volume >= 0.99 ? "" : ", try a higher top");
            VADD("clean-to-top");
        } else {
            sprintf(reason, "SINAD %.1f dB (best %.1f dB at %.2f)", steps[pick].sinad_db, steps[best].sinad_db, steps[best].volume);
            if (why_stop[0]) { strcat(reason, "; stopped: "); strncat(reason, why_stop, sizeof reason - strlen(reason) - 1); }
        }
    } else {
        if (why_stop[0]) strcpy(reason, why_stop);
        else sprintf(reason, "no step reached THD <= %g dB", THD_MAX_DB);
        VADD("distorts-everywhere");
    }
    for (j = 0; j < nh; j++) if (steps[heard[j]].clipped) { VADD("mic-clips"); break; }
    for (j = 0; j < nh; j++) if (steps[heard[j]].settle_db < -3.0) { VADD("agc-suspect"); break; }
    if (steps[best].sinad_db < 15.0) VADD("low-sinad");
    if (nh < n) VADD("quiet-steps-unheard");
    if (!verdict[0]) strcpy(verdict, "ok");
#undef VADD
    row(&R, "ok", "yes");
    sprintf(v, "%.0f", level_db); row(&R, "level_dbfs", v);
    for (i = 0; i < n; i++) {
        const vc_step *s = &steps[i];
        char od[32], cp[32];
        if (s->have_vdb) sprintf(od, "%.1f", s->volume_db); else strcpy(od, "?");
        sprintf(k, "step%03d", (int)pyround(s->volume * 100.0));
        if (!s->heard) { sprintf(v, "vol=%.2f os_db=%s heard=no idle=%.1f %s", s->volume, od, s->idle_rms_db, s->error); row(&R, k, v); continue; }
        if (have_comp[i]) sprintf(cp, "%+.1f", comp[i]); else strcpy(cp, "n/a");
        sprintf(v, "vol=%.2f os_db=%s gain=%.1f snr=%.1f sinad=%.1f thdn=%.1f comp=%s rx_peak=%.1f clipped=%ld settle=%+.1f idle=%.1f",
                s->volume, od, s->gain_db, s->snr_db, s->sinad_db, s->thd_db, cp, s->rx_peak_db, s->clipped, s->settle_db, s->idle_rms_db);
        row(&R, k, v);
    }
    sprintf(v, "%.1f", control_db); row(&R, "control_db", v);
    row(&R, "control", control_ok ? "yes" : "no");
    if (have_line) sprintf(v, "%.2f", slope); else strcpy(v, "n/a");
    row(&R, "slider_slope", v);
    sprintf(v, "%+.1f", idle_change); row(&R, "idle_change_db", v);
    sprintf(v, "%.1f", steps[best].sinad_db); row(&R, "best_sinad_db", v);
    sprintf(v, "%.2f", steps[best].volume); row(&R, "peak_volume", v);
    if (*rec_volume >= 0.0) {
        sprintf(v, "%.2f", *rec_volume); row(&R, "rec_volume", v);
        sprintf(v, "%d", (int)pyround(*rec_volume * 100.0)); row(&R, "rec_volume_pct", v);
        sprintf(v, "%.2f", amp(level_db - 3.0)); row(&R, "ofdm_amplitude_hint", v);
    }
    row(&R, "rec_reason", reason);
    row(&R, "verdict", verdict);
    return R.len;
}
