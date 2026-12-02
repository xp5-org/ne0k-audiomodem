/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ranging.c -- see ranging.h; a port of the Qt app's engine/ranging.py (respond / initiate / _settle). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ranging.h"

#define RPI 3.14159265358979323846
#define GAP_FRAC 0.05
#define LEAD_S 0.5
#define DETECT_DB 20.0
#define POLL_S 0.25
static const int BARKER[13] = { 1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1 };

typedef struct { double pos, score_db; } fid;

/* ---------------------------------------------------------------- FFT (radix 2, in place) */
static double *tw_c, *tw_s;
static long tw_n;

static int fft_plan(long n)
{
    long k;
    if (tw_n == n) return 0;
    free(tw_c); tw_c = (double *)malloc(sizeof(double) * (size_t)n); tw_s = tw_c ? tw_c + n / 2 : 0; tw_n = 0;
    if (!tw_c) return -1;
    for (k = 0; k < n / 2; k++) { tw_c[k] = cos(2.0 * RPI * k / n); tw_s[k] = -sin(2.0 * RPI * k / n); }
    tw_n = n;
    return 0;
}

static void fft(double *re, double *im, long n, int inv)
{
    long i, j, len, k, half, step;
    for (i = 1, j = 0; i < n; i++) {
        long bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { double t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (len = 2; len <= n; len <<= 1) {
        half = len >> 1; step = n / len;
        for (i = 0; i < n; i += len)
            for (k = 0; k < half; k++) {
                double wr = tw_c[k * step], wi = inv ? -tw_s[k * step] : tw_s[k * step];
                double *ar = re + i + k, *ai = im + i + k, *br = re + i + k + half, *bi = im + i + k + half;
                double tr = wr * *br - wi * *bi, ti = wr * *bi + wi * *br;
                *br = *ar - tr; *bi = *ai - ti; *ar += tr; *ai += ti;
            }
    }
}

/* ---------------------------------------------------------------- waveform */
static float *tmpl;            /* unit-amplitude preamble (the matched-filter template) */
static long tlen;
static float *sig;             /* lead silence + preamble x amplitude */
static long slen;
static double *tf_re, *tf_im;  /* template spectrum, cached per nfft */
static long tf_n;

static void chirp(double *out, int n, double f0, double f1, double dur)
{
    int i;
    for (i = 0; i < n; i++) {
        double t = (double)i * dur / n;
        out[i] = sin(2.0 * RPI * (f0 * t + 0.5 * (f1 - f0) / dur * t * t));
    }
}

double rng_burst_s(int fs, double sym)
{
    long n = (long)(fs * sym);
    return 13.0 * (double)(n + (long)(n * GAP_FRAC)) / fs;
}

static int make_wave(int fs, const rng_req *q)
{
    int n = (int)(fs * q->sym), gap = (int)(n * GAP_FRAC), b, i;
    long lead = (long)(LEAD_S * fs), pos = 0;
    double *up = (double *)malloc(sizeof(double) * 2 * (size_t)n), *dn;
    free(tmpl); free(sig); tmpl = sig = 0; tf_n = 0;
    if (!up) return -1;
    dn = up + n;
    chirp(up, n, q->f_min, q->f_max, q->sym); chirp(dn, n, q->f_max, q->f_min, q->sym);
    tlen = 13L * (n + gap);
    slen = lead + tlen;
    tmpl = (float *)calloc((size_t)tlen, sizeof(float));
    sig = (float *)calloc((size_t)slen, sizeof(float));
    if (!tmpl || !sig) { free(up); return -1; }
    for (b = 0; b < 13; b++) {
        for (i = 0; i < n; i++) tmpl[pos + i] = (float)(BARKER[b] ? up[i] : dn[i]);
        pos += n + gap;
    }
    for (i = 0; i < tlen; i++) sig[lead + i] = (float)(tmpl[i] * q->amp);
    free(up);
    return 0;
}

/* a burst sent on a clock `ratio` times ours arrives stretched by 1/ratio (np.interp of the template) */
static float *stretch(double ratio, long *nout)
{
    long n = (long)(tlen * ratio), i;
    float *o = (float *)malloc(sizeof(float) * (size_t)(n > 0 ? n : 1));
    if (!o) return 0;
    for (i = 0; i < n; i++) {
        double x = i / ratio;
        long k = (long)x;
        o[i] = k + 1 < tlen ? (float)(tmpl[k] + (x - k) * (tmpl[k + 1] - tmpl[k])) : tmpl[tlen - 1];
    }
    *nout = n;
    return o;
}

/* ---------------------------------------------------------------- detection */
static int cmp_d(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

static double pct(const double *v, long n, double q)       /* numpy percentile, linear */
{
    double *c, r, f;
    long i;
    if (n <= 0) return 0.0;
    c = (double *)malloc(sizeof(double) * (size_t)n);
    if (!c) return 0.0;
    memcpy(c, v, sizeof(double) * (size_t)n);
    qsort(c, (size_t)n, sizeof(double), cmp_d);
    f = q * (n - 1); i = (long)f;
    r = i + 1 < n ? c[i] + (f - i) * (c[i + 1] - c[i]) : c[i];
    free(c);
    return r;
}

/* |analytic cross-correlation| of the template t[tn] against cap[n]; env[i] = the template starting at cap[i].
   cache: t is THE template (its spectrum is kept per FFT size); else a one-off (a clock-stretched copy). */
static double *envelope(const float *cap, long n, const float *t, long tn, int cache)
{
    long nf = 1, i;
    double *re, *im, *env, *ar, *ai, *own = 0;
    while (nf < n + tn) nf <<= 1;
    if (fft_plan(nf) != 0) return 0;
    if (cache && tf_n == nf) { ar = tf_re; ai = tf_im; }
    else {
        own = (double *)calloc((size_t)nf * 2, sizeof(double));
        if (!own) return 0;
        ar = own; ai = own + nf;
        for (i = 0; i < tn; i++) ar[i] = t[i];
        fft(ar, ai, nf, 0);
        if (cache) { free(tf_re); tf_re = own; tf_im = own + nf; tf_n = nf; own = 0; }
    }
    re = (double *)calloc((size_t)nf * 2, sizeof(double));
    env = (double *)malloc(sizeof(double) * (size_t)n);
    if (!re || !env) { free(re); free(env); free(own); return 0; }
    im = re + nf;
    for (i = 0; i < n; i++) re[i] = cap[i];
    fft(re, im, nf, 0);
    for (i = 0; i < nf; i++) { double xr = re[i], xi = im[i]; re[i] = xr * ar[i] + xi * ai[i]; im[i] = xi * ar[i] - xr * ai[i]; }
    free(own);
    for (i = nf / 2 + 1; i < nf; i++) re[i] = im[i] = 0.0;      /* one-sided spectrum: no carrier ripple */
    for (i = 1; i < nf / 2; i++) { re[i] *= 2.0; im[i] *= 2.0; }
    fft(re, im, nf, 1);
    for (i = 0; i < n; i++) env[i] = sqrt(re[i] * re[i] + im[i] * im[i]) / nf;
    free(re);
    return env;
}

static double frac_pk(const double *a, long n, long k)
{
    if (k > 0 && k < n - 1) {
        double y0 = a[k - 1], y1 = a[k], y2 = a[k + 1], d = y0 - 2.0 * y1 + y2;
        if (d != 0.0) return k + 0.5 * (y0 - y2) / d;
    }
    return (double)k;
}

static double leading_edge(const double *env, long n, long p, int fs)
{
    long a = p - (long)(0.040 * fs), b = p + (long)(0.006 * fs) + 1, f0, k, e, w = (long)(0.001 * fs), i;
    double peak = 0.0, floor_ = 0.0, thr;
    if (a < 0) a = 0;
    if (b > n) b = n;
    for (i = a; i < b; i++) if (env[i] > peak) peak = env[i];
    f0 = a - (long)(0.040 * fs); if (f0 < 0) f0 = 0;
    if (a - f0 >= (long)(0.005 * fs)) floor_ = pct(env + f0, a - f0, 0.9);
    thr = floor_ * pow(10.0, 6.0 / 20.0);
    if (thr < peak * pow(10.0, -20.0 / 20.0)) thr = peak * pow(10.0, -20.0 / 20.0);
    if (thr > peak) thr = peak;
    for (e = a; e < b && env[e] < thr; e++) { }
    if (e >= b) e = b - 1;
    if (w < 1) w = 1;
    for (k = e, i = e; i < e + w && i < b; i++) if (env[i] > env[k]) k = i;
    return a + (frac_pk(env + a, b - a, k - a));
}

/* the `want` strongest bursts at least one template apart, by time; complete: drop one running past the end */
static int fiducials(const float *cap, long n, const float *t, long tn, int cache, int fs, int want, int complete, fid *out)
{
    double *env, *work, med;
    long last = n - tn, i;
    int got = 0, it;
    if (n < tn) return 0;
    env = envelope(cap, n, t, tn, cache);
    if (!env) return 0;
    med = pct(env, n, 0.5) + 1e-12;
    work = (double *)malloc(sizeof(double) * (size_t)n);
    if (!work) { free(env); return 0; }
    memcpy(work, env, sizeof(double) * (size_t)n);
    for (it = 0; it < want + 1; it++) {
        long k = 0, a, b;
        for (i = 1; i < n; i++) if (work[i] > work[k]) k = i;
        if (work[k] <= 0.0 || got == want) break;
        if (!(complete && k > last)) { out[got].pos = leading_edge(env, n, k, fs); out[got].score_db = 20.0 * log10(env[k] / med); got++; }
        a = k - tn < 0 ? 0 : k - tn; b = k + tn < n ? k + tn : n;
        for (i = a; i < b; i++) work[i] = 0.0;
    }
    if (got == 2 && out[1].pos < out[0].pos) { fid x = out[0]; out[0] = out[1]; out[1] = x; }
    free(env); free(work);
    return got;
}

/* ---------------------------------------------------------------- the state machine */
enum { S_IDLE, S_LISTEN, S_SETTLE, S_MARGIN, S_DRAIN, S_TAIL, S_OWN, S_REPLY, S_DONE };
static struct {
    int    st, fs, role, settle_it, next;            /* next: what follows S_SETTLE / S_TAIL */
    rng_req q;
    rng_io io;
    long   start, from, L, guard;
    double t_next, deadline, t_mark;
    fid    a, b;
    double settle_pos;
    char   err[200];
    char   state[80];
} R;

int rng_busy(void) { return R.st != S_IDLE && R.st != S_DONE; }
void rng_cancel(void) { R.st = S_IDLE; strcpy(R.state, "idle"); }
const char *rng_state(void) { return R.state[0] ? R.state : "idle"; }

double rng_speed(double temp_c)
{
    return temp_c <= -273.15 ? -1.0 : 331.3 * sqrt(1.0 + temp_c / 273.15);
}

double rng_distance(double rtt, double turn, double speed, double ppm, double bias)
{
    return (rtt - turn / (1.0 + ppm * 1e-6)) / 2.0 * speed + bias;
}

int rng_start(const rng_req *q, int fs, const rng_io *io, char *err, int errlen)
{
    if (rng_busy()) { sprintf(err, "%.*s", errlen - 1, "ranging already running"); return -1; }
    if (!(q->f_min >= 50 && q->f_min < q->f_max && q->f_max <= 24000 && q->f_max < 0.5 * fs)) { sprintf(err, "bad band %g-%g Hz", q->f_min, q->f_max); return -1; }
    if (q->sym < 0.02 || q->sym > 1.0) { sprintf(err, "symbol_dur %g s outside 0.02-1", q->sym); return -1; }
    if (q->amp <= 0.0 || q->amp > 1.0) { sprintf(err, "amplitude %g outside 0-1", q->amp); return -1; }
    memset(&R, 0, sizeof R);
    R.q = *q; R.io = *io; R.fs = fs; R.role = q->role;
    if (make_wave(fs, q) != 0) { sprintf(err, "%.*s", errlen - 1, "out of memory"); return -1; }
    R.L = tlen; R.guard = (long)(0.3 * fs);
    R.t_next = 0.0;
    R.st = q->role == RNG_RESPOND ? S_LISTEN : S_DRAIN;
    R.start = io->now(io->u);
    if (q->role == RNG_INIT) {
        R.start -= (long)(0.2 * fs);
        if (io->play(io->u, sig, slen) != 0) { sprintf(err, "%.*s", errlen - 1, "TX queue refused the burst"); return -1; }
        R.next = S_OWN;
        strcpy(R.state, "init: sending the request");
    } else strcpy(R.state, "respond: listening");
    R.deadline = -1.0;                              /* set on the first poll, on the caller's clock */
    return 0;
}

static long hist(long start, long n, float **out)
{
    long got;
    *out = (float *)malloc(sizeof(float) * (size_t)(n > 0 ? n : 1));
    if (!*out) return 0;
    got = R.io.history(R.io.u, start, n, *out);
    return got;
}

/* poll for `want` complete bursts in [from, now), newest window only (the FFT stays small) */
static int listen_once(long from, double min_db, fid *f)
{
    long now = R.io.now(R.io.u), s = from, n, win = R.L + (long)(2 * POLL_S * R.fs) + R.fs;
    float *x;
    fid g[2];
    int k;
    if (now - s > win) s = now - win;
    n = now - s;
    if (n < R.L) return 0;
    n = hist(s, n, &x);
    k = fiducials(x, n, tmpl, tlen, 1, R.fs, 1, 1, g);
    free(x);
    if (k >= 1 && g[0].score_db >= min_db) { f->pos = g[0].pos + s; f->score_db = g[0].score_db; return 1; }
    return 0;
}

static void fail(const char *why) { sprintf(R.err, "%.190s", why); R.st = S_DONE; }

static void refine_abs(fid *f, double ratio)
{
    long n2, a, n, got;
    float *t2 = stretch(ratio, &n2), *x;
    fid g[1];
    if (!t2) return;
    a = (long)f->pos - (long)(0.05 * R.fs);
    n = (long)f->pos + n2 + (long)(0.05 * R.fs) - a;
    got = hist(a, n, &x);
    if (got > 0 && fiducials(x, got, t2, n2, 0, R.fs, 1, 0, g) == 1) f->pos = a + g[0].pos;
    free(x); free(t2);
}

static void save_wav(const char *path, long from)
{
    long now = R.io.now(R.io.u), n = now - from, i;
    float *x;
    FILE *fp;
    unsigned char h[44];
    unsigned long v;
    n = hist(from, n, &x);
    fp = fopen(path, "wb");
    if (!fp || n <= 0) { if (fp) fclose(fp); free(x); return; }
    memcpy(h, "RIFF\0\0\0\0WAVEfmt \20\0\0\0\1\0\1\0\0\0\0\0\0\0\0\0\2\0\20\0data\0\0\0\0", 44);
    v = 36UL + 2UL * (unsigned long)n; h[4] = (unsigned char)v; h[5] = (unsigned char)(v >> 8); h[6] = (unsigned char)(v >> 16); h[7] = (unsigned char)(v >> 24);
    v = (unsigned long)R.fs; h[24] = (unsigned char)v; h[25] = (unsigned char)(v >> 8); h[26] = (unsigned char)(v >> 16);
    v = 2UL * (unsigned long)R.fs; h[28] = (unsigned char)v; h[29] = (unsigned char)(v >> 8); h[30] = (unsigned char)(v >> 16);
    v = 2UL * (unsigned long)n; h[40] = (unsigned char)v; h[41] = (unsigned char)(v >> 8); h[42] = (unsigned char)(v >> 16); h[43] = (unsigned char)(v >> 24);
    fwrite(h, 1, 44, fp);
    for (i = 0; i < n; i++) {
        double s = x[i] * 32767.0;
        int q = s > 32767.0 ? 32767 : s < -32768.0 ? -32768 : (int)(s < 0 ? s - 0.5 : s + 0.5);
        fputc(q & 255, fp); fputc((q >> 8) & 255, fp);
    }
    fclose(fp); free(x);
}

static int rows_out(char *rows, int cap)
{
    int ini = R.role == RNG_INIT, o = 0;
    double iv = (R.b.pos - R.a.pos) / R.fs;
    char *p = rows;
    (void)cap;
    if (R.err[0]) { o = sprintf(p, "range.ok=no\nrange.error=%s\n", R.err); return o; }
    p += sprintf(p, "range.ok=yes\nrange.role=%s\nrange.fs=%d\n", ini ? "initiator" : "responder", R.fs);
    p += sprintf(p, "range.%s=%.7f\n", ini ? "rtt_s" : "turnaround_s", iv);
    p += sprintf(p, "range.%s=%.2f\nrange.%s=%.2f\n", ini ? "req_tx" : "req_rx", R.a.pos, ini ? "reply_rx" : "reply_tx", R.b.pos);
    p += sprintf(p, "range.self_db=%.1f\nrange.peer_db=%.1f\n", ini ? R.a.score_db : R.b.score_db, ini ? R.b.score_db : R.a.score_db);
    p += sprintf(p, "range.band_hz=%g-%g\nrange.symbol_dur=%g\nrange.amplitude=%g\nrange.burst_s=%.2f\n",
                 R.q.f_min, R.q.f_max, R.q.sym, R.q.amp, (double)tlen / R.fs);
    if (R.q.save[0]) p += sprintf(p, "range.saved=%.200s\n", R.q.save);
    return (int)(p - rows);
}

int rng_poll(double t, char *rows, int cap)
{
    long now;
    fid f;
    if (R.st == S_IDLE) return -1;
    if (R.st == S_DONE) {
        rows_out(rows, cap);
        strcpy(R.state, R.err[0] ? "failed" : "done");
        R.st = S_IDLE;
        return 1;
    }
    if (R.deadline < 0.0) {                          /* first poll: deadlines on the caller's clock */
        R.deadline = R.st == S_LISTEN ? t + (R.q.secs > 0 ? R.q.secs : 60.0) : t + (double)slen / R.fs + 10.0;
        R.t_next = t;
    }
    if (t < R.t_next) return 0;
    R.t_next = t + POLL_S;
    now = R.io.now(R.io.u);
    switch (R.st) {
    case S_LISTEN:                                   /* respond: the initiator's request */
        if (listen_once(R.start, DETECT_DB, &f)) {
            R.settle_pos = f.pos; R.from = R.start; R.settle_it = 0; R.next = S_MARGIN;
            R.st = S_SETTLE; R.deadline = t + (double)R.L / R.fs * 3 + 5; strcpy(R.state, "respond: request heard, settling");
        } else if (t >= R.deadline) {
            char m[160]; sprintf(m, "no ranging burst heard in %g s (same band= / sym= on both hosts?)", R.q.secs > 0 ? R.q.secs : 60.0); fail(m);
        }
        break;
    case S_SETTLE: {                                 /* re-time once the whole burst is in, until it stops moving */
        long a, n, got;
        float *x;
        fid g[1];
        if (now < R.settle_pos + 2 * R.L + R.guard) {
            if (t >= R.deadline) fail("burst never completed (request still arriving at the deadline)");
            break;
        }
        a = (long)R.settle_pos - 2 * R.L; if (a < R.from) a = R.from;
        n = (long)R.settle_pos + 2 * R.L + R.guard - a;
        got = hist(a, n, &x);
        if (got <= 0 || fiducials(x, got, tmpl, tlen, 1, R.fs, 1, 1, g) < 1 || g[0].score_db < DETECT_DB - 6.0) { free(x); fail("ranging burst lost on re-timing"); break; }
        free(x);
        f.pos = g[0].pos + a; f.score_db = g[0].score_db;
        if (fabs(f.pos - R.settle_pos) <= 0.002 * R.fs) {
            if (R.role == RNG_RESPOND) { R.a = f; R.st = S_MARGIN; R.t_mark = t + R.q.margin; strcpy(R.state, "respond: replying"); }
            else { R.b = f; R.st = S_TAIL; R.t_mark = t + 0.5; R.next = S_DONE; strcpy(R.state, "init: reply timed"); }
            R.t_next = t;
        } else if (++R.settle_it >= 8) fail("request position never settled");
        else R.settle_pos = f.pos;
    } break;
    case S_MARGIN:
        if (t >= R.t_mark) {
            if (R.io.play(R.io.u, sig, slen) != 0) { fail("TX queue refused the reply"); break; }
            R.st = S_DRAIN; R.next = S_OWN; R.deadline = t + (double)slen / R.fs + 10.0;
        } else R.t_next = R.t_mark;
        break;
    case S_DRAIN:
        if (!R.io.tx_busy(R.io.u)) {
            R.st = S_TAIL; R.t_mark = t + 0.5; R.t_next = R.t_mark;
            if (R.role == RNG_INIT) strcpy(R.state, "init: listening for own request");
        } else if (t >= R.deadline) fail("TX did not drain");
        break;
    case S_TAIL:
        if (t < R.t_mark) { R.t_next = R.t_mark; break; }
        if (R.next == S_DONE) {
            if (R.q.ppm != 0.0) refine_abs(&R.b, 1.0 / (1.0 + R.q.ppm * 1e-6));
            if (R.q.save[0]) save_wav(R.q.save, R.start);
            R.st = S_DONE; R.t_next = t;
            break;
        }
        R.st = S_OWN; R.deadline = t + (R.role == RNG_INIT ? 3.0 : 2.0); R.t_next = t;
        break;
    case S_OWN:                                      /* our own burst, heard back */
        if (listen_once(R.role == RNG_INIT ? R.start : (long)R.a.pos + R.L, DETECT_DB, &f)) {
            if (R.role == RNG_RESPOND) {
                R.b = f;
                if (R.q.ppm != 0.0) refine_abs(&R.a, 1.0 + R.q.ppm * 1e-6);
                if (R.q.save[0]) save_wav(R.q.save, (long)R.a.pos - (long)(0.2 * R.fs));
                R.st = S_DONE; R.t_next = t;
            } else {
                R.a = f; R.from = (long)R.a.pos + R.L;
                R.st = S_REPLY; R.deadline = t + (R.q.secs > 0 ? R.q.secs : 20.0); strcpy(R.state, "init: waiting for the reply");
            }
        } else if (t >= R.deadline)
            fail(R.role == RNG_INIT ? "did not hear its own request (speaker muted or mic not hearing it?)"
                                    : "did not hear its own reply (speaker muted or mic not hearing it?)");
        break;
    case S_REPLY:
        if (listen_once(R.from, DETECT_DB, &f)) {
            R.settle_pos = f.pos; R.settle_it = 0; R.st = S_SETTLE; R.deadline = t + (double)R.L / R.fs * 3 + 5;
        } else if (t >= R.deadline) {
            char m[160]; sprintf(m, "no reply within %g s (is RANGE RESPOND armed on the other host?)", R.q.secs > 0 ? R.q.secs : 20.0); fail(m);
        }
        break;
    default: break;
    }
    return 0;
}
