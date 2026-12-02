/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* aio.c -- real sample I/O under the modem.  See aio.h for the address forms.
 *
 * Two rings, one lock: RX (device -> GUI thread, AIO_HISTORY_S deep so CAPTURE can look back) and TX
 * (GUI thread -> device).  Each open direction has one mover: a thread blocked on the device (Pulse,
 * ALSA, a child process's pipe, a socket), a real-time paced thread (file:, loop:, null:), or the
 * CoreAudio AudioQueue callbacks (aio_mac.c).  Pulse and ALSA are loaded with dlopen() at open time,
 * so the binary links neither and runs on a machine that has only one of them.
 *
 * I/Q sockets (iq:, gr:) follow the Qt app's iq_backend: the medium is the sample clock, so for every
 * block RECEIVED exactly as many TX samples go back (zeros when idle), after a 0.5 s primed lead.
 */
#define _XOPEN_SOURCE 600
#ifdef __APPLE__
#define _DARWIN_C_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <poll.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <sys/stat.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include <arpa/inet.h>
#ifndef __APPLE__
#include <dlfcn.h>
#endif
#ifdef AIO_PORT_N
#include "aio_rename.h"                  /* port AIO_PORT_N: every public name aio<N>_..., aio_ops.h */
#endif
#include "aio.h"
#include "aio_ops.h"
#include "drift.h"
#include "txgate.h"
#include "sdrsvc.h"

#define PI 3.14159265358979323846
#define BLK_DIV 50                       /* device blocks of 20 ms */
#define TX_LEAD_S 0.5                    /* I/Q medium: zeros primed once (iq_backend.TX_LEAD_S) */
#define HN 63                            /* Hilbert FIR taps (odd); delay (HN-1)/2 */

enum { K_NONE, K_PULSE, K_ALSA, K_CA, K_IQ, K_GR, K_RTL, K_CMD, K_FILE, K_LOOP, K_NULL, K_SDR };

typedef struct {
    int    kind, out, ch, swap;          /* ch 2 = stereo I/Q; swap = /qi */
    int    spread;                       /* a mono sink opened stereo, output.tx_channels: 1 left, 2 right only     */
    int    sfmt;                         /* pulse:, alsa: samples, #b24 / #b32f: 0 s16, 1 s32, 2 float32           */
    int    pick;                         /* a mono source from one side of a stereo device, #left 1 / #right 2      */
    char   dev[256];                     /* address after the scheme, suffix removed */
    void  *h;                            /* pa_simple*, snd_pcm_t*, aio_ca* */
    int    fd;                           /* child pipe / socket / -1 */
    pid_t  pid;
    FILE  *wav;                          /* file: */
    long   wav_frames;
    int    wav_ch, wav_float;
    double noise;                        /* loop: AWGN rms */
    double ppm;                          /* loop: the TX clock against RX (,ppm=) */
    int    fmt;                          /* iq/gr: 0 cf32, 1 sc16 */
    long   rate;                         /* iq: @RATE, the medium's sample rate; 0 = 48000 */
    int    shared;                       /* TX rides on RX's socket or SDR */
    sdrsvc_ch *svc;                      /* sdr: this direction's channel of a shared radio */
    pthread_t th;
    int    have_th;
    char   log[300];                     /* child stderr file */
} dirctx;

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static int g_open, g_rate = 48000;
static int g_txch;                               /* output.tx_channels for the next open: 0 both, 1 left, 2 right */
static char rx_addr[256], tx_addr[256];
static dirctx RX, TX;

static void f_to_s16i(const float *i, const float *q, short *s, long n, int ch, int swap);
static void f_to_s16_spread(const float *i, short *s, long n, int spread);
static int dev_ch(const dirctx *d) { return d->spread || d->pick ? 2 : d->ch; }   /* channels the device is opened with */
static int dev_bps(const dirctx *d) { return d->sfmt ? 4 : 2; }                    /* bytes a sample on the device */
static void tx_conv(const dirctx *d, const float *fi, const float *fq, short *s, long n)
{
    if (d->spread) f_to_s16_spread(fi, s, n, d->spread);
    else f_to_s16i(fi, fq, s, n, d->ch, d->swap);
}

void aio_set_tx_channels(int mode) { g_txch = mode == 1 || mode == 2 ? mode : 0; }
int  aio_tx_spread(void) { return TX.spread; }
static float *ri, *rq, *ti, *tq;
static long rcap, rw, rr, tcap, tw, tr, tx_out_total, n_over, n_under, tx_lat;
/* a second TX chain, sdr: ,txch2=N: its ring written beside ti / tq at the same index, and the block tx_get read last,
   which its own channel on the same radio sends in the same radio step */
static float *t2i, *t2q, *o2i, *o2q;
static long o2cap, o2n, o2got;
static sdrsvc_ch *svc2;
static char errbuf[300];
static int wake[2] = { -1, -1 }, wake_pending;
static volatile int stopping;
static char exe_dir[4096];
static float hb_taps[HN], hb_hist[HN];
static int hb_pos;
static drift_rs lr;                              /* loop: the far end's clock (,ppm=) */
static int lr_on;
static float lr_out[8192];

/* TX frames for the gate: declarations in push order, and segments of the ring by absolute sample index.  A frame
   segment is fresh until the gate admits it at its first sample, then sent, or refused and skipped; a silence
   segment holds the samples pushed outside a frame. */
#define NDECL 64
#define NSEG 512
static long dq_total[NDECL], dq_left[NDECL];
static int dq_seg[NDECL], dq_h, dq_n;
/* start + inring: its samples in the ring; pushed counts the dropped rest of a refused frame too */
typedef struct { long start, inring, pushed, total; int frame, state, decl; } txseg;    /* state 0 fresh, 1 sent, 2 refused */
static txseg seg[NSEG];
static int sg_h, sg_n;
static txseg *seg_at(int k) { return &seg[(sg_h + k) % NSEG]; }
static double burst_s;
static long n_refused;
static char tx_rf[1024];
#define NEV 16
static char evq[NEV][600];
static int ev_h, ev_n;


/* ---------------------------------------------------------------- small helpers */
static void set_err(const char *s)
{
    pthread_mutex_lock(&mu);
    strncpy(errbuf, s, sizeof errbuf - 1); errbuf[sizeof errbuf - 1] = 0;
    pthread_mutex_unlock(&mu);
}

static void poke(void)
{
    if (wake[1] >= 0 && !wake_pending) {
        wake_pending = 1;
        if (write(wake[1], "x", 1) < 0) { /* full: a wake is already queued */ }
    }
}

static void fmt_err(char *err, int errlen, const char *a, const char *b)
{
    if (!err || errlen <= 0) return;
    sprintf(err, "%.*s%.*s", errlen / 2 - 1, a, errlen / 2 - 1, b ? b : "");
}

static void msleep(long ms)
{
    struct timespec t;
    t.tv_sec = ms / 1000; t.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&t, 0);
}

static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + t.tv_nsec * 1e-9;
}

/* real-time pacing for file: / loop: / null:  (block k is due at t0 + k * 20 ms) */
static void pace(double t0, long k)
{
    double due = t0 + (double)k / BLK_DIV, d = due - now_s();
    if (d > 0.0) msleep((long)(d * 1000.0) + 1);
}

static void s16_to_f(const short *s, float *i, float *q, long n, int ch, int swap)
{
    long k;
    for (k = 0; k < n; k++) {
        if (ch == 2) {
            float l = s[2 * k] / 32768.0f, r = s[2 * k + 1] / 32768.0f;
            i[k] = swap ? r : l; if (q) q[k] = swap ? l : r;
        } else { i[k] = s[k] / 32768.0f; if (q) q[k] = 0.0f; }
    }
}

static short f_to_s16(float v)
{
    v *= 32768.0f;
    if (v > 32767.0f) v = 32767.0f;
    if (v < -32768.0f) v = -32768.0f;
    return (short)(v < 0 ? v - 0.5f : v + 0.5f);
}

static void f_to_s16i(const float *i, const float *q, short *s, long n, int ch, int swap)
{
    long k;
    for (k = 0; k < n; k++) {
        if (ch == 2) { s[2 * k] = f_to_s16(swap ? q[k] : i[k]); s[2 * k + 1] = f_to_s16(swap ? i[k] : q[k]); }
        else s[k] = f_to_s16(i[k]);
    }
}

/* audio/base.py spread: the mono TX on one channel of a stereo sink, silence on the other */
static void f_to_s16_spread(const float *i, short *s, long n, int spread)
{
    long k;
    for (k = 0; k < n; k++) {
        short v = f_to_s16(i[k]);
        s[2 * k] = spread == 1 ? v : 0; s[2 * k + 1] = spread == 2 ? v : 0;
    }
}

/* a pulse: or alsa: device's frames, in its format, to I and Q: pick takes one side of a stereo source */
static void raw_to_f(const dirctx *d, const unsigned char *raw, float *i, float *q, long n)
{
    int c = dev_ch(d), bps = dev_bps(d), j;
    long k;
    for (k = 0; k < n; k++) {
        float v[2] = { 0.0f, 0.0f };
        for (j = 0; j < c && j < 2; j++) {
            const unsigned char *p = raw + ((size_t)k * (size_t)c + (size_t)j) * (size_t)bps;
            if (d->sfmt == 2) memcpy(&v[j], p, 4);
            else if (d->sfmt == 1) { unsigned long u = (unsigned long)p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
                                     double x = (double)(u & 0xFFFFFFFFUL);
                                     if (x >= 2147483648.0) x -= 4294967296.0;
                                     v[j] = (float)(x / 2147483648.0); }
            else { int x = p[0] | (p[1] << 8); if (x >= 32768) x -= 65536; v[j] = x / 32768.0f; }
        }
        if (d->pick) { i[k] = v[d->pick - 1]; if (q) q[k] = 0.0f; }
        else if (d->ch == 2) { i[k] = d->swap ? v[1] : v[0]; if (q) q[k] = d->swap ? v[0] : v[1]; }
        else { i[k] = v[0]; if (q) q[k] = 0.0f; }
    }
}

/* I and Q to a pulse: or alsa: sink's frames in its format, with tx_conv's channel layout */
static void f_to_raw(const dirctx *d, const float *fi, const float *fq, unsigned char *raw, long n)
{
    int c = dev_ch(d), bps = dev_bps(d), j;
    long k;
    for (k = 0; k < n; k++)
        for (j = 0; j < c; j++) {
            float v = d->spread ? (j == d->spread - 1 ? fi[k] : 0.0f) : c == 2 ? ((j == 0) != (d->swap != 0) ? fi[k] : fq[k]) : fi[k];
            unsigned char *p = raw + ((size_t)k * (size_t)c + (size_t)j) * (size_t)bps;
            if (v > 1.0f) v = 1.0f;
            if (v < -1.0f) v = -1.0f;
            if (d->sfmt == 2) memcpy(p, &v, 4);
            else if (d->sfmt == 1) { double x = floor(v * 2147483647.0 + 0.5); unsigned long u = x < 0.0 ? (unsigned long)(x + 4294967296.0) : (unsigned long)x;
                                     p[0] = (unsigned char)u; p[1] = (unsigned char)(u >> 8); p[2] = (unsigned char)(u >> 16); p[3] = (unsigned char)(u >> 24); }
            else { int x = (int)floor(v * 32767.0 + 0.5); p[0] = (unsigned char)(x & 0xFF); p[1] = (unsigned char)((x >> 8) & 0xFF); }
        }
}

/* ---------------------------------------------------------------- rings */
static double now_s(void);
static txg_gate *gate;
static int gate_wall;                            /* a hopping gate runs on wall time, so two hosts share its slots */
static double gnow(void)
{
    struct timespec t;
    if (!gate_wall) return now_s();
    clock_gettime(CLOCK_REALTIME, &t);
    return (double)t.tv_sec + t.tv_nsec * 1e-9;
}
static void rx_put(const float *i, const float *q, long n)
{
    long k;
    pthread_mutex_lock(&mu);
    if (gate && gate->sense && n > 0) {          /* listen-before-talk: block power, own TX never reads clear */
        double p = 0.0;
        for (k = 0; k < n; k++) p += (double)i[k] * i[k] + (q ? (double)q[k] * q[k] : 0.0);
        p /= (double)n;
        txg_sense_feed(gate->sense, n / (double)g_rate, p > 1e-20 ? 10.0 * log10(p) : -200.0, gate->burst, gnow());
    }
    for (k = 0; k < n; k++) { ri[rw % rcap] = i[k]; if (rq) rq[rw % rcap] = q ? q[k] : 0.0f; rw++; }
    if (rw - rr > rcap) { rr = rw - rcap; n_over++; }
    pthread_mutex_unlock(&mu);
    poke();
}

/* A fresh frame at the head, through the gate as AudioPipe._admit does: 1 send, 0 hold, -1 refused. */
static int admit(txseg *s, double t)
{
    double dur = s->total / (double)g_rate;
    txg_decision d;
    if (gate->burst && txg_extend(gate, burst_s + dur, t)) return 1;
    if (gate->burst) txg_end_burst(gate);
    d = txg_request(gate, dur, t);
    if (d.action == TXG_GO) { txg_begin(gate, t); burst_s = 0.0; return 1; }
    if (d.action == TXG_WAIT) return 0;
    s->state = 2; n_refused++;
    return -1;
}

/* n samples for the device: queued TX, then zeros.  Returns how many were queued samples.  With a gate, a frame
   goes out only once admitted; frame samples sent back to back are one burst, and silence or an empty ring ends it. */
static long tx_get(float *i, float *q, long n)
{
    long k, got = 0, run0 = 0, runn = 0;
    int drained = 0, midframe = 0;
    double now, rate = (double)g_rate;
    pthread_mutex_lock(&mu);
    now = gnow();
    if (t2i && n > o2cap) {                      /* chain 2's block: as long as chain 1's */
        float *a = (float *)realloc(o2i, sizeof(float) * (size_t)n), *b = a ? (float *)realloc(o2q, sizeof(float) * (size_t)n) : 0;
        if (a) o2i = a;
        if (b) { o2q = b; o2cap = n; }
    }
    o2n = t2i && n <= o2cap ? n : 0;
    while (got < n && sg_n) {
        txseg *s = seg_at(0);
        long end = s->start + s->inring, take;
        if (tr >= end) {
            if (s->decl) { midframe = s->frame && s->state == 1; break; }   /* more of this frame is still to come */
            sg_h = (sg_h + 1) % NSEG; sg_n--;
            continue;
        }
        if (s->frame) {
            if (s->state == 0) {
                if (gate) {
                    int r;
                    if (runn) { txg_on_air(gate, now + run0 / rate, runn / rate); burst_s += runn / rate; runn = 0; }
                    r = admit(s, now + got / rate);
                    if (r == 0) break;
                    if (r < 0) continue;
                }
                s->state = 1;
            }
            if (s->state == 2) { tr = end; continue; }
            if (!runn) run0 = got;
        } else if (gate) {
            if (runn) { txg_on_air(gate, now + run0 / rate, runn / rate); burst_s += runn / rate; runn = 0; }
            if (gate->burst) txg_end_burst(gate);
        }
        take = end - tr < n - got ? end - tr : n - got;
        for (k = 0; k < take; k++) {
            if (o2n) { o2i[got + k] = t2i[tr % tcap]; o2q[got + k] = t2q[tr % tcap]; }
            i[got + k] = ti[tr % tcap]; q[got + k] = tq ? tq[tr % tcap] : 0.0f; tr++;
        }
        got += take;
        if (s->frame) runn += take;
    }
    if (gate) {
        if (runn) { txg_on_air(gate, now + run0 / rate, runn / rate); burst_s += runn / rate; }
        if (got < n && gate->burst && !midframe) txg_end_burst(gate);
    }
    if (got > 0 && tr == tw) drained = 1;
    tx_out_total += n;
    if (o2n) { for (k = got; k < n; k++) { o2i[k] = 0.0f; o2q[k] = 0.0f; } o2got = got; }
    pthread_mutex_unlock(&mu);
    for (k = got; k < n; k++) { i[k] = 0.0f; q[k] = 0.0f; }
    if (drained) poke();
    return got;
}

static double aio_clock(void *u) { (void)u; return gnow(); }

static void aio_ev(void *u, const char *kind, const char *msg)     /* under mu: the gate runs there */
{
    (void)u; (void)kind;
    if (ev_n == NEV) { ev_h = (ev_h + 1) % NEV; ev_n--; }
    sprintf(evq[(ev_h + ev_n) % NEV], "%.590s", msg); ev_n++;
    poke();
}

void aio_set_gate(void *g)
{
    pthread_mutex_lock(&mu);
    gate = (txg_gate *)g;
    gate_wall = gate && gate->hop;
    if (gate) { gate->clock = aio_clock; gate->on_event = aio_ev; gate->user = 0; }
    burst_s = 0.0;
    pthread_mutex_unlock(&mu);
}

int aio_gate_event(char *out, int cap)
{
    int r = 0;
    pthread_mutex_lock(&mu);
    if (ev_n) { sprintf(out, "%.*s", cap - 1, evq[ev_h]); ev_h = (ev_h + 1) % NEV; ev_n--; r = 1; }
    pthread_mutex_unlock(&mu);
    return r;
}

void aio_gate_status(char *out, int cap)
{
    pthread_mutex_lock(&mu);
    if (gate) txg_status(gate, gnow(), out, cap); else out[0] = 0;
    pthread_mutex_unlock(&mu);
}

long aio_tx_refused(void) { long n; pthread_mutex_lock(&mu); n = n_refused; pthread_mutex_unlock(&mu); return n; }

int aio_tx_clearance(double dur, double *wait, char *why, int cap)
{
    char w[200];
    int r = 1;
    *wait = 0.0; w[0] = 0;
    pthread_mutex_lock(&mu);
    if (gate) r = txg_hold(gate, dur, gnow(), wait, w);
    if (gate && !r && txg_request(gate, dur, gnow()).action == TXG_REFUSE) n_refused++;   /* the refusal event and count */
    pthread_mutex_unlock(&mu);
    if (why && cap > 0) sprintf(why, "%.*s", cap - 1, w);
    return r;
}
const char *aio_tx_rf(void) { return tx_rf; }
int aio_gate_max_burst(double *s)
{
    int r = 0;
    pthread_mutex_lock(&mu);
    if (gate && gate->has_max_burst && gate->max_burst > 0.0) { *s = gate->max_burst; r = 1; }   /* margin already in */
    pthread_mutex_unlock(&mu);
    return r;
}

long aio_rx_read(float *i, float *q, long max)
{
    long k, n;
    pthread_mutex_lock(&mu);
    n = rw - rr;
    if (n > max) n = max;
    for (k = 0; k < n; k++) { i[k] = ri[rr % rcap]; if (q) q[k] = rq ? rq[rr % rcap] : 0.0f; rr++; }
    pthread_mutex_unlock(&mu);
    return n;
}

long aio_history_at(long start, long n, float *out)
{
    long k, lo, hit = 0;
    pthread_mutex_lock(&mu);
    lo = rw > rcap ? rw - rcap : 0;
    for (k = 0; k < n; k++) {
        long a = start + k;
        if (a >= lo && a < rw) { out[k] = ri[a % rcap]; hit = 1; } else out[k] = 0.0f;
    }
    pthread_mutex_unlock(&mu);
    return hit ? n : 0;
}

long aio_history(float *out, long n)
{
    long k, have, s;
    pthread_mutex_lock(&mu);
    have = rw < rcap ? rw : rcap;
    if (n > have) n = have;
    s = rw - n;
    for (k = 0; k < n; k++) out[k] = ri[(s + k) % rcap];
    pthread_mutex_unlock(&mu);
    return n;
}

static void hilbert_init(void)
{
    int k, c = (HN - 1) / 2;
    for (k = 0; k < HN; k++) {
        int m = k - c;
        double w = 0.54 - 0.46 * cos(2.0 * PI * k / (HN - 1));
        hb_taps[k] = (m % 2) ? (float)(2.0 / (PI * m) * w) : 0.0f;
        hb_hist[k] = 0.0f;
    }
    hb_pos = 0;
}

/* the segment the next pushed sample belongs to, made when it changes; 0 when the segment table is full */
static txseg *seg_for_push(void)
{
    txseg *s = sg_n ? seg_at(sg_n - 1) : 0;
    if (dq_n) {
        int d = dq_h;
        if (dq_seg[d] >= 0) return &seg[dq_seg[d]];
        if (sg_n == NSEG) return 0;
        s = &seg[(sg_h + sg_n) % NSEG]; dq_seg[d] = (sg_h + sg_n) % NSEG; sg_n++;
        s->start = tw; s->inring = s->pushed = 0; s->total = dq_total[d]; s->frame = 1; s->state = 0; s->decl = 1;
        return s;
    }
    if (s && !s->frame && s->start + s->inring == tw) return s;
    if (sg_n == NSEG) return 0;
    s = &seg[(sg_h + sg_n) % NSEG]; sg_n++;
    s->start = tw; s->inring = s->pushed = 0; s->total = 0; s->frame = 0; s->state = 1; s->decl = 0;
    return s;
}

static void decl_done(void)                     /* the head declaration is fully pushed */
{
    if (dq_seg[dq_h] >= 0) seg[dq_seg[dq_h]].decl = 0;
    dq_h = (dq_h + 1) % NDECL; dq_n--;
}

void aio_tx_frame(long n, int append)
{
    pthread_mutex_lock(&mu);
    if (!append)
        while (dq_n) {                           /* the rest of a replaced queue never comes: its frame ends here */
            if (dq_seg[dq_h] >= 0) seg[dq_seg[dq_h]].total = seg[dq_seg[dq_h]].pushed;
            decl_done();
        }
    if (n > 0 && dq_n < NDECL) {
        int d = (dq_h + dq_n) % NDECL;
        dq_total[d] = dq_left[d] = n; dq_seg[d] = -1; dq_n++;
    }
    pthread_mutex_unlock(&mu);
}

static long tx_push_core(const float *i, const float *q, const float *i2, const float *q2, long n);
long aio_tx_push(const float *i, const float *q, long n) { return tx_push_core(i, q, 0, 0, n); }
long aio_tx_push2(const float *i, const float *q, const float *i2, const float *q2, long n)
{
    return tx_push_core(i, q, i2, q2, n);
}
int aio_tx2(void) { return svc2 != 0; }

static long tx_push_core(const float *i, const float *q, const float *i2, const float *q2, long n)
{
    long k, room, done = 0;
    pthread_mutex_lock(&mu);
    room = tcap - (tw - tr);
    while (done < n) {                            /* declared frames and silence: one segment at a time */
        txseg *s = seg_for_push();
        long m = n - done;
        if (!s) break;
        if (dq_n && m > dq_left[dq_h]) m = dq_left[dq_h];
        if (s->state == 2) {                     /* a refused frame: the rest of it is dropped as it comes */
            s->pushed += m; done += m;
            dq_left[dq_h] -= m; if (!dq_left[dq_h]) decl_done();
            continue;
        }
        if (m > room) m = room;
        if (m <= 0) break;
        for (k = done; k < done + m; k++) {
            float vi = i[k], vq = q ? q[k] : 0.0f;
            if ((TX.ch == 2 || TX.kind == K_IQ || TX.kind == K_SDR) && !q) {   /* analytic signal: I delayed, Q = Hilbert(I) */
                int j, p;
                float acc = 0.0f;
                hb_hist[hb_pos] = vi;
                for (j = 0, p = hb_pos; j < HN; j++) { acc += hb_taps[j] * hb_hist[p]; p = p ? p - 1 : HN - 1; }
                vi = hb_hist[(hb_pos + HN - (HN - 1) / 2) % HN];
                vq = acc;
                hb_pos = (hb_pos + 1) % HN;
            }
            ti[tw % tcap] = vi; if (tq) tq[tw % tcap] = vq;
            if (t2i) { t2i[tw % tcap] = i2 ? i2[k] : 0.0f; t2q[tw % tcap] = q2 ? q2[k] : 0.0f; }
            tw++;
        }
        s->pushed += m; s->inring += m; done += m; room -= m;
        if (dq_n) { dq_left[dq_h] -= m; if (!dq_left[dq_h]) decl_done(); }
    }
    pthread_mutex_unlock(&mu);
    return done;
}

long aio_tx_pending(void) { long n; pthread_mutex_lock(&mu); n = tw - tr; pthread_mutex_unlock(&mu); return n; }
long aio_tx_total(void) { long n; pthread_mutex_lock(&mu); n = tx_out_total; pthread_mutex_unlock(&mu); return n; }
long aio_rx_total(void) { long n; pthread_mutex_lock(&mu); n = rw; pthread_mutex_unlock(&mu); return n; }
long aio_tx_latency(void) { return tx_lat; }
long aio_overflows(void) { return n_over; }
/* physical memory: NE0K_RAM_MB when set, else what the system reports; 0 when it says nothing */
long aio_ram_bytes(void)
{
    const char *e = getenv("NE0K_RAM_MB");
    long pg, np;
    if (e && atol(e) > 0) return atol(e) * 1048576L;
    pg = sysconf(_SC_PAGESIZE); np = sysconf(_SC_PHYS_PAGES);
    return pg > 0 && np > 0 && np < 0x7fffffffL / pg ? pg * np : (pg > 0 && np > 0 ? 0x7fffffffL : 0);
}

/* seconds of RX history: AIO_HISTORY_S, or what an eighth of memory holds, AIO_HISTORY_MIN_S at the least */
int aio_history_plan(int rate, int with_q)
{
    long ram = aio_ram_bytes(), per_s = (long)rate * (long)sizeof(float) * (with_q ? 2 : 1), s;
    if (ram <= 0 || per_s <= 0) return AIO_HISTORY_S;
    s = ram / 8 / per_s;
    return s > AIO_HISTORY_S ? AIO_HISTORY_S : s < AIO_HISTORY_MIN_S ? AIO_HISTORY_MIN_S : (int)s;
}

double aio_history_s(void) { return g_rate > 0 ? (double)rcap / g_rate : 0.0; }
long aio_rx_unread(void) { long n; pthread_mutex_lock(&mu); n = rw - rr; pthread_mutex_unlock(&mu); return n; }
long aio_underruns(void) { return n_under; }
int  aio_is_open(void) { return g_open; }
int  aio_rate(void) { return g_rate; }
int  aio_rx_iq(void) { return RX.kind == K_IQ || RX.kind == K_SDR || RX.ch == 2; }
int  aio_tx_iq(void) { return TX.kind == K_IQ || TX.kind == K_SDR || TX.ch == 2; }
const char *aio_rx_addr(void) { return rx_addr[0] ? rx_addr : "none"; }
const char *aio_tx_addr(void) { return tx_addr[0] ? tx_addr : "none"; }
int  aio_wake_fd(void) { return wake[0]; }
void aio_wake_clear(void) { char b[64]; if (wake[0] >= 0) while (read(wake[0], b, sizeof b) > 0) { } wake_pending = 0; }

const char *aio_error(void)
{
    static char copy[300];
    pthread_mutex_lock(&mu);
    strcpy(copy, errbuf);
    pthread_mutex_unlock(&mu);
    return copy;
}

void aio_set_exe(const char *argv0)
{
    char buf[4096], *slash;                      /* realpath wants PATH_MAX */
    if (!argv0) return;
    if (!realpath(argv0, buf)) { strncpy(buf, argv0, sizeof buf - 1); buf[sizeof buf - 1] = 0; }
    slash = strrchr(buf, '/');
    if (slash) { *slash = 0; sprintf(exe_dir, "%.4000s", buf); }
}

/* ---------------------------------------------------------------- run-time loaded libraries (Linux) */
#ifndef __APPLE__
static void *sym(void *h, const char *name, void *fnp, size_t sz)
{
    void *p = dlsym(h, name);
    if (p) memcpy(fnp, &p, sz);
    return p;
}
#define SYM(h, name, fn) sym(h, name, &(fn), sizeof(fn))

typedef struct { int format; unsigned int rate; unsigned char channels; } aio_pa_spec;
typedef struct { unsigned int maxlength, tlength, prebuf, minreq, fragsize; } aio_pa_attr;
static void *pa_lib;
static void *(*pa_new)(const char *, const char *, int, const char *, const char *, const aio_pa_spec *,
                       const void *, const aio_pa_attr *, int *);
static int (*pa_read)(void *, void *, size_t, int *);
static int (*pa_write)(void *, const void *, size_t, int *);
static void (*pa_free)(void *);
static const char *(*pa_strerr)(int);

static int pa_load(void)
{
    if (pa_lib) return 1;
    pa_lib = dlopen("libpulse-simple.so.0", RTLD_NOW | RTLD_GLOBAL);
    if (!pa_lib) return 0;
    if (!SYM(pa_lib, "pa_simple_new", pa_new) || !SYM(pa_lib, "pa_simple_read", pa_read) ||
        !SYM(pa_lib, "pa_simple_write", pa_write) || !SYM(pa_lib, "pa_simple_free", pa_free)) {
        dlclose(pa_lib); pa_lib = 0; return 0;
    }
    SYM(pa_lib, "pa_strerror", pa_strerr);
    return 1;
}

static const char *pa_why(int e) { return pa_strerr ? pa_strerr(e) : "pulse error"; }

static void *al_lib;
static int (*al_open)(void **, const char *, int, int);
static int (*al_setp)(void *, int, int, unsigned, unsigned, int, unsigned);
static long (*al_readi)(void *, void *, unsigned long);
static long (*al_writei)(void *, const void *, unsigned long);
static int (*al_recover)(void *, int, int);
static int (*al_close)(void *);
static const char *(*al_strerr)(int);

static int al_load(void)
{
    if (al_lib) return 1;
    al_lib = dlopen("libasound.so.2", RTLD_NOW);
    if (!al_lib) return 0;
    if (!SYM(al_lib, "snd_pcm_open", al_open) || !SYM(al_lib, "snd_pcm_set_params", al_setp) ||
        !SYM(al_lib, "snd_pcm_readi", al_readi) || !SYM(al_lib, "snd_pcm_writei", al_writei) ||
        !SYM(al_lib, "snd_pcm_recover", al_recover) || !SYM(al_lib, "snd_pcm_close", al_close) ||
        !SYM(al_lib, "snd_strerror", al_strerr)) {
        dlclose(al_lib); al_lib = 0; return 0;
    }
    return 1;
}
#endif

/* ---------------------------------------------------------------- address parsing */
static int parse(const char *a0, int out, dirctx *d, char *err, int errlen)
{
    const char *c, *a = a0;
    char ab[300], *h;
    size_t l;
    int sfmt = 0, side = 0;
    memset(d, 0, sizeof *d);
    d->fd = -1; d->out = out; d->ch = 1;
    if (!a || !*a || !strcmp(a, "-") || !strcmp(a, "none")) { d->kind = K_NONE; return 0; }
    if ((h = strchr(a, '#')) != 0 && strncmp(a, "cmd:", 4) && strlen(a) < sizeof ab) {
        char *t;                                 /* #b24 #b32f #left #right: the sound card's format and side */
        strcpy(ab, a); h = ab + (h - a); *h++ = 0;
        for (t = strtok(h, "#"); t; t = strtok(0, "#")) {
            if (!strcmp(t, "b16")) sfmt = 0;
            else if (!strcmp(t, "b24")) sfmt = 1;
            else if (!strcmp(t, "b32f")) sfmt = 2;
            else if (!strcmp(t, "left")) side = 1;
            else if (!strcmp(t, "right")) side = 2;
            else { fmt_err(err, errlen, "unknown # option, want b16 b24 b32f left right: ", t); return -1; }
        }
        a = ab;
    }
    if (!strcmp(a, "default")) a =
#ifdef __APPLE__
        "ca:";
#else
        "pulse:";
#endif
    c = strchr(a, ':');
    if (!c) { fmt_err(err, errlen, "bad address (want scheme:device, DEVICES lists them): ", a); return -1; }
    strncpy(d->dev, c + 1, sizeof d->dev - 1);
    l = (size_t)(c - a);
    if (!strncmp(a, "pulse", l) && l == 5) d->kind = K_PULSE;
    else if (!strncmp(a, "alsa", l) && l == 4) d->kind = K_ALSA;
    else if ((!strncmp(a, "ca", l) && l == 2) || (!strncmp(a, "sd", l) && l == 2) ||
             (!strncmp(a, "coreaudio", l) && l == 9)) d->kind = K_CA;
    else if (!strncmp(a, "iq", l) && l == 2) d->kind = K_IQ;
    else if (!strncmp(a, "gr", l) && l == 2) d->kind = K_GR;
    else if (!strncmp(a, "rtlsdr", l) && l == 6) d->kind = K_RTL;
    else if (!strncmp(a, "sdr", l) && l == 3) d->kind = K_SDR;
    else if (!strncmp(a, "cmd", l) && l == 3) d->kind = K_CMD;
    else if (!strncmp(a, "file", l) && l == 4) d->kind = K_FILE;
    else if (!strncmp(a, "loop", l) && l == 4) d->kind = K_LOOP;
    else if (!strncmp(a, "null", l) && l == 4) d->kind = K_NULL;
    else { fmt_err(err, errlen, "unknown device scheme: ", a); return -1; }
#ifdef __APPLE__
    if (d->kind == K_PULSE || d->kind == K_ALSA) { fmt_err(err, errlen, "no PulseAudio / ALSA on macOS (use ca: or sd:): ", a); return -1; }
#else
    if (d->kind == K_CA) {
        if (!d->dev[0] || !strcmp(d->dev, "default")) d->kind = K_PULSE;   /* sd: = the default device here too */
        else { fmt_err(err, errlen, "ca:/sd: devices are macOS ones here; use pulse:NAME or alsa:PCM (DEVICES): ", a); return -1; }
    }
#endif
    if (d->kind == K_PULSE || d->kind == K_ALSA || d->kind == K_CA || d->kind == K_FILE) {
        l = strlen(d->dev);
        if (l >= 3 && (!strcmp(d->dev + l - 3, "/iq") || !strcmp(d->dev + l - 3, "/qi"))) {
            d->ch = 2; d->swap = d->dev[l - 2] == 'q'; d->dev[l - 3] = 0;
        }
        if (out && d->ch == 1 && g_txch) d->spread = g_txch;   /* Session.tx_channels: a stereo sink, one side */
        if (side && d->ch == 1) { if (out) d->spread = side; else d->pick = side; }
    }
    if (sfmt || side) {
        if (d->kind != K_PULSE && d->kind != K_ALSA && !(d->kind == K_CA && !sfmt && out)) {
            fmt_err(err, errlen, "# options are for pulse: and alsa: sound cards, and #left / #right on a ca: sink: ", a0); return -1;
        }
        if (side && d->ch == 2) { fmt_err(err, errlen, "#left / #right with /iq: ", a0); return -1; }
        d->sfmt = sfmt;
    }
    if (d->kind == K_IQ || d->kind == K_GR || d->kind == K_SDR) {
        char *s = strrchr(d->dev, '@');
        if (s) {                                 /* @RATE: the session's sample rate, iq: and sdr: only */
            char *e;
            d->rate = strtol(s + 1, &e, 10);
            if (d->kind == K_GR || *e || d->rate < 8000 || d->rate > AIO_MAX_IQ_RATE) {
                fmt_err(err, errlen, "@RATE is for iq: and sdr: only, 8000..2000000 samples a second: ", a); return -1;
            }
            *s = 0;
        }
        if (d->kind == K_SDR) return 0;          /* sdr_start reads the rest */
        s = strchr(d->dev, '/');
        if (s) {
            if (!strcmp(s, "/sc16")) d->fmt = 1;
            else if (strcmp(s, "/cf32")) { fmt_err(err, errlen, "I/Q format must be /cf32 or /sc16: ", a); return -1; }
            *s = 0;
        }
        if (!strrchr(d->dev, ':')) { fmt_err(err, errlen, "want HOST:PORT: ", a); return -1; }
    }
    if (d->kind == K_RTL && out) { fmt_err(err, errlen, "an RTL-SDR is receive only: transmit on an audio output (the FM transmitter's input): ", a); return -1; }
    if (d->kind == K_LOOP) {                     /* loop:[noise dBFS][,ppm=P]: P = the far end's clock against ours */
        const char *pp = strstr(d->dev, "ppm=");
        char c0 = d->dev[0];                     /* anything else first is a Qt bus name (loop:x): one bus here, no noise */
        d->noise = (c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+' || c0 == '.' ? pow(10.0, atof(d->dev) / 20.0) : 0.0;
        d->ppm = pp ? atof(pp + 4) : 0.0;
    }
    if ((d->kind == K_CMD || d->kind == K_FILE) && !d->dev[0]) { fmt_err(err, errlen, "needs a command / path: ", a); return -1; }
    return 0;
}

/* ---------------------------------------------------------------- child processes (cmd:, rtlsdr:, medium) */
static pid_t spawn(char *const argv[], int read_stdout, int *fd, const char *errlog)
{
    int p[2];
    pid_t pid;
    if (fd && pipe(p) != 0) return -1;
    pid = fork();
    if (pid < 0) { if (fd) { close(p[0]); close(p[1]); } return -1; }
    if (pid == 0) {
        int nul = open("/dev/null", O_RDWR), lg = errlog ? open(errlog, O_WRONLY | O_CREAT | O_TRUNC, 0644) : -1;
        setsid();
        if (fd && read_stdout) { dup2(p[1], 1); dup2(nul, 0); }
        else if (fd) { dup2(p[0], 0); dup2(nul, 1); }
        else { dup2(nul, 0); dup2(lg >= 0 ? lg : nul, 1); }
        dup2(lg >= 0 ? lg : nul, 2);
        if (fd) { close(p[0]); close(p[1]); }
        execvp(argv[0], argv);
        _exit(127);
    }
    if (fd) {
        if (read_stdout) { close(p[1]); *fd = p[0]; } else { close(p[0]); *fd = p[1]; }
    }
    return pid;
}

static void reap(pid_t *pid)
{
    int i, st;
    if (*pid <= 0) return;
    kill(*pid, SIGTERM);
    for (i = 0; i < 40; i++) { if (waitpid(*pid, &st, WNOHANG) == *pid) { *pid = 0; return; } msleep(50); }
    kill(*pid, SIGKILL); waitpid(*pid, &st, 0); *pid = 0;
}

static void file_tail(const char *path, char *out, int cap)
{
    FILE *f = fopen(path, "r");
    char ln[200];
    out[0] = 0;
    if (!f) return;
    while (fgets(ln, sizeof ln, f)) {
        ln[strcspn(ln, "\r\n")] = 0;
        if (!ln[0]) continue;
        if ((int)(strlen(out) + strlen(ln) + 4) >= cap) memmove(out, out + strlen(out) / 2, strlen(out) / 2 + 1);
        if (out[0]) strcat(out, " | ");
        strncat(out, ln, (size_t)(cap - (int)strlen(out) - 1));
    }
    fclose(f);
}

static double parse_hz(const char *s)
{
    char *e;
    double v = strtod(s, &e);
    if (*e == 'k' || *e == 'K') v *= 1e3;
    else if (*e == 'm' || *e == 'M') v *= 1e6;
    else if (*e == 'g' || *e == 'G') v *= 1e9;
    return v;
}

int aio_have_rtl_fm(void)
{
    const char *b = getenv("MODEMGUI_RTL_FM");
    char cmd[400];
    if (b && *b) return access(b, X_OK) == 0;
    sprintf(cmd, "command -v rtl_fm >/dev/null 2>&1");
    return system(cmd) == 0;
}

static int rtl_start(dirctx *d, char *err, int errlen)
{
    char fr[32], gain[32] = "8.7", ppm[32] = "0", dev[32] = "0", cap[32] = "240k", rate[32], buf[256], *tok, *argv[20];
    const char *bin = getenv("MODEMGUI_RTL_FM");
    double hz;
    int n = 0;
    strncpy(buf, d->dev, sizeof buf - 1); buf[sizeof buf - 1] = 0;
    tok = strtok(buf, ",");
    if (!tok) { fmt_err(err, errlen, "rtlsdr: want rtlsdr:FREQ[,g=GAIN][,p=PPM][,d=DEVICE][,s=CAPTURE]", 0); return -1; }
    hz = parse_hz(tok);
    if (hz < 1e6 || hz > 2.2e9) { fmt_err(err, errlen, "rtlsdr: frequency outside 1 MHz - 2.2 GHz: ", tok); return -1; }
    sprintf(fr, "%.0f", hz);
    while ((tok = strtok(0, ",")) != 0) {
        if (!strncmp(tok, "g=", 2)) strncpy(gain, tok + 2, 31);
        else if (!strncmp(tok, "p=", 2)) strncpy(ppm, tok + 2, 31);
        else if (!strncmp(tok, "d=", 2)) strncpy(dev, tok + 2, 31);
        else if (!strncmp(tok, "s=", 2)) strncpy(cap, tok + 2, 31);
        else { fmt_err(err, errlen, "rtlsdr: unknown option (g, p, d, s): ", tok); return -1; }
    }
    if (!aio_have_rtl_fm()) { fmt_err(err, errlen, "rtlsdr: rtl_fm not installed (rtl-sdr package)", 0); return -1; }
    sprintf(rate, "%d", g_rate);
    argv[n++] = (char *)(bin && *bin ? bin : "rtl_fm");
    argv[n++] = "-d"; argv[n++] = dev; argv[n++] = "-f"; argv[n++] = fr; argv[n++] = "-M"; argv[n++] = "fm";
    argv[n++] = "-s"; argv[n++] = cap; argv[n++] = "-r"; argv[n++] = rate; argv[n++] = "-E"; argv[n++] = "deemp";
    if (atof(gain) != 0.0) { argv[n++] = "-g"; argv[n++] = gain; }       /* 0 = tuner AGC (clips on coax) */
    if (atoi(ppm) != 0) { argv[n++] = "-p"; argv[n++] = ppm; }
    argv[n++] = "-"; argv[n] = 0;
    sprintf(d->log, "/tmp/ne0k-rtl_fm-%d.log", (int)getpid());
    d->pid = spawn(argv, 1, &d->fd, d->log);
    if (d->pid <= 0) { fmt_err(err, errlen, "rtlsdr: cannot start rtl_fm: ", strerror(errno)); return -1; }
    return 0;
}

static int cmd_start(dirctx *d, char *err, int errlen)
{
    char *argv[4];
    argv[0] = "/bin/sh"; argv[1] = "-c"; argv[2] = d->dev; argv[3] = 0;
    sprintf(d->log, "/tmp/ne0k-cmd-%s-%d.log", d->out ? "tx" : "rx", (int)getpid());
    d->pid = spawn(argv, !d->out, &d->fd, d->log);
    if (d->pid <= 0) { fmt_err(err, errlen, "cmd: cannot start: ", d->dev); return -1; }
    if (d->out) signal(SIGPIPE, SIG_IGN);
    return 0;
}

/* ---------------------------------------------------------------- WAV file */
static void wr32(unsigned char *p, unsigned long v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); p[2] = (unsigned char)(v >> 16); p[3] = (unsigned char)(v >> 24); }
static unsigned long rd32(const unsigned char *p) { return p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24); }

static void wav_header(unsigned char *h, int ch, int rate, unsigned long frames)
{
    memcpy(h, "RIFF", 4); wr32(h + 4, 36 + frames * 2 * ch); memcpy(h + 8, "WAVEfmt ", 8);
    wr32(h + 16, 16); h[20] = 1; h[21] = 0; h[22] = (unsigned char)ch; h[23] = 0; wr32(h + 24, (unsigned long)rate);
    wr32(h + 28, (unsigned long)rate * 2 * ch); h[32] = (unsigned char)(2 * ch); h[33] = 0; h[34] = 16; h[35] = 0;
    memcpy(h + 36, "data", 4); wr32(h + 40, frames * 2 * ch);
}

static int file_start(dirctx *d, char *err, int errlen)
{
    unsigned char h[64];
    if (d->out) {
        d->wav = fopen(d->dev, "wb");
        if (!d->wav) { fmt_err(err, errlen, "file: cannot write ", d->dev); return -1; }
        wav_header(h, dev_ch(d), g_rate, 0); fwrite(h, 1, 44, d->wav);
        return 0;
    }
    d->wav = fopen(d->dev, "rb");
    if (!d->wav || fread(h, 1, 12, d->wav) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) {
        fmt_err(err, errlen, "file: not a WAV: ", d->dev); if (d->wav) fclose(d->wav); d->wav = 0; return -1;
    }
    for (;;) {                                   /* walk chunks to fmt + data */
        unsigned long sz;
        if (fread(h, 1, 8, d->wav) != 8) { fmt_err(err, errlen, "file: no data chunk: ", d->dev); fclose(d->wav); d->wav = 0; return -1; }
        sz = rd32(h + 4);
        if (!memcmp(h, "fmt ", 4)) {
            unsigned char f[40];
            int fmt, rate, bits;
            if (sz > sizeof f || fread(f, 1, sz, d->wav) != sz) break;
            fmt = f[0] | (f[1] << 8); d->wav_ch = f[2]; rate = (int)rd32(f + 4); bits = f[14];
            if (fmt == 0xFFFE && sz >= 26) fmt = f[24] | (f[25] << 8);
            d->wav_float = (fmt == 3 && bits == 32);
            if (!((fmt == 1 && bits == 16) || d->wav_float) || d->wav_ch < 1 || d->wav_ch > 2) {
                fmt_err(err, errlen, "file: want 16-bit PCM or 32-bit float, mono or stereo: ", d->dev); fclose(d->wav); d->wav = 0; return -1;
            }
            if (rate != g_rate) {
                char m[80]; sprintf(m, "file: WAV is %d Hz, session %d Hz: ", rate, g_rate);
                fmt_err(err, errlen, m, d->dev); fclose(d->wav); d->wav = 0; return -1;
            }
        } else if (!memcmp(h, "data", 4)) {
            if (!d->wav_ch) break;
            return 0;
        } else fseek(d->wav, (long)(sz + (sz & 1)), SEEK_CUR);
    }
    fmt_err(err, errlen, "file: bad WAV: ", d->dev); fclose(d->wav); d->wav = 0; return -1;
}

static void file_close(dirctx *d)
{
    unsigned char h[64];
    if (!d->wav) return;
    if (d->out) { wav_header(h, dev_ch(d), g_rate, (unsigned long)d->wav_frames); fseek(d->wav, 0, SEEK_SET); fwrite(h, 1, 44, d->wav); }
    fclose(d->wav); d->wav = 0;
}

/* ---------------------------------------------------------------- sockets (iq:, gr:) */
static int dial(const char *hostport, char *err, int errlen)
{
    char host[256], *c;
    struct addrinfo hints, *res = 0, *p;
    double end = now_s() + 10.0;
    int fd = -1, one = 1;
    strncpy(host, hostport, sizeof host - 1); host[sizeof host - 1] = 0;
    c = strrchr(host, ':'); *c = 0;
    if (host[0] == '[') { memmove(host, host + 1, strlen(host)); if (strchr(host, ']')) *strchr(host, ']') = 0; }
    memset(&hints, 0, sizeof hints); hints.ai_family = AF_UNSPEC; hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, c + 1, &hints, &res) != 0 || !res) { fmt_err(err, errlen, "cannot resolve ", hostport); return -1; }
    while (now_s() < end && fd < 0) {           /* the medium may still be starting */
        for (p = res; p; p = p->ai_next) {
            fd = socket(p->ai_family, p->ai_socktype, p->ai_protocol);
            if (fd < 0) continue;
            if (connect(fd, p->ai_addr, p->ai_addrlen) == 0) break;
            close(fd); fd = -1;
        }
        if (fd < 0) msleep(200);
    }
    freeaddrinfo(res);
    if (fd < 0) { fmt_err(err, errlen, "cannot connect to ", hostport); return -1; }
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
#ifdef SO_NOSIGPIPE
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
    signal(SIGPIPE, SIG_IGN);
    return fd;
}

static int send_all(int fd, const unsigned char *p, long n)
{
    while (n > 0) {
        long k = (long)send(fd, p, (size_t)n, 0);
        if (k <= 0) { if (k < 0 && errno == EINTR) continue; return -1; }
        p += k; n -= k;
    }
    return 0;
}

static void iq_encode(const float *i, const float *q, long n, int fmt, unsigned char *out)
{
    long k;
    if (fmt == 0) {
        for (k = 0; k < n; k++) { memcpy(out + 8 * k, &i[k], 4); memcpy(out + 8 * k + 4, &q[k], 4); }
    } else {
        for (k = 0; k < n; k++) {
            short a = f_to_s16(i[k]), b = f_to_s16(q[k]);
            out[4 * k] = (unsigned char)a; out[4 * k + 1] = (unsigned char)((unsigned short)a >> 8);
            out[4 * k + 2] = (unsigned char)b; out[4 * k + 3] = (unsigned char)((unsigned short)b >> 8);
        }
    }
}

static void *iq_thread(void *arg)
{
    dirctx *d = (dirctx *)arg;                   /* the RX side when shared, else whichever owns the socket */
    int isz = d->fmt ? 4 : 8, gr = d->kind == K_GR, rx_here = (d == &RX), tx_here = (d == &TX) || TX.shared, primed = 0;
    long blk = g_rate / BLK_DIV, have = 0, n, k;
    unsigned char *buf = (unsigned char *)malloc((size_t)(65536 + 8 * blk)), *ob = (unsigned char *)malloc((size_t)(8 * 65536 + 8 * blk));
    float *fi = (float *)malloc(sizeof(float) * 65536), *fq = (float *)malloc(sizeof(float) * 65536);
    if (!buf || !ob || !fi || !fq) { set_err("iq: out of memory"); goto done; }
    while (!stopping) {
        fd_set r; struct timeval tv;
        long got;
        FD_ZERO(&r); FD_SET(d->fd, &r); tv.tv_sec = 0; tv.tv_usec = 250000;
        if (select(d->fd + 1, &r, 0, 0, &tv) <= 0) continue;
        got = (long)recv(d->fd, buf + have, 65536, 0);
        if (got <= 0) { if (!stopping) { set_err(got == 0 ? "I/Q medium closed the connection" : "I/Q socket error"); poke(); } break; }
        have += got;
        n = have / isz;
        if (n < blk) continue;
        if (n > 65536) n = 65536;
        for (k = 0; k < n; k++) {
            if (d->fmt == 0) { memcpy(&fi[k], buf + 8 * k, 4); memcpy(&fq[k], buf + 8 * k + 4, 4); }
            else {
                short a = (short)(buf[4 * k] | (buf[4 * k + 1] << 8)), b = (short)(buf[4 * k + 2] | (buf[4 * k + 3] << 8));
                fi[k] = a / 32768.0f; fq[k] = b / 32768.0f;
            }
        }
        memmove(buf, buf + n * isz, (size_t)(have - n * isz)); have -= n * isz;
        if (rx_here) rx_put(fi, gr ? 0 : fq, n);
        /* lockstep TX: exactly n samples back for n received */
        if (!primed) {
            long z = (long)(TX_LEAD_S * g_rate);
            memset(ob, 0, (size_t)(isz * blk));
            while (z > 0) { long m = z > blk ? blk : z; if (send_all(d->fd, ob, m * isz) < 0) break; z -= m; }
            primed = 1;
        }
        if (tx_here) { tx_get(fi, fq, n); if (gr) for (k = 0; k < n; k++) fq[k] = 0.0f; }
        else for (k = 0; k < n; k++) { fi[k] = 0.0f; fq[k] = 0.0f; }
        iq_encode(fi, fq, n, d->fmt, ob);
        if (send_all(d->fd, ob, n * isz) < 0) { if (!stopping) { set_err("I/Q socket: TX failed"); poke(); } break; }
    }
done:
    free(buf); free(ob); free(fi); free(fq);
    return 0;
}

/* ---------------------------------------------------------------- generic movers */
static void *rx_thread(void *arg)
{
    dirctx *d = (dirctx *)arg;
    long blk = g_rate / BLK_DIV, k = 0, n;
    short *s = (short *)malloc(sizeof(short) * 2 * (size_t)blk);
    float *fi = (float *)malloc(sizeof(float) * (size_t)blk), *fq = (float *)malloc(sizeof(float) * (size_t)blk);
    unsigned char *raw = (unsigned char *)malloc(8 * (size_t)blk);
    double t0 = now_s();
    char e[300];
    if (!s || !fi || !fq || !raw) { set_err("rx: out of memory"); goto done; }
    while (!stopping) {
        n = blk;
        switch (d->kind) {
#ifndef __APPLE__
        case K_PULSE: {
            int er = 0;
            if (d->sfmt || d->pick) {
                if (pa_read(d->h, raw, (size_t)(dev_bps(d) * dev_ch(d) * blk), &er) < 0) { sprintf(e, "pulse RX: %.200s", pa_why(er)); set_err(e); poke(); goto done; }
                raw_to_f(d, raw, fi, fq, blk);
            } else {
                if (pa_read(d->h, s, (size_t)(2 * d->ch * blk), &er) < 0) { sprintf(e, "pulse RX: %.200s", pa_why(er)); set_err(e); poke(); goto done; }
                s16_to_f(s, fi, fq, blk, d->ch, d->swap);
            }
        } break;
        case K_ALSA: {
            long got = al_readi(d->h, d->sfmt || d->pick ? (void *)raw : (void *)s, (unsigned long)blk);
            if (got < 0) { n_over++; if (al_recover(d->h, (int)got, 1) < 0) { sprintf(e, "alsa RX: %.200s", al_strerr((int)got)); set_err(e); poke(); goto done; } continue; }
            n = got;
            if (d->sfmt || d->pick) raw_to_f(d, raw, fi, fq, n); else s16_to_f(s, fi, fq, n, d->ch, d->swap);
        } break;
#endif
        case K_RTL: case K_CMD: {
            long want = 2 * blk, got = 0, r;
            while (got < want && !stopping) {
                r = (long)read(d->fd, (char *)s + got, (size_t)(want - got));
                if (r <= 0) {
                    int st = 0;
                    char tail[200];
                    if (stopping) goto done;
                    waitpid(d->pid, &st, 0); d->pid = 0;
                    file_tail(d->log, tail, sizeof tail);
                    sprintf(e, "%s exited rc=%d: %.200s", d->kind == K_RTL ? "rtl_fm" : "cmd", WIFEXITED(st) ? WEXITSTATUS(st) : -1, tail[0] ? tail : "no output");
                    set_err(e); poke(); goto done;
                }
                got += r;
            }
            s16_to_f(s, fi, fq, blk, 1, 0);
        } break;
        case K_FILE: {
            long got = 0, j;
            if (d->wav) {
                if (d->wav_float) {
                    got = (long)fread(raw, (size_t)(4 * d->wav_ch), (size_t)blk, d->wav);
                    for (j = 0; j < got; j++) {
                        float a, b = 0.0f;
                        memcpy(&a, raw + 4 * d->wav_ch * j, 4);
                        if (d->wav_ch == 2) memcpy(&b, raw + 4 * d->wav_ch * j + 4, 4);
                        fi[j] = (d->wav_ch == 2 && d->swap) ? b : a; fq[j] = (d->wav_ch == 2 && d->swap) ? a : b;
                    }
                } else {
                    got = (long)fread(s, (size_t)(2 * d->wav_ch), (size_t)blk, d->wav);
                    s16_to_f(s, fi, fq, got, d->wav_ch, d->swap);
                }
                if (got < blk) { fclose(d->wav); d->wav = 0; }
            }
            for (j = got; j < blk; j++) { fi[j] = 0.0f; fq[j] = 0.0f; }
            pace(t0, ++k);
        } break;
        default:                                 /* null: (loop: RX is filled by the TX mover) */
            memset(fi, 0, sizeof(float) * (size_t)blk); memset(fq, 0, sizeof(float) * (size_t)blk);
            pace(t0, ++k);
            break;
        }
        rx_put(fi, (d->ch == 2 || d->kind == K_FILE) ? fq : 0, n);
    }
done:
    free(s); free(fi); free(fq); free(raw);
    return 0;
}

static double gauss(unsigned long *st)
{
    double u1, u2;
    *st = *st * 1103515245UL + 12345UL; u1 = ((*st >> 8) & 0xFFFFFFUL) / 16777216.0 + 1e-12;
    *st = *st * 1103515245UL + 12345UL; u2 = ((*st >> 8) & 0xFFFFFFUL) / 16777216.0;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

static void *tx_thread(void *arg)
{
    dirctx *d = (dirctx *)arg;
    long blk = g_rate / BLK_DIV, k = 0, j;
    short *s = (short *)malloc(sizeof(short) * 2 * (size_t)blk);
    float *fi = (float *)malloc(sizeof(float) * (size_t)(blk + 64)), *fq = (float *)malloc(sizeof(float) * (size_t)(blk + 64));
    unsigned char *raw = (unsigned char *)malloc(8 * (size_t)blk);
    double t0 = now_s();
    unsigned long seed = 987654321UL;
    char e[300];
    (void)e;
    if (!s || !fi || !fq || !raw) { set_err("tx: out of memory"); goto done; }
    while (!stopping) {
        tx_get(fi, fq, blk);
        switch (d->kind) {
#ifndef __APPLE__
        case K_PULSE: {
            int er = 0;
            if (d->sfmt) { f_to_raw(d, fi, fq, raw, blk); if (pa_write(d->h, raw, (size_t)(4 * dev_ch(d) * blk), &er) < 0) { sprintf(e, "pulse TX: %.200s", pa_why(er)); set_err(e); poke(); goto done; } }
            else {
                tx_conv(d, fi, fq, s, blk);
                if (pa_write(d->h, s, (size_t)(2 * dev_ch(d) * blk), &er) < 0) { sprintf(e, "pulse TX: %.200s", pa_why(er)); set_err(e); poke(); goto done; }
            }
        } break;
        case K_ALSA: {
            long w;
            if (d->sfmt) f_to_raw(d, fi, fq, raw, blk); else tx_conv(d, fi, fq, s, blk);
            w = al_writei(d->h, d->sfmt ? (void *)raw : (void *)s, (unsigned long)blk);
            if (w < 0) { n_under++; if (al_recover(d->h, (int)w, 1) < 0) { sprintf(e, "alsa TX: %.200s", al_strerr((int)w)); set_err(e); poke(); goto done; } }
        } break;
#endif
        case K_CMD: {                            /* a command that stops reading must not hold AUDIO CLOSE: poll, 200 ms */
            size_t want = (size_t)(2 * blk), put = 0;
            f_to_s16i(fi, fq, s, blk, 1, 0);
            while (put < want && !stopping) {
                struct pollfd pf;
                ssize_t w;
                int pr;
                pf.fd = d->fd; pf.events = POLLOUT; pf.revents = 0;
                pr = poll(&pf, 1, 200);
                if (pr <= 0) continue;
                if (pf.revents & (POLLERR | POLLHUP)) { set_err("cmd TX: the command stopped reading"); poke(); goto done; }
                w = write(d->fd, (char *)s + put, want - put);
                if (w < 0) {
                    if (errno == EINTR || errno == EAGAIN) continue;
                    set_err("cmd TX: the command stopped reading"); poke(); goto done;
                }
                put += (size_t)w;
            }
        } break;
        case K_FILE:
            tx_conv(d, fi, fq, s, blk);
            fwrite(s, (size_t)(2 * dev_ch(d)), (size_t)blk, d->wav); d->wav_frames += blk;
            pace(t0, ++k);
            break;
        case K_LOOP:
            if (RX.kind == K_LOOP) {
                long nr = blk;
                if (d->ppm != 0.0) {             /* a sender fast by ppm: its block arrives compressed */
                    if (!lr_on) { drift_init(&lr, (1.0 / (1.0 + d->ppm * 1e-6) - 1.0) * 1e6); lr_on = 1; }   /* read step 1 + ppm */
                    nr = drift_run(&lr, fi, (int)blk, lr_out, (int)(sizeof lr_out / sizeof lr_out[0]));
                    for (j = 0; j < nr; j++) fi[j] = lr_out[j];
                }
                if (d->noise > 0.0) for (j = 0; j < nr; j++) fi[j] += (float)(d->noise * gauss(&seed));
                rx_put(fi, 0, nr);
            }
            pace(t0, ++k);
            break;
        default:                                 /* null: */
            pace(t0, ++k);
            break;
        }
    }
done:
    free(s); free(fi); free(fq); free(raw);
    return 0;
}

/* CoreAudio callbacks (aio_mac.c calls these on the AudioQueue thread) */
#ifdef __APPLE__
static void ca_in(const short *s, long frames, int ch)
{
    float fi[4096], fq[4096];
    while (frames > 0) {
        long n = frames > 4096 ? 4096 : frames;
        s16_to_f(s, fi, fq, n, ch, RX.swap);
        rx_put(fi, ch == 2 ? fq : 0, n);
        s += n * ch; frames -= n;
    }
}

static long ca_out(short *s, long frames, int ch)
{
    float fi[4096], fq[4096];
    long done = 0;
    while (done < frames) {
        long n = frames - done > 4096 ? 4096 : frames - done;
        tx_get(fi, fq, n);
        tx_conv(&TX, fi, fq, s + done * ch, n);
        done += n;
    }
    return frames;
}
#endif

/* ---------------------------------------------------------------- open / close one direction */
/* ---------------------------------------------------------------- sdr: a channel of a radio in sdrsvc.h
   sdr:DEVICE,f=FREQ[,txf=F][,off=HZ][,rate=S][,atten=DB][,gain=DB|agc][,bw=HZ][,rxch=N][,txch=N][,txch2=N][,hold=S][,pout0=DBM]
   txch2 a second TX chain of the same radio for transmit diversity: aio_tx_push2's second stream goes out on it,
   sample for sample beside the first, a channel of its own in the same radio step.
   DEVICE is an sdr.h address, pluto:ip:HOST.  f is the channel centre, txf the TX one when it differs; off the channel
   above the LO, the session rate by default, so the LO's leakage and DC stay out of the band; rate the device rate,
   the lowest multiple of the session rate chan.h takes from the radio's floor, its FIR's when it has one; atten the
   TX attenuation, 40 dB by default; gain the RX gain, 40 dB or agc; rxch / txch the RF chain.  The TX LO is powered
   only while frames go out and hold s after, 1 s by default.  pout0 is the output at full scale and 0 dB
   attenuation, 7 dBm for a Pluto, which the TX rules hint reads.  Ports on one DEVICE share the radio: sdrsvc.h. */
static void sv_rx(void *u, const float *i, const float *q, long n) { (void)u; rx_put(i, q, n); }
static long sv_tx(void *u, float *i, float *q, long n) { (void)u; return tx_get(i, q, n); }
static int sv_hop(void *u, double *hz)              /* a hopping or agile plan: the gate's channel */
{
    int r;
    (void)u;
    pthread_mutex_lock(&mu);
    r = gate && txg_rx_channel(gate, gnow(), hz);
    pthread_mutex_unlock(&mu);
    return r;
}
static void sv_err(void *u, const char *msg) { (void)u; set_err(msg); poke(); }
/* TX chain 2: the block chain 1's channel took this radio step, once */
static long sv_tx2(void *u, float *i, float *q, long n)
{
    long k, m, got;
    (void)u;
    pthread_mutex_lock(&mu);
    m = o2n < n ? o2n : n;
    for (k = 0; k < m; k++) { i[k] = o2i[k]; q[k] = o2q[k]; }
    got = o2got < m ? o2got : m;
    o2n = 0; o2got = 0;
    pthread_mutex_unlock(&mu);
    for (k = m; k < n; k++) { i[k] = 0.0f; q[k] = 0.0f; }
    return got;
}
static void sv_warn(void *u, const char *msg) { (void)u; pthread_mutex_lock(&mu); aio_ev(0, "sdr", msg); pthread_mutex_unlock(&mu); }

static void sdr_stop(dirctx *d);
static int sdr_start(dirctx *d, char *err, int errlen)
{
    sdrsvc_io io;
    int both = !d->out && TX.kind == K_SDR && !strcmp(TX.dev, d->dev);
    io.rx = d->out ? 0 : sv_rx;
    io.tx = d->out || both ? sv_tx : 0;
    io.hop = io.tx ? sv_hop : 0;
    io.err = sv_err; io.warn = sv_warn; io.u = d;
    d->svc = sdrsvc_attach(d->dev, g_rate, &io, err, errlen);
    if (!d->svc) return -1;
    if (io.tx && !svc2) {                        /* ,txch2=N: a second TX chain of the same radio, transmit diversity */
        const char *p = strstr(d->dev, ",txch2=");
        char a2[300], *t;
        int ch2;
        if (!p) return 0;
        ch2 = atoi(p + 7);
        if ((int)strlen(d->dev) + 8 >= (int)sizeof a2 || !(t = strstr(strcpy(a2, d->dev), ",txch="))) {
            fmt_err(err, errlen, "sdr: txch2= needs txch= in the address: ", d->dev); sdr_stop(d); return -1;
        }
        {   /* chain 2's address: txch=N in place of chain 1's */
            char tail[300];
            const char *q2 = t + 6;
            while (*q2 >= '0' && *q2 <= '9') q2++;
            strcpy(tail, q2);
            sprintf(t, ",txch=%d%.200s", ch2, tail);
        }
        t2i = (float *)calloc((size_t)tcap, sizeof(float)); t2q = (float *)calloc((size_t)tcap, sizeof(float));
        if (!t2i || !t2q) { fmt_err(err, errlen, "out of memory for TX chain 2", 0); sdr_stop(d); return -1; }
        io.rx = 0; io.tx = sv_tx2; io.hop = 0;
        svc2 = sdrsvc_attach(a2, g_rate, &io, err, errlen);
        if (!svc2) { sdr_stop(d); return -1; }
    }
    return 0;
}

static void sdr_stop(dirctx *d)
{
    if (svc2) {
        sdrsvc_detach(svc2); svc2 = 0;
        pthread_mutex_lock(&mu);
        free(t2i); free(t2q); free(o2i); free(o2q); t2i = t2q = o2i = o2q = 0; o2cap = o2n = o2got = 0;
        pthread_mutex_unlock(&mu);
    }
    sdrsvc_detach(d->svc); d->svc = 0;
}

int aio_tx_rf_auto(char *out, int cap)
{
    const dirctx *d = TX.kind == K_SDR ? (TX.shared ? &RX : &TX) : 0;
    if (!out || cap < 2) return 0;
    out[0] = 0;
    return d && d->svc ? sdrsvc_hint(d->svc, out, cap) : 0;
}

static int start_dir(dirctx *d, char *err, int errlen)
{
    char e[300];
    (void)e;
    switch (d->kind) {
    case K_NONE: return 0;
#ifndef __APPLE__
    case K_PULSE: {
        aio_pa_spec ss;
        aio_pa_attr at;
        int er = 0;
        if (!pa_load()) { fmt_err(err, errlen, "libpulse-simple.so.0 not found (apt install libpulse0, or use alsa:default)", 0); return -1; }
        ss.format = d->sfmt == 1 ? 7 : d->sfmt == 2 ? 5 : 3;   /* PA_SAMPLE_S32LE, FLOAT32LE, S16LE */
        ss.rate = (unsigned)g_rate; ss.channels = (unsigned char)dev_ch(d);
        at.maxlength = 0xFFFFFFFFu; at.prebuf = 0xFFFFFFFFu; at.minreq = 0xFFFFFFFFu;
        at.tlength = (unsigned)(dev_bps(d) * dev_ch(d) * g_rate / 10);                      /* 100 ms playback buffer */
        at.fragsize = (unsigned)(dev_bps(d) * dev_ch(d) * g_rate / BLK_DIV);                /* 20 ms capture fragments */
        d->h = pa_new(0, "ne0k-nuklear", d->out ? 1 : 2, d->dev[0] ? d->dev : 0, d->out ? "modem TX" : "modem RX", &ss, 0, &at, &er);
        if (!d->h) { sprintf(e, "pulse %s '%.100s': %.120s", d->out ? "sink" : "source", d->dev[0] ? d->dev : "default", pa_why(er)); fmt_err(err, errlen, e, 0); return -1; }
        if (d->out) tx_lat = g_rate / 10 + g_rate / BLK_DIV;
    } break;
    case K_ALSA: {
        int rc;
        if (!al_load()) { fmt_err(err, errlen, "libasound.so.2 not found (apt install libasound2)", 0); return -1; }
        rc = al_open(&d->h, d->dev[0] ? d->dev : "default", d->out ? 0 : 1, 0);
        if (rc < 0) { sprintf(e, "alsa '%.100s': %.120s", d->dev[0] ? d->dev : "default", al_strerr(rc)); fmt_err(err, errlen, e, 0); d->h = 0; return -1; }
        rc = al_setp(d->h, d->sfmt == 1 ? 10 : d->sfmt == 2 ? 14 : 2, 3, (unsigned)dev_ch(d), (unsigned)g_rate, 1, 100000);
                                                 /* S32_LE, FLOAT_LE or S16_LE; RW_INTERLEAVED, 100 ms */
        if (rc < 0) { sprintf(e, "alsa '%.100s' params: %.120s", d->dev, al_strerr(rc)); fmt_err(err, errlen, e, 0); al_close(d->h); d->h = 0; return -1; }
        if (d->out) tx_lat = g_rate / 10;
    } break;
#else
    case K_CA:
        d->h = aio_ca_open(d->dev, d->out, g_rate, dev_ch(d), ca_in, ca_out, err, errlen);
        if (!d->h) return -1;
        if (d->out) tx_lat = 3 * g_rate / BLK_DIV;
        return 0;                                   /* the AudioQueue thread moves the samples */
#endif
    case K_IQ: case K_GR:
        if (d->out && RX.fd >= 0 && (RX.kind == K_IQ || RX.kind == K_GR) && !strcmp(RX.dev, d->dev)) {
            d->shared = 1; tx_lat = (long)(TX_LEAD_S * g_rate) + g_rate / BLK_DIV;
            return 0;                               /* one duplex socket: the RX thread does the lockstep TX */
        }
        d->fd = dial(d->dev, err, errlen);
        if (d->fd < 0) return -1;
        if (d->out) tx_lat = (long)(TX_LEAD_S * g_rate) + g_rate / BLK_DIV;
        if (pthread_create(&d->th, 0, iq_thread, d) != 0) { fmt_err(err, errlen, "cannot start the I/Q thread", 0); return -1; }
        d->have_th = 1;
        return 0;
    case K_SDR:
        if (d->out && RX.kind == K_SDR && RX.svc && !strcmp(RX.dev, d->dev)) {
            d->shared = 1; tx_lat = sdrsvc_tx_latency(RX.svc);
            return 0;                               /* RX's channel carries the TX too */
        }
        if (sdr_start(d, err, errlen) != 0) return -1;
        if (d->out || (TX.kind == K_SDR && !strcmp(TX.dev, d->dev))) tx_lat = sdrsvc_tx_latency(d->svc);
        return 0;                                   /* the radio's thread moves the samples */
    case K_RTL: if (rtl_start(d, err, errlen) != 0) return -1; break;
    case K_CMD: if (cmd_start(d, err, errlen) != 0) return -1; if (d->out) tx_lat = g_rate / 5; break;
    case K_FILE: if (file_start(d, err, errlen) != 0) return -1; break;
    case K_LOOP: if (!d->out && TX.kind == K_LOOP) return 0; break;     /* the loop TX mover fills RX */
    default: break;
    }
    if (pthread_create(&d->th, 0, d->out ? tx_thread : rx_thread, d) != 0) { fmt_err(err, errlen, "cannot start the audio thread", 0); return -1; }
    d->have_th = 1;
    return 0;
}

static void stop_dir(dirctx *d)
{
    if (d->kind == K_IQ || d->kind == K_GR) { if (d->fd >= 0) shutdown(d->fd, SHUT_RDWR); }
    if (d->pid > 0 && !d->out) { kill(d->pid, SIGTERM); }
    if (d->have_th) { pthread_join(d->th, 0); d->have_th = 0; }
    switch (d->kind) {
#ifndef __APPLE__
    case K_PULSE: if (d->h) pa_free(d->h); break;
    case K_ALSA: if (d->h) al_close(d->h); break;
#else
    case K_CA: if (d->h) aio_ca_close((aio_ca *)d->h); break;
#endif
    case K_FILE: file_close(d); break;
    case K_SDR: sdr_stop(d); break;
    default: break;
    }
    d->h = 0;
    if (d->fd >= 0) { close(d->fd); d->fd = -1; }
    if (d->pid > 0) reap(&d->pid);
    d->kind = K_NONE;
}

void aio_close(void)
{
    if (!g_open) return;
    stopping = 1;
    stop_dir(&TX);
    stop_dir(&RX);
    aio_set_gate(0);
    g_open = 0; rx_addr[0] = 0; tx_addr[0] = 0;
    TX.ch = RX.ch = 1;
}

int aio_addr_rate(const char *addr)
{
    const char *at, *p;
    if (!addr || (strncmp(addr, "iq:", 3) && strncmp(addr, "sdr:", 4))) return 0;
    p = addr + 3 + strcspn(addr + 3, ";");
    for (at = p; at > addr && at[-1] != '@'; at--) ;
    if (at == addr) return 0;
    return atoi(at);
}

int aio_open(const char *rx, const char *tx, int rate, char *err, int errlen)
{
    aio_close();
    if (rate < 8000 || rate > AIO_MAX_IQ_RATE || (rate > 192000 && !aio_addr_rate(rx) && !aio_addr_rate(tx))) rate = 48000;
    if (wake[0] < 0) {
        if (pipe(wake) != 0) { fmt_err(err, errlen, "cannot create the wake pipe", 0); return -1; }
        fcntl(wake[0], F_SETFL, O_NONBLOCK); fcntl(wake[1], F_SETFL, O_NONBLOCK);
    }
    g_rate = rate; rw = rr = tw = tr = tx_out_total = n_over = n_under = 0; tx_lat = 0;
    dq_h = dq_n = sg_h = sg_n = ev_h = ev_n = 0; n_refused = 0; burst_s = 0.0; gate = 0;
    {   /* the ;rf: suffix describes the transmitter, txgate.h: kept apart, the device sees the plain address */
        static char rb[256], tb[256];
        if (rx) { txg_split(rx, rb, sizeof rb, tx_rf, sizeof tx_rf); rx = rb; }
        if (tx) { txg_split(tx, tb, sizeof tb, tx_rf, sizeof tx_rf); tx = tb; } else tx_rf[0] = 0;
    }
    lr_on = 0;
    errbuf[0] = 0; stopping = 0;
    hilbert_init();
    if (parse(rx, 0, &RX, err, errlen) != 0) return -1;
    if (parse(tx, 1, &TX, err, errlen) != 0) return -1;
    if (RX.kind == K_NONE && TX.kind == K_NONE) { fmt_err(err, errlen, "no device given (AUDIO OPEN <rx> <tx>)", 0); return -1; }
    {   /* the rings: a Q ring only for a side that carries Q, and the RX history sized to the machine's memory */
        int rx_q = RX.kind == K_IQ || RX.kind == K_SDR || RX.ch == 2 || RX.kind == K_FILE;
        int tx_q = TX.kind == K_IQ || TX.kind == K_SDR || TX.ch == 2 || TX.kind == K_FILE;
        free(ri); free(rq); free(ti); free(tq); ri = rq = ti = tq = 0;
        rcap = (long)(rate * aio_history_plan(rate, rx_q));
        tcap = (long)rate * AIO_TXQ_S;
        ri = (float *)malloc(sizeof(float) * (size_t)rcap);
        if (rx_q) rq = (float *)malloc(sizeof(float) * (size_t)rcap);
        ti = (float *)malloc(sizeof(float) * (size_t)tcap);
        if (tx_q) tq = (float *)malloc(sizeof(float) * (size_t)tcap);
        if (!ri || (rx_q && !rq) || !ti || (tx_q && !tq)) {
            fmt_err(err, errlen, "out of memory for the audio rings", 0); rcap = tcap = 0; return -1;
        }
    }
    if (start_dir(&RX, err, errlen) != 0) { stopping = 1; stop_dir(&RX); RX.kind = K_NONE; return -1; }
    if (start_dir(&TX, err, errlen) != 0) { stopping = 1; stop_dir(&TX); stop_dir(&RX); return -1; }
    if (TX.kind == K_LOOP && RX.kind != K_LOOP && RX.kind != K_NONE) { /* loop TX only discards */ }
    strncpy(rx_addr, rx && RX.kind != K_NONE ? rx : "", sizeof rx_addr - 1);
    strncpy(tx_addr, tx && TX.kind != K_NONE ? tx : "", sizeof tx_addr - 1);
    g_open = 1;
    if (RX.kind == K_LOOP && TX.kind != K_LOOP) set_err("loop: RX with a non-loop TX hears only silence");
    return 0;
}

/* ---------------------------------------------------------------- device list */
static int add_line(char *out, int cap, int *len, const char *s)
{
    int l = (int)strlen(s);
    if (*len + l + 2 >= cap) return 0;
    memcpy(out + *len, s, (size_t)l); *len += l; out[(*len)++] = '\n'; out[*len] = 0;
    return 1;
}

int aio_devices(char *out, int cap)
{
    int len = 0, n = 0;
    char ln[400];
    out[0] = 0;
#ifdef __APPLE__
    n += aio_ca_list(out, cap);
    len = (int)strlen(out);
#else
    {
        FILE *p;
        int k;
        const char *kind[2] = { "sources", "sinks" };
        if (system("command -v pactl >/dev/null 2>&1") == 0) {
            for (k = 0; k < 2; k++) {
                char cmd[80], row[400];
                sprintf(cmd, "pactl list short %s 2>/dev/null", kind[k]);
                p = popen(cmd, "r");
                if (!p) continue;
                while (fgets(row, sizeof row, p)) {
                    char *a = strchr(row, '\t'), *b;
                    if (!a) continue;
                    b = strchr(a + 1, '\t');
                    if (b) *b = 0;
                    sprintf(ln, "%s pulse:%.300s  %.60s", k ? "sink" : "source", a + 1,
                            strstr(a + 1, ".monitor") ? "(monitor of an output)" : "PulseAudio");
                    if (add_line(out, cap, &len, ln)) n++;
                }
                pclose(p);
            }
        }
        if (add_line(out, cap, &len, "source pulse:  default PulseAudio input  (default)")) n++;
        if (add_line(out, cap, &len, "sink pulse:  default PulseAudio output  (default)")) n++;
        p = fopen("/proc/asound/cards", "r");
        if (p) {
            char row[300];
            while (fgets(row, sizeof row, p)) {
                int idx;
                char *nm = strchr(row, ']');
                if (sscanf(row, " %d [", &idx) != 1 || !nm) continue;
                row[strcspn(row, "\r\n")] = 0;
                sprintf(ln, "source alsa:plughw:%d,0  %.200s", idx, nm + 3); if (add_line(out, cap, &len, ln)) n++;
                sprintf(ln, "sink alsa:plughw:%d,0  %.200s", idx, nm + 3); if (add_line(out, cap, &len, ln)) n++;
            }
            fclose(p);
        }
    }
#endif
    if (aio_have_rtl_fm() && add_line(out, cap, &len, "source rtlsdr:100M,g=8.7  RTL-SDR FM receiver (rtl_fm), 100 MHz")) n++;
    if (add_line(out, cap, &len, "duplex sdr:pluto:ip:HOST,f=FREQ[,txf=F][,off=HZ][,rate=S][,atten=DB][,gain=DB|agc][,hold=S]  complex I/Q on an SDR, sdr.h")) n++;
    {
        const char *g = getenv("MODEMGUI_GR_DEVICES");
        if (g && *g) {
            char buf[400], *t;
            strncpy(buf, g, sizeof buf - 1); buf[sizeof buf - 1] = 0;
            for (t = strtok(buf, ","); t; t = strtok(0, ",")) {
                sprintf(ln, "source gr:%.100s  GNU Radio medium", t); if (add_line(out, cap, &len, ln)) n++;
                sprintf(ln, "sink gr:%.100s  GNU Radio medium", t); if (add_line(out, cap, &len, ln)) n++;
            }
        }
    }
    if (add_line(out, cap, &len, "source loop:  in-process loopback (pair with sink loop:)")) n++;
    if (add_line(out, cap, &len, "sink loop:  in-process loopback")) n++;
    if (add_line(out, cap, &len, "source null:  silence")) n++;
    if (add_line(out, cap, &len, "sink null:  discard")) n++;
    return n;
}

/* the "48000Hz" token of a pactl sample spec, 0 none */
static int hz_token(const char *s)
{
    const char *p = s;
    while ((p = strstr(p, "Hz")) != 0) {
        const char *q = p;
        while (q > s && q[-1] >= '0' && q[-1] <= '9') q--;
        if (q < p) return atoi(q);
        p += 2;
    }
    return 0;
}

int aio_native_rate(const char *addr, int out)
{
    char dev[300];
    size_t n;
    if (!addr) return 0;
    if (aio_addr_rate(addr) > 0) return aio_addr_rate(addr);
    if (!strncmp(addr, "gr:", 3) || !strncmp(addr, "iq:", 3) || !strncmp(addr, "rtlsdr:", 7)) return 48000;
    n = strcspn(addr, ";/");
    if (n >= sizeof dev) return 0;
    memcpy(dev, addr, n); dev[n] = 0;
#ifdef __APPLE__
    if (!strncmp(dev, "ca:", 3) || !strncmp(dev, "sd:", 3)) return aio_ca_rate(dev + 3, out);
    if (!strcmp(dev, "default")) return aio_ca_rate("", out);
#else
    if (!strncmp(dev, "pulse:", 6) || !strcmp(dev, "default")) {
        char name[300], cmd[80], row[600];
        FILE *p;
        int rate = 0;
        strcpy(name, dev[0] == 'p' ? dev + 6 : "");
        if (!name[0]) {
            sprintf(cmd, "pactl get-default-%s 2>/dev/null", out ? "sink" : "source");
            p = popen(cmd, "r");
            if (!p) return 0;
            if (!fgets(name, sizeof name, p)) name[0] = 0;
            pclose(p);
            name[strcspn(name, "\r\n")] = 0;
            if (!name[0]) return 0;
        }
        sprintf(cmd, "pactl list short %s 2>/dev/null", out ? "sinks" : "sources");
        p = popen(cmd, "r");
        if (!p) return 0;
        while (fgets(row, sizeof row, p)) {                       /* index, name, driver, spec, state */
            char *a = strchr(row, '\t'), *b;
            if (!a) continue;
            b = strchr(a + 1, '\t');
            if (!b) continue;
            *b = 0;
            if (strcmp(a + 1, name)) continue;
            b = strchr(b + 1, '\t');
            if (b) rate = hz_token(b + 1);
            break;
        }
        pclose(p);
        return rate;
    }
    if (!strncmp(dev, "alsa:", 5)) {
        const char *q = dev + 5;
        int card = -1, sub = 0, rate = 0;
        char path[120], row[200];
        FILE *f;
        if (!strncmp(q, "plughw:", 7)) q += 7;
        else if (!strncmp(q, "hw:", 3)) q += 3;
        else return 0;
        if (sscanf(q, "%d,%d", &card, &sub) < 1 || card < 0) return 0;
        sprintf(path, "/proc/asound/card%d/pcm%d%c/sub0/hw_params", card, sub, out ? 'p' : 'c');
        f = fopen(path, "r");
        if (!f) return 0;
        while (fgets(row, sizeof row, f)) if (!strncmp(row, "rate:", 5)) { rate = atoi(row + 5); break; }
        fclose(f);
        return rate;
    }
#endif
    return 0;
}

/* ---------------------------------------------------------------- host OS mixer */
static int run_line(const char *cmd, char *out, int cap)
{
    FILE *p = popen(cmd, "r");
    int n = 0;
    out[0] = 0;
    if (!p) return -1;
    n = (int)fread(out, 1, (size_t)(cap - 1), p);
    out[n < 0 ? 0 : n] = 0;
    return pclose(p) == 0 ? 0 : -1;
}

#ifndef __APPLE__
/* hostmixer: the mean of the "-7.50 dB" figures pactl prints or the "[-7.50dB]" ones amixer prints, -inf skipped; 0 none */
static int mean_db(const char *s, double *out)
{
    const char *p = s;
    double sum = 0.0;
    int n = 0;
    while ((p = strstr(p, "dB")) != 0) {
        const char *q = p;
        while (q > s && q[-1] == ' ') q--;
        while (q > s && ((q[-1] >= '0' && q[-1] <= '9') || q[-1] == '.' || q[-1] == '-' || q[-1] == '+')) q--;
        if (q < p && ((*q >= '0' && *q <= '9') || *q == '-' || *q == '+')) { sum += atof(q); n++; }
        p += 2;
    }
    if (n) *out = sum / n;
    return n;
}

static int first_pct(const char *s)
{
    const char *p = strchr(s, '%');
    while (p && p > s && p[-1] >= '0' && p[-1] <= '9') { const char *q = p; while (q > s && q[-1] >= '0' && q[-1] <= '9') q--; return atoi(q); }
    return -1;
}
#endif

static void quote(char *dst, const char *s)              /* single-quoted for /bin/sh */
{
    *dst++ = '\'';
    for (; *s; s++) { if (*s == '\'') { strcpy(dst, "'\\''"); dst += 4; } else *dst++ = *s; }
    *dst++ = '\''; *dst = 0;
}

int aio_mixer(const char *op, const char *side, const char *val, char *out, int cap, char *err, int errlen)
{
    int s, len = 0;
    char cmd[700], res[400], ln[300], q[600];
    out[0] = 0;
    if (!g_open) { fmt_err(err, errlen, "audio is not open (AUDIO OPEN <rx> <tx>)", 0); return -1; }
    for (s = 0; s < 2; s++) {
        dirctx *d = s ? &TX : &RX;
        const char *nm = s ? "out" : "in";
        int vol = -1, mute = -1, have_db = 0;
        double vdb = 0.0;
        if (side && *side && strcmp(side, nm)) continue;
        if (d->kind == K_NONE) { if (side && *side) { fmt_err(err, errlen, "no device open on side ", nm); return -1; } continue; }
#ifdef __APPLE__
        if (d->kind == K_CA) {
            if (!strcmp(op, "SET")) {
                double v = val[strlen(val) - 1] == '%' ? atof(val) : atof(val) * 100.0;
                sprintf(cmd, "osascript -e 'set volume %s volume %d' 2>&1", s ? "output" : "input", (int)(v + 0.5));
                if (run_line(cmd, res, sizeof res) != 0) { fmt_err(err, errlen, "osascript: ", res); return -1; }
            } else if (!strcmp(op, "MUTE") && s) {
                int on = !strcmp(val, "on") || !strcmp(val, "1") || !strcmp(val, "yes");
                sprintf(cmd, "osascript -e 'set volume output muted %s' 2>&1", on ? "true" : "false");
                run_line(cmd, res, sizeof res);
            }
            sprintf(cmd, "osascript -e '%s volume of (get volume settings)' 2>/dev/null", s ? "output" : "input");
            if (run_line(cmd, res, sizeof res) == 0) vol = atoi(res);
            if (s) { run_line("osascript -e 'output muted of (get volume settings)' 2>/dev/null", res, sizeof res); mute = strstr(res, "true") ? 1 : 0; }
            sprintf(ln, "audio.host.%s.device=%.200s", nm, d->dev[0] ? d->dev : "default"); add_line(out, cap, &len, ln);
            sprintf(ln, "audio.host.%s.backend=coreaudio", nm); add_line(out, cap, &len, ln);
        } else
#else
        if (d->kind == K_PULSE) {
            const char *what = s ? "sink" : "source";
            char dev[300];
            if (d->dev[0]) quote(dev, d->dev); else sprintf(dev, "@DEFAULT_%s@", s ? "SINK" : "SOURCE");
            if (!strcmp(op, "SET")) {
                double v = val[strlen(val) - 1] == '%' ? atof(val) : atof(val) * 100.0;
                sprintf(cmd, "pactl set-%s-volume %s %d%% 2>&1", what, dev, (int)(v + 0.5));
                if (run_line(cmd, res, sizeof res) != 0) { fmt_err(err, errlen, "pactl: ", res); return -1; }
            } else if (!strcmp(op, "MUTE")) {
                int on = !strcmp(val, "on") || !strcmp(val, "1") || !strcmp(val, "yes");
                sprintf(cmd, "pactl set-%s-mute %s %d 2>&1", what, dev, on);
                if (run_line(cmd, res, sizeof res) != 0) { fmt_err(err, errlen, "pactl: ", res); return -1; }
            }
            sprintf(cmd, "pactl get-%s-volume %s 2>/dev/null", what, dev);
            if (run_line(cmd, res, sizeof res) == 0) { vol = first_pct(res); have_db = mean_db(res, &vdb); }
            sprintf(cmd, "pactl get-%s-mute %s 2>/dev/null", what, dev);
            if (run_line(cmd, res, sizeof res) == 0) mute = strstr(res, "yes") ? 1 : 0;
            sprintf(ln, "audio.host.%s.device=%.200s", nm, d->dev[0] ? d->dev : "default"); add_line(out, cap, &len, ln);
            sprintf(ln, "audio.host.%s.backend=pulse", nm); add_line(out, cap, &len, ln);
        } else if (d->kind == K_ALSA) {
            const char *ctl = s ? "Master" : "Capture";
            if (!strcmp(op, "SET")) {
                double v = val[strlen(val) - 1] == '%' ? atof(val) : atof(val) * 100.0;
                sprintf(cmd, "amixer -q sset %s %d%% 2>&1", ctl, (int)(v + 0.5));
                if (run_line(cmd, res, sizeof res) != 0) { fmt_err(err, errlen, "amixer: ", res); return -1; }
            } else if (!strcmp(op, "MUTE")) {
                int on = !strcmp(val, "on") || !strcmp(val, "1") || !strcmp(val, "yes");
                sprintf(cmd, "amixer -q sset %s %s 2>&1", ctl, on ? (s ? "mute" : "nocap") : (s ? "unmute" : "cap"));
                run_line(cmd, res, sizeof res);
            }
            sprintf(cmd, "amixer sget %s 2>/dev/null", ctl);
            if (run_line(cmd, res, sizeof res) == 0) { vol = first_pct(res); mute = strstr(res, "[off]") ? 1 : 0; have_db = mean_db(res, &vdb); }
            sprintf(ln, "audio.host.%s.device=%.200s", nm, d->dev[0] ? d->dev : "default"); add_line(out, cap, &len, ln);
            sprintf(ln, "audio.host.%s.backend=alsa", nm); add_line(out, cap, &len, ln);
        } else
#endif
        {
            if (strcmp(op, "GET")) { fmt_err(err, errlen, "no host mixer for this device: ", s ? tx_addr : rx_addr); return -1; }
            sprintf(ln, "audio.host.%s.device=%.200s", nm, s ? tx_addr : rx_addr); add_line(out, cap, &len, ln);
            sprintf(ln, "audio.host.%s.volume=n/a (not a sound card)", nm); add_line(out, cap, &len, ln);
            continue;
        }
        (void)q;
        if (vol >= 0) { sprintf(ln, "audio.host.%s.volume=%.2f", nm, vol / 100.0); add_line(out, cap, &len, ln); }
        else { sprintf(ln, "audio.host.%s.volume=unknown", nm); add_line(out, cap, &len, ln); }
        if (have_db) { sprintf(ln, "audio.host.%s.volume_db=%.1f", nm, vdb); add_line(out, cap, &len, ln); }
        if (mute >= 0) { sprintf(ln, "audio.host.%s.mute=%s", nm, mute ? "on" : "off"); add_line(out, cap, &len, ln); }
    }
    return 0;
}

/* ---------------------------------------------------------------- GNU Radio medium on this machine */
static pid_t gr_pid;

static int json_int(const char *js, const char *key, long *v)
{
    char k[64];
    const char *p;
    sprintf(k, "\"%.50s\"", key);
    p = strstr(js, k);
    if (!p) return 0;
    p = strchr(p + strlen(k), ':');
    if (!p) return 0;
    *v = (long)strtod(p + 1, 0);
    return 1;
}

static void mkdirs(const char *path)
{
    char b[600], *p;
    strncpy(b, path, sizeof b - 1); b[sizeof b - 1] = 0;
    for (p = b + 1; *p; p++) if (*p == '/') { *p = 0; mkdir(b, 0755); *p = '/'; }
    mkdir(b, 0755);
}

static int is_file(const char *p) { struct stat st; return stat(p, &st) == 0 && S_ISREG(st.st_mode); }

static int find_medium(char *out)
{
    const char *env = getenv("MODEMGUI_GR_MEDIUM");
    const char *rel[5] = { "/gnuradio/gr_rf_medium.py", "/../Resources/gnuradio/gr_rf_medium.py",
                           "/../gnuradio/gr_rf_medium.py", "/../../../gnuradio/gr_rf_medium.py", 0 };
    int k;
    if (env && *env) { strcpy(out, env); return is_file(out); }
    for (k = 0; rel[k]; k++) { sprintf(out, "%.400s%s", exe_dir, rel[k]); if (is_file(out)) return 1; }
    return 0;
}

static int find_gr_python(char *out)
{
    const char *env = getenv("MODEMGUI_GR_PYTHON");
    const char *cand[3] = { "/usr/bin/python3", "python3", 0 };
    char cmd[600], q[520];
    int k;
    if (env && *env) {
        quote(q, env); sprintf(cmd, "%s -c 'import gnuradio.gr' >/dev/null 2>&1", q);
        if (system(cmd) == 0) { strcpy(out, env); return 1; }
        return 0;
    }
    for (k = 0; cand[k]; k++) {
        sprintf(cmd, "%s -c 'import gnuradio.gr' >/dev/null 2>&1", cand[k]);
        if (system(cmd) == 0) { strcpy(out, cand[k]); return 1; }
    }
    return 0;
}

int aio_gr_local(int nodes, int base_port, int rate, const char *fmt, double noise_amp, int node,
                 char *addr_out, int addr_cap, char *err, int errlen)
{
    char dir[600], ready[700], logp[700], script[600], py[520], js[2000], a_nodes[16], a_port[16], a_rate[16], a_noise[32], *argv[24];
    const char *home = getenv("XDG_CACHE_HOME");
    FILE *f;
    long pid = 0, sr = 0;
    double end;
    int st, n = 0;
    if (nodes < node + 1) nodes = node + 1;
    if (home && *home) sprintf(dir, "%.400s/modemgui/gr_medium_%d", home, base_port);
    else sprintf(dir, "%.400s/.cache/modemgui/gr_medium_%d", getenv("HOME") ? getenv("HOME") : "/tmp", base_port);
    sprintf(ready, "%s/medium_ready.json", dir);
    sprintf(logp, "%s/gui_launch.log", dir);
    if (addr_cap < 64) return -1;
    sprintf(addr_out, "gr:127.0.0.1:%d%s", base_port + node, strcmp(fmt, "sc16") ? "" : "/sc16");
    if ((f = fopen(ready, "r")) != 0) {          /* one already runs here: share it (never probe-connect: it would steal a node port) */
        size_t m = fread(js, 1, sizeof js - 1, f);
        fclose(f); js[m] = 0;
        if (json_int(js, "pid", &pid) && pid > 0 && kill((pid_t)pid, 0) == 0) {
            json_int(js, "samp_rate", &sr);
            if (sr != rate) { char m2[160]; sprintf(m2, "a GNU Radio medium already runs on port %d at %ld S/s, not %d", base_port, sr, rate); fmt_err(err, errlen, m2, 0); return -1; }
            if (!strstr(js, fmt)) { fmt_err(err, errlen, "the running GNU Radio medium uses another wire format than ", fmt); return -1; }
            return 0;
        }
    }
    if (!find_medium(script)) { fmt_err(err, errlen, "gr_rf_medium.py not found beside the binary (gnuradio/) -- set MODEMGUI_GR_MEDIUM", 0); return -1; }
    if (!find_gr_python(py)) { fmt_err(err, errlen, "no Python with GNU Radio (apt install gnuradio, or set MODEMGUI_GR_PYTHON)", 0); return -1; }
    mkdirs(dir);
    unlink(ready);
    sprintf(a_nodes, "%d", nodes); sprintf(a_port, "%d", base_port); sprintf(a_rate, "%d", rate); sprintf(a_noise, "%g", noise_amp);
    argv[n++] = py; argv[n++] = script; argv[n++] = "--nodes"; argv[n++] = a_nodes; argv[n++] = "--bind"; argv[n++] = "127.0.0.1";
    argv[n++] = "--base-port"; argv[n++] = a_port; argv[n++] = "--samp-rate"; argv[n++] = a_rate; argv[n++] = "--format";
    argv[n++] = (char *)(strcmp(fmt, "sc16") ? "cf32" : "sc16"); argv[n++] = "--gain"; argv[n++] = "1"; argv[n++] = "--noise-amp";
    argv[n++] = a_noise; argv[n++] = "--out"; argv[n++] = dir; argv[n] = 0;
    gr_pid = spawn(argv, 0, 0, logp);
    if (gr_pid <= 0) { gr_pid = 0; fmt_err(err, errlen, "cannot start ", py); return -1; }
    end = now_s() + 20.0;                        /* GNU Radio import + flowgraph start on a cold host */
    while (now_s() < end) {
        if ((f = fopen(ready, "r")) != 0) { fclose(f); return 0; }
        if (waitpid(gr_pid, &st, WNOHANG) == gr_pid) {
            char tail[300];
            gr_pid = 0; file_tail(logp, tail, sizeof tail);
            fmt_err(err, errlen, "GNU Radio medium exited: ", tail[0] ? tail : "no output");
            return -1;
        }
        msleep(100);
    }
    aio_gr_stop();
    fmt_err(err, errlen, "GNU Radio medium not ready after 20 s, log ", logp);
    return -1;
}

void aio_gr_stop(void) { if (gr_pid > 0) reap(&gr_pid); }

/* ---------------------------------------------------------------- this port's table, aio_ops.h */
#ifdef AIO_PORT_N
#define AIO_OPS_NAME AIO_PN(_ops)
#else
#define AIO_OPS_NAME aio0_ops
#endif
const aio_ops AIO_OPS_NAME = {
    aio_open, aio_close, aio_is_open, aio_rate, aio_error, aio_rx_addr, aio_tx_addr, aio_rx_iq, aio_tx_iq,
    aio_rx_read, aio_rx_unread, aio_tx_push, aio_tx_frame, aio_tx_pending, aio_tx_latency, aio_tx_total, aio_rx_total,
    aio_tx_refused, aio_set_gate, aio_gate_event, aio_gate_status, aio_tx_clearance, aio_tx_rf, aio_tx_rf_auto,
    aio_gate_max_burst, aio_addr_rate, aio_set_exe, aio_wake_fd, aio_wake_clear
};
#ifndef AIO_PORT_N
extern const aio_ops aio1_ops, aio2_ops, aio3_ops;
const aio_ops *aio_port_ops(int k)
{
    static const aio_ops *const t[AIO_PORTS] = { &aio0_ops, &aio1_ops, &aio2_ops, &aio3_ops };
    return k >= 0 && k < AIO_PORTS ? t[k] : 0;
}
#endif
