/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dspbench.c -- Help > Calibrate's loopback benchmark; dspbench.h says what each test measures.  C89.
 * Times are wall, CLOCK_MONOTONIC, around the DSP calls only: making the test signal and the noise is not counted. */
#define _POSIX_C_SOURCE 200112L
#ifdef __APPLE__
#define _DARWIN_C_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "dsp.h"
#include "fftc.h"
#include "rs255.h"
#include "ofdm_cx.h"
#include "ofdm_cxmod.h"
#include "ofdm_cxdem.h"
#include "ofdm_cxfec.h"
#include "ofdm_rl.h"
#include "ne0kvoc.h"
#include "bond.h"
#include "dspbench.h"

#define RL_LEN 32                      /* RobustLink frames: bytes, and the SNR they meet */
#define RL_SNR -6.0

static const char *const NAMES[DB_NTEST] = { "FPU", "OFDM", "Link", "CSS", "OFDM I/Q", "RS255", "Vocoder", "I/Q max", "RobustLink", "CSS deep",
                                              "Bond 1-way", "Bond 2-way" };
static const char *const STATES[] = { "", "waiting", "running", "pass", "FAIL", "skipped", "stopped" };

const char *db_name(int t) { return t >= 0 && t < DB_NTEST ? NAMES[t] : "?"; }
const char *db_state_name(int s) { return s >= 0 && s <= DB_STOP ? STATES[s] : "?"; }

typedef struct timespec db_tick;
static db_tick tnow(void) { db_tick t; clock_gettime(CLOCK_MONOTONIC, &t); return t; }
static double tsecs(db_tick a, db_tick b) { return (double)(b.tv_sec - a.tv_sec) + (double)(b.tv_nsec - a.tv_nsec) / 1e9; }

static unsigned long drng = 192837465UL;
static double du(void) { drng = drng * 1103515245UL + 12345UL; return (double)((drng >> 8) & 0xFFFFFFUL) / 16777216.0; }
static double dg(void) { double a = du(), b = du(); if (a < 1e-12) a = 1e-12; return sqrt(-2.0 * log(a)) * cos(6.283185307179586 * b); }

static void (*dout)(const char *);
static int dtest;
static double dpeak;                   /* the worst second, for the summary line: set by the tests that measure it */

static void summary(int state, double load, double val, const char *detail)
{
    char s[220];
    sprintf(s, "result: %.150s", detail);
    dout(s);
    sprintf(s, "#P %d %.6g", dtest, dpeak);
    dout(s);
    dpeak = 0.0;
    sprintf(s, "#S %d %d %.6g %.6g %.120s", dtest, state, load, val, detail);
    dout(s);
}

/* ------------------------------------------------------------------ FPU */

static volatile double sink;

static void t_fpu(void)
{
    static double a[1024], b[1024], re[1024], im[1024];
    char s[200];
    double acc, mflops, ffts, libm, t;
    long reps, k;
    int i;
    db_tick c0, c1;
    for (i = 0; i < 1024; i++) { a[i] = du() - 0.5; b[i] = du() - 0.5; }
    /* multiply-add: four running sums so the adds do not wait on each other */
    reps = 0; c0 = tnow();
    do {
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        for (k = 0; k < 64; k++)
            for (i = 0; i < 1024; i += 4) {
                s0 += a[i] * b[i]; s1 += a[i + 1] * b[i + 1]; s2 += a[i + 2] * b[i + 2]; s3 += a[i + 3] * b[i + 3];
            }
        sink += s0 + s1 + s2 + s3;
        reps += 64;
        c1 = tnow(); t = tsecs(c0, c1);
    } while (t < 0.4);
    mflops = 2.0 * 1024.0 * (double)reps / t / 1e6;
    sprintf(s, "multiply-add: %.0f MFLOPS, %ld passes of 1024 in %.2f s", mflops, reps, t); dout(s);
    /* 1024 point complex FFT, forward and back */
    reps = 0; c0 = tnow();
    for (i = 0; i < 1024; i++) { re[i] = a[i]; im[i] = b[i]; }
    do {
        for (k = 0; k < 16; k++) { fftc_pow2(re, im, 1024, 0); fftc_pow2(re, im, 1024, 1); }
        reps += 32;
        c1 = tnow(); t = tsecs(c0, c1);
    } while (t < 0.4);
    ffts = (double)reps / t;
    sprintf(s, "FFT 1024: %.0f a second, %.0f MFLOPS at 5 N log2 N", ffts, ffts * 5.0 * 1024.0 * 10.0 / 1e6); dout(s);
    /* libm: sin, exp, log, sqrt */
    reps = 0; acc = 0.0; c0 = tnow();
    do {
        for (i = 0; i < 1024; i++) {
            double x = a[i] + 1.0;
            acc += sin(x) + exp(-x) + log(x) + sqrt(x);
        }
        reps += 4 * 1024;
        c1 = tnow(); t = tsecs(c0, c1);
    } while (t < 0.4);
    sink += acc;
    libm = (double)reps / t / 1e6;
    sprintf(s, "libm: %.2f M calls a second, sin exp log sqrt", libm); dout(s);
    sprintf(s, "%.0f MFLOPS %.0f FFT/s %.1fM libm/s", mflops, ffts, libm);
    summary(DB_PASS, -1.0, mflops, s);
}

/* ------------------------------------------------------------------ OFDM, Link, CSS: the existing benches, read back */

static double w_load, w_load2, w_rate;
static int w_frames, w_ok, w_res, w_fail;
static char w_fail_s[120];

static void w_reset(void) { w_load = w_load2 = -1.0; w_rate = 0.0; w_frames = w_ok = -1; w_res = 0; w_fail = 0; w_fail_s[0] = 0; }

static void w_common(const char *l)
{
    dout(l);
    if (!strncmp(l, "FAIL", 4) && !w_fail) { w_fail = 1; sprintf(w_fail_s, "%.110s", l); }
    if (!strncmp(l, "RESULT: ", 8)) w_res = strstr(l, "real time OK") ? (strstr(l, "half-duplex") ? 2 : 1) : -1;
}

static void w_ofdm(const char *l)
{
    double a, b, c, d;
    int f, sz, ok;
    w_common(l);
    if (sscanf(l, "  encode + decode %lf s for %lf s of audio = %lfx real time; net payload %lf", &a, &b, &c, &d) == 4) { w_load = c; w_rate = d; }
    if (sscanf(l, "loopback: %d frames of %d B, %lf s of audio sent, %d decoded", &f, &sz, &a, &ok) == 4) { w_frames = f; w_ok = ok; }
}

static void w_link(const char *l)
{
    double a, b, c, d;
    int f, ok;
    w_common(l);
    if (sscanf(l, "  time: TX %lf s (%lfx real time), decode %lf s (%lfx", &a, &b, &c, &d) == 4) w_load = b + d;
    if (sscanf(l, "  time: sync search %lf s (%lfx", &a, &b) == 2) w_load2 = b;
    if (sscanf(l, "link TX + decode: %d frames, %lf s of audio, %d decoded", &f, &a, &ok) == 3) { w_frames = f; w_ok = ok; }
}

static void w_css(const char *l)
{
    double a, b, c, d;
    int ok, n;
    long ns, sy;
    w_common(l);
    if (sscanf(l, "  time: encode %lf s (%lfx real time), decode %lf s (%lfx", &a, &b, &c, &d) == 4) w_load = b + d;
    if (sscanf(l, "loopback: %lf s of audio (%ld samples), %ld symbols decoded, %d/%d frames", &a, &ns, &sy, &ok, &n) == 5) { w_frames = n; w_ok = ok; }
}

static void w_finish(int rc)
{
    char s[160];
    int st;
    if (w_fail || rc) { summary(DB_FAIL, w_load, w_rate, w_fail ? w_fail_s : "the bench stopped early"); return; }
    if (w_load < 0.0) { summary(DB_FAIL, -1.0, 0.0, "no time line in the bench's output"); return; }
    st = w_res > 0 && w_ok == w_frames ? DB_PASS : DB_FAIL;
    s[0] = 0;
    if (w_frames >= 0) sprintf(s, "%d/%d frames", w_ok, w_frames);
    if (w_rate > 0.0) sprintf(s + strlen(s), " %.0f bit/s", w_rate);
    if (w_load2 >= 0.0) sprintf(s + strlen(s), " listen %.1f%%", 100.0 * w_load2);
    if (w_res == 2) strcat(s, ", half duplex");
    else if (w_ok != w_frames) strcat(s, ", frames lost");
    else if (w_res < 0) strcat(s, ", too slow");
    summary(st, w_load, w_rate, s);
}

/* ------------------------------------------------------------------ OFDM I/Q */

/* one Complex-modem geometry: the station's I/Q rate at QPSK and rate 2/3, or the most it can carry */
typedef struct { int fs, nfft, pilot, bits, fec; double cp, half_bw, snr; } iq_set;

static void iq_station(const db_params *p, iq_set *q)
{
    q->fs = p->iq_fs > 0 ? p->iq_fs : 240000; q->nfft = 256; q->pilot = 8; q->bits = 2; q->fec = OFDM_CXFEC_R23;
    q->cp = 0.25; q->half_bw = (double)(long)(q->fs * 0.42); q->snr = 25.0;
}

static void iq_max(iq_set *q)
{
    q->fs = 1250000; q->nfft = 1024; q->pilot = 16; q->bits = 10; q->fec = OFDM_CXFEC_R34;
    q->cp = 0.125; q->half_bw = 500000.0; q->snr = 40.0;
}

static void t_iq(const iq_set *q)
{
    ofdm_cxcfg x;
    ofdm_cxmod *m = 0;
    ofdm_cxdem *d = 0;
    ofdm_cxdem_out info;
    void *mm = 0, *dm = 0;
    int *bat = 0, nd, k, chunk, frames = 0, ok = 0, rc;
    size_t need;
    long fl, dl, lead, n, i;
    double *tx = 0, *rx = 0, taper = 0.08, edge, rms, sigma, air = 0.0, t_enc = 0.0, t_dec = 0.0, ld;
    unsigned char *msg = 0, *got = 0;
    char s[220];
    db_tick c0, c1;
    int fs = q->fs, IQ_FEC = q->fec;

    edge = q->half_bw;
    for (k = 0; k < 2; k++) {
        if (ofdm_cxcfg_build(&x, q->nfft, q->cp, -edge, edge, q->pilot, fs, 16, 2040, 2, taper, 20.0, 32, 1)) {
            summary(DB_FAIL, -1.0, 0.0, "ofdm_cxcfg_build refused the geometry"); return;
        }
        if (x.c.taper_samples * 4 <= x.c.cp_len) break;
        taper = 1000.0 * (double)(x.c.cp_len / 4) / (double)fs;
    }
    nd = x.c.n_data_carriers; chunk = x.c.chunk_bytes;
    bat = (int *)malloc(sizeof(int) * (size_t)(nd > 0 ? nd : 1));
    if (!bat) { summary(DB_FAIL, -1.0, 0.0, "out of memory"); return; }
    for (k = 0; k < nd; k++) bat[k] = q->bits;
    need = ofdm_cxmod_workspace_fec(&x, bat, IQ_FEC);
    if (!need || !(mm = malloc(need)) || ofdm_cxmod_init_fec(&m, mm, need, &x, bat, IQ_FEC)) { summary(DB_FAIL, -1.0, 0.0, "ofdm_cxmod_init failed"); goto out; }
    need = ofdm_cxdem_workspace_fec(&x, bat, IQ_FEC);
    if (!need || !(dm = malloc(need)) || ofdm_cxdem_init_fec(&d, dm, need, &x, bat, IQ_FEC)) { summary(DB_FAIL, -1.0, 0.0, "ofdm_cxdem_init failed"); goto out; }
    ofdm_cxdem_set_erasures(d, 1);
    ofdm_cxdem_set_tracking(d, OFDM_CXDEM_TRACK_PILOTS | OFDM_CXDEM_TRACK_H);
    fl = ofdm_cxmod_frame_samples(m); dl = ofdm_cxdem_frame_samples(d);
    lead = x.c.cp_len;
    tx = (double *)malloc(sizeof(double) * 2 * (size_t)fl);
    rx = (double *)malloc(sizeof(double) * 2 * (size_t)(fl + 2 * lead));
    msg = (unsigned char *)malloc((size_t)chunk); got = (unsigned char *)malloc((size_t)chunk);
    if (!tx || !rx || !msg || !got || dl > fl) { summary(DB_FAIL, -1.0, 0.0, "out of memory"); goto out; }
    sprintf(s, "config: I/Q %d sps, FFT %d, cp %g, band %+.0f to %+.0f Hz, %d data carriers x %d bits, inner code %d, chunk %d B, frame %ld samples = %.1f ms, SNR %.0f dB",
            fs, q->nfft, q->cp, x.c.freq_lo_hz, x.c.freq_hi_hz, nd, q->bits, IQ_FEC, chunk, fl, 1000.0 * (double)fl / (double)fs, q->snr);
    dout(s);
    while (air < 2.0 && frames < 2000) {
        for (i = 0; i < chunk; i++) msg[i] = (unsigned char)(du() * 256.0);
        c0 = tnow();
        n = ofdm_cxmod_frame(m, (unsigned)(frames & 0xFFFF), msg, tx, fl);
        c1 = tnow(); t_enc += tsecs(c0, c1);
        if (n <= 0) { summary(DB_FAIL, -1.0, 0.0, "ofdm_cxmod_frame failed"); goto out; }
        for (i = 0, rms = 0.0; i < 2 * n; i++) rms += tx[i] * tx[i];
        sigma = sqrt(rms / (double)(2 * n)) / pow(10.0, q->snr / 20.0);
        for (i = 0; i < 2 * (n + 2 * lead); i++) rx[i] = sigma * dg();
        for (i = 0; i < 2 * n; i++) rx[2 * lead + i] += tx[i];
        memset(&info, 0, sizeof info);
        c0 = tnow();
        rc = ofdm_cxdem_frame(d, rx, (int)(n + 2 * lead), (int)lead, 0.0, got, chunk, &info);
        c1 = tnow(); t_dec += tsecs(c0, c1);
        frames++; air += (double)n / (double)fs;
        if (rc == 0 && !memcmp(got, msg, (size_t)chunk)) ok++;
    }
    ld = (t_enc + t_dec) / air;
    sprintf(s, "loopback: %d frames, %.2f s of I/Q, %d decoded correctly", frames, air, ok); dout(s);
    sprintf(s, "  time: encode %.2f s (%.3fx real time), decode %.2f s (%.3fx real time)", t_enc, t_enc / air, t_dec, t_dec / air); dout(s);
    sprintf(s, "%d/%d frames %.0f kbit/s%s", ok, frames, (double)ok * chunk * 8.0 / air / 1000.0,
            ok != frames ? ", frames lost" : ld > 1.0 ? ", too slow" : "");
    summary(ok == frames && ld <= 1.0 ? DB_PASS : DB_FAIL, ld, (double)ok * chunk * 8.0 / air, s);
out:
    free(mm); free(dm); free(bat); free(tx); free(rx); free(msg); free(got);
}

/* ------------------------------------------------------------------ RS255 */

#define RS_MSG 4080

static void t_rs(void)
{
    static unsigned char msg[RS_MSG], enc[RS_MSG * 2], dec[RS_MSG];
    rs255 *rs;
    void *mem;
    size_t need = rs255_workspace(16);
    int n, i, er, bad = 0, blocks;
    long reps = 0;
    double t_e = 0.0, t_d = 0.0, mb;
    char s[200];
    db_tick c0, c1, w0;
    if (!need || !(mem = malloc(need)) || rs255_init(&rs, mem, need, 16)) { summary(DB_FAIL, -1.0, 0.0, "rs255_init failed"); return; }
    for (i = 0; i < RS_MSG; i++) msg[i] = (unsigned char)(du() * 256.0);
    w0 = tnow();
    do {
        c0 = tnow();
        n = rs255_encode(rs, msg, RS_MSG, enc, (int)sizeof enc);
        c1 = tnow(); t_e += tsecs(c0, c1);
        if (n <= 0) { bad++; break; }
        blocks = (n + 254) / 255;
        for (i = 0; i < blocks; i++) {             /* 4 byte errors in every block, half what 16 parity bytes correct */
            int j;
            for (j = 0; j < 4; j++) { long at = (long)i * 255 + (long)(du() * 255.0); if (at < n) enc[at] ^= (unsigned char)(1 + du() * 254.0); }
        }
        c0 = tnow();
        if (rs255_decode(rs, enc, n, dec, (int)sizeof dec, &er) != RS_MSG || memcmp(dec, msg, RS_MSG)) bad++;
        c1 = tnow(); t_d += tsecs(c0, c1);
        reps++;
    } while (tsecs(w0, c1) < 0.8);
    mb = (double)reps * RS_MSG / t_d / 1e6;
    sprintf(s, "rs255 16 parity bytes: %ld messages of %d B, encode %.2f MB/s, decode with 4 errors a block %.2f MB/s, %d wrong",
            reps, RS_MSG, (double)reps * RS_MSG / t_e / 1e6, mb, bad);
    dout(s);
    sprintf(s, "dec %.2f MB/s enc %.2f MB/s%s", mb, (double)reps * RS_MSG / t_e / 1e6, bad ? ", decode errors" : "");
    summary(bad ? DB_FAIL : DB_PASS, -1.0, mb, s);
    free(mem);
}

/* ------------------------------------------------------------------ Vocoder */

static void t_voc(const db_params *p)
{
    static nvc_enc e;
    static nvc_dec d;
    static double x[NVC_HOP], y[NVC_SF_SAMPLES * 2];
    unsigned char b[NVC_MAX_SF * 4];
    long total = 0, out = 0, k, sec = 10L * NVC_FS;
    double ph = 0.0, t_e = 0.0, t_d = 0.0, air, ld;
    int i, h, nb;
    char s[200];
    db_tick c0, c1;
    if (!p->book) { summary(DB_SKIP, -1.0, 0.0, "no codebook loaded: Voice > Codebook"); return; }
    nvc_enc_init(&e, p->book, p->voc_mode);
    nvc_dec_init(&d, p->book, p->voc_mode);
    while (total < sec) {
        for (i = 0; i < NVC_HOP; i++, total++) {     /* a voiced tone: 110 to 150 Hz, ten harmonics, a 3 Hz syllable rate */
            double f0 = 130.0 + 20.0 * sin(6.283185307179586 * 0.7 * (double)total / NVC_FS), env, v = 0.0;
            ph += 6.283185307179586 * f0 / NVC_FS;
            for (h = 1; h <= 10; h++) v += sin((double)h * ph) / (double)h;
            env = 0.5 + 0.5 * sin(6.283185307179586 * 3.0 * (double)total / NVC_FS);
            x[i] = 0.2 * env * v + 0.003 * dg();
        }
        c0 = tnow();
        nb = nvc_enc_push(&e, x, NVC_HOP, b, (int)sizeof b);
        c1 = tnow(); t_e += tsecs(c0, c1);
        if (nb < 0) { summary(DB_FAIL, -1.0, 0.0, "nvc_enc_push: buffer short"); return; }
        if (nb > 0) {
            c0 = tnow();
            k = nvc_dec_push(&d, b, nb, y, (long)(sizeof y / sizeof y[0]));
            c1 = tnow(); t_d += tsecs(c0, c1);
            if (k > 0) out += k;
        }
    }
    air = (double)total / NVC_FS;
    ld = (t_e + t_d) / air;
    sprintf(s, "%s: %.1f s of speech, %ld samples back, %ld frames encoded", nvc_mode_name(p->voc_mode), air, out, e.frames); dout(s);
    sprintf(s, "  time: encode %.3f s (%.4fx real time), decode %.3f s (%.4fx real time)", t_e, t_e / air, t_d, t_d / air); dout(s);
    sprintf(s, "%ld of %ld samples back", out, total);
    summary(out > total / 2 && ld <= 1.0 ? DB_PASS : DB_FAIL, ld, 0.0, s);
}

/* ------------------------------------------------------------------ Link bond: UDP in, the bond, UDP out */

/* Two bonds in this process, node 1 and node 2, at the station's bond.* settings, their legs ideal in-memory queues:
   whatever one end's TX leg takes reaches the far end's RX leg of the same number on the next pass.  A sender socket
   writes datagrams into node 1's UDP port; the node reads them as udp_poll does, each datagram one bond_send; the far
   node's delivered messages go out of its UDP port, as udp_deliver sends them, to a reader socket that checks each one
   byte for byte.  One way: two TX legs to two RX legs, nothing comes back.  Both ways: one leg each way, each end
   sending and receiving at once, the reverse leg carrying the receiver's status when bond.arq is on.  Rate is message
   bytes out of the reader socket over the wall time, every side on this one core. */
#define BB_MSG   1024                  /* bytes a datagram */
#define BB_SEND_S 1.5                  /* seconds of sending, then up to BB_DRAIN_S for the last ones */
#define BB_DRAIN_S 3.0
#define BB_NMAX  200000L               /* messages a direction at most */
#define BB_QPK   64                    /* sends a leg queue holds */

typedef struct { unsigned char *d[BB_QPK]; int n[BB_QPK], h, c; } bb_leg;
typedef struct {
    bond *b;
    int node_fd, app_in, app_out;       /* the node's UDP port; the sender's socket; the reader's, bound */
    struct sockaddr_in node_a, out_a;
    bb_leg leg[BOND_LEGS + 1];          /* this end's TX legs */
    long sent, got, wrong, dup, tx_fail, refused;
    unsigned char *seen;                /* a bit a message, of the direction this end receives */
    unsigned char pend[BB_MSG + 8];
    int npend;
} bb_end;

static bb_end bbe[2];
static double bb_now;

static int bbl_room(void *u, int k) { bb_end *e = (bb_end *)u; return e->leg[k].c < BB_QPK ? 4096 : 0; }
static int bbl_send(void *u, int k, const unsigned char *d, int n)
{
    bb_end *e = (bb_end *)u;
    bb_leg *l = &e->leg[k];
    int i;
    if (l->c >= BB_QPK) return -1;
    i = (l->h + l->c) % BB_QPK;
    if (!l->d[i] && !(l->d[i] = (unsigned char *)malloc(4096 + 64))) return -1;
    if (n > 4096 + 64) return -1;
    memcpy(l->d[i], d, (size_t)n); l->n[i] = n; l->c++;
    return 0;
}
static int bbl_idle(void *u, int k) { return ((bb_end *)u)->leg[k].c == 0; }
static void bbl_deliver(void *u, int origin, const unsigned char *d, int n)
{
    bb_end *e = (bb_end *)u;
    (void)origin;
    sendto(e->node_fd, d, (size_t)n, 0, (struct sockaddr *)&e->out_a, sizeof e->out_a);   /* udp_deliver */
}
static void bbl_sent(void *u, int ok, const char *why) { (void)why; if (!ok) ((bb_end *)u)->tx_fail++; }
static void bbl_log(void *u, const char *s) { (void)u; if (strstr(s, "fail") || strstr(s, "drop")) dout(s); }

/* message seq of direction dir: its bytes follow from the two; the last is never CR or LF, which udp_poll strips */
static void bb_fill(unsigned char *m, int dir, unsigned long seq)
{
    unsigned long r = seq * 2654435761UL + (unsigned long)dir * 40503UL + 1UL;
    int i;
    m[0] = (unsigned char)dir; m[1] = (unsigned char)(seq >> 16); m[2] = (unsigned char)(seq >> 8); m[3] = (unsigned char)seq;
    for (i = 4; i < BB_MSG; i++) { r = r * 1103515245UL + 12345UL; m[i] = (unsigned char)(r >> 16); }
    m[BB_MSG - 1] = 'Z';
}

static int bb_sock(struct sockaddr_in *a)
{
    socklen_t l = sizeof *a;
    int fd = socket(AF_INET, SOCK_DGRAM, 0), big = 1 << 20;
    if (fd < 0) return -1;
    memset(a, 0, sizeof *a); a->sin_family = AF_INET; a->sin_port = 0; a->sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, (char *)&big, sizeof big);
    if (bind(fd, (struct sockaddr *)a, sizeof *a) != 0 || getsockname(fd, (struct sockaddr *)a, &l) != 0) { close(fd); return -1; }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    return fd;
}

static void bb_free(void)
{
    int i, k, j;
    for (i = 0; i < 2; i++) {
        bb_end *e = &bbe[i];
        bond_free(e->b);
        if (e->node_fd >= 0) close(e->node_fd);
        if (e->app_in >= 0) close(e->app_in);
        if (e->app_out >= 0) close(e->app_out);
        for (k = 0; k <= BOND_LEGS; k++) for (j = 0; j < BB_QPK; j++) free(e->leg[k].d[j]);
        free(e->seen);
        memset(e, 0, sizeof *e);
        e->node_fd = e->app_in = e->app_out = -1;
    }
}

/* the node's side of its UDP port: every waiting datagram one bond_send, one refused held until the queue has room */
static void bb_node_in(bb_end *e)
{
    char why[160];
    long n;
    for (;;) {
        if (!e->npend) {
            n = (long)recv(e->node_fd, e->pend, sizeof e->pend - 1, 0);
            if (n <= 0) return;
            while (n > 0 && (e->pend[n - 1] == '\n' || e->pend[n - 1] == '\r')) n--;
            if (n <= 0) continue;
            e->npend = (int)n;
        }
        if (bond_send(e->b, e->pend, e->npend, bb_now, why, (int)sizeof why)) { e->refused++; return; }
        e->npend = 0;
    }
}

static void bb_reader(bb_end *e, int dir)
{
    static unsigned char m[BB_MSG + 8], want[BB_MSG];
    unsigned long seq;
    long n;
    for (;;) {
        n = (long)recv(e->app_out, m, sizeof m, 0);
        if (n <= 0) return;
        seq = ((unsigned long)m[1] << 16) | ((unsigned long)m[2] << 8) | m[3];
        if (n != BB_MSG || m[0] != dir || seq >= (unsigned long)BB_NMAX) { e->wrong++; continue; }
        bb_fill(want, dir, seq);
        if (memcmp(m, want, BB_MSG)) { e->wrong++; continue; }
        if (e->seen[seq >> 3] & (1u << (seq & 7))) { e->dup++; continue; }
        e->seen[seq >> 3] |= (unsigned char)(1u << (seq & 7));
        e->got++;
    }
}

static void t_bond(const db_params *p, int both)
{
    static unsigned char m[BB_MSG];
    bond_cfg c;
    bond_io io;
    char e[200], s[240];
    int i, k, win, nd = both ? 2 : 1, ok;
    long sent_all, got_all, bad = 0;
    double w0, w_end = 0.0, rate[2], tot, cpu;
    clock_t k0;
    db_tick c0;
    memset(bbe, 0, sizeof bbe);
    for (i = 0; i < 2; i++) bbe[i].node_fd = bbe[i].app_in = bbe[i].app_out = -1;
    for (i = 0; i < 2; i++) {
        bb_end *x = &bbe[i];
        bond_cfg_default(&c);
        c.node_id = i + 1; c.peer_id = 2 - i;
        c.spread = p->bond_spread; c.seg_bytes = p->bond_seg > 0 ? p->bond_seg : 240;
        if (p->bond_txq > 0) c.tx_msgs = p->bond_txq;
        if (p->bond_rxq > 0) c.rx_msgs = p->bond_rxq;
        if (p->bond_max > 0) c.max_msg = p->bond_max;
        c.arq = p->bond_arq;
        if (both) { c.leg[1] = i ? BOND_LEG_RX : BOND_LEG_TX; c.leg[2] = i ? BOND_LEG_TX : BOND_LEG_RX; }
        else c.leg[1] = c.leg[2] = i ? BOND_LEG_RX : BOND_LEG_TX;
        memset(&io, 0, sizeof io);
        io.u = x; io.room = bbl_room; io.send = bbl_send; io.idle = bbl_idle; io.deliver = bbl_deliver; io.sent = bbl_sent; io.log = bbl_log;
        if (!(x->b = bond_new(&c, &io, e, (int)sizeof e))) { sprintf(s, "bond_new: %.150s", e); summary(DB_FAIL, -1.0, 0.0, s); bb_free(); return; }
        x->node_fd = bb_sock(&x->node_a); x->app_out = bb_sock(&x->out_a); x->app_in = socket(AF_INET, SOCK_DGRAM, 0);
        x->seen = (unsigned char *)calloc((size_t)(BB_NMAX / 8 + 1), 1);
        if (x->node_fd < 0 || x->app_out < 0 || x->app_in < 0 || !x->seen) { summary(DB_FAIL, -1.0, 0.0, "no loopback UDP socket"); bb_free(); return; }
        fcntl(x->app_in, F_SETFL, fcntl(x->app_in, F_GETFL) | O_NONBLOCK);
    }
    if (c.max_msg < BB_MSG) { sprintf(s, "bond.max_msg_bytes %d is under the %d B datagrams", c.max_msg, BB_MSG); summary(DB_FAIL, -1.0, 0.0, s); bb_free(); return; }
    win = c.tx_msgs + 8;
    sprintf(s, "config: %s, %s, %d B segments, arq %s, queue %d, %d B datagrams over 127.0.0.1, %.1f s of sending",
            both ? "both ways, Rx&Tx -> Tx&Rx, one leg each way" : "one way, Tx&Tx -> Rx&Rx",
            p->bond_spread == BOND_PARITY ? "parity" : p->bond_spread == BOND_MIRROR ? "mirror" : "stripe",
            c.seg_bytes, p->bond_arq ? (both ? "on" : "auto, off: nothing comes back") : "off", c.tx_msgs, BB_MSG, BB_SEND_S);
    dout(s);
    c0 = tnow(); k0 = clock(); w0 = 0.0;
    for (;;) {
        double t = tsecs(c0, tnow());
        int busy = 0;
        bb_now = t;
        for (i = 0; i < nd; i++) {             /* each sender: datagrams into its node's UDP port, win at most in flight */
            bb_end *x = &bbe[i], *y = &bbe[1 - i];
            while (t < BB_SEND_S && x->sent < BB_NMAX && x->sent - y->got - y->wrong < win) {
                bb_fill(m, i + 1, (unsigned long)x->sent);
                if (sendto(x->app_in, m, BB_MSG, 0, (struct sockaddr *)&x->node_a, sizeof x->node_a) != BB_MSG) break;
                x->sent++;
            }
        }
        for (i = 0; i < 2; i++) bb_node_in(&bbe[i]);
        for (i = 0; i < 2; i++) bond_poll(bbe[i].b, bb_now);
        for (i = 0; i < 2; i++)                /* the legs: each queued send to the far end's RX leg */
            for (k = 1; k <= BOND_LEGS; k++) {
                bb_leg *l = &bbe[i].leg[k];
                while (l->c) { bond_rx(bbe[1 - i].b, k, l->d[l->h], l->n[l->h], bb_now); l->h = (l->h + 1) % BB_QPK; l->c--; busy = 1; }
            }
        for (i = 0; i < 2; i++) bond_poll(bbe[i].b, bb_now);
        for (i = 0; i < nd; i++) bb_reader(&bbe[1 - i], i + 1);
        sent_all = got_all = 0;
        for (i = 0; i < nd; i++) { sent_all += bbe[i].sent; got_all += bbe[1 - i].got; }
        if (got_all > 0 && w0 == 0.0) w0 = t;
        if (t >= BB_SEND_S && got_all >= sent_all) { w_end = t; break; }
        if (t >= BB_SEND_S + BB_DRAIN_S) { w_end = t; break; }
        (void)busy;
    }
    cpu = (double)(clock() - k0) / CLOCKS_PER_SEC;
    tot = 0.0;
    for (i = 0; i < nd; i++) {
        bb_end *x = &bbe[i], *y = &bbe[1 - i];
        bond_status st;
        rate[i] = w_end > 0.0 ? (double)y->got * BB_MSG * 8.0 / w_end : 0.0;
        tot += rate[i];
        bad += y->wrong + y->dup + (x->sent - y->got) + x->tx_fail;
        bond_get(x->b, &st);
        sprintf(s, "node %d -> node %d: %ld datagrams in, %ld out intact, %ld wrong, %ld twice, %.2f Mbit/s; bond sent %ld segments, %ld again, %ld status, %ld failed, %ld refused for a full queue",
                i + 1, 2 - i, x->sent, y->got, y->wrong, y->dup, rate[i] / 1e6, st.tx_segs, st.tx_resent, st.st_tx, x->tx_fail, x->refused);
        dout(s);
    }
    sprintf(s, "  time: %.2f s wall, %.2f s CPU, %.1f us CPU a message", w_end, cpu,
            got_all > 0 ? 1e6 * cpu / (double)got_all : 0.0);
    dout(s);
    ok = !bad;
    if (both) sprintf(s, "%s 1>2 %.1f 2>1 %.1f Mbit/s%s", ok ? "all intact" : "lost", rate[0] / 1e6, rate[1] / 1e6, ok ? "" : ", messages lost");
    else sprintf(s, "%ld/%ld msgs %.1f Mbit/s%s", bbe[1].got, bbe[0].sent, rate[0] / 1e6, ok ? "" : ", messages lost");
    summary(ok ? DB_PASS : DB_FAIL, -1.0, tot, s);
    bb_free();
}

/* ------------------------------------------------------------------ the settings line */

void db_cfg(int t, const db_params *p, char *s)
{
    int nfft = p->nfft > 0 ? p->nfft : 1024;
    s[0] = 0;
    switch (t) {
    case DB_FPU: strcpy(s, "1024-pt FFT, 0.4 s a part"); break;
    case DB_OFDM: sprintf(s, "%d Hz %.0f-%.0f FFT %d p%d 25dB", p->fs, p->lo, p->hi, nfft, p->pilot); break;
    case DB_LINK: sprintf(s, "%d Hz %.0f-%.0f FFT %d %dB 25dB", p->fs, p->lo, p->hi, nfft, p->chunk > 0 ? p->chunk : 32); break;
    case DB_CSS: rk_css_bench_desc(s); break;
    case DB_IQ: sprintf(s, "%d sps FFT 256 2 bit 25 dB", p->iq_fs > 0 ? p->iq_fs : 240000); break;
    case DB_RS: strcpy(s, "16 parity, 4 errors a block"); break;
    case DB_VOC: sprintf(s, "%s, 10 s voiced tone", nvc_mode_name(p->voc_mode)); break;
    case DB_IQMAX: strcpy(s, "1.25 Msps 1 MHz FFT 1024 QAM1024 R3/4"); break;
    case DB_CSSDEEP: sprintf(s, "%.0f-%.0f sym %.3f s %dB 10dB wiped", p->css.f_min, p->css.f_max, p->css.dur,
                             p->css.chunk > 0 ? p->css.chunk : 8); break;
    case DB_RL: sprintf(s, "%.0f-%.0f FFT %d G%d %s %d B -6dB", p->rl.f_lo, p->rl.f_hi, p->rl.n_fft, p->rl.groups,
                        p->rl.fec == OFDM_RL_FEC_CC ? "cc" : "rs", RL_LEN); break;
    case DB_BOND: case DB_BONDBI:
        sprintf(s, "%s %s seg %d q%d %d B UDP", t == DB_BOND ? "2 legs" : "1+1 legs",
                p->bond_spread == BOND_PARITY ? "parity" : p->bond_spread == BOND_MIRROR ? "mirror" : "stripe",
                p->bond_seg > 0 ? p->bond_seg : 240, p->bond_txq > 0 ? p->bond_txq : 8, BB_MSG); break;
    default: break;
    }
}

/* ------------------------------------------------------------------ RobustLink */

static void t_rl(const db_params *p)
{
    static unsigned char msg[RL_LEN];
    static float x[4096];
    rll_cfg c = p->rl;
    rll *r;
    rll_pkt pk;
    float *f = 0;
    char err[200], s[220];
    long n, k, pos, lead, tail, total = 0;
    int frames = 0, ok = 0, i;
    double rms, sigma, t_tx = 0.0, t_rx = 0.0, air, ld;
    db_tick c0, c1;
    c.fs = p->fs;
    if ((r = rll_new(&c, err, sizeof err)) == 0) { sprintf(s, "rll_new: %.150s", err); summary(DB_FAIL, -1.0, 0.0, s); return; }
    n = rll_tx_len(r, RL_LEN);
    f = n > 0 ? (float *)malloc(sizeof(float) * (size_t)n) : 0;
    if (!f) { summary(DB_FAIL, -1.0, 0.0, n > 0 ? "out of memory" : "rll_tx_len refused the payload"); rll_free(r); return; }
    sprintf(s, "config: fs %d Hz, FFT %d, cp %g, band %.0f-%.0f Hz, %d groups, fec %s, ecc %d, %d B frames = %.2f s, %.1f bit/s net, SNR %.0f dB",
            c.fs, c.n_fft, c.cp_ratio, c.f_lo, c.f_hi, c.groups, c.fec == OFDM_RL_FEC_CC ? "cc" : "rs", c.ecc, RL_LEN,
            (double)n / c.fs, rll_net_bps(r), RL_SNR);
    dout(s);
    lead = c.fs / 5; tail = c.fs / 2;
    while (frames < 20 && (frames < 2 || (double)total / c.fs < 10.0)) {
        for (i = 0; i < RL_LEN; i++) msg[i] = (unsigned char)(du() * 256.0);
        c0 = tnow();
        k = rll_tx_build(r, msg, RL_LEN, f, n);
        c1 = tnow(); t_tx += tsecs(c0, c1);
        if (k <= 0) { summary(DB_FAIL, -1.0, 0.0, "rll_tx_build failed"); goto out; }
        for (i = 0, rms = 0.0; i < k; i++) { f[i] *= 0.5f; rms += (double)f[i] * f[i]; }
        sigma = sqrt(rms / (double)k) / pow(10.0, RL_SNR / 20.0);
        frames++;
        for (pos = 0; pos < lead + k + tail; ) {        /* the stream as the sound card would hand it over */
            int m = 0;
            for (; m < 4096 && pos < lead + k + tail; m++, pos++)
                x[m] = (float)(sigma * dg() + (pos >= lead && pos < lead + k ? f[pos - lead] : 0.0f));
            c0 = tnow();
            rll_feed(r, x, m);
            while (rll_poll(r, &pk, 0, 0) == 1) if (pk.len == RL_LEN && !memcmp(pk.data, msg, RL_LEN)) ok++;
            c1 = tnow(); t_rx += tsecs(c0, c1);
            total += m;
        }
    }
    air = (double)total / c.fs;
    ld = (t_tx + t_rx) / air;
    sprintf(s, "loopback: %d frames, %.1f s of audio, %d decoded correctly", frames, air, ok); dout(s);
    sprintf(s, "  time: TX %.2f s (%.3fx real time), receive %.2f s (%.3fx real time)", t_tx, t_tx / air, t_rx, t_rx / air); dout(s);
    if (ok > frames) ok = frames;
    sprintf(s, "%d/%d frames %.1f bit/s%s", ok, frames, rll_net_bps(r), ok != frames ? ", frames lost" : ld > 1.0 ? ", too slow" : "");
    summary(ok == frames && ld <= 1.0 ? DB_PASS : DB_FAIL, ld, rll_net_bps(r), s);
out:
    free(f); rll_free(r);
}

/* ------------------------------------------------------------------ CSS deep: the live receiver's lower tiers */

/* CD_PKTS packets of CD_FRAMES chunks each, DATA from node 1 to node 2, at 10 dB SNR; in every frame the third
   symbol from its end, in the CRC, is replaced by a burst of noise at twice the signal's peak, so no frame passes
   its CRC on the first decision and tier 3 has to find the symbol.  Fed in 1024-sample blocks as a sound card would;
   the worst second is the wall time of the receive work on the costliest second of signal. */
#define CD_PKTS 2
#define CD_FRAMES 3

static unsigned char cd_want[CD_PKTS][CSL_MAX_PKT];
static int cd_len, cd_got[CD_PKTS], cd_wrong;

static void cd_on_pkt(void *u, const csl_packet *k)
{
    (void)u;
    if (k->seq >= 0 && k->seq < CD_PKTS && k->len == cd_len && !memcmp(k->data, cd_want[k->seq], (size_t)cd_len)) cd_got[k->seq] = 1;
    else cd_wrong++;
}
static void cd_on_log(void *u, const char *l) { (void)u; if (strstr(l, "tier") || strstr(l, "rescan")) dout(l); }

static void t_cssdeep(const db_params *p)
{
    csl_cfg c = p->css;
    csl_rx *r = 0;
    csl_stats st;
    unsigned char raw[CSL_MAX_PKT + 4], dirs[8192];
    static float blk[1024];
    float *tx = 0;
    char err[200], s[240];
    long n, k, first, total = 0, sec_end;
    int nd, i, f, sps, train, fsyms, ok = 0, nraw, chunk;
    double pk, rms, sigma, t_rx = 0.0, t_sec = 0.0, peak = 0.0, air, ld;
    db_tick c0, c1;
    c.fs = p->fs;
    chunk = c.chunk > 0 ? c.chunk : 8;
    cd_len = CD_FRAMES * chunk - 2; cd_wrong = 0;
    if (cd_len < 1) cd_len = 1;
    if ((r = csl_rx_new(&c, 2, cd_on_pkt, cd_on_log, 0, err, sizeof err)) == 0) { sprintf(s, "csl_rx_new: %.150s", err); summary(DB_FAIL, -1.0, 0.0, s); return; }
    sps = csl_sps_eff(&c);
    train = (int)floor(5.0 / (c.dur > 1e-6 ? c.dur : 1e-6) + 0.5); if (train < 8) train = 8; if (train > 20) train = 20;
    sprintf(s, "config: fs %d Hz, %.0f-%.0f Hz, %.3f s symbols, chunk %d B, CRC-%d, rs_t %d, conv %s, diff %d, %d packets of %d frames, SNR 10 dB, 1 symbol a frame wiped",
            c.fs, c.f_min, c.f_max, c.dur, chunk, c.crc * 8, c.rs_t, c.conv ? "k7r12" : "none", c.diff, CD_PKTS, CD_FRAMES);
    dout(s);
    sec_end = c.fs;
    for (i = 0; i < CD_PKTS; i++) {
        cd_got[i] = 0;
        for (k = 0; k < cd_len; k++) cd_want[i][k] = (unsigned char)(du() * 256.0);
        nraw = csl_pack(1, 2, 1, i, cd_want[i], cd_len, raw);
        n = csl_tx_len(&c, nraw);
        free(tx); tx = n > 0 ? (float *)malloc(sizeof(float) * (size_t)n) : 0;
        if (!tx || csl_tx_build(&c, raw, nraw, tx, n, &first, dirs, (int)sizeof dirs, &nd) != n) { summary(DB_FAIL, -1.0, 0.0, "csl_tx_build failed"); goto out; }
        for (k = 0, pk = 0.0, rms = 0.0; k < n; k++) { tx[k] *= 0.5f; rms += (double)tx[k] * tx[k]; if (fabs(tx[k]) > pk) pk = fabs(tx[k]); }
        sigma = sqrt(rms / (double)n) / pow(10.0, 10.0 / 20.0);
        fsyms = nd / CD_FRAMES;
        if (i == 0) { sprintf(s, "transmission: %ld samples = %.1f s, %d chirp slots, %d a frame, %d training", n, (double)n / c.fs, nd, fsyms, train); dout(s); }
        for (f = 0; f < CD_FRAMES && fsyms > train + 16; f++) {
            long a = first + (long)(f * fsyms + fsyms - 3) * sps;
            for (k = a; k < a + sps && k < n; k++) tx[k] = (float)(2.0 * pk * dg());
        }
        for (k = 0; k < n; k++) tx[k] += (float)(sigma * dg());
        for (k = 0; k < n; k += 1024) {
            int m = n - k < 1024 ? (int)(n - k) : 1024;
            memcpy(blk, tx + k, sizeof(float) * (size_t)m);
            c0 = tnow();
            csl_rx_feed(r, blk, m, 0);
            c1 = tnow(); t_rx += tsecs(c0, c1); t_sec += tsecs(c0, c1);
            total += m;
            if (total >= sec_end) { if (t_sec > peak) peak = t_sec; t_sec = 0.0; sec_end += c.fs; }
        }
    }
    c0 = tnow();
    csl_rx_drain(r);
    c1 = tnow(); t_rx += tsecs(c0, c1); t_sec += tsecs(c0, c1);
    if (t_sec > peak) peak = t_sec;
    air = (double)total / c.fs;
    ld = t_rx / air;
    csl_rx_stats(r, &st);
    for (i = 0; i < CD_PKTS; i++) ok += cd_got[i];
    sprintf(s, "receiver: %ld frames, %ld CRC failures, %ld rescued by tier 3, %ld tier 4 passes, %ld relocks, %d/%d packets, %d wrong",
            st.frames, st.frame_errors, st.rescued, st.tier4, st.relocks, ok, CD_PKTS, cd_wrong);
    dout(s);
    sprintf(s, "  time: receive %.2f s for %.1f s of audio (%.3fx real time), worst second %.3f s", t_rx, air, ld, peak); dout(s);
    sprintf(s, "%d/%d pkts %ld rescans %ld tier4 peak %.0f%%", ok, CD_PKTS, st.rescued, st.tier4, 100.0 * peak);
    dpeak = peak;
    summary(ok == CD_PKTS && !cd_wrong && ld <= 1.0 ? DB_PASS : DB_FAIL, ld, (double)st.rescued, s);
out:
    free(tx); csl_rx_free(r);
}

void db_run(int t, const db_params *p, void (*out)(const char *))
{
    int rc;
    dout = out; dtest = t;
    drng = 192837465UL;
    switch (t) {
    case DB_FPU: t_fpu(); break;
    case DB_OFDM: w_reset(); rc = rk_bench(p->fs, p->lo, p->hi, 25.0, 10.0, p->nfft, p->pilot, w_ofdm); w_finish(rc); break;
    case DB_LINK: w_reset(); rc = rk_link_bench(p->fs, p->lo, p->hi, 25.0, 10.0, p->nfft > 0 ? p->nfft : 1024, 2,
                                                p->chunk > 0 ? p->chunk : 32, 200, w_link); w_finish(rc); break;
    case DB_CSS: w_reset(); rc = rk_css_bench(0.3, 0, 10.0, 0, w_css); w_finish(rc); break;
    case DB_IQ: { iq_set q; iq_station(p, &q); t_iq(&q); } break;
    case DB_IQMAX: { iq_set q; iq_max(&q); t_iq(&q); } break;
    case DB_RL: t_rl(p); break;
    case DB_CSSDEEP: t_cssdeep(p); break;
    case DB_RS: t_rs(); break;
    case DB_VOC: t_voc(p); break;
    case DB_BOND: t_bond(p, 0); break;
    case DB_BONDBI: t_bond(p, 1); break;
    default: summary(DB_SKIP, -1.0, 0.0, "no such test"); break;
    }
}

/* ------------------------------------------------------------------ the child and its pipe */

static db_row rows[DB_NTEST];
static char blog[DB_NLOG][160];
static int nlog, log0;
static pid_t kid;
static int pfd = -1, run_t = -1;
static char pbuf[4096];
static int plen;
static time_t t_start;
static int wfd = -1;
static db_params lastp;
static int have_last;

static void kid_out(const char *l)
{
    char s[400];
    int n;
    if (l[0] == '#') n = sprintf(s, "%.300s\n", l);
    else n = sprintf(s, "%d %.300s\n", dtest, l);
    if (write(wfd, s, (size_t)n) < 0) _exit(3);
}

static void add_log(const char *l)
{
    int i;
    if (nlog == DB_NLOG) { i = log0; log0 = (log0 + 1) % DB_NLOG; }
    else i = (log0 + nlog++) % DB_NLOG;
    sprintf(blog[i], "%.158s", l);
}

int db_nlog(void) { return nlog; }
void db_note(const char *l) { add_log(l); }
const char *db_log(int i) { return i >= 0 && i < nlog ? blog[(log0 + i) % DB_NLOG] : ""; }
const db_row *db_rows(void) { return rows; }
int db_busy(void) { return kid > 0; }
double db_started(void) { return (double)t_start; }
const db_params *db_last(void) { return have_last ? &lastp : 0; }

int db_start(const db_params *p, unsigned mask, char *err, int errlen)
{
    int fd[2], t;
    char s[200];
    if (kid > 0) { sprintf(s, "a benchmark is already running"); goto bad; }
    if (pipe(fd) != 0) { sprintf(s, "pipe: %.100s", strerror(errno)); goto bad; }
    for (t = 0; t < DB_NTEST; t++) {
        memset(&rows[t], 0, sizeof rows[t]);
        rows[t].load = -1.0;
        rows[t].state = (mask >> t) & 1u ? DB_WAIT : DB_IDLE;
    }
    nlog = log0 = 0; plen = 0; run_t = -1;
    lastp = *p; have_last = 1;
    kid = fork();
    if (kid < 0) { kid = 0; close(fd[0]); close(fd[1]); sprintf(s, "fork: %.100s", strerror(errno)); goto bad; }
    if (kid == 0) {
        close(fd[0]);
        wfd = fd[1];
        signal(SIGPIPE, SIG_DFL);
        for (t = 0; t < DB_NTEST; t++) {
            db_tick c0;
            if (!((mask >> t) & 1u)) continue;
            c0 = tnow();
            sprintf(s, "#R %d", t); dtest = t; kid_out(s);
            strcpy(s, "settings: "); db_cfg(t, p, s + 10); kid_out(s);
            db_run(t, p, kid_out);
            sprintf(s, "#T %d %.3f", t, tsecs(c0, tnow())); kid_out(s);
        }
        _exit(0);
    }
    close(fd[1]);
    pfd = fd[0];
    fcntl(pfd, F_SETFL, fcntl(pfd, F_GETFL) | O_NONBLOCK);
    t_start = time(0);
    return 0;
bad:
    if (err && errlen > 0) { strncpy(err, s, (size_t)errlen - 1); err[errlen - 1] = 0; }
    return -1;
}

static void line_in(char *l)
{
    int t, st;
    double a, b;
    char *q;
    if (l[0] == '#') {
        if (l[1] == 'P' && sscanf(l + 2, "%d %lf", &t, &a) == 2 && t >= 0 && t < DB_NTEST) rows[t].peak = a;
        else if (l[1] == 'R' && sscanf(l + 2, "%d", &t) == 1 && t >= 0 && t < DB_NTEST) { rows[t].state = DB_RUN; run_t = t; }
        else if (l[1] == 'T' && sscanf(l + 2, "%d %lf", &t, &a) == 2 && t >= 0 && t < DB_NTEST) {
            rows[t].secs = a;
            if (rows[t].state == DB_RUN) { rows[t].state = DB_FAIL; strcpy(rows[t].detail, "no result line"); }
        } else if (l[1] == 'S' && sscanf(l + 2, "%d %d %lf %lf", &t, &st, &a, &b) == 4 && t >= 0 && t < DB_NTEST) {
            rows[t].state = st; rows[t].load = a; rows[t].val = b;
            q = l + 3;
            for (st = 0; st < 4 && q; st++) { q = strchr(q, ' '); if (q) q++; }
            sprintf(rows[t].detail, "%.118s", q ? q : "");
        }
        return;
    }
    if (sscanf(l, "%d", &t) == 1 && t >= 0 && t < DB_NTEST && (q = strchr(l, ' ')) != 0) {
        char s[170];
        sprintf(s, "%-8s %.150s", NAMES[t], q + 1);
        add_log(s);
    }
}

static int reap(int hard)
{
    int st = 0, t;
    char s[80];
    if (kid <= 0) return 0;
    if (hard) kill(kid, SIGKILL);
    waitpid(kid, &st, 0);                    /* the pipe is closed: the child has ended or is ending */
    kid = 0;
    if (pfd >= 0) { close(pfd); pfd = -1; }
    for (t = 0; t < DB_NTEST; t++) {
        if (rows[t].state == DB_RUN) {
            rows[t].state = hard ? DB_STOP : DB_FAIL;
            if (hard) strcpy(rows[t].detail, "stopped");
            else if (WIFSIGNALED(st)) sprintf(rows[t].detail, "the benchmark died on signal %d", WTERMSIG(st));
            else sprintf(rows[t].detail, "the benchmark ended, status %d", WIFEXITED(st) ? WEXITSTATUS(st) : -1);
        } else if (rows[t].state == DB_WAIT) rows[t].state = hard ? DB_STOP : DB_SKIP;
    }
    if (!hard && WIFSIGNALED(st)) { sprintf(s, "the benchmark process died on signal %d", WTERMSIG(st)); add_log(s); }
    return 1;
}

void db_stop(void) { if (kid > 0) { reap(1); add_log("stopped"); } }

int db_poll(void)
{
    long n;
    char *nl;
    if (kid <= 0 || pfd < 0) return 0;
    for (;;) {
        n = read(pfd, pbuf + plen, sizeof pbuf - 1 - (size_t)plen);
        if (n > 0) {
            plen += (int)n; pbuf[plen] = 0;
            while ((nl = strchr(pbuf, '\n')) != 0) {
                *nl = 0; line_in(pbuf);
                plen -= (int)(nl + 1 - pbuf);
                memmove(pbuf, nl + 1, (size_t)plen + 1);
            }
            if (plen >= (int)sizeof pbuf - 1) { pbuf[plen] = 0; line_in(pbuf); plen = 0; }
            continue;
        }
        if (n == 0) return reap(0);
        if (errno == EINTR) continue;
        return 0;                            /* EAGAIN: nothing more now */
    }
}
