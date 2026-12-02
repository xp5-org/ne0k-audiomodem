/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdrtool.c -- bench checks for the sdr.h device layer, against a real radio.
 *
 *   sdrtool info ADDR
 *   sdrtool loop ADDR [f=100M] [rate=2.4M] [tone=100k] [atten=50,40,30,20] [gain=60] [rxport=A_BALANCED]
 *                     [txport=A] [chain=0] [out=DIR]
 *   sdrtool fm   ADDR f=100M [dev=10k] [tone=1k] [atten=10] [secs=60] [rate=2.4M] [gain=60] [rxport=..] [txport=..]
 *                     [loopback=1]
 *
 * loop: a complex tone at f + tone goes out as a cyclic TX buffer.  First through the device's digital loopback,
 * which checks the sample path and clocks with no RF; then over the air, TX port to RX port, at each attenuation
 * in the list, from the most attenuated up; then once more with the TX LO powered down, which must take the tone
 * away.  Each capture reports the tone frequency, its level in dBFS, the noise floor, SNR over the whole capture
 * band, the image at -tone and the carrier leak at the centre, and the lobe at the expected tone bin with its
 * height over the floor, which the RF checks use.  RX gain drops 10 dB at a time while a capture
 * clips.  The last line is RESULT PASS or RESULT FAIL with the reasons.
 *
 * fm: narrowband FM of a sine tone, or a bare carrier at tone=0, as a cyclic buffer for secs seconds, then the TX
 * LO is powered down.  Every 5 s the RX side demodulates what it hears and reports deviation and tone, so a
 * coupled RX port checks the transmission while it runs.  loopback=1 is a dry run: the same samples through the
 * digital loopback with the TX LO left powered down, so nothing is radiated.  SIGINT or SIGTERM ends it early, TX off.
 *
 *   sdrtool desense ADDR f=100M [txch=0] [tone=100k] [atten=40] [gain=40] [rate=2.4M]
 *
 * desense, PARITY_AUDIT.md 10.3: every RX chain streams while TX chain txch sends a complex tone.  Each RX chain's
 * floor, the median FFT bin, and the tone's level are read with the TX LO powered down, then up; the desense is the
 * floor's rise.  The last lines suggest ports.iso_AB for each pair: independent when the floor stays within 1 dB and
 * the tone under -60 dBFS, mute when only the tone comes through, turns when the floor rises.  It transmits: at the
 * approved level only. */
#define _XOPEN_SOURCE 600
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <signal.h>
#include <time.h>
#include "sdr.h"
#include "fftc.h"

#define PI 3.14159265358979323846
#define NFFT 65536L
#define FLUSH 3

static volatile sig_atomic_t g_stop;
static double g_tone;             /* the expected tone offset, for measure() */
static void on_sig(int s) { (void)s; g_stop = 1; }

typedef struct {
    double f_hz, level_db, floor_db, snr_db, image_dbc, dc_dbc;
    double tone_db, tone_over_floor;      /* the lobe at the expected tone bin, whatever line is strongest */
    int    maxabs;
} spec;

typedef struct {
    const char *addr;
    double f, rate, tone, gain, dev, secs;
    double atten[16];
    int    n_atten, chain;
    char   rxport[24], txport[24], out[256];
} opts;

static const char *kv(int argc, char **argv, const char *key)
{
    int i;
    size_t l = strlen(key);
    for (i = 3; i < argc; i++)
        if (!strncmp(argv[i], key, l) && argv[i][l] == '=')
            return argv[i] + l + 1;
    return 0;
}

static double num(int argc, char **argv, const char *key, double def)
{
    const char *s = kv(argc, argv, key);
    int ok;
    double v;
    if (!s) return def;
    v = sdr_parse_num(s, &ok);
    if (!ok) {
        fprintf(stderr, "sdrtool: bad %s=%s\n", key, s);
        exit(2);
    }
    return v;
}

static void parse(int argc, char **argv, opts *o, const char *def_atten, double def_tone)
{
    const char *s;
    int i;
    for (i = 3; i < argc; i++)
        if (!strchr(argv[i], '=')) {
            fprintf(stderr, "sdrtool: option %s, want key=value\n", argv[i]);
            exit(2);
        }
    memset(o, 0, sizeof *o);
    o->addr = argv[2];
    o->f = num(argc, argv, "f", 100e6);
    o->rate = num(argc, argv, "rate", 2.4e6);
    o->tone = num(argc, argv, "tone", def_tone);
    o->gain = num(argc, argv, "gain", 60);
    o->dev = num(argc, argv, "dev", 10e3);
    o->secs = num(argc, argv, "secs", 60);
    o->chain = (int)num(argc, argv, "chain", 0);
    s = kv(argc, argv, "rxport");
    strcpy(o->rxport, "A_BALANCED");
    if (s) snprintf(o->rxport, sizeof o->rxport, "%s", s);
    s = kv(argc, argv, "txport");
    strcpy(o->txport, "A");
    if (s) snprintf(o->txport, sizeof o->txport, "%s", s);
    s = kv(argc, argv, "out");
    if (s) snprintf(o->out, sizeof o->out, "%s", s);
    s = kv(argc, argv, "atten");
    if (!s) s = def_atten;
    {
        char buf[200], *t;
        snprintf(buf, sizeof buf, "%s", s);
        for (t = strtok(buf, ","); t && o->n_atten < 16; t = strtok(0, ",")) {
            int ok;
            o->atten[o->n_atten++] = sdr_parse_num(t, &ok);
            if (!ok) {
                fprintf(stderr, "sdrtool: bad atten %s\n", t);
                exit(2);
            }
        }
    }
}

static void msleep(long ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&ts, 0);
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static long wrap(long k) { return ((k % NFFT) + NFFT) % NFFT; }

static double lobe(const double *p, long k, int w)
{
    double s = 0;
    int j;
    for (j = -w; j <= w; j++) s += p[wrap(k + j)];
    return s;
}

/* Hann-windowed spectrum of one capture; levels are dBFS of a complex tone */
static void analyse(const short *iq, double rx_fs, double rate, double tone, spec *r)
{
    static double re[NFFT], im[NFFT], p[NFFT], srt[NFFT];
    double w2 = 0, norm, med, best = -1, sig, img, dc, a, b, c, frac;
    long k, kp = 0;
    int m = 0;
    for (k = 0; k < NFFT; k++) {
        double w = 0.5 - 0.5 * cos(2 * PI * (double)k / (double)NFFT);
        int ai = iq[2 * k] < 0 ? -iq[2 * k] : iq[2 * k], aq = iq[2 * k + 1] < 0 ? -iq[2 * k + 1] : iq[2 * k + 1];
        if (ai > m) m = ai;
        if (aq > m) m = aq;
        re[k] = w * iq[2 * k] / rx_fs;
        im[k] = w * iq[2 * k + 1] / rx_fs;
        w2 += w * w;
    }
    fftc_pow2(re, im, NFFT, 0);
    norm = (double)NFFT * w2;
    for (k = 0; k < NFFT; k++) {
        p[k] = (re[k] * re[k] + im[k] * im[k]) / norm;
        srt[k] = p[k];
    }
    qsort(srt, NFFT, sizeof srt[0], cmp_d);
    med = srt[NFFT / 2];
    for (k = 0; k < NFFT; k++) {
        long sk = k < NFFT / 2 ? k : k - NFFT;
        if (sk >= -4 && sk <= 4) continue;            /* the carrier leak is reported apart */
        if (p[k] > best) { best = p[k]; kp = k; }
    }
    a = 10 * log10(p[wrap(kp - 1)] + 1e-30);
    b = 10 * log10(p[kp] + 1e-30);
    c = 10 * log10(p[wrap(kp + 1)] + 1e-30);
    frac = (a - 2 * b + c) != 0 ? 0.5 * (a - c) / (a - 2 * b + c) : 0;
    r->f_hz = ((kp < NFFT / 2 ? kp : kp - NFFT) + frac) * rate / NFFT;
    sig = lobe(p, kp, 3);
    img = lobe(p, wrap(-kp), 3);
    dc = lobe(p, 0, 3);
    r->level_db = 10 * log10(sig + 1e-30);
    r->floor_db = 10 * log10(med + 1e-30);
    r->snr_db = 10 * log10(sig / (med / log(2.0) * NFFT) + 1e-30);
    r->image_dbc = 10 * log10(img / sig + 1e-30);
    r->dc_dbc = 10 * log10(dc / sig + 1e-30);
    {
        long ke = wrap((long)floor(tone / rate * NFFT + 0.5));
        double t = lobe(p, ke, 4);
        r->tone_db = 10 * log10(t + 1e-30);
        r->tone_over_floor = 10 * log10(t / (med / log(2.0) * 9) + 1e-30);
    }
    r->maxabs = m;
}

static int capture(sdr_dev *d, short *iq)
{
    int i;
    for (i = 0; i < FLUSH + 1; i++) {
        long n = sdr_rx_read(d, iq, NFFT);
        if (n < 0) return -1;
        if (n != NFFT) {
            fprintf(stderr, "sdrtool: short RX buffer %ld\n", n);
            return -1;
        }
    }
    return 0;
}

static void save(const opts *o, const char *name, const short *iq)
{
    char path[400];
    FILE *f;
    if (!o->out[0]) return;
    snprintf(path, sizeof path, "%s/%s.sc16", o->out, name);
    f = fopen(path, "wb");
    if (!f) return;
    fwrite(iq, 4, (size_t)NFFT, f);
    fclose(f);
}

static void report(const char *tag, const spec *s, double gain)
{
    printf("%-14s strongest f=%+.1f Hz %.1f dBFS | tone %.1f dBFS, %.1f dB over floor | gain=%.0f dB  "
           "floor=%.1f dBFS/bin  snr=%.1f dB  image=%.1f dBc  leak=%.1f dBc  peak=%d\n", tag, s->f_hz, s->level_db,
           s->tone_db, s->tone_over_floor, gain, s->floor_db, s->snr_db, s->image_dbc, s->dc_dbc, s->maxabs);
    fflush(stdout);
}

/* capture, lowering RX gain while the ADC clips */
static int measure(sdr_dev *d, sdr_cfg *cfg, sdr_caps *caps, short *iq, spec *s)
{
    for (;;) {
        if (capture(d, iq) < 0) return -1;
        analyse(iq, caps->rx_fs, cfg->rate, cfg->tx_f - cfg->rx_f + g_tone, s);
        if (s->maxabs < 2000 || cfg->rx_gain_db <= 0) return 0;
        cfg->rx_gain_db -= 10;
        if (cfg->rx_gain_db < 0) cfg->rx_gain_db = 0;
        printf("  clipping at peak %d: RX gain down to %.0f dB\n", s->maxabs, cfg->rx_gain_db);
        if (sdr_config(d, cfg) < 0 || sdr_tx_power(d, 1) < 0) return -1;
    }
}

static long gcd_l(long a, long b)
{
    while (b) {
        long t = a % b;
        a = b;
        b = t;
    }
    return a;
}

/* a buffer length holding whole periods of a tone, at least min samples */
static long whole_periods(double rate, double tone, long min)
{
    long r = (long)(rate + 0.5), t = (long)(fabs(tone) + 0.5), per;
    if (t == 0) return min;
    per = r / gcd_l(r, t);
    return (min + per - 1) / per * per;
}

static sdr_dev *open_dev(const opts *o, sdr_caps *caps, sdr_cfg *cfg, double atten)
{
    char err[300];
    sdr_dev *d = sdr_open(o->addr, err, sizeof err);
    if (!d) {
        printf("RESULT FAIL open: %s\n", err);
        return 0;
    }
    sdr_caps_get(d, caps);
    printf("device  %s  serial %s  fw %s  rx chains %d  tx chains %d\n", caps->model, caps->serial, caps->fw,
           caps->n_rx, caps->n_tx);
    memset(cfg, 0, sizeof *cfg);
    cfg->rate = o->rate;
    cfg->bw = o->rate;
    cfg->rx_f = cfg->tx_f = o->f;
    cfg->tx_atten_db = atten;
    cfg->rx_gain_db = o->gain;
    cfg->rx_chain = cfg->tx_chain = o->chain;
    snprintf(cfg->rx_port, sizeof cfg->rx_port, "%s", o->rxport);
    snprintf(cfg->tx_port, sizeof cfg->tx_port, "%s", o->txport);
    if (sdr_config(d, cfg) < 0) {
        printf("RESULT FAIL config: %s\n", sdr_error(d));
        sdr_close(d);
        return 0;
    }
    printf("config  f=%.6f MHz  rate=%.3f MS/s  rx chain %d port %s  tx chain %d port %s\n", o->f / 1e6,
           o->rate / 1e6, o->chain, o->rxport, o->chain, o->txport);
    return d;
}

static int cmd_info(int argc, char **argv)
{
    opts o;
    sdr_caps caps;
    char err[300];
    sdr_dev *d;
    parse(argc, argv, &o, "60", 0);
    d = sdr_open(o.addr, err, sizeof err);
    if (!d) {
        printf("RESULT FAIL open: %s\n", err);
        return 1;
    }
    sdr_caps_get(d, &caps);
    printf("device  %s\nserial  %s\nfw      %s\nrx chains %d  tx chains %d\nLO %.0f-%.0f MHz  rate %.3f-%.2f MS/s\n",
           caps.model, caps.serial, caps.fw, caps.n_rx, caps.n_tx, caps.f_min / 1e6, caps.f_max / 1e6,
           caps.rate_min / 1e6, caps.rate_max / 1e6);
    sdr_close(d);
    printf("RESULT PASS\n");
    return 0;
}

static int cmd_loop(int argc, char **argv)
{
    opts o;
    sdr_caps caps;
    sdr_cfg cfg;
    sdr_dev *d;
    short *tx, *rx;
    long ntx, k;
    spec s, on_last;
    char why[1000] = "", tag[32];
    int i, fail = 0, have_prev = 0;
    double prev_rel = 0, prev_att = 0, amp;
    parse(argc, argv, &o, "50,40,30,20", 100e3);
    g_tone = o.tone;
    d = open_dev(&o, &caps, &cfg, o.atten[0]);
    if (!d) return 1;
    ntx = whole_periods(o.rate, o.tone, 16384);
    tx = (short *)malloc((size_t)ntx * 4);
    rx = (short *)malloc((size_t)NFFT * 4);
    if (!tx || !rx) {
        printf("RESULT FAIL out of memory\n");
        return 1;
    }
    amp = 0.5 * caps.tx_fs;
    for (k = 0; k < ntx; k++) {
        double ph = 2 * PI * o.tone * (double)k / o.rate;
        tx[2 * k] = (short)floor(amp * cos(ph) + 0.5);
        tx[2 * k + 1] = (short)floor(amp * sin(ph) + 0.5);
    }
    printf("tone    %+.0f Hz at 0.5 full scale, cyclic buffer %ld samples\n", o.tone, ntx);
    if (sdr_tx_start(d, ntx, 1) < 0 || sdr_tx_write(d, tx, ntx) != ntx || sdr_rx_start(d, NFFT) < 0) {
        printf("RESULT FAIL stream: %s\n", sdr_error(d));
        sdr_close(d);
        return 1;
    }

    /* 1. digital loopback: no RF, the TX samples come straight back */
    if (caps.has_loopback) {
        if (sdr_loopback(d, 1) < 0 || capture(d, rx) < 0) {
            printf("RESULT FAIL digital loopback: %s\n", sdr_error(d));
            sdr_close(d);
            return 1;
        }
        analyse(rx, caps.rx_fs, o.rate, o.tone, &s);
        save(&o, "digital", rx);
        report("digital", &s, cfg.rx_gain_db);
        if (fabs(s.f_hz - o.tone) > 50) {
            fail = 1;
            sprintf(why + strlen(why), " digital tone at %.1f Hz, want %.0f;", s.f_hz, o.tone);
        }
        if (s.snr_db < 40) {
            fail = 1;
            sprintf(why + strlen(why), " digital snr %.1f dB < 40;", s.snr_db);
        }
        sdr_loopback(d, 0);
    }

    /* 2. over the air, TX port to RX port */
    if (sdr_tx_power(d, 1) < 0) {
        printf("RESULT FAIL TX LO on: %s\n", sdr_error(d));
        sdr_close(d);
        return 1;
    }
    memset(&on_last, 0, sizeof on_last);
    for (i = 0; i < o.n_atten && !g_stop; i++) {
        double rel;
        cfg.tx_atten_db = o.atten[i];
        if (sdr_tx_atten(d, o.atten[i]) < 0 || measure(d, &cfg, &caps, rx, &s) < 0) {
            printf("RESULT FAIL rf: %s\n", sdr_error(d));
            sdr_close(d);
            return 1;
        }
        sprintf(tag, "rf atten %.0f", o.atten[i]);
        report(tag, &s, cfg.rx_gain_db);
        sprintf(tag, "rf_atten%.0f", o.atten[i]);
        save(&o, tag, rx);
        rel = s.tone_db - cfg.rx_gain_db;            /* level at the RX port, up to a constant */
        if (s.tone_over_floor >= 20 && fabs(s.f_hz - o.tone) > 500) {
            fail = 1;
            sprintf(why + strlen(why), " rf tone at %.1f Hz, want %.0f;", s.f_hz, o.tone);
        }
        if (have_prev && s.tone_over_floor >= 20) {
            double want = prev_att - o.atten[i], got = rel - prev_rel;
            printf("  step %.0f -> %.0f dB attenuation: level %+.1f dB, want %+.1f\n", prev_att, o.atten[i],
                   got, want);
            if (fabs(got - want) > 3) {
                fail = 1;
                sprintf(why + strlen(why), " level step %.1f dB for %.0f dB;", got, want);
            }
        }
        if (s.tone_over_floor >= 20) {
            have_prev = 1;
            prev_rel = rel;
            prev_att = o.atten[i];
        }
        on_last = s;
    }
    if (on_last.tone_over_floor < 20) {
        fail = 1;
        sprintf(why + strlen(why), " rf tone only %.1f dB over the floor at the least attenuation;",
                on_last.tone_over_floor);
    }

    /* 3. TX LO powered down: the tone must go */
    if (sdr_tx_power(d, 0) < 0 || capture(d, rx) < 0) {
        printf("RESULT FAIL TX LO off: %s\n", sdr_error(d));
        sdr_close(d);
        return 1;
    }
    analyse(rx, caps.rx_fs, o.rate, o.tone, &s);
    save(&o, "rf_lo_off", rx);
    report("rf TX LO off", &s, cfg.rx_gain_db);
    {
        double drop = on_last.tone_db - s.tone_db;
        printf("  TX LO off: tone %.1f dB below keyed, %.1f dB over the floor\n", drop, s.tone_over_floor);
        if (drop < 20 && s.tone_over_floor > 10) {
            fail = 1;
            sprintf(why + strlen(why), " TX LO off only %.1f dB down;", drop);
        }
    }

    sdr_tx_stop(d);
    sdr_rx_stop(d);
    sdr_close(d);
    free(tx);
    free(rx);
    if (fail) printf("RESULT FAIL%s\n", why);
    else printf("RESULT PASS\n");
    return fail;
}

/* instantaneous frequency of one capture after a channel filter of +-half Hz, so stations elsewhere in the capture
 * band add nothing.  Tone by zero crossings; deviation as the amplitude of a least-squares sine at the set tone,
 * and ripple as the rms of what that sine leaves, which I/Q image and noise put there.  The filter is a brick
 * wall on the whole capture, so EDGE samples at each end are left out. */
#define EDGE 2048L
static void fm_check(const short *iq, double rate, double half, double set_tone, double *dev, double *tone,
                     double *off, double *ripple)
{
    static double re[NFFT], im[NFFT], f[NFFT], a[NFFT];
    double mean = 0;
    long k, n, cross = 0, first = -1, last = -1, kb = (long)(half / rate * NFFT);
    for (k = 0; k < NFFT; k++) {
        re[k] = iq[2 * k];
        im[k] = iq[2 * k + 1];
    }
    fftc_pow2(re, im, NFFT, 0);
    for (k = kb + 1; k < NFFT - kb; k++) re[k] = im[k] = 0;
    fftc_pow2(re, im, NFFT, 1);
    n = NFFT - 2 * EDGE - 1;
    for (k = 0; k < n; k++) {
        long j = k + EDGE;
        f[k] = atan2(im[j + 1] * re[j] - re[j + 1] * im[j], re[j + 1] * re[j] + im[j + 1] * im[j]) * rate / (2 * PI);
        mean += f[k];
    }
    mean /= n;
    for (k = 0; k < n; k++) {
        f[k] -= mean;
        a[k] = fabs(f[k]);
    }
    qsort(a, n, sizeof a[0], cmp_d);
    *dev = a[(long)(0.99 * n)];
    *off = mean;
    if (set_tone > 0) {
        double scc = 0, sss = 0, scs = 0, sfc = 0, sfs = 0, det, ca, sa, r2 = 0;
        for (k = 0; k < n; k++) {
            double c = cos(2 * PI * set_tone * (double)k / rate), s = sin(2 * PI * set_tone * (double)k / rate);
            scc += c * c;
            sss += s * s;
            scs += c * s;
            sfc += f[k] * c;
            sfs += f[k] * s;
        }
        det = scc * sss - scs * scs;
        ca = (sfc * sss - sfs * scs) / det;
        sa = (sfs * scc - sfc * scs) / det;
        *dev = sqrt(ca * ca + sa * sa);
        for (k = 0; k < n; k++) {
            double e = f[k] - ca * cos(2 * PI * set_tone * (double)k / rate) - sa * sin(2 * PI * set_tone * (double)k / rate);
            r2 += e * e;
        }
        *ripple = sqrt(r2 / n);
    } else {
        *ripple = sqrt(a[n / 2] * a[n / 2]);
    }
    /* crossings of a smoothed copy, 20 us moving average */
    {
        long w = (long)(rate * 20e-6), j;
        double acc = 0;
        int sgn = 0;
        if (w < 1) w = 1;
        for (j = 0; j < n; j++) {
            acc += f[j];
            if (j >= w) acc -= f[j - w];
            if (j >= w) {
                int s2 = acc > 0 ? 1 : -1;
                if (sgn && s2 != sgn) {
                    cross++;
                    if (first < 0) first = j;
                    last = j;
                }
                sgn = s2;
            }
        }
    }
    *tone = cross > 2 ? (cross - 1) / 2.0 * rate / (double)(last - first) : 0;
}

static int cmd_fm(int argc, char **argv)
{
    opts o;
    sdr_caps caps;
    sdr_cfg cfg;
    sdr_dev *d;
    short *tx, *rx;
    long ntx, k;
    double beta, amp, t0, next;
    int checks = 0, bad = 0, dry;
    parse(argc, argv, &o, "10", 1e3);
    dry = num(argc, argv, "loopback", 0) != 0;
    if (!kv(argc, argv, "f")) {
        fprintf(stderr, "sdrtool fm: f= is required\n");
        return 2;
    }
    d = open_dev(&o, &caps, &cfg, o.atten[0]);
    if (!d) return 1;
    ntx = whole_periods(o.rate, o.tone, 65536);
    tx = (short *)malloc((size_t)ntx * 4);
    rx = (short *)malloc((size_t)NFFT * 4);
    if (!tx || !rx) {
        printf("RESULT FAIL out of memory\n");
        return 1;
    }
    amp = 0.7 * caps.tx_fs;
    beta = o.tone > 0 ? o.dev / o.tone : 0;
    for (k = 0; k < ntx; k++) {
        /* phase = 2 pi dev integral of sin(2 pi tone t) = beta (1 - cos(2 pi tone t)): periodic in the tone */
        double ph = beta * (1 - cos(2 * PI * o.tone * (double)k / o.rate));
        tx[2 * k] = (short)floor(amp * cos(ph) + 0.5);
        tx[2 * k + 1] = (short)floor(amp * sin(ph) + 0.5);
    }
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    if (sdr_tx_start(d, ntx, 1) < 0 || sdr_tx_write(d, tx, ntx) != ntx || sdr_rx_start(d, NFFT) < 0) {
        printf("RESULT FAIL stream: %s\n", sdr_error(d));
        sdr_close(d);
        return 1;
    }
    if (dry) {
        if (sdr_loopback(d, 1) < 0) {
            printf("RESULT FAIL digital loopback: %s\n", sdr_error(d));
            sdr_close(d);
            return 1;
        }
    } else if (sdr_tx_power(d, 1) < 0) {
        printf("RESULT FAIL TX LO on: %s\n", sdr_error(d));
        sdr_close(d);
        return 1;
    }
    t0 = (double)time(0);
    printf("%s  f=%.6f MHz  NBFM dev=%.1f kHz  tone=%.0f Hz  atten=%.1f dB  for %.0f s\n",
           dry ? "DRY RUN, digital loopback, TX LO off" : "TX ON", o.f / 1e6, o.dev / 1e3, o.tone, o.atten[0],
           o.secs);
    fflush(stdout);
    next = t0 + 1;
    while (!g_stop && (double)time(0) - t0 < o.secs) {
        if ((double)time(0) >= next) {
            spec s;
            double dev, tone, off, ripple;
            if (measure(d, &cfg, &caps, rx, &s) < 0) {
                printf("RX check failed: %s\n", sdr_error(d));
                break;
            }
            fm_check(rx, o.rate, o.dev + 2 * o.tone + 2e3, o.tone, &dev, &tone, &off, &ripple);
            if (checks == 0) save(&o, dry ? "fm_dry" : "fm_tx", rx);
            printf("t=%3.0f s  rx level=%.1f dBFS gain=%.0f  carrier offset=%+.0f Hz  deviation=%.2f kHz  "
                   "tone=%.0f Hz  ripple=%.2f kHz rms\n", (double)time(0) - t0, s.level_db, cfg.rx_gain_db, off,
                   dev / 1e3, tone, ripple / 1e3);
            fflush(stdout);
            checks++;
            if (o.tone > 0 && (fabs(dev - o.dev) > 0.15 * o.dev || fabs(tone - o.tone) > 0.05 * o.tone)) bad++;
            next += 5;
        }
        msleep(200);
    }
    sdr_tx_power(d, 0);
    if (dry) sdr_loopback(d, 0);
    sdr_tx_stop(d);
    sdr_rx_stop(d);
    sdr_close(d);
    printf("%s after", dry ? "DRY RUN done" : "TX OFF  ");
    printf(" %.0f s%s\n", (double)time(0) - t0, g_stop ? ", stopped by signal" : "");
    free(tx);
    free(rx);
    if (checks && bad * 2 > checks) {
        printf("RESULT FAIL %d of %d RX checks off the set deviation or tone\n", bad, checks);
        return 1;
    }
    printf("RESULT PASS %d RX checks\n", checks);
    return 0;
}


static int cmp_dbl(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* chain c of an interleaved capture of nch chains: floor = the median bin, tone = the bin at +tone, dBFS */
static void chain_levels(const short *iq, long n, int nch, int c, double fs, double rate, double tone, double *floor_db,
                         double *tone_db)
{
    static double re[4096], im[4096], pw[4096];
    long k, N = 4096, tb;
    for (k = 0; k < N && k < n; k++) {
        double w = 0.5 - 0.5 * cos(2.0 * PI * k / (N - 1));
        re[k] = iq[2 * (k * nch + c)] / fs * w; im[k] = iq[2 * (k * nch + c) + 1] / fs * w;
    }
    fftc_pow2(re, im, N, 0);
    for (k = 0; k < N; k++) pw[k] = (re[k] * re[k] + im[k] * im[k]) / (N * N / 4.0);
    tb = (long)floor(tone / rate * N + 0.5); if (tb < 0) tb += N;
    *tone_db = 10.0 * log10(pw[tb % N] > 1e-20 ? pw[tb % N] : 1e-20);
    qsort(pw, (size_t)N, sizeof(double), cmp_dbl);
    *floor_db = 10.0 * log10(pw[N / 2] > 1e-20 ? pw[N / 2] : 1e-20);
}

static int cmd_desense(int argc, char **argv)
{
    opts o;
    sdr_caps caps;
    sdr_cfg cfg;
    sdr_dev *d;
    char err[300];
    short *tx, *rx;
    long ntx, k, B = 8192;
    int txch, nrx, c, pass;
    double fl[2][8], tn[2][8], amp;
    parse(argc, argv, &o, "40", 100e3);
    if (!kv(argc, argv, "f")) { fprintf(stderr, "sdrtool desense: f= is required\n"); return 2; }
    txch = (int)num(argc, argv, "txch", 0);
    d = sdr_open(o.addr, err, sizeof err);
    if (!d) { printf("RESULT FAIL open: %s\n", err); return 1; }
    sdr_caps_get(d, &caps);
    nrx = caps.n_rx > 8 ? 8 : caps.n_rx;
    if (nrx < 2 || txch >= caps.n_tx) { printf("RESULT FAIL the device has %d RX chains and %d TX: desense needs two RX\n", caps.n_rx, caps.n_tx); sdr_close(d); return 1; }
    memset(&cfg, 0, sizeof cfg);
    cfg.rate = o.rate; cfg.bw = o.rate; cfg.rx_f = cfg.tx_f = o.f; cfg.tx_atten_db = o.atten[0]; cfg.rx_gain_db = o.gain;
    cfg.rx_mask = (1 << nrx) - 1; cfg.tx_mask = 1 << txch;
    if (sdr_config(d, &cfg) < 0) { printf("RESULT FAIL config: %s\n", sdr_error(d)); sdr_close(d); return 1; }
    ntx = whole_periods(o.rate, o.tone, 65536);
    tx = (short *)malloc((size_t)ntx * 4); rx = (short *)malloc((size_t)B * 4 * nrx);
    if (!tx || !rx) { printf("RESULT FAIL out of memory\n"); return 1; }
    amp = 0.5 * caps.tx_fs;
    for (k = 0; k < ntx; k++) {
        tx[2 * k] = (short)floor(amp * cos(2 * PI * o.tone * k / o.rate) + 0.5);
        tx[2 * k + 1] = (short)floor(amp * sin(2 * PI * o.tone * k / o.rate) + 0.5);
    }
    if (sdr_tx_start(d, ntx, 1) < 0 || sdr_tx_write(d, tx, ntx) != ntx || sdr_rx_start(d, B) < 0) {
        printf("RESULT FAIL stream: %s\n", sdr_error(d)); sdr_close(d); return 1;
    }
    for (pass = 0; pass < 2; pass++) {           /* 0 TX LO down, 1 up */
        sdr_tx_power(d, pass);
        for (k = 0; k < FLUSH; k++) if (sdr_rx_read(d, rx, B) != B) break;
        if (sdr_rx_read(d, rx, B) != B) { printf("RESULT FAIL RX: %s\n", sdr_error(d)); sdr_tx_power(d, 0); sdr_close(d); return 1; }
        for (c = 0; c < nrx; c++) chain_levels(rx, B, nrx, c, caps.rx_fs, o.rate, o.tone, &fl[pass][c], &tn[pass][c]);
    }
    sdr_tx_power(d, 0);
    sdr_tx_stop(d); sdr_rx_stop(d); sdr_close(d);
    printf("TX chain %d at %.1f dB attenuation, tone %+.0f Hz\n", txch, o.atten[0], o.tone);
    for (c = 0; c < nrx; c++) {
        double ds = fl[1][c] - fl[0][c];
        const char *sug = ds < 1.0 && tn[1][c] < -60.0 ? "independent" : ds < 3.0 ? "mute" : "turns";
        printf("RX chain %d: floor %.1f -> %.1f dBFS, desense %.1f dB, tone %.1f dBFS: suggests %s\n", c, fl[0][c], fl[1][c], ds,
               tn[1][c], sug);
    }
    free(tx); free(rx);
    printf("RESULT PASS\n");
    return 0;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, 0, _IOLBF, 0);
    if (argc < 3) {
        fprintf(stderr, "usage: sdrtool info|loop|fm|desense ADDR [key=value...]\n");
        return 2;
    }
    signal(SIGINT, on_sig);
    if (!strcmp(argv[1], "info")) return cmd_info(argc, argv);
    if (!strcmp(argv[1], "loop")) return cmd_loop(argc, argv);
    if (!strcmp(argv[1], "fm")) return cmd_fm(argc, argv);
    if (!strcmp(argv[1], "desense")) return cmd_desense(argc, argv);
    fprintf(stderr, "sdrtool: unknown command %s\n", argv[1]);
    return 2;
}
