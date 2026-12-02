/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* spk.c -- the speech side's microphone and headphones, see spk.h */
#define _XOPEN_SOURCE 600
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sys/time.h>
#ifndef __APPLE__
#include <dlfcn.h>
#endif
#include "spk.h"
#include "aio.h"

#define BLK (SPK_RATE / 50)                  /* 20 ms device blocks */
#define MIC_RING (8 * SPK_RATE)
#define OUT_RING (8 * SPK_RATE)

enum { S_NONE, S_PULSE, S_ALSA, S_CA, S_FILE, S_NULL };

typedef struct {
    int    kind, out;
    int    sfmt, side;                   /* #b24 1 s32, #b32f 2 float32, else s16; #left 1 / #right 2 of a stereo device */
    char   dev[256];
    void  *h;
    FILE  *wav;
    long   frames;
    pthread_t th;
    int    have_th;
} sdir;

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static sdir MIC, PH;
static float mic[MIC_RING], outq[OUT_RING];
static long mw, mr, ow, orr, mic_total, ph_total;
static volatile int stopping;
static int opened;
static char last_err[200];

static double now_s(void) { struct timeval tv; gettimeofday(&tv, 0); return (double)tv.tv_sec + tv.tv_usec * 1e-6; }

static void pace(double t0, long k)                  /* sleep until block k of 20 ms is due */
{
    double due = t0 + k * (double)BLK / SPK_RATE, w = due - now_s();
    if (w > 0.0) {
        struct timespec ts;
        ts.tv_sec = (time_t)w; ts.tv_nsec = (long)((w - (double)ts.tv_sec) * 1e9);
        nanosleep(&ts, 0);
    }
}

static void say(char *err, int cap, const char *a, const char *b)
{
    if (err && cap > 0) { sprintf(last_err, "%.120s%.70s", a, b ? b : ""); strncpy(err, last_err, (size_t)cap - 1); err[cap - 1] = 0; }
}

#ifndef __APPLE__
typedef struct { int format; unsigned int rate; unsigned char channels; } spk_pa_spec;
typedef struct { unsigned int maxlength, tlength, prebuf, minreq, fragsize; } spk_pa_attr;
static void *pa_lib, *al_lib;
static void *(*pa_new)(const char *, const char *, int, const char *, const char *, const spk_pa_spec *, const void *,
                       const spk_pa_attr *, int *);
static int (*pa_read)(void *, void *, size_t, int *);
static int (*pa_write)(void *, const void *, size_t, int *);
static void (*pa_free)(void *);
static int (*al_open)(void **, const char *, int, int);
static int (*al_setp)(void *, int, int, unsigned, unsigned, int, unsigned);
static long (*al_readi)(void *, void *, unsigned long);
static long (*al_writei)(void *, const void *, unsigned long);
static int (*al_recover)(void *, int, int);
static int (*al_close)(void *);

static int sym(void *lib, const char *name, void *fp, size_t sz)
{
    void *p = dlsym(lib, name);
    if (!p) return 0;
    memcpy(fp, &p, sz);                           /* object to function pointer: C89 has no cast between them */
    return 1;
}
#define SYM(h, name, fn) sym(h, name, &(fn), sizeof(fn))

static int pa_load(void)
{
    if (pa_lib) return 1;
    pa_lib = dlopen("libpulse-simple.so.0", RTLD_NOW | RTLD_GLOBAL);
    if (!pa_lib) return 0;
    if (!SYM(pa_lib, "pa_simple_new", pa_new) || !SYM(pa_lib, "pa_simple_read", pa_read) ||
        !SYM(pa_lib, "pa_simple_write", pa_write) || !SYM(pa_lib, "pa_simple_free", pa_free)) { pa_lib = 0; return 0; }
    return 1;
}

static int al_load(void)
{
    if (al_lib) return 1;
    al_lib = dlopen("libasound.so.2", RTLD_NOW);
    if (!al_lib) return 0;
    if (!SYM(al_lib, "snd_pcm_open", al_open) || !SYM(al_lib, "snd_pcm_set_params", al_setp) ||
        !SYM(al_lib, "snd_pcm_readi", al_readi) || !SYM(al_lib, "snd_pcm_writei", al_writei) ||
        !SYM(al_lib, "snd_pcm_recover", al_recover) || !SYM(al_lib, "snd_pcm_close", al_close)) { al_lib = 0; return 0; }
    return 1;
}
#endif

static void mic_put(const float *x, long n)
{
    long k;
    pthread_mutex_lock(&mu);
    for (k = 0; k < n; k++) mic[(mw + k) % MIC_RING] = x[k];
    mw += n; mic_total += n;
    if (mw - mr > MIC_RING) mr = mw - MIC_RING;
    pthread_mutex_unlock(&mu);
}

static void out_get(float *x, long n)
{
    long k;
    pthread_mutex_lock(&mu);
    for (k = 0; k < n; k++) x[k] = orr < ow ? outq[orr++ % OUT_RING] : 0.0f;
    ph_total += n;
    pthread_mutex_unlock(&mu);
}

static void put16(unsigned char *p, long v) { p[0] = (unsigned char)(v & 0xFF); p[1] = (unsigned char)((v >> 8) & 0xFF); }
static void put32(unsigned char *p, unsigned long v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); p[2] = (unsigned char)(v >> 16); p[3] = (unsigned char)(v >> 24); }

static void wav_hdr(FILE *f, long frames)
{
    unsigned char h[44];
    memcpy(h, "RIFF", 4); put32(h + 4, 36UL + 2UL * (unsigned long)frames); memcpy(h + 8, "WAVEfmt ", 8);
    put32(h + 16, 16); h[20] = 1; h[21] = 0; h[22] = 1; h[23] = 0; put32(h + 24, SPK_RATE); put32(h + 28, 2 * SPK_RATE);
    h[32] = 2; h[33] = 0; h[34] = 16; h[35] = 0; memcpy(h + 36, "data", 4); put32(h + 40, 2UL * (unsigned long)frames);
    fseek(f, 0, SEEK_SET); fwrite(h, 1, 44, f); fflush(f);
}

static int wav_in(sdir *d, char *err, int cap)
{
    unsigned char h[64];
    d->wav = fopen(d->dev, "rb");
    if (!d->wav || fread(h, 1, 12, d->wav) != 12 || memcmp(h, "RIFF", 4)) { if (d->wav) fclose(d->wav); d->wav = 0; say(err, cap, "speech file: not a WAV: ", d->dev); return -1; }
    for (;;) {
        unsigned long sz;
        if (fread(h, 1, 8, d->wav) != 8) break;
        sz = (unsigned long)h[4] | ((unsigned long)h[5] << 8) | ((unsigned long)h[6] << 16) | ((unsigned long)h[7] << 24);
        if (!memcmp(h, "fmt ", 4)) {
            unsigned char f[40];
            if (sz > sizeof f || fread(f, 1, sz, d->wav) != sz) break;
            if ((f[0] | (f[1] << 8)) != 1 || f[2] != 1 || (f[4] | (f[5] << 8)) != SPK_RATE || f[14] != 16) {
                fclose(d->wav); d->wav = 0; say(err, cap, "speech file: want 8 kHz mono 16-bit PCM: ", d->dev); return -1;
            }
        } else if (!memcmp(h, "data", 4)) return 0;
        else fseek(d->wav, (long)(sz + (sz & 1)), SEEK_CUR);
    }
    fclose(d->wav); d->wav = 0; say(err, cap, "speech file: no data: ", d->dev);
    return -1;
}

static int d_ch(const sdir *d) { return d->side ? 2 : 1; }
static int d_bps(const sdir *d) { return d->sfmt ? 4 : 2; }

/* a device's frames in its format to mono, the side it names; and mono to frames, silence on the other side */
static void from_dev(const sdir *d, const unsigned char *raw, float *x, long n)
{
    int c = d_ch(d), b = d_bps(d), j = d->side ? d->side - 1 : 0;
    long k;
    for (k = 0; k < n; k++) {
        const unsigned char *p = raw + ((size_t)k * (size_t)c + (size_t)j) * (size_t)b;
        if (d->sfmt == 2) memcpy(&x[k], p, 4);
        else if (d->sfmt == 1) {
            unsigned long u = (unsigned long)p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
            double v = (double)(u & 0xFFFFFFFFUL);
            if (v >= 2147483648.0) v -= 4294967296.0;
            x[k] = (float)(v / 2147483648.0);
        } else { int v = p[0] | (p[1] << 8); if (v >= 32768) v -= 65536; x[k] = v / 32768.0f; }
    }
}

static void to_dev(const sdir *d, const float *x, unsigned char *raw, long n)
{
    int c = d_ch(d), b = d_bps(d), j;
    long k;
    for (k = 0; k < n; k++)
        for (j = 0; j < c; j++) {
            float v = !d->side || j == d->side - 1 ? x[k] : 0.0f;
            unsigned char *p = raw + ((size_t)k * (size_t)c + (size_t)j) * (size_t)b;
            if (v > 1.0f) v = 1.0f;
            if (v < -1.0f) v = -1.0f;
            if (d->sfmt == 2) memcpy(p, &v, 4);
            else if (d->sfmt == 1) {
                double w = floor(v * 2147483647.0 + 0.5);
                unsigned long u = w < 0.0 ? (unsigned long)(w + 4294967296.0) : (unsigned long)w;
                p[0] = (unsigned char)u; p[1] = (unsigned char)(u >> 8); p[2] = (unsigned char)(u >> 16); p[3] = (unsigned char)(u >> 24);
            } else { int w = (int)floor(v * 32767.0 + 0.5); p[0] = (unsigned char)(w & 0xFF); p[1] = (unsigned char)((w >> 8) & 0xFF); }
        }
}

static void *mic_thread(void *arg)
{
    sdir *d = (sdir *)arg;
    short s[BLK];
    float x[BLK];
    unsigned char dv[8 * BLK];
    double t0 = now_s();
    long k = 0, j;
    while (!stopping) {
        long n = BLK;
        switch (d->kind) {
#ifndef __APPLE__
        case S_PULSE: {
            int er = 0;
            if (pa_read(d->h, dv, (size_t)(d_ch(d) * d_bps(d) * BLK), &er) < 0) { strcpy(last_err, "speech pulse: read failed"); goto done; }
            from_dev(d, dv, x, BLK); mic_put(x, BLK);
        } continue;
        case S_ALSA: {
            long got = al_readi(d->h, dv, (unsigned long)BLK);
            if (got < 0) { if (al_recover(d->h, (int)got, 1) < 0) { strcpy(last_err, "speech alsa: read failed"); goto done; } continue; }
            from_dev(d, dv, x, got); mic_put(x, got);
        } continue;
#endif
        case S_FILE: {
            unsigned char raw[2 * BLK];
            long got = d->wav ? (long)fread(raw, 2, BLK, d->wav) : 0;
            for (j = 0; j < got; j++) { long v = raw[2 * j] | (raw[2 * j + 1] << 8); if (v >= 32768) v -= 65536; s[j] = (short)v; }
            for (j = got; j < BLK; j++) s[j] = 0;
            if (d->wav && got < BLK) { fclose(d->wav); d->wav = 0; }
            pace(t0, ++k);
        } break;
        default: memset(s, 0, sizeof s); pace(t0, ++k); break;
        }
        for (j = 0; j < n; j++) x[j] = s[j] / 32768.0f;
        mic_put(x, n);
    }
done:
    return 0;
}

static void *ph_thread(void *arg)
{
    sdir *d = (sdir *)arg;
    short s[BLK];
    float x[BLK];
    unsigned char dv[8 * BLK];
    double t0 = now_s();
    long k = 0, j;
    while (!stopping) {
        out_get(x, BLK);
        for (j = 0; j < BLK; j++) { float v = x[j] > 1.0f ? 1.0f : x[j] < -1.0f ? -1.0f : x[j]; s[j] = (short)(v * 32767.0f); }
        switch (d->kind) {
#ifndef __APPLE__
        case S_PULSE: {
            int er = 0;
            to_dev(d, x, dv, BLK);
            if (pa_write(d->h, dv, (size_t)(d_ch(d) * d_bps(d) * BLK), &er) < 0) { strcpy(last_err, "speech pulse: write failed"); goto done; }
        } break;
        case S_ALSA: {
            long w;
            to_dev(d, x, dv, BLK);
            w = al_writei(d->h, dv, (unsigned long)BLK);
            if (w < 0 && al_recover(d->h, (int)w, 1) < 0) { strcpy(last_err, "speech alsa: write failed"); goto done; }
        } break;
#endif
        case S_FILE: {
            unsigned char raw[2 * BLK];
            for (j = 0; j < BLK; j++) put16(raw + 2 * j, s[j]);
            fwrite(raw, 2, BLK, d->wav); d->frames += BLK;
            if (d->frames % SPK_RATE == 0) { long pos = ftell(d->wav); wav_hdr(d->wav, d->frames); fseek(d->wav, pos, SEEK_SET); }
            pace(t0, ++k);
        } break;
        default: pace(t0, ++k); break;
        }
    }
done:
    return 0;
}

#ifdef __APPLE__
static void ca_in(const short *s, long frames, int ch)
{
    float x[1024];
    while (frames > 0) {
        long n = frames > 1024 ? 1024 : frames, j;
        for (j = 0; j < n; j++) x[j] = s[j * ch] / 32768.0f;
        mic_put(x, n);
        s += n * ch; frames -= n;
    }
}
static long ca_out(short *s, long frames, int ch)
{
    float x[1024];
    long done = 0, j, c;
    while (done < frames) {
        long n = frames - done > 1024 ? 1024 : frames - done;
        out_get(x, n);
        for (j = 0; j < n; j++) for (c = 0; c < ch; c++) s[(done + j) * ch + c] = (short)((x[j] > 1.0f ? 1.0f : x[j] < -1.0f ? -1.0f : x[j]) * 32767.0f);
        done += n;
    }
    return frames;
}
#endif

static int parse(const char *a0, int out, sdir *d, char *err, int cap)
{
    const char *c, *a = a0;
    char ab[300], *h;
    size_t l;
    memset(d, 0, sizeof *d);
    d->out = out;
    if (a && (h = strchr(a, '#')) != 0 && strlen(a) < sizeof ab) {
        char *t;                                 /* #b24 #b32f #left #right, as aio.h's */
        strcpy(ab, a); h = ab + (h - a); *h++ = 0;
        for (t = strtok(h, "#"); t; t = strtok(0, "#")) {
            if (!strcmp(t, "b16")) d->sfmt = 0;
            else if (!strcmp(t, "b24")) d->sfmt = 1;
            else if (!strcmp(t, "b32f")) d->sfmt = 2;
            else if (!strcmp(t, "left")) d->side = 1;
            else if (!strcmp(t, "right")) d->side = 2;
            else { say(err, cap, "speech device: unknown # option, want b16 b24 b32f left right: ", t); return -1; }
        }
        a = ab;
    }
    if (!a || !*a || !strcmp(a, "default")) a =
#ifdef __APPLE__
        "ca:";
#else
        "pulse:";
#endif
    c = strchr(a, ':');
    if (!c) { say(err, cap, "speech device: want scheme:device, ", a); return -1; }
    strncpy(d->dev, c + 1, sizeof d->dev - 1);
    l = (size_t)(c - a);
    if (l == 5 && !strncmp(a, "pulse", 5)) d->kind = S_PULSE;
    else if (l == 4 && !strncmp(a, "alsa", 4)) d->kind = S_ALSA;
    else if (l == 2 && !strncmp(a, "ca", 2)) d->kind = S_CA;
    else if (l == 4 && !strncmp(a, "file", 4)) d->kind = S_FILE;
    else if (l == 4 && !strncmp(a, "null", 4)) d->kind = S_NULL;
    else { say(err, cap, "speech device: pulse:, alsa:, ca:, file: or null:, not ", a); return -1; }
    if ((d->sfmt || d->side) && d->kind != S_PULSE && d->kind != S_ALSA) { say(err, cap, "speech device: # options are for pulse: and alsa: ", a0); return -1; }
#ifdef __APPLE__
    if (d->kind == S_PULSE || d->kind == S_ALSA) { say(err, cap, "speech device: macOS has ca:, not ", a); return -1; }
#else
    if (d->kind == S_CA) { say(err, cap, "speech device: ca: is macOS only: ", a); return -1; }
#endif
    return 0;
}

static int start(sdir *d, char *err, int cap)
{
    switch (d->kind) {
#ifndef __APPLE__
    case S_PULSE: {
        spk_pa_spec ss;
        spk_pa_attr at;
        int er = 0;
        if (!pa_load()) { say(err, cap, "libpulse-simple.so.0 not found", 0); return -1; }
        ss.format = d->sfmt == 1 ? 7 : d->sfmt == 2 ? 5 : 3; ss.rate = SPK_RATE; ss.channels = (unsigned char)d_ch(d);
        at.maxlength = 0xFFFFFFFFu; at.prebuf = 0xFFFFFFFFu; at.minreq = 0xFFFFFFFFu;
        at.tlength = (unsigned)(d_ch(d) * d_bps(d) * SPK_RATE / 10); at.fragsize = (unsigned)(d_ch(d) * d_bps(d) * BLK);
        d->h = pa_new(0, "ne0k-nuklear", d->out ? 1 : 2, d->dev[0] ? d->dev : 0, d->out ? "voice out" : "voice in", &ss, 0, &at, &er);
        if (!d->h) { say(err, cap, d->out ? "speech pulse: no sink " : "speech pulse: no source ", d->dev[0] ? d->dev : "default"); return -1; }
    } break;
    case S_ALSA:
        if (!al_load()) { say(err, cap, "libasound.so.2 not found", 0); return -1; }
        if (al_open(&d->h, d->dev[0] ? d->dev : "default", d->out ? 0 : 1, 0) < 0
            || al_setp(d->h, d->sfmt == 1 ? 10 : d->sfmt == 2 ? 14 : 2, 3, (unsigned)d_ch(d), SPK_RATE, 1, 100000) < 0) {
            if (d->h) al_close(d->h);
            d->h = 0; say(err, cap, "speech alsa: cannot open ", d->dev[0] ? d->dev : "default"); return -1;
        }
        break;
#else
    case S_CA:
        d->h = aio_ca_open(d->dev, d->out, SPK_RATE, 1, ca_in, ca_out, err, cap);
        return d->h ? 0 : -1;
#endif
    case S_FILE:
        if (d->out) {
            d->wav = fopen(d->dev, "wb+");
            if (!d->wav) { say(err, cap, "speech file: cannot write ", d->dev); return -1; }
            wav_hdr(d->wav, 0);
        } else if (wav_in(d, err, cap) != 0) return -1;
        break;
    default: break;
    }
    if (pthread_create(&d->th, 0, d->out ? ph_thread : mic_thread, d) != 0) { say(err, cap, "cannot start the speech audio thread", 0); return -1; }
    d->have_th = 1;
    return 0;
}

static void stop(sdir *d)
{
    if (d->have_th) { pthread_join(d->th, 0); d->have_th = 0; }
    switch (d->kind) {
#ifndef __APPLE__
    case S_PULSE: if (d->h) pa_free(d->h); break;
    case S_ALSA: if (d->h) al_close(d->h); break;
#else
    case S_CA: if (d->h) aio_ca_close((aio_ca *)d->h); break;
#endif
    case S_FILE:
        if (d->wav) { if (d->out) wav_hdr(d->wav, d->frames); fclose(d->wav); }
        d->wav = 0;
        break;
    default: break;
    }
    d->h = 0; d->kind = S_NONE;
}

void spk_close(void)
{
    if (!opened) return;
    stopping = 1;
    stop(&MIC); stop(&PH);
    stopping = 0; opened = 0;
}

int spk_open(const char *micaddr, const char *phaddr, char *err, int cap)
{
    spk_close();
    mw = mr = ow = orr = mic_total = ph_total = 0; last_err[0] = 0;
    if (parse(micaddr, 0, &MIC, err, cap) != 0 || parse(phaddr, 1, &PH, err, cap) != 0) return -1;
    if (start(&MIC, err, cap) != 0) { MIC.kind = S_NONE; return -1; }
    opened = 1;
    if (start(&PH, err, cap) != 0) { spk_close(); return -1; }
    return 0;
}

int spk_is_open(void) { return opened; }

long spk_mic_read(float *x, long max)
{
    long n, k;
    pthread_mutex_lock(&mu);
    n = mw - mr; if (n > max) n = max;
    for (k = 0; k < n; k++) x[k] = mic[(mr + k) % MIC_RING];
    mr += n;
    pthread_mutex_unlock(&mu);
    return n;
}

long spk_play(const float *x, long n)
{
    long k, room;
    pthread_mutex_lock(&mu);
    room = OUT_RING - (ow - orr);
    if (n > room) n = room;
    for (k = 0; k < n; k++) outq[(ow + k) % OUT_RING] = x[k];
    ow += n;
    pthread_mutex_unlock(&mu);
    return n;
}

long spk_play_pending(void) { long n; pthread_mutex_lock(&mu); n = ow - orr; pthread_mutex_unlock(&mu); return n; }
long spk_mic_total(void) { long n; pthread_mutex_lock(&mu); n = mic_total; pthread_mutex_unlock(&mu); return n; }
long spk_phones_total(void) { long n; pthread_mutex_lock(&mu); n = ph_total; pthread_mutex_unlock(&mu); return n; }

void spk_status(char *out, int cap)
{
    char b[300];
    sprintf(b, "%s, mic %.1fs in, phones %.1fs out, %.2fs queued%s%.150s", opened ? "open" : "closed",
            (double)spk_mic_total() / SPK_RATE, (double)spk_phones_total() / SPK_RATE, (double)spk_play_pending() / SPK_RATE,
            last_err[0] ? ", " : "", last_err);
    strncpy(out, b, (size_t)cap - 1); out[cap - 1] = 0;
}
