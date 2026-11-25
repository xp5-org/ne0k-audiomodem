/* diagcap.c -- troubleshooting captures, see diagcap.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/types.h>
#include <sys/stat.h>

#include "diagcap.h"

typedef struct { FILE *f; long n, hdr_at; } wav_out;

static char sess_dir[512];
static wav_out wrx, wtx;
static FILE *dlog;
static int g_rate = 48000;

static void put_le(unsigned char *p, unsigned long v, int nb) { int i; for (i = 0; i < nb; i++) p[i] = (unsigned char)(v >> (8 * i)); }

static void wav_header(wav_out *w)
{
    unsigned char h[44];
    long pos;
    if (!w->f) return;
    memcpy(h, "RIFF", 4); put_le(h + 4, 36UL + 2UL * (unsigned long)w->n, 4); memcpy(h + 8, "WAVEfmt ", 8);
    put_le(h + 16, 16, 4); put_le(h + 20, 1, 2); put_le(h + 22, 1, 2); put_le(h + 24, (unsigned long)g_rate, 4);
    put_le(h + 28, 2UL * (unsigned long)g_rate, 4); put_le(h + 32, 2, 2); put_le(h + 34, 16, 2);
    memcpy(h + 36, "data", 4); put_le(h + 40, 2UL * (unsigned long)w->n, 4);
    pos = ftell(w->f);
    fseek(w->f, 0, SEEK_SET);
    fwrite(h, 1, 44, w->f);
    fseek(w->f, pos, SEEK_SET);
    fflush(w->f);
    w->hdr_at = w->n;
}

static int wav_open(wav_out *w, const char *path)
{
    w->f = fopen(path, "wb+");
    w->n = 0;
    if (!w->f) return -1;
    {
        unsigned char z[44];
        memset(z, 0, sizeof z);
        fwrite(z, 1, 44, w->f);
    }
    wav_header(w);
    return 0;
}

static void wav_write(wav_out *w, const float *x, long n)
{
    unsigned char b[2 * 1024];
    long i, k;
    if (!w->f) return;
    while (n > 0) {
        k = n > 1024 ? 1024 : n;
        for (i = 0; i < k; i++) {
            double v = x ? x[i] : 0.0;
            long s;
            if (v > 1.0) v = 1.0;
            if (v < -1.0) v = -1.0;
            s = (long)(v * 32767.0);
            put_le(b + 2 * i, (unsigned long)(s & 0xffff), 2);
        }
        fwrite(b, 1, (size_t)(2 * k), w->f);
        w->n += k; n -= k;
        if (x) x += k;
    }
    if (w->n - w->hdr_at >= g_rate) wav_header(w);
}

static void wav_close(wav_out *w)
{
    if (!w->f) return;
    wav_header(w);
    fclose(w->f);
    w->f = 0;
}

static void stamp(char *out, const char *fmt)
{
    time_t t = time(0);
    strftime(out, 40, fmt, localtime(&t));
}

static int mkdirs(const char *path)
{
    char p[512];
    size_t i;
    strncpy(p, path, sizeof p - 1); p[sizeof p - 1] = 0;
    for (i = 1; p[i]; i++) if (p[i] == '/') { p[i] = 0; mkdir(p, 0755); p[i] = '/'; }
    mkdir(p, 0755);
    {
        struct stat st;
        return stat(p, &st) == 0 && S_ISDIR(st.st_mode) ? 0 : -1;
    }
}

int dgc_open(const char *root, int rate, int wav_rx, int wav_tx, int debug_log, char *msg, int cap)
{
    char s[40], path[600], m[900];
    m[0] = 0;
    dgc_close();
    g_rate = rate > 0 ? rate : 48000;
    if (!wav_rx && !wav_tx && !debug_log) { msg[0] = 0; return 0; }
    if (!sess_dir[0] || strncmp(sess_dir, root, strlen(root))) {
        stamp(s, "session_%Y%m%d_%H%M%S");
        sprintf(sess_dir, "%.440s/%s", root, s);
    }
    if (mkdirs(sess_dir) != 0) {
        sprintf(m, "diagnostics: cannot make %.400s", sess_dir);
        sess_dir[0] = 0;
        strncpy(msg, m, (size_t)cap - 1); msg[cap - 1] = 0;
        return -1;
    }
    stamp(s, "%H%M%S");
    if (debug_log) {
        sprintf(path, "%.500s/debug.log", sess_dir);
        dlog = fopen(path, "a");
        if (dlog) sprintf(m + strlen(m), "debug log -> %.400s; ", path);
    }
    if (wav_rx) {
        sprintf(path, "%.500s/rx_%s.wav", sess_dir, s);
        if (wav_open(&wrx, path) == 0) sprintf(m + strlen(m), "recording RX audio -> %.400s (%d Hz mono); ", path, g_rate);
    }
    if (wav_tx) {
        sprintf(path, "%.500s/tx_%s.wav", sess_dir, s);
        if (wav_open(&wtx, path) == 0) sprintf(m + strlen(m), "recording TX audio -> %.400s; ", path);
    }
    if (strlen(m) >= 2) m[strlen(m) - 2] = 0;
    strncpy(msg, m, (size_t)cap - 1); msg[cap - 1] = 0;
    return (wav_rx && !wrx.f) || (wav_tx && !wtx.f) || (debug_log && !dlog) ? -1 : 0;
}

void dgc_close(void)
{
    wav_close(&wrx);
    wav_close(&wtx);
    if (dlog) { fclose(dlog); dlog = 0; }
}

int dgc_active(void) { return wrx.f || wtx.f || dlog; }

const char *dgc_dir(void) { return sess_dir; }

void dgc_rx(const float *x, long n) { wav_write(&wrx, x, n); }

void dgc_tx(const float *x, long n, long rx_index)
{
    if (!wtx.f) return;
    if (wtx.n < rx_index) wav_write(&wtx, 0, rx_index - wtx.n);
    wav_write(&wtx, x, n);
}

void dgc_log(const char *line)
{
    char s[40];
    if (!dlog) return;
    stamp(s, "%H:%M:%S");
    fprintf(dlog, "%s %s\n", s, line);
    fflush(dlog);
}

void dgc_b64(const unsigned char *in, long n, char *out)
{
    static const char A[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    long i, o = 0;
    for (i = 0; i + 2 < n; i += 3) {
        unsigned long v = ((unsigned long)in[i] << 16) | ((unsigned long)in[i + 1] << 8) | in[i + 2];
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = A[(v >> 6) & 63]; out[o++] = A[v & 63];
    }
    if (n - i == 1) {
        unsigned long v = (unsigned long)in[i] << 16;
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = '='; out[o++] = '=';
    } else if (n - i == 2) {
        unsigned long v = ((unsigned long)in[i] << 16) | ((unsigned long)in[i + 1] << 8);
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = A[(v >> 6) & 63]; out[o++] = '=';
    }
    out[o] = 0;
}
