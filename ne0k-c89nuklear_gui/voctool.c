/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* voctool.c -- the C89 vocoder on the command line, as vocoder_feasibility/ne0kvoc.py's:
 *
 *   voctool enc IN.wav MODE OUT.n0k --codebook FILE [--chunk N]
 *   voctool dec IN.n0k OUT.wav --codebook FILE [--lost repeat_fade|silence] [--f32 OUT.f32] [--chunk N] [--drop K]
 *   voctool time --codebook FILE MODE [SECONDS]
 *
 * IN.wav is 8 kHz mono 16-bit PCM.  --chunk feeds the codec N samples or bytes at a time, to show the streaming
 * calls give what one call gives.  --drop K decodes superframe K as lost.  time encodes and decodes noise and speech-
 * like tones for SECONDS and prints the time per 40 ms group, for the P54C budget in PERF_P54C.md.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "ne0kvoc.h"

static const char *opt(int argc, char **argv, const char *name, const char *dflt)
{
    int i;
    for (i = 1; i + 1 < argc; i++) if (!strcmp(argv[i], name)) return argv[i + 1];
    return dflt;
}

static double *read_wav(const char *path, long *n)
{
    FILE *f = fopen(path, "rb");
    unsigned char h[8];
    double *x = 0;
    if (!f) return 0;
    if (fread(h, 1, 8, f) != 8 || memcmp(h, "RIFF", 4)) { fclose(f); return 0; }
    fseek(f, 12, SEEK_SET);
    for (;;) {
        unsigned long sz;
        if (fread(h, 1, 8, f) != 8) break;
        sz = (unsigned long)h[4] | ((unsigned long)h[5] << 8) | ((unsigned long)h[6] << 16) | ((unsigned long)h[7] << 24);
        if (!memcmp(h, "fmt ", 4)) {
            unsigned char fm[40];
            if (sz > sizeof fm || fread(fm, 1, sz, f) != sz) break;
            if ((fm[0] | (fm[1] << 8)) != 1 || fm[2] != 1 || (fm[4] | (fm[5] << 8)) != NVC_FS || fm[14] != 16) {
                fprintf(stderr, "%s: need 8 kHz mono 16 bit PCM\n", path); break;
            }
        } else if (!memcmp(h, "data", 4)) {
            long k, m = (long)(sz / 2);
            unsigned char *raw = (unsigned char *)malloc(sz ? sz : 1);
            x = (double *)malloc(sizeof(double) * (size_t)(m ? m : 1));
            if (!raw || !x || fread(raw, 1, sz, f) != sz) { free(raw); free(x); x = 0; break; }
            for (k = 0; k < m; k++) { int v = raw[2 * k] | (raw[2 * k + 1] << 8); if (v >= 32768) v -= 65536; x[k] = v / 32768.0; }
            free(raw);
            *n = m;
            break;
        } else fseek(f, (long)(sz + (sz & 1)), SEEK_CUR);
    }
    fclose(f);
    return x;
}

static void put32(unsigned char *p, unsigned long v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); p[2] = (unsigned char)(v >> 16); p[3] = (unsigned char)(v >> 24); }

static int write_wav(const char *path, const double *y, long n)
{
    FILE *f = fopen(path, "wb");
    unsigned char h[44];
    long k;
    if (!f) return -1;
    memcpy(h, "RIFF", 4); put32(h + 4, 36UL + 2UL * (unsigned long)n); memcpy(h + 8, "WAVEfmt ", 8);
    put32(h + 16, 16); h[20] = 1; h[21] = 0; h[22] = 1; h[23] = 0; put32(h + 24, NVC_FS); put32(h + 28, 2 * NVC_FS);
    h[32] = 2; h[33] = 0; h[34] = 16; h[35] = 0; memcpy(h + 36, "data", 4); put32(h + 40, 2UL * (unsigned long)n);
    fwrite(h, 1, 44, f);
    for (k = 0; k < n; k++) {                    /* write_wav: round(clip(y, -1, 32767/32768) * 32768) */
        double v = y[k] < -1.0 ? -1.0 : y[k] > 32767.0 / 32768.0 ? 32767.0 / 32768.0 : y[k];
        double r = floor(v * 32768.0 + 0.5);
        long s = (long)r;
        unsigned char b[2];
        if (r - v * 32768.0 == 0.5 && (s & 1)) s--;  /* halves to even */
        b[0] = (unsigned char)(s & 0xFF); b[1] = (unsigned char)((s >> 8) & 0xFF);
        fwrite(b, 1, 2, f);
    }
    fclose(f);
    return 0;
}

static int load(nvc_book *b, int argc, char **argv)
{
    char err[300];
    const char *p = opt(argc, argv, "--codebook", getenv("NE0K_VQ"));
    if (!p) { fprintf(stderr, "voctool: --codebook FILE, or NE0K_VQ\n"); return -1; }
    if (nvc_book_load(b, p, err, sizeof err) != 0) { fprintf(stderr, "voctool: %s\n", err); return -1; }
    return 0;
}

static int cmd_enc(int argc, char **argv)
{
    nvc_book b;
    nvc_enc e;
    double *x;
    long n = 0, k, chunk = atol(opt(argc, argv, "--chunk", "0"));
    int mode = nvc_mode_num(argv[3]), r;
    unsigned char *out;
    long len = 0, cap;
    FILE *f;
    if (mode < 0) { fprintf(stderr, "mode is one of 700b 900b 1200b\n"); return 2; }
    if (load(&b, argc, argv) != 0) return 1;
    x = read_wav(argv[2], &n);
    if (!x) { fprintf(stderr, "voctool: cannot read %s\n", argv[2]); return 1; }
    cap = (n / NVC_SF_SAMPLES + 4) * NVC_MAX_SF;
    out = (unsigned char *)malloc((size_t)cap);
    if (!out) return 1;
    nvc_enc_init(&e, &b, mode);
    if (chunk <= 0) chunk = n > 0 ? n : 1;
    for (k = 0; k < n; k += chunk) {
        r = nvc_enc_push(&e, x + k, n - k < chunk ? n - k : chunk, out + len, (int)(cap - len));
        if (r < 0) { fprintf(stderr, "voctool: output full\n"); return 1; }
        len += r;
    }
    r = nvc_enc_flush(&e, out + len, (int)(cap - len));
    if (r < 0) { fprintf(stderr, "voctool: output full\n"); return 1; }
    len += r;
    f = fopen(argv[4], "wb");
    if (!f || fwrite(out, 1, (size_t)len, f) != (size_t)len) { fprintf(stderr, "voctool: cannot write %s\n", argv[4]); return 1; }
    fclose(f);
    printf("enc %s: %ld bytes, %ld superframes\n", argv[3], len, len / nvc_sf_bytes(&b, mode));
    free(x); free(out); nvc_book_free(&b);
    return 0;
}

static int cmd_dec(int argc, char **argv)
{
    nvc_book b;
    nvc_dec d;
    FILE *f;
    unsigned char *in;
    long n, k, len = 0, cap, chunk = atol(opt(argc, argv, "--chunk", "0")), drop = atol(opt(argc, argv, "--drop", "-1"));
    double *y;
    const char *f32 = opt(argc, argv, "--f32", 0);
    int silence = !strcmp(opt(argc, argv, "--lost", "repeat_fade"), "silence");
    if (load(&b, argc, argv) != 0) return 1;
    f = fopen(argv[2], "rb");
    if (!f) { fprintf(stderr, "voctool: cannot read %s\n", argv[2]); return 1; }
    fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
    in = (unsigned char *)malloc((size_t)(n ? n : 1));
    if (!in || fread(in, 1, (size_t)n, f) != (size_t)n) return 1;
    fclose(f);
    cap = (n + 8) * NVC_SF_SAMPLES / 20 + 4 * NVC_SF_SAMPLES;
    y = (double *)malloc(sizeof(double) * (size_t)cap);
    if (!y) return 1;
    nvc_dec_init(&d, &b, -1);
    if (drop >= 0) {                             /* superframe by superframe, number drop lost */
        int sfb;
        long sf = 0, pos = 0;
        while (pos < n) {
            int m = (int)in[pos] - NVC_SYNC;
            if (m < 0 || m > 2) { pos++; continue; }
            sfb = nvc_sf_bytes(&b, m);
            if (sf == drop) len += nvc_dec_lost(&d, silence, y + len, cap - len);
            else len += nvc_dec_push(&d, in + pos, sfb, y + len, cap - len);
            pos += sfb; sf++;
        }
    } else {
        if (chunk <= 0) chunk = n > 0 ? n : 1;
        for (k = 0; k < n; k += chunk) len += nvc_dec_push(&d, in + k, (int)(n - k < chunk ? n - k : chunk), y + len, cap - len);
    }
    len += nvc_dec_flush(&d, y + len, cap - len);
    if (write_wav(argv[3], y, len) != 0) { fprintf(stderr, "voctool: cannot write %s\n", argv[3]); return 1; }
    if (f32) {
        FILE *o = fopen(f32, "wb");
        if (!o) return 1;
        for (k = 0; k < len; k++) { float v = (float)y[k]; fwrite(&v, 4, 1, o); }
        fclose(o);
    }
    printf("dec %s: %ld samples, %ld bytes skipped\n", d.mode >= 0 ? nvc_mode_name(d.mode) : "None", len, d.skipped);
    free(in); free(y); nvc_book_free(&b);
    return 0;
}

static int cmd_time(int argc, char **argv)
{
    nvc_book b;
    nvc_enc e;
    nvc_dec d;
    int mode = nvc_mode_num(argc > 2 ? argv[2] : "1200b"), r;
    double secs = argc > 3 && argv[3][0] != '-' ? atof(argv[3]) : 10.0, x[NVC_HOP], y[NVC_SF_SAMPLES * 2], te, td;
    long n = (long)(secs * NVC_FS), k, groups = 0;
    unsigned char sf[NVC_MAX_SF * 4];
    unsigned long s = 12345UL;
    clock_t c0, c1, c2;
    if (mode < 0 || load(&b, argc, argv) != 0) return 1;
    nvc_enc_init(&e, &b, mode); nvc_dec_init(&d, &b, mode);
    c0 = clock(); te = 0.0; td = 0.0;
    for (k = 0; k < n; k += NVC_HOP) {
        int j;
        for (j = 0; j < NVC_HOP; j++) {           /* a 140 Hz buzz with noise, its level swinging */
            double t = (double)(k + j) / NVC_FS;
            s = s * 1103515245UL + 12345UL;
            x[j] = 0.3 * (0.5 + 0.5 * sin(2.0 * 3.14159265 * 1.3 * t)) * sin(2.0 * 3.14159265 * 140.0 * t)
                   + 0.02 * (((s >> 8) & 0xFFFF) / 32768.0 - 1.0);
        }
        c1 = clock();
        r = nvc_enc_push(&e, x, NVC_HOP, sf, (int)sizeof sf);
        c2 = clock();
        te += (double)(c2 - c1) / CLOCKS_PER_SEC;
        if (r > 0) {
            c1 = clock();
            nvc_dec_push(&d, sf, r, y, NVC_SF_SAMPLES * 2);
            c2 = clock();
            td += (double)(c2 - c1) / CLOCKS_PER_SEC;
            groups += NVC_SUPER * (r / nvc_sf_bytes(&b, mode));
        }
    }
    (void)c0;
    if (!groups) return 1;
    printf("time %s: %ld groups, encode %.3f ms, decode %.3f ms per 40 ms group (%.0f%% and %.0f%% of real time)\n",
           nvc_mode_name(mode), groups, 1000.0 * te / groups, 1000.0 * td / groups, 100.0 * te / groups / 0.04,
           100.0 * td / groups / 0.04);
    nvc_book_free(&b);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc >= 5 && !strcmp(argv[1], "enc")) return cmd_enc(argc, argv);
    if (argc >= 4 && !strcmp(argv[1], "dec")) return cmd_dec(argc, argv);
    if (argc >= 3 && !strcmp(argv[1], "time")) return cmd_time(argc, argv);
    fprintf(stderr, "usage: voctool enc IN.wav MODE OUT.n0k --codebook FILE | dec IN.n0k OUT.wav --codebook FILE "
                    "[--lost silence] [--f32 F] [--drop K] | time MODE [SECONDS] --codebook FILE\n");
    return 2;
}
