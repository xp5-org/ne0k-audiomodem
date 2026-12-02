/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ident.c -- see ident.h */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "ident.h"

static double keyup_hz = 1000.0;              /* general.keyup_tone_hz, idn_set_keyup_hz */
void idn_set_keyup_hz(double hz) { if (hz > 0.0) keyup_hz = hz; }

static const char *const MORSE[] = {
    "A", ".-", "B", "-...", "C", "-.-.", "D", "-..", "E", ".", "F", "..-.", "G", "--.", "H", "....", "I", "..", "J", ".---",
    "K", "-.-", "L", ".-..", "M", "--", "N", "-.", "O", "---", "P", ".--.", "Q", "--.-", "R", ".-.", "S", "...", "T", "-",
    "U", "..-", "V", "...-", "W", ".--", "X", "-..-", "Y", "-.--", "Z", "--..", "0", "-----", "1", ".----", "2", "..---",
    "3", "...--", "4", "....-", "5", ".....", "6", "-....", "7", "--...", "8", "---..", "9", "----.", "/", "-..-.",
    "-", "-....-", "?", "..--..", ".", ".-.-.-", 0 };

static const char *morse_of(char c)
{
    int k;
    for (k = 0; MORSE[k]; k += 2) if (MORSE[k][0] == c) return MORSE[k + 1];
    return 0;
}

static int up(int c) { return c >= 'a' && c <= 'z' ? c - 32 : c; }

/* "DE CALL" upper-cased, trimmed; at most 40 characters */
static void id_text(const char *call, char *t)
{
    int n = 0;
    t[0] = 0;
    while (*call == ' ') call++;
    strcpy(t, "DE ");
    n = 3;
    while (*call && n < 43) t[n++] = (char)up((unsigned char)*call++);
    while (n > 3 && t[n - 1] == ' ') n--;
    t[n] = 0;
}

long idn_cw(const char *call, int fs, double wpm, double tone_hz, double amp, float *out, long cap)
{
    char t[48];
    long pos = 0, dot, ramp;
    const char *p, *code, *s;
    int first_word = 1, first_ch;
    double w = 6.283185307179586 * tone_hz / fs;
    id_text(call, t);
    dot = (long)floor(1.2 / (wpm < 1.0 ? 1.0 : wpm) * fs + 0.5);
    ramp = (long)(0.005 * fs); if (ramp > dot / 2) ramp = dot / 2; if (ramp < 1) ramp = 1;
#define SIL(n) do { long q_; for (q_ = 0; q_ < (n); q_++) { { if (out && pos < cap) out[pos] = 0.0f; } pos++; } } while (0)
#define MARK(n) do { long q_, n_ = (n); for (q_ = 0; q_ < n_; q_++) { double e_ = 1.0; \
        if (q_ < ramp) e_ = 0.5 - 0.5 * cos(3.141592653589793 * (double)q_ / (double)ramp); \
        else if (n_ - 1 - q_ < ramp) e_ = 0.5 - 0.5 * cos(3.141592653589793 * (double)(n_ - 1 - q_) / (double)ramp); \
        { if (out && pos < cap) out[pos] = (float)(amp * sin(w * (double)q_) * e_); } pos++; } } while (0)
    p = t;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        if (!first_word) SIL(7 * dot);
        first_word = 0; first_ch = 1;
        while (*p && *p != ' ') {
            code = morse_of(*p++);
            if (!code) continue;
            if (!first_ch) SIL(3 * dot);
            first_ch = 0;
            for (s = code; *s; s++) { if (s != code) SIL(dot); MARK(*s == '.' ? dot : 3 * dot); }
        }
    }
    return pos;
}

long idn_ascii(const char *call, int fs, double baud, double amp, float *out, long cap)
{
    char t[48];
    unsigned char msg[64];
    unsigned char bits[700];
    int nm = 0, nb = 0, i, b;
    long lead = (long)(0.1 * fs), body, tail, pos = 0, j;
    double spb = fs / baud, ph = 0.0;
    id_text(call, t);
    msg[nm++] = 0x16; msg[nm++] = 0x16; msg[nm++] = 0x02;
    for (i = 0; t[i]; i++) msg[nm++] = (unsigned char)t[i];
    msg[nm++] = 0x03;
    for (i = 0; i < nm; i++) {
        bits[nb++] = 0;
        for (b = 0; b < 8; b++) bits[nb++] = (unsigned char)((msg[i] >> b) & 1);
        bits[nb++] = 1;
    }
    body = (long)(nb * spb); tail = (long)(0.5 * spb);
    if (!out) return lead + body + tail;
    for (j = 0; j < lead + body + tail && pos < cap; j++, pos++) {
        int lv = 1;
        if (j >= lead && j < lead + body) { long ix = (long)((double)(j - lead) / spb); if (ix > nb - 1) ix = nb - 1; lv = bits[ix]; }
        ph += 6.283185307179586 * (lv ? 2200.0 : 1200.0) / fs;
        out[pos] = (float)(amp * sin(ph));
    }
    return pos;
}

/* ---- receive ---- */
#define PI_ 3.141592653589793

/* mark / space power over pcm[pos .. pos+n): 1 when mark >= space, and 1 past the end (like ident.py) */
static int abit(const float *p, long len, long pos, long n, int fs)
{
    double mr = 0, mi = 0, sr = 0, si = 0, wm = 2.0 * PI_ * 2200.0 / fs, ws = 2.0 * PI_ * 1200.0 / fs;
    double cm = cos(wm), sm = -sin(wm), cs = cos(ws), ss = -sin(ws), xm = 1, ym = 0, xs = 1, ys = 0, t;
    long k;
    if (pos < 0 || pos + n > len) return 1;
    for (k = 0; k < n; k++) {
        double v = p[pos + k];
        mr += v * xm; mi += v * ym; sr += v * xs; si += v * ys;
        t = xm * cm - ym * sm; ym = xm * sm + ym * cm; xm = t;
        t = xs * cs - ys * ss; ys = xs * ss + ys * cs; xs = t;
        if ((k & 255) == 255) {                       /* the rotating phasors drift: renormalise */
            double a = sqrt(xm * xm + ym * ym), b = sqrt(xs * xs + ys * ys);
            xm /= a; ym /= a; xs /= b; ys /= b;
        }
    }
    return mr * mr + mi * mi >= sr * sr + si * si;
}

static int decode_ascii(const float *p, long len, int fs, double baud, char *text, int cap)
{
    double spb = fs / baud;
    long quarter = (long)(spb / 4), step = (long)(spb / 16), pos = 0, edge, half = (long)(spb / 2);
    unsigned char out[96];
    int no = 0, i, w[10], ok, a = -1, b = -1;
    if (quarter < 8) quarter = 8;
    if (step < 1) step = 1;
    if (half < 8) half = 8;
    while (pos + quarter < len) {
        if (abit(p, len, pos, quarter, fs) == 1) { pos += step; continue; }
        edge = pos;
        while (edge > 0 && abit(p, len, edge - step, quarter, fs) == 0) edge -= step;
        for (i = 0; i < 10; i++) w[i] = abit(p, len, edge + (long)((i + 0.25) * spb), half, fs);
        if (w[0] != 0 || w[9] != 1) { pos += step; continue; }
        { int v = 0; for (i = 0; i < 8; i++) v |= w[1 + i] << i; if (no < 96) out[no++] = (unsigned char)v; ok = v; }
        pos = edge + (long)(9.5 * spb);
        if (ok == 0x03) break;
    }
    for (i = 0; i < no; i++) { if (out[i] == 0x02 && a < 0) a = i; if (out[i] == 0x03 && b < 0) b = i; }
    if (a < 0 || b < 0 || b < a) return 0;
    for (i = a + 1; i < b && i - a - 1 < cap - 1; i++) text[i - a - 1] = out[i] < 128 ? (char)out[i] : '?';
    text[i - a - 1 < cap - 1 ? i - a - 1 : cap - 1] = 0;
    return 1;
}

/* radix-2 FFT, in place, n a power of two */
static void fft(double *re, double *im, int n)
{
    int i, j = 0, m, k;
    for (i = 1; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { double t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (m = 2; m <= n; m <<= 1) {
        double a = -2.0 * PI_ / m;
        for (k = 0; k < n; k += m) {
            for (i = 0; i < m / 2; i++) {
                double c = cos(a * i), s = sin(a * i), xr = re[k + i + m / 2] * c - im[k + i + m / 2] * s, xi = re[k + i + m / 2] * s + im[k + i + m / 2] * c;
                re[k + i + m / 2] = re[k + i] - xr; im[k + i + m / 2] = im[k + i] - xi;
                re[k + i] += xr; im[k + i] += xi;
            }
        }
    }
}

#define FN 4096
/* Welch spectrum of the burst: the peak frequency and the share of the power within 60 Hz of it */
static int spectrum(const float *p, long len, int fs, double *peak, double *near_)
{
    static double re[FN], im[FN], acc[FN / 2 + 1];
    long pos;
    int i, nb = 0, pk = 0;
    double tot = 0.0, nr = 0.0, df = (double)fs / FN;
    for (i = 0; i <= FN / 2; i++) acc[i] = 0.0;
    for (pos = 0; pos + FN <= len || (nb == 0 && pos == 0); pos += FN / 2) {
        for (i = 0; i < FN; i++) { re[i] = pos + i < len ? p[pos + i] * (0.5 - 0.5 * cos(2.0 * PI_ * i / FN)) : 0.0; im[i] = 0.0; }
        fft(re, im, FN);
        for (i = 0; i <= FN / 2; i++) acc[i] += re[i] * re[i] + im[i] * im[i];
        nb++;
        if (pos + FN > len) break;
    }
    for (i = 0; i <= FN / 2; i++) { tot += acc[i]; if (acc[i] > acc[pk]) pk = i; }
    *peak = pk * df;
    for (i = 0; i <= FN / 2; i++) if (fabs(i * df - *peak) <= 60.0) nr += acc[i];
    *near_ = nr / (tot > 1e-12 ? tot : 1e-12);
    return 1;
}

static const char *rmorse(const char *code)
{
    static const char *const T[] = { "A", ".-", "B", "-...", "C", "-.-.", "D", "-..", "E", ".", "F", "..-.", "G", "--.", "H", "....",
        "I", "..", "J", ".---", "K", "-.-", "L", ".-..", "M", "--", "N", "-.", "O", "---", "P", ".--.", "Q", "--.-", "R", ".-.",
        "S", "...", "T", "-", "U", "..-", "V", "...-", "W", ".--", "X", "-..-", "Y", "-.--", "Z", "--..", "0", "-----",
        "1", ".----", "2", "..---", "3", "...--", "4", "....-", "5", ".....", "6", "-....", "7", "--...", "8", "---..",
        "9", "----.", "/", "-..-.", "-", "-....-", "?", "..--..", ".", ".-.-.-", 0 };
    int k;
    for (k = 0; T[k]; k += 2) if (!strcmp(T[k + 1], code)) return T[k];
    return "?";
}

static int cmp_l(const void *a, const void *b) { long x = *(const long *)a, y = *(const long *)b; return x < y ? -1 : x > y; }

#define MAXRUN 4096
static int decode_cw(const float *p, long len, int fs, double tone_hz, char *text, int cap)
{
    static long runs[MAXRUN], marks[MAXRUN], sel[MAXRUN], seql[MAXRUN];
    static unsigned char seqm[MAXRUN];
    double peak, near_, thr, mx = 0.0, q, dot, ds;
    long w = (long)(0.004 * fs), i, j, nr = 0, nm = 0, ns = 0, minmark = (long)(0.015 * fs), run = 0, sq = 0;
    float *env = 0;
    int state, on, prev, code_n = 0, no = 0, nsel = 0;
    char code[16];
    if (len < fs / 4) return 0;
    spectrum(p, len, fs, &peak, &near_);
    if (near_ < 0.7 || (tone_hz > 0 && fabs(peak - tone_hz) > 100.0)) return 0;
    if (fabs(peak - keyup_hz) <= 50.0 && !(tone_hz > 0 && fabs(tone_hz - keyup_hz) <= 50.0)) return 0;
    if (w < 1) w = 1;
    env = (float *)malloc(sizeof(float) * (size_t)len);
    if (!env) return 0;
    env[0] = 0.0f;                                   /* every element is set below; len > 0 */
    {   /* centred moving average of |x| (numpy "same") */
        double s = 0.0;
        long lo = w / 2, k;
        for (k = 0; k < w - lo - 1 && k < len; k++) s += fabs(p[k]);
        for (i = 0; i < len; i++) {
            long add = i + (w - lo - 1), sub = i - lo - 1;
            if (add < len) s += fabs(p[add]);
            if (sub >= 0) s -= fabs(p[sub]);
            env[i] = (float)(s / w);
            if (env[i] > mx) mx = env[i];
        }
    }
    thr = 0.25 * mx;
    state = on = env[0] > thr; prev = on; run = 1;
    for (i = 1; i < len; i++) {
        on = env[i] > thr;
        if (on != prev) { if (nr < MAXRUN) runs[nr++] = run; else { free(env); return 0; } run = 0; prev = on; }
        run++;
    }
    if (nr < MAXRUN) runs[nr++] = run; else { free(env); return 0; }
    free(env);
    for (i = 0; i < nr; i++) if (((i % 2 == 0) == (state != 0)) && runs[i] >= minmark) marks[nm++] = runs[i];
    if (!nm) return 0;
    memcpy(sel, marks, sizeof(long) * (size_t)nm);
    qsort(sel, (size_t)nm, sizeof(long), cmp_l);
    { double f = 0.25 * (double)(nm - 1); long lo = (long)f; q = sel[lo] + (lo + 1 < nm ? (f - lo) * (double)(sel[lo + 1] - sel[lo]) : 0.0); }
    for (i = 0; i < nm; i++) if (0.5 * q <= marks[i] && marks[i] < 2 * q) sel[nsel++] = marks[i];
    if (!nsel) return 0;
    qsort(sel, (size_t)nsel, sizeof(long), cmp_l);
    dot = nsel % 2 ? (double)sel[nsel / 2] : 0.5 * (double)(sel[nsel / 2 - 1] + sel[nsel / 2]);
    for (i = 0; i < nr; i++) {
        long r = runs[i];
        int st = (i % 2 == 0) == (state != 0) ? 1 : 0;      /* this run is a mark */
        if (ns && !st && (double)r < 0.4 * dot && seqm[ns - 1]) seql[ns - 1] += r;
        else if (ns && st && seqm[ns - 1]) seql[ns - 1] += r;
        else if (ns < MAXRUN) { seqm[ns] = (unsigned char)st; seql[ns] = r; ns++; }
    }
    ds = dot;
    code[0] = 0;
    for (j = 0; j < ns; j++) {
        double r = (double)seql[j];
        double lim = (double)minmark > 0.5 * ds ? (double)minmark : 0.5 * ds;
        if (seqm[j] && r < lim) continue;
        if (seqm[j]) { if (code_n < 14) { code[code_n++] = r < 2 * ds ? '.' : '-'; code[code_n] = 0; } }
        else if (code_n && r >= 2 * ds) {
            if (no < cap - 2) text[no++] = rmorse(code)[0];
            code_n = 0; code[0] = 0;
            if (r >= 5 * ds && no < cap - 2) text[no++] = ' ';
        }
    }
    if (code_n && no < cap - 2) text[no++] = rmorse(code)[0];
    while (no > 0 && text[no - 1] == ' ') no--;
    { int s0 = 0; while (s0 < no && text[s0] == ' ') s0++; if (s0) memmove(text, text + s0, (size_t)(no - s0)); no -= s0; }
    text[no] = 0;
    (void)sq;
    return no > 0;
}

int idn_heard(const float *pcm, long n, int fs, double tone_hz, char *text, int cap)
{
    long l0 = (long)(0.02 * fs), ln = (long)(0.06 * fs), k;
    text[0] = 0;
    if (n < fs / 4 || n > (long)(IDN_MAX_BURST_S * fs)) return 0;
    if (l0 + ln <= n) {
        double mr = 0, mi = 0, sr = 0, si = 0, mx = 0, wm = 2.0 * PI_ * 2200.0 / fs, ws = 2.0 * PI_ * 1200.0 / fs;
        for (k = 0; k < ln; k++) {
            double v = pcm[l0 + k];
            mr += v * cos(wm * k); mi -= v * sin(wm * k); sr += v * cos(ws * k); si -= v * sin(ws * k);
            if (fabs(v) > mx) mx = fabs(v);
        }
        if (sqrt(mr * mr + mi * mi) > 4 * sqrt(sr * sr + si * si) && sqrt(mr * mr + mi * mi) > 0.2 * (double)ln * mx) {
            static const double B[3] = { 300.0, 110.0, 600.0 };
            int b;
            for (b = 0; b < 3; b++) if (decode_ascii(pcm, n, fs, B[b], text, cap)) return 1;
        }
    }
    return decode_cw(pcm, n, fs, tone_hz, text, cap) ? 2 : 0;
}

/* one 50 ms block is the key-up tone: Hann-windowed Goertzel at keyup_hz against the block's windowed energy; a pure
   tone on the bin gives 1 */
static int keyup_block(const float *x, int hop, int fs)
{
    double w, c = 2.0 * cos(2.0 * 3.14159265358979323846 * keyup_hz / fs), s0, s1 = 0.0, s2 = 0.0, e = 0.0, p;
    int i;
    for (i = 0; i < hop; i++) {
        double v;
        w = 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * i / (hop - 1));
        v = x[i] * w;
        e += v * v;
        s0 = v + c * s1 - s2; s2 = s1; s1 = s0;
    }
    p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return e > 0.0 && 3.0 * p / (hop * e) > 0.5;
}

long idn_after_keyup(const float *pcm, long n, int fs)
{
    long hop = (long)(0.05 * fs), k = 0, lim = (long)(0.3 * fs);
    if (lim > n) lim = n;
    while (k + hop <= lim && !keyup_block(pcm + k, (int)hop, fs)) k += hop;
    if (k + hop > lim) return 0;
    while (k + hop <= n && keyup_block(pcm + k, (int)hop, fs)) k += hop;
    return k;
}
