/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* fpucheck.c -- the start-up FPU check, see fpucheck.h.  Every input goes through a volatile so the compiler cannot
 * fold the arithmetic at build time, and every result is stored to a volatile double so an x87 judges what a double
 * holds, not its 80-bit register.  Each check takes microseconds on a current CPU and well under a second on an
 * emulated Pentium. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "fpucheck.h"
#include "fftc.h"

#define FFT_N 256
#define DOT_N 2048
#define PI2   6.28318530717958647692

static int injected(const char *inject, const char *name)
{
    size_t n = strlen(name);
    const char *p = inject;
    if (!p) return 0;
    while ((p = strstr(p, name)) != 0) {
        if ((p == inject || p[-1] == ',') && (p[n] == 0 || p[n] == ',')) return 1;
        p += n;
    }
    return 0;
}

static fpc_check *add(fpc_result *r, const char *name)
{
    fpc_check *c = &r->chk[r->n++];
    c->name = name; c->ok = 1; c->detail[0] = 0;
    return c;
}

static double fmax_c89(double a, double b) { return a > b ? a : b; }

static int rel_ok(double got, double want, double tol)
{
    double d = fabs(got - want), m = fabs(want);
    return d <= tol * (m > 1.0 ? m : 1.0);
}

/* the Pentium FDIV flaw and plain division: 4195835 / 3145727 is the classic case, a flawed divider leaves 256 */
static void chk_fdiv(fpc_check *c, const char *inject)
{
    volatile double x = 4195835.0, y = 3145727.0, q, rem, one = 1.0, three = 3.0, t;
    q = x / y;
    rem = x - q * y;
    t = one / three * three;
    if (injected(inject, "fdiv")) rem = 256.0;
    c->ok = fabs(rem) < 1e-6 && rel_ok(q, 1.333820449136241, 1e-15) && t == 1.0;
    sprintf(c->detail, "4195835/3145727 = %.15f, remainder %g, 1/3*3 = %.17g", (double)q, (double)rem, (double)t);
}

/* how many mantissa bits a stored double keeps: 52 on IEEE hardware; an FPU left at single precision keeps 23 */
static int chk_precision(fpc_check *c, const char *inject)
{
    volatile double one = 1.0, e = 1.0, t;
    int bits = 0;
    for (;;) {
        t = one + e * 0.5;
        if (t == one || bits >= 120) break;
        e = e * 0.5;
        bits++;
    }
    if (injected(inject, "precision")) bits = 23;
    c->ok = bits == 52;
    if (bits >= 120) strcpy(c->detail, "1 + e never rounds back to 1: the FPU does not round to nearest");
    else sprintf(c->detail, "%d-bit double mantissa%s", bits, bits < 52 ? ", short accuracy" : bits > 52 ? ", wider than IEEE double" : "");
    return bits;
}

/* round to nearest even: ties go to the even neighbour, 3/4 of an ulp rounds up */
static void chk_rounding(fpc_check *c, const char *inject)
{
    volatile double one = 1.0, ulp = 2.220446049250313e-16, a, b, d, m;
    a = one + ulp * 0.5;
    b = one + ulp * 1.5;
    d = one + ulp * 0.75;
    m = -one - ulp * 0.75;
    if (injected(inject, "rounding")) d = one;
    c->ok = a == 1.0 && b == 1.0 + 2.0 * ulp && d == 1.0 + ulp && m == -1.0 - ulp;
    sprintf(c->detail, "1+ulp/2 %s, 1+1.5ulp %s, 1+0.75ulp %s, -1-0.75ulp %s", a == 1.0 ? "ok" : "wrong",
            b == 1.0 + 2.0 * ulp ? "ok" : "wrong", d == 1.0 + ulp ? "ok" : "wrong", m == -1.0 - ulp ? "ok" : "wrong");
}

/* double <-> integer: C truncation, floor, a sample scaled to 16 bits, the largest int */
static void chk_convert(fpc_check *c, const char *inject)
{
    volatile double a = -2.7, b = 2.9999, s = 0.999, big = 2147483647.0, h = -0.5, back;
    int ia = (int)a, ib = (int)b, is = (int)(s * 32767.0);
    long ibig = (long)big;
    back = (double)ibig;
    if (injected(inject, "convert")) is = 32735;
    c->ok = ia == -2 && ib == 2 && is == 32734 && ibig == 2147483647L && back == big && floor(h) == -1.0 && ceil(h) == 0.0;
    sprintf(c->detail, "(int)-2.7 = %d, (int)2.9999 = %d, 0.999*32767 -> %d, 2^31-1 -> %ld", ia, ib, is, ibig);
}

/* the math library the DSP calls, against correctly rounded values */
static void chk_libm(fpc_check *c, const char *inject)
{
    static const struct { const char *f; double want; } ref[] = {
        { "sin(0.5)", 0.479425538604203 }, { "cos(0.5)", 0.8775825618903728 }, { "sin(1000)", 0.8268795405320025 },
        { "exp(1.5)", 4.4816890703380645 }, { "exp(-20)", 2.061153622438558e-09 }, { "log(10)", 2.302585092994046 },
        { "sqrt(2)", 1.4142135623730951 }, { "atan2(1,2)", 0.4636476090008061 }, { "pow(2,0.5)", 1.4142135623730951 },
        { "tan(1.2)", 2.5721516221263188 }
    };
    volatile double h = 0.5, k = 1000.0, e = 1.5, n = -20.0, ten = 10.0, two = 2.0, one = 1.0, t = 1.2;
    double got[10];
    int i, bad = -1;
    got[0] = sin(h); got[1] = cos(h); got[2] = sin(k); got[3] = exp(e); got[4] = exp(n); got[5] = log(ten);
    got[6] = sqrt(two); got[7] = atan2(one, two); got[8] = pow(two, h); got[9] = tan(t);
    if (injected(inject, "libm")) got[2] = 0.8268;
    for (i = 0; i < 10 && bad < 0; i++)
        if (!(fabs(got[i] - ref[i].want) <= 1e-13 * fabs(ref[i].want))) bad = i;
    c->ok = bad < 0;
    if (bad < 0) strcpy(c->detail, "sin cos exp log sqrt atan2 pow tan within 1e-13");
    else sprintf(c->detail, "%s = %.17g, want %.17g", ref[bad].f, got[bad], ref[bad].want);
}

static unsigned long lcg(unsigned long *s)
{
    *s = (*s * 1103515245UL + 12345UL) & 0xffffffffUL;
    return *s;
}

/* the modem's own FFT: two tones land in their bins, and a noise block survives a forward and inverse transform */
static void chk_fft(fpc_check *c, const char *inject)
{
    static double re[FFT_N], im[FFT_N], x[FFT_N];
    volatile double amp = 0.5;
    unsigned long s = 777;
    double leak = 0.0, err = 0.0, b5, b17;
    int j;
    for (j = 0; j < FFT_N; j++) {
        re[j] = cos(PI2 * 5.0 * j / FFT_N) + amp * sin(PI2 * 17.0 * j / FFT_N);
        im[j] = 0.0;
    }
    fftc_pow2(re, im, FFT_N, 0);
    b5 = re[5]; b17 = im[17];
    for (j = 0; j < FFT_N; j++)
        if (j != 5 && j != 17 && j != FFT_N - 5 && j != FFT_N - 17) leak = fmax_c89(leak, fabs(re[j]) + fabs(im[j]));
    for (j = 0; j < FFT_N; j++) { x[j] = ((double)(lcg(&s) >> 8) / 16777216.0) - 0.5; re[j] = x[j]; im[j] = 0.0; }
    fftc_pow2(re, im, FFT_N, 0);
    fftc_pow2(re, im, FFT_N, 1);
    for (j = 0; j < FFT_N; j++) err = fmax_c89(err, fabs(re[j] / FFT_N - x[j]) + fabs(im[j] / FFT_N));
    if (injected(inject, "fft")) err = 1e-3;
    c->ok = fabs(b5 - FFT_N / 2.0) < 1e-9 && fabs(b17 + FFT_N / 4.0) < 1e-9 && leak < 1e-9 && err < 1e-12;
    sprintf(c->detail, "256-point: tone bins %.12g %.12g, leakage %.2g, round trip error %.2g", b5, b17, leak, err);
}

/* a dot product of 16-bit integers is exact in a double: it must hit the reference and repeat bit for bit */
static void chk_repeat(fpc_check *c, const char *inject)
{
    static double a[DOT_N], b[DOT_N];
    unsigned long s = 12345;
    double d1 = 0.0, d2 = 0.0;
    volatile double v;
    int j;
    for (j = 0; j < DOT_N; j++) a[j] = (double)(long)((lcg(&s) >> 16) & 0xffffUL) - 32768.0;
    for (j = 0; j < DOT_N; j++) b[j] = (double)(long)((lcg(&s) >> 16) & 0xffffUL) - 32768.0;
    for (j = 0; j < DOT_N; j++) { v = a[j] * b[j]; d1 += v; }
    for (j = 0; j < DOT_N; j++) { v = a[j] * b[j]; d2 += v; }
    if (injected(inject, "repeat")) d2 += 1.0;
    c->ok = d1 == -23693248194.0 && d2 == d1;
    sprintf(c->detail, "2048-term dot %.0f then %.0f, want -23693248194", d1, d2);
}

void fpc_run(fpc_result *r, const char *inject)
{
    clock_t t0 = clock();
    int i;
    char *p;
    memset(r, 0, sizeof *r);
    chk_fdiv(add(r, "fdiv"), inject);
    r->mant_bits = chk_precision(add(r, "precision"), inject);
    chk_rounding(add(r, "rounding"), inject);
    chk_convert(add(r, "convert"), inject);
    chk_libm(add(r, "libm"), inject);
    chk_fft(add(r, "fft"), inject);
    chk_repeat(add(r, "repeat"), inject);
    r->ms = (double)(clock() - t0) * 1000.0 / CLOCKS_PER_SEC;
    for (i = 0; i < r->n; i++) r->nbad += !r->chk[i].ok;
    r->ok = r->nbad == 0;
    if (r->ok) {
        sprintf(r->summary, "ok: %d-bit double, fdiv, rounding, convert, libm, fft, repeat in %.1f ms", r->mant_bits, r->ms);
        return;
    }
    strcpy(r->summary, "FAULT:");
    p = r->summary + strlen(r->summary);
    for (i = 0; i < r->n; i++) {
        if (r->chk[i].ok) continue;
        sprintf(p, "%s %s", p[-1] == ':' ? "" : ",", r->chk[i].name);
        p += strlen(p);
        if (!strcmp(r->chk[i].name, "precision")) {
            if (r->mant_bits < 120) sprintf(p, " %d-bit", r->mant_bits);
            else strcpy(p, " not rounding to nearest");
            p += strlen(p);
        }
    }
}
