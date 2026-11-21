/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

#include "ofdm_fft.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static size_t align8(size_t v) { return (v + 7u) & ~(size_t)7u; }

/* Must stay the term-for-term sum of the bumps ofdm_fft_init performs, in the
 * same order.  Edit the two together. */
size_t ofdm_fft_workspace(int n)
{
    int h;
    if (n < 4 || (n & (n - 1)) != 0) return 0;
    h = n / 2;
    return align8((size_t)(h / 2) * sizeof(ofdm_cpx))    /* tw_h */
         + align8((size_t)h       * sizeof(ofdm_cpx))    /* tw_n */
         + align8((size_t)h       * sizeof(ofdm_cpx))    /* z    */
         + align8((size_t)h       * sizeof(int));        /* rev  */
}

int ofdm_fft_init(ofdm_fft *f, int n, void *mem, size_t memlen)
{
    int h, i;
    unsigned char *p = (unsigned char *)mem;
    if (!f || !mem) return -1;
    if (n < 4 || (n & (n - 1)) != 0) return -1;      /* power of two only */
    if (memlen < ofdm_fft_workspace(n)) return -2;
    h = n / 2;

    f->n = n; f->h = h;
    f->tw_h = (ofdm_cpx *)p; p += align8((size_t)(h / 2) * sizeof(ofdm_cpx));
    f->tw_n = (ofdm_cpx *)p; p += align8((size_t)h       * sizeof(ofdm_cpx));
    f->z    = (ofdm_cpx *)p; p += align8((size_t)h       * sizeof(ofdm_cpx));
    f->rev  = (int      *)p;
    {
        int j = 0;                                   /* same walk cfft did */
        f->rev[0] = 0;
        for (i = 1; i < h; i++) {
            int bit = h >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            f->rev[i] = j;
        }
    }

    /* Twiddles are generated in double regardless of ofdm_real: this is a
     * one-time init cost, and a float32 build wants accurate twiddles rounded
     * once, not twiddles computed in float32. */
    for (i = 0; i < h / 2; i++) {                    /* e^{-2*pi*i*j/h} */
        double a = -2.0 * M_PI * (double)i / (double)h;
        f->tw_h[i].re = (ofdm_real)cos(a);
        f->tw_h[i].im = (ofdm_real)sin(a);
    }
    for (i = 0; i < h; i++) {                        /* e^{-2*pi*i*k/n} */
        double a = -2.0 * M_PI * (double)i / (double)n;
        f->tw_n[i].re = (ofdm_real)cos(a);
        f->tw_n[i].im = (ofdm_real)sin(a);
    }
    return 0;
}

/* In-place iterative radix-2 DIT. sign<0 forward, sign>0 inverse (unscaled).
 *
 * Twiddle-outer loop order: each twiddle is loaded (and conjugated for the
 * inverse) once per stage rather than once per butterfly.  Twiddle index 0 is
 * exactly (1, -0), so those butterflies -- the whole first stage and the first
 * of every group after it -- skip the multiply.  Every butterfly still does the
 * same arithmetic on the same inputs as the plain triple loop, so the output is
 * bit-identical to it (up to the sign of an exact zero); the regressions that
 * grade the H row bit-exact against numpy see no change.  Twiddle n/4 is NOT
 * special-cased: cos(-pi/2) rounds to 6e-17, not 0, so (0,-1) would not be. */
static void cfft(ofdm_cpx *a, int n, const ofdm_cpx *tw, const int *rev,
                 int sign)
{
    int i, j, len, k;
    if (rev) {                                       /* bit reversal */
        for (i = 1; i < n; i++) {
            j = rev[i];
            if (i < j) { ofdm_cpx t = a[i]; a[i] = a[j]; a[j] = t; }
        }
    } else {
        for (i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) { ofdm_cpx t = a[i]; a[i] = a[j]; a[j] = t; }
        }
    }
    for (i = 0; i < n; i += 2) {                     /* len 2: w = 1 */
        ofdm_cpx u = a[i], b = a[i + 1];
        a[i].re     = u.re + b.re;  a[i].im     = u.im + b.im;
        a[i + 1].re = u.re - b.re;  a[i + 1].im = u.im - b.im;
    }
    for (len = 4; len <= n; len <<= 1) {
        int half = len >> 1, step = n / len;
        for (i = 0; i < n; i += len) {               /* k = 0: w = 1 */
            ofdm_cpx u = a[i], b = a[i + half];
            a[i].re        = u.re + b.re;  a[i].im        = u.im + b.im;
            a[i + half].re = u.re - b.re;  a[i + half].im = u.im - b.im;
        }
        for (k = 1; k < half; k++) {
            ofdm_real wr = tw[(size_t)k * step].re;
            ofdm_real wi = sign > 0 ? -tw[(size_t)k * step].im
                                    :  tw[(size_t)k * step].im;
            ofdm_cpx *p = a + k, *q = a + k + half, *e = a + n;
            for (; p < e; p += len, q += len) {
                ofdm_real vr = q->re * wr - q->im * wi;
                ofdm_real vi = q->re * wi + q->im * wr;
                ofdm_real ur = p->re, ui = p->im;
                p->re = ur + vr;  p->im = ui + vi;
                q->re = ur - vr;  q->im = ui - vi;
            }
        }
    }
}

void ofdm_rfft(ofdm_fft *f, const ofdm_real *x, ofdm_cpx *X)
{
    int h = f->h, k;
    ofdm_cpx *z = f->z;
    for (k = 0; k < h; k++) { z[k].re = x[2 * k]; z[k].im = x[2 * k + 1]; }
    cfft(z, h, f->tw_h, f->rev, -1);

    X[0].re = z[0].re + z[0].im;  X[0].im = (ofdm_real)0;
    X[h].re = z[0].re - z[0].im;  X[h].im = (ofdm_real)0;
    /* Bins k and h-k read the same two z values, and their even/odd parts
     * are the same four numbers up to sign: er, orr are shared and ei, oi flip
     * (a-b == -(b-a) and x-(-y) == x+y are exact in IEEE), so each pair is
     * unpacked once.  Bit-identical to the one-bin-at-a-time loop. */
    for (k = 1; 2 * k <= h; k++) {
        int m = h - k;
        ofdm_cpx zk = z[k], zm = z[m];
        /* Ze = (zk + conj(zm))/2 ; Zo = (zk - conj(zm))/(2i) */
        ofdm_real er  = (ofdm_real)0.5 * (zk.re + zm.re);
        ofdm_real ei  = (ofdm_real)0.5 * (zk.im - zm.im);
        ofdm_real orr = (ofdm_real)0.5 * (zk.im + zm.im);
        ofdm_real oi  = (ofdm_real)-0.5 * (zk.re - zm.re);
        ofdm_cpx  w   = f->tw_n[k];
        X[k].re = er + (orr * w.re - oi * w.im);
        X[k].im = ei + (orr * w.im + oi * w.re);
        if (m != k) {
            w = f->tw_n[m];
            X[m].re =  er + (orr * w.re + oi * w.im);
            X[m].im = -ei + (orr * w.im - oi * w.re);
        }
    }
}

void ofdm_irfft(ofdm_fft *f, const ofdm_cpx *X, ofdm_real *x)
{
    int h = f->h, k;
    ofdm_cpx *z = f->z;
    ofdm_real s = (ofdm_real)1 / (ofdm_real)h;
    /* k and h-k paired as in ofdm_rfft (k = 0 pairs with X[h] and stands
     * alone): er, di shared, ei, dr flip sign.  Bit-identical. */
    for (k = 0; 2 * k <= h; k++) {
        int m = h - k;
        ofdm_cpx xk = X[k], xm = X[m];
        ofdm_real er = (ofdm_real)0.5 * (xk.re + xm.re);
        ofdm_real ei = (ofdm_real)0.5 * (xk.im - xm.im);
        ofdm_real dr = (ofdm_real)0.5 * (xk.re - xm.re);
        ofdm_real di = (ofdm_real)0.5 * (xk.im + xm.im);
        /* Zo = (Xk - conj(Xm))/2 * e^{+2*pi*i*k/n} ; conj twiddle for inverse */
        ofdm_cpx  w  = f->tw_n[k];
        ofdm_real orr = dr * w.re + di * w.im;
        ofdm_real oi  = di * w.re - dr * w.im;
        z[k].re = er - oi;      /* Ze + i*Zo */
        z[k].im = ei + orr;
        if (k != 0 && m != k) {
            w   = f->tw_n[m];
            orr = di * w.im - dr * w.re;
            oi  = di * w.re + dr * w.im;
            z[m].re =  er - oi;
            z[m].im = -ei + orr;
        }
    }
    cfft(z, h, f->tw_h, f->rev, +1);
    for (k = 0; k < h; k++) {
        x[2 * k]     = z[k].re * s;
        x[2 * k + 1] = z[k].im * s;
    }
}

/* ------------------------------------------------- full complex transform */

size_t ofdm_cfft_workspace(int n)
{
    if (n < 4 || (n & (n - 1)) != 0) return 0;
    return align8((size_t)(n / 2) * sizeof(ofdm_cpx));
}

int ofdm_cfft_init(ofdm_cfft *f, int n, void *mem, size_t memlen)
{
    int i;
    if (!f || !mem) return -1;
    if (n < 4 || (n & (n - 1)) != 0) return -1;
    if (memlen < ofdm_cfft_workspace(n)) return -2;
    f->n  = n;
    f->tw = (ofdm_cpx *)mem;
    for (i = 0; i < n / 2; i++) {                    /* e^{-2*pi*i*k/n}, in double */
        double a = -2.0 * M_PI * (double)i / (double)n;
        f->tw[i].re = (ofdm_real)cos(a);
        f->tw[i].im = (ofdm_real)sin(a);
    }
    return 0;
}

void ofdm_cfft_fwd(const ofdm_cfft *f, ofdm_cpx *a)
{
    cfft(a, f->n, f->tw, 0, -1);
}

void ofdm_cfft_inv(const ofdm_cfft *f, ofdm_cpx *a)
{
    int k;
    ofdm_real s = (ofdm_real)1 / (ofdm_real)f->n;
    cfft(a, f->n, f->tw, 0, +1);
    for (k = 0; k < f->n; k++) {
        a[k].re *= s;
        a[k].im *= s;
    }
}
