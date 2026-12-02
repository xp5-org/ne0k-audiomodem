/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

#include "ofdm_cxfec.h"
#if defined(__SSE2__) && !defined(OFDM_NO_SIMD)
#include <emmintrin.h>
#define CXFEC_SSE 1
#endif

#define G0 0133u
#define G1 0171u
#define NST 64

static int parity7(unsigned v)
{
    v &= 0x7Fu;
    v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return (int)(v & 1u);
}

/* Puncture pattern: per trellis step within the period, which of (c0, c1) go out. */
static int period_of(int fec)
{
    return fec == OFDM_CXFEC_R23 ? 2 : fec == OFDM_CXFEC_R34 ? 3 : 1;
}

static void keep_of(int fec, long j, int *k0, int *k1)
{
    int p = (int)(j % period_of(fec));
    *k0 = 1; *k1 = 1;
    if (fec == OFDM_CXFEC_R23 && p == 1) *k1 = 0;
    if (fec == OFDM_CXFEC_R34) {
        if (p == 1) *k1 = 0;
        if (p == 2) *k0 = 0;
    }
}

int ofdm_cxfec_valid(int fec)
{
    return fec >= OFDM_CXFEC_NONE && fec <= OFDM_CXFEC_R34;
}

long ofdm_cxfec_coded_bits(int fec, long n_info)
{
    long steps, j, n = 0;
    int  k0, k1;
    if (!ofdm_cxfec_valid(fec) || fec == OFDM_CXFEC_NONE || n_info < 0) return -1;
    steps = n_info + OFDM_CXFEC_TAIL;
    for (j = 0; j < period_of(fec) && j < steps; j++) {   /* whole periods + rest */
        keep_of(fec, j, &k0, &k1);
        n += (long)(k0 + k1) * ((steps - j + period_of(fec) - 1) / period_of(fec));
    }
    return n;
}

long ofdm_cxfec_coded_index(int fec, long j)
{
    long per = period_of(fec), m = j / per, p = j % per;
    if (fec == OFDM_CXFEC_R12) return 2 * j;
    if (fec == OFDM_CXFEC_R23) return 3 * m + (p ? 2 : 0);
    if (fec == OFDM_CXFEC_R34) return 4 * m + (p == 0 ? 0 : p == 1 ? 2 : 3);
    return -1;
}

static long gcd_l(long a, long b)
{
    while (b) { long t = a % b; a = b; b = t; }
    return a;
}

long ofdm_cxfec_perm_step(long n_coded, int bps)
{
    long p;
    if (n_coded < 2) return 1;
    p = (long)bps + bps / 3 + 1;
    p %= n_coded;
    if (p < 1) p = 1;
    while (gcd_l(p, n_coded) != 1) p = (p + 1) % n_coded ? (p + 1) % n_coded : 1;
    return p;
}

long ofdm_cxfec_encode(int fec, const unsigned char *info, long n_info,
                       unsigned char *coded)
{
    long j, n = 0, steps;
    unsigned st = 0, reg;
    int  k0, k1;
    if (!coded || (!info && n_info > 0) || fec == OFDM_CXFEC_NONE || !ofdm_cxfec_valid(fec))
        return -1;
    steps = n_info + OFDM_CXFEC_TAIL;
    for (j = 0; j < steps; j++) {
        unsigned u = j < n_info ? (unsigned)(info[j] & 1u) : 0u;
        reg = (u << 6) | st;
        keep_of(fec, j, &k0, &k1);
        if (k0) coded[n++] = (unsigned char)parity7(reg & G0);
        if (k1) coded[n++] = (unsigned char)parity7(reg & G1);
        st = reg >> 1;
    }
    return n;
}

/* work: path metrics 2 x NST floats, decisions (steps x 64 bits) as 2 unsigned
 * long words of 32 bits each per step. */
static size_t al8(size_t v) { return (v + 7u) & ~(size_t)7u; }

size_t ofdm_cxfec_workspace(long n_info)
{
    if (n_info < 0) return 0;
    return al8(2 * NST * sizeof(float))
         + al8((size_t)(n_info + OFDM_CXFEC_TAIL) * 2 * sizeof(unsigned long));
}

int ofdm_cxfec_decode(int fec, const float *llr, long n_info,
                      unsigned char *info, void *work, size_t worklen)
{
    float *pm, *nm;
    unsigned long *dec;
    long   steps, j, ci = 0;
    int    s, k0, k1;
    unsigned char *p = (unsigned char *)work;
    unsigned char out0[NST], out1[NST];
#ifndef CXFEC_SSE
    unsigned char bi[NST];
#endif
    int    per, ph;
#ifdef CXFEC_SSE
    float  sga0[32], sga1[32], sgb0[32], sgb1[32];   /* +-1: the branch signs of states 2i and 2i+1 */
#endif

    if (!llr || !info || !work || fec == OFDM_CXFEC_NONE || !ofdm_cxfec_valid(fec) || n_info < 0)
        return -1;
    if (worklen < ofdm_cxfec_workspace(n_info)) return -2;
    steps = n_info + OFDM_CXFEC_TAIL;
    pm  = (float *)p;            p += al8(2 * NST * sizeof(float));
    nm  = pm + NST;
    dec = (unsigned long *)p;

    /* expected outputs for input 0 from each state; input 1 flips both, since both generators include the newest
     * bit, so its branch metric is the exact negation */
    for (s = 0; s < NST; s++) {
        unsigned reg = (unsigned)s;                     /* u = 0 */
        out0[s] = (unsigned char)parity7(reg & G0);
        out1[s] = (unsigned char)parity7(reg & G1);
#ifndef CXFEC_SSE
        bi[s] = (unsigned char)(out0[s] << 1 | out1[s]);
#endif
    }
    for (s = 0; s < NST; s++) pm[s] = s == 0 ? 0.0f : -1e30f;
    per = period_of(fec);
#ifdef CXFEC_SSE
    for (s = 0; s < 32; s++) {
        sga0[s] = out0[2 * s] ? -1.0f : 1.0f; sga1[s] = out1[2 * s] ? -1.0f : 1.0f;
        sgb0[s] = out0[2 * s + 1] ? -1.0f : 1.0f; sgb1[s] = out1[2 * s + 1] ? -1.0f : 1.0f;
    }
#endif

    for (j = 0, ph = 0; j < steps; j++) {
        float l0 = 0.0f, l1 = 0.0f, mx = -3e38f;
#ifndef CXFEC_SSE
        float bm4[4];
#endif
        unsigned long d0 = 0, d1 = 0;
        int i;
        k0 = 1; k1 = 1;                                 /* keep_of, in line */
        if (fec == OFDM_CXFEC_R23 && ph == 1) k1 = 0;
        if (fec == OFDM_CXFEC_R34) { if (ph == 1) k1 = 0; if (ph == 2) k0 = 0; }
        if (++ph == per) ph = 0;
        if (k0) l0 = llr[ci++];
        if (k1) l1 = llr[ci++];
#ifdef CXFEC_SSE
        /* four butterflies a vector, the same single-precision adds and compares as the scalar loop: a sign times an
           LLR is exact, so the branch metrics are the same floats as bm4's */
        {
            __m128 L0 = _mm_set1_ps(l0), L1 = _mm_set1_ps(l1), vmx = _mm_set1_ps(-3e38f);
            for (i = 0; i < 32; i += 4) {
                __m128 lo = _mm_loadu_ps(pm + 2 * i), hi = _mm_loadu_ps(pm + 2 * i + 4);
                __m128 pe = _mm_shuffle_ps(lo, hi, _MM_SHUFFLE(2, 0, 2, 0)), po = _mm_shuffle_ps(lo, hi, _MM_SHUFFLE(3, 1, 3, 1));
                __m128 ba = _mm_add_ps(_mm_mul_ps(_mm_loadu_ps(sga0 + i), L0), _mm_mul_ps(_mm_loadu_ps(sga1 + i), L1));
                __m128 bb = _mm_add_ps(_mm_mul_ps(_mm_loadu_ps(sgb0 + i), L0), _mm_mul_ps(_mm_loadu_ps(sgb1 + i), L1));
                __m128 sg = _mm_set1_ps(-0.0f);                     /* xor with it is the exact negation */
                __m128 ma = _mm_add_ps(pe, ba), mb = _mm_add_ps(po, bb);
                __m128 na = _mm_add_ps(pe, _mm_xor_ps(ba, sg)), nb = _mm_add_ps(po, _mm_xor_ps(bb, sg));
                __m128 t0 = _mm_cmpgt_ps(mb, ma), t1 = _mm_cmpgt_ps(nb, na);
                __m128 v0 = _mm_or_ps(_mm_and_ps(t0, mb), _mm_andnot_ps(t0, ma));
                __m128 v1 = _mm_or_ps(_mm_and_ps(t1, nb), _mm_andnot_ps(t1, na));
                _mm_storeu_ps(nm + i, v0); _mm_storeu_ps(nm + 32 + i, v1);
                d0 |= (unsigned long)_mm_movemask_ps(t0) << i; d1 |= (unsigned long)_mm_movemask_ps(t1) << i;
                vmx = _mm_max_ps(vmx, _mm_max_ps(v0, v1));
            }
            {
                float m4[4];
                _mm_storeu_ps(m4, vmx);
                mx = m4[0]; for (i = 1; i < 4; i++) if (m4[i] > mx) mx = m4[i];
            }
        }
#else
        bm4[0] = l0 + l1; bm4[1] = l0 + -l1; bm4[2] = -l0 + l1; bm4[3] = -l0 + -l1;
        /* butterflies: states 2i and 2i+1 lead to i with input 0 and to i+32 with input 1 */
        for (i = 0; i < 32; i++) {
            int sa = i << 1, sb = sa | 1;
            float ba = bm4[bi[sa]], bb = bm4[bi[sb]], ma, mb, na, nb;
            unsigned long t0, t1;
            ma = pm[sa] + ba; mb = pm[sb] + bb;
            na = pm[sa] + -ba; nb = pm[sb] + -bb;
            t0 = mb > ma; t1 = nb > na;
            nm[i] = t0 ? mb : ma;
            nm[i + 32] = t1 ? nb : na;
            d0 |= t0 << i; d1 |= t1 << i;
        }
        for (s = 0; s < NST; s++) mx = nm[s] > mx ? nm[s] : mx;
#endif
        dec[2 * j] = d0; dec[2 * j + 1] = d1;
        { float *t = pm; pm = nm; nm = t; }
        for (s = 0; s < NST; s++) pm[s] -= mx;          /* renormalise */
    }
    /* traceback from state 0 (terminated) */
    s = 0;
    for (j = steps - 1; j >= 0; j--) {
        unsigned long w = s < 32 ? dec[2 * j] : dec[2 * j + 1];
        int b = (int)((w >> (s < 32 ? s : s - 32)) & 1ul);
        int u = s >> 5;
        if (j < n_info) info[j] = (unsigned char)u;
        s = ((s & 31) << 1) | b;
    }
    return 0;
}
