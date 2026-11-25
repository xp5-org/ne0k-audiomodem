/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* nprng.c -- numpy default_rng in C89, see nprng.h */
#include <stdlib.h>
#include "nprng.h"

#define M32 0xffffffffUL

/* SeedSequence (numpy/random/bit_generator.pyx), pool size 4 */
#define INIT_A 0x43b0d7e5UL
#define MULT_A 0x931e8875UL
#define INIT_B 0x8b51f9ddUL
#define MULT_B 0x58f38dedUL
#define MIX_L  0xca01f9ddUL
#define MIX_R  0x4973f715UL

static unsigned long mul32(unsigned long a, unsigned long b)    /* (a * b) mod 2^32 */
{
    unsigned long al = a & 0xffffUL, ah = (a >> 16) & 0xffffUL, bl = b & 0xffffUL, bh = (b >> 16) & 0xffffUL;
    return (al * bl + (((al * bh + ah * bl) & 0xffffUL) << 16)) & M32;
}

static unsigned long hashmix(unsigned long v, unsigned long *hc)
{
    v = (v ^ *hc) & M32;
    *hc = mul32(*hc, MULT_A);
    v = mul32(v, *hc);
    return (v ^ (v >> 16)) & M32;
}

static unsigned long mix(unsigned long x, unsigned long y)
{
    unsigned long r = (mul32(MIX_L, x) - mul32(MIX_R, y)) & M32;
    return (r ^ (r >> 16)) & M32;
}

/* 128-bit helpers on 4 little-endian 32-bit limbs */
static void add128(unsigned long *a, const unsigned long *b)
{
    unsigned long c = 0, s;
    int i;
    for (i = 0; i < 4; i++) {
        s = (a[i] + b[i]) & M32;
        s = (s + c) & M32;
        c = (s < a[i] || (c && s == a[i])) ? 1UL : 0UL;
        a[i] = s;
    }
}

static void mul128(unsigned long *a, const unsigned long *b)   /* a = a * b mod 2^128 */
{
    unsigned long x[8], y[8];
    int i, j;
    for (i = 0; i < 4; i++) { x[2 * i] = a[i] & 0xffffUL; x[2 * i + 1] = (a[i] >> 16) & 0xffffUL;
                              y[2 * i] = b[i] & 0xffffUL; y[2 * i + 1] = (b[i] >> 16) & 0xffffUL; }
    {
        unsigned long acc[9];
        for (i = 0; i < 9; i++) acc[i] = 0;
        for (i = 0; i < 8; i++) {                 /* 16-bit digits; products < 2^32, sums carried each column */
            unsigned long carry = 0;
            for (j = 0; i + j < 8; j++) {
                unsigned long t = x[i] * y[j] + acc[i + j] + carry;   /* < 2^32 + 2^17: fits in 33 bits ... */
                acc[i + j] = t & 0xffffUL;
                carry = t >> 16;
            }
        }
        for (i = 0; i < 4; i++) a[i] = (acc[2 * i] | (acc[2 * i + 1] << 16)) & M32;
    }
}

static const unsigned long PCG_MULT[4] = { 0x9fccf645UL, 0x4385df64UL, 0x1fc65da4UL, 0x2360ed05UL };

static void step(nprng *r)
{
    mul128(r->st, PCG_MULT);
    add128(r->st, r->inc);
}

void npr_seed(nprng *r, unsigned long seed)
{
    unsigned long pool[4], hc = INIT_A, w[8], s[4];
    int i, d;
    for (i = 0; i < 4; i++) pool[i] = hashmix(i == 0 ? (seed & M32) : 0UL, &hc);
    for (i = 0; i < 4; i++)
        for (d = 0; d < 4; d++)
            if (i != d) pool[d] = mix(pool[d], hashmix(pool[i], &hc));
    hc = INIT_B;
    for (i = 0; i < 8; i++) {                     /* generate_state(4, uint64): 8 words, pairs little-endian */
        unsigned long v = (pool[i % 4] ^ hc) & M32;
        hc = mul32(hc, MULT_B);
        v = mul32(v, hc);
        w[i] = (v ^ (v >> 16)) & M32;
    }
    /* val[0..3] = (w1:w0) (w3:w2) (w5:w4) (w7:w6); initstate = val[0] << 64 | val[1], initseq = val[2] << 64 | val[3] */
    s[0] = w[2]; s[1] = w[3]; s[2] = w[0]; s[3] = w[1];
    r->inc[0] = ((w[6] << 1) | 1UL) & M32;
    r->inc[1] = ((w[7] << 1) | (w[6] >> 31)) & M32;
    r->inc[2] = ((w[4] << 1) | (w[7] >> 31)) & M32;
    r->inc[3] = ((w[5] << 1) | (w[4] >> 31)) & M32;
    for (i = 0; i < 4; i++) r->st[i] = 0;
    step(r);
    add128(r->st, s);
    step(r);
    r->has32 = 0; r->hold32 = 0;
}

void npr_next64(nprng *r, unsigned long *hi, unsigned long *lo)
{
    unsigned long xh, xl, rot;
    step(r);
    xh = r->st[3] ^ r->st[1];                    /* (state >> 64) ^ state, as two 32-bit halves */
    xl = r->st[2] ^ r->st[0];
    rot = (r->st[3] >> 26) & 63;                  /* state >> 122 */
    if (rot >= 32) { unsigned long t = xh; xh = xl; xl = t; rot -= 32; }
    if (rot) {
        unsigned long nh = ((xh >> rot) | (xl << (32 - rot))) & M32;
        unsigned long nl = ((xl >> rot) | (xh << (32 - rot))) & M32;
        xh = nh; xl = nl;
    }
    *hi = xh; *lo = xl;
}

unsigned long npr_next32(nprng *r)
{
    unsigned long hi, lo;
    if (r->has32) { r->has32 = 0; return r->hold32; }
    npr_next64(r, &hi, &lo);
    r->has32 = 1; r->hold32 = hi;
    return lo;
}

double npr_random(nprng *r)
{
    unsigned long hi, lo;
    npr_next64(r, &hi, &lo);
    /* (next >> 11) * 2^-53 */
    return ((double)(hi >> 11) * 4294967296.0 + (double)(((hi & 0x7ffUL) << 21) | (lo >> 11))) * (1.0 / 9007199254740992.0);
}

/* 32 x 32 -> 64 bit product as two 32-bit halves */
static void mul64(unsigned long a, unsigned long b, unsigned long *hi, unsigned long *lo)
{
    unsigned long al = a & 0xffffUL, ah = (a >> 16) & 0xffffUL, bl = b & 0xffffUL, bh = (b >> 16) & 0xffffUL;
    unsigned long ll = al * bl, lh = al * bh, hl = ah * bl, hh = ah * bh, mid, c;
    mid = (lh & 0xffffUL) + (hl & 0xffffUL) + (ll >> 16);
    *lo = ((ll & 0xffffUL) | ((mid & 0xffffUL) << 16)) & M32;
    c = mid >> 16;
    *hi = (hh + (lh >> 16) + (hl >> 16) + c) & M32;
}

unsigned long npr_bounded(nprng *r, unsigned long rng)
{
    unsigned long excl = (rng + 1) & M32, hi, lo, thr;
    if (rng == 0) return 0;
    if (excl == 0) return npr_next32(r);
    mul64(npr_next32(r), excl, &hi, &lo);
    if (lo < excl) {
        thr = ((M32 - rng) & M32) % excl;
        while (lo < thr) mul64(npr_next32(r), excl, &hi, &lo);
    }
    return hi;
}

int npr_choice_mask(nprng *r, long n, long k, unsigned char *pick)
{
    long j;
    if (k > n || k < 0 || n > 10000) return -1;   /* numpy takes another path above 10000 */
    for (j = 0; j < n; j++) pick[j] = 0;
    for (j = n - k; j < n; j++) {                 /* Floyd: draw 0..j, take j when the draw is already taken */
        long v = (long)npr_bounded(r, (unsigned long)j);
        pick[pick[v] ? j : v] = 1;
    }
    return 0;
}
