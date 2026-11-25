/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* nprng.h -- numpy's default_rng(seed) in C89: SeedSequence + PCG64, random() and the bounded integer draw
 * Generator.choice(replace=False) uses.  The Qt app builds some signals from numpy's generator with a
 * fixed seed (calibrate.py's probe: which grid slots carry tones, their phases); a c89 node must build the same
 * samples so either app can measure the other's probe.  128-bit state in 32-bit limbs: no long long. */
#ifndef NE0K_NPRNG_H
#define NE0K_NPRNG_H

typedef struct {
    unsigned long st[4], inc[4];      /* little-endian 32-bit limbs of the 128-bit state and increment */
    int has32;
    unsigned long hold32;             /* the high half of the last 64-bit draw, served by the next next32 */
} nprng;

void   npr_seed(nprng *r, unsigned long seed);          /* np.random.default_rng(seed), seed < 2^32 */
void   npr_next64(nprng *r, unsigned long *hi, unsigned long *lo);
unsigned long npr_next32(nprng *r);
double npr_random(nprng *r);                            /* Generator.random() */
unsigned long npr_bounded(nprng *r, unsigned long rng); /* uniform 0..rng (numpy random_bounded_uint64, Lemire) */
/* Generator.choice(n, k, replace=False) as a set: pick[i] = 1 for the k chosen of 0..n-1 (numpy 2.x: Floyd's
   algorithm on Lemire draws, n <= 10000; the order numpy then shuffles them into is not kept) */
int    npr_choice_mask(nprng *r, long n, long k, unsigned char *pick);

#endif
