/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

/* ofdm_rl.h -- RobustLink (repetition-diversity BPSK) frame walk, freestanding C89.
 *
 * Port of RobustLink._walk_bits / _walk_cc / _cc_reestimate / _RLClock and
 * _q_coherence in ../ofdm_modem.py: everything after the acquisition scan
 * (which is ofdm_acq).  Given the sample where the q-keyed preamble starts,
 * walk the frame, combine each payload bit over its carrier group (MRC),
 * decode and return the payload bytes.  Reed-Solomon runs in here too
 * (../../c/rs255.c, byte-compatible with reedsolo), because the coded walk
 * interleaves RS checks with re-estimation passes.
 *
 * Every keyword option of the Python class is supported, defaults included:
 *
 *   track  OFDM_RL_TRACK_RESYNC  H refreshed only on the re-sync symbol
 *          OFDM_RL_TRACK_DD      + decision-directed EMA after every symbol
 *          OFDM_RL_TRACK_CLOCK   H = H0 * exp(j*theta_k*tau), tau from a
 *                                per-symbol coherent timing search over
 *                                +-3 samples and a 2nd-order loop
 *   mrc    OFDM_RL_MRC_WHITE     conj(H) combining
 *          OFDM_RL_MRC_NOISE     conj(H)/sigma2_k, sigma2 from the preamble
 *                                residuals, EMA-tracked, 9-carrier smoothed
 *   fec    OFDM_RL_FEC_RS        header + RS bits uncoded, hard decisions
 *          OFDM_RL_FEC_CC        rate-1/2 K=7 code inside the RS, block
 *                                interleave over 8 symbols, soft Viterbi,
 *                                early header decode, up to 3 re-estimation
 *                                passes when RS rejects the frame
 *
 * acq="wide" needs nothing here: it is ofdm_acq with top_k = n_occupied and
 * the 0.18 gate, plus ofdm_rl_q_coherence(top_k = n_occupied) for the fine
 * search.  The cluster ordering (earliest / strongest first) stays with the
 * caller.
 *
 * CONVOLUTIONAL CODE CONVENTION.  This is NOT ofdm_cxfec's code: the
 * RobustLink register keeps the newest bit at bit 0 (sr = (sr << 1) | b), so
 * its 133/171 pair is ofdm_cxfec's 155/117 (bit-reversed generators, same
 * distance spectrum).  Kept because frames on air already use it, and the
 * early header decode needs an unterminated traceback cxfec does not have.
 *
 * MEMORY.  The coded walk keeps every payload symbol's spectrum for the
 * re-estimation passes, so the workspace scales with the largest frame:
 * `max_payload` bytes (a header announcing more is rejected, where the Python
 * reference accepts up to 4096).  Roughly 3 * n_sym * n_occupied * 16 bytes;
 * ~1.3 MB per 100 symbols at 734 carriers.  The uncoded walk needs no
 * per-symbol storage.
 *
 * PRECISION.  The FFT runs in ofdm_real (float under -DOFDM_ACQ_F32), every
 * thing after it in double.  Not bit-identical to numpy (summation order,
 * the clock search's recursive phasors), so the equivalence harness grades
 * decoded payloads and EVM, not bits of the soft values.
 *
 * Contract: no malloc, no stdio, no globals, one caller-owned workspace.
 */
#ifndef OFDM_RL_H
#define OFDM_RL_H
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OFDM_RL_TRACK_RESYNC 0
#define OFDM_RL_TRACK_DD     1
#define OFDM_RL_TRACK_CLOCK  2
#define OFDM_RL_FEC_RS       0
#define OFDM_RL_FEC_CC       1
#define OFDM_RL_MRC_WHITE    0
#define OFDM_RL_MRC_NOISE    1

/* Return codes of ofdm_rl_walk (>= 0 is the payload length). */
#define OFDM_RL_EARGS    (-1)  /* bad arguments                              */
#define OFDM_RL_ENOFRAME (-2)  /* preamble off the capture, header invalid,
                                * or the capture ends before the frame does */
#define OFDM_RL_ERS      (-3)  /* walked the whole frame, RS rejected it     */
#define OFDM_RL_ECAP     (-4)  /* out_cap smaller than the payload           */
#define OFDM_RL_EBIG     (-5)  /* header announces more than max_payload     */

typedef struct {
    double evm_pct;      /* over every walked payload bit; < 0 if none      */
    double margin_min;   /* smallest |decision| (uncoded walk only)         */
    double coherence;    /* not set by the walk: the caller's fine search   */
    int    n_bits;       /* payload bits (coded bits for cc) walked         */
    int    n_sym;        /* payload symbols walked                          */
    int    plen;         /* header length field, 0 if never read            */
    int    cc_iters;     /* re-estimation passes used (cc), -1 otherwise    */
} ofdm_rl_stats;

typedef struct ofdm_rl ofdm_rl;

/* Bytes of caller memory for this geometry.  0 for arguments init rejects.
 * max_payload only matters for fec = OFDM_RL_FEC_CC. */
size_t ofdm_rl_workspace(int n_fft, int n_occupied, int ecc_bytes,
                         int n_groups, int fec, int max_payload);

/* Carves `mem` (8-byte aligned).  known_re/im: the n_occupied-carrier PN
 * pattern (RobustLink.known), COPIED.  sym_seed: the payload sign PRBS seed
 * (_SEED_RL_PN).  Returns 0, -1 bad args, -2 memlen too small, -3 FFT or RS
 * init failed. */
int ofdm_rl_init(ofdm_rl **r, void *mem, size_t memlen,
                 int n_fft, int cp_len, int bin_lo, int n_occupied,
                 const double *known_re, const double *known_im,
                 unsigned sym_seed, int ecc_bytes, int n_groups,
                 int track, int fec, int mrc, int max_payload);

/* Change the payload grouping of an initialised handle (RobustLink.decode
 * tries several at one lock).  1 <= n_groups <= the n_groups given to init
 * when fec is CC (the workspace was sized for it); any G for RS.  Returns 0
 * or -1. */
int ofdm_rl_set_groups(ofdm_rl *r, int n_groups);

/* Walk the frame whose q-preamble starts at sample `best` of rx[n].
 * Returns the payload length (bytes written to out) or an OFDM_RL_E* code.
 * `st` (may be NULL) is filled whenever the walk got as far as the payload,
 * success or not, like RobustLink.last_stats. */
int ofdm_rl_walk(ofdm_rl *r, const double *rx, int n, int best,
                 unsigned char *out, int out_cap, ofdm_rl_stats *st);

/* Per-group telemetry of the last walk, G entries: EVM in % (-1 for a group
 * with no bits; uncoded walk only) and the acquisition-time MRC weight sum
 * in dB relative to the strongest group. */
int ofdm_rl_group_stats(const ofdm_rl *r, double *evm_pct, double *pow_db,
                        int cap);

/* Sign-matched coherence of the preamble block at `start` averaged over the
 * top_k strongest carriers (RobustLink._q_coherence).  0.0 if the block runs
 * off the capture. */
double ofdm_rl_q_coherence(ofdm_rl *r, const double *rx, int n, int start,
                           int top_k);

/* Transmit side: the payload's bits exactly as RobustLink.encode lays them
 * on the symbols -- [len u16 BE][RS(payload)] bits, conv-coded and block
 * interleaved for CC, zero-padded to whole symbols -- in symbol-major order
 * (bit of symbol s, group g at s*G + g).  The caller applies the sign
 * (1-2b)*pn and the carriers.  Returns the bit count (n_sym * G), or -1 bad
 * args / -2 out_cap too small. */
long ofdm_rl_frame_bits(ofdm_rl *r, const unsigned char *payload, int len,
                        unsigned char *out, long out_cap);

#ifdef __cplusplus
}
#endif
#endif
