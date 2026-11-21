/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

#include "ofdm_sync.h"
#include "ofdm_fft.h"
#include <math.h>

/* REFINE BY FFT.  ofdm_sync_refine correlates the known preamble at every
 * start within +-cp_len of a candidate: (2*cp_len+1) * symbol_samples
 * multiply-adds done directly, which grows as n_fft^2 and was 85% of a whole
 * frame decode at n_fft 1024 (~660K MACs per candidate, ~7 candidates per
 * frame because the metric also fires on data-symbol prefixes).  The same
 * correlation is one real FFT of the segment times the precomputed
 * conj(FFT(ref)) and one inverse, over xn = next pow2 >= 2*cp_len + SYM.  The
 * energy is a running window sum.  Results match the direct form to rounding
 * (~1e-15), graded by ofdm_sync_regress.py against _sc_match, which uses the
 * same FFT form.
 *
 * Small geometries keep the direct loop: at n_fft 32 the window is 17 starts
 * and the FFT path cost ~1.6x the direct one.  Per call, direct is used when
 * W * SYM <= 8 * xn * log2(xn) (xcost, set at init) -- a rough count of the
 * two transforms plus the spectrum product.  Either way the result is the
 * same to rounding, so the choice is invisible to callers and to the oracle.
 *
 * The float build (OFDM_ACQ_F32: ofdm_real is float) keeps the direct
 * correlation: a float FFT over 2K points would cost the score precision the
 * double rx[] carries, and that target's n_fft is small anyway. */
#ifndef OFDM_ACQ_F32
#define SYNC_XCORR_FFT 1
#endif

struct ofdm_sync {
    ofdm_cfg c;
    int      L;          /* half-symbol correlation lag, n_fft/2 */
    double  *ref;        /* symbol_samples, mean-removed, unit norm */
    double  *ring;       /* symbol_samples metric history          */
    int      ring_n;
#ifdef SYNC_XCORR_FFT
    int       xn;        /* refine FFT length                      */
    long      xcost;     /* direct-vs-FFT crossover, in MACs       */
    ofdm_fft  xf;
    ofdm_cpx *xref;      /* xn/2+1: conj(FFT(ref zero-padded))     */
    ofdm_cpx *xspec;     /* xn/2+1 scratch                         */
    double   *xbuf;      /* xn scratch: segment in, correlation out */
#endif
};

static size_t al8(size_t v) { return (v + 7u) & ~(size_t)7u; }

#ifdef SYNC_XCORR_FFT
/* Widest refine segment is (2*cp_len + 1) starts plus SYM-1 samples. */
static int xcorr_len(const ofdm_cfg *c)
{
    int need = 2 * c->cp_len + c->symbol_samples, n = 4;
    while (n < need) n <<= 1;
    return n;
}
#endif

/* Must stay the term-for-term sum of the bumps ofdm_sync_init performs. */
size_t ofdm_sync_workspace(const ofdm_cfg *c)
{
    size_t sz;
    if (!c || c->symbol_samples < 1 || c->n_fft < 4) return 0;
    sz = al8(sizeof(struct ofdm_sync))
       + al8((size_t)c->symbol_samples * sizeof(double))     /* ref  */
       + al8((size_t)c->symbol_samples * sizeof(double));    /* ring */
#ifdef SYNC_XCORR_FFT
    {
        int xn = xcorr_len(c);
        sz += al8(ofdm_fft_workspace(xn))                    /* xf    */
            + al8((size_t)(xn / 2 + 1) * sizeof(ofdm_cpx))   /* xref  */
            + al8((size_t)(xn / 2 + 1) * sizeof(ofdm_cpx))   /* xspec */
            + al8((size_t)xn * sizeof(double));              /* xbuf  */
    }
#endif
    return sz;
}

int ofdm_sync_init(ofdm_sync **sp, void *mem, size_t memlen,
                   const ofdm_cfg *c, const double *sc_ref)
{
    struct ofdm_sync *s;
    unsigned char *p = (unsigned char *)mem;
    size_t need;
    int    i, SYM;
    double mean = 0.0, nrm = 0.0;

    if (!sp || !mem || !c || !sc_ref) return -1;
    need = ofdm_sync_workspace(c);
    if (need == 0) return -1;
    if (memlen < need) return -2;
    SYM = c->symbol_samples;

    s = (struct ofdm_sync *)p; p += al8(sizeof(struct ofdm_sync));
    s->ref  = (double *)p;     p += al8((size_t)SYM * sizeof(double));
    s->ring = (double *)p;     p += al8((size_t)SYM * sizeof(double));
    s->c      = *c;
    s->L      = c->n_fft / 2;
    s->ring_n = SYM;

    /* Mean-removed and unit-norm, so the correlation below is a normalised
     * cross-correlation in [0,1] by Cauchy-Schwarz and therefore comparable
     * across capture levels. */
    for (i = 0; i < SYM; i++) mean += sc_ref[i];
    mean /= (double)SYM;
    for (i = 0; i < SYM; i++) {
        s->ref[i] = sc_ref[i] - mean;
        nrm += s->ref[i] * s->ref[i];
    }
    nrm = sqrt(nrm);
    if (nrm > 0.0)
        for (i = 0; i < SYM; i++) s->ref[i] /= nrm;
    for (i = 0; i < SYM; i++) s->ring[i] = 0.0;

#ifdef SYNC_XCORR_FFT
    {
        int    xn = xcorr_len(c);
        size_t fw = ofdm_fft_workspace(xn);
        if (ofdm_fft_init(&s->xf, xn, p, fw) != 0) return -1;
        p += al8(fw);
        s->xn    = xn;
        s->xcost = 0;
        for (i = xn; i > 1; i >>= 1) s->xcost += 8L * xn;
        s->xref  = (ofdm_cpx *)p; p += al8((size_t)(xn / 2 + 1) * sizeof(ofdm_cpx));
        s->xspec = (ofdm_cpx *)p; p += al8((size_t)(xn / 2 + 1) * sizeof(ofdm_cpx));
        s->xbuf  = (double *)p;
        for (i = 0; i < xn; i++) s->xbuf[i] = i < SYM ? s->ref[i] : 0.0;
        ofdm_rfft(&s->xf, s->xbuf, s->xref);
        for (i = 0; i <= xn / 2; i++) s->xref[i].im = -s->xref[i].im;
    }
#endif

    *sp = s;
    return 0;
}

int ofdm_sync_refine(ofdm_sync *s, const double *rx, int n, int d,
                     int *best, double *score)
{
    int    SYM, lo, hi, i, j, bi, W;
    double bs, eng;
#ifdef SYNC_XCORR_FFT
    int    use_fft;
#endif

    if (!s || !rx || d < 0) return -1;
    SYM = s->c.symbol_samples;
    if (n < SYM) { if (best) *best = d; if (score) *score = 1.0; return 0; }

    lo = d - s->c.cp_len;
    if (lo < 0) lo = 0;
    hi = d + s->c.cp_len;
    if (hi > n - SYM) hi = n - SYM;
    if (hi <= lo) { if (best) *best = d; if (score) *score = 1.0; return 0; }

    W = hi - lo + 1;

#ifdef SYNC_XCORR_FFT
    use_fft = (long)W * (long)SYM > s->xcost;
    /* xbuf[k] = sum_j rx[lo+k+j] * ref[j] for k < W: the segment is at most
     * W-1+SYM <= xn samples, so the circular product never wraps into k < W. */
    if (use_fft) {
        int seg = W - 1 + SYM;
        for (i = 0; i < s->xn; i++) s->xbuf[i] = i < seg ? rx[lo + i] : 0.0;
        ofdm_rfft(&s->xf, s->xbuf, s->xspec);
        for (i = 0; i <= s->xn / 2; i++) {
            double ar = s->xspec[i].re, ai = s->xspec[i].im;
            double br = s->xref[i].re,  bm = s->xref[i].im;
            s->xspec[i].re = ar * br - ai * bm;
            s->xspec[i].im = ar * bm + ai * br;
        }
        ofdm_irfft(&s->xf, s->xspec, s->xbuf);
    }
#endif

    eng = 0.0;
    for (j = 0; j < SYM; j++) eng += rx[lo + j] * rx[lo + j];
    bi = d;
    bs = -1.0;
    for (i = 0; i < W; i++) {
        double num, v;
        if (i > 0) {
            /* running window energy; clamp the rounding residue at zero */
            eng += rx[lo + i + SYM - 1] * rx[lo + i + SYM - 1]
                 - rx[lo + i - 1] * rx[lo + i - 1];
            if (eng < 0.0) eng = 0.0;
        }
#ifdef SYNC_XCORR_FFT
        if (use_fft) {
            num = s->xbuf[i];
        } else
#endif
        {
            num = 0.0;
            for (j = 0; j < SYM; j++) num += rx[lo + i + j] * s->ref[j];
        }
        /* |correlation| / sqrt(energy): the reference takes the absolute value,
         * so a preamble arriving inverted (a polarity flip anywhere in the
         * analogue path) still scores as a match. */
        v = (num < 0.0 ? -num : num) / (sqrt(eng) + 1e-12);
        if (v > bs) { bs = v; bi = lo + i; }
    }
    if (best)  *best  = bi;
    if (score) *score = bs;
    return 0;
}

/* Schmidl-Cox metric at one position, from running sums.
 *
 *     M[d] = P[d]^2 / (R1[d] * R2[d])
 *
 * with P the correlation of the two half-symbol windows and R1/R2 their
 * energies.  By Cauchy-Schwarz M <= 1, so a fixed threshold is meaningful.
 *
 * R1*R2 in the denominator, NOT R2^2: the older form let a DECAYING transient
 * (loud first half, quiet second) drive M far above 1 -- an audio-stream
 * startup click scored ~317 and swamped the real preamble. */
static double sc_metric_at(double P, double R1, double R2)
{
    double den = R1 * R2;
    if (den <= 1e-18) return 0.0;
    return P * P / (den + 1e-24);
}

int ofdm_sync_find(ofdm_sync *s, const double *rx, int n, int n_body_syms,
                   double threshold, double ncc_min,
                   int *starts, int max_starts)
{
    int    SYM, L, md, d, cnt = 0, min_gap;
    int    last, in_region, region_d0, region_end;
    double P = 0.0, R1 = 0.0, R2 = 0.0, region_max = 0.0;
    double last_sc = 0.0, last_rmax = 0.0;
    int    i, inside;
    int    fast_rej;
    double half_thr;

    if (!s || !rx || !starts || max_starts < 1 || n_body_syms < 1) return -1;
    SYM = s->c.symbol_samples;
    L   = s->L;
    if (n < 2 * L + 1) return 0;

    /* Positions d for which both half-windows fit: same bound the reference's
     * cumulative-sum arithmetic produces. */
    md = n - 2 * L;
    if (md < 1) return 0;

    min_gap = ofdm_frame_min_gap(&s->c, n_body_syms);
    last = -(min_gap * 2);
    in_region = 0;
    region_d0 = 0;
    region_end = 0;

    /* CHEAP REJECT.  Outside a region the metric only feeds `M > threshold`,
     * and the ring is only read back inside a region, so most samples need
     * neither the divide nor the store.  When P*P <= threshold/2 * R1*R2 the
     * exact M is at most threshold/2 plus a few ulps -- it cannot pass -- so
     * the divide is skipped; anywhere near the threshold M is computed exactly
     * as before.  The ring is indexed from the region start (a region is at
     * most SYM = ring_n wide), which drops the per-sample modulo.  Output is
     * bit-identical to the plain loop.  On a P54C the FDIV and IDIV alone
     * cost ~85 cycles per sample (39 + 46). */
    fast_rej = threshold > 0.0;
    half_thr = 0.5 * threshold;

    /* Prime the windows at d = 0. */
    for (i = 0; i < L; i++) {
        P  += rx[i] * rx[i + L];
        R1 += rx[i] * rx[i];
        R2 += rx[i + L] * rx[i + L];
    }

    for (d = 0; d < md; d++) {
        if (!in_region) {
            double den = R1 * R2;
            if (!fast_rej || (den > 1e-18 && P * P > half_thr * den)) {
                double M = sc_metric_at(P, R1, R2);
                if (M > threshold) {
                    /* A rising edge.  The region is one symbol wide, matching
                     * the reference's refine window. */
                    in_region  = 1;
                    region_d0  = d;
                    region_end = d + SYM;
                    if (region_end > md) region_end = md;
                    region_max = M;
                    s->ring[0] = M;
                }
            }
        } else {
            double M = sc_metric_at(P, R1, R2);
            s->ring[d - region_d0] = M;
            if (M > region_max) region_max = M;
        }

        if (in_region && d + 1 >= region_end) {
            /* Region complete: the accepted position is the FIRST sample at or
             * above 95% of the region max -- the plateau's leading edge, not
             * its peak, because the metric is flat across the cyclic prefix. */
            int    ref_pos = region_d0;
            int    k;
            double gate = 0.95 * region_max;
            for (k = region_d0; k < region_end; k++) {
                if (s->ring[k - region_d0] >= gate) { ref_pos = k; break; }
            }
            in_region = 0;

            inside = region_d0 - last < min_gap;
            if (!inside || (cnt > 0 && region_max > last_rmax)) {
                int    bi = ref_pos;
                double sc = 1.0;
                ofdm_sync_refine(s, rx, n, ref_pos, &bi, &sc);
                /* A candidate that does not look like a preamble is skipped
                 * AND DOES NOT ADVANCE `last`.  That is the whole point: the
                 * delay-correlator scores high on any decaying transient, so a
                 * startup click that consumed the min_gap slot would suppress
                 * the real first frame behind it. */
                if (sc >= ncc_min) {
                    if (!inside) {
                        if (cnt < max_starts) starts[cnt] = bi;
                        cnt++;
                        last = ref_pos; last_sc = sc; last_rmax = region_max;
                    } else if (sc >= OFDM_SC_REPLACE_RATIO * last_sc) {
                        /* Junk that passed ncc_min (the keyup tone) took this
                         * slot just ahead of a real preamble: replace it. */
                        if (cnt <= max_starts) starts[cnt - 1] = bi;
                        last = ref_pos; last_sc = sc; last_rmax = region_max;
                    }
                }
            }
        }

        /* Slide the windows one sample.  rx[d+L]^2 leaves R2 and enters R1:
         * one product, used twice. */
        if (d + 1 < md) {
            double qm = rx[d + L] * rx[d + L];
            P  -= rx[d] * rx[d + L];
            R1 -= rx[d] * rx[d];
            R2 -= qm;
            P  += rx[d + L] * rx[d + 2 * L];
            R1 += qm;
            R2 += rx[d + 2 * L] * rx[d + 2 * L];
        }
    }
    return cnt > max_starts ? max_starts : cnt;
}
