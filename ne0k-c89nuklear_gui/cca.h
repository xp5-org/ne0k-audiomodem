/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* cca.h -- clear-channel assessment by signal detection, C89: the Qt app's engine/cca.py (Presence).  "Is one of OUR
 * signals on the air?", not "is it loud?": a per-50 ms-block flag from detectors that are normalised, so they work at
 * any level and below the noise:
 *   OFDM   cyclic-prefix autocorrelation at lag n_fft over the last 200 ms (cp/(n+cp) on our bursts, ~0 on noise),
 *          narrowband candidates (a tone correlates at every lag) rejected by a top-3-bins spectral check
 *   CSS    dechirp + FFT (LoRa's CAD) every half symbol for the up- and the down-chirp, two hits in a row
 *   tones  our steady pitches (the key-up lead tone, the CW ID): a Goertzel bin holding most of a block's energy
 * The stream is band-passed and whitened first (a 1025-tap FIR from the median noise spectrum of the last ~30 s heard
 * with nothing flagged), because both detectors assume white noise and rooms are full of fan and mains lines.
 * One writer (cca_push), readers by absolute sample index.  Our own transmission is fed as zeros. */
#ifndef NE0K_CCA_H
#define NE0K_CCA_H

#define CCA_OFDM  1
#define CCA_TONE  2
#define CCA_CHIRP 4
#define CCA_MAXG  4                    /* OFDM geometries */
#define CCA_MAXT  4                    /* tones */

typedef struct {
    int    fs;
    double band[2];
    int    nofdm, ofdm_n[CCA_MAXG], ofdm_cp[CCA_MAXG];    /* (n_fft, cp_len) in samples, sorted */
    int    have_chirp;
    double chirp[3];                                       /* f_min, f_max, symbol_dur */
    int    ntones;
    double tones[CCA_MAXT];
    double ofdm_thr, chirp_thr;
} cca_spec;

typedef struct cca cca;

/* spec_from_config: OFDM (n_fft, cp_ratio, band; msg_nfft 0 = n_fft only) when ofdm_n > 0, CSS chirps when
   css_sym > 0, the tones listed */
void cca_spec_make(cca_spec *s, int fs, int ofdm_n, double cp_ratio, double lo, double hi, int msg_nfft,
                   double css_lo, double css_hi, double css_sym, const double *tones, int ntones,
                   double ofdm_thr, double chirp_thr);
void cca_spec_describe(const cca_spec *s, char *out);     /* "ofdm 1024+256 thr 0.12 chirp tones 1000" */

cca *cca_new(const cca_spec *s, double keep_s);           /* keep_s: flag history (Presence default 130) */
void cca_free(cca *p);
void cca_push(cca *p, const float *x, long n);
long cca_n(const cca *p);                                 /* samples consumed */
int  cca_blk(const cca *p);
/* flag bits per blk-sample block of [i0, i1) (whole blocks); undecided / forgotten blocks read 0.  Returns the count
   written (at most cap). */
long cca_flags(cca *p, long i0, long i1, long blk, unsigned char *out, long cap);
int  cca_busy(cca *p, double look_s);                     /* any of our signals in the last look_s */
void cca_stats(const cca *p, char *out);                  /* Presence.stats() */

#endif
