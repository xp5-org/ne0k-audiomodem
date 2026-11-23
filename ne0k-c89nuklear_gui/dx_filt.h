/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dx_filt.h -- the fdd receive filter of the Qt app (ofdm_fdd.rx_filter), C89.
 *
 * Port of audiotestserver/tests/OFDM/ofdm_fdd.py rx_filter as OfdmLink._rx_get calls it (ripple_db 0.05, stop_db 50):
 *   one-sided: far band above mine -> highpass (wp = far lo edge, ws = my hi edge), below -> lowpass (wp = far hi,
 *   ws = my lo); overlapping bands -> nothing to reject.  Edges clamped to [20 Hz, 0.99 Nyquist].
 *   scipy ellipord(wp/ny, ws/ny, ripple, stop) -> n (at most max_order 12), wn; ellip(n, ripple, stop, wn, btype,
 *   output="sos"): ellipap (Jacobi elliptic functions, _ellipdeg, _arc_jac_sc1), lp2lp_zpk / lp2hp_zpk at the
 *   pre-warped wn, bilinear_zpk at fs = 2, zpk2sos.  When the elliptic design fails: butter(order 6) at the middle of
 *   the guard (the reference's fallback).
 *   sosfiltfilt (padtype odd, padlen 3 * ntaps, sosfilt_zi initial conditions) over the whole slice, then float32.
 * The section pairing differs from scipy's zpk2sos "nearest" only in which zero pair sits with which pole pair; the
 * cascade is the same transfer function, so the output agrees to rounding (regress/dx_filt_regress.py grades it
 * against scipy itself).
 */
#ifndef NE0K_DX_FILT_H
#define NE0K_DX_FILT_H

#define DXF_MAX_SEC 8

typedef struct {
    int    n_sec, ntaps;                 /* sections; sosfiltfilt's ntaps (2 n_sec + 1 less the 1st-order ones) */
    double sos[DXF_MAX_SEC][6];          /* b0 b1 b2 a0 a1 a2, a0 = 1                                           */
    double zi[DXF_MAX_SEC][2];           /* sosfilt_zi                                                          */
    char   desc[80];                     /* "highpass ellip n=7 1650/1050Hz" as the reference's description     */
} dxf;

/* rx_filter's design: 1 designed, 0 nothing to reject (overlapping bands), -1 no filter (as the reference's None) */
int  dxf_design(dxf *f, int fs, double far_lo, double far_hi, double my_lo, double my_hi,
                double ripple_db, double stop_db);
/* sosfiltfilt over x[0..n) into y (may be x); 0 ok, -1 when the slice is no longer than the pad (the reference's
 * ValueError: the caller decodes the raw slice).  work: 2 * (n + 2 * 3 * ntaps) doubles. */
int  dxf_filtfilt(const dxf *f, const double *x, long n, double *y, double *work);
long dxf_work_len(const dxf *f, long n);

/* the pieces, for the regress: ellipord / ellip (sos) */
int  dxf_ellipord(double wp, double ws, double gpass, double gstop, int *ord, double *wn);
int  dxf_ellip_sos(int n, double rp, double rs, double wn, int highpass, dxf *f);
int  dxf_butter_sos(int n, double wn, int highpass, dxf *f);

#endif
