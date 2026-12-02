/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* selftest.c -- headless gate for the demo engine: OFDM loopback at three SNRs + CSS burst. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "dsp.h"
#include "fpucheck.h"

/* the live spectrogram against a full recompute: the same bytes at every step, through a hop change and a stream
   that goes back */
#define ST_N 300000L
static float st_x[ST_N];
static long st_get(long start, long n, float *out)
{
    long i;
    if (start < 0 || start >= ST_N) return 0;
    for (i = 0; i < n; i++) out[i] = start + i < ST_N ? st_x[start + i] : 0.0f;
    return n;
}

static int spec_at_check(rk_engine *e)
{
    static rk_engine f;
    static const long ends[12] = { 96000, 108000, 120000, 120000, 121000, 200000, 150000, 250000, 290000,
                                   290000, 291000, 292500 };
    static const long spans[12] = { 96000, 96000, 96000, 96000, 96000, 96000, 96000, 144000, 144000,
                                    96000, 96000, 96000 };
    static const int cols[12] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 1280, 1280, 320 };   /* 0: the defaults */
    static const int nfft[12] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 4096, 4096, 1024 };
    unsigned long r = 12345;
    long i, base, hop;
    int k, c0, n;
    for (i = 0; i < ST_N; i++) {
        r = r * 1103515245UL + 12345UL;
        st_x[i] = (float)(0.3 * sin(0.07 * (double)i) + ((double)((r >> 16) & 32767) / 32768.0 - 0.5) * 0.2);
    }
    f.fs = e->fs;
    for (k = 0; k < 12; k++) {
        e->spec_want_cols = f.spec_want_cols = cols[k];
        e->spec_want_nfft = f.spec_want_nfft = nfft[k];
        c0 = cols[k] ? cols[k] : RK_SPEC_COLS;
        n = nfft[k] ? nfft[k] : RK_SPEC_NFFT;
        rk_spectrogram_at(e, ends[k], spans[k], st_get);
        hop = (spans[k] - n) / (c0 - 1);
        base = ((ends[k] - n) / hop - (c0 - 1)) * hop;
        rk_spectrogram_f(&f, st_x + base, n + (long)(c0 - 1) * hop);
        if (e->spec_cols != c0 || e->spec_cols != f.spec_cols || e->spec_rows != f.spec_rows || e->spec_n != f.spec_n
            || memcmp(e->spec, f.spec, (size_t)e->spec_cols * (size_t)e->spec_rows)) {
            printf("FAIL spectrogram_at step %d end %ld span %ld cols %d nfft %d\n", k, ends[k], spans[k], c0, n);
            return 1;
        }
    }
    printf("PASS spectrogram_at: 12 steps equal a full recompute, 160 to 1280 columns, 512- to 4096-point FFT\n");
    e->spec_want_cols = e->spec_want_nfft = 0;
    rk_close(&f);
    return 0;
}

int rk_selftest(void)
{
    static rk_engine e;
    static const double snr[3] = { 30.0, 20.0, 12.0 };
    const char *msg = "ne0k C89 loopback: the quick brown fox 0123456789";
    int i, rc, fails = 0;

    {
        fpc_result f;
        fpc_run(&f, 0);
        printf("%s fpu %s\n", f.ok ? "PASS" : "FAIL", f.summary);
        if (!f.ok) fails++;
    }
    rc = rk_open(&e, 48000);
    if (rc != 0) { printf("FAIL open rc=%d\n", rc); return 1; }
    printf("engine: %d data carriers, %d B max payload, band %.0f-%.0f Hz\n",
           e.n_bins, e.cap_bytes, e.cfg.freq_lo_hz, e.cfg.freq_hi_hz);
    for (i = 0; i < 3; i++) {
        e.snr_db = snr[i];
        rc = rk_ofdm_transfer(&e, msg);
        if (rc == 1 && (int)strlen(msg) <= e.rx_len && memcmp(e.rx_msg, msg, strlen(msg)) == 0)
            printf("PASS ofdm snr=%.0f dB  evm=%.3f errata=%d  %.0f bit/s net\n",
                   snr[i], e.info.evm, e.info.errata, e.net_bps);
        else { printf("FAIL ofdm snr=%.0f dB rc=%d\n", snr[i], rc); fails++; }
    }
    rc = (int)rk_css_burst(&e);
    if (rc > 0 && e.spec_cols > 0) printf("PASS css burst %d samples\n", rc);
    else { printf("FAIL css burst rc=%d\n", rc); fails++; }
    fails += spec_at_check(&e);
    rk_close(&e);
    printf(fails ? "SELFTEST FAILED\n" : "SELFTEST PASS\n");
    return fails ? 1 : 0;
}

#ifdef RK_SELFTEST_MAIN
int main(void) { return rk_selftest(); }
#endif
