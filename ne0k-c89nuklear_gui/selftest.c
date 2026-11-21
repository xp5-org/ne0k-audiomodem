/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* selftest.c -- headless gate for the demo engine: OFDM loopback at three SNRs + CSS burst. */
#include <stdio.h>
#include <string.h>
#include "dsp.h"

int rk_selftest(void)
{
    static rk_engine e;
    static const double snr[3] = { 30.0, 20.0, 12.0 };
    const char *msg = "ne0k C89 loopback: the quick brown fox 0123456789";
    int i, rc, fails = 0;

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
    rk_close(&e);
    printf(fails ? "SELFTEST FAILED\n" : "SELFTEST PASS\n");
    return fails ? 1 : 0;
}

#ifdef RK_SELFTEST_MAIN
int main(void) { return rk_selftest(); }
#endif
