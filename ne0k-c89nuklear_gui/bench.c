/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* bench.c -- can this CPU run the OFDM modem in real time?  Probe -> BAT generate -> 10 s of encode + decode loopback.
 * Same cores the modem uses; times are wall (CLOCK_MONOTONIC) around each stage.  Used by --bench and the console BENCH command. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "dsp.h"
#include "ofdm_probe.h"

#define BN_PROBE_SYMS 8
#define BN_MEAS_SYMS 8

static unsigned long brng = 987654321UL;
static double bu(void) { brng = brng * 1103515245UL + 12345UL; return (double)((brng >> 8) & 0xFFFFFFUL) / 16777216.0; }
static double bg(void) { double a = bu(), b = bu(); if (a < 1e-12) a = 1e-12; return sqrt(-2.0 * log(a)) * cos(6.283185307179586 * b); }
/* monotonic wall clock: the single-app guest kernel has no CPU-time accounting (clock() stays 0), and nothing else runs */
typedef struct timespec tick_t;
static tick_t now(void) { tick_t t; clock_gettime(CLOCK_MONOTONIC, &t); return t; }
static double secs(tick_t a, tick_t b) { return (double)(b.tv_sec - a.tv_sec) + (double)(b.tv_nsec - a.tv_nsec) / 1e9; }

static void put(void (*out)(const char *), const char *fmt, double a, double b, double c, double d)
{
    char s[200];
    sprintf(s, fmt, a, b, c, d);
    out(s);
}

int rk_bench(int fs, double lo, double hi, double snr_db, double want_air_s, int nfft, int pilot, void (*out)(const char *))
{
    static rk_engine e;
    rk_params p;
    char s[200];
    int i, rc, nocc, nbat, frames = 0, ok = 0, total_bytes = 0, nbits_sum = 0;
    size_t pw, need;
    void *pmem = 0;
    ofdm_probe *pr = 0;
    double *snr_lin = 0, *snr_db_a = 0, *snr_per = 0, *hre = 0, *him = 0;
    int bats[512];
    ofdm_probe_info pinfo;
    long n, base, k;
    double sigma, rms, pk, t_probe, t_est, t_alloc, t_enc = 0.0, t_dec = 0.0, air = 0.0;
    tick_t c0, c1;
    time_t w0;
    unsigned char data[RK_MAX_MSG + 8];

    rk_defaults(&p);
    p.freq_lo = lo; p.freq_hi = hi;
    if (nfft > 0) p.n_fft = nfft;
    if (pilot > 0) p.pilot_spacing = pilot;
    rc = rk_open_p(&e, fs, &p);
    if (rc != 0) { sprintf(s, "FAIL open rc=%d (fs %d, band %.0f-%.0f)", rc, fs, lo, hi); out(s); return 1; }
    nocc = e.cfg.n_occupied;
    sprintf(s, "config: fs %d Hz, FFT %d, band %.0f-%.0f Hz, %d occupied / %d data carriers, SNR %.0f dB",
            fs, p.n_fft, e.cfg.freq_lo_hz, e.cfg.freq_hi_hz, nocc, e.n_bins, snr_db);
    out(s);

    /* ---- 1. BAT generate: probe waveform -> channel -> estimate -> allocate ---- */
    pw = ofdm_probe_workspace(&e.cfg, BN_PROBE_SYMS, BN_MEAS_SYMS, RK_MAX_SAMPLES);
    pmem = malloc(pw);
    snr_lin = (double *)malloc(sizeof(double) * (size_t)nocc * 5);
    if (!pmem || !snr_lin) { out("FAIL out of memory (probe)"); rk_close(&e); free(pmem); free(snr_lin); return 1; }
    snr_db_a = snr_lin + nocc; snr_per = snr_db_a + nocc; hre = snr_per + nocc; him = hre + nocc;
    if (ofdm_probe_init(&pr, pmem, pw, &e.cfg, BN_PROBE_SYMS, BN_MEAS_SYMS, RK_MAX_SAMPLES) != 0) {
        out("BAT generate: probe init refused this geometry (FFT too small); using the flat 2-bit table");
        free(pmem); free(snr_lin); goto loopback;
    }
    c0 = now();
    n = ofdm_probe_build(pr, e.tx, RK_MAX_SAMPLES);
    c1 = now(); t_probe = secs(c0, c1);
    if (n <= 0) { out("FAIL probe build"); rk_close(&e); free(pmem); free(snr_lin); return 1; }
    pk = 0.0; for (k = 0; k < n; k++) if (fabs(e.tx[k]) > pk) pk = fabs(e.tx[k]);
    for (k = 0, rms = 0.0; k < n; k++) { e.tx[k] *= 0.5 / (pk > 1e-12 ? pk : 1.0); rms += e.tx[k] * e.tx[k]; }
    sigma = sqrt(rms / (double)n) / pow(10.0, snr_db / 20.0);
    base = fs / 10; e.n_ch = base + n + fs / 10;
    for (k = 0; k < e.n_ch; k++) e.ch[k] = sigma * bg();
    for (k = 0; k < n; k++) e.ch[base + k] += e.tx[k];
    c0 = now();
    rc = ofdm_probe_estimate(pr, e.ch, (int)e.n_ch, 0.5, hre, him, snr_lin, snr_db_a, snr_per, &pinfo);
    c1 = now(); t_est = secs(c0, c1);
    if (rc != 0) { sprintf(s, "FAIL probe estimate rc=%d error=%d", rc, pinfo.error); out(s); rk_close(&e); free(pmem); free(snr_lin); return 1; }
    c0 = now();
    nbat = ofdm_allocate(snr_db_a, nocc, e.cfg.pilot_spacing, 3.0, 4, 0.0, bats, 512);
    c1 = now(); t_alloc = secs(c0, c1);
    if (nbat != e.n_bins) { sprintf(s, "FAIL allocate rc=%d (want %d)", nbat, e.n_bins); out(s); rk_close(&e); free(pmem); free(snr_lin); return 1; }
    for (i = 0; i < nbat; i++) { e.bat[i] = bats[i]; nbits_sum += bats[i]; }
    { double m = 0.0; for (i = 0; i < nocc; i++) m += snr_db_a[i]; m /= (double)nocc;
      sprintf(s, "BAT generate: probe %ld samples (%.2f s of audio), measured SNR %.1f dB mean; %d bits/symbol over %d carriers (%.2f avg)",
              n, (double)n / (double)fs, m, nbits_sum, nbat, (double)nbits_sum / (double)nbat); }
    out(s);
    put(out, "  time: probe build %.2f s, estimate %.2f s, allocate %.3f s  (total %.2f s)", t_probe, t_est, t_alloc, t_probe + t_est + t_alloc);
    free(pmem); free(snr_lin);

loopback:
    /* apply the generated BAT to the link, as the handshake would */
    free(e.mem);
    e.prm.tx_bat = e.bat; e.prm.rx_bat = e.bat;
    need = ofdm_dx_workspace(&e.prm);
    e.mem = need ? malloc(need) : 0;
    if (!e.mem || ofdm_dx_init(&e.dx, e.mem, need, &e.prm) != 0) { out("FAIL dx re-init with generated BAT"); rk_close(&e); return 1; }
    e.cap_bytes = ofdm_dx_capacity(e.dx, 8);
    if (e.cap_bytes > RK_MAX_MSG) e.cap_bytes = RK_MAX_MSG;

    /* ---- 2. encode + decode loopback until want_air_s seconds of audio have been sent ---- */
    w0 = time(0);
    while (air < want_air_s) {
        long nt;
        int len = e.cap_bytes;
        for (i = 0; i < len; i++) data[i] = (unsigned char)(bu() * 256.0);
        c0 = now();
        nt = ofdm_dx_tx_frame(e.dx, frames & 255, 0, data, len, e.tx, RK_MAX_SAMPLES);
        c1 = now(); t_enc += secs(c0, c1);
        if (nt <= 0) { out("FAIL encode"); break; }
        for (k = 0, pk = 0.0; k < nt; k++) if (fabs(e.tx[k]) > pk) pk = fabs(e.tx[k]);
        for (k = 0, rms = 0.0; k < nt; k++) { e.tx[k] *= 0.5 / (pk > 1e-12 ? pk : 1.0); rms += e.tx[k] * e.tx[k]; }
        sigma = sqrt(rms / (double)nt) / pow(10.0, snr_db / 20.0);
        base = fs / 10; e.n_ch = base + nt + fs / 10;
        for (k = 0; k < e.n_ch; k++) e.ch[k] = sigma * bg();
        for (k = 0; k < nt; k++) e.ch[base + k] += e.tx[k];
        memset(&e.info, 0, sizeof e.info);
        c0 = now();
        rc = ofdm_dx_rx_frame(e.dx, e.ch, (int)e.n_ch, e.rx_msg, &e.info);
        c1 = now(); t_dec += secs(c0, c1);
        frames++; air += (double)nt / (double)fs;
        if (rc == 1 && e.info.len == len && memcmp(e.rx_msg, data, (size_t)len) == 0) { ok++; total_bytes += len; }
    }
    sprintf(s, "loopback: %d frames of %d B, %.1f s of audio sent, %d decoded correctly (%.1f s wall for the whole loop incl. channel noise)",
            frames, e.cap_bytes, air, ok, (double)(time(0) - w0));
    out(s);
    put(out, "  time: encode %.2f s (%.2fx real time), decode %.2f s (%.2fx real time)", t_enc, t_enc / air, t_dec, t_dec / air);
    put(out, "  encode + decode %.2f s for %.1f s of audio = %.2fx real time; net payload %.0f bit/s",
        t_enc + t_dec, air, (t_enc + t_dec) / air, air > 0.0 ? (double)total_bytes * 8.0 / air : 0.0);
    out(((t_enc + t_dec) / air) <= 1.0 && ok == frames ? "RESULT: real time OK (full-duplex encode+decode of 10 s of audio within 10 s of CPU)"
        : (t_dec / air) <= 1.0 && ok == frames ? "RESULT: half-duplex real time OK (decode alone keeps up), not simultaneous encode+decode"
        : "RESULT: too slow for real time on this CPU");
    rk_close(&e);
    return 0;
}
