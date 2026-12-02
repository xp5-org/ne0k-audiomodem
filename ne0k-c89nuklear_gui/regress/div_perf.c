/* SPDX-License-Identifier: MIT */
/* div_perf.c -- 1x2 receive diversity, frame level: one complex-link frame through two chains, decoded on chain 1
   alone, by selection and by MRC, over an SNR sweep; frame success, the SNR each mode needs for 50% and 90%, the
   gains over one chain and the decode time a frame.
   from ne0k-c89nuklear_gui/: O=../audiotestserver/tests/OFDM/c; gcc -O2 -DOFDM_C89_MATH -I. -I$O -I../audiotestserver/tests/c
   regress/div_perf.c $O/ofdm_cx*.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_probe.c $O/ofdm_mod.c
   $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm -o /tmp/div_perf; /tmp/div_perf [trials]

   Cases, each chain its own noise and its own channel draw a frame:
     flat       no fading, both chains at the same SNR: MRC adds the two chains' power, the textbook 3 dB
     rayleigh   six taps decaying 0.6 a tap, a Rayleigh draw a frame on each chain
     weak2      rayleigh with chain 2 6 dB under chain 1
     dead2      rayleigh chain 1, chain 2 noise only: diversity must cost nothing
   Grades, floors set from the first host run on 2026-12-01 at 400 frames a point less a margin, so a regression trips
   them; that run measured flat MRC +2.4 dB at 50%, Rayleigh MRC +5.4 and selection +1.9 dB at 90%, weak2 MRC +2.9 dB
   at 90%, dead2 0.0, and MRC decoding in 1.10 of one chain's time:
     flat       MRC gain at 50% between 2.0 and 4.0 dB
     rayleigh   MRC gain at 90% at least 4 dB, selection at least 1 dB, MRC never under selection by more than 3%
     weak2      MRC gain at 90% at least 1.5 dB, and at least chain 1 at every point less 3%
     dead2      MRC and selection within 5% of chain 1 at every point
     time       an MRC decode at most 1.5 times a chain 1 decode
   Exit 0 when every grade passes. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "ofdm_cxmod.h"
#include "ofdm_cxdem.h"

#define NT 6
#define NSNR 11
#define NMODE 3
static const double SNR[NSNR] = { -4, -2, 0, 2, 4, 6, 8, 10, 12, 14, 16 };
static const char *MODEN[NMODE] = { "chain1", "select", "mrc" };
enum { C_FLAT, C_RAY, C_WEAK2, C_DEAD2, NCASE };
static const char *CASEN[NCASE] = { "flat", "rayleigh", "weak2", "dead2" };

static unsigned long rs = 1;
static double ur(void) { rs = rs * 1103515245UL + 12345UL; return ((rs >> 8) & 0xFFFFFF) / 16777216.0 + 1e-9; }
static double gs(void) { double u = ur(), v = ur(); return sqrt(-2.0 * log(u)) * cos(6.283185307179586 * v); }

/* y = h * x + noise; gain_db scales the signal, on 0 leaves noise only */
static void chan(const double *x, long n, double *y, double snr_db, int fade, double sigpow, double gain_db, int on)
{
    double hr[NT], hi[NT], nv, g = pow(10.0, gain_db / 20.0), sum = 0.0;
    long k;
    int t;
    for (t = 0; t < NT; t++) {
        if (fade) { double a = exp(-t * 0.6); hr[t] = gs() * sqrt(a / 2.0); hi[t] = gs() * sqrt(a / 2.0); sum += a; }
        else { hr[t] = t == 0; hi[t] = 0.0; }
    }
    if (fade) for (t = 0; t < NT; t++) { hr[t] /= sqrt(sum); hi[t] /= sqrt(sum); }   /* mean channel power 1 */
    nv = sigpow / pow(10.0, snr_db / 10.0);
    for (k = 0; k < n; k++) {
        double r = 0.0, i = 0.0;
        if (on) for (t = 0; t < NT && t <= k; t++) {
            double a = x[2 * (k - t)], b = x[2 * (k - t) + 1];
            r += hr[t] * a - hi[t] * b; i += hr[t] * b + hi[t] * a;
        }
        y[2 * k] = g * r + gs() * sqrt(nv / 2.0); y[2 * k + 1] = g * i + gs() * sqrt(nv / 2.0);
    }
}

/* the SNR where success crosses frac, linear between points; 99 never, -99 already at the first point */
static double cross(const double *pct, double frac)
{
    int i;
    if (pct[0] >= frac) return -99.0;
    for (i = 1; i < NSNR; i++)
        if (pct[i] >= frac) return SNR[i - 1] + (SNR[i] - SNR[i - 1]) * (frac - pct[i - 1]) / (pct[i] - pct[i - 1]);
    return 99.0;
}

int main(int argc, char **argv)
{
    ofdm_cxcfg x;
    ofdm_cxmod *m;
    ofdm_cxdem *d;
    void *mm, *dm, *vm;
    size_t need, vneed;
    int nd, k, *bat, fec = 2, bits = 2, trials = argc > 1 ? atoi(argv[1]) : 200, cs, si, tr, mode, fails = 0;
    long fs_, lead = 64, n, i;
    double *tx, *y0, *y1, p = 0.0, pct[NCASE][NMODE][NSNR], cpu[NMODE] = { 0, 0, 0 };
    long ncpu[NMODE] = { 0, 0, 0 };
    unsigned char chunk[4096], out[4096];
    if (ofdm_cxcfg_build(&x, 256, 0.25, -20160, 20160, 8, 48000, 16, 256, 2, 0.08, 20.0, 32, 1)) { puts("cfg"); return 2; }
    nd = x.c.n_data_carriers;
    bat = (int *)malloc(sizeof(int) * nd);
    for (k = 0; k < nd; k++) bat[k] = bits;
    need = ofdm_cxmod_workspace_fec(&x, bat, fec); mm = malloc(need);
    if (ofdm_cxmod_init_fec(&m, mm, need, &x, bat, fec)) { puts("mod"); return 2; }
    need = ofdm_cxdem_workspace_fec(&x, bat, fec); dm = malloc(need);
    if (ofdm_cxdem_init_fec(&d, dm, need, &x, bat, fec)) { puts("dem"); return 2; }
    ofdm_cxdem_set_erasures(d, 1); ofdm_cxdem_set_tracking(d, 3);
    vneed = ofdm_cxdem_div_workspace(&x); vm = malloc(vneed);
    fs_ = ofdm_cxmod_frame_samples(m); n = fs_ + 2 * lead;
    tx = (double *)calloc(2 * n, sizeof(double)); y0 = (double *)calloc(2 * n, sizeof(double)); y1 = (double *)calloc(2 * n, sizeof(double));
    printf("1x2 receive diversity, frame level: n_fft 256, %d carriers x %d bits, FEC %d, %d B a frame, %d frames a point\n",
           nd, bits, fec, x.c.chunk_bytes, trials);
    for (cs = 0; cs < NCASE; cs++) {
        printf("\n%-9s SNR dB:", CASEN[cs]);
        for (si = 0; si < NSNR; si++) printf(" %5.0f", SNR[si]);
        printf("\n");
        for (si = 0; si < NSNR; si++) {
            int ok[NMODE] = { 0, 0, 0 };
            rs = 1000UL * (cs + 1) + si;          /* the same draws in every mode, and from run to run */
            for (tr = 0; tr < trials; tr++) {
                ofdm_cxdem_out info;
                for (k = 0; k < x.c.chunk_bytes; k++) chunk[k] = (unsigned char)(ur() * 256.0);
                memset(tx, 0, sizeof(double) * 2 * n);
                if (ofdm_cxmod_frame(m, (unsigned)tr, chunk, tx + 2 * lead, fs_) != fs_) { puts("enc"); return 2; }
                if (p == 0.0) { for (i = 0; i < n; i++) p += tx[2 * i] * tx[2 * i] + tx[2 * i + 1] * tx[2 * i + 1]; p /= fs_; }
                chan(tx, n, y0, SNR[si], cs != C_FLAT, p, 0.0, 1);
                chan(tx, n, y1, SNR[si], cs != C_FLAT, p, cs == C_WEAK2 ? -6.0 : 0.0, cs != C_DEAD2);
                for (mode = 0; mode < NMODE; mode++) {
                    int rc;
                    clock_t c0 = clock();
                    if (mode == 0) {
                        ofdm_cxdem_set_diversity(d, OFDM_CXDEM_DIV_OFF, 0, 0);
                        rc = ofdm_cxdem_frame(d, y0, (int)n, (int)lead, 0.0, out, sizeof out, &info);
                    } else {
                        ofdm_cxdem_set_diversity(d, mode == 1 ? OFDM_CXDEM_DIV_SELECT : OFDM_CXDEM_DIV_MRC, vm, vneed);
                        rc = ofdm_cxdem_frame_div(d, y0, (int)n, (int)lead, y1, n, lead, 0.0, out, sizeof out, &info);
                    }
                    cpu[mode] += (double)(clock() - c0) / CLOCKS_PER_SEC; ncpu[mode]++;
                    if (rc == 0 && !memcmp(out, chunk, x.c.chunk_bytes) && info.seq == (unsigned)tr) ok[mode]++;
                }
            }
            for (mode = 0; mode < NMODE; mode++) pct[cs][mode][si] = (double)ok[mode] / trials;
        }
        for (mode = 0; mode < NMODE; mode++) {
            printf("  %-7s ok %%:", MODEN[mode]);
            for (si = 0; si < NSNR; si++) printf(" %5.0f", 100.0 * pct[cs][mode][si]);
            printf("   50%% at %5.1f dB, 90%% at %5.1f dB\n", cross(pct[cs][mode], 0.5), cross(pct[cs][mode], 0.9));
        }
        for (mode = 1; mode < NMODE; mode++)
            printf("  %-7s gain over chain1: %+.1f dB at 50%%, %+.1f dB at 90%%\n", MODEN[mode],
                   cross(pct[cs][0], 0.5) - cross(pct[cs][mode], 0.5), cross(pct[cs][0], 0.9) - cross(pct[cs][mode], 0.9));
    }
    printf("\ndecode time a frame: chain1 %.0f us, select %.0f us, mrc %.0f us\n\n", 1e6 * cpu[0] / ncpu[0], 1e6 * cpu[1] / ncpu[1],
           1e6 * cpu[2] / ncpu[2]);
    {
        double g;
        g = cross(pct[C_FLAT][0], 0.5) - cross(pct[C_FLAT][2], 0.5);
        if (g < 2.0 || g > 4.0) { printf("FAIL flat: MRC gain %.1f dB at 50%%, not 2 .. 4\n", g); fails++; }
        g = cross(pct[C_RAY][0], 0.9) - cross(pct[C_RAY][2], 0.9);
        if (g < 4.0) { printf("FAIL rayleigh: MRC gain %.1f dB at 90%%, under 4\n", g); fails++; }
        g = cross(pct[C_RAY][0], 0.9) - cross(pct[C_RAY][1], 0.9);
        if (g < 1.0) { printf("FAIL rayleigh: selection gain %.1f dB at 90%%, under 1\n", g); fails++; }
        g = cross(pct[C_WEAK2][0], 0.9) - cross(pct[C_WEAK2][2], 0.9);
        if (g < 1.5) { printf("FAIL weak2: MRC gain %.1f dB at 90%%, under 1.5\n", g); fails++; }
        if (cpu[2] / ncpu[2] > 1.5 * cpu[0] / ncpu[0]) { printf("FAIL time: an MRC decode %.2f of a chain 1 decode, over 1.5\n", cpu[2] / ncpu[2] / (cpu[0] / ncpu[0])); fails++; }
        for (si = 0; si < NSNR; si++) {
            if (pct[C_RAY][2][si] < pct[C_RAY][1][si] - 0.03) { printf("FAIL rayleigh %.0f dB: MRC %.0f%% under selection %.0f%%\n", SNR[si], 100 * pct[C_RAY][2][si], 100 * pct[C_RAY][1][si]); fails++; }
            if (pct[C_WEAK2][2][si] < pct[C_WEAK2][0][si] - 0.03) { printf("FAIL weak2 %.0f dB: MRC %.0f%% under chain1 %.0f%%\n", SNR[si], 100 * pct[C_WEAK2][2][si], 100 * pct[C_WEAK2][0][si]); fails++; }
            for (mode = 1; mode < NMODE; mode++)
                if (fabs(pct[C_DEAD2][mode][si] - pct[C_DEAD2][0][si]) > 0.05) {
                    printf("FAIL dead2 %.0f dB: %s %.0f%% against chain1 %.0f%%\n", SNR[si], MODEN[mode], 100 * pct[C_DEAD2][mode][si], 100 * pct[C_DEAD2][0][si]);
                    fails++;
                }
        }
    }
    printf("%s %d problem(s)\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
