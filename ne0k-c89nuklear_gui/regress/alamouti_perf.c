/* SPDX-License-Identifier: MIT */
/* alamouti_perf.c -- transmit diversity, frame level: one complex-link frame sent on one TX chain or Alamouti coded
   on two, received on one RX chain or two, over an SNR sweep; frame success, the SNR each mode needs for 50% and 90%,
   the gains over 1x1 and the decode time a frame.
   from ne0k-c89nuklear_gui/: O=../audiotestserver/tests/OFDM/c; gcc -O2 -DOFDM_C89_MATH -I. -I$O -I../audiotestserver/tests/c
   regress/alamouti_perf.c $O/ofdm_cx*.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_probe.c
   $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm -o /tmp/alamouti_perf
   /tmp/alamouti_perf [trials]

   Modes, the SNR being one TX chain's signal power over one RX chain's noise:
     1x1      one TX chain, one RX chain
     1x2      one TX chain, MRC over two RX chains: the receive-diversity reference
     2x1      Alamouti, each TX chain at half power, so the total is 1x1's
     2x1full  Alamouti, each TX chain at full power, as two radio PAs give
     2x2      Alamouti at half power a chain, two RX chains
   Cases, every TX to RX path its own draw a frame:
     flat     no fading, every path the same: Alamouti over two equal paths is one chain's power again
     rayleigh six taps decaying 0.6 a tap, a Rayleigh draw a frame on every path
     1wl, wl/2, wl/4, 0wl   rayleigh with the two antennas at each end 1, 0.5, 0.25 or 0 wavelengths apart, the
              same spacing at both ends: the fades of two chains at one end correlate as J0(2 pi spacing), the Jakes
              figure for a room that scatters from every direction, 0.22, -0.30, 0.47 and 1; 0wl is two antennas
              at one spot, or a line-of-sight or cabled path, with no diversity left
     tx2dead  rayleigh with TX chain 2 unplugged: 2x1 pays its 3 dB split and nothing more, 2x1full nothing
   The Alamouti receiver smooths its two channel estimates and fits each symbol's phase better than the one-chain
   receiver does, so against 1x1 it gains even with TX chain 2 dead.  The diversity grades compare it with itself:
   tx2dead 2x1full is that receiver on one TX chain at full power, the reference.
   Grades, floors set from the first host run on 2026-12-01 at 400 frames a point less a margin.  That run measured
   tx2dead 2x1full 2.1 dB under 1x1's SNR at 50% and 2.7 at 90%; flat 2x1full 2.2 dB over 2x1 at 50%; Rayleigh at 90%
   2x1 +2.7 dB, 2x1full +5.7 dB over tx2dead 2x1full, 2x2 4.0 dB over 1x2; tx2dead 2x1 2.9 dB under 2x1full at 50%; a
   2x1 decode 1.10 of a 1x1 decode; a dead TX chain 2 read 16.5 dB under chain 1.  The spacing cases, added
   2026-12-02, measured at 90% over tx2dead 2x1full: 2x1 +2.8, +2.5, +2.5 and -0.1 dB at 1wl, wl/2, wl/4 and 0wl,
   2x1full +5.5, +5.2, +5.2 and +3.1; 2x2 over 1x2 4.0, 3.6, 3.4 and 2.2 dB, the last being the Alamouti
   receiver's better estimates alone:
     ref      tx2dead 2x1full no worse than 1x1 by more than 0.5 dB at 50% and at 90%
     flat     2x1full 1.5 to 4.0 dB over 2x1 at 50%, the second antenna's power
     rayleigh at 90%: 2x1 at least 2.0 dB over tx2dead 2x1full, equal total power; 2x1full at least 4.5;
              2x2 at least 3.0 over 1x2
     wl/4     at 90%: 2x1 at least 1.5 dB over tx2dead 2x1full; 2x2 at least 2.5 over 1x2
     0wl      at 90%: 2x1 within 1.0 dB of tx2dead 2x1full, nothing gained and nothing lost; 2x1full at least
              2.0 over it, the second PA's power alone
     tx2dead  2x1 2.0 to 4.0 dB under 2x1full at 50%: half the power, nothing else lost
     time     a 2x1 decode at most 1.5 times a 1x1 decode
     info     with TX chain 2 dead, its power reads at least 12 dB under chain 1's at 16 dB and up
   Exit 0 when every grade passes. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "ofdm_cxmod.h"
#include "ofdm_cxdem.h"

#define NT 6
#define NSNR 12
#define NMODE 5
static const double SNR[NSNR] = { -4, -2, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18 };
enum { M_11, M_12, M_21, M_21F, M_22 };
static const char *MODEN[NMODE] = { "1x1", "1x2", "2x1", "2x1full", "2x2" };
enum { C_FLAT, C_RAY, C_D1, C_D2, C_D4, C_D0, C_DEAD, NCASE };
static const char *CASEN[NCASE] = { "flat", "rayleigh", "1wl", "wl/2", "wl/4", "0wl", "tx2dead" };
/* antenna spacing in wavelengths at both ends, a negative value for paths that fade on their own */
static const double SPACE[NCASE] = { -1.0, -1.0, 1.0, 0.5, 0.25, 0.0, -1.0 };

/* J0 by its power series, good to 1e-12 for the x a spacing of a few wavelengths gives */
static double bessel_j0(double x)
{
    double term = 1.0, tot = 1.0;
    int k;
    for (k = 1; k < 80 && fabs(term) > 1e-15; k++) { term *= -(x * x / 4.0) / ((double)k * k); tot += term; }
    return tot;
}

static unsigned long rs = 1;
static double ur(void) { rs = rs * 1103515245UL + 12345UL; return ((rs >> 8) & 0xFFFFFF) / 16777216.0 + 1e-9; }
static double gs(void) { double u = ur(), v = ur(); return sqrt(-2.0 * log(u)) * cos(6.283185307179586 * v); }

typedef struct { double r[NT], i[NT]; } taps;

/* h = S g S tap by tap, S the square root of the 2 antenna correlation matrix [1 rho; rho 1] at either end:
   S = [c s; s c], c^2+s^2 = 1 and 2cs = rho, so every path keeps mean power 1 */
static void correlate(taps h[2][2], double sp)
{
    double rho = bessel_j0(6.283185307179586 * sp), c = (sqrt(1.0 + rho) + sqrt(1.0 - rho)) / 2.0;
    double s = (sqrt(1.0 + rho) - sqrt(1.0 - rho)) / 2.0, S[2][2], w;
    taps g[2][2];
    int a, b, a2, b2, t;
    S[0][0] = S[1][1] = c; S[0][1] = S[1][0] = s;
    memcpy(g, h, sizeof g);
    for (a = 0; a < 2; a++)
        for (b = 0; b < 2; b++)
            for (t = 0; t < NT; t++) {
                h[a][b].r[t] = h[a][b].i[t] = 0.0;
                for (a2 = 0; a2 < 2; a2++)
                    for (b2 = 0; b2 < 2; b2++) {
                        w = S[a][a2] * S[b2][b];
                        h[a][b].r[t] += w * g[a2][b2].r[t]; h[a][b].i[t] += w * g[a2][b2].i[t];
                    }
            }
}

static void draw(taps *h, int fade)
{
    double sum = 0.0;
    int t;
    for (t = 0; t < NT; t++) {
        if (fade) { double a = exp(-t * 0.6); h->r[t] = gs() * sqrt(a / 2.0); h->i[t] = gs() * sqrt(a / 2.0); sum += a; }
        else { h->r[t] = t == 0; h->i[t] = 0.0; }
    }
    if (fade) for (t = 0; t < NT; t++) { h->r[t] /= sqrt(sum); h->i[t] /= sqrt(sum); }   /* mean power 1 */
}

/* y += g * (h conv x) */
static void conv(const double *x, long n, const taps *h, double g, double *y)
{
    long k;
    int t;
    for (k = 0; k < n; k++) {
        double r = 0.0, i = 0.0;
        for (t = 0; t < NT && t <= k; t++) {
            double a = x[2 * (k - t)], b = x[2 * (k - t) + 1];
            r += h->r[t] * a - h->i[t] * b; i += h->r[t] * b + h->i[t] * a;
        }
        y[2 * k] += g * r; y[2 * k + 1] += g * i;
    }
}

static void noise(double *y, long n, double nv)
{
    long k;
    for (k = 0; k < 2 * n; k++) y[k] = gs() * sqrt(nv / 2.0);
}

static double cross(const double *pct, double frac)
{
    int i;
    if (pct[0] >= frac) return -99.0;
    for (i = 1; i < NSNR; i++)
        if (pct[i] >= frac) return SNR[i - 1] + (SNR[i] - SNR[i - 1]) * (frac - pct[i - 1]) / (pct[i] - pct[i - 1]);
    return 99.0;
}

static void *must(size_t n) { void *p = calloc(1, n); if (!p) { puts("oom"); exit(2); } return p; }

int main(int argc, char **argv)
{
    ofdm_cxcfg x;
    ofdm_cxmod *m1, *m2;
    ofdm_cxdem *d1, *d2;
    size_t need, vneed;
    void *vm1, *vm2;
    int nd, k, *bat, fec = 2, bits = 2, trials = argc > 1 ? atoi(argv[1]) : 200, cs, si, tr, mode, fails = 0;
    long f1, f2, lead = 64, n, i;
    double *t1, *ta, *tb, *y0, *y1, p = 0.0, pct[NCASE][NMODE][NSNR], cpu[NMODE], p2gap = 99.0;
    long ncpu[NMODE];
    unsigned char chunk[4096], out[4096];
    const double rh = sqrt(0.5);
    for (mode = 0; mode < NMODE; mode++) { cpu[mode] = 0.0; ncpu[mode] = 0; }
    if (ofdm_cxcfg_build(&x, 256, 0.25, -20160, 20160, 8, 48000, 16, 256, 2, 0.08, 20.0, 32, 1)) { puts("cfg"); return 2; }
    nd = x.c.n_data_carriers;
    bat = (int *)must(sizeof(int) * nd);
    for (k = 0; k < nd; k++) bat[k] = bits;
    need = ofdm_cxmod_workspace_tx(&x, bat, fec, 1);
    if (!need || ofdm_cxmod_init_tx(&m1, must(need), need, &x, bat, fec, 1)) { puts("mod1"); return 2; }
    need = ofdm_cxmod_workspace_tx(&x, bat, fec, 2);
    if (!need || ofdm_cxmod_init_tx(&m2, must(need), need, &x, bat, fec, 2)) { puts("mod2"); return 2; }
    need = ofdm_cxdem_workspace_tx(&x, bat, fec, 1);
    if (!need || ofdm_cxdem_init_tx(&d1, must(need), need, &x, bat, fec, 1)) { puts("dem1"); return 2; }
    need = ofdm_cxdem_workspace_tx(&x, bat, fec, 2);
    if (!need || ofdm_cxdem_init_tx(&d2, must(need), need, &x, bat, fec, 2)) { puts("dem2"); return 2; }
    ofdm_cxdem_set_erasures(d1, 1); ofdm_cxdem_set_tracking(d1, 3);
    ofdm_cxdem_set_erasures(d2, 1); ofdm_cxdem_set_tracking(d2, argc > 2 ? atoi(argv[2]) : 3);
    vneed = ofdm_cxdem_div_workspace(&x); vm1 = must(vneed); vm2 = must(vneed);
    ofdm_cxdem_set_diversity(d1, OFDM_CXDEM_DIV_OFF, 0, 0);
    ofdm_cxdem_set_diversity(d2, OFDM_CXDEM_DIV_OFF, 0, 0);
    f1 = ofdm_cxmod_frame_samples(m1); f2 = ofdm_cxmod_frame_samples(m2);
    n = (f1 > f2 ? f1 : f2) + 2 * lead;
    t1 = (double *)must(sizeof(double) * 2 * n); ta = (double *)must(sizeof(double) * 2 * n);
    tb = (double *)must(sizeof(double) * 2 * n);
    y0 = (double *)must(sizeof(double) * 2 * n); y1 = (double *)must(sizeof(double) * 2 * n);
    printf("transmit diversity, frame level: n_fft 256, %d carriers x %d bits, FEC %d, %d B a frame, %d frames a point\n"
           "frame: %ld samples on one TX chain, %ld on two, %d and %d data symbols\n",
           nd, bits, fec, x.c.chunk_bytes, trials, f1, f2, ofdm_cxmod_data_syms(m1), ofdm_cxmod_data_syms(m2));
    for (cs = 0; cs < NCASE; cs++) {
        if (SPACE[cs] >= 0.0)
            printf("\nantennas %.2f wavelengths apart at both ends, fades of two chains correlate %.2f",
                   SPACE[cs], bessel_j0(6.283185307179586 * SPACE[cs]));
        printf("\n%-9s SNR dB:", CASEN[cs]);
        for (si = 0; si < NSNR; si++) printf(" %5.0f", SNR[si]);
        printf("\n");
        for (si = 0; si < NSNR; si++) {
            int ok[NMODE];
            for (mode = 0; mode < NMODE; mode++) ok[mode] = 0;
            rs = 1000UL * (cs + 1) + si;
            for (tr = 0; tr < trials; tr++) {
                ofdm_cxdem_out info;
                taps h[2][2];                        /* h[tx][rx] */
                double nv;
                int a, b;
                for (k = 0; k < x.c.chunk_bytes; k++) chunk[k] = (unsigned char)(ur() * 256.0);
                memset(t1, 0, sizeof(double) * 2 * n); memset(ta, 0, sizeof(double) * 2 * n); memset(tb, 0, sizeof(double) * 2 * n);
                if (ofdm_cxmod_frame(m1, (unsigned)tr, chunk, t1 + 2 * lead, f1) != f1) { puts("enc1"); return 2; }
                if (ofdm_cxmod_frame_tx(m2, (unsigned)tr, chunk, ta + 2 * lead, tb + 2 * lead, f2) != f2) { puts("enc2"); return 2; }
                if (p == 0.0) { for (i = 0; i < n; i++) p += t1[2 * i] * t1[2 * i] + t1[2 * i + 1] * t1[2 * i + 1]; p /= f1; }
                for (a = 0; a < 2; a++) for (b = 0; b < 2; b++) draw(&h[a][b], cs != C_FLAT);
                if (SPACE[cs] >= 0.0) correlate(h, SPACE[cs]);
                nv = p / pow(10.0, SNR[si] / 10.0);
                for (mode = 0; mode < NMODE; mode++) {
                    int rc, two_rx = mode == M_12 || mode == M_22;
                    double g = mode == M_21 || mode == M_22 ? rh : 1.0, g2 = cs == C_DEAD ? 0.0 : g;
                    clock_t c0;
                    noise(y0, n, nv);
                    if (two_rx) noise(y1, n, nv);
                    if (mode <= M_12) {
                        conv(t1, n, &h[0][0], 1.0, y0);
                        if (two_rx) conv(t1, n, &h[0][1], 1.0, y1);
                    } else {
                        conv(ta, n, &h[0][0], g, y0); conv(tb, n, &h[1][0], g2, y0);
                        if (two_rx) { conv(ta, n, &h[0][1], g, y1); conv(tb, n, &h[1][1], g2, y1); }
                    }
                    c0 = clock();
                    if (mode == M_11)
                        rc = ofdm_cxdem_frame(d1, y0, (int)n, (int)lead, 0.0, out, sizeof out, &info);
                    else if (mode == M_12) {
                        ofdm_cxdem_set_diversity(d1, OFDM_CXDEM_DIV_MRC, vm1, vneed);
                        rc = ofdm_cxdem_frame_div(d1, y0, (int)n, (int)lead, y1, n, lead, 0.0, out, sizeof out, &info);
                        ofdm_cxdem_set_diversity(d1, OFDM_CXDEM_DIV_OFF, 0, 0);
                    } else if (mode == M_22) {
                        ofdm_cxdem_set_diversity(d2, OFDM_CXDEM_DIV_MRC, vm2, vneed);
                        rc = ofdm_cxdem_frame_div(d2, y0, (int)n, (int)lead, y1, n, lead, 0.0, out, sizeof out, &info);
                        ofdm_cxdem_set_diversity(d2, OFDM_CXDEM_DIV_OFF, 0, 0);
                    } else {
                        rc = ofdm_cxdem_frame(d2, y0, (int)n, (int)lead, 0.0, out, sizeof out, &info);
                        if (mode == M_21F && cs == C_DEAD && SNR[si] >= 16.0) {
                            double q1, q2;
                            if (ofdm_cxdem_stbc_info(d2, &q1, &q2) == 1 && q1 - q2 < p2gap) p2gap = q1 - q2;
                        }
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
            printf("  %-7s gain over 1x1: %+.1f dB at 50%%, %+.1f dB at 90%%\n", MODEN[mode],
                   cross(pct[cs][0], 0.5) - cross(pct[cs][mode], 0.5), cross(pct[cs][0], 0.9) - cross(pct[cs][mode], 0.9));
    }
    printf("\ndecode time a frame:");
    for (mode = 0; mode < NMODE; mode++) printf(" %s %.0f us", MODEN[mode], 1e6 * cpu[mode] / ncpu[mode]);
    printf("\nTX chain 2 dead: its power read %.1f dB under chain 1's at the least\n\n", p2gap);
    {
        double g;
#define X(c, mo, f) cross(pct[c][mo], f)
        g = X(C_DEAD, M_21F, 0.5) - X(C_DEAD, M_11, 0.5);
        if (g > 0.5) { printf("FAIL ref: tx2dead 2x1full %.1f dB over 1x1 at 50%%, more than 0.5\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_DEAD, M_11, 0.9);
        if (g > 0.5) { printf("FAIL ref: tx2dead 2x1full %.1f dB over 1x1 at 90%%, more than 0.5\n", g); fails++; }
        g = X(C_FLAT, M_21, 0.5) - X(C_FLAT, M_21F, 0.5);
        if (g < 1.5 || g > 4.0) { printf("FAIL flat: 2x1full %.1f dB over 2x1 at 50%%, not 1.5 .. 4\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_RAY, M_21, 0.9);
        if (g < 2.0) { printf("FAIL rayleigh: 2x1 %.1f dB over tx2dead 2x1full at 90%%, under 2\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_RAY, M_21F, 0.9);
        if (g < 4.5) { printf("FAIL rayleigh: 2x1full %.1f dB over tx2dead 2x1full at 90%%, under 4.5\n", g); fails++; }
        g = X(C_RAY, M_12, 0.9) - X(C_RAY, M_22, 0.9);
        if (g < 3.0) { printf("FAIL rayleigh: 2x2 %.1f dB over 1x2 at 90%%, under 3\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_D4, M_21, 0.9);
        if (g < 1.5) { printf("FAIL wl/4: 2x1 %.1f dB over tx2dead 2x1full at 90%%, under 1.5\n", g); fails++; }
        g = X(C_D4, M_12, 0.9) - X(C_D4, M_22, 0.9);
        if (g < 2.5) { printf("FAIL wl/4: 2x2 %.1f dB over 1x2 at 90%%, under 2.5\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_D0, M_21, 0.9);
        if (fabs(g) > 1.0) { printf("FAIL 0wl: 2x1 %+.1f dB over tx2dead 2x1full at 90%%, not within 1\n", g); fails++; }
        g = X(C_DEAD, M_21F, 0.9) - X(C_D0, M_21F, 0.9);
        if (g < 2.0) { printf("FAIL 0wl: 2x1full %.1f dB over tx2dead 2x1full at 90%%, under 2\n", g); fails++; }
        g = X(C_DEAD, M_21, 0.5) - X(C_DEAD, M_21F, 0.5);
        if (g < 2.0 || g > 4.0) { printf("FAIL tx2dead: 2x1 %.1f dB under 2x1full at 50%%, not 2 .. 4\n", g); fails++; }
        if (cpu[M_21] / ncpu[M_21] > 1.5 * cpu[M_11] / ncpu[M_11]) {
            printf("FAIL time: a 2x1 decode %.2f of a 1x1 decode, over 1.5\n", cpu[M_21] / ncpu[M_21] / (cpu[M_11] / ncpu[M_11]));
            fails++;
        }
        if (p2gap < 12.0) { printf("FAIL info: dead TX chain 2 read only %.1f dB under chain 1\n", p2gap); fails++; }
    }
    printf("%s %d problem(s)\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
