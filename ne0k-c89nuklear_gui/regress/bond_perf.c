/* SPDX-License-Identifier: MIT */
/* bond_perf.c -- the link bond's throughput and CPU over real one-way legs: iq_link one way at a chosen sample rate
   and table, the bond striping or protecting a stream of messages over them, in virtual time.
   from ne0k-c89nuklear_gui/: O=../audiotestserver/tests/OFDM/c; C=../audiotestserver/tests/c; gcc -O2 -DOFDM_C89_MATH
   -I. -I$O -I$C regress/bond_perf.c bond.c iq_link.c $O/ofdm_cx*.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c
   $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c $C/rs255.c -lm -o /tmp/bond_perf
   /tmp/bond_perf [key=value ...]

   keys, defaults in brackets:
     fs        each leg's sample rate, S/s [2000000]          legs     I/Q legs, 1 .. 3 [2]
     bits      bits a carrier on every leg's fixed table [4]  snr      dB on every leg [28]
     spread    stripe, parity or mirror [stripe]              msg      bytes a message [32768]
     total     bytes to deliver [4000000]                     air      seconds of air at most [30]
     seg       bond segment bytes [1024]                       gap_ms   iq_link frame_gap_ms [20]
     want_mbps goodput to grade against, Mbit/s [2]           max_load each end's CPU over air time at most [0.8]
     layer     1: the bond alone over ideal legs, no PHY, its Mbit/s of CPU [0]
     taper     iq_link taper_ms, -1 its default [-1]           ppm      scales the legs' clock errors, +20/-30/+12 [1]

   Each leg has its own clock error, CFO and noise and starts on default_bits with no handshake, as a bond leg does.
   The sender is one host: its bond, the TX links' poll and modulation.  The receiver is another: the RX links' feed,
   poll and demodulation and its bond.  Each end's CPU is timed alone, the channel model never, and set against the
   air time: a load of 1.0 is one core kept busy.  It passes when every message arrives intact, the goodput over the
   air time reaches want_mbps, and both loads stay under max_load. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "bond.h"
#include "iq_link.h"

typedef struct { double ppm, cfo, rms, rpos, ph, credit; float *ti, *tq; long tn, cap; float *hi, *hq; long hbase, hn; iql *qt, *qr; } leg_t;
static leg_t L[4];
static bond *BA, *BB;
static double T, cpu_tx, cpu_rx;
static long got, got_bytes, wrong;
static int NL, BLK, FS;
static double PPM = 1.0;                         /* ppm= scales every leg's clock error */
static double TAPER = -1.0;                     /* taper= on the command line, ms; -1 the iq_link default */
static unsigned char *want;                      /* the stream: message i is want + i * msg */
static int MSG;
static long NMSG;
static unsigned long rs = 7;
static double ur(void) { rs = rs * 1103515245UL + 12345UL; return ((rs >> 8) & 0xFFFFFF) / 16777216.0 + 1e-9; }
static double gs(void) { double u = ur(), v = ur(); return sqrt(-2.0 * log(u)) * cos(6.283185307179586 * v); }
static double now_cpu(void) { return (double)clock() / CLOCKS_PER_SEC; }

static int q_play(void *u, const float *i, const float *q, long n)
{
    leg_t *g = (leg_t *)u;
    if (g->tn + n > g->cap) return -1;
    memcpy(g->ti + g->tn, i, n * sizeof(float)); memcpy(g->tq + g->tn, q, n * sizeof(float)); g->tn += n;
    return 0;
}
static long q_pend(void *u) { return ((leg_t *)u)->tn; }
static void nolog(void *u, const char *s) { (void)u; if (getenv("V")) printf("    [%.2f] %s\n", T, s); }
static void q_dl(void *u, const unsigned char *d, long n) { leg_t *g = (leg_t *)u; bond_rx(BB, (int)(g - L), d, (int)n, T * 1.00013 + 77); }
static void q_sent(void *u, int ok, const char *w) { (void)u; (void)ok; (void)w; }

static int room(void *u, int k) { (void)u; return iql_oneway_room(L[k].qt); }
static int sendf(void *u, int k, const unsigned char *d, int n) { char w[200]; (void)u; return iql_send(L[k].qt, d, n, w, 200); }
static int idle(void *u, int k) { iql_status s; (void)u; iql_get(L[k].qt, &s); return !s.sending; }
static void dlv(void *u, int o, const unsigned char *d, int n)
{
    long i;
    (void)u; (void)o;
    for (i = 0; i < NMSG; i++) if (n == MSG && !memcmp(want + i * (long)MSG, d, (size_t)n)) break;
    if (i == NMSG) wrong++;
    got++; got_bytes += n;
}
static void blog(void *u, const char *s) { if (getenv("V")) printf("  %c[%.2f] %s\n", u ? 'B' : 'A', T, s); }

/* one block of the receiver's clock: the sender's clock runs ppm fast, so the sender sounds BLK * (1 + ppm) of its
   samples meanwhile, silence when its queue is empty; they are read back at that step, then CFO and noise.  Outside
   the timed spans */
static void chan(int k, float *oi, float *oq, double snr)
{
    leg_t *g = &L[k];
    long i, nsrc, take;
    double step = 1.0 + g->ppm * 1e-6, sig = g->rms * pow(10.0, -snr / 20.0) / sqrt(2.0), w = 6.283185307179586 * g->cfo / FS;
    g->credit += BLK * step;
    nsrc = (long)g->credit; g->credit -= nsrc;
    take = g->tn < nsrc ? g->tn : nsrc;
    if (g->hn + nsrc > 4L * BLK) {
        long d = g->hn - BLK;
        memmove(g->hi, g->hi + d, (g->hn - d) * sizeof(float)); memmove(g->hq, g->hq + d, (g->hn - d) * sizeof(float));
        g->hbase += d; g->hn -= d;
    }
    for (i = 0; i < nsrc; i++) { g->hi[g->hn + i] = i < take ? g->ti[i] : 0.0f; g->hq[g->hn + i] = i < take ? g->tq[i] : 0.0f; }
    g->hn += nsrc;
    memmove(g->ti, g->ti + take, (g->tn - take) * sizeof(float)); memmove(g->tq, g->tq + take, (g->tn - take) * sizeof(float)); g->tn -= take;
    for (i = 0; i < BLK; i++) {
        double p = g->rpos - g->hbase, f, vi, vq, c = cos(g->ph), s = sin(g->ph);
        long a = (long)p;
        if (a + 1 >= g->hn) a = g->hn - 2;
        f = p - a;
        vi = g->hi[a] * (1 - f) + g->hi[a + 1] * f; vq = g->hq[a] * (1 - f) + g->hq[a + 1] * f;
        oi[i] = (float)(vi * c - vq * s + sig * gs()); oq[i] = (float)(vi * s + vq * c + sig * gs());
        g->ph += w; if (g->ph > 6.283185307179586) g->ph -= 6.283185307179586;
        g->rpos += step;
    }
}

static const char *arg(int argc, char **argv, const char *k, const char *d)
{
    int i;
    size_t n = strlen(k);
    for (i = 1; i < argc; i++) if (!strncmp(argv[i], k, n) && argv[i][n] == '=') return argv[i] + n + 1;
    return d;
}

/* layer=1: the bond alone, every leg ideal and always ready, each send handed straight to the receiver's bond: what
   bond.c itself costs a megabit, both ends on this one core */
static int l_room(void *u, int k) { (void)u; (void)k; return 4096; }
static int l_send(void *u, int k, const unsigned char *d, int n) { (void)u; bond_rx(BB, k, d, n, T); return 0; }
static int l_idle(void *u, int k) { (void)u; (void)k; return 1; }
static int layer_only(int nl, int spread, int seg, double want_mbps)
{
    bond_cfg c;
    bond_io io;
    char e[200];
    long m = 0;
    int k;
    double t0, cpu, mbps;
    bond_cfg_default(&c); c.node_id = 1; c.peer_id = 2; c.spread = spread; c.arq = 0; c.seg_bytes = seg; c.max_msg = MSG;
    c.rx_msgs = 16;
    for (k = 1; k <= nl; k++) c.leg[k] = BOND_LEG_TX;
    memset(&io, 0, sizeof io); io.room = l_room; io.send = l_send; io.idle = l_idle; io.deliver = dlv; io.log = blog;
    if (!(BA = bond_new(&c, &io, e, 200))) { printf("bond A: %s\n", e); return 2; }
    c.node_id = 2; c.peer_id = 1;
    for (k = 1; k <= nl; k++) c.leg[k] = BOND_LEG_RX;
    io.u = (void *)1;
    if (!(BB = bond_new(&c, &io, e, 200))) { printf("bond B: %s\n", e); return 2; }
    t0 = now_cpu();
    for (T = 0.0; got < NMSG && T < 1e6; T += 0.001) {
        bond_status s;
        bond_get(BA, &s);
        while (m < NMSG && s.queued < 2 && !bond_send(BA, want + m * (long)MSG, MSG, T, e, 200)) { m++; bond_get(BA, &s); }
        bond_poll(BA, T); bond_poll(BB, T);
    }
    cpu = now_cpu() - t0;
    mbps = cpu > 0.0 ? got_bytes * 8.0 / cpu / 1e6 : 0.0;
    printf("bond layer alone, %d leg(s), %d B segments, %d B messages: %ld/%ld delivered, %ld wrong, %.2f s CPU, %.0f Mbit/s\n",
           nl, seg, MSG, got, NMSG, wrong, cpu, mbps);
    k = got < NMSG || wrong || mbps < want_mbps;
    printf("%s\n", k ? "FAIL" : "PASS");
    return k;
}

int main(int argc, char **argv)
{
    int k, bits, seg, gap, spread, fails = 0, layer;
    long total, m = 0, i;
    double snr, air, want_mbps, max_load, t_first = -1.0, t_done = -1.0, mbps, ltx, lrx;
    const char *sp;
    char e[300];
    bond_cfg c;
    bond_io io;
    float *oi, *oq;
    FS = atoi(arg(argc, argv, "fs", "2000000"));
    NL = atoi(arg(argc, argv, "legs", "2"));
    bits = atoi(arg(argc, argv, "bits", "4"));
    snr = atof(arg(argc, argv, "snr", "28"));
    MSG = atoi(arg(argc, argv, "msg", "32768"));
    total = atol(arg(argc, argv, "total", "4000000"));
    air = atof(arg(argc, argv, "air", "30"));
    seg = atoi(arg(argc, argv, "seg", "1024"));
    gap = atoi(arg(argc, argv, "gap_ms", "20"));
    want_mbps = atof(arg(argc, argv, "want_mbps", "2"));
    max_load = atof(arg(argc, argv, "max_load", "0.8"));
    layer = atoi(arg(argc, argv, "layer", "0"));
    TAPER = atof(arg(argc, argv, "taper", "-1"));
    PPM = atof(arg(argc, argv, "ppm", "1"));
    sp = arg(argc, argv, "spread", "stripe");
    spread = !strcmp(sp, "parity") ? BOND_PARITY : !strcmp(sp, "mirror") ? BOND_MIRROR : BOND_STRIPE;
    if (NL < 1 || NL > 3 || MSG < 64 || MSG > BOND_MSG_LIMIT) { puts("legs 1 .. 3, msg 64 .. 65531"); return 2; }
    NMSG = (total + MSG - 1) / MSG;
    want = (unsigned char *)malloc((size_t)NMSG * MSG);
    for (i = 0; i < NMSG * MSG; i++) want[i] = (unsigned char)(ur() * 256.0);
    if (layer) return layer_only(NL, spread, seg, want_mbps);
    BLK = FS / 50;
    oi = (float *)malloc(BLK * sizeof(float)); oq = (float *)malloc(BLK * sizeof(float));
    for (k = 1; k <= NL; k++) {
        leg_t *g = &L[k];
        iql_cfg q;
        iql_io a, b;
        g->ppm = PPM * (k == 1 ? 20 : k == 2 ? -30 : 12); g->cfo = FS * (k == 1 ? 2e-5 : -1.5e-5);
        g->cap = (long)FS * 4; g->ti = (float *)malloc(g->cap * sizeof(float)); g->tq = (float *)malloc(g->cap * sizeof(float));
        g->hi = (float *)calloc(5L * BLK, sizeof(float)); g->hq = (float *)calloc(5L * BLK, sizeof(float)); g->hn = 16; g->rpos = 4;
        iql_cfg_default(&q, FS, 1, 2); q.oneway = 1; q.default_bits = bits; q.frame_gap_ms = gap;
        if (TAPER >= 0.0) q.taper_ms = TAPER;
        memset(&a, 0, sizeof a); a.u = g; a.play = q_play; a.tx_pending = q_pend; a.log = nolog; a.sent = q_sent;
        if (!(g->qt = iql_new(&q, &a, e, 300))) { printf("iql tx: %s\n", e); return 2; }
        q.oneway = 2; q.node_id = 2; q.peer_id = 1; b = a; b.deliver = q_dl;
        if (!(g->qr = iql_new(&q, &b, e, 300))) { printf("iql rx: %s\n", e); return 2; }
        iql_start(g->qt, 0); iql_start(g->qr, 0); g->rms = q.tx_rms;
    }
    bond_cfg_default(&c); c.node_id = 1; c.peer_id = 2; c.spread = spread; c.arq = 0; c.seg_bytes = seg; c.max_msg = MSG;
    c.hold_s = 600.0; c.rx_msgs = 16;
    for (k = 1; k <= NL; k++) c.leg[k] = BOND_LEG_TX;
    memset(&io, 0, sizeof io); io.room = room; io.send = sendf; io.idle = idle; io.deliver = dlv; io.log = blog; io.u = 0;
    if (!(BA = bond_new(&c, &io, e, 300))) { printf("bond A: %s\n", e); return 2; }
    c.node_id = 2; c.peer_id = 1;
    for (k = 1; k <= NL; k++) c.leg[k] = BOND_LEG_RX;
    io.u = (void *)1;
    if (!(BB = bond_new(&c, &io, e, 300))) { printf("bond B: %s\n", e); return 2; }
    printf("bond over %d I/Q leg(s) at %d S/s, %d bits a carrier, %.0f dB, %s, %d B messages, %d B segments, frame gap %d ms, "
           "sender clocks %+.0f/%+.0f/%+.0f ppm\n", NL, FS, bits, snr, sp, MSG, seg, gap, L[1].ppm, L[2].ppm, L[3].ppm);
    for (T = 0.0; T < air && got < NMSG; T += (double)BLK / FS) {
        bond_status s;
        double t0 = now_cpu();
        bond_get(BA, &s);
        while (m < NMSG && s.queued < 2) {
            if (bond_send(BA, want + m * (long)MSG, MSG, T, e, 300)) break;
            if (t_first < 0.0) t_first = T;
            m++; bond_get(BA, &s);
        }
        for (k = 1; k <= NL; k++) iql_poll(L[k].qt, T);
        bond_poll(BA, T);
        cpu_tx += now_cpu() - t0;
        for (k = 1; k <= NL; k++) {
            chan(k, oi, oq, snr);
            t0 = now_cpu();
            iql_feed(L[k].qr, oi, oq, BLK, 0);
            iql_poll(L[k].qr, T * 1.00013 + 77);
            cpu_rx += now_cpu() - t0;
        }
        t0 = now_cpu();
        bond_poll(BB, T * 1.00013 + 77);
        cpu_rx += now_cpu() - t0;
        if (got >= NMSG && t_done < 0.0) t_done = T;
    }
    if (t_done < 0.0) t_done = T;
    {
        bond_status a, b;
        bond_get(BA, &a); bond_get(BB, &b);
        air = t_done - (t_first < 0.0 ? 0.0 : t_first);
        mbps = air > 0.0 ? got_bytes * 8.0 / air / 1e6 : 0.0;
        ltx = cpu_tx / T; lrx = cpu_rx / T;
        printf("delivered %ld/%ld messages, %ld B in %.2f s of air: %.2f Mbit/s goodput; %ld wrong\n", got, NMSG, got_bytes, air, mbps, wrong);
        printf("per leg TX bytes %ld/%ld/%ld  RX segs %ld/%ld/%ld  bad CRC %ld/%ld/%ld  rebuilt %ld\n", a.tx_bytes[1], a.tx_bytes[2],
               a.tx_bytes[3], b.rx_segs_leg[1], b.rx_segs_leg[2], b.rx_segs_leg[3], b.rx_bad_leg[1], b.rx_bad_leg[2], b.rx_bad_leg[3], b.rx_rebuilt);
        for (k = 1; k <= NL; k++) {
            iql_status q;
            iql_get(L[k].qr, &q);
            { iql_status t; iql_get(L[k].qt, &t);
              printf("leg %d TX frames %ld, RX frames ok %ld bad %ld, messages delivered %ld\n", k, t.tx_frames, q.frames_ok, q.frames_bad, q.delivered); }
        }
        printf("CPU over %.2f s of air: sender %.2f s, load %.2f; receiver %.2f s, load %.2f\n", T, cpu_tx, ltx, cpu_rx, lrx);
        if (got < NMSG) { printf("FAIL %ld of %ld messages delivered\n", got, NMSG); fails++; }
        if (wrong) { printf("FAIL %ld messages delivered wrong\n", wrong); fails++; }
        if (mbps < want_mbps) { printf("FAIL goodput %.2f Mbit/s under %.2f\n", mbps, want_mbps); fails++; }
        if (ltx > max_load) { printf("FAIL sender load %.2f over %.2f\n", ltx, max_load); fails++; }
        if (lrx > max_load) { printf("FAIL receiver load %.2f over %.2f\n", lrx, max_load); fails++; }
    }
    printf("%s %d problem(s)\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
