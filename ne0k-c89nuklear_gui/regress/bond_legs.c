/* SPDX-License-Identifier: MIT */
/* bond_legs.c -- bond.c over the real legs: iq_link one way and the hs_link broadcast carrier on a fixed table.
   from ne0k-c89nuklear_gui/: O=../audiotestserver/tests/OFDM/c; C=../audiotestserver/tests/c; gcc -O2 -DOFDM_C89_MATH
   -DOFDM_HS_BAT_MAX=1544 -I. -I$O -I$C regress/bond_legs.c bond.c iq_link.c hs_link.c mel.c batstore.c cca.c fftc.c hs_msg.c
   hs_dec.c hs_probe.c hs_wire.c ql_frame.c dx_filt.c dx_ec.c $O/ofdm_cx*.c $O/ofdm_fdd.c $O/ofdm_hs.c $O/ofdm_cfg.c $O/ofdm_fft.c
   $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c
   $C/rs255.c -lm -o /tmp/bond_legs; /tmp/bond_legs SPREAD NMSG BYTES SNR_DB KILL_LEG LEG_MASK */
/* bond over real legs: iq_link one-way and the hs_link broadcast carrier preset on a flat table, each leg with its own
   sample clock error, CFO and noise; virtual time in 20 ms blocks.  args: spread(0 stripe 1 parity 2 mirror) nmsg msgB
   snr_db kill_leg(0 none) legs_mask(bit1 iq1 bit2 iq2 bit3 audio) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bond.h"
#include "iq_link.h"
#include "hs_link.h"
#include "hs_wire.h"
#define FS 48000
#define BLK 960
#define TXCAP (FS * 60)
typedef struct { int on, iq; double ppm, cfo, snr_db, rms; float *ti, *tq; long tn;
  double rpos, credit; float hi[8192], hq[8192]; long hbase, hn; double ph;
  iql *qt, *qr; hsl *ht, *hr; long sent_i; } leg_t;
static leg_t L[4]; static bond *BA, *BB; static double T; static long got_b; static int kill;
static unsigned char want[64][8192]; static int wantn[64], nsent;
static double gauss(void) { double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = rand() / (RAND_MAX + 1.0); return sqrt(-2 * log(u)) * cos(6.283185307 * v); }
/* tx side io */
static int q_play(void *u, const float *i, const float *q, long n) { leg_t *g = u; if (g->tn + n > TXCAP) return -1;
  memcpy(g->ti + g->tn, i, n * 4); memcpy(g->tq + g->tn, q, n * 4); g->tn += n; return 0; }
static long q_pend(void *u) { return ((leg_t *)u)->tn; }
static int h_play(void *u, const float *x, long n, int id) { leg_t *g = u; (void)id; if (g->tn + n > TXCAP) return -1;
  memcpy(g->ti + g->tn, x, n * 4); memset(g->tq + g->tn, 0, n * 4); g->tn += n; return 0; }
static int h_stream(void *u, const float *x, long n) { return h_play(u, x, n, 0); }
static int h_busy(void *u) { return ((leg_t *)u)->tn > 0; }
static long h_pend(void *u) { return ((leg_t *)u)->tn; }
static void nolog(void *u, const char *s) { (void)u; if (getenv("V")) printf("    [%.1f] %s\n", T, s); }
static void q_dl(void *u, const unsigned char *d, long n) { leg_t *g = u; bond_rx(BB, (int)(g - L), d, (int)n, T * 1.00013 + 77); }
static void h_dl(void *u, const unsigned char *d, int n, int seq, double e) { leg_t *g = u; (void)seq; (void)e; bond_rx(BB, (int)(g - L), d, n, T * 1.00013 + 77); }
static void q_sent(void *u, int ok, const char *w) { (void)u; (void)ok; (void)w; }
static void h_sent(void *u, int ok) { (void)u; (void)ok; }
/* bond io at A */
static int room(void *u, int k) { (void)u; if (!L[k].on) return 0;
  if (L[k].iq) return iql_oneway_room(L[k].qt);
  { hsl_status s; hsl_get(L[k].ht, &s); return s.state == HSL_UP && !s.bcast_backlog ? s.bcast_chunk : 0; } }
static int sendf(void *u, int k, const unsigned char *d, int n) { char w[200]; (void)u;
  return L[k].iq ? iql_send(L[k].qt, d, n, w, 200) : hsl_send(L[k].ht, d, n, w, 200); }
static int idle(void *u, int k) { (void)u; if (L[k].iq) { iql_status s; iql_get(L[k].qt, &s); return !s.sending; }
  { hsl_status s; hsl_get(L[k].ht, &s); return !s.bcast_backlog; } }
static void dlv(void *u, int o, const unsigned char *d, int n) { int i, ok = 0; (void)u; (void)o;
  for (i = 0; i < nsent; i++) if (wantn[i] == n && !memcmp(want[i], d, n)) ok = 1;
  if (!ok) printf("  WRONG DATA\n"); got_b++; }
static void blog(void *u, const char *s) { if (getenv("V")) printf("  %c[%.1f] %s\n", u ? 'B' : 'A', T, s); }
/* one block of the receiver's clock: the sender's clock runs ppm fast, so it sounds BLK * (1 + ppm) samples meanwhile,
   read back at that step -> cfo -> noise -> RX */
static void chan(int k) { leg_t *g = &L[k]; long n = BLK, i; float oi[BLK], oq[BLK]; double step = 1.0 + g->ppm * 1e-6, sig = g->rms * pow(10, -g->snr_db / 20);
  /* append BLK source samples to history */
  long nsrc, take;
  g->credit += BLK * step; nsrc = (long)g->credit; g->credit -= nsrc; take = g->tn < nsrc ? g->tn : nsrc;
  if (g->hn + nsrc > 8192) { long d = g->hn - 4096; memmove(g->hi, g->hi + d, (g->hn - d) * 4); memmove(g->hq, g->hq + d, (g->hn - d) * 4); g->hbase += d; g->hn -= d; }
  for (i = 0; i < nsrc; i++) { g->hi[g->hn + i] = i < take && k != kill ? g->ti[i] : 0; g->hq[g->hn + i] = i < take && k != kill ? g->tq[i] : 0; }
  g->hn += nsrc; memmove(g->ti, g->ti + take, (g->tn - take) * 4); memmove(g->tq, g->tq + take, (g->tn - take) * 4); g->tn -= take;
  for (i = 0; i < n; i++) { double p = g->rpos - g->hbase; long a = (long)p; double f = p - a, vi, vq, c, s;
    if (a + 1 >= g->hn) a = g->hn - 2;
    vi = g->hi[a] * (1 - f) + g->hi[a + 1] * f; vq = g->hq[a] * (1 - f) + g->hq[a + 1] * f;
    if (g->iq) { c = cos(g->ph); s = sin(g->ph); oi[i] = (float)(vi * c - vq * s + sig * gauss() / sqrt(2)); oq[i] = (float)(vi * s + vq * c + sig * gauss() / sqrt(2)); g->ph += 6.283185307 * g->cfo / FS; }
    else { oi[i] = (float)(vi + sig * gauss()); oq[i] = 0; }
    g->rpos += step; }
  if (g->iq) iql_feed(g->qr, oi, oq, n, 0); else hsl_feed(g->hr, oi, n, 0); }
int main(int argc, char **argv) {
  int spread = argc > 1 ? atoi(argv[1]) : 1, nmsg = argc > 2 ? atoi(argv[2]) : 8, mb = argc > 3 ? atoi(argv[3]) : 300, mask = argc > 6 ? atoi(argv[6]) : 7, k, m = 0;
  double snr = argc > 4 ? atof(argv[4]) : 15, tmax = 1500; char e[300]; bond_cfg c; bond_io io;
  kill = argc > 5 ? atoi(argv[5]) : 0; srand(3);
  for (k = 1; k <= 3; k++) { leg_t *g = &L[k]; g->on = mask >> (k - 1) & 1; if (!g->on) continue; g->iq = k < 3; g->snr_db = snr;
    g->ppm = k == 1 ? 80 : k == 2 ? -120 : 60; g->cfo = k == 1 ? 37 : -23; g->ti = malloc(TXCAP * 4); g->tq = malloc(TXCAP * 4); g->hn = 16; g->rpos = 4;
    if (g->iq) { iql_cfg q; iql_io a, b; iql_cfg_default(&q, FS, 1, 15); q.oneway = 1; q.default_bits = 2;
      memset(&a, 0, sizeof a); a.u = g; a.play = q_play; a.tx_pending = q_pend; a.log = nolog; a.sent = q_sent;
      g->qt = iql_new(&q, &a, e, 300); if (!g->qt) { printf("iql tx: %s\n", e); return 1; }
      q.oneway = 2; q.node_id = 2; q.peer_id = 1; b = a; b.deliver = q_dl; g->qr = iql_new(&q, &b, e, 300); if (!g->qr) { printf("iql rx: %s\n", e); return 1; }
      iql_start(g->qt, 0); iql_start(g->qr, 0); g->rms = q.tx_rms; }
    else { hsl_cfg h; hsl_io a, b; hsl_status st; static int bat[HSW_MAX_CARRIERS]; unsigned char w[HSW_MAX_BYTES]; int i, wl;
      hsl_defaults(&h); h.probe.fs = FS; h.mode = HSL_MODE_BCAST; h.chunk_bytes = 64; h.initiator = 1; h.sender = 0; h.node_id = 1; h.peer_id = 15; h.ignore_busy = 1;
      memset(&a, 0, sizeof a); a.u = g; a.play = h_play; a.stream = h_stream; a.tx_busy = h_busy; a.tx_pending = h_pend; a.log = nolog; a.sent = h_sent;
      g->ht = hsl_new(&h, &a, e, 300); if (!g->ht) { printf("hsl tx: %s\n", e); return 1; }
      h.initiator = 0; h.node_id = 2; h.peer_id = 1; b = a; b.deliver = h_dl; g->hr = hsl_new(&h, &b, e, 300);
      hsl_get(g->ht, &st); for (i = 0; i < st.n_data; i++) bat[i] = 2; wl = hsw_bat_to_bytes(bat, st.n_data, w, sizeof w);
      if (hsl_preset(g->ht, w, wl, w, wl, 0) || hsl_preset(g->hr, w, wl, w, wl, 0)) { printf("preset failed\n"); return 1; }
      g->rms = 0.3 / 3.5; printf("audio leg: %d carriers\n", st.n_data); } }
  bond_cfg_default(&c); c.node_id = 1; c.peer_id = 2; c.spread = spread; c.arq = 0; c.seg_bytes = 45;
  for (k = 1; k <= 3; k++) c.leg[k] = L[k].on ? BOND_LEG_TX : 0;
  memset(&io, 0, sizeof io); io.room = room; io.send = sendf; io.idle = idle; io.deliver = dlv; io.log = blog; io.u = 0;
  BA = bond_new(&c, &io, e, 300);
  c.node_id = 2; c.peer_id = 1; for (k = 1; k <= 3; k++) c.leg[k] = L[k].on ? BOND_LEG_RX : 0; io.u = (void *)1; BB = bond_new(&c, &io, e, 300);
  for (T = 0; T < tmax; T += (double)BLK / FS) {
    bond_status s; bond_get(BA, &s);
    if (m < nmsg && s.queued < 2) { int i; for (i = 0; i < mb; i++) want[m][i] = rand(); wantn[m] = mb; if (!bond_send(BA, want[m], mb, T, e, 300)) nsent = ++m; }
    for (k = 1; k <= 3; k++) if (L[k].on) { chan(k);
      if (L[k].iq) { iql_poll(L[k].qt, T); iql_poll(L[k].qr, T * 1.00013 + 77); } else { hsl_poll(L[k].ht, T); hsl_poll(L[k].hr, T * 1.00013 + 77); } }
    bond_poll(BA, T); bond_poll(BB, T * 1.00013 + 77);
    if (got_b >= nmsg) break; }
  { bond_status a, b; bond_get(BA, &a); bond_get(BB, &b);
    printf("spread %d snr %.0f kill %d mask %d: delivered %ld/%d in %.0f s (%.0f B/s)  segs A %ld  B rx %ld per leg %ld/%ld/%ld rebuilt %ld bad %ld\n",
      spread, snr, kill, mask, got_b, nmsg, T, got_b * mb / T, a.tx_segs, b.rx_segs, b.rx_segs_leg[1], b.rx_segs_leg[2], b.rx_segs_leg[3], b.rx_rebuilt, b.rx_bad); }
  return 0; }
