/* SPDX-License-Identifier: MIT */
/* bond_sim.c -- bond.c over modelled one-way legs: rates, chunking, chunk loss, latency, two drifting clocks.
   from ne0k-c89nuklear_gui/: gcc -O2 -I. regress/bond_sim.c bond.c -o /tmp/bond_sim; /tmp/bond_sim [v] */
/* bond host sim: two stations, one-way legs with their own rate, chunking, loss; clocks drift apart */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bond.h"
#define DT 0.05
typedef struct { int on, from, to, chunk; double bps, loss, lat; unsigned char q[200000]; int qn; double credit;
  struct { double t; int n; unsigned char d[4200]; } fl[400]; int nfl; } leg_t;
static leg_t L[4];           /* leg k carries station from -> station to */
static bond *B[2];
static double T, clk_off[2] = {0, 1234.5}, clk_rate[2] = {1.0, 1.0002};
static long dlv[2], sent_ok[2], sent_fail[2]; static int verbose;
static double now(int s) { return clk_off[s] + T * clk_rate[s]; }
static unsigned char want[2][64][8192]; static int wantn[2][64], nsent[2];
static int cur;  /* station of the callback */
static int room(void *u, int leg) { (void)u; return !L[leg].on || L[leg].qn ? 0 : L[leg].chunk ? L[leg].chunk : 4096; }
static int SEG = 96;
static int sendf(void *u, int leg, const unsigned char *d, int n) { (void)u; memcpy(L[leg].q + L[leg].qn, d, n); L[leg].qn += n; return 0; }
static int idle(void *u, int leg) { (void)u; return L[leg].qn == 0 && L[leg].nfl == 0; }
static void deliver(void *u, int o, const unsigned char *d, int n) { int s = (int)(long)u, i, ok = 0; (void)o;
  for (i = 0; i < nsent[!s]; i++) if (wantn[!s][i] == n && !memcmp(want[!s][i], d, n)) ok = 1;
  if (!ok) printf("  WRONG DATA at %d\n", s); dlv[s]++; }
static void sentf(void *u, int ok, const char *w) { int s = (int)(long)u; (void)w; if (ok) sent_ok[s]++; else sent_fail[s]++; }
static void lgf(void *u, const char *s) { if (verbose) printf("  [%d %.1f] %s\n", (int)(long)u, T, s); }
static double rnd(void) { return rand() / (RAND_MAX + 1.0); }
static void leg_step(int k) { leg_t *g = &L[k]; int i;
  if (!g->on) { g->qn = 0; return; }
  g->credit += g->bps * DT;
  for (;;) { int n = g->chunk ? g->chunk : g->qn; if (!g->qn) { g->credit = g->credit > 0 ? 0 : g->credit; break; }
    if (n > g->qn) n = g->qn; if (!g->chunk && n > 4200) n = 4200;
    if (g->credit < n) break; g->credit -= n;
    if (rnd() >= g->loss && g->nfl < 400) { g->fl[g->nfl].t = T + g->lat; g->fl[g->nfl].n = n; memcpy(g->fl[g->nfl].d, g->q, n); g->nfl++; }
    memmove(g->q, g->q + n, g->qn - n); g->qn -= n; }
  for (i = 0; i < g->nfl;) if (g->fl[i].t <= T) { bond_rx(B[g->to], k, g->fl[i].d, g->fl[i].n, now(g->to)); g->fl[i] = g->fl[--g->nfl]; } else i++;
}
/* leg spec: from to bps chunk loss; dir per station */
static void run(const char *name, int spread, int arq, int nmsg, int msgb, double tmax, int bidir) {
  bond_cfg c; bond_io io; int s, k, i, m[2] = {0, 0}; char why[100];
  dlv[0] = dlv[1] = sent_ok[0] = sent_ok[1] = sent_fail[0] = sent_fail[1] = 0; nsent[0] = nsent[1] = 0; T = 0;
  for (s = 0; s < 2; s++) { bond_cfg_default(&c); c.node_id = s ? 2 : 1; c.peer_id = s ? 1 : 2; c.spread = spread; c.arq = arq; c.seg_bytes = SEG;
    for (k = 1; k <= 3; k++) c.leg[k] = !L[k].on ? 0 : L[k].from == s ? BOND_LEG_TX : BOND_LEG_RX;
    memset(&io, 0, sizeof io); io.u = (void *)(long)s; io.room = room; io.send = sendf; io.idle = idle; io.deliver = deliver; io.sent = sentf; io.log = lgf;
    B[s] = bond_new(&c, &io, why, 100); }
  while (T < tmax) {
    for (s = 0; s < 2; s++) if (B[s] && (s == 0 || bidir) && m[s] < nmsg) { bond_status st; bond_get(B[s], &st);
      if (st.tx_legs && st.queued < 2) { for (i = 0; i < msgb; i++) want[s][m[s]][i] = rand(); wantn[s][m[s]] = msgb;
        if (bond_send(B[s], want[s][m[s]], msgb, now(s), why, 100) == 0) { m[s]++; nsent[s] = m[s]; } } }
    for (k = 1; k <= 3; k++) leg_step(k);
    for (s = 0; s < 2; s++) if (B[s]) bond_poll(B[s], now(s));
    T += DT;
    if (dlv[1] >= nmsg && (!bidir || dlv[0] >= nmsg) && (!arq || (sent_ok[0] + sent_fail[0] >= nmsg))) break; }
  { bond_status a, b; bond_get(B[0], &a); bond_get(B[1], &b);
    printf("%-44s A->B %ld/%d", name, dlv[1], nmsg); if (bidir) printf("  B->A %ld/%d", dlv[0], nmsg);
    printf("  t=%.0fs  A ok/fail %ld/%ld  segs %ld resent %ld  B rebuilt %ld badcrc %ld\n", T, sent_ok[0], sent_fail[0], a.tx_segs, a.tx_resent, b.rx_rebuilt, b.rx_bad); }
  bond_free(B[0]); bond_free(B[1]);
}
static void setleg(int k, int on, int from, double bps, int chunk, double loss) { memset(&L[k], 0, sizeof L[k]); L[k].on = on; L[k].from = from; L[k].to = !from; L[k].bps = bps; L[k].chunk = chunk; L[k].loss = loss; L[k].lat = 0.3 + 0.1 * k; }
int main(int argc, char **argv) {
  int C = 120, pass;
  verbose = argc > 1;
  for (pass = 0; pass < 2; pass++) {
  srand(7);
  if (pass) { C = 30; printf("--- chunk 30 B, seg 13 B\n"); } else printf("--- chunk 120 B, seg 103 B\n");
  SEG = C - 17;
  setleg(1,1,0,40,C,0); setleg(2,1,0,40,C,0); setleg(3,1,0,40,C,0);
  run("1 way 3 legs stripe, clean", BOND_STRIPE, 0, 20, 300, 2000, 0);
  setleg(1,1,0,40,C,0.08); setleg(2,1,0,40,C,0.08); setleg(3,1,0,40,C,0.08);
  run("1 way 3 legs stripe, 8% chunk loss", BOND_STRIPE, 0, 20, 300, 2000, 0);
  run("1 way 3 legs parity, 8% chunk loss", BOND_PARITY, 0, 20, 300, 2000, 0);
  run("1 way 3 legs mirror, 8% chunk loss", BOND_MIRROR, 0, 20, 300, 4000, 0);
  setleg(1,1,0,40,C,0); setleg(2,1,0,40,C,1.0); setleg(3,1,0,40,C,0);
  run("1 way 3 legs parity, leg 2 dead", BOND_PARITY, 0, 20, 300, 2000, 0);
  run("1 way 3 legs stripe, leg 2 dead", BOND_STRIPE, 0, 20, 300, 2000, 0);
  setleg(1,1,0,25,C,0); setleg(2,1,0,100,C,0); setleg(3,1,0,400,0,0);
  run("1 way stripe 25/100/400 B/s, mixed chunk/msg", BOND_STRIPE, 0, 20, 2000, 2000, 0);
  setleg(1,1,0,60,C,0.15); setleg(2,1,1,60,C,0.15); setleg(3,0,0,0,0,0);
  run("pair arq, 15% loss both ways, A sends", BOND_STRIPE, 1, 20, 400, 4000, 0);
  run("pair arq, 15% loss, both send", BOND_STRIPE, 1, 15, 400, 6000, 1);
  setleg(1,1,0,60,0,0.3); setleg(2,1,1,60,0,0.3); setleg(3,1,0,60,C,0.15);
  run("2 tx + 1 rx, legs 30%/30%/15% loss, arq", BOND_STRIPE, 1, 15, 600, 6000, 1);
  setleg(1,1,0,60,C,0.0); setleg(2,1,1,60,C,1.0); setleg(3,0,0,0,0,0);
  run("pair arq, return leg dead: gives up", BOND_STRIPE, 1, 2, 200, 3000, 0);
  }
  return 0; }
