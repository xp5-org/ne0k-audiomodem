/* SPDX-License-Identifier: MIT */
/* bond_bufs.c -- the bond buffer settings: max_msg refuse and drop, tx_msgs queue full, rx_msgs eviction, 60000 B end to end.
   from ne0k-c89nuklear_gui/: gcc -O2 -I. regress/bond_bufs.c bond.c -o /tmp/bond_bufs; /tmp/bond_bufs; V=1 prints the log */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bond.h"
static unsigned char wire[2][400000]; static int wn[2];
static long got[2], gotn[2]; static int bad;
static unsigned char big[65531];
static int room(void *u, int leg) { (void)u; (void)leg; return 4096; }
static int sendf(void *u, int leg, const unsigned char *d, int n) { int s = (int)(long)u; (void)leg; if (wn[s] + n > (int)sizeof wire[s]) return -1; memcpy(wire[s] + wn[s], d, n); wn[s] += n; return 0; }
static int idle(void *u, int leg) { (void)u; (void)leg; return 1; }
static void dlv(void *u, int o, const unsigned char *d, int n) { int s = (int)(long)u; (void)o; got[s]++; gotn[s] = n; if (n == 60000 && memcmp(d, big, n)) bad++; }
static void lgf(void *u, const char *s) { (void)u; if (getenv("V")) printf("  log: %s\n", s); }
static bond *mk(int s, int max, int txq, int rxq, int leg)
{ bond_cfg c; bond_io io; char e[100]; bond *b; bond_cfg_default(&c); c.node_id = s + 1; c.peer_id = 15; c.arq = 0; c.seg_bytes = 240;
  c.leg[1] = leg; c.max_msg = max; c.tx_msgs = txq; c.rx_msgs = rxq; memset(&io, 0, sizeof io);
  io.u = (void *)(long)s; io.room = room; io.send = sendf; io.idle = idle; io.deliver = dlv; io.log = lgf;
  b = bond_new(&c, &io, e, sizeof e); if (!b) printf("bond_new: %s\n", e); return b; }
int main(void)
{ char why[120]; int i, r, fails = 0; bond *A, *B; bond_status st; char info[1000];
  for (i = 0; i < (int)sizeof big; i++) big[i] = (unsigned char)(i * 7 + 3);
  A = mk(0, 65531, 3, 8, BOND_LEG_TX);
  r = bond_send(A, big, 65531, 0, why, sizeof why); printf("send 65531 at max 65531: %d\n", r); fails += r != 0;
  for (i = 0; i < 2; i++) { r = bond_send(A, big, 100, 0, why, sizeof why); fails += r != 0; }
  r = bond_send(A, big, 100, 0, why, sizeof why); printf("4th send, tx_msgs 3: %d %s\n", r, why); fails += r == 0;
  bond_free(A);
  A = mk(0, 1000, 8, 8, BOND_LEG_TX);
  r = bond_send(A, big, 1001, 0, why, sizeof why); printf("send 1001 at max 1000: %d %s\n", r, why); fails += r == 0;
  bond_free(A);
  /* 60000 B over a 16000 B receiver: dropped and counted; over a 65531 B one: delivered */
  A = mk(0, 65531, 8, 8, BOND_LEG_TX); wn[0] = 0;
  bond_send(A, big, 60000, 0, why, sizeof why); for (i = 0; i < 2000; i++) bond_poll(A, i * 0.1);
  B = mk(1, 16000, 8, 8, BOND_LEG_RX); bond_rx(B, 1, wire[0], wn[0], 1.0); bond_get(B, &st);
  printf("60000 B into max 16000: delivered %ld big %ld\n", got[1], st.rx_big); fails += got[1] != 0 || st.rx_big == 0; bond_free(B);
  B = mk(1, 65531, 8, 8, BOND_LEG_RX); bond_rx(B, 1, wire[0], wn[0], 1.0);
  printf("60000 B into max 65531: delivered %ld n %ld bad %d\n", got[1], gotn[1], bad); fails += got[1] != 1 || gotn[1] != 60000 || bad;
  bond_info(B, info, sizeof info); printf("%s", info); bond_free(B); bond_free(A);
  /* rx_msgs 2: three messages each missing its last segment, then the first one's last segment arrives */
  { int s0, k, cut[3];
    A = mk(0, 8192, 8, 8, BOND_LEG_TX); wn[0] = 0;
    for (k = 0; k < 3; k++) bond_send(A, big, 2000, 0, why, sizeof why);
    for (i = 0; i < 4000; i++) bond_poll(A, i * 0.1);
    /* each message is 9 segments of 240 B plus header: split the wire into the three messages by length */
    s0 = wn[0] / 3; for (k = 0; k < 3; k++) cut[k] = s0 * (k + 1);
    for (r = 0; r < 2; r++) {
      int rxq = r ? 3 : 2; got[1] = 0;
      B = mk(1, 8192, 8, rxq, BOND_LEG_RX);
      for (k = 0; k < 3; k++) { int from = k ? cut[k - 1] : 0; bond_rx(B, 1, wire[0] + from, cut[k] - from - 101, 1.0 + k); }
      bond_rx(B, 1, wire[0] + cut[0] - 101, 101, 5.0);
      bond_get(B, &st); printf("rx_msgs %d: first message delivered %ld dropped %ld\n", rxq, got[1], st.rx_dropped);
      fails += r ? got[1] != 1 : got[1] != 0; bond_free(B);
    }
    bond_free(A); }
  /* per-leg health: bytes, a CRC16 failure counted on its leg, ages, the bond.legK line, then a reset */
  A = mk(0, 8192, 8, 8, BOND_LEG_TX); wn[0] = 0;
  bond_send(A, big, 2000, 0, why, sizeof why); for (i = 0; i < 200; i++) bond_poll(A, i * 0.1);
  bond_get(A, &st); bond_info(A, info, sizeof info);
  printf("tx leg 1: bytes %ld age %.1f\n", st.tx_bytes[1], st.tx_age_s[1]);
  fails += st.tx_bytes[1] != wn[0] || st.tx_age_s[1] < 0.0 || !strstr(info, "bond.leg1=tx bytes=");
  wire[0][20] ^= 0x55;                                 /* inside the first segment's payload */
  B = mk(1, 8192, 8, 8, BOND_LEG_RX); bond_rx(B, 1, wire[0], wn[0], 3.0); bond_poll(B, 5.0);
  bond_get(B, &st); bond_info(B, info, sizeof info);
  printf("rx leg 1: bytes %ld segs %ld bad %ld rx age %.1f seg age %.1f\n", st.rx_bytes_leg[1], st.rx_segs_leg[1], st.rx_bad_leg[1],
         st.rx_age_s[1], st.seg_age_s[1]);
  fails += st.rx_bytes_leg[1] != wn[0] || st.rx_bad_leg[1] < 1 || st.rx_segs_leg[1] < 1 || st.rx_age_s[1] < 1.9 || st.rx_age_s[1] > 2.1;
  fails += !strstr(info, "bond.leg1=rx bytes=") || strstr(info, "bond.leg2=") != 0;
  bond_reset_stats(B); bond_get(B, &st);
  printf("after reset: segs %ld bad %ld bytes %ld\n", st.rx_segs, st.rx_bad_leg[1], st.rx_bytes_leg[1]);
  fails += st.rx_segs || st.rx_bad_leg[1] || st.rx_bytes_leg[1];
  bond_free(B); bond_free(A);
  printf(fails ? "FAIL %d\n" : "PASS\n", fails); return fails != 0; }
