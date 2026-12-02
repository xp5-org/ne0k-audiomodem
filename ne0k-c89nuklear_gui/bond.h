/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* bond.h -- Settings > Link bond: one point-to-point message stream over up to three one-way legs.  C89.
 *
 * A leg is port 1, 2 or 3 of ports.c run one way, TX only or RX only, on its own device and its own frequency: an
 * audio OFDM broadcast carrier on a fixed table, or the complex I/Q link in its one-way mode.  The legs share no clock;
 * each one acquires, tracks and decodes on its own, and the bond only ever looks at the bytes a leg delivers, never at
 * timing.  The far end may hear every leg on one wide receiver, one Pluto or RTL-SDR with a channel per leg, and send
 * from several narrow transmitters; or the reverse.
 *
 *   one way     TX legs here, RX legs there: Tx&Tx -> Rx&Rx, Tx&Tx&Tx -> Rx&Rx&Rx.  Nothing comes back.
 *   pair        a TX and an RX leg at each end, Rx&Tx -> Tx&Rx: the reverse legs carry the receiver's status, so the
 *               bond repeats what was lost, bond.arq auto.
 *
 * A message is cut into segments of bond.seg_bytes, at most 255 of them.  bond.spread:
 *   stripe      each segment once, on whichever TX leg has room first, so a faster leg carries more of them
 *   parity      rows of L - 1 segments and their XOR across the L TX legs, each on its own leg and rotated row by row:
 *               a whole leg lost costs nothing, at L - 1 / L of the rate.  With two legs it is the same as mirror
 *   mirror      every segment on every TX leg
 *
 * Error control, layer by layer: each leg's own PHY FEC and CRC turn bit errors into whole lost chunks or frames; every
 * segment carries a CRC16, which also finds the segment boundaries again in a broadcast leg's byte stream after a lost
 * chunk; parity rows rebuild lost segments across legs; the reassembled message carries a CRC-32 end to end.
 *
 * Segment, big-endian: B5 4E, type 0 data 1 parity 2 status, src << 4 | dst, msg id u16, then for data and parity:
 * message bytes u16, data segments u8, row width u8, index u8, segment bytes u16, payload bytes u16,
 * payload; for a status: message
 * bytes u16, data segments u8, flags u8 with 1 complete, bitmap of the data segments held.  CRC16-CCITT over all of
 * it after the magic.  The message itself is its bytes and a CRC-32.
 *
 * Everything runs on the caller's thread; now is the caller's clock in seconds. */
#ifndef NE0K_BOND_H
#define NE0K_BOND_H

#define BOND_LEGS    3                  /* ports 1 .. 3 */
#define BOND_MAX_MSG 8192               /* one bond_send, the default of bond_cfg.max_msg */
#define BOND_MSG_LIMIT 65531            /* the u16 message bytes on the wire less the CRC-32 */
#define BOND_QMAX    64                 /* most messages tx_msgs or rx_msgs may be */

enum { BOND_LEG_OFF, BOND_LEG_TX, BOND_LEG_RX };
enum { BOND_STRIPE, BOND_PARITY, BOND_MIRROR };

typedef struct {
    int    node_id, peer_id;            /* peer 15: any station */
    int    leg[BOND_LEGS + 1];          /* 1 .. BOND_LEGS: BOND_LEG_* */
    int    spread;                      /* BOND_STRIPE / PARITY / MIRROR */
    int    seg_bytes;                   /* payload a segment, 16 .. 1024 */
    int    arq;                         /* 1 auto: on when this end has TX and RX legs; 0 off */
    double ack_wait_s;                  /* sender: the status wait once every TX leg has drained */
    int    retries;                     /* sender: rounds of repeats before a message is given up */
    double hold_s;                      /* receiver: an incomplete message is dropped this long after its last segment */
    int    max_msg;                     /* bytes one message may be, 64 .. BOND_MSG_LIMIT: bond_send refuses a bigger one
                                           and the receiver drops its segments */
    int    tx_msgs;                     /* sender: messages queued to go, the one airing included, 1 .. BOND_QMAX */
    int    rx_msgs;                     /* receiver: messages collected at once; a new one evicts the one heard from
                                           longest ago, 1 .. BOND_QMAX */
} bond_cfg;

typedef struct {
    void *u;
    int  (*room)(void *u, int leg);                                  /* bytes the TX leg takes now, 0 none */
    int  (*send)(void *u, int leg, const unsigned char *d, int n);   /* 0 taken */
    int  (*idle)(void *u, int leg);                                  /* 1: nothing of ours queued or on the air */
    void (*deliver)(void *u, int origin, const unsigned char *d, int n);
    /* a bond_send finished: with arq the far end's status said complete, ok 1, or the repeats ran out, ok 0; without
       arq every segment went to a leg, ok 1 */
    void (*sent)(void *u, int ok, const char *why);
    void (*log)(void *u, const char *s);
} bond_io;

typedef struct {
    int  tx_legs, rx_legs, arq, queued, max_msg;
    long tx_msgs, tx_ok, tx_fail, tx_segs, tx_resent, tx_bytes[BOND_LEGS + 1];
    long rx_msgs, rx_segs, rx_bad, rx_rebuilt, rx_dropped, rx_dup, rx_big, rx_segs_leg[BOND_LEGS + 1];
    long st_tx, st_rx;                  /* statuses sent and heard */
    /* per leg 1 .. BOND_LEGS: bytes the leg delivered, segments whose CRC16 failed in its stream, and how long ago it
       last delivered bytes, last gave a good segment and last took a send; -1 never */
    long   rx_bytes_leg[BOND_LEGS + 1], rx_bad_leg[BOND_LEGS + 1];
    double rx_age_s[BOND_LEGS + 1], seg_age_s[BOND_LEGS + 1], tx_age_s[BOND_LEGS + 1];
} bond_status;

typedef struct bond bond;

void  bond_cfg_default(bond_cfg *c);
bond *bond_new(const bond_cfg *c, const bond_io *io, char *err, int errlen);
void  bond_free(bond *b);
/* 0 queued, -1 refused and why says it */
int   bond_send(bond *b, const unsigned char *d, int n, double now, char *why, int whylen);
/* bytes RX leg `leg` delivered, any cut: whole messages of the I/Q leg or chunks of a broadcast stream */
void  bond_rx(bond *b, int leg, const unsigned char *d, int n, double now);
void  bond_poll(bond *b, double now);
void  bond_get(const bond *b, bond_status *s);
void  bond_reset_stats(bond *b);        /* every counter to 0; the queues, messages in flight and leg times stay */
/* lines key=value for INFO; the length written */
int   bond_info(const bond *b, char *out, int cap);

#endif
