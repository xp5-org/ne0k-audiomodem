/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdrd_proto.h -- the wire between sdrd, the radio server, and a modem's sdrsvc.c, one TCP connection a channel.
 *
 * Every message is [type u8][length u32 little-endian][payload].  Samples are float32 I,Q pairs in the byte order of
 * both machines, which must agree: little-endian x86 and arm.
 *
 *   client -> sdrd
 *     A  attach, once, first: "SDRD1 rate=R rx=0|1 tx=0|1\n" then the sdr: address, DEVICE,f=FREQ[,...]
 *     T  TX samples answering an N: n pairs; when the modem had nothing, zeros
 *     H  the TX rules want the channel at this frequency now: "%.3f" Hz
 *   sdrd -> client
 *     O  attached: "latency=L\n" then the ;rf: hint, sdrsvc_hint, empty for an RX-only channel
 *     E  failed: the reason; after an attach the connection closes
 *     W  a warning worth a log line: the I/Q image, the CPU
 *     R  RX samples of the channel at the session rate
 *     N  u32 n: send n more TX samples.  The first N primes the server's TX lead of them, sdrd -t
 *     S  the radio server's status, sdrsvc_status text, every second
 *     P  the channel's radio window every half second: "lo rate bw n f1 .. fn\n" then SDRD_SPEC_N float32 dB
 */
#ifndef NE0K_SDRD_PROTO_H
#define NE0K_SDRD_PROTO_H

#define SDRD_PORT      "7355"
#define SDRD_HDR       5
#define SDRD_PREFILL_S 0.1           /* TX samples sdrd holds ahead of the radio: the latency the server adds, -t */
#define SDRD_PREFILL_MIN 0.02
#define SDRD_PREFILL_MAX 2.0
#define SDRD_BACKLOG_S 1.0           /* RX waiting for a slow client past this is dropped, and counted, -b */
#define SDRD_BACKLOG_MIN 0.1
#define SDRD_BACKLOG_MAX 30.0
#define SDRD_SPEC_N    1024
#define SDRD_MAX_MSG   (16L << 20)   /* a payload past this is a broken stream */

#endif
