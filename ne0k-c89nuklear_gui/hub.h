/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hub.h -- the Qt app's hub & spoke MAC (modemgui/engine/hub_mac.py, mesh_node.py HUB & SPOKE), C89, non-blocking.
 *
 * general.topology hub: station <-> hub only.  hub_relay: the same, plus station -> station pages stored by the hub
 * and forwarded in its own next turn, then a DLVR (delivered or not) to the source.  One leader (general.hub_id) runs
 * the channel; a client answers it and never keys up on its own.  Every hub message is an OFDM MSG_HUB message
 * (hs_msg type 12, body [kind][from][to] + args), levelled like a handshake message, led by the key-up tone, keyed
 * after up to 20 s of carrier sense, ident 0.  The hub's cycle, padded to general.hub_cycle_s:
 *   beacon      while fewer than hub_nodes - 1 clients are registered: BEACON [n_nodes, cycle, flags JOIN_OPEN|RELAY];
 *               an unregistered client answers JOIN in the slot of its own rank (later tries a random slot); the join
 *               window is GUARD 1 s + (hub_nodes - 1) slots + DECODE 2.5 s, slot = message air + GUARD + DECODE
 *   training    per registered, untrained client: TRAIN, then the pairwise handshake, the hub the initiator, on the
 *               arq link (sender both, ack_wait_s >= 15 s); the client opens a responder when it hears TRAIN.  One
 *               link carries both directions (Qt keeps a tx and a preset rx link per peer: the same frames on the air).
 *               Then BTAB: the broadcast table, per carrier the least bits of any client's hub -> client table
 *   hub turn    every page it holds: its host's (to a client, or broadcast) and, relay, the stored ones.  A broadcast
 *               goes out once per frame on the broadcast table (src hub, dst 0xF), each client answers BACK [seq] in
 *               its own slot, resent for the missing ones up to BCAST_RETRIES (BTAB again before the last), unicast as
 *               the last resort; fewer than 8 bits in the table: unicast to each.  A broadcast while short of stations
 *               is held up to half the page timeout.
 *   polls       per trained client: POLL [turn s * 10 u16 BE]; the client sends its page on the link, then DONE
 *               [flags NEED_TRAIN|MORE, frames]; 3 silent polls drop it (join reopens)
 * Pages ride in frame payloads, every frame: [origin << 4 | dst][page id][frag: bit7 last, bits 0-6 index] + data.
 * A client that hears a beacon with JOIN_OPEN while registered but neither polled nor trained since the last one was
 * dropped: it joins again.  Nothing from the hub for max(4 cycles, 3 turns, 180 s): unregistered.
 * The receive stream (own TX muted) feeds every link and the message receiver (mesh.c's: 50 ms level bursts closed by
 * 0.8 s quiet, hs_msg decode from 1.5 s before to 0.3 s after).  Time is the caller's monotonic clock.
 * NOT ported: more than HUB_MAX_PAGES pages held at once; a client host's second page while one waits (the c89 host
 * sends one at a time).
 */
#ifndef NE0K_HUB_H
#define NE0K_HUB_H
#include "hs_link.h"

#define HUB_MAX_NODES   15
#define HUB_MAX_PAGES   32
#define HUB_MAX_PAGE    HSL_MAX_SEND

typedef struct {
    hsl_cfg link;                        /* the link template: the OFDM page, carrier sense, keyup, timeouts        */
    int     node_id, hub_id, n_nodes, relay;
    double  turn_s, cycle_s, page_timeout_s, bat_turn_s;
    unsigned long seed;
} hub_cfg;

typedef struct {
    hsl_io  link;                        /* play / tx_busy / log / sent (a host page done); deliver is not used      */
    void  (*page)(void *u, int origin, const unsigned char *d, int n);   /* on_data(origin, page)              */
} hub_io;

typedef struct {
    int    is_hub, registered, n_clients, client[HUB_MAX_NODES], trained[HUB_MAX_NODES];
    int    link_state;                   /* client: its link to the hub, -1 none                                    */
    int    held, waiting, pending;       /* pages held (hub queue / client queue), awaiting DLVR, a host page open  */
    int    cycle, bcast_bits;
    char   phase[16];
    long   tx_msgs, rx_msgs, page_ok, page_fail, page_rx, relay_in, relay_ok, relay_fail, bcast_tx, overheard;
    double msg_air_s, slot_s;
} hub_status;

typedef struct hub hub;

void hub_defaults(hub_cfg *c);
hub *hub_new(const hub_cfg *c, const hub_io *io, char *err, int errlen);
void hub_free(hub *h);
void hub_start(hub *h, double now);
void hub_feed(hub *h, const float *x, long n, int muted);
void hub_poll(hub *h, double now);
/* send_page: one page from the host to dst (a station id, or 15 = every station); io.link.sent reports delivered /
   failed.  0 taken, -1 refused (why says it) */
int  hub_send(hub *h, int dst, const unsigned char *d, int n, double now, char *why, int whylen);
void hub_get(const hub *h, hub_status *s);
hsl *hub_link(hub *h, int peer);         /* the arq link to peer (the client's: to the hub), or 0                   */

#endif
