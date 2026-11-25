/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* mesh.h -- the Qt app's ofdm_only mesh node (modemgui/engine/mesh_node.py, topology mesh), C89, non-blocking.
 *
 * What a node does, as MeshNode with the GUI's MeshConfig (beacon on, auto_link on, no announce round):
 *   beacon        _mac / _send_ofdm_beacon: an OFDM BEACON message (hs_msg MSG_BEACON 11, body [id u8], no tx table
 *                 so the bootstrap ladder step), levelled like a handshake message (scale_hs_tx), led by the key-up
 *                 tone, played with ident 0.  Due on the Rechirp timer: the first one (id % 16) * 1 s + uniform(0,
 *                 first_beacon_s) after start, then every beacon_max_s * uniform(0.7, 1.0) (an OFDM beacon carries
 *                 no symbol grid, so the drift-driven interval stays at its maximum).  Sent only while the channel
 *                 is free: no burst heard for 0.6 s, our TX idle, and no handshake of ours past its listening start.
 *   receiver      mesh_rx's message path for the bursts the link does not own: 50 ms RMS blocks over max(carrier_db,
 *                 room floor + carrier_margin_db), a burst closed by 0.8 s of quiet, try_decode_msg (hs_msg) from
 *                 1.5 s before it to 0.3 s after; a BEACON from another node is "heard OFDM beacon from N" and puts N
 *                 in the neighbour table (0 dB, as Qt's OFDM beacons carry no SNR).
 *   keeper        every 2 s: the destination is general.mesh_dst, else the best neighbour (the first heard among those
 *                 heard within 3 * beacon_max_s), else serial.rx_host to listen for; the lower id initiates (role auto)
 *                 and handshakes the link, the other end opens a responder and listens.
 *   answer        _answer_beacon: a neighbour heard for the first time gets our beacon 1 s + (id % 16) * 0.25 s later
 *                 (once per neighbour), since ours may have aired before it listened; an initiator starts no handshake
 *                 while that answer is owed, nor within ANSWER_HOLD_S 7 s after any beacon of ours (_hs_hold), so the
 *                 peer has heard us and its own answer cannot land on our probe.  The link is OfdmLink mode
 *                 arq, sender both, ack_wait_s at least MESH_ACK_WAIT_S 15 s.  A failed link is dropped and the
 *                 keeper starts a new one at its next tick.
 *   send          MeshNode.send -> _send_ofdm on the up link; a send made before the link is up waits for it, for up
 *                 to hs_timeout_s.
 * The receive stream (own TX muted) feeds both the link and the beacon receiver.  Time is the caller's monotonic clock.
 * NOT ported: more than one OFDM link per node (Qt keeps a link per peer), the announce round, blockout, the CSS
 * control plane (css_then_ofdm), hub topologies, airtime windows, the CSMA outbox (an ofdm_only mesh queues nothing
 * on it), link idle reaping (auto_link keeps a powered-on link trained, as in Qt).
 */
#ifndef NE0K_MESH_H
#define NE0K_MESH_H
#include "hs_link.h"

#define MSH_MAX_NB      16
#define MSH_ACK_WAIT_S  15.0

typedef struct {
    hsl_cfg link;                        /* the link template: the OFDM page, carrier sense, keyup, timeouts        */
    int     node_id, mesh_dst, rx_host;  /* general.node_id, general.mesh_dst (0 = best neighbour), serial.rx_host  */
    int     role;                        /* -1 auto (lower id initiates), 1 initiator, 0 responder                  */
    int     beacon, auto_link;
    double  beacon_min_s, beacon_max_s, first_beacon_s;
    unsigned long seed;                  /* beacon jitter; 0 = a fixed per-node seed                                 */
} msh_cfg;

typedef struct {
    int    n_nb, nb_id[MSH_MAX_NB];
    double nb_t[MSH_MAX_NB];             /* last heard                                                              */
    int    beacons_tx, beacons_rx, bursts, msgs, peer;   /* peer: the link's node, 0 none                           */
    int    link_state;                   /* -1 none, else HSL_RUNNING / HSL_UP / HSL_FAILED                          */
    int    initiator, links_made, tx_count, rx_count, pending;
    double next_beacon_in;
} msh_status;

typedef struct msh msh;

void msh_defaults(msh_cfg *c);
msh *msh_new(const msh_cfg *c, const hsl_io *io, char *err, int errlen);
void msh_free(msh *m);
void msh_start(msh *m, double now);
void msh_feed(msh *m, const float *x, long n, int muted);
void msh_poll(msh *m, double now);
/* MeshNode.send to the keeper's destination: 0 taken (io.sent reports the end), -1 refused (why says it) */
int  msh_send(msh *m, const unsigned char *d, int n, double now, char *why, int whylen);
int  msh_best_neighbor(const msh *m, double now);
void msh_get(const msh *m, double now, msh_status *s);
hsl *msh_link(msh *m);                   /* the current link (INFO), or 0                                            */

#endif
