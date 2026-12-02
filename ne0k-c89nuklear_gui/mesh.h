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
 *   keeper        every 2 s: one OFDM link per peer, as MeshNode.links keeps one per peer.  The peers are the
 *                 queued send's destination, general.mesh_dst, and every neighbour heard within 3 * beacon_max_s, in
 *                 id order; serial.rx_host to listen for while none is known.  The lower id initiates, role auto, and
 *                 handshakes, the other end opens a responder and listens.  Handshake messages name no node, so a node
 *                 takes part in one handshake at a time: no new link while one of ours is past its listening start.
 *                 With airtime windows each responder acts only in its own pair's window, so one is kept for every
 *                 peer that initiates to us; without them one responder listens at a time, for the lowest-id such peer,
 *                 and it gives way when we have a handshake of our own to start.  A peer whose link failed gets no new
 *                 one for 4 s, so the next peer has its turn.
 *   answer        _answer_beacon: a neighbour heard for the first time gets our beacon 1 s + (id % 16) * 0.25 s later
 *                 (once per neighbour), since ours may have aired before it listened; an initiator starts no handshake
 *                 while that answer is owed, nor within ANSWER_HOLD_S 7 s after any beacon of ours (_hs_hold), so the
 *                 peer has heard us and its own answer cannot land on our probe.  The link is OfdmLink mode
 *                 arq, sender both, ack_wait_s at least MESH_ACK_WAIT_S 15 s.  A failed link is dropped and the
 *                 keeper starts a new one at a later tick.
 *   send          MeshNode.send -> _send_ofdm on the up link to the destination: the caller's, else msh_dst's choice,
 *                 appconfig.mesh_dst.  One send is in flight at a time; a send made before its link is up waits for
 *                 it, for up to hs_timeout_s.  Every link hears the whole receive stream and keeps only the frames
 *                 its peer addressed to us.
 *   blockout      MeshNode.send_blockout / end_blockout / _on_ofdm_msg with mesh_mac.Blockout, and the GUI's settings-driven
 *                 trial, MainWindow._schedule_blockout: BLOCKOUT_REQ, hs_msg type 8, body [announcer u8][peer u8]
 *                 [duration u16 LE, 0.1 s units], and BLOCKOUT_END, type 9, body [announcer u8], keyed like a beacon.
 *                 A node named in a REQ joins as participant and opens a responder link to the announcer; every other
 *                 node mutes, no beacon and no handshake of its own, until END or the window runs out.  general.
 *                 blockout_role announce: at blockout_at_s after start, or once blockout_go_file exists, announce a
 *                 window with blockout_peer, send blockout_payload as initiator, announce again up to 3 times while
 *                 the peer answers none of our probes and 60 s of the window are left, then listen for the reply and
 *                 end the window if none comes.  reply: wait to be named, wait for the announcer's payload, send the
 *                 payload back as initiator, then send BLOCKOUT_END.  With a role set the keeper makes no links.
 *   airtime       general.airtime_windows, mesh_mac.Airtime: each node pair owns one of hs_slots wall-clock windows of
 *                 hs_window_s, slot (lo * 16 + hi) % hs_slots of the cycle hs_window_s * hs_slots, so both ends agree
 *                 with no signalling while their clocks agree to about a second.  An initiator starts a handshake
 *                 only from hs_init_offset_s into its window until hs_guard_s before its end; a responder acts on a
 *                 probe only inside its pair's window, through hsl_set_rx_gate.  A send made before the link is up waits
 *                 for the window as well as hs_timeout_s.
 *   broadcast plane  general.mesh_plane broadcast, c89 only: no links and no handshakes.  Data goes out as RobustLink
 *                 messages, type 15, at the bootstrap step, body [origin u8][dst u8][seq u8][flags u8][via u8][data],
 *                 at most MSH_FRAME_DATA bytes of data each; dst 15 is every node.  Flags bit 0 marks an ACK, bits 4-6
 *                 the hops left.  A unicast is ACKed by its destination after ack_stagger_s and sent again up to
 *                 general.mesh_retries times, the contention window doubling from cw_slots to cw_max_slots; a broadcast
 *                 is sent once.  Every frame waits for a quiet channel, then a backoff of slot_s times 1 + a random
 *                 count below the window, frozen while the channel is busy; ACKs wait for the quiet channel only.  A
 *                 node relays a frame not for it, with hops left, once, after the same backoff, and a unicast only
 *                 after its ACK had time to come; it drops the relay when it hears another copy of the frame or the
 *                 ACK it was waiting for.  Every frame's origin and transmitter go into the neighbour table.  A send
 *                 longer than a frame goes as several frames in order, each delivered as it arrives.
 * The receive stream (own TX muted) feeds both the link and the beacon receiver.  Time is the caller's monotonic clock;
 * wall_off added to it gives the wall clock the airtime windows run on.
 * announce     general.announce_round, ofdm_announce.AnnounceRound, links per peer only; beacons stay off.  Round:
 *              listen 1.5 s, then announce, MSG_ANNOUNCE 7, body [id u8][heard mask u16 LE][flags u8], after the
 *              highest lower id heard plus one empty slot per id between, on an air quiet for 0.8 s with no burst
 *              waiting for its decode; the round ends after one slot of quiet.  Catch-up: a node that missed its turn
 *              or that a later mask lacks announces again in its id-ranked slot, then skips 1, 3, 7 cycles, at most
 *              7.  BAT turns go by pair, every pair of known ids, lower ids first, since this node keeps one link per
 *              peer; with two nodes that is Qt's one turn.  In the turn of pair a-b the end is_init names handshakes,
 *              or announces a pass, flag 2, when the link is up; the other end keeps a responder waiting, and a
 *              responder answers a probe only in its own pair's turn.  A GO heard, our own link coming up or a pass
 *              ends the turn, else general.announce_bat_turn_s.  announce_bat_mode broadcast, the first cycle only:
 *              every node probes once in id order while all the others measure; everyone but the lowest id reports
 *              the tables it measured, MSG_BAT_TABLES 10, [kind][from][flags][n] + n x ([src:4|dst:4][len][RLE]);
 *              the lowest id confirms with every table it has, complete when every direction is in it.  Links come
 *              up on the confirmed tables with no handshake, hsl_preset.  An incomplete confirm sends everyone to
 *              the pairwise turns, before which an initiator announces flag 4 so its peer replaces the link it
 *              holds with a responder; a node that heard no confirm runs only its own turns.  A body holds at most
 *              240 bytes, so a long confirm or report goes as several messages, the complete flag on the last.
 *              Then data turns of 24 s each in id order until general.announce_cycle_s from the end of the round: a
 *              send waits for this node's turn with 12 s of it left, up to announce_cycle_s + 120 s.  At the cycle's
 *              end a node that is flagged or still needs a link runs catch-up and the BAT turns again; the others
 *              keep to the data turns, as in Qt.
 * tuning       a frame of ours on the broadcast plane is followed by general.tx_tail_s, or the settle time when that
 *              is longer, before any backoff counts down: the listeners see the channel go quiet only that late.  The
 *              settle time is how long carrier sense stays busy after a burst; with a ham CW ID on it is ham.cw_gap_s
 *              + general.cw_id_hold_s, as the ID is a burst of its own after the frame.  With auto_link off, an up
 *              link that carried nothing for general.link_idle_s is closed, as MeshNode._reap does.
 * NOT ported: the CSS control plane, css_then_ofdm, which promote.c runs point to point; hub topologies are hub.c.
 */
#ifndef NE0K_MESH_H
#define NE0K_MESH_H
#include "hs_link.h"

#define MSH_MAX_NB      16
#define MSH_MAX_LINKS   14               /* one per peer id 1..14                                                    */
#define MSH_ACK_WAIT_S  15.0
#define MSH_FRAME_DATA  120              /* broadcast plane: data bytes per frame, about 9 s at the bootstrap step   */
#define MSH_TO_ALL      15               /* broadcast plane: the destination that is every node                      */
#define MSH_PLANE_LINKS 0
#define MSH_PLANE_BCAST 1

typedef struct {
    hsl_cfg link;                        /* the link template: the OFDM page, carrier sense, keyup, timeouts        */
    int     node_id, mesh_dst, rx_host;  /* general.node_id, general.mesh_dst (0 = best neighbour), serial.rx_host  */
    int     role;                        /* -1 auto (lower id initiates), 1 initiator, 0 responder                  */
    int     beacon, auto_link;
    double  beacon_min_s, beacon_max_s, first_beacon_s;
    unsigned long seed;                  /* beacon jitter; 0 = a fixed per-node seed                                 */
    int     blockout_role;               /* general.blockout_role: MSH_BO_OFF, MSH_BO_ANNOUNCE, MSH_BO_REPLY          */
    int     blockout_peer;
    double  blockout_at_s, blockout_duration_s;
    char    blockout_go_file[208];       /* "" = the blockout_at_s timer                                             */
    char    blockout_payload[256];
    int     airtime_windows, hs_slots;   /* general.airtime_windows, hs_slots                                       */
    double  hs_window_s, hs_guard_s, hs_init_offset_s;
    double  wall_off;                    /* wall clock minus the caller's clock, s                                   */
    int     plane;                       /* general.mesh_plane: MSH_PLANE_LINKS or MSH_PLANE_BCAST                  */
    int     hop_limit, retries;          /* general.hop_limit, general.mesh_retries                                 */
    int     cw_slots, cw_max_slots;      /* general.cw_slots, cw_max_slots                                         */
    double  slot_s, ack_stagger_s;       /* general.slot_s, ack_stagger_s                                          */
    double  id_slot_s;                   /* general.id_slot_s: the per-id backoff phase                            */
    double  tx_tail_s;                   /* general.tx_tail_s: after our own frame, the backoff waits this long     */
    double  settle_s;                    /* carrier sense holds busy this long after a burst: 0.6 s, or with a ham   */
                                         /* CW ID ham.cw_gap_s + general.cw_id_hold_s, the ID being a burst of its own */
    double  link_idle_s;                 /* general.link_idle_s: auto_link off, an up link this quiet is closed      */
    int     announce_round;              /* general.announce_round: see the announce round above                    */
    int     announce_bat_mode;           /* general.announce_bat_mode: MSH_BAT_PAIRWISE or MSH_BAT_BROADCAST         */
    double  announce_bat_turn_s, announce_cycle_s;
} msh_cfg;

#define MSH_BAT_PAIRWISE  0
#define MSH_BAT_BROADCAST 1

#define MSH_BO_OFF      0
#define MSH_BO_ANNOUNCE 1
#define MSH_BO_REPLY    2

typedef struct {
    int    n_nb, nb_id[MSH_MAX_NB];
    double nb_t[MSH_MAX_NB];             /* last heard                                                              */
    int    beacons_tx, beacons_rx, bursts, msgs, peer;   /* peer: the link INFO follows, see msh_link; 0 none      */
    int    link_state;                   /* -1 none, else HSL_RUNNING / HSL_UP / HSL_FAILED                          */
    int    initiator, links_made, tx_count, rx_count, pending;
    double next_beacon_in;
    int    bo_active, bo_muted, bo_participant, bo_peer;  /* the blockout window as Blockout sees it now          */
    double bo_left;                                       /* seconds to its deadline, 0 none                       */
    int    bo_req_tx, bo_end_tx, bo_req_rx, bo_end_rx;
    const char *bo_phase;                                 /* the settings-driven trial's step                      */
    int    air_slot;                     /* airtime: the link's window slot, -1 off or no destination               */
    int    air_open;                     /* the link's window is open now                                            */
    double air_wait_s;                   /* until this node may start a handshake in it, 0 now                      */
    int    n_links;                      /* every link kept, one per peer                                            */
    int    lk_peer[MSH_MAX_LINKS], lk_init[MSH_MAX_LINKS], lk_state[MSH_MAX_LINKS];
    int    plane;                        /* broadcast plane counters follow                                         */
    int    bc_tx, bc_rx, bc_relayed, bc_acks_tx, bc_acks_rx, bc_retries, bc_dups, bc_cancelled, bc_queued;
    const char *an_phase;                /* the announce round: off listen round catchup bcast bat data idle         */
    int    an_known;                     /* ids known, a bit each, ours included                                     */
    int    an_go, an_tx, an_rx;          /* BAT turns ended by a GO or pass; announces sent and heard               */
    int    an_turn;                      /* the BAT turn's pair a * 16 + b, -1 outside the turns                     */
    int    an_data_who;                  /* whose data turn, -1 outside them                                         */
    double an_data_left;
} msh_status;

typedef struct msh msh;

void msh_defaults(msh_cfg *c);
msh *msh_new(const msh_cfg *c, const hsl_io *io, char *err, int errlen);
void msh_free(msh *m);
void msh_start(msh *m, double now);
void msh_feed(msh *m, const float *x, long n, int muted);
void msh_poll(msh *m, double now);
/* MeshNode.send to dst, -1 = msh_dst's choice, MSH_TO_ALL every node on the broadcast plane: 0 taken and io.sent reports the end, -1 refused and why says it */
int  msh_send(msh *m, int dst, const unsigned char *d, int n, double now, char *why, int whylen);
/* the same for a bridge, ports.c: on the broadcast plane the frames carry origin, 0 .. 14, in place of our id, and the
   destination's ACK to origin ends each try; -1 or the links plane: our id */
int  msh_send_from(msh *m, int origin, int dst, const unsigned char *d, int n, double now, char *why, int whylen);
/* heard(u, frame, bl): every broadcast-plane frame, data or ACK, not for us and not heard before, header included,
   [origin][dst][seq][flags][via][data].  msh_relay puts such a frame
   from another port out here once, its origin, destination and seq kept, one hop spent; -1 when it has none left,
   or on the links plane */
void msh_set_heard(msh *m, void (*heard)(void *u, const unsigned char *frame, int bl), void *u);
int  msh_relay(msh *m, const unsigned char *frame, int bl, double now);
int  msh_dst(const msh *m, int want, double now);  /* want, else the pinned peer, else every node or the best neighbour */
int  msh_best_neighbor(const msh *m, double now);
void msh_get(const msh *m, double now, msh_status *s);
/* the link INFO follows, or 0: the one carrying or about to carry the send, else the pinned peer's, else the first up */
/* the in-frame station ID for every link the node opens: as hsl_set_ident_frame */
/* the ISM TX rules on every link and on the frames the node keys itself: hsl_set_gate */
void msh_set_gate(msh *m, int (*clear)(void *u, double dur, double *wait, char *why, int cap), void *u);
void msh_set_ident_frame(msh *m, int (*due)(void *u, char *call, int take), void (*heard)(void *u, const char *call), void *u);
hsl *msh_link(msh *m);
hsl *msh_link_to(msh *m, int peer);      /* the link kept for peer, or 0                                             */

#endif
