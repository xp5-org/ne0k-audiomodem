/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* promote.h -- general.modem css_promote_ofdm, C89: the paths of the Qt app's engine/mesh_node.py (MeshNode, phy_mode
 * css_then_ofdm) without threads, point to point or, with mesh, general.topology mesh.  CSS is the control plane, OFDM
 * the data plane brought up on demand:
 *   1. the sender sends OFDM_HS_REQ over CSS to the transfer's peer and waits for the CSS ACK (req_retries resends);
 *   2. the peer ACKs over CSS and, once its ACK has aired, becomes the responder of an OFDM link; the sender becomes
 *      its initiator.  The link runs mode arq, sender both: either end sends DATA on it once it is up;
 *   3. the payload goes over that link.  If the REQ is never answered, the handshake fails or the data goes unACKed,
 *      the sender falls back to CSS DATA (stop-and-wait, a CSS ACK, data_retries resends) and stops asking for OFDM
 *      for that peer until the peer sends a REQ itself.
 * auto_link (general.auto_link): the initiator end (role, or the lower id) trains the link to the peer at power-on,
 * data or not, and again whenever it drops; on the mesh, to pmc_dst's choice.  Every CSS packet goes through the
 * CSMA/CA outbox of engine/mesh_mac.py (Csma): an idle slot first, a random backoff frozen while the channel is busy,
 * ACKs released after the node's id stagger with no contention, a beacon only when nothing else waits.  An ACK also
 * waits while the main scanner is inside a transmission, at most rx_open's answer, three main frame periods in Qt, so
 * it does not land on the rest of the packet it answers.  A REQ overheard between two other nodes keeps this node from
 * starting a send, a beacon or a handshake of its own for hold_s, so it cannot trample the handshake that follows.  A
 * CSS DATA or ACK from the linked peer drops the OFDM link.
 * Mesh: one radio, so one OFDM link, to whichever peer it was opened with; a send to another peer drops it first, and
 * a REQ while it is up gets no ACK, so the requester tries again.  Want-OFDM, ACKs and duplicates are kept per peer.
 * A send to -1 goes to general.mesh_dst, else the strongest node heard within 3 * beacon_max_s.  With beacon, a CSS
 * BEACON to every node on mesh_mac.Rechirp's cadence: the first one (id % 16) s + uniform(0, first_beacon_s) after
 * start, then every interval * uniform(0.7, 1.0), the interval half a symbol over the worst peer's clock drift, the
 * median of its last 5 grid reads, between beacon_min_s and beacon_max_s.  Not here: airtime windows and blockout on
 * the CSS plane, which Qt's css_then_ofdm has not either.
 * The passive OFDM detector, general.ofdm_detect and MeshNode._detect, runs in the caller, which owns the audio: while
 * pmc_detect_wanted says a peer was heard over CSS, OFDM has been given up on for it and no link is open, it judges
 * the last ofdm_detect_period_s + 1 s heard every ofdm_detect_period_s on a quiet channel with ofdmdet.h, and a hit
 * calls pmc_detect_hit, which asks for OFDM again. */
#ifndef NE0K_PROMOTE_H
#define NE0K_PROMOTE_H

#define PMC_TYPE_BEACON 0
#define PMC_TYPE_DATA 1
#define PMC_TYPE_ACK  2
#define PMC_TYPE_REQ  6

enum { PMC_LINK_NONE, PMC_LINK_RUNNING, PMC_LINK_UP, PMC_LINK_FAILED };

typedef struct {
    int    me, peer, initiator, auto_link;   /* point to point, peer 15: learnt from the first CSS packet heard */
    int    req_retries, data_retries;
    double ack_wait_s;           /* 0 = derive from the ACK airtime */
    double link_idle_s, hs_timeout_s, hs_gate_s;
    double hold_s;               /* quiet after overhearing a REQ between two other nodes; 0 none */
    double slot_s, id_slot_s, ack_stagger_s, tx_tail_s, settle_s;
    int    cw_slots, cw_max_slots;
    double ack_air_s, hang_s;    /* a header-only CSS packet's airtime; css.hang_s */
    unsigned long seed;
    void  *u;
    int  (*css_send)(void *u, int type, int dst, int seq, const unsigned char *pl, int n);   /* key it now; 0 = queued */
    int  (*tx_idle)(void *u);                    /* everything queued has played */
    int  (*css_busy)(void *u);                   /* CSS carrier sense */
    /* topology mesh: any node, one OFDM link at a time to whichever peer the transfer is for */
    int    mesh, role;                           /* role -1 auto: the lower id initiates; 1 initiator, 0 responder  */
    int    mesh_dst;                             /* general.mesh_dst, 0 = the best neighbour                        */
    int    beacon;                               /* general.beacon: CSS beacons on Rechirp's cadence               */
    double beacon_min_s, beacon_max_s, first_beacon_s;
    double sps_eff, fs;                          /* the CSS symbol period in samples at fs: Rechirp's grid window   */
    int  (*link_new_to)(void *u, int initiator, int peer);   /* the link to peer; 0 = started.  Mesh only      */
    double (*rx_open)(void *u);                  /* _hold_while_receiving: while the main CSS scanner is inside a
                                                    transmission, the longest an ACK waits for it, s; 0 = not inside */
    int  (*tx_clear)(void *u, int n, double *wait, char *why, int cap);   /* the ISM TX rules for a CSS packet of n
                                                    payload bytes, Session.tx_hold_s: 1 with wait 0 go, wait > 0 hold, 0 refused.
                                                    A hold moves the packet off every timer; 0 = no rules */
    int  (*link_new)(void *u, int initiator);    /* start the OFDM link (arq, sender both); 0 = started */
    int  (*link_state)(void *u);                 /* PMC_LINK_* */
    int  (*link_send)(void *u, const unsigned char *d, int n);   /* 0 = accepted; the result comes as pmc_link_sent */
    void (*link_drop)(void *u);
    void (*deliver)(void *u, int src, const unsigned char *d, int n, int ofdm);
    void (*log)(void *u, const char *s);
} pmc_cfg;

typedef struct pmc pmc;

pmc *pmc_new(const pmc_cfg *c);
void pmc_free(pmc *p);
void pmc_poll(pmc *p, double now);               /* monotonic seconds */
int  pmc_send(pmc *p, const unsigned char *d, int n, char *why, int whylen);   /* queue one payload; 0 ok */
/* to dst, -1 = pmc_dst's choice when its turn comes; point to point every send goes to the peer */
int  pmc_send_to(pmc *p, int dst, const unsigned char *d, int n, char *why, int whylen);
int  pmc_dst(const pmc *p, int want, double now);     /* want, else general.mesh_dst, else the best neighbour; -1 */
int  pmc_best_neighbor(const pmc *p, double now);     /* the strongest heard within 3 * beacon_max_s, -1 none   */
/* every CSS packet heard, before pmc_css_rx: its source, SNR and, when known, its chirp grid against ours in ppm */
void pmc_css_heard(pmc *p, int src, double snr_db, int has_ppm, double ppm, double now);
int  pmc_busy(const pmc *p);                     /* a payload not yet delivered or given up on */
void pmc_css_rx(pmc *p, int src, int dst, int type, int seq, const unsigned char *pl, int n, double now);
void pmc_link_rx(pmc *p, const unsigned char *d, int n);
void pmc_link_sent(pmc *p, int ok);
void pmc_status(const pmc *p, double now, char *out, int cap);
int  pmc_detect_wanted(const pmc *p);
void pmc_detect_hit(pmc *p, double coherence);

#endif
