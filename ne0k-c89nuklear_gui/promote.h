/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* promote.h -- general.modem css_promote_ofdm, point to point, C89: the paths of the Qt app's engine/mesh_node.py
 * (MeshNode, phy_mode css_then_ofdm) that a pair uses, without threads.  CSS is the control plane, OFDM the data plane
 * brought up on demand:
 *   1. the sender sends OFDM_HS_REQ over CSS and waits for the CSS ACK (req_retries resends);
 *   2. the peer ACKs over CSS and, once its ACK has aired, becomes the responder of an OFDM link; the sender becomes
 *      its initiator.  The link runs mode arq, sender both: either end sends DATA on it once it is up;
 *   3. the payload goes over that link.  If the REQ is never answered, the handshake fails or the data goes unACKed,
 *      the sender falls back to CSS DATA (stop-and-wait, a CSS ACK, data_retries resends) and stops asking for OFDM
 *      for that peer until the peer sends a REQ itself.
 * auto_link (general.auto_link): the initiator end (role, or the lower id) trains the link at power-on, data or not,
 * and again whenever it drops.  Every CSS packet goes through the CSMA/CA outbox of engine/mesh_mac.py (Csma): an
 * idle slot first, a random backoff frozen while the channel is busy, ACKs released after the node's id stagger with
 * no contention.  A CSS DATA or ACK from the peer while linked drops the OFDM link.  Not here: beacons, the mesh
 * neighbour table, the passive OFDM detector, airtime windows, blockout, topologies other than p2p. */
#ifndef NE0K_PROMOTE_H
#define NE0K_PROMOTE_H

#define PMC_TYPE_DATA 1
#define PMC_TYPE_ACK  2
#define PMC_TYPE_REQ  6

enum { PMC_LINK_NONE, PMC_LINK_RUNNING, PMC_LINK_UP, PMC_LINK_FAILED };

typedef struct {
    int    me, peer, initiator, auto_link;
    int    req_retries, data_retries;
    double ack_wait_s;           /* 0 = derive from the ACK airtime */
    double link_idle_s, hs_timeout_s, hs_gate_s;
    double slot_s, id_slot_s, ack_stagger_s, tx_tail_s, settle_s;
    int    cw_slots, cw_max_slots;
    double ack_air_s, hang_s;    /* a header-only CSS packet's airtime; css.hang_s */
    unsigned long seed;
    void  *u;
    int  (*css_send)(void *u, int type, int dst, int seq, const unsigned char *pl, int n);   /* key it now; 0 = queued */
    int  (*tx_idle)(void *u);                    /* everything queued has played */
    int  (*css_busy)(void *u);                   /* CSS carrier sense */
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
int  pmc_busy(const pmc *p);                     /* a payload not yet delivered or given up on */
void pmc_css_rx(pmc *p, int src, int dst, int type, int seq, const unsigned char *pl, int n, double now);
void pmc_link_rx(pmc *p, const unsigned char *d, int n);
void pmc_link_sent(pmc *p, int ok);
void pmc_status(const pmc *p, double now, char *out, int cap);

#endif
