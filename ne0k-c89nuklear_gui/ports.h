/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ports.h -- one node on several channels and devices at once, PARITY_AUDIT.md section 10, c89 only.
 *
 * Port 0 is the station main.c runs from every other settings page.  Ports 1 .. AIO_PORTS - 1, Settings > Ports, each
 * run an OFDM station of their own: their own RX and TX device through their own copy of aio.c, aio_ops.h, their own
 * point-to-point link, mesh node or hub MAC from the same OFDM and general settings as port 0, and their own TX rules
 * gate from their TX address.  An I/Q device on both sides runs the complex link, iq_link.c, point to point.
 *
 *   isolation  ports.iso_AB for each pair: independent, mute = one's TX mutes the other's receiver, turns = one TX at a
 *              time and none while the other hears a burst.  Port 0 takes part: main.c asks ports_rx_muted(0) and
 *              ports_tx_blocked(0).
 *   bridge     ports.bridge: repeat = a message heard on one port goes out on every other once; mesh = a mesh
 *              broadcast-plane frame heard on one port goes out on the other mesh ports once; hub_backbone = a page
 *              written @N: for a node N not on this cell goes up the backbone port, one from the backbone for a local
 *              spoke goes down.  A 60 s duplicate check keeps a message from going round.  The origin goes with it
             where the far plane has a field for it: a broadcast-plane mesh frame crosses whole, header and all, and
             its ACK comes back the same way; a hub page and a broadcast-plane send carry it in their header, a hub
             taking it only for a node that is not one of its own clients.  A point-to-point link, the complex link
             and the mesh links plane carry the bridge's id.
 *   bond       bond.enabled: ports whose bond.pK_leg is tx or rx run one way as legs of Settings > Link bond, bond.h; their
 *              bytes go to the bond, never to a bridge, and legs never mute one another.
 *   control    main.c hands "@k <command>" to ports_ctl: STATUS, INFO, SEND <text>, SENDHEX <hex>, RESTART.
 * Every call runs on main's thread. */
#ifndef NE0K_PORTS_H
#define NE0K_PORTS_H

#include "hs_link.h"
#include "mesh.h"
#include "hub.h"
#include "aio_ops.h"

typedef struct {
    void (*link_cfg)(hsl_cfg *c, const char *role, const char *link_type);   /* port 0's link config for these */
    void (*mesh_cfg)(msh_cfg *mc, const hsl_cfg *c, const char *role);
    void (*hub_cfg)(hub_cfg *hc, const hsl_cfg *c, const char *tp);
    const char *(*sv)(const char *key, const char *def);
    double (*num)(const char *key);
    void (*log)(const char *s);
    void (*deliver)(int port, int origin, const unsigned char *d, int n);     /* a message heard on a port */
    int  (*send0)(int dst, const unsigned char *d, int n);                    /* a bridged message out on port 0 */
    int  (*send0_from)(int origin, int dst, const unsigned char *d, int n);   /* the same for origin; 0: send0 */
    int  (*relay0)(const unsigned char *frame, int bl);                       /* port 0's msh_relay; 0 none */
    int  (*rx_busy0)(void);                                                   /* port 0 hears a burst now */
    int  (*gate_open)(int port, char *err, int errlen);                       /* the TX rules on a port's TX */
    void (*gate_close)(int port);
    double (*now)(void);                                                      /* main's clock; links opened before
                                                                                 the first ports_poll start on it */
    int  rate;                                                                /* the session rate */
    /* Settings > Link bond: a whole message the bond put together from its RX legs, and the end of a send; 0: deliver
       on port 0 */
    void (*deliver_bond)(int origin, const unsigned char *d, int n);
    void (*bond_sent)(int ok, const char *why);
} ports_host;

void ports_init(const ports_host *h);
int  ports_start(char *err, int errlen);       /* opens every enabled port; 0 ok, else err names the first failure */
void ports_stop(void);
void ports_poll(double now);
int  ports_on(int k);                          /* port k runs */
int  ports_rx_muted(int k);                    /* port k's receiver is muted now by another port's TX */
int  ports_tx_blocked(int k);                  /* port k may not key now */
int  ports_tx_active(int k);                   /* port k is sending or still on air now */
void ports_bridge(int from, int origin, const unsigned char *d, int n);   /* a message heard on port `from` */
int  ports_send(int k, int dst, const unsigned char *d, int n, char *why, int whylen);
/* the same for a bridge: origin rides the mesh broadcast plane's and the hub page's header, -1 or another link: ours */
int  ports_send_from(int k, int origin, int dst, const unsigned char *d, int n, char *why, int whylen);
/* a mesh broadcast-plane frame heard on port `from` and not for us, header included: msh_set_heard's callback, port 0's
   from main.c */
void ports_mesh_heard(int from, const unsigned char *frame, int bl);
int  ports_info(int k, char *out, int cap);    /* lines key=value for port k, 1 .. AIO_PORTS - 1 */
/* "@k <command>": the reply lines through out; 0 handled */
int  ports_ctl(int k, const char *cmd, void (*out)(const char *line));
/* Settings > Link bond, bond.h: ports 1 .. 3 as one-way legs of one point-to-point stream.  on: the bond runs; send: 0
   queued; info: its INFO lines, the length */
int  ports_bond_on(void);
int  ports_bond_max(void);                   /* bytes one bond message may be, 0 with the bond off */
int  ports_bond_send(const unsigned char *d, int n, char *why, int whylen);
int  ports_bond_info(char *out, int cap);
int  ports_bond_reset(void);                 /* 0 counters zeroed, -1 the bond is off */

#endif
