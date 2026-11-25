/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* cssbcast.h -- the CSS broadcast port, C89: the Qt app's engine/css_bcast.py (CssBcastPort).  A one-way text
 * stream with a time code on a pty, for one sender and any number of late-joining listeners: no ACKs, no handshake.
 *
 * send     what the host writes to the tty is aired as broadcast DATA packets (dst 15), up to text_bytes per packet,
 *          payload = 1 length byte + text.  Every time_every-th packet, and every packet while the queue is empty,
 *          is a TIME packet instead: u32 big-endian UTC seconds at the instant its last chirp ends, scheduled so that
 *          lands on a whole second.  Each packet is followed by gap_s of silence.
 * receive  DATA from sender_id is written to the tty; a TIME packet sets the clock (offset = its stamp - our wall
 *          clock when its last frame ended).  The 4-bit seq counts lost packets; a packet with fewer frames than its
 *          length needs is counted damaged and dropped.
 * <link>.ctl, one line each:  host -> TIME | STATUS
 *          modem -> TIME <utc.sss> LOCK <age_s> N <n> OFFSET <s> | TIME NOLOCK;  CTS 1, PLL 0|1, BCAST role=.. (STATUS);
 *          PLL 1, TIMELOCK <utc> OFFSET <s>, RX <n> (unsolicited, listener). */
#ifndef NE0K_CSSBCAST_H
#define NE0K_CSSBCAST_H

#define CBC_BROADCAST 15
#define CBC_TYPE_DATA 1
#define CBC_TYPE_TIME 9

typedef struct {
    int    send;                 /* role send */
    int    node_id, sender_id, text_bytes, time_every, chunk;
    double gap_s, tx_latency_s;
    char   link_path[256];       /* expanded */
    /* the modem under the port (main.c): */
    void  *user;
    /* encode one broadcast packet, levelled; *pcm is malloc'd (the caller of play takes it over); *chirp_end_s = the
       last audible sample's time into the audio.  Returns the sample count, <= 0 on error. */
    long (*build)(void *user, int type, int seq, const unsigned char *pl, int n, float **pcm, double *chirp_end_s);
    int  (*play)(void *user, float *pcm, long n, int ident);   /* queue it (takes pcm); 0 = queued */
    int  (*tx_idle)(void *user);                               /* everything queued has played */
    int  (*pll)(void *user);                                   /* the CSS receiver is locked on chirps */
    void (*log)(void *user, const char *s);
} cbc_cfg;

typedef struct cbc cbc;

cbc *cbc_open(const cbc_cfg *c, char *why, int whylen);
void cbc_close(cbc *b);
void cbc_poll(cbc *b);                                         /* the tty, the control socket, the send schedule */
int  cbc_timeout_ms(const cbc *b);                             /* how soon cbc_poll wants to run again */
/* a decoded CSS packet (listener); t_last: wall clock (UTC s) at its last frame */
void cbc_rx(cbc *b, int src, int dst, int type, int seq, const unsigned char *pl, int n, int frames, int ok,
            double snr_db, double t_last);
void cbc_status(const cbc *b, char *out, int cap);            /* the BCAST line */
void cbc_time_line(const cbc *b, char *out, int cap);         /* the TIME line */
int  cbc_fd(const cbc *b);                                     /* the pty master, for the main loop's select */
int  cbc_ctl_fd(const cbc *b);
long cbc_tx_count(const cbc *b);
long cbc_rx_count(const cbc *b);
const char *cbc_slave(const cbc *b);

#endif
