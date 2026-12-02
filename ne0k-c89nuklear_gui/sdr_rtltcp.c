/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdr_rtltcp.c -- an RTL-SDR dongle through an rtl_tcp server, receive only, no library: the second radio type under
 * sdr.h, PARITY_AUDIT.md 10.1.  Address rtltcp:HOST[:PORT], port 1234 by default, the rtl_tcp default.
 *
 * rtl_tcp sends a 12-byte header, "RTL0", the tuner type and its gain count, big-endian, then unsigned 8-bit I,Q
 * pairs for as long as the connection stays open.  Commands are 5 bytes: the command, then a big-endian 32-bit value;
 * 0x01 centre frequency Hz, 0x02 sample rate, 0x03 gain mode 0 auto 1 manual, 0x04 gain in tenths of a dB, 0x08 the
 * RTL2832 AGC.  The dongle's rates are 225001 to 300000 and 900001 to 3200000 S/s; this driver reports the upper span.
 * Samples go out as int16 I,Q at full scale 128, the 8-bit value less 127.5 rounded. */
#define _XOPEN_SOURCE 600
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include "sdr.h"

typedef struct {
    int fd, rx_open;
    char host[160], port[8];
    unsigned char *buf;
    long cap;
} rtl;

#define T(d) ((rtl *)(d)->priv)

static int t_open(sdr_dev *d, const char *rest)
{
    rtl *t = (rtl *)calloc(1, sizeof *t);
    struct addrinfo hints, *res, *ai;
    struct timeval tv;
    const char *colon;
    unsigned char hdr[12];
    long got = 0;
    int rc;
    if (!t) return sdr_fail(d, "rtltcp: out of memory%s%s", 0, 0);
    d->priv = t; t->fd = -1;
    colon = strrchr(rest, ':');
    if (colon) { snprintf(t->host, sizeof t->host, "%.*s", (int)(colon - rest), rest); snprintf(t->port, sizeof t->port, "%s", colon + 1); }
    else { snprintf(t->host, sizeof t->host, "%s", rest); strcpy(t->port, "1234"); }
    if (!t->host[0]) return sdr_fail(d, "rtltcp: want rtltcp:HOST[:PORT]%s%s", 0, 0);
    memset(&hints, 0, sizeof hints);
    hints.ai_socktype = SOCK_STREAM;
    rc = getaddrinfo(t->host, t->port, &hints, &res);
    if (rc) return sdr_fail(d, "rtltcp: %s: %s", t->host, gai_strerror(rc));
    for (ai = res; ai; ai = ai->ai_next) {
        int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol), one = 1;
        if (fd < 0) continue;
        tv.tv_sec = 5; tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof tv);
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof one);
        if (!connect(fd, ai->ai_addr, ai->ai_addrlen)) { t->fd = fd; break; }
        close(fd);
    }
    freeaddrinfo(res);
    if (t->fd < 0) return sdr_fail(d, "rtltcp: cannot connect to %s:%s", t->host, t->port);
    while (got < 12) {
        long n = (long)recv(t->fd, (char *)hdr + got, (size_t)(12 - got), 0);
        if (n <= 0) return sdr_fail(d, "rtltcp: no header from %s%s", t->host, 0);
        got += n;
    }
    if (memcmp(hdr, "RTL0", 4)) return sdr_fail(d, "rtltcp: %s is not an rtl_tcp server%s", t->host, 0);
    return 0;
}

static void t_close(sdr_dev *d)
{
    rtl *t = T(d);
    if (!t) return;
    if (t->fd >= 0) close(t->fd);
    free(t->buf); free(t);
    d->priv = 0;
}

static int t_caps(sdr_dev *d, sdr_caps *c)
{
    (void)d;
    memset(c, 0, sizeof *c);
    strcpy(c->model, "RTL-SDR over rtl_tcp");
    c->n_rx = 1; c->n_tx = 0;
    c->f_min = 24e6; c->f_max = 1766e6;
    c->rate_min = 900001.0; c->rate_max = 3.2e6;
    c->rx_fs = 128.0; c->tx_fs = 0.0;
    return 0;
}

static int cmd(sdr_dev *d, int c, unsigned long v)
{
    unsigned char b[5];
    b[0] = (unsigned char)c; b[1] = (unsigned char)(v >> 24); b[2] = (unsigned char)(v >> 16);
    b[3] = (unsigned char)(v >> 8); b[4] = (unsigned char)v;
    if (send(T(d)->fd, b, 5, 0) != 5) return sdr_fail(d, "rtltcp: command not sent: %s%s", strerror(errno), 0);
    return 0;
}

static int t_config(sdr_dev *d, const sdr_cfg *c)
{
    if (c->tx_mask || c->tx_chain) return sdr_fail(d, "rtltcp: an RTL-SDR is receive only%s%s", 0, 0);
    if (cmd(d, 0x02, (unsigned long)(c->rate + 0.5)) < 0 || cmd(d, 0x01, (unsigned long)(c->rx_f + 0.5)) < 0) return -1;
    if (c->rx_gain_db < -100) return cmd(d, 0x03, 0) < 0 || cmd(d, 0x08, 1) < 0 ? -1 : 0;
    if (cmd(d, 0x03, 1) < 0 || cmd(d, 0x08, 0) < 0) return -1;
    return cmd(d, 0x04, (unsigned long)(c->rx_gain_db * 10.0 + 0.5));
}

static int t_tune(sdr_dev *d, int tx, double hz)
{
    if (tx) return sdr_fail(d, "rtltcp: an RTL-SDR is receive only%s%s", 0, 0);
    return cmd(d, 0x01, (unsigned long)(hz + 0.5));
}

static int t_rx_start(sdr_dev *d, long n)
{
    rtl *t = T(d);
    if (n * 2 > t->cap) {
        free(t->buf);
        t->buf = (unsigned char *)malloc((size_t)n * 2);
        if (!t->buf) { t->cap = 0; return sdr_fail(d, "rtltcp: out of memory%s%s", 0, 0); }
        t->cap = n * 2;
    }
    t->rx_open = 1;
    return 0;
}

static long t_rx_read(sdr_dev *d, short *iq, long n)
{
    rtl *t = T(d);
    long want, got = 0, k;
    if (!t->rx_open) return sdr_fail(d, "rtltcp: RX not started%s%s", 0, 0);
    if (n * 2 > t->cap) n = t->cap / 2;
    want = n * 2;
    while (got < want) {
        long r = (long)recv(t->fd, (char *)t->buf + got, (size_t)(want - got), 0);
        if (r <= 0) return sdr_fail(d, "rtltcp: the stream stopped: %s%s", r ? strerror(errno) : "closed", 0);
        got += r;
    }
    for (k = 0; k < want; k++) iq[k] = (short)((int)t->buf[k] * 2 - 255) / 2;
    return n;
}

static void t_rx_stop(sdr_dev *d) { if (d->priv) T(d)->rx_open = 0; }

const sdr_driver sdr_rtltcp_driver = {
    "rtltcp", "RTL-SDR dongle through an rtl_tcp server, receive only",
    t_open, t_close, t_caps, t_config, t_tune, 0, 0, 0,
    t_rx_start, t_rx_read, t_rx_stop, 0, 0, 0
};
