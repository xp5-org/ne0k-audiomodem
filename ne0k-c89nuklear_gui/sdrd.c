/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdrd.c -- the radio server: the radios of sdrsvc.c in a process of their own, so modem processes share one Pluto or
 * any sdr.h radio.  PARITY_AUDIT.md section 10.
 *
 *   sdrd [-l ADDR] [-p PORT] [-t LEAD_S] [-b BACKLOG_S] [-v]
 *
 * Listens on ADDR:PORT, 127.0.0.1:7355 by default; -l 0.0.0.0 serves the network, with no authentication, so keep it
 * on a trusted segment.  A modem opens a channel with the TX or RX address sdr:sdrd:HOST[:PORT]/DEVICE,f=FREQ[,...]:
 * one TCP connection a channel, sdrd_proto.h.  Each connection attaches one sdrsvc channel here with the address after
 * the slash, so channels from every client share the radios, the chains, the 1 / n TX sum and the keyed TX LO exactly
 * as ports in one process do.  RX goes out as it comes off the channelizer; TX is pulled: after every radio block the
 * server asks for as many samples as it took, holding -t seconds ahead, SDRD_PREFILL_S by default, and plays silence
 * for what has not come.  -t is the latency the server adds: shorter answers sooner, longer rides out a busy client.
 * A client that stops reading past -b seconds of RX, SDRD_BACKLOG_S by default, loses RX, counted in the status.  The connection closing detaches
 * the channel; the last channel of a radio closes it.  -v logs every attach and detach line by line to stderr. */
#define _XOPEN_SOURCE 600
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <poll.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include "sdrsvc.h"
#include "sdrd_proto.h"

typedef struct {
    int fd, rate, rx, tx, dead;
    char addr[600], peer[80];
    sdrsvc_ch *ch;
    pthread_mutex_t lk;                 /* out, fifo, hop: the radio thread and the connection's */
    unsigned char *out;                 /* messages waiting to be sent */
    long out_n, out_cap, out_max;
    float *fifo;                        /* TX pairs from the client, I,Q interleaved */
    long f_n, f_cap;
    double hop_hz;
    int have_hop;
    long rx_dropped;
    unsigned char *in;                  /* the receive side's partial message */
    long in_n, in_cap;
} conn;

static int verbose;
static double prefill_s = SDRD_PREFILL_S, backlog_s = SDRD_BACKLOG_S;   /* -t, -b */

static double now_s(void)
{
    struct timeval t;
    gettimeofday(&t, 0);
    return (double)t.tv_sec + t.tv_usec * 1e-6;
}

static void say(const conn *c, const char *s) { if (verbose) fprintf(stderr, "sdrd %s: %s\n", c->peer, s); }

/* a message onto the send queue; the lock held by the caller.  0, or -1 when the queue is past its cap */
static int q_msg(conn *c, int type, const void *a, long na, const void *b, long nb, int may_drop)
{
    long n = na + nb, need = c->out_n + SDRD_HDR + n;
    if (may_drop && need > c->out_max) return -1;
    if (need > c->out_cap) {
        long cap = need + need / 2 + 4096;
        unsigned char *q = (unsigned char *)realloc(c->out, (size_t)cap);
        if (!q) return -1;
        c->out = q; c->out_cap = cap;
    }
    c->out[c->out_n] = (unsigned char)type;
    c->out[c->out_n + 1] = (unsigned char)n; c->out[c->out_n + 2] = (unsigned char)(n >> 8);
    c->out[c->out_n + 3] = (unsigned char)(n >> 16); c->out[c->out_n + 4] = (unsigned char)(n >> 24);
    if (na) memcpy(c->out + c->out_n + SDRD_HDR, a, (size_t)na);
    if (nb) memcpy(c->out + c->out_n + SDRD_HDR + na, b, (size_t)nb);
    c->out_n = need;
    return 0;
}

static void q_need(conn *c, long n)
{
    unsigned char b[4];
    b[0] = (unsigned char)n; b[1] = (unsigned char)(n >> 8); b[2] = (unsigned char)(n >> 16); b[3] = (unsigned char)(n >> 24);
    q_msg(c, 'N', b, 4, 0, 0, 0);
}

/* ---- the channel's callbacks, on the radio's thread ---- */
static void cb_rx(void *u, const float *i, const float *q, long n)
{
    conn *c = (conn *)u;
    float *b = (float *)malloc(sizeof(float) * 2 * (size_t)(n > 0 ? n : 1));
    long k;
    if (!b) return;
    for (k = 0; k < n; k++) { b[2 * k] = i[k]; b[2 * k + 1] = q[k]; }
    pthread_mutex_lock(&c->lk);
    if (q_msg(c, 'R', b, 8 * n, 0, 0, 1) < 0) c->rx_dropped += n;
    pthread_mutex_unlock(&c->lk);
    free(b);
}
static long cb_tx(void *u, float *i, float *q, long n)
{
    conn *c = (conn *)u;
    long k, got;
    pthread_mutex_lock(&c->lk);
    got = c->f_n < n ? c->f_n : n;
    for (k = 0; k < got; k++) { i[k] = c->fifo[2 * k]; q[k] = c->fifo[2 * k + 1]; }
    for (k = got; k < n; k++) i[k] = q[k] = 0.0f;
    if (got) { memmove(c->fifo, c->fifo + 2 * got, sizeof(float) * 2 * (size_t)(c->f_n - got)); c->f_n -= got; }
    q_need(c, n);                                    /* what this block took, again */
    pthread_mutex_unlock(&c->lk);
    return n;
}
static int cb_hop(void *u, double *hz)
{
    conn *c = (conn *)u;
    int r;
    pthread_mutex_lock(&c->lk);
    r = c->have_hop;
    if (r) *hz = c->hop_hz;
    pthread_mutex_unlock(&c->lk);
    return r;
}
static void cb_err(void *u, const char *m)
{
    conn *c = (conn *)u;
    pthread_mutex_lock(&c->lk);
    q_msg(c, 'E', m, (long)strlen(m), 0, 0, 0); c->dead = 1;
    pthread_mutex_unlock(&c->lk);
}
static void cb_warn(void *u, const char *m)
{
    conn *c = (conn *)u;
    pthread_mutex_lock(&c->lk);
    q_msg(c, 'W', m, (long)strlen(m), 0, 0, 0);
    pthread_mutex_unlock(&c->lk);
}

/* ---- the connection ---- */
static int take_tx(conn *c, const unsigned char *p, long n)
{
    long m = n / 8, cap = (long)(2.0 * c->rate);         /* two seconds ahead at most */
    pthread_mutex_lock(&c->lk);
    if (c->f_n + m > cap) m = cap - c->f_n;
    if (m > 0) {
        if (c->f_n + m > c->f_cap) {
            long nc = c->f_n + m + c->rate / 10;
            float *f = (float *)realloc(c->fifo, sizeof(float) * 2 * (size_t)nc);
            if (!f) { pthread_mutex_unlock(&c->lk); return -1; }
            c->fifo = f; c->f_cap = nc;
        }
        memcpy(c->fifo + 2 * c->f_n, p, 8 * (size_t)m);
        c->f_n += m;
    }
    pthread_mutex_unlock(&c->lk);
    return 0;
}

static int on_msg(conn *c, int t, const unsigned char *p, long n)
{
    char e[700], hint[200], head[64];
    if (!c->ch) {                                         /* the attach comes first */
        sdrsvc_io io;
        const char *nl;
        int rate = 0, rx = 0, tx = 0;
        if (t != 'A') return -1;
        nl = strchr((const char *)p, '\n');
        if (!nl || sscanf((const char *)p, "SDRD1 rate=%d rx=%d tx=%d", &rate, &rx, &tx) != 3 || rate <= 0) {
            pthread_mutex_lock(&c->lk); q_msg(c, 'E', "sdrd: a bad attach", 17, 0, 0, 0); pthread_mutex_unlock(&c->lk);
            return -1;
        }
        sprintf(c->addr, "%.590s", nl + 1);
        c->rate = rate; c->rx = rx; c->tx = tx;
        c->out_max = (long)(backlog_s * rate) * 8 + 65536;
        memset(&io, 0, sizeof io);
        io.rx = rx ? cb_rx : 0; io.tx = tx ? cb_tx : 0; io.hop = cb_hop; io.err = cb_err; io.warn = cb_warn; io.u = c;
        pthread_mutex_lock(&c->lk);
        q_need(c, tx ? (long)(prefill_s * rate) : 0);   /* queued first: the client fills the FIFO before playing */
        pthread_mutex_unlock(&c->lk);
        c->ch = sdrsvc_attach(c->addr, rate, &io, e, (int)sizeof e);
        pthread_mutex_lock(&c->lk);
        if (!c->ch) {
            c->out_n = 0;
            q_msg(c, 'E', e, (long)strlen(e), 0, 0, 0);
            pthread_mutex_unlock(&c->lk);
            sprintf(head, "attach refused"); say(c, head); say(c, e);
            return -1;
        }
        if (!sdrsvc_hint(c->ch, hint, (int)sizeof hint)) hint[0] = 0;
        sprintf(head, "latency=%ld\n", sdrsvc_tx_latency(c->ch) + (long)(prefill_s * rate));
        {   /* the O goes ahead of the prefill N and anything the radio queued meanwhile */
            long rn = c->out_n;
            unsigned char *rest = rn ? (unsigned char *)malloc((size_t)rn) : 0;
            if (rn && !rest) { pthread_mutex_unlock(&c->lk); return -1; }
            if (rn) memcpy(rest, c->out, (size_t)rn);
            c->out_n = 0;
            if (q_msg(c, 'O', head, (long)strlen(head), hint, (long)strlen(hint), 0) < 0) { free(rest); pthread_mutex_unlock(&c->lk); return -1; }
            if (rn) {
                if (c->out_n + rn > c->out_cap) {
                    unsigned char *q = (unsigned char *)realloc(c->out, (size_t)(c->out_n + rn));
                    if (!q) { free(rest); pthread_mutex_unlock(&c->lk); return -1; }
                    c->out = q; c->out_cap = c->out_n + rn;
                }
                memcpy(c->out + c->out_n, rest, (size_t)rn); c->out_n += rn;
            }
            free(rest);
        }
        pthread_mutex_unlock(&c->lk);
        say(c, c->addr);
        return 0;
    }
    if (t == 'T') return take_tx(c, p, n);
    if (t == 'H') {
        double hz = atof((const char *)p);
        pthread_mutex_lock(&c->lk); c->hop_hz = hz; c->have_hop = hz > 0.0; pthread_mutex_unlock(&c->lk);
        return 0;
    }
    return 0;                                             /* unknown: skipped, a newer client */
}

/* complete messages out of the receive buffer */
static int parse_in(conn *c)
{
    long o = 0;
    while (c->in_n - o >= SDRD_HDR) {
        unsigned long n = (unsigned long)c->in[o + 1] | (unsigned long)c->in[o + 2] << 8 | (unsigned long)c->in[o + 3] << 16
                        | (unsigned long)c->in[o + 4] << 24;
        if (n > (unsigned long)SDRD_MAX_MSG) return -1;
        if (c->in_n - o < SDRD_HDR + (long)n) break;
        {   /* a NUL after the payload for the text messages: recv leaves a byte free past the data */
            int t = c->in[o];
            unsigned char keep = c->in[o + SDRD_HDR + n];
            int rc;
            c->in[o + SDRD_HDR + n] = 0;
            rc = on_msg(c, t, c->in + o + SDRD_HDR, (long)n);
            c->in[o + SDRD_HDR + n] = keep;
            if (rc < 0) return -1;
        }
        o += SDRD_HDR + (long)n;
    }
    if (o) { memmove(c->in, c->in + o, (size_t)(c->in_n - o)); c->in_n -= o; }
    return 0;
}

static void periodic(conn *c, double *t_st, double *t_sp)
{
    double t = now_s();
    if (!c->ch) return;
    if (t - *t_st >= 1.0) {
        static char st[3000];
        char d[80];
        int l = sdrsvc_status(st, (int)sizeof st - 100);
        if (c->rx_dropped) { sprintf(d, "  this client lost %ld RX samples reading late\n", c->rx_dropped); strcat(st + l, d); l += (int)strlen(d); }
        pthread_mutex_lock(&c->lk); q_msg(c, 'S', st, l, 0, 0, 0); pthread_mutex_unlock(&c->lk);
        *t_st = t;
    }
    if (t - *t_sp >= 0.5) {
        float db[SDRD_SPEC_N];
        double lo, rate, chz[8], bw = 0.0;
        int nch = 0, k = sdrsvc_radio_of(c->ch), i, l;
        char h[400];
        if (k >= 0 && sdrsvc_spectrum(k, db, SDRD_SPEC_N, &lo, &rate, chz, 8, &nch, &bw)) {
            l = sprintf(h, "%.3f %.1f %.1f %d", lo, rate, bw, nch);
            for (i = 0; i < nch; i++) l += sprintf(h + l, " %.3f", chz[i]);
            h[l++] = '\n';
            pthread_mutex_lock(&c->lk); q_msg(c, 'P', h, l, db, (long)sizeof db, 1); pthread_mutex_unlock(&c->lk);
        }
        *t_sp = t;
    }
}

static void *conn_thread(void *arg)
{
    conn *c = (conn *)arg;
    double t_st = 0.0, t_sp = 0.0;
    int fl = fcntl(c->fd, F_GETFL, 0);
    fcntl(c->fd, F_SETFL, fl | O_NONBLOCK);
    for (;;) {
        struct pollfd pf;
        int want_out, dead;
        pthread_mutex_lock(&c->lk); want_out = c->out_n > 0; dead = c->dead && !c->out_n; pthread_mutex_unlock(&c->lk);
        if (dead) break;
        pf.fd = c->fd; pf.events = (short)(POLLIN | (want_out ? POLLOUT : 0)); pf.revents = 0;
        if (poll(&pf, 1, 20) < 0 && errno != EINTR) break;
        if (pf.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        if (pf.revents & POLLOUT) {
            long w;
            pthread_mutex_lock(&c->lk);
            w = (long)send(c->fd, c->out, (size_t)c->out_n, 0);
            if (w > 0) { memmove(c->out, c->out + w, (size_t)(c->out_n - w)); c->out_n -= w; }
            pthread_mutex_unlock(&c->lk);
            if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) break;
        }
        if (pf.revents & POLLIN) {
            long g;
            if (c->in_cap - c->in_n < 65536) {
                long nc = c->in_cap * 2 + 65536;
                unsigned char *q = (unsigned char *)realloc(c->in, (size_t)nc);
                if (!q) break;
                c->in = q; c->in_cap = nc;
            }
            g = (long)recv(c->fd, c->in + c->in_n, (size_t)(c->in_cap - c->in_n - 1), 0);
            if (g == 0) break;
            if (g < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) break;
            if (g > 0) { c->in_n += g; if (parse_in(c) < 0) { pthread_mutex_lock(&c->lk); c->dead = 1; pthread_mutex_unlock(&c->lk); } }
        }
        periodic(c, &t_st, &t_sp);
    }
    if (c->ch) { sdrsvc_detach(c->ch); say(c, "detached"); }
    close(c->fd);
    pthread_mutex_destroy(&c->lk);
    free(c->out); free(c->fifo); free(c->in); free(c);
    return 0;
}

int main(int argc, char **argv)
{
    const char *addr = "127.0.0.1", *port = SDRD_PORT;
    struct addrinfo hints, *res, *ai;
    int lfd = -1, k, rc, one = 1;
    for (k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "-l") && k + 1 < argc) addr = argv[++k];
        else if (!strcmp(argv[k], "-p") && k + 1 < argc) port = argv[++k];
        else if (!strcmp(argv[k], "-t") && k + 1 < argc) prefill_s = atof(argv[++k]);
        else if (!strcmp(argv[k], "-b") && k + 1 < argc) backlog_s = atof(argv[++k]);
        else if (!strcmp(argv[k], "-v")) verbose = 1;
        else {
            fprintf(stderr, "usage: sdrd [-l ADDR] [-p PORT] [-t LEAD_S] [-b BACKLOG_S] [-v]   default 127.0.0.1:%s, -t %.2f, -b %.1f\n",
                    SDRD_PORT, SDRD_PREFILL_S, SDRD_BACKLOG_S);
            return 2;
        }
    }
    if (prefill_s < SDRD_PREFILL_MIN || prefill_s > SDRD_PREFILL_MAX) {
        fprintf(stderr, "sdrd: -t %g: the TX lead is %.2f .. %.1f s\n", prefill_s, SDRD_PREFILL_MIN, SDRD_PREFILL_MAX); return 2;
    }
    if (backlog_s < SDRD_BACKLOG_MIN || backlog_s > SDRD_BACKLOG_MAX) {
        fprintf(stderr, "sdrd: -b %g: the RX backlog is %.1f .. %.0f s\n", backlog_s, SDRD_BACKLOG_MIN, SDRD_BACKLOG_MAX); return 2;
    }
    signal(SIGPIPE, SIG_IGN);
    memset(&hints, 0, sizeof hints);
    hints.ai_socktype = SOCK_STREAM; hints.ai_flags = AI_PASSIVE;
    rc = getaddrinfo(addr, port, &hints, &res);
    if (rc) { fprintf(stderr, "sdrd: %s: %s\n", addr, gai_strerror(rc)); return 1; }
    for (ai = res; ai && lfd < 0; ai = ai->ai_next) {
        int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) continue;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (char *)&one, sizeof one);
        if (bind(fd, ai->ai_addr, ai->ai_addrlen) || listen(fd, 8)) { close(fd); continue; }
        lfd = fd;
    }
    freeaddrinfo(res);
    if (lfd < 0) { fprintf(stderr, "sdrd: cannot listen on %s:%s: %s\n", addr, port, strerror(errno)); return 1; }
    fprintf(stderr, "sdrd: serving radios on %s:%s, TX lead %.2f s, RX backlog %.1f s\n", addr, port, prefill_s, backlog_s);
    for (;;) {
        struct sockaddr_storage sa;
        socklen_t sl = sizeof sa;
        char hb[64], pb[16];
        pthread_t th;
        conn *c;
        int fd = accept(lfd, (struct sockaddr *)&sa, &sl);
        if (fd < 0) { if (errno == EINTR) continue; perror("sdrd: accept"); return 1; }
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof one);
        c = (conn *)calloc(1, sizeof *c);
        if (!c) { close(fd); continue; }
        c->fd = fd;
        pthread_mutex_init(&c->lk, 0);
        if (getnameinfo((struct sockaddr *)&sa, sl, hb, sizeof hb, pb, sizeof pb, NI_NUMERICHOST | NI_NUMERICSERV) == 0)
            sprintf(c->peer, "%.60s:%.10s", hb, pb);
        else strcpy(c->peer, "client");
        if (pthread_create(&th, 0, conn_thread, c) != 0) { close(fd); pthread_mutex_destroy(&c->lk); free(c); continue; }
        pthread_detach(th);
    }
}
