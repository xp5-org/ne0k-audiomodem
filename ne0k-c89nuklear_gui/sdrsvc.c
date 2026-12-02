/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdrsvc.c -- the radios of this process, shared by every port that opens one; see sdrsvc.h. */
#define _XOPEN_SOURCE 600
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <errno.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include "sdr.h"
#include "chan.h"
#include "fftc.h"
#include "sdrsvc.h"
#include "sdrd_proto.h"

#define SV_MAX_DEV 4
#define SV_MAX_CH  8
#define SPEC_N     1024
#define BLK_DIV    50                   /* 20 ms device blocks, as aio.c */
#define SV_MAX_RMT (SDRSVC_MAX_RADIOS - SV_MAX_DEV)   /* channels served by sdrd */

struct rmt;
struct sdrsvc_ch {
    int used, dev;                      /* dev -1: served by sdrd, rm */
    struct rmt *rm;
    sdrsvc_io io;
    chan *chn;
    int fs, rxch, txch, keyed;
    double f, txf, last_tx;
    long m;                             /* session samples a block */
    float *fi, *fq;
};

typedef struct {
    int used;
    char key[256];                      /* the device address */
    sdr_dev *sd;
    sdr_caps cp;
    sdr_cfg cf;
    double rate, lo_rx, lo_tx, off, atten, hold, pout0, last_tx;
    int rx_mask, tx_mask, rx_on, tx_on, restart, keyed, n_ch;
    long B;
    pthread_t th;
    int have_th;
    volatile int stop;
    pthread_mutex_t lk;                 /* held by the thread over one block; attach and detach take it too */
    volatile int waiters;               /* other threads waiting on lk: the radio thread steps aside for them */
    sdrsvc_ch ch[SV_MAX_CH];
    float spec[SPEC_N];
    int spec_ok;
    double spec_t;
} radio;

/* lk for a thread other than the radio's: the radio thread takes lk back at once after each block, and a mutex is not
   fair, so a waiter counts itself in and the thread lets it go first */
static pthread_mutex_t g_wm = PTHREAD_MUTEX_INITIALIZER;
static void lk_take(radio *r)
{
    pthread_mutex_lock(&g_wm); r->waiters++; pthread_mutex_unlock(&g_wm);
    pthread_mutex_lock(&r->lk);
    pthread_mutex_lock(&g_wm); r->waiters--; pthread_mutex_unlock(&g_wm);
}

static radio R[SV_MAX_DEV];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;

static double now_s(void)
{
    struct timeval t;
    gettimeofday(&t, 0);
    return (double)t.tv_sec + t.tv_usec * 1e-6;
}

static int bits(int m) { int n = 0; while (m) { n += m & 1; m >>= 1; } return n; }
static int pos_in(int mask, int chain) { return bits(mask & ((1 << chain) - 1)); }   /* the chain's place in a frame */

static int opt(const char *opts, const char *key, double *v, int *agc)
{
    const char *p = opts;
    size_t kl = strlen(key);
    while (p && *p) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            int ok = 0;
            if (agc && !strncmp(p + kl + 1, "agc", 3)) { *agc = 1; return 1; }
            *v = sdr_parse_num(p + kl + 1, &ok);
            return ok ? 1 : -1;
        }
        p = strchr(p, ',');
        if (p) p++;
    }
    return 0;
}

static void fail_all(radio *r, const char *msg)
{
    int k;
    for (k = 0; k < SV_MAX_CH; k++) if (r->ch[k].used && r->ch[k].io.err) r->ch[k].io.err(r->ch[k].io.u, msg);
}

static int streams(radio *r)            /* (re)configure the chains in use and start their streams */
{
    sdr_rx_stop(r->sd); sdr_tx_stop(r->sd);
    r->cf.rx_mask = r->rx_mask; r->cf.tx_mask = r->tx_mask;
    r->cf.rx_chain = 0; r->cf.tx_chain = 0;
    if (sdr_config(r->sd, &r->cf) < 0) return -1;
    if (r->cp.tx_power_down) sdr_tx_power(r->sd, 0);
    r->keyed = 0;
    r->rx_on = r->rx_mask && sdr_rx_start(r->sd, r->B) == 0;
    r->tx_on = r->tx_mask && sdr_tx_start(r->sd, r->B, 0) == 0;
    if ((r->rx_mask && !r->rx_on) || (r->tx_mask && !r->tx_on)) return -1;
    return 0;
}

static void spectrum(radio *r, const short *s, long n, int nrx)
{
    double re[SPEC_N], im[SPEC_N];
    long k;
    if (n < SPEC_N) return;
    for (k = 0; k < SPEC_N; k++) {
        double w = 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * k / (SPEC_N - 1));
        re[k] = s[2 * k * nrx] / r->cp.rx_fs * w; im[k] = s[2 * k * nrx + 1] / r->cp.rx_fs * w;
    }
    fftc_pow2(re, im, SPEC_N, 0);
    for (k = 0; k < SPEC_N; k++) {                /* fftshift: bin 0 is -rate/2 */
        long j = (k + SPEC_N / 2) % SPEC_N;
        double p = (re[j] * re[j] + im[j] * im[j]) / (SPEC_N * SPEC_N / 4.0);
        r->spec[k] = (float)(10.0 * log10(p > 1e-20 ? p : 1e-20));
    }
    r->spec_ok = 1;
}

static void *radio_thread(void *arg)
{
    radio *r = (radio *)arg;
    long B = r->B, k, cap = 2 * B * 8;
    short *s = (short *)malloc(sizeof(short) * (size_t)cap);
    float *dv = (float *)malloc(sizeof(float) * 2 * (size_t)B);
    float *tb = (float *)malloc(sizeof(float) * 2 * (size_t)B * 8);
    char e[400];
    if (!s || !dv || !tb) { pthread_mutex_lock(&r->lk); fail_all(r, "sdr: out of memory"); pthread_mutex_unlock(&r->lk); goto done; }
    while (!r->stop) {
        int nrx, ntx, c, on_chain[8], any = 0;
        double now = now_s();
        pthread_mutex_lock(&r->lk);
        if (r->restart) {
            r->restart = 0;
            if (streams(r) < 0) { sprintf(e, "sdr: %.300s", sdr_error(r->sd)); fail_all(r, e); pthread_mutex_unlock(&r->lk); break; }
        }
        nrx = bits(r->rx_mask); ntx = bits(r->tx_mask);
        if (r->rx_on) {
            long n = sdr_rx_read(r->sd, s, B);
            if (n < 0) { sprintf(e, "sdr RX: %.300s", sdr_error(r->sd)); fail_all(r, e); pthread_mutex_unlock(&r->lk); break; }
            if (now - r->spec_t > 0.5) { spectrum(r, s, n, nrx); r->spec_t = now; }
            for (c = 0; c < SV_MAX_CH; c++) {
                sdrsvc_ch *h = &r->ch[c];
                long o, p;
                if (!h->used || !h->io.rx) continue;
                p = pos_in(r->rx_mask, h->rxch);
                for (k = 0; k < n; k++) {
                    dv[2 * k] = (float)(s[2 * (k * nrx + p)] / r->cp.rx_fs);
                    dv[2 * k + 1] = (float)(s[2 * (k * nrx + p) + 1] / r->cp.rx_fs);
                }
                o = chan_rx(h->chn, dv, n, h->fi, h->fq);
                if (o > 0) h->io.rx(h->io.u, h->fi, h->fq, o);
            }
        }
        if (r->tx_on) {
            memset(on_chain, 0, sizeof on_chain);
            for (k = 0; k < 2 * B * ntx; k++) tb[k] = 0.0f;
            for (c = 0; c < SV_MAX_CH; c++) {
                sdrsvc_ch *h = &r->ch[c];
                double hz;
                long got, j;
                int live = 0;
                if (!h->used || !h->io.tx) continue;
                got = h->io.tx(h->io.u, h->fi, h->fq, h->m);
                for (j = 0; j < got && !live; j++) if (h->fi[j] != 0.0f || h->fq[j] != 0.0f) live = 1;
                if (live) { h->last_tx = now; r->last_tx = now; }
                h->keyed = now - h->last_tx <= r->hold;
                if (h->io.hop && h->io.hop(h->io.u, &hz)) {
                    if (r->n_ch == 1 && fabs(hz - (r->lo_tx + r->off)) > 0.5) {     /* alone: both LOs follow */
                        if (sdr_tune(r->sd, 1, hz - r->off) < 0 || sdr_tune(r->sd, 0, hz - r->off) < 0) {
                            sprintf(e, "sdr retune to %.3f MHz: %.300s", hz / 1e6, sdr_error(r->sd)); if (h->io.err) h->io.err(h->io.u, e);
                        } else { r->lo_tx = r->lo_rx = hz - r->off; h->f = h->txf = hz; }
                    } else if (r->n_ch > 1 && fabs(hz - h->txf) > 0.5) {             /* shared: the channel moves */
                        double o2 = hz - r->lo_tx;
                        if (fabs(o2) + 0.43 * h->fs <= 0.45 * r->rate) { chan_set_offset(h->chn, o2); h->f = h->txf = hz; }
                        else if (h->io.warn) {
                            sprintf(e, "sdr: a hop to %.3f MHz leaves the shared radio's window, not taken", hz / 1e6); h->io.warn(h->io.u, e);
                        }
                    }
                }
                on_chain[h->txch]++;
                chan_tx(h->chn, h->fi, h->fq, h->m, tb + 2 * B * pos_in(r->tx_mask, h->txch));
            }
            for (c = 0; c < 8; c++) {                /* the summed-power headroom: 1 / n channels on a chain */
                long p0;
                if (!(r->tx_mask & (1 << c)) || on_chain[c] < 2) continue;
                p0 = 2 * B * pos_in(r->tx_mask, c);
                for (k = 0; k < 2 * B; k++) tb[p0 + k] /= (float)on_chain[c];
            }
            for (k = 0; k < B; k++) {
                for (c = 0; c < ntx; c++) {
                    double vi = tb[2 * B * c + 2 * k] * r->cp.tx_fs, vq = tb[2 * B * c + 2 * k + 1] * r->cp.tx_fs;
                    s[2 * (k * ntx + c)] = (short)(vi > 32767.0 ? 32767 : vi < -32768.0 ? -32768 : floor(vi + 0.5));
                    s[2 * (k * ntx + c) + 1] = (short)(vq > 32767.0 ? 32767 : vq < -32768.0 ? -32768 : floor(vq + 0.5));
                }
            }
            any = now - r->last_tx <= r->hold;
            if (any && !r->keyed) { sdr_tx_power(r->sd, 1); r->keyed = 1; }
            else if (!any && r->keyed) { sdr_tx_power(r->sd, 0); r->keyed = 0; }
            if (sdr_tx_write(r->sd, s, B) != B) { sprintf(e, "sdr TX: %.300s", sdr_error(r->sd)); fail_all(r, e); pthread_mutex_unlock(&r->lk); break; }
        }
        pthread_mutex_unlock(&r->lk);
        if (!r->rx_on && !r->tx_on) { struct timespec ts; ts.tv_sec = 0; ts.tv_nsec = 20000000L; nanosleep(&ts, 0); }
        else {                                   /* an attach, detach or spectrum read waits: let it have lk */
            int w = 0;
            while (r->waiters && w++ < 50) { struct timespec ts; ts.tv_sec = 0; ts.tv_nsec = 200000L; nanosleep(&ts, 0); }
        }
    }
done:
    if (r->keyed) sdr_tx_power(r->sd, 0);
    free(s); free(dv); free(tb);
    return 0;
}

static void radio_close(radio *r)
{
    if (r->have_th) { r->stop = 1; pthread_join(r->th, 0); r->have_th = 0; }
    if (r->sd) { sdr_tx_power(r->sd, 0); sdr_tx_stop(r->sd); sdr_rx_stop(r->sd); sdr_close(r->sd); }
    pthread_mutex_destroy(&r->lk);
    memset(r, 0, sizeof *r);
}

static void fmt(char *err, int errlen, const char *a, const char *b)
{
    if (err && errlen > 0) sprintf(err, "%.*s%.*s", errlen / 2 - 1, a, errlen / 2 - 1, b ? b : "");
}

/* ---- a channel served by sdrd, the radio server process: sdrd_proto.h.  The callbacks run on the connection's
   thread here, in place of the radio's ---- */

typedef struct rmt {
    int fd;
    pthread_t th;
    int have_th;
    volatile int stop;
    char where[200];                    /* HOST:PORT */
    char hint[200];
    long latency;
    pthread_mutex_t lk;                 /* the cached status and window */
    char status[3000];
    float spec[SDRD_SPEC_N];
    int spec_ok, nch;
    double lo, rate, bw, chz[8], hop_sent;
    float *fi, *fq, *ob;
    long cap;
    unsigned char *pl;
    long plcap;
} rmt;

static rmt *RM[SV_MAX_RMT];
static sdrsvc_ch *RMC[SV_MAX_RMT];

static int wr_all(int fd, const void *b, long n)
{
    const char *p = (const char *)b;
    while (n > 0) {
        long w = (long)send(fd, p, (size_t)n, 0);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return -1;
        p += w; n -= w;
    }
    return 0;
}
static int msg_put(int fd, int type, const void *a, long na, const void *b, long nb)
{
    unsigned char hd[SDRD_HDR];
    unsigned long n = (unsigned long)(na + nb);
    hd[0] = (unsigned char)type; hd[1] = (unsigned char)n; hd[2] = (unsigned char)(n >> 8);
    hd[3] = (unsigned char)(n >> 16); hd[4] = (unsigned char)(n >> 24);
    if (wr_all(fd, hd, SDRD_HDR) || (na && wr_all(fd, a, na)) || (nb && wr_all(fd, b, nb))) return -1;
    return 0;
}
/* n bytes, waiting out receive timeouts while the connection is wanted; -1 closed or stopped */
static int rd_all(rmt *r, void *b, long n, int give_up)
{
    char *p = (char *)b;
    int idle = 0;
    while (n > 0) {
        long g = (long)recv(r->fd, p, (size_t)n, 0);
        if (g < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if (r->stop || (give_up && ++idle >= give_up)) return -1;
            continue;
        }
        if (g <= 0) return -1;
        p += g; n -= g;
    }
    return 0;
}
static int msg_get(rmt *r, int *type, long *len, int give_up)
{
    unsigned char hd[SDRD_HDR];
    unsigned long n;
    if (rd_all(r, hd, SDRD_HDR, give_up)) return -1;
    n = (unsigned long)hd[1] | (unsigned long)hd[2] << 8 | (unsigned long)hd[3] << 16 | (unsigned long)hd[4] << 24;
    if (n > (unsigned long)SDRD_MAX_MSG) return -1;
    if ((long)n + 1 > r->plcap) {
        unsigned char *q = (unsigned char *)realloc(r->pl, (size_t)n + 1);
        if (!q) return -1;
        r->pl = q; r->plcap = (long)n + 1;
    }
    if (n && rd_all(r, r->pl, (long)n, 0)) return -1;
    r->pl[n] = 0;
    *type = hd[0]; *len = (long)n;
    return 0;
}
static int rmt_room(rmt *r, long n)
{
    if (n <= r->cap) return 0;
    free(r->fi); free(r->fq); free(r->ob);
    r->fi = (float *)malloc(sizeof(float) * (size_t)n); r->fq = (float *)malloc(sizeof(float) * (size_t)n);
    r->ob = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    r->cap = r->fi && r->fq && r->ob ? n : 0;
    return r->cap ? 0 : -1;
}

static void *rmt_thread(void *arg)
{
    sdrsvc_ch *h = (sdrsvc_ch *)arg;
    rmt *r = h->rm;
    while (!r->stop) {
        int t;
        long n, k;
        if (msg_get(r, &t, &n, 0) < 0) {
            if (!r->stop && h->io.err) h->io.err(h->io.u, "sdrd: the connection to the radio server closed");
            break;
        }
        if (t == 'R' && h->io.rx) {
            long m = n / 8;
            if (rmt_room(r, m)) continue;
            for (k = 0; k < m; k++) { memcpy(&r->fi[k], r->pl + 8 * k, 4); memcpy(&r->fq[k], r->pl + 8 * k + 4, 4); }
            h->io.rx(h->io.u, r->fi, r->fq, m);
        } else if (t == 'N' && n >= 4) {
            long m = (long)((unsigned long)r->pl[0] | (unsigned long)r->pl[1] << 8 | (unsigned long)r->pl[2] << 16
                            | (unsigned long)r->pl[3] << 24);
            double hz;
            if (m <= 0 || m > 4L * h->fs || rmt_room(r, m)) continue;
            for (k = 0; k < m; k++) r->fi[k] = r->fq[k] = 0.0f;
            if (h->io.tx) h->io.tx(h->io.u, r->fi, r->fq, m);
            if (h->io.hop && h->io.hop(h->io.u, &hz) && fabs(hz - r->hop_sent) > 0.5) {
                char b[40];
                sprintf(b, "%.3f", hz);
                if (msg_put(r->fd, 'H', b, (long)strlen(b), 0, 0) == 0) r->hop_sent = hz;
            }
            for (k = 0; k < m; k++) { r->ob[2 * k] = r->fi[k]; r->ob[2 * k + 1] = r->fq[k]; }
            if (msg_put(r->fd, 'T', r->ob, 8 * m, 0, 0) < 0) { if (!r->stop && h->io.err) h->io.err(h->io.u, "sdrd: TX to the radio server failed"); break; }
        } else if (t == 'E') { if (h->io.err) h->io.err(h->io.u, (const char *)r->pl); }
        else if (t == 'W') { if (h->io.warn) h->io.warn(h->io.u, (const char *)r->pl); }
        else if (t == 'S') {
            pthread_mutex_lock(&r->lk);
            sprintf(r->status, "%.2990s", (const char *)r->pl);
            pthread_mutex_unlock(&r->lk);
        } else if (t == 'P') {
            const char *nl = strchr((const char *)r->pl, '\n');
            double lo, rate, bw, f[8];
            int nc = 0, c, used = 0;
            if (!nl || n - (long)(nl + 1 - (const char *)r->pl) < 4L * SDRD_SPEC_N) continue;
            if (sscanf((const char *)r->pl, "%lf %lf %lf %d%n", &lo, &rate, &bw, &nc, &used) < 4 || nc < 0) continue;
            if (nc > 8) nc = 8;
            for (c = 0; c < nc; c++) {
                int u2 = 0;
                if (sscanf((const char *)r->pl + used, "%lf%n", &f[c], &u2) < 1) break;
                used += u2;
            }
            pthread_mutex_lock(&r->lk);
            memcpy(r->spec, nl + 1, sizeof(float) * SDRD_SPEC_N);
            r->lo = lo; r->rate = rate; r->bw = bw; r->nch = c;
            memcpy(r->chz, f, sizeof(double) * (size_t)c);
            r->spec_ok = 1;
            pthread_mutex_unlock(&r->lk);
        }
    }
    return 0;
}

static void rmt_free(rmt *r)
{
    if (!r) return;
    if (r->fd >= 0) close(r->fd);
    free(r->fi); free(r->fq); free(r->ob); free(r->pl);
    pthread_mutex_destroy(&r->lk);
    free(r);
}

/* sdrd:HOST[:PORT]/DEVICE,f=FREQ[,...]: the channel from a radio server on HOST, the rest of the address as sdr: */
static sdrsvc_ch *rmt_attach(const char *addr, int session_rate, const sdrsvc_io *io, char *err, int errlen)
{
    const char *p = addr + 5, *sl = strchr(p, '/'), *colon;
    char host[160], port[16], head[120], e[300];
    struct addrinfo hints, *res, *ai;
    struct timeval tv;
    sdrsvc_ch *h;
    rmt *r;
    int rc, t, k, slot = -1;
    long n;
    if (!sl || sl == p || (size_t)(sl - p) >= sizeof host || !sl[1]) {
        fmt(err, errlen, "sdrd: want sdr:sdrd:HOST[:PORT]/DEVICE,f=FREQ[,...]: ", addr); return 0;
    }
    memcpy(host, p, (size_t)(sl - p)); host[sl - p] = 0;
    colon = strrchr(host, ':');
    if (colon) { sprintf(port, "%.15s", colon + 1); host[colon - host] = 0; } else strcpy(port, SDRD_PORT);
    pthread_mutex_lock(&g_mu);
    for (k = 0; k < SV_MAX_RMT && slot < 0; k++) if (!RM[k]) slot = k;
    pthread_mutex_unlock(&g_mu);
    if (slot < 0) { fmt(err, errlen, "sdrd: every remote channel slot is in use", 0); return 0; }
    r = (rmt *)calloc(1, sizeof *r);
    h = (sdrsvc_ch *)calloc(1, sizeof *h);
    if (!r || !h) { free(r); free(h); fmt(err, errlen, "sdrd: out of memory", 0); return 0; }
    r->fd = -1; r->hop_sent = -1.0;
    pthread_mutex_init(&r->lk, 0);
    sprintf(r->where, "%.150s:%.15s", host, port);
    memset(&hints, 0, sizeof hints);
    hints.ai_socktype = SOCK_STREAM;
    rc = getaddrinfo(host, port, &hints, &res);
    if (rc) { sprintf(e, "sdrd: %.150s: %.100s", host, gai_strerror(rc)); fmt(err, errlen, e, 0); rmt_free(r); free(h); return 0; }
    for (ai = res; ai && r->fd < 0; ai = ai->ai_next) {
        int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol), one = 1;
        if (fd < 0) continue;
        tv.tv_sec = 5; tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof tv);
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof one);
        if (!connect(fd, ai->ai_addr, ai->ai_addrlen)) r->fd = fd; else close(fd);
    }
    freeaddrinfo(res);
    if (r->fd < 0) { sprintf(e, "sdrd: no radio server at %.180s", r->where); fmt(err, errlen, e, 0); rmt_free(r); free(h); return 0; }
    sprintf(head, "SDRD1 rate=%d rx=%d tx=%d\n", session_rate, io->rx != 0, io->tx != 0);
    if (msg_put(r->fd, 'A', head, (long)strlen(head), sl + 1, (long)strlen(sl + 1)) < 0
        || msg_get(r, &t, &n, 2) < 0) {                  /* two 5 s timeouts: the server opens the radio meanwhile */
        sprintf(e, "sdrd: %.180s did not answer the attach", r->where); fmt(err, errlen, e, 0); rmt_free(r); free(h); return 0;
    }
    if (t != 'O') { sprintf(e, "sdrd %.100s: %.180s", r->where, t == 'E' ? (const char *)r->pl : "no answer"); fmt(err, errlen, e, 0); rmt_free(r); free(h); return 0; }
    {
        const char *nl = strchr((const char *)r->pl, '\n');
        r->latency = atol((const char *)r->pl + (strncmp((const char *)r->pl, "latency=", 8) ? 0 : 8));
        sprintf(r->hint, "%.190s", nl ? nl + 1 : "");
    }
    tv.tv_sec = 0; tv.tv_usec = 200000;              /* the thread looks at stop every 0.2 s */
    setsockopt(r->fd, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof tv);
    h->used = 1; h->dev = -1; h->rm = r; h->io = *io; h->fs = session_rate;
    pthread_mutex_lock(&g_mu);
    RM[slot] = r; RMC[slot] = h;
    pthread_mutex_unlock(&g_mu);
    if (pthread_create(&r->th, 0, rmt_thread, h) != 0) {
        pthread_mutex_lock(&g_mu); RM[slot] = 0; RMC[slot] = 0; pthread_mutex_unlock(&g_mu);
        fmt(err, errlen, "sdrd: cannot start the connection thread", 0); rmt_free(r); free(h); return 0;
    }
    r->have_th = 1;
    return h;
}

static void rmt_detach(sdrsvc_ch *h)
{
    rmt *r = h->rm;
    int k;
    pthread_mutex_lock(&g_mu);
    for (k = 0; k < SV_MAX_RMT; k++) if (RM[k] == r) { RM[k] = 0; RMC[k] = 0; }
    pthread_mutex_unlock(&g_mu);
    r->stop = 1;
    if (r->fd >= 0) shutdown(r->fd, SHUT_RDWR);
    if (r->have_th) pthread_join(r->th, 0);
    rmt_free(r);
    free(h);
}

int sdrsvc_radio_of(const sdrsvc_ch *h) { return h && h->used && !h->rm ? h->dev : -1; }

sdrsvc_ch *sdrsvc_attach(const char *addr, int session_rate, const sdrsvc_io *io, char *err, int errlen)
{
    const char *opts = addr ? strchr(addr, ',') : 0;
    char key[256], ce[200], e[300];
    double f = 0.0, txf, off, rate = 0.0, atten = 40.0, gain = 40.0, bw = 0.0, rxch = 0.0, txch = 0.0, hold = 1.0, pout0 = 7.0;
    int agc = 0, k, slot = -1, fresh = 0;
    size_t n = opts ? (size_t)(opts - addr) : 0;
    radio *r = 0;
    sdrsvc_ch *h;
    if (addr && !strncmp(addr, "sdrd:", 5)) return rmt_attach(addr, session_rate, io, err, errlen);
    if (!opts || n >= sizeof key) { fmt(err, errlen, "sdr: want sdr:DEVICE,f=FREQ[,...]: ", addr); return 0; }
    memcpy(key, addr, n); key[n] = 0; opts++;
    if (opt(opts, "f", &f, 0) != 1 || f <= 0.0) { fmt(err, errlen, "sdr: f= is required, the channel centre: ", addr); return 0; }
    txf = f; off = (double)session_rate;
    if (opt(opts, "txf", &txf, 0) < 0 || opt(opts, "off", &off, 0) < 0 || opt(opts, "rate", &rate, 0) < 0
        || opt(opts, "atten", &atten, 0) < 0 || opt(opts, "gain", &gain, &agc) < 0 || opt(opts, "bw", &bw, 0) < 0
        || opt(opts, "rxch", &rxch, 0) < 0 || opt(opts, "txch", &txch, 0) < 0 || opt(opts, "hold", &hold, 0) < 0
        || opt(opts, "pout0", &pout0, 0) < 0) { fmt(err, errlen, "sdr: a number did not parse: ", opts); return 0; }
    if (atten < 0.0 || atten > 89.75) { fmt(err, errlen, "sdr: atten= is 0..89.75 dB: ", opts); return 0; }
    if (rxch < 0 || rxch > 7 || txch < 0 || txch > 7) { fmt(err, errlen, "sdr: rxch= / txch= is a chain 0..7: ", opts); return 0; }
    if (session_rate <= 0 || session_rate % BLK_DIV) { fmt(err, errlen, "sdr: the session rate must be a multiple of 50", 0); return 0; }
    pthread_mutex_lock(&g_mu);
    for (k = 0; k < SV_MAX_DEV && !r; k++) if (R[k].used && !strcmp(R[k].key, key)) r = &R[k];
    if (!r) {                                    /* the first channel opens the radio and sets it up */
        for (k = 0; k < SV_MAX_DEV && !r; k++) if (!R[k].used) r = &R[k];
        if (!r) { pthread_mutex_unlock(&g_mu); fmt(err, errlen, "sdr: every radio slot is in use", 0); return 0; }
        memset(r, 0, sizeof *r);
        r->sd = sdr_open(key, e, (int)sizeof e);
        if (!r->sd) { pthread_mutex_unlock(&g_mu); fmt(err, errlen, "sdr: ", e); return 0; }
        if (sdr_caps_get(r->sd, &r->cp) < 0) { fmt(err, errlen, "sdr: ", sdr_error(r->sd)); sdr_close(r->sd); r->sd = 0; pthread_mutex_unlock(&g_mu); return 0; }
        if (rate <= 0.0) {
            double floor_rate = r->cp.rate_min_fir > 0.0 && r->cp.rate_min_fir < r->cp.rate_min ? r->cp.rate_min_fir : r->cp.rate_min;
            rate = chan_device_rate(session_rate, floor_rate > 0.0 ? floor_rate : 2.1e6);
        }
        if (rate < (r->cp.rate_min_fir > 0.0 ? r->cp.rate_min_fir : r->cp.rate_min) || rate > r->cp.rate_max
            || f - off < r->cp.f_min || f - off > r->cp.f_max || txf - off < r->cp.f_min || txf - off > r->cp.f_max) {
            sprintf(e, "sdr: rate %.0f or LO outside the radio's %.0f..%.0f S/s, %.0f..%.0f Hz", rate, r->cp.rate_min, r->cp.rate_max,
                    r->cp.f_min, r->cp.f_max);
            sdr_close(r->sd); r->sd = 0; pthread_mutex_unlock(&g_mu); fmt(err, errlen, e, 0); return 0;
        }
        strcpy(r->key, key);
        r->rate = rate; r->off = off; r->atten = atten; r->hold = hold; r->pout0 = pout0;
        r->lo_rx = f - off; r->lo_tx = txf - off;
        r->cf.rate = rate; r->cf.bw = bw > 0.0 ? bw : rate; r->cf.rx_f = r->lo_rx; r->cf.tx_f = r->lo_tx;
        r->cf.tx_atten_db = atten; r->cf.rx_gain_db = agc ? -200.0 : gain;
        r->B = (long)(rate / BLK_DIV);
        pthread_mutex_init(&r->lk, 0);
        r->used = 1; fresh = 1;
    }
    pthread_mutex_unlock(&g_mu);
    lk_take(r);
    for (k = 0; k < SV_MAX_CH && slot < 0; k++) if (!r->ch[k].used) slot = k;
    if (slot < 0) { pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: every channel of this radio is in use", 0); return 0; }
    if (!fresh && fabs((f - r->lo_rx) - (txf - r->lo_tx)) > 0.5) {
        pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: on a shared radio txf - f must match the first channel's", 0); return 0;
    }
    if ((int)rxch >= r->cp.n_rx || (int)txch >= r->cp.n_tx) {
        pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: the radio has no such chain", 0); return 0;
    }
    h = &r->ch[slot];
    memset(h, 0, sizeof *h);
    h->chn = chan_new(r->rate, session_rate, f - r->lo_rx, 0.0, ce, (int)sizeof ce);
    if (!h->chn) { pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: ", ce); if (fresh) { pthread_mutex_lock(&g_mu); radio_close(r); pthread_mutex_unlock(&g_mu); } return 0; }
    if (r->B % chan_factor(h->chn)) {
        chan_free(h->chn); pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: the device block holds no whole number of session samples", 0); return 0;
    }
    h->m = r->B / chan_factor(h->chn);
    h->fi = (float *)malloc(sizeof(float) * (size_t)(h->m + r->B / chan_factor(h->chn) + 2));
    h->fq = (float *)malloc(sizeof(float) * (size_t)(h->m + r->B / chan_factor(h->chn) + 2));
    if (!h->fi || !h->fq) { free(h->fi); free(h->fq); chan_free(h->chn); pthread_mutex_unlock(&r->lk); fmt(err, errlen, "sdr: out of memory", 0); return 0; }
    h->io = *io; h->fs = session_rate; h->f = f; h->txf = txf; h->rxch = (int)rxch; h->txch = (int)txch; h->last_tx = -1e9;
    h->dev = (int)(r - R);
    for (k = 0; k < SV_MAX_CH; k++) {            /* a mirror image about the LO lands on a neighbour */
        sdrsvc_ch *o = &r->ch[k];
        if (!o->used) continue;
        if (fabs((f - r->lo_rx) + (o->f - r->lo_rx)) < 2.0 * 0.43 * session_rate && fabs(f - o->f) > 1.0 && io->warn) {
            sprintf(e, "sdr: %.3f MHz mirrors %.3f MHz about the LO: the I/Q image lands on it", f / 1e6, o->f / 1e6);
            io->warn(io->u, e);
        }
    }
    h->used = 1; r->n_ch++;
#if defined(__i386__)
    if (io->warn && r->rate >= 1e6) {            /* PARITY_AUDIT.md 10.5: the i586 build warns, it does not refuse */
        sprintf(e, "sdr: the channelizer at %.2f MS/s is past a P54C; a current x86_64 or arm64 keeps up, PERF_P54C.md",
                r->rate / 1e6);
        io->warn(io->u, e);
    }
#endif
    if ((io->rx && !(r->rx_mask & (1 << h->rxch))) || (io->tx && !(r->tx_mask & (1 << h->txch)))) {
        if (io->rx) r->rx_mask |= 1 << h->rxch;
        if (io->tx) r->tx_mask |= 1 << h->txch;
        r->restart = 1;
    }
    pthread_mutex_unlock(&r->lk);
    if (fresh) {
        r->stop = 0;
        if (pthread_create(&r->th, 0, radio_thread, r) != 0) {
            fmt(err, errlen, "sdr: cannot start the radio thread", 0);
            sdrsvc_detach(h);
            return 0;
        }
        r->have_th = 1;
    }
    return h;
}

void sdrsvc_detach(sdrsvc_ch *h)
{
    radio *r;
    int k, last;
    if (!h || !h->used) return;
    if (h->rm) { rmt_detach(h); return; }
    r = &R[h->dev];
    lk_take(r);
    h->used = 0; r->n_ch--;
    chan_free(h->chn); free(h->fi); free(h->fq);
    h->chn = 0; h->fi = h->fq = 0;
    last = r->n_ch <= 0;
    if (!last) {                                 /* the chains still in use */
        int rm = 0, tm = 0;
        for (k = 0; k < SV_MAX_CH; k++) if (r->ch[k].used) {
            if (r->ch[k].io.rx) rm |= 1 << r->ch[k].rxch;
            if (r->ch[k].io.tx) tm |= 1 << r->ch[k].txch;
        }
        if (rm != r->rx_mask || tm != r->tx_mask) { r->rx_mask = rm; r->tx_mask = tm; r->restart = 1; }
    }
    pthread_mutex_unlock(&r->lk);
    if (last) { pthread_mutex_lock(&g_mu); radio_close(r); pthread_mutex_unlock(&g_mu); }
}

int sdrsvc_hint(const sdrsvc_ch *h, char *out, int cap)
{
    const radio *r;
    if (!out || cap < 2) return 0;
    out[0] = 0;
    if (!h || !h->used || !h->io.tx || cap < 80) return 0;
    if (h->rm) { sprintf(out, "%.*s", cap - 1, h->rm->hint); return out[0] != 0; }
    r = &R[h->dev];
    sprintf(out, "f=%.0f,mod=iq,pout=%.1f", h->txf, r->pout0 - r->atten - (r->n_ch > 1 ? 20.0 * log10((double)r->n_ch) : 0.0));
    return 1;
}

long sdrsvc_tx_latency(const sdrsvc_ch *h)
{
    if (!h || !h->used) return 0;
    if (h->rm) return h->rm->latency;
    return 4 * h->m + (long)chan_delay(h->chn);
}

int sdrsvc_status(char *out, int cap)
{
    int k, c, l = 0;
    if (!out || cap < 2) return 0;
    out[0] = 0;
    for (k = 0; k < SV_MAX_DEV; k++) {
        radio *r = &R[k];
        if (!r->used || l > cap - 400) continue;
        l += sprintf(out + l, "radio %d %.120s LO rx %.3f tx %.3f MHz, %.0f S/s, rx chains %x tx %x, %s\n", k, r->key, r->lo_rx / 1e6,
                     r->lo_tx / 1e6, r->rate, r->rx_mask, r->tx_mask, r->keyed ? "keyed" : "unkeyed");
        for (c = 0; c < SV_MAX_CH && l < cap - 200; c++) {
            sdrsvc_ch *h = &r->ch[c];
            if (!h->used) continue;
            l += sprintf(out + l, "  channel %.3f MHz offset %+.0f Hz, %s%s, rx chain %d tx chain %d%s\n", h->f / 1e6, chan_offset(h->chn),
                         h->io.rx ? "rx" : "", h->io.tx ? " tx" : "", h->rxch, h->txch, h->keyed ? ", sending" : "");
        }
    }
    pthread_mutex_lock(&g_mu);
    for (k = 0; k < SV_MAX_RMT; k++) {           /* channels from sdrd: its own status, as it last sent it */
        rmt *q = RM[k];
        if (!q || l > cap - 400) continue;
        pthread_mutex_lock(&q->lk);
        l += sprintf(out + l, "radio %d via sdrd %.180s:\n%.*s", SV_MAX_DEV + k, q->where, cap - l - 300 > 0 ? cap - l - 300 : 0,
                     q->status[0] ? q->status : "  no status yet\n");
        pthread_mutex_unlock(&q->lk);
    }
    pthread_mutex_unlock(&g_mu);
    return l;
}

int sdrsvc_spectrum(int k, float *db, int n, double *lo, double *rate, double *ch_hz, int max_ch, int *n_ch, double *ch_bw)
{
    radio *r;
    int i, c, m = 0;
    if (k >= SV_MAX_DEV && k < SDRSVC_MAX_RADIOS) {   /* a channel's radio window as sdrd sent it */
        rmt *q;
        int got = 0;
        pthread_mutex_lock(&g_mu);
        q = RM[k - SV_MAX_DEV];
        if (q) {
            pthread_mutex_lock(&q->lk);
            if (q->spec_ok) {
                for (i = 0; i < n; i++) db[i] = q->spec[(long)i * SDRD_SPEC_N / n];
                *lo = q->lo; *rate = q->rate; *ch_bw = q->bw;
                for (c = 0; c < q->nch && m < max_ch; c++) ch_hz[m++] = q->chz[c];
                *n_ch = m; got = 1;
            }
            pthread_mutex_unlock(&q->lk);
        }
        pthread_mutex_unlock(&g_mu);
        return got;
    }
    if (k < 0 || k >= SV_MAX_DEV || !R[k].used || !R[k].spec_ok) return 0;
    r = &R[k];
    lk_take(r);
    for (i = 0; i < n; i++) db[i] = r->spec[(long)i * SPEC_N / n];
    *lo = r->lo_rx; *rate = r->rate;
    for (c = 0; c < SV_MAX_CH; c++) if (r->ch[c].used && m < max_ch) { ch_hz[m++] = r->ch[c].f; *ch_bw = 0.86 * r->ch[c].fs; }
    *n_ch = m;
    pthread_mutex_unlock(&r->lk);
    return 1;
}
