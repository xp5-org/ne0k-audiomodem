/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* cssbcast.c -- the CSS broadcast port (cssbcast.h): engine/css_bcast.py's CssBcastPort without threads.  cbc_poll
 * runs the tty, the control socket and the send schedule; the main loop calls it on every pass. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <sys/un.h>
#include "cssbcast.h"

int posix_openpt(int flags); int grantpt(int fd); int unlockpt(int fd); char *ptsname(int fd);   /* XSI */

#define CBC_MAXQ (1L << 16)          /* sender: bytes waiting for the air; beyond this the tty back-pressures */
#define CBC_NCLI 4
#define CBC_OUT 65536

enum { ST_GAP, ST_SCHED, ST_AIR };

struct cbc {
    cbc_cfg c;
    int    mfd, lfd, cfd[CBC_NCLI], cn[CBC_NCLI];
    char   cin[CBC_NCLI][256];
    char   ctl[300], slave[128];
    unsigned char *txq; long txn;
    unsigned char *out; long outn;
    long   pkts, data_pkts, time_pkts, tx_count, rx_count, lost, damaged;
    int    last_seq, seq, pll_ever, k;
    int    have_off; double offset, offset_mono, off_min, off_max;
    int    st; double t_next;        /* ST_GAP: monotonic time the next packet may start */
    float *pend; long pendn;         /* ST_SCHED: the TIME packet, keyed at wall time pend_start */
    double pend_start, pend_chirp; long pend_utc; int pend_seq;
};

static double wall_s(void) { struct timespec t; clock_gettime(CLOCK_REALTIME, &t); return (double)t.tv_sec + t.tv_nsec * 1e-9; }
static double mono_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec + t.tv_nsec * 1e-9; }

static void blog(cbc *b, const char *s)
{
    char m[600];
    if (!b->c.log) return;
    sprintf(m, "bcast: %.580s", s);
    b->c.log(b->c.user, m);
}

static void notify(cbc *b, const char *line)
{
    int i;
    char m[300];
    sprintf(m, "%.290s\n", line);
    for (i = 0; i < CBC_NCLI; i++)
        if (b->cfd[i] >= 0 && send(b->cfd[i], m, strlen(m), 0) < 0) { close(b->cfd[i]); b->cfd[i] = -1; }
}

static void say(cbc *b, int i, const char *line)
{
    char m[400];
    sprintf(m, "%.390s\n", line);
    if (send(b->cfd[i], m, strlen(m), 0) < 0) { close(b->cfd[i]); b->cfd[i] = -1; }
}

static int bad(char *why, int whylen, const char *s) { sprintf(why, "%.*s", whylen - 1, s); return -1; }

cbc *cbc_open(const cbc_cfg *c, char *why, int whylen)
{
    cbc *b;
    char *sl, s[700];
    struct termios t;
    struct sockaddr_un a;
    int i, sfd;
    b = (cbc *)calloc(1, sizeof *b);
    if (!b) { bad(why, whylen, "out of memory"); return 0; }
    b->c = *c;
    if (b->c.text_bytes < 1) b->c.text_bytes = 1;
    if (b->c.time_every < 1) b->c.time_every = 1;
    if (b->c.chunk < 1) b->c.chunk = 1;
    b->mfd = b->lfd = -1;
    for (i = 0; i < CBC_NCLI; i++) b->cfd[i] = -1;
    b->last_seq = -1;
    b->txq = (unsigned char *)malloc(CBC_MAXQ);
    b->out = (unsigned char *)malloc(CBC_OUT);
    sprintf(b->ctl, "%.250s.ctl", b->c.link_path);
    if (!b->txq || !b->out) { bad(why, whylen, "out of memory"); goto fail; }
    if (strlen(b->ctl) >= sizeof a.sun_path) { bad(why, whylen, "cssbcast.link_path is too long for a unix socket"); goto fail; }
    b->mfd = posix_openpt(O_RDWR | O_NOCTTY);
    if (b->mfd < 0 || grantpt(b->mfd) != 0 || unlockpt(b->mfd) != 0 || !(sl = ptsname(b->mfd))) {
        bad(why, whylen, "no pty (posix_openpt)"); goto fail;
    }
    strncpy(b->slave, sl, sizeof b->slave - 1);
    sfd = open(b->slave, O_RDWR | O_NOCTTY);            /* tty.setraw: no echo, no line discipline, 8 bits */
    if (sfd >= 0) {
        if (tcgetattr(sfd, &t) == 0) {
            t.c_iflag = 0; t.c_oflag = 0; t.c_lflag = 0; t.c_cflag &= ~(unsigned)(CSIZE | PARENB); t.c_cflag |= CS8 | CLOCAL | CREAD;
            t.c_cc[VMIN] = 1; t.c_cc[VTIME] = 0;
            tcsetattr(sfd, TCSANOW, &t);
        }
        close(sfd);
    }
    fcntl(b->mfd, F_SETFL, fcntl(b->mfd, F_GETFL) | O_NONBLOCK);
    unlink(b->c.link_path); unlink(b->ctl);
    if (symlink(b->slave, b->c.link_path) != 0) { sprintf(s, "cannot make the link %.300s", b->c.link_path); bad(why, whylen, s); goto fail; }
    memset(&a, 0, sizeof a); a.sun_family = AF_UNIX; strcpy(a.sun_path, b->ctl);
    b->lfd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (b->lfd < 0 || bind(b->lfd, (struct sockaddr *)&a, sizeof a) != 0 || listen(b->lfd, 8) != 0) {
        unlink(b->c.link_path);
        sprintf(s, "cannot listen on %.300s", b->ctl); bad(why, whylen, s); goto fail;
    }
    b->st = ST_GAP; b->t_next = mono_s();
    sprintf(s, "bcast port ready: %s link=%.200s tty=%.100s chunk=%dB text=%dB/pkt time_every=%d",
            b->c.send ? "tty -> CSS broadcast" : "CSS broadcast -> tty", b->c.link_path, b->slave, b->c.chunk, b->c.text_bytes,
            b->c.time_every);
    if (b->c.send) sprintf(s + strlen(s), " (from node %d)", b->c.node_id);
    else sprintf(s + strlen(s), " (of node %d)", b->c.sender_id);
    blog(b, s);
    return b;
fail:
    if (b->lfd >= 0) close(b->lfd);
    if (b->mfd >= 0) close(b->mfd);
    free(b->txq); free(b->out); free(b);
    return 0;
}

void cbc_close(cbc *b)
{
    int i;
    char s[300];
    if (!b) return;
    for (i = 0; i < CBC_NCLI; i++) if (b->cfd[i] >= 0) close(b->cfd[i]);
    if (b->lfd >= 0) close(b->lfd);
    if (b->mfd >= 0) close(b->mfd);
    unlink(b->ctl); unlink(b->c.link_path);
    if (b->c.send)
        sprintf(s, "bcast port closed: sent pkts=%ld data=%ld time=%ld text=%ldB queued=%ldB", b->pkts, b->data_pkts, b->time_pkts,
                b->tx_count, b->txn);
    else
        sprintf(s, "bcast port closed: rx pkts=%ld data=%ld time=%ld text=%ldB lost=%ld", b->pkts, b->data_pkts, b->time_pkts,
                b->rx_count, b->lost);
    blog(b, s);
    free(b->pend); free(b->txq); free(b->out); free(b);
}

/* ---- state */
void cbc_time_line(const cbc *b, char *out, int cap)
{
    char s[200];
    if (b->c.send) sprintf(s, "TIME %.3f LOCK 0.0 N %ld OFFSET +0.000", wall_s(), b->time_pkts);
    else if (!b->have_off) strcpy(s, "TIME NOLOCK");
    else sprintf(s, "TIME %.3f LOCK %.1f N %ld OFFSET %+.3f", wall_s() + b->offset, mono_s() - b->offset_mono, b->time_pkts, b->offset);
    sprintf(out, "%.*s", cap - 1, s);
}

void cbc_status(const cbc *b, char *out, int cap)
{
    char s[300];
    sprintf(s, "BCAST role=%s pkts=%ld data=%ld text=%ldB lost=%ld damaged=%ld time=%ld", b->c.send ? "send" : "receive", b->pkts,
            b->data_pkts, b->c.send ? b->tx_count : b->rx_count, b->lost, b->damaged, b->time_pkts);
    sprintf(out, "%.*s", cap - 1, s);
}

int  cbc_fd(const cbc *b) { return b->mfd; }
int  cbc_ctl_fd(const cbc *b) { return b->lfd; }
long cbc_tx_count(const cbc *b) { return b->tx_count; }
long cbc_rx_count(const cbc *b) { return b->rx_count; }
const char *cbc_slave(const cbc *b) { return b->slave; }

/* ---- the control socket */
static void control(cbc *b, int i, char *l)
{
    char *p, s[300];
    for (p = l; *p; p++) if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
    while (*l == ' ' || *l == '\t') l++;
    for (p = l + strlen(l); p > l && (p[-1] == ' ' || p[-1] == '\t' || p[-1] == '\r'); p--) p[-1] = 0;
    if (!strcmp(l, "TIME")) { cbc_time_line(b, s, sizeof s); say(b, i, s); }
    else if (!strcmp(l, "STATUS")) {
        int pll = b->c.pll ? b->c.pll(b->c.user) : 0;
        say(b, i, "CTS 1");
        if (b->cfd[i] < 0) return;
        say(b, i, pll ? "PLL 1" : "PLL 0");
        if (b->cfd[i] < 0) return;
        cbc_status(b, s, sizeof s); say(b, i, s);
    } else if (*l) { sprintf(s, "ERR unknown %.200s", l); say(b, i, s); }
}

static void ctl_poll(cbc *b)
{
    int i, k, r;
    for (;;) {
        fd_set rs; struct timeval tv;
        int fd;
        FD_ZERO(&rs); FD_SET(b->lfd, &rs); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(b->lfd + 1, &rs, 0, 0, &tv) <= 0) break;
        fd = accept(b->lfd, 0, 0);
        if (fd < 0) break;
        for (i = 0; i < CBC_NCLI && b->cfd[i] >= 0; i++) ;
        if (i == CBC_NCLI) { close(fd); continue; }
        b->cfd[i] = fd; b->cn[i] = 0;
    }
    for (i = 0; i < CBC_NCLI; i++) {
        fd_set rs; struct timeval tv;
        char *nl;
        if (b->cfd[i] < 0) continue;
        FD_ZERO(&rs); FD_SET(b->cfd[i], &rs); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(b->cfd[i] + 1, &rs, 0, 0, &tv) <= 0) continue;
        r = (int)recv(b->cfd[i], b->cin[i] + b->cn[i], sizeof b->cin[i] - 1 - (size_t)b->cn[i], 0);
        if (r <= 0) { close(b->cfd[i]); b->cfd[i] = -1; continue; }
        b->cn[i] += r; b->cin[i][b->cn[i]] = 0;
        while ((nl = strchr(b->cin[i], '\n')) != 0) {
            *nl = 0;
            k = (int)(nl - b->cin[i]);
            control(b, i, b->cin[i]);
            if (b->cfd[i] < 0) break;
            memmove(b->cin[i], nl + 1, (size_t)(b->cn[i] - k)); b->cn[i] -= k + 1;
        }
        if (b->cfd[i] >= 0 && b->cn[i] >= (int)sizeof b->cin[i] - 1) b->cn[i] = 0;
    }
}

/* ---- send */
static int next_seq(cbc *b) { int s = b->seq; b->seq = (b->seq + 1) % 16; return s; }

static void put_u32(unsigned char *p, unsigned long v)
{
    p[0] = (unsigned char)((v >> 24) & 255); p[1] = (unsigned char)((v >> 16) & 255);
    p[2] = (unsigned char)((v >> 8) & 255); p[3] = (unsigned char)(v & 255);
}

/* _send_time: a TIME packet whose last chirp ends on a whole UTC second (minus tx_latency_s): the stamp is the last
   audible sample, where a listener's decoder finishes the frame, not the end of the buffer */
static int time_prepare(cbc *b)
{
    unsigned char pl[4];
    float *pcm = 0;
    double chirp_end = 0.0, end;
    long n;
    int seq = next_seq(b);
    put_u32(pl, 0);
    n = b->c.build(b->c.user, CBC_TYPE_TIME, seq, pl, 4, &pcm, &chirp_end);
    free(pcm); pcm = 0;
    if (n <= 0) return -1;
    end = ceil(wall_s() + chirp_end + 0.5);                 /* 0.5 s for the encode below */
    put_u32(pl, (unsigned long)end);
    n = b->c.build(b->c.user, CBC_TYPE_TIME, seq, pl, 4, &pcm, &chirp_end);
    if (n <= 0) { free(pcm); return -1; }
    b->pend = pcm; b->pendn = n; b->pend_seq = seq; b->pend_utc = (long)end; b->pend_chirp = chirp_end;
    b->pend_start = end - chirp_end - b->c.tx_latency_s;
    return 0;
}

static void tx_poll(cbc *b)
{
    char s[400];
    if (b->st == ST_AIR) {
        if (!b->c.tx_idle(b->c.user)) return;
        b->st = ST_GAP; b->t_next = mono_s() + b->c.gap_s;
    }
    if (b->st == ST_GAP) {
        if (mono_s() < b->t_next || !b->c.tx_idle(b->c.user)) return;
        if (b->k % b->c.time_every == 0 || !b->txn || b->c.time_every == 1) {
            if (time_prepare(b) != 0) { blog(b, "TIME packet: encode failed"); b->t_next = mono_s() + 1.0; return; }
            b->st = ST_SCHED;
        } else {
            unsigned char pl[80];
            float *pcm = 0;
            double ce;
            int n = b->txn < b->c.text_bytes ? (int)b->txn : b->c.text_bytes, seq;
            long ns;
            if (n > 64) n = 64;
            pl[0] = (unsigned char)n; memcpy(pl + 1, b->txq, (size_t)n);
            seq = next_seq(b);
            ns = b->c.build(b->c.user, CBC_TYPE_DATA, seq, pl, n + 1, &pcm, &ce);
            if (ns <= 0 || b->c.play(b->c.user, pcm, ns, 1) != 0) {
                blog(b, "DATA packet: not queued, trying again"); b->seq = seq; b->t_next = mono_s() + 1.0; return;
            }
            memmove(b->txq, b->txq + n, (size_t)(b->txn - n)); b->txn -= n;
            b->data_pkts++; b->tx_count += n;
            {
                char txt[80]; int i;
                for (i = 0; i < n; i++) txt[i] = pl[1 + i] >= 32 && pl[1 + i] < 127 ? (char)pl[1 + i] : '.';
                txt[n] = 0;
                sprintf(s, "bcast tx DATA seq=%d %dB '%s' (text sent=%ldB queued=%ldB)", seq, n, txt, b->tx_count, b->txn);
            }
            blog(b, s);
            b->k++; b->pkts++;
            b->st = ST_AIR;
            return;
        }
    }
    if (b->st == ST_SCHED) {
        double late;
        if (wall_s() < b->pend_start) return;
        late = wall_s() - b->pend_start;
        if (b->c.play(b->c.user, b->pend, b->pendn, 0) != 0) {
            b->pend = 0; blog(b, "TIME packet: not queued, trying again"); b->st = ST_GAP; b->t_next = mono_s() + 1.0; return;
        }
        b->pend = 0;
        b->time_pkts++;
        sprintf(s, "bcast tx TIME seq=%d utc=%ld last chirp at %.2fs keyed %+.0f ms vs schedule", b->pend_seq, b->pend_utc, b->pend_chirp,
                late * 1e3);
        blog(b, s);
        b->k++; b->pkts++;
        b->st = ST_AIR;
    }
}

static void tty_poll(cbc *b)
{
    long r;
    if (b->c.send && b->txn < CBC_MAXQ) {
        r = (long)read(b->mfd, b->txq + b->txn, (size_t)(CBC_MAXQ - b->txn));
        if (r > 0) b->txn += r;
    }
    if (b->outn > 0) {
        r = (long)write(b->mfd, b->out, (size_t)b->outn);
        if (r > 0) { memmove(b->out, b->out + r, (size_t)(b->outn - r)); b->outn -= r; }
    }
}

void cbc_poll(cbc *b)
{
    if (!b) return;
    ctl_poll(b);
    tty_poll(b);
    if (b->c.send) tx_poll(b);
    else if (!b->pll_ever && b->c.pll && b->c.pll(b->c.user)) {
        b->pll_ever = 1;
        blog(b, "bcast pll lock");
        notify(b, "PLL 1");
    }
}

int cbc_timeout_ms(const cbc *b)
{
    if (b && b->st == ST_SCHED) {
        double d = b->pend_start - wall_s();
        return d <= 0.0 ? 1 : d < 0.05 ? (int)(d * 1000.0) + 1 : 50;
    }
    return 50;
}

/* ---- receive (handle) */
static int whole(cbc *b, const char *what, int seq, int frames, int payload_len)
{
    int need = (2 + payload_len + b->c.chunk - 1) / b->c.chunk;
    char s[200];
    if (frames == need) return 1;
    b->damaged++;
    sprintf(s, "bcast damaged %s seq=%d: %d/%d frames (tail lost), dropped (total damaged=%ld)", what, seq, frames, need, b->damaged);
    blog(b, s);
    return 0;
}

void cbc_rx(cbc *b, int src, int dst, int type, int seq, const unsigned char *pl, int n, int frames, int ok,
            double snr_db, double t_last)
{
    char s[400];
    if (!b || b->c.send) return;
    if (!ok || dst != CBC_BROADCAST || src != b->c.sender_id) return;
    if (!b->pll_ever) { b->pll_ever = 1; blog(b, "bcast pll lock"); notify(b, "PLL 1"); }
    if (b->last_seq >= 0) {
        int gap = ((seq - b->last_seq - 1) % 16 + 16) % 16;
        if (gap) {
            b->lost += gap;
            sprintf(s, "bcast gap: %d packet(s) lost before seq=%d (total lost=%ld)", gap, seq, b->lost); blog(b, s);
        }
    } else { sprintf(s, "bcast join at seq=%d", seq); blog(b, s); }
    b->last_seq = seq;
    b->pkts++;
    if (type == CBC_TYPE_TIME) {
        unsigned char p4[4] = { 0, 0, 0, 0 };
        double utc, off, now_w = wall_s();
        if (!whole(b, "TIME", seq, frames, 4)) return;
        /* the receiver strips trailing NULs off a packet (chunk padding): a second ending in 0x00 arrives short */
        memcpy(p4, pl, (size_t)(n < 4 ? (n > 0 ? n : 0) : 4));
        utc = (double)(((unsigned long)p4[0] << 24) | ((unsigned long)p4[1] << 16) | ((unsigned long)p4[2] << 8) | p4[3]);
        off = utc - t_last;
        if (!b->have_off || off < b->off_min) b->off_min = off;
        if (!b->have_off || off > b->off_max) b->off_max = off;
        b->offset = off; b->offset_mono = mono_s() - (now_w - t_last); b->have_off = 1;
        b->time_pkts++;
        sprintf(s, "bcast time lock utc=%.0f offset=%+.3fs n=%ld spread=%.3fs snr=%.1fdB", utc, off, b->time_pkts, b->off_max - b->off_min,
                snr_db);
        blog(b, s);
        sprintf(s, "TIMELOCK %.0f OFFSET %+.3f", utc, off); notify(b, s);
    } else if (type == CBC_TYPE_DATA) {
        int nb = n > 0 ? pl[0] : -1, have, i;
        char txt[80];
        if (nb < 1 || !whole(b, "DATA", seq, frames, 1 + nb)) return;
        have = n - 1 < nb ? n - 1 : nb;                     /* trailing NULs stripped by the receiver: put them back */
        if (b->outn + nb > CBC_OUT) { blog(b, "bcast rx: the tty is not being read, text dropped"); return; }
        memcpy(b->out + b->outn, pl + 1, (size_t)have);
        memset(b->out + b->outn + have, 0, (size_t)(nb - have));
        b->outn += nb;
        b->data_pkts++; b->rx_count += nb;
        for (i = 0; i < nb && i < 64; i++) txt[i] = i < have && pl[1 + i] >= 32 && pl[1 + i] < 127 ? (char)pl[1 + i] : '.';
        txt[i] = 0;
        sprintf(s, "bcast rx DATA seq=%d %dB '%s' snr=%.1fdB (text=%ldB lost=%ld)", seq, nb, txt, snr_db, b->rx_count, b->lost);
        blog(b, s);
        sprintf(s, "RX %d", nb); notify(b, s);
        tty_poll(b);
    }
}
