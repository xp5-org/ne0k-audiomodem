/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */

/* ofdm_live.c -- see ofdm_live.h. */
#include <stdlib.h>
#include <string.h>
#include "ofdm_live.h"

#define OFL_Q 8
#define OFL_STARTS 16
#define LEAD_S 0.2      /* decode window starts this long before the first frame */
#define TAIL_S 0.3      /* ... and ends this long after the last one              */
#define HANG_S 0.3      /* quiet past one frame length + this closes a burst      */
/* Which ofdm_dx acquisition pass finds frames in the stream.  Pass 0 (SC 0.25 / NCC 0.10) fires on band-limited
   room noise several times a minute; a burst it opens is decoded with ALL passes anyway, so the stricter pass
   costs nothing once a real frame is there.  OFL_PASS env overrides (0..2) for experiments. */
#define DETECT_PASS 1

struct ofl {
    ofdm_dx *dx;
    int fs;
    long F;              /* one RX OFDM frame */
    long ring, total;    /* ring size, samples seen */
    double *buf, *lin;
    long hop, next_scan, scanned;   /* scan every hop; scanned = everything before it has been searched */
    int open, pass;
    long b_start, b_last, last_start, consumed;   /* burst span; newest frame start; end of the last delivered frame */
    int new_start;       /* a new frame start since the last decode attempt */
    int q_head, q_n;
    ofdm_rxs_event q[OFL_Q];
};

size_t ofl_bytes(const ofl *r) { return r ? sizeof *r + 2u * (size_t)r->ring * sizeof(double) : 0; }
int ofl_busy(const ofl *r) { return r && r->open; }

ofl *ofl_new(ofdm_dx *dx, int fs, long max_frame_samples)
{
    ofl *r;
    if (!dx || fs <= 0) return 0;
    r = (ofl *)calloc(1, sizeof *r);
    if (!r) return 0;
    r->dx = dx; r->fs = fs;
    r->F = ofdm_dx_rx_frame_samples(dx);
    if (r->F <= 0) { free(r); return 0; }
    if (max_frame_samples < r->F) max_frame_samples = r->F;
    r->ring = max_frame_samples + (long)((LEAD_S + TAIL_S) * fs) + 3L * r->F + 2L * fs;
    r->buf = (double *)malloc(sizeof(double) * (size_t)r->ring);
    r->lin = (double *)malloc(sizeof(double) * (size_t)r->ring);
    if (!r->buf || !r->lin) { ofl_free(r); return 0; }
    r->hop = r->F / 2;
    if (r->hop < fs / 10) r->hop = fs / 10;
    if (r->hop > fs / 2) r->hop = fs / 2;
    r->next_scan = 2L * r->F;
    r->last_start = r->consumed = -1;
    r->pass = DETECT_PASS;
    if (getenv("OFL_PASS")) r->pass = atoi(getenv("OFL_PASS"));
    if (r->pass < 0 || r->pass > 2) r->pass = DETECT_PASS;
    return r;
}

void ofl_free(ofl *r)
{
    if (!r) return;
    free(r->buf); free(r->lin); free(r);
}

static ofdm_rxs_event *slot(ofl *r)
{
    if (r->q_n >= OFL_Q) { r->q_head = (r->q_head + 1) % OFL_Q; r->q_n--; }    /* oldest goes */
    return &r->q[(r->q_head + r->q_n) % OFL_Q];
}

/* copy [w0, w1) out of the ring; 0 when part of it is gone */
static long window(ofl *r, long w0, long w1)
{
    long i, n;
    if (w0 < r->total - r->ring) w0 = r->total - r->ring;
    if (w0 < 0) w0 = 0;
    if (w1 > r->total) w1 = r->total;
    n = w1 - w0;
    if (n <= 0) return 0;
    for (i = 0; i < n; i++) r->lin[i] = r->buf[(w0 + i) % r->ring];
    return n;
}

/* decode the open burst.  final: report a failure too, and close it either way */
static void attempt(ofl *r, int final)
{
    long w0 = r->b_start - (long)(LEAD_S * r->fs), w1 = r->b_last + (long)(TAIL_S * r->fs), n;
    ofdm_dx_rxinfo inf;
    ofdm_rxs_event *ev, tmp;
    int rc = 0;
    if (w0 < r->consumed) w0 = r->consumed;
    n = window(r, w0, w1);
    memset(&inf, 0, sizeof inf);
    if (n > 0) rc = ofdm_dx_rx_frame(r->dx, r->lin, (int)n, tmp.data, &inf);
    r->new_start = 0;
    if (rc != 1 && !final) return;
    ev = slot(r);
    memcpy(ev->data, tmp.data, sizeof tmp.data);
    ev->a = r->b_start; ev->b = r->b_last;
    ev->n_found = inf.n_found; ev->n_bad = inf.n_bad; ev->errata = inf.errata; ev->evm = inf.evm;
    if (rc == 1) {
        ev->kind = OFDM_RXS_EVT_FRAME;
        ev->seq = inf.seq; ev->ack = inf.ack; ev->len = inf.len; ev->n_chunks = inf.n_chunks;
        /* everything up to the end of this link frame is spent: its own chunks found again later are skipped */
        r->consumed = w0 + (inf.first_start >= 0 ? inf.first_start : 0) + (long)inf.n_chunks * r->F;
        if (r->consumed < r->b_last) r->consumed = r->b_last;
    } else {
        ev->kind = OFDM_RXS_EVT_ERR;
        ev->seq = ev->ack = ev->len = ev->n_chunks = 0;
        r->consumed = r->b_last;
    }
    r->q_n++;
    r->open = 0;
}

static void scan(ofl *r)
{
    int st[OFL_STARTS], ns, k;
    long w0 = r->scanned - r->F, n;      /* one frame of overlap: a frame straddling the last scan's end */
    if (w0 < r->total - 4L * r->F - r->hop) w0 = r->total - 4L * r->F - r->hop;
    if (w0 < r->total - r->ring) w0 = r->total - r->ring;
    if (w0 < 0) w0 = 0;
    n = window(r, w0, r->total);
    ns = n > r->F ? ofdm_dx_find(r->dx, r->lin, (int)n, r->pass, st, OFL_STARTS) : 0;
    for (k = 0; k < ns; k++) {
        long s = w0 + st[k];
        if (s + r->F > r->total) continue;                 /* not all heard yet: the next scan sees it whole */
        if (s < r->consumed) continue;                      /* inside a delivered link frame */
        if (r->last_start >= 0 && s < r->last_start + r->F / 2) continue;   /* found again */
        r->last_start = s;
        if (!r->open) { r->open = 1; r->b_start = s; }
        r->b_last = s + r->F;
        r->new_start = 1;
    }
    r->scanned = r->total;
    if (r->open && r->new_start) attempt(r, 0);
    if (r->open && (r->total - r->b_last > r->F + (long)(HANG_S * r->fs)
                    || r->b_last - r->b_start > r->ring - (long)((LEAD_S + TAIL_S + 1.0) * r->fs) - 2L * r->F))
        attempt(r, 1);
}

int ofl_feed(ofl *r, const double *x, long n)
{
    long k;
    if (!r || !x || n < 0) return -1;
    for (k = 0; k < n; k++) {
        r->buf[r->total % r->ring] = x[k];
        if (++r->total >= r->next_scan) { scan(r); r->next_scan = r->total + r->hop; }
    }
    return r->q_n;
}

int ofl_pop(ofl *r, ofdm_rxs_event *ev)
{
    if (!r || !ev || r->q_n == 0) return 0;
    *ev = r->q[r->q_head];
    r->q_head = (r->q_head + 1) % OFL_Q;
    r->q_n--;
    return 1;
}
