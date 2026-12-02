/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* divrx.c -- RX chain 2 of 1x2 receive diversity, divrx.h.  C89 and pthreads. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include "sdrsvc.h"
#include "divrx.h"

struct divrx {
    sdrsvc_ch *ch;
    pthread_mutex_t lk;
    float *ri, *rq;
    long cap, w, r;              /* ring of cap samples; w, r: written and read, counted from open */
    long got, lost;
    int restarted;
    double rms;
    char msg[240];
};

static void rx_cb(void *u, const float *i, const float *q, long n)
{
    divrx *d = (divrx *)u;
    long k;
    double a = 0.0;
    pthread_mutex_lock(&d->lk);
    if (d->w + n - d->r > d->cap) {                  /* the main thread fell behind: chain 2 no longer lines up */
        d->lost += d->w - d->r;
        d->r = d->w;
        d->restarted = 1;
    }
    for (k = 0; k < n; k++) {
        long p = (d->w + k) % d->cap;
        d->ri[p] = i[k]; d->rq[p] = q ? q[k] : 0.0f;
        a += (double)i[k] * i[k] + (q ? (double)q[k] * q[k] : 0.0);
    }
    d->w += n; d->got += n;
    if (n > 0) d->rms = sqrt(a / (double)n);
    pthread_mutex_unlock(&d->lk);
}

static void err_cb(void *u, const char *m)
{
    divrx *d = (divrx *)u;
    pthread_mutex_lock(&d->lk);
    sprintf(d->msg, "MIMO-OFDM chain 2: %.200s", m);
    d->restarted = 1;
    pthread_mutex_unlock(&d->lk);
}

static void warn_cb(void *u, const char *m)
{
    divrx *d = (divrx *)u;
    pthread_mutex_lock(&d->lk);
    sprintf(d->msg, "MIMO-OFDM chain 2: %.200s", m);
    pthread_mutex_unlock(&d->lk);
}

divrx *divrx_open(const char *addr, int rate, char *err, int errlen)
{
    divrx *d = (divrx *)calloc(1, sizeof(divrx));
    sdrsvc_io io;
    if (!d || rate <= 0) { free(d); if (err && errlen > 0) strncpy(err, "out of memory", (size_t)errlen); return 0; }
    d->cap = 2L * rate;                              /* 2 s: the main loop drains it every few ms */
    d->ri = (float *)malloc(sizeof(float) * (size_t)d->cap);
    d->rq = (float *)malloc(sizeof(float) * (size_t)d->cap);
    if (!d->ri || !d->rq) { free(d->ri); free(d->rq); free(d); if (err && errlen > 0) strncpy(err, "out of memory", (size_t)errlen); return 0; }
    pthread_mutex_init(&d->lk, 0);
    d->restarted = 1;
    memset(&io, 0, sizeof io);
    io.rx = rx_cb; io.tx = 0; io.hop = 0; io.err = err_cb; io.warn = warn_cb; io.u = d;
    d->ch = sdrsvc_attach(addr, rate, &io, err, errlen);
    if (!d->ch) { pthread_mutex_destroy(&d->lk); free(d->ri); free(d->rq); free(d); return 0; }
    return d;
}

void divrx_close(divrx *d)
{
    if (!d) return;
    sdrsvc_detach(d->ch);
    pthread_mutex_destroy(&d->lk);
    free(d->ri); free(d->rq); free(d);
}

long divrx_read(divrx *d, float *i, float *q, long max, int *restarted)
{
    long n, k;
    if (!d) return 0;
    pthread_mutex_lock(&d->lk);
    n = d->w - d->r;
    if (n > max) n = max;
    for (k = 0; k < n; k++) {
        long p = (d->r + k) % d->cap;
        i[k] = d->ri[p]; q[k] = d->rq[p];
    }
    d->r += n;
    if (restarted) *restarted = d->restarted;
    d->restarted = 0;
    pthread_mutex_unlock(&d->lk);
    return n;
}

void divrx_flush(divrx *d)
{
    if (!d) return;
    pthread_mutex_lock(&d->lk);
    d->lost += d->w - d->r;
    d->r = d->w;
    d->restarted = 1;
    pthread_mutex_unlock(&d->lk);
}

int divrx_msg(divrx *d, char *msg, int cap)
{
    int got = 0;
    if (!d) return 0;
    pthread_mutex_lock(&d->lk);
    if (d->msg[0]) { strncpy(msg, d->msg, (size_t)cap - 1); msg[cap - 1] = 0; d->msg[0] = 0; got = 1; }
    pthread_mutex_unlock(&d->lk);
    return got;
}

void divrx_counts(divrx *d, long *got, long *lost, double *rms)
{
    if (!d) { *got = *lost = 0; *rms = 0.0; return; }
    pthread_mutex_lock(&d->lk);
    *got = d->got; *lost = d->lost; *rms = d->rms;
    pthread_mutex_unlock(&d->lk);
}
