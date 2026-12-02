/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdr.c -- the driver table and the calls that dispatch to it.  See sdr.h. */
#define _XOPEN_SOURCE 600
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdr.h"

extern const sdr_driver sdr_pluto_driver;

static const sdr_driver *const table[] = {
    &sdr_pluto_driver,
    0
};

const sdr_driver *const *sdr_drivers(void) { return table; }

int sdr_fail(sdr_dev *d, const char *fmt, const char *a, const char *b)
{
    snprintf(d->err, sizeof d->err, fmt, a ? a : "", b ? b : "");
    return -1;
}

const char *sdr_error(const sdr_dev *d) { return d ? d->err : "no device"; }

double sdr_parse_num(const char *s, int *ok)
{
    char *end;
    double v = strtod(s, &end);
    *ok = end != s;
    if (*end == 'k' || *end == 'K') { v *= 1e3; end++; }
    else if (*end == 'M') { v *= 1e6; end++; }
    else if (*end == 'G' || *end == 'g') { v *= 1e9; end++; }
    if (*end && *end != ',') *ok = 0;            /* the next option of an sdr: address may follow */
    return v;
}

sdr_dev *sdr_open(const char *addr, char *err, int errlen)
{
    const char *colon = strchr(addr, ':');
    size_t n = colon ? (size_t)(colon - addr) : strlen(addr);
    int i;
    sdr_dev *d;
    for (i = 0; table[i]; i++)
        if (strlen(table[i]->scheme) == n && !strncmp(table[i]->scheme, addr, n))
            break;
    if (!table[i]) {
        snprintf(err, errlen, "sdr: no driver for %.*s", (int)n, addr);
        return 0;
    }
    d = (sdr_dev *)calloc(1, sizeof *d);
    if (!d) {
        snprintf(err, errlen, "sdr: out of memory");
        return 0;
    }
    d->drv = table[i];
    if (d->drv->open(d, colon ? colon + 1 : "") < 0) {
        snprintf(err, errlen, "%s", d->err);
        free(d);
        return 0;
    }
    return d;
}

void sdr_close(sdr_dev *d)
{
    if (!d) return;
    d->drv->close(d);
    free(d);
}

#define NEED(f) if (!d->drv->f) return sdr_fail(d, "%s: not supported by this device", #f, 0)

int  sdr_caps_get(sdr_dev *d, sdr_caps *c) { NEED(caps); return d->drv->caps(d, c); }
int  sdr_config(sdr_dev *d, const sdr_cfg *c) { NEED(config); return d->drv->config(d, c); }
int  sdr_tune(sdr_dev *d, int tx, double hz) { NEED(tune); return d->drv->tune(d, tx, hz); }
int  sdr_tx_atten(sdr_dev *d, double db) { NEED(tx_atten); return d->drv->tx_atten(d, db); }
int  sdr_tx_power(sdr_dev *d, int on) { NEED(tx_power); return d->drv->tx_power(d, on); }
int  sdr_loopback(sdr_dev *d, int on) { NEED(loopback); return d->drv->loopback(d, on); }
int  sdr_rx_start(sdr_dev *d, long n) { NEED(rx_start); return d->drv->rx_start(d, n); }
long sdr_rx_read(sdr_dev *d, short *iq, long n) { NEED(rx_read); return d->drv->rx_read(d, iq, n); }
int  sdr_tx_start(sdr_dev *d, long n, int cyclic) { NEED(tx_start); return d->drv->tx_start(d, n, cyclic); }
long sdr_tx_write(sdr_dev *d, const short *iq, long n) { NEED(tx_write); return d->drv->tx_write(d, iq, n); }
void sdr_rx_stop(sdr_dev *d) { if (d->drv->rx_stop) d->drv->rx_stop(d); }
void sdr_tx_stop(sdr_dev *d) { if (d->drv->tx_stop) d->drv->tx_stop(d); }
