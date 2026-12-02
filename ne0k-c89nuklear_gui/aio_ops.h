/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* aio_ops.h -- the device layer of every port, PARITY_AUDIT.md 10.2: port 0 is aio.c itself, the aio_* calls of main.c;
 * ports 1 .. AIO_PORTS - 1 are aio.c compiled again, aio_p1.c .. aio_p3.c, its public names renamed by aio_rename.h, so
 * each port owns its device, rings, history, TX segments, TX rules gate and clock.  ports.c reaches them through
 * aio_port_ops(k).  The same calls as aio.h, see it for each one. */
#ifndef NE0K_AIO_OPS_H
#define NE0K_AIO_OPS_H

#define AIO_PORTS 4

typedef struct {
    int  (*open)(const char *rx, const char *tx, int rate, char *err, int errlen);
    void (*close)(void);
    int  (*is_open)(void);
    int  (*rate)(void);
    const char *(*error)(void);
    const char *(*rx_addr)(void);
    const char *(*tx_addr)(void);
    int  (*rx_iq)(void);
    int  (*tx_iq)(void);
    long (*rx_read)(float *i, float *q, long max);
    long (*rx_unread)(void);
    long (*tx_push)(const float *i, const float *q, long n);
    void (*tx_frame)(long n, int append);
    long (*tx_pending)(void);
    long (*tx_latency)(void);
    long (*tx_total)(void);
    long (*rx_total)(void);
    long (*tx_refused)(void);
    void (*set_gate)(void *gate);
    int  (*gate_event)(char *out, int cap);
    void (*gate_status)(char *out, int cap);
    int  (*tx_clearance)(double dur, double *wait, char *why, int cap);
    const char *(*tx_rf)(void);
    int  (*tx_rf_auto)(char *out, int cap);
    int  (*gate_max_burst)(double *s);
    int  (*addr_rate)(const char *addr);
    void (*set_exe)(const char *argv0);
    int  (*wake_fd)(void);
    void (*wake_clear)(void);
} aio_ops;

/* port k's table, 0 .. AIO_PORTS - 1 */
const aio_ops *aio_port_ops(int k);

#endif
