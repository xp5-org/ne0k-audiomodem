/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdr.h -- the SDR device layer under aio.c: one small driver per radio type, picked by the address scheme.
 *
 * Address: SCHEME:REST, such as pluto:ip:192.168.1.182.  sdr.c holds the driver table; a new radio type is one
 * sdr_<type>.c exporting a const sdr_driver and one line in that table.  Samples cross this layer as interleaved
 * int16 I,Q at the device rate, a frame of one I,Q per streamed chain; resampling, keying policy and the TX rules
 * stay above it.  rx_read / tx_write count frames.
 *
 * Every call returns 0 or a sample count on success and a negative number on failure, with the reason in
 * sdr_error(). */
#ifndef NE0K_SDR_H
#define NE0K_SDR_H

typedef struct sdr_dev sdr_dev;

typedef struct {
    char   model[96], serial[64], fw[32];
    int    n_rx, n_tx;                    /* RF chains the device reports                                  */
    double f_min, f_max;                  /* LO range, Hz                                                  */
    double rate_min, rate_max;            /* sample rate range, S/s                                        */
    int    full_duplex;                   /* RX and TX stream at once                                      */
    int    tx_power_down;                 /* the TX LO can be powered down between bursts                  */
    int    has_loopback;                  /* a digital TX to RX loopback inside the device                 */
    double tx_fs, rx_fs;                  /* int16 value of full scale: TX MSB aligned, RX LSB aligned     */
    double rate_min_fir;                  /* the lowest rate with the device's own FIR loaded, 0 = none   */
} sdr_caps;

typedef struct {
    double rate, bw;                      /* S/s and RF analog bandwidth, Hz; bw 0 = rate                  */
    double rx_f, tx_f;                    /* LOs, Hz                                                       */
    double tx_atten_db;                   /* 0 = full power                                                */
    double rx_gain_db;                    /* manual gain; below -100 = the device AGC                      */
    int    rx_chain, tx_chain;            /* 0 = RX1 / TX1                                                 */
    char   rx_port[24], tx_port[24];      /* device port names; empty = the device default                 */
    int    rx_mask, tx_mask;              /* chains streamed together, bit k = chain k, samples interleaved
                                             I0 Q0 I1 Q1 by chain; 0 = rx_chain / tx_chain alone             */
} sdr_cfg;

typedef struct {
    const char *scheme;
    const char *description;
    int  (*open)(sdr_dev *d, const char *rest);
    void (*close)(sdr_dev *d);
    int  (*caps)(sdr_dev *d, sdr_caps *c);
    int  (*config)(sdr_dev *d, const sdr_cfg *c);
    int  (*tune)(sdr_dev *d, int tx, double hz);
    int  (*tx_atten)(sdr_dev *d, double db);
    int  (*tx_power)(sdr_dev *d, int on);
    int  (*loopback)(sdr_dev *d, int on);
    int  (*rx_start)(sdr_dev *d, long nsamp);
    long (*rx_read)(sdr_dev *d, short *iq, long nsamp);
    void (*rx_stop)(sdr_dev *d);
    int  (*tx_start)(sdr_dev *d, long nsamp, int cyclic);
    long (*tx_write)(sdr_dev *d, const short *iq, long nsamp);
    void (*tx_stop)(sdr_dev *d);
} sdr_driver;

struct sdr_dev {
    const sdr_driver *drv;
    void *priv;
    char  err[300];
};

/* the registered drivers, 0 terminated */
const sdr_driver *const *sdr_drivers(void);

sdr_dev   *sdr_open(const char *addr, char *err, int errlen);
void       sdr_close(sdr_dev *d);
const char *sdr_error(const sdr_dev *d);
int        sdr_caps_get(sdr_dev *d, sdr_caps *c);
int        sdr_config(sdr_dev *d, const sdr_cfg *c);
int        sdr_tune(sdr_dev *d, int tx, double hz);
int        sdr_tx_atten(sdr_dev *d, double db);
int        sdr_tx_power(sdr_dev *d, int on);
int        sdr_loopback(sdr_dev *d, int on);
int        sdr_rx_start(sdr_dev *d, long nsamp);
long       sdr_rx_read(sdr_dev *d, short *iq, long nsamp);
void       sdr_rx_stop(sdr_dev *d);
int        sdr_tx_start(sdr_dev *d, long nsamp, int cyclic);
long       sdr_tx_write(sdr_dev *d, const short *iq, long nsamp);
void       sdr_tx_stop(sdr_dev *d);

/* helpers for drivers */
int    sdr_fail(sdr_dev *d, const char *fmt, const char *a, const char *b);
double sdr_parse_num(const char *s, int *ok);        /* 915M, 2.4M, 10k, -3 */

#endif
