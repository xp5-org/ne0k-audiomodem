/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* divrx.h -- RX chain 2 of 1x2 receive diversity, Settings > MIMO-OFDM: a receive-only channel of a radio in sdrsvc,
 * its samples held in a ring until the main thread hands them to iq_link.  C89 and pthreads.
 *
 * The chain is the main link radio's other RX chain, or a radio whose role is MIMO-OFDM RX chain 2 on the same
 * reference clock; ds_div_addr builds the address.  The radio thread writes, the main thread reads.  A ring that fills
 * because the main thread fell behind is emptied and the read says restarted, since chain 2 then no longer lines up
 * with chain 1; so does a radio error. */
#ifndef NE0K_DIVRX_H
#define NE0K_DIVRX_H

typedef struct divrx divrx;

/* addr: an sdr: address; rate: the session rate.  0 and err on failure */
divrx *divrx_open(const char *addr, int rate, char *err, int errlen);
void divrx_close(divrx *d);
/* up to max samples; *restarted 1 when samples were lost since the last read */
long divrx_read(divrx *d, float *i, float *q, long max, int *restarted);
void divrx_flush(divrx *d);                 /* drop what is held and mark a restart: chain 1 lost samples */
/* a radio error or warning not yet logged, 1 and msg; 0 none */
int  divrx_msg(divrx *d, char *msg, int cap);
/* samples delivered and lost since open, and the RMS of the last block, full scale 1 */
void divrx_counts(divrx *d, long *got, long *lost, double *rms);

#endif
