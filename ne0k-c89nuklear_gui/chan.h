/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* chan.h -- one channel of a wideband I/Q device at the session rate, any radio, strict C89.
 *
 * RX: the device samples are shifted down by the channel offset, low-passed and decimated by D = device rate /
 * session rate.  TX: the session samples are interpolated by D, low-passed and shifted up by the offset, then ADDED
 * into the caller's device buffer, so several channels of one chain sum into one TX buffer.
 *
 * D is split into stages of at most 10, the largest first, each a windowed-sinc FIR in polyphase form: the pass band
 * is +-pass_hz, flat, and everything past session rate - pass_hz, which would fold onto it, is about 74 dB down.  A
 * device rate that is no whole multiple of the session rate, or a D with a prime factor over 10, is refused;
 * chan_device_rate picks one.
 *
 * Samples are floats, full scale 1.0, interleaved I,Q on the device side and split on the session side.  No locks, no
 * clock: the caller keeps one thread on each direction. */
#ifndef NE0K_CHAN_H
#define NE0K_CHAN_H

typedef struct chan chan;

/* the lowest device rate at or over min_rate that is session_rate times a D chan_new takes; 0 when none up to 4096 */
double chan_device_rate(int session_rate, double min_rate);

/* 0 and the reason in err when the rates do not fit; pass_hz 0 = 0.43 * session_rate, the complex link's band and a
   margin */
chan *chan_new(double dev_rate, int session_rate, double offset_hz, double pass_hz, char *err, int errlen);
void  chan_free(chan *c);
int   chan_factor(const chan *c);                     /* D */
double chan_offset(const chan *c);
void  chan_set_offset(chan *c, double hz);            /* a retune inside the device window: phase continuous */
/* RX: n device samples at iq[2n] in, session samples out; returns how many, at most n / D + 1 */
long  chan_rx(chan *c, const float *iq, long n, float *oi, float *oq);
/* TX: n session samples in, D * n device samples ADDED into out[2 * D * n] */
void  chan_tx(chan *c, const float *i, const float *q, long n, float *out);
/* the samples a burst is delayed by, RX and TX together, at the session rate */
double chan_delay(const chan *c);

#endif
