/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdrsvc.h -- the radios of this process, shared by every port that opens one: PARITY_AUDIT.md section 10.
 *
 * A port's aio.c sdr: device attaches one channel.  Channels on the same DEVICE share its one thread and its LOs: the
 * first channel sets the device's rate, attenuation, gain and LO, the channel off= above it; a later channel sits at
 * its own f inside the device window, on its own RF chain if it names one, rxch= / txch=.  Every RX block goes to every
 * channel through chan.h; every channel's TX is added into its chain's buffer, scaled 1 / n for n channels on that
 * chain, the summed-power headroom.  The TX LO is powered while any channel sends and hold s after.
 *
 * A channel whose TX rules plan hops says where it must be now through its hop callback: alone on the device it
 * retunes both LOs; sharing it, it moves its offset inside the window, or refuses if the channel would leave it.
 * A channel mirrored about the LO onto another, within twice the pass band, is warned about at attach: the I/Q image,
 * -23 to -35 dBc measured on the lab board, lands each on the other.
 *
 * Address: sdr:DEVICE,f=FREQ[,txf=][,off=][,rate=][,atten=][,gain=|agc][,bw=][,rxch=][,txch=][,hold=][,pout0=]
 * as aio.c documents; DEVICE is the sdr.h address before the first comma.  Thread-safe.
 *
 * sdr:sdrd:HOST[:PORT]/DEVICE,f=FREQ[,...] takes the channel from sdrd, the radio server, a process of its own that
 * runs this same code for every modem process that connects: one TCP connection a channel, sdrd_proto.h, port 7355
 * by default.  The callbacks then run on the connection's thread, sdrd holds SDRD_PREFILL_S of TX ahead of the radio,
 * and the hint, the latency, the status and the radio window come from the server.  Such a channel shows as radio
 * SV_MAX_DEV and up, 4 .. SDRSVC_MAX_RADIOS - 1. */
#ifndef NE0K_SDRSVC_H
#define NE0K_SDRSVC_H

#define SDRSVC_MAX_RADIOS 8              /* 0 .. 3 opened here, 4 .. 7 channels served by sdrd */

typedef struct sdrsvc_ch sdrsvc_ch;
/* RX: n session samples of this channel.  TX: fill n session samples, return how many were queued frames, 0 silence.
   hop: 1 and *hz when the TX rules want the channel elsewhere now.  err: the radio failed, msg says why.  All run on
   the radio's thread, or for an sdrd channel its connection's */
typedef void (*sdrsvc_rx_fn)(void *u, const float *i, const float *q, long n);
typedef long (*sdrsvc_tx_fn)(void *u, float *i, float *q, long n);
typedef int  (*sdrsvc_hop_fn)(void *u, double *hz);
typedef void (*sdrsvc_err_fn)(void *u, const char *msg);

typedef struct {
    sdrsvc_rx_fn rx;                     /* 0: no RX on this channel */
    sdrsvc_tx_fn tx;                     /* 0: no TX */
    sdrsvc_hop_fn hop;
    sdrsvc_err_fn err;
    sdrsvc_err_fn warn;                  /* worth a log line, not a failure: the image, the CPU */
    void *u;
} sdrsvc_io;

sdrsvc_ch *sdrsvc_attach(const char *addr, int session_rate, const sdrsvc_io *io, char *err, int errlen);
void sdrsvc_detach(sdrsvc_ch *c);
/* the ;rf: keys this channel's transmitter gives, f, mod iq and pout0 - atten; 0 for an RX-only channel */
int  sdrsvc_hint(const sdrsvc_ch *c, char *out, int cap);
long sdrsvc_tx_latency(const sdrsvc_ch *c);  /* session samples from a push to the antenna, about */
/* one line per radio and channel: device, LO, rate, chains, each channel's f, offset, direction, keyed */
int  sdrsvc_status(char *out, int cap);
/* the newest whole-window RX power spectrum of radio k, chain 0: n bins from -rate/2, dB full scale; 1 and the LO and
   rate, 0 when there is no such radio.  ch_hz[] / ch_bw the channels on it, up to max_ch */
int  sdrsvc_spectrum(int k, float *db, int n, double *lo, double *rate, double *ch_hz, int max_ch, int *n_ch, double *ch_bw);
/* the radio this process opened for the channel, 0 .. 3; -1 for one served by sdrd */
int  sdrsvc_radio_of(const sdrsvc_ch *c);

#endif
