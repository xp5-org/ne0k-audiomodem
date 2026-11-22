/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* aio.h -- real sample I/O under the modem: sound cards, I/Q, RTL-SDR, GNU Radio.  C89 + POSIX threads.
 *
 * One RX source and one TX sink are open at a time (the Qt app's AudioPipe).  Addresses are the Qt app's,
 * so the same AUDIO OPEN line works on either GUI:
 *
 *   pulse:[NAME]              PulseAudio / PipeWire-pulse (libpulse-simple, loaded at run time)   Linux
 *   alsa:[PCM]                ALSA PCM, e.g. alsa:default, alsa:plughw:1,0 (libasound, run time)  Linux
 *   ca:[N|NAME]  sd:[N|NAME]  CoreAudio device by index (DEVICES), UID or name; empty = default   macOS
 *   default                   the platform's default device (pulse: or ca:)
 *   <any of the above>/iq     stereo device as complex baseband: L = I, R = Q  (/qi swaps them)
 *   iq:HOST:PORT[/cf32|/sc16] complex baseband on a TCP I/Q socket (gr_rf_medium.py node, iq_connector.py)
 *   gr:HOST:PORT[/cf32|/sc16] the audio modem on the GNU Radio medium: I = audio, Q = 0, RX = real part
 *   rtlsdr:FREQ[,g=][,p=][,d=][,s=]   local RTL-SDR as FM receiver (rtl_fm subprocess), RX only
 *   cmd:SHELL COMMAND         RX: the command's stdout, TX: its stdin; s16le mono at the session rate
 *   file:PATH.wav             RX: play a WAV in real time (then silence); TX: record to a WAV
 *   loop:[NOISE_DBFS]         in-process loopback (TX -> RX), optional AWGN; no hardware
 *   null:                     silence in, discard out
 *
 * I/Q sessions and the real modem: the C89 build has no complex PHY yet, so on an I/Q sink the real
 * modem signal goes out as its analytic signal (I = x, Q = Hilbert(x): one sideband on an I/Q SDR front
 * end) and the modem decodes the real part of what an I/Q source delivers.  gr: is the Qt app's
 * I = audio, Q = 0 adaptation, sample for sample.
 *
 * The sound card / socket threads only move samples between the device and two rings; everything else
 * (decode, levels, CAPTURE) runs on the GUI thread, woken through aio_wake_fd().
 */
#ifndef NE0K_AIO_H
#define NE0K_AIO_H

#define AIO_HISTORY_S 32            /* RX kept for CAPTURE and the spectrograph */
#define AIO_TXQ_S     30            /* longest TX burst that can be queued */

/* 0 ok; else err filled.  rx or tx may be NULL / "" / "-" for none.  rate: the session rate (48000). */
int  aio_open(const char *rx, const char *tx, int rate, char *err, int errlen);
void aio_close(void);
int  aio_is_open(void);
int  aio_rate(void);
int  aio_rx_iq(void);               /* RX delivers complex samples */
int  aio_tx_iq(void);
const char *aio_rx_addr(void);
const char *aio_tx_addr(void);

/* RX: new samples since the last call (I or real part; q may be NULL).  Returns count. */
long aio_rx_read(float *i, float *q, long max);
long aio_rx_total(void);            /* samples received since open */
/* the newest n RX samples (real part) into out; returns how many there were */
long aio_history(float *out, long n);
/* RX [start, start+n) by absolute index (aio_rx_total() counts them); samples no longer (or not yet) held read 0.
   Returns n, or 0 when nothing of the span is held. */
long aio_history_at(long start, long n, float *out);

/* TX: queue n samples (q NULL: real; on an I/Q sink Q is made by the Hilbert filter).  Returns accepted. */
long aio_tx_push(const float *i, const float *q, long n);
long aio_tx_pending(void);          /* queued, not yet handed to the device */
long aio_tx_total(void);            /* samples handed to the device (incl. idle zeros) */
long aio_tx_latency(void);          /* estimated samples between handing a sample over and it sounding */

/* readable when RX arrived, TX drained or a device failed; aio_wake_clear() empties it */
int  aio_wake_fd(void);
void aio_wake_clear(void);

/* last asynchronous failure ("" none) and counters */
const char *aio_error(void);
long aio_overflows(void);
long aio_underruns(void);

/* device list, one "source ADDR  name" / "sink ADDR  name" per line into out; returns line count */
int  aio_devices(char *out, int cap);

/* host OS volume of the open devices: lines "audio.host.in.volume=0.62" etc.  op = GET | SET | MUTE.
   Returns 0 ok, else err filled. */
int  aio_mixer(const char *op, const char *side, const char *val, char *out, int cap, char *err, int errlen);

/* GNU Radio medium on this machine: start gr_rf_medium.py (bundled beside the binary) unless one already
   runs on base_port; addr_out gets gr:127.0.0.1:PORT for node.  0 ok, else err filled. */
int  aio_gr_local(int nodes, int base_port, int rate, const char *fmt, double noise_amp, int node,
                  char *addr_out, int addr_cap, char *err, int errlen);
void aio_gr_stop(void);             /* stop the medium if this process started it */

/* rtl_fm present?  1 yes */
int  aio_have_rtl_fm(void);
/* where the binary lives (argv[0]): used to find bundled helpers */
void aio_set_exe(const char *argv0);

#ifdef __APPLE__
/* aio_mac.c: CoreAudio AudioQueue backend */
typedef struct aio_ca aio_ca;
typedef void (*aio_ca_in_fn)(const short *s, long frames, int ch);
typedef long (*aio_ca_out_fn)(short *s, long frames, int ch);       /* returns frames filled */
aio_ca *aio_ca_open(const char *dev, int out, int rate, int ch, aio_ca_in_fn in_cb, aio_ca_out_fn out_cb,
                    char *err, int errlen);
void aio_ca_close(aio_ca *a);
int  aio_ca_list(char *out, int cap);
#endif

#endif
