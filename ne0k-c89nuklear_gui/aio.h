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
 *   <pulse: or alsa:>#OPT..   #b24 or #b32f: the samples as 32 bit words or float, 16 bit without; #left or #right:
 *                             a source takes that side of a stereo device, a sink puts the signal there and
 *                             silence on the other.  A ca: sink takes #left and #right too.  Settings > I/O
 *                             slots write them, devslot.h
 *   iq:HOST:PORT[/cf32|/sc16][@RATE] complex baseband on a TCP I/Q socket (gr_rf_medium.py node, iq_connector.py);
 *                             @RATE the medium's sample rate, 48000 without it, as gr_pluto_bridge.py --iq-rate
 *   sdr:DEVICE,f=FREQ[,...][@RATE] complex I/Q on an SDR through sdr.h, one channel by chan.h; aio.c sdr_start
 *                             lists the options
 *   gr:HOST:PORT[/cf32|/sc16] the audio modem on the GNU Radio medium: I = audio, Q = 0, RX = real part
 *   rtlsdr:FREQ[,g=][,p=][,d=][,s=]   local RTL-SDR as FM receiver (rtl_fm subprocess), RX only
 *   cmd:SHELL COMMAND         RX: the command's stdout, TX: its stdin; s16le mono at the session rate
 *   file:PATH.wav             RX: play a WAV in real time (then silence); TX: record to a WAV
 *   loop:[NOISE_DBFS]         in-process loopback (TX -> RX), optional AWGN; no hardware
 *   null:                     silence in, discard out
 *   <any TX address>;rf:KEYS  what the transmitter puts on air, for the ISM TX gate: txgate.h; the device
 *                             itself opens on the address without it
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

#define AIO_HISTORY_S 32            /* RX kept for CAPTURE and the spectrograph, at most */
#define AIO_HISTORY_MIN_S 8         /* at least, on a machine with little memory: aio_history_plan */
#define AIO_TXQ_S     30            /* longest TX burst that can be queued */

/* output.tx_channels for the next aio_open: 0 both, the mono sink as it is; 1 left / 2 right, a pulse:, alsa:, ca: or
   file: sink opened stereo with the signal on that channel and silence on the other.  aio_tx_spread: the open sink's. */
void aio_set_tx_channels(int mode);
int  aio_tx_spread(void);
/* 0 ok; else err filled.  rx or tx may be NULL / "" / "-" for none.  rate: the session rate, output.sample_rate
   48000 or 44100 on a sound card. */
/* sdr: TX: the ;rf: keys the radio itself gives, f, mod iq and pout from its attenuation; 0 for any other TX */
int  aio_tx_rf_auto(char *out, int cap);
/* the TX rules' longest burst, margin taken, s: 1 and *s, 0 when the open TX has no such limit */
int  aio_gate_max_burst(double *s);
#define AIO_MAX_IQ_RATE 2000000L   /* the highest iq: @RATE */
int  aio_addr_rate(const char *addr);   /* an iq: address's @RATE, 0 without one */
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
/* sdr: with ,txch2=N, transmit diversity: i/q on the TX chain and i2/q2 on chain N, aligned sample for sample; without
   a second chain i2/q2 are dropped.  aio_tx2: 1 when the TX device has that second chain */
long aio_tx_push2(const float *i, const float *q, const float *i2, const float *q2, long n);
int  aio_tx2(void);
/* The next n samples pushed are one TX frame, the buffer the TX gate admits whole: go, wait or refuse at its
   first sample.  Samples pushed outside a declared frame, such as the gap between frames, are silence: not on
   air, and they end a burst.  append 0 drops what is left of earlier declarations, for a queue that was replaced;
   append 1 queues this frame behind them. */
void aio_tx_frame(long n, int append);
/* the TX gate for the open sink, txgate.h; 0 = none.  The caller owns it and clears it before freeing it.  The
   gate then runs on the device threads under the ring lock. */
struct txg_gate_s;
void aio_set_gate(void *gate);
/* the next gate event line, "TX wait: ...", into out: 1, or 0 when none is queued */
int  aio_gate_event(char *out, int cap);
/* the gate's status line under the ring lock; "" with no gate */
void aio_gate_status(char *out, int cap);
long aio_tx_refused(void);          /* frames the gate refused since open */
/* asked before a burst of dur s is queued, txg_hold under the ring lock: 1 and *wait, 0 = go now, else the rules
   hold it that long and a scheduler waits it out before keying, so the hold is not air; 0 = refused outright, the
   reason in why, and the refusal is reported and counted as the gate reports one at the sink, though nothing was
   queued.  1 and 0 s with no gate. */
int  aio_tx_clearance(double dur, double *wait, char *why, int cap);
/* the ;rf: keys the TX address carried, "" none; the address itself is stored without them */
const char *aio_tx_rf(void);
long aio_tx_pending(void);          /* queued, not yet handed to the device */
long aio_tx_total(void);            /* samples handed to the device (incl. idle zeros) */
long aio_tx_latency(void);          /* estimated samples between handing a sample over and it sounding */

/* readable when RX arrived, TX drained or a device failed; aio_wake_clear() empties it */
int  aio_wake_fd(void);
void aio_wake_clear(void);

/* last asynchronous failure ("" none) and counters */
const char *aio_error(void);
long aio_overflows(void);
long aio_rx_unread(void);
long aio_ram_bytes(void);           /* physical memory; NE0K_RAM_MB overrides; 0 = unknown */
int  aio_history_plan(int rate, int with_q);   /* seconds of RX history aio_open keeps on this machine */
double aio_history_s(void);         /* the open RX history, seconds */           /* received, not yet read by aio_rx_read */
long aio_underruns(void);

/* device list, one "source ADDR  name" / "sink ADDR  name" per line into out; returns line count */
int  aio_devices(char *out, int cap);
/* the native rate in Hz of the device at addr as the OS lists it, 0 unknown; out: a sink, else a source.
   pulse: the sample spec pactl lists, the default device's when no name is given; alsa: hw or plughw card,device:
   the rate the card runs at while it is open, /proc/asound hw_params; ca: and sd: the nominal rate; gr:, iq: and
   rtlsdr: 48000, as the Qt connectors list them; cmd:, file:, loop: and null: have none */
int  aio_native_rate(const char *addr, int out);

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
int  aio_ca_rate(const char *dev, int out);        /* the device's nominal sample rate in Hz, 0 unknown */
#endif

#endif
