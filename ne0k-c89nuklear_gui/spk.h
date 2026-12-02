/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* spk.h -- the speech side's audio, C89 + POSIX threads: a microphone in and headphones out for the voice channel,
 * apart from the modem's devices in aio.c, at the vocoder's 8 kHz.
 *
 * Addresses as aio.c's, the sound-card kinds only:
 *   "" or default   the system default: pulse: on Linux, ca: on macOS
 *   pulse:[dev]     PulseAudio simple API, libpulse-simple.so.0 loaded at open
 *   alsa:[dev]      ALSA, libasound.so.2 loaded at open; "default" or plughw: resample to 8 kHz
 *   ca:[dev]        macOS CoreAudio, aio_mac.c's AudioQueue
 *   file:PATH       microphone: an 8 kHz mono 16-bit WAV read at real time, silence after its end; headphones: a WAV
 *                   written, silence included, so a test can compare the speech that came out
 *   null:           nothing in, nothing out, at real time
 *   pulse: and alsa: take aio.h's #b24, #b32f, #left and #right options
 * The microphone ring keeps the newest 8 s; the headphone queue plays what spk_play queued, silence when empty.
 */
#ifndef NE0K_SPK_H
#define NE0K_SPK_H

#define SPK_RATE 8000

int  spk_open(const char *mic, const char *phones, char *err, int cap);   /* 0 ok, -1 and why; reopens */
void spk_close(void);
int  spk_is_open(void);
long spk_mic_read(float *x, long max);           /* captured samples not read yet, oldest first */
long spk_play(const float *x, long n);            /* queue for the headphones; the samples taken */
long spk_play_pending(void);                      /* queued, not played yet */
long spk_mic_total(void), spk_phones_total(void); /* samples in and out since open */
void spk_status(char *out, int cap);

#endif
