/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ranging.h -- two-way acoustic ranging with a CSS Barker burst, C89: the Qt app's engine/ranging.py (same
 * waveform, detector and control-port rows), so a c89 node ranges against a Qt node or the script.
 *
 * Each node times both bursts in its own continuous capture, so neither playback latency nor the clock
 * offset enters the answer:
 *     initiator:  rtt        = reply_rx - req_tx      (own request heard back, then the reply)
 *     responder:  turnaround = reply_tx - req_rx      (the request, then its own reply heard back)
 *     distance   = (rtt - turnaround / (1 + ppm 1e-6)) / 2 * speed_of_sound
 *     speed_of_sound = 331.3 * sqrt(1 + T / 273.15) m/s in dry air at T C, rng_speed()
 * Fiducials sit on the DIRECT-path arrival (leading edge of the analytic matched-filter envelope).
 *
 * Runs as a state machine: rng_start() arms it, rng_poll() advances it (call it every ~0.1 s from the main
 * loop) and returns the result rows when done, so the control port and the GUI stay live meanwhile. */
#ifndef NE0K_RANGING_H
#define NE0K_RANGING_H

#define RNG_TEMP_C 20.0                                 /* air temperature the speed of sound defaults to */

typedef struct {
    long (*now)(void *u);                                    /* absolute index of the next RX sample */
    long (*history)(void *u, long start, long n, float *out); /* RX [start, start+n) still held; returns count */
    int  (*play)(void *u, const float *x, long n);           /* queue for TX; 0 ok */
    int  (*tx_busy)(void *u);                                /* 1 until everything queued has sounded */
    void *u;
} rng_io;

enum { RNG_RESPOND = 1, RNG_INIT = 2 };

typedef struct {
    int    role;
    double f_min, f_max, sym, amp, margin, ppm, secs;   /* secs: listen (RESPOND) / reply wait (INIT) */
    char   save[256];                                   /* WAV of this node's capture, or "" */
} rng_req;

int    rng_start(const rng_req *q, int fs, const rng_io *io, char *err, int errlen);
/* 0 still running, 1 done (rows: "key=value\n" lines), -1 nothing armed */
int    rng_poll(double now_s, char *rows, int cap);
int    rng_busy(void);
void   rng_cancel(void);
const char *rng_state(void);                            /* what it is doing, for the GUI */
double rng_distance(double rtt_s, double turn_s, double speed, double ppm, double bias_m);
double rng_speed(double temp_c);                        /* m/s in dry air; -1 below absolute zero */
double rng_burst_s(int fs, double sym);                 /* the preamble's length */

#endif
