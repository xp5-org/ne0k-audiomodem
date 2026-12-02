/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* volcal.h -- the OS output-volume sweep, C89: the Qt app's engine/volcal.py, same burst, same measurement, same rows.
 *
 * The digital level stays at level_db peak while the OS output volume steps from quiet to loud.  Each step records
 * IDLE_S of silence, then plays one burst:
 *     [sync chirp] [multitone, OFDM-like crest, peak = level] [pure tone, the multitone's RMS: a CSS chirp's crest]
 * and measures gain, SNR against the idle floor, SINAD from the empty grid bins, THD+N of the pure tone, the AGC's
 * settle, the received peak and clipped samples.  vc_analyse picks the highest volume whose SINAD is within 1 dB of
 * the best before distortion, compression or mic clipping sets in, and writes Qt's vol.* rows.  No I/O here: main.c
 * sets the volume, records and plays. */
#ifndef NE0K_VOLCAL_H
#define NE0K_VOLCAL_H

#define VC_LEVEL_DB  -6.0
#define VC_IDLE_S    0.6
#define VC_MAX_STEPS 21

typedef struct {
    float  *sig;                      /* what to play */
    long    n;
    int     fs, n_seg;
    double  band[2];
    int    *bins, nbins, *empty, nempty;
    double *sync;
    long    nsync;
    long    mt[2], tone[2];           /* sample spans in sig */
    int     tone_bin;
    double  level_db, tone_peak, tx_bin_p, tx_tone_p;
} vc_burst;

typedef struct {
    double volume;                    /* OS slider 0..1 as read back after setting it */
    int    have_vdb;                  /* the OS said what the slider is in dB */
    double volume_db;
    int    heard;
    double sync_db, gain_db, snr_db, sinad_db, thd_db, tone_gain_db, rx_peak_db;
    long   clipped;
    double settle_db, idle_rms_db;
    char   error[96];
} vc_step;

/* 0 ok, -1 bad band / out of memory */
int  vc_make_burst(vc_burst *b, int fs, double f0, double f1, double level_db);
void vc_free_burst(vc_burst *b);
/* one step: rec holds the burst somewhere, idle the silence recorded at the same volume just before */
void vc_measure_step(const vc_burst *b, const float *rec, long nrec, const float *idle, long nidle,
                     double volume, int have_vdb, double volume_db, vc_step *st);
/* steps in rising volume order; writes "vol.key=value\n" rows, returns their length; *rec_volume < 0: none */
int  vc_analyse(const vc_step *steps, int n, double level_db, char *rows, int cap, double *rec_volume);
/* volume_grid: n points lo..hi, rounded to 3 decimals as Python's round does */
int  vc_volume_grid(double lo, double hi, int n, double *out);
/* the sweep's early stop: well past the knee, spare the speaker */
int  vc_past_knee(const vc_step *steps, int n);

#endif
