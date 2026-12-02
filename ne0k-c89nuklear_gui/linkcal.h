/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* linkcal.h -- link calibration verdict, the C89 port of the Qt app's engine/linkcal.py.
 *
 * A pair is judged by what the modem's own OFDM handshake probe, BAT and DATA frames do on it, over several rounds:
 * a direction passes only when every round's probe was heard, the worst round keeps LC_NEED_ACTIVE_FRAC of the data
 * carriers and LC_NEED_SPREAD of the best round's carriers, and LC_NEED_DECODE of the DATA frames decoded.  SNR is
 * reported, not judged: the table already drops every carrier below the allocator's margin.  So are each probe's
 * clock offset and each host's device native rates, carried in the report frame so both hosts print both.
 * The rows, the DATA frame payload and the report frame are byte for byte the Qt ones, so a c89 host and a Qt host
 * calibrate a link together.  main.c drives the rounds over hs_link.c, CALIBRATE LINK.
 */
#ifndef NE0K_LINKCAL_H
#define NE0K_LINKCAL_H

#define LC_NEED_ACTIVE_FRAC 0.25
#define LC_NEED_SPREAD      0.5
#define LC_NEED_DECODE      0.9
#define LC_ROUNDS     4
#define LC_GAP_S      20.0
#define LC_FRAMES     4
#define LC_FRAME_BYTES 64
#define LC_MAX_ROUNDS 20
#define LC_MAX_NOTES  LC_MAX_ROUNDS
#define LC_WHY        1400

typedef struct {
    int    heard;                        /* 0 = no probe this round                                            */
    int    active, carriers;
    int    has_snr, has_isi, has_ppm;
    double snr_db, isi_db;
    double clock_ppm;                    /* the sender's sample clock against the receiver's, hsp_clock_ppm    */
} lc_probe;

typedef struct {
    char     name[16];                   /* "rx", "tx", or the simulator's "a_to_b"                            */
    int      n;                          /* rounds                                                             */
    lc_probe p[LC_MAX_ROUNDS];
    int      sent, got;                  /* DATA frames; sent < 0 = the peer's report never arrived            */
    int      ok;
    int      nwhy;
    char     why[6][300];
} lc_dir;

typedef struct {
    int    n_fft, fs;
    double cp_ratio, secs;
    int    ndir;
    lc_dir dir[2];
    int    nnotes;
    char   notes[LC_MAX_NOTES][120];
    int    native[4];                    /* device native rates in Hz, 0 unknown: our RX, our TX, the peer's RX, TX */
} lc_result;

void lc_judge(lc_dir *d);
int  lc_ok(const lc_result *r);
/* rows as "key=value\n" lines appended to out; returns the length, or -1 when cap is too small */
int  lc_rows(const lc_result *r, const char *prefix, char *out, int cap);
int  lc_summary_rows(const lc_result *r, int n, const char *prefix, char *out, int cap);
/* one DATA frame payload of nbytes for round rnd, frame i; returns its length */
int  lc_frame(int rnd, int i, int nbytes, unsigned char *out);
int  lc_frame_parse(const unsigned char *d, int n, int *rnd, int *i);       /* 1 = a calibration frame        */
/* native: this host's RX and TX device rates in Hz, 0 unknown; the parse fills the peer's, 0 when it sent none */
int  lc_report(int rnd, int got, int sent, const lc_probe *p, const int native[2], char *out, int cap);
int  lc_report_parse(const unsigned char *d, int n, int *rnd, int *got, int *sent, lc_probe *p, int native[2]);
#endif
