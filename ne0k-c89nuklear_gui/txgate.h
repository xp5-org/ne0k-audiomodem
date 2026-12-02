/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* txgate.h -- the ISM TX rules in C89: plan, TX gate, channel sense, and the ;rf: transmitter description.
 *
 * A port of ne0k-pyqt6-gui/modemgui/engine/txrules.py and the hint half of audio/rfhint.py, the same rules
 * and the same message texts, so the c89 node and the Qt app hold a transmitter to one table and say the same
 * thing about it.  regress/txgate_regress.py drives both with one script and compares them line for line.
 *
 *   plan     the sub-band holding the whole occupied channel and the first access alternative the station
 *            meets, or the reason none fits;
 *   gate     per burst: go, wait N s or refuse, from its own record of on-air time; a burst is buffers sent
 *            back to back, every limit is scaled by the margin, tail seconds count as on air;
 *   sense    the RX power history listen-before-talk reads; own transmissions never read clear.
 *
 * Nothing here takes a lock or reads a clock: the caller passes the time and keeps one thread on a gate.  aio.c
 * runs it under its ring lock, at the head of every declared TX frame. */
#ifndef TXGATE_H
#define TXGATE_H

#include <stdio.h>
#include "rfpage.h"

#define TXG_GO 0
#define TXG_WAIT 1
#define TXG_REFUSE 2
#define TXG_DEFAULT_MARGIN 0.95
#define TXG_MAXCH 512           /* channels in a hop or agility set */

/* nch, ch: the hop or agility set, centre frequencies; nch 0 = the one channel at centre_hz.  Hopping: one channel per
   hop_dwell slot in txg_hop_order(nch, hop_seed) order.  Agile, afa: one channel at a time, moved on when LBT reads
   it busy or its time is used up.  Nothing band-specific is here: the rules file says what a set must have. */
typedef struct {
    double centre_hz, bw_hz, eirp; int has_eirp, hopping, afa, can_sense;
    int nch; double ch[TXG_MAXCH]; double hop_dwell; unsigned long hop_seed;
} txg_station;
/* txrules.parse_channels: "f,f,..." with commas, slashes or spaces between, and start:step:count; the count, or -1 and the reason */
int txg_parse_channels(const char *text, double *out, int cap, char *err);
/* txrules.hop_order: Fisher-Yates over n driven by xorshift32 from seed */
void txg_hop_order(int n, unsigned long seed, int *out);

typedef struct {
    rfr_set rs;
    int has_sb;                  /* 0: a ruleset with no sub-bands, no limits */
    rfr_sub sb;
    rfr_access acc;
    txg_station st;
} txg_plan;

/* 0 and *out, else -1 and the txrules.RulesError text in err; access "" or 0 = the first that fits */
int txg_plan_make(const rfr_table *t, const char *region, const txg_station *st, const char *access, txg_plan *out, char *err);
void txg_describe(const txg_plan *p, char *out);
int txg_duty_cap(const txg_plan *p, double *frac, double *win_s);

typedef struct { double t0, t1, dbm; int own; } txg_blk;
typedef struct {
    double fs_dbm, keep_s, stale_s;
    txg_blk *h;
    int n, cap;
} txg_sense;
void txg_sense_init(txg_sense *s, double fs_dbm);
void txg_sense_free(txg_sense *s);
void txg_sense_feed(txg_sense *s, double dur_s, double power_dbfs, int own_tx, double now);
int txg_sense_clear(const txg_sense *s, double listen_s, double thr_dbm, double now, char *why);

typedef struct { int action; double wait_s; char reason[400]; int has_channel; double channel_hz; } txg_decision;
typedef void (*txg_event_fn)(void *user, const char *kind, const char *msg);

typedef struct {
    txg_plan plan;
    double margin, tail_s;
    txg_sense *sense;            /* 0: no channel sense on this connector */
    double (*clock)(void *user);
    txg_event_fn on_event;
    void *user;
    double *t0, *t1;             /* on-air intervals, oldest first; the open burst is the last one */
    int nair, capair, burst;     /* burst: 1 while one is open */
    double last_end, last_len;
    int have_listen;
    double listen;
    char last_msg[500], last_key[500];
    int have_hold;
    double hold_dur, hold_until;
    char hold_why[200];
    long refused;
    double held_s;
    int waiting;
    double wait_since;
    int nwin;
    double win_s[2], win_cap[2];
    char win_label[2][80];
    double keep;
    int has_max_burst;
    double max_burst;
    unsigned long rng;
    int forced;                  /* a test set the next random listen draw */
    double forced_draw;
    int *ch;                     /* the channel index of each on-air interval */
    int hop, agile, per_ch, cur, nch;   /* cur: the agile channel in use */
    int order[TXG_MAXCH];
    double chz[TXG_MAXCH], dwell;
    long moves;
} txg_gate;

/* 0, else -1 with err: the margin must be in (0, 1] */
int txg_gate_init(txg_gate *g, const txg_plan *p, double margin, double tail_s, txg_sense *sense, char *err);
void txg_gate_free(txg_gate *g);
txg_decision txg_request(txg_gate *g, double dur, double now);
void txg_begin(txg_gate *g, double now);
void txg_on_air(txg_gate *g, double t0, double dur_s);
void txg_end_burst(txg_gate *g);
int txg_extend(txg_gate *g, double total, double now);
int txg_next_allowed(txg_gate *g, double dur, double now, double *wait);   /* 0 = never */
/* TxGate.hold_s: what a scheduler asks before it keys a burst of dur s.  1 and *wait, 0 = go now; 0 = refused
   outright, the reason in why[200].  Timing limits only: LBT is answered per block by txg_request. */
int txg_hold(txg_gate *g, double dur, double now, double *wait, char *why);
void txg_status(txg_gate *g, double now, char *out, int cap);
int txg_unlimited(const txg_gate *g);
/* where a same-board receiver listens now: 1 and *hz on a hopping or agile station, 0 for one channel */
int txg_rx_channel(const txg_gate *g, double now, double *hz);

/* What a transmitter puts on air, from ;rf: keys: rfhint.hint_from.  iq: the session's samples are complex. */
typedef struct {
    double centre_hz, bw_hz, eirp, fs_dbm, tail_s, margin;
    int has_eirp, has_fs, has_margin, hopping, afa;
    char region[65], access[65];
    char channels[600];          /* the channels parameter as written; txg_parse_channels reads it */
    double hop_dwell;
    unsigned long hop_seed;
} txg_hint;
int txg_hint_from(const rfp_file *f, const char *text, int iq, double rate, const char *where, txg_hint *h, char *err);
/* "addr;rf:keys" -> base and keys; 0 when the address has no suffix */
int txg_split(const char *addr, char *base, int bcap, char *keys, int kcap);

/* --txgate-script: the commands regress/txgate_regress.py sends both gates, one reply line each */
int txg_script(FILE *in, FILE *out);

#endif
