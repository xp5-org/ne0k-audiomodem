/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dspbench.h -- Help > Calibrate's loopback benchmark, C89: how fast each DSP of this program runs on this CPU and FPU.
 *
 * Every test makes its own signal, adds noise and decodes it again in memory, with no sound card or radio:
 *   FPU       multiply-add MFLOPS, 1024 point FFTs a second and libm calls a second
 *   OFDM      the Simple modem's probe, BAT and frame loopback, bench.c's rk_bench
 *   Link      the p2p link's frames, idle sync search and handshake receivers, rk_link_bench
 *   CSS       the chirp encoder and the css_pll receiver, bench_css.c's rk_css_bench: css_bench_tab.h's fixed plan,
 *             one 1-byte frame at 0.3 s symbols and 12 kHz, the least audio that runs the whole receiver
 *   OFDM I/Q  the Complex modem's frames at the I/Q rate, frame start known, so the sync search is not counted
 *   I/Q max   the same at the Complex modem's most: 1024-QAM on every carrier, a 1 MHz band at 1.25 Msps, FFT 1024,
 *             cyclic prefix 1/8, a pilot every 16 carriers, the rate 3/4 inner code, 40 dB SNR
 *   RobustLink  repetition BPSK with MRC at the station's rl.* settings, 32 B frames at -6 dB SNR into the live
 *             receiver's continuous scan and walk, rl_live.c
 *   CSS deep  the live CSS receiver, css_live.c's multi-tier matched filter, at the station's css.* settings, with
 *             one symbol a frame wiped by an impulse so the CRC fails: the tier 3 rescans and tier 4 passes that
 *             bring the frames back, their average and their worst second of CPU
 *   RS255     Reed-Solomon encode and decode with byte errors in every block
 *   Vocoder   ne0kvoc encode and decode of a voiced test tone, when the codebook is loaded
 *   Bond 1-way  Settings > Link bond at the station's bond.* settings: datagrams into one node's UDP port, two TX
 *             legs to the far node's two RX legs, its messages out of its UDP port to a reader that checks each one;
 *             the legs are ideal in-memory queues, so this is the UDP ports and bond.c alone, both nodes on one core
 *   Bond 2-way  the same with one leg each way and both nodes sending at once, Rx&Tx -> Tx&Rx; with bond.arq the
 *             reverse leg carries the receiver's status
 * Load is the CPU time one second of signal takes, on one core: under 100 % keeps up in real time.
 *
 * db_start forks a child that runs the tests one after the other and sends its lines back on a pipe, so the window
 * keeps drawing and Stop kills it; a test that faults the FPU ends the child, not the program.  db_poll reads the pipe
 * and must be called from the main loop. */
#ifndef NE0K_DSPBENCH_H
#define NE0K_DSPBENCH_H

#include "ne0kvoc.h"
#include "rl_live.h"
#include "css_live.h"

#define DB_FPU   0
#define DB_OFDM  1
#define DB_LINK  2
#define DB_CSS   3
#define DB_IQ    4
#define DB_RS    5
#define DB_VOC   6
#define DB_IQMAX 7
#define DB_RL    8
#define DB_CSSDEEP 9
#define DB_BOND  10
#define DB_BONDBI 11
#define DB_NTEST 12
#define DB_ALL   0xFFFu

#define DB_IDLE 0                      /* row states */
#define DB_WAIT 1
#define DB_RUN  2
#define DB_PASS 3
#define DB_FAIL 4
#define DB_SKIP 5
#define DB_STOP 6

typedef struct {
    int    fs;                         /* the Simple modem: output.sample_rate, ofdm.* */
    double lo, hi;
    int    nfft, pilot, chunk;
    int    iq_fs;                      /* the Complex modem's I/Q rate */
    int    voc_mode;                   /* nvc_mode_num of voice.mode */
    const nvc_book *book;              /* 0: the vocoder test is skipped */
    rll_cfg rl;                        /* RobustLink: rl.*, at fs */
    csl_cfg css;                       /* the live CSS modem: css.*, at fs */
    int    bond_spread, bond_seg, bond_arq;   /* Settings > Link bond: bond.spread as BOND_*, bond.seg_bytes, 0 auto */
    int    bond_txq, bond_rxq, bond_max;      /* bond.tx_queue_msgs, bond.rx_msgs, bond.max_msg_bytes; 0 the default */
} db_params;

typedef struct {
    int    state;
    double load;                       /* CPU seconds per second of signal, -1 when the test has none */
    double peak;                       /* the worst second of signal, 0 when the test does not measure it */
    double val;                        /* FPU MFLOPS, RS255 MB/s decoded, the modems' net bit/s; 0 none */
    double secs;                       /* wall time of the test */
    char   detail[120];
} db_row;

const char *db_name(int t);
const char *db_state_name(int s);      /* "", "waiting", "running", "pass", "FAIL", "skipped", "stopped" */
/* the settings test t runs at under p, one short line for the Settings column; s holds 64 */
void db_cfg(int t, const db_params *p, char *s);

/* run test t in this process, every line through out; the last line is the summary, "#S t state load val detail" */
void db_run(int t, const db_params *p, void (*out)(const char *));

/* 0 started, -1 already running or no fork/pipe: err says why */
int  db_start(const db_params *p, unsigned mask, char *err, int errlen);
void db_stop(void);
/* reads what the child sent; 1 when the run ended in this call */
int  db_poll(void);
int  db_busy(void);
const db_row *db_rows(void);           /* DB_NTEST rows */
int  db_nlog(void);                    /* the child's lines, oldest first, the newest DB_NLOG kept */
const char *db_log(int i);
void db_note(const char *l);           /* one line into the same log: Help > Calibrate's Station table writes there */
double db_started(void);               /* time() of the last start, 0 never */
const db_params *db_last(void);        /* the settings of the last start, 0 never */

#define DB_NLOG 200

#endif
