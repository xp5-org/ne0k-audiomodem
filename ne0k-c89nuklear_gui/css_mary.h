/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* css_mary.h -- M-ary chirp spread spectrum: several bits per chirp, C89.
 *
 * The binary CSS modem sends one bit per chirp, an up or a down sweep.  Here every data chirp is one up sweep started
 * at one of M = 2^bits points of the sweep, a cyclic shift, so it carries bits bits.  The receiver multiplies a chirp
 * by the conjugate base sweep and takes one FFT: a shift becomes one frequency bin, and the chirp's whole energy lands
 * in that bin, so the gain over the noise is the same as one binary chirp's while it carries bits times the data.
 *
 * Signal, in the band f_min .. f_max around fc, the band's centre; B' = N / T is the swept width, N = floor(B * T)
 * whole bins inside the configured band, T the symbol length:
 *
 *   lead     2 symbols of silence
 *   preamble pre up chirps at shift 0: the receiver sums pre - 2 symbol spectra to find a station below the noise
 *   sync     2 down chirps: with the up chirps they part the frequency offset from the timing, so an SSB tuning error
 *            or an SDR's LO offset of up to a quarter of the receiver's rate is measured and taken out
 *   header   8 bytes: the packet length, 9 bits, a 7-bit check and 6 Reed-Solomon parity bytes, whitened
 *   payload  the packet, its CRC-16 or CRC-32 and Reed-Solomon parity of rs_t per 255-byte block, whitened
 *   tail     2 symbols of silence
 *
 * Bytes go to chirps most significant bit first, bits per chirp, the last chirp padded with zero bits.  One packet is
 * one frame: the preamble is sent once per packet, not once per chunk.  Phase runs on across the whole transmission;
 * a raised-cosine taper of taper_cyc cycles shapes its first and last chirp only.
 *
 * The receiver works in complex baseband at fs / D, D a whole divisor of the samples per symbol with fs / D at least
 * 1.5 B', so the same code takes mono audio, the real part of an I/Q stream, or the complex I/Q stream itself.  Each
 * data chirp is read at the timing and frequency offset the sync measured, and every decision trims the offset by a
 * tenth of the peak's distance from its bin, which follows a slow frequency drift.
 *
 * Clock: a data chirp splits at its wrap into two tones, and the phase between them turns once per Ns / N receiver
 * samples of timing error.  Every confident decision feeds that phase to a second-order loop: its phase term trims the
 * timing, its rate term is the sender's sample-clock drift.  The loop starts from the rate the preamble shows, the
 * slope of its chirps' tones, when that stands well clear of its own scatter; else from the rate the last packet
 * ended with, so the receiver stays near the clock of whoever sent last.
 *
 * Effort, escalated only when the cheaper reading fails:
 *   tier 1   the fast sync: summed spectra, up against down tones, every pairing scored, the best few read in turn;
 *            sender offsets beyond max_cfo are not considered, which keeps it off the up chirps' time-frequency ridge
 *   tier 2   rescan: the preamble's up and down chirps regenerated and correlated with the kept history around the
 *            detection, timing and offset from the two correlation peaks; then the header again
 *   tier 3   room read: the room's response measured on this packet's own preamble, tap by tap over a quarter symbol
 *            either side, each tap shrunk by the noise measured in it; every chirp then read through the room's
 *            matched filter, so all the echo energy counts for the chirp that made it.  Confident decisions keep
 *            refining the response through the packet, so a room that changes, or a device moved, is followed.  A
 *            header that fails at tier 2 and a payload that fails Reed-Solomon or its CRC are read again this way, and
 *            a payload that still fails once more with the response its own chirps refined
 *   last     a header that fails every tier is read again 1 and 2 chirps early and late: a sync can be whole chirps
 *            out with every chirp read right
 * Reed-Solomon tries plain decoding first, then erases the bytes whose chirps had the least margin, best tone over the
 * next, keeping 2 parity bytes per block to check the result.
 * The receiver keeps the packet's history from its preamble on while it may still escalate.
 *
 * Every station must use the same band, symbol length, bits, preamble, CRC and Reed-Solomon t. */
#ifndef CSS_MARY_H
#define CSS_MARY_H
#include <stddef.h>

#define CMY_LEAD 2
#define CMY_TAIL 2
#define CMY_NSYNC 2
#define CMY_HDR_BYTES 8
#define CMY_MAX_PKT 511

typedef struct {
    int    fs;                 /* the device rate, Hz */
    double f_min, f_max, dur;  /* band, Hz; symbol length, s */
    int    bits;               /* bits per chirp, 1 .. 12; lowered to what N bins hold */
    int    pre;                /* preamble up chirps, 4 .. 64 */
    int    rs_t;               /* Reed-Solomon bytes corrected per 255-byte block, 0 none, up to 32 */
    int    crc;                /* 2: CRC-16, 4: CRC-32 */
    double taper_cyc;          /* raised-cosine taper of the first and last chirp, cycles of f_max */
    double max_cfo;            /* receiver: the widest sender offset its sync considers, Hz; 0 = a quarter of the receiver rate */
    int    effort;             /* receiver: 1 fast sync only, 2 and the rescan, 3 and the room fit */
} cmy_cfg;

typedef struct {
    int    sps;                /* device samples per symbol */
    int    D;                  /* device samples per receiver sample */
    int    Ns;                 /* receiver samples per symbol */
    int    N;                  /* whole bins the sweep spans */
    int    bits, M;            /* bits per chirp after the fit, M = 2^bits */
    double fs_d, T, bw, fc;    /* receiver rate, symbol length, swept width B', band centre */
} cmy_geom;

void cmy_defaults(cmy_cfg *c);
/* 0 ok; -1 when the band or the symbol cannot carry one bit, why says so.  A bits value the sweep cannot hold is
   lowered and why says so too, with 0 returned */
int  cmy_geometry(const cmy_cfg *c, cmy_geom *g, char *why, int cap);
int  cmy_chirps(const cmy_cfg *c, int n);           /* chirps on the air for an n-byte packet, sync and header in */
long cmy_tx_len(const cmy_cfg *c, int n);           /* device samples for an n-byte packet; < 0 on error */
/* the n-byte packet into re[cap], unit peak, and its quadrature into im when im is not 0: the analytic signal for an I/Q
   sink.  first_chirp: the device sample the first chirp starts at.  Returns cmy_tx_len, < 0 on error */
long cmy_tx_build(const cmy_cfg *c, const unsigned char *pkt, int n, float *re, float *im, long cap, long *first_chirp);

typedef struct {
    const unsigned char *data;
    int    n;
    double snr_db;             /* in-band SNR over B', from the data chirps' peaks against the bins around them */
    double cfo_hz;             /* the sender's frequency offset as the sync measured it, then tracked */
    long   at_end;             /* device sample the last chirp ended at, in samples pushed */
    int    rs_fixed;           /* bytes Reed-Solomon corrected */
    int    tier;               /* the effort that read it: 1, 2 or 3 */
    double clock_ppm;          /* the sender's sample clock against ours as the clock loop ended the packet, ppm, the sender fast positive */
} cmy_pkt;

typedef struct {
    void  *user;
    void (*on_pkt)(void *u, const cmy_pkt *p);
    void (*on_log)(void *u, const char *s);
} cmy_cb;

typedef struct cmy_rx cmy_rx;

cmy_rx *cmy_rx_new(const cmy_cfg *c, const cmy_cb *cb, char *err, int errlen);
void cmy_rx_free(cmy_rx *r);
/* n device samples; im 0: real audio, else complex I/Q */
void cmy_rx_push(cmy_rx *r, const float *re, const float *im, long n);
void cmy_rx_skip(cmy_rx *r, long n);                /* n samples never pushed: the timebase jumps, the search starts over */
void cmy_rx_flush(cmy_rx *r);                       /* end of the audio: silence after it, so a packet ending there finishes */
int  cmy_rx_busy(const cmy_rx *r);                  /* inside a packet, or the last preamble score above two thirds of the bar */
int  cmy_rx_open(const cmy_rx *r);                  /* inside a packet: sync found, its chirps still coming */
long cmy_rx_fed(const cmy_rx *r);                   /* device samples pushed or skipped */
double cmy_rx_frame_s(const cmy_rx *r, int n);      /* air time of an n-byte packet, s */

typedef struct {
    long   windows, detects, syncs, hdr_ok, hdr_fail, packets, crc_fail;
    double last_score, threshold, cfo_hz, snr_db;
    int    state;              /* 0 search, 1 sync, 2 header, 3 payload */
    size_t bytes;
    cmy_geom g;
    long   rs_fixed;           /* bytes Reed-Solomon corrected over every packet delivered */
    long   rescans, roomfits;  /* tier 2 readings found, tier 3 room fits made */
    int    tier;               /* the effort of the last packet delivered */
    double clock_ppm;          /* the clock loop's rate now: the sender's clock against ours, ppm, the sender fast positive */
} cmy_stats;
void cmy_rx_stats(const cmy_rx *r, cmy_stats *s);

#endif
