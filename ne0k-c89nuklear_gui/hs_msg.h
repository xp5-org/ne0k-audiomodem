/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_msg.h -- the Qt handshake's messages on RobustLink, C89.
 *
 * Port of ofdm_handshake.py, function for function:
 *   pack_msg / unpack_msg     [type][proof u16 BE][crc16(body) u16 BE][body]; unpack accepts the
 *                             _MSG_NAMES types (1..13) with a matching body CRC, like Python
 *   hs_msg_cfg                HS_BAND + the OFDM page overrides, n_fft forced to HS_MSG_NFFT (1024)
 *   geometry_step_cap         ladder ceiling from carriers-per-group and CP seconds against HS_BAND
 *   bootstrap_groups          G for a sender with no tx table (step 2, geometry-capped)
 *   fast_groups_for           G from the sender's own RAW tx table (live carriers per interleaved group
 *                             >= 6, ladder 1/2/4/8, geometry-capped)
 *   make_msg_audio            G = 1 for HS_RL_ALWAYS_ROBUST {4,6,7,8,9,13}, else fast_groups_for when the
 *                             table is known, else bootstrap_groups; RobustLink(ecc 10) .encode with
 *                             the class defaults (n_lead 22, fec rs).  Unscaled, as Python returns it.
 *   try_decode_msg (one rate) RobustLink.decode acq="strong": sign-matched scan over the 40 strongest
 *                             carriers, gate 0.60, the earliest 3 hit clusters, fine search +-step in
 *                             steps of 4, at each lock every G of the ladder (1,2,4,8; just 1 when
 *                             fast_ok is 0), track resync, mrc white; then unpack_msg.
 *   scale_hs_tx               probe peak = amplitude; anything else RMS-matched to the probe, peak
 *                             clamped at 0.9.
 *   ident_body / ident_call   MSG_IDENT = 13, the ham station ID: body = the callsign, 1..12 of A-Z 0-9 / -
 * The receive side runs at fs / D with n_fft / D through hs_dec.h, D from hsd_pick: the same carriers on the same
 * symbol times, every FFT D times shorter.  The fine search keeps its time step, 4 samples at 48 kHz.  Starts and
 * acquisition steps are reported in full-rate samples.
 * NOT ported: the 44.1 kHz trial of try_decode_msg; c89 runs 48 kHz only.
 */
#ifndef NE0K_HS_MSG_H
#define NE0K_HS_MSG_H

#define HSM_ECC        10
#define HSM_N_LEAD     22
#define HSM_MSG_NFFT   1024
#define HSM_MAX_MSG    245      /* one RS block (255 - ecc): reedsolo chunks longer payloads */
#define HSM_MSG_IDENT  13       /* MSG_IDENT: ham station ID, always G = 1 */
#define HSM_IDENT_MAX  12       /* IDENT_MAX_CALL */
#define HSM_MSG_RLDATA 14       /* c89 only: an arq link frame carried as a RobustLink message, ofdm.rate_cap robustlink */
#define HSM_MSG_MDATA  15       /* c89 only: a frame of the mesh broadcast plane, mesh.c */

typedef struct {
    int    fs, pilot_spacing;
    double cp_ratio, f_lo, f_hi;      /* the handshake geometry (n_fft is HSM_MSG_NFFT regardless) */
    int    robust_only;               /* 1: every message at G = 1, the ladder's most robust step, for ofdm.rate_cap robustlink */
} hsm_cfg;

typedef struct {
    int    mtype, len, groups, n_sym, cluster;
    unsigned proof;
    long   start;                     /* preamble start in the capture                               */
    double coherence, evm_pct;
} hsm_rx_info;

typedef struct hsm hsm;

unsigned hsm_crc16(const unsigned char *d, int n);                      /* CRC-16/CCITT-FALSE */
int  hsm_pack(int mtype, unsigned proof, const unsigned char *body, int blen, unsigned char *out, int cap);
/* 0 ok (body points into msg), -1 malformed / unknown type / body CRC mismatch */
int  hsm_unpack(const unsigned char *msg, int len, int *mtype, unsigned *proof, const unsigned char **body, int *blen);

void hsm_defaults(hsm_cfg *c);        /* HS_BAND at 48 kHz: cp 0.25, 400-4000 Hz, pilot 8 */
hsm *hsm_new(const hsm_cfg *c, long max_capture, char *err, int errlen);   /* hsm_new_dec at HSD_MAX_D */
/* dmax caps the receive decimation; 1 receives at fs */
hsm *hsm_new_dec(const hsm_cfg *c, long max_capture, int dmax, char *err, int errlen);
int  hsm_rx_decim(const hsm *m);      /* the D the receiver runs at */
void hsm_free(hsm *m);
int  hsm_n_occupied(const hsm *m);
int  hsm_step_cap(const hsm *m);                                        /* index into 1,2,4,8,16,32 */
int  hsm_bootstrap_groups(const hsm *m);
int  hsm_fast_groups(const hsm *m, const unsigned char *bat_raw, int len);
/* make_msg_audio's choice; bat_raw = the sender's own RAW tx table, or NULL / 0 before it knows it */
int  hsm_groups_for(const hsm *m, int mtype, const unsigned char *bat_raw, int len);
long hsm_tx_len(hsm *m, int msg_len, int groups);
long hsm_tx_build(hsm *m, const unsigned char *msg, int len, int groups, double *out, long cap);
/* the newest max_capture samples of cap are searched; returns the message length (>= 5, out holds the
   packed message, unpack_msg already passed) or 0 */
int  hsm_rx(hsm *m, const double *cap, long n, int fast_ok, unsigned char *out, int out_cap, hsm_rx_info *inf);
/* hsm_rx on a capture that grows: org is the stream index of cap[0].  When the last hsm_rx_at had an org on the same
   acquisition grid, at or before this one, the candidates it scanned keep their metric and only the new audio is
   scanned; the result is hsm_rx's.  org < 0 is hsm_rx.  hsm_rx and hsm_find forget the kept scan. */
int  hsm_rx_at(hsm *m, const double *cap, long n, long org, int fast_ok, unsigned char *out, int out_cap,
               hsm_rx_info *inf);

/* the receive tier below hsm_rx: the acquisition scan alone, no payload walk.  Preamble starts in cap[0..n), at the
   coarse step, one per 2-symbol cluster over the gate, oldest first; at most max.  The newest max_capture samples
   are searched when n is longer.  hsm_find_len: the least capture one preamble needs to be found whole.
   hsm_lead_len: the lead-in the transmitter plays before the preamble, hsm_tx_len counts it */
int  hsm_find(hsm *m, const double *cap, long n, long *starts, int max);
long hsm_acq_step(const hsm *m);                                   /* the acquisition grid, in samples */
long hsm_find_len(const hsm *m);
long hsm_lead_len(const hsm *m);

/* the light tier of a shared message receiver, mesh.c and hub.c with ofdm.power_save off: hsm_find over a sample ring,
   each start found decoded once short_air has passed after its lead-in, quietly, then once max_air has.
   hsm_gf_scan searches the ring since the last search, one find length of overlap, at most every fs / 10 samples.
   hsm_gf_due: 1 and the capture [*a, *b) of the next decode due, *k its start, *last the start's final try; 0 none.
   hsm_gf_retire: start k decoded to a message ending at sample e; every start before e is retired.
   hsm_gf_busy: a start waiting for its decode, or a decoded message still on the air */
#define HSM_GF_MAX 32
typedef struct {
    long st[HSM_GF_MAX], scanned, on_air_until;
    int  tries[HSM_GF_MAX], n;
} hsm_gf;
void hsm_gf_reset(hsm_gf *g);
void hsm_gf_scan(hsm *m, hsm_gf *g, const float *ring, long keep, long n, double *lin, long lin_cap);
int  hsm_gf_due(hsm *m, hsm_gf *g, long n, long short_air, long max_air, long *a, long *b, int *k, int *last);
void hsm_gf_retire(hsm_gf *g, int k, long e);
int  hsm_gf_busy(const hsm_gf *g, long n);

/* ident_body: call trimmed and upper-cased into out[HSM_IDENT_MAX]; its length, or -1 (empty, too long, a character
   outside A-Z 0-9 / -).  ident_call: the callsign of a MSG_IDENT body into call[HSM_IDENT_MAX + 1]; 0, or -1 */
int  hsm_ident_body(const char *call, unsigned char *out);
int  hsm_ident_call(const unsigned char *body, int len, char *call);

double hsm_rms_peak_ratio(const double *a, long n);                    /* probe_rms_ratio of the probe audio */
/* scales a[] in place; returns the scale (0 for silence) and sets *clamped when the 0.9 peak clamp bit */
double hsm_scale_tx(double *a, long n, double amplitude, double probe_ratio, int is_probe, int *clamped);

#endif
