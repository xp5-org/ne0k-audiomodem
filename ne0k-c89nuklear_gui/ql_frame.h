/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ql_frame.h -- the Qt app's OFDM data frame (OfdmLink data plane codec), C89.
 *
 * Port of modemgui/engine/ofdm_link.py + audiotestserver/tests/OFDM/ofdm_handshake.py:
 *   pack_frame / unpack_frame   [src<<4|dst][seq][ack][len][crc16(head+data) u16 BE][data]   (HDR 6)
 *   hs_data_cfg                 hs_cfg geometry (n_fft, cp, pilot, the snapped band) with chunk_bytes; the
 *                               build_config defaults for the rest (ecc 16, seq 2, taper 2 ms, gap 20 ms, sync 32)
 *   data_bat                    bytes_to_bat of the negotiated RAW wire table onto n_data_carriers
 *   make_data_audio             AdaptiveModulator(cfg, bat).encode_bytes(body) (ofdm_mod_encode), RAW level:
 *                               the caller levels it with scale_hs_tx (hsm_scale_tx, is_probe 0)
 *   decode_samples              AdaptiveDemodulator: one pass, SC threshold 0.25, SC_NCC_MIN guard, matched-filter
 *                               refinement (ofdm_sync_find), _decode_frame (ofdm_dem_frame + RS), chunks by
 *                               sequence number, the first copy of a number kept
 *   _frame_from                 the chunk numbers must be exactly 0..k-1, then unpack_frame on their concatenation
 * The C cores (ofdm_mod / ofdm_sync / ofdm_dem / ofdm_frame) are each graded against ofdm_modem by the OFDM/c
 * regressions; regress/ql_frame_regress.py grades this composition against make_data_audio / decode_samples.
 */
#ifndef NE0K_QL_FRAME_H
#define NE0K_QL_FRAME_H

#define QLF_HDR       6
#define QLF_MAX_DATA  255
#define QLF_MAX_STATS 64                 /* frames demodulated per capture */

typedef struct {
    int    fs, n_fft, pilot_spacing, chunk_bytes;
    double cp_ratio, f_lo, f_hi;         /* the snapped band */
} qlf_cfg;

typedef struct {
    int    n_stats;                      /* frames that decoded (duplicates included), as len(stats)          */
    int    n_chunks;                     /* distinct sequence numbers                                          */
    int    contiguous;                   /* chunk numbers are exactly 0..n_chunks-1 (_frame_from's test)       */
    double evm_pct;                      /* mean evm_pct over stats                                            */
    long   first_start, last_start;      /* frame_start of the first / last decoded frame, -1 when none        */
    int    body_len;                     /* n_chunks * chunk_bytes when contiguous                              */
    unsigned char body[QLF_MAX_STATS * 256];
} qlf_rx;

/* Per data carrier quality of one decode (the reference's AdaptiveDemodulator.frame_quality, reduced to what the
 * p2p link's table grader (hs_link.c, Qt linktable.py) reads): err / ref = sum over a frame's data symbols of
 * |eq - decision|^2 / |decision|^2 per data carrier (0 on a 0-bit carrier).
 *   decoded frames  the LAST QLFQ_KEEP of them in decode order (ok_err[i], ok_ref[i], i < n_ok_kept, oldest first),
 *                   n_ok in all, and the RS headroom of each (ecc_headroom_pct, rounded to 0.1 as the reference)
 *   no frame        the failed candidate whose median carrier SNR over the table's live carriers is best */
#define QLFQ_KEEP 4
typedef struct {
    int    n;                                        /* data carriers                                      */
    int    n_ok, n_ok_kept;
    double min_headroom, ok_head[QLF_MAX_STATS];    /* RS headroom % of every decoded frame, n_ok of them  */
    double ok_err[QLFQ_KEEP][4096], ok_ref[QLFQ_KEEP][4096];
    int    have_fail;
    double fail_err[4096], fail_ref[4096];
} qlf_q;

typedef struct qlf qlf;

/* tx_raw / rx_raw: the negotiated RAW wire tables (my_tx_bat / peer_tx_bat). NULL rx_raw = TX only. */
qlf *qlf_new(const qlf_cfg *c, const unsigned char *tx_raw, int tx_len, const unsigned char *rx_raw, int rx_len,
             char *err, int errlen);
void qlf_free(qlf *q);
int  qlf_n_data(const qlf *q);
int  qlf_tx_carriers(const qlf *q);
int  qlf_rx_carriers(const qlf *q);

unsigned qlf_crc16(const unsigned char *d, int n);
/* pack_frame: writes QLF_HDR + n bytes; -1 on bad arguments (n > 255, ids over 4 bits) */
int  qlf_pack(int src, int dst, int seq, int ack, const unsigned char *data, int n, unsigned char *out);
/* unpack_frame: 1 and the fields, 0 when short or the CRC fails */
int  qlf_unpack(const unsigned char *raw, int len, int *src, int *dst, int *seq, int *ack,
                const unsigned char **data, int *n);

long qlf_tx_len(const qlf *q, int body_len);                         /* make_data_audio's length              */
long qlf_tx(qlf *q, const unsigned char *body, int blen, double *out, long cap);   /* RAW (unscaled)         */
long qlf_rx_frame_samples(const qlf *q);                            /* one RX OFDM frame, no gap              */
/* decode_samples over x[0..n); returns n_stats, or -1 on bad arguments */
int  qlf_decode(qlf *q, const double *x, long n, qlf_rx *r);
/* the same, filling *qq (NULL = qlf_decode) */
int  qlf_decode_q(qlf *q, const double *x, long n, qlf_rx *r, qlf_q *qq);
const int *qlf_rx_bat(const qlf *q);                                /* the peer TX table, n_data entries     */
const int *qlf_tx_bat(const qlf *q);                                /* ours, n_data_tx entries                */

/* ---- full duplex (OfdmLink mode full): the stream data plane ----
 * qlf_new_bat      the two directions on their own geometry (fdd: our sub-band for TX, the far one for RX; ec: the
 *                  same band) from int tables (data_bat / _sub_bat), n_data entries each
 * qlf_tx_ex        make_data_audio(.., seq0=cseq, gap=False): one stream chunk numbered seq0, no silence around it
 * qlf_rx_frame_len one chunk of the peer's at its table (_ec_chunk_audio(bat=rx, band=rx) for _ec_fill)
 * qlf_decode_list  decode_samples as a list: every frame that decoded (duplicates included, in start order), its
 *                  refined start, 16-bit chunk counter, chunk and EVM; qq as qlf_decode_q
 * qlf_decode_at    _ec_fill's demodulation at a known place: _sc_match (ofdm_sync_refine) then _decode_frame */
typedef struct {
    long   start;
    int    seq;
    double evm_pct;
    unsigned char chunk[256];
} qlf_frm;
qlf *qlf_new_bat(const qlf_cfg *tx_c, const int *tx_bat, const qlf_cfg *rx_c, const int *rx_bat, char *err, int errlen);
int  qlf_n_data_tx(const qlf *q);
long qlf_tx_len_ex(const qlf *q, int body_len, int gap);
long qlf_tx_ex(qlf *q, const unsigned char *body, int blen, unsigned long seq0, int gap, double *out, long cap);
long qlf_rx_frame_len(const qlf *q, int gap);
int  qlf_decode_list(qlf *q, const double *x, long n, qlf_frm *out, int max, qlf_q *qq);
int  qlf_decode_at(qlf *q, const double *x, long n, int d, qlf_frm *f);

#endif
