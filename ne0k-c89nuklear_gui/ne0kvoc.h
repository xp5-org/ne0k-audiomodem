/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ne0kvoc.h -- the ne0k speech vocoder, C89: the port of vocoder_feasibility/ne0kvoc.py, whose docstring is the spec.
 *
 * 8 kHz speech, 20 ms frames of 160 samples analysed over 240, 10 LSPs per frame.  A group is 40 ms, two frames: the
 * second frame's LSP vector as 1, 2 or 3 stage indices, a 7 bit pitch index of the group's voiced lags, voicing of
 * both frames, a 4 bit gain index each.  A superframe is a sync byte 0xA8 + mode, then 8 groups packed MSB first:
 * 29, 37 or 48 bytes of payload for 700b, 900b and 1200b, one every 320 ms.
 *
 * The codebook file, ne0k_vq_v1.bin, is read once by nvc_book_load; the encoder and decoder hold no heap of their
 * own.  Both stream: nvc_enc_push takes samples as they come and returns each superframe once its 16 frames are
 * complete; nvc_enc_flush pads with zeros to a whole superframe, as the reference pads a file.  nvc_dec_push takes the
 * bytes as they arrive and returns samples, holding the last half frame back until the next frame's gain is known;
 * nvc_dec_flush plays it out at the last gain.  Streaming and the reference's whole-file calls give the same output.
 */
#ifndef NE0KVOC_H
#define NE0KVOC_H

#define NVC_FS        8000
#define NVC_HOP       160
#define NVC_WIN       240
#define NVC_ORDER     10
#define NVC_GROUP     2
#define NVC_SUPER     8
#define NVC_FRAMES    16             /* frames per superframe                                                     */
#define NVC_SF_SAMPLES (NVC_FRAMES * NVC_HOP)
#define NVC_SYNC      0xA8
#define NVC_MAX_SF    64             /* bytes of the longest superframe, sync byte included                        */
#define NVC_MAX_MBEST 16

typedef struct {
    double preemph, gain_lo, gain_hi, min_gap;
    int    lag_min, lag_max, pitch_bits, gain_bits, mbest, ncb;
    int    bits[4];
    short *cb[4];                    /* 2^bits rows of NVC_ORDER LSPs, radians Q13                                  */
    short *data;
} nvc_book;

int  nvc_book_load(nvc_book *b, const char *path, char *err, int cap);   /* 0 ok, -1 and why */
void nvc_book_free(nvc_book *b);
int  nvc_mode_num(const char *name);                  /* 700b 0, 900b 1, 1200b 2, else -1                    */
const char *nvc_mode_name(int mode);
int  nvc_payload_bytes(const nvc_book *b, int mode);
int  nvc_sf_bytes(const nvc_book *b, int mode);       /* with the sync byte                                  */

typedef struct {
    const nvc_book *b;
    int    mode;
    double x[NVC_SF_SAMPLES + NVC_WIN];   /* raw input not yet analysed, from the next frame's start            */
    double xe_prev;                        /* the last raw sample before x[0], for the pre-emphasis               */
    long   nx, total;                      /* samples held, samples pushed since init                             */
    long   frames;                         /* frames analysed since init                                          */
    double lsp[NVC_FRAMES][NVC_ORDER], gain[NVC_FRAMES];
    int    lag[NVC_FRAMES], voiced[NVC_FRAMES], nf;
} nvc_enc;

void nvc_enc_init(nvc_enc *e, const nvc_book *b, int mode);
/* append n samples in -1..1; superframes completed are written to out: their byte count, or -1 when cap is short */
int  nvc_enc_push(nvc_enc *e, const double *x, long n, unsigned char *out, int cap);
/* the end of the input: zeros up to a whole superframe, as pad_input; the bytes written */
int  nvc_enc_flush(nvc_enc *e, unsigned char *out, int cap);

typedef struct {
    const nvc_book *b;
    int    mode, fixed;                    /* -1 until a sync byte is read; fixed: the mode never changes         */
    unsigned char in[NVC_MAX_SF * 2];
    int    nin;
    long   skipped;                        /* bytes passed over while looking for a sync byte                     */
    /* fields_to_frames */
    double prev[NVC_ORDER];
    int    have_prev;
    double last_vec[NVC_ORDER], last_db[2];
    int    last_lag, last_vo[2], have_last, nlost;
    /* synth */
    double mem[NVC_ORDER], zprev;
    int    phase;
    unsigned long noise;
    double hold[NVC_HOP / 2], g_hold;      /* the last frame's second half, waiting for the next frame's gain     */
    int    have_hold;
    long   frames;
} nvc_dec;

void nvc_dec_init(nvc_dec *d, const nvc_book *b, int mode);   /* mode -1: taken from the first sync byte */
/* bytes in, samples out: at most cap, which NVC_SF_SAMPLES * 2 always covers for one superframe's bytes */
long nvc_dec_push(nvc_dec *d, const unsigned char *data, int n, double *out, long cap);
/* one superframe that never arrived: repeat_fade, or silence when silence is set; nothing before the first good one */
long nvc_dec_lost(nvc_dec *d, int silence, double *out, long cap);
long nvc_dec_flush(nvc_dec *d, double *out, long cap);       /* the held half frame at the last gain */

#endif
