/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* mel.h -- the Qt app's carrier-schedule OFDM (modemgui/engine/carrier_schedule.py), C89.
 *
 * A carrier score is a list of steps, each a set of MIDI notes held for a number of beats, score JSON:
 * {"bpm": 120, "steps": [{"notes": [midi, ...], "beats": 0.5}, ...]}, as carrier_schedule_score.py writes it.
 * An arq DATA frame plays as one phrase frame, mel_phrase_tx below: the steps follow one another symbol by
 * symbol.  The window path, ofdm.tx_window_chunks, still sends one chunk per step with mel_chunk.
 * Either way a step's bit table is cut down to the
 * carriers consonant with that step's notes until they carry schedule_step_carriers typical carriers' bits per
 * symbol (CarrierScore._mask_of), and those carriers go out schedule_boost_db over the pilots, CE and SYNC boosted on
 * the same carriers (CarrierScore.audio's _Boosted).  The receiver holds the peer's score (schedule_rx) and decodes
 * chunk k of a frame with step start + k (_PhraseDem): start is the step after the last new frame it took, then the
 * step that frame began on (a resend), then the full table.
 *   mel_load       load_score + CarrierScore.__init__ on one direction's data geometry (hs_data_cfg)
 *   mel_bat        CarrierScore.bat: a step's table out of the link table; nothing usable -> the full table
 *   mel_chunk      AdaptiveModulator(cfg, bat).encode_bytes(chunk, seq0=seq) with the boost: [gap][frame][gap], RAW
 *   mel_describe   the step's note names ("C4 E4 G4"), as describe()
 * The pitch mapping uses the same arithmetic as the Python, so both ends cut identical tables.
 */
#ifndef NE0K_MEL_H
#define NE0K_MEL_H

#define MEL_MAX_STEPS 4096
#define MEL_MAX_NOTES 16

typedef struct mel mel;

/* path: score JSON; fs, n_fft, cp_ratio, f_lo, f_hi, pilot_spacing, chunk_bytes: hs_data_cfg of the direction's band
   (the snapped band); note_carriers: schedule_step_carriers.  0 and err on failure. */
mel *mel_load(const char *path, int fs, int n_fft, double cp_ratio, double f_lo, double f_hi, int pilot_spacing,
              int chunk_bytes, int note_carriers, char *err, int errlen);
void mel_free(mel *m);
int  mel_len(const mel *m);                          /* steps                                                 */
int  mel_n_data(const mel *m);                       /* data carriers of the geometry                         */
/* the step's table out of bat (n_data entries) into out; returns the carriers on */
int  mel_bat(const mel *m, const int *bat, long step, int *out);
void mel_describe(const mel *m, long step, char *out, int cap);
void mel_summary(const mel *m, char *out, int cap);   /* summary()                                            */
/* chunks a link frame of n data bytes takes: max(1, ceil((n + 6) / chunk_bytes)) */
int  mel_chunks_of(const mel *m, int n);
/* one chunk's audio on table bat (n_data entries) numbered seq, the data carriers boost_db over the pilots:
   [gap][frame][gap], unscaled.  mel_chunk_len is its length; returns samples written or -1. */
long mel_chunk_len(mel *m, const int *bat);
long mel_chunk(mel *m, const int *bat, unsigned seq, const unsigned char *chunk, double boost_db, double *out, long cap);
int  mel_frame_gap(const mel *m);                    /* frame_gap_samples                                      */

/* Phrase frames, the arq DATA path: one link frame of nch chunks is one OFDM frame, one preamble and CE, and then
 * every data symbol on the table of the score step sounding at that time; mel.c says how it is laid out.  A step
 * lasts its "beats" at the score's "bpm", default 1 beat at 120, rounded to whole symbols, a symbol at
 * least.  "notes": [] is a rest, pilots only.  Every call takes the direction's link table as bat.
 *   mel_phrase_len      samples of the frame from step0, [gap][frame][gap]; *steps gets the steps it plays
 *   mel_phrase_syms     its data symbols
 *   mel_phrase_max_len  the longest such frame from any step: the listener's window
 *   mel_phrase_tx       the frame's audio, RAW, into out; *steps_out the steps it played.  Samples, or -1 / -2
 *                       when cap is short
 *   mel_phrase_rx       demodulates the frame at preamble `start` of x as a frame from step0 of up to kmax chunks
 *                       of chunk_bytes, into body; returns the chunks that decoded in order from chunk 0, so the
 *                       caller unpacks the shortest frame they hold.  -1 on bad arguments */
long mel_phrase_len(mel *m, const int *bat, long step0, int nch, long *steps);
long mel_phrase_syms(mel *m, const int *bat, long step0, int nch);
long mel_phrase_max_len(mel *m, const int *bat, int nch);
long mel_phrase_tx(mel *m, const int *bat, long step0, const unsigned char *body, int nch, double boost_db,
                   double *out, long cap, long *steps_out);
int  mel_phrase_rx(mel *m, const int *bat, long step0, const double *x, long n, long start, int kmax,
                   unsigned char *body, long cap, double *evm_pct);
int  mel_step_syms(const mel *m, long step);         /* the symbols step lasts                                 */
double mel_symbol_s(const mel *m);                   /* one symbol with its prefix, s                          */

#endif
