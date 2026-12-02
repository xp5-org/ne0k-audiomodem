/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* ident.h -- amateur-radio station ID audio, C89: engine/ident.py's cw_audio / ascii_audio.
 *
 * CW: Morse of "DE <CALL>", PARIS timing (dot = 1.2 / wpm), 5 ms raised-cosine edges.
 * ASCII: SYN SYN STX "DE <CALL>" ETX, 8N1 LSB first, AFSK 2200 (mark) / 1200 (space) Hz, 0.1 s mark leader.
 * Each takes out == 0 to return the sample count, or fills out[cap] (cap must be at least that count). */
#ifndef IDENT_H
#define IDENT_H
long idn_cw(const char *call, int fs, double wpm, double tone_hz, double amp, float *out, long cap);
long idn_ascii(const char *call, int fs, double baud, double amp, float *out, long cap);

/* Hearing another station's ID (ident.py heard_ident): pcm[n] is one level burst.  Returns 0 (not an ID), 1 (ASCII) or 2 (CW) and
 * the text in text[cap].  tone_hz > 0: a CW ID must sit within 100 Hz of it (our own cw_tone_hz while ham mode is on). */
int idn_heard(const float *pcm, long n, int fs, double tone_hz, char *text, int cap);
#define IDN_MAX_BURST_S 30.0

/* ident.after_keyup: where a key-up lead tone at the start of pcm[n] ends, 0 when none starts within its first 0.3 s.
   An ID behind the lead, such as a half window's ID slot or an OFDM ID, is judged on the audio after it. */
long idn_after_keyup(const float *pcm, long n, int fs);
/* the key-up tone's pitch, general.keyup_tone_hz, 1000 Hz until set: after_keyup listens for it and a CW ID on it is
   not taken for an ID */
void idn_set_keyup_hz(double hz);
#endif
