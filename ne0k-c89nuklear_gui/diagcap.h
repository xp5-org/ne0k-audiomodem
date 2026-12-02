/* diagcap.h -- troubleshooting captures, the c89 port of engine/diag.py's file side.
 *
 * While audio is open and diag.wav_rx / wav_tx / debug_log are on, one session folder under diag.out_dir,
 * session_YYYYmmdd_HHMMSS, holds:
 *   rx_HHMMSS.wav   everything the input device delivers, 16-bit mono at the session rate
 *   tx_HHMMSS.wav   what we played, padded with silence to the RX sample index of each play, so the two files share
 *                   one timeline and lie on top of each other in an editor
 *   debug.log       every log line, time-stamped
 *   events_HHMMSS.sqlite  diag.event_db, engine/eventdb.py's schema: meta(key, value); log(id, t, rx_index, line) for
 *                   every log line; events(id, t, rx_index, type, kind, node, peer, t0, t1, detail, data) for every
 *                   event of the event strip.  t is the wall clock, rx_index the RX samples received when the row was
 *                   made, so (rx_index - meta.wav_rx_start) / rate is its place in the rx WAV.  SQLite is loaded at
 *                   run time, libsqlite3.so.0 or the macOS system copy; without it the event log reports that and the
 *                   other captures go on.  Rows are committed in batches, at most every 0.5 s.
 * The control port's DIAG LIST / GET fetch them (main.c).  The WAV headers get their lengths at dgc_close; a file still
 * being written carries a header with the lengths so far (updated every second of audio), which editors open.
 */
#ifndef DIAGCAP_H
#define DIAGCAP_H

/* open the captures asked for under root (a new session folder the first time; the same one while it stays open).
   0 = done (msg says what was opened, empty when nothing was asked), -1 = failed (msg says why). */
int  dgc_open(const char *root, int rate, int wav_rx, int wav_tx, int debug_log, int event_db, char *msg, int cap);
void dgc_close(void);                              /* finish the WAV headers, close everything */
int  dgc_active(void);
const char *dgc_dir(void);                         /* the session folder, "" before the first capture */
void dgc_rx(const float *x, long n);               /* the raw input, in order */
void dgc_tx(const float *x, long n, long rx_index);/* samples handed to the device; rx_index: the RX count now */
void dgc_log(const char *line);
/* one row of the events table: type and kind as engine/eventdb.py's event_row, detail a short text */
void dgc_event(const char *type, const char *kind, const char *detail);
void dgc_flush(void);                              /* commit what is queued; the next row commits it too after 0.5 s */
/* base64 of n bytes into out (4 * ((n + 2) / 3) + 1 bytes) */
void dgc_b64(const unsigned char *in, long n, char *out);

#endif
