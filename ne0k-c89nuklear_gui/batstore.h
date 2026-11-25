/* batstore.h -- programmable BAT, the c89 port of engine/batstore.py.
 *
 * The bit-allocation tables this modem measured from its peers' probes (hs_link.c records each one), kept so the
 * control port can hand them out: BAT LIST / GET [peer] / CLEAR.  A one-way sender takes one with BAT PUT, a saved-BAT
 * JSON line; its format is Qt's, so a table measured by either app loads in the other:
 *
 *   {"config": {OfdmConfig fields}, "tx_bat": "<hex>", "rx_bat": "<hex>", "measured_by": .., "measured_from": ..,
 *    "measured_at": .., "summary": "..", "snr_median_db": ..}
 *
 * Process-wide, newest BATS_KEEP kept.  Not thread-safe: the GUI thread records and answers.
 */
#ifndef BATSTORE_H
#define BATSTORE_H

#include "hs_probe.h"

#define BATS_KEEP 16

typedef struct {
    int    peer, by, n;                    /* n bytes of wire table (bat_to_bytes)                                */
    double t, snr_median_db, snr_max_db;
    unsigned char bat[HSW_MAX_BYTES];
    hsp_cfg cfg;                           /* the probe page it was measured with                                 */
    char   summary[64];
} bats_entry;

void bats_record(int peer, int by, const unsigned char *bat, int n, const hsp_cfg *c, double snr_median_db,
                 double snr_max_db, int n_active, int n_data);
int  bats_count(void);
const bats_entry *bats_get(int i);         /* 0 = oldest                                                          */
const bats_entry *bats_latest(int peer);   /* peer < 0: any                                                       */
void bats_clear(void);
/* one line about an entry, as batstore.describe */
void bats_describe(const bats_entry *e, char *out, int cap);
/* the saved-BAT JSON of an entry, one line; returns its length or -1 when cap is too small */
int  bats_to_json(const bats_entry *e, char *out, int cap);
/* check a saved-BAT JSON line as batstore.parse_saved does (syntax, a config object, tx_bat / rx_bat non-empty hex);
   0 = good, else -1 with why */
int  bats_parse_saved(const char *text, char *why, int whylen);

/* udpbridge.load_bat: a saved-BAT JSON line read for a link preset -- the two wire tables and the config's numeric
   fields (n_fft, cp_ratio, freq_lo, ...; strings and nested values are skipped).  0 = good, else -1 with why. */
#define BATS_CFG_MAX 48
typedef struct {
    unsigned char tx[HSW_MAX_BYTES], rx[HSW_MAX_BYTES];
    int    txl, rxl, n_cfg;
    char   key[BATS_CFG_MAX][32];
    double val[BATS_CFG_MAX];
} bats_saved;
int  bats_load_saved(const char *text, bats_saved *out, char *why, int whylen);
const double *bats_saved_num(const bats_saved *s, const char *key);   /* the config's number, or 0 */

#endif
