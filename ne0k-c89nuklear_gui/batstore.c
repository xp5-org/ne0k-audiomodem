/* batstore.c -- programmable BAT, see batstore.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "batstore.h"

static bats_entry ring[BATS_KEEP];
static int ring_n;

void bats_record(int peer, int by, const unsigned char *bat, int n, const hsp_cfg *c, double snr_median_db,
                 double snr_max_db, int n_active, int n_data)
{
    bats_entry *e;
    if (n < 0) n = 0;
    if (n > HSW_MAX_BYTES) n = HSW_MAX_BYTES;
    if (ring_n == BATS_KEEP) { memmove(ring, ring + 1, sizeof ring[0] * (BATS_KEEP - 1)); ring_n--; }
    e = &ring[ring_n++];
    memset(e, 0, sizeof *e);
    e->peer = peer; e->by = by; e->n = n; e->t = (double)time(0);
    e->snr_median_db = snr_median_db; e->snr_max_db = snr_max_db;
    memcpy(e->bat, bat, (size_t)n);
    e->cfg = *c;
    sprintf(e->summary, "%d/%d carriers active", n_active, n_data);
}

int bats_count(void) { return ring_n; }

const bats_entry *bats_get(int i) { return i >= 0 && i < ring_n ? &ring[i] : 0; }

const bats_entry *bats_latest(int peer)
{
    int i;
    for (i = ring_n - 1; i >= 0; i--) if (peer < 0 || ring[i].peer == peer) return &ring[i];
    return 0;
}

void bats_clear(void) { ring_n = 0; }

void bats_describe(const bats_entry *e, char *out, int cap)
{
    char b[200];
    sprintf(b, "n_fft=%d cp=%g band=%g-%g table=%dB %s", e->cfg.n_fft, e->cfg.cp_ratio, e->cfg.f_lo, e->cfg.f_hi,
            e->n, e->summary);
    strncpy(out, b, (size_t)cap - 1); out[cap - 1] = 0;
}

int bats_to_json(const bats_entry *e, char *out, int cap)
{
    char hex[2 * HSW_MAX_BYTES + 1], head[700];
    int i, need;
    for (i = 0; i < e->n; i++) sprintf(hex + 2 * i, "%02x", e->bat[i]);
    hex[2 * e->n] = 0;
    sprintf(head, "{\"config\":{\"n_fft\":%d,\"cp_ratio\":%.17g,\"pilot_spacing\":%d,\"freq_lo\":%.17g,\"freq_hi\":%.17g,"
            "\"max_bits_per_bin\":%d,\"probe_meas_syms\":%d,\"probe_duration_s\":%.17g,\"snr_margin_db\":%.17g,"
            "\"isi_derate\":%.17g},", e->cfg.n_fft, e->cfg.cp_ratio, e->cfg.pilot_spacing, e->cfg.f_lo, e->cfg.f_hi,
            e->cfg.max_bits, e->cfg.meas_syms, e->cfg.probe_s, e->cfg.margin_db, e->cfg.isi_derate);
    need = (int)strlen(head) + 2 * (int)strlen(hex) + 200 + (int)strlen(e->summary);
    if (need > cap) return -1;
    sprintf(out, "%s\"tx_bat\":\"%s\",\"rx_bat\":\"%s\",\"measured_by\":%d,\"measured_from\":%d,\"measured_at\":%.3f,"
            "\"summary\":\"%s\",\"snr_median_db\":%.1f}", head, hex, hex, e->by, e->peer, e->t, e->summary,
            e->snr_median_db);
    return (int)strlen(out);
}

/* -- a small JSON checker: syntax only, plus the top level's config / tx_bat / rx_bat ----------------------------- */

typedef struct { const char *p; const char *err; } jp;

static void ws(jp *j) { while (*j->p == ' ' || *j->p == '\t' || *j->p == '\n' || *j->p == '\r') j->p++; }

static int jvalue(jp *j, int depth);

/* a string; when out is given, its raw text (escapes kept) up to cap-1 chars */
static int jstring(jp *j, char *out, int cap)
{
    int n = 0;
    if (*j->p != '"') { j->err = "string expected"; return -1; }
    j->p++;
    while (*j->p && *j->p != '"') {
        if (*j->p == '\\') { if (!j->p[1]) break; if (out && n < cap - 1) out[n++] = *j->p; j->p++; }
        if ((unsigned char)*j->p < 0x20) { j->err = "control character in a string"; return -1; }
        if (out && n < cap - 1) out[n++] = *j->p;
        j->p++;
    }
    if (*j->p != '"') { j->err = "unterminated string"; return -1; }
    j->p++;
    if (out) out[n] = 0;
    return 0;
}

static int jnumber(jp *j)
{
    char *end;
    (void)strtod(j->p, &end);
    if (end == j->p) { j->err = "value expected"; return -1; }
    j->p = end;
    return 0;
}

static int jlit(jp *j, const char *w)
{
    size_t n = strlen(w);
    if (strncmp(j->p, w, n)) { j->err = "value expected"; return -1; }
    j->p += n;
    return 0;
}

static int jcontainer(jp *j, int depth, char close)
{
    j->p++;
    ws(j);
    if (*j->p == close) { j->p++; return 0; }
    for (;;) {
        ws(j);
        if (close == '}') {
            if (jstring(j, 0, 0)) return -1;
            ws(j);
            if (*j->p != ':') { j->err = "':' expected"; return -1; }
            j->p++;
        }
        if (jvalue(j, depth + 1)) return -1;
        ws(j);
        if (*j->p == ',') { j->p++; continue; }
        if (*j->p == close) { j->p++; return 0; }
        j->err = close == '}' ? "',' or '}' expected" : "',' or ']' expected";
        return -1;
    }
}

static int jvalue(jp *j, int depth)
{
    ws(j);
    if (depth > 32) { j->err = "nested too deep"; return -1; }
    switch (*j->p) {
    case '{': return jcontainer(j, depth, '}');
    case '[': return jcontainer(j, depth, ']');
    case '"': return jstring(j, 0, 0);
    case 't': return jlit(j, "true");
    case 'f': return jlit(j, "false");
    case 'n': return jlit(j, "null");
    default:  return jnumber(j);
    }
}

static int is_hex(const char *s)
{
    int n = 0;
    for (; *s; s++, n++)
        if (!((*s >= '0' && *s <= '9') || (*s >= 'a' && *s <= 'f') || (*s >= 'A' && *s <= 'F'))) return 0;
    return n > 0 && n % 2 == 0;
}

int bats_parse_saved(const char *text, char *why, int whylen)
{
    jp j;
    char key[64], *val = (char *)malloc(2 * HSW_MAX_BYTES + 8);
    int have_cfg = 0, have_tx = 0, have_rx = 0;
    const char *bad = 0;
    char w[160];
    if (!val) { strncpy(why, "out of memory", (size_t)whylen - 1); why[whylen - 1] = 0; return -1; }
    j.p = text; j.err = 0;
    ws(&j);
    if (*j.p != '{') { bad = "want an object with config, tx_bat, rx_bat"; goto out; }
    j.p++;
    ws(&j);
    if (*j.p == '}') { bad = "want an object with config, tx_bat, rx_bat"; goto out; }
    for (;;) {
        ws(&j);
        if (jstring(&j, key, sizeof key)) break;
        ws(&j);
        if (*j.p != ':') { j.err = "':' expected"; break; }
        j.p++;
        ws(&j);
        if (!strcmp(key, "config")) {
            if (*j.p != '{') { bad = "config is not an object"; goto out; }
            if (jvalue(&j, 1)) break;
            have_cfg = 1;
        } else if (!strcmp(key, "tx_bat") || !strcmp(key, "rx_bat")) {
            if (*j.p != '"' || jstring(&j, val, 2 * HSW_MAX_BYTES + 8)) { if (!j.err) j.err = "string expected"; break; }
            if (!is_hex(val)) { sprintf(w, "%s missing or not hex", key); bad = w; goto out; }
            if (key[0] == 't') have_tx = 1; else have_rx = 1;
        } else if (jvalue(&j, 1)) break;
        ws(&j);
        if (*j.p == ',') { j.p++; continue; }
        if (*j.p == '}') { j.p++; break; }
        j.err = "',' or '}' expected";
        break;
    }
    if (!j.err) { ws(&j); if (*j.p) j.err = "extra data"; }
    if (j.err) { sprintf(w, "not JSON: %s at %d", j.err, (int)(j.p - text)); bad = w; goto out; }
    if (!have_cfg) bad = "want an object with config, tx_bat, rx_bat";
    else if (!have_tx) bad = "tx_bat missing or not hex";
    else if (!have_rx) bad = "rx_bat missing or not hex";
out:
    free(val);
    if (bad) { strncpy(why, bad, (size_t)whylen - 1); why[whylen - 1] = 0; return -1; }
    return 0;
}

static int hexval(int c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; }

int bats_load_saved(const char *text, bats_saved *o, char *why, int whylen)
{
    jp j;
    char key[64], *val;
    if (bats_parse_saved(text, why, whylen)) return -1;
    val = (char *)malloc(2 * HSW_MAX_BYTES + 8);
    if (!val) { strncpy(why, "out of memory", (size_t)whylen - 1); why[whylen - 1] = 0; return -1; }
    memset(o, 0, sizeof *o);
    j.p = text; j.err = 0;
    ws(&j); j.p++;                                       /* '{': bats_parse_saved checked the shape */
    for (;;) {
        ws(&j);
        if (jstring(&j, key, sizeof key)) break;
        ws(&j); j.p++; ws(&j);                           /* ':' */
        if (!strcmp(key, "config")) {
            j.p++; ws(&j);
            while (*j.p && *j.p != '}') {
                char ck[64];
                ws(&j);
                if (jstring(&j, ck, sizeof ck)) break;
                ws(&j); j.p++; ws(&j);
                if ((*j.p == '-' || (*j.p >= '0' && *j.p <= '9')) && o->n_cfg < BATS_CFG_MAX) {
                    char *e;
                    double v = strtod(j.p, &e);
                    sprintf(o->key[o->n_cfg], "%.31s", ck);
                    o->val[o->n_cfg++] = v;
                    j.p = e;
                } else if (*j.p == 't' || *j.p == 'f') {         /* booleans as 1 / 0 */
                    if (o->n_cfg < BATS_CFG_MAX) {
                        sprintf(o->key[o->n_cfg], "%.31s", ck);
                        o->val[o->n_cfg++] = *j.p == 't';
                    }
                    if (jvalue(&j, 1)) break;
                } else if (jvalue(&j, 1)) break;
                ws(&j);
                if (*j.p == ',') j.p++;
            }
            if (*j.p == '}') j.p++;
        } else if (!strcmp(key, "tx_bat") || !strcmp(key, "rx_bat")) {
            unsigned char *b = key[0] == 't' ? o->tx : o->rx;
            int n, k;
            if (jstring(&j, val, 2 * HSW_MAX_BYTES + 8)) break;
            n = (int)strlen(val) / 2;
            if (n > HSW_MAX_BYTES) n = HSW_MAX_BYTES;
            for (k = 0; k < n; k++) b[k] = (unsigned char)(hexval(val[2 * k]) * 16 + hexval(val[2 * k + 1]));
            if (key[0] == 't') o->txl = n; else o->rxl = n;
        } else if (jvalue(&j, 1)) break;
        ws(&j);
        if (*j.p == ',') { j.p++; continue; }
        break;
    }
    free(val);
    if (j.err || !o->txl || !o->rxl) {
        strncpy(why, j.err ? j.err : "tables missing", (size_t)whylen - 1); why[whylen - 1] = 0; return -1;
    }
    return 0;
}

const double *bats_saved_num(const bats_saved *s, const char *key)
{
    int i;
    for (i = 0; i < s->n_cfg; i++) if (!strcmp(s->key[i], key)) return &s->val[i];
    return 0;
}
