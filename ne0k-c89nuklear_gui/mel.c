/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* mel.c -- carrier-schedule OFDM, C89 (see mel.h). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "mel.h"
#include "hs_wire.h"
#include "ofdm_cfg.h"
#include "ofdm_sym.h"
#include "ofdm_frame.h"
#include "rs255.h"

#define RES_SEMITONE 0.75        /* a semitone spans at least this many carrier spacings to count as resolved   */
#define N_RATIOS     14
#define PILOT_RE     0.70710678118654752
#define SC_TX_GAIN   2.0         /* ofdm_modem.SC_TX_GAIN                                                       */
#define MAX_CANDS    (MEL_MAX_NOTES * N_RATIOS)

/* NOTE_RATIOS: the note, its octave, the octave below, 3rd / 4th harmonic, the fifth above, ... */
static const double RATIOS[N_RATIOS] = { 1.0, 2.0, 0.5, 3.0, 4.0, 1.5, 6.0, 0.25, 8.0, 0.75, 5.0, 2.5, 1.0 / 3.0, 7.0 };

struct mel {
    char   name[64];
    int    n_steps, note_carriers, n_data, transpose, n_folded;
    unsigned char *n_notes;              /* per step                                                             */
    unsigned char (*notes)[MEL_MAX_NOTES];
    short  (*cands)[MAX_CANDS];
    unsigned char *n_cands;
    double sc, f_min, f_max;
    int    data_bins[HSW_MAX_CARRIERS];
    ofdm_cfg oc;
    /* the boosted modulator's working set (one chunk at a time) */
    void  *m_sym, *m_rs;
    ofdm_sym *sym;
    rs255 *rs;
    double *ce_re, *sc_td, *occ_re, *occ_im, *symbuf;
    unsigned char *msg, *enc, *blk, *bits, *pilot;
    long   bits_cap, enc_cap, blk_cap;
};

static void seterr(char *err, int errlen, const char *s)
{
    if (err && errlen > 0) { strncpy(err, s, (size_t)errlen - 1); err[errlen - 1] = 0; }
}

static double et(double n) { return 440.0 * pow(2.0, (n - 69.0) / 12.0); }
static double lg2(double x) { return log(x) / log(2.0); }

/* ---- load_score: just enough JSON for {"name": "..", "steps": [{"notes": [..]}, ..]} ---- */

static char *slurp(const char *path, char *e)
{
    FILE *f = fopen(path, "rb");
    long n;
    char *b;
    if (!f) { sprintf(e, "%.120s: cannot open", path); return 0; }
    fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
    if (n < 0 || n > 16L * 1024 * 1024) { fclose(f); sprintf(e, "%.120s: bad size", path); return 0; }
    b = (char *)malloc((size_t)n + 1);
    if (!b) { fclose(f); strcpy(e, "out of memory"); return 0; }
    if ((long)fread(b, 1, (size_t)n, f) != n) { fclose(f); free(b); sprintf(e, "%.120s: read failed", path); return 0; }
    fclose(f);
    b[n] = 0;
    return b;
}

static const char *skip_ws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++; return p; }

/* the value after "key": at nesting depth 1 of the object starting at p (the first '{'), or 0 */
static const char *find_key(const char *p, const char *key)
{
    int depth = 0, kl = (int)strlen(key);
    for (; *p; p++) {
        if (*p == '"') {
            const char *s = ++p;
            while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; }
            if (!*p) return 0;
            if (depth == 1 && p - s == kl && !strncmp(s, key, (size_t)kl)) {
                const char *q = skip_ws(p + 1);
                if (*q == ':') return skip_ws(q + 1);
            }
        } else if (*p == '{' || *p == '[') depth++;
        else if (*p == '}' || *p == ']') { if (--depth <= 0) return 0; }
    }
    return 0;
}

/* the end of the JSON value at p (just past it) */
static const char *skip_value(const char *p)
{
    int depth = 0;
    p = skip_ws(p);
    if (*p == '"') { p++; while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; } return *p ? p + 1 : p; }
    if (*p != '{' && *p != '[') { while (*p && *p != ',' && *p != '}' && *p != ']') p++; return p; }
    for (; *p; p++) {
        if (*p == '"') { p++; while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; } if (!*p) return p; }
        else if (*p == '{' || *p == '[') depth++;
        else if (*p == '}' || *p == ']') { if (--depth == 0) return p + 1; }
    }
    return p;
}

static int parse_score(mel *m, const char *js, char *e)
{
    const char *p, *v;
    int cap = 64;
    v = find_key(js, "name");
    if (!v || *v != '"') v = find_key(js, "source");
    strcpy(m->name, "score");
    if (v && *v == '"') {
        int i = 0;
        v++;
        while (*v && *v != '"' && i < (int)sizeof m->name - 1) m->name[i++] = *v++;
        m->name[i] = 0;
    }
    p = find_key(js, "steps");
    if (!p || *p != '[') { strcpy(e, "carrier score has no steps"); return -1; }
    m->n_notes = (unsigned char *)malloc((size_t)cap);
    m->notes = (unsigned char (*)[MEL_MAX_NOTES])malloc(sizeof *m->notes * (size_t)cap);
    if (!m->n_notes || !m->notes) { strcpy(e, "out of memory"); return -1; }
    p = skip_ws(p + 1);
    while (*p && *p != ']') {
        const char *nv;
        int k = 0, i, j, set[128];
        if (*p != '{') { sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1; }
        nv = find_key(p, "notes");
        if (!nv || *nv != '[') { sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1; }
        for (i = 0; i < 128; i++) set[i] = 0;
        nv = skip_ws(nv + 1);
        while (*nv && *nv != ']') {
            char *end;
            long n = strtol(nv, &end, 10);
            if (end == nv || (*end == '.' || *end == 'e' || *end == 'E') || n < 0 || n > 127) {
                sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1;
            }
            set[n] = 1; k++;
            nv = skip_ws(end);
            if (*nv == ',') nv = skip_ws(nv + 1);
        }
        if (!k) { sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1; }
        if (m->n_steps == MEL_MAX_STEPS) { sprintf(e, "more than %d steps", MEL_MAX_STEPS); return -1; }
        if (m->n_steps == cap) {
            unsigned char *a;
            unsigned char (*b)[MEL_MAX_NOTES];
            cap *= 2;
            a = (unsigned char *)realloc(m->n_notes, (size_t)cap);
            if (a) m->n_notes = a;
            b = (unsigned char (*)[MEL_MAX_NOTES])realloc(m->notes, sizeof *m->notes * (size_t)cap);
            if (b) m->notes = b;
            if (!a || !b) { strcpy(e, "out of memory"); return -1; }
        }
        for (i = 0, j = 0; i < 128; i++)                 /* sorted(set(notes)) */
            if (set[i]) {
                if (j == MEL_MAX_NOTES) { sprintf(e, "step %d has more than %d notes", m->n_steps, MEL_MAX_NOTES); return -1; }
                m->notes[m->n_steps][j++] = (unsigned char)i;
            }
        m->n_notes[m->n_steps++] = (unsigned char)j;
        p = skip_ws(skip_value(p));
        if (*p == ',') p = skip_ws(p + 1);
    }
    if (!m->n_steps) { strcpy(e, "carrier score has no steps"); return -1; }
    return 0;
}

/* ---- CarrierScore ---- */

static double tone(const mel *m, int n)
{
    double f = et((double)n + m->transpose);
    while (f < m->f_min) f *= 2.0;
    while (f > m->f_max) f /= 2.0;
    return f;
}

static int idx_of(const mel *m, double f)           /* np.argmin: the first nearest */
{
    int i, best = 0;
    double bd = fabs(m->data_bins[0] * m->sc - f), d;
    for (i = 1; i < m->n_data; i++) { d = fabs(m->data_bins[i] * m->sc - f); if (d < bd) { bd = d; best = i; } }
    return best;
}

static void make_cands(mel *m, int s)               /* _cands */
{
    int per[MEL_MAX_NOTES][N_RATIOS], np[MEL_MAX_NOTES], nn = m->n_notes[s], i, r, k, kmax = 0, n = 0, j, dup;
    double f_lo = m->data_bins[0] * m->sc - m->sc / 2.0, f_hi = m->f_max + m->sc / 2.0;
    for (i = 0; i < nn; i++) {
        double t = tone(m, m->notes[s][i]);
        np[i] = 0;
        for (r = 0; r < N_RATIOS; r++) {
            double f = t * RATIOS[r];
            if (f_lo <= f && f <= f_hi) per[i][np[i]++] = idx_of(m, f);
        }
        if (np[i] > kmax) kmax = np[i];
    }
    for (k = 0; k < kmax; k++)
        for (i = 0; i < nn; i++) {
            if (k >= np[i]) continue;
            for (dup = 0, j = 0; j < n; j++) if (m->cands[s][j] == per[i][k]) { dup = 1; break; }
            if (!dup) m->cands[s][n++] = (short)per[i][k];
        }
    m->n_cands[s] = (unsigned char)n;
}

static int cmp_int(const void *a, const void *b) { int x = *(const int *)a, y = *(const int *)b; return x < y ? -1 : x > y; }

static int g_c0;                                     /* sort key anchor for rest_cmp (C89 qsort has no context) */
static int rest_cmp(const void *a, const void *b)
{
    int x = *(const int *)a, y = *(const int *)b, dx = abs(x - g_c0), dy = abs(y - g_c0);
    if (dx != dy) return dx < dy ? -1 : 1;
    return x < y ? -1 : x > y;
}

/* _mask_of(cands, bat) with the default target into on[] (0/1) */
static void mask_of(const mel *m, int s, const int *bat, unsigned char *on)
{
    static int live[HSW_MAX_CARRIERS], order[HSW_MAX_CARRIERS], incand[HSW_MAX_CARRIERS];
    int n = m->n_data, nl = 0, i, k, target, got = 0, no = 0, nc = m->n_cands[s];
    for (i = 0; i < n; i++) if (bat[i] > 0) live[nl++] = bat[i];
    if (nl) {
        qsort(live, (size_t)nl, sizeof(int), cmp_int);
        target = m->note_carriers * (nl % 2 ? live[nl / 2] : (int)((live[nl / 2 - 1] + live[nl / 2]) / 2.0));
    } else target = m->note_carriers;
    for (i = 0; i < n; i++) { on[i] = 0; incand[i] = 0; }
    for (k = 0; k < nc; k++) { order[no++] = m->cands[s][k]; incand[m->cands[s][k]] = 1; }
    {
        int first = no, nr = 0;
        for (i = 0; i < n; i++) if (!incand[i]) { order[no++] = i; nr++; }
        if (nc) { g_c0 = m->cands[s][0]; qsort(order + first, (size_t)nr, sizeof(int), rest_cmp); }
    }
    for (k = 0; k < no; k++) {
        int c = order[k], t, j;
        for (t = 0; t < 3; t++) {
            j = t == 0 ? c : t == 1 ? c - 1 : c + 1;
            if (j >= 0 && j < n && bat[j] > 0 && !on[j]) { on[j] = 1; got += bat[j]; break; }
        }
        if (got >= target) break;
    }
}

int mel_bat(const mel *m, const int *bat, long step, int *out)
{
    static unsigned char on[HSW_MAX_CARRIERS];
    int i, k = 0, s = (int)(step % m->n_steps);
    mask_of(m, s, bat, on);
    for (i = 0; i < m->n_data; i++) { out[i] = on[i] ? bat[i] : 0; if (out[i] > 0) k++; }
    if (!k) for (i = 0; i < m->n_data; i++) { out[i] = bat[i]; if (out[i] > 0) k++; }
    return k;
}

mel *mel_load(const char *path, int fs, int n_fft, double cp_ratio, double f_lo, double f_hi, int pilot_spacing,
              int chunk_bytes, int note_carriers, char *err, int errlen)
{
    mel *m = (mel *)calloc(1, sizeof *m);
    char e[200], *js = 0;
    int i, n, lo = 127, hi = 0, s, k;
    double flo, fhi, floor_hz;
    size_t need;
    e[0] = 0;
    if (!m) { strcpy(e, "out of memory"); goto fail; }
    if (ofdm_cfg_build(&m->oc, n_fft, cp_ratio, f_lo, f_hi, pilot_spacing, fs, 16, chunk_bytes, 2, 2.0, 20.0, 32) != 0) {
        strcpy(e, "data geometry rejected"); goto fail;
    }
    js = slurp(path, e);
    if (!js) goto fail;
    if (parse_score(m, js, e) != 0) {
        char t[200];
        sprintf(t, "%.120s: %.70s", path, e); strcpy(e, t);
        goto fail;
    }
    m->note_carriers = note_carriers > 1 ? note_carriers : 1;
    m->sc = m->oc.sc_spacing_hz;
    for (i = 0, n = 0; i < m->oc.n_occupied; i++) if (i % m->oc.pilot_spacing) m->data_bins[n++] = m->oc.bin_lo + i;
    m->n_data = n;
    if (n != m->oc.n_data_carriers || n < 1) { strcpy(e, "data carrier count mismatch"); goto fail; }
    flo = m->data_bins[0] * m->sc; fhi = m->data_bins[n - 1] * m->sc;
    floor_hz = m->sc * RES_SEMITONE / (pow(2.0, 1.0 / 12.0) - 1.0);
    m->f_min = fhi / 2.0 < floor_hz ? fhi / 2.0 : floor_hz;
    if (flo > m->f_min) m->f_min = flo;
    m->f_max = fhi;
    for (s = 0; s < m->n_steps; s++)
        for (k = 0; k < m->n_notes[s]; k++) { if (m->notes[s][k] < lo) lo = m->notes[s][k]; if (m->notes[s][k] > hi) hi = m->notes[s][k]; }
    m->transpose = (int)floor(12.0 * lg2(m->f_max / et(hi)));
    {
        int seen[128];
        for (i = 0; i < 128; i++) seen[i] = 0;
        for (s = 0; s < m->n_steps; s++)
            for (k = 0; k < m->n_notes[s]; k++) {
                int nt = m->notes[s][k];
                double f = et((double)nt + m->transpose);
                if (!seen[nt] && !(m->f_min <= f && f <= fhi)) { seen[nt] = 1; m->n_folded++; }
            }
    }
    m->cands = (short (*)[MAX_CANDS])malloc(sizeof *m->cands * (size_t)(unsigned)m->n_steps);
    m->n_cands = (unsigned char *)malloc((size_t)(unsigned)m->n_steps);
    if (!m->cands || !m->n_cands) { strcpy(e, "out of memory"); goto fail; }
    for (s = 0; s < m->n_steps; s++) make_cands(m, s);
    /* the boosted modulator */
    need = ofdm_sym_workspace(&m->oc);
    m->m_sym = need ? malloc(need) : 0;
    if (!m->m_sym || ofdm_sym_init(&m->sym, m->m_sym, need, &m->oc) != 0) { strcpy(e, "symbol init failed"); goto fail; }
    need = rs255_workspace(m->oc.ecc_bytes);
    m->m_rs = need ? malloc(need) : 0;
    if (!m->m_rs || rs255_init(&m->rs, m->m_rs, need, m->oc.ecc_bytes) != 0) { strcpy(e, "RS init failed"); goto fail; }
    m->ce_re = (double *)malloc(sizeof(double) * (size_t)m->oc.n_occupied);
    m->occ_re = (double *)malloc(sizeof(double) * (size_t)m->oc.n_occupied);
    m->occ_im = (double *)malloc(sizeof(double) * (size_t)m->oc.n_occupied);
    m->sc_td = (double *)malloc(sizeof(double) * (size_t)m->oc.symbol_samples);
    m->symbuf = (double *)malloc(sizeof(double) * (size_t)(m->oc.symbol_samples + 2 * m->oc.taper_samples));
    m->pilot = (unsigned char *)calloc((size_t)m->oc.n_occupied, 1);
    m->msg = (unsigned char *)malloc((size_t)(m->oc.seq_bytes + m->oc.chunk_bytes));
    if (!m->ce_re || !m->occ_re || !m->occ_im || !m->sc_td || !m->symbuf || !m->pilot || !m->msg) { strcpy(e, "out of memory"); goto fail; }
    for (i = 0; i < m->oc.n_occupied; i += m->oc.pilot_spacing) m->pilot[i] = 1;
    ofdm_known_bpsk(m->ce_re, m->oc.n_occupied, OFDM_SEED_CE, OFDM_REF_SYM_BOOST / sqrt(2.0));
    {                                                /* the SC preamble: PN-BPSK on the even occupied bins */
        int n_even = (m->oc.n_occupied + 1) / 2, j;
        double *pn = (double *)malloc(sizeof(double) * (size_t)n_even);
        if (!pn) { strcpy(e, "out of memory"); goto fail; }
        ofdm_known_bpsk(pn, n_even, OFDM_SEED_SC, 1.0 / sqrt(2.0));
        for (i = 0; i < m->oc.n_occupied; i++) { m->occ_re[i] = 0.0; m->occ_im[i] = 0.0; }
        for (j = 0; j < n_even; j++) if (2 * j < m->oc.n_occupied) m->occ_re[2 * j] = pn[j];
        free(pn);
        ofdm_sym_make(m->sym, m->occ_re, m->occ_im, 0, m->symbuf);
        for (i = 0; i < m->oc.symbol_samples; i++) m->sc_td[i] = m->symbuf[i];
    }
    free(js);
    return m;
fail:
    free(js);
    seterr(err, errlen, e);
    mel_free(m);
    return 0;
}

void mel_free(mel *m)
{
    if (!m) return;
    free(m->n_notes); free(m->notes); free(m->cands); free(m->n_cands);
    free(m->m_sym); free(m->m_rs);
    free(m->ce_re); free(m->sc_td); free(m->occ_re); free(m->occ_im); free(m->symbuf);
    free(m->msg); free(m->enc); free(m->blk); free(m->bits); free(m->pilot);
    free(m);
}

int mel_len(const mel *m) { return m ? m->n_steps : 0; }
int mel_n_data(const mel *m) { return m ? m->n_data : 0; }
int mel_frame_gap(const mel *m) { return m ? m->oc.frame_gap_samples : 0; }

int mel_chunks_of(const mel *m, int n)
{
    int cb = m->oc.chunk_bytes, k = (n + 6 + cb - 1) / cb;
    return k > 1 ? k : 1;
}

void mel_describe(const mel *m, long step, char *out, int cap)
{
    static const char *nm[12] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
    int s = (int)(step % m->n_steps), k, o = 0;
    char t[16];
    out[0] = 0;
    for (k = 0; k < m->n_notes[s]; k++) {
        int n = m->notes[s][k];
        sprintf(t, "%s%s%d", k ? " " : "", nm[n % 12], n / 12 - 1);
        if (o + (int)strlen(t) + 1 > cap) break;
        strcpy(out + o, t); o += (int)strlen(t);
    }
}

void mel_summary(const mel *m, char *out, int cap)
{
    char t[300];
    sprintf(t, "score '%.60s': %d steps, transpose %+d st, notes %.0f-%.0f Hz on %.1f Hz carriers, %d carriers' bits per "
            "note, folded %d pitch(es)", m->name, m->n_steps, m->transpose, m->f_min, m->f_max, m->sc, m->note_carriers,
            m->n_folded);
    strncpy(out, t, (size_t)cap - 1); out[cap - 1] = 0;
}

/* ---- the boosted modulator: ofdm_mod_frame with CE / SYNC / data on the step's carriers raised by gain ---- */

static int plan(const mel *m, const int *bat, int *bps, int *depth, int *k, int *wire, int *ds)
{
    int i;
    *bps = 0;
    for (i = 0; i < m->n_data; i++) {
        int b = bat[i];
        if (!(b == 0 || b == 1 || b == 2 || b == 3 || b == 4 || b == 6)) return -1;
        *bps += b;
    }
    if (*bps < 1 || ofdm_interleave_geometry(&m->oc, *bps, depth, k, wire) != 0) return -1;
    *ds = ofdm_data_syms_per_pkt(&m->oc, *bps);
    return *ds >= 1 ? 0 : -1;
}

long mel_chunk_len(mel *m, const int *bat)
{
    int bps, depth, k, wire, ds, body;
    if (plan(m, bat, &bps, &depth, &k, &wire, &ds) != 0) return -1;
    body = 1 + ds + ofdm_n_syncs(&m->oc, ds);
    return (long)m->oc.symbol_samples + (long)body * m->oc.symbol_samples
         + (m->oc.taper_samples > 0 ? 2L * m->oc.taper_samples : 0L) + 2L * m->oc.frame_gap_samples;
}

static int need_buf(unsigned char **p, long *cap, long n)
{
    if (n <= *cap) return 0;
    free(*p);
    *p = (unsigned char *)malloc((size_t)n);
    *cap = *p ? n : 0;
    return *p ? 0 : -1;
}

long mel_chunk(mel *m, const int *bat, unsigned seq, const unsigned char *chunk, double boost_db, double *out, long cap)
{
    const ofdm_cfg *c = &m->oc;
    int bps, depth, k, wire, ds, body, i, j, d, nbits, bit_ptr, sym_i, data_i, msg_len;
    long need, base, gap = c->frame_gap_samples, ola;
    unsigned state;
    double gain = pow(10.0, (boost_db > 0.0 ? boost_db : 0.0) / 20.0);
    static unsigned char on_occ[HSW_MAX_CARRIERS];
    if (plan(m, bat, &bps, &depth, &k, &wire, &ds) != 0) return -1;
    body = 1 + ds + ofdm_n_syncs(c, ds);
    ola = (long)body * c->symbol_samples + (c->taper_samples > 0 ? 2L * c->taper_samples : 0L);
    need = gap + c->symbol_samples + ola + gap;
    if (cap < need) return -2;
    nbits = ds * bps;
    if (need_buf(&m->enc, &m->enc_cap, wire + 16) || need_buf(&m->blk, &m->blk_cap, k + c->ecc_bytes + 16)
        || need_buf(&m->bits, &m->bits_cap, nbits + 16)) return -1;
    /* which occupied bins are live data carriers (the boost's `on`) */
    for (i = 0, d = 0; i < c->n_occupied; i++) {
        on_occ[i] = 0;
        if (m->pilot[i]) continue;
        on_occ[i] = bat[d] > 0;
        d++;
    }
    msg_len = c->seq_bytes + c->chunk_bytes;
    for (i = 0; i < c->seq_bytes; i++) m->msg[i] = (unsigned char)((seq >> (8 * (c->seq_bytes - 1 - i))) & 0xFFu);
    for (i = 0; i < c->chunk_bytes; i++) m->msg[c->seq_bytes + i] = chunk[i];
    if (ofdm_frame_encode_il(m->rs, m->msg, msg_len, depth, k, c->ecc_bytes, m->enc, wire, m->blk) < 0) return -1;
    for (i = 0; i < wire && i * 8 < nbits; i++)
        for (j = 0; j < 8; j++) if (i * 8 + j < nbits) m->bits[i * 8 + j] = (unsigned char)((m->enc[i] >> (7 - j)) & 1u);
    for (i = wire * 8; i < nbits; i++) m->bits[i] = 0;
    state = OFDM_SEED_DATA & 0xFFFFu;
    for (i = 0; i < nbits; i++) {
        unsigned fb = ((state >> 15) ^ (state >> 14) ^ (state >> 12) ^ (state >> 3)) & 1u;
        m->bits[i] ^= (unsigned char)((state >> 15) & 1u);
        state = ((state << 1) | fb) & 0xFFFFu;
    }
    for (i = 0; i < need; i++) out[i] = 0.0;
    for (i = 0; i < c->symbol_samples; i++) out[gap + i] = m->sc_td[i] * SC_TX_GAIN;
    base = gap + c->symbol_samples;
    bit_ptr = 0; sym_i = 0;
    for (d = -1; d < ds; d++) {
        int len, t;
        if (d < 0 || (c->sync_period > 0 && d % c->sync_period == 0)) {      /* CE, then a SYNC before every period-th */
            for (i = 0; i < c->n_occupied; i++) { m->occ_re[i] = m->ce_re[i] * (on_occ[i] ? gain : 1.0); m->occ_im[i] = 0.0; }
            len = ofdm_sym_make(m->sym, m->occ_re, m->occ_im, 1, m->symbuf);
            for (i = 0; i < len; i++) out[base + (long)sym_i * c->symbol_samples + i] += m->symbuf[i];
            sym_i++;
            if (d < 0) continue;
        }
        data_i = 0;
        for (i = 0; i < c->n_occupied; i++) {
            int b, v = 0, n_pts, idx = -1, q;
            const double *pr, *pi;
            const unsigned char *bt;
            if (m->pilot[i]) { m->occ_re[i] = PILOT_RE; m->occ_im[i] = PILOT_RE; continue; }
            b = bat[data_i++];
            if (!b) { m->occ_re[i] = 0.0; m->occ_im[i] = 0.0; continue; }
            for (t = 0; t < b; t++) v = (v << 1) | m->bits[bit_ptr + t];
            bit_ptr += b;
            if (ofdm_mod_table(b, &pr, &pi, &bt, &n_pts) != 0) return -1;
            for (q = 0; q < n_pts && idx < 0; q++) {
                int w = 0;
                for (t = 0; t < b; t++) w = (w << 1) | bt[q * b + t];
                if (w == v) idx = q;
            }
            if (idx < 0) return -1;
            m->occ_re[i] = pr[idx] * gain; m->occ_im[i] = pi[idx] * gain;
        }
        len = ofdm_sym_make(m->sym, m->occ_re, m->occ_im, 1, m->symbuf);
        for (i = 0; i < len; i++) out[base + (long)sym_i * c->symbol_samples + i] += m->symbuf[i];
        sym_i++;
    }
    return need;
}
