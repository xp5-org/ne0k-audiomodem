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
#include "ofdm_dem.h"

#define RES_SEMITONE 0.75        /* a semitone spans at least this many carrier spacings to count as resolved   */
#define N_RATIOS     14
#define PILOT_RE     0.70710678118654752
#define SC_TX_GAIN   2.0         /* ofdm_modem.SC_TX_GAIN                                                       */
#define MAX_CANDS    (MEL_MAX_NOTES * N_RATIOS)

/* NOTE_RATIOS: the note, its octave, the octave below, 3rd / 4th harmonic, the fifth above, ... */
static const double RATIOS[N_RATIOS] = { 1.0, 2.0, 0.5, 3.0, 4.0, 1.5, 6.0, 0.25, 8.0, 0.75, 5.0, 2.5, 1.0 / 3.0, 7.0 };

struct mel {
    char   name[64];
    int    n_steps, note_carriers, n_data, transpose, n_folded, n_sounding;
    unsigned char *n_notes;              /* per step                                                             */
    unsigned char (*notes)[MEL_MAX_NOTES];
    short  (*cands)[MAX_CANDS];
    unsigned char *n_cands;
    double sc, f_min, f_max;
    double fine, fine_err;               /* pitch shift on top of transpose, semitones; mean detune left, cents */
    int    data_bins[HSW_MAX_CARRIERS];
    ofdm_cfg oc;
    /* the boosted modulator's working set (one chunk at a time) */
    void  *m_sym, *m_rs;
    ofdm_sym *sym;
    rs255 *rs;
    double *ce_re, *sc_td, *occ_re, *occ_im, *symbuf;
    unsigned char *msg, *enc, *blk, *bits, *pilot;
    long   bits_cap, enc_cap, blk_cap;
    /* phrase frames: note lengths, the table they were last laid out on, and the work buffers */
    double *dur, bpm;                    /* per step, beats; the score's tempo                                    */
    int    *dur_syms;                    /* per step, OFDM symbols                                                */
    int    bound, bbat[HSW_MAX_CARRIERS], b_wire, b_depth, b_k;
    long   *step_bits;                   /* per step, bits one symbol carries on the bound table                  */
    long   score_bits;                   /* bits one pass of the whole score carries                              */
    int    *tabs;                        /* step tables of the phrase being laid out, n_data each                 */
    long   tabs_cap;
    const int **rows;                    /* per data symbol, its step's table                                     */
    long   rows_cap;
    unsigned char *pbits, *pwire;
    long   pbits_cap, pwire_cap;
    void  *m_dem;
    ofdm_dem *dem;
    int    dem_kmax;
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
    m->dur = (double *)malloc(sizeof(double) * (size_t)cap);
    if (!m->n_notes || !m->notes || !m->dur) { strcpy(e, "out of memory"); return -1; }
    p = skip_ws(p + 1);
    while (*p && *p != ']') {
        const char *nv;
        int k = 0, i, j, set[128];
        if (*p != '{') { sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1; }
        nv = find_key(p, "notes");
        if (!nv || *nv != '[') { sprintf(e, "step %d needs a non-empty list of MIDI notes", m->n_steps); return -1; }
        for (i = 0; i < 128; i++) set[i] = 0;
        {
            const char *dv = find_key(p, "beats");
            double du = 1.0;
            if (dv) {
                char *end;
                du = strtod(dv, &end);
                if (end == dv || !(du > 0.0) || du > 64.0) { sprintf(e, "step %d: beats must be a number over 0", m->n_steps); return -1; }
            }
            if (m->n_steps < cap) m->dur[m->n_steps] = du;
            else { sprintf(e, "step %d: internal step count", m->n_steps); return -1; }
        }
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
        if (m->n_steps == MEL_MAX_STEPS) { sprintf(e, "more than %d steps", MEL_MAX_STEPS); return -1; }
        for (i = 0, j = 0; i < 128; i++)                 /* sorted(set(notes)) */
            if (set[i]) {
                if (j == MEL_MAX_NOTES) { sprintf(e, "step %d has more than %d notes", m->n_steps, MEL_MAX_NOTES); return -1; }
                m->notes[m->n_steps][j++] = (unsigned char)i;
            }
        m->n_notes[m->n_steps++] = (unsigned char)j;
        if (j) m->n_sounding++;
        if (m->n_steps == cap) {
            unsigned char *a;
            unsigned char (*b)[MEL_MAX_NOTES];
            double *dd;
            cap *= 2;
            a = (unsigned char *)realloc(m->n_notes, (size_t)cap);
            if (a) m->n_notes = a;
            b = (unsigned char (*)[MEL_MAX_NOTES])realloc(m->notes, sizeof *m->notes * (size_t)cap);
            if (b) m->notes = b;
            dd = (double *)realloc(m->dur, sizeof(double) * (size_t)cap);
            if (dd) m->dur = dd;
            if (!a || !b || !dd) { strcpy(e, "out of memory"); return -1; }
        }
        p = skip_ws(skip_value(p));
        if (*p == ',') p = skip_ws(p + 1);
    }
    if (!m->n_steps) { strcpy(e, "carrier score has no steps"); return -1; }
    if (!m->n_sounding) { strcpy(e, "carrier score has only rests"); return -1; }
    v = find_key(js, "bpm");
    m->bpm = 120.0;
    if (v) {
        char *end;
        m->bpm = strtod(v, &end);
        if (end == v || m->bpm < 10.0 || m->bpm > 1000.0) { strcpy(e, "bpm must be 10 to 1000"); return -1; }
    }
    return 0;
}

/* ---- CarrierScore ---- */

static double tone(const mel *m, int n)
{
    double f = et((double)n + m->transpose + m->fine);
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

/* the fine pitch shift: the one within half a semitone, never past f_max for the top note, that brings the
   score's notes nearest their carriers, weighted by how long each sounds.  Both ends hold the same score and
   geometry, so both pick the same shift.  The grid is harmonic, k times the carrier spacing, so the semitone
   transpose alone can leave a whole tune a quarter tone off; this takes that out. */
static void fit_fine(mel *m, int hi)
{
    double w[128], top = 12.0 * lg2(m->f_max / et((double)hi + m->transpose)), best = 1e9, pick = 0.0, c, tot = 0.0;
    int s, k, n, i;
    for (n = 0; n < 128; n++) w[n] = 0.0;
    for (s = 0; s < m->n_steps; s++)
        for (k = 0; k < m->n_notes[s]; k++) { w[m->notes[s][k]] += m->dur[s]; tot += m->dur[s]; }
    if (top > 0.5) top = 0.5;
    for (i = -50; i <= (int)floor(top * 100.0 + 1e-9); i++) {
        double err = 0.0;
        c = i / 100.0;
        m->fine = c;
        for (n = 0; n < 128; n++)
            if (w[n] > 0.0) {
                double f = tone(m, n);
                err += w[n] * fabs(1200.0 * lg2(m->data_bins[idx_of(m, f)] * m->sc / f));
            }
        err /= tot > 0.0 ? tot : 1.0;
        if (err < best - 1e-9 || (fabs(err - best) <= 1e-9 && fabs(c) < fabs(pick))) { best = err; pick = c; }
    }
    m->fine = pick;
    m->fine_err = best;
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
    fit_fine(m, hi);
    {
        int seen[128];
        for (i = 0; i < 128; i++) seen[i] = 0;
        for (s = 0; s < m->n_steps; s++)
            for (k = 0; k < m->n_notes[s]; k++) {
                int nt = m->notes[s][k];
                double f = et((double)nt + m->transpose + m->fine);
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
    m->dur_syms = (int *)malloc(sizeof(int) * (size_t)m->n_steps);
    m->step_bits = (long *)malloc(sizeof(long) * (size_t)m->n_steps);
    if (!m->dur_syms || !m->step_bits) { strcpy(e, "out of memory"); goto fail; }
    for (s = 0; s < m->n_steps; s++) {              /* beats at bpm onto the symbol grid, a symbol at least */
        double sec = m->dur[s] * 60.0 / m->bpm;
        int ns = (int)floor(sec * (double)m->oc.sample_rate / (double)m->oc.symbol_samples + 0.5);
        m->dur_syms[s] = ns > 0 ? ns : 1;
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
    free(m->dur); free(m->dur_syms); free(m->step_bits); free(m->tabs); free((void *)m->rows);
    free(m->pbits); free(m->pwire); free(m->m_dem);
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
    if (!m->n_notes[s] && cap > 4) { strcpy(out, "rest"); return; }
    for (k = 0; k < m->n_notes[s]; k++) {
        int n = m->notes[s][k];
        sprintf(t, "%s%s%d", k ? " " : "", nm[n % 12], n / 12 - 1);
        if (o + (int)strlen(t) + 1 > cap) break;
        strcpy(out + o, t); o += (int)strlen(t);
    }
}

void mel_summary(const mel *m, char *out, int cap)
{
    char t[400];
    sprintf(t, "score '%.60s': %d steps at %.0f bpm, beat %.1f symbols of %.1f ms, transpose %+d st %+.0f cents, detune %.0f cents, notes %.0f-%.0f Hz on "
            "%.1f Hz carriers, %d carriers' bits per note, folded %d pitch(es)", m->name, m->n_steps, m->bpm,
            60.0 / m->bpm / mel_symbol_s(m), 1000.0 * mel_symbol_s(m), m->transpose, 100.0 * m->fine, m->fine_err, m->f_min, m->f_max, m->sc,
            m->note_carriers, m->n_folded);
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

/* ---- phrase frames: one preamble and CE, then every symbol on the table of the step sounding at that time ----
 *
 * A link frame of nch chunks is laid out as
 *     [gap][SC preamble][CE][data symbol 0 .. S-1][taper][gap]
 * Each chunk is RS coded and interleaved on its own, as mel_chunk does, and the chunks' wire bits run back to
 * back through the data symbols, scrambled as one PRBS stream from OFDM_SEED_DATA.  Symbol j carries the bits
 * of the step sounding at j: the score from step0 on, step s lasting dur_syms[s] symbols, its beats at the bpm.  Bits run across note
 * changes, so a note's length comes from the score alone.  Once every chunk is out the symbols carry scrambled
 * zeros until the step sounding then has played out, so a frame ends on a note boundary and the next frame
 * starts on the next step.  A rest is a step of pilots only.
 * The interleave depth comes from the bits of the whole bound table, the same at both ends.  There is no SYNC
 * symbol: the pilots carry timing and phase through the frame, as they do between SYNCs in a plain frame.
 * The CE is boosted on every carrier some symbol of the frame uses, so the receiver's channel estimate absorbs
 * the note boost with no setting of its own. */

static int width_ok(int b)
{
    const double *pr, *pi;
    const unsigned char *bt;
    int n;
    return b == 0 || ofdm_mod_table(b, &pr, &pi, &bt, &n) == 0;
}

/* the table of step `step` on the bound table into out, a rest all zero; returns its bits per symbol */
static long step_table(mel *m, long step, int *out)
{
    int s = (int)(step % m->n_steps), i;
    long b = 0;
    if (!m->n_notes[s]) { for (i = 0; i < m->n_data; i++) out[i] = 0; return 0; }
    mel_bat(m, m->bbat, s, out);
    for (i = 0; i < m->n_data; i++) b += out[i];
    return b;
}

/* lays the score out on bat: each step's bits and the chunk wire geometry.  0, or -1 when bat is unusable */
static int bind(mel *m, const int *bat)
{
    static int tb[HSW_MAX_CARRIERS];
    int i, bps = 0;
    long s;
    if (m->bound && !memcmp(m->bbat, bat, sizeof(int) * (size_t)m->n_data)) return 0;
    m->bound = 0;
    for (i = 0; i < m->n_data; i++) { if (bat[i] < 0 || !width_ok(bat[i])) return -1; bps += bat[i]; }
    if (bps < 1 || ofdm_interleave_geometry(&m->oc, bps, &m->b_depth, &m->b_k, &m->b_wire) != 0) return -1;
    memcpy(m->bbat, bat, sizeof(int) * (size_t)m->n_data);
    m->score_bits = 0;
    for (s = 0; s < m->n_steps; s++) {
        m->step_bits[s] = step_table(m, s, tb);
        m->score_bits += m->step_bits[s] * m->dur_syms[s];
    }
    m->dem_kmax = 0;                                 /* a receive demodulator built on the old table is stale */
    if (m->score_bits < 1) return -1;
    m->bound = 1;
    return 0;
}

/* the data symbols and steps a frame needing `need` bits takes from step0 */
static void span(const mel *m, long step0, long need, long *syms, long *steps)
{
    long got = 0, ns = 0, nst = 0;
    while (got < need || nst == 0) {
        int s = (int)((step0 + nst) % m->n_steps);
        got += m->step_bits[s] * m->dur_syms[s];
        ns += m->dur_syms[s];
        nst++;
    }
    *syms = ns; *steps = nst;
}

/* the step tables of steps step0 .. step0 + steps - 1 into m->tabs, each data symbol's row into m->rows */
static int fill_rows(mel *m, long step0, long steps, long syms)
{
    long k, j = 0;
    int d;
    if (steps * m->n_data > m->tabs_cap) {
        free(m->tabs);
        m->tabs = (int *)malloc(sizeof(int) * (size_t)(steps * m->n_data));
        m->tabs_cap = m->tabs ? steps * m->n_data : 0;
        if (!m->tabs) return -1;
    }
    if (syms > m->rows_cap) {
        free((void *)m->rows);
        m->rows = (const int **)malloc(sizeof(int *) * (size_t)syms);
        m->rows_cap = m->rows ? syms : 0;
        if (!m->rows) return -1;
    }
    for (k = 0; k < steps; k++) {
        int *t = m->tabs + k * m->n_data;
        step_table(m, step0 + k, t);
        for (d = 0; d < m->dur_syms[(step0 + k) % m->n_steps] && j < syms; d++) m->rows[j++] = t;
    }
    return j == syms ? 0 : -1;
}

static long phrase_samples(const mel *m, long syms)
{
    const ofdm_cfg *c = &m->oc;
    return 2L * c->frame_gap_samples + (long)c->symbol_samples * (2L + syms)
         + (c->taper_samples > 0 ? 2L * c->taper_samples : 0L);
}

long mel_phrase_len(mel *m, const int *bat, long step0, int nch, long *steps)
{
    long syms, st;
    if (!m || nch < 1 || step0 < 0 || bind(m, bat) != 0) return -1;
    span(m, step0, (long)nch * m->b_wire * 8, &syms, &st);
    if (steps) *steps = st;
    return phrase_samples(m, syms);
}

long mel_phrase_syms(mel *m, const int *bat, long step0, int nch)
{
    long syms, st;
    if (!m || nch < 1 || step0 < 0 || bind(m, bat) != 0) return -1;
    span(m, step0, (long)nch * m->b_wire * 8, &syms, &st);
    return syms;
}

long mel_phrase_max_len(mel *m, const int *bat, int nch)
{
    long s, L, best = -1;
    for (s = 0; s < (m ? m->n_steps : 0); s++) {
        L = mel_phrase_len(m, bat, s, nch, 0);
        if (L < 0) return -1;
        if (L > best) best = L;
    }
    return best;
}

long mel_phrase_tx(mel *m, const int *bat, long step0, const unsigned char *body, int nch, double boost_db,
                   double *out, long cap, long *steps_out)
{
    const ofdm_cfg *c;
    long syms, steps, need, nbits = 0, bp = 0, j, base, gap;
    int i, k, t, len, msg_len, dd;
    unsigned state;
    double gain = pow(10.0, (boost_db > 0.0 ? boost_db : 0.0) / 20.0);
    static unsigned char on_occ[HSW_MAX_CARRIERS];
    if (!m || !body || !out || nch < 1 || step0 < 0 || bind(m, bat) != 0) return -1;
    c = &m->oc;
    gap = c->frame_gap_samples;
    span(m, step0, (long)nch * m->b_wire * 8, &syms, &steps);
    need = phrase_samples(m, syms);
    if (cap < need) return -2;
    if (fill_rows(m, step0, steps, syms) != 0) return -1;
    for (j = 0; j < steps; j++) {
        int s = (int)((step0 + j) % m->n_steps);
        nbits += m->step_bits[s] * m->dur_syms[s];
    }
    if (need_buf(&m->pbits, &m->pbits_cap, nbits + 16) || need_buf(&m->enc, &m->enc_cap, m->b_wire + 16)
        || need_buf(&m->blk, &m->blk_cap, m->b_k + c->ecc_bytes + 16)) return -1;
    memset(m->pbits, 0, (size_t)nbits);
    msg_len = c->seq_bytes + c->chunk_bytes;
    for (k = 0; k < nch; k++) {                      /* each chunk on its own RS, their wire bits back to back */
        for (i = 0; i < c->seq_bytes; i++) m->msg[i] = (unsigned char)(((unsigned)k >> (8 * (c->seq_bytes - 1 - i))) & 0xFFu);
        memcpy(m->msg + c->seq_bytes, body + (size_t)k * (size_t)c->chunk_bytes, (size_t)c->chunk_bytes);
        if (ofdm_frame_encode_il(m->rs, m->msg, msg_len, m->b_depth, m->b_k, c->ecc_bytes, m->enc, m->b_wire, m->blk) < 0)
            return -1;
        for (i = 0; i < m->b_wire; i++)
            for (t = 0; t < 8; t++) m->pbits[bp++] = (unsigned char)((m->enc[i] >> (7 - t)) & 1u);
    }
    state = OFDM_SEED_DATA & 0xFFFFu;                /* one PRBS run over the whole frame, the padding included */
    for (j = 0; j < nbits; j++) {
        unsigned fb = ((state >> 15) ^ (state >> 14) ^ (state >> 12) ^ (state >> 3)) & 1u;
        m->pbits[j] ^= (unsigned char)((state >> 15) & 1u);
        state = ((state << 1) | fb) & 0xFFFFu;
    }
    for (i = 0, dd = 0; i < c->n_occupied; i++) {    /* the carriers some step of the frame plays */
        on_occ[i] = 0;
        if (m->pilot[i]) continue;
        for (j = 0; j < steps && !on_occ[i]; j++) if (m->tabs[j * m->n_data + dd] > 0) on_occ[i] = 1;
        dd++;
    }
    for (j = 0; j < need; j++) out[j] = 0.0;
    for (i = 0; i < c->symbol_samples; i++) out[gap + i] = m->sc_td[i] * SC_TX_GAIN;
    base = gap + c->symbol_samples;
    for (i = 0; i < c->n_occupied; i++) { m->occ_re[i] = m->ce_re[i] * (on_occ[i] ? gain : 1.0); m->occ_im[i] = 0.0; }
    len = ofdm_sym_make(m->sym, m->occ_re, m->occ_im, 1, m->symbuf);
    for (i = 0; i < len; i++) out[base + i] += m->symbuf[i];
    bp = 0;
    for (j = 0; j < syms; j++) {
        const int *row = m->rows[j];
        long at = base + (1 + j) * (long)c->symbol_samples;
        for (i = 0, dd = 0; i < c->n_occupied; i++) {
            int b, v = 0, n_pts, idx = -1, q;
            const double *pr, *pi;
            const unsigned char *bt;
            if (m->pilot[i]) { m->occ_re[i] = PILOT_RE; m->occ_im[i] = PILOT_RE; continue; }
            b = row[dd++];
            if (!b) { m->occ_re[i] = 0.0; m->occ_im[i] = 0.0; continue; }
            for (t = 0; t < b; t++) v = (v << 1) | m->pbits[bp + t];
            bp += b;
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
        for (i = 0; i < len; i++) out[at + i] += m->symbuf[i];
    }
    if (steps_out) *steps_out = steps;
    return need;
}

/* the receive demodulator for frames of up to kmax chunks on the bound table */
static int dem_for(mel *m, int kmax)
{
    static int pil[HSW_MAX_CARRIERS];
    int widths[8], n_w, t, i, tab_b[8], tab_n[8], n_pts = 0, n_bits = 0, payload = kmax * m->b_wire;
    double *pts_re, *pts_im;
    unsigned char *tab_bits;
    size_t need;
    const ofdm_cfg *c = &m->oc;
    m->dem_kmax = 0;
    n_w = ofdm_bat_widths(m->bbat, m->n_data, widths, 8);
    for (i = 0, t = 0; i < n_w; i++) if (widths[i] > 0) widths[t++] = widths[i];
    n_w = t;
    if (n_w < 1) return -1;
    for (i = 0; i < n_w; i++) { n_pts += 1 << widths[i]; n_bits += (1 << widths[i]) * widths[i]; }
    for (i = 0; i < c->n_pilots; i++) pil[i] = i * c->pilot_spacing;
    for (i = 0; i < c->n_occupied; i++) m->occ_im[i] = 0.0;
    pts_re = (double *)malloc(sizeof(double) * (size_t)n_pts);
    pts_im = (double *)malloc(sizeof(double) * (size_t)n_pts);
    tab_bits = (unsigned char *)malloc((size_t)n_bits);
    if (!pts_re || !pts_im || !tab_bits
        || ofdm_mod_tables_flat(widths, n_w, tab_b, tab_n, pts_re, pts_im, tab_bits, n_pts, n_bits, &n_pts, &n_bits) != 0) {
        free(pts_re); free(pts_im); free(tab_bits); return -1;
    }
    /* data_syms only bounds the body here: the rows say where the frame ends */
    need = ofdm_dem_workspace(c->n_fft, c->cp_len, c->n_occupied, c->n_pilots, m->n_data, payload * 8, 0, payload,
                              n_pts, n_bits);
    free(m->m_dem); m->dem = 0;
    m->m_dem = need ? malloc(need) : 0;
    if (!m->m_dem || ofdm_dem_init(&m->dem, m->m_dem, need, c->n_fft, c->cp_len, c->bin_lo, c->n_occupied,
                                   m->ce_re, m->occ_im, m->ce_re, m->occ_im, pil, c->n_pilots, PILOT_RE, PILOT_RE,
                                   m->bbat, m->n_data, payload * 8, 0, payload, OFDM_SEED_DATA,
                                   tab_b, tab_n, n_w, pts_re, pts_im, tab_bits) != 0) {
        free(pts_re); free(pts_im); free(tab_bits); free(m->m_dem); m->m_dem = 0; m->dem = 0; return -1;
    }
    free(pts_re); free(pts_im); free(tab_bits);
    m->dem_kmax = kmax;
    return 0;
}

int mel_phrase_rx(mel *m, const int *bat, long step0, const double *x, long n, long start, int kmax,
                  unsigned char *body, long cap, double *evm_pct)
{
    const ofdm_cfg *c;
    long syms, steps;
    int k, got = 0, errata, rc, i, seq, msg_len, W;
    ofdm_dem_out di;
    if (!m || !x || !body || step0 < 0 || start < 0 || bind(m, bat) != 0) return -1;
    c = &m->oc;
    if ((long)kmax * c->chunk_bytes > cap) kmax = (int)(cap / c->chunk_bytes);
    if (kmax < 1) return -1;
    if (m->dem_kmax != kmax && dem_for(m, kmax) != 0) return -1;
    W = m->b_wire;
    span(m, step0, (long)kmax * W * 8, &syms, &steps);
    if (fill_rows(m, step0, steps, syms) != 0) return -1;
    if (need_buf(&m->pwire, &m->pwire_cap, (long)kmax * W + 16) || need_buf(&m->blk, &m->blk_cap, m->b_k + c->ecc_bytes + 16))
        return -1;
    ofdm_dem_set_sym_bpb(m->dem, m->rows, (int)syms);
    if (n > 0x7FFFFFFFL) n = 0x7FFFFFFFL;
    rc = ofdm_dem_frame(m->dem, x, (int)n, (int)start, m->pwire, kmax * W, &di);
    ofdm_dem_set_sym_bpb(m->dem, 0, 0);
    if (rc < 0) return 0;
    msg_len = c->seq_bytes + c->chunk_bytes;
    for (k = 0; k < kmax; k++) {                     /* chunk k once the capture held all of its bits */
        if ((k + 1) * W > di.n_bytes) break;
        rc = ofdm_frame_decode_il(m->rs, m->pwire + (size_t)k * (size_t)W, W, m->b_depth, m->b_k, c->ecc_bytes,
                                  msg_len, m->msg, msg_len, m->blk, &errata);
        if (rc < c->seq_bytes) break;
        for (i = 0, seq = 0; i < c->seq_bytes; i++) seq = (seq << 8) | m->msg[i];
        if (seq != k) break;
        memcpy(body + (size_t)k * (size_t)c->chunk_bytes, m->msg + c->seq_bytes, (size_t)c->chunk_bytes);
        got++;
    }
    if (evm_pct) *evm_pct = di.evm * 100.0;
    if (got > 0 && got < kmax) {                     /* EVM over this frame's own symbols, not the air after it */
        long s2, st2;
        span(m, step0, (long)got * W * 8, &s2, &st2);
        if (s2 <= syms) {
            ofdm_dem_set_sym_bpb(m->dem, m->rows, (int)s2);
            if (ofdm_dem_frame(m->dem, x, (int)n, (int)start, m->pwire, kmax * W, &di) >= 0 && evm_pct) *evm_pct = di.evm * 100.0;
            ofdm_dem_set_sym_bpb(m->dem, 0, 0);
        }
    }
    return got;
}

int mel_step_syms(const mel *m, long step) { return m ? m->dur_syms[step % m->n_steps] : 0; }
double mel_symbol_s(const mel *m) { return m ? (double)m->oc.symbol_samples / (double)m->oc.sample_rate : 0.0; }
