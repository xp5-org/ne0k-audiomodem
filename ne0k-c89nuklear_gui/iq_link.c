/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* iq_link.c -- the complex-baseband OFDM link, ported from the Qt app's engine/iq_link.py, ofdm_cx.py and iq_phy.py.
 * See iq_link.h.  Each function names the Python it follows; the blocking Python loops are state machines here,
 * stepped by iql_poll, and the frames the Python threads read from shared queues are dispatched once as they decode. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ofdm_cxmod.h"
#include "ofdm_cxsync.h"
#include "ofdm_cxdem.h"
#include "ofdm_cxprobe.h"
#include "iq_link.h"

#define NT_MAX    6          /* tables a receiver tries: _adopt_rx keeps 4 + the base, negotiate 3 */
#define NHITS     64
#define NFR       64         /* frames one search may report */
#define QUAL_MAX  64         /* IqLink._qual */
#define SEEN_MAX  256        /* IqLink._ctl_seen */
#define NEGQ      64
#define DELIV_MAX 64         /* IqLink._delivered */
#define STORE_MAX (4 * 4096) /* IqLink._store, trimmed by 4096 past this */
#define PING_MAX  64
#define STATQ     8
#define MAX_CHUNK 4080
#define NO_TOKEN  0xFFFF
#define BAT_VERSION 2
#define DEAD_HREL 0.1
#define ARQ_MARGIN_DB 3.0
#define HOP_S     0.05       /* CxReceiver hop_s */
#define PROBE_CAP_S 4.0      /* CxProber max_capture_s */
#define DIV_LAG_S   1.0      /* chain 2 this far behind chain 1 is not waited for */
#define DIV_DROP_RUN 8       /* combined frames in a row without chain 2 before its line-up is checked again */
#define RETRY_S   3.0        /* negotiate retry_s */
#define KEEPER_S  2.0        /* mesh_node._keeper: a failed peer link is replaced this often */
#define NEVER     1e300

static const unsigned char M_MSG[4] = { 'I', 'Q', 'M', '1' }, M_BAT[4] = { 'I', 'Q', 'B', '1' },
    M_READY[4] = { 'I', 'Q', 'R', '1' }, M_PING[4] = { 'I', 'Q', 'P', '1' }, M_POLL[4] = { 'I', 'Q', 'Q', '1' },
    M_STAT[4] = { 'I', 'Q', 'S', '1' };

/* ------------------------------------------------------------------ small helpers */

static unsigned long crc_tab[256];
static int crc_ready;
static unsigned long crc32b(const unsigned char *p, long n)       /* zlib.crc32 */
{
    unsigned long c = 0xFFFFFFFFUL;
    long k;
    if (!crc_ready) {
        unsigned long v;
        int i, j;
        for (i = 0; i < 256; i++) {
            v = (unsigned long)i;
            for (j = 0; j < 8; j++) v = (v & 1) ? 0xEDB88320UL ^ (v >> 1) : v >> 1;
            crc_tab[i] = v;
        }
        crc_ready = 1;
    }
    for (k = 0; k < n; k++) c = crc_tab[(c ^ p[k]) & 0xFF] ^ (c >> 8);
    return (c ^ 0xFFFFFFFFUL) & 0xFFFFFFFFUL;
}

static unsigned long table_id(const int *bat, int n)              /* ofdm_cx.table_id */
{
    unsigned char b[4096];
    int k;
    for (k = 0; k < n && k < 4096; k++) b[k] = (unsigned char)bat[k];
    return crc32b(b, n);
}

static void put16(unsigned char *p, unsigned long v) { p[0] = (unsigned char)(v >> 8); p[1] = (unsigned char)v; }
static void put32(unsigned char *p, unsigned long v)
{ p[0] = (unsigned char)(v >> 24); p[1] = (unsigned char)(v >> 16); p[2] = (unsigned char)(v >> 8); p[3] = (unsigned char)v; }
static unsigned long get16(const unsigned char *p) { return ((unsigned long)p[0] << 8) | p[1]; }
static unsigned long get32(const unsigned char *p)
{ return ((unsigned long)p[0] << 24) | ((unsigned long)p[1] << 16) | ((unsigned long)p[2] << 8) | p[3]; }
static void putf32(unsigned char *p, double v)                     /* struct ">f" */
{
    float f = (float)v;
    unsigned long u;
    unsigned char b[4];
    memcpy(b, &f, 4);
    { unsigned long one = 1; if (*(unsigned char *)&one) u = ((unsigned long)b[3] << 24) | ((unsigned long)b[2] << 16) | ((unsigned long)b[1] << 8) | b[0];
      else u = ((unsigned long)b[0] << 24) | ((unsigned long)b[1] << 16) | ((unsigned long)b[2] << 8) | b[3]; }
    put32(p, u);
}
static double getf32(const unsigned char *p)
{
    unsigned long u = get32(p), one = 1;
    unsigned char b[4];
    float f;
    if (*(unsigned char *)&one) { b[0] = (unsigned char)u; b[1] = (unsigned char)(u >> 8); b[2] = (unsigned char)(u >> 16); b[3] = (unsigned char)(u >> 24); }
    else { b[3] = (unsigned char)u; b[2] = (unsigned char)(u >> 8); b[1] = (unsigned char)(u >> 16); b[0] = (unsigned char)(u >> 24); }
    memcpy(&f, b, 4);
    return f;
}

static int dcmp(const void *a, const void *b)
{ double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static double median(double *v, int n)                             /* np.median: mean of the middle two */
{
    qsort(v, (size_t)n, sizeof(double), dcmp);
    return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

static int bsum(const int *b, int n) { int s = 0, k; for (k = 0; k < n; k++) s += b[k]; return s; }

/* ------------------------------------------------------------------ config */

void iql_cfg_default(iql_cfg *c, int rate, int node_id, int peer_id)
{
    double edge = (double)(long)(rate * 0.42);
    memset(c, 0, sizeof *c);
    c->node_id = node_id; c->peer_id = peer_id;
    c->initiator = node_id < peer_id;
    c->hs_timeout_s = 300.0;
    c->fs = rate; c->band_lo = -edge; c->band_hi = edge;
    c->n_fft = 256; c->cp_ratio = 0.25; c->taper_ms = 0.08; c->pilot_spacing = 8; c->dc_null = 1;
    c->sync_period = 32; c->ecc_bytes = 16; c->chunk_bytes = 2040; c->ctl_chunk_bytes = 512; c->seq_bytes = 2;
    c->ctl_repeat_s = 0.0; c->frame_gap_ms = 20.0; c->gapless = 1; c->fec = 2;
    c->max_cfo_bins = 16; c->sc_threshold = 0.25; c->sc_ncc_min = 0.10;
    c->window_late = 0; c->track = 1; c->iterate = 0; c->iterate_win = 2; c->erasures = 1;
    c->default_bits = 2; c->max_bits = 6; c->probe_syms = 64; c->meas_syms = 32; c->snr_margin_db = 7.0;
    c->max_rtd_s = 15.0; c->reprobe_s = 60.0; c->arq_rounds = 8; c->duplex_full = 1;
    c->tx_rms = 0.2;
}

/* ofdm_cx.build_cfg.  The taper is set in time, so at a wide rate it may be more samples than the CP allows: it then
   shrinks to a quarter of the CP, the same on both ends since both derive it from the same geometry */
static int build_cfg(ofdm_cxcfg *x, const iql_cfg *c, int chunk)
{
    double tap = c->taper_ms;
    int pass;
    for (pass = 0; pass < 2; pass++) {
        if (ofdm_cxcfg_build(x, c->n_fft, c->cp_ratio, c->band_lo, c->band_hi, c->pilot_spacing, c->fs, c->ecc_bytes,
                             chunk, c->seq_bytes, tap, c->frame_gap_ms, c->sync_period, c->dc_null)) return -1;
        if (x->c.taper_samples * 4 <= x->c.cp_len) return 0;
        tap = 1000.0 * (double)(x->c.cp_len / 4) / (double)c->fs;
    }
    return -2;
}

static const double FEC_GAIN_DB[4] = { 0.0, 4.0, 3.0, 2.5 };

/* ------------------------------------------------------------------ CxModem */

typedef struct {
    ofdm_cxcfg x;
    int *bat, nd;
    ofdm_cxmod *m;
    void *mem;
    long frame_samples;
} cxm;

static void cxm_close(cxm *m) { free(m->mem); free(m->bat); memset(m, 0, sizeof *m); }

static int cxm_open(cxm *m, const iql_cfg *c, int chunk, const int *bat)
{
    size_t need;
    int k;
    memset(m, 0, sizeof *m);
    if (build_cfg(&m->x, c, chunk)) return -1;
    m->nd = m->x.c.n_data_carriers;
    m->bat = (int *)malloc(sizeof(int) * (size_t)m->nd);
    if (!m->bat) return -1;
    for (k = 0; k < m->nd; k++) m->bat[k] = bat ? bat[k] : c->default_bits;
    need = ofdm_cxmod_workspace_tx(&m->x, m->bat, c->fec, c->tx_div ? 2 : 1);
    if (!need || !(m->mem = malloc(need)) || ofdm_cxmod_init_tx(&m->m, m->mem, need, &m->x, m->bat, c->fec, c->tx_div ? 2 : 1)) { cxm_close(m); return -1; }
    m->frame_samples = ofdm_cxmod_frame_samples(m->m);
    return 0;
}

/* unscaled samples, interleaved; *n gets the complex count.  NULL on failure.  With two TX chains, *x2 gets chain 2's
   samples, the same length, else 0; x2 may be 0 for one chain. */
static double *cxm_encode2(cxm *m, const unsigned char *d, int n, unsigned long seq0, int gap, long *nout, double **x2)
{
    long ns = ofdm_cxmod_signal_samples_ex(m->m, n, gap);
    double *o, *o2 = 0;
    int two = ofdm_cxmod_ntx(m->m) == 2;
    if (x2) *x2 = 0;
    if (two && !x2) return 0;
    if (ns <= 0 || !(o = (double *)calloc((size_t)(2 * ns), sizeof(double)))) return 0;
    if (two && !(o2 = (double *)calloc((size_t)(2 * ns), sizeof(double)))) { free(o); return 0; }
    if (ofdm_cxmod_encode_tx(m->m, d, n, seq0, gap, o, o2, ns) != ns) { free(o); free(o2); return 0; }
    *nout = ns;
    if (x2) *x2 = o2;
    return o;
}

/* ------------------------------------------------------------------ CxReceiver's demodulators (_Dem) */

typedef struct {
    int serial;
    unsigned long id;
    int bits, nd, chunk;
    int *bat;
    ofdm_cxcfg x;
    ofdm_cxdem *d;
    void *mem, *dmem;             /* dmem: the receive-diversity workspace, div_mode on */
    int body_syms;
    long frame_samples;
} cxd;

static int dem_serial;

static void cxd_free(cxd *d) { if (!d) return; free(d->mem); free(d->dmem); free(d->bat); free(d); }

static cxd *cxd_new(const iql_cfg *c, int chunk, const int *bat)
{
    cxd *d = (cxd *)calloc(1, sizeof(cxd));
    size_t need;
    int k, w0;
    if (!d) return 0;
    if (build_cfg(&d->x, c, chunk)) { free(d); return 0; }
    d->nd = d->x.c.n_data_carriers; d->chunk = chunk;
    if (!(d->bat = (int *)malloc(sizeof(int) * (size_t)d->nd))) { free(d); return 0; }
    for (k = 0; k < d->nd; k++) d->bat[k] = bat[k];
    d->id = table_id(d->bat, d->nd); d->bits = bsum(d->bat, d->nd);
    need = ofdm_cxdem_workspace_tx(&d->x, d->bat, c->fec, c->tx_div ? 2 : 1);
    if (!need || !(d->mem = malloc(need)) || ofdm_cxdem_init_tx(&d->d, d->mem, need, &d->x, d->bat, c->fec, c->tx_div ? 2 : 1)) { cxd_free(d); return 0; }
    ofdm_cxdem_set_erasures(d->d, c->erasures ? 1 : 0);
    ofdm_cxdem_set_tracking(d->d, c->track ? 3 : 0);
    w0 = c->window_late ? (d->x.c.cp_len - 2 > 0 ? d->x.c.cp_len - 2 : 0) : -1;     /* ofdm_cx.window_offset */
    if (ofdm_cxdem_set_window(d->d, w0) < 0) { cxd_free(d); return 0; }
    ofdm_cxdem_set_iterate(d->d, c->fec ? c->iterate : 0, c->iterate_win > 0 ? c->iterate_win : 2);
    if (c->div_mode) {
        size_t dn = ofdm_cxdem_div_workspace(&d->x);
        if (!dn || !(d->dmem = malloc(dn)) || ofdm_cxdem_set_diversity(d->d, c->div_mode == 2 ? OFDM_CXDEM_DIV_SELECT : OFDM_CXDEM_DIV_MRC, d->dmem, dn)) { cxd_free(d); return 0; }
    }
    d->body_syms = ofdm_cxdem_body_syms(d->d);
    d->frame_samples = ofdm_cxdem_frame_samples(d->d);
    d->serial = ++dem_serial;
    return d;
}

/* ------------------------------------------------------------------ frames (CxFrame) */

typedef struct {
    long index, seq;
    int ok, errata, bits, erased, has_q, plen;
    double evm, cfo, cfo_hz, score;
    unsigned long table, qtable;
    double *qs, *qh;              /* per data carrier */
    unsigned char *payload;
} iql_frame;

static int frame_alloc(iql_frame *f, int nd)
{
    memset(f, 0, sizeof *f);
    f->qs = (double *)calloc((size_t)nd, sizeof(double));
    f->qh = (double *)calloc((size_t)nd, sizeof(double));
    f->payload = (unsigned char *)calloc(MAX_CHUNK, 1);
    return f->qs && f->qh && f->payload ? 0 : -1;
}
static void frame_free(iql_frame *f) { free(f->qs); free(f->qh); free(f->payload); }
static void frame_copy(iql_frame *d, const iql_frame *s, int nd)
{
    double *qs = d->qs, *qh = d->qh;
    unsigned char *p = d->payload;
    *d = *s; d->qs = qs; d->qh = qh; d->payload = p;
    memcpy(qs, s->qs, sizeof(double) * (size_t)nd); memcpy(qh, s->qh, sizeof(double) * (size_t)nd);
    memcpy(p, s->payload, (size_t)s->plen);
}

/* ------------------------------------------------------------------ the link */

typedef struct { unsigned long qtable; double *sc, *hr; int erased; } qual_t;
typedef struct { long seq, index; int plen; unsigned char *p; } store_t;
typedef struct { int complete, crc_failed, probe; long index; unsigned long mid; int n; unsigned char have[8192]; int has_table; int table[1024]; } stat_t;

struct iql {
    iql_cfg c;
    iql_io io;
    int nd;                       /* data carriers */
    unsigned long seq_mask;
    double now;
    int state;
    char fail_reason[160];
    double retry_at;
    /* TX */
    cxm mod, base;                /* data at our TX table, control at the base table in ctl frames */
    int *tx_hold, have_hold;
    int ow_busy;                  /* oneway: a message is on the air, io.sent once it has drained */      /* frame_ms: a TX table that came during a message, taken when it ends */
    unsigned long base_id;
    double gain;
    unsigned long seq;
    /* RX: CxReceiver */
    ofdm_cxcfg rx_x;
    double *sc_ref;
    ofdm_cxsync *sync;
    void *smem;
    cxd *dems[NT_MAX + 1];
    int ntab, ndem, pref;
    cxd *ctl;
    int body_syms;
    long fmin, fmax, min_gap, keep, hop;
    double *buf;
    long cap, len, i0, pending, last;
    long tried_at;                /* -1: none */
    int tried[NT_MAX + 1], ntried;
    int has_held_bad;
    iql_frame held_bad, out[NFR + 1];
    ofdm_cxsync_hit hits[NHITS];
    unsigned char chunk[MAX_CHUNK];
    long rx_total;
    /* the probe: CxProber + a complex history */
    ofdm_cxprobe *prober;
    void *pmem;
    long probe_samples, max_cap;
    double *hist, *hscratch, *parr;
    long hcap;
    double probe_t;
    long want_probe;              /* -1 none */
    int *neg_rx;                  /* the RX table negotiate settled (NULL none) */
    /* negotiation */
    int negotiating, neg_ok;
    int ninit;
    double n_t0, n_end, n_rtd, n_backoff, n_heard_at, n_done_at, n_next_act, n_last_tick, n_far_snr, n_far_cfo;
    long n_start, n_since_probe, n_probe_gap;
    unsigned n_token, n_heard_token;
    unsigned ping_tok[PING_MAX];
    double ping_at[PING_MAX];
    int nping;
    int *rx_bat, *tx_bat, *prev_bat, *bat_sent;
    int have_rx_bat, have_tx_bat, have_bat_sent;
    double res_snr, res_cfo;
    int have_res;
    int peer_has, sent_ready, settled, need_reply;
    unsigned long seen_tables[32];
    int nseen_tables;
    iql_frame *negq[NEGQ];
    int nnegq;
    double late_ready_t;
    /* ARQ responder */
    qual_t qual[QUAL_MAX];
    int nqual;
    unsigned char seen_magic[SEEN_MAX][4];
    long seen_seq[SEEN_MAX];
    int nseen, seen_i;
    store_t *store;
    int nstore;
    unsigned long deliv_mid[DELIV_MAX];
    long deliv_s0[DELIV_MAX];
    int ndeliv;
    unsigned long msg_id;
    /* ARQ sender (send_reliable) */
    int aq;                       /* 0 idle, 1 poll due, 2 draining, 3 waiting for STAT */
    unsigned char *blob;
    long blob_len, aq_s0, aq_since;
    int aq_n, aq_r, aq_npoll, aq_miss, aq_rounds, aq_resent, aq_updates, aq_unanswered;
    unsigned long aq_mid;
    double aq_t0, aq_until;
    stat_t statq[STATQ];
    int nstatq;
    /* counters */
    long frames_ok, frames_bad, arq_ok, arq_fail, delivered, tx_frames, tx_probes, table_updates;
    /* receive diversity: chain 2 beside the buffer, its own sync hits, the skew that lines it up */
    double *b1, *hist1;           /* chain 2: the search buffer from chain-2 index j0, and its probe history */
    long len1, j0, rx_total1;
    long skew;                    /* chain-2 index of chain-1 index 0, valid while skew_ok */
    int skew_ok, nskew;
    long skew_v[5];               /* the last pairs' measured skews, for the median */
    long max_skew, div_frames, div_rescued, div_pairs, div_dropped;
    int div_last, div_drop_run;
    double div_snr0, div_snr1;
    int div_pick;
    ofdm_cxsync_hit hits1[NHITS];
    double *parr1;
    long stbc_frames;
    double stbc_p1, stbc_p2;
};

static void lg(iql *h, const char *s) { if (h->io.log) h->io.log(h->io.u, s); }

/* ------------------------------------------------------------------ TX (IqLink.send / _tx) */

/* x on TX chain 1 and, with tx_div, x2 on chain 2, silent where x2 is 0 */
static int play_iq2(iql *h, const double *x, const double *x2, long n, double gain)
{
    size_t sz = sizeof(float) * (size_t)(n > 0 ? n : 1);
    float *i = (float *)malloc(sz), *q = (float *)malloc(sz), *i2 = 0, *q2 = 0;
    long k;
    int rc, two = h->c.tx_div != 0;
    if (two) { i2 = (float *)calloc(1, sz); q2 = (float *)calloc(1, sz); }
    if (!i || !q || (two && (!i2 || !q2))) { free(i); free(q); free(i2); free(q2); return -1; }
    for (k = 0; k < n; k++) { i[k] = (float)(x[2 * k] * gain); q[k] = (float)(x[2 * k + 1] * gain); }
    if (two && x2) for (k = 0; k < n; k++) { i2[k] = (float)(x2[2 * k] * gain); q2[k] = (float)(x2[2 * k + 1] * gain); }
    if (two) rc = h->io.play2 ? h->io.play2(h->io.u, i, q, i2, q2, n) : -1;
    else rc = h->io.play ? h->io.play(h->io.u, i, q, n) : -1;
    free(i); free(q); free(i2); free(q2);
    return rc;
}

static int play_iq(iql *h, const double *x, long n, double gain) { return play_iq2(h, x, 0, n, gain); }

/* frames NUL-padded to whole chunks at modem m from seq0 (-1: the running counter); returns seq0, *nf the frame count */
static long tx_send(iql *h, const unsigned char *d, long n, long seq0, cxm *m, int keep_seq, double repeat_s, int *nf)
{
    long s0, ns = 0, gap, tot, k, rep;
    int nfr, pb = m->x.c.chunk_bytes;
    double *x, *y, *x2 = 0, *y2 = 0;
    s0 = seq0 < 0 ? (long)h->seq : (long)((unsigned long)seq0 & h->seq_mask);
    nfr = n > 0 ? (int)((n + pb - 1) / pb) : 1;
    if (!keep_seq) h->seq = ((unsigned long)s0 + (unsigned long)nfr) & h->seq_mask;
    x = cxm_encode2(m, d, (int)n, (unsigned long)s0, h->c.gapless ? 0 : 1, &ns, &x2);
    if (!x) { lg(h, "iq: encode failed"); if (nf) *nf = nfr; return s0; }
    gap = h->c.gapless ? m->x.c.frame_gap_samples : 0;
    rep = repeat_s > 0 ? (long)(repeat_s * h->c.fs) : -1;
    tot = gap + ns + gap;
    if (rep >= 0) tot = 2 * tot + rep;
    y = (double *)calloc((size_t)(2 * tot), sizeof(double));
    if (x2) y2 = (double *)calloc((size_t)(2 * tot), sizeof(double));
    if (y && (!x2 || y2)) {
        memcpy(y + 2 * gap, x, sizeof(double) * (size_t)(2 * ns));
        if (y2) memcpy(y2 + 2 * gap, x2, sizeof(double) * (size_t)(2 * ns));
        if (rep >= 0) for (k = 0; k < 2 * (gap + ns + gap); k++) {
            y[2 * (gap + ns + gap + rep) + k] = y[k];
            if (y2) y2[2 * (gap + ns + gap + rep) + k] = y2[k];
        }
        play_iq2(h, y, y2, tot, h->gain);
    }
    free(y); free(y2);
    free(x); free(x2);
    h->tx_frames += nfr * (rep >= 0 ? 2 : 1);
    if (nf) *nf = nfr;
    return s0;
}

/* send_message: magic + len + data + crc32 */
static long tx_message(iql *h, const unsigned char *magic, const unsigned char *d, long n, cxm *m, double repeat_s, int *nf)
{
    unsigned char *b = (unsigned char *)malloc((size_t)(n + 12));
    long s0;
    if (!b) return -1;
    memcpy(b, magic, 4); put32(b + 4, (unsigned long)n);
    if (n) memcpy(b + 8, d, (size_t)n);
    put32(b + 8 + n, crc32b(d, n));
    s0 = tx_send(h, b, n + 12, -1, m, 0, repeat_s, nf);
    free(b);
    return s0;
}

static void tx_probe(iql *h)                                       /* send_probe */
{
    double *x = (double *)calloc((size_t)(2 * h->probe_samples), sizeof(double));
    if (!x) return;
    if (ofdm_cxprobe_build(h->prober, x, h->probe_samples) == h->probe_samples) play_iq(h, x, h->probe_samples, h->gain);
    free(x);
    h->probe_t = h->now;
    h->tx_probes++;
}

/* ---- frames sized in time, ofdm.frame_ms: the chunk of a table, the same at both ends ---- */

static int body_syms_at(const iql *h, const int *bat, int chunk)   /* -1 when the geometry or table refuses */
{
    ofdm_cxcfg x;
    int ds, body;
    if (build_cfg(&x, &h->c, chunk) || ofdm_cxmod_plan_syms_tx(&x, bat, h->c.fec, h->c.tx_div ? 2 : 1, &ds, &body)) return -1;
    return body;
}

static int fit_chunk(const iql *h, const int *bat, int syms)         /* the largest chunk whose body fits syms */
{
    int lo = 16, hi = MAX_CHUNK, best = -1, mid, b;
    while (lo <= hi) {
        mid = lo + (hi - lo) / 2;
        b = body_syms_at(h, bat, mid);
        if (b > 0 && b <= syms) { best = mid; lo = mid + 1; } else hi = mid - 1;
    }
    return best;
}

/* frame_ms of body symbols, grown to hold frame_min_bytes up to frame_max_ms; chunk_bytes with frame_ms off.
   bat NULL: default_bits on every carrier */
static int iq_chunk(const iql *h, const int *bat)
{
    ofdm_cxcfg x;
    static int dflt[1024];
    double sym_ms, mx = h->c.frame_max_ms > h->c.frame_ms ? h->c.frame_max_ms : h->c.frame_ms;
    int syms, max_syms, c, k;
    if (h->c.frame_ms <= 0.0 || build_cfg(&x, &h->c, 16)) return h->c.chunk_bytes;
    if (!bat) {
        if (x.c.n_data_carriers > 1024) return h->c.chunk_bytes;
        for (k = 0; k < x.c.n_data_carriers; k++) dflt[k] = h->c.default_bits;
        bat = dflt;
    }
    sym_ms = 1000.0 * (double)x.c.symbol_samples / h->c.fs;
    syms = (int)floor(h->c.frame_ms / sym_ms + 0.5); if (syms < 1) syms = 1;
    max_syms = (int)floor(mx / sym_ms + 0.5); if (max_syms < syms) max_syms = syms;
    c = fit_chunk(h, bat, syms);
    if (c < h->c.frame_min_bytes) {                               /* the floor, inside frame_max_ms */
        int b = body_syms_at(h, bat, h->c.frame_min_bytes > MAX_CHUNK ? MAX_CHUNK : h->c.frame_min_bytes);
        if (b > 0 && b <= max_syms) c = fit_chunk(h, bat, b);
    }
    return c > 0 ? c : 16;
}

static int set_tx_bat(iql *h, const int *bat)                      /* set_tx_bat (NULL: default_bits) */
{
    cxm m;
    char s[120];
    if (h->c.frame_ms > 0.0 && h->aq && bat) {   /* the message's frames are cut at its chunk: the table waits for its end */
        if (!h->tx_hold) h->tx_hold = (int *)malloc(sizeof(int) * (size_t)h->nd);
        if (!h->tx_hold) return -1;
        if (!h->have_hold || memcmp(h->tx_hold, bat, sizeof(int) * (size_t)h->nd))
            lg(h, "iq: frame_ms: the new TX table waits for the end of the message in flight");
        memcpy(h->tx_hold, bat, sizeof(int) * (size_t)h->nd); h->have_hold = 1;
        return 0;
    }
    if (cxm_open(&m, &h->c, iq_chunk(h, bat), bat)) { lg(h, "iq: TX table refused by ofdm_cxmod"); return -1; }
    cxm_close(&h->mod);
    h->mod = m;
    if (h->c.frame_ms > 0.0) {
        sprintf(s, "iq: frame_ms %g: TX frames of %d B, %ld samples", h->c.frame_ms, h->mod.x.c.chunk_bytes, h->mod.frame_samples);
        lg(h, s);
    }
    return 0;
}

/* ------------------------------------------------------------------ RX (CxReceiver) */

static void rx_reset(iql *h, long index)
{
    h->len = 0; h->i0 = index; h->pending = 0; h->last = -1000000000L;
    h->tried_at = -1; h->ntried = 0; h->has_held_bad = 0;
}

/* set_tables (+ the control modem set_ctl added): tables[0] preferred; duplicates dropped; the buffer is kept */
static int rx_set_tables(iql *h, int **tables, int nt)
{
    cxd *nd_[NT_MAX + 1];
    int n = 0, k, j;
    unsigned long id;
    for (k = 0; k < nt && n < NT_MAX; k++) {
        cxd *got = 0;
        id = table_id(tables[k], h->nd);
        for (j = 0; j < n; j++) if (nd_[j]->id == id) break;
        if (j < n) continue;
        for (j = 0; j < h->ntab; j++) if (h->dems[j] && h->dems[j]->id == id) { got = h->dems[j]; h->dems[j] = 0; break; }
        if (!got) got = cxd_new(&h->c, iq_chunk(h, tables[k]), tables[k]);
        if (!got) { lg(h, "iq: receiver table refused by ofdm_cxdem"); continue; }
        nd_[n++] = got;
    }
    if (!n) return -1;
    for (j = 0; j < h->ntab; j++) cxd_free(h->dems[j]);
    for (j = 0; j < n; j++) h->dems[j] = nd_[j];
    h->ntab = n;
    h->ndem = n;
    if (h->ctl) h->dems[h->ndem++] = h->ctl;
    h->pref = 0;
    h->body_syms = h->dems[0]->body_syms; h->fmin = h->fmax = h->dems[0]->frame_samples;
    for (j = 1; j < h->ndem; j++) {
        if (h->dems[j]->body_syms < h->body_syms) h->body_syms = h->dems[j]->body_syms;
        if (h->dems[j]->frame_samples < h->fmin) h->fmin = h->dems[j]->frame_samples;
        if (h->dems[j]->frame_samples > h->fmax) h->fmax = h->dems[j]->frame_samples;
    }
    h->min_gap = ofdm_frame_min_gap(&h->rx_x.c, h->body_syms);
    h->keep = h->fmin + 2 * h->rx_x.c.symbol_samples + 2 * h->rx_x.c.taper_samples;
    h->hop = (long)(HOP_S * h->c.fs);
    if (h->hop < h->rx_x.c.symbol_samples) h->hop = h->rx_x.c.symbol_samples;
    return 0;
}

static int *rx_table_by_id(iql *h, unsigned long id)
{
    int k;
    for (k = 0; k < h->ntab; k++) if (h->dems[k]->id == id) return h->dems[k]->bat;
    return 0;
}

static void report(iql *h, const ofdm_cxsync_hit *hit, long a, int ok, cxd *d, const ofdm_cxdem_out *info, iql_frame *f)
{                                                                  /* CxReceiver._report */
    const ofdm_cfg *c = &h->rx_x.c;
    f->index = a; f->ok = ok;
    f->seq = ok ? (long)info->seq : -1;
    f->plen = ok ? d->chunk : 0;
    if (ok) memcpy(f->payload, h->chunk, (size_t)d->chunk);
    f->evm = info->evm; f->errata = ok ? info->errata : -1;
    f->cfo = hit->cfo; f->cfo_hz = hit->cfo * c->sc_spacing_hz; f->score = hit->score;
    f->table = ok ? d->id : 0; f->bits = ok ? d->bits : 0; f->erased = ok ? info->erased : 0;
    f->has_q = ofdm_cxdem_carrier_quality(d->d, f->qs, f->qh) >= 0;
    f->qtable = d->id;
}

/* ------------------------------------------------------------------ receive diversity
 *
 * Chain 2 is counted from its first sample after iql_div_reset; skew maps a chain-1 index to it.  The skew is found
 * once from one frame both chains decode alone to the same sequence number and bytes, so a gapless run of look-alike
 * preambles cannot pair the wrong frames, then follows the median of the last pairs of sync hits.  After that each
 * frame is demodulated from both chains together, and a frame only chain 2's sync found is demodulated too. */

static int div_live(const iql *h) { return h->c.div_mode && h->b1 != 0; }

/* chain 2 for a frame at chain-1 index a, f samples: 1 held, 0 still coming, -1 not to be had */
static int div_has(const iql *h, long a, long f)
{
    long b, end1;
    if (!div_live(h) || !h->skew_ok) return -1;
    b = a + h->skew;
    end1 = h->j0 + h->len1;
    if (b < h->j0) return -1;
    if (b + f <= end1) return 1;
    if (end1 - h->skew + (long)(DIV_LAG_S * h->c.fs) < h->i0 + h->len) return -1;     /* chain 2 stalled */
    return 0;
}

static int lcmp_skew(const void *a, const void *b) { long x = *(const long *)a, y = *(const long *)b; return x < y ? -1 : x > y; }

/* a pair of hits, chain-1 a and chain-2 b, measured b - a while lined up: the median of the last five */
static void div_track(iql *h, long m)
{
    long v[5];
    int k, n;
    if (h->nskew < 5) h->skew_v[h->nskew++] = m;
    else { memmove(h->skew_v, h->skew_v + 1, sizeof(long) * 4); h->skew_v[4] = m; }
    n = h->nskew;
    for (k = 0; k < n; k++) v[k] = h->skew_v[k];
    qsort(v, (size_t)n, sizeof(long), lcmp_skew);
    h->skew = v[n / 2];
    h->div_pairs++;
}

/* chain 1 decoded a frame at a with d: line chain 2 up from it, or follow the line-up */
static void div_pair(iql *h, long a, cxd *d, int k1, const unsigned char *pay, unsigned long seq)
{
    const ofdm_cfg *c = &h->rx_x.c;
    long best = -1, bd = 0;
    int j;
    if (!div_live(h)) return;
    for (j = 0; j < k1; j++) {
        long b = h->j0 + h->hits1[j].start, dist = h->skew_ok ? labs(b - a - h->skew) : labs(b - a);
        if (dist > (h->skew_ok ? (long)c->cp_len : h->max_skew)) continue;
        if (h->skew_ok) { if (best < 0 || dist < bd) { best = b; bd = dist; } continue; }
        /* not lined up: chain 2 alone must decode the same frame */
        if (h->hits1[j].start + d->frame_samples <= h->len1) {
            ofdm_cxdem_out info;
            unsigned char tmp[MAX_CHUNK];
            memset(&info, 0, sizeof info);
            if (ofdm_cxdem_frame(d->d, h->b1, (int)h->len1, h->hits1[j].start, h->hits1[j].cfo, tmp, d->chunk, &info) == 0
                && info.seq == seq && !memcmp(tmp, pay, (size_t)d->chunk)) {
                char s[160];
                h->skew = b - a; h->skew_ok = 1; h->nskew = 0; h->div_drop_run = 0;
                div_track(h, b - a);
                sprintf(s, "iq: diversity: chain 2 lined up, %+ld samples from chain 1, from frame %lu decoded on both", b - a, seq);
                lg(h, s);
                return;
            }
        }
    }
    if (best >= 0) div_track(h, best - a);
}

/* after a combined frame: its per-chain SNR; chain 2 left out DIV_DROP_RUN frames in a row while its sync still fires
   means the line-up is off, so it is found again */
static void div_after(iql *h, cxd *d)
{
    double s0, s1;
    int pick;
    long fr;
    if (ofdm_cxdem_div_info(d->d, &s0, &s1, &pick, &fr) != 1) return;
    h->div_frames++; h->div_last = 1;
    h->div_snr0 = s0; h->div_snr1 = s1; h->div_pick = pick;
    if (s1 > -99.0 && (s1 < -6.0 || s1 < s0 - 10.0)) { h->div_dropped++; h->div_drop_run++; }
    else h->div_drop_run = 0;
    if (h->div_drop_run >= DIV_DROP_RUN && h->skew_ok) {
        h->skew_ok = 0; h->nskew = 0; h->div_drop_run = 0;
        lg(h, "iq: diversity: chain 2 left out of the last frames; lining it up again");
    }
}

/* chain-2 hits no chain-1 hit stands beside: frames chain 1's sync missed, in chain-1 positions; ascending start kept */
static int div_rescue(iql *h, int k, int k1, unsigned char *resc)
{
    const ofdm_cfg *c = &h->rx_x.c;
    int j, i, m;
    for (i = 0; i < k; i++) resc[i] = 0;
    if (!div_live(h) || !h->skew_ok) return k;
    for (j = 0; j < k1 && k < NHITS; j++) {
        long st = h->j0 + h->hits1[j].start - h->skew - h->i0;
        int near = 0;
        if (st < 0 || st >= h->len) continue;
        for (i = 0; i < k && !near; i++) if (labs(h->hits[i].start - st) < c->symbol_samples) near = 1;
        if (near) continue;
        for (m = k; m > 0 && h->hits[m - 1].start > st; m--) { h->hits[m] = h->hits[m - 1]; resc[m] = resc[m - 1]; }
        h->hits[m] = h->hits1[j]; h->hits[m].start = (int)st; resc[m] = 1;
        k++;
    }
    return k;
}

/* chain 2 kept from where chain 1's buffer starts, or while not lined up as long as chain 1's plus the skew range */
static void div_trim(iql *h)
{
    long cut;
    if (!div_live(h)) return;
    if (h->skew_ok) cut = h->i0 + h->skew - h->rx_x.c.symbol_samples - h->j0;
    else cut = h->len1 - (h->len + h->max_skew);
    if (cut <= 0) return;
    if (cut > h->len1) cut = h->len1;
    memmove(h->b1, h->b1 + 2 * cut, sizeof(double) * (size_t)(2 * (h->len1 - cut)));
    h->len1 -= cut; h->j0 += cut;
}

static int was_tried(const int *t, int n, int s) { int k; for (k = 0; k < n; k++) if (t[k] == s) return 1; return 0; }

static int rx_search(iql *h, int final)                            /* CxReceiver._search: frames into h->out */
{
    const ofdm_cfg *c = &h->rx_x.c;
    long n = h->len, cut, held = -1;
    int k, j, nout = 0, k1 = 0;
    unsigned char resc[NHITS];
    k = ofdm_cxsync_find(h->sync, h->buf, (int)n, h->body_syms, h->c.sc_threshold, h->c.sc_ncc_min, h->hits, NHITS);
    if (k < 0) k = 0;
    if (div_live(h) && h->len1 > 0) {
        k1 = ofdm_cxsync_find(h->sync, h->b1, (int)h->len1, h->body_syms, h->c.sc_threshold, h->c.sc_ncc_min, h->hits1, NHITS);
        if (k1 < 0) k1 = 0;
    }
    k = div_rescue(h, k, k1, resc);
    cut = n - h->keep > 0 ? n - h->keep : 0;
    for (j = 0; j < k && nout < NFR; j++) {
        const ofdm_cxsync_hit *hit = &h->hits[j];
        long a = h->i0 + hit->start;
        int order[NT_MAX + 1], no = 0, i, same, tried[NT_MAX + 1], ntried = 0, later = 0, got_i = -1, got_ok = 0, bad_ok = 0;
        cxd *got_d = 0;
        ofdm_cxdem_out info, got_info;
        iql_frame *bad = &h->out[NFR];                             /* scratch for the failed attempt */
        if (a - h->last < h->min_gap) continue;                    /* already reported */
        if (hit->start + h->fmin > n) { if (held < 0) held = hit->start; break; }
        order[no++] = h->pref;
        for (i = 0; i < h->ndem; i++) if (i != h->pref) order[no++] = i;
        same = h->tried_at >= 0 && labs(a - h->tried_at) < c->symbol_samples;
        if (same) { ntried = h->ntried; memcpy(tried, h->tried, sizeof(int) * (size_t)ntried); }
        memset(&got_info, 0, sizeof got_info);
        for (i = 0; i < no; i++) {
            cxd *d = h->dems[order[i]];
            int rc, dv;
            if (was_tried(tried, ntried, d->serial)) continue;
            if (hit->start + d->frame_samples > n) { later = 1; continue; }
            dv = div_has(h, a, d->frame_samples);
            if (dv == 0 && !final) { later = 1; continue; }            /* chain 2 still coming */
            if (ntried < NT_MAX + 1) tried[ntried++] = d->serial;
            memset(&info, 0, sizeof info);
            if (dv > 0)
                rc = ofdm_cxdem_frame_div(d->d, h->buf, (int)n, hit->start, h->b1, h->len1, a + h->skew - h->j0, hit->cfo,
                                          h->chunk, d->chunk, &info);
            else if (resc[j]) rc = -1;                                 /* a chain-2 hit wants chain 2 */
            else rc = ofdm_cxdem_frame(d->d, h->buf, (int)n, hit->start, hit->cfo, h->chunk, d->chunk, &info);
            if (dv > 0 && rc == 0) div_after(h, d);
            if (rc == 0 && h->c.tx_div && ofdm_cxdem_stbc_info(d->d, &h->stbc_p1, &h->stbc_p2) == 1) h->stbc_frames++;
            if (rc == 0) { got_i = order[i]; got_d = d; got_info = info; got_ok = 1; break; }
            /* demodulated, RS failed: booked against the table its cells fit best, the one it was most likely sent at;
               the first table tried is the one that last decoded, after an ARQ exchange the control demodulator, and
               the grader skips base-table frames */
            if (rc == -5 && (!got_d || info.evm < got_info.evm)) { got_d = d; got_info = info; }
        }
        /* a failed attempt is reported once the hit is settled; read its quality now, while that table's state holds it */
        if (same && h->has_held_bad) {                             /* the best fit before more samples arrived */
            if (got_d && !got_ok && got_info.evm < h->held_bad.evm) report(h, hit, a, 0, got_d, &got_info, bad);
            else frame_copy(bad, &h->held_bad, h->nd);
            bad_ok = 1;
        } else if (got_d && !got_ok) { report(h, hit, a, 0, got_d, &got_info, bad); bad_ok = 1; }
        if (!got_ok && later && !final) {
            if (held < 0) {                                        /* wait for the longer tables */
                held = hit->start;
                h->tried_at = a; h->ntried = ntried; memcpy(h->tried, tried, sizeof(int) * (size_t)ntried);
                h->has_held_bad = bad_ok;
                if (bad_ok) frame_copy(&h->held_bad, bad, h->nd);
            }
            continue;
        }
        if (got_ok && held >= 0 && held < hit->start) {
            /* a frame decoded after it: the held hit was no long frame; still report what it was */
            if (h->has_held_bad && h->held_bad.index != a && nout < NFR) frame_copy(&h->out[nout++], &h->held_bad, h->nd);
            held = -1;
        }
        if (same || got_ok) { h->tried_at = -1; h->ntried = 0; h->has_held_bad = 0; }
        if (got_ok) {
            report(h, hit, a, 1, got_d, &got_info, &h->out[nout++]); h->pref = got_i;
            if (resc[j]) h->div_rescued++;
            else div_pair(h, a, got_d, k1, h->chunk, got_info.seq);
        }
        else if (bad_ok) frame_copy(&h->out[nout++], bad, h->nd);
        else continue;
        h->last = a;
        { long e = hit->start + (got_ok ? got_d->frame_samples : h->fmin); if (e > cut) cut = e; }
    }
    if (held >= 0) { long e = held - c->symbol_samples > 0 ? held - c->symbol_samples : 0; if (e < cut) cut = e; }
    if (cut > 0) {
        if (cut > n) cut = n;
        memmove(h->buf, h->buf + 2 * cut, sizeof(double) * (size_t)(2 * (n - cut)));
        h->len = n - cut; h->i0 += cut;
    }
    div_trim(h);
    return nout;
}

/* ------------------------------------------------------------------ the probe */

typedef struct { int ok, div; int *bat; double snr_med, cfo_hz; long start; char summary[240]; } probe_res;

/* poll_probe: the peer's probe, if a whole one starting at or after RX index since is in the history.  1 found. */
static int poll_probe(iql *h, long since, probe_res *r)
{
    long n = h->probe_samples + (long)(0.5 * h->c.fs), s, got;
    const ofdm_cfg *c = &h->base.x.c;
    int O = c->n_occupied, rc, k, hist_bits[11] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    double *x, *a = h->parr, tmp[2048];
    ofdm_cxprobe_info info;
    if (n > h->max_cap) n = h->max_cap;
    got = h->rx_total < h->hcap ? h->rx_total : h->hcap;
    if (got > n) got = n;
    if (got < h->probe_samples) return 0;
    s = h->rx_total - got;
    for (k = 0; k < got; k++) {
        long p = (s + k) % h->hcap;
        h->hscratch[2 * k] = h->hist[2 * p]; h->hscratch[2 * k + 1] = h->hist[2 * p + 1];
    }
    x = h->hscratch;
    memset(&info, 0, sizeof info);
    rc = ofdm_cxprobe_estimate(h->prober, x, (int)got, 0.0, a, a + O, a + 2 * O, a + 3 * O, a + 4 * O, a + 5 * O, &info);
    if (rc != 0 || s + info.frame_start < since) return 0;
    r->ok = 1;
    r->start = s + info.frame_start;
    r->div = 0;
    if (div_live(h) && h->skew_ok && h->parr1) {      /* the same probe on chain 2: per carrier the SNRs add, MRC */
        long s1 = s + h->skew, j;
        ofdm_cxprobe_info i1;
        double *b = h->parr1;
        if (s1 >= 0 && s1 + got <= h->rx_total1 && h->rx_total1 - s1 <= h->hcap) {
            for (j = 0; j < got; j++) {
                long p = (s1 + j) % h->hcap;
                h->hscratch[2 * j] = h->hist1[2 * p]; h->hscratch[2 * j + 1] = h->hist1[2 * p + 1];
            }
            memset(&i1, 0, sizeof i1);
            if (ofdm_cxprobe_estimate(h->prober, h->hscratch, (int)got, 0.0, b, b + O, b + 2 * O, b + 3 * O, b + 4 * O, b + 5 * O, &i1) == 0
                && labs(i1.frame_start - info.frame_start) < c->symbol_samples) {
                for (k = 0; k < O; k++) {
                    double l0 = a[2 * O + k], l1 = b[2 * O + k];
                    double l = h->c.div_mode == 2 ? (l0 > l1 ? l0 : l1) : l0 + l1;
                    a[2 * O + k] = l;
                    a[3 * O + k] = 10.0 * log10(l > 1e-12 ? l : 1e-12);
                }
                r->div = 1;
            }
        }
    }
    k = ofdm_allocate(a + 3 * O, O, c->pilot_spacing, h->c.snr_margin_db - FEC_GAIN_DB[h->c.fec & 3], h->c.max_bits, 0.0, r->bat, h->nd);
    if (k != h->nd) return 0;
    for (k = 0; k < O && k < 2048; k++) tmp[k] = a[3 * O + k];
    r->snr_med = median(tmp, O < 2048 ? O : 2048);
    r->cfo_hz = info.cfo * c->sc_spacing_hz;
    for (k = 0; k < h->nd; k++) if (r->bat[k] >= 0 && r->bat[k] <= 10) hist_bits[r->bat[k]]++;
    sprintf(r->summary, "probe%s: SNR median %.1f dB, CFO %+.1f Hz, coherence %.2f; bits 0:%d 1:%d 2:%d 3:%d 4:%d 6:%d 8:%d 10:%d = %d per symbol",
            r->div ? " on both chains" : "", r->snr_med, r->cfo_hz, info.coherence, hist_bits[0], hist_bits[1], hist_bits[2], hist_bits[3], hist_bits[4], hist_bits[6],
            hist_bits[8], hist_bits[10], bsum(r->bat, h->nd));
    return 1;
}

/* ------------------------------------------------------------------ control messages */

static int ctl_dup(iql *h, const iql_frame *f)                     /* _ctl_dup: (magic, seq) acted on already */
{
    int k;
    for (k = 0; k < h->nseen; k++) if (h->seen_seq[k] == f->seq && !memcmp(h->seen_magic[k], f->payload, 4)) return 1;
    memcpy(h->seen_magic[h->seen_i], f->payload, 4); h->seen_seq[h->seen_i] = f->seq;
    h->seen_i = (h->seen_i + 1) % SEEN_MAX;
    if (h->nseen < SEEN_MAX) h->nseen++;
    return 0;
}

/* a single-frame message body: 1 and *body / *ln, else 0 (multi-frame or not this magic) */
static int msg_body(const iql_frame *f, const unsigned char *magic, const unsigned char **body, long *ln)
{
    long n;
    if (!f->ok || f->plen < 12 || memcmp(f->payload, magic, 4)) return 0;
    n = (long)get32(f->payload + 4);
    if (n < 0 || 8 + n + 4 > f->plen) return 0;                    /* runs into a second frame */
    if (crc32b(f->payload + 8, n) != get32(f->payload + 8 + n)) return 0;
    *body = f->payload + 8; *ln = n;
    return 1;
}

static void send_bat(iql *h, const int *bat, int have, double held_s, unsigned echo)   /* _send_bat */
{
    unsigned char b[4096];
    int k, n = h->nd;
    unsigned long held_ms;
    double hs = held_s > 0 ? held_s * 1e3 : 0.0;
    held_ms = hs > 4294967295.0 ? 0xFFFFFFFFUL : (unsigned long)hs;
    b[0] = BAT_VERSION; b[1] = (unsigned char)(have ? 1 : 0); put16(b + 2, (unsigned long)n);
    for (k = 0; k < n; k++) b[4 + k] = (unsigned char)bat[k];
    putf32(b + 4 + n, h->have_res ? h->res_snr : sqrt(-1.0));
    putf32(b + 8 + n, h->have_res ? h->res_cfo : sqrt(-1.0));
    put16(b + 12 + n, echo & 0xFFFF); put32(b + 14 + n, held_ms);
    tx_message(h, M_BAT, b, 18 + n, &h->base, h->c.ctl_repeat_s, 0);
}

/* _parse_bat: 0 ok */
static int parse_bat(iql *h, const unsigned char *d, long ln, int *bat, int *have, double *snr, double *cfo, unsigned *echo, double *held,
                     char *why)
{
    int n, k, s = 0;
    if (ln < 4) { strcpy(why, "short"); return -1; }
    n = (int)get16(d + 2);
    if (d[0] != BAT_VERSION || n != h->nd || ln != 4 + n + 14) {
        sprintf(why, "BAT message v%d n=%d len=%ld (want v%d n=%d)", d[0], n, ln, BAT_VERSION, h->nd); return -1;
    }
    for (k = 0; k < n; k++) {
        int b = d[4 + k];
        if (!(b == 0 || b == 1 || b == 2 || b == 3 || b == 4 || b == 6 || b == 8 || b == 10) || b > h->c.max_bits) { strcpy(why, "BAT message holds a bit count this profile does not allow"); return -1; }
        bat[k] = b; s += b;
    }
    if (!s) { strcpy(why, "BAT message holds an empty table"); return -1; }
    *have = d[1] & 1;
    *snr = getf32(d + 4 + n); *cfo = getf32(d + 8 + n);
    *echo = (unsigned)get16(d + 12 + n); *held = get32(d + 14 + n) / 1e3;
    return 0;
}

static void send_ready(iql *h) { tx_message(h, M_READY, 0, 0, &h->mod, h->c.ctl_repeat_s, 0); }

/* ------------------------------------------------------------------ negotiate (IqLink._negotiate) */

static double retry_now(iql *h) { return h->n_rtd >= 0 ? (RETRY_S > h->n_rtd + 1.5 ? RETRY_S : h->n_rtd + 1.5) : h->n_backoff; }
static int weak(iql *h, const int *t) { return t && bsum(t, h->nd) < h->nd; }

static void neg_begin(iql *h, int initiator, double timeout)
{
    char s[120];
    h->negotiating = 1;
    h->ninit = initiator;
    h->n_t0 = h->now; h->n_end = h->now + timeout;
    h->n_rtd = -1; h->n_backoff = RETRY_S;
    h->nping = 0; h->n_token = 0; h->n_heard_token = NO_TOKEN; h->n_heard_at = 0;
    h->n_start = h->rx_total; h->n_since_probe = h->n_start;
    h->n_probe_gap = h->probe_samples / 2;
    h->have_rx_bat = h->have_tx_bat = h->have_bat_sent = 0;
    h->have_res = 0; h->n_far_snr = h->n_far_cfo = 0;
    h->peer_has = h->sent_ready = h->settled = h->need_reply = 0;
    h->n_done_at = -1;
    h->n_next_act = initiator ? h->now : NEVER;
    h->n_last_tick = -1;
    h->nseen_tables = 0; h->nnegq = 0;
    h->state = IQL_NEG;
    sprintf(s, "iq: negotiate as %s, %d data carriers, base %d bits/sym", initiator ? "initiator" : "responder", h->nd, bsum(h->base.bat, h->nd));
    lg(h, s);
}

static void send_ping_probe(iql *h)
{
    unsigned char t[2];
    h->n_token = (h->n_token + 1) % NO_TOKEN;
    if (h->nping == PING_MAX) { memmove(h->ping_tok, h->ping_tok + 1, sizeof(unsigned) * (PING_MAX - 1)); memmove(h->ping_at, h->ping_at + 1, sizeof(double) * (PING_MAX - 1)); h->nping--; }
    h->ping_tok[h->nping] = h->n_token; h->ping_at[h->nping] = h->now; h->nping++;
    put16(t, h->n_token);
    tx_message(h, M_PING, t, 2, &h->base, 0.0, 0);
    tx_probe(h);
}

static void set_rx3(iql *h, int *a, int *b)                        /* [a] + [b if any and != a] + [base] */
{
    int *t[3], n = 0;
    t[n++] = a;
    if (b && memcmp(a, b, sizeof(int) * (size_t)h->nd)) t[n++] = b;
    t[n++] = h->base.bat;
    rx_set_tables(h, t, n);
}

static void neg_finish(iql *h)
{
    char s[200];
    int ok = h->n_done_at >= 0;
    h->negotiating = 0;
    if (!ok) {
        int *t[1];
        set_tx_bat(h, 0);
        t[0] = h->base.bat; rx_set_tables(h, t, 1);
    } else {
        if (!h->neg_rx) h->neg_rx = (int *)malloc(sizeof(int) * (size_t)h->nd);
        if (h->neg_rx) { if (h->have_rx_bat) memcpy(h->neg_rx, h->rx_bat, sizeof(int) * (size_t)h->nd); else { free(h->neg_rx); h->neg_rx = 0; } }
        h->probe_t = h->now;
    }
    h->neg_ok = ok;
    if (ok) {
        if (h->n_rtd >= 0) sprintf(s, "iq: complex link up: %d bits/symbol, rtd %.2f s", bsum(h->mod.bat, h->nd), h->n_rtd);
        else sprintf(s, "iq: complex link up: %d bits/symbol, rtd None", bsum(h->mod.bat, h->nd));
        lg(h, s);
        h->state = IQL_UP;
    } else {
        strcpy(h->fail_reason, "negotiate failed");
        sprintf(s, "iq: negotiate failed after %.0f s: the peer link starts again in %.0f s", h->now - h->n_t0, KEEPER_S);
        lg(h, s);
        h->state = IQL_FAILED;
        h->retry_at = h->now + KEEPER_S;
    }
}

static void neg_tick(iql *h)
{
    char s[300];
    double now = h->now, linger;
    int k, nq;
    probe_res pr;
    int prb[1024];
    if (h->n_last_tick >= 0 && now - h->n_last_tick < 0.1) return;   /* the Python loop sleeps 0.1 s */
    h->n_last_tick = now;
    linger = 2.0 * retry_now(h);
    if (now >= h->n_end || (h->n_done_at >= 0 && (h->settled || now >= h->n_done_at + linger))) { neg_finish(h); return; }
    nq = h->nnegq;
    /* -- what arrived: PINGs, the probe, BATs, READYs, in the Python's order -- */
    for (k = 0; k < nq; k++) {
        const unsigned char *b;
        long ln;
        if (msg_body(h->negq[k], M_PING, &b, &ln) && ln == 2) { h->n_heard_token = (unsigned)get16(b); h->n_heard_at = now; }
    }
    pr.bat = prb;
    if (poll_probe(h, h->n_since_probe, &pr)) {
        if (!bsum(pr.bat, h->nd)) {
            h->n_since_probe = pr.start + h->n_probe_gap;
            sprintf(s, "iq: NEG probe gives an empty table, ignored: %s", pr.summary); lg(h, s);
        } else {
            int had = h->have_rx_bat;
            h->n_since_probe = pr.start + h->n_probe_gap;
            if (had) {
                memcpy(h->prev_bat, h->rx_bat, sizeof(int) * (size_t)h->nd);
                for (k = 0; k < h->nd; k++) if (pr.bat[k] > h->rx_bat[k]) h->rx_bat[k] = pr.bat[k];   /* best per carrier */
            } else memcpy(h->rx_bat, pr.bat, sizeof(int) * (size_t)h->nd);
            h->have_rx_bat = 1;
            h->res_snr = pr.snr_med; h->res_cfo = pr.cfo_hz; h->have_res = 1;
            set_rx3(h, h->rx_bat, had ? h->prev_bat : 0);
            if (had) sprintf(s, "iq: NEG heard probe: %s -> best of probes %d per symbol", pr.summary, bsum(h->rx_bat, h->nd));
            else sprintf(s, "iq: NEG heard probe: %s", pr.summary);
            lg(h, s);
            h->need_reply = 1;
            if (h->n_done_at >= 0 && (!h->have_bat_sent || memcmp(h->rx_bat, h->bat_sent, sizeof(int) * (size_t)h->nd))) {
                send_bat(h, h->rx_bat, 1, 0.0, NO_TOKEN);           /* the peer is still probing: give it the better one */
                memcpy(h->bat_sent, h->rx_bat, sizeof(int) * (size_t)h->nd); h->have_bat_sent = 1;
                sprintf(s, "iq: NEG sent BAT (after done): %d bits/sym", bsum(h->rx_bat, h->nd)); lg(h, s);
                h->n_done_at = h->now; h->settled = 0;
            }
        }
    }
    for (k = 0; k < nq; k++) {
        const unsigned char *b;
        long ln;
        int bat[1024], have, j;
        double snr, cfo, held;
        unsigned echo;
        char why[120];
        if (!msg_body(h->negq[k], M_BAT, &b, &ln)) continue;
        if (parse_bat(h, b, ln, bat, &have, &snr, &cfo, &echo, &held, why)) { sprintf(s, "iq: NEG bad BAT: %s", why); lg(h, s); continue; }
        for (j = 0; j < h->nping; j++) if (h->ping_tok[j] == echo) break;
        if (j < h->nping) {
            double r = now - h->ping_at[j] - held;
            int first = h->n_rtd < 0;
            memmove(h->ping_tok + j, h->ping_tok + j + 1, sizeof(unsigned) * (size_t)(h->nping - j - 1));
            memmove(h->ping_at + j, h->ping_at + j + 1, sizeof(double) * (size_t)(h->nping - j - 1));
            h->nping--;
            if (first || r < h->n_rtd) h->n_rtd = r;               /* the least-delayed answer */
            if (first) { sprintf(s, "iq: NEG RTD %.2f s (ping %u answered, peer held it %.2f s)", h->n_rtd, echo, held); lg(h, s); }
        }
        if (!h->have_tx_bat || memcmp(h->tx_bat, bat, sizeof(int) * (size_t)h->nd)) {
            memcpy(h->tx_bat, bat, sizeof(int) * (size_t)h->nd); h->have_tx_bat = 1;
            set_tx_bat(h, bat);
            sprintf(s, "iq: NEG got BAT: TX %d bits/sym (peer measured SNR %.1f dB, CFO %+.1f Hz)", bsum(bat, h->nd), snr, cfo); lg(h, s);
        }
        h->n_far_snr = snr; h->n_far_cfo = cfo;
        if (have) {
            h->peer_has = 1;
            if (h->sent_ready) send_ready(h);                       /* it missed it */
        } else if (h->have_rx_bat) h->need_reply = 1;
    }
    for (k = 0; k < nq; k++) {
        const unsigned char *b;
        long ln;
        if (msg_body(h->negq[k], M_READY, &b, &ln)) h->peer_has = h->settled = 1;
    }
    for (k = 0; k < nq; k++) { frame_free(h->negq[k]); free(h->negq[k]); }
    h->nnegq = 0;
    if (h->have_rx_bat) {                                           /* the peer already sends at the table we gave it */
        unsigned long id = table_id(h->rx_bat, h->nd);
        if (id != h->base_id) for (k = 0; k < h->nseen_tables; k++) if (h->seen_tables[k] == id) { h->peer_has = h->settled = 1; break; }
    }
    /* -- what to send -- */
    if (h->have_tx_bat && h->peer_has && !h->sent_ready && (!weak(h, h->tx_bat) || h->now >= h->n_t0 + (h->n_end - h->n_t0) / 2)) {
        if (h->have_rx_bat && (!h->have_bat_sent || memcmp(h->rx_bat, h->bat_sent, sizeof(int) * (size_t)h->nd))) {
            send_bat(h, h->rx_bat, 1, 0.0, NO_TOKEN);
            memcpy(h->bat_sent, h->rx_bat, sizeof(int) * (size_t)h->nd); h->have_bat_sent = 1;
            sprintf(s, "iq: NEG sent BAT (before READY): %d bits/sym", bsum(h->rx_bat, h->nd)); lg(h, s);
        }
        send_ready(h);                                              /* at the new TX table */
        h->sent_ready = 1;
        h->n_done_at = h->now;
        if (h->have_rx_bat) sprintf(s, "iq: NEG done in %.1f s: TX %d bits/sym, RX %d bits/sym", h->n_done_at - h->n_t0, bsum(h->tx_bat, h->nd), bsum(h->rx_bat, h->nd));
        else sprintf(s, "iq: NEG done in %.1f s: TX %d bits/sym, RX - bits/sym", h->n_done_at - h->n_t0, bsum(h->tx_bat, h->nd));
        lg(h, s);
        h->n_last_tick = -1;                                       /* the Python continues without its sleep */
        return;
    }
    if (h->n_done_at < 0 && (h->need_reply || h->now >= h->n_next_act)) {
        int timed_out = !h->need_reply;
        if (h->have_rx_bat) {
            double held = h->n_heard_token != NO_TOKEN ? h->now - h->n_heard_at : 0.0;
            send_bat(h, h->rx_bat, h->have_tx_bat, held, h->n_heard_token);
            memcpy(h->bat_sent, h->rx_bat, sizeof(int) * (size_t)h->nd); h->have_bat_sent = 1;
        }
        if (!h->have_rx_bat || !h->have_tx_bat || weak(h, h->tx_bat)) {
            send_ping_probe(h);                                     /* the peer has no measurement of us yet */
            lg(h, h->have_rx_bat ? "iq: NEG sent ping + probe + BAT" : "iq: NEG sent ping + probe");
        } else lg(h, "iq: NEG sent BAT");
        h->need_reply = 0;
        if (timed_out && h->n_rtd < 0) {
            double cap = RETRY_S > h->c.max_rtd_s + 1.5 ? RETRY_S : h->c.max_rtd_s + 1.5;
            h->n_backoff = 2.0 * h->n_backoff < cap ? 2.0 * h->n_backoff : cap;
        }
        h->n_next_act = h->now + retry_now(h);
    }
}

/* ------------------------------------------------------------------ the ARQ responder (_arq_serve / _answer_poll) */

static void send_stat(iql *h, unsigned long mid, long s0, int n, int flags, const unsigned char *rest, int nrest)
{
    unsigned char *b = (unsigned char *)malloc((size_t)(9 + nrest));
    if (!b) return;
    put16(b, mid); put32(b + 2, (unsigned long)s0); put16(b + 6, (unsigned long)n); b[8] = (unsigned char)flags;
    if (nrest) memcpy(b + 9, rest, (size_t)nrest);
    tx_message(h, M_STAT, b, 9 + nrest, &h->base, h->c.ctl_repeat_s, 0);
    free(b);
}

static int store_find(iql *h, long seq) { int k; for (k = 0; k < h->nstore; k++) if (h->store[k].seq == seq) return k; return -1; }
static void store_del(iql *h, int k) { free(h->store[k].p); h->store[k] = h->store[--h->nstore]; }

static int lcmp(const void *a, const void *b) { long x = *(const long *)a, y = *(const long *)b; return x < y ? -1 : x > y; }

static void store_put(iql *h, const iql_frame *f)
{
    int k = store_find(h, f->seq);
    unsigned char *p;
    if (k >= 0) {
        if ((p = (unsigned char *)malloc((size_t)f->plen)) == 0) return;
        memcpy(p, f->payload, (size_t)f->plen);
        free(h->store[k].p); h->store[k].p = p; h->store[k].plen = f->plen; h->store[k].index = f->index;
        return;
    }
    if (h->nstore >= STORE_MAX + 1) {                              /* drop the 4096 oldest */
        long *ix = (long *)malloc(sizeof(long) * (size_t)h->nstore), thr;
        if (ix) {
            for (k = 0; k < h->nstore; k++) ix[k] = h->store[k].index;
            qsort(ix, (size_t)h->nstore, sizeof(long), lcmp);
            thr = ix[4095];
            free(ix);
            for (k = h->nstore - 1; k >= 0; k--) if (h->store[k].index <= thr) store_del(h, k);
        }
    }
    if (!(p = (unsigned char *)malloc((size_t)f->plen))) return;
    memcpy(p, f->payload, (size_t)f->plen);
    h->store[h->nstore].seq = f->seq; h->store[h->nstore].index = f->index; h->store[h->nstore].p = p; h->store[h->nstore].plen = f->plen;
    h->nstore++;
}

static void adopt_rx(iql *h, const int *new_)                      /* _adopt_rx */
{
    int *t[NT_MAX + 1], n = 0, k, base_in = 0;
    unsigned long id = table_id(new_, h->nd);
    int *copy = (int *)malloc(sizeof(int) * (size_t)h->nd);
    if (!copy) return;
    memcpy(copy, new_, sizeof(int) * (size_t)h->nd);
    t[n++] = copy;
    for (k = 0; k < h->ntab && n < 4; k++) if (h->dems[k]->id != id) t[n++] = h->dems[k]->bat;
    for (k = 0; k < n; k++) if (table_id(t[k], h->nd) == h->base_id) base_in = 1;
    if (!base_in) t[n++] = h->base.bat;
    rx_set_tables(h, t, n);
    free(copy);
}

static int probe_flags(iql *h, unsigned long table)                /* _probe_flags */
{
    int *cur, zeroed = 0, k;
    if (h->c.reprobe_s <= 0 || h->want_probe >= 0) return 0;
    cur = rx_table_by_id(h, table);
    if (cur && h->neg_rx) for (k = 0; k < h->nd; k++) if (cur[k] == 0 && h->neg_rx[k] > 0) { zeroed = 1; break; }
    if (h->now - h->probe_t < (zeroed ? h->c.reprobe_s / 4 : h->c.reprobe_s)) return 0;
    h->want_probe = h->rx_total;
    return 8;
}

/* _probe_table: 1 and new filled when the asked-for probe brings a table */
static int probe_table(iql *h, unsigned long table, int *new_)
{
    probe_res pr;
    int *cur, k;
    if (h->want_probe < 0) return 0;
    pr.bat = new_;
    if (!poll_probe(h, h->want_probe, &pr)) {
        if (h->rx_total - h->want_probe > 4 * h->probe_samples + 10L * h->c.fs) h->want_probe = -1;   /* never came: ask later */
        return 0;
    }
    h->want_probe = -1;
    h->probe_t = h->now;
    if (!bsum(new_, h->nd)) return 0;
    cur = rx_table_by_id(h, table);
    if (cur) for (k = 0; k < h->nd; k++) new_[k] = cur[k] > 0 ? cur[k] : new_[k];   /* the probe only brings back 0-bit carriers */
    if (!h->neg_rx) h->neg_rx = (int *)malloc(sizeof(int) * (size_t)h->nd);
    if (h->neg_rx) memcpy(h->neg_rx, new_, sizeof(int) * (size_t)h->nd);
    if (cur && !memcmp(cur, new_, sizeof(int) * (size_t)h->nd)) return 0;
    lg(h, "iq: ARQ re-probe brought a table");
    return 1;
}

static const double FLOOR_DB[11] = { 0, 4.0, 7.0, 12.5, 14.0, 0, 21.0, 0, 27.0, 0, 33.0 };   /* 8, 10: OFDM_FLOOR_256QAM / 1024QAM */

static double dmin2(int b)
{
    switch (b) { case 1: return 4.0; case 2: return 2.0; case 3: { double s = sin(3.14159265358979323846 / 8); return 4.0 * s * s; }
                 case 4: return 0.4; case 6: return 4.0 / 42.0; case 8: return 4.0 / 170.0; case 10: return 4.0 / 682.0; }
    return 1.0;
}

static int grade_table(iql *h, unsigned long table, int *new_)     /* _grade_table: 1 and new filled */
{
    int *cur = rx_table_by_id(h, table), k, j, m = 0, s_new = 0, s_cur = 0, same = 1;
    double v[QUAL_MAX];
    static const int UPS[7] = { 1, 2, 3, 4, 6, 8, 10 }, FITS[7] = { 10, 8, 6, 4, 3, 2, 1 }, DOWN[8] = { 10, 8, 6, 4, 3, 2, 1, 0 };
    if (!cur) return 0;
    for (j = 0; j < h->nqual; j++) if (h->qual[j].qtable == table) m++;
    if (!m) return 0;
    for (k = 0; k < h->nd; k++) {
        int b = cur[k], n = 0, w, up = -1, fit = 0, one = 0, i;
        double r, hr, snr;
        for (j = 0; j < h->nqual; j++) if (h->qual[j].qtable == table) v[n++] = h->qual[j].sc[k];
        r = median(v, n);
        n = 0;
        for (j = 0; j < h->nqual; j++) if (h->qual[j].qtable == table) v[n++] = h->qual[j].hr[k];
        hr = median(v, n);
        if (b == 0 || hr < DEAD_HREL) w = 0;
        else {
            double e = r * dmin2(b) / 4.0;
            snr = 10.0 * log10(1.0 / (e > 1e-6 ? e : 1e-6));
            if (r > 0.5) {                                          /* decisions too often wrong: two steps down */
                int st[8], ns = 0;
                for (i = 0; i < 8; i++) if (DOWN[i] < b) st[ns++] = DOWN[i];
                w = ns > 1 ? st[1] : 0;
            } else {
                for (i = 0; i < 7; i++) if (UPS[i] > b && UPS[i] <= h->c.max_bits) { up = UPS[i]; break; }
                if (up > 0 && snr >= FLOOR_DB[up] + ARQ_MARGIN_DB + 3.0 && r < 0.1) w = up;
                else {
                    for (i = 0; i < 7; i++) if (FITS[i] <= b && snr >= FLOOR_DB[FITS[i]] + ARQ_MARGIN_DB) { fit = FITS[i]; break; }
                    for (i = 0; i < 8; i++) if (DOWN[i] < b) { one = DOWN[i]; break; }
                    w = fit > one ? fit : one;
                }
            }
        }
        new_[k] = w; s_new += w; s_cur += b;
        if (w != b) same = 0;
    }
    if (same || s_new == 0) return 0;
    if (s_new < h->nd && s_new < s_cur) return 0;                  /* the floor: one bit per carrier on average */
    for (j = 0, k = 0; j < h->nqual; j++) {                         /* grade the next table on its own frames */
        if (h->qual[j].qtable == table) { free(h->qual[j].sc); free(h->qual[j].hr); }
        else h->qual[k++] = h->qual[j];
    }
    h->nqual = k;
    return 1;
}

static int unwrap(const unsigned char *b, long n, const unsigned char **data, long *dn)   /* _unwrap: 1 CRC ok */
{
    long m;
    if (n < 12 || memcmp(b, M_MSG, 4)) return 0;
    m = (long)get32(b + 4);
    if (m < 0 || 8 + m + 4 > n) return 0;
    *data = b + 8; *dn = m;
    return crc32b(b + 8, m) == get32(b + 8 + m);
}

static long deliv_get(iql *h, unsigned long mid) { int k; for (k = 0; k < h->ndeliv; k++) if (h->deliv_mid[k] == mid) return h->deliv_s0[k]; return -1; }
static void deliv_put(iql *h, unsigned long mid, long s0)
{
    int k;
    for (k = 0; k < h->ndeliv; k++) if (h->deliv_mid[k] == mid) { h->deliv_s0[k] = s0; return; }
    if (h->ndeliv == DELIV_MAX) {
        memmove(h->deliv_mid, h->deliv_mid + 1, sizeof(unsigned long) * (DELIV_MAX - 1));
        memmove(h->deliv_s0, h->deliv_s0 + 1, sizeof(long) * (DELIV_MAX - 1));
        h->ndeliv--;
    }
    h->deliv_mid[h->ndeliv] = mid; h->deliv_s0[h->ndeliv] = s0; h->ndeliv++;
}

static void answer_poll(iql *h, const iql_frame *f)
{
    const unsigned char *b;
    long ln, s0;
    unsigned long mid, table;
    int n, nb, k, all = 1, extra, new_[1024], have_new = 0;
    unsigned char *rest;
    char s[200];
    if (!msg_body(f, M_POLL, &b, &ln) || ln != 12) return;
    mid = get16(b); s0 = (long)get32(b + 2); n = (int)get16(b + 6); table = get32(b + 8);
    nb = (n + 7) / 8;
    if (nb > 8192) return;
    rest = (unsigned char *)calloc((size_t)(nb + h->nd + 1), 1);
    if (!rest) return;
    if (deliv_get(h, mid) == s0) {                                  /* its last STAT was lost */
        memset(rest, 0xFF, (size_t)nb);
        send_stat(h, mid, s0, n, 1, rest, nb);
        free(rest);
        return;
    }
    for (k = 0; k < n; k++) {
        if (store_find(h, (long)(((unsigned long)s0 + (unsigned long)k) & h->seq_mask)) >= 0) rest[k >> 3] |= (unsigned char)(0x80 >> (k & 7));
        else all = 0;
    }
    extra = probe_flags(h, table);
    if (all) {
        long tot = 0, dn, o = 0;
        unsigned char *blob;
        const unsigned char *data;
        for (k = 0; k < n; k++) tot += h->store[store_find(h, (long)(((unsigned long)s0 + (unsigned long)k) & h->seq_mask))].plen;
        blob = (unsigned char *)malloc((size_t)(tot > 0 ? tot : 1));
        if (!blob) { free(rest); return; }
        for (k = 0; k < n; k++) {
            store_t *e = &h->store[store_find(h, (long)(((unsigned long)s0 + (unsigned long)k) & h->seq_mask))];
            memcpy(blob + o, e->p, (size_t)e->plen); o += e->plen;
        }
        if (unwrap(blob, tot, &data, &dn)) {
            for (k = 0; k < n; k++) { int j = store_find(h, (long)(((unsigned long)s0 + (unsigned long)k) & h->seq_mask)); if (j >= 0) store_del(h, j); }
            deliv_put(h, mid, s0);
            h->delivered++;
            sprintf(s, "iq: ARQ msg %lu delivered: %ld B in %d frames", mid, dn, n); lg(h, s);
            if (h->io.deliver) h->io.deliver(h->io.u, data, dn);
            have_new = probe_table(h, table, new_);
            if (!have_new) {                                        /* clean: only an up-shift is worth sending */
                int g[1024], *cur = rx_table_by_id(h, table), up = 1;
                if (grade_table(h, table, g) && cur) {
                    for (k = 0; k < h->nd; k++) if (g[k] < cur[k]) { up = 0; break; }
                    if (up && bsum(g, h->nd) > bsum(cur, h->nd)) { memcpy(new_, g, sizeof(int) * (size_t)h->nd); have_new = 1; }
                }
            }
            memset(rest, 0xFF, (size_t)nb);
            if (have_new) {
                adopt_rx(h, new_);
                for (k = 0; k < h->nd; k++) rest[nb + k] = (unsigned char)new_[k];
                sprintf(s, "iq: ARQ msg %lu: table for the peer's TX: %d bits/sym", mid, bsum(new_, h->nd)); lg(h, s);
                send_stat(h, mid, s0, n, 1 | 2 | extra, rest, nb + h->nd);
            } else send_stat(h, mid, s0, n, 1 | extra, rest, nb);
            free(blob); free(rest);
            return;
        }
        free(blob);
        for (k = 0; k < n; k++) { int j = store_find(h, (long)(((unsigned long)s0 + (unsigned long)k) & h->seq_mask)); if (j >= 0) store_del(h, j); }
        memset(rest, 0, (size_t)nb);                               /* CRC failed: start over */
        send_stat(h, mid, s0, n, 4, rest, nb);
        free(rest);
        return;
    }
    have_new = probe_table(h, table, new_);
    if (!have_new) have_new = grade_table(h, table, new_);
    if (have_new) {
        adopt_rx(h, new_);
        for (k = 0; k < h->nd; k++) rest[nb + k] = (unsigned char)new_[k];
        sprintf(s, "iq: ARQ msg %lu: table for the peer's TX: %d bits/sym", mid, bsum(new_, h->nd)); lg(h, s);
        send_stat(h, mid, s0, n, 2 | extra, rest, nb + h->nd);
    } else send_stat(h, mid, s0, n, extra, rest, nb);
    free(rest);
}

static void late_bat(iql *h, const iql_frame *f)                   /* _late_bat */
{
    const unsigned char *b;
    long ln;
    int bat[1024], have;
    double snr, cfo, held;
    unsigned echo;
    char why[120];
    if (!msg_body(f, M_BAT, &b, &ln) || ctl_dup(h, f)) return;
    if (parse_bat(h, b, ln, bat, &have, &snr, &cfo, &echo, &held, why)) return;
    if (!have || h->now - h->late_ready_t < 1.0) return;
    h->late_ready_t = h->now;
    send_ready(h);
    lg(h, "iq: READY again: the peer re-sends its BAT");
}

/* ------------------------------------------------------------------ the ARQ sender (send_reliable) */

static double arq_wait_s(iql *h)
{
    double rtd = h->n_rtd >= 0 ? h->n_rtd : 3.0;
    return rtd + 2.0 * (double)h->base.frame_samples / h->c.fs + 1.5 + 2.0 * h->c.ctl_repeat_s;
}

static void arq_done(iql *h, int ok, const char *why)
{
    char s[240];
    h->aq = 0;
    free(h->blob); h->blob = 0;
    if (ok) { h->arq_ok++; sprintf(s, "iq: ARQ msg %lu: delivered in %d round(s), %d frame(s) resent, %.1f s", h->aq_mid, h->aq_rounds, h->aq_resent, h->now - h->aq_t0); }
    else { h->arq_fail++; sprintf(s, "iq: ARQ msg %lu failed: %.180s", h->aq_mid, why); }
    lg(h, s);
    if (h->have_hold) { h->have_hold = 0; set_tx_bat(h, h->tx_hold); }
    if (h->io.sent) h->io.sent(h->io.u, ok, ok ? "" : why);
}

static void arq_on_stat(iql *h, const stat_t *st)
{
    char s[200];
    int k, a, pb = h->mod.x.c.chunk_bytes, rounds = h->c.arq_rounds;   /* the message's chunk: frame_ms holds the table */
    h->aq_miss = 0;
    h->aq_r++;
    h->aq_since = st->index + 1;
    if (st->complete) { arq_done(h, 1, ""); return; }
    if (st->has_table && memcmp(st->table, h->mod.bat, sizeof(int) * (size_t)h->nd)) {
        if (!set_tx_bat(h, st->table)) {
            h->aq_updates++; h->table_updates++;
            sprintf(s, "iq: ARQ msg %lu: peer sent a table: TX %d bits/sym", h->aq_mid, bsum(st->table, h->nd)); lg(h, s);
        }
    }
    if (st->probe) { tx_probe(h); sprintf(s, "iq: ARQ msg %lu: peer asked for a probe", h->aq_mid); lg(h, s); }
    {
        int miss = 0;
        for (k = 0; k < h->aq_n; k++) if (st->crc_failed || !st->have[k]) miss++;
        sprintf(s, "iq: ARQ msg %lu: round %d: resend %d/%d", h->aq_mid, h->aq_r, miss, h->aq_n); lg(h, s);
    }
    for (k = 0; k < h->aq_n; ) {                                    /* contiguous runs (_runs) */
        long lo, hi;
        if (!(st->crc_failed || !st->have[k])) { k++; continue; }
        a = k;
        while (k < h->aq_n && (st->crc_failed || !st->have[k])) k++;
        lo = (long)a * pb; hi = (long)k * pb;
        if (hi > h->blob_len) hi = h->blob_len;
        if (lo < hi) tx_send(h, h->blob + lo, hi - lo, (long)(((unsigned long)h->aq_s0 + (unsigned long)a) & h->seq_mask), &h->mod, 1, 0.0, 0);
        h->aq_resent += k - a;
    }
    if (rounds == 0) { arq_done(h, 0, "peer still missing frames after 1 rounds"); return; }
    h->aq = 1;
}

static void arq_step(iql *h)
{
    char s[200];
    int rounds = h->c.arq_rounds > 0 ? h->c.arq_rounds : 1;
    if (!h->aq) return;
    if (h->aq == 1) {
        unsigned char p[12];
        if (!(h->aq_r < rounds && h->aq_miss < 2 * rounds)) {
            if (h->aq_miss) sprintf(s, "peer still missing frames after %d rounds (%d POLLs in a row unanswered)", h->aq_rounds, h->aq_miss);
            else sprintf(s, "peer still missing frames after %d rounds", h->aq_rounds);
            arq_done(h, 0, s);
            return;
        }
        h->aq_npoll++;
        h->aq_rounds = h->aq_r + 1;
        put16(p, h->aq_mid); put32(p + 2, (unsigned long)h->aq_s0); put16(p + 6, (unsigned long)h->aq_n);
        put32(p + 8, table_id(h->mod.bat, h->nd));
        tx_message(h, M_POLL, p, 12, &h->base, h->c.ctl_repeat_s, 0);
        h->aq = 2; h->aq_until = h->now + 60.0;
        return;
    }
    if (h->aq == 2) {                                               /* wait_tx */
        if (!h->io.tx_pending || h->io.tx_pending(h->io.u) <= 0) { h->aq = 3; h->aq_until = h->now + arq_wait_s(h); }
        else if (h->now >= h->aq_until) { arq_done(h, 0, "TX did not drain"); return; }
        else return;
    }
    if (h->aq == 3) {
        int k;
        for (k = 0; k < h->nstatq; k++) {
            stat_t st;
            if (h->statq[k].index < h->aq_since || h->statq[k].mid != h->aq_mid) continue;
            st = h->statq[k];
            memmove(h->statq, h->statq + k + 1, sizeof(stat_t) * (size_t)(h->nstatq - k - 1));
            h->nstatq -= k + 1;
            arq_on_stat(h, &st);
            return;
        }
        h->nstatq = 0;
        if (h->now >= h->aq_until) {
            h->aq_unanswered++; h->aq_miss++;
            sprintf(s, "iq: ARQ msg %lu: no STAT for POLL %d", h->aq_mid, h->aq_npoll); lg(h, s);
            h->aq = 1;
        }
    }
}

static void stat_rx(iql *h, const iql_frame *f)                    /* _wait_stat's parse, for the message in flight */
{
    const unsigned char *b;
    long ln;
    stat_t *st;
    int n, nb, k, flags;
    if (!h->aq || f->index < h->aq_since || !msg_body(f, M_STAT, &b, &ln) || ln < 9) return;
    if (ctl_dup(h, f)) return;
    if (get16(b) != h->aq_mid) return;
    if (h->nstatq == STATQ) { memmove(h->statq, h->statq + 1, sizeof(stat_t) * (STATQ - 1)); h->nstatq--; }
    st = &h->statq[h->nstatq];
    n = (int)get16(b + 6); flags = b[8]; nb = (n + 7) / 8;
    st->mid = get16(b); st->n = n; st->index = f->index;
    st->complete = flags & 1; st->crc_failed = (flags & 4) != 0; st->probe = (flags & 8) != 0;
    for (k = 0; k < n && k < 8192; k++) st->have[k] = (unsigned char)((k >> 3) < ln - 9 && (b[9 + (k >> 3)] & (0x80 >> (k & 7))));
    st->has_table = 0;
    if ((flags & 2) && ln - 9 - nb == h->nd) {
        int sum = 0, okv = 1;
        for (k = 0; k < h->nd; k++) {
            int v = b[9 + nb + k];
            if (!(v == 0 || v == 1 || v == 2 || v == 3 || v == 4 || v == 6)) okv = 0;
            st->table[k] = v; sum += v;
        }
        st->has_table = okv && sum > 0;
    }
    h->nstatq++;
}

/* ------------------------------------------------------------------ frame dispatch: what the Python threads each read */

/* oneway receive: a message whose first frame, magic and length, and every later frame are stored is delivered once
   its CRC-32 checks; seq is the frame just stored, so only messages that hold it are tried */
static void ow_rx(iql *h, long seq)
{
    int k, j, nfr;
    long s0, ln, tot, o, d;
    char s[160];
    for (k = 0; k < h->nstore; k++) {
        store_t *e = &h->store[k];
        unsigned char *blob;
        const unsigned char *data;
        long dn;
        if (e->plen < 12 || memcmp(e->p, M_MSG, 4)) continue;
        ln = (long)get32(e->p + 4);
        if (ln < 0 || ln > IQL_CAPACITY) continue;
        nfr = (int)((ln + 12 + e->plen - 1) / e->plen);
        s0 = e->seq;
        d = (long)(((unsigned long)seq - (unsigned long)s0) & h->seq_mask);
        if (d >= nfr) continue;
        for (j = 0, tot = 0; j < nfr; j++) {
            int x = store_find(h, (long)(((unsigned long)s0 + (unsigned long)j) & h->seq_mask));
            if (x < 0) break;
            tot += h->store[x].plen;
        }
        if (j < nfr) continue;
        if (!(blob = (unsigned char *)malloc((size_t)tot))) return;
        for (j = 0, o = 0; j < nfr; j++) {
            store_t *f = &h->store[store_find(h, (long)(((unsigned long)s0 + (unsigned long)j) & h->seq_mask))];
            memcpy(blob + o, f->p, (size_t)f->plen); o += f->plen;
        }
        if (!unwrap(blob, tot, &data, &dn)) { free(blob); continue; }
        for (j = 0; j < nfr; j++) {
            int x = store_find(h, (long)(((unsigned long)s0 + (unsigned long)j) & h->seq_mask));
            if (x >= 0) store_del(h, x);
        }
        h->delivered++;
        sprintf(s, "iq: one-way msg at seq %ld delivered: %ld B in %d frames", s0, dn, nfr); lg(h, s);
        if (h->io.deliver) h->io.deliver(h->io.u, data, dn);
        free(blob);
        return;
    }
}

static int is_control(const unsigned char *p)
{ return !memcmp(p, M_BAT, 4) || !memcmp(p, M_READY, 4) || !memcmp(p, M_PING, 4) || !memcmp(p, M_POLL, 4) || !memcmp(p, M_STAT, 4); }

static void dispatch(iql *h, const iql_frame *f)
{
    if (f->ok) h->frames_ok++; else h->frames_bad++;
    if (f->has_q && f->qtable && f->qtable != h->base_id) {        /* grading input */
        qual_t *q;
        if (h->nqual == QUAL_MAX) { free(h->qual[0].sc); free(h->qual[0].hr); memmove(h->qual, h->qual + 1, sizeof(qual_t) * (QUAL_MAX - 1)); h->nqual--; }
        q = &h->qual[h->nqual];
        q->sc = (double *)malloc(sizeof(double) * (size_t)h->nd); q->hr = (double *)malloc(sizeof(double) * (size_t)h->nd);
        if (q->sc && q->hr) {
            memcpy(q->sc, f->qs, sizeof(double) * (size_t)h->nd); memcpy(q->hr, f->qh, sizeof(double) * (size_t)h->nd);
            q->qtable = f->qtable; q->erased = f->ok ? f->erased : -1;
            h->nqual++;
        } else { free(q->sc); free(q->hr); }
    }
    if (!f->ok || f->plen < 4) return;
    if (h->negotiating && f->index >= h->n_start) {
        int k;
        for (k = 0; k < h->nseen_tables; k++) if (h->seen_tables[k] == f->table) break;
        if (k == h->nseen_tables && k < 32) h->seen_tables[h->nseen_tables++] = f->table;
        if ((!memcmp(f->payload, M_PING, 4) || !memcmp(f->payload, M_BAT, 4) || !memcmp(f->payload, M_READY, 4)) && h->nnegq < NEGQ) {
            iql_frame *c = (iql_frame *)malloc(sizeof(iql_frame));
            if (c && !frame_alloc(c, h->nd)) { frame_copy(c, f, h->nd); h->negq[h->nnegq++] = c; }
            else free(c);
        }
    }
    if (!memcmp(f->payload, M_STAT, 4)) { stat_rx(h, f); return; }
    if (!memcmp(f->payload, M_BAT, 4)) { if (h->neg_ok && !h->negotiating) late_bat(h, f); return; }
    if (!memcmp(f->payload, M_POLL, 4)) { if (!ctl_dup(h, f)) answer_poll(h, f); return; }
    if (!is_control(f->payload)) { store_put(h, f); if (h->c.oneway) ow_rx(h, f->seq); }
}

/* ------------------------------------------------------------------ public */

iql *iql_new(const iql_cfg *c, const iql_io *io, char *err, int errlen)
{
    iql *h = (iql *)calloc(1, sizeof(iql));
    size_t need;
    int k, *t[1];
    double *x, acc = 0.0;
    long ns = 0;
    unsigned char *zero;
    char e[200];
    e[0] = 0;
    if (!h) { if (err && errlen > 0) strncpy(err, "out of memory", (size_t)errlen); return 0; }
    h->c = *c; h->io = *io;
    h->seq_mask = c->seq_bytes >= 4 ? 0xFFFFFFFFUL : ((1UL << (8 * c->seq_bytes)) - 1);
    h->tried_at = -1; h->want_probe = -1;
    if (c->chunk_bytes > MAX_CHUNK || c->ctl_chunk_bytes > MAX_CHUNK) { strcpy(e, "chunk_bytes over 4080"); goto fail; }
    if (c->tx_div && !io->play2) { strcpy(e, "transmit diversity needs a device with two TX chains"); goto fail; }
    if (c->tx_div && c->sync_period < 1) { strcpy(e, "transmit diversity needs sync_period 1 or more"); goto fail; }
    if (cxm_open(&h->mod, c, c->chunk_bytes, 0)) { sprintf(e, "ofdm_cxcfg / cxmod refused the geometry (fs %d, band %.0f..%.0f Hz, n_fft %d)", c->fs, c->band_lo, c->band_hi, c->n_fft); goto fail; }
    if (cxm_open(&h->base, c, c->ctl_chunk_bytes > 0 ? c->ctl_chunk_bytes : c->chunk_bytes, 0)) { strcpy(e, "control modem refused"); goto fail; }
    h->nd = h->mod.nd;
    if (h->nd > 1024) { strcpy(e, "more than 1024 data carriers"); goto fail; }
    if (c->frame_ms > 0.0 && set_tx_bat(h, 0)) { strcpy(e, "frame_ms: the default table refused its sized chunk"); goto fail; }
    h->base_id = table_id(h->base.bat, h->nd);
    /* tx_gain: a unit-power data frame at tx_rms */
    zero = (unsigned char *)calloc((size_t)c->chunk_bytes, 1);
    {
        double *x2 = 0;
        x = zero ? cxm_encode2(&h->mod, zero, c->chunk_bytes, 0, 0, &ns, &x2) : 0;
        free(x2);                                    /* chain 2 carries the same power as chain 1 */
    }
    free(zero);
    if (!x || ns <= 0) { strcpy(e, "tx gain: encode failed"); free(x); goto fail; }
    for (k = 0; k < 2 * ns; k++) acc += x[k] * x[k];
    free(x);
    h->gain = c->tx_rms / sqrt(acc / (double)ns);
    /* the receiver: sync on the data geometry, the base table, the control modem */
    h->rx_x = h->mod.x;
    h->sc_ref = (double *)malloc(sizeof(double) * (size_t)(2 * h->rx_x.c.symbol_samples));
    if (!h->sc_ref) { strcpy(e, "out of memory"); goto fail; }
    memcpy(h->sc_ref, ofdm_cxmod_sc_preamble(h->mod.m), sizeof(double) * (size_t)(2 * h->rx_x.c.symbol_samples));
    need = ofdm_cxsync_workspace(&h->rx_x);
    if (!need || !(h->smem = malloc(need)) || ofdm_cxsync_init(&h->sync, h->smem, need, &h->rx_x, h->sc_ref, c->max_cfo_bins)) { strcpy(e, "ofdm_cxsync_init failed"); goto fail; }
    if (h->base.x.c.chunk_bytes != h->mod.x.c.chunk_bytes && !(h->ctl = cxd_new(c, h->base.x.c.chunk_bytes, h->base.bat))) { strcpy(e, "control demodulator refused"); goto fail; }
    t[0] = h->base.bat;
    if (rx_set_tables(h, t, 1)) { strcpy(e, "ofdm_cxdem refused the base table"); goto fail; }
    for (k = 0; k <= NFR; k++) if (frame_alloc(&h->out[k], h->nd)) { strcpy(e, "out of memory"); goto fail; }
    if (frame_alloc(&h->held_bad, h->nd)) { strcpy(e, "out of memory"); goto fail; }
    /* the probe and the history it is found in */
    h->max_cap = (long)(PROBE_CAP_S * c->fs);
    need = ofdm_cxprobe_workspace(&h->base.x, c->probe_syms, c->meas_syms, (int)h->max_cap, c->max_cfo_bins);
    if (!need || !(h->pmem = malloc(need)) || ofdm_cxprobe_init(&h->prober, h->pmem, need, &h->base.x, c->probe_syms, c->meas_syms, (int)h->max_cap, c->max_cfo_bins)) { strcpy(e, "ofdm_cxprobe_init failed"); goto fail; }
    h->probe_samples = ofdm_cxprobe_build_samples(h->prober);
    h->hcap = h->max_cap;
    h->hist = (double *)calloc((size_t)(2 * h->hcap), sizeof(double));
    h->hscratch = (double *)malloc(sizeof(double) * (size_t)(2 * h->hcap));
    h->parr = (double *)malloc(sizeof(double) * (size_t)(6 * h->base.x.c.n_occupied));
    h->rx_bat = (int *)calloc((size_t)h->nd, sizeof(int)); h->tx_bat = (int *)calloc((size_t)h->nd, sizeof(int));
    h->prev_bat = (int *)calloc((size_t)h->nd, sizeof(int)); h->bat_sent = (int *)calloc((size_t)h->nd, sizeof(int));
    h->store = (store_t *)malloc(sizeof(store_t) * (STORE_MAX + 2));
    h->cap = 8 * h->fmax + 4L * c->fs;
    if (c->frame_ms > 0.0) {                         /* later tables' frames run to frame_max_ms */
        double mx = c->frame_max_ms > c->frame_ms ? c->frame_max_ms : c->frame_ms;
        long w = 8 * ((long)(mx / 1000.0 * c->fs) + h->fmax) + 4L * c->fs;
        if (w > h->cap) h->cap = w;
    }
    h->buf = (double *)malloc(sizeof(double) * (size_t)(2 * h->cap));
    if (c->div_mode) {                               /* chain 2: its buffer, its probe history, its probe arrays */
        h->max_skew = (long)((c->div_max_skew_s > 0.0 ? c->div_max_skew_s : 2.0) * c->fs);
        h->b1 = (double *)malloc(sizeof(double) * (size_t)(2 * h->cap));
        h->hist1 = (double *)calloc((size_t)(2 * h->hcap), sizeof(double));
        h->parr1 = (double *)malloc(sizeof(double) * (size_t)(6 * h->base.x.c.n_occupied));
        if (!h->b1 || !h->hist1 || !h->parr1) { strcpy(e, "out of memory for receive diversity"); goto fail; }
    }
    if (!h->hist || !h->hscratch || !h->parr || !h->rx_bat || !h->tx_bat || !h->prev_bat || !h->bat_sent || !h->store || !h->buf) { strcpy(e, "out of memory"); goto fail; }
    rx_reset(h, 0);
    h->n_rtd = -1;
    h->state = IQL_IDLE;
    return h;
fail:
    if (err && errlen > 0) { strncpy(err, e, (size_t)errlen - 1); err[errlen - 1] = 0; }
    iql_free(h);
    return 0;
}

void iql_free(iql *h)
{
    int k;
    if (!h) return;
    for (k = 0; k < h->ntab; k++) cxd_free(h->dems[k]);
    cxd_free(h->ctl);
    for (k = 0; k <= NFR; k++) frame_free(&h->out[k]);
    frame_free(&h->held_bad);
    for (k = 0; k < h->nnegq; k++) { frame_free(h->negq[k]); free(h->negq[k]); }
    for (k = 0; k < h->nqual; k++) { free(h->qual[k].sc); free(h->qual[k].hr); }
    for (k = 0; k < h->nstore; k++) free(h->store[k].p);
    cxm_close(&h->mod); cxm_close(&h->base);
    free(h->sc_ref); free(h->smem); free(h->pmem); free(h->hist); free(h->hscratch); free(h->parr);
    free(h->rx_bat); free(h->tx_bat); free(h->prev_bat); free(h->bat_sent); free(h->neg_rx);
    free(h->store); free(h->buf); free(h->blob); free(h->tx_hold); free(h->b1); free(h->hist1); free(h->parr1);
    free(h);
}

void iql_start(iql *h, double now)
{
    h->now = now;
    if (h->c.oneway) {                               /* no return channel: up at once on the default table */
        int *t[1];
        char s[160];
        set_tx_bat(h, 0);
        t[0] = h->base.bat; rx_set_tables(h, t, 1);
        h->neg_ok = 1; h->state = IQL_UP;
        sprintf(s, "iq: one-way %s link up: no negotiation, %d bits/symbol", h->c.oneway == 1 ? "send" : "receive",
                bsum(h->mod.bat, h->nd));
        lg(h, s);
        return;
    }
    neg_begin(h, h->c.initiator, h->c.hs_timeout_s);
}

static void rx_chunk(iql *h, const double *x, long n)              /* CxReceiver.feed for one hop's worth */
{
    int k, m;
    if (h->len + n > h->cap) {                                     /* a held hit longer than the buffer: drop the oldest */
        long drop = h->len + n - h->cap;
        if (drop > h->len) drop = h->len;
        memmove(h->buf, h->buf + 2 * drop, sizeof(double) * (size_t)(2 * (h->len - drop)));
        h->len -= drop; h->i0 += drop;
        h->tried_at = -1; h->ntried = 0; h->has_held_bad = 0;
    }
    memcpy(h->buf + 2 * h->len, x, sizeof(double) * (size_t)(2 * n));
    h->len += n;
    h->pending += n;
    if (h->pending < h->hop || h->len < h->keep) return;
    h->pending = 0;
    m = rx_search(h, 0);
    for (k = 0; k < m; k++) dispatch(h, &h->out[k]);
}

void iql_feed(iql *h, const float *i, const float *q, long n, int muted)
{
    double x[2 * 1024];
    long k, o = 0;
    while (o < n) {
        long m = n - o > 1024 ? 1024 : n - o;
        for (k = 0; k < m; k++) {
            double vi = i[o + k], vq = q ? q[o + k] : 0.0;
            long p = (h->rx_total + k) % h->hcap;
            if (muted && !h->c.duplex_full) vi = vq = 0.0;         /* half duplex: our own TX zeroed, the timebase kept */
            x[2 * k] = vi; x[2 * k + 1] = vq;
            h->hist[2 * p] = vi; h->hist[2 * p + 1] = vq;
        }
        h->rx_total += m;
        rx_chunk(h, x, m);
        o += m;
    }
}

void iql_feed_div(iql *h, const float *i, const float *q, long n)
{
    long k, o = 0;
    if (!h || !div_live(h)) return;
    while (o < n) {
        long m = n - o > 4096 ? 4096 : n - o;
        if (h->len1 + m > h->cap) {                                /* chain 1 stopped reading: the oldest goes */
            long drop = h->len1 + m - h->cap;
            if (drop > h->len1) drop = h->len1;
            memmove(h->b1, h->b1 + 2 * drop, sizeof(double) * (size_t)(2 * (h->len1 - drop)));
            h->len1 -= drop; h->j0 += drop;
        }
        for (k = 0; k < m; k++) {
            double vi = i[o + k], vq = q ? q[o + k] : 0.0;
            long p = (h->rx_total1 + k) % h->hcap;
            h->b1[2 * (h->len1 + k)] = vi; h->b1[2 * (h->len1 + k) + 1] = vq;
            h->hist1[2 * p] = vi; h->hist1[2 * p + 1] = vq;
        }
        h->len1 += m; h->rx_total1 += m;
        o += m;
    }
}

void iql_div_reset(iql *h)
{
    if (!h || !div_live(h)) return;
    h->len1 = 0; h->j0 = 0; h->rx_total1 = 0;
    if (h->skew_ok) lg(h, "iq: diversity: chain 2 restarted; lining it up again");
    h->skew_ok = 0; h->nskew = 0; h->div_drop_run = 0;
}

int iql_poll(iql *h, double now)
{
    h->now = now;
    if (h->c.oneway) {
        if (h->ow_busy && (!h->io.tx_pending || h->io.tx_pending(h->io.u) <= 0)) {
            h->ow_busy = 0;
            if (h->io.sent) h->io.sent(h->io.u, 1, 0);
        }
        return h->state;
    }
    if (h->state == IQL_NEG) neg_tick(h);
    else if (h->state == IQL_FAILED && now >= h->retry_at) neg_begin(h, h->c.initiator, h->c.hs_timeout_s);
    else if (h->state == IQL_UP) arq_step(h);
    return h->state;
}

int iql_send(iql *h, const unsigned char *d, long n, char *why, int whylen)
{
    int nf;
    char s[160];
    if (h->state != IQL_UP) { strncpy(why, "complex link not up", (size_t)whylen); return -1; }
    if (h->c.oneway) {                               /* the frames once, no POLL */
        unsigned char *b;
        if (h->c.oneway == 2) { strncpy(why, "a receive-only one-way leg", (size_t)whylen); return -1; }
        if (h->ow_busy) { strncpy(why, "a message is already in flight", (size_t)whylen); return -1; }
        if (n < 0 || n > IQL_CAPACITY) { strncpy(why, "message too long", (size_t)whylen); return -1; }
        if (!(b = (unsigned char *)malloc((size_t)(n + 12)))) { strncpy(why, "out of memory", (size_t)whylen); return -1; }
        memcpy(b, M_MSG, 4); put32(b + 4, (unsigned long)n);
        if (n) memcpy(b + 8, d, (size_t)n);
        put32(b + 8 + n, crc32b(d, n));
        tx_send(h, b, n + 12, -1, &h->mod, 0, 0.0, &nf);
        free(b);
        h->ow_busy = 1;
        sprintf(s, "iq: one-way msg: %ld B in %d frame(s) at %d bits/sym", n, nf, bsum(h->mod.bat, h->nd)); lg(h, s);
        return 0;
    }
    if (h->aq) { strncpy(why, "a message is already in flight", (size_t)whylen); return -1; }
    if (n < 0 || n > IQL_CAPACITY) { strncpy(why, "message too long", (size_t)whylen); return -1; }
    h->blob = (unsigned char *)malloc((size_t)(n + 12));
    if (!h->blob) { strncpy(why, "out of memory", (size_t)whylen); return -1; }
    memcpy(h->blob, M_MSG, 4); put32(h->blob + 4, (unsigned long)n);
    if (n) memcpy(h->blob + 8, d, (size_t)n);
    put32(h->blob + 8 + n, crc32b(d, n));
    h->blob_len = n + 12;
    h->aq_s0 = tx_send(h, h->blob, h->blob_len, -1, &h->mod, 0, 0.0, &nf);
    h->aq_n = nf;
    h->msg_id = (h->msg_id + 1) & 0xFFFF;
    h->aq_mid = h->msg_id;
    h->aq_since = h->rx_total;
    h->aq_r = h->aq_npoll = h->aq_miss = h->aq_rounds = h->aq_resent = h->aq_updates = h->aq_unanswered = 0;
    h->aq_t0 = h->now;
    h->nstatq = 0;
    h->aq = 1;
    sprintf(s, "iq: ARQ msg %lu: %ld B in %d frame(s) at %d bits/sym", h->aq_mid, n, nf, bsum(h->mod.bat, h->nd));
    lg(h, s);
    return 0;
}

int iql_oneway_room(const iql *h)
{
    double fs = h->c.fs > 0 ? (double)h->mod.frame_samples / h->c.fs : 0.0;
    int nf = fs > 0.0 ? (int)ceil(IQL_OW_SEND_S / fs) : 1;
    if (h->state != IQL_UP || h->c.oneway != 1 || h->ow_busy) return 0;
    if (nf < 1) nf = 1;
    if (nf > IQL_OW_FRAMES) nf = IQL_OW_FRAMES;
    return nf * h->mod.x.c.chunk_bytes - 12;         /* the message header and CRC-32 ride in the frames too */
}

void iql_get(const iql *h, iql_status *s)
{
    memset(s, 0, sizeof *s);
    s->state = h->state;
    strcpy(s->fail_reason, h->fail_reason);
    s->tx_bits = bsum(h->mod.bat, h->nd);
    s->rx_bits = h->ntab ? bsum(h->dems[0]->bat, h->nd) : 0;
    s->rtd_s = h->n_rtd;
    s->sending = h->aq != 0 || h->ow_busy;
    s->frames_ok = h->frames_ok; s->frames_bad = h->frames_bad; s->arq_ok = h->arq_ok; s->arq_fail = h->arq_fail;
    s->delivered = h->delivered; s->tx_frames = h->tx_frames; s->tx_probes = h->tx_probes; s->table_updates = h->table_updates;
    s->capacity = (int)IQL_CAPACITY;
    s->tx_chunk = h->mod.x.c.chunk_bytes;
    s->tx_frame_s = h->c.fs > 0 ? (double)h->mod.frame_samples / h->c.fs : 0.0;
    s->rx_chunk = h->ntab ? h->dems[0]->chunk : 0;
    s->rx_frame_s = h->ntab && h->c.fs > 0 ? (double)h->dems[0]->frame_samples / h->c.fs : 0.0;
    s->tx_held = h->have_hold;
    s->div_mode = h->c.div_mode;
    s->div_locked = h->skew_ok;
    s->div_skew = h->skew;
    s->div_frames = h->div_frames; s->div_rescued = h->div_rescued; s->div_dropped = h->div_dropped;
    s->div_snr0 = h->div_frames ? h->div_snr0 : -99.0; s->div_snr1 = h->div_frames ? h->div_snr1 : -99.0;
    s->div_pick = h->div_pick;
    s->div_fed = h->rx_total1;
    s->div_lag = div_live(h) && h->skew_ok ? (h->i0 + h->len + h->skew) - (h->j0 + h->len1) : 0;
    s->tx_div = h->c.tx_div;
    s->stbc_frames = h->stbc_frames;
    s->stbc_p1_db = h->stbc_frames ? h->stbc_p1 : -99.0; s->stbc_p2_db = h->stbc_frames ? h->stbc_p2 : -99.0;
}
