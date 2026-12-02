/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* txgate.c -- see txgate.h.  Each function follows its txrules.py counterpart statement for statement, the same
 * order of arithmetic included, so a scripted run gives the same numbers as the Python gate. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <time.h>
#include "txgate.h"

static void q(const char *s, char *o)          /* Python's repr of a plain str */
{
    sprintf(o, "'%.120s'", s);
}

static void mhz(double hz, char *o) { sprintf(o, "%.3f MHz", hz / 1e6); }

static double eirp_cap(const rfr_sub *sb, const rfr_access *a)
{
    return a->has_max_eirp ? (sb->max_eirp < a->max_eirp ? sb->max_eirp : a->max_eirp) : sb->max_eirp;
}

static double lbt_threshold(const rfr_lbt *l, double eirp, double bw)
{
    double t;
    if (l->has_thr) return l->thr;
    t = l->thr_mhz + 10.0 * log10((bw > 1.0 ? bw : 1.0) / 1e6);
    if (l->has_ref) { double d = l->ref - eirp; t += d > 0.0 ? d : 0.0; }
    return t;
}

/* ======================= plan ======================= */
static void addwhy(char *why, int *l, const char *s)
{
    if (*l > 3500) return;
    *l += sprintf(why + *l, "%s%.400s", *l ? "; " : "", s);
}

/* txrules._freq: digits, an optional point and fraction, an optional exponent, then k, K, M or G; spaces around */
static int freq_of(const char *t, int n, double *hz, char *err)
{
    char b[130], *e, r[140];
    int i = 0, j;
    double m = 1.0;
    while (i < n && isspace((unsigned char)t[i])) i++;
    while (n > i && isspace((unsigned char)t[n - 1])) n--;
    j = n;
    if (j > i && strchr("kKMG", t[j - 1])) { m = t[j - 1] == 'G' ? 1e9 : t[j - 1] == 'M' ? 1e6 : 1e3; j--; }
    sprintf(b, "%.*s", j - i < 120 ? j - i : 120, t + i);
    {   /* the number part: [0-9]*\.?[0-9]+([eE][-+]?[0-9]+)? */
        const char *c = b;
        int dig = 0, frac = 0;
        while (isdigit((unsigned char)*c)) { c++; dig++; }
        if (*c == '.') { c++; while (isdigit((unsigned char)*c)) { c++; frac++; } if (!frac) dig = 0; }
        if (!dig && !frac) c = 0;
        if (c && (*c == 'e' || *c == 'E')) {
            const char *x = c + 1;
            int ed = 0;
            if (*x == '+' || *x == '-') x++;
            while (isdigit((unsigned char)*x)) { x++; ed++; }
            c = ed ? x : 0;
        }
        if (!c || *c || !b[0]) {
            char raw[130];
            sprintf(raw, "%.*s", n - i < 120 ? (n - i > 0 ? n - i : 0) : 120, t + i);
            q(raw, r);
            sprintf(err, "channels: %s is not a frequency; use Hz with k, M or G, such as 868.1M", r);
            return -1;
        }
    }
    *hz = strtod(b, &e) * m;
    return 0;
}

int txg_parse_channels(const char *text, double *out, int cap, char *err)
{
    int n = 0, i, j;
    const char *p = text;
    char item[200], r[220], r2[220];
    while (*p) {
        const char *a, *c1, *c2;
        int l, k;
        while (*p && (*p == ',' || *p == '/' || isspace((unsigned char)*p))) p++;
        if (!*p) break;
        a = p;
        while (*p && !(*p == ',' || *p == '/' || isspace((unsigned char)*p))) p++;
        l = (int)(p - a);
        sprintf(item, "%.*s", l < 190 ? l : 190, a);
        c1 = strchr(item, ':'); c2 = c1 ? strchr(c1 + 1, ':') : 0;
        if (!c1) {
            double f;
            if (freq_of(item, (int)strlen(item), &f, err)) return -1;
            if (n >= cap) { sprintf(err, "channels: more than %d", cap); return -1; }
            out[n++] = f;
        } else if (c2 && !strchr(c2 + 1, ':')) {
            double f0, step;
            const char *cs = c2 + 1;
            int digits = *cs != 0, cnt;
            for (k = 0; cs[k]; k++) if (!isdigit((unsigned char)cs[k])) digits = 0;
            if (freq_of(item, (int)(c1 - item), &f0, err) || freq_of(c1 + 1, (int)(c2 - c1 - 1), &step, err)) return -1;
            cnt = digits && strlen(cs) < 7 ? atoi(cs) : 0;
            if (!digits || cnt < 1 || cnt > 10000) { q(cs, r); q(item, r2); sprintf(err, "channels: count %s in %s must be 1-10000", r, r2); return -1; }
            if (n + cnt > cap) { sprintf(err, "channels: more than %d", cap); return -1; }
            for (k = 0; k < cnt; k++) out[n++] = f0 + k * step;
        } else { q(item, r); sprintf(err, "channels: %s is neither a frequency nor start:step:count", r); return -1; }
    }
    for (i = 0; i < n; i++) for (j = i + 1; j < n; j++)
        if (out[i] == out[j]) { strcpy(err, "channels: a channel is listed twice"); return -1; }
    return n;
}

void txg_hop_order(int n, unsigned long seed, int *out)
{
    unsigned long x = seed & 0xFFFFFFFFUL;
    int i, j, t;
    if (!x) x = 0x2545F491UL;
    for (i = 0; i < n; i++) out[i] = i;
    for (i = n - 1; i > 0; i--) {
        x ^= (x << 13) & 0xFFFFFFFFUL;
        x ^= x >> 17;
        x ^= (x << 5) & 0xFFFFFFFFUL;
        j = (int)(x % (unsigned long)(i + 1));
        t = out[i]; out[i] = out[j]; out[j] = t;
    }
}

/* Station.chans: the set when hopping or agile and one is given, else the centre alone */
static int chans(const txg_station *st, double *out)
{
    int i;
    if ((st->hopping || st->afa) && st->nch > 0) { for (i = 0; i < st->nch; i++) out[i] = st->ch[i]; return st->nch; }
    out[0] = st->centre_hz;
    return 1;
}

static int cmp_d(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

/* txrules._hop_why: 0 when the hop set meets the sub-band's hop object, else 1 and why */
static int hop_why(const rfr_sub *sb, const txg_station *st, char *m)
{
    static double c[TXG_MAXCH];
    int n = chans(st, c), need = sb->has_hop ? sb->hop_min : 1, i;
    double sep = sb->has_hop ? sb->hop_sp : 0.0, g = 1e300;
    if (sb->has_hop && sb->hop_frac * st->bw_hz > sep) sep = sb->hop_frac * st->bw_hz;
    if (n < need) { sprintf(m, "%s: hopping needs at least %d channels, have %d", sb->id, need, n); return 1; }
    qsort(c, (size_t)n, sizeof c[0], cmp_d);
    for (i = 1; i < n; i++) if (c[i] - c[i - 1] < g) g = c[i] - c[i - 1];
    if (n > 1 && g < sep - 1e-6) { sprintf(m, "%s: hop channels %g kHz apart, need %g", sb->id, g / 1e3, sep / 1e3); return 1; }
    return 0;
}

static int plan_hopping(const txg_plan *p) { return p->st.hopping && p->st.nch > 0 && p->st.hop_dwell > 0; }
static int plan_agile(const txg_plan *p) { return p->st.afa && !p->st.hopping && p->st.nch > 1; }

int txg_plan_make(const rfr_table *t, const char *region, const txg_station *st, const char *access, txg_plan *out, char *err)
{
    const rfr_set *rs;
    double lo, hi;
    int i, j, inside = 0, near = -1, wl = 0;
    double best = 0.0;
    char why[4000], m[600], a1[40], a2[40], a3[40], a4[40], r[140];
    if (!t->ok) { sprintf(err, "%.1100s", t->err); return -1; }
    rs = rfr_find(t, region);
    if (!rs) {
        int l;
        q(region, r);
        l = sprintf(err, "unknown TX region %s; have ", r);
        for (i = 0; i < t->nset && l < 1000; i++) l += sprintf(err + l, "%s%s", i ? ", " : "", t->set[i].id);
        return -1;
    }
    if (st->hopping && !st->nch) { strcpy(err, "hopping needs a channel set: channels= and hop_dwell="); return -1; }
    if (st->hopping && st->hop_dwell <= 0) { strcpy(err, "hopping needs hop_dwell=, the seconds on each channel"); return -1; }
    memset(out, 0, sizeof *out);
    out->rs = *rs; out->st = *st;
    strcpy(out->acc.mode, "free");
    if (!rs->nsub) return 0;
    {
        static double c[TXG_MAXCH];
        int n = chans(st, c), k;
        double cl = c[0], ch = c[0];
        for (k = 1; k < n; k++) { if (c[k] < cl) cl = c[k]; if (c[k] > ch) ch = c[k]; }
        lo = cl - st->bw_hz / 2; hi = ch + st->bw_hz / 2;
    }
    for (i = 0; i < rs->nsub; i++) {
        const rfr_sub *s = &t->sub[rs->sub0 + i];
        double dl = fabs(s->lo - st->centre_hz), dh = fabs(s->hi - st->centre_hz), d = dl < dh ? dl : dh;
        if (s->lo <= lo && hi <= s->hi) inside++;
        if (near < 0 || d < best) { near = i; best = d; }
    }
    if (!inside) {
        const rfr_sub *s = &t->sub[rs->sub0 + near];
        mhz(lo, a1); mhz(hi, a2); mhz(s->lo, a3); mhz(s->hi, a4);
        sprintf(err, "%s: channel %s-%s is not inside any sub-band; nearest %s %s-%s", rs->id, a1, a2, s->id, a3, a4);
        return -1;
    }
    why[0] = 0;
    for (i = 0; i < rs->nsub; i++) {
        const rfr_sub *sb = &t->sub[rs->sub0 + i];
        if (!(sb->lo <= lo && hi <= sb->hi)) continue;
        if (st->bw_hz < sb->min_bw) {
            sprintf(m, "%s: needs at least %g kHz bandwidth, have %g", sb->id, sb->min_bw / 1e3, st->bw_hz / 1e3); addwhy(why, &wl, m);
            continue;
        }
        if (sb->has_max_bw && st->bw_hz > sb->max_bw) {
            sprintf(m, "%s: covers at most %g kHz bandwidth, have %g", sb->id, sb->max_bw / 1e3, st->bw_hz / 1e3); addwhy(why, &wl, m);
            continue;
        }
        if (sb->req_hop && !st->hopping) {
            sprintf(m, "%s: rule covers frequency hopping only, this link holds one channel", sb->id); addwhy(why, &wl, m);
            continue;
        }
        if (sb->req_hop && hop_why(sb, st, m)) { addwhy(why, &wl, m); continue; }
        if (!st->has_eirp) { sprintf(m, "%s: EIRP unknown; set the TX power estimate", sb->id); addwhy(why, &wl, m); continue; }
        for (j = 0; j < sb->nacc; j++) {
            const rfr_access *a = &t->acc[sb->acc0 + j];
            double cap;
            if (access && access[0] && strcmp(a->mode, access)) continue;
            cap = eirp_cap(sb, a);
            if (st->eirp > cap) {
                sprintf(m, "%s/%s: EIRP %.1f dBm over %.1f; add %.1f dB attenuation", sb->id, a->mode, st->eirp, cap, st->eirp - cap);
                addwhy(why, &wl, m); continue;
            }
            if (a->requires_afa && !st->afa) {
                sprintf(m, "%s/%s: needs adaptive frequency agility, this link is fixed-channel", sb->id, a->mode); addwhy(why, &wl, m); continue;
            }
            if (a->requires_afa && (st->nch > 0 ? st->nch : 1) < a->afa_min) {
                sprintf(m, "%s/%s: agility needs at least %d channels, have %d", sb->id, a->mode, a->afa_min, st->nch > 0 ? st->nch : 1);
                addwhy(why, &wl, m); continue;
            }
            if (a->has_lbt && !st->can_sense) {
                sprintf(m, "%s/%s: needs LBT and the connector has no calibrated channel sense", sb->id, a->mode); addwhy(why, &wl, m); continue;
            }
            out->has_sb = 1; out->sb = *sb; out->acc = *a;
            return 0;
        }
    }
    if (!wl) { q(access ? access : "", r); sprintf(why, "no alternative named %s", access && access[0] ? r : "None"); }
    sprintf(err, "%s: no access fits -- %.3900s", rs->id, why);
    return -1;
}

int txg_duty_cap(const txg_plan *p, double *frac, double *win_s)
{
    const rfr_access *a = &p->acc;
    double caps[2];
    int n = 0;
    if (a->has_duty) caps[n++] = a->duty;
    if (a->has_mu) {
        double p_mw = pow(10.0, (p->st.has_eirp ? p->st.eirp : 0.0) / 10), c = a->mu * 100.0 / (p_mw > 1e-9 ? p_mw : 1e-9);
        caps[n++] = c < 1.0 ? c : 1.0;
    }
    if (!n || !a->has_win) return 0;
    *frac = n == 2 && caps[1] < caps[0] ? caps[1] : caps[0];
    *win_s = a->win;
    return 1;
}

void txg_describe(const txg_plan *p, char *out)
{
    const rfr_access *a = &p->acc;
    const txg_station *st = &p->st;
    double f, w;
    int l;
    if (!p->has_sb) { sprintf(out, "TX rules %s: no limits", p->rs.id); return; }
    l = sprintf(out, "TX rules %s/%s %.3f-%.3f MHz, access %s, EIRP %.1f of %.1f dBm", p->rs.id, p->sb.id, p->sb.lo / 1e6,
                p->sb.hi / 1e6, a->mode, st->eirp, eirp_cap(&p->sb, a));
    if (txg_duty_cap(p, &f, &w)) l += sprintf(out + l, ", duty %g %% per %g s", f * 100, w);
    if (a->has_burst) l += sprintf(out + l, ", burst %g s max", a->burst);
    if (a->has_on) l += sprintf(out + l, ", %g s on per %g s", a->on, a->onwin);
    if (a->min_off || a->min_off_frac) {
        l += sprintf(out + l, ", off %g s", a->min_off);
        if (a->min_off_frac) l += sprintf(out + l, " + %g x burst", a->min_off_frac);
    }
    if (a->has_lbt) {
        l += sprintf(out + l, ", LBT %.1f dBm for %g", lbt_threshold(&a->lbt, st->eirp, st->bw_hz), a->lbt.listen_s * 1e3);
        if (a->lbt.listen_rand_s) l += sprintf(out + l, "+%g", a->lbt.listen_rand_s * 1e3);
        l += sprintf(out + l, " ms");
    }
    if (plan_hopping(p)) {
        double lo = st->ch[0], hi = st->ch[0];
        int k;
        for (k = 1; k < st->nch; k++) { if (st->ch[k] < lo) lo = st->ch[k]; if (st->ch[k] > hi) hi = st->ch[k]; }
        l += sprintf(out + l, ", hopping %d channels %.3f-%.3f MHz, dwell %g s", st->nch, lo / 1e6, hi / 1e6, st->hop_dwell);
    } else if (plan_agile(p)) l += sprintf(out + l, ", agile over %d channels", st->nch);
    if (a->per_ch) l += sprintf(out + l, ", caps per channel");
    if (p->rs.verify) sprintf(out + l, ", values unverified: check the standard");
}

/* ======================= channel sense ======================= */
void txg_sense_init(txg_sense *s, double fs_dbm)
{
    memset(s, 0, sizeof *s);
    s->fs_dbm = fs_dbm; s->keep_s = 2.0; s->stale_s = 0.5;
}

void txg_sense_free(txg_sense *s) { free(s->h); s->h = 0; s->n = s->cap = 0; }

void txg_sense_feed(txg_sense *s, double dur_s, double power_dbfs, int own_tx, double now)
{
    int k = 0;
    if (s->n == s->cap) {
        int nc = s->cap ? s->cap * 2 : 256;
        txg_blk *h = (txg_blk *)realloc(s->h, sizeof *h * (size_t)nc);
        if (!h) return;
        s->h = h; s->cap = nc;
    }
    s->h[s->n].t0 = now - dur_s; s->h[s->n].t1 = now; s->h[s->n].own = own_tx;
    s->h[s->n].dbm = own_tx ? 0.0 : power_dbfs + s->fs_dbm;
    s->n++;
    while (k < s->n && s->h[k].t1 < now - s->keep_s) k++;
    if (k) { memmove(s->h, s->h + k, sizeof *s->h * (size_t)(s->n - k)); s->n -= k; }
}

int txg_sense_clear(const txg_sense *s, double listen_s, double thr_dbm, double now, char *why)
{
    double end, covered = 0.0, worst = -999.0;
    int i;
    if (!s->n || s->h[s->n - 1].t1 < now - s->stale_s) { strcpy(why, "no RX for channel sense"); return 0; }
    end = s->h[s->n - 1].t1;
    for (i = s->n - 1; i >= 0; i--) {
        if (s->h[i].t1 <= end - listen_s && covered > 0) break;
        if (s->h[i].own) { strcpy(why, "own transmission in the listen window"); return 0; }
        if (s->h[i].dbm > worst) worst = s->h[i].dbm;
        covered = end - s->h[i].t0;
    }
    if (covered < listen_s - 1e-9) { sprintf(why, "listened %.2f of %.2f ms", covered * 1e3, listen_s * 1e3); return 0; }
    if (worst > thr_dbm) { sprintf(why, "channel busy: %.1f dBm over %.1f", worst, thr_dbm); return 0; }
    sprintf(why, "clear at %.1f dBm", worst);
    return 1;
}

/* ======================= gate ======================= */
static double rnd(txg_gate *g)                /* 0 .. 1 */
{
    g->rng = (g->rng * 1103515245UL + 12345UL) & 0xFFFFFFFFUL;
    return (double)((g->rng >> 8) & 0xFFFFFFUL) / 16777216.0;
}

int txg_gate_init(txg_gate *g, const txg_plan *p, double margin, double tail_s, txg_sense *sense, char *err)
{
    const rfr_access *a = &p->acc;
    double f, w;
    int i;
    memset(g, 0, sizeof *g);
    if (!(margin > 0 && margin <= 1)) { strcpy(err, "margin must be in (0, 1]"); return -1; }
    g->plan = *p; g->margin = margin; g->tail_s = tail_s; g->sense = sense;
    g->last_end = -1e18;
    g->rng = (unsigned long)time(0) * 2654435761UL + 12345UL;
    if (txg_duty_cap(p, &f, &w) && p->has_sb) {
        g->win_s[g->nwin] = w; g->win_cap[g->nwin] = f * w * margin;
        sprintf(g->win_label[g->nwin], "duty %g %%/%g s", f * 100, w); g->nwin++;
    }
    if (a->has_on && a->has_onwin && a->onwin) {
        g->win_s[g->nwin] = a->onwin; g->win_cap[g->nwin] = a->on * margin;
        sprintf(g->win_label[g->nwin], "%g s on per %g s", a->on, a->onwin); g->nwin++;
    }
    g->keep = 1.0;
    for (i = 0; i < g->nwin; i++) if (g->win_s[i] > g->keep) g->keep = g->win_s[i];
    g->has_max_burst = a->has_burst;
    g->max_burst = a->burst * margin;
    g->nch = chans(&p->st, g->chz);
    g->hop = plan_hopping(p); g->agile = plan_agile(p); g->per_ch = a->per_ch;
    if (g->hop) { txg_hop_order(g->nch, p->st.hop_seed, g->order); g->dwell = p->st.hop_dwell; }
    return 0;
}

void txg_gate_free(txg_gate *g) { free(g->t0); free(g->t1); free(g->ch); g->t0 = g->t1 = 0; g->ch = 0; g->nair = g->capair = 0; }

static long slot_of(const txg_gate *g, double t) { return (long)floor(t / g->dwell + 1e-9); }
static int channel_at(const txg_gate *g, double t)
{
    if (!g->hop) return g->cur;
    { long k = slot_of(g, t) % g->nch; return g->order[k < 0 ? k + g->nch : k]; }
}
static int has_hz(const txg_gate *g) { return g->nch > 1 || g->hop; }

int txg_rx_channel(const txg_gate *g, double now, double *hz)
{
    if (!g->plan.has_sb || !has_hz(g)) return 0;
    *hz = g->chz[channel_at(g, now)];
    return 1;
}

int txg_unlimited(const txg_gate *g) { return !g->plan.has_sb; }

static double used(const txg_gate *g, double a0, double a1, int skip_burst, int ch)
{
    double tot = 0.0;
    int i;
    for (i = 0; i < g->nair; i++) {
        double a, b;
        if (skip_burst && g->burst && i == g->nair - 1) continue;
        if (ch >= 0 && g->ch[i] != ch) continue;
        a = g->t0[i] > a0 ? g->t0[i] : a0;
        b = g->t1[i] < a1 ? g->t1[i] : a1;
        if (b > a) tot += b - a;
    }
    return tot;
}

static void prune(txg_gate *g, double now)
{
    int k = 0;
    while (k < g->nair && !(g->burst && k == g->nair - 1) && g->t1[k] < now - g->keep) k++;
    if (k) {
        memmove(g->t0, g->t0 + k, sizeof(double) * (size_t)(g->nair - k));
        memmove(g->t1, g->t1 + k, sizeof(double) * (size_t)(g->nair - k));
        memmove(g->ch, g->ch + k, sizeof(int) * (size_t)(g->nair - k));
        g->nair -= k;
    }
}

void txg_begin(txg_gate *g, double now)
{
    if (g->nair == g->capair) {
        int nc = g->capair ? g->capair * 2 : 128;
        double *a = (double *)realloc(g->t0, sizeof(double) * (size_t)nc), *b;
        if (!a) return;
        g->t0 = a;
        b = (double *)realloc(g->t1, sizeof(double) * (size_t)nc);
        if (!b) return;
        g->t1 = b;
        { int *c = (int *)realloc(g->ch, sizeof(int) * (size_t)nc); if (!c) return; g->ch = c; }
        g->capair = nc;
    }
    g->t0[g->nair] = now; g->t1[g->nair] = now; g->ch[g->nair] = channel_at(g, now); g->nair++;
    g->burst = 1;
    g->have_listen = 0;
    g->have_hold = 0;
    if (g->waiting) { g->held_s += now - g->wait_since; g->waiting = 0; }
}

void txg_on_air(txg_gate *g, double t0, double dur_s)
{
    double e;
    if (!g->burst) txg_begin(g, t0);
    if (!g->burst) return;
    e = t0 + dur_s;
    if (e > g->t1[g->nair - 1]) g->t1[g->nair - 1] = e;
}

void txg_end_burst(txg_gate *g)
{
    if (!g->burst) return;
    g->t1[g->nair - 1] += g->tail_s;
    g->last_end = g->t1[g->nair - 1]; g->last_len = g->t1[g->nair - 1] - g->t0[g->nair - 1];
    g->burst = 0;
}

static double off_s(const txg_gate *g)
{
    return (g->plan.acc.min_off + g->plan.acc.min_off_frac * g->last_len) / g->margin;
}

/* 0 = fits; -1 = it would cross the hop slot's end; else 1 + the window it breaks.  Per-channel caps count only the
   burst's own channel: ch, or with ch < 0 the one the time gives. */
static int fits(const txg_gate *g, double t, double dur, int skip, int ch)
{
    int i, c = g->per_ch ? (ch < 0 ? channel_at(g, t) : ch) : -1;
    if (g->hop && g->dwell > 0 && t + dur > (slot_of(g, t) + 1) * g->dwell + 1e-9) return -1;
    for (i = 0; i < g->nwin; i++)
        if (used(g, t + dur - g->win_s[i], t, skip, c) + dur > g->win_cap[i] + 1e-12) return i + 1;
    return 0;
}

/* the cap fits() named, as txrules' label: "<window>" plus " on <MHz>" for a per-channel cap of a channel set */
static void fit_label(const txg_gate *g, int code, double t, int ch, char *out)
{
    int c = g->per_ch ? (ch < 0 ? channel_at(g, t) : ch) : -1;
    if (code < 0) { strcpy(out, "hop dwell slot"); return; }
    if (c >= 0 && has_hz(g)) sprintf(out, "%s on %.3f MHz", g->win_label[code - 1], g->chz[c] / 1e6);
    else strcpy(out, g->win_label[code - 1]);
}

static int never(const txg_gate *g, double dur, char *why)
{
    int i;
    if (g->has_max_burst && dur > g->max_burst + 1e-12) {
        sprintf(why, "burst %.3f s over the %g s limit", dur, g->plan.acc.burst); return 1;
    }
    if (g->hop && dur > g->dwell * g->margin + 1e-12) { sprintf(why, "burst %.3f s over the %g s hop dwell", dur, g->dwell); return 1; }
    for (i = 0; i < g->nwin; i++)
        if (dur > g->win_cap[i] + 1e-12) { sprintf(why, "burst %.3f s over %s = %.3f s with margin", dur, g->win_label[i], g->win_cap[i]); return 1; }
    return 0;
}

/* txrules._first_fit: 1 and *t, the earliest time >= lo a burst of dur fits on ch; ch < 0 takes whichever the time gives */
static int first_fit(const txg_gate *g, double lo, double dur, int ch, double *t)
{
    double hi, mid;
    int k;
    if (g->hop) {
        double x = lo;
        long n = g->nch + (long)(g->keep / g->dwell) + 2, i;
        for (i = 0; i < n; i++) {
            if (!fits(g, x, dur, 0, -1)) { *t = x; return 1; }
            x = (slot_of(g, x) + 1) * g->dwell;
        }
        return 0;
    }
    if (!fits(g, lo, dur, 0, ch)) { *t = lo; return 1; }
    hi = lo + g->keep + dur;
    if (fits(g, hi, dur, 0, ch)) return 0;
    for (k = 0; k < 60; k++) {
        mid = (lo + hi) / 2;
        if (fits(g, mid, dur, 0, ch)) lo = mid; else hi = mid;
    }
    *t = hi;
    return 1;
}

int txg_next_allowed(txg_gate *g, double dur, double now, double *wait)
{
    double lo, t, best = 0.0;
    char why[200];
    int c, any = 0;
    if (!g->plan.has_sb) { *wait = 0.0; return 1; }
    if (never(g, dur, why)) return 0;
    lo = !g->burst ? (now > g->last_end + off_s(g) ? now : g->last_end + off_s(g)) : now;
    if (g->agile && g->per_ch) {
        for (c = 0; c < g->nch; c++)
            if (first_fit(g, lo, dur, c, &t) && (!any || t < best)) { best = t; any = 1; }
        if (!any) return 0;
        *wait = best - now;
        return 1;
    }
    if (!first_fit(g, lo, dur, -1, &t)) return 0;
    *wait = t - now;
    return 1;
}

int txg_hold(txg_gate *g, double dur, double now, double *wait, char *why)
{
    *wait = 0.0; why[0] = 0;
    if (!g->plan.has_sb) return 1;
    if (never(g, dur, why)) return 0;
    if (g->plan.acc.has_lbt && !g->sense) { strcpy(why, "LBT required and no channel sense"); return 0; }
    prune(g, now);
    if (!txg_next_allowed(g, dur, now, wait)) { sprintf(why, "burst %.3f s never fits the window caps", dur); return 0; }
    if (*wait < 0.0) *wait = 0.0;
    return 1;
}

static txg_decision say(txg_gate *g, int action, double wait_s, const char *reason, double now)
{
    static const char *AN[3] = { "go", "wait", "refuse" };
    txg_decision d;
    char key[500];
    const char *c1;
    d.action = action; d.wait_s = wait_s; sprintf(d.reason, "%.399s", reason); d.has_channel = 0; d.channel_hz = 0.0;
    c1 = strchr(reason, ':');                   /* the key keeps the text up to the second ':' */
    if (c1 && strchr(c1 + 1, ':')) sprintf(key, "%s:%.*s", AN[action], (int)(strchr(c1 + 1, ':') - reason), reason);
    else sprintf(key, "%s:%.400s", AN[action], reason);
    if (action != TXG_GO && strcmp(key, g->last_key) && g->on_event) {
        char m[700];
        int l = sprintf(m, "TX %s: %.400s [%s", AN[action], reason, g->plan.rs.id);
        if (g->plan.has_sb) l += sprintf(m + l, "/%s", g->plan.sb.id);
        sprintf(m + l, "]");
        g->on_event(g->user, AN[action], m);
    }
    if (action == TXG_WAIT && !g->waiting) { g->waiting = 1; g->wait_since = g->clock ? g->clock(g->user) : now; }
    if (action != TXG_GO) { strcpy(g->last_key, key); sprintf(g->last_msg, "%s: %.400s", AN[action], reason); }
    else { g->last_key[0] = 0; g->last_msg[0] = 0; }
    return d;
}

/* agile: change channel; the sense history belongs to the old one */
static txg_decision move_to(txg_gate *g, int to, const char *why, double now)
{
    char m[400];
    int old = g->cur;
    g->cur = to; g->moves++; g->have_listen = 0; g->have_hold = 0;
    if (g->sense) g->sense->n = 0;
    sprintf(m, "AFA: %.200s on %.3f MHz, moving to %.3f MHz", why, g->chz[old] / 1e6, g->chz[to] / 1e6);
    return say(g, TXG_WAIT, g->plan.acc.has_lbt ? g->plan.acc.lbt.listen_s : 0.0, m, now);
}

txg_decision txg_request(txg_gate *g, double dur, double now)
{
    char why[400], lab[200];
    double off_until, wait;
    int broke;
    txg_decision d;
    prune(g, now);
    if (!g->plan.has_sb) { d.action = TXG_GO; d.wait_s = 0.0; d.reason[0] = 0; d.has_channel = 0; d.channel_hz = 0.0; return d; }
    if (never(g, dur, why)) { g->refused++; return say(g, TXG_REFUSE, 0.0, why, now); }
    off_until = g->last_end + off_s(g);
    if (now < off_until) {
        sprintf(why, "off-time %.0f ms after the last burst", off_s(g) * 1e3);
        return say(g, TXG_WAIT, off_until - now, why, now);
    }
    if (g->have_hold && g->hold_dur == dur && now < g->hold_until) return say(g, TXG_WAIT, g->hold_until - now, g->hold_why, now);
    broke = fits(g, now, dur, 0, -1);
    if (broke) fit_label(g, broke, now, -1, lab);
    if (broke && g->agile && g->per_ch) {
        int k;
        for (k = 1; k < g->nch; k++) {
            int c = (g->cur + k) % g->nch;
            if (!fits(g, now, dur, 0, c)) { sprintf(why, "%.180s used up", lab); return move_to(g, c, why, now); }
        }
    }
    if (broke) {
        if (!txg_next_allowed(g, dur, now, &wait)) wait = g->keep;
        g->have_hold = 1; g->hold_dur = dur; g->hold_until = now + wait;
        if (broke < 0) strcpy(g->hold_why, "waiting for the next hop slot");
        else sprintf(g->hold_why, "%.180s used up", lab);
        return say(g, TXG_WAIT, wait, g->hold_why, now);
    }
    if (g->plan.acc.has_lbt) {
        const rfr_lbt *l = &g->plan.acc.lbt;
        double thr;
        char cw[200];
        if (!g->sense) { g->refused++; return say(g, TXG_REFUSE, 0.0, "LBT required and no channel sense", now); }
        if (!g->have_listen) {
            g->listen = l->listen_s + (g->forced ? g->forced_draw : 0.0 + (l->listen_rand_s - 0.0) * rnd(g));
            g->forced = 0; g->have_listen = 1;
        }
        thr = lbt_threshold(l, g->plan.st.has_eirp ? g->plan.st.eirp : 0.0, g->plan.st.bw_hz);
        if (!txg_sense_clear(g->sense, g->listen, thr, now, cw)) {
            if (g->agile && !strncmp(cw, "channel busy", 12)) return move_to(g, (g->cur + 1) % g->nch, "LBT busy", now);
            sprintf(why, "LBT: %s", cw);
            return say(g, TXG_WAIT, g->listen, why, now);
        }
    }
    d = say(g, TXG_GO, 0.0, "", now);
    d.has_channel = has_hz(g);
    d.channel_hz = d.has_channel ? g->chz[channel_at(g, now)] : 0.0;
    return d;
}

int txg_extend(txg_gate *g, double total, double now)
{
    (void)now;
    if (!g->plan.has_sb) return 1;
    if (!g->burst) return 0;
    if (g->has_max_burst && total > g->max_burst + 1e-12) return 0;
    return !fits(g, g->t0[g->nair - 1], total, 1, g->ch[g->nair - 1]);
}

void txg_status(txg_gate *g, double now, char *out, int cap)
{
    char d[800];
    int i, l;
    txg_describe(&g->plan, d);
    l = sprintf(out, "%.*s", cap - 1, d);
    if (!g->plan.has_sb) return;
    {
        int c = g->per_ch ? channel_at(g, now) : -1;
        for (i = 0; i < g->nwin && l < cap - 120; i++) {
            l += sprintf(out + l, "; %s: %.2f of %.2f s used", g->win_label[i], used(g, now - g->win_s[i], now, 0, c), g->win_cap[i]);
            if (c >= 0 && has_hz(g)) l += sprintf(out + l, " on %.3f MHz", g->chz[c] / 1e6);
        }
        if (has_hz(g) && l < cap - 80) {
            l += sprintf(out + l, "; channel %.3f MHz", g->chz[channel_at(g, now)] / 1e6);
            if (g->agile) l += sprintf(out + l, ", %ld moves", g->moves);
        }
    }
    if (g->refused && l < cap - 40) l += sprintf(out + l, "; %ld refused", g->refused);
    if (g->held_s && l < cap - 40) l += sprintf(out + l, "; held %.1f s", g->held_s);
    if (g->last_msg[0] && l < cap - 10) sprintf(out + l, "; %.*s", cap - l - 4, g->last_msg);
}

/* ======================= the transmitter description, rfhint.hint_from ======================= */
int txg_split(const char *addr, char *base, int bcap, char *keys, int kcap)
{
    const char *s = 0, *p;
    int l;
    for (p = addr; (p = strstr(p, ";rf:")) != 0; p++) s = p;       /* rpartition: the last one */
    if (!s) { sprintf(base, "%.*s", bcap - 1, addr); keys[0] = 0; return 0; }
    sprintf(base, "%.*s", (int)(s - addr) < bcap - 1 ? (int)(s - addr) : bcap - 1, addr);
    p = s + 4;
    while (*p == ' ' || *p == '\t') p++;
    sprintf(keys, "%.*s", kcap - 1, p);
    l = (int)strlen(keys);
    while (l > 0 && (keys[l - 1] == ' ' || keys[l - 1] == '\t')) keys[--l] = 0;
    return 1;
}

static int getnum(const rfp_vals *v, const char *k, double *x)
{
    const char *s = rfp_get(v, k);
    if (!s[0]) return 0;
    *x = strtod(s, 0);
    return 1;
}

int txg_hint_from(const rfp_file *f, const char *text, int iq, double rate, const char *where, txg_hint *h, char *err)
{
    static rfp_vals o;
    double x, af, dev;
    const char *mod;
    if (rfp_parse_vals(f, text, where, err, &o)) return -1;
    memset(h, 0, sizeof *h);
    if (!getnum(&o, "f", &h->centre_hz)) { sprintf(err, "%.200s: f= is required, the TX centre frequency", where); return -1; }
    if (getnum(&o, "occ", &x)) h->bw_hz = x;
    else {
        mod = rfp_get(&o, "mod");
        if (!mod[0]) mod = iq ? "iq" : "fm";
        if (!strcmp(mod, "iq")) {
            if (!iq) { sprintf(err, "%.200s: mod=iq on an audio session; say how the audio reaches RF: mod=fm, am or ssb, or give occ", where); return -1; }
            h->bw_hz = rate;
        } else {
            if (iq) { sprintf(err, "%.200s: mod=%s on an I/Q session; use mod=iq or give occ", where, mod); return -1; }
            if (!getnum(&o, "af", &af)) af = rate / 2;
            if (!strcmp(mod, "fm")) {
                if (!getnum(&o, "dev", &dev)) { sprintf(err, "%.200s: mod=fm needs dev=, the peak deviation, or occ=", where); return -1; }
                h->bw_hz = 2.0 * (dev + af);
            } else h->bw_hz = !strcmp(mod, "am") ? 2.0 * af : af;
        }
    }
    if (getnum(&o, "eirp", &x)) h->eirp = x;
    else {
        double pout, a = 0.0, ant = 0.0, loss = 0.0;
        if (!getnum(&o, "pout", &pout)) { sprintf(err, "%.200s: give eirp=, or pout= the full-scale output in dBm with ant= and loss=", where); return -1; }
        getnum(&o, "atten", &a); getnum(&o, "ant", &ant); getnum(&o, "loss", &loss);
        h->eirp = pout - a + ant - loss;
    }
    h->has_eirp = 1;
    sprintf(h->region, "%.64s", rfp_get(&o, "region"));
    sprintf(h->access, "%.64s", rfp_get(&o, "access"));
    h->has_fs = getnum(&o, "fs_dbm", &h->fs_dbm);
    if (!getnum(&o, "tail", &h->tail_s)) h->tail_s = 0.0;
    h->hopping = !strcmp(rfp_get(&o, "hop"), "1");
    h->afa = !strcmp(rfp_get(&o, "afa"), "1");
    sprintf(h->channels, "%.599s", rfp_get(&o, "channels"));
    if (!getnum(&o, "hop_dwell", &h->hop_dwell)) h->hop_dwell = 0.0;
    if (getnum(&o, "hop_seed", &x)) h->hop_seed = (unsigned long)x; else h->hop_seed = 1;
    h->has_margin = getnum(&o, "margin", &h->margin);
    return 0;
}

/* ======================= --txgate-script ======================= */
static double s_now;
static FILE *s_out;
static double s_clock(void *u) { (void)u; return s_now; }
static void s_event(void *u, const char *kind, const char *msg) { (void)u; fprintf(s_out, "event %s %s\n", kind, msg); }

int txg_script(FILE *in, FILE *out)
{
    static rfr_table t;
    static txg_plan pl;
    static txg_gate g;
    static txg_sense sn;
    char line[1024], cmd[32], a[11][128], err[2048], st[2048];
    int have_plan = 0, have_gate = 0, n;
    s_out = out;
    while (fgets(line, sizeof line, in)) {
        line[strcspn(line, "\r\n")] = 0;
        n = sscanf(line, "%31s %127s %127s %127s %127s %127s %127s %127s %127s %127s %127s %127s", cmd, a[0], a[1], a[2], a[3], a[4],
                   a[5], a[6], a[7], a[8], a[9], a[10]);
        if (n < 1 || cmd[0] == '#') continue;
        if (!strcmp(cmd, "rules")) {
            if (rfr_load(&t)) fprintf(out, "rules ok %d\n", t.nset); else fprintf(out, "rules error %s\n", t.err);
        } else if (!strcmp(cmd, "plan") && n >= 9) {
            static txg_station s;
            memset(&s, 0, sizeof s);
            s.centre_hz = atof(a[1]); s.bw_hz = atof(a[2]);
            s.has_eirp = strcmp(a[3], "none") != 0; s.eirp = s.has_eirp ? atof(a[3]) : 0.0;
            s.hopping = atoi(a[4]); s.afa = atoi(a[5]); s.can_sense = atoi(a[6]); s.hop_seed = 1;
            if (n >= 10 && strcmp(a[8], "-")) s.nch = txg_parse_channels(a[8], s.ch, TXG_MAXCH, err);   /* chans dwell seed */
            if (n >= 11) s.hop_dwell = atof(a[9]);
            if (n >= 12) s.hop_seed = strtoul(a[10], 0, 10);
            if (s.nch < 0) { fprintf(out, "error %s\n", err); have_plan = 0; }
            else if (txg_plan_make(&t, a[0], &s, strcmp(a[7], "-") ? a[7] : "", &pl, err)) { fprintf(out, "error %s\n", err); have_plan = 0; }
            else { txg_describe(&pl, st); fprintf(out, "plan %s\n", st); have_plan = 1; }
        } else if (!strcmp(cmd, "gate") && n >= 4 && have_plan) {
            if (have_gate) txg_gate_free(&g);
            txg_sense_free(&sn);
            if (strcmp(a[2], "none")) txg_sense_init(&sn, atof(a[2]));
            if (txg_gate_init(&g, &pl, atof(a[0]), atof(a[1]), strcmp(a[2], "none") ? &sn : 0, err)) { fprintf(out, "error %s\n", err); have_gate = 0; }
            else {
                g.clock = s_clock; g.on_event = s_event; have_gate = 1;
                fprintf(out, "gate ok\n");
            }
        } else if (!strcmp(cmd, "t") && n >= 2) s_now = atof(a[0]);
        else if (!have_gate) fprintf(out, "error no gate\n");
        else if (!strcmp(cmd, "listen") && n >= 2) { g.forced = 1; g.forced_draw = atof(a[0]); }
        else if (!strcmp(cmd, "request") && n >= 2) {
            txg_decision d = txg_request(&g, atof(a[0]), s_now);
            if (d.action == TXG_GO && d.has_channel) fprintf(out, "go ch %.1f\n", d.channel_hz);
            else if (d.action == TXG_GO) fprintf(out, "go\n");
            else if (d.action == TXG_WAIT) fprintf(out, "wait %.6f %s\n", d.wait_s, d.reason);
            else fprintf(out, "refuse %s\n", d.reason);
        } else if (!strcmp(cmd, "begin")) txg_begin(&g, s_now);
        else if (!strcmp(cmd, "onair") && n >= 3) txg_on_air(&g, atof(a[0]), atof(a[1]));
        else if (!strcmp(cmd, "end")) txg_end_burst(&g);
        else if (!strcmp(cmd, "extend") && n >= 2) fprintf(out, "%d\n", txg_extend(&g, atof(a[0]), s_now));
        else if (!strcmp(cmd, "next") && n >= 2) {
            double w;
            if (txg_next_allowed(&g, atof(a[0]), s_now, &w)) fprintf(out, "%.6f\n", w); else fprintf(out, "none\n");
        } else if (!strcmp(cmd, "hold") && n >= 2) {
            double w;
            char why[200];
            if (txg_hold(&g, atof(a[0]), s_now, &w, why)) fprintf(out, "%.6f\n", w); else fprintf(out, "none\n");
        } else if (!strcmp(cmd, "rxch")) {
            double hz;
            if (txg_rx_channel(&g, s_now, &hz)) fprintf(out, "%.1f\n", hz); else fprintf(out, "none\n");
        } else if (!strcmp(cmd, "status")) { txg_status(&g, s_now, st, sizeof st); fprintf(out, "%s\n", st); }
        else if (!strcmp(cmd, "inburst")) fprintf(out, "%d\n", g.burst);
        else if (!strcmp(cmd, "feed") && n >= 4) { if (g.sense) txg_sense_feed(g.sense, atof(a[0]), atof(a[1]), atoi(a[2]), s_now); }
        else if (!strcmp(cmd, "clear") && n >= 3) {
            char w[200];
            if (!g.sense) fprintf(out, "error no sense\n");
            else { int ok = txg_sense_clear(g.sense, atof(a[0]), atof(a[1]), s_now, w); fprintf(out, "%d %s\n", ok, w); }
        } else fprintf(out, "error bad command %s\n", line);
        fflush(out);
    }
    return 0;
}
