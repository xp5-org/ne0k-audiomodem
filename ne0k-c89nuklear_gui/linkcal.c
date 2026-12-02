/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* linkcal.c -- link calibration verdict, rows, DATA and report frames; see linkcal.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "linkcal.h"

static void why_add(lc_dir *d, const char *s)
{
    if (d->nwhy < 6) { sprintf(d->why[d->nwhy], "%.299s", s); d->nwhy++; }
}

void lc_judge(lc_dir *d)
{
    char s[300], lost[160];
    int k, nl = 0, nh = 0, worst = -1, best = 0, n;
    lost[0] = 0;
    d->nwhy = 0;
    if (d->n <= 0) why_add(d, "no rounds ran");
    for (k = 0; k < d->n; k++) {
        if (!d->p[k].heard) {
            if (strlen(lost) < 140) sprintf(lost + strlen(lost), "%s%d", nl ? "," : "", k + 1);
            nl++;
            continue;
        }
        if (worst < 0 || d->p[k].active < d->p[worst].active) worst = k;
        if (d->p[k].active > best) best = d->p[k].active;
        nh++;
    }
    if (nl) { sprintf(s, "no probe heard in round %s: the handshake did not complete", lost); why_add(d, s); }
    if (nh) {
        int first = 0;
        while (!d->p[first].heard) first++;
        n = d->p[first].carriers > 1 ? d->p[first].carriers : 1;
        if (d->p[worst].active < LC_NEED_ACTIVE_FRAC * n) {
            sprintf(s, "too few usable carriers: %d of %d in the worst round, the link needs %d", d->p[worst].active, n,
                    (int)ceil(LC_NEED_ACTIVE_FRAC * n));
            why_add(d, s);
        }
        if (best && d->p[worst].active < LC_NEED_SPREAD * best) {
            sprintf(s, "unstable channel: usable carriers swing from %d to %d between rounds, so a table measured in a "
                       "good moment fails in a bad one", best, d->p[worst].active);
            why_add(d, s);
        }
    }
    if (d->sent < 0) why_add(d, "the peer's report of the DATA frames never arrived");
    else if (d->sent && d->got < LC_NEED_DECODE * d->sent) {
        sprintf(s, "DATA frames lost: %d of %d decoded, the link needs %d", d->got, d->sent,
                (int)ceil(LC_NEED_DECODE * d->sent));
        why_add(d, s);
    } else if (!d->sent && nh) why_add(d, "no DATA frames were sent");
    d->ok = d->nwhy == 0;
}

int lc_ok(const lc_result *r)
{
    int k;
    if (r->ndir <= 0) return 0;
    for (k = 0; k < r->ndir; k++) if (!r->dir[k].ok) return 0;
    return 1;
}

typedef struct { char *p; int len, cap, bad; } sb;

static void put(sb *b, const char *k, const char *v)
{
    int lk = (int)strlen(k), lv = (int)strlen(v);
    if (b->bad || b->len + lk + lv + 3 > b->cap) { b->bad = 1; return; }
    memcpy(b->p + b->len, k, (size_t)lk); b->len += lk;
    b->p[b->len++] = '=';
    memcpy(b->p + b->len, v, (size_t)lv); b->len += lv;
    b->p[b->len++] = '\n';
    b->p[b->len] = 0;
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* statistics.median */
static double median(double *v, int n)
{
    qsort(v, (size_t)n, sizeof *v, cmp_d);
    return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

static void dir_rows(sb *b, const lc_dir *d, const char *p)
{
    char k[200], v[LC_WHY + 64];
    double a[LC_MAX_ROUNDS], s[LC_MAX_ROUNDS], q[LC_MAX_ROUNDS], c[LC_MAX_ROUNDS];
    int i, nh = 0, ns = 0, ni = 0, nc = 0, first = -1;
    for (i = 0; i < d->n; i++) {
        const lc_probe *x = &d->p[i];
        if (!x->heard) continue;
        if (first < 0) first = i;
        a[nh++] = x->active;
        if (x->has_snr) s[ns++] = x->snr_db;
        if (x->has_isi) q[ni++] = x->isi_db;
        if (x->has_ppm) c[nc++] = x->clock_ppm;
    }
    sprintf(k, "%.120s.ok", p); put(b, k, d->ok ? "yes" : "no");
    sprintf(k, "%.120s.probes", p); sprintf(v, "%d/%d heard", nh, d->n); put(b, k, v);
    if (nh) {
        double med = median(a, nh);
        sprintf(k, "%.120s.carriers", p);
        sprintf(v, "min=%d median=%g max=%d of %d", (int)a[0], med, (int)a[nh - 1], d->p[first].carriers);
        put(b, k, v);
        if (ns) {
            double ms = median(s, ns);
            sprintf(k, "%.120s.snr_db", p); sprintf(v, "min=%.1f median=%.1f max=%.1f", s[0], ms, s[ns - 1]); put(b, k, v);
        }
        if (ni) {
            median(q, ni);
            sprintf(k, "%.120s.isi_ceiling_db", p); sprintf(v, "min=%.1f", q[0]); put(b, k, v);
        }
        if (nc) {
            double mc = median(c, nc);
            sprintf(k, "%.120s.clock_ppm", p); sprintf(v, "min=%+.1f median=%+.1f max=%+.1f", c[0], mc, c[nc - 1]);
            put(b, k, v);
        }
    }
    sprintf(k, "%.120s.rounds", p);
    v[0] = 0;
    for (i = 0; i < d->n; i++) {
        const lc_probe *x = &d->p[i];
        char one[40];
        if (!x->heard) strcpy(one, "-");
        else if (x->has_snr) sprintf(one, "%dc/%.0fdB", x->active, x->snr_db);
        else sprintf(one, "%dc/?dB", x->active);
        sprintf(v + strlen(v), "%s%s", i ? " " : "", one);
    }
    put(b, k, v);
    sprintf(k, "%.120s.frames", p);
    if (d->sent < 0) strcpy(v, "no report"); else sprintf(v, "%d/%d decoded", d->got, d->sent);
    put(b, k, v);
    if (d->nwhy) {
        sprintf(k, "%.120s.why", p);
        v[0] = 0;
        for (i = 0; i < d->nwhy; i++) sprintf(v + strlen(v), "%s%s", i ? "; " : "", d->why[i]);
        put(b, k, v);
    }
}

static void verdict(const lc_result *r, char *v)
{
    int i, j, nb = 0;
    if (lc_ok(r)) { strcpy(v, "PASS: the OFDM link should hold on this pair at these settings"); return; }
    strcpy(v, "FAIL: ");
    for (i = 0; i < r->ndir; i++) {
        const lc_dir *d = &r->dir[i];
        if (d->ok) continue;
        sprintf(v + strlen(v), "%s%s: ", nb++ ? " | " : "", d->name);
        for (j = 0; j < d->nwhy; j++) sprintf(v + strlen(v), "%s%s", j ? "; " : "", d->why[j]);
    }
}

static void res_rows(sb *b, const lc_result *r, const char *prefix)
{
    char p[64], k[200], v[2 * LC_WHY + 64];
    int i;
    sprintf(p, "%.40s.%d", prefix, r->n_fft);
    sprintf(k, "%.60s.ok", p); put(b, k, lc_ok(r) ? "yes" : "no");
    sprintf(k, "%.60s.phy", p); sprintf(v, "n_fft=%d cp_ratio=%g fs=%d", r->n_fft, r->cp_ratio, r->fs); put(b, k, v);
    sprintf(k, "%.60s.secs", p); sprintf(v, "%.0f", r->secs); put(b, k, v);
    for (i = 0; i < r->ndir; i++) {
        char dp[200];
        sprintf(dp, "%.60s.%.15s", p, r->dir[i].name);
        dir_rows(b, &r->dir[i], dp);
    }
    for (i = 0; i < r->nnotes; i++) { sprintf(k, "%.60s.note", p); put(b, k, r->notes[i]); }
    sprintf(k, "%.60s.verdict", p); verdict(r, v); put(b, k, v);
}

int lc_rows(const lc_result *r, const char *prefix, char *out, int cap)
{
    sb b;
    b.p = out; b.len = 0; b.cap = cap; b.bad = 0;
    if (cap > 0) out[0] = 0;
    res_rows(&b, r, prefix);
    return b.bad ? -1 : b.len;
}

int lc_summary_rows(const lc_result *r, int n, const char *prefix, char *out, int cap)
{
    sb b;
    char k[80], v[300];
    int i, best = -1;
    b.p = out; b.len = 0; b.cap = cap; b.bad = 0;
    if (cap > 0) out[0] = 0;
    for (i = 0; i < n; i++) {
        res_rows(&b, &r[i], prefix);
        if (lc_ok(&r[i]) && (best < 0 || r[i].cp_ratio < r[best].cp_ratio
                             || (r[i].cp_ratio == r[best].cp_ratio && r[i].n_fft < r[best].n_fft))) best = i;
    }
    if (n > 0) {
        int nat[4] = { 0, 0, 0, 0 }, j, d;
        char h[4][16];
        for (i = 0; i < n; i++) for (j = 0; j < 4; j++) if (!nat[j]) nat[j] = r[i].native[j];
        for (j = 0; j < 4; j++) { if (nat[j] > 0) sprintf(h[j], "%d", nat[j]); else strcpy(h[j], "?"); }
        sprintf(k, "%.40s.native_hz", prefix);
        sprintf(v, "rx=%s tx=%s peer_rx=%s peer_tx=%s stream=%d", h[0], h[1], h[2], h[3], r[0].fs);
        put(&b, k, v);
        for (d = 0; d < 2; d++) {                    /* direction 0 is this host's RX, 1 its TX */
            static double c[4 * LC_MAX_ROUNDS];
            int nc = 0;
            for (i = 0; i < n; i++) {
                if (d >= r[i].ndir) continue;
                for (j = 0; j < r[i].dir[d].n; j++) {
                    const lc_probe *x = &r[i].dir[d].p[j];
                    if (x->heard && x->has_ppm && nc < 4 * LC_MAX_ROUNDS) c[nc++] = x->clock_ppm;
                }
            }
            if (nc) sprintf(h[d], "%+.1f", median(c, nc)); else strcpy(h[d], "?");
        }
        sprintf(k, "%.40s.clock_ppm", prefix); sprintf(v, "rx=%s tx=%s", h[0], h[1]); put(&b, k, v);
    }
    sprintf(k, "%.40s.ok", prefix); put(&b, k, best >= 0 ? "yes" : "no");
    sprintf(k, "%.40s.recommend", prefix);
    if (best >= 0) sprintf(v, "n_fft=%d cp_ratio=%g", r[best].n_fft, r[best].cp_ratio);
    else strcpy(v, "none: no tried n_fft holds a link on this pair; move the devices closer, raise the volume or try "
                   "other n_fft sizes, nfft=all");
    put(&b, k, v);
    return b.bad ? -1 : b.len;
}

int lc_frame(int rnd, int i, int nbytes, unsigned char *out)
{
    char head[24];
    int h, k;
    sprintf(head, "LCAL%02d:%03d", rnd, i);
    h = (int)strlen(head);
    memcpy(out, head, (size_t)h);
    for (k = 0; k < nbytes - h; k++) out[h + k] = (unsigned char)((rnd * 31 + i * 7 + k) & 0xFF);
    return nbytes > h ? nbytes : h;
}

int lc_frame_parse(const unsigned char *d, int n, int *rnd, int *i)
{
    char t[8];
    if (n < 10 || memcmp(d, "LCAL", 4) || d[6] != ':') return 0;
    memcpy(t, d + 4, 2); t[2] = 0; *rnd = atoi(t);
    memcpy(t, d + 7, 3); t[3] = 0; *i = atoi(t);
    return 1;
}

/* a JSON number, or null; Python's json.dumps of a float always has a dot or an exponent */
static void jnum(char *o, int has, double v, int is_int)
{
    if (!has) strcpy(o, "null");
    else if (is_int) sprintf(o, "%d", (int)v);
    else {
        sprintf(o, "%.1f", v);
    }
}

/* a value rounded to 0.01 as Python's repr prints it: no trailing zeros past the first decimal */
static void jnum2(char *o, int has, double v)
{
    size_t n;
    if (!has) { strcpy(o, "null"); return; }
    sprintf(o, "%.2f", v);
    n = strlen(o);
    if (o[n - 1] == '0') o[n - 1] = 0;
}

int lc_report(int rnd, int got, int sent, const lc_probe *p, const int native[2], char *out, int cap)
{
    char s[260], a[32], c[32], e[32], f[32], g[32], d[2][16];
    int j;
    for (j = 0; j < 2; j++) { if (native && native[j] > 0) sprintf(d[j], "%d", native[j]); else strcpy(d[j], "null"); }
    if (!p || !p->heard) sprintf(s, "LCRP{\"r\":%d,\"g\":%d,\"n\":%d,\"p\":null,\"d\":[%s,%s]}", rnd, got, sent, d[0], d[1]);
    else {
        jnum(a, 1, p->active, 1); jnum(c, 1, p->carriers, 1);
        jnum(e, p->has_snr, p->snr_db, 0); jnum(f, p->has_isi, p->isi_db, 0); jnum2(g, p->has_ppm, p->clock_ppm);
        sprintf(s, "LCRP{\"r\":%d,\"g\":%d,\"n\":%d,\"p\":[%s,%s,%s,%s,%s],\"d\":[%s,%s]}", rnd, got, sent, a, c, e, f, g,
                d[0], d[1]);
    }
    if ((int)strlen(s) + 1 > cap) return -1;
    strcpy(out, s);
    return (int)strlen(s);
}

/* the value after "key": in a flat JSON object; returns a pointer to it or 0 */
static const char *jkey(const char *s, const char *key)
{
    char k[16];
    const char *p;
    sprintf(k, "\"%s\"", key);
    p = strstr(s, k);
    if (!p) return 0;
    p += strlen(k);
    while (*p == ' ') p++;
    if (*p != ':') return 0;
    p++;
    while (*p == ' ') p++;
    return p;
}

static const char *jval(const char *p, int *has, double *v)
{
    char *e;
    while (*p == ' ') p++;
    if (!strncmp(p, "null", 4)) { *has = 0; *v = 0.0; return p + 4; }
    *v = strtod(p, &e);
    if (e == p) return 0;
    *has = 1;
    return e;
}

int lc_report_parse(const unsigned char *d, int n, int *rnd, int *got, int *sent, lc_probe *p, int native[2])
{
    char s[400];
    const char *q;
    double v;
    int has, k;
    if (n < 5 || n >= (int)sizeof s || memcmp(d, "LCRP", 4)) return 0;
    memcpy(s, d + 4, (size_t)(n - 4)); s[n - 4] = 0;
    if (!(q = jkey(s, "r"))) return 0;
    *rnd = atoi(q);
    if (!(q = jkey(s, "g"))) return 0;
    *got = atoi(q);
    if (!(q = jkey(s, "n"))) return 0;
    *sent = atoi(q);
    native[0] = native[1] = 0;
    if ((q = jkey(s, "d")) != 0 && *q == '[') {               /* optional: a peer that sends no rates */
        q++;
        for (k = 0; k < 2; k++) {
            if (!(q = jval(q, &has, &v))) break;
            native[k] = has ? (int)v : 0;
            while (*q == ' ') q++;
            if (*q != ',') break;
            q++;
        }
    }
    if (!(q = jkey(s, "p"))) return 0;
    memset(p, 0, sizeof *p);
    if (!strncmp(q, "null", 4)) return 1;
    if (*q != '[') return 0;
    q++;
    for (k = 0; k < 5; k++) {
        while (*q == ' ') q++;
        if (k == 4 && *q == ']') break;                        /* a peer that sends no clock offset */
        if (!(q = jval(q, &has, &v))) return 0;
        if (k == 0) p->active = (int)v;
        else if (k == 1) p->carriers = (int)v;
        else if (k == 2) { p->has_snr = has; p->snr_db = v; }
        else if (k == 3) { p->has_isi = has; p->isi_db = v; }
        else { p->has_ppm = has; p->clock_ppm = v; }
        while (*q == ' ') q++;
        if (*q == ',') q++;
    }
    p->heard = 1;
    return 1;
}
