/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* rfpage.c -- see rfpage.h.  Strict JSON in, the rf_params.json checks of txrules_check.validate_params, and the
 * value rules of rfhint.py: parse_num, value, parse, to_text, check_values.  Messages match the Python ones so a
 * test can hold both GUIs to the same text. */
#define _POSIX_C_SOURCE 200112L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "rfpage.h"

#ifndef RFP_SRC_DIR
#define RFP_SRC_DIR ""
#endif
#define MAX_BYTES (1L << 20)

static char exe_dir[1024];

void rfp_set_exe_dir(const char *dir)
{
    sprintf(exe_dir, "%.1000s", dir ? dir : "");
}

/* ======================= strict JSON ======================= */
typedef struct {
    char t;                   /* o object, a array, s string, n number, T true, F false, z null */
    long a, b;                /* source span */
    double num;
    int isint;
    long str, len;            /* decoded string in the pool */
    long key, klen;           /* member name, objects only; -1 */
    int kid, next, n;
} jn;

typedef struct {
    const char *s;
    long n, i;
    jn *nd;
    int nn, ncap;
    char *pool;
    long pn;
    int depth;
    char err[240];
} jp;

static int fin(double v) { return v == v && v - v == 0.0; }

static void jerr(jp *p, const char *msg, long at)
{
    long line = 1, last = -1, k;
    if (p->err[0]) return;
    for (k = 0; k < at && k < p->n; k++) if (p->s[k] == '\n') { line++; last = k; }
    sprintf(p->err, "not JSON: %.120s at line %ld column %ld", msg, line, at - last);
}

static int jnew(jp *p, char t)
{
    jn *x;
    if (p->nn == p->ncap) {
        int nc = p->ncap ? p->ncap * 2 : 256;
        jn *q = (jn *)realloc(p->nd, sizeof(jn) * (size_t)nc);
        if (!q) { strcpy(p->err, "out of memory"); return -1; }
        p->nd = q; p->ncap = nc;
    }
    x = &p->nd[p->nn];
    memset(x, 0, sizeof *x);
    x->t = t; x->a = p->i; x->kid = x->next = -1; x->key = -1; x->str = -1;
    return p->nn++;
}

static void jws(jp *p)
{
    while (p->i < p->n && (p->s[p->i] == ' ' || p->s[p->i] == '\t' || p->s[p->i] == '\r' || p->s[p->i] == '\n')) p->i++;
}

static int hex4(const char *s, unsigned *out)
{
    int k;
    unsigned v = 0;
    for (k = 0; k < 4; k++) {
        char c = s[k];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f') v |= (unsigned)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') v |= (unsigned)(c - 'A' + 10);
        else return -1;
    }
    *out = v;
    return 0;
}

static void put_utf8(jp *p, unsigned c)
{
    char *o = p->pool + p->pn;
    if (c < 0x80) { o[0] = (char)c; p->pn += 1; }
    else if (c < 0x800) { o[0] = (char)(0xC0 | (c >> 6)); o[1] = (char)(0x80 | (c & 63)); p->pn += 2; }
    else if (c < 0x10000) { o[0] = (char)(0xE0 | (c >> 12)); o[1] = (char)(0x80 | ((c >> 6) & 63)); o[2] = (char)(0x80 | (c & 63)); p->pn += 3; }
    else { o[0] = (char)(0xF0 | (c >> 18)); o[1] = (char)(0x80 | ((c >> 12) & 63)); o[2] = (char)(0x80 | ((c >> 6) & 63));
           o[3] = (char)(0x80 | (c & 63)); p->pn += 4; }
}

/* a string at p->i, the opening quote; decoded into the pool, returns its offset or -1 */
static long jstr(jp *p, long *len)
{
    long start = p->i, off = p->pn;
    p->i++;
    for (;;) {
        unsigned char c;
        if (p->i >= p->n) { jerr(p, "Unterminated string starting at", start); return -1; }
        c = (unsigned char)p->s[p->i];
        if (c == '"') { p->i++; break; }
        if (c < 0x20) { jerr(p, "Invalid control character at", p->i); return -1; }
        if (c != '\\') { p->pool[p->pn++] = (char)c; p->i++; continue; }
        if (p->i + 1 >= p->n) { jerr(p, "Unterminated string starting at", start); return -1; }
        c = (unsigned char)p->s[p->i + 1];
        p->i += 2;
        switch (c) {
        case '"': p->pool[p->pn++] = '"'; break;
        case '\\': p->pool[p->pn++] = '\\'; break;
        case '/': p->pool[p->pn++] = '/'; break;
        case 'b': p->pool[p->pn++] = '\b'; break;
        case 'f': p->pool[p->pn++] = '\f'; break;
        case 'n': p->pool[p->pn++] = '\n'; break;
        case 'r': p->pool[p->pn++] = '\r'; break;
        case 't': p->pool[p->pn++] = '\t'; break;
        case 'u': {
            unsigned u, lo;
            if (p->i + 4 > p->n || hex4(p->s + p->i, &u)) { jerr(p, "Invalid \\uXXXX escape", p->i - 1); return -1; }
            p->i += 4;
            if (u >= 0xD800 && u < 0xDC00 && p->i + 6 <= p->n && p->s[p->i] == '\\' && p->s[p->i + 1] == 'u' &&
                !hex4(p->s + p->i + 2, &lo) && lo >= 0xDC00 && lo < 0xE000) {
                u = 0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00);
                p->i += 6;
            }
            put_utf8(p, u);
            break;
        }
        default: jerr(p, "Invalid \\escape", p->i - 2); return -1;
        }
    }
    *len = p->pn - off;
    p->pool[p->pn++] = 0;
    return off;
}

static int jval(jp *p);

static int jlit(jp *p, const char *w)
{
    long l = (long)strlen(w);
    return p->i + l <= p->n && !strncmp(p->s + p->i, w, (size_t)l);
}

static int jnum(jp *p)
{
    long k = p->i, st = p->i;
    int x, isint = 1;
    char buf[64];
    if (k < p->n && p->s[k] == '-') k++;
    if (k < p->n && p->s[k] == '0') k++;
    else if (k < p->n && p->s[k] >= '1' && p->s[k] <= '9') { while (k < p->n && p->s[k] >= '0' && p->s[k] <= '9') k++; }
    else { jerr(p, "Expecting value", st); return -1; }
    if (k < p->n && p->s[k] == '.' && k + 1 < p->n && p->s[k + 1] >= '0' && p->s[k + 1] <= '9') {
        isint = 0; k++;
        while (k < p->n && p->s[k] >= '0' && p->s[k] <= '9') k++;
    }
    if (k < p->n && (p->s[k] == 'e' || p->s[k] == 'E')) {
        long e = k + 1;
        if (e < p->n && (p->s[e] == '+' || p->s[e] == '-')) e++;
        if (e < p->n && p->s[e] >= '0' && p->s[e] <= '9') {
            isint = 0; k = e;
            while (k < p->n && p->s[k] >= '0' && p->s[k] <= '9') k++;
        }
    }
    if (k - st >= (long)sizeof buf) { jerr(p, "number too long", st); return -1; }
    if ((x = jnew(p, 'n')) < 0) return -1;
    memcpy(buf, p->s + st, (size_t)(k - st)); buf[k - st] = 0;
    p->nd[x].num = strtod(buf, 0);
    p->nd[x].isint = isint;
    p->i = k;
    p->nd[x].b = k;
    return x;
}

static int jval(jp *p)
{
    int x, last = -1;
    char c;
    jws(p);
    if (p->i >= p->n) { jerr(p, "Expecting value", p->i); return -1; }
    c = p->s[p->i];
    if (c == '{' || c == '[') {
        int obj = c == '{';
        if (++p->depth > 64) { jerr(p, "nested too deep", p->i); return -1; }
        if ((x = jnew(p, obj ? 'o' : 'a')) < 0) return -1;
        p->i++;
        jws(p);
        if (p->i < p->n && p->s[p->i] == (obj ? '}' : ']')) { p->i++; p->nd[x].b = p->i; p->depth--; return x; }
        for (;;) {
            long key = -1, klen = 0;
            int v, k;
            if (obj) {
                jws(p);
                if (p->i >= p->n || p->s[p->i] != '"') { jerr(p, "Expecting property name enclosed in double quotes", p->i); return -1; }
                if ((key = jstr(p, &klen)) < 0) return -1;
                for (k = p->nd[x].kid; k >= 0; k = p->nd[k].next)
                    if (p->nd[k].klen == klen && !memcmp(p->pool + p->nd[k].key, p->pool + key, (size_t)klen)) {
                        sprintf(p->err, "duplicate key '%.60s'", p->pool + key);
                        return -1;
                    }
                jws(p);
                if (p->i >= p->n || p->s[p->i] != ':') { jerr(p, "Expecting ':' delimiter", p->i); return -1; }
                p->i++;
            }
            if ((v = jval(p)) < 0) return -1;
            p->nd[v].key = key; p->nd[v].klen = klen;
            if (last < 0) p->nd[x].kid = v; else p->nd[last].next = v;
            last = v; p->nd[x].n++;
            jws(p);
            if (p->i < p->n && p->s[p->i] == ',') { p->i++; continue; }
            if (p->i < p->n && p->s[p->i] == (obj ? '}' : ']')) { p->i++; break; }
            jerr(p, "Expecting ',' delimiter", p->i);
            return -1;
        }
        p->nd[x].b = p->i; p->depth--;
        return x;
    }
    if (c == '"') {
        long len;
        if ((x = jnew(p, 's')) < 0) return -1;
        if ((p->nd[x].str = jstr(p, &len)) < 0) return -1;
        p->nd[x].len = len; p->nd[x].b = p->i;
        return x;
    }
    if (jlit(p, "NaN") || jlit(p, "Infinity") || jlit(p, "-Infinity")) {
        sprintf(p->err, "%s is not allowed, write a finite number", jlit(p, "NaN") ? "NaN" : jlit(p, "-Infinity") ? "-Infinity" : "Infinity");
        return -1;
    }
    if (jlit(p, "true")) { x = jnew(p, 'T'); p->i += 4; }
    else if (jlit(p, "false")) { x = jnew(p, 'F'); p->i += 5; }
    else if (jlit(p, "null")) { x = jnew(p, 'z'); p->i += 4; }
    else return jnum(p);
    if (x >= 0) p->nd[x].b = p->i;
    return x;
}

/* the first n bytes as UTF-8: -1 when good, else the offset of the first bad byte */
static long utf8_bad(const unsigned char *s, long n)
{
    long i = 0;
    while (i < n) {
        unsigned c = s[i];
        int k, len;
        unsigned cp;
        if (c < 0x80) { i++; continue; }
        if (c >= 0xC2 && c <= 0xDF) { len = 2; cp = c & 31; }
        else if (c >= 0xE0 && c <= 0xEF) { len = 3; cp = c & 15; }
        else if (c >= 0xF0 && c <= 0xF4) { len = 4; cp = c & 7; }
        else return i;
        if (i + len > n) return i;
        for (k = 1; k < len; k++) { if ((s[i + k] & 0xC0) != 0x80) return i; cp = (cp << 6) | (s[i + k] & 63); }
        if ((len == 3 && cp < 0x800) || (len == 4 && (cp < 0x10000 || cp > 0x10FFFF)) || (cp >= 0xD800 && cp < 0xE000)) return i;
        i += len;
    }
    return -1;
}

/* parse; the root node, or -1 with p->err set */
static int jparse(jp *p, const char *data, long len)
{
    int root;
    memset(p, 0, sizeof *p);
    if (len >= 3 && (unsigned char)data[0] == 0xEF && (unsigned char)data[1] == 0xBB && (unsigned char)data[2] == 0xBF) { data += 3; len -= 3; }
    p->s = data; p->n = len;
    p->pool = (char *)malloc((size_t)len + 16);
    if (!p->pool) { strcpy(p->err, "out of memory"); return -1; }
    root = jval(p);
    if (root < 0) return -1;
    jws(p);
    if (p->i < p->n) { jerr(p, "Extra data", p->i); return -1; }
    return root;
}

static void jfree(jp *p) { free(p->nd); free(p->pool); p->nd = 0; p->pool = 0; }

static int jget(const jp *p, int obj, const char *key)
{
    int k;
    long l = (long)strlen(key);
    if (obj < 0 || p->nd[obj].t != 'o') return -1;
    for (k = p->nd[obj].kid; k >= 0; k = p->nd[k].next)
        if (p->nd[k].klen == l && !memcmp(p->pool + p->nd[k].key, key, (size_t)l)) return k;
    return -1;
}

static const char *jkey(const jp *p, int x) { return p->pool + p->nd[x].key; }
static const char *jtxt(const jp *p, int x) { return p->pool + p->nd[x].str; }

/* ======================= problem list ======================= */
typedef struct { char *out; int cap, n; long used; } plist;

static void padd(plist *pl, const char *name, const char *msg)
{
    long need = (long)strlen(name) + (long)strlen(msg) + 4;
    pl->n++;
    if (!pl->out || pl->used + need >= pl->cap) return;
    pl->used += sprintf(pl->out + pl->used, "%s%s: %s", pl->used ? "\n" : "", name, msg);
}

/* Python's repr of a str, close enough for messages */
static void pyrepr(const char *s, long len, char *o, int cap)
{
    int q = (memchr(s, '\'', (size_t)len) && !memchr(s, '"', (size_t)len)) ? '"' : '\'';
    int k = 0;
    long i;
    o[k++] = (char)q;
    for (i = 0; i < len && k < cap - 8; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c == '\\' || c == (unsigned char)q) { o[k++] = '\\'; o[k++] = (char)c; }
        else if (c == '\n') { o[k++] = '\\'; o[k++] = 'n'; }
        else if (c == '\t') { o[k++] = '\\'; o[k++] = 't'; }
        else if (c == '\r') { o[k++] = '\\'; o[k++] = 'r'; }
        else if (c < 32 || c == 127) k += sprintf(o + k, "\\x%02x", c);
        else o[k++] = (char)c;
    }
    o[k++] = (char)q; o[k] = 0;
}

/* index, in code points, of the first character CTRL_RE refuses, or -1 */
static long ctrl_at(const char *s, long len)
{
    long i = 0, cpi = 0;
    while (i < len) {
        unsigned char c = (unsigned char)s[i];
        unsigned cp;
        int l;
        if (c < 0x80) { cp = c; l = 1; }
        else if ((c & 0xE0) == 0xC0) { cp = c & 31; l = 2; }
        else if ((c & 0xF0) == 0xE0) { cp = c & 15; l = 3; }
        else { cp = c & 7; l = 4; }
        { int k; for (k = 1; k < l && i + k < len; k++) cp = (cp << 6) | ((unsigned char)s[i + k] & 63); }
        if (cp <= 8 || (cp >= 0x0b && cp <= 0x1f) || (cp >= 0x7f && cp <= 0x9f) || cp == 0x2028 || cp == 0x2029 || cp == 0xFEFF) return cpi;
        i += l; cpi++;
    }
    return -1;
}

/* difflib.SequenceMatcher(None, a, b).ratio(): Ratcliff / Obershelp matching blocks */
static int sm_match(const char *a, int alo, int ahi, const char *b, int blo, int bhi)
{
    int bi = alo, bj = blo, bk = 0, i, j;
    for (i = alo; i < ahi; i++)
        for (j = blo; j < bhi; j++) {
            int k = 0;
            while (i + k < ahi && j + k < bhi && a[i + k] == b[j + k]) k++;
            if (k > bk) { bi = i; bj = j; bk = k; }
        }
    if (!bk) return 0;
    return bk + sm_match(a, alo, bi, b, blo, bj) + sm_match(a, bi + bk, ahi, b, bj + bk, bhi);
}

static double sm_ratio(const char *a, const char *b)
{
    int la = (int)strlen(a), lb = (int)strlen(b);
    return la + lb ? 2.0 * sm_match(a, 0, la, b, 0, lb) / (la + lb) : 1.0;
}

/* ======================= the parameter file checks ======================= */
enum { K_NUM, K_BOOL, K_TEXT, K_LIST, K_OBJ, K_ID };
static const char *KN[6] = { "number", "true/false", "text", "list", "object", "id" };
typedef struct { const char *k; int kind, req; } kspec;

static const kspec PTOP[] = { { "about", K_TEXT, 0 }, { "groups", K_LIST, 1 }, { "params", K_LIST, 1 }, { 0, 0, 0 } };
static const kspec PKEYS[] = { { "key", K_TEXT, 1 }, { "label", K_TEXT, 1 }, { "group", K_TEXT, 1 }, { "kind", K_TEXT, 1 },
    { "help", K_TEXT, 0 }, { "lo", K_NUM, 0 }, { "hi", K_NUM, 0 }, { "step", K_NUM, 0 }, { "si", K_BOOL, 0 },
    { "required", K_BOOL, 0 }, { "override", K_BOOL, 0 }, { "choices", K_LIST, 0 }, { "choices_from", K_TEXT, 0 },
    { 0, 0, 0 } };   /* "default" is checked apart, by kind */
static const char *CODE_K[] = { "f", "mod", "dev", "af", "occ", "eirp", "pout", "ant", "loss", "atten", "region",
    "access", "margin", "fs_dbm", "tail", "hop", "afa", "channels", "hop_dwell", "hop_seed", 0 };
static const char *CODE_T[] = { "number", "choice", "number", "number", "number", "number", "number", "number",
    "number", "number", "choice", "choice", "number", "number", "number", "flag", "flag", "text", "number", "number", 0 };
static const char *KINDS[] = { "number", "choice", "flag", "text", 0 };

/* Python's repr of a float: the shortest digits that read back, fixed between 1e-4 and 1e16, else d.ddde+XX */
static void pyfloat(double v, char *o)
{
    char t[40], dig[24], *e;
    int prec, ex, nd = 0, i, l = 0;
    if (!fin(v)) { strcpy(o, v != v ? "NaN" : v > 0 ? "Infinity" : "-Infinity"); return; }
    for (prec = 0; prec < 17; prec++) { sprintf(t, "%.*e", prec, v); if (strtod(t, 0) == v) break; }
    e = strchr(t, 'e'); ex = atoi(e + 1); *e = 0;
    for (i = 0; t[i]; i++) if (t[i] >= '0' && t[i] <= '9') dig[nd++] = t[i];
    while (nd > 1 && dig[nd - 1] == '0') nd--;
    dig[nd] = 0;
    if (v < 0) o[l++] = '-';
    if (ex >= -4 && ex < 16) {
        if (ex < 0) { l += sprintf(o + l, "0."); for (i = 1; i < -ex; i++) o[l++] = '0'; l += sprintf(o + l, "%s", dig); }
        else {
            for (i = 0; i <= ex; i++) o[l++] = i < nd ? dig[i] : '0';
            o[l++] = '.';
            if (nd > ex + 1) l += sprintf(o + l, "%s", dig + ex + 1); else o[l++] = '0';
        }
        o[l] = 0;
    } else {
        o[l++] = dig[0];
        if (nd > 1) l += sprintf(o + l, ".%s", dig + 1);
        sprintf(o + l, "e%c%02d", ex < 0 ? '-' : '+', ex < 0 ? -ex : ex);
    }
}

/* json.dumps of node x, stopping once cap - 1 characters are out */
static int jdump(const jp *p, int x, char *o, int cap)
{
    int l = 0, k;
    const jn *n = &p->nd[x];
#define PUT(s) do { const char *q_ = (s); while (*q_ && l < cap - 1) o[l++] = *q_++; o[l] = 0; } while (0)
    o[0] = 0;
    if (cap < 2) return 0;
    switch (n->t) {
    case 'T': PUT("true"); break;
    case 'F': PUT("false"); break;
    case 'z': PUT("null"); break;
    case 'n':
        if (n->isint) { char t[64]; long w = n->b - n->a; if (w > 63) w = 63; sprintf(t, "%.*s", (int)w, p->s + n->a); PUT(t); }
        else { char t[40]; pyfloat(n->num, t); PUT(t); }
        break;
    case 's': {
        const unsigned char *s = (const unsigned char *)jtxt(p, x);
        long i;
        PUT("\"");
        for (i = 0; i < n->len && l < cap - 1; i++) {
            char t[16];
            unsigned c = s[i];
            if (c == '"') PUT("\\\"");
            else if (c == '\\') PUT("\\\\");
            else if (c == '\n') PUT("\\n");
            else if (c == '\r') PUT("\\r");
            else if (c == '\t') PUT("\\t");
            else if (c == '\b') PUT("\\b");
            else if (c == '\f') PUT("\\f");
            else if (c < 0x20) { sprintf(t, "\\u%04x", c); PUT(t); }
            else if (c < 0x80) { t[0] = (char)c; t[1] = 0; PUT(t); }
            else {                               /* ensure_ascii: \uXXXX, a surrogate pair above the BMP */
                unsigned cp;
                int len = c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : 2, j;
                cp = c & (len == 4 ? 7 : len == 3 ? 15 : 31);
                for (j = 1; j < len && i + j < n->len; j++) cp = (cp << 6) | (s[i + j] & 63);
                i += len - 1;
                if (cp >= 0x10000) { cp -= 0x10000; sprintf(t, "\\u%04x\\u%04x", 0xD800 + (cp >> 10), 0xDC00 + (cp & 0x3FF)); }
                else sprintf(t, "\\u%04x", cp);
                PUT(t);
            }
        }
        PUT("\"");
        break;
    }
    default:
        PUT(n->t == 'o' ? "{" : "[");
        for (k = n->kid; k >= 0 && l < cap - 1; k = p->nd[k].next) {
            if (k != n->kid) PUT(", ");
            if (n->t == 'o') {
                PUT("\"");
                PUT(jkey(p, k));                 /* names here are plain keys; a fully escaped name is not needed */
                PUT("\": ");
            }
            l += jdump(p, k, o + l, cap - l);
        }
        PUT(n->t == 'o' ? "}" : "]");
    }
#undef PUT
    return l;
}

static int type_ok(const jp *p, int kind, int x)
{
    char t = p->nd[x].t;
    switch (kind) {
    case K_NUM: return t == 'n';
    case K_BOOL: return t == 'T' || t == 'F';
    case K_TEXT: return t == 's';
    case K_LIST: return t == 'a';
    case K_ID: return t == 's';
    default: return t == 'o';
    }
}

static const char *pytype(const jp *p, int x)
{
    switch (p->nd[x].t) {
    case 'o': return "dict";
    case 'a': return "list";
    case 's': return "a string";
    case 'n': return p->nd[x].isint ? "int" : "float";
    case 'T': case 'F': return "bool";
    default: return "NoneType";
    }
}

static int is_spec(const kspec *sp, const char *k)
{
    for (; sp->k; sp++) if (!strcmp(sp->k, k)) return 1;
    return 0;
}

static int cmp_str(const void *a, const void *b) { return strcmp(*(const char *const *)a, *(const char *const *)b); }
static int id_ok(const char *k);

/* type and presence check of one object, txrules_check._keys; 1 when it is an object at all */
static int chk_keys(const jp *p, const char *name, const char *where, int x, const kspec *sp, const char *skip, plist *pl)
{
    char m[600], r[200];
    int k;
    if (p->nd[x].t != 'o') {                     /* type(d).__name__ here, not the field wording */
        const char *tn = pytype(p, x);
        sprintf(m, "%s: must be an object, got %s", where, !strcmp(tn, "a string") ? "str" : tn); padd(pl, name, m); return 0;
    }
    for (k = p->nd[x].kid; k >= 0; k = p->nd[k].next) {
        const char *key = jkey(p, k), *best = 0;
        double bs = 0.0;
        char low[80];
        int i;
        const kspec *s;
        if ((skip && !strcmp(key, skip)) || is_spec(sp, key)) continue;
        for (i = 0; key[i] && i < 79; i++) low[i] = (char)(key[i] >= 'A' && key[i] <= 'Z' ? key[i] + 32 : key[i]);
        low[i] = 0;
        for (s = sp; s->k; s++) {
            double sc = sm_ratio(s->k, low);
            if (sc >= 0.75 && (sc > bs || (sc == bs && best && strcmp(s->k, best) > 0))) { bs = sc; best = s->k; }
        }
        pyrepr(key, p->nd[k].klen, r, 100);
        if (best) sprintf(m, "%s: unknown key %s, did you mean '%s'", where, r, best);
        else {
            const char *names[32];
            int n = 0, j, l;
            for (s = sp; s->k && n < 32; s++) names[n++] = s->k;
            qsort(names, (size_t)n, sizeof names[0], cmp_str);
            l = sprintf(m, "%s: unknown key %s; allowed: ", where, r);
            for (j = 0; j < n; j++) l += sprintf(m + l, "%s%s", j ? ", " : "", names[j]);
        }
        padd(pl, name, m);
    }
    for (; sp->k; sp++) {
        int v = jget(p, x, sp->k);
        if (v < 0) { if (sp->req) { sprintf(m, "%s: missing required key '%s'", where, sp->k); padd(pl, name, m); } continue; }
        if (!type_ok(p, sp->kind, v)) {
            char js[48];
            jdump(p, v, js, 41);
            sprintf(m, "%s.%s: must be %s, got %s %s", where, sp->k, KN[sp->kind], pytype(p, v), js);
            padd(pl, name, m);
        } else if (sp->kind == K_NUM && !fin(p->nd[v].num)) {
            sprintf(m, "%s.%s: must be finite", where, sp->k); padd(pl, name, m);
        } else if (sp->kind == K_ID && !id_ok(jtxt(p, v))) {
            pyrepr(jtxt(p, v), p->nd[v].len, r, 120);
            sprintf(m, "%s.%s: %s is not a valid id: lower-case a-z, 0-9, . _ -, up to 64", where, sp->k, r); padd(pl, name, m);
        } else if (sp->kind == K_TEXT && ctrl_at(jtxt(p, v), p->nd[v].len) >= 0) {
            sprintf(m, "%s.%s: holds a control character at %ld", where, sp->k, ctrl_at(jtxt(p, v), p->nd[v].len)); padd(pl, name, m);
        }
    }
    return 1;
}

static int pkey_ok(const char *k)            /* [a-z][a-z0-9_]{0,31} */
{
    int i;
    if (!(k[0] >= 'a' && k[0] <= 'z')) return 0;
    for (i = 1; k[i]; i++) if (i > 31 || !((k[i] >= 'a' && k[i] <= 'z') || (k[i] >= '0' && k[i] <= '9') || k[i] == '_')) return 0;
    return 1;
}

static int id_ok(const char *k)              /* [a-z0-9][a-z0-9._-]{0,63} */
{
    int i;
    for (i = 0; k[i]; i++) {
        char c = k[i];
        if (i > 63 || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || (i && (c == '.' || c == '_' || c == '-')))) return 0;
    }
    return i > 0;
}

static int num_of(const jp *p, int obj, const char *k, double *v)   /* txrules_check._num */
{
    int x = jget(p, obj, k);
    if (x < 0 || p->nd[x].t != 'n' || !fin(p->nd[x].num)) return 0;
    *v = p->nd[x].num;
    return 1;
}

static int in_list(const jp *p, int list, const char *s)
{
    int k;
    if (list < 0 || p->nd[list].t != 'a') return 0;
    for (k = p->nd[list].kid; k >= 0; k = p->nd[k].next) if (p->nd[k].t == 's' && !strcmp(jtxt(p, k), s)) return 1;
    return 0;
}

/* one parameter, txrules_check._check_param; its key node or -1 */
static int chk_param(const jp *p, const char *name, const char *where, int d, int groups, plist *pl)
{
    char m[400], r[120];
    int key, kind, label, group, x, i;
    double lo, hi, st;
    int has_lo, has_hi, has_def = d >= 0 && jget(p, d, "default") >= 0;
    const char *ks = 0, *kd;
    if (!chk_keys(p, name, where, d, PKEYS, "default", pl)) return -1;
    key = jget(p, d, "key"); kind = jget(p, d, "kind"); label = jget(p, d, "label"); group = jget(p, d, "group");
    if (key >= 0 && p->nd[key].t == 's') {
        pyrepr(jtxt(p, key), p->nd[key].len, r, 100);
        if (!pkey_ok(jtxt(p, key))) { sprintf(m, "%s.key: %s is not a valid key: a-z first, then a-z, 0-9, _, up to 32", where, r); padd(pl, name, m); }
        if (!strcmp(jtxt(p, key), RFP_DESCRIBE)) { sprintf(m, "%s.key: %s is reserved for the settings page itself", where, r); padd(pl, name, m); }
    }
    if (label >= 0 && p->nd[label].t == 's') {
        const char *s = jtxt(p, label);
        while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r') s++;
        if (!*s) { sprintf(m, "%s.label: empty", where); padd(pl, name, m); }
    }
    if (group >= 0 && p->nd[group].t == 's' && groups >= 0 && p->nd[groups].t == 'a' && !in_list(p, groups, jtxt(p, group))) {
        pyrepr(jtxt(p, group), p->nd[group].len, r, 100);
        sprintf(m, "%s.group: %s is not in groups", where, r); padd(pl, name, m);
    }
    if (kind >= 0 && p->nd[kind].t == 's') {
        ks = jtxt(p, kind);
        for (i = 0; KINDS[i] && strcmp(KINDS[i], ks); i++) {}
        if (!KINDS[i]) {
            pyrepr(ks, p->nd[kind].len, r, 100);
            sprintf(m, "%s.kind: %s, want one of number, choice, flag, text", where, r); padd(pl, name, m);
            return key;
        }
    }
    kd = ks ? ks : "";
    {
        static const char *NUMK[4] = { "lo", "hi", "step", "si" };
        int l = 0, any = 0;
        m[0] = 0;
        for (i = 0; i < 4; i++) if (jget(p, d, NUMK[i]) >= 0) { l += sprintf(m + l, "%s%s", any ? ", " : "", NUMK[i]); any = 1; }
        if (strcmp(kd, "number") && any) {
            char t[700];
            sprintf(t, "%s: %s only go with kind number", where, m); padd(pl, name, t);
        }
    }
    if (strcmp(kd, "choice") && (jget(p, d, "choices") >= 0 || jget(p, d, "choices_from") >= 0)) {
        sprintf(m, "%s: choices only go with kind choice", where); padd(pl, name, m);
    }
    if (!strcmp(kd, "choice")) {
        int ch = jget(p, d, "choices"), cf = jget(p, d, "choices_from");
        int n = (ch >= 0) + (cf >= 0);
        if (n != 1) { sprintf(m, "%s: a choice needs exactly one of 'choices' and 'choices_from', has %d", where, n); padd(pl, name, m); }
        if (ch >= 0 && p->nd[ch].t == 'a') {
            int dup = 0;
            if (!p->nd[ch].n) { sprintf(m, "%s.choices: empty", where); padd(pl, name, m); }
            for (i = 0, x = p->nd[ch].kid; x >= 0; x = p->nd[x].next, i++) {
                int y;
                if (p->nd[x].t != 's' || !id_ok(jtxt(p, x))) {
                    if (p->nd[x].t == 's') pyrepr(jtxt(p, x), p->nd[x].len, r, 100);
                    else jdump(p, x, r, 60);
                    sprintf(m, "%s.choices[%d]: %s is not a valid choice: lower-case a-z, 0-9, . _ -", where, i, r); padd(pl, name, m);
                }
                for (y = p->nd[ch].kid; y != x; y = p->nd[y].next)
                    if (p->nd[x].t == 's' && p->nd[y].t == 's' && !strcmp(jtxt(p, x), jtxt(p, y))) dup = 1;
            }
            if (dup) { sprintf(m, "%s.choices: a choice is listed twice", where); padd(pl, name, m); }
        }
        if (cf >= 0 && p->nd[cf].t == 's' && strcmp(jtxt(p, cf), "regions") && strcmp(jtxt(p, cf), "access_modes")) {
            pyrepr(jtxt(p, cf), p->nd[cf].len, r, 100);
            sprintf(m, "%s.choices_from: %s, want one of regions, access_modes", where, r); padd(pl, name, m);
        }
    }
    has_lo = num_of(p, d, "lo", &lo); has_hi = num_of(p, d, "hi", &hi);
    if (has_lo && has_hi && lo > hi) { sprintf(m, "%s: lo %g is above hi %g", where, lo, hi); padd(pl, name, m); }
    if (num_of(p, d, "step", &st) && st <= 0) { sprintf(m, "%s.step: must be above 0", where); padd(pl, name, m); }
    if (has_def) {
        int v = jget(p, d, "default");
        char t = p->nd[v].t;
        if (!strcmp(kd, "number")) {
            if (t != 'n' || !fin(p->nd[v].num)) { sprintf(m, "%s.default: must be a finite number", where); padd(pl, name, m); }
            else if ((has_lo && p->nd[v].num < lo) || (has_hi && p->nd[v].num > hi)) {
                sprintf(m, "%s.default: %g outside lo..hi", where, p->nd[v].num); padd(pl, name, m);
            }
        } else if (!strcmp(kd, "flag") && t != 'T' && t != 'F') { sprintf(m, "%s.default: must be true/false", where); padd(pl, name, m); }
        else if (!strcmp(kd, "text") && (t != 's' || ctrl_at(jtxt(p, v), p->nd[v].len) >= 0)) {
            sprintf(m, "%s.default: must be text with no control characters", where); padd(pl, name, m);
        } else if (!strcmp(kd, "choice")) {
            int ch = jget(p, d, "choices");
            if (t != 's' || (ch >= 0 && p->nd[ch].t == 'a' && !in_list(p, ch, jtxt(p, v)))) {
                sprintf(m, "%s.default: must be one of the choices", where); padd(pl, name, m);
            }
        }
    }
    return key;
}

/* every problem in a parsed parameter file, txrules_check.validate_params */
static void chk_params(const jp *p, const char *name, int root, plist *pl)
{
    char m[300], w[40], r[100];
    int groups, params, x, i, k;
    int seen[RFP_MAXP * 4];
    int nseen = 0;
    if (!chk_keys(p, name, "top", root, PTOP, 0, pl)) return;
    groups = jget(p, root, "groups");
    if (groups >= 0 && p->nd[groups].t == 'a') {
        int dup = 0;
        if (!p->nd[groups].n) padd(pl, name, "groups: empty");
        for (i = 0, x = p->nd[groups].kid; x >= 0; x = p->nd[x].next, i++) {
            int y, bad = p->nd[x].t != 's';
            if (!bad) {
                const char *s = jtxt(p, x);
                while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r') s++;
                bad = !*s || ctrl_at(jtxt(p, x), p->nd[x].len) >= 0;
            }
            if (bad) { sprintf(m, "groups[%d]: must be non-empty text", i); padd(pl, name, m); }
            for (y = p->nd[groups].kid; y != x; y = p->nd[y].next)
                if (p->nd[x].t == 's' && p->nd[y].t == 's' && !strcmp(jtxt(p, x), jtxt(p, y))) dup = 1;
        }
        if (dup) padd(pl, name, "groups: a group is listed twice");
    }
    params = jget(p, root, "params");
    if (params < 0 || p->nd[params].t != 'a') return;
    for (i = 0, x = p->nd[params].kid; x >= 0; x = p->nd[x].next, i++) {
        int key;
        sprintf(w, "params[%d]", i);
        key = chk_param(p, name, w, x, groups, pl);
        if (key >= 0 && p->nd[key].t == 's') {
            for (k = 0; k < nseen; k += 2)
                if (!strcmp(jtxt(p, seen[k]), jtxt(p, key))) {
                    pyrepr(jtxt(p, key), p->nd[key].len, r, 60);
                    sprintf(m, "%s.key: %s already defined at params[%d]", w, r, seen[k + 1]); padd(pl, name, m);
                    break;
                }
            if (k >= nseen && nseen + 2 <= (int)(sizeof seen / sizeof seen[0])) { seen[nseen] = key; seen[nseen + 1] = i; nseen += 2; }
        }
    }
    for (i = 0; CODE_K[i]; i++) {
        for (k = 0; k < nseen; k += 2) if (!strcmp(jtxt(p, seen[k]), CODE_K[i])) break;
        if (k >= nseen) { sprintf(m, "params: '%s' is missing; the transmitter description reads it, kind %s", CODE_K[i], CODE_T[i]); padd(pl, name, m); }
        else {
            int pi = seen[k + 1], pn, j, kn;
            for (j = 0, pn = p->nd[params].kid; j < pi; j++) pn = p->nd[pn].next;
            kn = jget(p, pn, "kind");
            if (p->nd[pn].t == 'o' && (kn < 0 || p->nd[kn].t != 's' || strcmp(jtxt(p, kn), CODE_T[i]))) {
                sprintf(m, "params[%d].kind: '%s' must be %s, the code reads it so", pi, CODE_K[i], CODE_T[i]); padd(pl, name, m);
            }
        }
    }
}

/* ======================= the rules file checks, txrules_check.validate ======================= */
#define LO_HZ_MIN 1e3
#define HI_HZ_MAX 1e11
#define EIRP_MIN -100.0
#define EIRP_MAX 60.0
static const kspec TOPK[] = { { "rulesets", K_OBJ, 1 }, { "about", K_TEXT, 0 }, { 0, 0, 0 } };
static const kspec SETK[] = { { "name", K_TEXT, 1 }, { "verify", K_BOOL, 1 }, { "sub_bands", K_LIST, 1 }, { 0, 0, 0 } };
static const kspec SUBK[] = { { "id", K_ID, 1 }, { "lo_hz", K_NUM, 1 }, { "hi_hz", K_NUM, 1 }, { "max_eirp_dbm", K_NUM, 1 },
    { "src", K_TEXT, 1 }, { "access", K_LIST, 0 }, { "min_bw_hz", K_NUM, 0 }, { "max_bw_hz", K_NUM, 0 },
    { "requires_hopping", K_BOOL, 0 }, { "hop", K_OBJ, 0 }, { 0, 0, 0 } };
static const kspec HOPK[] = { { "min_channels", K_NUM, 1 }, { "min_spacing_hz", K_NUM, 0 }, { "spacing_bw_frac", K_NUM, 0 },
    { 0, 0, 0 } };
static const kspec ACCK[] = { { "mode", K_ID, 1 }, { "max_eirp_dbm", K_NUM, 0 }, { "duty_max", K_NUM, 0 },
    { "duty_window_s", K_NUM, 0 }, { "mu_max", K_NUM, 0 }, { "max_burst_s", K_NUM, 0 }, { "on_max_s", K_NUM, 0 },
    { "on_window_s", K_NUM, 0 }, { "min_off_s", K_NUM, 0 }, { "min_off_frac", K_NUM, 0 }, { "lbt", K_OBJ, 0 },
    { "requires_afa", K_BOOL, 0 }, { "afa_min_channels", K_NUM, 0 }, { "per_channel", K_BOOL, 0 }, { "src", K_TEXT, 0 },
    { 0, 0, 0 } };
static const kspec LBTK[] = { { "listen_s", K_NUM, 1 }, { "listen_rand_s", K_NUM, 0 }, { "threshold_dbm", K_NUM, 0 },
    { "threshold_dbm_per_mhz", K_NUM, 0 }, { "power_ref_dbm", K_NUM, 0 }, { 0, 0, 0 } };

static void chk_range(const jp *p, const char *name, const char *where, int d, const char *k, double lo, double hi,
                      int lo_open, plist *pl)
{
    double v;
    char m[900], lt[60];
    if (!num_of(p, d, k, &v)) return;
    if ((lo_open ? v <= lo : v < lo) || v > hi) {
        if (lo_open) sprintf(lt, "above %g", lo); else sprintf(lt, "at least %g", lo);
        sprintf(m, "%s.%s: %g out of range, must be %s and at most %g", where, k, v, lt, hi);
        padd(pl, name, m);
    }
}

static int has(const jp *p, int d, const char *k) { return jget(p, d, k) >= 0; }
static int flag_of(const jp *p, int obj, const char *k);

static void chk_lbt(const jp *p, const char *name, const char *where, int d, plist *pl)
{
    char m[900];
    int n;
    if (!chk_keys(p, name, where, d, LBTK, 0, pl)) return;
    chk_range(p, name, where, d, "listen_s", 0.0, 60.0, 1, pl);
    chk_range(p, name, where, d, "listen_rand_s", 0.0, 60.0, 0, pl);
    chk_range(p, name, where, d, "threshold_dbm", -150.0, 0.0, 0, pl);
    chk_range(p, name, where, d, "threshold_dbm_per_mhz", -150.0, 0.0, 0, pl);
    chk_range(p, name, where, d, "power_ref_dbm", EIRP_MIN, EIRP_MAX, 0, pl);
    n = has(p, d, "threshold_dbm") + has(p, d, "threshold_dbm_per_mhz");
    if (n != 1) { sprintf(m, "%s: needs exactly one of 'threshold_dbm' and 'threshold_dbm_per_mhz', has %d", where, n); padd(pl, name, m); }
    if (has(p, d, "power_ref_dbm") && !has(p, d, "threshold_dbm_per_mhz")) {
        sprintf(m, "%s: 'power_ref_dbm' only goes with 'threshold_dbm_per_mhz'", where); padd(pl, name, m);
    }
}

static void chk_access(const jp *p, const char *name, const char *where, int d, plist *pl)
{
    static const char *TK[4] = { "duty_window_s", "on_window_s", "max_burst_s", "on_max_s" };
    char m[900], w[300];
    double on, win;
    int i;
    if (!chk_keys(p, name, where, d, ACCK, 0, pl)) return;
    chk_range(p, name, where, d, "max_eirp_dbm", EIRP_MIN, EIRP_MAX, 0, pl);
    chk_range(p, name, where, d, "duty_max", 0.0, 1.0, 1, pl);
    chk_range(p, name, where, d, "mu_max", 0.0, 1.0, 1, pl);
    for (i = 0; i < 4; i++) chk_range(p, name, where, d, TK[i], 0.0, 86400.0, 1, pl);
    chk_range(p, name, where, d, "min_off_s", 0.0, 86400.0, 0, pl);
    chk_range(p, name, where, d, "min_off_frac", 0.0, 1000.0, 0, pl);
    if (has(p, d, "on_max_s") != has(p, d, "on_window_s")) {
        int a = has(p, d, "on_max_s");
        sprintf(m, "%s: '%s' needs '%s'", where, a ? "on_max_s" : "on_window_s", a ? "on_window_s" : "on_max_s"); padd(pl, name, m);
    }
    if ((has(p, d, "duty_max") || has(p, d, "mu_max")) && !has(p, d, "duty_window_s")) {
        sprintf(m, "%s: 'duty_max' or 'mu_max' needs 'duty_window_s'", where); padd(pl, name, m);
    }
    if (has(p, d, "duty_window_s") && !has(p, d, "duty_max") && !has(p, d, "mu_max")) {
        sprintf(m, "%s: 'duty_window_s' needs 'duty_max' or 'mu_max'", where); padd(pl, name, m);
    }
    chk_range(p, name, where, d, "afa_min_channels", 1.0, 1000.0, 0, pl);
    if (has(p, d, "afa_min_channels") && !flag_of(p, d, "requires_afa")) {
        sprintf(m, "%s: 'afa_min_channels' only goes with 'requires_afa': true", where); padd(pl, name, m);
    }
    if (num_of(p, d, "on_max_s", &on) && num_of(p, d, "on_window_s", &win) && on > win) {
        sprintf(m, "%s: on_max_s %g is longer than on_window_s %g", where, on, win); padd(pl, name, m);
    }
    if (has(p, d, "lbt")) { sprintf(w, "%.280s.lbt", where); chk_lbt(p, name, w, jget(p, d, "lbt"), pl); }
}

static void chk_sub(const jp *p, const char *name, const char *where, int d, plist *pl)
{
    char m[900], aw[300], r[100];
    double lo, hi;
    int acc, i, x, y;
    if (!chk_keys(p, name, where, d, SUBK, 0, pl)) return;
    chk_range(p, name, where, d, "lo_hz", LO_HZ_MIN, HI_HZ_MAX, 0, pl);
    chk_range(p, name, where, d, "hi_hz", LO_HZ_MIN, HI_HZ_MAX, 0, pl);
    chk_range(p, name, where, d, "max_eirp_dbm", EIRP_MIN, EIRP_MAX, 0, pl);
    chk_range(p, name, where, d, "min_bw_hz", 0.0, HI_HZ_MAX, 0, pl);
    chk_range(p, name, where, d, "max_bw_hz", 0.0, HI_HZ_MAX, 1, pl);
    {
        double bmin, bmax;
        if (num_of(p, d, "min_bw_hz", &bmin) && num_of(p, d, "max_bw_hz", &bmax) && !(bmin < bmax)) {
            sprintf(m, "%s: min_bw_hz %g must be below max_bw_hz %g", where, bmin, bmax); padd(pl, name, m);
        }
    }
    if (has(p, d, "hop")) {
        int h = jget(p, d, "hop");
        sprintf(aw, "%.280s.hop", where);
        if (!flag_of(p, d, "requires_hopping")) { sprintf(m, "%s: 'hop' only goes with 'requires_hopping': true", where); padd(pl, name, m); }
        if (chk_keys(p, name, aw, h, HOPK, 0, pl)) {
            chk_range(p, name, aw, h, "min_channels", 1.0, 10000.0, 0, pl);
            chk_range(p, name, aw, h, "min_spacing_hz", 0.0, HI_HZ_MAX, 0, pl);
            chk_range(p, name, aw, h, "spacing_bw_frac", 0.0, 100.0, 0, pl);
        }
    }
    if (num_of(p, d, "lo_hz", &lo) && num_of(p, d, "hi_hz", &hi) && !(lo < hi)) {
        sprintf(m, "%s: lo_hz %g must be below hi_hz %g", where, lo, hi); padd(pl, name, m);
    }
    acc = jget(p, d, "access");
    if (acc < 0 || p->nd[acc].t != 'a') return;
    if (!p->nd[acc].n) { sprintf(m, "%s.access: empty; leave the key out for unrestricted access", where); padd(pl, name, m); }
    for (i = 0, x = p->nd[acc].kid; x >= 0; x = p->nd[x].next, i++) {
        int mo, dup = 0;
        sprintf(aw, "%.280s.access[%d]", where, i);
        chk_access(p, name, aw, x, pl);
        mo = p->nd[x].t == 'o' ? jget(p, x, "mode") : -1;
        if (mo < 0 || p->nd[mo].t != 's') continue;
        for (y = p->nd[acc].kid; y != x; y = p->nd[y].next) {
            int m2 = p->nd[y].t == 'o' ? jget(p, y, "mode") : -1;
            if (m2 >= 0 && p->nd[m2].t == 's' && !strcmp(jtxt(p, m2), jtxt(p, mo))) dup = 1;
        }
        if (dup) { pyrepr(jtxt(p, mo), p->nd[mo].len, r, 90); sprintf(m, "%s.mode: %s used twice in this sub-band", aw, r); padd(pl, name, m); }
    }
}

static void chk_rules(const jp *p, const char *name, int root, plist *pl)
{
    char m[900], w[200], sw[260], r[120];
    int sets, x, subs, i, y, z;
    if (!chk_keys(p, name, "top", root, TOPK, 0, pl)) return;
    sets = jget(p, root, "rulesets");
    if (sets < 0 || p->nd[sets].t != 'o') return;
    if (!p->nd[sets].n) padd(pl, name, "rulesets: empty, the file must define at least one region");
    for (x = p->nd[sets].kid; x >= 0; x = p->nd[x].next) {
        pyrepr(jkey(p, x), p->nd[x].klen, r, 100);
        sprintf(w, "rulesets[%s]", r);
        if (!id_ok(jkey(p, x))) { sprintf(m, "%s: region id is not valid: lower-case a-z, 0-9, . _ -, up to 64", w); padd(pl, name, m); }
        if (!chk_keys(p, name, w, x, SETK, 0, pl)) continue;
        subs = jget(p, x, "sub_bands");
        if (subs < 0 || p->nd[subs].t != 'a') continue;
        for (i = 0, y = p->nd[subs].kid; y >= 0; y = p->nd[y].next, i++) {
            int id, dup = 0;
            sprintf(sw, "%s.sub_bands[%d]", w, i);
            chk_sub(p, name, sw, y, pl);
            id = p->nd[y].t == 'o' ? jget(p, y, "id") : -1;
            if (id < 0 || p->nd[id].t != 's') continue;
            for (z = p->nd[subs].kid; z != y; z = p->nd[z].next) {
                int i2 = p->nd[z].t == 'o' ? jget(p, z, "id") : -1;
                if (i2 >= 0 && p->nd[i2].t == 's' && !strcmp(jtxt(p, i2), jtxt(p, id))) dup = 1;
            }
            if (dup) { pyrepr(jtxt(p, id), p->nd[id].len, r, 100); sprintf(m, "%s.id: %s used twice in this ruleset", sw, r); padd(pl, name, m); }
        }
    }
}

static int parse_checked(jp *p, const char *name, const char *data, long len, plist *pl)
{
    long bad;
    int root;
    char m[900];
    memset(p, 0, sizeof *p);
    if (len > MAX_BYTES) { sprintf(m, "%ld bytes, over the %ld byte limit", len, MAX_BYTES); padd(pl, name, m); return -1; }
    if ((bad = utf8_bad((const unsigned char *)data, len)) >= 0) { sprintf(m, "not UTF-8 at byte %ld", bad); padd(pl, name, m); return -1; }
    if ((root = jparse(p, data, len)) < 0) { padd(pl, name, p->err); return -1; }
    return root;
}

/* the check_bytes dispatch: a parameter file when the top level has params and no rulesets */
static int is_params(const jp *p, int root)
{
    return p->nd[root].t == 'o' && jget(p, root, "params") >= 0 && jget(p, root, "rulesets") < 0;
}

int rfp_check_text(const char *name, const char *data, long len, char *out, int cap, int *count, int *is_rules)
{
    jp p;
    plist pl;
    int root;
    if (count) *count = 0;
    if (is_rules) *is_rules = 0;
    pl.out = out; pl.cap = cap; pl.n = 0; pl.used = 0;
    if (out && cap) out[0] = 0;
    root = parse_checked(&p, name, data, len, &pl);
    if (root >= 0) {
        int x = is_params(&p, root) ? jget(&p, root, "params") : jget(&p, root, "rulesets");
        if (is_params(&p, root)) chk_params(&p, name, root, &pl);
        else { chk_rules(&p, name, root, &pl); if (is_rules) *is_rules = 1; }
        if (count && x >= 0) *count = p.nd[x].n;
    }
    jfree(&p);
    return pl.n;
}

/* ======================= finding and loading ======================= */
static char *slurp(const char *path, long *len, char *e)
{
    FILE *f = fopen(path, "rb");
    long n;
    char *b;
    if (!f) { sprintf(e, "%.500s: %s", path, strerror(errno)); return 0; }
    fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
    if (n < 0) { fclose(f); sprintf(e, "%.500s: cannot read", path); return 0; }
    if (n > MAX_BYTES) { fclose(f); sprintf(e, "%.500s: %ld bytes, over the %ld byte limit", path, n, MAX_BYTES); return 0; }
    b = (char *)malloc((size_t)n + 1);
    if (!b) { fclose(f); strcpy(e, "out of memory"); return 0; }
    if ((long)fread(b, 1, (size_t)n, f) != n) { fclose(f); free(b); sprintf(e, "%.500s: read failed", path); return 0; }
    fclose(f);
    b[n] = 0; *len = n;
    return b;
}

static int is_file(const char *p) { struct stat st; return stat(p, &st) == 0 && S_ISREG(st.st_mode); }

/* the env var, beside the executable, the bundle's Resources, the source tree; 0 with the tried list in tried */
static int find_file(const char *env, const char *base, char *out, char *tried)
{
    const char *e = getenv(env);
    char c[3][1100];
    int n = 0, k, l = 0;
    if (e && *e) { sprintf(out, "%.1000s", e); return 1; }
    if (exe_dir[0]) { sprintf(c[n++], "%s/%s", exe_dir, base); sprintf(c[n++], "%s/../Resources/%s", exe_dir, base); }
    if (RFP_SRC_DIR[0]) sprintf(c[n++], "%.1000s/%s", RFP_SRC_DIR, base);
    for (k = 0; k < n; k++) if (is_file(c[k])) { sprintf(out, "%.1000s", c[k]); return 1; }
    tried[0] = 0;
    for (k = 0; k < n && l < 700; k++) l += sprintf(tried + l, "%s%.300s", k ? ", " : "", c[k]);
    return 0;
}

static int stamp(const char *path, long *mt, long *sz)
{
    struct stat st;
    if (stat(path, &st) != 0) return -1;
    *mt = (long)st.st_mtime; *sz = (long)st.st_size;
    return 0;
}

static void copy_txt(const jp *p, int obj, const char *k, char *out, int cap)
{
    int x = jget(p, obj, k);
    out[0] = 0;
    if (x >= 0 && p->nd[x].t == 's') sprintf(out, "%.*s", cap - 1, jtxt(p, x));
}

static int flag_of(const jp *p, int obj, const char *k) { int x = jget(p, obj, k); return x >= 0 && p->nd[x].t == 'T'; }

/* "<head>: p1; p2; ... and N more", the first 8 problems, as rfhint.param_file and txrules.rulesets join them */
static void join8(char *dst, int cap, const char *head, const char *list, int n)
{
    int k = 0, l;
    const char *s = list;
    l = sprintf(dst, "%.*s", cap / 2, head);
    while (s && *s && k < 8) {
        const char *nl = strchr(s, '\n');
        int sl = nl ? (int)(nl - s) : (int)strlen(s);
        if (l + sl + 4 >= cap - 40) break;
        l += sprintf(dst + l, "%s%.*s", k ? "; " : "", sl, s);
        k++; s = nl ? nl + 1 : 0;
    }
    if (n > 8) sprintf(dst + l, " and %d more", n - 8);
}

void rfr_free(rfr_table *t)
{
    free(t->set); free(t->sub); free(t->acc);
    t->set = 0; t->sub = 0; t->acc = 0; t->nset = t->nsub = t->nacc = 0; t->ok = 0;
}

static double numv(const jp *p, int obj, const char *k, int *have)
{
    double v = 0.0;
    int h = num_of(p, obj, k, &v);
    if (have) *have = h;
    return h ? v : 0.0;
}

int rfr_load(rfr_table *t)
{
    char tried[800], e[RFP_ERR], *b;
    long len;
    jp p;
    plist pl;
    int root, sets, x, y, z, ns = 0, nb = 0, na = 0;
    rfr_free(t);
    t->err[0] = 0;
    if (!find_file(RFP_RULES_ENV, "ism_rules.json", t->path, tried)) {
        sprintf(t->err, "no TX rules file: tried %.700s; set %s", tried, RFP_RULES_ENV);
        t->path[0] = 0; return 0;
    }
    if (!(b = slurp(t->path, &len, e))) { sprintf(t->err, "%.1100s", e); return 0; }
    pl.out = e; pl.cap = sizeof e - 100; pl.n = 0; pl.used = 0; e[0] = 0;
    root = parse_checked(&p, t->path, b, len, &pl);
    free(b);
    if (root >= 0) {
        if (is_params(&p, root)) chk_params(&p, t->path, root, &pl);
        else chk_rules(&p, t->path, root, &pl);
    }
    if (!pl.n && root >= 0 && jget(&p, root, "rulesets") < 0) padd(&pl, t->path, "has no rulesets");
    if (pl.n) {
        char head[1100];
        sprintf(head, "TX rules file %.1000s refused: ", t->path);
        join8(t->err, RFP_ERR, head, e, pl.n);
        jfree(&p);
        return 0;
    }
    sets = jget(&p, root, "rulesets");
    for (x = p.nd[sets].kid; x >= 0; x = p.nd[x].next) {
        int sb = jget(&p, x, "sub_bands");
        ns++;
        for (y = p.nd[sb].kid; y >= 0; y = p.nd[y].next) {
            int ac = jget(&p, y, "access");
            nb++;
            na += ac >= 0 ? p.nd[ac].n : 1;
        }
    }
    t->set = (rfr_set *)calloc((size_t)ns + 1, sizeof *t->set);
    t->sub = (rfr_sub *)calloc((size_t)nb + 1, sizeof *t->sub);
    t->acc = (rfr_access *)calloc((size_t)na + 1, sizeof *t->acc);
    if (!t->set || !t->sub || !t->acc) { strcpy(t->err, "out of memory for the TX rules"); rfr_free(t); jfree(&p); return 0; }
    for (x = p.nd[sets].kid; x >= 0; x = p.nd[x].next) {
        rfr_set *rs = &t->set[t->nset++];
        int sb = jget(&p, x, "sub_bands"), v;
        sprintf(rs->id, "%.64s", jkey(&p, x));
        copy_txt(&p, x, "name", rs->name, sizeof rs->name);
        v = jget(&p, x, "verify");
        rs->verify = p.nd[v].t == 'T';
        rs->sub0 = t->nsub;
        for (y = p.nd[sb].kid; y >= 0; y = p.nd[y].next) {
            rfr_sub *s = &t->sub[t->nsub++];
            int ac = jget(&p, y, "access");
            rs->nsub++;
            copy_txt(&p, y, "id", s->id, sizeof s->id);
            s->lo = numv(&p, y, "lo_hz", 0); s->hi = numv(&p, y, "hi_hz", 0);
            s->max_eirp = numv(&p, y, "max_eirp_dbm", 0); s->min_bw = numv(&p, y, "min_bw_hz", 0);
            s->req_hop = flag_of(&p, y, "requires_hopping");
            s->max_bw = numv(&p, y, "max_bw_hz", &s->has_max_bw);
            {
                int h = jget(&p, y, "hop");
                s->has_hop = h >= 0;
                s->hop_min = h >= 0 ? (int)numv(&p, h, "min_channels", 0) : 1;
                s->hop_sp = h >= 0 ? numv(&p, h, "min_spacing_hz", 0) : 0.0;
                s->hop_frac = h >= 0 ? numv(&p, h, "spacing_bw_frac", 0) : 0.0;
            }
            s->acc0 = t->nacc;
            if (ac < 0) { strcpy(t->acc[t->nacc++].mode, "free"); s->nacc = 1; continue; }
            for (z = p.nd[ac].kid; z >= 0; z = p.nd[z].next) {
                rfr_access *a = &t->acc[t->nacc++];
                int lb = jget(&p, z, "lbt");
                s->nacc++;
                copy_txt(&p, z, "mode", a->mode, sizeof a->mode);
                a->max_eirp = numv(&p, z, "max_eirp_dbm", &a->has_max_eirp);
                a->duty = numv(&p, z, "duty_max", &a->has_duty);
                a->win = numv(&p, z, "duty_window_s", &a->has_win);
                a->mu = numv(&p, z, "mu_max", &a->has_mu);
                a->burst = numv(&p, z, "max_burst_s", &a->has_burst);
                a->on = numv(&p, z, "on_max_s", &a->has_on);
                a->onwin = numv(&p, z, "on_window_s", &a->has_onwin);
                a->min_off = numv(&p, z, "min_off_s", 0);
                a->min_off_frac = numv(&p, z, "min_off_frac", 0);
                a->requires_afa = flag_of(&p, z, "requires_afa");
                { int hv; double v = numv(&p, z, "afa_min_channels", &hv); a->afa_min = hv ? (int)v : 2; }
                a->per_ch = flag_of(&p, z, "per_channel");
                if (lb >= 0 && p.nd[lb].n) {      /* an empty lbt object is no LBT, as Python's "if lbt" */
                    a->has_lbt = 1;
                    a->lbt.listen_s = numv(&p, lb, "listen_s", 0);
                    a->lbt.listen_rand_s = numv(&p, lb, "listen_rand_s", 0);
                    a->lbt.thr = numv(&p, lb, "threshold_dbm", &a->lbt.has_thr);
                    a->lbt.thr_mhz = numv(&p, lb, "threshold_dbm_per_mhz", &a->lbt.has_thr_mhz);
                    a->lbt.ref = numv(&p, lb, "power_ref_dbm", &a->lbt.has_ref);
                }
            }
        }
    }
    jfree(&p);
    t->ok = 1;
    return 1;
}

const rfr_set *rfr_find(const rfr_table *t, const char *id)
{
    int i;
    for (i = 0; i < t->nset; i++) if (!strcmp(t->set[i].id, id)) return &t->set[i];
    return 0;
}

/* the region and access choices of the page, from the rules file as last read */
static void load_rules(rfp_file *f)
{
    static rfr_table t;
    char tried[800];
    long mt = 0, sz = 0;
    char path[1024];
    int x, w;
    if (!find_file(RFP_RULES_ENV, "ism_rules.json", path, tried)) {
        sprintf(f->rules_err, "no TX rules file: tried %.400s; set %s", tried, RFP_RULES_ENV);
        f->rules_path[0] = 0; return;
    }
    if (stamp(path, &mt, &sz)) { sprintf(f->rules_err, "TX rules file %.400s: %s", path, strerror(errno)); f->rules_path[0] = 0; return; }
    if (!strcmp(path, f->rules_path) && mt == f->rules_mtime && sz == f->rules_size) return;
    strcpy(f->rules_path, path); f->rules_mtime = mt; f->rules_size = sz; f->rules_err[0] = 0;
    for (x = 0; x < f->n; x++) if (f->p[x].from) f->p[x].nch = 0;
    if (!rfr_load(&t)) { sprintf(f->rules_err, "%.590s", t.err); return; }
    for (w = 0; w < f->n; w++) {
        rfp_param *d = &f->p[w];
        if (d->from == 1)
            for (x = 0; x < t.nset && d->nch < RFP_MAXCH; x++) sprintf(d->ch[d->nch++], "%.64s", t.set[x].id);
        else if (d->from == 2)
            for (x = 0; x < t.nacc; x++) {
                const char *mo = t.acc[x].mode;
                int k, at;
                if (d->nch >= RFP_MAXCH) break;
                for (k = 0; k < d->nch && strcmp(d->ch[k], mo); k++) {}
                if (k < d->nch) continue;
                for (at = 0; at < d->nch && strcmp(d->ch[at], mo) < 0; at++) {}   /* sorted, as Qt */
                memmove(d->ch[at + 1], d->ch[at], sizeof d->ch[0] * (size_t)(d->nch - at));
                sprintf(d->ch[at], "%.64s", mo); d->nch++;
            }
    }
}

int rfp_load(rfp_file *f)
{
    char tried[800], e[RFP_ERR], path[1024];
    long mt = 0, sz = 0, len;
    char *b;
    jp p;
    plist pl;
    int root, x, i;
    if (!find_file(RFP_PARAMS_ENV, "rf_params.json", path, tried)) {
        sprintf(f->err, "no RF parameter file: tried %.700s; set %s", tried, RFP_PARAMS_ENV);
        f->ok = 0; f->path[0] = 0; f->n = 0; return 0;
    }
    if (stamp(path, &mt, &sz)) {
        sprintf(f->err, "RF parameter file %.700s: %s", path, strerror(errno));
        f->ok = 0; f->path[0] = 0; f->n = 0; return 0;
    }
    if (strcmp(path, f->path) || mt != f->mtime || sz != f->size) {
        strcpy(f->path, path); f->mtime = mt; f->size = sz;
        f->ok = 0; f->n = 0; f->ngroups = 0; f->err[0] = 0;
        f->rules_path[0] = 0;                     /* the choices are filled again for the new parameter list */
        if (!(b = slurp(path, &len, e))) { sprintf(f->err, "RF parameter file %.1100s", e); return 0; }
        pl.out = e; pl.cap = sizeof e - 100; pl.n = 0; pl.used = 0; e[0] = 0;
        root = parse_checked(&p, path, b, len, &pl);
        free(b);
        if (root >= 0) {
            if (!is_params(&p, root)) chk_rules(&p, path, root, &pl);       /* check_bytes: then it is read as a rules file */
            if (!pl.n && (p.nd[root].t != 'o' || jget(&p, root, "params") < 0)) {
                sprintf(f->err, "RF parameter file %.700s has no params list", path); jfree(&p); return 0;
            }
            if (!pl.n) chk_params(&p, path, root, &pl);
            if (!pl.n && (p.nd[jget(&p, root, "params")].n > RFP_MAXP || p.nd[jget(&p, root, "groups")].n > RFP_MAXG)) {
                char m[200];
                sprintf(m, "this build takes up to %d parameters and %d groups", RFP_MAXP, RFP_MAXG);
                padd(&pl, path, m);
            }
        }
        if (pl.n) {
            /* the first 8 problems, "; " between them, as rfhint.param_file */
            int k = 0, l;
            char *s = e;
            l = sprintf(f->err, "RF parameter file %.400s refused: ", path);
            while (s && *s && k < 8) {
                char *nl = strchr(s, '\n');
                int sl = nl ? (int)(nl - s) : (int)strlen(s);
                if (l + sl + 4 >= RFP_ERR - 40) break;
                l += sprintf(f->err + l, "%s%.*s", k ? "; " : "", sl, s);
                k++; s = nl ? nl + 1 : 0;
            }
            if (pl.n > 8) sprintf(f->err + l, " and %d more", pl.n - 8);
            jfree(&p);
            return 0;
        }
        x = jget(&p, root, "groups");
        for (i = p.nd[x].kid; i >= 0; i = p.nd[i].next) sprintf(f->groups[f->ngroups++], "%.63s", jtxt(&p, i));
        x = jget(&p, root, "params");
        for (i = p.nd[x].kid; i >= 0; i = p.nd[i].next) {
            rfp_param *d = &f->p[f->n++];
            char kind[16];
            int ch, df;
            memset(d, 0, sizeof *d);
            copy_txt(&p, i, "key", d->key, sizeof d->key);
            copy_txt(&p, i, "label", d->label, sizeof d->label);
            copy_txt(&p, i, "group", d->group, sizeof d->group);
            copy_txt(&p, i, "help", d->help, sizeof d->help);
            copy_txt(&p, i, "kind", kind, sizeof kind);
            d->kind = kind[0] == 'n' ? 'n' : kind[0] == 'c' ? 'c' : kind[0] == 'f' ? 'f' : 't';
            d->has_lo = num_of(&p, i, "lo", &d->lo);
            d->has_hi = num_of(&p, i, "hi", &d->hi);
            d->has_step = num_of(&p, i, "step", &d->step);
            d->si = flag_of(&p, i, "si"); d->required = flag_of(&p, i, "required"); d->override = flag_of(&p, i, "override");
            if ((df = jget(&p, i, "default")) >= 0) {
                d->has_def = 1;
                if (p.nd[df].t == 'n') { d->def_num = p.nd[df].num; sprintf(d->def_text, "%.12g", d->def_num); }
                else if (p.nd[df].t == 's') sprintf(d->def_text, "%.*s", RFP_VLEN - 1, jtxt(&p, df));
                else { d->def_flag = p.nd[df].t == 'T'; strcpy(d->def_text, d->def_flag ? "1" : "0"); }
            }
            ch = jget(&p, i, "choices");
            if (ch >= 0) { int c; for (c = p.nd[ch].kid; c >= 0 && d->nch < RFP_MAXCH; c = p.nd[c].next) sprintf(d->ch[d->nch++], "%.64s", jtxt(&p, c)); }
            ch = jget(&p, i, "choices_from");
            if (ch >= 0) d->from = !strcmp(jtxt(&p, ch), "regions") ? 1 : 2;
        }
        jfree(&p);
        f->ok = 1;
    }
    if (f->ok) load_rules(f);
    return f->ok;
}

const rfp_param *rfp_find(const rfp_file *f, const char *key)
{
    int i;
    if (!f->ok) return 0;
    for (i = 0; i < f->n; i++) if (!strcmp(f->p[i].key, key)) return &f->p[i];
    return 0;
}

int rfp_choices(const rfp_file *f, const rfp_param *d, const char **out, int cap)
{
    int i, n = 0;
    (void)f;
    for (i = 0; i < d->nch && n < cap; i++) out[n++] = d->ch[i];
    return n;
}

/* ======================= values ======================= */
const char *rfp_get(const rfp_vals *v, const char *key)
{
    int i;
    for (i = 0; i < v->n; i++) if (!strcmp(v->k[i], key)) return v->v[i];
    return "";
}

int rfp_put(rfp_vals *v, const char *key, const char *val)
{
    int i;
    const char *a = val;
    long l;
    while (*a == ' ' || *a == '\t') a++;
    l = (long)strlen(a);
    while (l > 0 && (a[l - 1] == ' ' || a[l - 1] == '\t')) l--;
    if (l > RFP_VLEN - 1) l = RFP_VLEN - 1;
    for (i = 0; i < v->n && strcmp(v->k[i], key); i++) {}
    if (i == v->n) {
        if (v->n == RFP_MAXV) return -1;
        sprintf(v->k[v->n++], "%.32s", key);
    }
    memmove(v->v[i], a, (size_t)l); v->v[i][l] = 0;
    return 0;
}

char *rfp_slot(rfp_vals *v, const char *key)
{
    int i;
    for (i = 0; i < v->n; i++) if (!strcmp(v->k[i], key)) return v->v[i];
    if (v->n == RFP_MAXV) return 0;
    sprintf(v->k[v->n], "%.32s", key); v->v[v->n][0] = 0;
    return v->v[v->n++];
}

int rfp_flag_on(const char *s)
{
    char t[8];
    int i;
    for (i = 0; s[i] && i < 7; i++) t[i] = (char)(s[i] >= 'A' && s[i] <= 'Z' ? s[i] + 32 : s[i]);
    t[i] = 0;
    return !strcmp(t, "1") || !strcmp(t, "true") || !strcmp(t, "yes");
}

/* rfhint.parse_num: an optional k, M or G suffix when si; K, m and g too */
static int parse_num(const char *text, const char *what, const char *where, int si, char *err, double *out)
{
    char t[RFP_VLEN + 4], *end, r[RFP_VLEN + 8];
    double mult = 1.0, v;
    int l;
    const char *a = text;
    while (*a == ' ' || *a == '\t') a++;
    sprintf(t, "%.*s", RFP_VLEN, a);
    l = (int)strlen(t);
    while (l > 0 && (t[l - 1] == ' ' || t[l - 1] == '\t')) t[--l] = 0;
    if (si && l) {
        char c = t[l - 1];
        mult = (c == 'k' || c == 'K') ? 1e3 : (c == 'm' || c == 'M') ? 1e6 : (c == 'g' || c == 'G') ? 1e9 : 1.0;
        if (mult != 1.0) t[--l] = 0;
    }
    errno = 0;
    v = strtod(t, &end);
    if (!l || *end || strchr(t, 'x') || strchr(t, 'X') || t[0] == ' ' || t[l - 1] == ' ') {
        pyrepr(text, (long)strlen(text), r, sizeof r);
        sprintf(err, "%.100s: bad %.40s %.200s, want %s", where, what, r, si ? "a number with an optional k, M or G" : "a plain number");
        return -1;
    }
    v *= mult;
    if (!fin(v)) { sprintf(err, "%.100s: %.40s must be finite", where, what); return -1; }
    *out = v;
    return 0;
}

static int value_x(const rfp_param *d, const char *text, const char *where, char *err, double *num, int si)
{
    char r[RFP_VLEN + 8];
    const char *s;
    if (d->kind == 'n') {
        double x;
        if (parse_num(text, d->key, where, si, err, &x)) return -1;
        if ((d->has_lo && x < d->lo) || (d->has_hi && x > d->hi)) {
            char rng[80];
            if (d->has_lo && d->has_hi) sprintf(rng, "%g .. %g", d->lo, d->hi);
            else if (d->has_lo) sprintf(rng, "at least %g", d->lo);
            else sprintf(rng, "at most %g", d->hi);
            sprintf(err, "%.100s: %s=%g out of range, want %s", where, d->key, x, rng);
            return -1;
        }
        if (num) *num = x;
        return 0;
    }
    pyrepr(text, (long)strlen(text), r, sizeof r);
    if (d->kind == 'f') {
        if (strcmp(text, "0") && strcmp(text, "1")) { sprintf(err, "%.100s: %s=%.200s, want 0 or 1", where, d->key, r); return -1; }
        return 0;
    }
    if (d->kind == 'c' && !d->from && d->nch) {
        int i, l;
        for (i = 0; i < d->nch && strcmp(d->ch[i], text); i++) {}
        if (i == d->nch) {
            l = sprintf(err, "%.100s: %s=%.200s, want one of ", where, d->key, r);
            for (i = 0; i < d->nch && l < 900; i++) l += sprintf(err + l, "%s%s", i ? ", " : "", d->ch[i]);
            return -1;
        }
    }
    for (s = text; *s; s++)
        if (*s == ',' || *s == ';' || *s == '=' || (unsigned char)*s < 32) {
            sprintf(err, "%.100s: %s=%.200s holds , ; = or a control character", where, d->key, r);
            return -1;
        }
    return 0;
}

int rfp_value(const rfp_param *d, const char *text, const char *where, char *err, double *num)
{
    return value_x(d, text, where, err, num, d->si);
}

/* one stored value as text the parser reads: numbers as %.12g of the k / M / G value, flags as 1; "" when left out */
static void norm_text(const rfp_param *d, const char *v, char *out)
{
    double x;
    char e[400];
    out[0] = 0;
    if (!v[0]) return;
    if (d->kind == 'f') { if (rfp_flag_on(v)) strcpy(out, "1"); return; }
    if (d->kind == 'n' && !parse_num(v, d->key, "rf", 1, e, &x)) { sprintf(out, "%.12g", x); return; }
    sprintf(out, "%.*s", RFP_VLEN - 1, v);
}

void rfp_text(const rfp_file *f, const rfp_vals *v, char *out, int cap)
{
    int i, l = 0;
    char t[RFP_VLEN];
    out[0] = 0;
    if (!f->ok) return;
    for (i = 0; i < f->n; i++) {
        norm_text(&f->p[i], rfp_get(v, f->p[i].key), t);
        if (!t[0]) continue;
        if (l + (int)strlen(f->p[i].key) + (int)strlen(t) + 3 >= cap) break;
        l += sprintf(out + l, "%s%s=%s", l ? "," : "", f->p[i].key, t);
    }
}

int rfp_parse(const rfp_file *f, const char *text, const char *where, char *err)
{
    return rfp_parse_vals(f, text, where, err, 0);
}

int rfp_parse_vals(const rfp_file *f, const char *text, const char *where, char *err, rfp_vals *out)
{
    char buf[2048], seen[RFP_MAXP][33], r[300];
    int nseen = 0, has_eirp = 0, has_pw = 0;
    char *p, *next;
    if (out) out->n = 0;
    if (!f->ok) { sprintf(err, "%.100s: %.900s", where, f->err); return -1; }
    sprintf(buf, "%.2040s", text);
    for (p = buf; p; p = next) {
        char *eq, *k, *v;
        const rfp_param *d;
        int i, l;
        next = strchr(p, ',');
        if (next) *next++ = 0;
        while (*p == ' ' || *p == '\t') p++;
        l = (int)strlen(p);
        while (l > 0 && (p[l - 1] == ' ' || p[l - 1] == '\t')) p[--l] = 0;
        if (!*p) continue;
        eq = strchr(p, '=');
        k = p; v = eq ? eq + 1 : (char *)"";
        if (eq) {
            char *ke = eq;
            while (ke > k && (ke[-1] == ' ' || ke[-1] == '\t')) ke--;
            while (*v == ' ' || *v == '\t') v++;
            if (!*v) eq = 0;
            else { pyrepr(p, (long)strlen(p), r, sizeof r); *ke = 0; }
        }
        if (!eq) { pyrepr(p, (long)strlen(p), r, sizeof r); sprintf(err, "%.100s: option %.260s, want key=value", where, r); return -1; }
        for (i = 0; i < nseen; i++) if (!strcmp(seen[i], k)) { sprintf(err, "%.100s: %.32s given twice", where, k); return -1; }
        if (!(d = rfp_find(f, k))) {
            int j, m;
            pyrepr(k, (long)strlen(k), r, 80);
            m = sprintf(err, "%.100s: unknown option %s; have ", where, r);
            for (j = 0; j < f->n && m < 900; j++) m += sprintf(err + m, "%s%s", j ? ", " : "", f->p[j].key);
            return -1;
        }
        if (nseen < RFP_MAXP) sprintf(seen[nseen++], "%.32s", k);
        {
            double num = 0.0;
            if (rfp_value(d, v, where, err, &num)) return -1;
            if (out) {
                char t[40];
                if (d->kind == 'n') { sprintf(t, "%.17g", num); rfp_put(out, k, t); }
                else rfp_put(out, k, v);
            }
        }
        if (!strcmp(k, "eirp")) has_eirp = 1;
        if (!strcmp(k, "pout") || !strcmp(k, "ant") || !strcmp(k, "loss") || !strcmp(k, "atten")) has_pw = 1;
    }
    if (has_eirp && has_pw) { sprintf(err, "%.100s: give eirp, or pout with ant / loss / atten, not both", where); return -1; }
    return 0;
}

int rfp_check(const rfp_file *f, const rfp_vals *v, char out[][300], int max)
{
    int i, n = 0;
    char e[1000], text[2048];
    if (!f->ok) { if (max) sprintf(out[n++], "%.298s", f->err); return n; }
    for (i = 0; i < f->n && n < max; i++) {
        const rfp_param *d = &f->p[i];
        const char *x = rfp_get(v, d->key);
        if (!x[0] || d->kind == 'f') continue;          /* a flag is on or off, nothing to refuse */
        if (value_x(d, x, d->label, e, 0, d->kind == 'n' ? 1 : d->si)) {
            double tmp;
            char e2[1000];
            if (d->kind == 'n' && parse_num(x, d->key, d->label, 1, e2, &tmp)) value_x(d, x, d->label, e, 0, d->si);
            sprintf(out[n++], "%.298s", e);
        }
    }
    if (!rfp_flag_on(rfp_get(v, RFP_DESCRIBE))) return n;
    for (i = 0; i < f->n && n < max; i++)
        if (f->p[i].required && !rfp_get(v, f->p[i].key)[0]) sprintf(out[n++], "%.200s: required to describe the TX device", f->p[i].label);
    if (n < max && !rfp_get(v, "eirp")[0] && !rfp_get(v, "pout")[0]) strcpy(out[n++], "Power: give the EIRP, or the output at full scale");
    if (n) return n;
    rfp_text(f, v, text, sizeof text);
    if (rfp_parse(f, text, "RF settings", e)) sprintf(out[n++], "%.298s", e);
    return n;
}
