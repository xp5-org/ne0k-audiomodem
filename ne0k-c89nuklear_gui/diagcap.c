/* diagcap.c -- troubleshooting captures, see diagcap.h */
#define _POSIX_C_SOURCE 200112L        /* clock_gettime; the language stays C89 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <dlfcn.h>

#include "diagcap.h"

typedef struct { FILE *f; long n, hdr_at; } wav_out;

static char sess_dir[512];
static wav_out wrx, wtx;
static FILE *dlog;
static int g_rate = 48000;
static long rx_seen;                             /* RX samples handed to dgc_rx: the rows' rx_index */

/* ---- diag.event_db: SQLite, loaded at run time ---- */
typedef struct sqlite3 sqlite3;
typedef struct sqlite3_stmt sqlite3_stmt;
static void *sq_lib;
static int (*sq_open)(const char *, sqlite3 **);
static int (*sq_close)(sqlite3 *);
static int (*sq_exec)(sqlite3 *, const char *, void *, void *, char **);
static int (*sq_prepare)(sqlite3 *, const char *, int, sqlite3_stmt **, const char **);
static int (*sq_bind_double)(sqlite3_stmt *, int, double);
static int (*sq_bind_text)(sqlite3_stmt *, int, const char *, int, void (*)(void *));
static int (*sq_bind_null)(sqlite3_stmt *, int);
static int (*sq_step)(sqlite3_stmt *);
static int (*sq_reset)(sqlite3_stmt *);
static int (*sq_finalize)(sqlite3_stmt *);
static sqlite3 *edb;
static sqlite3_stmt *st_log, *st_ev;
static int edb_in_tx;
static double edb_tx_t;
#define SQ_TRANSIENT ((void (*)(void *))-1)

static double wall_now(void)
{
    struct timeval tv;
    gettimeofday(&tv, 0);
    return (double)tv.tv_sec + tv.tv_usec * 1e-6;
}

static int sq_load(void)
{
    static const char *names[] = { "libsqlite3.so.0", "libsqlite3.so", "/usr/lib/libsqlite3.dylib", "libsqlite3.dylib", 0 };
    int i;
    if (sq_lib) return 0;
    for (i = 0; names[i] && !sq_lib; i++) sq_lib = dlopen(names[i], RTLD_NOW);
    if (!sq_lib) return -1;
    /* object to function pointer through memcpy: C89 has no cast between the two */
#define SQ_SYM(v, n) { void *p_ = dlsym(sq_lib, n); if (!p_) return -1; memcpy(&v, &p_, sizeof v); }
    SQ_SYM(sq_open, "sqlite3_open") SQ_SYM(sq_close, "sqlite3_close") SQ_SYM(sq_exec, "sqlite3_exec")
    SQ_SYM(sq_prepare, "sqlite3_prepare_v2") SQ_SYM(sq_bind_double, "sqlite3_bind_double")
    SQ_SYM(sq_bind_text, "sqlite3_bind_text")
    SQ_SYM(sq_bind_null, "sqlite3_bind_null") SQ_SYM(sq_step, "sqlite3_step") SQ_SYM(sq_reset, "sqlite3_reset")
    SQ_SYM(sq_finalize, "sqlite3_finalize")
#undef SQ_SYM
    return 0;
}

/* rx_index is bound as a double: the column's integer affinity stores the whole number as an integer */
static const char *const EDB_SCHEMA[] = {
    "pragma journal_mode=wal",
    "create table if not exists meta(key text primary key, value text)",
    "create table if not exists log(id integer primary key, t real, rx_index integer, line text)",
    "create table if not exists events(id integer primary key, t real, rx_index integer, type text, kind text,"
    " node integer, peer integer, t0 real, t1 real, detail text, data text)",
    "create index if not exists events_t on events(t)",
    "create index if not exists events_type on events(type, kind)",
    "create index if not exists log_t on log(t)", 0 };

static void edb_meta(const char *k, const char *v)
{
    sqlite3_stmt *st = 0;
    if (sq_prepare(edb, "insert or replace into meta values (?, ?)", -1, &st, 0) != 0 || !st) return;
    sq_bind_text(st, 1, k, -1, SQ_TRANSIENT); sq_bind_text(st, 2, v, -1, SQ_TRANSIENT);
    sq_step(st); sq_finalize(st);
}

static int edb_open(const char *path, char *why)
{
    char b[80];
    double mono;
    struct timespec ts;
    if (sq_load() != 0) { strcpy(why, "no SQLite library on this machine, libsqlite3"); return -1; }
    if (sq_open(path, &edb) != 0 || !edb) { sprintf(why, "cannot open %.300s", path); edb = 0; return -1; }
    {
        int i, bad = 0;
        for (i = 0; EDB_SCHEMA[i]; i++) if (sq_exec(edb, EDB_SCHEMA[i], 0, 0, 0) != 0 && i > 0) bad = 1;
        if (bad) { sprintf(why, "cannot make the tables in %.300s", path); sq_close(edb); edb = 0; return -1; }
    }
    if (sq_prepare(edb, "insert into log(t, rx_index, line) values (?, ?, ?)", -1, &st_log, 0) != 0
        || sq_prepare(edb, "insert into events(t, rx_index, type, kind, node, peer, t0, t1, detail, data) "
                           "values (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)", -1, &st_ev, 0) != 0) {
        sprintf(why, "cannot write the tables in %.300s", path);
        if (st_log) sq_finalize(st_log);
        st_log = 0;
        sq_close(edb); edb = 0;
        return -1;
    }
    { time_t t = time(0); strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", localtime(&t)); edb_meta("created", b); }
    clock_gettime(CLOCK_MONOTONIC, &ts);
    mono = (double)ts.tv_sec + ts.tv_nsec * 1e-9;
    sprintf(b, "%.6f", mono - wall_now()); edb_meta("mono_minus_wall", b);
    sprintf(b, "%d", g_rate); edb_meta("rate", b);
    sprintf(b, "%ld", rx_seen); edb_meta("wav_rx_start", b);
    edb_meta("build", "c89");
    return 0;
}

static void edb_begin(void)
{
    if (!edb || edb_in_tx) return;
    if (sq_exec(edb, "begin", 0, 0, 0) == 0) { edb_in_tx = 1; edb_tx_t = wall_now(); }
}

void dgc_flush(void)
{
    if (!edb || !edb_in_tx) return;
    sq_exec(edb, "commit", 0, 0, 0);             /* a full disk drops the batch, the modem goes on */
    edb_in_tx = 0;
}

static void edb_tick(void) { if (edb_in_tx && wall_now() - edb_tx_t >= 0.5) dgc_flush(); }

static void edb_close(void)
{
    if (!edb) return;
    dgc_flush();
    if (st_log) sq_finalize(st_log);
    if (st_ev) sq_finalize(st_ev);
    st_log = st_ev = 0;
    sq_close(edb); edb = 0;
}

void dgc_event(const char *type, const char *kind, const char *detail)
{
    if (!edb || !st_ev) return;
    edb_begin();
    sq_bind_double(st_ev, 1, wall_now()); sq_bind_double(st_ev, 2, (double)rx_seen);
    sq_bind_text(st_ev, 3, type, -1, SQ_TRANSIENT);
    if (kind) sq_bind_text(st_ev, 4, kind, -1, SQ_TRANSIENT); else sq_bind_null(st_ev, 4);
    sq_bind_null(st_ev, 5); sq_bind_null(st_ev, 6); sq_bind_null(st_ev, 7); sq_bind_null(st_ev, 8);
    if (detail) sq_bind_text(st_ev, 9, detail, -1, SQ_TRANSIENT); else sq_bind_null(st_ev, 9);
    sq_bind_null(st_ev, 10);
    sq_step(st_ev); sq_reset(st_ev);
    edb_tick();
}

static void put_le(unsigned char *p, unsigned long v, int nb) { int i; for (i = 0; i < nb; i++) p[i] = (unsigned char)(v >> (8 * i)); }

static void wav_header(wav_out *w)
{
    unsigned char h[44];
    long pos;
    if (!w->f) return;
    memcpy(h, "RIFF", 4); put_le(h + 4, 36UL + 2UL * (unsigned long)w->n, 4); memcpy(h + 8, "WAVEfmt ", 8);
    put_le(h + 16, 16, 4); put_le(h + 20, 1, 2); put_le(h + 22, 1, 2); put_le(h + 24, (unsigned long)g_rate, 4);
    put_le(h + 28, 2UL * (unsigned long)g_rate, 4); put_le(h + 32, 2, 2); put_le(h + 34, 16, 2);
    memcpy(h + 36, "data", 4); put_le(h + 40, 2UL * (unsigned long)w->n, 4);
    pos = ftell(w->f);
    fseek(w->f, 0, SEEK_SET);
    fwrite(h, 1, 44, w->f);
    fseek(w->f, pos, SEEK_SET);
    fflush(w->f);
    w->hdr_at = w->n;
}

static int wav_open(wav_out *w, const char *path)
{
    w->f = fopen(path, "wb+");
    w->n = 0;
    if (!w->f) return -1;
    {
        unsigned char z[44];
        memset(z, 0, sizeof z);
        fwrite(z, 1, 44, w->f);
    }
    wav_header(w);
    return 0;
}

static void wav_write(wav_out *w, const float *x, long n)
{
    unsigned char b[2 * 1024];
    long i, k;
    if (!w->f) return;
    while (n > 0) {
        k = n > 1024 ? 1024 : n;
        for (i = 0; i < k; i++) {
            double v = x ? x[i] : 0.0;
            long s;
            if (v > 1.0) v = 1.0;
            if (v < -1.0) v = -1.0;
            s = (long)(v * 32767.0);
            put_le(b + 2 * i, (unsigned long)(s & 0xffff), 2);
        }
        fwrite(b, 1, (size_t)(2 * k), w->f);
        w->n += k; n -= k;
        if (x) x += k;
    }
    if (w->n - w->hdr_at >= g_rate) wav_header(w);
}

static void wav_close(wav_out *w)
{
    if (!w->f) return;
    wav_header(w);
    fclose(w->f);
    w->f = 0;
}

static void stamp(char *out, const char *fmt)
{
    time_t t = time(0);
    strftime(out, 40, fmt, localtime(&t));
}

static int mkdirs(const char *path)
{
    char p[512];
    size_t i;
    strncpy(p, path, sizeof p - 1); p[sizeof p - 1] = 0;
    for (i = 1; p[i]; i++) if (p[i] == '/') { p[i] = 0; mkdir(p, 0755); p[i] = '/'; }
    mkdir(p, 0755);
    {
        struct stat st;
        return stat(p, &st) == 0 && S_ISDIR(st.st_mode) ? 0 : -1;
    }
}

int dgc_open(const char *root, int rate, int wav_rx, int wav_tx, int debug_log, int event_db, char *msg, int cap)
{
    char s[40], path[600], m[900], why[340];
    int edb_failed = 0;
    m[0] = 0;
    dgc_close();
    g_rate = rate > 0 ? rate : 48000;
    if (!wav_rx && !wav_tx && !debug_log && !event_db) { msg[0] = 0; return 0; }
    if (!sess_dir[0] || strncmp(sess_dir, root, strlen(root))) {
        stamp(s, "session_%Y%m%d_%H%M%S");
        sprintf(sess_dir, "%.440s/%s", root, s);
    }
    if (mkdirs(sess_dir) != 0) {
        sprintf(m, "diagnostics: cannot make %.400s", sess_dir);
        sess_dir[0] = 0;
        strncpy(msg, m, (size_t)cap - 1); msg[cap - 1] = 0;
        return -1;
    }
    stamp(s, "%H%M%S");
    if (debug_log) {
        sprintf(path, "%.500s/debug.log", sess_dir);
        dlog = fopen(path, "a");
        if (dlog) sprintf(m + strlen(m), "debug log -> %.400s; ", path);
    }
    if (wav_rx) {
        sprintf(path, "%.500s/rx_%s.wav", sess_dir, s);
        if (wav_open(&wrx, path) == 0) sprintf(m + strlen(m), "recording RX audio -> %.400s (%d Hz mono); ", path, g_rate);
    }
    if (wav_tx) {
        sprintf(path, "%.500s/tx_%s.wav", sess_dir, s);
        if (wav_open(&wtx, path) == 0) sprintf(m + strlen(m), "recording TX audio -> %.400s; ", path);
    }
    if (event_db) {
        sprintf(path, "%.500s/events_%s.sqlite", sess_dir, s);
        if (edb_open(path, why) == 0) sprintf(m + strlen(m), "event log -> %.400s; ", path);
        else { sprintf(m + strlen(m), "event log not opened: %.300s; ", why); edb_failed = 1; }
    }
    if (strlen(m) >= 2) m[strlen(m) - 2] = 0;
    strncpy(msg, m, (size_t)cap - 1); msg[cap - 1] = 0;
    return (wav_rx && !wrx.f) || (wav_tx && !wtx.f) || (debug_log && !dlog) || edb_failed ? -1 : 0;
}

void dgc_close(void)
{
    wav_close(&wrx);
    wav_close(&wtx);
    if (dlog) { fclose(dlog); dlog = 0; }
    edb_close();
}

int dgc_active(void) { return wrx.f || wtx.f || dlog || edb; }

const char *dgc_dir(void) { return sess_dir; }

void dgc_rx(const float *x, long n) { rx_seen += n; wav_write(&wrx, x, n); edb_tick(); }

void dgc_tx(const float *x, long n, long rx_index)
{
    if (!wtx.f) return;
    if (wtx.n < rx_index) wav_write(&wtx, 0, rx_index - wtx.n);
    wav_write(&wtx, x, n);
}

void dgc_log(const char *line)
{
    char s[40];
    if (edb && st_log) {
        edb_begin();
        sq_bind_double(st_log, 1, wall_now()); sq_bind_double(st_log, 2, (double)rx_seen);
        sq_bind_text(st_log, 3, line, -1, SQ_TRANSIENT);
        sq_step(st_log); sq_reset(st_log);
        edb_tick();
    }
    if (!dlog) return;
    stamp(s, "%H:%M:%S");
    fprintf(dlog, "%s %s\n", s, line);
    fflush(dlog);
}

void dgc_b64(const unsigned char *in, long n, char *out)
{
    static const char A[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    long i, o = 0;
    for (i = 0; i + 2 < n; i += 3) {
        unsigned long v = ((unsigned long)in[i] << 16) | ((unsigned long)in[i + 1] << 8) | in[i + 2];
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = A[(v >> 6) & 63]; out[o++] = A[v & 63];
    }
    if (n - i == 1) {
        unsigned long v = (unsigned long)in[i] << 16;
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = '='; out[o++] = '=';
    } else if (n - i == 2) {
        unsigned long v = ((unsigned long)in[i] << 16) | ((unsigned long)in[i + 1] << 8);
        out[o++] = A[(v >> 18) & 63]; out[o++] = A[(v >> 12) & 63]; out[o++] = A[(v >> 6) & 63]; out[o++] = '=';
    }
    out[o] = 0;
}
