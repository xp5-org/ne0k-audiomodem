/* modesel.c: see modesel.h.  The same algorithm as modemgui/engine/modesel.py, step for step: change both or
 * neither (tests/test_modesel.py compares them on every combination). */
#include <stdio.h>
#include <string.h>
#include "modesel.h"

typedef struct { const char *key, *label; int nopt; const char *val[8], *lab[8]; unsigned menu; int parent, parent_opt; } ms_axis;
typedef struct { int axis; unsigned vals; unsigned when[MS_NAXES]; const char *reason; } ms_rule;
typedef struct { unsigned when[MS_NAXES]; const char *key, *vals; } ms_write;
typedef struct { int axis, opt; const char *key, *vals, *labs; } ms_subrow;
typedef struct { const char *key, *vals; unsigned when[MS_NAXES]; const char *reason; } ms_gate;
typedef struct { const char *key, *old, *set; } ms_legacy;
#include "modesel_tab.h"

typedef char ms_check_naxes[(MS_NAX == MS_NAXES && MS_MAXOPT <= 8) ? 1 : -1];

int ms_nopt(int ax) { return MS_AXES[ax].nopt; }
const char *ms_axis_key(int ax) { return MS_AXES[ax].key; }
const char *ms_axis_label(int ax) { return MS_AXES[ax].label; }
const char *ms_value(int ax, int opt) { return MS_AXES[ax].val[opt]; }
const char *ms_label(int ax, int opt) { return MS_AXES[ax].lab[opt]; }
int ms_in_menu(int ax, int opt) { return (MS_AXES[ax].menu >> opt) & 1u; }
int ms_parent(int ax, int *parent_opt) { if (parent_opt) *parent_opt = MS_AXES[ax].parent_opt; return MS_AXES[ax].parent; }

int ms_find(int ax, const char *value)
{
    int i;
    for (i = 0; i < MS_AXES[ax].nopt; i++) if (!strcmp(MS_AXES[ax].val[i], value)) return i;
    return -1;
}

static int match(const unsigned *when, const int *sel)
{
    int a;
    for (a = 0; a < MS_NAX; a++) if (when[a] && !((when[a] >> sel[a]) & 1u)) return 0;
    return 1;
}

/* value is one of "a|b|c" */
static int one_of(const char *value, const char *vals)
{
    size_t n = strlen(value);
    const char *p = vals;
    for (;;) {
        const char *bar = strchr(p, '|');
        size_t len = bar ? (size_t)(bar - p) : strlen(p);
        if (len == n && !strncmp(p, value, n)) return 1;
        if (!bar) return 0;
        p = bar + 1;
    }
}

static void first_of(const char *vals, char *out, int cap)
{
    int k = 0;
    while (vals[k] && vals[k] != '|' && k < cap - 1) { out[k] = vals[k]; k++; }
    out[k] = 0;
}

const char *ms_why_not(const int *sel, int ax, int opt)
{
    int r;
    for (r = 0; MS_RULES[r].axis >= 0; r++)
        if (MS_RULES[r].axis == ax && ((MS_RULES[r].vals >> opt) & 1u) && match(MS_RULES[r].when, sel))
            return MS_RULES[r].reason;
    return "";
}

int ms_fix(int *sel, int start)
{
    int a, o, moved = 0;
    for (a = start + 1; a < MS_NAX; a++) {
        if (sel[a] >= 0 && sel[a] < MS_AXES[a].nopt && !ms_why_not(sel, a, sel[a])[0]) continue;
        for (o = 0; o < MS_AXES[a].nopt; o++) if (!ms_why_not(sel, a, o)[0]) break;
        sel[a] = o < MS_AXES[a].nopt ? o : 0;
        moved++;
    }
    return moved;
}

int ms_pick(int *sel, int ax, int opt)
{
    if (ms_why_not(sel, ax, opt)[0]) return -1;
    sel[ax] = opt;
    ms_fix(sel, ax);
    return 0;
}

static int valid(const int *sel)
{
    int a;
    for (a = 0; a < MS_NAX; a++) if (ms_why_not(sel, a, sel[a])[0]) return 0;
    return 1;
}

/* the next selection in axis option order, the last axis fastest (itertools.product); 0 after the last */
static int next(int *sel)
{
    int a;
    for (a = MS_NAX - 1; a >= 0; a--) {
        if (++sel[a] < MS_AXES[a].nopt) return 1;
        sel[a] = 0;
    }
    return 0;
}

int ms_apply(const int *sel, ms_get_fn get, ms_put_fn put, void *u)
{
    int w, n = 0;
    char v[64];
    for (w = 0; MS_WRITES[w].key; w++) {
        const char *cur;
        if (!match(MS_WRITES[w].when, sel)) continue;
        cur = get(u, MS_WRITES[w].key);
        if (cur && one_of(cur, MS_WRITES[w].vals)) continue;
        first_of(MS_WRITES[w].vals, v, (int)sizeof v);
        put(u, MS_WRITES[w].key, v);
        n++;
    }
    return n;
}

int ms_derive(int *sel, ms_get_fn get, void *u)
{
    int cur[MS_NAX], best[MS_NAX], best_n = -1, a, w;
    for (a = 0; a < MS_NAX; a++) { cur[a] = 0; best[a] = 0; }
    do {
        int n = 0, tot = 0;
        if (!valid(cur)) continue;
        for (w = 0; MS_WRITES[w].key; w++) {
            const char *v;
            if (!match(MS_WRITES[w].when, cur)) continue;
            tot++;
            v = get(u, MS_WRITES[w].key);
            if (v && one_of(v, MS_WRITES[w].vals)) n++;
        }
        if (n == tot) { memcpy(sel, cur, sizeof cur); return 1; }
        if (n > best_n) { memcpy(best, cur, sizeof cur); best_n = n; }
    } while (next(cur));
    memcpy(sel, best, sizeof best);
    return 0;
}

void ms_mismatches(const int *sel, ms_get_fn get, void *u, char *out, int cap)
{
    int w, k = 0;
    out[0] = 0;
    for (w = 0; MS_WRITES[w].key; w++) {
        const char *v;
        char item[160];
        int len;
        if (!match(MS_WRITES[w].when, sel)) continue;
        v = get(u, MS_WRITES[w].key);
        if (v && one_of(v, MS_WRITES[w].vals)) continue;
        sprintf(item, "%s%.60s=%.60s", k ? ", " : "", MS_WRITES[w].key, v ? v : "");
        len = (int)strlen(item);
        if (k + len >= cap) break;
        strcpy(out + k, item); k += len;
    }
}

int ms_upgrade(ms_get_fn get, ms_put_fn put, void *u)
{
    int l, n = 0;
    for (l = 0; MS_LEGACY[l].key; l++) {
        const char *v = get(u, MS_LEGACY[l].key), *p;
        if (!v || strcmp(v, MS_LEGACY[l].old)) continue;
        for (p = MS_LEGACY[l].set; *p; ) {                     /* "k=v;k=v" */
            char k[80], val[80];
            int i = 0, j = 0;
            while (*p && *p != '=' && i < 79) k[i++] = *p++;
            k[i] = 0;
            if (*p == '=') p++;
            while (*p && *p != ';' && j < 79) val[j++] = *p++;
            val[j] = 0;
            if (*p == ';') p++;
            put(u, k, val); n++;
        }
    }
    return n;
}

const char *ms_gate_why(const int *sel, const char *key, const char *value)
{
    int g;
    for (g = 0; MS_GATES[g].key; g++)
        if (!strcmp(MS_GATES[g].key, key) && one_of(value, MS_GATES[g].vals) && match(MS_GATES[g].when, sel))
            return MS_GATES[g].reason;
    return "";
}

void ms_summary(const int *sel, char *out, int cap)
{
    int a, k = 0;
    out[0] = 0;
    for (a = 0; a < MS_NAX; a++) {
        const char *l;
        int len;
        if (!strcmp(MS_AXES[a].val[sel[a]], "na")) continue;
        if (a == MS_AX_WAVEFORM && strcmp(MS_AXES[a].val[sel[a]], "robustlink")) continue;
        l = MS_AXES[a].lab[sel[a]];
        len = (int)strlen(l) + (k ? 2 : 0);
        if (k + len >= cap) break;
        sprintf(out + k, "%s%s", k ? ", " : "", l); k += len;
    }
}

int ms_nsub(int ax, int opt)
{
    int s, n = 0;
    for (s = 0; MS_SUBS[s].axis >= 0; s++) if (MS_SUBS[s].axis == ax && MS_SUBS[s].opt == opt) n++;
    return n;
}

int ms_sub(int ax, int opt, int i, const char **key, const char **vals, const char **labs)
{
    int s;
    for (s = 0; MS_SUBS[s].axis >= 0; s++)
        if (MS_SUBS[s].axis == ax && MS_SUBS[s].opt == opt && i-- == 0) {
            *key = MS_SUBS[s].key; *vals = MS_SUBS[s].vals; *labs = MS_SUBS[s].labs;
            return 1;
        }
    return 0;
}
