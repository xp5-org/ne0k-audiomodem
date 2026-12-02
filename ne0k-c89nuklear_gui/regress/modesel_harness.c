/* modesel_harness.c: modesel.c on stdin for tests/test_modesel.py (ne0k-pyqt6-gui), which checks it gives the same
 * answers as modemgui/engine/modesel.py.  One command per line, one answer line each:
 *   SET key value        store a setting                         -> ok
 *   APPLY i i i i i      ms_apply of that selection               -> changed count
 *   DERIVE               ms_derive                                -> exact i i i i i
 *   WHY i i i i i ax o   ms_why_not                               -> reason, or - when allowed
 *   PICK i i i i i ax o  ms_pick                                  -> rc i i i i i
 *   GET key              the stored value                         -> value, or - when unset
 *   UPGRADE              ms_upgrade                               -> changed count
 * Build: cc -std=c89 -I.. modesel_harness.c ../modesel.c */
#include <stdio.h>
#include <string.h>
#include "modesel.h"

#define NKV 64
static char K[NKV][80], V[NKV][80];
static int nkv;

static const char *get(void *u, const char *k)
{
    int i;
    (void)u;
    for (i = 0; i < nkv; i++) if (!strcmp(K[i], k)) return V[i];
    return 0;
}

static void put(void *u, const char *k, const char *v)
{
    int i;
    (void)u;
    for (i = 0; i < nkv && strcmp(K[i], k); i++) ;
    if (i == nkv) { if (nkv == NKV) return; nkv++; strncpy(K[i], k, 79); K[i][79] = 0; }
    strncpy(V[i], v, 79); V[i][79] = 0;
}

int main(void)
{
    char line[400], a[80], b[200];
    int s[MS_NAXES], ax, o, i;
    while (fgets(line, sizeof line, stdin)) {
        line[strcspn(line, "\r\n")] = 0;
        if (sscanf(line, "SET %79s %199s", a, b) == 2) { put(0, a, b); puts("ok"); }
        else if (sscanf(line, "GET %79s", a) == 1) { const char *v = get(0, a); puts(v ? v : "-"); }
        else if (!strcmp(line, "UPGRADE")) printf("%d\n", ms_upgrade(get, put, 0));
        else if (!strcmp(line, "DERIVE")) {
            int ex = ms_derive(s, get, 0);
            printf("%d %d %d %d %d %d\n", ex, s[0], s[1], s[2], s[3], s[4]);
        } else if (sscanf(line, "APPLY %d %d %d %d %d", &s[0], &s[1], &s[2], &s[3], &s[4]) == 5)
            printf("%d\n", ms_apply(s, get, put, 0));
        else if (sscanf(line, "WHY %d %d %d %d %d %d %d", &s[0], &s[1], &s[2], &s[3], &s[4], &ax, &o) == 7) {
            const char *w = ms_why_not(s, ax, o);
            puts(w[0] ? w : "-");
        } else if (sscanf(line, "PICK %d %d %d %d %d %d %d", &s[0], &s[1], &s[2], &s[3], &s[4], &ax, &o) == 7) {
            i = ms_pick(s, ax, o);
            printf("%d %d %d %d %d %d\n", i, s[0], s[1], s[2], s[3], s[4]);
        } else puts("?");
        fflush(stdout);
    }
    return 0;
}
