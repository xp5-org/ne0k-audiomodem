/* lpshim.c -- ctypes entry points for lineprobe_regress.py: the comb plan, span and analysis by value. */
#include <string.h>
#include "../lineprobe.h"

static lp_plan pl;

int lpt_plan(double lo, double hi, const int *rates, int nr, double spacing, int M, int omit_every, char *out, int cap)
{
    if (lp_plan_comb(lo, hi, rates, nr, spacing, M, omit_every, 2, &pl, out, cap) != 0) return -1;
    return lp_plan_rows(&pl, out, cap);
}
double lpt_crest(void) { return pl.crest; }
void lpt_synth(int fs, long np, double peak, double *x) { lp_synth(&pl, fs, np, peak, x); }
int lpt_span(const double *x, long n, int fs, long *ab, char *err, int cap) { return lp_steady_span(&pl, x, n, fs, 0.25, ab, ab + 1, err, cap); }
int lpt_analyze(const double *x, long n, int fs, char *out, int cap)
{
    out[0] = 0;
    return lp_analyze_rows(&pl, x, n, fs, "lp", out, cap, out, cap);
}
int lpt_sweep_rows(double lo, double hi, double peak, int tones, char *out, int cap)
{
    static ls_seq s;
    if (ls_plan_sweep(lo, hi, peak, tones, &s, out, cap) != 0) return -1;
    return ls_plan_rows(&s, out, cap);
}
long lpt_sweep_len(double lo, double hi, double peak, int tones, int fs)
{
    static ls_seq s; char e[200];
    if (ls_plan_sweep(lo, hi, peak, tones, &s, e, 200) != 0) return -1;
    return ls_len(&s, fs);
}
int lpt_sweep_synth(double lo, double hi, double peak, int tones, int fs, double *x)
{
    static ls_seq s; char e[200];
    if (ls_plan_sweep(lo, hi, peak, tones, &s, e, 200) != 0) return -1;
    ls_synth(&s, fs, x); return 0;
}
int lpt_sweep_analyze(double lo, double hi, double peak, int tones, const double *x, long n, int fs, char *out, int cap)
{
    static ls_seq s;
    if (ls_plan_sweep(lo, hi, peak, tones, &s, out, cap) != 0) return -1;
    return ls_analyze_rows(&s, x, n, fs, out, cap);
}
