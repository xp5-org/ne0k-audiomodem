/* modesel: the top bar's mode selectors (Modem, DSP, Link type, Link mode) as data.  The tables are modesel_tab.h,
 * generated from ui/modes.json; this file holds no mode of its own.  A selection is one option index per axis.  It is
 * read from the settings (ms_derive) and written to them (ms_apply), so the bar always shows what the engine runs.
 * DSP offers CSS as CSS Binary and CSS M-ary: both write general.modem css, and css.modulation binary or mary. */
#ifndef MODESEL_H
#define MODESEL_H

#define MS_AX_MODEM 0
#define MS_AX_DSP 1
#define MS_AX_WAVEFORM 2
#define MS_AX_LINK 3
#define MS_AX_DUPLEX 4
#define MS_NAXES 5

typedef const char *(*ms_get_fn)(void *u, const char *key);
typedef void (*ms_put_fn)(void *u, const char *key, const char *val);

int ms_nopt(int ax);
const char *ms_axis_key(int ax);
const char *ms_axis_label(int ax);
const char *ms_value(int ax, int opt);
const char *ms_label(int ax, int opt);
int ms_in_menu(int ax, int opt);                 /* 0 for "na": no menu offers it */
int ms_parent(int ax, int *parent_opt);          /* the axis this one is a submenu of (waveform: dsp), -1 none */
int ms_find(int ax, const char *value);          /* option index, -1 */

/* "" when option opt is allowed on axis ax after the axes before it in sel, else the first rule's reason */
const char *ms_why_not(const int *sel, int ax, int opt);
/* move every axis after start (-1: all) to its first allowed option if it was ruled out; returns axes moved */
int ms_fix(int *sel, int start);
/* the user picks opt on axis ax: 0 and sel updated (later axes fixed), -1 and sel unchanged when ruled out */
int ms_pick(int *sel, int ax, int opt);

int ms_apply(const int *sel, ms_get_fn get, ms_put_fn put, void *u);    /* settings changed */
int ms_derive(int *sel, ms_get_fn get, void *u);                         /* 1 exact, 0 nearest */
/* "key=value, ..." of what sel writes and the settings do not hold; "" when they hold all of it */
void ms_mismatches(const int *sel, ms_get_fn get, void *u, char *out, int cap);
int ms_upgrade(ms_get_fn get, ms_put_fn put, void *u);                   /* LEGACY values rewritten */
const char *ms_gate_why(const int *sel, const char *key, const char *value);
void ms_summary(const int *sel, char *out, int cap);                     /* "Simple, OFDM, P2P, Half Duplex" */

/* submenu rows under option opt of axis ax: n rows; row i's setting, its values and labels ("a|b") */
int ms_nsub(int ax, int opt);
int ms_sub(int ax, int opt, int i, const char **key, const char **vals, const char **labs);

#endif
