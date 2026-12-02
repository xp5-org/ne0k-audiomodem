/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* rfpage.h -- the RF / TX Rules settings page data, C89: txrules/rf_params.json read at run time, never compiled in.
 *
 * The parameter file lists every field the page shows, the ;rf: text accepts and the cfg file keeps, so a parameter
 * added to the file needs no rebuild.  The file is checked as strictly as ne0k-pyqt6-gui/modemgui/engine/
 * txrules_check.py checks it, with the same messages, and a refused file shows its reason instead of the fields.
 * Choices with choices_from come from txrules/ism_rules.json: its ruleset ids, and the access mode names of every
 * sub-band.  Values stay text, as typed; rfp_check and rfp_text read them the way modemgui/audio/rfhint.py does.
 *
 * Search order for each file, the same as Qt: the env var, the file beside the executable, the macOS bundle's
 * Resources, then the txrules directory of the source tree this binary was built from. */
#ifndef RFPAGE_H
#define RFPAGE_H

#define RFP_MAXP 64          /* parameters in the file */
#define RFP_MAXG 16          /* groups */
#define RFP_MAXCH 48         /* choices of one parameter, from the file or from ism_rules.json */
#define RFP_MAXV 96          /* stored values: the file's keys, describe, and keys a newer file dropped */
#define RFP_VLEN 200         /* one value */
#define RFP_ERR 1200         /* a load error: up to 8 problems */

typedef struct {
    char key[33], label[100], group[64], help[300], kind;   /* kind: n number, c choice, f flag, t text */
    int has_lo, has_hi, has_step, si, required, override, has_def;
    double lo, hi, step, def_num;
    int def_flag;
    char def_text[RFP_VLEN];
    int from;                 /* 0 its own list, 1 regions, 2 access_modes */
    int nch;
    char ch[RFP_MAXCH][65];
} rfp_param;

/* ism_rules.json, checked as txrules_check.validate checks it and read into flat arrays: a ruleset holds
   nsub sub-bands from sub0, a sub-band nacc access alternatives from acc0.  A sub-band with no access list has
   one alternative, mode free, with no limits. */
typedef struct {
    double listen_s, listen_rand_s, thr, thr_mhz, ref;
    int has_thr, has_thr_mhz, has_ref;
} rfr_lbt;
typedef struct {
    char mode[65];
    int has_max_eirp, has_duty, has_win, has_mu, has_burst, has_on, has_onwin, has_lbt, requires_afa;
    double max_eirp, duty, win, mu, burst, on, onwin, min_off, min_off_frac;
    rfr_lbt lbt;
    int afa_min, per_ch;          /* afa_min_channels, 2 when the file leaves it out; per_channel */
} rfr_access;
typedef struct {
    char id[65]; double lo, hi, max_eirp, min_bw; int req_hop, acc0, nacc;
    int has_max_bw, has_hop, hop_min;   /* max_bw_hz; the hop object: min_channels, min_spacing_hz, spacing_bw_frac */
    double max_bw, hop_sp, hop_frac;
} rfr_sub;
typedef struct { char id[65], name[100]; int verify, sub0, nsub; } rfr_set;
typedef struct {
    char path[1024];
    int ok;
    char err[RFP_ERR];
    int nset, nsub, nacc;
    rfr_set *set;
    rfr_sub *sub;
    rfr_access *acc;
} rfr_table;

/* read the rules file now, found as rfp_load finds its files; t->ok, else t->err says why */
int rfr_load(rfr_table *t);
void rfr_free(rfr_table *t);
const rfr_set *rfr_find(const rfr_table *t, const char *id);

typedef struct {
    char path[1024], rules_path[1024];
    long mtime, rules_mtime, size, rules_size;
    int ok;                   /* 1: the parameter file loaded and passed every check */
    char err[RFP_ERR];        /* why not, as the page shows it */
    char rules_err[600];      /* the region and access choices could not be read */
    int ngroups;
    char groups[RFP_MAXG][64];
    int n;
    rfp_param p[RFP_MAXP];
} rfp_file;

typedef struct {
    int n;
    char k[RFP_MAXV][33];
    char v[RFP_MAXV][RFP_VLEN];
} rfp_vals;

#define RFP_PARAMS_ENV "MODEMGUI_RF_PARAMS"
#define RFP_RULES_ENV "MODEMGUI_TX_RULES"
#define RFP_DESCRIBE "describe"

void rfp_set_exe_dir(const char *dir);
/* load both files, again when a path, size or modification time changed; returns f->ok */
int rfp_load(rfp_file *f);
/* check a parameter file's text as txrules_check.check_bytes does: 0 good, else the problem count, each line in out */
/* a rules file, or a parameter file when its top level has params and no rulesets, txrules_check.check_bytes;
   count gets its parameters or rulesets, is_rules which one it was */
int rfp_check_text(const char *name, const char *data, long len, char *out, int cap, int *count, int *is_rules);

const rfp_param *rfp_find(const rfp_file *f, const char *key);
/* region ids or access modes, from_kind 1 / 2, from the last read of ism_rules.json */
int rfp_choices(const rfp_file *f, const rfp_param *d, const char **out, int cap);

const char *rfp_get(const rfp_vals *v, const char *key);           /* "" when unset */
int rfp_put(rfp_vals *v, const char *key, const char *val);        /* 0, or -1 when full */
char *rfp_slot(rfp_vals *v, const char *key);                       /* the key's buffer, made empty when new; 0 when full */
int rfp_flag_on(const char *s);
/* one value checked as its parameter's kind says; 0, else the message in err */
int rfp_value(const rfp_param *d, const char *text, const char *where, char *err, double *num);
/* problems with the stored values, the rfhint.check_values list; returns how many */
int rfp_check(const rfp_file *f, const rfp_vals *v, char out[][300], int max);
/* the k=v,... text a session gets, describe on; blank, unset and off values left out */
void rfp_text(const rfp_file *f, const rfp_vals *v, char *out, int cap);
/* parse a ;rf: text against the file: 0, else the message in err */
int rfp_parse(const rfp_file *f, const char *text, const char *where, char *err);
/* the same, with every value the text gives into out: numbers as %.17g of the k / M / G value, flags 0 / 1 */
int rfp_parse_vals(const rfp_file *f, const char *text, const char *where, char *err, rfp_vals *out);

#endif
