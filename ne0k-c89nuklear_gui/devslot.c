/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* devslot.c -- Settings > I/O slots and radios to aio.h addresses, and the voice chain: devslot.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "devslot.h"

#ifndef PI
#define PI 3.14159265358979323846
#endif

static ds_host H;
static int have;

void ds_init(const ds_host *h) { H = *h; have = 1; }

static const char *S(const char *sec, const char *pre, int k, const char *f, const char *def)
{
    char key[80];
    sprintf(key, "%s.%s%d_%s", sec, pre, k, f);
    return H.sv(key, def);
}

static double D(const char *sec, const char *pre, int k, const char *f)
{
    char key[80];
    sprintf(key, "%s.%s%d_%s", sec, pre, k, f);
    return H.num(key);
}

static const char *SEC[2] = { "input", "output" }, *PRE[2] = { "i", "o" };

static int is_on(const char *v) { return !strcmp(v, "True") || !strcmp(v, "true") || !strcmp(v, "1"); }

static int use_num(const char *u)
{
    if (!strcmp(u, "modem")) return DS_MODEM;
    if (!strncmp(u, "port", 4) && u[4] >= '1' && u[4] <= '3' && !u[5]) return u[4] - '0';
    if (!strncmp(u, "voice", 5)) return DS_VOICE;
    return -1;
}

static int radio_use(int r)
{
    int u = use_num(S("radio", "r", r, "role", "modem"));
    return u == DS_VOICE ? -1 : u;              /* the roles of a slot, less the vocoder */
}

static int radio_dir_ok(int r, int dir)
{
    const char *v = S("radio", "r", r, "direction", "both");
    if (!strcmp(S("radio", "r", r, "type", "pluto"), "rtlsdr")) return dir == DS_RX;   /* no transmitter */
    return !strcmp(v, "both") || (dir == DS_RX ? !strcmp(v, "receive") : !strcmp(v, "transmit"));
}

static int radio_for(int use, int dir)
{
    int r;
    if (use == DS_VOICE) return 0;
    for (r = 1; r <= DS_SLOTS; r++)
        if (is_on(S("radio", "r", r, "on", "False")) && radio_use(r) == use && radio_dir_ok(r, dir)) return r;
    return 0;
}

int ds_slot(int use, int dir)
{
    int k;
    if (!have || dir < 0 || dir > 1) return 0;
    if (radio_for(use, dir)) return 0;
    for (k = 1; k <= DS_SLOTS; k++)
        if (is_on(S(SEC[dir], PRE[dir], k, "on", "False")) && use_num(S(SEC[dir], PRE[dir], k, "use", "")) == use) return k;
    return 0;
}

static void ferr(char *err, int errlen, const char *who, const char *why)
{
    if (err && errlen > 0) { sprintf(err, "%.40s: %.*s", who, errlen - 50 > 0 ? errlen - 50 : 0, why); }
}

/* Channel bandwidth: the I/Q session rate, @RATE, the complex link's carriers filling 0.84 of it; "" for 0 */
static void radio_at(int r, char *o)
{
    double bw = D("radio", "r", r, "bw_khz") * 1e3;
    if (bw > 0.0) sprintf(o + strlen(o), "@%.0f", bw / 0.84);
}

static int radio_addr(int r, char *a, int cap, char *err, int errlen, const char *who)
{
    const char *t = S("radio", "r", r, "type", "pluto");
    char o[200];
    double rx = D("radio", "r", r, "rx_mhz") * 1e6, tx = D("radio", "r", r, "tx_mhz") * 1e6, rate = D("radio", "r", r, "rate_ksps") * 1e3;
    if (!strcmp(t, "gnuradio")) {               /* a medium started here: its node is base port + node index on 127.0.0.1 */
        int st = !strcmp(S("radio", "r", r, "gr_medium", "connect"), "start");
        sprintf(o, "%s:%.100s:%d%s", !strcmp(S("radio", "r", r, "gr_signal", "iq"), "audio") ? "gr" : "iq",
                st ? "127.0.0.1" : S("radio", "r", r, "host", "127.0.0.1"),
                st ? (int)D("radio", "r", r, "gr_base_port") + (int)D("radio", "r", r, "gr_node") : (int)D("radio", "r", r, "port"),
                !strcmp(S("radio", "r", r, "gr_format", "cf32"), "sc16") ? "/sc16" : "");
        if (o[0] == 'i') radio_at(r, o);         /* gr: is real audio at the session rate */
        if ((int)strlen(o) >= cap) { ferr(err, errlen, who, "address too long"); return -1; }
        strcpy(a, o); return 1;
    }
    if (rx <= 0.0) { ferr(err, errlen, who, "no receive frequency"); return -1; }
    if (!strcmp(t, "rtlsdr")) {
        sprintf(o, "rtlsdr:%gM,g=%g", rx / 1e6, D("radio", "r", r, "gain_db"));
        if ((int)D("radio", "r", r, "rtl_ppm")) sprintf(o + strlen(o), ",p=%d", (int)D("radio", "r", r, "rtl_ppm"));
        if ((int)D("radio", "r", r, "rtl_index")) sprintf(o + strlen(o), ",d=%d", (int)D("radio", "r", r, "rtl_index"));
        strcpy(a, o); return 1;
    }
    if (!strcmp(t, "sdrd"))
        sprintf(o, "sdr:sdrd:%.60s:%d/%.60s", S("radio", "r", r, "host", "127.0.0.1"), (int)D("radio", "r", r, "port"),
                S("radio", "r", r, "device", ""));
    else sprintf(o, "sdr:pluto:%.100s", S("radio", "r", r, "device", "ip:192.168.1.182"));
    sprintf(o + strlen(o), ",f=%.0f", rx);
    if (tx > 0.0 && fabs(tx - rx) >= 1.0) sprintf(o + strlen(o), ",txf=%.0f", tx);
    sprintf(o + strlen(o), ",rxch=%d,txch=%d,gain=%g,atten=%g", atoi(S("radio", "r", r, "rx_chain", "1")) - 1,
            atoi(S("radio", "r", r, "tx_chain", "1")) - 1, D("radio", "r", r, "gain_db"), D("radio", "r", r, "atten_db"));
    if (rate > 0.0) sprintf(o + strlen(o), ",rate=%.0f", rate);
    radio_at(r, o);
    if ((int)strlen(o) >= cap) { ferr(err, errlen, who, "address too long"); return -1; }
    strcpy(a, o);
    return 1;
}

static int slot_addr(int dir, int k, char *a, int cap, char *err, int errlen, const char *who)
{
    const char *sec = SEC[dir], *pre = PRE[dir], *t = S(sec, pre, k, "type", "sound");
    const char *dev = S(sec, pre, k, "device", ""), *bits = S(sec, pre, k, "bits", "16"), *ch = S(sec, pre, k, "channel", "both");
    char o[300];
    o[0] = 0;
    if (!strcmp(t, "sound")) {
        sprintf(o, "%.200s", dev[0] ? dev : "default");
        if (!strcmp(bits, "24")) strcat(o, "#b24"); else if (!strcmp(bits, "32f")) strcat(o, "#b32f");
        if (!strcmp(ch, "left")) strcat(o, "#left"); else if (!strcmp(ch, "right")) strcat(o, "#right");
    } else if (!strcmp(t, "file")) {
        if (!dev[0]) { ferr(err, errlen, who, "a WAV file slot needs Device, the file's path"); return -1; }
        sprintf(o, "file:%.250s", dev);
    } else { ferr(err, errlen, who, "a slot is a sound card or WAV file; radios are on Radios"); return -1; }
    if ((int)strlen(o) >= cap) { ferr(err, errlen, who, "address too long"); return -1; }
    strcpy(a, o);
    return 1;
}

/* the sdr: radios, Pluto and sdrd, are the ones a second RX chain on the same clock can come from */
static int two_chain(int r)
{
    const char *t = S("radio", "r", r, "type", "pluto");
    return !strcmp(t, "pluto") || !strcmp(t, "sdrd");
}

static int radio_role_is(int r, const char *role) { return !strcmp(S("radio", "r", r, "role", "modem"), role); }

int ds_div_addr(char *addr, int cap, char *who, int whocap, char *err, int errlen)
{
    const char *m = H.sv("mimo.rx_diversity", "off"), *src = H.sv("mimo.rx2_source", "chain");
    char o[300], w[40], *p;
    int r, r2 = 0, ch;
    if (!have || !strcmp(m, "off")) return 0;
    r = radio_for(DS_MODEM, DS_RX);
    if (!r) { ferr(err, errlen, "MIMO-OFDM", "the main link receives on no radio; receive diversity needs a Pluto or sdrd radio there"); return -1; }
    sprintf(w, "Radio %d", r);
    if (!two_chain(r)) { ferr(err, errlen, w, "receive diversity needs a Pluto or sdrd radio on the main link"); return -1; }
    if (!strcmp(src, "radio")) {
        int k;
        for (k = 1; k <= DS_SLOTS && !r2; k++)
            if (is_on(S("radio", "r", k, "on", "False")) && radio_role_is(k, "mimo_rx2")) r2 = k;
        if (!r2) { ferr(err, errlen, "MIMO-OFDM", "no radio that is on has the role MIMO-OFDM RX chain 2"); return -1; }
        sprintf(w, "Radio %d", r2);
        if (!two_chain(r2)) { ferr(err, errlen, w, "chain 2 must be a Pluto or sdrd radio on the main link radio's reference clock"); return -1; }
        if (fabs(D("radio", "r", r2, "rx_mhz") - D("radio", "r", r, "rx_mhz")) > 1e-6) {
            ferr(err, errlen, w, "listens on another frequency than the main link radio; both chains must be tuned alike"); return -1;
        }
        if (fabs(D("radio", "r", r2, "rate_ksps") - D("radio", "r", r, "rate_ksps")) > 1e-6
            || fabs(D("radio", "r", r2, "bw_khz") - D("radio", "r", r, "bw_khz")) > 1e-6) {
            ferr(err, errlen, w, "runs another sample rate or channel bandwidth than the main link radio"); return -1;
        }
        ch = atoi(S("radio", "r", r2, "rx_chain", "1")) - 1;
    } else {
        r2 = r;
        ch = atoi(H.sv("mimo.rx2_chain", "2")) - 1;
        if (ch == atoi(S("radio", "r", r, "rx_chain", "1")) - 1) {
            ferr(err, errlen, w, "MIMO-OFDM chain 2 is the RX chain the main link already receives on"); return -1;
        }
    }
    if (radio_addr(r2, o, (int)sizeof o, err, errlen, w) != 1) return -1;
    if (!(p = strstr(o, ",rxch="))) { ferr(err, errlen, w, "the radio address names no RX chain"); return -1; }
    {   /* this RX chain in place of the radio's own */
        char tail[300];
        const char *q = p + 6;
        while (*q >= '0' && *q <= '9') q++;
        strcpy(tail, q);
        sprintf(p, ",rxch=%d%.200s", ch, tail);
    }
    if (r2 == r) sprintf(w, "Radio %d chain %d", r, ch + 1);
    if (who && whocap > 0) sprintf(who, "%.*s", whocap - 1, w);
    if ((int)strlen(o) >= cap) { ferr(err, errlen, w, "address too long"); return -1; }
    strcpy(addr, o);
    return 1;
}

int ds_addr(int use, int dir, char *addr, int cap, char *who, int whocap, char *err, int errlen)
{
    char w[40];
    int r, k;
    if (!have || dir < 0 || dir > 1) return 0;
    if ((r = radio_for(use, dir)) != 0) {
        int rc;
        sprintf(w, "Radio %d", r);
        if (who && whocap > 0) sprintf(who, "%.*s", whocap - 1, w);
        rc = radio_addr(r, addr, cap, err, errlen, w);
        if (rc == 1 && use == DS_MODEM && !strcmp(H.sv("mimo.tx_diversity", "off"), "alamouti")) {
            /* Settings > MIMO-OFDM, transmit diversity: the radio's other TX chain beside its own */
            int ch = atoi(S("radio", "r", r, "tx_chain", "1")) - 1;
            if (!two_chain(r)) { ferr(err, errlen, w, "transmit diversity needs a Pluto or sdrd radio with two TX chains on the main link"); return -1; }
            if ((int)strlen(addr) + 10 >= cap) { ferr(err, errlen, w, "address too long"); return -1; }
            {   /* before the @RATE suffix */
                char *at = strrchr(addr, '@'), tail[64];
                tail[0] = 0;
                if (at && strlen(at) < sizeof tail) { strcpy(tail, at); *at = 0; }
                sprintf(addr + strlen(addr), ",txch2=%d%s", ch == 0 ? 1 : 0, tail);
            }
        }
        return rc;
    }
    if ((k = ds_slot(use, dir)) == 0) return 0;
    sprintf(w, "%s %d", dir == DS_RX ? "Input" : "Output", k);
    if (who && whocap > 0) sprintf(who, "%.*s", whocap - 1, w);
    return slot_addr(dir, k, addr, cap, err, errlen, w);
}

int ds_gr_medium(int use, int dir, int *nodes, int *base, int *node, double *noise, char *fmt, int fcap)
{
    int r = have && dir >= 0 && dir <= 1 ? radio_for(use, dir) : 0;
    if (!r || strcmp(S("radio", "r", r, "type", "pluto"), "gnuradio") || strcmp(S("radio", "r", r, "gr_medium", "connect"), "start"))
        return 0;
    *nodes = (int)D("radio", "r", r, "gr_nodes"); *base = (int)D("radio", "r", r, "gr_base_port");
    *node = (int)D("radio", "r", r, "gr_node"); *noise = D("radio", "r", r, "gr_noise_amp");
    sprintf(fmt, "%.*s", fcap - 1, S("radio", "r", r, "gr_format", "cf32"));
    return r;
}

int ds_rate(int use, int dir)
{
    int k = ds_slot(use, dir);
    if (!k) return 0;
    return atoi(S(SEC[dir], PRE[dir], k, "rate", "48000"));
}

int ds_key_line(int use, char *dev, int cap)
{
    int k = ds_slot(use, DS_TX);
    const char *v;
    if (dev && cap > 0) dev[0] = 0;
    if (!k) return 0;
    v = S("output", "o", k, "key_line", "none");
    if (dev && cap > 0) sprintf(dev, "%.*s", cap - 1, S("output", "o", k, "key_device", "/dev/ttyUSB0"));
    return !strcmp(v, "keyup_tone") ? 1 : !strcmp(v, "serial_rts") ? 2 : !strcmp(v, "serial_dtr") ? 3 : 0;
}

const char *ds_ptt_key(const char *def)
{
    int k = ds_slot(DS_VOICE, DS_RX);
    const char *v = k ? S("input", "i", k, "ptt_key", "") : "";
    return v[0] ? v : def;                      /* blank: VOCODER > Talk's */
}

void ds_sig(char *sig, int cap)
{
    static const char *F[] = { "on", "use", "type", "device", "rate", "bits", "channel", "level_db", "filter", "lo_hz",
                               "hi_hz", "compressor", "agc", "agc_db", "ptt_key", "key_line", "key_device", 0 };
    static const char *R[] = { "on", "role", "type", "direction", "device", "host", "port", "gr_signal", "gr_medium", "gr_format",
                               "gr_nodes", "gr_base_port", "gr_node", "gr_noise_amp", "rx_mhz", "tx_mhz",
                               "rx_chain", "tx_chain", "rate_ksps", "bw_khz", "gain_db", "atten_db", "rtl_ppm", "rtl_index", 0 };
    int d, k, f;
    long n = 0;
    if (!sig || cap < 1) return;
    sig[0] = 0;
    if (!have) return;
    for (d = 0; d < 3; d++)
        for (k = 1; k <= DS_SLOTS; k++)
            for (f = 0; (d < 2 ? F[f] : R[f]) != 0; f++) {
                const char *v = d < 2 ? S(SEC[d], PRE[d], k, F[f], "") : S("radio", "r", k, R[f], "");
                long l = (long)strlen(v);
                if (n + l + 2 >= cap) return;
                memcpy(sig + n, v, (size_t)l); n += l; sig[n++] = '|'; sig[n] = 0;
            }
}

/* ---------------------------------------------------------------- the voice chain */
static void bq(double *b, double *a, int hp, double f, double rate)
{
    double w = 2.0 * PI * f / rate, cw = cos(w), al = sin(w) / (2.0 * 0.7071067811865476), a0 = 1.0 + al;
    if (hp) { b[0] = (1.0 + cw) / 2.0; b[1] = -(1.0 + cw); b[2] = (1.0 + cw) / 2.0; }
    else { b[0] = (1.0 - cw) / 2.0; b[1] = 1.0 - cw; b[2] = (1.0 - cw) / 2.0; }
    b[0] /= a0; b[1] /= a0; b[2] /= a0;
    a[0] = -2.0 * cw / a0; a[1] = (1.0 - al) / a0;
}

int ds_chain_init(ds_chain *c, int dir, int slot, double rate)
{
    const char *sec, *pre, *flt, *cmp;
    double lo = 0.0, hi = 0.0;
    memset(c, 0, sizeof *c);
    c->gain = 1.0; c->agc_gain = 1.0; c->comp_make = 1.0;
    if (!have || slot < 1 || slot > DS_SLOTS || dir < 0 || dir > 1) return 0;
    sec = SEC[dir]; pre = PRE[dir];
    if (!is_on(S(sec, pre, slot, "on", "False"))) return 0;
    c->gain = pow(10.0, D(sec, pre, slot, "level_db") / 20.0);
    flt = S(sec, pre, slot, "filter", "off");
    if (!strcmp(flt, "voice")) { lo = 300.0; hi = 3000.0; }
    else if (!strcmp(flt, "custom")) { lo = D(sec, pre, slot, "lo_hz"); hi = D(sec, pre, slot, "hi_hz"); }
    if (hi > 0.0 && hi >= rate / 2.0) hi = rate / 2.0 - 10.0;
    if (lo > 0.0 && hi > lo) { bq(c->b[0], c->a[0], 1, lo, rate); bq(c->b[1], c->a[1], 0, hi, rate); c->nbq = 2; }
    cmp = S(sec, pre, slot, "compressor", "off");
    if (!strcmp(cmp, "light")) { c->comp_thr = -20.0; c->comp_ratio = 2.0; }
    else if (!strcmp(cmp, "heavy")) { c->comp_thr = -30.0; c->comp_ratio = 4.0; }
    if (c->comp_ratio > 0.0) c->comp_make = pow(10.0, -(c->comp_thr + (0.0 - c->comp_thr) / c->comp_ratio) / 20.0);
    c->att = 1.0 - exp(-1.0 / (0.005 * rate)); c->rel = 1.0 - exp(-1.0 / (0.150 * rate));
    c->agc = is_on(S(sec, pre, slot, "agc", "False"));
    c->agc_tgt = pow(10.0, D(sec, pre, slot, "agc_db") / 20.0);
    c->agc_up = 1.0 - exp(-1.0 / (1.0 * rate)); c->agc_dn = 1.0 - exp(-1.0 / (0.1 * rate));
    return 1;
}

void ds_chain_run(ds_chain *c, float *x, long n)
{
    long i;
    int s;
    for (i = 0; i < n; i++) {
        double v = x[i] * c->gain;
        for (s = 0; s < c->nbq; s++) {         /* transposed direct form II */
            double y = c->b[s][0] * v + c->z[s][0];
            c->z[s][0] = c->b[s][1] * v - c->a[s][0] * y + c->z[s][1];
            c->z[s][1] = c->b[s][2] * v - c->a[s][1] * y;
            v = y;
        }
        if (c->comp_ratio > 0.0) {
            double m = fabs(v), db, g;
            c->comp_env += (m > c->comp_env ? c->att : c->rel) * (m - c->comp_env);
            db = 20.0 * log10(c->comp_env + 1e-9);
            g = db > c->comp_thr ? (c->comp_thr + (db - c->comp_thr) / c->comp_ratio) - db : 0.0;
            v *= pow(10.0, g / 20.0) * c->comp_make;
        }
        if (c->agc) {
            double p = v * v;
            c->agc_env += (p > c->agc_env ? c->agc_dn : c->agc_up) * (p - c->agc_env);
            if (c->agc_env > 3.2e-6) {          /* over -55 dBFS RMS: speech, not a pause */
                double g = c->agc_tgt / sqrt(c->agc_env);
                if (g > 31.6) g = 31.6;
                c->agc_gain += 0.001 * (g - c->agc_gain);
            }
            v *= c->agc_gain;
        }
        x[i] = (float)(v > 1.0 ? 1.0 : v < -1.0 ? -1.0 : v);
    }
}
