/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* sdr_pluto.c -- ADALM-PlutoSDR and other AD936x boards over the network, no libiio.
 *
 * Address: pluto:ip:HOST[:PORT], PORT default 30431.  The board's iiod server speaks a text protocol, the one
 * libiio 0.x uses on its ip: backend:
 *
 *   PRINT                                   -> len, the context XML
 *   READ  DEV INPUT|OUTPUT CHAN ATTR        -> len, value
 *   WRITE DEV INPUT|OUTPUT CHAN ATTR LEN    then LEN bytes, -> result
 *   WRITE DEV DEBUG ATTR LEN                then LEN bytes, -> result
 *   TIMEOUT MS                              -> result
 *   OPEN DEV SAMPLES MASK [CYCLIC]          -> result
 *   READBUF DEV BYTES                       -> { len, mask line once, len bytes } until BYTES, or len 0
 *   WRITEBUF DEV BYTES                      -> status, then BYTES bytes, -> bytes written
 *   CLOSE DEV                               -> result
 *
 * Each command ends in CR LF; every reply starts with a decimal line, negative = -errno.  A buffer belongs to
 * the connection that opened it and READBUF blocks, so control, RX and TX each get their own connection.
 *
 * Board layout: ad9361-phy holds the settings, cf-ad9361-lpc the RX samples, cf-ad9361-dds-core-lpc the TX
 * samples.  Chain c uses scan channels 2c and 2c + 1, I and Q, and phy channel voltage<c>.  RX words are 12 bit
 * LSB aligned, TX words 12 bit MSB aligned. */
#define _XOPEN_SOURCE 600
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include "sdr.h"

#define IIOD_PORT "30431"
#define TIMEOUT_MS 5000

typedef struct {
    int  fd;
    char buf[8192];
    int  len, pos;
} conn;

typedef struct {
    char   host[160], port[8];
    conn   ctl, rx, tx;
    char   phy[24], rxdev[24], txdev[24];
    sdr_caps caps;
    int    rx_chain, tx_chain, rx_mask, tx_mask, rx_nch, tx_nch;   /* masks: the chains streamed, nch of them */
    long   rx_n, tx_n;
    int    rx_open, tx_open;
} pluto;

#define P(d) ((pluto *)(d)->priv)
static int nbits(int m);

/* ------------------------------------------------------------------ connection */

static int c_open(sdr_dev *d, conn *c)
{
    pluto *p = P(d);
    struct addrinfo hints, *res, *ai;
    struct timeval tv;
    int fd = -1, one = 1, rc;
    memset(&hints, 0, sizeof hints);
    hints.ai_socktype = SOCK_STREAM;
    rc = getaddrinfo(p->host, p->port, &hints, &res);
    if (rc)
        return sdr_fail(d, "pluto: %s: %s", p->host, gai_strerror(rc));
    for (ai = res; ai; ai = ai->ai_next) {
        fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) continue;
        tv.tv_sec = TIMEOUT_MS / 1000 + 2;
        tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof tv);
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, (char *)&tv, sizeof tv);
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof one);
        if (!connect(fd, ai->ai_addr, ai->ai_addrlen)) break;
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    if (fd < 0)
        return sdr_fail(d, "pluto: cannot reach iiod at %s: %s", p->host, strerror(errno));
    c->fd = fd;
    c->len = c->pos = 0;
    return 0;
}

static void c_close(conn *c)
{
    if (c->fd >= 0) close(c->fd);
    c->fd = -1;
}

static int c_write(sdr_dev *d, conn *c, const void *data, long n)
{
    const char *s = (const char *)data;
    while (n > 0) {
        long w = (long)send(c->fd, s, (size_t)n, 0);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            return sdr_fail(d, "pluto: send: %s%s", strerror(errno), 0);
        }
        s += w;
        n -= w;
    }
    return 0;
}

static int c_fill(sdr_dev *d, conn *c)
{
    long r;
    for (;;) {
        r = (long)recv(c->fd, c->buf, sizeof c->buf, 0);
        if (r > 0) break;
        if (r < 0 && errno == EINTR) continue;
        return sdr_fail(d, "pluto: recv: %s%s", r == 0 ? "connection closed" : strerror(errno), 0);
    }
    c->len = (int)r;
    c->pos = 0;
    return 0;
}

static int c_read(sdr_dev *d, conn *c, void *out, long n)
{
    char *o = (char *)out;
    while (n > 0) {
        long k;
        if (c->pos >= c->len) {
            if (n >= (long)sizeof c->buf) {       /* large payloads straight into the caller's buffer */
                long r = (long)recv(c->fd, o, (size_t)n, 0);
                if (r <= 0) {
                    if (r < 0 && errno == EINTR) continue;
                    return sdr_fail(d, "pluto: recv: %s%s", r == 0 ? "connection closed" : strerror(errno), 0);
                }
                o += r;
                n -= r;
                continue;
            }
            if (c_fill(d, c) < 0) return -1;
        }
        k = c->len - c->pos;
        if (k > n) k = n;
        memcpy(o, c->buf + c->pos, (size_t)k);
        c->pos += (int)k;
        o += k;
        n -= k;
    }
    return 0;
}

static int c_getc(sdr_dev *d, conn *c)
{
    if (c->pos >= c->len && c_fill(d, c) < 0) return -1;
    return (unsigned char)c->buf[c->pos++];
}

/* one reply line; leading CR, LF and blanks are skipped, so a payload's trailing newline never matters */
static int c_line(sdr_dev *d, conn *c, char *out, int cap)
{
    int ch, n = 0;
    do {
        ch = c_getc(d, c);
        if (ch < 0) return -1;
    } while (ch == '\n' || ch == '\r' || ch == ' ');
    while (ch != '\n') {
        if (ch != '\r' && n < cap - 1) out[n++] = (char)ch;
        ch = c_getc(d, c);
        if (ch < 0) return -1;
    }
    out[n] = 0;
    return n;
}

static int c_int(sdr_dev *d, conn *c, long *v)
{
    char line[64], *end;
    if (c_line(d, c, line, sizeof line) < 0) return -1;
    *v = strtol(line, &end, 10);
    if (end == line)
        return sdr_fail(d, "pluto: unexpected reply %s%s", line, 0);
    return 0;
}

/* send a command line, read its decimal reply */
static int c_cmd(sdr_dev *d, conn *c, const char *cmd, long *v)
{
    if (c_write(d, c, cmd, (long)strlen(cmd)) < 0) return -1;
    return c_int(d, c, v);
}

static int c_cmd_ok(sdr_dev *d, conn *c, const char *cmd)
{
    long v;
    if (c_cmd(d, c, cmd, &v) < 0) return -1;
    if (v < 0) {
        char what[160];
        size_t n = strcspn(cmd, "\r\n");
        snprintf(what, sizeof what, "%.*s", (int)(n < 150 ? n : 150), cmd);
        return sdr_fail(d, "pluto: %s: %s", what, strerror((int)-v));
    }
    return 0;
}

/* ------------------------------------------------------------------ attributes */

static int attr_write(sdr_dev *d, const char *dev, const char *dir, const char *chan, const char *attr,
                      const char *val)
{
    char cmd[256];
    long v, n = (long)strlen(val) + 1;          /* libiio sends the terminating NUL too */
    if (chan)
        snprintf(cmd, sizeof cmd, "WRITE %s %s %s %s %ld\r\n", dev, dir, chan, attr, n);
    else
        snprintf(cmd, sizeof cmd, "WRITE %s %s %s %ld\r\n", dev, dir, attr, n);
    if (c_write(d, &P(d)->ctl, cmd, (long)strlen(cmd)) < 0) return -1;
    if (c_write(d, &P(d)->ctl, val, n) < 0) return -1;
    if (c_int(d, &P(d)->ctl, &v) < 0) return -1;
    if (v < 0) {
        char what[200];
        snprintf(what, sizeof what, "%s/%s/%s = %s", dev, chan ? chan : dir, attr, val);
        return sdr_fail(d, "pluto: %s: %s", what, strerror((int)-v));
    }
    return 0;
}

static int attr_read(sdr_dev *d, const char *dev, const char *dir, const char *chan, const char *attr,
                     char *out, int cap)
{
    char cmd[256];
    long v;
    conn *c = &P(d)->ctl;
    snprintf(cmd, sizeof cmd, "READ %s %s %s %s\r\n", dev, dir, chan, attr);
    if (c_cmd(d, c, cmd, &v) < 0) return -1;
    if (v < 0) {
        char what[160];
        snprintf(what, sizeof what, "read %s/%s/%s", dev, chan, attr);
        return sdr_fail(d, "pluto: %s: %s", what, strerror((int)-v));
    }
    if (v >= cap) {
        char *tmp = (char *)malloc((size_t)v + 1);
        if (!tmp || c_read(d, c, tmp, v) < 0) { free(tmp); return -1; }
        memcpy(out, tmp, (size_t)cap - 1);
        out[cap - 1] = 0;
        free(tmp);
    } else {
        if (c_read(d, c, out, v) < 0) return -1;
        out[v] = 0;
    }
    while (v > 0 && (out[v - 1] == '\n' || out[v - 1] == 0 || out[v - 1] == ' ')) out[--v] = 0;
    return 0;
}

static int phy_w(sdr_dev *d, int out, const char *chan, const char *attr, const char *val)
{
    return attr_write(d, P(d)->phy, out ? "OUTPUT" : "INPUT", chan, attr, val);
}

static int phy_wd(sdr_dev *d, int out, const char *chan, const char *attr, double val)
{
    char b[48];
    snprintf(b, sizeof b, "%.0f", val);
    return phy_w(d, out, chan, attr, b);
}

/* ------------------------------------------------------------------ context XML */

/* value of NAME="..." after position s, into out */
static int xml_attr(const char *s, const char *name, char *out, int cap)
{
    char key[64];
    const char *a, *e;
    snprintf(key, sizeof key, "%s=\"", name);
    a = strstr(s, key);
    if (!a) return -1;
    a += strlen(key);
    e = strchr(a, '"');
    if (!e) return -1;
    snprintf(out, cap, "%.*s", (int)(e - a), a);
    return 0;
}

static void xml_ctx_attr(const char *xml, const char *name, char *out, int cap)
{
    char key[96];
    const char *a;
    snprintf(key, sizeof key, "<context-attribute name=\"%s\"", name);
    out[0] = 0;
    a = strstr(xml, key);
    if (a) xml_attr(a + strlen(key), "value", out, cap);
}

/* id of the device element whose name is NAME; body and end bound that element */
static int xml_dev(const char *xml, const char *name, char *id, int cap, const char **body, const char **end)
{
    const char *s = xml;
    char nm[64];
    while ((s = strstr(s, "<device ")) != 0) {
        const char *gt = strchr(s, '>');
        if (!gt) break;
        nm[0] = 0;
        {   /* the name attribute inside this start tag only */
            char tag[512];
            snprintf(tag, sizeof tag, "%.*s", (int)(gt - s), s);
            xml_attr(tag, "name", nm, sizeof nm);
            if (!strcmp(nm, name)) {
                xml_attr(tag, "id", id, cap);
                *body = gt;
                *end = strstr(gt, "</device>");
                if (!*end) *end = gt + strlen(gt);
                return 0;
            }
        }
        s = gt;
    }
    return -1;
}

static int count_in(const char *a, const char *b, const char *pat)
{
    int n = 0;
    size_t l = strlen(pat);
    while ((a = strstr(a, pat)) != 0 && a < b) {
        n++;
        a += l;
    }
    return n;
}

/* ------------------------------------------------------------------ driver */

static int pl_open(sdr_dev *d, const char *rest)
{
    pluto *p;
    long len;
    char *xml;
    const char *body, *end, *h;
    p = (pluto *)calloc(1, sizeof *p);
    if (!p) return sdr_fail(d, "pluto: out of memory%s%s", 0, 0);
    d->priv = p;
    p->ctl.fd = p->rx.fd = p->tx.fd = -1;
    if (!strncmp(rest, "ip:", 3)) {
        h = rest + 3;
    } else {
        return sdr_fail(d, "pluto: want pluto:ip:HOST[:PORT], got %s%s", rest, 0);
    }
    {
        const char *colon = strrchr(h, ':');
        if (colon && !strchr(colon + 1, ']')) {
            snprintf(p->host, sizeof p->host, "%.*s", (int)(colon - h), h);
            snprintf(p->port, sizeof p->port, "%s", colon + 1);
        } else {
            snprintf(p->host, sizeof p->host, "%s", h);
            strcpy(p->port, IIOD_PORT);
        }
    }
    if (c_open(d, &p->ctl) < 0) return -1;
    if (c_cmd(d, &p->ctl, "PRINT\r\n", &len) < 0) return -1;
    if (len <= 0 || len > 4000000) return sdr_fail(d, "pluto: PRINT returned %s%s", len <= 0 ? "an error" : "too much", 0);
    xml = (char *)malloc((size_t)len + 1);
    if (!xml) return sdr_fail(d, "pluto: out of memory%s%s", 0, 0);
    if (c_read(d, &p->ctl, xml, len) < 0) { free(xml); return -1; }
    xml[len] = 0;
    xml_ctx_attr(xml, "hw_model", p->caps.model, sizeof p->caps.model);
    xml_ctx_attr(xml, "hw_serial", p->caps.serial, sizeof p->caps.serial);
    xml_ctx_attr(xml, "fw_version", p->caps.fw, sizeof p->caps.fw);
    if (xml_dev(xml, "ad9361-phy", p->phy, sizeof p->phy, &body, &end) < 0 &&
        xml_dev(xml, "ad9364-phy", p->phy, sizeof p->phy, &body, &end) < 0) {
        free(xml);
        return sdr_fail(d, "pluto: %s has no ad9361-phy: not an AD936x board%s", p->host, 0);
    }
    if (xml_dev(xml, "cf-ad9361-lpc", p->rxdev, sizeof p->rxdev, &body, &end) < 0) {
        free(xml);
        return sdr_fail(d, "pluto: %s has no cf-ad9361-lpc RX device%s", p->host, 0);
    }
    p->caps.n_rx = count_in(body, end, "<channel id=\"voltage") / 2;
    if (xml_dev(xml, "cf-ad9361-dds-core-lpc", p->txdev, sizeof p->txdev, &body, &end) < 0) {
        free(xml);
        return sdr_fail(d, "pluto: %s has no cf-ad9361-dds-core-lpc TX device%s", p->host, 0);
    }
    p->caps.n_tx = count_in(body, end, "<channel id=\"voltage") / 2;
    free(xml);
    p->caps.f_min = 70e6;
    p->caps.f_max = 6e9;
    p->caps.rate_min = 2.083e6;               /* lower needs a FIR loaded */
    p->caps.rate_min_fir = 520834.0;          /* the AD9361 with a decimate-by-4 FIR, fir_config */
    p->caps.rate_max = 61.44e6;
    p->caps.full_duplex = 1;
    p->caps.tx_power_down = 1;
    p->caps.has_loopback = 1;
    p->caps.tx_fs = 2047.0 * 16.0;
    p->caps.rx_fs = 2048.0;
    {
        char cmd[32];
        snprintf(cmd, sizeof cmd, "TIMEOUT %d\r\n", TIMEOUT_MS);
        if (c_cmd_ok(d, &p->ctl, cmd) < 0) return -1;
    }
    return 0;
}

static void pl_rx_stop(sdr_dev *d);
static void pl_tx_stop(sdr_dev *d);

static void pl_close(sdr_dev *d)
{
    pluto *p = P(d);
    if (!p) return;
    if (p->ctl.fd >= 0) {
        pl_tx_stop(d);
        pl_rx_stop(d);
        phy_w(d, 1, "altvoltage1", "powerdown", "1");
    }
    c_close(&p->ctl);
    c_close(&p->rx);
    c_close(&p->tx);
    free(p);
    d->priv = 0;
}

static int pl_caps(sdr_dev *d, sdr_caps *c)
{
    *c = P(d)->caps;
    return 0;
}

/* a decimate- and interpolate-by-4 low-pass for the AD936x FIR, 128 taps, written as libiio's filter_fir_config
   text: windowed sinc, cut at 0.9 of the output Nyquist, int16 summing to the unity gain at -6 dB RX and 0 dB TX */
static int load_fir(sdr_dev *d)
{
    static char txt[128 * 16 + 64];
    double h[128], sum = 0.0;
    int k, n = 0, v;
    long res;
    char cmd[160];
    for (k = 0; k < 128; k++) {
        double t = k - 63.5, fc = 0.9 * 0.5 / 4.0, x = 2.0 * 3.14159265358979323846 * fc * t;
        double w = 0.42 - 0.5 * cos(2.0 * 3.14159265358979323846 * k / 127.0) + 0.08 * cos(4.0 * 3.14159265358979323846 * k / 127.0);
        h[k] = sin(x) / (3.14159265358979323846 * t) * w;
        sum += h[k];
    }
    n += sprintf(txt + n, "RX 3 GAIN -6 DEC 4\nTX 3 GAIN 0 INT 4\n");
    for (k = 0; k < 128; k++) {
        v = (int)floor(h[k] / sum * 32767.0 * 2.0 + 0.5);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        n += sprintf(txt + n, "%d,%d\n", v, v);
    }
    snprintf(cmd, sizeof cmd, "WRITE %s filter_fir_config %ld\r\n", P(d)->phy, (long)n + 1);
    if (c_write(d, &P(d)->ctl, cmd, (long)strlen(cmd)) < 0 || c_write(d, &P(d)->ctl, txt, (long)n + 1) < 0
        || c_int(d, &P(d)->ctl, &res) < 0) return -1;
    if (res < 0) return sdr_fail(d, "pluto: filter_fir_config: %s%s", strerror((int)-res), 0);
    return phy_w(d, 0, "out", "voltage_filter_fir_en", "1");
}

static int pl_config(sdr_dev *d, const sdr_cfg *c)
{
    pluto *p = P(d);
    char rch[16], tch[16], got[64];
    double rate;
    int k, fir = c->rate < 2.083e6;
    if (c->rx_chain < 0 || c->rx_chain >= p->caps.n_rx || c->tx_chain < 0 || c->tx_chain >= p->caps.n_tx)
        return sdr_fail(d, "pluto: chain out of range for this board%s%s", 0, 0);
    if (c->rx_f < p->caps.f_min || c->rx_f > p->caps.f_max || c->tx_f < p->caps.f_min || c->tx_f > p->caps.f_max)
        return sdr_fail(d, "pluto: LO outside the AD936x 70 MHz - 6 GHz%s%s", 0, 0);
    if (c->tx_atten_db < 0 || c->tx_atten_db > 89.75)
        return sdr_fail(d, "pluto: TX attenuation outside 0..89.75 dB%s%s", 0, 0);
    p->rx_chain = c->rx_chain;
    p->tx_chain = c->tx_chain;
    p->rx_mask = c->rx_mask ? c->rx_mask : 1 << c->rx_chain;
    p->tx_mask = c->tx_mask ? c->tx_mask : 1 << c->tx_chain;
    if (p->rx_mask >> p->caps.n_rx || p->tx_mask >> p->caps.n_tx)
        return sdr_fail(d, "pluto: chain mask out of range for this board%s%s", 0, 0);
    p->rx_nch = nbits(p->rx_mask); p->tx_nch = nbits(p->tx_mask);
    if (phy_w(d, 1, "altvoltage1", "powerdown", "1") < 0) return -1;     /* TX LO off until keyed */
    if (attr_write(d, p->phy, "DEBUG", 0, "loopback", "0") < 0) return -1;
    if (fir) {                                   /* under 2.083 MS/s the AD936x decimates by 4 in its own FIR */
        if (c->rate < p->caps.rate_min_fir) return sdr_fail(d, "pluto: %s S/s is under the AD936x FIR's floor%s", "rate", 0);
        if (load_fir(d) < 0) return -1;
    } else if (phy_w(d, 0, "out", "voltage_filter_fir_en", "0") < 0) return -1;
    if (phy_wd(d, 0, "voltage0", "sampling_frequency", c->rate) < 0) return -1;
    if (attr_read(d, p->phy, "INPUT", "voltage0", "sampling_frequency", got, sizeof got) < 0) return -1;
    rate = atof(got);
    if (rate < c->rate * 0.995 || rate > c->rate * 1.005)
        return sdr_fail(d, "pluto: board runs %s S/s, not the rate asked%s", got, 0);
    for (k = 0; k < p->caps.n_rx; k++) {         /* every RX chain streamed: bandwidth, port and gain alike */
        if (!(p->rx_mask & (1 << k))) continue;
        sprintf(rch, "voltage%d", k);
        if (phy_wd(d, 0, rch, "rf_bandwidth", c->bw > 0 ? c->bw : c->rate) < 0) return -1;
        if (c->rx_port[0] && phy_w(d, 0, rch, "rf_port_select", c->rx_port) < 0) return -1;
        /* the AD936x's own I/Q image and DC tracking: the image measured -23 to -35 dBc without it lands one channel
           of a shared window on its mirror, PARITY_AUDIT.md 10.1.  A firmware without the attribute is no failure */
        phy_w(d, 0, rch, "quadrature_tracking_en", "1");
        phy_w(d, 0, rch, "rf_dc_offset_tracking_en", "1");
        phy_w(d, 0, rch, "bb_dc_offset_tracking_en", "1");
        d->err[0] = 0;
        if (c->rx_gain_db < -100) {
            if (phy_w(d, 0, rch, "gain_control_mode", "slow_attack") < 0) return -1;
        } else {
            char b[32];
            if (phy_w(d, 0, rch, "gain_control_mode", "manual") < 0) return -1;
            snprintf(b, sizeof b, "%.0f", c->rx_gain_db);
            if (phy_w(d, 0, rch, "hardwaregain", b) < 0) return -1;
        }
    }
    for (k = 0; k < p->caps.n_tx; k++) {
        char b[32];
        if (!(p->tx_mask & (1 << k))) continue;
        sprintf(tch, "voltage%d", k);
        if (phy_wd(d, 1, tch, "rf_bandwidth", c->bw > 0 ? c->bw : c->rate) < 0) return -1;
        if (c->tx_port[0] && phy_w(d, 1, tch, "rf_port_select", c->tx_port) < 0) return -1;
        snprintf(b, sizeof b, "%.2f", -c->tx_atten_db);
        if (phy_w(d, 1, tch, "hardwaregain", b) < 0) return -1;
    }
    if (phy_wd(d, 1, "altvoltage0", "frequency", c->rx_f) < 0) return -1;
    if (phy_wd(d, 1, "altvoltage1", "frequency", c->tx_f) < 0) return -1;
    return 0;
}

static int pl_tune(sdr_dev *d, int tx, double hz)
{
    return phy_wd(d, 1, tx ? "altvoltage1" : "altvoltage0", "frequency", hz);
}

static int pl_tx_atten(sdr_dev *d, double db)
{
    char ch[16], b[32];
    sprintf(ch, "voltage%d", P(d)->tx_chain);
    snprintf(b, sizeof b, "%.2f", -db);
    return phy_w(d, 1, ch, "hardwaregain", b);
}

static int pl_tx_power(sdr_dev *d, int on)
{
    return phy_w(d, 1, "altvoltage1", "powerdown", on ? "0" : "1");
}

static int pl_loopback(sdr_dev *d, int on)
{
    return attr_write(d, P(d)->phy, "DEBUG", 0, "loopback", on ? "1" : "0");
}

static unsigned chan_bits(int mask)              /* each chain's I and Q scan elements */
{
    unsigned m = 0;
    int k;
    for (k = 0; k < 8; k++) if (mask & (1 << k)) m |= 3u << (2 * k);
    return m;
}

static int buf_open(sdr_dev *d, conn *c, const char *dev, int mask, long nsamp, int cyclic)
{
    char cmd[128];
    if (c->fd < 0 && c_open(d, c) < 0) return -1;
    snprintf(cmd, sizeof cmd, "TIMEOUT %d\r\n", TIMEOUT_MS);
    if (c_cmd_ok(d, c, cmd) < 0) return -1;
    snprintf(cmd, sizeof cmd, "OPEN %s %ld %08x%s\r\n", dev, nsamp, chan_bits(mask), cyclic ? " CYCLIC" : "");
    return c_cmd_ok(d, c, cmd);
}

static int nbits(int m) { int n = 0; while (m) { n += m & 1; m >>= 1; } return n; }

static int pl_rx_start(sdr_dev *d, long nsamp)
{
    pluto *p = P(d);
    if (p->rx_open) pl_rx_stop(d);
    if (buf_open(d, &p->rx, p->rxdev, p->rx_mask, nsamp, 0) < 0) return -1;
    p->rx_n = nsamp;
    p->rx_open = 1;
    return 0;
}

static long pl_rx_read(sdr_dev *d, short *iq, long nsamp)
{
    pluto *p = P(d);
    char cmd[96], mask[64];
    long want, got = 0, n;
    int first = 1;
    if (!p->rx_open) return sdr_fail(d, "pluto: RX not started%s%s", 0, 0);
    if (nsamp > p->rx_n) nsamp = p->rx_n;
    want = nsamp * 4 * p->rx_nch;
    snprintf(cmd, sizeof cmd, "READBUF %s %ld\r\n", p->rxdev, want);
    if (c_write(d, &p->rx, cmd, (long)strlen(cmd)) < 0) return -1;
    while (got < want) {
        if (c_int(d, &p->rx, &n) < 0) return -1;
        if (n < 0) return sdr_fail(d, "pluto: READBUF: %s%s", strerror((int)-n), 0);
        if (n == 0) break;
        if (first) {
            if (c_line(d, &p->rx, mask, sizeof mask) < 0) return -1;
            first = 0;
        }
        if (n > want - got) return sdr_fail(d, "pluto: READBUF sent more than asked%s%s", 0, 0);
        if (c_read(d, &p->rx, (char *)iq + got, n) < 0) return -1;
        got += n;
    }
    return got / (4 * p->rx_nch);
}

static void pl_rx_stop(sdr_dev *d)
{
    pluto *p = P(d);
    char cmd[64];
    long v;
    if (!p->rx_open) return;
    snprintf(cmd, sizeof cmd, "CLOSE %s\r\n", p->rxdev);
    c_cmd(d, &p->rx, cmd, &v);
    c_close(&p->rx);
    p->rx_open = 0;
}

static int pl_tx_start(sdr_dev *d, long nsamp, int cyclic)
{
    pluto *p = P(d);
    if (p->tx_open) pl_tx_stop(d);
    if (buf_open(d, &p->tx, p->txdev, p->tx_mask, nsamp, cyclic) < 0) return -1;
    p->tx_n = nsamp;
    p->tx_open = 1;
    return 0;
}

static long pl_tx_write(sdr_dev *d, const short *iq, long nsamp)
{
    pluto *p = P(d);
    char cmd[96];
    long acc, res;
    if (!p->tx_open) return sdr_fail(d, "pluto: TX not started%s%s", 0, 0);
    if (nsamp != p->tx_n) return sdr_fail(d, "pluto: TX write must be one whole buffer%s%s", 0, 0);
    snprintf(cmd, sizeof cmd, "WRITEBUF %s %ld\r\n", p->txdev, nsamp * 4 * p->tx_nch);
    if (c_cmd(d, &p->tx, cmd, &acc) < 0) return -1;
    if (acc < 0) return sdr_fail(d, "pluto: WRITEBUF: %s%s", strerror((int)-acc), 0);
    if (c_write(d, &p->tx, iq, nsamp * 4 * p->tx_nch) < 0) return -1;
    if (c_int(d, &p->tx, &res) < 0) return -1;
    if (res < 0) return sdr_fail(d, "pluto: WRITEBUF: %s%s", strerror((int)-res), 0);
    return res / (4 * p->tx_nch);
}

static void pl_tx_stop(sdr_dev *d)
{
    pluto *p = P(d);
    char cmd[64];
    long v;
    if (!p->tx_open) return;
    snprintf(cmd, sizeof cmd, "CLOSE %s\r\n", p->txdev);
    c_cmd(d, &p->tx, cmd, &v);
    c_close(&p->tx);
    p->tx_open = 0;
}

const sdr_driver sdr_pluto_driver = {
    "pluto",
    "ADALM-PlutoSDR / AD936x over the network, iiod text protocol",
    pl_open, pl_close, pl_caps, pl_config, pl_tune, pl_tx_atten, pl_tx_power, pl_loopback,
    pl_rx_start, pl_rx_read, pl_rx_stop, pl_tx_start, pl_tx_write, pl_tx_stop
};
