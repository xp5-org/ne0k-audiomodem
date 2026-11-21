/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* main.c -- ne0k Nuklear demo: the modemgui layout on Nuklear (Immediate-Mode-UI/Nuklear,
 * MIT / public domain).  C89, no Python, no Qt.  Every frame is drawn into a pixel buffer here
 * (built-in 6x13 font, font.h); plat.h shows it: Xlib on Linux (plat_x11.c), Cocoa on macOS
 * (plat_mac.c, system frameworks only, so the .app needs nothing installed).
 *
 * Layout follows the PySide app (ne0k-gui/UI_MAP.md, the designer .ui files, modemgui/ui):
 *
 *   bar-menu    File / Edit / Settings / View / Help
 *   bar-status  Modulation, Link mode, SNR (channel), state, buffer strip
 *   dock-io     "I/O Type", "Audio I/O" (io), "Link Info" (link_info), "Serial uart info" (uart),
 *               "UDP port" (udp)
 *   centre      tabs: Spectrograph / Event Log / BAT / Log   (dock-*)
 *   bar-pll     PLL / lock bar, colour profile slider
 *   dialogs     Settings (12 pages from settings_tab.h = UI_MAP section 6, + Appearance), About,
 *               Inventory, Inspect UI names
 *
 * No chat console in the GUI: user data comes in and goes out through the UDP data port, the
 * same scheme as the Qt app's UDP port (datagrams to udp.listen_port 5000 are sent, decoded
 * payloads go to udp.dest_port 5001).  The console is a separate demo, demos/udp_chat.
 *
 * Nuklear has no widget names, so reg() records the PySide objectName of each control (and its
 * rectangle) per frame; View > Inspect UI names lists them.
 *
 * The modem behind it is a LOOPBACK (see dsp.h): TX -> AWGN channel -> RX.  `--selftest`
 * runs the engine without a display.  Only the OFDM settings in LIVE[] reach the engine; all
 * other fields are stored in ne0k-nuklear.cfg only and are drawn grey (working directory on
 * Linux, ~/Library/Application Support on macOS).
 */
#define _POSIX_C_SOURCE 200112L        /* sockets + select(); the language stays C89 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <math.h>
#include "plat.h"
#include "font.h"

#define NK_IMPLEMENTATION
#if defined(__GNUC__)
#pragma GCC diagnostic ignored "-Wunused-function"   /* one vendored helper (nk_inv_sqrt) is unused */
#endif
#if defined(__clang__)                               /* vendored nuklear.h: clang calls its NK_ALIGNOF */
#pragma clang diagnostic push                        /* (a struct inside __builtin_offsetof) a C23 */
#pragma clang diagnostic ignored "-Wpedantic"        /* extension; gcc accepts it.  Our code stays -pedantic. */
#endif
#include "nuklear.h"
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
#include "dsp.h"

#define MENU_H 30
#define STAT_H 34
#define BAR_H 28
#define DOCK_W 244
#define MAXLOG 400
#define MAXREG 240
#define MAXSETF 200
#define SETLEN 48

int rk_selftest(void);

typedef struct { int page; const char *group, *label, *key; char kind; const char *def, *choices; double lo, hi; } SetField;
#include "settings_tab.h"

static const char *TABN[4] = { "Spectrograph", "Event Log", "BAT", "Log" };
static const char *TABO[4] = { "dock-spectrograph", "dock-event log", "dock-bat", "dock-log" };
static const char *MODS[3] = { "CSS", "OFDM", "OFDM complex (I/Q)" };
static const char *LINKM[7] = { "Mesh", "P2P half duplex", "P2P full duplex", "Broadcast",
                                "Hub and spoke", "Hub relay", "Test: ranging / level cal" };
static const char *IOT[3] = { "Loopback (demo)", "Simple (mono audio)", "Complex (stereo I/Q)" };
#define NPAGE 13
#define PG_LOOK 12
static const char *SET_T[NPAGE] = { "Output Device", "Modem", "CSS", "OFDM", "Mesh", "Hub & Spoke",
    "Broadcast", "Scheduled Carriers", "Ident", "Serial Port", "Remote Control", "Debug & Logging",
    "Appearance" };
/* settings the engine really honours (OFDM page) */
static const char *LIVE[14] = { "ofdm.freq_lo", "ofdm.freq_hi", "ofdm.n_fft", "ofdm.cp_ratio",
    "ofdm.pilot_spacing", "ofdm.chunk_bytes", "ofdm.max_bits_per_bin",
    "udp.listen_host", "udp.listen_port", "udp.dest_host", "udp.dest_port", 0 };  /* udp: used on next open */

typedef struct { const char *name; struct nk_rect r; } Reg;

/* ---- frame buffer / Nuklear plumbing ---- */
static unsigned int *fb;
static int ww = 800, wh = 600;
static struct nk_context ctx;
static struct nk_user_font nkfont;
static struct nk_color C_BG, C_TXT, C_DIM, C_ACC, C_OK, C_BAD, C_FIELD, C_EDGE, C_HEAT1, C_HEAT2;

/* ---- colour profiles ----
 * High contrast first: black ground, light text, 1 px light borders.  Every profile keeps the
 * information in luminance and shape as well as hue (ERR markers are outlined crosses, OK/TX are
 * filled; the spectrogram and BAT ramps rise monotonically in brightness), so nothing depends on
 * telling two hues apart.  The hue pairs that are used come from the Okabe-Ito set: blue/orange
 * survives protanopia and deuteranopia (red-green), teal/vermillion survives tritanopia
 * (blue-yellow).  The R / G / B profiles are single-hue (one colour + white): safe for every type
 * of colour vision, picked by taste or room light.  Slot TH_CUSTOM is the user's own edit. */
enum { RL_BG, RL_FIELD, RL_TXT, RL_DIM, RL_ACC, RL_OK, RL_BAD, RL_EDGE, RL_HEAT1, RL_HEAT2, NROLE };
static const char *ROLE_N[NROLE] = { "Background", "Field / plot", "Text", "Dim text", "Accent",
    "OK / RX", "Error", "Border", "Ramp low", "Ramp high" };
static const char *ROLE_K[NROLE] = { "bg", "field", "text", "dim", "accent", "ok", "error", "border", "ramp1", "ramp2" };
typedef struct { const char *name, *who; unsigned char c[NROLE][3]; } Theme;
#define NTHEME 7
#define TH_CUSTOM (NTHEME - 1)
static Theme THEMES[NTHEME] = {
    { "Mono B&W", "high contrast, no hue at all",
      { {0,0,0}, {12,12,12}, {255,255,255}, {200,200,200}, {255,255,255}, {255,255,255}, {255,255,255}, {210,210,210}, {90,90,90}, {175,175,175} } },
    { "R  amber", "single hue: any colour vision",
      { {0,0,0}, {14,8,0}, {255,214,140}, {225,170,80}, {255,176,0}, {255,176,0}, {255,255,255}, {200,140,40}, {150,40,0}, {255,150,0} } },
    { "G  green", "single hue: any colour vision",
      { {0,0,0}, {0,12,4}, {170,255,170}, {120,215,120}, {40,230,90}, {40,230,90}, {255,255,255}, {70,180,90}, {0,90,40}, {40,210,90} } },
    { "B  blue", "single hue: any colour vision",
      { {0,0,0}, {0,6,16}, {180,225,255}, {130,190,240}, {70,180,255}, {70,180,255}, {255,255,255}, {80,140,210}, {0,50,150}, {50,160,255} } },
    { "Blue / orange", "red-green safe (protan, deutan)",
      { {0,0,0}, {10,10,12}, {255,255,255}, {200,200,200}, {86,180,233}, {86,180,233}, {240,160,0}, {200,200,200}, {0,90,170}, {240,160,0} } },
    { "Teal / vermillion", "blue-yellow safe (tritan)",
      { {0,0,0}, {10,10,10}, {255,255,255}, {200,200,200}, {0,210,170}, {0,210,170}, {250,110,40}, {200,200,200}, {150,40,0}, {0,210,170} } },
    { "Custom", "your colours (Settings > Appearance)",
      { {0,0,0}, {12,12,12}, {255,255,255}, {200,200,200}, {255,255,255}, {255,255,255}, {255,255,255}, {210,210,210}, {90,90,90}, {175,175,175} } }
};
static int theme = 0, theme_bak;
static unsigned char custom_bak[NROLE][3];

/* ---- app state ---- */
static rk_engine eng;
static Reg regs[MAXREG];
static int nreg;
static int tab = 0, dlg = 0, setpage = 3, overlay = 1, power = 0, audio_open = 0, show_io = 1;
static int modsel = 1, linksel = 1, iotsel = 0, serial_open = 0, quit = 0, follow = 1;
static int spec_floor = 0, spec_ceil = 100, spec_maxhz = 6000, ev_window = 60, log_dirty = 1;
static char logbuf[MAXLOG][96];
static int nlog;
static char evk[MAXLOG]; static double evt[MAXLOG]; static char evs[MAXLOG][48]; static int nev;
static double clock_s;
static char status[160] = "idle";
static char lasttext[RK_MAX_MSG + 8] = "";
static double lastevm = 1.0;
static int last_lock = 0;
static char setv[MAXSETF][SETLEN], setbak[MAXSETF][SETLEN];
static int nsetf;

static void logf1(const char *s)
{
    if (nlog == MAXLOG) { memmove(logbuf[0], logbuf[1], sizeof(logbuf[0]) * (MAXLOG - 1)); nlog--; }
    strncpy(logbuf[nlog], s, 95); logbuf[nlog][95] = 0; nlog++;
    log_dirty = 1;
}

static void event(char kind, const char *s)
{
    if (nev == MAXLOG) { memmove(evk, evk + 1, MAXLOG - 1); memmove(evt, evt + 1, sizeof(double) * (MAXLOG - 1));
                         memmove(evs[0], evs[1], sizeof(evs[0]) * (MAXLOG - 1)); nev--; }
    evk[nev] = kind; evt[nev] = clock_s; strncpy(evs[nev], s, 47); evs[nev][47] = 0; nev++;
}

/* PySide objectName + rectangle of the next widget (Inspect UI names) */
static void reg(const char *name)
{
    if (nreg < MAXREG) { regs[nreg].name = name; regs[nreg].r = nk_widget_bounds(&ctx); nreg++; }
}

/* ======================= settings table ======================= */
static int sf_find(const char *key)
{
    int i;
    for (i = 0; i < nsetf; i++) if (!strcmp(SETF[i].key, key)) return i;
    return -1;
}

static int is_live(int i)
{
    int k;
    for (k = 0; LIVE[k]; k++) if (!strcmp(SETF[i].key, LIVE[k])) return 1;
    return 0;
}

static void sf_default(int i)
{
    rk_params p;
    const char *k = SETF[i].key;
    rk_defaults(&p);
    strncpy(setv[i], SETF[i].def, SETLEN - 1); setv[i][SETLEN - 1] = 0;
    if (!strcmp(k, "ofdm.freq_lo")) sprintf(setv[i], "%g", p.freq_lo);
    else if (!strcmp(k, "ofdm.freq_hi")) sprintf(setv[i], "%g", p.freq_hi);
    else if (!strcmp(k, "ofdm.n_fft")) sprintf(setv[i], "%d", p.n_fft);
    else if (!strcmp(k, "ofdm.cp_ratio")) sprintf(setv[i], "%g", p.cp_ratio);
    else if (!strcmp(k, "ofdm.pilot_spacing")) sprintf(setv[i], "%d", p.pilot_spacing);
    else if (!strcmp(k, "ofdm.chunk_bytes")) sprintf(setv[i], "%d", p.chunk_bytes);
    else if (!strcmp(k, "ofdm.max_bits_per_bin")) sprintf(setv[i], "%d", p.bits_per_bin);
}

static void sf_clamp(int i)
{
    double v;
    char k = SETF[i].kind;
    if (k != 'I' && k != 'F') return;
    v = atof(setv[i]);
    if (setv[i][0] == 0) { sf_default(i); return; }
    if (SETF[i].hi > SETF[i].lo) {
        if (v < SETF[i].lo) v = SETF[i].lo;
        if (v > SETF[i].hi) v = SETF[i].hi;
    }
    if (k == 'I') sprintf(setv[i], "%d", (int)(v < 0 ? v - 0.5 : v + 0.5));
    else sprintf(setv[i], "%g", v);
}

static double sf_num(const char *key)
{
    int i = sf_find(key);
    return i < 0 ? 0.0 : atof(setv[i]);
}

static void sf_from_params(const rk_params *p)
{
    int i;
    if ((i = sf_find("ofdm.freq_lo")) >= 0) sprintf(setv[i], "%g", p->freq_lo);
    if ((i = sf_find("ofdm.freq_hi")) >= 0) sprintf(setv[i], "%g", p->freq_hi);
    if ((i = sf_find("ofdm.n_fft")) >= 0) sprintf(setv[i], "%d", p->n_fft);
    if ((i = sf_find("ofdm.cp_ratio")) >= 0) sprintf(setv[i], "%g", p->cp_ratio);
    if ((i = sf_find("ofdm.pilot_spacing")) >= 0) sprintf(setv[i], "%d", p->pilot_spacing);
    if ((i = sf_find("ofdm.chunk_bytes")) >= 0) sprintf(setv[i], "%d", p->chunk_bytes);
    if ((i = sf_find("ofdm.max_bits_per_bin")) >= 0) sprintf(setv[i], "%d", p->bits_per_bin);
}

/* push the OFDM page into the engine; on a bad combination the old engine stays */
static void sf_apply(void)
{
    rk_params p;
    char s[120];
    int i, rc;

    for (i = 0; i < nsetf; i++) sf_clamp(i);
    p.n_fft = (int)sf_num("ofdm.n_fft"); p.cp_ratio = sf_num("ofdm.cp_ratio");
    p.freq_lo = sf_num("ofdm.freq_lo"); p.freq_hi = sf_num("ofdm.freq_hi");
    p.pilot_spacing = (int)sf_num("ofdm.pilot_spacing"); p.chunk_bytes = (int)sf_num("ofdm.chunk_bytes");
    p.bits_per_bin = (int)sf_num("ofdm.max_bits_per_bin");
    if (p.n_fft == eng.par.n_fft && p.cp_ratio == eng.par.cp_ratio && p.freq_lo == eng.par.freq_lo &&
        p.freq_hi == eng.par.freq_hi && p.pilot_spacing == eng.par.pilot_spacing &&
        p.chunk_bytes == eng.par.chunk_bytes && p.bits_per_bin == eng.par.bits_per_bin) return;
    rc = rk_reopen(&eng, &p);
    if (rc == 0) {
        sprintf(s, "OFDM applied: n_fft %d, %g-%g Hz, %d data carriers, %d B max payload",
                p.n_fft, p.freq_lo, p.freq_hi, eng.n_bins, eng.cap_bytes);
        last_lock = 0; lastevm = 1.0; lasttext[0] = 0;
    } else {
        sprintf(s, "OFDM settings rejected (rc=%d): kept n_fft %d, %g-%g Hz", rc,
                eng.par.n_fft, eng.par.freq_lo, eng.par.freq_hi);
        sf_from_params(&eng.par);
    }
    logf1(s);
}

static void sf_init(void)
{
    int i;
    for (i = 0; SETF[i].key && i < MAXSETF; i++) { nsetf = i + 1; sf_default(i); }
}

/* split "a|b|c" */
static int split_choices(const char *s, char out[][24], int max)
{
    int n = 0, k = 0;
    for (; ; s++) {
        if (*s == '|' || *s == 0) {
            out[n][k] = 0; n++; k = 0;
            if (*s == 0 || n == max) break;
        } else if (k < 23) out[n][k++] = *s;
    }
    return n;
}

/* ======================= UDP data port ======================= */
static int udp_fd = -1;
static long udp_in, udp_out;
static struct sockaddr_in udp_dest;

/* ---- COM1 control console (NE0K_SERIAL=/dev/ttyS0): the modem's remote management protocol (the Qt app's
   engine/control.py, "ne0k-control 1"): one ASCII line per command, zero or more data lines, then exactly one
   "OK [detail]" or "ERR <why>".  A subset: HELP INFO STATUS SEND SENDWAIT WRITE WRITEHEX RTS READ READTEXT EVENTS
   LOG SECTIONS LIST GET SET QUIT.  Decoded messages are held for READ / READTEXT (and streamed after EVENTS 1). ---- */
#define CTL_VER "ne0k-nuklear-c89 1"
#define RXKEEP 4096
int plat_extra_fd = -1, plat_extra_fd2 = -1;                         /* plat_fb.c wakes on this too */
static int dat_fd = -1, dat_mode_rts;            /* the data port, below */
static long dat_tx, dat_rx;
static int ser_fd = -1;
static char ser_line[RK_MAX_MSG + 40];
static int ser_n;
static char ctl_tx[RK_MAX_MSG + 1];              /* the TX buffer: WRITE fills it, RTS 1 sends it */
static int ctl_txn, ctl_rts, ctl_events;
static unsigned char ctl_rx[RXKEEP];
static int ctl_rxn;
static long ser_in, ser_out, ctl_rx_dropped, ctl_tx_count, ctl_rx_count;

static void ser_puts(const char *s)
{
    if (ser_fd >= 0 && write(ser_fd, s, strlen(s)) < 0) { /* port gone: ignore */ }
}

static void ser_line_out(const char *s) { ser_puts(s); ser_puts("\r\n"); }

static void do_send(const char *m);

static void ser_open(const char *dev)
{
    struct termios t;
    char s[120];
    if (!dev || !*dev) return;
    ser_fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (ser_fd < 0) { sprintf(s, "serial port: cannot open %.60s", dev); logf1(s); return; }
    if (tcgetattr(ser_fd, &t) == 0) {
        t.c_iflag = 0; t.c_oflag = 0; t.c_lflag = 0; t.c_cflag &= ~(unsigned)(CSIZE | PARENB | CSTOPB); t.c_cflag |= CS8;
        t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0; cfsetispeed(&t, B115200); cfsetospeed(&t, B115200);
        t.c_cflag |= CLOCAL | CREAD;
        tcsetattr(ser_fd, TCSANOW, &t);
    }
    plat_extra_fd = ser_fd; serial_open = 1;
    sprintf(s, "control console on %.60s 115200 8N1 (ne0k-control)", dev); logf1(s);
    ser_line_out("OK ne0k-control 1 " CTL_VER);
}

static int hexv(int c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

static void ctl_tx_now(void)
{
    if (ctl_txn > 0) { ctl_tx[ctl_txn] = 0; ctl_tx_count += ctl_txn; ser_out++; do_send(ctl_tx); }
    ctl_txn = 0;
}

static void bench_serial(const char *s) { ser_line_out(s); }

static void ctl_cmd(char *line)
{
    char *rest, o[300];
    int i, n;
    while (*line == ' ') line++;
    rest = line;
    while (*rest && *rest != ' ') { if (*rest >= 'a' && *rest <= 'z') *rest -= 32; rest++; }
    if (*rest) *rest++ = 0;
    while (*rest == ' ') rest++;
    if (!*line) return;
    if (!strcmp(line, "QUIT")) { ser_line_out("OK bye"); }
    else if (!strcmp(line, "HELP")) {
        ser_line_out("RTS 0|1  STATUS  WRITE <text>  WRITEHEX <hex>  SEND <text>  SENDWAIT <text>  READ [n]  READTEXT [n]");
        ser_line_out("BENCH [fs lo hi nfft pilot]  EVENTS 0|1  SECTIONS  LIST [section]  GET section.key  SET section.key value  INFO  LOG [n]  HELP  QUIT");
        ser_line_out("OK");
    } else if (!strcmp(line, "STATUS")) {
        sprintf(o, "CTS 1"); ser_line_out(o); sprintf(o, "BUF %d/%d", ctl_txn, RK_MAX_MSG); ser_line_out(o); ser_line_out("OK");
    } else if (!strcmp(line, "RTS")) {
        int v = atoi(rest);
        if (v && !ctl_rts) ctl_tx_now();
        ctl_rts = v ? 1 : 0; ser_line_out("OK");
    } else if (!strcmp(line, "WRITE") || !strcmp(line, "WRITEHEX")) {
        int hex = line[5] == 'H', acc = 0, off = (int)strlen(rest);
        if (hex) {
            for (i = 0; i + 1 < off && ctl_txn < RK_MAX_MSG; i += 2) {
                int a = hexv(rest[i]), b = hexv(rest[i + 1]);
                if (a < 0 || b < 0) { ser_line_out("ERR bad hex"); return; }
                ctl_tx[ctl_txn++] = (char)(a * 16 + b); acc++;
            }
            off = off / 2;
        } else for (i = 0; i < off && ctl_txn < RK_MAX_MSG; i++) { ctl_tx[ctl_txn++] = rest[i]; acc++; }
        sprintf(o, "OK %d/%d", acc, off); ser_line_out(o);
    } else if (!strcmp(line, "SEND") || !strcmp(line, "SENDWAIT")) {
        n = (int)strlen(rest);
        if (n > RK_MAX_MSG) { ser_line_out("ERR text too long"); return; }
        memcpy(ctl_tx, rest, (size_t)n); ctl_txn = n;
        ctl_tx_now();                               /* the engine transfers synchronously, so SENDWAIT == SEND */
        ser_line_out(line[4] == 'W' ? "OK txdone" : "OK");
    } else if (!strcmp(line, "READ") || !strcmp(line, "READTEXT")) {
        int want = atoi(rest), txt = line[4] == 'T', take;
        char out[RXKEEP * 4 + 16], *q = out;
        take = want > 0 && want < ctl_rxn ? want : ctl_rxn;
        q += sprintf(q, txt ? "TEXT " : "DATA ");
        for (i = 0; i < take; i++) {
            unsigned c = ctl_rx[i];
            if (!txt) q += sprintf(q, "%02x", c);
            else if (c == '\\') q += sprintf(q, "\\\\");
            else if (c == '\n') q += sprintf(q, "\\n");
            else if (c == '\r') q += sprintf(q, "\\r");
            else if (c < 32 || c > 126) q += sprintf(q, "\\x%02x", c);
            else *q++ = (char)c;
        }
        *q = 0; ser_line_out(out);
        memmove(ctl_rx, ctl_rx + take, (size_t)(ctl_rxn - take)); ctl_rxn -= take;
        ser_line_out("OK");
    } else if (!strcmp(line, "EVENTS")) { ctl_events = atoi(rest) ? 1 : 0; ser_line_out("OK"); }
    else if (!strcmp(line, "SECTIONS")) {
        char seen[16][24]; int ns = 0, k;
        for (i = 0; i < nsetf; i++) {
            const char *d = strchr(SETF[i].key, '.'); int l = d ? (int)(d - SETF[i].key) : 0, dup = 0;
            if (!l || l > 23) continue;
            for (k = 0; k < ns; k++) if (!strncmp(seen[k], SETF[i].key, (size_t)l) && !seen[k][l]) dup = 1;
            if (!dup && ns < 16) { memcpy(seen[ns], SETF[i].key, (size_t)l); seen[ns][l] = 0; ns++; ser_line_out(seen[ns - 1]); }
        }
        ser_line_out("OK");
    } else if (!strcmp(line, "LIST")) {
        int l = (int)strlen(rest);
        for (i = 0; i < nsetf; i++) {
            if (l && (strncmp(SETF[i].key, rest, (size_t)l) || SETF[i].key[l] != '.')) continue;
            sprintf(o, "%s=%s\tapply=%s", SETF[i].key, setv[i], is_live(i) ? "live" : "restart"); ser_line_out(o);
        }
        ser_line_out("OK");
    } else if (!strcmp(line, "GET")) {
        i = sf_find(rest);
        if (i < 0) { ser_line_out("ERR unknown setting"); return; }
        sprintf(o, "%s=%s", SETF[i].key, setv[i]); ser_line_out(o); ser_line_out("OK");
    } else if (!strcmp(line, "SET")) {
        char *v = strchr(rest, ' ');
        if (v) *v++ = 0;
        i = v ? sf_find(rest) : -1;
        if (i < 0) { ser_line_out(v ? "ERR unknown setting" : "ERR SET section.key value"); return; }
        strncpy(setv[i], v, SETLEN - 1); setv[i][SETLEN - 1] = 0;
        ser_line_out(is_live(i) ? "OK applied" : "OK next-start");
    } else if (!strcmp(line, "INFO")) {
        sprintf(o, "version=%s", CTL_VER); ser_line_out(o);
        sprintf(o, "status=%s", status); ser_line_out(o);
        sprintf(o, "modulation=%s", modsel == 0 ? "css" : modsel == 1 ? "ofdm" : "complex"); ser_line_out(o);
        sprintf(o, "snr_db=%.0f", eng.snr_db); ser_line_out(o);
        sprintf(o, "last_evm=%.3f", lastevm); ser_line_out(o);
        sprintf(o, "last_rx=%s", lasttext); ser_line_out(o);
        sprintf(o, "serial=%s", ser_fd >= 0 ? "ttyS0 open" : "closed"); ser_line_out(o);
        sprintf(o, "serial.tx_bytes=%ld", ctl_tx_count); ser_line_out(o);
        sprintf(o, "serial.rx_bytes=%ld", ctl_rx_count); ser_line_out(o);
        sprintf(o, "control.rx_buffered=%d", ctl_rxn); ser_line_out(o);
        sprintf(o, "control.rx_dropped=%ld", ctl_rx_dropped); ser_line_out(o);
        sprintf(o, "data=%s tx=%ld rx=%ld", dat_fd >= 0 ? (dat_mode_rts ? "open rts" : "open auto") : "closed", dat_tx, dat_rx); ser_line_out(o);
        sprintf(o, "udp=%s", udp_fd >= 0 ? "open" : "closed"); ser_line_out(o);
        ser_line_out("OK");
    } else if (!strcmp(line, "BENCH")) {
        double bfs = 22050.0, blo = 400.0, bhi = 3500.0;
        int bn = 0, bp = 0;
        sscanf(rest, "%lf %lf %lf %d %d", &bfs, &blo, &bhi, &bn, &bp);
        ser_line_out("running: probe, BAT generate, 10 s encode + decode (the console stalls until done)");
        rk_bench((int)bfs, blo, bhi, 25.0, 10.0, bn, bp, bench_serial);
        ser_line_out("OK");
    } else if (!strcmp(line, "LOG")) {
        int want = atoi(rest);
        if (want <= 0) want = 50;
        for (i = nlog > want ? nlog - want : 0; i < nlog; i++) ser_line_out(logbuf[i]);
        ser_line_out("OK");
    } else {
        sprintf(o, "ERR unknown command '%.40s' (HELP lists them)", line); ser_line_out(o);
    }
}

static void ser_poll(void)
{
    char c;
    if (ser_fd < 0) return;
    while (read(ser_fd, &c, 1) == 1) {
        if (c == '\r' || c == '\n') {
            if (ser_n > 0) { ser_line[ser_n] = 0; ser_n = 0; ser_in++; ctl_cmd(ser_line); }
        } else if (ser_n < (int)sizeof ser_line - 1) ser_line[ser_n++] = c;
    }
}

/* ---- data port (NE0K_DATA=/dev/ttyS1): the modem's virtual serial port, buffered and handshaken like the Qt app's
   SerialBridge: the host writes <= serial.buffer bytes, then triggers the send (serial.mode: rts = RTS rising edge,
   auto = buffer full or serial.idle_s of silence); CTS drops while the buffer is on the air; decoded messages come back as
   raw bytes.  The guest UART is the DTE end of a null modem: the host's RTS arrives on our CTS pin and our CTS leaves on our
   RTS pin.  A pty / named pipe has no modem lines (TIOCMGET fails): use auto there, as the null-modem tests do. ---- */
int plat_timeout_ms;                             /* plat_fb.c: wake after this long (0 = never) */
static int dat_rts_in, dat_size = 32, dat_n;
static double dat_idle_s = 2.0;
static char dat_buf[RK_MAX_MSG + 1];
static time_t dat_last;

static void dat_cts(int on)
{
    int bit = TIOCM_RTS;
    if (dat_fd < 0) return;
    if (ioctl(dat_fd, on ? TIOCMBIS : TIOCMBIC, &bit) < 0) { /* no modem lines (pty/pipe) */ }
}

static void dat_open(const char *dev)
{
    char s[140];
    struct termios t;
    const char *v;
    if (!dev || !*dev) return;
    dat_fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (dat_fd < 0) { sprintf(s, "data port: cannot open %.60s", dev); logf1(s); return; }
    if (tcgetattr(dat_fd, &t) == 0) {
        t.c_iflag = 0; t.c_oflag = 0; t.c_lflag = 0; t.c_cflag &= ~(unsigned)(CSIZE | PARENB | CSTOPB); t.c_cflag |= CS8 | CLOCAL | CREAD;
        t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0; cfsetispeed(&t, B115200); cfsetospeed(&t, B115200);
        tcsetattr(dat_fd, TCSANOW, &t);
    }
    if ((v = getenv("NE0K_DATA_BUF")) && atoi(v) > 0) dat_size = atoi(v) > RK_MAX_MSG ? RK_MAX_MSG : atoi(v);
    if ((v = getenv("NE0K_DATA_IDLE")) && atof(v) > 0.0) dat_idle_s = atof(v);
    dat_mode_rts = (v = getenv("NE0K_DATA_MODE")) != 0 && !strcmp(v, "rts");
    plat_extra_fd2 = dat_fd;
    dat_cts(1);
    sprintf(s, "data port on %.50s: mode %s, buffer %d, idle %.1f s", dev, dat_mode_rts ? "rts" : "auto", dat_size, dat_idle_s);
    logf1(s);
}

static void dat_send(void)
{
    if (dat_n <= 0) return;
    dat_buf[dat_n] = 0; dat_tx += dat_n; dat_n = 0;
    dat_cts(0);
    do_send(dat_buf);
    dat_cts(1);
}

static void dat_poll(void)
{
    int room, r, bits;
    if (dat_fd < 0) return;
    room = dat_size - dat_n;
    if (room > 0) {
        r = (int)read(dat_fd, dat_buf + dat_n, (size_t)room);
        if (r > 0) { dat_n += r; dat_last = time(0); }
    }
    if (dat_mode_rts) {
        if (ioctl(dat_fd, TIOCMGET, &bits) == 0) {
            int up = (bits & TIOCM_CTS) != 0;
            if (up && !dat_rts_in) dat_send();
            dat_rts_in = up;
        }
    } else if (dat_n >= dat_size || (dat_n > 0 && difftime(time(0), dat_last) >= dat_idle_s)) dat_send();
    plat_timeout_ms = (dat_n > 0 && !dat_mode_rts) ? 250 : 0;
}

static void dat_deliver(const char *p, int n)
{
    if (dat_fd < 0 || n <= 0) return;
    if (write(dat_fd, p, (size_t)n) > 0) dat_rx += n;
}

static void ser_deliver(const char *p, int n)
{
    int k;
    if (ser_fd < 0 || n <= 0) return;
    ctl_rx_count += n;
    for (k = 0; k < n; k++) { if (ctl_rxn < RXKEEP) ctl_rx[ctl_rxn++] = (unsigned char)p[k]; else ctl_rx_dropped++; }
    if (ctl_events) { char b[RK_MAX_MSG + 16]; sprintf(b, "RX %.*s", n, p); ser_line_out(b); }
}

static void udp_deliver(const char *p, int n)
{
    ser_deliver(p, n); dat_deliver(p, n);
    if (udp_fd < 0 || n <= 0) return;
    if (sendto(udp_fd, p, (size_t)n, 0, (struct sockaddr *)&udp_dest, sizeof udp_dest) == n) udp_out++;
}

static void udp_close(void)
{
    char s[100];
    if (udp_fd < 0) return;
    close(udp_fd); udp_fd = -1;
    sprintf(s, "udp port closed: %ld datagrams in, %ld out", udp_in, udp_out);
    logf1(s);
}

static int udp_open(void)
{
    struct sockaddr_in a;
    char s[160];
    int i;
    const char *lh = (i = sf_find("udp.listen_host")) >= 0 && setv[i][0] ? setv[i] : "127.0.0.1";
    const char *dh = (i = sf_find("udp.dest_host")) >= 0 && setv[i][0] ? setv[i] : "127.0.0.1";
    int lp = (int)sf_num("udp.listen_port"), dp = (int)sf_num("udp.dest_port");

    if (getenv("NE0K_UDP_LISTEN")) lh = getenv("NE0K_UDP_LISTEN");
    if (getenv("NE0K_UDP_DEST")) dh = getenv("NE0K_UDP_DEST");
    if (udp_fd >= 0) return 0;
    if (lp <= 0) lp = 5000;
    if (dp <= 0) dp = 5001;
    memset(&a, 0, sizeof a); a.sin_family = AF_INET; a.sin_port = htons((unsigned short)lp);
    memset(&udp_dest, 0, sizeof udp_dest); udp_dest.sin_family = AF_INET; udp_dest.sin_port = htons((unsigned short)dp);
    if (inet_pton(AF_INET, lh, &a.sin_addr) != 1 || inet_pton(AF_INET, dh, &udp_dest.sin_addr) != 1) {
        logf1("udp port: bad address (Settings > Broadcast)"); return -1;
    }
    udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd < 0 || bind(udp_fd, (struct sockaddr *)&a, sizeof a) != 0) {
        sprintf(s, "udp port: cannot bind %.40s:%d", lh, lp); logf1(s);
        if (udp_fd >= 0) close(udp_fd);
        udp_fd = -1; return -1;
    }
    udp_in = udp_out = 0;
    sprintf(s, "udp port open: udp://%.40s:%d -> modem -> udp://%.40s:%d", lh, lp, dh, dp);
    logf1(s);
    return 0;
}

/* ======================= engine actions ======================= */
static void do_send(const char *m);

static void udp_poll(void)   /* every waiting datagram is one message on the air */
{
    char d[RK_MAX_MSG + 1];
    long n;
    if (udp_fd < 0) return;
    for (;;) {
        fd_set r; struct timeval tv;
        FD_ZERO(&r); FD_SET(udp_fd, &r); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(udp_fd + 1, &r, 0, 0, &tv) <= 0) return;
        n = (long)recv(udp_fd, d, RK_MAX_MSG, 0);
        if (n <= 0) return;
        while (n > 0 && (d[n - 1] == '\n' || d[n - 1] == '\r')) n--;
        d[n] = 0;
        udp_in++;
        if (n > 0) do_send(d);
    }
}

static void do_send(const char *m)
{
    char s[120];
    int rc;
    if (modsel == 0) {
        long n = rk_css_burst(&eng);
        sprintf(s, "CSS TX burst: %ld samples (no CSS receiver in the demo)", n);
        logf1(s); event('T', "CSS chirp pair"); clock_s += eng.air_s;
        strcpy(status, "css tx");
        return;
    }
    if (modsel == 2) { logf1("complex (I/Q) PHY: not in the C89 demo"); strcpy(status, "n/a"); return; }
    if (linksel != 1) {
        sprintf(s, "link mode '%s' is labelled only; sending as P2P half duplex", LINKM[linksel]);
        logf1(s);
    }
    event('T', m);
    rc = rk_ofdm_transfer(&eng, m);
    clock_s += eng.air_s;
    lastevm = eng.info.evm;
    last_lock = (rc == 1);
    if (rc == 1) {
        strncpy(lasttext, (const char *)eng.rx_msg, RK_MAX_MSG); lasttext[RK_MAX_MSG] = 0;
        sprintf(s, "RX ok: %d B  EVM %.1f%%  errata %d  %.0f bit/s", eng.rx_len, eng.info.evm * 100.0, eng.info.errata, eng.net_bps);
        logf1(s); event('R', lasttext); strcpy(status, "link up");
        udp_deliver((const char *)eng.rx_msg, eng.rx_len);
    } else {
        sprintf(s, "RX lost at %.0f dB SNR (rc=%d)", eng.snr_db, rc);
        logf1(s); event('X', "frame lost"); strcpy(status, "frame lost");
    }
}

static void save_settings(void)
{
    FILE *f = fopen(plat_cfg_path(), "w");
    int i;
    if (!f) { logf1("cannot write the settings file"); return; }
    fprintf(f, "snr=%.0f\nmod=%d\nlink=%d\ntheme=%d\n", eng.snr_db, modsel, linksel, theme);
    for (i = 0; i < NROLE; i++)
        fprintf(f, "color.%s=%d,%d,%d\n", ROLE_K[i], THEMES[TH_CUSTOM].c[i][0], THEMES[TH_CUSTOM].c[i][1], THEMES[TH_CUSTOM].c[i][2]);
    for (i = 0; i < nsetf; i++) fprintf(f, "%s=%s\n", SETF[i].key, setv[i]);
    fclose(f); { char m[96]; sprintf(m, "settings saved: %.70s", plat_cfg_path()); logf1(m); }
}

static void open_settings(void)
{
    FILE *f = fopen(plat_cfg_path(), "r");
    char line[240], *eq;
    int i;
    if (!f) { logf1("no saved settings yet"); return; }
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "snr=", 4)) eng.snr_db = atof(line + 4);
        else if (!strncmp(line, "mod=", 4)) modsel = atoi(line + 4) % 3;
        else if (!strncmp(line, "link=", 5)) linksel = atoi(line + 5) % 7;
        else if (!strncmp(line, "theme=", 6)) { theme = atoi(line + 6); if (theme < 0 || theme >= NTHEME) theme = 0; }
        else if (!strncmp(line, "color.", 6) && (eq = strchr(line, '=')) != 0) {
            int r, g, b;
            *eq = 0;
            for (i = 0; i < NROLE; i++)
                if (!strcmp(line + 6, ROLE_K[i]) && sscanf(eq + 1, "%d,%d,%d", &r, &g, &b) == 3) {
                    THEMES[TH_CUSTOM].c[i][0] = (unsigned char)(r & 255); THEMES[TH_CUSTOM].c[i][1] = (unsigned char)(g & 255);
                    THEMES[TH_CUSTOM].c[i][2] = (unsigned char)(b & 255);
                }
        }
        else if ((eq = strchr(line, '=')) != 0) {
            *eq = 0;
            if ((i = sf_find(line)) >= 0) { strncpy(setv[i], eq + 1, SETLEN - 1); setv[i][SETLEN - 1] = 0; }
        }
    }
    fclose(f); { char m[96]; sprintf(m, "settings loaded: %.70s", plat_cfg_path()); logf1(m); }
    sf_apply();
}

static void open_dialog(int which, int page)
{
    if (which == 1) {
        memcpy(setbak, setv, sizeof setv); setpage = page;
        theme_bak = theme; memcpy(custom_bak, THEMES[TH_CUSTOM].c, sizeof custom_bak);
    }
    dlg = which;
    nk_window_set_focus(&ctx, which == 1 ? "dlg-settings" : "dlg-info");
}

/* ======================= drawing helpers ======================= */
static struct nk_color mix(struct nk_color a, struct nk_color b, int t)   /* t 0..255 */
{
    return nk_rgb(a.r + (b.r - a.r) * t / 255, a.g + (b.g - a.g) * t / 255, a.b + (b.b - a.b) * t / 255);
}

/* profile ramp: background -> ramp low -> ramp high -> white, rising in brightness */
static struct nk_color heat(int v)
{
    if (v < 128) return mix(C_BG, C_HEAT1, v * 2);           /* noise stays dark */
    if (v < 200) return mix(C_HEAT1, C_HEAT2, (v - 128) * 255 / 72);
    return mix(C_HEAT2, nk_rgb(255, 255, 255), (v - 200) * 255 / 55);
}

static struct nk_color bat_color(int bits)
{
    if (bits <= 0) return C_DIM;
    return heat(110 + (bits > 6 ? 6 : bits) * 24);
}

static struct nk_color tcol(int k) { const unsigned char *c = THEMES[theme].c[k]; return nk_rgb(c[0], c[1], c[2]); }

/* the current profile into the Nuklear style table (cheap: done every frame) */
static void apply_theme(void)
{
    struct nk_color tbl[NK_COLOR_COUNT];
    struct nk_color hov, sel;
    C_BG = tcol(RL_BG); C_FIELD = tcol(RL_FIELD); C_TXT = tcol(RL_TXT); C_DIM = tcol(RL_DIM);
    C_ACC = tcol(RL_ACC); C_OK = tcol(RL_OK); C_BAD = tcol(RL_BAD); C_EDGE = tcol(RL_EDGE);
    C_HEAT1 = tcol(RL_HEAT1); C_HEAT2 = tcol(RL_HEAT2);
    hov = mix(C_FIELD, C_TXT, 60); sel = mix(C_FIELD, C_TXT, 35);
    tbl[NK_COLOR_TEXT] = C_TXT;            tbl[NK_COLOR_WINDOW] = C_BG;
    tbl[NK_COLOR_HEADER] = sel;            tbl[NK_COLOR_BORDER] = C_EDGE;
    tbl[NK_COLOR_BUTTON] = C_FIELD;        tbl[NK_COLOR_BUTTON_HOVER] = hov;
    tbl[NK_COLOR_BUTTON_ACTIVE] = C_ACC;
    tbl[NK_COLOR_TOGGLE] = C_FIELD;        tbl[NK_COLOR_TOGGLE_HOVER] = hov;
    tbl[NK_COLOR_TOGGLE_CURSOR] = C_ACC;
    tbl[NK_COLOR_SELECT] = C_BG;           tbl[NK_COLOR_SELECT_ACTIVE] = C_ACC;
    tbl[NK_COLOR_SLIDER] = sel;            tbl[NK_COLOR_SLIDER_CURSOR] = C_ACC;
    tbl[NK_COLOR_SLIDER_CURSOR_HOVER] = C_TXT; tbl[NK_COLOR_SLIDER_CURSOR_ACTIVE] = C_TXT;
    tbl[NK_COLOR_PROPERTY] = C_FIELD;      tbl[NK_COLOR_EDIT] = C_FIELD;
    tbl[NK_COLOR_EDIT_CURSOR] = C_TXT;     tbl[NK_COLOR_COMBO] = C_FIELD;
    tbl[NK_COLOR_CHART] = C_FIELD;         tbl[NK_COLOR_CHART_COLOR] = C_ACC;
    tbl[NK_COLOR_CHART_COLOR_HIGHLIGHT] = C_OK;
    tbl[NK_COLOR_SCROLLBAR] = C_FIELD;     tbl[NK_COLOR_SCROLLBAR_CURSOR] = C_DIM;
    tbl[NK_COLOR_SCROLLBAR_CURSOR_HOVER] = C_TXT; tbl[NK_COLOR_SCROLLBAR_CURSOR_ACTIVE] = C_ACC;
    tbl[NK_COLOR_TAB_HEADER] = sel;
    tbl[NK_COLOR_KNOB] = C_FIELD;          tbl[NK_COLOR_KNOB_CURSOR] = C_ACC;
    tbl[NK_COLOR_KNOB_CURSOR_HOVER] = C_TXT; tbl[NK_COLOR_KNOB_CURSOR_ACTIVE] = C_TXT;
    nk_style_from_table(&ctx, tbl);
    /* text on an accent fill is drawn in the background colour (black on white in Mono) */
    ctx.style.button.text_active = C_BG;
    ctx.style.selectable.text_normal_active = C_BG;
    ctx.style.selectable.text_hover_active = C_BG;
    ctx.style.selectable.text_pressed_active = C_BG;
    ctx.style.selectable.hover_active = nk_style_item_color(C_ACC);
    ctx.style.checkbox.border = 1.0f; ctx.style.checkbox.border_color = C_EDGE;
    ctx.style.option.border = 1.0f;   ctx.style.option.border_color = C_EDGE;
    ctx.style.progress.border = 1.0f; ctx.style.progress.border_color = C_EDGE;
    ctx.style.progress.normal = nk_style_item_color(C_FIELD); ctx.style.progress.hover = nk_style_item_color(C_FIELD);
    ctx.style.progress.cursor_normal = nk_style_item_color(C_ACC); ctx.style.progress.cursor_hover = nk_style_item_color(C_ACC);
    ctx.style.window.border_color = C_EDGE;
    ctx.style.window.group_border_color = C_EDGE;
    ctx.style.window.popup_border_color = C_EDGE;
    ctx.style.window.combo_border_color = C_EDGE;
    ctx.style.window.contextual_border_color = C_EDGE;
    ctx.style.window.menu_border_color = C_EDGE;
    ctx.style.window.padding = nk_vec2(6, 3);
    ctx.style.window.group_padding = nk_vec2(4, 2);
    ctx.style.window.spacing = nk_vec2(4, 3);
}

/* quick profile slider: one notch per profile.  Nuklear's slider only drags its knob, so a press
 * (or drag) anywhere on the bar also jumps to the nearest notch. */
static void theme_slider(int live)
{
    int t = theme;
    struct nk_rect b = nk_widget_bounds(&ctx);
    reg("theme-slider");
    nk_slider_int(&ctx, 0, &t, NTHEME - 1, 1);
    if (live && b.w > 1.0f && nk_input_is_mouse_down(&ctx.input, NK_BUTTON_LEFT) &&
        nk_input_has_mouse_click_down_in_rect(&ctx.input, NK_BUTTON_LEFT, b, nk_true)) {
        float f = (ctx.input.mouse.pos.x - b.x) / b.w;
        t = (int)(f * (float)(NTHEME - 1) + 0.5f);
        if (t < 0) t = 0;
        if (t > NTHEME - 1) t = NTHEME - 1;
    }
    theme = t;
}

static void text_at(struct nk_command_buffer *cv, float x, float y, struct nk_color col, const char *s)
{
    struct nk_rect r;
    r.x = x; r.y = y; r.w = (float)strlen(s) * 8.0f + 4.0f; r.h = nkfont.height;
    nk_draw_text(cv, r, s, (int)strlen(s), &nkfont, nk_rgba(0, 0, 0, 0), col);
}

static void plot_spectro(struct nk_rect b)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    int c, r, cols = eng.spec_cols, rows, x0, x1, y0, y1, px, py, pw, ph, lo, hi;
    char s[80];

    nk_fill_rect(cv, b, 0, C_BG);
    nk_stroke_rect(cv, b, 0, 1, C_EDGE);
    if (cols == 0) { text_at(cv, b.x + 10, b.y + 10, C_DIM, "no capture yet: press Test loopback, or send datagrams to the UDP port"); return; }
    rows = spec_maxhz * RK_SPEC_ROWS / 6000;
    if (rows < 4) rows = 4;
    if (rows > RK_SPEC_ROWS) rows = RK_SPEC_ROWS;
    px = (int)b.x + 36; py = (int)b.y + 4; pw = (int)b.w - 42; ph = (int)b.h - 22;
    lo = spec_floor * 255 / 100; hi = spec_ceil * 255 / 100; if (hi <= lo) hi = lo + 1;
    for (c = 0; c < cols; c++) {
        x0 = px + c * pw / cols; x1 = px + (c + 1) * pw / cols;
        for (r = 0; r < rows; r++) {
            int v = ((int)eng.spec[c][r] - lo) * 255 / (hi - lo);
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            y1 = py + ph - r * ph / rows; y0 = py + ph - (r + 1) * ph / rows;
            nk_fill_rect(cv, nk_rect((float)x0, (float)y0, (float)(x1 - x0), (float)(y1 - y0)), 0, heat(v));
        }
    }
    for (r = 0; r <= 6; r += 2) {
        if (r * 1000 > spec_maxhz) break;
        sprintf(s, "%dk", r);
        text_at(cv, b.x + 4, (float)(py + ph - r * ph * 1000 / spec_maxhz) - 12.0f, C_DIM, s);
    }
    if (overlay && eng.rx_ok) {
        int hop = (int)((eng.n_ch - 512) / (RK_SPEC_COLS - 1));
        int fc = hop > 0 ? eng.info.first_start / hop : 0;
        nk_stroke_line(cv, (float)(px + fc * pw / cols), (float)py, (float)(px + fc * pw / cols), (float)(py + ph), 1, C_OK);
        text_at(cv, (float)(px + fc * pw / cols + 4), (float)py, C_OK, "RX frame");
    }
    sprintf(s, "fs %d Hz  %ld samples  %.2f s", eng.fs, eng.n_ch, eng.air_s);
    text_at(cv, (float)px, b.y + b.h - 16.0f, C_DIM, s);
}

static void plot_pianoroll(struct nk_rect b)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    static const char lane_k[3] = { 'T', 'R', 'X' };
    static const char *lane_n[3] = { "TX", "RX", "ERR" };
    int i, k;
    double t1 = follow ? clock_s + 0.5 : (double)ev_window, t0 = t1 - ev_window;
    float lh = b.h / 3.0f;

    nk_fill_rect(cv, b, 0, C_FIELD);
    nk_stroke_rect(cv, b, 0, 1, C_EDGE);
    for (k = 0; k < 3; k++) {
        nk_stroke_line(cv, b.x, b.y + lh * (float)(k + 1), b.x + b.w, b.y + lh * (float)(k + 1), 1, C_DIM);
        text_at(cv, b.x + 4, b.y + lh * (float)k + 4, C_DIM, lane_n[k]);
    }
    for (i = 0; i < nev; i++) {
        if (evt[i] < t0 || evt[i] > t1) continue;
        for (k = 0; k < 3; k++) if (evk[i] == lane_k[k]) {
            float x = b.x + 36.0f + (float)((evt[i] - t0) / (t1 - t0)) * (b.w - 44.0f);
            float y0 = b.y + lh * (float)k + 6, h = lh - 12;
            if (k == 2) {             /* ERR: outlined box with a cross, readable without hue */
                nk_stroke_rect(cv, nk_rect(x - 4, y0, 9, h), 0, 1, C_BAD);
                nk_stroke_line(cv, x - 4, y0, x + 4, y0 + h, 1, C_BAD);
                nk_stroke_line(cv, x + 4, y0, x - 4, y0 + h, 1, C_BAD);
            } else nk_fill_rect(cv, nk_rect(x - 2, y0, 5, h), 0, k == 1 ? C_OK : C_ACC);
        }
    }
    if (nev == 0) text_at(cv, b.x + 60, b.y + 4, C_DIM, "no events yet (TX / RX / ERR)");
}

static void plot_bat(struct nk_rect b)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    int i, n = eng.n_bins;
    float bw, bh;
    char s[100];

    nk_fill_rect(cv, b, 0, C_FIELD);
    nk_stroke_rect(cv, b, 0, 1, C_EDGE);
    sprintf(s, "bits per data carrier: %d carriers, %d bit/symbol (fixed table in the demo)", n, n * eng.bits_per_bin);
    text_at(cv, b.x + 8, b.y + 6, C_ACC, s);
    if (n <= 0) return;
    bw = (b.w - 20.0f) / (float)n;
    for (i = 0; i < n; i++) {
        bh = (float)eng.bat[i] * (b.h - 60.0f) / 6.0f;
        nk_fill_rect(cv, nk_rect(b.x + 10.0f + bw * (float)i, b.y + b.h - 24.0f - bh, bw > 2.0f ? bw - 1.0f : bw, bh), 0, bat_color(eng.bat[i]));
    }
    text_at(cv, b.x + 10, b.y + b.h - 20.0f, C_DIM, "carrier index ->");
}

/* ======================= UI ======================= */
static void kv(const char *name, const char *k, const char *v)
{
    static const float rat[2] = { 0.42f, 0.58f };
    nk_layout_row(&ctx, NK_DYNAMIC, 18, 2, rat);
    nk_label_colored(&ctx, k, NK_TEXT_LEFT, C_DIM);
    reg(name);
    nk_label(&ctx, v, NK_TEXT_LEFT);
}

static void ui_menu(unsigned fl)
{
    char s[80];
    if (nk_begin(&ctx, "bar-menu", nk_rect(0, 0, (float)ww, MENU_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        int i;
        nk_menubar_begin(&ctx);
        nk_layout_row_begin(&ctx, NK_STATIC, 22, 5);
        nk_layout_row_push(&ctx, 50);
        if (nk_menu_begin_label(&ctx, "File", NK_TEXT_LEFT, nk_vec2(200, 100))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            if (nk_menu_item_label(&ctx, "Open Settings...      Ctrl+O", NK_TEXT_LEFT)) open_settings();
            if (nk_menu_item_label(&ctx, "Save Settings...      Ctrl+S", NK_TEXT_LEFT)) save_settings();
            if (nk_menu_item_label(&ctx, "Exit                  Ctrl+Q", NK_TEXT_LEFT)) quit = 1;
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 50);
        if (nk_menu_begin_label(&ctx, "Edit", NK_TEXT_LEFT, nk_vec2(200, 70))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            if (nk_menu_item_label(&ctx, "Copy status          Ctrl+C", NK_TEXT_LEFT)) logf1(status);
            if (nk_menu_item_label(&ctx, "Send ID now          Ctrl+I", NK_TEXT_LEFT)) do_send("DE NE0K");
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 70);
        if (nk_menu_begin_label(&ctx, "Settings", NK_TEXT_LEFT, nk_vec2(200, NPAGE * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            for (i = 0; i < NPAGE; i++) {
                sprintf(s, "%s...", SET_T[i]);
                if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) open_dialog(1, i);
            }
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 50);
        if (nk_menu_begin_label(&ctx, "View", NK_TEXT_LEFT, nk_vec2(280, 10 * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            sprintf(s, "[%c] I/O", show_io ? 'x' : ' ');
            if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) show_io = !show_io;
            sprintf(s, "[%c] Event overlay on spectrograph", overlay ? 'x' : ' ');
            if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) overlay = !overlay;
            if (nk_menu_item_label(&ctx, "Clear events", NK_TEXT_LEFT)) nev = 0;
            for (i = 0; i < 4; i++) {
                sprintf(s, "(%c) %s", tab == i ? '*' : ' ', TABN[i]);
                if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) tab = i;
            }
            if (nk_menu_item_label(&ctx, "Reset layout", NK_TEXT_LEFT)) { tab = 0; show_io = 1; dlg = 0; }
            if (nk_menu_item_label(&ctx, "Inspect UI names     Ctrl+Shift+I", NK_TEXT_LEFT)) open_dialog(4, 0);
            if (nk_menu_item_label(&ctx, "Setting help         Ctrl+Shift+H", NK_TEXT_LEFT)) logf1("setting help: not in the C89 demo (see Settings pages)");
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 50);
        if (nk_menu_begin_label(&ctx, "Help", NK_TEXT_LEFT, nk_vec2(240, 4 * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            if (nk_menu_item_label(&ctx, "C library inventory", NK_TEXT_LEFT)) open_dialog(3, 0);
            if (nk_menu_item_label(&ctx, "Open capture folder", NK_TEXT_LEFT)) logf1("capture folder: not in the C89 demo (no capture files)");
            if (nk_menu_item_label(&ctx, "Save diagnostic bundle...", NK_TEXT_LEFT)) logf1("diagnostic bundle: not in the C89 demo");
            if (nk_menu_item_label(&ctx, "About NE0K Modem", NK_TEXT_LEFT)) open_dialog(2, 0);
            nk_menu_end(&ctx);
        }
        nk_layout_row_end(&ctx);
        nk_menubar_end(&ctx);
    }
    nk_end(&ctx);
}

static void ui_status(unsigned fl)
{
    static const float rat[7] = { 0.095f, 0.2f, 0.085f, 0.225f, 0.07f, 0.12f, 0.2f };
    char s[100];
    int sel, snr;
    if (nk_begin(&ctx, "bar-status", nk_rect(0, MENU_H, (float)ww, STAT_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 7, rat);
        nk_label_colored(&ctx, "Modulation", NK_TEXT_LEFT, C_DIM);
        reg("mod-combo");
        sel = nk_combo(&ctx, MODS, 3, modsel, 22, nk_vec2(200, 90));
        if (sel != modsel) { modsel = sel; sprintf(s, "modulation: %s", MODS[sel]); logf1(s); }
        nk_label_colored(&ctx, "Link mode", NK_TEXT_LEFT, C_DIM);
        reg("linkmode-combo");
        sel = nk_combo(&ctx, LINKM, 7, linksel, 22, nk_vec2(240, 170));
        if (sel != linksel) { linksel = sel; sprintf(s, "link mode: %s", LINKM[sel]); logf1(s); }
        nk_label_colored(&ctx, "SNR dB", NK_TEXT_LEFT, C_DIM);
        snr = (int)eng.snr_db;
        reg("snr-slider");
        snr = nk_slide_int(&ctx, -5, snr, 50, 1);
        eng.snr_db = (double)snr;
        sprintf(s, "%d  %.60s", snr, status);
        nk_label_colored(&ctx, s, NK_TEXT_LEFT, power ? C_OK : C_DIM);
    }
    nk_end(&ctx);
}

static void ui_io(int top, int ph, unsigned fl)
{
    char s[100];
    int sel;
    if (nk_begin(&ctx, "dock-io", nk_rect(0, (float)top, DOCK_W, (float)ph), NK_WINDOW_BORDER | fl)) {
        static const float rat2[2] = { 0.16f, 0.84f };
        nk_size lvl;

        nk_layout_row_dynamic(&ctx, 84, 1);
        if (nk_group_begin(&ctx, "I/O Type", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            reg("io_type");
            sel = nk_combo(&ctx, IOT, 3, iotsel, 22, nk_vec2(220, 80));
            if (sel != iotsel) { iotsel = sel; sprintf(s, "I/O type: %s", IOT[sel]); logf1(s); }
            nk_layout_row_dynamic(&ctx, 18, 1);
            sprintf(s, "%.14s, %.18s", MODS[modsel], LINKM[linksel]);
            reg("mode"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_DIM);
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 192, 1);
        if (nk_group_begin(&ctx, "Audio I/O", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            nk_layout_row(&ctx, NK_DYNAMIC, 22, 2, rat2);
            nk_label_colored(&ctx, "RX", NK_TEXT_LEFT, C_DIM);
            reg("rx");
            nk_label(&ctx, "loop:a  (loopback)", NK_TEXT_LEFT);
            nk_label_colored(&ctx, "TX", NK_TEXT_LEFT, C_DIM);
            reg("tx");
            nk_label(&ctx, "loop:a  (loopback)", NK_TEXT_LEFT);
            nk_layout_row_dynamic(&ctx, 24, 2);
            reg("refresh_btn");
            if (nk_button_label(&ctx, "Refresh")) logf1("devices refreshed: loopback rx, loopback tx");
            reg("open_btn");
            if (nk_button_label(&ctx, audio_open ? "Close audio" : "Open audio")) { audio_open = !audio_open; logf1(audio_open ? "audio opened (loopback)" : "audio closed"); }
            reg("power_btn");
            if (nk_button_label(&ctx, power ? "Stop modem" : "Start modem")) { power = !power; strcpy(status, power ? "modem started" : "idle"); logf1(power ? "modem started" : "modem stopped"); }
            reg("test_btn");
            if (nk_button_label(&ctx, "Test loopback")) do_send("ne0k C89 loopback test 0123456789");
            nk_layout_row_dynamic(&ctx, 18, 1);
            lvl = eng.n_ch ? (nk_size)(eng.peak_db < -60.0 ? 0 : (eng.peak_db + 60.0) * 100.0 / 60.0) : 0;
            reg("peak");
            nk_progress(&ctx, &lvl, 100, nk_false);
            nk_layout_row_dynamic(&ctx, 18, 3);
            sprintf(s, "%.0f dBFS", eng.peak_db); if (eng.n_ch == 0) strcpy(s, "-- dBFS");
            reg("peak_lbl"); nk_label(&ctx, s, NK_TEXT_LEFT);
            sprintf(s, "clip %d", eng.clips);
            reg("clip_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, eng.clips ? C_BAD : C_DIM);
            reg("tx_lbl"); nk_label_colored(&ctx, "TX", NK_TEXT_LEFT, last_lock && power ? C_OK : C_DIM);
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 192, 1);
        if (nk_group_begin(&ctx, "Link Info", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            kv("rx_rate", "RX Linkrate", "-");
            sprintf(s, "%.0f bit/s", eng.net_bps); kv("rx_bitrate", "RX Bitrate", eng.rx_ok ? s : "-");
            kv("tx_rate", "TX Linkrate", "-");
            sprintf(s, "%d msgs", eng.tx_msgs); kv("tx_bitrate", "TX Bitrate", s);
            sprintf(s, "%.0f %%", 100.0 * (double)(OFDM_DX_HDR + eng.cfg.ecc_bytes) / (double)(eng.cfg.chunk_bytes + eng.cfg.ecc_bytes)); kv("overhead", "% Overhead", s);
            sprintf(s, "EVM %.1f%%  errata %d", lastevm * 100.0, eng.info.errata); kv("detail", "Detail", eng.n_ch ? s : "-");
            sprintf(s, "%d lost", eng.retries); kv("link_retries", "Retries", s);
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 186, 1);
        if (nk_group_begin(&ctx, "Serial uart info", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            kv("uart_state", "Port", serial_open ? "open (virtual)" : "closed");
            kv("uart_mode", "Mode", serial_open ? "8N1 (label only)" : "-");
            kv("uart_buf", "Buffer", "-");
            sprintf(s, "%d B", eng.rx_len); kv("uart_rx", "RX", s);
            kv("uart_tx", "TX", "-");
            sprintf(s, "%d / 0", eng.retries); kv("retries", "Retries / fails", s);
            nk_layout_row_dynamic(&ctx, 24, 1);
            reg("port_btn");
            if (nk_button_label(&ctx, serial_open ? "Close serial port" : "Open virtual serial port")) {
                serial_open = !serial_open; logf1(serial_open ? "virtual serial port opened (label only in demo)" : "serial closed");
            }
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 162, 1);
        if (nk_group_begin(&ctx, "UDP port", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            int lp = (int)sf_num("udp.listen_port"), dp = (int)sf_num("udp.dest_port");
            kv("udp_state", "Port", udp_fd >= 0 ? "open" : "closed");
            sprintf(s, "udp :%d", lp); kv("udp_in_addr", "Data in", s);
            sprintf(s, "udp :%d", dp); kv("udp_out_addr", "RX out", s);
            sprintf(s, "%ld in / %ld out", udp_in, udp_out); kv("udp_count", "Datagrams", s);
            nk_layout_row_dynamic(&ctx, 24, 1);
            reg("udp_btn");
            if (nk_button_label(&ctx, udp_fd >= 0 ? "Close UDP port" : "Open UDP port")) { if (udp_fd >= 0) udp_close(); else udp_open(); }
            nk_group_end(&ctx);
        }
    }
    nk_end(&ctx);
}

static void tab_button(int i)
{
    int on = (tab == i);
    reg(TABO[i]);
    if (on) nk_style_push_style_item(&ctx, &ctx.style.button.normal, nk_style_item_color(C_ACC));
    if (on) nk_style_push_style_item(&ctx, &ctx.style.button.hover, nk_style_item_color(C_ACC));
    if (on) nk_style_push_style_item(&ctx, &ctx.style.button.active, nk_style_item_color(C_ACC));
    if (on) { nk_style_push_color(&ctx, &ctx.style.button.text_normal, C_BG); nk_style_push_color(&ctx, &ctx.style.button.text_hover, C_BG); }
    if (nk_button_label(&ctx, TABN[i])) tab = i;
    if (on) { nk_style_pop_color(&ctx); nk_style_pop_color(&ctx); }
    if (on) { nk_style_pop_style_item(&ctx); nk_style_pop_style_item(&ctx); nk_style_pop_style_item(&ctx); }
}

static void ui_center(int x, int top, int pw, int ph, unsigned fl)
{
    char s[120];
    int i;
    float plot_h;

    if (!nk_begin(&ctx, "dock-center", nk_rect((float)x, (float)top, (float)pw, (float)ph), NK_WINDOW_BORDER | NK_WINDOW_NO_SCROLLBAR | fl)) { nk_end(&ctx); return; }
    nk_layout_row_dynamic(&ctx, 26, 4);
    for (i = 0; i < 4; i++) tab_button(i);

    plot_h = (float)ph - 8.0f - 26.0f - 26.0f - 22.0f - 6.0f * 4.0f + 14.0f;
    if (plot_h < 60.0f) plot_h = 60.0f;

    if (tab == 0) {                      /* SpectroView: floor / ceil / max Hz / overlay */
        static const float rat[8] = { 0.10f, 0.15f, 0.10f, 0.15f, 0.10f, 0.15f, 0.25f, 0.0f };
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 7, rat);
        nk_label_colored(&ctx, "floor %", NK_TEXT_LEFT, C_DIM);
        reg("floor"); nk_property_int(&ctx, "#", 0, &spec_floor, 90, 5, 1.0f);
        nk_label_colored(&ctx, "ceil %", NK_TEXT_LEFT, C_DIM);
        reg("ceil"); nk_property_int(&ctx, "#", 10, &spec_ceil, 100, 5, 1.0f);
        nk_label_colored(&ctx, "max Hz", NK_TEXT_LEFT, C_DIM);
        reg("maxhz"); nk_property_int(&ctx, "#", 500, &spec_maxhz, 6000, 500, 10.0f);
        reg("overlay"); nk_checkbox_label(&ctx, "Event overlay", &overlay);
        nk_layout_row_dynamic(&ctx, plot_h, 1);
        { struct nk_rect b; reg("spectro"); if (nk_widget(&b, &ctx)) plot_spectro(b); }
    } else if (tab == 1) {               /* PianoRoll */
        static const float rat[4] = { 0.12f, 0.2f, 0.25f, 0.43f };
        int nt = 0, nr = 0, nx = 0;
        for (i = 0; i < nev; i++) { if (evk[i] == 'T') nt++; else if (evk[i] == 'R') nr++; else nx++; }
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 4, rat);
        nk_label_colored(&ctx, "window", NK_TEXT_LEFT, C_DIM);
        reg("window"); nk_property_int(&ctx, "s", 5, &ev_window, 3600, 5, 1.0f);
        reg("follow"); nk_checkbox_label(&ctx, "Follow live", &follow);
        nk_label_colored(&ctx, "TX, RX filled   ERR outlined X", NK_TEXT_LEFT, C_DIM);
        nk_layout_row_dynamic(&ctx, plot_h - 24.0f, 1);
        { struct nk_rect b; reg("plot"); if (nk_widget(&b, &ctx)) plot_pianoroll(b); }
        sprintf(s, "TX: %d   RX: %d   ERR: %d", nt, nr, nx);
        nk_layout_row_dynamic(&ctx, 20, 1);
        reg("summary"); nk_label(&ctx, s, NK_TEXT_LEFT);
    } else if (tab == 2) {               /* ProbePanel (BAT) */
        static const int lb[6] = { 0, 1, 2, 3, 4, 6 };
        static const char *ln[6] = { "off", "BPSK", "QPSK", "8-PSK", "16-QAM", "64-QAM" };
        static const float lr[12] = { .03f, .137f, .03f, .137f, .03f, .137f, .03f, .137f, .03f, .137f, .03f, .137f };
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 12, lr);
        reg("legend");
        for (i = 0; i < 6; i++) {         /* swatch + plain text: the label stays readable in every profile */
            struct nk_rect b;
            if (nk_widget(&b, &ctx)) {
                struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
                b.y += 4; b.h -= 8; b.w = b.h;
                nk_fill_rect(cv, b, 0, bat_color(lb[i])); nk_stroke_rect(cv, b, 0, 1, C_EDGE);
            }
            nk_label(&ctx, ln[i], NK_TEXT_LEFT);
        }
        nk_layout_row_dynamic(&ctx, plot_h - 24.0f, 1);
        { struct nk_rect b; reg("bat"); if (nk_widget(&b, &ctx)) plot_bat(b); }
        nk_layout_row_dynamic(&ctx, 20, 1);
        reg("hint"); nk_label_colored(&ctx, "The demo uses one fixed BAT; the Qt app fills this in from the on-air probe.", NK_TEXT_LEFT, C_DIM);
    } else {                             /* LogView */
        nk_layout_row_dynamic(&ctx, plot_h + 22.0f, 1);
        if (log_dirty) { nk_group_set_scroll(&ctx, "logview", 0, 100000); log_dirty = 0; }
        reg("logview");
        if (nk_group_begin(&ctx, "logview", NK_WINDOW_BORDER)) {
            nk_layout_row_dynamic(&ctx, 16, 1);
            for (i = 0; i < nlog; i++) nk_label(&ctx, logbuf[i], NK_TEXT_LEFT);
            nk_group_end(&ctx);
        }
    }
    nk_layout_row_dynamic(&ctx, 20, 1);
    sprintf(s, "last RX: %.100s", lasttext[0] ? lasttext : "-");
    nk_label_colored(&ctx, s, NK_TEXT_LEFT, lasttext[0] ? C_OK : C_DIM);
    nk_end(&ctx);
}

static void ui_bar(unsigned fl)
{
    static const float rat[6] = { 0.16f, 0.22f, 0.13f, 0.09f, 0.15f, 0.25f };
    char s[100];
    nk_size al;
    if (nk_begin(&ctx, "bar-pll", nk_rect(0, (float)(wh - BAR_H), (float)ww, BAR_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        nk_layout_row(&ctx, NK_DYNAMIC, 20, 6, rat);
        sprintf(s, "PLL: %s", !eng.n_ch ? "audio closed" : last_lock ? "LOCKED" : "no lock");
        reg("state"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, last_lock ? C_OK : C_DIM);
        if (eng.n_ch && last_lock) sprintf(s, "time to acquire: %.2f s", (double)eng.info.first_start / (double)eng.fs);
        else strcpy(s, "time to acquire: -");
        reg("timing"); nk_label(&ctx, s, NK_TEXT_LEFT);
        al = eng.n_ch && last_lock ? (nk_size)((1.0 - (lastevm > 1.0 ? 1.0 : lastevm)) * 100.0) : 0;
        reg("align"); nk_progress(&ctx, &al, 100, nk_false);
        nk_label_colored(&ctx, "Colours", NK_TEXT_RIGHT, C_DIM);
        theme_slider(!dlg);
        reg("theme-name"); nk_label(&ctx, THEMES[theme].name, NK_TEXT_LEFT);
    }
    nk_end(&ctx);
}

/* widget for one settings field in the right-hand page */
static void ui_field(int i)
{
    char k = SETF[i].kind;
    int live = is_live(i);
    static const float rat[2] = { 0.52f, 0.48f };
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 2, rat);
    nk_label_colored(&ctx, SETF[i].label, NK_TEXT_LEFT, live ? C_TXT : C_DIM);
    reg(SETF[i].key);
    if (k == 'C') {
        char it[12][24];
        int n = split_choices(SETF[i].choices, it, 12), j;
        int h = n * 26 + 8; if (h > 200) h = 200;
        if (nk_combo_begin_label(&ctx, setv[i], nk_vec2(nk_widget_width(&ctx), (float)h))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            for (j = 0; j < n; j++)
                if (nk_combo_item_label(&ctx, it[j], NK_TEXT_LEFT)) sprintf(setv[i], "%.40s", it[j]);
            nk_combo_end(&ctx);
        }
    } else if (k == 'B') {
        nk_bool b = (setv[i][0] == 'T' || setv[i][0] == '1');
        if (nk_checkbox_label(&ctx, b ? "on" : "off", &b)) strcpy(setv[i], b ? "True" : "False");
    } else {
        nk_edit_string_zero_terminated(&ctx, NK_EDIT_FIELD, setv[i], SETLEN,
            k == 'I' ? nk_filter_decimal : k == 'F' ? nk_filter_float : nk_filter_default);
    }
}

/* Settings > Appearance: profile slider, preview, per-role RGB (editing forks the Custom slot) */
static void ui_look(void)
{
    static const float top[3] = { 0.22f, 0.40f, 0.38f };
    static const float row[5] = { 0.28f, 0.12f, 0.20f, 0.20f, 0.20f };
    int i, k;
    if (!nk_group_begin(&ctx, "look-page", NK_WINDOW_BORDER)) return;
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "Colour profile", NK_TEXT_LEFT, C_ACC);
    theme_slider(1);
    nk_label(&ctx, THEMES[theme].name, NK_TEXT_LEFT);
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, THEMES[theme].who, NK_TEXT_LEFT, C_DIM);
    nk_layout_row_dynamic(&ctx, 34, 1);
    {
        struct nk_rect b;
        reg("look-preview");
        if (nk_widget(&b, &ctx)) {   /* ramp (spectrogram + BAT), then the OK / ERR markers */
            struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
            float w = (b.w - 150.0f) / 32.0f;
            nk_fill_rect(cv, b, 0, C_FIELD);
            for (i = 0; i < 32; i++) nk_fill_rect(cv, nk_rect(b.x + 4 + w * (float)i, b.y + 4, w + 1, b.h - 8), 0, heat(i * 255 / 31));
            nk_fill_rect(cv, nk_rect(b.x + b.w - 136, b.y + 6, 6, b.h - 12), 0, C_ACC);
            text_at(cv, b.x + b.w - 126, b.y + 2, C_TXT, "TX");
            nk_fill_rect(cv, nk_rect(b.x + b.w - 96, b.y + 6, 6, b.h - 12), 0, C_OK);
            text_at(cv, b.x + b.w - 86, b.y + 2, C_TXT, "RX");
            nk_stroke_rect(cv, nk_rect(b.x + b.w - 56, b.y + 6, 10, b.h - 12), 0, 1, C_BAD);
            nk_stroke_line(cv, b.x + b.w - 56, b.y + 6, b.x + b.w - 46, b.y + b.h - 6, 1, C_BAD);
            nk_stroke_line(cv, b.x + b.w - 46, b.y + 6, b.x + b.w - 56, b.y + b.h - 6, 1, C_BAD);
            text_at(cv, b.x + b.w - 40, b.y + 2, C_TXT, "ERR");
            nk_stroke_rect(cv, b, 0, 1, C_EDGE);
        }
    }
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, theme == TH_CUSTOM ? "Custom colours (saved with File > Save Settings)"
                                              : "Editing a colour copies this profile into Custom", NK_TEXT_LEFT, C_DIM);
    for (i = 0; i < NROLE; i++) {
        struct nk_rect b;
        int v[3];
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 5, row);
        nk_label(&ctx, ROLE_N[i], NK_TEXT_LEFT);
        if (nk_widget(&b, &ctx)) {
            struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
            nk_fill_rect(cv, b, 0, tcol(i));
            nk_stroke_rect(cv, b, 0, 1, C_EDGE);
        }
        for (k = 0; k < 3; k++) {
            v[k] = THEMES[theme].c[i][k];
            nk_property_int(&ctx, k == 0 ? "#R" : k == 1 ? "#G" : "#B", 0, &v[k], 255, 5, 1.0f);
            if (v[k] != THEMES[theme].c[i][k]) {
                if (theme != TH_CUSTOM) { memcpy(THEMES[TH_CUSTOM].c, THEMES[theme].c, sizeof THEMES[0].c); theme = TH_CUSTOM; }
                THEMES[TH_CUSTOM].c[i][k] = (unsigned char)v[k];
            }
        }
    }
    nk_group_end(&ctx);
}

static void ui_settings(void)
{
    float dw = (float)ww - 40.0f, dh = (float)wh - 60.0f;
    static const float lr[2] = { 170.0f, 0.0f };
    int i;
    float rat[2];

    if (dw > 760.0f) dw = 760.0f;
    if (dh > 560.0f) dh = 560.0f;
    if (nk_begin_titled(&ctx, "dlg-settings", "Settings", nk_rect(((float)ww - dw) / 2.0f, 20, dw, dh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE | NK_WINDOW_NO_SCROLLBAR)) {
        rat[0] = lr[0]; rat[1] = dw - lr[0] - 40.0f;
        nk_layout_row(&ctx, NK_STATIC, dh - 100.0f, 2, rat);
        if (nk_group_begin(&ctx, "settings-tabs", NK_WINDOW_BORDER)) {
            nk_layout_row_dynamic(&ctx, 24, 1);
            for (i = 0; i < NPAGE; i++) {
                nk_bool sel = (i == setpage);
                reg("settings-tab");
                if (nk_selectable_label(&ctx, SET_T[i], NK_TEXT_LEFT, &sel)) setpage = i;
            }
            nk_group_end(&ctx);
        }
        if (setpage == PG_LOOK) ui_look();
        else if (nk_group_begin(&ctx, "settings-page", NK_WINDOW_BORDER)) {
            const char *grp = "";
            nk_layout_row_dynamic(&ctx, 20, 1);
            nk_label_colored(&ctx, setpage == 3 ? "Bright labels reach the engine on OK; grey fields are stored in ne0k-nuklear.cfg only."
                                                : "Grey fields are stored in ne0k-nuklear.cfg only (not wired to the demo engine).", NK_TEXT_LEFT, C_DIM);
            for (i = 0; i < nsetf; i++) {
                if (SETF[i].page != setpage) continue;
                if (strcmp(grp, SETF[i].group) != 0) {
                    grp = SETF[i].group;
                    nk_layout_row_dynamic(&ctx, 22, 1);
                    nk_label_colored(&ctx, grp, NK_TEXT_LEFT, C_ACC);
                }
                ui_field(i);
            }
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 26, 4);
        reg("dlg-ok");
        if (nk_button_label(&ctx, "OK")) { sf_apply(); dlg = 0; }
        reg("dlg-cancel");
        if (nk_button_label(&ctx, "Cancel")) {
            memcpy(setv, setbak, sizeof setv); dlg = 0;
            theme = theme_bak; memcpy(THEMES[TH_CUSTOM].c, custom_bak, sizeof custom_bak);
        }
        reg("dlg-defaults");
        if (nk_button_label(&ctx, "Restore Defaults (this page)")) {
            if (setpage == PG_LOOK) { theme = 0; memcpy(THEMES[TH_CUSTOM].c, THEMES[0].c, sizeof THEMES[0].c); }
            for (i = 0; i < nsetf; i++) if (SETF[i].page == setpage) sf_default(i);
        }
    }
    nk_end(&ctx);
}

static void ui_info(void)
{
    char s[160];
    int i;
    float dw = 560.0f, dh = (dlg == 4) ? 460.0f : 230.0f;
    if (nk_begin_titled(&ctx, "dlg-info", dlg == 2 ? "About" : dlg == 3 ? "C library inventory" : "Inspect UI names", nk_rect(((float)ww - dw) / 2.0f, 60, dw, dh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE | NK_WINDOW_NO_SCROLLBAR)) {
        nk_layout_row_dynamic(&ctx, 20, 1);
        if (dlg == 2) {
            nk_label_colored(&ctx, "About NE0K Modem (C89 / Nuklear demo)", NK_TEXT_LEFT, C_ACC);
            nk_label(&ctx, "Nuklear UI, software-drawn (Xlib/Cocoa), no Python/Qt.  DSP: ofdm_dx / ofdm_mod /", NK_TEXT_LEFT);
            nk_label(&ctx, "ofdm_dem / ofdm_sync / ofdm_frame / rs255 / css_enc (the cores the Qt GUI loads).", NK_TEXT_LEFT);
            nk_label_colored(&ctx, "Channel: in-memory AWGN loopback at the SNR set in the status bar.", NK_TEXT_LEFT, C_DIM);
        } else if (dlg == 3) {
            nk_label_colored(&ctx, "C library inventory", NK_TEXT_LEFT, C_ACC);
            nk_label(&ctx, "ofdm_cfg  ofdm_fft  ofdm_mod  ofdm_dem  ofdm_sync  ofdm_sym  ofdm_frame", NK_TEXT_LEFT);
            nk_label(&ctx, "ofdm_dx   ofdm_acq  rs255     css_enc   (linked statically into this binary)", NK_TEXT_LEFT);
        } else if (dlg == 4) {
            nk_label_colored(&ctx, "Inspect UI names: objectName and rectangle of each widget in the last frame", NK_TEXT_LEFT, C_ACC);
            nk_layout_row_dynamic(&ctx, 360, 1);
            if (nk_group_begin(&ctx, "inspect-list", NK_WINDOW_BORDER)) {
                nk_layout_row_dynamic(&ctx, 16, 1);
                for (i = 0; i < nreg; i++) {
                    sprintf(s, "%-22s %4.0f,%4.0f  %4.0fx%-3.0f", regs[i].name, regs[i].r.x, regs[i].r.y, regs[i].r.w, regs[i].r.h);
                    nk_label(&ctx, s, NK_TEXT_LEFT);
                }
                nk_group_end(&ctx);
            }
            nk_layout_row_dynamic(&ctx, 20, 1);
        }
        nk_layout_row_dynamic(&ctx, 26, 4);
        nk_spacing(&ctx, 3);
        reg("dlg-close");
        if (nk_button_label(&ctx, "Close")) dlg = 0;
    }
    nk_end(&ctx);
}

static void ui(void)
{
    unsigned fl = dlg ? NK_WINDOW_NOT_INTERACTIVE : 0;
    int was = dlg;
    int top = MENU_H + STAT_H, dw = show_io ? DOCK_W : 0, ph = wh - top - BAR_H;
    nreg = 0;
    apply_theme();
    if (dlg) nk_window_set_focus(&ctx, dlg == 1 ? "dlg-settings" : "dlg-info");
    /* windows that own popups (menus, combos) go last: Nuklear lets a window begun after the popup
     * closes see the same click, so a menu item over the dock would also press the dock widget */
    if (show_io) ui_io(top, ph, fl);
    ui_center(dw, top, ww - dw, ph, fl);
    ui_bar(fl);
    ui_status(fl);
    ui_menu(fl);
    /* a dialog opened by this frame's click (menu item, key) is first drawn next frame, so the
     * click that opened it cannot also land on whatever sits under the pointer in the dialog */
    if (dlg != was) return;
    if (dlg == 1) ui_settings();
    else if (dlg) ui_info();
}

/* ======================= software renderer for the Nuklear command list ======================= */
static int cx0, cy0, cx1, cy1;   /* scissor, x1/y1 exclusive */

static unsigned int pack(struct nk_color c) { return ((unsigned int)c.r << 16) | ((unsigned int)c.g << 8) | (unsigned int)c.b; }

static float text_width(nk_handle h, float height, const char *t, int len)
{
    (void)h; (void)height; (void)t;
    return (float)(len * FONT_W);
}

static void fill(int x, int y, int w, int h, unsigned int c)
{
    int x1 = x + w, y1 = y + h, i;
    if (x < cx0) x = cx0;
    if (y < cy0) y = cy0;
    if (x1 > cx1) x1 = cx1;
    if (y1 > cy1) y1 = cy1;
    for (; y < y1; y++) { unsigned int *d = fb + (long)y * ww + x; for (i = x; i < x1; i++) *d++ = c; }
}

static void line(int x0, int y0, int x1, int y1, int t, unsigned int c)
{
    int dx = x1 > x0 ? x1 - x0 : x0 - x1, dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy, o;
    if (t < 1) t = 1;
    o = t / 2;
    for (;;) {
        fill(x0 - o, y0 - o, t, t, c);
        if (x0 == x1 && y0 == y1) break;
        if (2 * err >= dy) { err += dy; x0 += sx; }
        if (2 * err <= dx) { err += dx; y0 += sy; }
    }
}

/* ellipse inside (x, y, w, h); t = 0 filled, else a ring t pixels thick */
static void ellipse(int x, int y, int w, int h, int t, unsigned int c)
{
    double cx = x + w / 2.0, cy = y + h / 2.0, rx = w / 2.0, ry = h / 2.0;
    int py;
    for (py = y; py < y + h; py++) {
        double dy = (py + 0.5 - cy) / ry, half, ihalf = -1.0;
        int a, b;
        if (dy < -1.0 || dy > 1.0) continue;
        half = rx * sqrt(1.0 - dy * dy);
        if (t > 0 && rx > t && ry > t) {
            double idy = (py + 0.5 - cy) / (ry - t);
            if (idy > -1.0 && idy < 1.0) ihalf = (rx - t) * sqrt(1.0 - idy * idy);
        }
        a = (int)floor(cx - half + 0.5); b = (int)floor(cx + half + 0.5);
        if (ihalf < 0.0) fill(a, py, b - a, 1, c);
        else {
            int ia = (int)floor(cx - ihalf + 0.5), ib = (int)floor(cx + ihalf + 0.5);
            fill(a, py, ia - a, 1, c); fill(ib, py, b - ib, 1, c);
        }
    }
}

static void tri(struct nk_vec2i p0, struct nk_vec2i p1, struct nk_vec2i p2, unsigned int c)
{
    struct nk_vec2i p[3];
    int y, ylo, yhi, k;
    p[0] = p0; p[1] = p1; p[2] = p2;
    ylo = p0.y; yhi = p0.y;
    for (k = 1; k < 3; k++) { if (p[k].y < ylo) ylo = p[k].y; if (p[k].y > yhi) yhi = p[k].y; }
    for (y = ylo; y <= yhi; y++) {
        double fy = y + 0.5, lo = 1e9, hi = -1e9;
        for (k = 0; k < 3; k++) {
            struct nk_vec2i a = p[k], b = p[(k + 1) % 3];
            double xx;
            if ((fy < a.y && fy < b.y) || (fy > a.y && fy > b.y) || a.y == b.y) continue;
            xx = a.x + (fy - a.y) * (double)(b.x - a.x) / (double)(b.y - a.y);
            if (xx < lo) lo = xx;
            if (xx > hi) hi = xx;
        }
        if (hi >= lo) fill((int)floor(lo + 0.5), y, (int)floor(hi + 0.5) - (int)floor(lo + 0.5) + 1, 1, c);
    }
}

static void text(int x, int y, const char *s, int n, unsigned int c)
{
    int i, r, b;
    for (i = 0; i < n; i++, x += FONT_W) {
        int ch = (unsigned char)s[i];
        const unsigned char *g;
        if (ch < 32 || ch > 126) ch = '?';
        g = FONT[ch - 32];
        if (x + FONT_W <= cx0 || x >= cx1) continue;
        for (r = 0; r < FONT_H; r++) {
            int py = y + r;
            if (py < cy0 || py >= cy1 || !g[r]) continue;
            for (b = 0; b < FONT_W; b++)
                if (g[r] & (0x80 >> b)) { int px = x + b; if (px >= cx0 && px < cx1) fb[(long)py * ww + px] = c; }
        }
    }
}

static void render(void)
{
    const struct nk_command *c;
    cx0 = 0; cy0 = 0; cx1 = ww; cy1 = wh;
    fill(0, 0, ww, wh, pack(C_BG));
    nk_foreach(c, &ctx) {
        switch (c->type) {
        case NK_COMMAND_SCISSOR: {
            const struct nk_command_scissor *s = (const struct nk_command_scissor *)c;
            cx0 = s->x < 0 ? 0 : s->x; cy0 = s->y < 0 ? 0 : s->y;
            cx1 = s->x + s->w > ww ? ww : s->x + s->w; cy1 = s->y + s->h > wh ? wh : s->y + s->h;
        } break;
        case NK_COMMAND_LINE: {
            const struct nk_command_line *l = (const struct nk_command_line *)c;
            line(l->begin.x, l->begin.y, l->end.x, l->end.y, l->line_thickness, pack(l->color));
        } break;
        case NK_COMMAND_RECT: {
            const struct nk_command_rect *r = (const struct nk_command_rect *)c;
            int t = r->line_thickness < 1 ? 1 : r->line_thickness;
            unsigned int k = pack(r->color);
            fill(r->x, r->y, r->w, t, k); fill(r->x, r->y + r->h - t, r->w, t, k);
            fill(r->x, r->y, t, r->h, k); fill(r->x + r->w - t, r->y, t, r->h, k);
        } break;
        case NK_COMMAND_RECT_FILLED: {
            const struct nk_command_rect_filled *r = (const struct nk_command_rect_filled *)c;
            fill(r->x, r->y, r->w, r->h, pack(r->color));
        } break;
        case NK_COMMAND_RECT_MULTI_COLOR: {
            const struct nk_command_rect_multi_color *r = (const struct nk_command_rect_multi_color *)c;
            fill(r->x, r->y, r->w, r->h, pack(r->left));
        } break;
        case NK_COMMAND_CIRCLE_FILLED: {
            const struct nk_command_circle_filled *r = (const struct nk_command_circle_filled *)c;
            ellipse(r->x, r->y, r->w, r->h, 0, pack(r->color));
        } break;
        case NK_COMMAND_CIRCLE: {
            const struct nk_command_circle *r = (const struct nk_command_circle *)c;
            ellipse(r->x, r->y, r->w, r->h, r->line_thickness < 1 ? 1 : r->line_thickness, pack(r->color));
        } break;
        case NK_COMMAND_TRIANGLE_FILLED: {
            const struct nk_command_triangle_filled *t = (const struct nk_command_triangle_filled *)c;
            tri(t->a, t->b, t->c, pack(t->color));
        } break;
        case NK_COMMAND_TRIANGLE: {
            const struct nk_command_triangle *t = (const struct nk_command_triangle *)c;
            unsigned int k = pack(t->color);
            line(t->a.x, t->a.y, t->b.x, t->b.y, t->line_thickness, k);
            line(t->b.x, t->b.y, t->c.x, t->c.y, t->line_thickness, k);
            line(t->c.x, t->c.y, t->a.x, t->a.y, t->line_thickness, k);
        } break;
        case NK_COMMAND_TEXT: {
            const struct nk_command_text *t = (const struct nk_command_text *)c;
            if (t->background.a) fill(t->x, t->y, t->w, t->h, pack(t->background));
            text(t->x, t->y, (const char *)t->string, t->length, pack(t->foreground));
        } break;
        default: break;
        }
    }
    nk_clear(&ctx);
    plat_present(fb, ww, wh);
}

static int fb_alloc(int w, int h)
{
    unsigned int *n = (unsigned int *)malloc((size_t)w * (size_t)h * sizeof *n);
    if (!n) return 0;
    free(fb); fb = n; ww = w; wh = h;
    return 1;
}

/* ======================= input ======================= */
static void key_event(const PEvent *e)
{
    int ctrl = (e->mods & PM_CTRL) != 0, shift = (e->mods & PM_SHIFT) != 0;
    int ch = e->ch >= 'A' && e->ch <= 'Z' ? e->ch - 'A' + 'a' : e->ch;

    if (e->down && ctrl && !shift && e->key == PK_NONE) {
        if (ch == 'q') quit = 1;
        else if (ch == 'o') open_settings();
        else if (ch == 's') save_settings();
        else if (ch == 'i') do_send("DE NE0K");
        else if (ch == 'c') logf1(status);
        return;
    }
    if (e->down && ctrl && shift && ch == 'i') { open_dialog(4, 0); return; }
    if (ctrl) return;
    switch (e->key) {
    case PK_ESC: if (e->down) dlg = 0; return;
    case PK_BACKSPACE: nk_input_key(&ctx, NK_KEY_BACKSPACE, e->down); return;
    case PK_DEL: nk_input_key(&ctx, NK_KEY_DEL, e->down); return;
    case PK_ENTER: nk_input_key(&ctx, NK_KEY_ENTER, e->down); return;
    case PK_TAB: nk_input_key(&ctx, NK_KEY_TAB, e->down); return;
    case PK_LEFT: nk_input_key(&ctx, NK_KEY_LEFT, e->down); return;
    case PK_RIGHT: nk_input_key(&ctx, NK_KEY_RIGHT, e->down); return;
    case PK_UP: nk_input_key(&ctx, NK_KEY_UP, e->down); return;
    case PK_DOWN: nk_input_key(&ctx, NK_KEY_DOWN, e->down); return;
    case PK_HOME: nk_input_key(&ctx, NK_KEY_TEXT_LINE_START, e->down); return;
    case PK_END: nk_input_key(&ctx, NK_KEY_TEXT_LINE_END, e->down); return;
    case PK_SHIFT: nk_input_key(&ctx, NK_KEY_SHIFT, e->down); return;
    default: break;
    }
    if (e->down && e->ch) nk_input_char(&ctx, (char)e->ch);
}

static int handle(const PEvent *e)   /* 1 after a button press: run a frame before the release arrives */
{
    switch (e->type) {
    case PE_MOTION: nk_input_motion(&ctx, e->x, e->y); break;
    case PE_BUTTON:
        nk_input_button(&ctx, e->button == PB_LEFT ? NK_BUTTON_LEFT : e->button == PB_RIGHT ? NK_BUTTON_RIGHT : NK_BUTTON_MIDDLE,
                        e->x, e->y, e->down);
        return e->down;
    case PE_SCROLL: nk_input_scroll(&ctx, nk_vec2(0, e->scroll)); break;
    case PE_KEY: key_event(e); break;
    case PE_RESIZE:
        if (e->x > 0 && e->y > 0 && (e->x != ww || e->y != wh)) fb_alloc(e->x, e->y);
        break;
    case PE_QUIT: quit = 1; break;
    default: break;
    }
    return 0;
}

static void *nk_malloc(nk_handle h, void *old, nk_size n) { (void)h; (void)old; return malloc(n); }
static void nk_mfree(nk_handle h, void *p) { (void)h; free(p); }

static void bench_stdout(const char *s) { puts(s); fflush(stdout); }

int main(int argc, char **argv)
{
    PEvent ev;
    int i, hold;
    struct nk_allocator al;

    if (argc > 1 && !strcmp(argv[1], "--bench")) {         /* --bench [fs [lo [hi [snr [nfft [pilot]]]]]] */
        return rk_bench(argc > 2 ? atoi(argv[2]) : 22050, argc > 3 ? atof(argv[3]) : 400.0, argc > 4 ? atof(argv[4]) : 3500.0,
                        argc > 5 ? atof(argv[5]) : 25.0, 10.0, argc > 6 ? atoi(argv[6]) : 0, argc > 7 ? atoi(argv[7]) : 0, bench_stdout);
    }
    if (argc > 1 && !strcmp(argv[1], "--selftest")) return rk_selftest();
    if (rk_open(&eng, 48000) != 0) { fprintf(stderr, "engine init failed\n"); return 1; }
    sf_init();
    if (!fb_alloc(ww, wh)) return 1;
    if (plat_open(ww, wh, 640, 480, "NE0K Modem (C89 / Nuklear demo)") != 0) return 2;

    nkfont.userdata.ptr = 0;
    nkfont.height = (float)FONT_H;
    nkfont.width = text_width;
    al.userdata.ptr = 0; al.alloc = nk_malloc; al.free = nk_mfree;
    if (!nk_init(&ctx, &al, &nkfont)) { fprintf(stderr, "nuklear init failed\n"); return 4; }

    apply_theme();

    logf1("NE0K Modem C89 / Nuklear demo: loopback engine ready");
    for (i = 1; i < argc; i++) if (!strcmp(argv[i], "--udp")) udp_open();
    if (getenv("NE0K_UDP")) udp_open();               /* a single-app guest has no command line: env from the kernel cmdline */
    if (getenv("NE0K_SERIAL")) ser_open(getenv("NE0K_SERIAL"));
    if (getenv("NE0K_DATA")) dat_open(getenv("NE0K_DATA"));
    while (!quit) {
        nk_input_begin(&ctx);
        hold = 0;
        while (!hold && plat_next(&ev)) hold = handle(&ev);
        nk_input_end(&ctx);
        ui(); nk_clear(&ctx);                              /* frame 1 reacts to the input */
        nk_input_begin(&ctx); nk_input_end(&ctx);
        dat_poll();
        ui(); render();                                    /* frame 2 settles popups / focus, is drawn */
        if (hold) continue;                                /* the release is still queued */
        while (!quit && plat_wait(udp_fd)) {               /* sleep until input or a UDP datagram */
            udp_poll(); ser_poll(); dat_poll();
            nk_input_begin(&ctx); nk_input_end(&ctx);
            ui(); render();
        }
    }
    udp_close();
    nk_free(&ctx);
    rk_close(&eng);
    plat_close();
    free(fb);
    return 0;
}
