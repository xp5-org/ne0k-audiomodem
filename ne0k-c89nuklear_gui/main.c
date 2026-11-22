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
#if defined(__APPLE__) && !defined(B115200)
#define B115200 115200      /* Darwin hides the Bn macros under strict _POSIX_C_SOURCE; speed_t is the baud itself there */
#endif
#include <time.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <signal.h>
#include <errno.h>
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
#include "ofdm_rxs.h"
#include "aio.h"
#include "css_live.h"
#include "drift.h"
#include "ranging.h"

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
/* I/O type: what Open audio opens (the Qt app's output.io_type, plus the in-process loopback) */
#define NIOT 4
static const char *IOT[NIOT] = { "Loopback (in-process)", "Audio (sound card)", "GNU Radio medium", "libsdr (RTL-SDR RX)" };
#define NPAGE 13
#define PG_LOOK 12
static const char *SET_T[NPAGE] = { "Output Device", "Modem", "CSS", "OFDM", "Mesh", "Hub & Spoke",
    "Broadcast", "Scheduled Carriers", "Ident", "Serial Port", "Remote Control", "Debug & Logging",
    "Appearance" };
/* settings the engine really honours (OFDM page) */
static const char *LIVE[40] = { "ofdm.freq_lo", "ofdm.freq_hi", "ofdm.n_fft", "ofdm.cp_ratio",
    "ofdm.pilot_spacing", "ofdm.chunk_bytes", "ofdm.max_bits_per_bin", "ofdm.amplitude", "css.amplitude",
    "udp.listen_host", "udp.listen_port", "udp.dest_host", "udp.dest_port",      /* udp: used on next open */
    "output.io_type", "output.location", "output.host", "output.port", "output.gr_node", "output.gr_nodes",
    "output.gr_base_port", "output.gr_format", "output.gr_noise_amp", "output.sdr_freq_mhz", "output.sdr_gain_db",
    "output.sdr_ppm", "output.sdr_device",                                       /* output: used on next Open audio */
    "remote.enabled", "remote.bind", "remote.port", "remote.allow", "ham.callsign", 0 };   /* remote: next start */
static int is_grid_key(const char *k)          /* rebuilds the engine: applied at once while the modem is off */
{
    return !strncmp(k, "ofdm.", 5) && strcmp(k, "ofdm.amplitude");
}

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
static int headless;                             /* --headless: no window; log to stdout, driven by the control port */

static void logf1(const char *s)
{
    if (headless) { printf("%s\n", s); fflush(stdout); }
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

static int is_css_key(const char *k)            /* the CSS modem: rebuilt at POWER ON / RESTART */
{
    return !strncmp(k, "css.", 4) && strcmp(k, "css.amplitude") && strcmp(k, "css.backend") && strcmp(k, "css.decoder") &&
           strcmp(k, "css.power_save") && strcmp(k, "css.carrier_db") && strcmp(k, "css.carrier_margin_db");
}

static int is_live(int i)
{
    int k;
    for (k = 0; LIVE[k]; k++) if (!strcmp(SETF[i].key, LIVE[k])) return 1;
    return is_css_key(SETF[i].key) || !strcmp(SETF[i].key, "general.node_id") || !strcmp(SETF[i].key, "general.peer_id") ||
           !strcmp(SETF[i].key, "general.modem");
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
static int sf_changed_ok = 1;                    /* the last sf_apply: 1 applied / unchanged, 0 rejected */
static void live_rxs_reset(void);                /* the streaming receiver points into the engine: rebuilt with it */
static void sf_apply(void)
{
    rk_params p;
    char s[120];
    int i, rc;

    sf_changed_ok = 1;
    for (i = 0; i < nsetf; i++) sf_clamp(i);
    p.n_fft = (int)sf_num("ofdm.n_fft"); p.cp_ratio = sf_num("ofdm.cp_ratio");
    p.freq_lo = sf_num("ofdm.freq_lo"); p.freq_hi = sf_num("ofdm.freq_hi");
    p.pilot_spacing = (int)sf_num("ofdm.pilot_spacing"); p.chunk_bytes = (int)sf_num("ofdm.chunk_bytes");
    p.bits_per_bin = (int)sf_num("ofdm.max_bits_per_bin");
    if (p.n_fft == eng.par.n_fft && p.cp_ratio == eng.par.cp_ratio && p.freq_lo == eng.par.freq_lo &&
        p.freq_hi == eng.par.freq_hi && p.pilot_spacing == eng.par.pilot_spacing &&
        p.chunk_bytes == eng.par.chunk_bytes && p.bits_per_bin == eng.par.bits_per_bin) return;
    rc = rk_reopen(&eng, &p);
    live_rxs_reset();
    sf_changed_ok = (rc == 0);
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
#define CTL_VER "ne0k-nuklear-c89 2"
#define RXKEEP 4096
/* descriptors the platform layer wakes on: 0 serial console, 1 data port, 2 audio, 3 TCP listen, 4.. TCP clients */
int plat_fds[PLAT_NFD] = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };
#define FD_SER 0
#define FD_DAT 1
#define FD_AIO 2
#define FD_TCP 3
#define FD_CLI 4
static int ctl_cur = -1;                         /* who ctl_cmd answers: -1 the serial console, else a TCP client */
static int ctl_quit, ser_wait_tx;
static void co(const char *s);                   /* one answer line to the current control client */
static int  ctl_more(char *line, char *rest);    /* the commands below ctl_cmd (audio, power, capture, ...) */
static void info_more(void);
static int  ctl_sendwait(void);                  /* 1: the OK txdone comes later, when the TX queue drains */
static void ctl_events_line(const char *s);
static int  tcp_lfd = -1;
static void ctl_set_events(int on);
static void iot_from_setting(void);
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
    plat_fds[FD_SER] = ser_fd; serial_open = 1;
    sprintf(s, "control console on %.60s 115200 8N1 (ne0k-control)", dev); logf1(s);
    ser_line_out("OK ne0k-control 1 " CTL_VER);
}

static int hexv(int c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

static void ctl_tx_now(void)
{
    if (ctl_txn > 0) { ctl_tx[ctl_txn] = 0; ctl_tx_count += ctl_txn; ser_out++; do_send(ctl_tx); }
    ctl_txn = 0;
}

static void bench_serial(const char *s) { co(s); }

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
    if (!strcmp(line, "QUIT")) { co("OK bye"); ctl_quit = 1; }
    else if (!strcmp(line, "HELP")) {
        co("RTS 0|1  STATUS  WRITE <text>  WRITEHEX <hex>  SEND <text>  SENDWAIT <text>  READ [n]  READTEXT [n]");
        co("BENCH [fs lo hi nfft pilot]  CSSBENCH [dur frames snr trace]  EVENTS 0|1  SECTIONS  LIST [section]  GET section.key  SET section.key value  INFO  LOG [n]  HELP  QUIT");
        co("AUDIO OPEN [rx [tx]] | CLOSE  DEVICES  POWER ON|OFF  RESTART  CAPTURE [secs]  MIXER [GET] | SET in|out <0..1|N%> | MUTE in|out on|off");
        co("UDP OPEN|CLOSE  TEXT <msg>  IDENT  SAVE  GATE [dB over floor]  (addresses: pulse: alsa: ca:/sd: [/iq] iq: gr: rtlsdr: cmd: file: loop: null:)");
        co("RANGE RESPOND [secs] | INIT [secs] | SOLVE rtt= turn=  [band=lo-hi sym= amp= margin= ppm= save=]  DRIFT [AUTO|OFF|RESET|<ppm>]  (SET general.modem css|ofdm_only)");
        co("OK");
    } else if (!strcmp(line, "STATUS")) {
        sprintf(o, "CTS 1"); co(o); sprintf(o, "BUF %d/%d", ctl_txn, RK_MAX_MSG); co(o); co("OK");
    } else if (!strcmp(line, "RTS")) {
        int v = atoi(rest);
        if (v && !ctl_rts) ctl_tx_now();
        ctl_rts = v ? 1 : 0; co("OK");
    } else if (!strcmp(line, "WRITE") || !strcmp(line, "WRITEHEX")) {
        int hex = line[5] == 'H', acc = 0, off = (int)strlen(rest);
        if (hex) {
            for (i = 0; i + 1 < off && ctl_txn < RK_MAX_MSG; i += 2) {
                int a = hexv(rest[i]), b = hexv(rest[i + 1]);
                if (a < 0 || b < 0) { co("ERR bad hex"); return; }
                ctl_tx[ctl_txn++] = (char)(a * 16 + b); acc++;
            }
            off = off / 2;
        } else for (i = 0; i < off && ctl_txn < RK_MAX_MSG; i++) { ctl_tx[ctl_txn++] = rest[i]; acc++; }
        sprintf(o, "OK %d/%d", acc, off); co(o);
    } else if (!strcmp(line, "SEND") || !strcmp(line, "SENDWAIT")) {
        n = (int)strlen(rest);
        if (n > RK_MAX_MSG) { co("ERR text too long"); return; }
        memcpy(ctl_tx, rest, (size_t)n); ctl_txn = n;
        ctl_tx_now();                               /* the engine transfers synchronously, so SENDWAIT == SEND */
        if (line[4] != 'W') co("OK queued");
        else if (!ctl_sendwait()) co("OK txdone");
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
        *q = 0; co(out);
        memmove(ctl_rx, ctl_rx + take, (size_t)(ctl_rxn - take)); ctl_rxn -= take;
        co("OK");
    } else if (!strcmp(line, "EVENTS")) {
        int on = !*rest || atoi(rest) != 0;
        if (ctl_cur < 0) ctl_events = on; else ctl_set_events(on);
        sprintf(o, "OK events %d", on); co(o);
    }
    else if (!strcmp(line, "SECTIONS")) {
        char seen[16][24]; int ns = 0, k;
        for (i = 0; i < nsetf; i++) {
            const char *d = strchr(SETF[i].key, '.'); int l = d ? (int)(d - SETF[i].key) : 0, dup = 0;
            if (!l || l > 23) continue;
            for (k = 0; k < ns; k++) if (!strncmp(seen[k], SETF[i].key, (size_t)l) && !seen[k][l]) dup = 1;
            if (!dup && ns < 16) { memcpy(seen[ns], SETF[i].key, (size_t)l); seen[ns][l] = 0; ns++; co(seen[ns - 1]); }
        }
        co("OK");
    } else if (!strcmp(line, "LIST")) {
        int l = (int)strlen(rest);
        for (i = 0; i < nsetf; i++) {
            if (l && (strncmp(SETF[i].key, rest, (size_t)l) || SETF[i].key[l] != '.')) continue;
            sprintf(o, "%.100s=%.150s\tapply=%s", SETF[i].key, setv[i], is_live(i) ? "live" : "restart"); co(o);
        }
        co("OK");
    } else if (!strcmp(line, "GET")) {
        i = sf_find(rest);
        if (i < 0) { co("ERR unknown setting"); return; }
        sprintf(o, "%s=%s", SETF[i].key, setv[i]); co(o); co("OK");
    } else if (!strcmp(line, "SET")) {
        char *v = strchr(rest, ' ');
        if (v) *v++ = 0;
        i = v ? sf_find(rest) : -1;
        if (i < 0) { co(v ? "ERR unknown setting" : "ERR SET section.key value"); return; }
        strncpy(setv[i], v, SETLEN - 1); setv[i][SETLEN - 1] = 0;
        sf_clamp(i);
        sprintf(o, "%.100s=%.150s", SETF[i].key, setv[i]); co(o);
        if (!strcmp(SETF[i].key, "output.io_type")) iot_from_setting();
        if (!strcmp(SETF[i].key, "general.modem")) {     /* css / css_promote_ofdm: CSS; ofdm_only / ofdm_broadcast: OFDM */
            modsel = !strncmp(setv[i], "ofdm", 4) ? 1 : 0;
            sprintf(o, "modulation: %s", MODS[modsel]); logf1(o); co("OK applied");
        } else if (is_css_key(SETF[i].key)) co(power && modsel == 0 ? "OK pending-restart" : "OK applied");
        else if (is_grid_key(SETF[i].key)) {
            if (power) co("OK pending-restart");              /* RESTART or the next POWER ON applies it */
            else { sf_apply(); co(sf_changed_ok ? "OK applied" : "ERR rejected: the OFDM combination does not build (old settings kept)"); }
        } else co(is_live(i) ? "OK applied" : "OK next-start");
    } else if (!strcmp(line, "INFO")) {
        sprintf(o, "version=%s", CTL_VER); co(o);
        sprintf(o, "status=%s", status); co(o);
        sprintf(o, "modulation=%s", modsel == 0 ? "css" : modsel == 1 ? "ofdm" : "complex"); co(o);
        sprintf(o, "snr_db=%.0f", eng.snr_db); co(o);
        sprintf(o, "last_evm=%.3f", lastevm); co(o);
        sprintf(o, "last_rx=%s", lasttext); co(o);
        sprintf(o, "serial=%s", ser_fd >= 0 ? "ttyS0 open" : "closed"); co(o);
        sprintf(o, "serial.tx_bytes=%ld", ctl_tx_count); co(o);
        sprintf(o, "serial.rx_bytes=%ld", ctl_rx_count); co(o);
        sprintf(o, "control.rx_buffered=%d", ctl_rxn); co(o);
        sprintf(o, "control.rx_dropped=%ld", ctl_rx_dropped); co(o);
        sprintf(o, "data=%s tx=%ld rx=%ld", dat_fd >= 0 ? (dat_mode_rts ? "open rts" : "open auto") : "closed", dat_tx, dat_rx); co(o);
        sprintf(o, "udp=%s", udp_fd >= 0 ? "open" : "closed"); co(o);
        info_more();
        co("OK");
    } else if (!strcmp(line, "BENCH")) {
        double bfs = 22050.0, blo = 400.0, bhi = 3500.0;
        int bn = 0, bp = 0;
        sscanf(rest, "%lf %lf %lf %d %d", &bfs, &blo, &bhi, &bn, &bp);
        co("running: probe, BAT generate, 10 s encode + decode (the console stalls until done)");
        rk_bench((int)bfs, blo, bhi, 25.0, 10.0, bn, bp, bench_serial);
        co("OK");
    } else if (!strcmp(line, "CSSBENCH")) {
        double cd = 0.15, csnr = 10.0;
        int cf = 3, ctr = 0;
        sscanf(rest, "%lf %d %lf %d", &cd, &cf, &csnr, &ctr);
        co("running: CSS encode + decode loopback (the console stalls until done)");
        rk_css_bench(cd, cf, csnr, ctr, bench_serial);
        co("OK");
    } else if (!strcmp(line, "LOG")) {
        int want = atoi(rest);
        if (want <= 0) want = 50;
        for (i = nlog > want ? nlog - want : 0; i < nlog; i++) co(logbuf[i]);
        co("OK");
    } else if (ctl_more(line, rest)) {
        /* answered there */
    } else {
        sprintf(o, "ERR unknown command '%.40s' (HELP lists them)", line); co(o);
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
int plat_timeout_ms;                             /* plat.h: wake after this long (0 = never); set by bg_poll */
static int dat_timeout_ms;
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
    plat_fds[FD_DAT] = dat_fd;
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
    dat_timeout_ms = (dat_n > 0 && !dat_mode_rts) ? 250 : 0;
}

static void dat_deliver(const char *p, int n)
{
    if (dat_fd < 0 || n <= 0) return;
    if (write(dat_fd, p, (size_t)n) > 0) dat_rx += n;
}

static void ser_deliver(const char *p, int n)
{
    int k;
    char b[RK_MAX_MSG + 16];
    if ((ser_fd < 0 && tcp_lfd < 0) || n <= 0) return;  /* held for READ by the serial console and the TCP clients */
    ctl_rx_count += n;
    for (k = 0; k < n; k++) { if (ctl_rxn < RXKEEP) ctl_rx[ctl_rxn++] = (unsigned char)p[k]; else ctl_rx_dropped++; }
    sprintf(b, "RX %.*s", n > RK_MAX_MSG ? RK_MAX_MSG : n, p);
    if (ctl_events && ser_fd >= 0) ser_line_out(b);
    ctl_events_line(b);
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

static int live_send(const char *m);             /* audio open: the frame goes to the TX device */

static void do_send(const char *m)
{
    char s[120];
    int rc;
    if (live_send(m)) return;
    if (modsel == 0) {
        long n = rk_css_burst(&eng);
        sprintf(s, "CSS TX burst: %ld samples (the CSS modem runs on an open device: AUDIO OPEN loop: loop: for a self-test)", n);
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

/* ======================= live audio: the modem on a real device (aio.c) =======================
 * Audio open: the RX device streams into a band filter (high-pass 0.6 x freq_lo, low-pass 1.2 x freq_hi
 * + 200 Hz), the level meter and, while the modem is on, ofdm_rxs (50 ms RMS gate -> burst ->
 * ofdm_dx_rx_frame, each burst decoded once).  The gate threshold follows the room: gate_db over the
 * quietest 50 ms block of the last 3.2 s heard while we were not transmitting (rebuilt only between
 * bursts).  TX frames are levelled to ofdm.amplitude / css.amplitude (peak) and queued on the TX device;
 * a frame heard inside our own TX window is logged as our own and not delivered. */
#define LV_PI 3.14159265358979323846
#define LV_NB 64
typedef struct { double b0, b1, b2, a1, a2, z1, z2; } biq;
static int live;                                 /* audio open */
static ofdm_rxs *rxs;
static void *rxs_mem;
static double rxs_thr, gate_db = 8.0;
static int gate_force;                           /* GATE n: apply the new margin at the next quiet moment */
static long rxs_base, lv_fed, lv_cfed, lv_clip, lv_tx_frames, lv_rx_frames, lv_rx_err, lv_rx_own;
static long own_a = -1, own_b = -1;              /* our TX window, raw RX index (level meter / room floor) */
static long own_ca = -1, own_cb = -1;            /* the same, on the clock-corrected stream (the receivers) */
static long tx_end_mark;                         /* aio_tx_total() at which the last queued frame has sounded */
static double lv_peak = -120.0, lv_rms = -120.0, lv_floor = -120.0, lv_own = -120.0, lv_spec_t;
static double blk_acc, blk_pk, floor_hist[LV_NB], recent[10];    /* recent: every 50 ms block, last 0.5 s */
static long blk_n;
static int floor_n, floor_i, recent_i, gate_due;
static biq bq_hp, bq_lp;
static char live_err_seen[300];
static char dev_rx[200] = "default", dev_tx[200] = "default";    /* the Audio picks (GUI combos / --rx --tx) */
static void save_settings(void);
static const char *sv(const char *key, const char *dflt);
/* sample-clock drift (drift.h): the receivers hear the RX stream resampled onto the peer's clock */
static drift_rs lv_drs;
static drift_sync *dsync;                        /* OFDM chunk-frame timing -> the peer's clock */
static double link_ppm;                          /* the peer's clock against ours (+ = it runs fast) */
static int drift_auto = 1, drift_n;
static char drift_src[48] = "none";
static double *cring;                            /* the corrected stream, for re-decoding a burst */
static long ccap, lv_redecoded;
/* CSS (css_live.h) */
static csl_rx *crx;
static int css_seq, rx_mode = -1;
static long lv_css_pkts;
/* TX beyond the device queue (a CSS packet runs for tens of seconds) */
static float *txq;
static long txq_n, txq_pos;

static void biq_set(biq *q, int hp, double f, double fs)
{
    double w = 2.0 * LV_PI * f / fs, c = cos(w), al = sin(w) / (2.0 * 0.7071), a0 = 1.0 + al;
    if (hp) { q->b0 = (1.0 + c) / 2.0; q->b1 = -(1.0 + c); q->b2 = (1.0 + c) / 2.0; }
    else { q->b0 = (1.0 - c) / 2.0; q->b1 = 1.0 - c; q->b2 = (1.0 - c) / 2.0; }
    q->a1 = -2.0 * c / a0; q->a2 = (1.0 - al) / a0; q->b0 /= a0; q->b1 /= a0; q->b2 /= a0; q->z1 = q->z2 = 0.0;
}

static double biq_run(biq *q, double x)
{
    double y = q->b0 * x + q->z1;
    q->z1 = q->b1 * x - q->a1 * y + q->z2;
    q->z2 = q->b2 * x - q->a2 * y;
    return y;
}

static double db(double lin) { return lin > 1e-12 ? 20.0 * log10(lin) : -240.0; }

static double mono_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + t.tv_nsec * 1e-9;
}

static int sf_bool(const char *key)
{
    const char *v = sv(key, "False");
    return !strcmp(v, "True") || !strcmp(v, "true") || !strcmp(v, "1") || !strcmp(v, "on");
}

static void css_cfg_get(csl_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->fs = eng.fs;
    c->f_min = sf_num("css.f_min"); c->f_max = sf_num("css.f_max"); c->dur = sf_num("css.symbol_dur");
    c->gap_frac = sf_num("css.symbol_gap_frac"); c->taper_cyc = sf_num("css.edge_taper_cycles");
    c->chunk = (int)sf_num("css.chunk_size"); c->crc = (int)sf_num("css.crc_bytes") == 4 ? 4 : 2;
    c->diff = sf_bool("css.diff_encode"); c->rs_t = (int)sf_num("css.rs_t");
    c->conv = !strcmp(sv("css.conv_code", "none"), "k7r12"); c->ilv = (int)sf_num("css.interleave_rows");
    c->short_frames = sf_bool("css.short_frames"); c->hear_own = sf_bool("css.hear_own");
    c->hang_s = sf_num("css.hang_s");
    if (c->f_max > 0.45 * c->fs) c->f_max = 0.45 * c->fs;
}

/* the band filter in front of the meter and the receivers: the active modem's band */
static void lv_filter_set(void)
{
    double lo = modsel == 0 ? sf_num("css.f_min") : eng.par.freq_lo, hi = modsel == 0 ? sf_num("css.f_max") : eng.par.freq_hi;
    hi = hi * 1.2 + 200.0;
    if (hi > 0.45 * eng.fs) hi = 0.45 * eng.fs;
    biq_set(&bq_hp, 1, lo * 0.6, eng.fs);
    biq_set(&bq_lp, 0, hi, eng.fs);
}

static void ofdm_rx_reset(void)
{
    ofdm_rxs_params p;
    size_t need;
    long burst, cc;
    free(rxs_mem); rxs_mem = 0; rxs = 0;
    if (!live || !eng.dx) return;
    burst = ofdm_dx_tx_samples(eng.dx, eng.cap_bytes);
    if (rxs_thr <= 0.0) rxs_thr = 1e-4;          /* -80 dBFS until the room floor is known */
    p.fs = eng.fs; p.thr_rms = rxs_thr; p.hang_s = 0.3;
    p.ring_samples = (burst > 0 ? burst : 4L * eng.fs) + 2L * eng.fs; p.taps = 0; p.ntaps = 0;
    need = ofdm_rxs_workspace(&p);
    rxs_mem = need ? malloc(need) : 0;
    if (!rxs_mem || ofdm_rxs_init(&rxs, rxs_mem, need, eng.dx, &p) != 0) {
        free(rxs_mem); rxs_mem = 0; rxs = 0; logf1("streaming receiver: init failed"); return;
    }
    rxs_base = lv_cfed;
    cc = p.ring_samples + eng.fs;
    if (cc != ccap) { free(cring); cring = (double *)calloc((size_t)cc, sizeof(double)); ccap = cring ? cc : 0; }
    drift_sync_free(dsync); dsync = drift_sync_new(&eng.cfg, eng.bat);
}

static void css_on_pkt(void *u, const csl_packet *p);
static void css_on_log(void *u, const char *s) { (void)u; logf1(s); }

static void css_rx_reset(void)
{
    csl_cfg c;
    char err[200], s[300];
    csl_stats st;
    csl_rx_free(crx); crx = 0;
    if (!live || modsel != 0 || !power) return;  /* built at POWER ON: tens of MB of decoder state */
    css_cfg_get(&c);
    crx = csl_rx_new(&c, (int)sf_num("general.node_id"), css_on_pkt, css_on_log, 0, err, sizeof err);
    if (!crx) { sprintf(s, "css receiver: %.200s", err); logf1(s); return; }
    csl_rx_stats(crx, &st);
    sprintf(s, "css rx: streaming PLL decoder%s + chirp tracker, %.3f s symbols, %g-%g Hz, chunk %d, CRC-%d (workspace %.0f MB)",
            c.short_frames && c.chunk > 2 ? " + short-frame decoder" : "", c.dur, c.f_min, c.f_max, c.chunk, c.crc * 8,
            (double)st.workspace / 1048576.0);
    logf1(s);
}

static void live_rxs_reset(void)
{
    rx_mode = modsel;
    if (!live) { csl_rx_free(crx); crx = 0; return; }
    lv_filter_set();
    ofdm_rx_reset();
    css_rx_reset();
}

static void gate_update(void)
{
    double want, fl = 1e9, rmax = 0.0;
    int k;
    if (floor_n < 10) return;                    /* 0.5 s of room first */
    for (k = 0; k < floor_n && k < LV_NB; k++) if (floor_hist[k] < fl) fl = floor_hist[k];
    lv_floor = db(fl);
    want = fl * pow(10.0, gate_db / 20.0);
    if (want < 3e-5) want = 3e-5;                /* -90 dBFS: digital silence still needs a gate */
    if (!gate_force && fabs(db(want) - db(rxs_thr)) < 3.0) return;
    /* rebuilding the receiver drops what it holds: only when no block of the last 0.5 s reached the NEW gate
       (nothing is on the air by its measure).  A gate under the floor, held open by noise alone, still moves:
       the noise is below the new gate. */
    for (k = 0; k < 10; k++) if (recent[k] > rmax) rmax = recent[k];
    if (rmax >= want) return;
    rxs_thr = want; gate_force = 0;
    ofdm_rx_reset();
}

/* a clock measurement on the CORRECTED stream (resid = what is still left): the peer's clock is the applied
   correction plus it.  OFDM chunk timing is good to ~10 ppm, the CSS chirp grid a little looser. */
static void drift_learn(double resid, const char *src, double w)
{
    char s[200];
    double meas = drift_ppm(&lv_drs) + resid;
    if (fabs(meas) > 3000.0) return;
    link_ppm = drift_n == 0 ? meas : link_ppm + w * (meas - link_ppm);
    drift_n++;
    sprintf(drift_src, "%.40s", src);
    if (drift_auto && fabs(link_ppm - drift_ppm(&lv_drs)) >= 2.0) drift_set(&lv_drs, link_ppm);
    sprintf(s, "clock: peer %+.1f ppm against ours (%s: %+.1f left on the corrected stream)%s", link_ppm, src, resid,
            drift_auto ? "" : " (DRIFT is not auto: not applied)");
    logf1(s);
}

/* the corrected stream [a, b) (plus a margin) out of the ring; NULL when it is no longer held */
static double *burst_copy(long a, long b, long *n)
{
    long pad = eng.fs / 10, s = a - pad, e = b + pad, k;
    double *x;
    if (s < 0) s = 0;
    if (e > lv_cfed) e = lv_cfed;
    if (!cring || e <= s || lv_cfed - s > ccap) return 0;
    x = (double *)malloc(sizeof(double) * (size_t)(e - s));
    if (!x) return 0;
    for (k = s; k < e; k++) x[k - s] = cring[k % ccap];
    *n = e - s;
    return x;
}

static int ctl_sendwait_pending(void);
static void ctl_txdone(void);

static void live_event(const ofdm_rxs_event *ev, int redone)
{
    char s[200];
    long a = rxs_base + ev->a, b = rxs_base + ev->b, n = 0;
    int own = own_cb >= 0 && a < own_cb && b > own_ca;
    double *x = own || redone ? 0 : burst_copy(a, b, &n);
    drift_est de;
    int est = x && dsync && drift_sync_est(dsync, x, n, &de) == 0 && de.resid_smp < 2.0;
    if (ev->kind == OFDM_RXS_EVT_FRAME) {
        if (own) {
            lv_rx_own++; lastevm = ev->evm;
            sprintf(s, "heard own TX: %d B  EVM %.1f%%  errata %d", ev->len, ev->evm * 100.0, ev->errata);
            logf1(s); event('O', "own TX echo");
            return;
        }
        lv_rx_frames++; eng.rx_msgs++;
        memcpy(lasttext, ev->data, (size_t)ev->len); lasttext[ev->len] = 0;
        lastevm = ev->evm; last_lock = 1; eng.rx_ok = 1; eng.rx_len = ev->len;
        eng.info.evm = ev->evm; eng.info.errata = ev->errata;
        sprintf(s, "RX ok: %d B  seq %d  EVM %.1f%%  errata %d  %d chunks (%d OFDM frames seen, %d bad)%s", ev->len, ev->seq,
                ev->evm * 100.0, ev->errata, ev->n_chunks, ev->n_found, ev->n_bad, redone ? " [after clock correction]" : "");
        logf1(s); event('R', lasttext); strcpy(status, "link up");
        udp_deliver((const char *)ev->data, ev->len);
        if (est) drift_learn(de.ppm, "ofdm chunk timing", 0.7);
    } else {
        if (own) return;
        if (est && fabs(de.ppm) >= 15.0) {       /* a clock slip may be WHY it failed: decode it again on the peer's clock */
            long n2;
            double *y = (double *)malloc(sizeof(double) * (size_t)(n + n / 100 + 16));
            ofdm_rxs_event e2;
            ofdm_dx_rxinfo inf;
            drift_learn(de.ppm, "ofdm chunk timing", 0.7);
            if (y) {
                n2 = drift_block(x, n, de.ppm, y, n + n / 100 + 16);
                memset(&inf, 0, sizeof inf);
                if (ofdm_dx_rx_frame(eng.dx, y, (int)n2, e2.data, &inf) == 1) {
                    e2.kind = OFDM_RXS_EVT_FRAME; e2.a = ev->a; e2.b = ev->b; e2.seq = inf.seq; e2.ack = inf.ack; e2.len = inf.len;
                    e2.n_chunks = inf.n_chunks; e2.n_found = inf.n_found; e2.n_bad = inf.n_bad; e2.errata = inf.errata; e2.evm = inf.evm;
                    lv_redecoded++;
                    free(y); free(x);
                    live_event(&e2, 1);
                    return;
                }
                free(y);
            }
        }
        lv_rx_err++; eng.retries++; last_lock = 0;
        sprintf(s, "RX burst %.2f s did not decode: %d OFDM frames seen, %d bad", (double)(b - a) / eng.fs, ev->n_found, ev->n_bad);
        logf1(s); event('X', "burst lost"); strcpy(status, "frame lost");
    }
    free(x);
}

static void css_on_pkt(void *u, const csl_packet *p)
{
    char s[300];
    int node = (int)sf_num("general.node_id"), n;
    (void)u;
    if (p->src == node) {
        lv_rx_own++;
        sprintf(s, "heard own CSS %s seq %d: %d B, %d frame(s)", csl_type_name(p->type), p->seq, p->len, p->frames);
        logf1(s); event('O', "own TX echo");
        return;
    }
    if (p->have_ppm) drift_learn(p->ppm, "css chirp grid", 0.5);
    if (p->dst != node && p->dst != 15) {
        sprintf(s, "css rx: %s from node %d for node %d (not us)", csl_type_name(p->type), p->src, p->dst); logf1(s);
        return;
    }
    lv_rx_frames++; lv_css_pkts++; eng.rx_msgs++;
    n = p->len > RK_MAX_MSG ? RK_MAX_MSG : p->len;
    memcpy(lasttext, p->data, (size_t)n); lasttext[n] = 0;
    last_lock = 1; eng.rx_ok = 1; eng.rx_len = n;
    sprintf(s, "RX ok (CSS): node %d -> %d %s seq %d, %d B, %d frame(s), MF snr %.1f dB, sync %.2f%s",
            p->src, p->dst, csl_type_name(p->type), p->seq, p->len, p->frames, p->snr_db, p->sync_score, p->decoder ? " (short frame)" : "");
    logf1(s); event('R', p->len ? lasttext : csl_type_name(p->type)); strcpy(status, "link up");
    if (p->type == 1 && n > 0) udp_deliver((const char *)p->data, n);
}

static void tx_topup(void)
{
    long k;
    while (txq && txq_pos < txq_n && aio_tx_pending() < 4L * eng.fs) {
        k = txq_n - txq_pos > 8192 ? 8192 : txq_n - txq_pos;
        k = aio_tx_push(txq + txq_pos, 0, k);
        if (k <= 0) break;
        txq_pos += k;
    }
    if (txq && txq_pos >= txq_n) { free(txq); txq = 0; txq_n = txq_pos = 0; }
}

static int tx_busy(void) { return (txq && txq_pos < txq_n) || aio_tx_pending() > 0 || aio_tx_total() < tx_end_mark; }

/* queue x[n] (already levelled; taken over) after the inter-frame gap; returns the raw RX index it enters the line */
static long tx_queue(float *x, long n)
{
    static float z[4096];
    long queued_end = aio_tx_total() + aio_tx_pending(), gap, k, start;
    /* inter-frame gap: the receiver closes a burst after 0.3 s of quiet and decodes one frame per burst */
    gap = tx_end_mark - aio_tx_latency() + (long)(0.45 * eng.fs) - queued_end;
    while (gap > 0) { k = gap > 4096 ? 4096 : gap; aio_tx_push(z, 0, k); gap -= k; }
    start = aio_rx_total() + aio_tx_pending() + aio_tx_latency();
    tx_end_mark = aio_tx_total() + aio_tx_pending() + n + aio_tx_latency();
    free(txq); txq = x; txq_n = n; txq_pos = 0;
    tx_topup();
    return start;
}

static void live_poll(void)
{
    static float fb_[4096], ff[4096], cf[4200];
    static double cd[4200];
    ofdm_rxs_event ev;
    const char *e;
    long n, k, n2;
    if (!live) return;
    aio_wake_clear();
    e = aio_error();
    if (e[0] && strcmp(e, live_err_seen)) { strcpy(live_err_seen, e); logf1(e); strcpy(status, "audio error"); }
    if (power && rx_mode != modsel) live_rxs_reset();          /* modulation switched while running */
    while ((n = aio_rx_read(fb_, 0, 4096)) > 0) {
        for (k = 0; k < n; k++) {
            double x = fb_[k], y = biq_run(&bq_lp, biq_run(&bq_hp, x)), a = fabs(x);
            ff[k] = (float)y;
            if (a > blk_pk) blk_pk = a;
            if (a >= 0.999) lv_clip++;
            blk_acc += y * y;
            if (++blk_n == eng.fs / 20) {        /* 50 ms block */
                double rms = sqrt(blk_acc / (double)blk_n);
                long at = lv_fed + k;
                int own = own_b >= 0 && at >= own_a && at < own_b;
                lv_rms = db(rms);
                lv_peak = db(blk_pk) > lv_peak - 3.0 ? db(blk_pk) : lv_peak - 3.0;
                recent[recent_i] = rms; recent_i = (recent_i + 1) % 10;
                if (own) lv_own = lv_rms;
                else { floor_hist[floor_i] = rms; floor_i = (floor_i + 1) % LV_NB; if (floor_n < LV_NB) floor_n++; }
                blk_acc = 0.0; blk_pk = 0.0; blk_n = 0;
                gate_due = 1;
            }
        }
        /* onto the peer's clock, then the receivers */
        n2 = drift_run(&lv_drs, ff, (int)n, cf, 4200);
        for (k = 0; k < n2; k++) { cd[k] = cf[k]; if (cring) cring[(lv_cfed + k) % ccap] = cf[k]; }
        if (power && modsel == 1 && rxs) {
            ofdm_rxs_feed(rxs, cd, n2);
            while (ofdm_rxs_pop(rxs, &ev)) live_event(&ev, 0);
        }
        if (power && modsel == 0 && crx)
            csl_rx_feed(crx, cf, (int)n2, own_cb >= 0 && lv_cfed < own_cb && lv_cfed + n2 > own_ca);
        lv_fed += n; lv_cfed += n2;
        if (gate_due) { gate_due = 0; gate_update(); }      /* after the feed: the receiver has seen this chunk */
    }
    tx_topup();
    if (ctl_sendwait_pending() && !tx_busy()) ctl_txdone();
    if (!headless && mono_s() - lv_spec_t > 0.25) {         /* spectrograph: the last 2 s heard, 4 times a second */
        static float hist[96000];
        long h = aio_history(hist, eng.fs * 2 > 96000 ? 96000 : eng.fs * 2);
        for (k = 0; k < h; k++) eng.ch[k] = hist[k];
        eng.n_ch = h; eng.peak_db = lv_peak; eng.clips = (int)lv_clip;
        rk_spectrogram(&eng);
        lv_spec_t = mono_s();
    }
}

static void live_close(void)
{
    char s[160];
    if (!live) return;
    rng_cancel();
    aio_close();
    live = 0; audio_open = 0; power = 0;
    free(rxs_mem); rxs_mem = 0; rxs = 0;
    csl_rx_free(crx); crx = 0;
    free(txq); txq = 0; txq_n = txq_pos = 0;
    plat_fds[FD_AIO] = -1;
    sprintf(s, "audio closed: %ld frames sent, %ld received, %ld lost bursts, %ld re-decoded on the peer's clock",
            lv_tx_frames, lv_rx_frames, lv_rx_err, lv_redecoded);
    logf1(s); strcpy(status, "idle");
}

static int live_open(const char *rx, const char *tx, char *err, int errlen)
{
    char s[600];
    live_close();
    if (aio_open(rx, tx, eng.fs, err, errlen) != 0) return -1;
    live = 1; audio_open = 1;
    lv_fed = lv_cfed = 0; lv_clip = 0; floor_n = floor_i = recent_i = 0; memset(recent, 0, sizeof recent); rxs_thr = 0.0;
    own_a = own_b = own_ca = own_cb = -1; blk_acc = blk_pk = 0.0; blk_n = 0;
    lv_peak = lv_rms = lv_floor = lv_own = -120.0; live_err_seen[0] = 0;
    lv_tx_frames = lv_rx_frames = lv_rx_err = lv_rx_own = lv_redecoded = lv_css_pkts = 0; tx_end_mark = 0;
    /* a new device pair is a new peer: start from the fixed correction (DRIFT <ppm>) or none (auto) */
    if (drift_auto) { link_ppm = 0.0; drift_n = 0; strcpy(drift_src, "none"); }
    drift_init(&lv_drs, drift_auto ? 0.0 : link_ppm);
    live_rxs_reset();
    plat_fds[FD_AIO] = aio_wake_fd();
    sprintf(s, "audio open: rx=%.250s tx=%.250s @ %d Hz%s", aio_rx_addr(), aio_tx_addr(), aio_rate(),
            aio_rx_iq() || aio_tx_iq() ? " (I/Q: real modem on I, TX as analytic signal)" : "");
    logf1(s);
    if (aio_error()[0]) logf1(aio_error());
    strcpy(status, "audio open");
    return 0;
}

static void live_power(int on)
{
    if (on && !power) {
        sf_apply();                              /* settings set while off reach the engine now */
        power = 1;
        live_rxs_reset();
        strcpy(status, "modem started");
        logf1(modsel == 0 ? "modem started: receiving CSS" : "modem started: receiving OFDM");
    } else if (!on && power) {
        power = 0; strcpy(status, live ? "audio open" : "idle"); logf1("modem stopped");
        csl_rx_free(crx); crx = 0;
    }
}

static int live_send(const char *m)
{
    char s[240];
    long nt, i, start, first = 0;
    double pk = 0.0, amp, sc;
    float *buf;
    unsigned char dirs[4096];
    int n, nd = 0;
    if (!live) return 0;
    if (!strcmp(aio_tx_addr(), "none")) { logf1("no TX device open (AUDIO OPEN <rx> <tx>)"); return 1; }
    if (!power) { logf1("modem is off: Start modem (POWER ON) first"); strcpy(status, "modem off"); return 1; }
    if (modsel == 2) { logf1("complex (I/Q) PHY: not in the C89 build yet (the real modem rides on I)"); return 1; }
    if (rng_busy()) { logf1("ranging in progress: TX refused"); return 1; }
    if (txq && txq_pos < txq_n) { logf1("TX busy: the previous transmission is still being queued"); return 1; }
    n = (int)strlen(m);
    if (modsel == 0) {
        csl_cfg c;
        unsigned char raw[CSL_MAX_PKT];
        int nr;
        css_cfg_get(&c);
        if (n > CSL_MAX_PKT - 3) n = CSL_MAX_PKT - 3;
        nr = csl_pack((int)sf_num("general.node_id"), (int)sf_num("general.peer_id"), 1, css_seq++ & 15, (const unsigned char *)m, n, raw);
        nt = csl_tx_len(&c, nr);
        buf = nt > 0 ? (float *)malloc(sizeof(float) * (size_t)nt) : 0;
        if (!buf || csl_tx_build(&c, raw, nr, buf, nt, &first, dirs, (int)sizeof dirs, &nd) != nt) { free(buf); logf1("CSS TX: encode failed (geometry?)"); return 1; }
        amp = sf_num("css.amplitude");
        pk = 1.0;
    } else {
        if (n > eng.cap_bytes) n = eng.cap_bytes;
        nt = n > 0 ? ofdm_dx_tx_frame(eng.dx, (int)(eng.seq & 255u), 0, (const unsigned char *)m, n, eng.tx, RK_MAX_SAMPLES) : -1;
        eng.seq++;
        if (nt <= 0) { logf1("TX: encode failed"); return 1; }
        buf = (float *)malloc(sizeof(float) * (size_t)nt);
        if (!buf) { logf1("TX: out of memory"); return 1; }
        for (i = 0; i < nt; i++) { buf[i] = (float)eng.tx[i]; if (fabs(eng.tx[i]) > pk) pk = fabs(eng.tx[i]); }
        amp = sf_num("ofdm.amplitude");
    }
    if (amp <= 0.0) amp = 0.3;
    sc = pk > 1e-12 ? amp / pk : 0.0;
    for (i = 0; i < nt; i++) buf[i] = (float)(buf[i] * sc);
    start = tx_queue(buf, nt);
    own_a = start - eng.fs / 4; own_b = start + nt + eng.fs / 2;        /* device latency is an estimate */
    {   /* the same window on the corrected stream the receivers hear */
        double cs = (double)lv_cfed + (double)(start - lv_fed) / lv_drs.step;
        own_ca = (long)cs - eng.fs / 4; own_cb = (long)(cs + nt / lv_drs.step) + eng.fs / 2;
        if (crx && nd) csl_rx_tx(crx, (long)(cs + first / lv_drs.step), nd, dirs);
    }
    eng.tx_msgs++; lv_tx_frames++;
    eng.air_s = (double)nt / eng.fs; clock_s += eng.air_s;
    sprintf(s, "TX %s: %d B, %.2f s on air, peak %.3f FS", modsel == 0 ? "CSS packet" : "OFDM", n, eng.air_s, amp);
    logf1(s); event('T', m); strcpy(status, "transmitting");
    return 1;
}

/* I/O type -> the (rx, tx) addresses Open audio uses (the Qt app's iotype.resolve) */
static const char *sv(const char *key, const char *dflt)
{
    int i = sf_find(key);
    return i >= 0 && setv[i][0] ? setv[i] : dflt;
}

static void iot_from_setting(void)
{
    const char *t = sv("output.io_type", "audio");
    iotsel = !strcmp(t, "gnuradio") ? 2 : !strcmp(t, "libsdr") ? 3 : 1;
}

static int io_resolve(char *rx, char *tx, char *err, int errlen)
{
    const char *loc = sv("output.location", "local"), *fmt = sv("output.gr_format", "cf32");
    switch (iotsel) {
    case 0: strcpy(rx, "loop:"); strcpy(tx, "loop:-60"); return 0;
    case 2:
        if (!strcmp(loc, "remote")) {
            sprintf(rx, "gr:%.100s:%d%s", sv("output.host", "127.0.0.1"), (int)sf_num("output.port"), strcmp(fmt, "sc16") ? "" : "/sc16");
            strcpy(tx, rx); return 0;
        }
        if (aio_gr_local((int)sf_num("output.gr_nodes"), (int)sf_num("output.gr_base_port"), eng.fs, fmt, sf_num("output.gr_noise_amp"),
                         (int)sf_num("output.gr_node"), rx, 200, err, errlen) != 0) return -1;
        strcpy(tx, rx); return 0;
    case 3:
        if (!strcmp(loc, "remote")) { sprintf(err, "%.*s", errlen - 1, "remote libsdr (rtl_tcp) is not supported yet"); return -1; }
        sprintf(rx, "rtlsdr:%gM,g=%g", sf_num("output.sdr_freq_mhz"), sf_num("output.sdr_gain_db"));
        if ((int)sf_num("output.sdr_ppm")) sprintf(rx + strlen(rx), ",p=%d", (int)sf_num("output.sdr_ppm"));
        if ((int)sf_num("output.sdr_device")) sprintf(rx + strlen(rx), ",d=%d", (int)sf_num("output.sdr_device"));
        strcpy(tx, dev_tx); return 0;
    default: strcpy(rx, dev_rx); strcpy(tx, dev_tx); return 0;
    }
}

static int gui_audio_open(void)
{
    char rx[220], tx[220], err[300];
    if (io_resolve(rx, tx, err, sizeof err) != 0 || live_open(rx, tx, err, sizeof err) != 0) {
        char s[340]; sprintf(s, "audio open failed: %.300s", err); logf1(s); strcpy(status, "audio failed"); return -1;
    }
    return 0;
}

/* GUI device pickers: DEVICES, split into sources and sinks */
#define MAXDEV 48
static char dev_lbl[2][MAXDEV][80], dev_adr[2][MAXDEV][200];
static const char *dev_lp[2][MAXDEV];
static int ndev[2], dev_sel[2];

static void dev_refresh(void)
{
    char *buf = (char *)malloc(32768), *p, *nl, m[80];
    int k;
    if (!buf) return;
    ndev[0] = ndev[1] = 0;
    aio_devices(buf, 32768);
    for (p = buf; (nl = strchr(p, '\n')) != 0; p = nl + 1) {
        char *a, *sp;
        int side;
        *nl = 0;
        side = !strncmp(p, "sink ", 5);
        a = strchr(p, ' ');
        if (!a || ndev[side] >= MAXDEV) continue;
        a++;
        sp = strstr(a, "  ");
        k = ndev[side];
        strncpy(dev_adr[side][k], a, sizeof dev_adr[side][k] - 1);
        if (sp && sp - a < (long)sizeof dev_adr[side][k]) dev_adr[side][k][sp - a] = 0;
        sprintf(dev_lbl[side][k], "%.30s %.46s", dev_adr[side][k], sp ? sp + 2 : "");
        dev_lp[side][k] = dev_lbl[side][k];
        ndev[side]++;
    }
    free(buf);
    for (k = 0; k < 2; k++) {                    /* keep the current pick selected */
        int i;
        dev_sel[k] = 0;
        for (i = 0; i < ndev[k]; i++) if (!strcmp(dev_adr[k][i], k ? dev_tx : dev_rx)) dev_sel[k] = i;
    }
    sprintf(m, "devices: %d inputs, %d outputs", ndev[0], ndev[1]); logf1(m);
}

/* ======================= TCP control port (the Qt app's --control-port, engine/control.py) ======================= */
#define NCLI 4
typedef struct { int fd, n, events, wait_tx; char in[8192], peer[64]; } tcpcli;
static tcpcli cli[NCLI];
static char tcp_bound[96];
static unsigned long allow_net[16], allow_mask[16];
static int n_allow;

static void send_text(int fd, const char *s, long n)
{
    while (n > 0) {
        long k = (long)send(fd, s, (size_t)n, 0);
        if (k <= 0) { if (k < 0 && errno == EINTR) continue; return; }
        s += k; n -= k;
    }
}

static void co(const char *s)
{
    if (ctl_cur < 0) { ser_line_out(s); return; }
    if (cli[ctl_cur].fd >= 0) { send_text(cli[ctl_cur].fd, s, (long)strlen(s)); send_text(cli[ctl_cur].fd, "\n", 1); }
}

static void ctl_set_events(int on) { if (ctl_cur >= 0) cli[ctl_cur].events = on; }

static void ctl_events_line(const char *s)
{
    int i;
    for (i = 0; i < NCLI; i++) if (cli[i].fd >= 0 && cli[i].events) { send_text(cli[i].fd, s, (long)strlen(s)); send_text(cli[i].fd, "\n", 1); }
}

static int ctl_sendwait(void)
{
    if (!live || !power) return 0;               /* the loopback demo transfers synchronously */
    if (ctl_cur < 0) ser_wait_tx = 1; else cli[ctl_cur].wait_tx = 1;
    return 1;
}

static int ctl_sendwait_pending(void)
{
    int i;
    if (ser_wait_tx) return 1;
    for (i = 0; i < NCLI; i++) if (cli[i].fd >= 0 && cli[i].wait_tx) return 1;
    return 0;
}

static void ctl_txdone(void)
{
    int i;
    if (ser_wait_tx) { ser_wait_tx = 0; ser_line_out("OK txdone"); }
    for (i = 0; i < NCLI; i++) if (cli[i].fd >= 0 && cli[i].wait_tx) { cli[i].wait_tx = 0; send_text(cli[i].fd, "OK txdone\n", 10); }
}

static void parse_allow(const char *s)
{
    char buf[256], *t;
    n_allow = 0;
    strncpy(buf, s, sizeof buf - 1); buf[sizeof buf - 1] = 0;
    for (t = strtok(buf, ",; "); t && n_allow < 16; t = strtok(0, ",; ")) {
        char *sl = strchr(t, '/');
        struct in_addr a;
        int bits = 32;
        if (sl) { *sl = 0; bits = atoi(sl + 1); }
        if (inet_pton(AF_INET, t, &a) != 1 || bits < 0 || bits > 32) continue;
        allow_mask[n_allow] = bits ? 0xFFFFFFFFUL << (32 - bits) & 0xFFFFFFFFUL : 0;
        allow_net[n_allow] = (unsigned long)ntohl(a.s_addr) & allow_mask[n_allow];
        n_allow++;
    }
}

static int tcp_open(const char *bind_addr, int port)
{
    struct sockaddr_in a;
    char s[200];
    int one = 1, i;
    for (i = 0; i < NCLI; i++) cli[i].fd = -1;
    if (tcp_lfd >= 0) return 0;
    memset(&a, 0, sizeof a); a.sin_family = AF_INET; a.sin_port = htons((unsigned short)port);
    if (!bind_addr || !*bind_addr || !strcmp(bind_addr, "localhost")) bind_addr = "127.0.0.1";
    if (inet_pton(AF_INET, bind_addr, &a.sin_addr) != 1) { sprintf(s, "control port: bad bind address %.60s (IPv4 only)", bind_addr); logf1(s); return -1; }
    tcp_lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (tcp_lfd >= 0) setsockopt(tcp_lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (tcp_lfd < 0 || bind(tcp_lfd, (struct sockaddr *)&a, sizeof a) != 0 || listen(tcp_lfd, 8) != 0) {
        sprintf(s, "control port: cannot listen on %.60s:%d (%.60s)", bind_addr, port, strerror(errno)); logf1(s);
        if (tcp_lfd >= 0) close(tcp_lfd);
        tcp_lfd = -1; return -1;
    }
    fcntl(tcp_lfd, F_SETFL, O_NONBLOCK);
    plat_fds[FD_TCP] = tcp_lfd;
    parse_allow(sv("remote.allow", ""));
    sprintf(tcp_bound, "%.60s:%d", bind_addr, port);
    sprintf(s, "control port listening on %s (no authentication; %s)", tcp_bound,
            !strcmp(bind_addr, "127.0.0.1") ? "LOCALHOST ONLY" : n_allow ? "host filter remote.allow" : "OPEN TO THE NETWORK");
    logf1(s);
    return 0;
}

static void cli_close(int i)
{
    char s[120];
    if (cli[i].fd < 0) return;
    close(cli[i].fd); cli[i].fd = -1; plat_fds[FD_CLI + i] = -1;
    sprintf(s, "control client %.60s gone", cli[i].peer); logf1(s);
}

static void tcp_poll(void)
{
    int i;
    if (tcp_lfd < 0) return;
    for (;;) {                                   /* new clients */
        struct sockaddr_in pa;
        socklen_t pl = sizeof pa;
        struct timeval tv;
        char s[160];
        int fd = accept(tcp_lfd, (struct sockaddr *)&pa, &pl), one = 1, ok = !n_allow, k;
        if (fd < 0) break;
        for (k = 0; k < n_allow; k++) if (((unsigned long)ntohl(pa.sin_addr.s_addr) & allow_mask[k]) == allow_net[k]) ok = 1;
        if (!ok) { send_text(fd, "ERR refused: host not in the control port's host filter\n", 56); close(fd); continue; }
        for (i = 0; i < NCLI && cli[i].fd >= 0; i++) { }
        if (i == NCLI) { send_text(fd, "ERR busy: 4 control clients already connected\n", 47); close(fd); continue; }
        fcntl(fd, F_SETFL, 0);                   /* blocking writes (CAPTURE is MBs), bounded by SO_SNDTIMEO */
        tv.tv_sec = 10; tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
#ifdef SO_NOSIGPIPE
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
        (void)one;
        cli[i].fd = fd; cli[i].n = 0; cli[i].events = 0; cli[i].wait_tx = 0;
        inet_ntop(AF_INET, &pa.sin_addr, cli[i].peer, sizeof cli[i].peer);
        sprintf(cli[i].peer + strlen(cli[i].peer), ":%d", (int)ntohs(pa.sin_port));
        plat_fds[FD_CLI + i] = fd;
        send_text(fd, "OK ne0k-control 1 " CTL_VER "\n", (long)strlen("OK ne0k-control 1 " CTL_VER "\n"));
        sprintf(s, "control client %.60s connected", cli[i].peer); logf1(s);
    }
    for (i = 0; i < NCLI; i++) {                 /* their lines */
        fd_set r;
        struct timeval tv;
        long got;
        char *nl;
        if (cli[i].fd < 0) continue;
        FD_ZERO(&r); FD_SET(cli[i].fd, &r); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(cli[i].fd + 1, &r, 0, 0, &tv) <= 0) continue;
        got = (long)recv(cli[i].fd, cli[i].in + cli[i].n, sizeof cli[i].in - 1 - (size_t)cli[i].n, 0);
        if (got <= 0) { cli_close(i); continue; }
        cli[i].n += (int)got; cli[i].in[cli[i].n] = 0;
        while (cli[i].fd >= 0 && (nl = strchr(cli[i].in, '\n')) != 0) {
            char line[8192];
            int l = (int)(nl - cli[i].in);
            memcpy(line, cli[i].in, (size_t)l); line[l] = 0;
            if (l && line[l - 1] == '\r') line[l - 1] = 0;
            memmove(cli[i].in, nl + 1, (size_t)(cli[i].n - l)); cli[i].n -= l + 1;
            ctl_cur = i; ctl_quit = 0;
            ctl_cmd(line);
            ctl_cur = -1;
            if (ctl_quit) cli_close(i);
        }
        if (cli[i].fd >= 0 && cli[i].n >= (int)sizeof cli[i].in - 1) { co("ERR line too long"); cli_close(i); }
    }
}

static void tcp_close_all(void)
{
    int i;
    for (i = 0; i < NCLI; i++) if (cli[i].fd >= 0) cli_close(i);
    if (tcp_lfd >= 0) { close(tcp_lfd); tcp_lfd = -1; plat_fds[FD_TCP] = -1; }
}

/* ---- commands beyond the serial console's (the Qt control host's actions) ---- */
static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static void cmd_capture(const char *rest)
{
    double secs = rest && *rest ? atof(rest) : 20.0, pk = 0.0;
    long n, got, i, wl, o;
    float *x;
    unsigned char *w;
    char *line, s[160];
    if (!live) { co("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return; }
    if (secs < 1.0) secs = 1.0;
    if (secs > 29.0) secs = 29.0;
    n = (long)(secs * aio_rate());
    x = (float *)malloc(sizeof(float) * (size_t)n);
    w = (unsigned char *)malloc((size_t)(44 + 2 * n));
    line = (char *)malloc((size_t)(4 * ((44 + 2 * n) / 3 + 2) + 32));
    if (!x || !w || !line) { free(x); free(w); free(line); co("ERR out of memory"); return; }
    got = aio_history(x, n);
    for (i = 0; i < got; i++) if (fabs(x[i]) > pk) pk = fabs(x[i]);
    memcpy(w, "RIFF", 4); wl = 36 + 2 * got;
    w[4] = (unsigned char)wl; w[5] = (unsigned char)(wl >> 8); w[6] = (unsigned char)(wl >> 16); w[7] = (unsigned char)(wl >> 24);
    memcpy(w + 8, "WAVEfmt \20\0\0\0\1\0\1\0", 16);
    w[24] = (unsigned char)aio_rate(); w[25] = (unsigned char)(aio_rate() >> 8); w[26] = (unsigned char)(aio_rate() >> 16); w[27] = 0;
    wl = 2L * aio_rate();
    w[28] = (unsigned char)wl; w[29] = (unsigned char)(wl >> 8); w[30] = (unsigned char)(wl >> 16); w[31] = 0;
    w[32] = 2; w[33] = 0; w[34] = 16; w[35] = 0; memcpy(w + 36, "data", 4); wl = 2 * got;
    w[40] = (unsigned char)wl; w[41] = (unsigned char)(wl >> 8); w[42] = (unsigned char)(wl >> 16); w[43] = (unsigned char)(wl >> 24);
    for (i = 0; i < got; i++) {
        double v = x[i] * 32768.0;
        int q = v > 32767.0 ? 32767 : v < -32768.0 ? -32768 : (int)(v < 0 ? v - 0.5 : v + 0.5);
        w[44 + 2 * i] = (unsigned char)(q & 255); w[45 + 2 * i] = (unsigned char)((q >> 8) & 255);
    }
    wl = 44 + 2 * got;
    o = sprintf(line, "capture.wav_b64=");
    for (i = 0; i < wl; i += 3) {
        unsigned long v = (unsigned long)w[i] << 16 | (i + 1 < wl ? (unsigned long)w[i + 1] << 8 : 0) | (i + 2 < wl ? w[i + 2] : 0);
        line[o++] = B64[(v >> 18) & 63]; line[o++] = B64[(v >> 12) & 63];
        line[o++] = i + 1 < wl ? B64[(v >> 6) & 63] : '='; line[o++] = i + 2 < wl ? B64[v & 63] : '=';
    }
    line[o] = 0;
    sprintf(s, "capture.fs=%d", aio_rate()); co(s);
    sprintf(s, "capture.samples=%ld", got); co(s);
    sprintf(s, "capture.first_index=%ld", aio_rx_total() - got); co(s);
    sprintf(s, "capture.end_time=%ld.000", (long)time(0)); co(s);
    sprintf(s, "capture.peak_dbfs=%.1f", db(pk > 1e-9 ? pk : 1e-9)); co(s);
    co(line);
    co("OK");
    free(x); free(w); free(line);
}

static double kv_num(char kv[][2][260], int nk, const char *name, double dflt)
{
    int k;
    for (k = 0; k < nk; k++) if (!strcmp(kv[k][0], name)) return atof(kv[k][1]);
    return dflt;
}

/* ---- RANGE: two-way acoustic ranging (ranging.c), answered when it finishes ---- */
static int rng_who = -3;                         /* -1 serial console, >= 0 TCP client, -2 the GUI, -3 none */
static char rng_last[160] = "";

static long rio_now(void *u) { (void)u; return aio_rx_total(); }
static long rio_hist(void *u, long st, long n, float *o) { (void)u; return aio_history_at(st, n, o); }
static int  rio_play(void *u, const float *x, long n)
{
    float *c = (float *)malloc(sizeof(float) * (size_t)n);
    (void)u;
    if (!c) return -1;
    memcpy(c, x, sizeof(float) * (size_t)n);
    tx_queue(c, n);
    return 0;
}
static int  rio_busy(void *u) { (void)u; return tx_busy(); }

static void rng_line(int who, const char *s)
{
    if (who == -1) ser_line_out(s);
    else if (who >= 0 && who < NCLI && cli[who].fd >= 0) { send_text(cli[who].fd, s, (long)strlen(s)); send_text(cli[who].fd, "\n", 1); }
    else if (who == -2) logf1(s);
}

static void rng_service(void)
{
    static char rows[4096];
    char *p, *nl;
    if (rng_poll(mono_s(), rows, sizeof rows) != 1) return;
    for (p = rows; (nl = strchr(p, '\n')) != 0; p = nl + 1) {
        *nl = 0;
        rng_line(rng_who, p);
        if (!strncmp(p, "range.rtt_s=", 12) || !strncmp(p, "range.turnaround_s=", 19) || !strncmp(p, "range.error=", 12))
            sprintf(rng_last, "%.150s", p + 6);
    }
    if (rng_who != -2) rng_line(rng_who, "OK");
    logf1(rng_last[0] ? rng_last : "ranging finished");
    rng_who = -3;
}

#define RANGE_USAGE "RANGE RESPOND [secs] | INIT [secs] | SOLVE rtt=<s> turn=<s> [ppm=] [speed=343] [bias=m]  [band=lo-hi] [sym=0.3] " \
                    "[amp=0..1] [margin=1] [ppm=] [save=file.wav]  (modem off; RESPOND on one host, then INIT on the other, same band= sym=)"

/* who: -1/-2/>=0 as rng_who.  Returns 1 when the answer comes later (rng_service), 0 when given here. */
static int cmd_range(const char *rest, int who, void (*out)(const char *))
{
    char w[4][64], kv[10][2][260], o[300];
    int nw = 0, nk = 0, k, role;
    const char *p = rest;
    rng_req q;
    rng_io io;
    while (*p) {                                  /* words and key=value pairs */
        char t[300];
        int n = 0;
        while (*p == ' ') p++;
        if (!*p) break;
        while (*p && *p != ' ' && n < 299) t[n++] = *p++;
        t[n] = 0;
        if (strchr(t, '=') && nk < 10) { char *e = strchr(t, '='); *e = 0; sprintf(kv[nk][0], "%.63s", t); sprintf(kv[nk][1], "%.255s", e + 1); nk++; }
        else if (!strchr(t, '=') && nw < 4) { sprintf(w[nw], "%.63s", t); nw++; }
        else { out("ERR " RANGE_USAGE); return 0; }
    }
    for (k = 0; nw && w[0][k]; k++) if (w[0][k] >= 'a' && w[0][k] <= 'z') w[0][k] -= 32;
    if (!nw || nw > 2 || (strcmp(w[0], "RESPOND") && strcmp(w[0], "INIT") && strcmp(w[0], "SOLVE"))) { out("ERR " RANGE_USAGE); return 0; }
#define KV(name, dflt) kv_num(kv, nk, name, dflt)
    if (!strcmp(w[0], "SOLVE")) {
        double rtt = -1e9, turn = -1e9, d;
        for (k = 0; k < nk; k++) {
            if (!strcmp(kv[k][0], "rtt")) rtt = atof(kv[k][1]);
            else if (!strcmp(kv[k][0], "turn")) turn = atof(kv[k][1]);
            else if (strcmp(kv[k][0], "ppm") && strcmp(kv[k][0], "speed") && strcmp(kv[k][0], "bias")) { out("ERR " RANGE_USAGE); return 0; }
        }
        if (rtt < -1e8 || turn < -1e8) { out("ERR rtt= and turn= are required  (" RANGE_USAGE ")"); return 0; }
        d = rng_distance(rtt, turn, KV("speed", RNG_SPEED), KV("ppm", 0.0), KV("bias", 0.0));
        sprintf(o, "range.distance_m=%.3f", d); out(o);
        sprintf(o, "range.flight_ms=%.3f", (rtt - turn) / 2.0 * 1000.0); out(o);
        if (d < 0) out("range.error=negative distance: a burst was mis-timed (check self_db / peer_db)");
        out("OK");
        return 0;
    }
    if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
    if (power) { out("ERR modem is on (POWER OFF first: the link would transmit over the burst)"); return 0; }
    if (!strcmp(aio_tx_addr(), "none")) { out("ERR no TX device open"); return 0; }
    if (rng_busy()) { out("ERR ranging already running"); return 0; }
    memset(&q, 0, sizeof q);
    role = !strcmp(w[0], "RESPOND") ? RNG_RESPOND : RNG_INIT;
    q.role = role;
    q.f_min = sf_num("css.f_min"); q.f_max = sf_num("css.f_max");
    for (k = 0; k < nk; k++) {
        if (!strcmp(kv[k][0], "band")) { if (sscanf(kv[k][1], "%lf-%lf", &q.f_min, &q.f_max) != 2) { out("ERR band=lo-hi (Hz)"); return 0; } }
        else if (!strcmp(kv[k][0], "save")) sprintf(q.save, "%.255s", kv[k][1]);
        else if (strcmp(kv[k][0], "sym") && strcmp(kv[k][0], "amp") && strcmp(kv[k][0], "margin") && strcmp(kv[k][0], "ppm")) { out("ERR " RANGE_USAGE); return 0; }
    }
    q.sym = KV("sym", 0.3); q.amp = KV("amp", sf_num("css.amplitude")); q.ppm = KV("ppm", 0.0);
    q.margin = KV("margin", 1.0); if (q.margin < 0.2) q.margin = 0.2; if (q.margin > 10.0) q.margin = 10.0;
    q.secs = nw > 1 ? atof(w[1]) : 0.0;
    if (role == RNG_RESPOND) {
        if (q.secs <= 0) q.secs = 60.0;
        if (q.secs < 1) q.secs = 1;
        if (q.secs > 600) q.secs = 600;
    }
    else {
        double room = 27.0 - rng_burst_s(aio_rate(), q.sym) - 0.5;   /* the RX history keeps 32 s */
        if (room < 2.0) room = 2.0;
        if (q.secs <= 0) q.secs = 20.0;
        if (q.secs < 2) q.secs = 2;
        if (q.secs > room) q.secs = room;
    }
#undef KV
    io.now = rio_now; io.history = rio_hist; io.play = rio_play; io.tx_busy = rio_busy; io.u = 0;
    if (rng_start(&q, aio_rate(), &io, o, sizeof o) != 0) { char e[340]; sprintf(e, "ERR %.300s", o); out(e); return 0; }
    rng_who = who;
    sprintf(o, "ranging: %s, %g-%g Hz, %.2f s symbols, burst %.2f s", role == RNG_RESPOND ? "responding" : "initiating",
            q.f_min, q.f_max, q.sym, rng_burst_s(aio_rate(), q.sym));
    logf1(o);
    return 1;
}

static void cmd_drift(const char *rest)
{
    char o[200], w[32] = "";
    int k;
    sscanf(rest, "%31s", w);
    for (k = 0; w[k]; k++) if (w[k] >= 'a' && w[k] <= 'z') w[k] -= 32;
    if (!strcmp(w, "AUTO")) { drift_auto = 1; if (live) drift_set(&lv_drs, link_ppm); }
    else if (!strcmp(w, "OFF")) { drift_auto = 0; if (live) drift_set(&lv_drs, 0.0); }
    else if (!strcmp(w, "RESET")) { link_ppm = 0.0; drift_n = 0; strcpy(drift_src, "none"); if (live) drift_set(&lv_drs, 0.0); }
    else if (w[0]) {
        char *end;
        double v = strtod(rest, &end);
        if (end == rest || fabs(v) > 3000.0) { co("ERR DRIFT [AUTO | OFF | RESET | <ppm, the peer's clock against ours>]"); return; }
        drift_auto = 0; link_ppm = v; strcpy(drift_src, "set by hand"); if (live) drift_set(&lv_drs, v);
    }
    sprintf(o, "clock.peer_ppm=%+.1f", link_ppm); co(o);
    sprintf(o, "clock.applied_ppm=%+.1f", live ? drift_ppm(&lv_drs) : 0.0); co(o);
    sprintf(o, "clock.mode=%s", drift_auto ? "auto" : fabs(link_ppm) > 0.0 && strcmp(drift_src, "set by hand") == 0 ? "fixed" : "off"); co(o);
    sprintf(o, "clock.source=%s", drift_src); co(o);
    sprintf(o, "clock.estimates=%d", drift_n); co(o);
    co("OK");
}

static int ctl_more(char *line, char *rest)
{
    char o[400], err[320];
    if (!strcmp(line, "AUDIO")) {
        char w1[16] = "", rx[220] = "", tx[220] = "", *tok[3], *p = rest;
        int nw = 0, k;
        tok[0] = w1; tok[1] = rx; tok[2] = tx;
        while (nw < 3) {                         /* words; "double quoted" keeps spaces (cmd:"arecord -t raw ...") */
            char *d = tok[nw];
            int q = 0, n = 0;
            while (*p == ' ') p++;
            if (!*p) break;
            while (*p && (q || *p != ' ')) { if (*p == '"') q = !q; else if (n < (nw ? 219 : 15)) d[n++] = *p; p++; }
            d[n] = 0; nw++;
        }
        for (k = 0; w1[k]; k++) if (w1[k] >= 'a' && w1[k] <= 'z') w1[k] -= 32;
        if (!strcmp(w1, "CLOSE")) { live_close(); co("OK audio closed"); return 1; }
        if (strcmp(w1, "OPEN")) { co("ERR AUDIO OPEN [<rx> [<tx>]] | AUDIO CLOSE  (use - for none; no addresses: the I/O type's)"); return 1; }
        if (nw == 1) { if (io_resolve(rx, tx, err, sizeof err) != 0) { sprintf(o, "ERR open failed: %.300s", err); co(o); return 1; } }
        else if (nw == 2) strcpy(tx, "-");
        if (live_open(rx, tx, err, sizeof err) != 0) { sprintf(o, "ERR open failed: %.300s", err); co(o); return 1; }
        if (iotsel == 1 || nw > 1) { if (strcmp(rx, "-")) strcpy(dev_rx, rx); if (strcmp(tx, "-")) strcpy(dev_tx, tx); }
        sprintf(o, "OK audio open rx=%.150s tx=%.150s", aio_rx_addr(), aio_tx_addr()); co(o);
    } else if (!strcmp(line, "DEVICES")) {
        char *buf = (char *)malloc(32768), *p, *nl;
        if (!buf) { co("ERR out of memory"); return 1; }
        aio_devices(buf, 32768);
        for (p = buf; (nl = strchr(p, '\n')) != 0; p = nl + 1) { *nl = 0; co(p); }
        free(buf); co("OK");
    } else if (!strcmp(line, "POWER")) {
        if (!strcmp(rest, "ON") || !strcmp(rest, "on")) {
            if (!live) { co("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 1; }
            live_power(1);
        } else if (!strcmp(rest, "OFF") || !strcmp(rest, "off")) live_power(0);
        else { co("ERR POWER ON or POWER OFF"); return 1; }
        sprintf(o, "OK %s", status); co(o);
    } else if (!strcmp(line, "RESTART")) {
        if (!power) { co("ERR modem is off (POWER ON starts it with the current settings)"); return 1; }
        sf_apply(); live_rxs_reset();
        co(sf_changed_ok ? "OK restarted" : "ERR rejected: the OFDM combination does not build (old settings kept)");
    } else if (!strcmp(line, "CAPTURE")) {
        cmd_capture(rest);
    } else if (!strcmp(line, "MIXER")) {
        char op[16] = "GET", side[8] = "", val[32] = "", *out = (char *)malloc(4096), *p, *nl;
        int k;
        sscanf(rest, "%15s %7s %31s", op, side, val);
        for (k = 0; op[k]; k++) if (op[k] >= 'a' && op[k] <= 'z') op[k] -= 32;
        if (!out) { co("ERR out of memory"); return 1; }
        if (strcmp(op, "GET") && (strcmp(op, "SET") && strcmp(op, "MUTE") ? 1 : (strcmp(side, "in") && strcmp(side, "out")) || !val[0])) {
            free(out); co("ERR MIXER [GET] | SET in|out <0..1|N%> | MUTE in|out on|off"); return 1;
        }
        if (aio_mixer(op, strcmp(op, "GET") ? side : "", val, out, 4096, err, sizeof err) != 0) { sprintf(o, "ERR %.300s", err); co(o); free(out); return 1; }
        for (p = out; (nl = strchr(p, '\n')) != 0; p = nl + 1) { *nl = 0; co(p); }
        free(out); co("OK");
    } else if (!strcmp(line, "UDP")) {
        if (!strcmp(rest, "OPEN") || !strcmp(rest, "open")) co(udp_open() == 0 ? "OK udp open" : "ERR UDP port did not open (LOG says why)");
        else if (!strcmp(rest, "CLOSE") || !strcmp(rest, "close")) { udp_close(); co("OK udp closed"); }
        else co("ERR UDP OPEN or UDP CLOSE");
    } else if (!strcmp(line, "TEXT")) {
        if (!*rest) { co("ERR TEXT <message>"); return 1; }
        do_send(rest); sprintf(o, "OK %s", status); co(o);
    } else if (!strcmp(line, "IDENT")) {
        sprintf(o, "DE %.40s", sv("ham.callsign", "NE0K")); do_send(o); co("OK ident sent");
    } else if (!strcmp(line, "SAVE")) {
        save_settings(); co("OK saved");
    } else if (!strcmp(line, "GATE")) {
        if (*rest) { gate_db = atof(rest); gate_force = 1; gate_update(); }
        sprintf(o, "rx.gate_db=%.1f", gate_db); co(o);
        sprintf(o, "rx.gate_dbfs=%.1f", rxs_thr > 0.0 ? db(rxs_thr) : -999.0); co(o);
        co("OK");
    } else if (!strcmp(line, "RANGE")) {
        cmd_range(rest, ctl_cur, co);
    } else if (!strcmp(line, "DRIFT")) {
        cmd_drift(rest);
    } else if (!strcmp(line, "PORT")) {
        co("ERR no virtual serial port in the C89 build: use the data port (NE0K_DATA) or UDP OPEN");
    } else return 0;
    return 1;
}

static void info_more(void)
{
    char o[400];
    const char *e = aio_error();
    sprintf(o, "host=%s", headless ? "c89-headless" : "c89-gui"); co(o);
    sprintf(o, "control.bind=%s", tcp_lfd >= 0 ? tcp_bound : "closed"); co(o);
    sprintf(o, "io_type=%s", IOT[iotsel]); co(o);
    sprintf(o, "audio=%s", live ? "open" : "closed"); co(o);
    if (live) {
        sprintf(o, "audio.rx=%.300s", aio_rx_addr()); co(o);
        sprintf(o, "audio.tx=%.300s", aio_tx_addr()); co(o);
        sprintf(o, "audio.rate=%d", aio_rate()); co(o);
        sprintf(o, "audio.rx.peak_dbfs=%.1f", lv_peak); co(o);
        sprintf(o, "audio.rx.rms_dbfs=%.1f", lv_rms); co(o);
        sprintf(o, "audio.rx.noise_floor_dbfs=%.1f", lv_floor); co(o);
        sprintf(o, "audio.rx.own_tx_rms_dbfs=%.1f", lv_own); co(o);
        sprintf(o, "audio.rx.clipped_total=%ld", lv_clip); co(o);
        sprintf(o, "audio.rx.overflows=%ld", aio_overflows()); co(o);
        sprintf(o, "audio.rx.samples=%ld", aio_rx_total()); co(o);
        sprintf(o, "audio.rx.last_error=%.300s", e[0] ? e : "none"); co(o);
        sprintf(o, "audio.tx.pending_s=%.2f", (double)aio_tx_pending() / aio_rate()); co(o);
    }
    sprintf(o, "modem=%s", power ? "on" : "off"); co(o);
    sprintf(o, "modem.mode=%s", modsel == 0 ? "css" : modsel == 1 ? "ofdm" : "complex"); co(o);
    sprintf(o, "ofdm.grid=n_fft %d cp %g, %g-%g Hz, %d data carriers x %d bit, %d B max payload", eng.par.n_fft, eng.par.cp_ratio,
            eng.par.freq_lo, eng.par.freq_hi, eng.n_bins, eng.bits_per_bin, eng.cap_bytes); co(o);
    sprintf(o, "ofdm.amplitude=%g", sf_num("ofdm.amplitude")); co(o);
    sprintf(o, "rx.gate=%.1f dBFS (%.1f dB over the floor)", rxs_thr > 0.0 ? db(rxs_thr) : -999.0, gate_db); co(o);
    sprintf(o, "link.tx=%ld", lv_tx_frames); co(o);
    sprintf(o, "link.rx=%ld", lv_rx_frames); co(o);
    sprintf(o, "link.rx_lost=%ld", lv_rx_err); co(o);
    sprintf(o, "link.rx_own=%ld", lv_rx_own); co(o);
    sprintf(o, "link.rx_redecoded=%ld", lv_redecoded); co(o);
    sprintf(o, "clock.peer_ppm=%+.1f", link_ppm); co(o);
    sprintf(o, "clock.applied_ppm=%+.1f", live ? drift_ppm(&lv_drs) : 0.0); co(o);
    sprintf(o, "clock.mode=%s", drift_auto ? "auto" : "fixed/off"); co(o);
    sprintf(o, "clock.source=%s (%d estimates)", drift_src, drift_n); co(o);
    {
        csl_cfg c;
        csl_stats st;
        css_cfg_get(&c);
        sprintf(o, "css.geometry=%.3f s symbols, %g-%g Hz, chunk %d B, CRC-%d, %d s per 8-byte frame", c.dur, c.f_min, c.f_max, c.chunk,
                c.crc * 8, (int)((double)csl_tx_len(&c, 8) / c.fs + 0.5)); co(o);
        sprintf(o, "css.rx=%s", crx ? "on" : "off"); co(o);
        if (crx) {
            csl_rx_stats(crx, &st);
            sprintf(o, "css.syncs=%ld", st.syncs); co(o);
            sprintf(o, "css.frames=%ld", st.frames); co(o);
            sprintf(o, "css.frame_errors=%ld", st.frame_errors); co(o);
            sprintf(o, "css.packets=%ld", st.packets); co(o);
            sprintf(o, "css.synced=%d", st.synced); co(o);
            sprintf(o, "css.carrier=%s", st.busy ? "busy" : "idle"); co(o);
            sprintf(o, "css.grids=%d", st.grids); co(o);
            sprintf(o, "css.chirps=own %ld peer %ld echo %ld unknown %ld", st.own, st.peer, st.echo, st.unknown); co(o);
            if (st.have_peer_ppm) { sprintf(o, "css.peer_ppm=%+.1f", st.peer_ppm); co(o); }
            sprintf(o, "css.workspace_mb=%.0f", (double)st.workspace / 1048576.0); co(o);
        }
    }
    sprintf(o, "range.state=%s", rng_state()); co(o);
    if (rng_last[0]) { sprintf(o, "range.last=%s", rng_last); co(o); }
    sprintf(o, "time=%ld", (long)time(0)); co(o);
}

/* everything that is not window input: called whenever plat_wait wakes */
static void bg_poll(void)
{
    static char remote_seen[80];
    char r[80];
    udp_poll(); ser_poll(); dat_poll(); tcp_poll(); live_poll();
    rng_service();
    sprintf(r, "%.8s %.40s %d", sv("remote.enabled", "False"), sv("remote.bind", "127.0.0.1"), (int)sf_num("remote.port"));
    if (strcmp(r, remote_seen)) {                /* Settings > Remote Control: enabled -> listen (closing needs a restart) */
        strcpy(remote_seen, r);
        if (tcp_lfd < 0 && (!strcmp(sv("remote.enabled", "False"), "True") || !strcmp(sv("remote.enabled", "False"), "true")))
            tcp_open(sv("remote.bind", "127.0.0.1"), (int)sf_num("remote.port") > 0 ? (int)sf_num("remote.port") : 5555);
    }
    plat_timeout_ms = live ? 100 : dat_timeout_ms;
    if (dat_timeout_ms && dat_timeout_ms < plat_timeout_ms) plat_timeout_ms = dat_timeout_ms;
    if (headless && !plat_timeout_ms) plat_timeout_ms = 1000;
}

/* --headless: no window.  Sleeps on the same descriptors the window layer would. */
static void headless_wait(void)
{
    fd_set r;
    struct timeval tv;
    int i, mx = udp_fd;
    FD_ZERO(&r);
    if (udp_fd >= 0) FD_SET(udp_fd, &r);
    for (i = 0; i < PLAT_NFD; i++) if (plat_fds[i] >= 0) { FD_SET(plat_fds[i], &r); if (plat_fds[i] > mx) mx = plat_fds[i]; }
    tv.tv_sec = plat_timeout_ms / 1000; tv.tv_usec = (plat_timeout_ms % 1000) * 1000;
    select(mx + 1, &r, 0, 0, &tv);
}

static volatile int got_term;
static void on_term(int sig) { (void)sig; got_term = 1; }

/* --selftest-live: the streaming path end to end with no hardware (loop: device, AWGN), plus CAPTURE's WAV. */
static int live_selftest(void)
{
    static const double amps[3] = { 0.3, 0.03, 0.006 };
    char err[300], msg[64];
    int k, fails = 0;
    headless = 1;
    if (live_open("loop:", "loop:-66", err, sizeof err) != 0) { printf("open failed: %s\n", err); return 1; }
    live_power(1);
    for (k = 0; k < 3; k++) {
        double t0;
        long before = lv_rx_own;
        int i = sf_find("ofdm.amplitude");
        sprintf(setv[i], "%g", amps[k]);
        sprintf(msg, "ne0k live loop %d amp %g", k, amps[k]);
        t0 = mono_s();                           /* 1 s of room first: the gate learns the floor */
        while (mono_s() - t0 < 1.0) { headless_wait(); bg_poll(); }
        live_send(msg);
        t0 = mono_s();
        while (mono_s() - t0 < 8.0 && lv_rx_own == before) { headless_wait(); bg_poll(); }
        printf("LIVE peak %-6g FS over -66 dBFS AWGN: %s  EVM %.1f%%\n", amps[k], lv_rx_own > before ? "decoded" : "LOST",
               lv_rx_own > before ? lastevm * 100.0 : 0.0);
        if (lv_rx_own == before && k < 2) fails++;
    }
    printf("gate %.1f dBFS, floor %.1f dBFS, overflows %ld\n", db(rxs_thr), lv_floor, aio_overflows());
    live_close();
    /* clock drift: the far end 530 ppm slow (the Bluetooth FM link), a 5-chunk OFDM frame twice.  Our own frames
       are taken as the peer's here (own window cleared), so the chunk timing feeds the clock estimate. */
    if (live_open("loop:", "loop:-66,ppm=-530", err, sizeof err) != 0) { printf("open failed: %s\n", err); return 1; }
    live_power(1);
    sprintf(setv[sf_find("ofdm.amplitude")], "0.3");
    for (k = 0; k < 2; k++) {
        double t0 = mono_s();
        long before = lv_rx_frames;
        while (mono_s() - t0 < 1.0) { headless_wait(); bg_poll(); }
        live_send("ne0k clock drift test: 150 bytes so the link frame spans five OFDM chunk frames, each timed by the "
                  "Schmidl-Cox detector; a line through them is the far clock 0123456789");
        own_ca = own_cb = -1;
        t0 = mono_s();
        while (mono_s() - t0 < 10.0 && lv_rx_frames == before) { headless_wait(); bg_poll(); }
        printf("DRIFT frame %d (far end -530 ppm): %s  EVM %.1f%%  clock estimate %+.1f ppm, applied %+.1f\n", k + 1,
               lv_rx_frames > before ? "decoded" : "LOST", lastevm * 100.0, link_ppm, drift_ppm(&lv_drs));
        if (lv_rx_frames == before) fails++;
    }
    if (fabs(link_ppm + 530.0) > 40.0) { printf("DRIFT estimate off by more than 40 ppm\n"); fails++; }
    live_close();
    /* CSS: one css_modem DATA packet (one 8-byte frame, 0.05 s symbols) through the streaming PLL decoder, far end +300 ppm */
    {
        static const char *css_set[][2] = { { "css.symbol_dur", "0.05" }, { "css.f_min", "400" }, { "css.f_max", "6000" },
                                            { "css.chunk_size", "8" }, { "css.hear_own", "True" }, { "css.amplitude", "0.5" }, { 0, 0 } };
        double t0;
        long before;
        int m = modsel, i2;
        for (i2 = 0; css_set[i2][0]; i2++) { int j = sf_find(css_set[i2][0]); if (j >= 0) strcpy(setv[j], css_set[i2][1]); }
        modsel = 0;
        if (live_open("loop:", "loop:-60,ppm=300", err, sizeof err) != 0) { printf("open failed: %s\n", err); return 1; }
        live_power(1);
        t0 = mono_s();
        while (mono_s() - t0 < 0.5) { headless_wait(); bg_poll(); }
        before = lv_rx_own;
        live_send("hi c89");
        t0 = mono_s();
        while (mono_s() - t0 < 16.0 && lv_rx_own == before) { headless_wait(); bg_poll(); }
        printf("CSS packet (0.05 s symbols, far end +300 ppm, -60 dBFS AWGN): %s\n", lv_rx_own > before ? "decoded" : "LOST");
        if (lv_rx_own == before) fails++;
        live_close();
        modsel = m;
        for (i2 = 0; css_set[i2][0]; i2++) sf_default(sf_find(css_set[i2][0]));
    }
    printf(fails ? "LIVE SELFTEST FAIL\n" : "LIVE SELFTEST PASS\n");
    return fails ? 1 : 0;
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
    if ((i = sf_find("general.modem")) >= 0 && modsel < 2) strcpy(setv[i], modsel == 0 ? "css" : "ofdm_only");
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
        if (sel != modsel) {
            int k = sf_find("general.modem");
            modsel = sel; sprintf(s, "modulation: %s", MODS[sel]); logf1(s);
            if (k >= 0 && sel < 2) strcpy(setv[k], sel == 0 ? "css" : "ofdm_only");
        }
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
            sel = nk_combo(&ctx, IOT, NIOT, iotsel, 22, nk_vec2(220, 110));
            if (sel != iotsel) {
                int k = sf_find("output.io_type");
                iotsel = sel; sprintf(s, "I/O type: %s%s", IOT[sel], live ? " (used at the next Open audio)" : ""); logf1(s);
                if (k >= 0 && sel > 0) strcpy(setv[k], sel == 2 ? "gnuradio" : sel == 3 ? "libsdr" : "audio");
            }
            nk_layout_row_dynamic(&ctx, 18, 1);
            sprintf(s, "%.14s, %.18s", MODS[modsel], LINKM[linksel]);
            reg("mode"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_DIM);
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 284, 1);
        if (nk_group_begin(&ctx, "Audio I/O", NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_NO_SCROLLBAR)) {
            char rxa[220], txa[220], er[300];
            nk_layout_row(&ctx, NK_DYNAMIC, 22, 2, rat2);
            if (live) { strncpy(rxa, aio_rx_addr(), 219); rxa[219] = 0; strncpy(txa, aio_tx_addr(), 219); txa[219] = 0; }
            else if (iotsel == 2) { sprintf(rxa, "gr: %s", sv("output.location", "local")); strcpy(txa, rxa); }
            else if (iotsel == 1 || iotsel == 3 || io_resolve(rxa, txa, er, sizeof er) != 0) { strcpy(rxa, dev_rx); strcpy(txa, dev_tx); }
            if (iotsel == 3 && !live) sprintf(rxa, "rtlsdr:%gM", sf_num("output.sdr_freq_mhz"));
            nk_label_colored(&ctx, "RX", NK_TEXT_LEFT, C_DIM);
            reg("rx");
            if (!live && iotsel == 1 && ndev[0]) {
                sel = nk_combo(&ctx, dev_lp[0], ndev[0], dev_sel[0], 22, nk_vec2(420, 300));
                if (sel != dev_sel[0]) { dev_sel[0] = sel; strcpy(dev_rx, dev_adr[0][sel]); }
            } else nk_label(&ctx, rxa, NK_TEXT_LEFT);
            nk_label_colored(&ctx, "TX", NK_TEXT_LEFT, C_DIM);
            reg("tx");
            if (!live && (iotsel == 1 || iotsel == 3) && ndev[1]) {
                sel = nk_combo(&ctx, dev_lp[1], ndev[1], dev_sel[1], 22, nk_vec2(420, 300));
                if (sel != dev_sel[1]) { dev_sel[1] = sel; strcpy(dev_tx, dev_adr[1][sel]); }
            } else nk_label(&ctx, txa, NK_TEXT_LEFT);
            nk_layout_row_dynamic(&ctx, 24, 2);
            reg("refresh_btn");
            if (nk_button_label(&ctx, "Refresh")) dev_refresh();
            reg("open_btn");
            if (nk_button_label(&ctx, live ? "Close audio" : "Open audio")) { if (live) live_close(); else gui_audio_open(); }
            reg("power_btn");
            if (nk_button_label(&ctx, power ? "Stop modem" : "Start modem")) {
                if (live) live_power(!power);
                else { power = !power; strcpy(status, power ? "modem started" : "idle"); logf1(power ? "modem started (no audio open: loopback demo)" : "modem stopped"); }
            }
            reg("test_btn");
            if (nk_button_label(&ctx, live ? "Send test" : "Test loopback")) do_send("ne0k C89 loopback test 0123456789");
            nk_layout_row_dynamic(&ctx, 18, 1);
            {
                double pk = live ? lv_peak : eng.peak_db;
                lvl = (live || eng.n_ch) ? (nk_size)(pk < -60.0 ? 0 : pk > 0.0 ? 100 : (pk + 60.0) * 100.0 / 60.0) : 0;
                reg("peak");
                nk_progress(&ctx, &lvl, 100, nk_false);
                nk_layout_row_dynamic(&ctx, 18, 3);
                sprintf(s, "%.0f dBFS", pk); if (!live && eng.n_ch == 0) strcpy(s, "-- dBFS");
                reg("peak_lbl"); nk_label(&ctx, s, NK_TEXT_LEFT);
                sprintf(s, "clip %ld", live ? lv_clip : (long)eng.clips);
                reg("clip_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, (live ? lv_clip : eng.clips) ? C_BAD : C_DIM);
                reg("tx_lbl"); nk_label_colored(&ctx, "TX", NK_TEXT_LEFT, (live && aio_tx_pending() > 0) || (!live && last_lock && power) ? C_OK : C_DIM);
                nk_layout_row_dynamic(&ctx, 18, 1);
                if (live) sprintf(s, "floor %.0f  gate %.0f dBFS  rx %ld/%ld", lv_floor, rxs_thr > 0 ? db(rxs_thr) : -99.0, lv_rx_frames, lv_rx_err);
                else strcpy(s, "audio closed (loopback demo)");
                reg("floor_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_DIM);
                if (live && modsel == 0 && crx) {
                    csl_stats st;
                    csl_rx_stats(crx, &st);
                    sprintf(s, "css %s  sync %ld  frames %ld/%ld  pk %ld", st.synced ? "SYNC" : st.busy ? "busy" : "idle", st.syncs, st.frames,
                            st.frames + st.frame_errors, st.packets);
                } else sprintf(s, "css rx off (%s)", modsel == 0 ? "modem off" : "OFDM mode");
                reg("css_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, crx ? C_TXT : C_DIM);
                sprintf(s, "clock %+.0f ppm %s (%s)", link_ppm, drift_auto ? "auto" : "fixed", drift_src);
                reg("clock_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, fabs(link_ppm) > 0.5 ? C_TXT : C_DIM);
                nk_layout_row_dynamic(&ctx, 22, 2);
                reg("range_respond_btn");
                if (nk_button_label(&ctx, rng_busy() ? "Cancel range" : "Range: respond")) {
                    if (rng_busy()) { rng_cancel(); rng_who = -3; logf1("ranging cancelled"); }
                    else cmd_range("RESPOND", -2, logf1);
                }
                reg("range_init_btn");
                if (nk_button_label(&ctx, "Range: initiate") && !rng_busy()) cmd_range("INIT", -2, logf1);
                nk_layout_row_dynamic(&ctx, 18, 1);
                sprintf(s, "%.30s  %.60s", rng_state(), rng_last);
                reg("range_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, rng_busy() ? C_OK : C_DIM);
            }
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
    int i, hold, ctl_port = 0, arg_power = 0, want_udp = 0;
    const char *ctl_bind = "127.0.0.1", *arg_rx = 0, *arg_tx = 0;
    struct nk_allocator al;

    if (argc > 1 && !strcmp(argv[1], "--bench")) {         /* --bench [fs [lo [hi [snr [nfft [pilot]]]]]] */
        return rk_bench(argc > 2 ? atoi(argv[2]) : 22050, argc > 3 ? atof(argv[3]) : 400.0, argc > 4 ? atof(argv[4]) : 3500.0,
                        argc > 5 ? atof(argv[5]) : 25.0, 10.0, argc > 6 ? atoi(argv[6]) : 0, argc > 7 ? atoi(argv[7]) : 0, bench_stdout);
    }
    if (argc > 1 && !strcmp(argv[1], "--cssbench"))        /* --cssbench [dur [frames [snr [trace]]]] */
        return rk_css_bench(argc > 2 ? atof(argv[2]) : 0.15, argc > 3 ? atoi(argv[3]) : 3, argc > 4 ? atof(argv[4]) : 10.0,
                            argc > 5 ? atoi(argv[5]) : 0, bench_stdout);
    if (argc > 1 && !strcmp(argv[1], "--selftest")) return rk_selftest();
    signal(SIGPIPE, SIG_IGN);                          /* a control client that hangs up must not kill the modem */
    aio_set_exe(argv[0]);
    if (rk_open(&eng, 48000) != 0) { fprintf(stderr, "engine init failed\n"); return 1; }
    sf_init();
    /* the Qt app's gui flags: --rx --tx --control-port --control-bind; plus --headless, --power, --udp */
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--headless")) headless = 1;
        else if (!strcmp(argv[i], "--selftest-live")) return live_selftest();
        else if (!strcmp(argv[i], "--control-port") && i + 1 < argc) ctl_port = atoi(argv[++i]);
        else if (!strncmp(argv[i], "--control-port=", 15)) ctl_port = atoi(argv[i] + 15);
        else if (!strcmp(argv[i], "--control-bind") && i + 1 < argc) ctl_bind = argv[++i];
        else if (!strncmp(argv[i], "--control-bind=", 15)) ctl_bind = argv[i] + 15;
        else if (!strcmp(argv[i], "--rx") && i + 1 < argc) arg_rx = argv[++i];
        else if (!strcmp(argv[i], "--tx") && i + 1 < argc) arg_tx = argv[++i];
        else if (!strcmp(argv[i], "--power")) arg_power = 1;
        else if (!strcmp(argv[i], "--udp")) want_udp = 1;
    }
    if (!ctl_port && getenv("NE0K_CONTROL")) ctl_port = atoi(getenv("NE0K_CONTROL"));
    if (getenv("NE0K_CONTROL_BIND")) ctl_bind = getenv("NE0K_CONTROL_BIND");
    if (!headless) {
        if (!fb_alloc(ww, wh)) return 1;
        if (plat_open(ww, wh, 640, 480, "NE0K Modem (C89 / Nuklear)") != 0) {
            if (ctl_port <= 0) return 2;
            fprintf(stderr, "no display: running headless, driven by the control port %d\n", ctl_port);
            headless = 1;
        }
    }
    if (!headless) {
        nkfont.userdata.ptr = 0;
        nkfont.height = (float)FONT_H;
        nkfont.width = text_width;
        al.userdata.ptr = 0; al.alloc = nk_malloc; al.free = nk_mfree;
        if (!nk_init(&ctx, &al, &nkfont)) { fprintf(stderr, "nuklear init failed\n"); return 4; }
        apply_theme();
    }

    logf1(headless ? "NE0K Modem C89: headless, engine ready" : "NE0K Modem C89 / Nuklear: engine ready");
    if (want_udp || getenv("NE0K_UDP")) udp_open();   /* a single-app guest has no command line: env from the kernel cmdline */
    if (getenv("NE0K_SERIAL")) ser_open(getenv("NE0K_SERIAL"));
    if (getenv("NE0K_DATA")) dat_open(getenv("NE0K_DATA"));
    if (ctl_port > 0) tcp_open(ctl_bind, ctl_port);
    if (arg_rx || arg_tx) {
        char err[300], m[340];
        if (live_open(arg_rx ? arg_rx : "-", arg_tx ? arg_tx : "-", err, sizeof err) != 0) { sprintf(m, "audio open failed: %.300s", err); logf1(m); }
        else { iotsel = 1; if (arg_rx) strncpy(dev_rx, arg_rx, sizeof dev_rx - 1); if (arg_tx) strncpy(dev_tx, arg_tx, sizeof dev_tx - 1); }
    }
    if (arg_power && live) live_power(1);
    if (!headless) dev_refresh();
    signal(SIGTERM, on_term); signal(SIGINT, on_term);
    bg_poll();
    while (headless && !quit && !got_term) { headless_wait(); bg_poll(); }
    while (!headless && !quit && !got_term) {
        nk_input_begin(&ctx);
        hold = 0;
        while (!hold && plat_next(&ev)) hold = handle(&ev);
        nk_input_end(&ctx);
        ui(); nk_clear(&ctx);                              /* frame 1 reacts to the input */
        nk_input_begin(&ctx); nk_input_end(&ctx);
        bg_poll();
        ui(); render();                                    /* frame 2 settles popups / focus, is drawn */
        if (hold) continue;                                /* the release is still queued */
        while (!quit && !got_term && plat_wait(udp_fd)) {  /* sleep until input, a descriptor or the timer */
            bg_poll();
            nk_input_begin(&ctx); nk_input_end(&ctx);
            ui(); render();
        }
    }
    live_close();
    aio_gr_stop();
    tcp_close_all();
    udp_close();
    if (!headless) { nk_free(&ctx); plat_close(); }
    rk_close(&eng);
    free(fb);
    return 0;
}
