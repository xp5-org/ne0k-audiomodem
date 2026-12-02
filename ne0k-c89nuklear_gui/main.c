/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* main.c -- ne0k Nuklear demo: the modemgui layout on Nuklear (Immediate-Mode-UI/Nuklear,
 * MIT / public domain).  C89, no Python, no Qt.  Every frame is drawn into a pixel buffer here
 * with the 6x13 font, font.h, and from 150 % zoom the 10x20 font, font10x20.h; plat.h shows it: Xlib on Linux (plat_x11.c), Cocoa on macOS
 * (plat_mac.c, system frameworks only, so the .app needs nothing installed).
 *
 * Layout follows ui_layout.json, which both GUIs are checked against:
 *
 *   bar-menu    File / Edit / Settings / View / Help
 *   bar-status  Modem, DSP, Link type, Link mode, and nothing else
 *   statusbar   the status message, bottom row
 *   where each element goes: ../ne0k-pyqt6-gui/ui_layout.json, checked by regress/layout_regress.py
 *   dock-io     "I/O Type", "Audio I/O" (io), "CPU / DSP", "Link Info" (link_info), "Serial uart info" (uart),
 *               "UDP port" (udp); each folds on its ^ / v title bar (so does the Spectrograph)
 *   centre      tabs: Spectrograph / Event Log / BAT / Log   (dock-*)
 *   bar-pll     PLL / lock bar, FFT colours slider (the spectrograph's palette only)
 *   dialogs     Settings: the pages, fields, notes and menu of settings_tab.h, generated from the definition in
 *               ui/ by gen_settings.py --ui; UI is drawn by ui_look: size, light / dark, UI colours, the
 *               spectrograph's colours, span and refresh rate; RF / TX Rules is built at run time from
 *               txrules/rf_params.json by rfpage.c.  About, Inspect UI names, Calibrate, Protocol charts: the
 *               protocol state machines of modes_tab.h, generated from the rules in modes by modes/mode_uml.py;
 *               Tutorial: the same machines a page a state, MC_PAGES of modes_tab.h
 *   call state  hsl_set_trace hands every OFDM link's handshake states, timeouts and bursts to ct_hook; the
 *               Event Log's Call flow and State chart views draw them
 *
 * No chat console in the GUI: user data comes in and goes out through the UDP data port, the
 * same scheme as the Qt app's UDP port (datagrams to udp.listen_port 5000 are sent, decoded
 * payloads go to udp.dest_port 5001).  The console is a separate demo, demos/udp_chat.
 *
 * Nuklear has no widget names, so reg() records the PySide objectName of each control and its
 * rectangle per frame; Help > Inspect UI names lists them with every text and Settings field under a
 * dot path, a setting's key such as ofdm.freq_lo or else area.section.name, with a Find box, and a click
 * on a row goes to the item; UINAMES on the control port is the same list.
 *
 * The modem behind it is a LOOPBACK (see dsp.h): TX -> AWGN channel -> RX.  `--selftest`
 * runs the engine without a display.  Only the OFDM settings in LIVE[] reach the engine; all
 * other fields are stored in ne0k-nuklear.cfg only and are drawn grey (working directory on
 * Linux, ~/Library/Application Support on macOS).
 */
#define _POSIX_C_SOURCE 200112L        /* sockets + select(); the language stays C89 */
#ifdef __APPLE__
#define _DARWIN_C_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <dirent.h>
#include <sys/socket.h>
#include <termios.h>
#if defined(__APPLE__) && !defined(B115200)
#define B115200 115200      /* Darwin hides the Bn macros under strict _POSIX_C_SOURCE; speed_t is the baud itself there */
#endif
#include <time.h>
#include <sys/times.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <sys/un.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <signal.h>
#include <errno.h>
#include <math.h>
#include <sys/statvfs.h>
#ifdef __APPLE__
#include <sys/sysctl.h>
#include <mach/mach.h>
#endif
#include "plat.h"
#include "font.h"
#include "font10x20.h"
#include "ident.h"

#define NK_IMPLEMENTATION
/* every text Nuklear draws, with its box and its full width before nk_draw_text cuts it to the box: the TEXTS command */
static void txa_note(float x, float y, float w, float h, const char *s, int len, float tw);
#define NK_DRAW_TEXT_HOOK(x, y, w, h, s, len, tw) txa_note(x, y, w, h, s, len, tw)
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
#include "ofdm_live.h"
#include "hs_link.h"
#include "batstore.h"
#include "diagcap.h"
#include "ne0kvoc.h"
#include "spk.h"
char *realpath(const char *path, char *resolved);   /* XSI: hidden by _POSIX_C_SOURCE 200112L on glibc */
int posix_openpt(int flags); int grantpt(int fd); int unlockpt(int fd); char *ptsname(int fd);   /* XSI too: the PORT pty */
#include "iq_link.h"
#include "dx_ec.h"
#include "aio.h"
#include "css_live.h"
#include "lineprobe.h"
#include "drift.h"
#include "ranging.h"
#include "calib.h"
#include "linkcal.h"
#include "fpucheck.h"
#include "volcal.h"
#include "hs_wire.h"
#include "cssbcast.h"
#include "promote.h"
#include "ofdmdet.h"
#include "mesh.h"
#include "hub.h"
#include "rl_live.h"
#include "ofdm_rl.h"
#include "rfpage.h"
#include "txgate.h"
#include "aio_ops.h"
#include "ports.h"
#include "devslot.h"
#include "divrx.h"
#include "sdrsvc.h"
#include "css_sense.h"
#include "modesel.h"
#include "dspbench.h"
#include "bond.h"
#include "screensaver_circles.h"

#ifndef NE0K_DSP_REV
#define NE0K_DSP_REV "unknown"                   /* build.sh passes the git revision of the DSP sources */
#endif
#define MENU_H 30
#define STAT_H 34
#define DLG_MARGIN 16                            /* the main window left showing around a dialog, ui_info */
#define BAR_H 28
#define SB_H 22                                  /* the status bar under bar-pll: the status message, as Qt's statusbar */
#define DOCK_W 244
#define MAXLOG 400
#define MAXREG 400
#define MAXSETF 768     /* settings_tab.h rows; the build fails if they outgrow it */
#define SETLEN 200      /* a value: paths (diag.out_dir, *.link_path, udp.bat_file) need room */

int rk_selftest(void);

/* a setting: page -1 is stored and never drawn; titles "" or the text shown for each of choices; fmt "", or file, folder
   or device, with ":*.ext" for a file filter: a Browse button beside the field */
typedef struct { int page; const char *group, *label, *key; char kind; const char *def, *choices; double lo, hi;
                 const char *titles, *fmt; } SetField;
typedef struct { int page; const char *before, *text; } SetNote;     /* a dim line before the field of key before */
typedef struct { int depth, page, in_menu; const char *label, *name; } SetMenu;   /* page -1: a heading */
typedef struct { const char *key, *when, *vals; } SetShow;  /* key drawn only while when's value is one of vals */
#include "settings_tab.h"
typedef char setf_fits_maxsetf[sizeof SETF / sizeof SETF[0] <= MAXSETF + 1 ? 1 : -1];

static const char *TABN[4] = { "Spectrograph", "Event Log", "BAT", "Log" };
static const char *TABO[4] = { "dock-spectrograph", "dock-event log", "dock-bat", "dock-log" };
/* modsel: the modulation the engine runs, set only by mode_sync() from the settings (the top bar's Modem / DSP /
   waveform, modesel.c); the self-tests switch it for a moment */
#define MOD_RL 3                                 /* repetition BPSK + MRC (rl_live.c): one-way, under the room */
static const char *MODN[4] = { "css", "ofdm", "complex", "robustlink" };
/* Dock device, output.io_type: what Open audio opens when no slot or radio has the main link role; radios are on Radios */
#define NIOT 2
static const char *IOT[NIOT] = { "Loopback, for tests", "Sound cards" };
/* NPAGE, SET_T and the pages drawn their own way come from settings_tab.h: PG_PORTS its fields, then the ports running
   now; PG_LOOK drawn by ui_look; PG_RF by rfpage.c from txrules/rf_params.json */
/* settings the engine really honours (OFDM page) */
static const char *LIVE[48] = { "ofdm.freq_lo", "ofdm.freq_hi", "ofdm.n_fft", "ofdm.cp_ratio",
    "ofdm.pilot_spacing", "ofdm.chunk_bytes", "ofdm.max_bits_per_bin", "ofdm.amplitude", "css.amplitude",
    "udp.listen_host", "udp.listen_port", "udp.dest_host", "udp.dest_port",      /* udp: used on next open */
    "general.carrier_db", "general.carrier_margin_db",                            /* read per window by the power-save gate */
    "output.io_type", "output.location", "output.host", "output.port", "output.gr_node", "output.gr_nodes",
    "output.gr_base_port", "output.gr_format", "output.gr_noise_amp", "output.sdr_freq_mhz", "output.sdr_gain_db",
    "output.sdr_ppm", "output.sdr_device",                                       /* output: used on next Open audio */
    "remote.enabled", "remote.bind", "remote.port", "remote.allow", "ham.callsign",   /* remote: next start */
    "remote.console_mode", "ui.spectrograph",                                     /* the serial console follows it at once */
    "ui.spec_span", "ui.spec_cols", "ui.spec_fft", "ui.spec_rate", "ui.spec_cpu", 0 };   /* the next spectrograph update */
static int is_grid_key(const char *k)          /* rebuilds the engine: applied at once while the modem is off */
{
    return !strncmp(k, "ofdm.", 5) && strcmp(k, "ofdm.amplitude");
}

/* sub: 0, or the name's second part; key: the settings key the widget edits, or 0; win: the window it is drawn in;
   sec: the dock section it is drawn in, its sec- name without sec-, or "" */
typedef struct { const char *name, *sub, *key; struct nk_rect r; char win[24], sec[24]; } Reg;

/* ---- frame buffer / Nuklear plumbing ---- */
static int ww = 800, wh = 600;          /* the layout Nuklear sees: window size / zoom */
static unsigned int *fb;                /* the window's own pixels, phys_w x phys_h; the renderer scales layout units */
static int phys_w = 800, phys_h = 600, fb_zoom = 100;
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
    { "Custom", "your colours (Settings > UI)",
      { {0,0,0}, {12,12,12}, {255,255,255}, {200,200,200}, {255,255,255}, {255,255,255}, {255,255,255}, {210,210,210}, {90,90,90}, {175,175,175} } }
};
static int theme = 0, theme_bak;
static unsigned char custom_bak[NROLE][3];
/* Settings > UI: light / dark, zoom: every widget drawn larger and the text in 10x20 from 150 %, and the spectrograph's
 * own palette, fft_theme: its background and ramp, independent of the UI; the bottom-bar slider sets it too.
 * The spectrograph's detail is settings, Settings > UI: ui.spec_span seconds across, ui.spec_cols columns of a
 * ui.spec_fft point FFT, moved on ui.spec_rate times a second, with ui.spec_cpu the share of the time idle frames may
 * take while it shows.  The plot scrolls at its width over ui.spec_span, in steps of 1 / ui.spec_rate seconds. */
#define SPEC_SPAN_MAX 30                         /* aio.c keeps up to AIO_HISTORY_S of RX, less when memory is small */
#define SPEC_RATE_MAX 60
static int ui_light = 0, ui_light_bak, ui_zoom = 100, ui_zoom_bak, fft_theme = 0, fft_theme_bak;
#define NZOOM 4
static const int ZOOMS[NZOOM] = { 100, 125, 150, 200 };
static const char *ZOOM_N[NZOOM] = { "100 %", "125 %", "150 %", "200 %" };
/* side-panel sections (and the spectrograph) folded with their ^ / v title bars */
enum { SEC_IOT, SEC_AUDIO, SEC_CPU, SEC_LINK, SEC_UART, SEC_UDP, SEC_SPEC, NSEC };
static int sec_open[NSEC] = { 1, 1, 1, 1, 1, 1, 1 };

/* ---- app state ---- */
static rk_engine eng;
static Reg regs[MAXREG];
static int nreg;
static int tab = 0, dlg = 0, setpage = 3, overlay = 1, power = 0, audio_open = 0, show_io = 1;
static int modsel = 1, iotsel = 0, serial_open = 0, quit = 0, follow = 1;
static int msel[MS_NAXES], mexact = 1;             /* the top bar's selection, read back from the settings by mode_sync() */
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
/* RF / TX Rules: the parameter file as last read, and the free-form rf section of the cfg file, kept as text */
static rfp_file rff;
static rfp_vals rfv, rfv_bak;
static int headless;                             /* --headless: no window; log to stdout, driven by the control port */
static fpc_result fpu;                           /* the start-up FPU check: a fault shows beside the audio buttons */
static void fpu_check(void);

static void logf1(const char *s)
{
    if (headless) { printf("%s\n", s); fflush(stdout); }
    dgc_log(s);
    if (nlog == MAXLOG) { memmove(logbuf[0], logbuf[1], sizeof(logbuf[0]) * (MAXLOG - 1)); nlog--; }
    strncpy(logbuf[nlog], s, 95); logbuf[nlog][95] = 0; nlog++;
    log_dirty = 1;
}

static void event(char kind, const char *s)
{
    if (nev == MAXLOG) { memmove(evk, evk + 1, MAXLOG - 1); memmove(evt, evt + 1, sizeof(double) * (MAXLOG - 1));
                         memmove(evs[0], evs[1], sizeof(evs[0]) * (MAXLOG - 1)); nev--; }
    evk[nev] = kind; evt[nev] = clock_s; strncpy(evs[nev], s, 47); evs[nev][47] = 0; nev++;
    /* diag.event_db: the strip's events as LinkEvent rows */
    dgc_event("LinkEvent", kind == 'T' ? "tx" : kind == 'R' ? "rx" : kind == 'H' ? "link" : kind == 'O' ? "own" : kind == 'X' ? "error" : "other", s);
}

/* Inspect UI names, going to an item: its dot path, when the click was, and whether its window still has to scroll to it */
static char un_go[96], un_go_win[24];          /* the window too: a key names both a dock widget and a Settings field */
static double un_go_t;
static int un_seek;
static struct nk_rect un_fr;                    /* the item's box this frame, flashed by render_frame; w 0 for none */
static char un_sec[24], un_sec_win[24];         /* the dock section being drawn and its window */
static void un_reg_path(char *d, const Reg *g);

/* PySide objectName + rectangle of the next widget, for Inspect UI names; key, the settings key it edits.  While Inspect
   is taking the user to this widget, the window or group it is in scrolls so it shows */
static void reg3(const char *name, const char *sub, const char *key)
{
    Reg *g;
    const char *w = ctx.current ? ctx.current->name_string : "";
    char p[96];
    if (nreg >= MAXREG) return;
    g = &regs[nreg++];
    g->name = name; g->sub = sub; g->key = key; g->r = nk_widget_bounds(&ctx);
    sprintf(g->win, "%.23s", w);
    if (!strncmp(name, "sec-", 4)) { sprintf(un_sec, "%.23s", name + 4); sprintf(un_sec_win, "%.23s", w); }
    strcpy(g->sec, strcmp(un_sec_win, w) ? "" : un_sec);
    if (un_seek && !strcmp(w, un_go_win) && ctx.current && ctx.current->layout && ctx.current->layout->offset_y) {
        struct nk_panel *pl = ctx.current->layout;
        un_reg_path(p, g);
        if (!strcmp(p, un_go)) {
            float y = g->r.y - pl->clip.y;
            if (y < 0.0f || g->r.y + g->r.h > pl->clip.y + pl->clip.h) {
                float o = (float)*pl->offset_y + y - 24.0f;
                *pl->offset_y = (nk_uint)(o > 0.0f ? o : 0.0f);
            }
            un_seek = 0;
        }
    }
}
static void reg2(const char *name, const char *sub) { reg3(name, sub, 0); }
static void reg(const char *name) { reg3(name, 0, 0); }
static void reg_k(const char *name, const char *key) { reg3(name, 0, key); }

/* the TEXTS audit: each text of the last frame drawn, in drawing order, cleared with the widget list */
#define MAXTXT 1200
typedef struct { float x, y, w, h, tw; char s[64]; char win[24]; int len; } TxtNote;
static TxtNote txts[MAXTXT];
static int ntxt;
static void txa_note(float x, float y, float w, float h, const char *s, int len, float tw)
{
    TxtNote *t;
    int n = len < (int)sizeof txts[0].s - 1 ? len : (int)sizeof txts[0].s - 1, i;
    if (ntxt >= MAXTXT) return;
    t = &txts[ntxt++];
    t->x = x; t->y = y; t->w = w; t->h = h; t->tw = tw; t->len = len;
    for (i = 0; i < n; i++) t->s[i] = (s[i] == '\n' || s[i] == '\r' || s[i] == '\t') ? ' ' : s[i];
    t->s[n] = 0;
    strncpy(t->win, ctx.current ? ctx.current->name_string : "", sizeof t->win - 1);
    t->win[sizeof t->win - 1] = 0;
}

/* Inspect UI names: each named widget and each text of the last frame, and each Settings page, field and note, under
 * one dot path, its words in lower case joined by _:
 *   ofdm.freq_lo  output.io_type    a widget that edits a setting is the setting's key, the name GET and SET take,
 *                                   on the I/O dock, the top bar or a Settings page alike
 *   io.audio  io.audio.open_btn     otherwise the area, the dock section, then the widget; a section's own bar is
 *                                   area.section
 *   center.event_log.follow         a widget of the centre pane: its tab, then the widget; center.tabs.bat a tab
 *   topbar.modem  topbar.link       the top bar's pickers, a -combo at the end of a name dropped
 *   menu.help.tutorial  about.dsp_libs  settings.tab.hub_spoke  settings.heading.modem_settings
 *   center.text.event_log           a text outside every widget's box: area.text, then its words
 * A text inside a widget's box is that widget's text.  The Settings items the frame did not draw follow, with no box.
 * A click on a row goes there: Settings opens at the page, a section opens, a tab is picked, and the item flashes.
 * The objectName reg() took stays as it was: UI and LAYOUT report it and the tests click by it. */
#define UN_PATH 96
#define UN_TEXT 64
/* kind: 'w' a widget, regs[i]; 't' a text, txts[i]; 'm' a Settings tab or heading, SETMENU[i]; 'f' a Settings field,
   SETF[i]; 'n' a Settings note, SETNOTE[i] */
typedef void (*un_fn)(const char *path, const char *obj, const char *text, const struct nk_rect *r, int kind, int i, void *u);

static void un_slug(char *d, int cap, const char *s, int max)
{
    int n = 0, us = 0, i, c;
    for (i = 0; s[i] && i < max; i++) {
        c = (unsigned char)s[i];
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.')) { us = 1; continue; }
        if (us && n > 0 && d[n - 1] != '.' && c != '.') { if (n >= cap - 2) break; d[n++] = '_'; }
        if (n >= cap - 1) break;
        d[n++] = (char)c; us = 0;
    }
    d[n] = 0;
}

static const char *un_area(const char *win)
{
    static const char *const A[][2] = { { "bar-menu", "menu" }, { "bar-status", "topbar" }, { "statusbar", "statusbar" },
        { "dock-io", "io" }, { "dock-center", "center" }, { "bar-pll", "pll" }, { "dlg-settings", "settings" },
        { "dlg-pick", "pick" }, { 0, 0 } };
    int i;
    if (!strcmp(win, "dlg-info")) return dlg == 2 ? "about" : dlg == 5 ? "calibrate" : dlg == 4 ? "inspect" : dlg == 6 ? "charts" : dlg == 7 ? "tutorial" : "info";
    for (i = 0; A[i][0]; i++) if (!strcmp(win, A[i][0])) return A[i][1];
    return win[0] ? win : "window";
}

/* area.name[.sub]; the name's own area prefix, dlg-, menu., settings- or pick-, is not said twice, nor a -combo
   at its end: topbar.modem */
static void un_path(char *d, const char *area, const char *name, const char *sub)
{
    char a[UN_PATH], b[UN_PATH], c[UN_PATH];
    const char *n = name;
    size_t l;
    if (!strncmp(n, "dlg-", 4)) n += 4;
    if (!strcmp(area, "menu") && !strncmp(n, "menu.", 5)) n += 5;
    if (!strcmp(area, "settings") && !strncmp(n, "settings-", 9)) n += 9;
    if (!strcmp(area, "pick") && !strncmp(n, "pick-", 5)) n += 5;
    l = strlen(n);
    if (l > 6 && l < sizeof c && !strcmp(n + l - 6, "-combo")) { memcpy(c, n, l - 6); c[l - 6] = 0; n = c; }
    un_slug(a, sizeof a, n, 80);
    b[0] = 0;
    if (sub) un_slug(b, sizeof b, sub, 40);
    sprintf(d, "%.20s.%.50s%s%.24s", area, a, b[0] ? "." : "", b);
}

/* the dot path of a registered widget, the rules above */
static void un_reg_path(char *d, const Reg *g)
{
    const char *area = un_area(g->win);
    char a[UN_PATH], n[UN_PATH];
    if (g->key) { sprintf(d, "%.60s%s%.24s", g->key, g->sub ? "." : "", g->sub ? g->sub : ""); return; }
    if (!strncmp(g->name, "sec-", 4)) { un_path(d, area, g->name + 4, g->sub); return; }
    if (!strcmp(area, "center")) {
        if (!strncmp(g->name, "dock-", 5)) { un_path(d, "center.tabs", g->name + 5, g->sub); return; }
        un_slug(n, sizeof n, TABN[tab], 30);
        sprintf(a, "center.%.40s", n);
        un_path(d, a, g->name, g->sub);
        return;
    }
    if (g->sec[0]) {
        un_slug(a, sizeof a, g->sec, 30);
        un_slug(n, sizeof n, g->name, 60);
        if (!strcmp(a, n) && !g->sub) { sprintf(d, "%.20s.%.40s", area, a); return; }
        sprintf(n, "%.20s.%.40s", area, a);
        un_path(d, n, g->name, g->sub);
        return;
    }
    un_path(d, area, g->name, g->sub);
}

/* case aside, the wl characters of w somewhere in h */
static int un_has(const char *h, const char *w, int wl)
{
    int i, j;
    for (i = 0; h[i]; i++) {
        for (j = 0; j < wl && h[i + j]; j++) {
            int x = (unsigned char)h[i + j], y = (unsigned char)w[j];
            if (x >= 'A' && x <= 'Z') x += 'a' - 'A';
            if (y >= 'A' && y <= 'Z') y += 'a' - 'A';
            if (x != y) break;
        }
        if (j == wl) return 1;
    }
    return 0;
}

/* each word of flt, split at spaces, in the path, the objectName or the text */
static int un_match(const char *flt, const char *p, const char *o, const char *t)
{
    const char *s = flt ? flt : "";
    while (*s) {
        int wl;
        while (*s == ' ') s++;
        if (!*s) break;
        for (wl = 0; s[wl] && s[wl] != ' '; wl++) ;
        if (!un_has(p, s, wl) && !un_has(o, s, wl) && !un_has(t, s, wl)) return 0;
        s += wl;
    }
    return 1;
}

/* every item that flt matches, to fn when it is not 0, of the first nr widgets and nt texts; the count */
static int un_walk(const char *flt, int nr, int nt, un_fn fn, void *u)
{
    static char used[MAXTXT];
    char p[UN_PATH], t[UN_TEXT];
    int i, j, k, m = 0;
    if (nr > nreg) nr = nreg;
    if (nt > ntxt) nt = ntxt;
    for (j = 0; j < nt; j++)                     /* the Inspect dialog's own lines are not items */
        used[j] = (char)(dlg == 4 && !strcmp(txts[j].win, "dlg-info"));
    for (i = 0; i < nr; i++) {
        const Reg *g = &regs[i];
        t[0] = 0;
        for (j = 0; j < nt; j++) {
            float cx = txts[j].x + txts[j].w / 2.0f, cy = txts[j].y + txts[j].h / 2.0f;
            if (used[j] || strcmp(txts[j].win, g->win) || cx < g->r.x || cx > g->r.x + g->r.w || cy < g->r.y || cy > g->r.y + g->r.h)
                continue;
            used[j] = 1;
            k = (int)strlen(t);
            if (k < UN_TEXT - 2) sprintf(t + k, "%s%.*s", k ? " " : "", UN_TEXT - 2 - k - (k ? 1 : 0), txts[j].s);
        }
        un_reg_path(p, g);
        if (un_match(flt, p, g->name, t)) { m++; if (fn) fn(p, g->name, t, &g->r, 'w', i, u); }
    }
    for (j = 0; j < nt; j++) {
        struct nk_rect r;
        if (used[j]) continue;
        un_path(p, un_area(txts[j].win), "text", txts[j].s);
        r = nk_rect(txts[j].x, txts[j].y, txts[j].w, txts[j].h);
        if (un_match(flt, p, "", txts[j].s)) { m++; if (fn) fn(p, "", txts[j].s, &r, 't', j, u); }
    }
    /* Settings while its dialog is shut, or the pages it does not show now */
    for (i = 0; SETMENU[i].depth >= 0; i++) {
        const SetMenu *s = &SETMENU[i];
        if (dlg == 1) break;
        un_path(p, "settings", s->page < 0 ? "heading" : "tab", s->page < 0 ? s->label : SET_T[s->page]);
        if (un_match(flt, p, "", s->label)) { m++; if (fn) fn(p, "", s->label, 0, 'm', i, u); }
    }
    for (i = 0; i < nsetf; i++) {
        if (SETF[i].page < 0 || (dlg == 1 && SETF[i].page == setpage)) continue;
        sprintf(p, "%.60s", SETF[i].key);
        sprintf(t, "%.30s  %.14s / %.14s", SETF[i].label, SET_T[SETF[i].page], SETF[i].group);
        if (un_match(flt, p, SETF[i].key, t)) { m++; if (fn) fn(p, SETF[i].key, t, 0, 'f', i, u); }
    }
    for (i = 0; SETNOTE[i].page >= 0; i++) {
        char a[UN_PATH];
        if (dlg == 1 && SETNOTE[i].page == setpage) continue;
        un_slug(a, sizeof a, SET_T[SETNOTE[i].page], 30);
        sprintf(t, "%.40s", a);
        un_path(p, "settings", strcat(t, ".note"), SETNOTE[i].text);
        if (un_match(flt, p, "", SETNOTE[i].text)) { m++; if (fn) fn(p, "", SETNOTE[i].text, 0, 'n', i, u); }
    }
    return m;
}

/* ======================= settings table ======================= */
/* keys merged into one: a settings file, a profile or a SET with the old name sets the new one */
static const char *const SF_RENAMED[][2] = {
    { "css.power_save", "general.power_save" }, { "ofdm.power_save", "general.power_save" },
    { "css.carrier_db", "general.carrier_db" }, { "ofdm.carrier_db", "general.carrier_db" },
    { "css.carrier_margin_db", "general.carrier_margin_db" }, { "ofdm.carrier_margin_db", "general.carrier_margin_db" },
    { 0, 0 } };

static int sf_find(const char *key)
{
    int i, r;
    for (i = 0; i < nsetf; i++) if (!strcmp(SETF[i].key, key)) return i;
    for (r = 0; SF_RENAMED[r][0]; r++)
        if (!strcmp(SF_RENAMED[r][0], key))
            for (i = 0; i < nsetf; i++) if (!strcmp(SETF[i].key, SF_RENAMED[r][1])) return i;
    return -1;
}

/* SETSHOW: 1 when field i is drawn, every row for its key holding; a check box's value counts as True or False */
static int sf_shown(int i)
{
    int r, j;
    for (r = 0; SETSHOW[r].key; r++) {
        const char *v, *p;
        size_t l;
        int hit = 0;
        if (strcmp(SETSHOW[r].key, SETF[i].key) || (j = sf_find(SETSHOW[r].when)) < 0) continue;
        v = setv[j];
        if (SETF[j].kind == 'B') v = (!strcmp(v, "True") || !strcmp(v, "true") || !strcmp(v, "1")) ? "True" : "False";
        l = strlen(v);
        for (p = SETSHOW[r].vals; *p; ) {
            const char *e = strchr(p, '|');
            size_t n = e ? (size_t)(e - p) : strlen(p);
            if (n == l && !strncmp(p, v, n)) { hit = 1; break; }
            p += n + (e ? 1 : 0);
        }
        if (!hit) return 0;
    }
    return 1;
}

static int is_css_key(const char *k)            /* the CSS modem: rebuilt at POWER ON / RESTART */
{
    return !strncmp(k, "css.", 4) && strcmp(k, "css.amplitude") && strcmp(k, "css.decoder");
}

static int is_rl_key(const char *k)             /* RobustLink: rebuilt at POWER ON / RESTART; its level is ofdm.amplitude */
{
    return !strncmp(k, "rl.", 3);
}

/* Keys some c89 code actually reads: keys_read.h, generated from the sources by gen_keys_read.sh (build.sh stops when it is
   stale).  Everything else in the table is stored but has no effect in this build; SET / LIST / DESCRIBE say so. */
#include "keys_read.h"
#include "settings_help.h"
/* keys of the Qt app that pick something the c89 build has only one of: stored for the settings file, never read */
static const char *const NOT_APPLICABLE[][2] = {
    { "css.decoder",     "Qt's offline decoder for one recorded burst; live receive is the matched-filter receiver in both" },
    { "general.channel", "a label in Qt too: no engine code reads it; general.keyup_tone sets the key-up tone" },
    { 0, 0 } };
static const char *not_applicable(const char *k)
{
    int n;
    for (n = 0; NOT_APPLICABLE[n][0]; n++) if (!strcmp(k, NOT_APPLICABLE[n][0])) return NOT_APPLICABLE[n][1];
    return 0;
}
static int is_implemented(const char *k)
{
    int n;
    for (n = 0; KEYS_READ[n]; n++) if (!strcmp(k, KEYS_READ[n])) return 1;
    return 0;
}

static int is_live(int i)
{
    int k;
    for (k = 0; LIVE[k]; k++) if (!strcmp(SETF[i].key, LIVE[k])) return 1;
    return is_css_key(SETF[i].key) || !strncmp(SETF[i].key, "rl.", 3) || !strncmp(SETF[i].key, "ham.", 4) || !strcmp(SETF[i].key, "general.node_id") ||
           !strcmp(SETF[i].key, "general.modem");
}

/* The Qt app's defaults (settings_tab.h is generated from modemcfg.py), for every key.  Until 2026-11-22 the OFDM
   page took rk_defaults (dsp.c: pilot spacing 6, band 200-2700 Hz) instead, so a fresh c89 node laid out other data
   carriers than a fresh Qt node (pilot 8: 44 vs 46 on the ham band) and neither decoded the other's DATA. */
static void sf_default(int i)
{
    strncpy(setv[i], SETF[i].def, SETLEN - 1); setv[i][SETLEN - 1] = 0;
}

static void sf_clamp(int i)
{
    double v;
    char k = SETF[i].kind;
    if (!strcmp(SETF[i].key, "ham.ident_mode") && !strcmp(setv[i], "ham")) strcpy(setv[i], "ascii");   /* the old name */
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
static char sf_reject_why[300];                  /* the last rejection: the keys put back and the engine's code */
static void live_rxs_reset(void);                /* the streaming receiver points into the engine: rebuilt with it */
static void hs_begin(void);                      /* the OFDM handshake (hs_link.c): started with the receivers */
static void sf_apply(void)
{
    static const char *const ok_keys[] = { "ofdm.n_fft", "ofdm.cp_ratio", "ofdm.freq_lo", "ofdm.freq_hi",
                                           "ofdm.pilot_spacing", "ofdm.chunk_bytes", "ofdm.max_bits_per_bin" };
    rk_params p;
    char s[480], was[7][SETLEN];
    int i, k, rc, n;

    sf_changed_ok = 1; sf_reject_why[0] = 0;
    for (i = 0; i < nsetf; i++) sf_clamp(i);
    idn_set_keyup_hz(sf_num("general.keyup_tone_hz"));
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
        for (k = 0; k < 7; k++) { i = sf_find(ok_keys[k]); strcpy(was[k], i < 0 ? "" : setv[i]); }
        sf_from_params(&eng.par);
        n = sprintf(sf_reject_why, "rc=%d", rc);
        for (k = 0; k < 7; k++)
            if ((i = sf_find(ok_keys[k])) >= 0 && strcmp(was[k], setv[i]) && n < (int)sizeof sf_reject_why - 90)
                n += sprintf(sf_reject_why + n, ", %.24s %.20s put back to %.20s", ok_keys[k], was[k], setv[i]);
        sprintf(s, "OFDM settings rejected, the combination does not build (%.300s): kept n_fft %d, %g-%g Hz",
                sf_reject_why, eng.par.n_fft, eng.par.freq_lo, eng.par.freq_hi);
    }
    logf1(s);
}

/* the control reply for a rejected sf_apply: ERR, the keys put back, and what the modem does now */
static const char *sf_reject_reply(const char *now)
{
    static char r[400];
    sprintf(r, "ERR rejected: the OFDM combination does not build (%.300s); %.60s", sf_reject_why, now);
    return r;
}

static void mode_sync(int quiet);
static const char *sv(const char *key, const char *def);
static void sf_init(void)
{
    int i;
    for (i = 0; SETF[i].key && i < MAXSETF; i++) { nsetf = i + 1; sf_default(i); }
    mode_sync(1);
}

/* ---- the top bar's modes (modesel.c, tables from ui_params.json): Modem, DSP (+ its OFDM waveform), Link type,
   Link mode.  They live in the settings only: a pick writes them (mode_pick), and mode_sync reads the bar and modsel
   back, after every load and every SET of a key the mode table writes. ---- */
static const char *ms_get(void *u, const char *k) { int i = sf_find(k); (void)u; return i < 0 ? 0 : setv[i]; }
static void ms_put(void *u, const char *k, const char *v)
{
    int i = sf_find(k);
    (void)u;
    if (i >= 0) { strncpy(setv[i], v, SETLEN - 1); setv[i][SETLEN - 1] = 0; }
}

static void mode_sync(int quiet)
{
    char s[400], mm[240], sm[120];
    int ex;
    ms_upgrade(ms_get, ms_put, 0);
    ex = ms_derive(msel, ms_get, 0);
    modsel = !strcmp(sv("general.phy", "simple"), "complex") ? 2
           : strncmp(sv("general.modem", "css"), "ofdm", 4) ? 0
           : !strcmp(sv("ofdm.waveform", "adaptive"), "robustlink") ? MOD_RL : 1;
    if (!ex && !quiet) {
        ms_mismatches(msel, ms_get, 0, mm, (int)sizeof mm); ms_summary(msel, sm, (int)sizeof sm);
        sprintf(s, "mode: the settings name no top-bar mode (%.200s; nearest %.100s)", mm, sm); logf1(s);
    }
    mexact = ex;
}

/* the user picks option o on axis ax (top bar or MODE): 0, or -1 with the reason in why */
static int mode_pick(int ax, int o, char *why, int cap)
{
    int sel[MS_NAXES], i;
    char s[300], sm[120];
    memcpy(sel, msel, sizeof sel);
    if (ms_pick(sel, ax, o) != 0) { sprintf(s, "%.30s %.30s: %.200s", ms_axis_label(ax), ms_label(ax, o), ms_why_not(sel, ax, o)); strncpy(why, s, (size_t)cap - 1); why[cap - 1] = 0; return -1; }
    i = ms_apply(sel, ms_get, ms_put, 0);
    mode_sync(0);
    ms_summary(msel, sm, (int)sizeof sm);
    sprintf(s, "mode: %.100s%s", sm, power && i ? " (RESTART applies it to the running modem)" : ""); logf1(s);
    if ((i = sf_find("output.io_type")) >= 0 && ms_gate_why(msel, "output.io_type", setv[i])[0]) {
        sprintf(s, "mode: I/O type %.20s: %.200s", setv[i], ms_gate_why(msel, "output.io_type", setv[i])); logf1(s);
    }
    why[0] = 0;
    return 0;
}

static int ms_is_key(const char *key)
{
    return !strcmp(key, "general.phy") || !strcmp(key, "general.modem") || !strcmp(key, "ofdm.waveform") ||
           !strcmp(key, "general.topology") || !strcmp(key, "general.link_type") || !strcmp(key, "ofdm.duplex") ||
           !strcmp(key, "general.sender");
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
   LOG SECTIONS LIST GET SET QUIT.  Decoded messages are held for READ / READTEXT, and streamed after EVENTS 1.
   remote.console_mode picks who sits at the other end: protocol for a program, the default, as above; tty for a person
   at a plain terminal.  In tty mode the console echoes what is typed, takes backspace, DEL, Ctrl-U and Ctrl-C, drops
   escape sequences and shows a prompt.  A typed line is a message to send; a line that starts with / is a command,
   in either case.  Decoded messages print as RX: text, the bytes that do not print shown as '.', each send's outcome
   prints when the link knows it, and a line that arrives while one is being typed prints above the prompt. ---- */
#define CTL_VER "ne0k-nuklear-c89 2"
#define RXKEEP 4096
#define SEND_MAX ((int)IQL_CAPACITY)   /* the buffers: one SEND / WRITE / UDP datagram / data-port message on the complex link;
                                           send_cap() is what the running link takes */
static int send_cap(void);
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
static void diag_attach(void);                   /* diag.* captures: start / keep / restart them */
static char diag_want[600];
static int  ctl_more(char *line, char *rest);    /* the commands below ctl_cmd (audio, power, capture, ...) */
static int  voice_rx(const char *p, int n);      /* the voice channel, Settings > Voice: see voice_start */
static void voice_poll(void);
static void key_poll(void);                      /* Output slots keyed by a serial line */
static void ds_ready(void);                      /* Settings > I/O slots, devslot.h */
static int ds_medium(int use, char *err, int errlen);   /* a GNU Radio radio that starts the medium here */
static int  ds_or(int use, int dir, const char *fallback, char *out, int cap, char *who, int whocap);
static void voice_stop(void);
static int  voice_key(int key, int ch, int down);
static void cmd_voice(char *rest);
static const char *g_argv0 = "ne0k-nuklear";   /* for files beside the program */
static void info_more(void);
static void info_load(void);                   /* INFO load.*: below, beside load_tick */
static int  ctl_sendwait(void);                  /* 1: the OK txdone comes later, when the TX queue drains */
static void ctl_events_line(const char *s);
static void ctl_events_rx(const char *raw_line, const char *p, int n);
static void ctl_events_sent(int ok);
/* live_try's answers, below */
#define LS_NOTLIVE 0
#define LS_SENT 1
#define LS_REFUSED 2
#define LS_WAIT 3
static char ls_why[240];
static int live_try(const char *m, int n);
static int cd_now(void);
static int  tcp_lfd = -1;
static void ctl_set_events(int on);
static void iot_from_setting(void);
static int dat_fd = -1, dat_mode_rts;            /* the data port, below */
static long dat_tx, dat_rx;
static int ser_fd = -1;
static char ser_line[2 * SEND_MAX + 40];           /* a WRITEHEX of SEND_MAX bytes fits */
static int ser_n;
static char ctl_tx[SEND_MAX + 1];                /* the TX buffer: WRITE fills it, RTS 1 sends it */
static int ctl_txn, ctl_rts, ctl_events;
static unsigned char ctl_rx[RXKEEP];
static int ctl_rxn;
static long ser_in, ser_out, ctl_rx_dropped, ctl_tx_count, ctl_rx_count;

static void ser_puts(const char *s)
{
    if (ser_fd >= 0 && write(ser_fd, s, strlen(s)) < 0) { /* port gone: ignore */ }
}

#define TTY_PROMPT "ne0k> "
static int ser_tty;                              /* remote.console_mode tty */
static int ser_in_cmd;                           /* the console's own command is being answered */
static int ser_prompt_up;                        /* the prompt and the typed part are on the terminal's last line */
static int ser_esc, ser_cr;                      /* tty: inside an escape sequence; the last byte was CR */
static int ser_tty_sends;                        /* tty: typed lines whose send outcome is still to print */

static void ser_write(const char *s, int n)
{
    if (ser_fd >= 0 && n > 0 && write(ser_fd, s, (size_t)n) < 0) { /* port gone: ignore */ }
}

static void ser_prompt(void)                     /* tty: the prompt, then what is typed so far */
{
    ser_puts(TTY_PROMPT); ser_write(ser_line, ser_n); ser_prompt_up = 1;
}

static void ser_unprompt(void)                   /* tty: blank the prompt line and go to its start */
{
    int k = (int)strlen(TTY_PROMPT) + ser_n;
    if (!ser_prompt_up) return;
    ser_puts("\r");
    while (k-- > 0) ser_puts(" ");
    ser_puts("\r");
    ser_prompt_up = 0;
}

/* one console line.  In tty mode a line the console's own command did not ask for prints above the prompt, which
   comes back with what is typed so far, except while a SENDWAIT holds the prompt back */
static void ser_line_out(const char *s)
{
    int async = ser_tty && !ser_in_cmd;
    if (async) ser_unprompt();
    ser_puts(s); ser_puts("\r\n");
    if (async && !ser_wait_tx) ser_prompt();
}

static int ser_mode_check(void);                 /* follows remote.console_mode; 1 when it switched to tty */

static void do_sendn(const char *m, int n);
static int tx_all_done(void);
static hub *hbk;                                 /* general.topology hub / hub_relay with ofdm_only: the hub MAC (hub.c) owns the links */
static msh *msk;                                 /* general.topology mesh with ofdm_only: the mesh node, mesh.c, owns its links */
static int hub_dst_next = -1;                    /* the PORT's page address (serial.page_addr ascii) for the next send */
static int hs_last_ok = 1;                       /* the last send's outcome: a hub page's TXDONE / TXFAIL on the PORT */
static int cal_busy(void);
static cbc *bcast;                               /* the CSS broadcast port, below */
static pmc *pm;                                  /* general.modem css_promote_ofdm (promote.c), below */
static ofdet_tap pm_tap;                         /* its passive OFDM detector's audio, MeshNode._detect                   */
static double pm_det_last;
static double mono_s(void);
static void pm_start(void);
static void pm_stop(void);
static int pm_force = -1;                        /* hs_begin for promote: -1 no, 1 initiator, 0 responder */
static int pm_peer = -1;                         /* hs_begin for promote on the mesh: the link's peer, -1 none */
/* Point to point is an ad hoc pair: no peer is configured.  Each end learns the other's id from its first good frame
   (hs_link learn_peer for OFDM, css_peer for CSS) and sends to 15, anyone, until then.  Role auto: the link starts as
   the listener; a send while it is not up holds the message and starts it again as the initiator; a failed start
   listens again and retries after a random 5-15 s, three tries in all, so two ends that send at once part. */
static int css_peer = 15;                        /* CSS point to point: the station heard, 15 = none yet */
static int p2p_init;                             /* role auto: 1 while this end initiates for a held message */
static int p2p_tries;
static double p2p_retry_at;
static unsigned char p2p_hold[HSL_MAX_SEND];
static int p2p_hold_n;
static int p2p_auto(void);
static int p2p_peer(void);
static void p2p_release(void);
static void p2p_failed(void);
static char last_phy[8];                         /* INFO last_rx.phy: css | ofdm */
/* the data port on the CSS modem, SerialBridge over CssLink: framed DATA, the peer's ACK, retries; below live_try */
static int live_try(const char *m, int n);
static int pc_css(void);
static void pc_send(const unsigned char *d, int n);
static void pc_poll(void);
static int pc_rx(const csl_packet *p);
static int pc_on;                                /* a port buffer on its way: airing, or waiting for its ACK */
/* ControlServer on the data port: WRITE / SEND / SENDWAIT / RTS / STATUS act on the PORT while it is open */
static int pty_on, port_wait;                    /* port_wait: a SENDWAIT waits for the port's TXDONE / TXFAIL */
static int port_write(const unsigned char *d, int n);
static const char *port_send(const unsigned char *d, int n);
static void port_rts(int up);
static void port_status_co(void);
static void port_done(int ok);
static void ctl_txdone(int ok);
static void pc_reset(void);
static hsl *hsk;                                 /* the point-to-point OFDM link, hs_begin */
static int css_ovr, css_ovr_type, css_ovr_seq, css_ovr_dst;   /* live_try's next CSS packet: type, seq, dst as given */
static void bcast_open(void);
static void bcast_close(void);
static int live;                                 /* audio open (defined with the live I/O below) */
static const char *sv(const char *key, const char *dflt);
static int sf_bool(const char *key);

/* the console's line, Settings > Serial control port: remote.console_path at remote.console_baud 8N1, or NE0K_SERIAL at
   115200; ser_close hands the port back */
static void ser_close(void)
{
    if (ser_fd < 0) return;
    close(ser_fd); ser_fd = -1; plat_fds[FD_SER] = -1; serial_open = 0;
    logf1("control console closed");
}

static speed_t ser_speed(long baud)
{
    return baud == 9600 ? B9600 : baud == 19200 ? B19200 : baud == 38400 ? B38400 : baud == 57600 ? B57600 : B115200;
}

static void ser_open(const char *dev, long baud)
{
    struct termios t;
    char s[120];
    if (!dev || !*dev) return;
    if (baud != 9600 && baud != 19200 && baud != 38400 && baud != 57600) baud = 115200;
    ser_fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (ser_fd < 0) { sprintf(s, "serial port: cannot open %.60s", dev); logf1(s); return; }
    if (tcgetattr(ser_fd, &t) == 0) {
        t.c_iflag = 0; t.c_oflag = 0; t.c_lflag = 0; t.c_cflag &= ~(unsigned)(CSIZE | PARENB | CSTOPB); t.c_cflag |= CS8;
        t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0; cfsetispeed(&t, ser_speed(baud)); cfsetospeed(&t, ser_speed(baud));
        t.c_cflag |= CLOCAL | CREAD;
        tcsetattr(ser_fd, TCSANOW, &t);
    }
    plat_fds[FD_SER] = ser_fd; serial_open = 1;
    sprintf(s, "control console on %.60s %ld 8N1 (ne0k-control)", dev, baud); logf1(s);
    if (!ser_mode_check()) ser_line_out("OK ne0k-control 1 " CTL_VER);
}

static int hexv(int c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

static void ctl_tx_now(void)
{
    if (ctl_txn > 0) { ctl_tx[ctl_txn] = 0; ctl_tx_count += ctl_txn; ser_out++; do_sendn(ctl_tx, ctl_txn); }
    ctl_txn = 0;
}

static void bench_serial(const char *s) { co(s); }

/* ======================= RF / TX Rules: the free-form rf section =======================
 * Every key comes from txrules/rf_params.json at run time, so nothing here names a parameter.  Control port:
 * GET / SET / DESCRIBE rf.KEY, LIST rf, and RF for the files, the problems and the ;rf: text.  The c89 build has no
 * TX gate yet: the values are stored, checked and shown, and reach no transmitter. */
#define RF_STORED "OK stored (applies at the next AUDIO OPEN)"

static int rf_flag_word(const char *v)          /* 1 on, 0 off, -1 neither */
{
    static const char *on[3] = { "1", "true", "yes" }, *off[3] = { "0", "false", "no" };
    char t[8];
    int i;
    for (i = 0; v[i] && i < 7; i++) t[i] = (char)(v[i] >= 'A' && v[i] <= 'Z' ? v[i] + 32 : v[i]);
    t[i] = 0;
    if (v[i]) return -1;
    for (i = 0; i < 3; i++) { if (!strcmp(t, on[i])) return 1; if (!strcmp(t, off[i])) return 0; }
    return -1;
}

static void rf_trim(void)                       /* the page edits buffers in place: strip what was typed around a value */
{
    int i;
    char t[RFP_VLEN];
    for (i = 0; i < rfv.n; i++) { strcpy(t, rfv.v[i]); rfp_put(&rfv, rfv.k[i], t); }
}

static void rf_defaults(void)                   /* Restore Defaults: every field blank, the file's defaults as hints */
{
    int i;
    rfp_load(&rff);
    for (i = 0; i < rff.n; i++) rfp_put(&rfv, rff.p[i].key, "");
    rfp_put(&rfv, RFP_DESCRIBE, "0");
}

/* the preview line the page and RF show */
static void rf_preview(char *out, int cap)
{
    char t[2048];
    rfp_text(&rff, &rfv, t, sizeof t);
    if (rfp_flag_on(rfp_get(&rfv, RFP_DESCRIBE)) && t[0]) sprintf(out, ";rf:%.*s", cap - 8, t);
    else sprintf(out, "(not describing a TX device)");
}

static void rf_list(void)
{
    char o[400];
    int i;
    rfp_load(&rff);
    sprintf(o, "rf.%s=%s\tapply=none", RFP_DESCRIBE, rfp_get(&rfv, RFP_DESCRIBE)); co(o);
    for (i = 0; i < rff.n; i++) { sprintf(o, "rf.%.32s=%.200s\tapply=none", rff.p[i].key, rfp_get(&rfv, rff.p[i].key)); co(o); }
    for (i = 0; i < rfv.n; i++)                  /* saved values the file no longer lists are kept */
        if (strcmp(rfv.k[i], RFP_DESCRIBE) && !rfp_find(&rff, rfv.k[i]) && rfv.v[i][0]) {
            sprintf(o, "rf.%.32s=%.200s\tapply=none\tnot in the parameter file", rfv.k[i], rfv.v[i]); co(o);
        }
    co(rff.ok ? "OK" : "OK parameter file refused: RF lists why");
}

static int rf_known(const char *key)
{
    int i;
    if (!strcmp(key, RFP_DESCRIBE) || rfp_find(&rff, key)) return 1;
    for (i = 0; i < rfv.n; i++) if (!strcmp(rfv.k[i], key)) return 1;
    return 0;
}

static void rf_get(const char *key)
{
    char o[400];
    rfp_load(&rff);
    if (!rf_known(key)) { co(rff.ok ? "ERR unknown setting: rf_params.json has no such key" : "ERR unknown setting: the RF parameter file is refused (RF)"); return; }
    sprintf(o, "rf.%.32s=%.200s", key, rfp_get(&rfv, key)); co(o); co("OK");
}

static void rf_set(const char *key, const char *v)
{
    char o[1400], pr[4][300];
    static rfp_vals one;
    const rfp_param *d;
    int fl;
    rfp_load(&rff);
    if (!v) { co("ERR SET rf.KEY value; an empty value clears it"); return; }
    while (*v == ' ') v++;
    d = rfp_find(&rff, key);
    if (strcmp(key, RFP_DESCRIBE) && !d) {
        if (rff.ok) sprintf(o, "ERR unknown setting: rf_params.json has no '%.32s' (LIST rf)", key);
        else sprintf(o, "ERR %.1300s", rff.err);
        co(o); return;
    }
    if ((!d || d->kind == 'f') && *v) {         /* describe and the flags: on or off */
        if ((fl = rf_flag_word(v)) < 0) { sprintf(o, "ERR rf.%.32s=%.100s, want 0 or 1", key, v); co(o); return; }
        v = fl ? "1" : "0";
    }
    if (d && *v) {                               /* this value alone, as the page checks it */
        one.n = 0; rfp_put(&one, key, v);
        if (rfp_check(&rff, &one, pr, 4)) { sprintf(o, "ERR %.300s", pr[0]); co(o); return; }
    }
    if (rfp_put(&rfv, key, v)) { co("ERR the rf section is full"); return; }
    sprintf(o, "rf.%.32s=%.200s", key, rfp_get(&rfv, key)); co(o);
    co(RF_STORED);
}

static void rf_describe(const char *key)
{
    char o[600];
    const rfp_param *d;
    int i, l;
    rfp_load(&rff);
    if (!strcmp(key, RFP_DESCRIBE)) {
        sprintf(o, "rf.%s=%s", key, rfp_get(&rfv, key)); co(o);
        co("default=0"); co("type=bool"); co("apply=none"); co("label=Describe the TX device here"); co("group=");
        co("tip=On: the fields describe a TX device that cannot describe itself; off: only the override keys apply.");
        co("OK"); return;
    }
    if (!(d = rfp_find(&rff, key))) { rf_get(key); return; }
    sprintf(o, "rf.%.32s=%.200s", key, rfp_get(&rfv, key)); co(o);
    sprintf(o, "default=%.200s", d->has_def ? d->def_text : ""); co(o);
    sprintf(o, "type=%s", d->kind == 'n' ? "number" : d->kind == 'c' ? "choice" : d->kind == 'f' ? "flag" : "text"); co(o);
    co("apply=none");
    sprintf(o, "label=%.120s", d->label); co(o);
    sprintf(o, "group=%.60s", d->group); co(o);
    if (d->has_lo) { sprintf(o, "lo=%g", d->lo); co(o); }
    if (d->has_hi) { sprintf(o, "hi=%g", d->hi); co(o); }
    if (d->kind == 'n') { sprintf(o, "si=%d", d->si); co(o); }
    sprintf(o, "required=%d", d->required); co(o);
    sprintf(o, "override=%d", d->override); co(o);
    if (d->kind == 'c') {
        l = sprintf(o, "choices=%s", d->from == 1 ? "regions:" : d->from == 2 ? "access_modes:" : "");
        for (i = 0; i < d->nch && l < 540; i++) l += sprintf(o + l, "%s%s", i ? "|" : "", d->ch[i]);
        co(o);
    }
    sprintf(o, "tip=%.300s", d->help); co(o);
    co("OK");
}

static void cmd_rf(void)
{
    char o[2200], pr[16][300];
    int i, n;
    rfp_load(&rff);
    if (rff.ok) sprintf(o, "params=%.1000s %d parameters", rff.path, rff.n);
    else sprintf(o, "params=refused %.1300s", rff.err);
    co(o);
    if (rff.ok) { if (rff.rules_err[0]) sprintf(o, "rules=refused %.600s", rff.rules_err); else sprintf(o, "rules=%.1000s", rff.rules_path); co(o); }
    sprintf(o, "describe=%d", rfp_flag_on(rfp_get(&rfv, RFP_DESCRIBE))); co(o);
    rf_preview(o + 5, 2000); memcpy(o, "text=", 5); co(o);
    n = rff.ok ? rfp_check(&rff, &rfv, pr, 16) : 0;
    sprintf(o, "problems=%d", n); co(o);
    for (i = 0; i < n; i++) { sprintf(o, "problem=%.299s", pr[i]); co(o); }
    if (!aio_is_open()) co("gate=none: audio closed; these apply at the next AUDIO OPEN");
    else {
        aio_gate_status(o + 5, 2000); memcpy(o, "gate=", 5);
        co(o[5] ? o : "gate=none: the open TX sink has no transmitter description");
    }
    co("OK");
}

/* The encoder settings: the keys two stations must hold alike to hear each other, the main link's on-air format.
   air_hash folds them, each as key=value in a canonical form, into one FNV-1a 32-bit word, so two nodes compare one
   number: Help > About shows it, the control port's AIRHASH lists it with every key.  Equal hashes = the same format,
   so a link that still fails points at the hardware or the channel.  Left out: the station's own address and role,
   levels, timeouts, retries and receiver tuning, which may differ end to end.  Which keys count follows the modem:
   the Complex I/Q link reads its band from the main link radio's Channel bandwidth and only frame sizing from OFDM. */
#define AIR_MAX 72
#define AIR_LEN 128
static const char *const AIR_BASE[] = { "general.phy", "general.topology", "general.link_type",
    "rl.n_fft", "rl.cp_ratio", "rl.freq_lo", "rl.freq_hi", "rl.groups", "rl.fec", "rl.ecc", 0 };
static const char *const AIR_FRAME[] = { "ofdm.frame_ms", "ofdm.frame_max_ms", "ofdm.frame_min_bytes", 0 };
static const char *const AIR_MODEM[] = { "general.modem", 0 };
static const char *const AIR_OFDM[] = { "ofdm.waveform", "ofdm.freq_lo", "ofdm.freq_hi", "ofdm.n_fft",
    "ofdm.cp_ratio", "ofdm.pilot_spacing", "ofdm.probe_duration_s", "ofdm.probe_meas_syms", "ofdm.chunk_bytes",
    "ofdm.rate_cap", "ofdm.window_s", "ofdm.guard_s", 0 };
static const char *const AIR_FULL[] = { "ofdm.duplex", "ofdm.duplex_guard_hz", "ofdm.dl_frac", "ofdm.duplex_split",
    "ofdm.ratio", 0 };
static const char *const AIR_CSS[] = { "css.f_min", "css.f_max", "css.symbol_dur", "css.symbol_gap_frac",
    "css.edge_taper_cycles", "css.chunk_size", "css.short_frames", "css.last_flag", "css.short_crc", "css.crc_bytes",
    "css.diff_encode", "css.rs_t", "css.interleave_rows", "css.conv_code", "css.modulation", "css.mary_bits", "css.mary_preamble",
    "css.mary_rs_t", 0 };
static const char *const AIR_HUB[] = { "general.hub_id", "general.hub_nodes", 0 };
static const char *const AIR_MESH[] = { "general.mesh_plane", 0 };

static int air_add(char (*ln)[AIR_LEN], int n, const char *const *keys)
{
    int k, i;
    for (k = 0; keys[k] && n < AIR_MAX; k++) {
        const char *v;
        if ((i = sf_find(keys[k])) < 0) continue;
        v = setv[i][0] ? setv[i] : SETF[i].def;
        if (SETF[i].kind == 'B') sprintf(ln[n], "%s=%d", keys[k], sf_bool(keys[k]));
        else if (SETF[i].kind == 'I') sprintf(ln[n], "%s=%ld", keys[k], atol(v));
        else if (SETF[i].kind == 'F') sprintf(ln[n], "%s=%.6g", keys[k], atof(v));
        else sprintf(ln[n], "%.60s=%.60s", keys[k], v);
        n++;
    }
    return n;
}

/* the encoder lines in a fixed order, their count */
static int air_lines(char (*ln)[AIR_LEN])
{
    const char *topo = sv("general.topology", "p2p");
    int n = air_add(ln, 0, AIR_BASE), r;
    if (!strcmp(sv("general.phy", "simple"), "complex")) {
        char k[48];
        double bw = 0;
        for (r = 1; r <= DS_SLOTS; r++) {
            sprintf(k, "radio.r%d_on", r);
            if (!sf_bool(k)) continue;
            sprintf(k, "radio.r%d_role", r);
            if (strcmp(sv(k, ""), "modem")) continue;
            sprintf(k, "radio.r%d_bw_khz", r);
            bw = atof(sv(k, "0"));
            break;
        }
        sprintf(ln[n++], "radio.bw_khz=%.6g", bw);
        n = air_add(ln, n, AIR_FRAME);
    } else {
        const char *m = sv("general.modem", "ofdm_only");
        n = air_add(ln, n, AIR_MODEM);
        if (strcmp(m, "css")) {
            n = air_add(ln, n, AIR_OFDM);
            n = air_add(ln, n, AIR_FRAME);
            if (!strcmp(sv("general.link_type", "half"), "full")) n = air_add(ln, n, AIR_FULL);
        }
        if (strcmp(m, "ofdm_only")) n = air_add(ln, n, AIR_CSS);
    }
    if (!strncmp(topo, "hub", 3)) n = air_add(ln, n, AIR_HUB);
    if (!strcmp(topo, "mesh")) n = air_add(ln, n, AIR_MESH);
    return n;
}

static unsigned long air_hash(int *nkeys)
{
    static char ln[AIR_MAX][AIR_LEN];
    unsigned long h = 2166136261UL;
    int n = air_lines(ln), i;
    const char *c;
    for (i = 0; i < n; i++)
        for (c = ln[i]; ; c++) {
            h = ((h ^ (unsigned char)(*c ? *c : '\n')) * 16777619UL) & 0xffffffffUL;
            if (!*c) break;
        }
    if (nkeys) *nkeys = n;
    return h;
}

/* Help > Calibrate's loopback benchmark, dspbench.c: the control port's DSPBENCH and the dialog share these */
static const char *const DB_KEYS[DB_NTEST] = { "fpu", "ofdm", "link", "css", "iq", "rs255", "vocoder", "iqmax", "robustlink", "cssdeep", "bond", "bondbi" };
static int  cal_start(unsigned mask, char *err, int errlen);
static void cal_params(db_params *p);
static void cal_row_text(int t, const db_params *p, char *s);
/* Help > Calibrate's Clock, CLOCKCHECK: 0 started, -1 err says why */
static int  clk_start(double secs, char *err);
static void clk_status(void (*out)(const char *));

static void ports_service(void);
/* one UINAMES line: path, objectName or -, x y w h in window pixels or -, text */
static void un_co(const char *path, const char *obj, const char *text, const struct nk_rect *r, int kind, int i, void *u)
{
    char o[300], b[80];
    double z = *(const double *)u;
    (void)kind; (void)i;
    if (r) sprintf(b, "%.0f %.0f %.0f %.0f", r->x * z, r->y * z, r->w * z, r->h * z);
    else strcpy(b, "- - - -");
    sprintf(o, "UINAME %s %.60s %s %.64s", path, obj[0] ? obj : "-", b, text);
    co(o);
}

static void ctl_cmd(char *line)
{
    char *rest, o[400];
    int i, n;
    while (*line == ' ') line++;
    if (line[0] == '@' && line[1] >= '1' && line[1] <= '3' && (line[2] == ' ' || !line[2])) {   /* @k: a port, ports.h */
        char *c = line + 2;
        while (*c == ' ') c++;
        for (rest = c; *rest && *rest != ' '; rest++) if (*rest >= 'a' && *rest <= 'z') *rest -= 32;
        ports_ctl(line[1] - '0', c, co);
        return;
    }
    rest = line;
    while (*rest && *rest != ' ') { if (*rest >= 'a' && *rest <= 'z') *rest -= 32; rest++; }
    if (*rest) *rest++ = 0;
    while (*rest == ' ') rest++;
    if (!*line) return;
    if (!strcmp(line, "QUIT")) { co("OK bye"); ctl_quit = 1; }
    else if (!strcmp(line, "HELP")) {
        co("RTS 0|1  STATUS  WRITE <text>  WRITEHEX <hex>  SEND <text>  SENDWAIT <text>  SENDHEX <hex>  READ [n]  READTEXT [n]");
        co("BENCH [fs lo hi nfft pilot]  LINKBENCH [fs lo hi nfft bits chunk payload]  CSSBENCH [dur frames snr trace]  EVENTS 0|1|2  UI  UINAMES [words]  SECTIONS  LIST [section]  GET section.key  SET section.key value  INFO  FPU  AIRHASH  DSPBENCH [tests|STATUS|LOG|STOP]  CLOCKCHECK [secs|STATUS]  LOG [n]  HELP  QUIT");
        co("RF  LIST rf  GET rf.KEY  SET rf.KEY value  DESCRIBE rf.KEY   (keys from txrules/rf_params.json, read at run time)");
        co("AUDIO OPEN [rx [tx]] | CLOSE  DEVICES  POWER ON|OFF  RESTART  CAPTURE [secs]  MIXER [GET] | SET in|out <0..1|N%> | MUTE in|out on|off | SNAPSHOT | RESTORE");
        co("DESCRIBE section.key  PROFILE LIST|SAVE|LOAD|SHOW|DELETE <name>  BAT LIST | GET [peer] | PUT [name=N] <json> | CLEAR  DIAG LIST | GET <session>/<file> [offset] [nbytes]");
        co("PORT OPEN|CLOSE  UDP OPEN|CLOSE  TEXT <msg>  IDENT  SAVE  GATE [dB over floor]  (addresses: pulse: alsa: ca:/sd: [/iq] iq: gr: sdr: rtlsdr: cmd: file: loop: null:)");
        co("@1|@2|@3 STATUS | INFO | SEND <text> | SENDHEX <hex> | RESTART | CLOSE   (Settings > Ports: more channels and devices at once)");
        co("BOND [STATUS] | RESET | LEGS   (Settings > Link bond: its lines, counters to 0, then @k INFO of every leg)");
        co("RANGE RESPOND [secs] | INIT [secs] | SOLVE rtt= turn= [temp= speed= ppm= bias=]  [band=lo-hi sym= amp= margin= ppm= save=]  DRIFT [AUTO|OFF|RESET|<ppm>]  (SET general.modem css|ofdm_only)");
        co("CALIBRATE NOISE [secs] | SELF | LISTEN [secs] | SEND  [band=lo-hi] [css=lo-hi]  (modem off: the acoustic channel, the Qt app's probe)");
        co("LINEPROBE PLAN|SEND|LISTEN [lo= hi= spacing= m= rates= omit_every= secs= peak=] | LINEPROBE SWEEP PLAN|SEND|LISTEN [lo= hi= peak= tones= secs=]  (modem off: the line probe comb and sweep, as the Qt app's)");
        co("CALIBRATE LINK [rounds=4] [gap=20] [frames=4] [bytes=64] [nfft=all|n,n] [role=]  (modem off, both hosts: PASS or FAIL the pair on the real OFDM probe, BAT and DATA frames)");
        co("MODE [axis value]  (the top bar: modem simple|complex, dsp css_binary|css_mary|ofdm|css_ofdm|vocoder, waveform adaptive|robustlink, link mesh|p2p|broadcast|hub|hub_relay|ranging|calibrate, duplex half|fd_ec|fd_guard|fd_ib|oneway)");
        co("OK");
    } else if (!strcmp(line, "MODE")) {                 /* the top bar's menus: list them, or pick as a click does */
        char *v = strchr(rest, ' '), why[300];
        int a, opt;
        if (*rest) {
            if (v) *v++ = 0;
            for (a = 0; a < MS_NAXES && strcmp(ms_axis_key(a), rest); a++) ;
            if (a == MS_NAXES || !v) { co("ERR MODE axis value (MODE lists them)"); return; }
            if ((opt = ms_find(a, v)) < 0 || !ms_in_menu(a, opt)) { co("ERR no such option (MODE lists them)"); return; }
            if (mode_pick(a, opt, why, (int)sizeof why) != 0) { sprintf(o, "ERR ruled out: %.300s", why); co(o); return; }
        }
        for (a = 0; a < MS_NAXES; a++) {
            int k = sprintf(o, "mode.%s=%s  allowed:", ms_axis_key(a), ms_value(a, msel[a]));
            for (opt = 0; opt < ms_nopt(a); opt++)
                if (ms_in_menu(a, opt) && !ms_why_not(msel, a, opt)[0]) k += sprintf(o + k, " %s", ms_value(a, opt));
            co(o);
        }
        sprintf(o, "mode.exact=%d", mexact); co(o);
        co(*rest && power ? "OK pending-restart" : "OK");
    } else if (!strcmp(line, "STATUS") && pty_on) { port_status_co(); co("OK");
    } else if (!strcmp(line, "RTS") && pty_on) {
        if (strcmp(rest, "0") && strcmp(rest, "1")) { co("ERR RTS 0 or RTS 1"); return; }
        port_rts(atoi(rest)); co("OK");
    } else if (!strcmp(line, "STATUS")) {
        sprintf(o, "CTS 1"); co(o); co(cd_now() ? "CD 1" : "CD 0"); sprintf(o, "BUF %d/%d", ctl_txn, send_cap()); co(o); co("OK");
    } else if (!strcmp(line, "RTS")) {
        int v = atoi(rest);
        if (v && !ctl_rts) ctl_tx_now();
        ctl_rts = v ? 1 : 0; co("OK");
    } else if (!strcmp(line, "WRITE") || !strcmp(line, "WRITEHEX")) {
        static unsigned char wb[SEND_MAX];
        int hex = line[5] == 'H', acc = 0, off = (int)strlen(rest), nb = 0;
        if (hex) {
            if (off % 2) { co("ERR WRITEHEX takes hex digits"); return; }
            for (i = 0; i + 1 < off && nb < SEND_MAX; i += 2) {
                int a = hexv(rest[i]), b = hexv(rest[i + 1]);
                if (a < 0 || b < 0) { co("ERR WRITEHEX takes hex digits"); return; }
                wb[nb++] = (unsigned char)(a * 16 + b);
            }
            off = off / 2;
        } else for (i = 0; i < off && nb < SEND_MAX; i++) wb[nb++] = (unsigned char)rest[i];
        if (pty_on) acc = port_write(wb, nb);   /* the PORT's buffer, as the bytes a host writes to the tty */
        else for (i = 0; i < nb && ctl_txn < send_cap(); i++) { ctl_tx[ctl_txn++] = (char)wb[i]; acc++; }
        sprintf(o, "OK %d/%d", acc, off); co(o);
    } else if (!strcmp(line, "SEND") || !strcmp(line, "SENDWAIT")) {
        n = (int)strlen(rest);
        if (!n) { sprintf(o, "ERR %s <text>", line); co(o); return; }
        if (pty_on) {                               /* ControlServer._send: into the PORT's buffer, then the RTS edge */
            const char *why = port_send((const unsigned char *)rest, n);
            if (why) { sprintf(o, "ERR %.200s", why); co(o); return; }
            if (line[4] != 'W') co("OK queued");
            else { port_wait = 1; if (!ctl_sendwait()) port_wait = 0, co("OK TXDONE"); }
            return;
        }
        if (n > send_cap()) { sprintf(o, "ERR text too long: %d B, one send takes %d", n, send_cap()); co(o); return; }
        memcpy(ctl_tx, rest, (size_t)n); ctl_txn = n;
        ctl_tx_now();                               /* the engine transfers synchronously, so SENDWAIT == SEND */
        if (line[4] != 'W') co("OK queued");
        else if (!ctl_sendwait()) co("OK TXDONE");
    } else if (!strcmp(line, "SENDHEX")) {
        /* one binary message, answered at once: OK queued, ERR busy: <why> when the link clears it by itself, else ERR refused: <why> */
        static char hx[SEND_MAX + 1];
        int nh = (int)strlen(rest) / 2, r;
        if ((int)strlen(rest) % 2 || nh < 1) { co("ERR bad hex"); return; }
        if (nh > send_cap()) { sprintf(o, "ERR message too long: %d B, one send takes %d", nh, send_cap()); co(o); return; }
        for (i = 0; i < nh; i++) {
            int a = hexv(rest[2 * i]), b = hexv(rest[2 * i + 1]);
            if (a < 0 || b < 0) { co("ERR bad hex"); return; }
            hx[i] = (char)(a * 16 + b);
        }
        r = live_try(hx, nh);
        if (r == LS_SENT) { ctl_tx_count += nh; co("OK queued"); }
        else if (r == LS_NOTLIVE) co("ERR refused: the modem is not live, AUDIO OPEN and POWER ON first");
        else { logf1(ls_why); sprintf(o, "ERR %s: %.200s", r == LS_WAIT ? "busy" : "refused", ls_why); co(o); }
    } else if (!strcmp(line, "READ") || !strcmp(line, "READTEXT")) {
        int want = atoi(rest), txt = line[4] == 'T', take;
        char out[RXKEEP * 4 + 16], *q = out;
        take = want > 0 && want < ctl_rxn ? want : ctl_rxn;
        q += sprintf(q, txt ? "TEXT " : "DATA ");     /* the data line only when there is data, then OK <bytes> */
        for (i = 0; i < take; i++) {
            unsigned c = ctl_rx[i];
            if (!txt) q += sprintf(q, "%02x", c);
            else if (c == '\\') q += sprintf(q, "\\\\");
            else if (c == '\n') q += sprintf(q, "\\n");
            else if (c == '\r') q += sprintf(q, "\\r");
            else if (c < 32 || c > 126) q += sprintf(q, "\\x%02x", c);
            else *q++ = (char)c;
        }
        *q = 0;
        if (take) co(out);
        memmove(ctl_rx, ctl_rx + take, (size_t)(ctl_rxn - take)); ctl_rxn -= take;
        sprintf(o, "OK %d", take); co(o);
    } else if (!strcmp(line, "EVENTS")) {
        int on = !*rest ? 1 : atoi(rest) == 2 ? 2 : atoi(rest) != 0;
        if (ctl_cur < 0) ctl_events = on; else ctl_set_events(on);
        sprintf(o, "OK events %d", on); co(o);
    }
    else if (!strcmp(line, "SECTIONS")) {
        char seen[16][24]; int ns = 0, k;
        for (i = 0; i < nsetf; i++) {
            const char *d = strchr(SETF[i].key, '.'); int l = d ? (int)(d - SETF[i].key) : 0, dup = 0;
            if (!l || l > 23) continue;
            for (k = 0; k < ns; k++) if (!strncmp(seen[k], SETF[i].key, (size_t)l) && !seen[k][l]) dup = 1;
            if (!dup && ns < 16) {                  /* ControlHost.apply_class: ham and diag apply live */
                memcpy(seen[ns], SETF[i].key, (size_t)l); seen[ns][l] = 0; ns++;
                sprintf(o, "%s\tapply=%s", seen[ns - 1], !strcmp(seen[ns - 1], "ham") || !strcmp(seen[ns - 1], "diag") ? "live" : "restart");
                co(o);
            }
        }
        co("rf");
        co("OK");
    } else if (!strcmp(line, "LIST") && !strcmp(rest, "rf")) {
        rf_list();
    } else if (!strcmp(line, "LIST")) {
        int l = (int)strlen(rest);
        for (i = 0; i < nsetf; i++) {
            if (l && (strncmp(SETF[i].key, rest, (size_t)l) || SETF[i].key[l] != '.')) continue;
            sprintf(o, "%.100s=%.200s\tapply=%s", SETF[i].key, setv[i], !is_implemented(SETF[i].key) ? "none" : is_live(i) ? "live" : "restart"); co(o);
        }
        co("OK");
    } else if (!strcmp(line, "GET") && !strncmp(rest, "rf.", 3)) {
        rf_get(rest + 3);
    } else if (!strcmp(line, "GET") && (!strcmp(rest, "general.peer_id") || !strcmp(rest, "general.mesh_dst"))) {
        sprintf(o, "%s=%d", rest, !strcmp(rest, "general.peer_id") ? p2p_peer() : 0); co(o);   /* learnt, not set */
        co("OK");
    } else if (!strcmp(line, "GET")) {
        i = sf_find(rest);
        if (i < 0) { co("ERR unknown setting"); return; }
        sprintf(o, "%s=%s", SETF[i].key, setv[i]); co(o); co("OK");
    } else if (!strcmp(line, "SET")) {
        char *v = strchr(rest, ' ');
        if (v) *v++ = 0;
        if (!strncmp(rest, "rf.", 3)) { rf_set(rest + 3, v); return; }
        if (!strcmp(rest, "general.peer_id") || !strcmp(rest, "general.mesh_dst")) {   /* settings that are gone */
            co(!strcmp(rest, "general.peer_id") ? "OK ignored: point to point learns the peer from its first frame"
                                                : "OK ignored: a mesh send goes to its own destination, else the best neighbour");
            return;
        }
        i = v ? sf_find(rest) : -1;
        if (i < 0) { co(v ? "ERR unknown setting" : "ERR SET section.key value"); return; }
        strncpy(setv[i], v, SETLEN - 1); setv[i][SETLEN - 1] = 0;
        sf_clamp(i);
        sprintf(o, "%.100s=%.200s", SETF[i].key, setv[i]); co(o);
        if (!strcmp(SETF[i].key, "output.io_type")) iot_from_setting();
        if (ms_is_key(SETF[i].key)) {                    /* the top bar's modes: read back from the settings */
            char sm[120];
            mode_sync(0); ms_summary(msel, sm, (int)sizeof sm);
            sprintf(o, "mode: %.100s%s", sm, mexact ? "" : " (nearest: the settings name no top-bar mode)"); logf1(o);
            co(power && strcmp(SETF[i].key, "general.modem") && strcmp(SETF[i].key, "ofdm.waveform") ? "OK pending-restart" : "OK applied");
            return;
        }
        if (!is_implemented(SETF[i].key)) {
            if (not_applicable(SETF[i].key)) { sprintf(o, "OK stored (not implemented in the c89 build: %.200s)", not_applicable(SETF[i].key)); co(o); }
            else co("OK stored (not implemented in the c89 build)");
            return;
        }
        if (!strncmp(SETF[i].key, "diag.", 5)) { diag_attach(); co("OK applied"); return; }
        if (!strncmp(SETF[i].key, "voice.", 6)) { co("OK applied"); return; }   /* voice_poll starts the channel over on it */
        if (is_css_key(SETF[i].key)) co(power && modsel == 0 ? "OK pending-restart" : "OK applied");
        else if (is_rl_key(SETF[i].key)) co(power && modsel == MOD_RL ? "OK pending-restart" : "OK applied");
        else if (is_grid_key(SETF[i].key)) {
            if (power) co("OK pending-restart");              /* RESTART or the next POWER ON applies it */
            else { sf_apply(); co(sf_changed_ok ? "OK applied" : sf_reject_reply("old settings kept")); }
        } else co(is_live(i) ? "OK applied" : "OK next-start");
    } else if (!strcmp(line, "AIRHASH")) {               /* the encoder settings hash and the lines it is made of */
        static char ln[AIR_MAX][AIR_LEN];
        unsigned long h = air_hash(&n);
        sprintf(o, "airhash=%08lx", h); co(o);
        sprintf(o, "airhash.keys=%d", n); co(o);
        n = air_lines(ln);
        for (i = 0; i < n; i++) { sprintf(o, "air.%s", ln[i]); co(o); }
        co("OK");
    } else if (!strcmp(line, "BOND")) {               /* Settings > Link bond, ports.h */
        char bb[1200], *a, *z;
        for (i = 0; rest[i]; i++) if (rest[i] >= 'a' && rest[i] <= 'z') rest[i] -= 32;
        if (!ports_bond_on()) { co("ERR the bond is off: Settings > Link bond, Link type P2P"); return; }
        if (!strcmp(rest, "RESET")) { ports_bond_reset(); co("OK counters reset"); return; }
        if (*rest && strcmp(rest, "STATUS") && strcmp(rest, "LEGS")) { co("ERR BOND [STATUS] | RESET | LEGS"); return; }
        if (ports_bond_info(bb, (int)sizeof bb) > 0)
            for (a = bb; *a && (z = strchr(a, '\n')) != 0; a = z + 1) { *z = 0; co(a); }
        if (!strcmp(rest, "LEGS")) {
            char q[4000], *b2;
            int k;
            for (k = 1; k <= 3; k++) {
                if (ports_info(k, q, (int)sizeof q) <= 0 || !strstr(q, "port.bond_leg=")) continue;
                for (a = q; *a && (b2 = strchr(a, '\n')) != 0; a = b2 + 1) { *b2 = 0; sprintf(o, "@%d %.380s", k, a); co(o); }
            }
        }
        co("OK");
    } else if (!strcmp(line, "INFO")) {
        sprintf(o, "version=%s", CTL_VER); co(o);
        sprintf(o, "airhash=%08lx", air_hash(0)); co(o);
        sprintf(o, "fpu=%.200s", fpu.summary); co(o);
        sprintf(o, "status=%s", status); co(o);
        sprintf(o, "modulation=%s", MODN[modsel]); co(o);
        {
            char sm[120];
            int a;
            o[0] = 0;
            for (a = 0; a < MS_NAXES; a++) sprintf(o + strlen(o), "%s%s", a ? "," : "mode=", ms_value(a, msel[a]));
            co(o);
            ms_summary(msel, sm, (int)sizeof sm); sprintf(o, "mode.label=%s", sm); co(o);
            sprintf(o, "mode.exact=%d", mexact); co(o);
        }
        sprintf(o, "snr_db=%.0f", eng.snr_db); co(o);
        sprintf(o, "last_evm=%.3f", lastevm); co(o);
        sprintf(o, "last_rx=%s", lasttext); co(o);
        sprintf(o, "last_rx.phy=%s", last_phy); co(o);
        sprintf(o, "serial=%s", ser_fd >= 0 ? "ttyS0 open" : "closed"); co(o);
        sprintf(o, "serial.tx_bytes=%ld", ctl_tx_count); co(o);
        sprintf(o, "serial.rx_bytes=%ld", ctl_rx_count); co(o);
        sprintf(o, "control.rx_buffered=%d", ctl_rxn); co(o);
        sprintf(o, "control.rx_dropped=%ld", ctl_rx_dropped); co(o);
        sprintf(o, "data=%s tx=%ld rx=%ld", dat_fd >= 0 ? (dat_mode_rts ? "open rts" : "open auto") : "closed", dat_tx, dat_rx); co(o);
        sprintf(o, "udp=%s", udp_fd >= 0 ? "open" : "closed"); co(o);
        sprintf(o, "cssbcast=%s", bcast ? "open" : "closed"); co(o);
        if (bcast) { cbc_status(bcast, o, 200); co(o); cbc_time_line(bcast, o, 200); co(o); }
        if (pm) { strcpy(o, "promote="); pmc_status(pm, mono_s(), o + 8, 300); co(o); }
        info_more();
        co("OK");
    } else if (!strcmp(line, "UI")) {
        /* the Inspect UI names list: each widget of the last frame drawn, its name and its rectangle in window
           pixels, the layout scaled by the zoom, so a test clicks the real widget where a user would */
        int i;
        double z = fb_zoom / 100.0;
        sprintf(o, "UI @state %d %d zoom=%d dlg=%d tab=%d page=%d", phys_w, phys_h, fb_zoom, dlg, tab, setpage); co(o);
        for (i = 0; i < nreg; i++) {
            sprintf(o, "UI %.40s%s%.40s %.0f %.0f %.0f %.0f", regs[i].name, regs[i].sub ? "." : "", regs[i].sub ? regs[i].sub : "",
                    regs[i].r.x * z, regs[i].r.y * z, regs[i].r.w * z, regs[i].r.h * z);
            co(o);
        }
        co("OK");
    } else if (!strcmp(line, "UINAMES")) {
        /* Inspect UI names, the words after it the same Find: each item's dot path, objectName or -, box in window
           pixels or - when the frame did not draw it, then its text */
        double z = fb_zoom / 100.0;
        sprintf(o, "UINAMES @state %d %d zoom=%d dlg=%d tab=%d page=%d n=%d", phys_w, phys_h, fb_zoom, dlg, tab, setpage,
                un_walk(rest, nreg, ntxt, 0, 0)); co(o);
        un_walk(rest, nreg, ntxt, un_co, &z);
        co("OK");
    } else if (!strcmp(line, "LAYOUT")) {
        /* the same widgets in drawing order with the window each is in: regress/layout_regress.py checks them against
           ui_layout.json, the one file that says where every element of the main window goes */
        int i;
        sprintf(o, "LAYOUT @state %d %d zoom=%d dlg=%d tab=%d page=%d", phys_w, phys_h, fb_zoom, dlg, tab, setpage); co(o);
        for (i = 0; i < nreg; i++) {
            sprintf(o, "LAYOUT %s %.40s%s%.40s", regs[i].win[0] ? regs[i].win : "-", regs[i].name, regs[i].sub ? "." : "",
                    regs[i].sub ? regs[i].sub : "");
            co(o);
        }
        co("OK");
    } else if (!strcmp(line, "TEXTS")) {
        /* every text of the last frame drawn: its window, its box in window pixels, the width it needs, cut when that
           is past the box, the characters it has, then the text; regress/ui_view.py draws them over the widget boxes */
        int i;
        double z = fb_zoom / 100.0;
        sprintf(o, "TEXTS @state %d %d zoom=%d dlg=%d tab=%d page=%d n=%d char_w=%.0f char_h=%.0f", phys_w, phys_h, fb_zoom, dlg,
                tab, setpage, ntxt, FONT_W * z, nkfont.height * z); co(o);
        for (i = 0; i < ntxt; i++) {
            sprintf(o, "TEXT %s %.0f %.0f %.0f %.0f %.0f %s %d %s", txts[i].win[0] ? txts[i].win : "-", txts[i].x * z,
                    txts[i].y * z, txts[i].w * z, txts[i].h * z, txts[i].tw * z, txts[i].tw > txts[i].w + 0.5f ? "cut" : "fits",
                    txts[i].len, txts[i].s);
            co(o);
        }
        co("OK");
    } else if (!strcmp(line, "FPU")) {
        int i;
        fpu_check();
        for (i = 0; i < fpu.n; i++) { sprintf(o, "fpu.%s=%s %.200s", fpu.chk[i].name, fpu.chk[i].ok ? "ok" : "FAIL", fpu.chk[i].detail); co(o); }
        sprintf(o, "fpu=%.200s", fpu.summary); co(o);
        co("OK");
    } else if (!strcmp(line, "BENCH")) {
        double bfs = 22050.0, blo = 400.0, bhi = 3500.0;
        int bn = 0, bp = 0;
        sscanf(rest, "%lf %lf %lf %d %d", &bfs, &blo, &bhi, &bn, &bp);
        co("running: probe, BAT generate, 10 s encode + decode (the console stalls until done)");
        rk_bench((int)bfs, blo, bhi, 25.0, 10.0, bn, bp, bench_serial);
        co("OK");
    } else if (!strcmp(line, "LINKBENCH")) {
        double lfs = 48000.0, llo = 400.0, lhi = 4000.0;
        int ln = 1024, lb = 2, lc = 32, lp = 200;
        sscanf(rest, "%lf %lf %lf %d %d %d %d", &lfs, &llo, &lhi, &ln, &lb, &lc, &lp);
        co("running: link TX, decode and 10 s of idle sync search (the console stalls until done)");
        rk_link_bench((int)lfs, llo, lhi, 25.0, 10.0, ln, lb, lc, lp, bench_serial);
        co("OK");
    } else if (!strcmp(line, "DSPBENCH")) {
        /* DSPBENCH [all | fpu,ofdm,...] starts Help > Calibrate's benchmark in the background; STATUS, LOG, STOP */
        int t;
        if (!strcmp(rest, "STOP")) { db_stop(); co("OK"); }
        else if (!strcmp(rest, "STATUS") || !strcmp(rest, "LOG")) {
            const db_row *r = db_rows();
            int any = 0;
            for (t = 0; t < DB_NTEST; t++) any |= r[t].state != DB_IDLE;
            sprintf(o, "dspbench.state=%s", db_busy() ? "running" : any ? "done" : "idle"); co(o);
            if (!strcmp(rest, "LOG"))
                for (t = 0; t < db_nlog(); t++) { sprintf(o, "dspbench.log=%.300s", db_log(t)); co(o); }
            for (t = 0; t < DB_NTEST; t++) {
                if (r[t].state == DB_IDLE) continue;
                sprintf(o, "dspbench.%s=%s load=%.4g peak=%.4g val=%.6g secs=%.2f %.200s", DB_KEYS[t], db_state_name(r[t].state),
                        r[t].load, r[t].peak, r[t].val, r[t].secs, r[t].detail);
                co(o);
                if (db_last()) { char c[64]; db_cfg(t, db_last(), c); sprintf(o, "dspbench.%s.settings=%s", DB_KEYS[t], c); co(o); }
            }
            co("OK");
        } else {
            unsigned mask = 0;
            char err[200], *w = rest;
            if (!*w || !strcmp(w, "all") || !strcmp(w, "ALL")) mask = DB_ALL;
            while (mask != DB_ALL && *w) {
                size_t n = strcspn(w, ", ");
                for (t = 0; t < DB_NTEST; t++) if (strlen(DB_KEYS[t]) == n && !strncmp(w, DB_KEYS[t], n)) mask |= 1u << t;
                w += n; w += strspn(w, ", ");
            }
            if (!mask) co("ERR DSPBENCH: tests are fpu ofdm link css iq rs255 vocoder iqmax robustlink cssdeep bond bondbi, or all");
            else if (cal_start(mask, err, sizeof err)) { sprintf(o, "ERR DSPBENCH: %.300s", err); co(o); }
            else co("OK started: DSPBENCH STATUS until dspbench.state=done");
        }
    } else if (!strcmp(line, "CLOCKCHECK")) {
        /* CLOCKCHECK [secs] times the open RX and TX devices against the host clock; STATUS gives the clock.* rows */
        char err[200];
        if (!strcmp(rest, "STATUS")) { clk_status(co); co("OK"); }
        else if (clk_start(*rest ? atof(rest) : 60.0, err)) { sprintf(o, "ERR CLOCKCHECK: %.180s", err); co(o); }
        else co("OK started: CLOCKCHECK STATUS until clock.state=done");
    } else if (!strcmp(line, "CSSBENCH")) {
        double cd = 0.3, csnr = 10.0;
        int cf = 0, ctr = 0;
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

static int hs_sending;                           /* below: a SEND the link has not finished */

static int ser_mode_check(void)
{
    int t = !strcmp(sv("remote.console_mode", "protocol"), "tty");
    if (t == ser_tty || ser_fd < 0) return 0;
    ser_tty = t; ser_n = 0; ser_esc = 0; ser_cr = 0;
    if (!t) { ser_prompt_up = 0; ser_puts("\r\n"); ser_line_out("OK ne0k-control 1 " CTL_VER); return 0; }
    ser_in_cmd = 1;
    ser_puts("\r\n");
    ser_line_out("ne0k modem console, " CTL_VER);
    ser_line_out("Type a line and press Enter to send it.  /help lists the commands, /info shows the modem;");
    ser_line_out("/set remote.console_mode protocol hands the port back to a program.");
    ser_in_cmd = 0;
    if (!ser_wait_tx) ser_prompt();
    return 1;
}

/* tty: Enter.  '/' runs the rest as a command, anything else is SEND <line> */
static void ser_tty_enter(void)
{
    static char cmd[sizeof ser_line + 8];
    int plain = ser_line[0] != '/', was = hs_sending;
    ser_line[ser_n] = 0;
    ser_puts("\r\n"); ser_prompt_up = 0;
    if (ser_n == 0) { ser_prompt(); return; }
    if (plain) sprintf(cmd, "SEND %s", ser_line); else strcpy(cmd, ser_line + 1);
    ser_n = 0; ser_in++;
    ser_in_cmd = 1; ctl_cmd(cmd); ser_in_cmd = 0;
    if (plain && hs_sending && !was) ser_tty_sends++;   /* the link says how it went, in ctl_events_sent */
    if (!ser_wait_tx && !ctl_quit) ser_prompt();
}

static void ser_tty_byte(int c)
{
    if (ser_esc == 1) { ser_esc = c == '[' || c == 'O' ? 2 : 0; return; }   /* ESC [ ... final, ESC O x */
    if (ser_esc == 2) { if (c >= 0x40 && c <= 0x7e) ser_esc = 0; return; }
    if (c == '\n' && ser_cr) { ser_cr = 0; return; }   /* CR LF is one Enter */
    ser_cr = c == '\r';
    if (c == '\r' || c == '\n') { ser_tty_enter(); return; }
    if (!ser_prompt_up && !ser_wait_tx) ser_prompt();
    if (c == 27) ser_esc = 1;
    else if (c == 8 || c == 127) { if (ser_n > 0) { ser_n--; ser_puts("\b \b"); } }
    else if (c == 21) { while (ser_n > 0) { ser_n--; ser_puts("\b \b"); } }   /* Ctrl-U */
    else if (c == 3) { ser_puts("^C\r\n"); ser_n = 0; ser_prompt_up = 0; if (!ser_wait_tx) ser_prompt(); }
    else if (c == '\t') ser_tty_byte(' ');
    else if (c >= 32 && ser_n < (int)sizeof ser_line - 1) { char b = (char)c; ser_line[ser_n++] = b; ser_write(&b, 1); }
    else if (c >= 32) ser_puts("\a");                 /* the line is full */
}

static void ser_poll(void)
{
    char c;
    if (ser_fd < 0) return;
    ser_mode_check();
    while (read(ser_fd, &c, 1) == 1) {
        if (ser_tty) { ser_tty_byte((unsigned char)c); continue; }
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
static char dat_buf[SEND_MAX + 1];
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
    if ((v = getenv("NE0K_DATA_BUF")) && atoi(v) > 0) dat_size = atoi(v) > SEND_MAX ? SEND_MAX : atoi(v);
    if ((v = getenv("NE0K_DATA_IDLE")) && atof(v) > 0.0) dat_idle_s = atof(v);
    dat_mode_rts = (v = getenv("NE0K_DATA_MODE")) != 0 && !strcmp(v, "rts");
    plat_fds[FD_DAT] = dat_fd;
    dat_cts(1);
    sprintf(s, "data port on %.50s: mode %s, buffer %d, idle %.1f s", dev, dat_mode_rts ? "rts" : "auto", dat_size, dat_idle_s);
    logf1(s);
}

/* PORT OPEN: the data port on a pty, as the Qt SerialBridge -- serial.link_path (default ~/modem0) is a symlink to
   the pty, and the modem lines travel on a unix socket beside it, <link>.ctl, one text line per event:
     host -> modem   RTS 1 | RTS 0 | STATUS
     modem -> host   CTS 1|0   CD 1|0   BUF <n>/<N>   RX <n>   TXDONE   TXFAIL   RETRY <k>   ACK <seq>   ERR <why>
   The host writes <= serial.buffer bytes while CTS is high, then the send trigger (serial.mode: rts = the RTS rising
   edge on the socket, auto = buffer full or serial.idle_s of silence, fifo = whenever bytes wait and the air is free)
   puts them on the air; CTS stays low until the frame has played (TXDONE).  Decoded messages are written to the pty.
   On the CSS modem point to point the port is SerialBridge over CssLink, see pc_send: a length byte frames each buffer,
   and with serial.ack TXDONE means the peer ACKed it; RETRY <k>, ACK <seq> and TXFAIL report the rest. */
#define PTY_NCLI 4
static int pty_lfd = -1, pty_cfd[PTY_NCLI] = { -1, -1, -1, -1 }, pty_cn[PTY_NCLI], dat_mode_fifo, dat_txing, pty_cts = 1;
static char pty_link[SETLEN + 16], pty_ctl[SETLEN + 32], pty_slave[128], pty_cin[PTY_NCLI][256];

/* the serial bridge's own lines, as Qt's SerialBridge log: in the log only with diag.log_serial */
static void ser_log(const char *m)
{
    char b[320];
    if (!sf_bool("diag.log_serial")) return;
    sprintf(b, "serial: %.300s", m);
    logf1(b);
}

static void pty_note(const char *line)
{
    int i;
    char b[300];
    sprintf(b, "%.290s\n", line);
    for (i = 0; i < PTY_NCLI; i++)
        if (pty_cfd[i] >= 0 && send(pty_cfd[i], b, strlen(b), 0) < 0) { close(pty_cfd[i]); pty_cfd[i] = -1; }
}

static void pty_set_cts(int on)
{
    pty_cts = on;
    if (pty_on) pty_note(on ? "CTS 1" : "CTS 0");
    dat_cts(on);
}

static void pty_status(void)
{
    char b[64];
    pty_note(pty_cts ? "CTS 1" : "CTS 0");
    pty_note(cd_now() ? "CD 1" : "CD 0");
    sprintf(b, "BUF %d/%d", dat_n, dat_size); pty_note(b);
}

static void dat_send(void)
{
    int n = dat_n, off = 0;
    if (n <= 0 || dat_txing) return;
    dat_buf[n] = 0; dat_tx += n; dat_n = 0;
    pty_set_cts(0);
    hs_last_ok = 1;
    if ((hbk || msk || (pm && !strcmp(sv("general.topology", "p2p"), "mesh"))) && !strcmp(sv("serial.page_addr", "off"), "ascii")
        && n >= 3 && dat_buf[0] == '@' && dat_buf[2] == ':') {
        /* serialbridge.parse_page_addr: '@<hex id>:' or '@*:' (every station) names the page's destination */
        int c = dat_buf[1];
        if (c == '*') { hub_dst_next = 15; off = 3; }
        else if (c >= '0' && c <= '9') { hub_dst_next = c - '0'; off = 3; }
        else if ((c | 32) >= 'a' && (c | 32) <= 'f') { hub_dst_next = (c | 32) - 'a' + 10; off = 3; }
    }
    dat_txing = 1;                               /* CTS comes back once the frame has played (dat_poll) */
    { char b[60]; sprintf(b, "tx %dB", n - off); ser_log(b); }
    if (pc_css()) { pc_send((const unsigned char *)dat_buf + off, n - off); return; }
    do_sendn(dat_buf + off, n - off);
}

static void pty_line(const char *l)
{
    if (!strncmp(l, "RTS", 3)) {
        int up = atoi(l + 3) != 0;
        if (up && !dat_rts_in && dat_mode_rts) dat_send();
        dat_rts_in = up;
    } else if (!strcmp(l, "STATUS")) pty_status();
    else if (l[0]) { char b[300]; sprintf(b, "ERR unknown %.200s (RTS 1|0, STATUS)", l); pty_note(b); }
}

static void pty_poll(void)
{
    int i, k, r;
    if (!pty_on) return;
    for (;;) {                                   /* new control clients */
        fd_set rs; struct timeval tv;
        int fd;
        FD_ZERO(&rs); FD_SET(pty_lfd, &rs); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(pty_lfd + 1, &rs, 0, 0, &tv) <= 0) break;
        fd = accept(pty_lfd, 0, 0);
        if (fd < 0) break;
        for (i = 0; i < PTY_NCLI && pty_cfd[i] >= 0; i++) ;
        if (i == PTY_NCLI) { close(fd); continue; }
        pty_cfd[i] = fd; pty_cn[i] = 0;
    }
    for (i = 0; i < PTY_NCLI; i++) {
        fd_set rs; struct timeval tv;
        char *nl;
        if (pty_cfd[i] < 0) continue;
        FD_ZERO(&rs); FD_SET(pty_cfd[i], &rs); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(pty_cfd[i] + 1, &rs, 0, 0, &tv) <= 0) continue;
        r = (int)recv(pty_cfd[i], pty_cin[i] + pty_cn[i], sizeof pty_cin[i] - 1 - (size_t)pty_cn[i], 0);
        if (r <= 0) { close(pty_cfd[i]); pty_cfd[i] = -1; continue; }
        pty_cn[i] += r; pty_cin[i][pty_cn[i]] = 0;
        while ((nl = strchr(pty_cin[i], '\n')) != 0) {
            *nl = 0;
            k = (int)(nl - pty_cin[i]);
            if (k && pty_cin[i][k - 1] == '\r') pty_cin[i][k - 1] = 0;
            pty_line(pty_cin[i]);
            if (pty_cfd[i] < 0) break;
            memmove(pty_cin[i], nl + 1, (size_t)(pty_cn[i] - k)); pty_cn[i] -= k + 1;
        }
        if (pty_cn[i] >= (int)sizeof pty_cin[i] - 1) pty_cn[i] = 0;
    }
}

static void dat_poll(void)
{
    int room, r, bits;
    if (dat_fd < 0) return;
    pty_poll();
    pc_poll();
    if (dat_txing && pc_on) { /* pc_poll ends it: TXDONE once ACKed, or TXFAIL */ }
    else if (dat_txing && tx_all_done()) {
        dat_txing = 0;
        if (pty_on) pty_note(hbk && !hs_last_ok ? "TXFAIL" : "TXDONE");   /* a hub page: delivered or failed */
        ser_log(hbk && !hs_last_ok ? "tx FAILED" : "tx done");
        port_done(!(hbk && !hs_last_ok));
        pty_set_cts(1);
    }
    room = dat_txing ? 0 : dat_size - dat_n;     /* the modem takes bytes only while CTS is high */
    if (room > 0) {
        r = (int)read(dat_fd, dat_buf + dat_n, (size_t)room);
        if (r > 0) {
            dat_n += r; dat_last = time(0);
            if (pty_on) { char b[40]; sprintf(b, "BUF %d/%d", dat_n, dat_size); pty_note(b); }
        }
    }
    if (dat_mode_rts) {
        if (!pty_on && ioctl(dat_fd, TIOCMGET, &bits) == 0) {
            int up = (bits & TIOCM_CTS) != 0;
            if (up && !dat_rts_in) dat_send();
            dat_rts_in = up;
        }
    } else if (dat_mode_fifo) { if (dat_n > 0) dat_send(); }
    else if (dat_n >= dat_size || (dat_n > 0 && difftime(time(0), dat_last) >= dat_idle_s)) dat_send();
    dat_timeout_ms = pty_on || dat_txing ? 100 : (dat_n > 0 && !dat_mode_rts) ? 250 : 0;
}

/* the control port's side of the PORT, ControlServer._write / _send / RTS / STATUS */
static void port_done(int ok)                    /* the port's TXDONE / TXFAIL also ends a SENDWAIT on it */
{
    if (port_wait) { port_wait = 0; ctl_txdone(ok); }
}

static int port_write(const unsigned char *d, int n)
{
    int room = dat_txing ? 0 : dat_size - dat_n;
    if (n > room) n = room;
    if (n <= 0) return 0;
    memcpy(dat_buf + dat_n, d, (size_t)n); dat_n += n; dat_last = time(0);
    { char b[40]; sprintf(b, "BUF %d/%d", dat_n, dat_size); pty_note(b); }
    return n;
}

static const char *port_send(const unsigned char *d, int n)
{
    static char why[120];
    int room = dat_size - dat_n;
    if (dat_txing) return "not ready (CTS 0)";
    if (n > room) { sprintf(why, "too long: %d bytes, %d free (buffer %d)", n, room, dat_size); return why; }
    port_write(d, n);
    if (dat_mode_rts) dat_send();                /* the RTS edge; auto and fifo send it from dat_poll */
    return 0;
}

static void port_rts(int up)
{
    if (up && !dat_rts_in && dat_mode_rts) dat_send();
    dat_rts_in = up;
}

static void port_status_co(void)
{
    char b[40];
    co(pty_cts ? "CTS 1" : "CTS 0");
    co(cd_now() ? "CD 1" : "CD 0");
    sprintf(b, "BUF %d/%d", dat_n, dat_size); co(b);
}

static void dat_deliver(const char *p, int n)
{
    if (dat_fd < 0 || n <= 0) return;
    if (write(dat_fd, p, (size_t)n) > 0) {
        dat_rx += n;
        if (pty_on) { char b[40]; sprintf(b, "RX %d", n); pty_note(b); }
        { char b[40]; sprintf(b, "rx %dB", n); ser_log(b); }
    }
}

static void port_close(void)
{
    int i;
    if (!pty_on) return;
    for (i = 0; i < PTY_NCLI; i++) if (pty_cfd[i] >= 0) { close(pty_cfd[i]); pty_cfd[i] = -1; }
    if (pty_lfd >= 0) close(pty_lfd);
    close(dat_fd);
    unlink(pty_ctl); unlink(pty_link);
    pty_lfd = dat_fd = -1; plat_fds[FD_DAT] = -1; pty_on = 0; dat_n = 0; dat_txing = 0; pty_cts = 1;
    pc_reset();
    port_done(0);                                /* a SENDWAIT on the port gets TXFAIL */
    if (hsk) hsl_set_retries(hsk, (int)sf_num("ofdm.retries"));
    {
        char s[300];
        sprintf(s, "serial port closed (tx %ld B, rx %ld B)", dat_tx, dat_rx); logf1(s);
    }
}

/* 0 = open; -1 with why */
static int port_open(char *why, int whylen)
{
    const char *lp = sv("serial.link_path", ""), *home = getenv("HOME"), *mode = sv("serial.mode", "rts");
    char *sl, s[700];
    struct termios t;
    struct sockaddr_un a;
    int fd;
    if (pty_on) return 0;
    if (dat_fd >= 0) { strncpy(why, "the data port (NE0K_DATA) is open", (size_t)whylen - 1); why[whylen - 1] = 0; return -1; }
    if (!home) home = ".";
    if (!lp[0]) sprintf(pty_link, "%.180s/modem0", home);
    else if (lp[0] == '~' && lp[1] == '/') sprintf(pty_link, "%.100s%.100s", home, lp + 1);
    else sprintf(pty_link, "%.199s", lp);
    sprintf(pty_ctl, "%.199s.ctl", pty_link);
    if (strlen(pty_ctl) >= sizeof a.sun_path) { strncpy(why, "serial.link_path is too long for a unix socket", (size_t)whylen - 1); why[whylen - 1] = 0; return -1; }
    fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0 || !(sl = ptsname(fd))) {
        if (fd >= 0) close(fd);
        strncpy(why, "no pty (posix_openpt)", (size_t)whylen - 1); why[whylen - 1] = 0; return -1;
    }
    strncpy(pty_slave, sl, sizeof pty_slave - 1); pty_slave[sizeof pty_slave - 1] = 0;
    {   /* the host side sees a raw 8-bit line: no echo, no line discipline */
        int sfd = open(pty_slave, O_RDWR | O_NOCTTY);
        if (sfd >= 0) {
            if (tcgetattr(sfd, &t) == 0) {
                t.c_iflag = 0; t.c_oflag = 0; t.c_lflag = 0; t.c_cflag &= ~(unsigned)(CSIZE | PARENB); t.c_cflag |= CS8 | CLOCAL | CREAD;
                t.c_cc[VMIN] = 1; t.c_cc[VTIME] = 0;
                tcsetattr(sfd, TCSANOW, &t);
            }
            close(sfd);
        }
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    unlink(pty_link);
    if (symlink(pty_slave, pty_link) != 0) {
        close(fd); sprintf(s, "cannot make the link %.300s", pty_link);
        sprintf(why, "%.*s", whylen - 1, s); return -1;
    }
    unlink(pty_ctl);
    memset(&a, 0, sizeof a); a.sun_family = AF_UNIX; strcpy(a.sun_path, pty_ctl);
    pty_lfd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (pty_lfd < 0 || bind(pty_lfd, (struct sockaddr *)&a, sizeof a) != 0 || listen(pty_lfd, 4) != 0) {
        if (pty_lfd >= 0) close(pty_lfd);
        pty_lfd = -1; close(fd); unlink(pty_link);
        sprintf(s, "cannot listen on %.300s", pty_ctl);
        sprintf(why, "%.*s", whylen - 1, s); return -1;
    }
    dat_fd = fd; pty_on = 1; plat_fds[FD_DAT] = dat_fd;
    dat_size = (int)sf_num("serial.buffer");
    if (dat_size < 1) dat_size = 1;
    if (dat_size > SEND_MAX) dat_size = SEND_MAX;
    dat_idle_s = sf_num("serial.idle_s") > 0.0 ? sf_num("serial.idle_s") : 2.0;
    dat_mode_rts = !strcmp(mode, "rts"); dat_mode_fifo = !strcmp(mode, "fifo");
    dat_n = 0; dat_txing = 0; dat_rts_in = 0; pty_cts = 1;
    sprintf(s, "ready link=%.200s tty=%.100s buf=%d mode=%.10s ack=%s retries=%d", pty_link, pty_slave,
            dat_size, mode, sf_bool("serial.ack") ? "on" : "off", (int)sf_num("serial.retries"));
    ser_log(s);
    pc_reset();
    if (hsk) hsl_set_retries(hsk, (int)sf_num("serial.retries"));   /* SerialBridge: cfg.retries = retries */
    return 0;
}

static void ser_deliver(const char *p, int n)
{
    int k;
    char b[RK_MAX_MSG + 16];
    if ((ser_fd < 0 && tcp_lfd < 0) || n <= 0) return;  /* held for READ by the serial console and the TCP clients */
    ctl_rx_count += n;
    for (k = 0; k < n; k++) { if (ctl_rxn < RXKEEP) ctl_rx[ctl_rxn++] = (unsigned char)p[k]; else ctl_rx_dropped++; }
    sprintf(b, "RX %.*s", n > RK_MAX_MSG ? RK_MAX_MSG : n, p);
    if (ser_tty && ser_fd >= 0) {               /* a person reads it: every message, what does not print as '.' */
        char t[RK_MAX_MSG + 16];
        int m = n > RK_MAX_MSG ? RK_MAX_MSG : n;
        strcpy(t, "RX: ");
        for (k = 0; k < m; k++) t[4 + k] = p[k] >= 32 && p[k] < 127 ? p[k] : '.';
        t[4 + m] = 0;
        ser_line_out(t);
    } else if (ctl_events && ser_fd >= 0) ser_line_out(b);
    ctl_events_rx(b, p, n);
}

static int udp_bcast(void);
static void udp_deliver(const char *p, int n)
{
    if (voice_rx(p, n)) return;                  /* the voice channel: superframes in place of serial port data */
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
    if (udp_bcast() && !strcmp(sv("udp.role", "send"), "receive")) {   /* UdpBridge receive: datagrams out only */
        if (udp_fd < 0) { logf1("udp port: no socket"); return -1; }
        udp_in = udp_out = 0;
        sprintf(s, "udp port open: OFDM broadcast -> udp://%.40s:%d", dh, dp);
        logf1(s);
        return 0;
    }
    if (udp_fd < 0 || bind(udp_fd, (struct sockaddr *)&a, sizeof a) != 0) {
        sprintf(s, "udp port: cannot bind %.40s:%d", lh, lp); logf1(s);
        if (udp_fd >= 0) close(udp_fd);
        udp_fd = -1; return -1;
    }
    udp_in = udp_out = 0;
    if (udp_bcast()) sprintf(s, "udp port open: udp://%.40s:%d -> OFDM broadcast", lh, lp);
    else sprintf(s, "udp port open: udp://%.40s:%d -> modem -> udp://%.40s:%d", lh, lp, dh, dp);
    logf1(s);
    return 0;
}

/* ======================= engine actions ======================= */
static void do_sendn(const char *m, int n);

static int udp_bcast_feed(void);
static void udp_poll(void)   /* every waiting datagram is one message on the air */
{
    static char d[SEND_MAX + 1];
    long n;
    if (udp_fd < 0) return;
    if (udp_bcast()) { udp_bcast_feed(); return; }
    for (;;) {
        fd_set r; struct timeval tv;
        FD_ZERO(&r); FD_SET(udp_fd, &r); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(udp_fd + 1, &r, 0, 0, &tv) <= 0) return;
        n = (long)recv(udp_fd, d, SEND_MAX, 0);
        if (n <= 0) return;
        while (n > 0 && (d[n - 1] == '\n' || d[n - 1] == '\r')) n--;
        d[n] = 0;
        udp_in++;
        if (n > 0) do_sendn(d, (int)n);
    }
}

static void id_poll(void);
static int live_sendn(const char *m, int n);     /* audio open: the frame goes to the TX device */

/* live_try's answer: not live (the offline demo sends), handed to the link / TX device, refused for good, or refused for
   now.  A refusal is for now when the link clears it by itself: busy, in flight, in progress, not up yet, negotiating,
   a queue or store full, no neighbour heard yet.  Anything else (modem off, no TX device, too long, wrong role, a failed
   link that needs RESTART) is refused for good.  ls_why holds the reason. */
static int ls_fail(const char *why)
{
    static const char *const later[] = { "busy", "in flight", "in progress", "not up", "negotiat", "queue full",
                                         "store full", "neighbour heard yet", "still on the air", 0 };
    int i;
    sprintf(ls_why, "%.230s", why);
    if (strstr(why, "RESTART")) return LS_REFUSED;
    for (i = 0; later[i]; i++) if (strstr(why, later[i])) return LS_WAIT;
    return LS_REFUSED;
}
static void ob_poll(void);
static void ob_discard(const char *why);
#define live_send(m) live_sendn((m), (int)strlen(m))
#define do_send(m) do_sendn((m), (int)strlen(m))

/* one message, n bytes, binary safe on the OFDM / complex links; CSS, RobustLink and the offline demo cap it */
static void do_sendn(const char *m, int n)
{
    char s[120];
    int rc;
    if (live_sendn(m, n)) return;
    if (modsel == 0) {
        long n = rk_css_burst(&eng);
        sprintf(s, "CSS TX burst: %ld samples (the CSS modem runs on an open device: AUDIO OPEN loop: loop: for a self-test)", n);
        logf1(s); event('T', "CSS chirp pair"); clock_s += eng.air_s;
        strcpy(status, "css tx");
        return;
    }
    if (modsel == 2) { logf1("complex (I/Q) PHY: not in the C89 demo"); strcpy(status, "n/a"); return; }
    if (modsel == MOD_RL) { logf1("RobustLink runs on an open device (AUDIO OPEN loop: loop: for a self-test)"); strcpy(status, "n/a"); return; }
    if (strcmp(sv("general.topology", "p2p"), "p2p")) {
        sprintf(s, "offline demo: Link type %.20s has no offline model; sending point to point", sv("general.topology", "p2p"));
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
 * + 200 Hz), the level meter and, while the modem is on, the OFDM receiver:
 *   ofdm.power_save off (default): ofdm_live, gate-free -- the OFDM preamble decides where a transmission is,
 *     each link frame decoded and delivered once;
 *   ofdm.power_save on: ofdm_rxs, the Qt app's gated path -- 50 ms RMS over ofdm.carrier_db opens a burst
 *     (hang 0.3 s), each burst decoded once, nothing under the threshold is decoded.
 * The GATE margin (gate_db over the quietest 50 ms block of the last 3.2 s heard while we were not
 * transmitting) is the level meter / carrier-sense threshold only.  TX frames are levelled to ofdm.amplitude / css.amplitude (peak) and queued on the TX device;
 * a frame heard inside our own TX window is logged as our own and not delivered. */
#define LV_PI 3.14159265358979323846
#define LV_NB 64
typedef struct { double b0, b1, b2, a1, a2, z1, z2; } biq;
static ofl *rxs;                                 /* gate-free OFDM receiver (ofdm_live.c), ofdm.power_save off */
static ofdm_rxs *grx;                            /* gated OFDM receiver (ofdm_rxs), ofdm.power_save on */
static void *grx_mem;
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
/* RobustLink (rl_live.h): built at POWER ON, holds ~10-40 MB (the ring + the coded walk's per-symbol spectra) */
static rll *rlrx;
/* CSS (css_live.h) */
static csl_rx *crx;
static int css_seq, rx_mode = -1;
static long lv_css_pkts;
/* TX beyond the device queue (a CSS packet runs for tens of seconds) */
static float *txq;
static long txq_n, txq_pos;
static float *cq_i, *cq_q;                      /* the complex link's TX (iq_link.c): after the real queue */
static float *cq2_i, *cq2_q;                    /* its TX chain 2 beside cq, transmit diversity: the same length */
static long cq_n, cq_pos;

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
    c->short_frames = sf_bool("css.short_frames"); c->hear_own = sf_bool("css.hear_own"); c->last_flag = sf_bool("css.last_flag");
    c->short_crc = sf_bool("css.short_crc");
    c->hang_s = sf_num("css.hang_s");
    c->rx_fs = atoi(sv("css.rx_rate", "full"));          /* "full" reads 0: the device rate */
    c->mary_bits = !strcmp(sv("css.modulation", "binary"), "mary") ? (int)sf_num("css.mary_bits") : 0;   /* css_mary.h */
    if (c->mary_bits < 0) c->mary_bits = 0;
    c->mary_pre = (int)sf_num("css.mary_preamble"); c->mary_rs_t = (int)sf_num("css.mary_rs_t");
    c->mary_max_cfo = sf_num("css.mary_max_cfo"); c->mary_effort = (int)sf_num("css.mary_effort");
    if (c->f_max > 0.45 * c->fs) c->f_max = 0.45 * c->fs;
}

/* the band filter in front of the meter and the receivers: the active modem's band */
static void lv_filter_set(void)
{
    double lo = modsel == 0 ? sf_num("css.f_min") : modsel == MOD_RL ? sf_num("rl.freq_lo") : eng.par.freq_lo;
    double hi = modsel == 0 ? sf_num("css.f_max") : modsel == MOD_RL ? sf_num("rl.freq_hi") : eng.par.freq_hi;
    hi = hi * 1.2 + 200.0;
    if (hi > 0.45 * eng.fs) hi = 0.45 * eng.fs;
    biq_set(&bq_hp, 1, lo * 0.6, eng.fs);
    biq_set(&bq_lp, 0, hi, eng.fs);
}

static void ofdm_rx_reset(void)
{
    long burst, cc;
    char s[160];
    ofl_free(rxs); rxs = 0;
    free(grx_mem); grx_mem = 0; grx = 0;
    if (!live || !eng.dx) return;
    burst = ofdm_dx_tx_samples(eng.dx, eng.cap_bytes);
    if (burst <= 0) burst = 4L * eng.fs;
    if (rxs_thr <= 0.0) rxs_thr = 1e-4;          /* -80 dBFS until the room floor is known (meter only) */
    if (sf_bool("general.power_save")) {
        ofdm_rxs_params p;
        size_t need;
        p.fs = eng.fs; p.thr_rms = pow(10.0, sf_num("general.carrier_db") / 20.0); p.hang_s = 0.3;
        p.ring_samples = burst + 2L * eng.fs; p.taps = 0; p.ntaps = 0;
        need = ofdm_rxs_workspace(&p);
        grx_mem = need ? malloc(need) : 0;
        if (!grx_mem || ofdm_rxs_init(&grx, grx_mem, need, eng.dx, &p) != 0) {
            free(grx_mem); grx_mem = 0; grx = 0; logf1("streaming receiver: init failed"); return;
        }
        sprintf(s, "ofdm rx: power save on: decoding only above %.1f dBFS (50 ms RMS, general.carrier_db)", sf_num("general.carrier_db"));
    } else {
        rxs = ofl_new(eng.dx, eng.fs, burst);
        if (!rxs) { logf1("streaming receiver: init failed"); return; }
        strcpy(s, "ofdm rx: gate-free (preamble scan, every sample); general.power_save gates it at general.carrier_db");
    }
    if (modsel == 1) logf1(s);
    rxs_base = lv_cfed;
    cc = burst + 3L * eng.fs;
    if (cc != ccap) { free(cring); cring = (double *)calloc((size_t)cc, sizeof(double)); ccap = cring ? cc : 0; }
    drift_sync_free(dsync); dsync = drift_sync_new(&eng.cfg, eng.bat);
}

static void css_on_pkt(void *u, const csl_packet *p);
static void css_on_log(void *u, const char *s) { (void)u; logf1(s); }

/* CSS carrier sense, css_sense.c as CssLink._rx: every 50 ms window heard is judged by level, max(css.carrier_db, room
   floor + css.carrier_margin_db) on Qt's LevelFloor, or with general.carrier_detect signal by the cca detector: our
   chirps / OFDM / tones only.  The CSMA of css_promote_ofdm asks css_cs_busy, CssLink.channel_busy: the receiver inside
   a transmission or hearing chirps, a sense burst open, or a busy window within the last 0.4 s. */
static css_sense *css_sn;
#define CSS_SETTLE_S 0.4

static int css_cs_busy(void) { return css_sense_busy(css_sn, crx && csl_rx_busy(crx), CSS_SETTLE_S); }

static void css_sense_setup(const csl_cfg *c)
{
    css_sense_cfg sc;
    double tones[2];
    int nt = 0;
    const char *md = sv("general.modem", "css"), *idm = sv("ham.id_mode", "cw");
    char d[200], o[300];
    css_sense_free(css_sn); css_sn = 0;
    memset(&sc, 0, sizeof sc);
    sc.fs = c->fs; sc.signal = !strcmp(sv("general.carrier_detect", "level"), "signal");
    sc.carrier_db = sf_num("general.carrier_db"); sc.margin_db = sf_num("general.carrier_margin_db");
    sc.hang_s = c->hang_s; sc.symbol_dur = c->dur; sc.gap_frac = c->gap_frac;
    /* appconfig.apply_session: the OFDM geometry unless the modem is css, the chirps, the key-up tone off css, the CW ID */
    if ((sf_bool("general.keyup_tone") || ds_key_line(DS_MODEM, 0, 0) == 1) && strcmp(md, "css")) tones[nt++] = sf_num("general.keyup_tone_hz");
    if (sf_bool("ham.enabled") && !strcmp(sv("ham.ident_mode", "ascii"), "ascii") && (!strcmp(idm, "cw") || !strcmp(idm, "both")))
        tones[nt++] = sf_num("ham.cw_tone_hz");
    if (strcmp(md, "css"))
        cca_spec_make(&sc.spec, c->fs, (int)sf_num("ofdm.n_fft"), sf_num("ofdm.cp_ratio"), sf_num("ofdm.freq_lo"), sf_num("ofdm.freq_hi"),
                      1024, c->f_min, c->f_max, c->dur, tones, nt, sf_num("general.sense_ofdm_thr"), sf_num("general.sense_chirp_thr"));
    else
        cca_spec_make(&sc.spec, c->fs, 0, 0.0, 0.0, 0.0, 0, c->f_min, c->f_max, c->dur, tones, nt,
                      sf_num("general.sense_ofdm_thr"), sf_num("general.sense_chirp_thr"));
    css_sn = css_sense_new(&sc);
    if (!css_sn) { logf1("css carrier sense: out of memory, receiver only"); return; }
    if (sc.signal) { cca_spec_describe(&sc.spec, d); sprintf(o, "carrier detect: signal (%.200s) on the CSS link", d); logf1(o); }
}

/* css.power_save (opt-in, default off): the Qt CssLink._rx gate.  A window is busy when the carrier sense above judges
   it busy or the receiver itself is inside a transmission; the receiver gets what is busy, css.hang_s of quiet after
   it, and a pre-roll before it; the rest goes to csl_rx_skip(). */
static int    pg_on, pg_win, pg_wn, pg_open, pg_preN, pg_preMax;
static long   pg_quiet, pg_hang;
static float *pg_buf, *pg_pre;                   /* pg_buf: the window being filled; pg_pre: held-back pre-roll windows */

static void css_pg_free(void) { free(pg_buf); free(pg_pre); pg_buf = pg_pre = 0; pg_wn = pg_preN = pg_open = 0; pg_quiet = 0; }

static void css_pg_setup(const csl_cfg *c)
{
    css_pg_free();
    pg_on = sf_bool("general.power_save");
    if (!pg_on) return;
    pg_win = c->fs / 20;
    pg_preMax = (int)ceil(2.0 * c->dur / 0.05); if (pg_preMax < 4) pg_preMax = 4;
    pg_hang = (long)(c->hang_s * c->fs);
    if (!strcmp(sv("general.carrier_detect", "level"), "signal")) {     /* the signal sense opens late: its pre-roll */
        int late = 4 + (int)ceil(3.0 * c->dur * (1.0 + c->gap_frac) / 0.05);
        if (late > pg_preMax) pg_preMax = late;
    }
    pg_buf = (float *)malloc(sizeof(float) * (size_t)pg_win);
    pg_pre = (float *)malloc(sizeof(float) * (size_t)pg_win * (size_t)(pg_preMax + 1));
    if (!pg_buf || !pg_pre) { css_pg_free(); pg_on = 0; }
}

static void css_pg_feed(const float *x, int n, int tx)
{
    int muted = tx && !sf_bool("css.hear_own");
    if (!pg_on) { csl_rx_feed(crx, x, n, tx); css_sense_feed(css_sn, x, n, muted); return; }
    if (muted) {                                 /* our own transmission: nothing to hear, nothing to feed */
        csl_rx_skip(crx, (long)pg_preN * pg_win + pg_wn + n);
        css_sense_feed(css_sn, x, n, 1);
        pg_preN = 0; pg_wn = 0; pg_open = 0; pg_quiet = 0;
        return;
    }
    while (n > 0) {
        int k = pg_win - pg_wn < n ? pg_win - pg_wn : n;
        memcpy(pg_buf + pg_wn, x, sizeof(float) * (size_t)k);
        pg_wn += k; x += k; n -= k;
        if (pg_wn == pg_win) {
            int i, busy;
            css_sense_feed(css_sn, pg_buf, pg_win, 0);
            busy = css_sense_last(css_sn, 0) || csl_rx_busy(crx);
            pg_wn = 0;
            if (busy || pg_open) {
                if (busy && !pg_open) { logf1("css rx: power save: carrier, receiver on"); }
                for (i = 0; i < pg_preN; i++) csl_rx_feed(crx, pg_pre + (size_t)i * pg_win, pg_win, 0);
                pg_preN = 0;
                csl_rx_feed(crx, pg_buf, pg_win, 0);
                pg_open = 1; pg_quiet = busy ? 0 : pg_quiet + pg_win;
                if (pg_quiet >= pg_hang) { pg_open = 0; pg_quiet = 0; logf1("css rx: power save: quiet, receiver off"); }
            } else {
                memcpy(pg_pre + (size_t)pg_preN * pg_win, pg_buf, sizeof(float) * (size_t)pg_win); pg_preN++;
                if (pg_preN > pg_preMax) {
                    csl_rx_skip(crx, pg_win);
                    memmove(pg_pre, pg_pre + pg_win, sizeof(float) * (size_t)pg_win * (size_t)(pg_preMax));
                    pg_preN--;
                }
            }
        }
    }
}

static void css_rx_reset(void)
{
    csl_cfg c;
    char err[200], s[300];
    csl_stats st;
    csl_rx_free(crx); crx = 0; css_pg_free(); pg_on = 0; css_sense_free(css_sn); css_sn = 0;
    if (!live || modsel != 0 || !power) return;  /* built at POWER ON: tens of MB of decoder state */
    css_cfg_get(&c);
    crx = csl_rx_new(&c, (int)sf_num("general.node_id"), css_on_pkt, css_on_log, 0, err, sizeof err);
    if (!crx) { sprintf(s, "css receiver: %.200s", err); logf1(s); return; }
    css_pg_setup(&c);
    css_sense_setup(&c);
    if (pg_on) logf1("css rx: power save on: decoding only above the carrier sense (general.carrier_db / carrier_margin_db)");
    csl_rx_stats(crx, &st);
    sprintf(s, "css rx: %.3f s symbols, %g-%g Hz, chunk %d, CRC-%d, receiving at %d Hz, workspace %.0f MB", c.dur, c.f_min, c.f_max,
            c.chunk, c.crc * 8, st.rx_fs, (double)st.workspace / 1048576.0);
    logf1(s);
}

static void rl_cfg_get(rll_cfg *c)
{
    const char *v;
    rll_defaults(c);
    c->fs = eng.fs;
    c->n_fft = (int)sf_num("rl.n_fft"); c->cp_ratio = sf_num("rl.cp_ratio");
    c->f_lo = sf_num("rl.freq_lo"); c->f_hi = sf_num("rl.freq_hi");
    c->groups = (int)sf_num("rl.groups"); c->ecc = (int)sf_num("rl.ecc"); c->n_lead = (int)sf_num("rl.n_lead");
    c->gate = sf_num("rl.gate");
    v = sv("rl.fec", "cc"); c->fec = !strcmp(v, "rs") ? OFDM_RL_FEC_RS : OFDM_RL_FEC_CC;
    v = sv("rl.track", "clock");
    c->track = !strcmp(v, "resync") ? OFDM_RL_TRACK_RESYNC : !strcmp(v, "dd") ? OFDM_RL_TRACK_DD : OFDM_RL_TRACK_CLOCK;
    v = sv("rl.mrc", "noise"); c->mrc = !strcmp(v, "white") ? OFDM_RL_MRC_WHITE : OFDM_RL_MRC_NOISE;
}

static void rl_rx_reset(void)
{
    rll_cfg c;
    rll_stats st;
    char err[200], s[400];
    rll_free(rlrx); rlrx = 0;
    if (!live || modsel != MOD_RL || !power) return;
    rl_cfg_get(&c);
    rlrx = rll_new(&c, err, sizeof err);
    if (!rlrx) { sprintf(s, "robustlink: %.200s", err); logf1(s); return; }
    rll_stats_get(rlrx, &st);
    sprintf(s, "rl rx: n_fft %d cp %g, %g-%g Hz (%d carriers), G%d %s ecc %d, track %s, mrc %s, gate %.2f: %.1f b/s net, "
            "%.2f s symbols, up to %d B (%.1f s frame), workspace %.0f MB", c.n_fft, c.cp_ratio, c.f_lo, c.f_hi, st.n_occ,
            c.groups, c.fec == OFDM_RL_FEC_CC ? "cc" : "rs", c.ecc, sv("rl.track", "clock"), sv("rl.mrc", "noise"), c.gate,
            rll_net_bps(rlrx), st.sym_s, st.max_payload, st.max_frame_s, (double)st.workspace / 1048576.0);
    logf1(s);
}

static void rl_log(void *u, const char *s) { (void)u; logf1(s); }

static void rl_on_pkt(const rll_pkt *p)
{
    char s[300];
    int own = own_cb >= 0 && p->start < own_cb && p->end > own_ca;
    if (own) {
        lv_rx_own++; lastevm = p->evm_pct / 100.0;
        sprintf(s, "heard own TX (robustlink): %d B  EVM %.1f%%  coherence %.3f", p->len, p->evm_pct, p->coh);
        logf1(s); event('O', "own TX echo");
        return;
    }
    lv_rx_frames++; eng.rx_msgs++;
    memcpy(lasttext, p->data, (size_t)p->len); lasttext[p->len] = 0;
    lastevm = p->evm_pct / 100.0; last_lock = 1; eng.rx_ok = 1; eng.rx_len = p->len;
    eng.info.evm = lastevm; eng.info.errata = 0;
    sprintf(s, "RX ok (robustlink): %d B  EVM %.1f%%  coherence %.3f  %d symbols%s", p->len, p->evm_pct, p->coh, p->n_sym,
            p->cc_iters > 0 ? "  (re-estimated)" : "");
    logf1(s); event('R', lasttext); strcpy(status, "link up");
    udp_deliver((const char *)p->data, p->len);
}

static void live_rxs_reset(void)
{
    css_peer = 15; p2p_init = 0; p2p_tries = 0; p2p_retry_at = 0.0; p2p_hold_n = 0;   /* a new pair: nothing known */
    rx_mode = modsel;
    if (!live) { csl_rx_free(crx); crx = 0; rll_free(rlrx); rlrx = 0; return; }
    lv_filter_set();
    ofdm_rx_reset();
    css_rx_reset();
    rl_rx_reset();
    hs_begin();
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
    /* meter / carrier-sense threshold only (the receivers are gate-free): moved while nothing of the last 0.5 s
       reached it, so a transmission does not drag it up */
    for (k = 0; k < 10; k++) if (recent[k] > rmax) rmax = recent[k];
    if (rmax >= want) return;
    rxs_thr = want; gate_force = 0;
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

/* Help > Calibrate's Clock and CLOCKCHECK: how far the open devices' sample clocks run from the host's.  Every new
   RX or TX sample count is stamped with CLOCK_MONOTONIC; a count is first seen just after its block arrived, so the
   highest point of each second, against the nominal rate, sits on the device's line, and a least-squares line through
   those points gives its rate and a 2 sigma.  This holds on any address: a sound card, a Pluto or other I/Q radio, a
   socket.  The peer's clock against ours is what drift_learn has from the CSS chirp grid and OFDM chunk timing.
   Nothing is played.  The host clock is the reference: an NTP-disciplined host is good to a few ppm. */
typedef struct { double fs, n0, t0, bx, by, sx, sy, sxx, sxy, syy; long last; int bin, m, have; } clk_fit;
static clk_fit clk_rx, clk_tx;
static int clk_state, clk_tx_on;                  /* 0 never, 1 running, 2 done, 3 failed */
static double clk_t0, clk_len, clk_ppm[2], clk_pm[2];
static int clk_ok[2];
static char clk_res[200];

static void clk_close(clk_fit *f)
{
    if (f->bin < 0) return;
    f->sx += f->bx; f->sy += f->by; f->sxx += f->bx * f->bx; f->sxy += f->bx * f->by; f->syy += f->by * f->by; f->m++;
}

static void clk_add(clk_fit *f, long n, double t)
{
    double x, y;
    if (f->have && n == f->last) return;
    if (!f->have) { f->have = 1; f->n0 = (double)n; f->t0 = t; f->bin = -1; }
    f->last = n;
    x = t - f->t0; y = (double)n - f->n0 - f->fs * x;
    if ((int)x != f->bin) { clk_close(f); f->bin = (int)x; f->bx = x; f->by = y; }
    else if (y > f->by) { f->bx = x; f->by = y; }
}

/* ppm against the nominal rate and its 2 sigma; 0 with fewer than 5 seconds */
static int clk_solve(clk_fit *f, double *ppm, double *pm)
{
    double m = (double)f->m, sxx, sxy, syy, a, ssr;
    if (f->m < 5 || f->fs <= 0.0) return 0;
    sxx = f->sxx - f->sx * f->sx / m; sxy = f->sxy - f->sx * f->sy / m; syy = f->syy - f->sy * f->sy / m;
    if (sxx <= 0.0) return 0;
    a = sxy / sxx;
    ssr = syy - a * sxy; if (ssr < 0.0) ssr = 0.0;
    *ppm = a / f->fs * 1e6;
    *pm = 2.0 * sqrt(ssr / (m - 2.0) / sxx) / f->fs * 1e6;
    return 1;
}

static int clk_start(double secs, char *err)
{
    if (!live) { strcpy(err, "audio is not open"); return -1; }
    if (clk_state == 1) { strcpy(err, "a clock check is already running"); return -1; }
    if (secs < 5.0) secs = 5.0;
    if (secs > 600.0) secs = 600.0;
    memset(&clk_rx, 0, sizeof clk_rx); memset(&clk_tx, 0, sizeof clk_tx);
    clk_rx.fs = clk_tx.fs = (double)aio_rate();
    clk_tx_on = strcmp(aio_tx_addr(), "none") != 0;
    clk_t0 = mono_s(); clk_len = secs; clk_state = 1;
    clk_ok[0] = clk_ok[1] = 0;
    sprintf(clk_res, "measuring %.0f s", secs);
    return 0;
}

static void clk_service(void)
{
    double t;
    char s[300];
    if (clk_state != 1) return;
    if (!live) { clk_state = 3; strcpy(clk_res, "audio closed during the check"); logf1("calibrate: clock check stopped, audio closed"); return; }
    t = mono_s();
    clk_add(&clk_rx, aio_rx_total(), t);
    if (clk_tx_on) clk_add(&clk_tx, aio_tx_total(), t);
    if (t - clk_t0 < clk_len) { sprintf(clk_res, "measuring, %.0f of %.0f s", t - clk_t0, clk_len); return; }
    clk_close(&clk_rx); clk_close(&clk_tx);
    clk_ok[0] = clk_solve(&clk_rx, &clk_ppm[0], &clk_pm[0]);
    clk_ok[1] = clk_tx_on && clk_solve(&clk_tx, &clk_ppm[1], &clk_pm[1]);
    clk_state = clk_ok[0] ? 2 : 3;
    s[0] = 0;
    if (clk_ok[0]) sprintf(s, "RX %+.1f+-%.1f", clk_ppm[0], clk_pm[0]); else strcpy(s, "RX no samples");
    if (clk_ok[1]) sprintf(s + strlen(s), " TX %+.1f+-%.1f", clk_ppm[1], clk_pm[1]); else if (clk_tx_on) strcat(s, " TX idle");
    if (drift_n > 0) sprintf(s + strlen(s), " peer %+.1f", link_ppm);
    sprintf(clk_res, "%.190s", s);
    sprintf(s, "calibrate: clock ppm against the host over %.0f s, %d Hz nominal: %.150s; RX %.40s, TX %.40s", clk_len, aio_rate(),
            clk_res, aio_rx_addr(), aio_tx_addr());
    logf1(s); db_note(s + 11);
    if (drift_n > 0) { sprintf(s, "calibrate: peer clock %+.1f ppm against ours from %d measurements, last by %.40s", link_ppm, drift_n, drift_src); logf1(s); db_note(s + 11); }
}

static void clk_status(void (*out)(const char *))
{
    static const char *const ST[] = { "idle", "running", "done", "failed" };
    char o[200];
    sprintf(o, "clock.state=%s", ST[clk_state]); out(o);
    sprintf(o, "clock.secs=%.0f", clk_len); out(o);
    sprintf(o, "clock.fs=%d", aio_rate()); out(o);
    if (clk_ok[0]) { sprintf(o, "clock.rx_ppm=%+.2f", clk_ppm[0]); out(o); sprintf(o, "clock.rx_2sigma_ppm=%.2f", clk_pm[0]); out(o); }
    if (clk_ok[1]) { sprintf(o, "clock.tx_ppm=%+.2f", clk_ppm[1]); out(o); sprintf(o, "clock.tx_2sigma_ppm=%.2f", clk_pm[1]); out(o); }
    if (drift_n > 0) {
        sprintf(o, "clock.peer_ppm=%+.2f", link_ppm); out(o);
        sprintf(o, "clock.peer_from=%s", drift_src); out(o);
        sprintf(o, "clock.peer_n=%d", drift_n); out(o);
    }
    sprintf(o, "clock.result=%.180s", clk_res); out(o);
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
    if (!p->errored && css_peer >= 15 && p->src >= 0 && p->src < 15 && !strcmp(sv("general.topology", "p2p"), "p2p")) {
        css_peer = p->src;                       /* an ad hoc pair: the first station heard */
        sprintf(s, "css: peer station %d, from its first packet", css_peer); logf1(s);
    }
    if (pm) {                                    /* css_promote_ofdm: control packets and framed DATA, delivered by promote.c */
        lv_rx_frames++; lv_css_pkts++;
        sprintf(s, "css rx src=%d dst=%d %s seq=%d %d B, MF snr %.1f dB%s", p->src, p->dst, csl_type_name(p->type), p->seq, p->len,
                p->snr_db, p->errored ? " (errored: dropped)" : "");
        logf1(s);
        if (!p->errored) {
            pmc_css_heard(pm, p->src, p->snr_db, p->have_ppm, p->ppm, mono_s());   /* the neighbour table, Rechirp */
            pmc_css_rx(pm, p->src, p->dst, p->type, p->seq, p->data, p->len, mono_s());
        }
        return;
    }
    lv_rx_frames++; lv_css_pkts++; eng.rx_msgs++;
    n = p->len > RK_MAX_MSG ? RK_MAX_MSG : p->len;
    memcpy(lasttext, p->data, (size_t)n); lasttext[n] = 0;
    last_lock = 1; eng.rx_ok = 1; eng.rx_len = n;
    if (!strcmp(sv("diag.detail", "detailed"), "basic"))     /* diag.detail basic: one short line per packet */
        sprintf(s, "RX %s (CSS): %d B \"%.80s\"", p->errored ? "errored" : "ok", p->len, lasttext);
    else
        sprintf(s, "RX %s (CSS): node %d -> %d %s seq %d, %d B, %d frame(s), MF snr %.1f dB%s%s", p->errored ? "errored" : "ok",
                p->src, p->dst, csl_type_name(p->type), p->seq, p->len, p->frames, p->snr_db, p->decoder ? " (short frame)" : "",
                p->errored ? " -- a chunk failed and was not recovered, the packet may be short" : "");
    logf1(s); event('R', p->len ? lasttext : csl_type_name(p->type)); strcpy(status, "link up");
    strcpy(last_phy, "css");
    if (bcast) {                                 /* t_last: the wall clock at its last frame, from the RX index */
        double t_last = (double)time(0), lag = crx ? (double)(csl_rx_abs(crx) - p->abs_end) / eng.fs : 0.0;
        struct timespec ts;
        if (clock_gettime(CLOCK_REALTIME, &ts) == 0) t_last = (double)ts.tv_sec + ts.tv_nsec * 1e-9;
        cbc_rx(bcast, p->src, p->dst, p->type, p->seq, p->data, p->len, p->frames, !p->errored, p->snr_db,
               t_last - (lag > 0.0 ? lag : 0.0));
        return;
    }
    if (pc_rx(p)) return;                        /* the data port's framed DATA and its ACKs */
    if (p->type == 1 && n > 0) udp_deliver((const char *)p->data, n);
}

static void tx_topup(void)
{
    long k;
    while (txq && txq_pos < txq_n && aio_tx_pending() < 4L * eng.fs) {
        k = txq_n - txq_pos > 8192 ? 8192 : txq_n - txq_pos;
        k = aio_tx_push(txq + txq_pos, 0, k);
        if (k <= 0) break;
        dgc_tx(txq + txq_pos, k, aio_rx_total());
        txq_pos += k;
    }
    if (txq && txq_pos >= txq_n) { free(txq); txq = 0; txq_n = txq_pos = 0; }
    while (!txq && cq_i && cq_pos < cq_n && aio_tx_pending() < 4L * eng.fs) {
        k = cq_n - cq_pos > 8192 ? 8192 : cq_n - cq_pos;
        k = cq2_i ? aio_tx_push2(cq_i + cq_pos, cq_q + cq_pos, cq2_i + cq_pos, cq2_q + cq_pos, k)
                  : aio_tx_push(cq_i + cq_pos, cq_q + cq_pos, k);
        if (k <= 0) break;
        dgc_tx(cq_i + cq_pos, k, aio_rx_total());              /* I only: the WAV is mono */
        cq_pos += k;
    }
    if (cq_i && cq_pos >= cq_n) { free(cq_i); free(cq_q); free(cq2_i); free(cq2_q); cq_i = cq_q = cq2_i = cq2_q = 0; cq_n = cq_pos = 0; }
}

static int tx_busy(void) { return (txq && txq_pos < txq_n) || (cq_i && cq_pos < cq_n) || aio_tx_pending() > 0 || aio_tx_total() < tx_end_mark; }

/* full duplex: x[n] (levelled) straight after whatever is queued, no gap (session.play into a running pipe); returns the
   raw RX index at which it is handed to the device (AudioPipe's onset index: the canceller's reference timebase) */
static long tx_append(const float *x, long n)
{
    long left = txq ? txq_n - txq_pos : 0, start = aio_rx_total() + aio_tx_pending() + left;
    float *b = (float *)malloc(sizeof(float) * (size_t)(left + n));
    if (!b) return -1;
    if (left) memcpy(b, txq + txq_pos, sizeof(float) * (size_t)left);
    memcpy(b + left, x, sizeof(float) * (size_t)n);
    free(txq); txq = b; txq_n = left + n; txq_pos = 0;
    tx_end_mark = aio_tx_total() + aio_tx_pending() + txq_n + aio_tx_latency();
    aio_tx_frame(n, 1);                          /* straight after the queued frames: the gate extends the burst */
    tx_topup();
    return start;
}
static long tx_queued(void) { return aio_tx_pending() + (txq ? txq_n - txq_pos : 0) + (cq_i ? cq_n - cq_pos : 0); }   /* AudioPipe.tx_pending */

/* queue x[n] (already levelled; taken over) after the inter-frame gap; returns the raw RX index it enters the line */
static long tx_queue(float *x, long n)
{
    static float z[4096];
    long queued_end = aio_tx_total() + aio_tx_pending(), gap, k, start;
    /* inter-frame gap: the receiver closes a burst after 0.3 s of quiet and decodes one frame per burst */
    gap = tx_end_mark - aio_tx_latency() + (long)(0.45 * eng.fs) - queued_end;
    while (gap > 0) { k = gap > 4096 ? 4096 : gap; k = aio_tx_push(z, 0, k); if (k <= 0) break; dgc_tx(z, k, aio_rx_total()); gap -= k; }
    start = aio_rx_total() + aio_tx_pending() + aio_tx_latency();
    tx_end_mark = aio_tx_total() + aio_tx_pending() + n + aio_tx_latency();
    free(txq); txq = x; txq_n = n; txq_pos = 0;
    aio_tx_frame(n, 0);                          /* one frame for the TX gate; the gap above is silence */
    tx_topup();
    return start;
}

/* ---- the OFDM handshake (hs_link.c, the Qt app's OfdmLink._handshake): general.modem ofdm_only handshakes at POWER ON / RESTART
   before any data, on every link type, as the Qt link does.  It hears the clock-corrected receive stream with our own TX window
   muted (Qt's _collect), plays through the TX queue, and the OFDM data receiver is not fed until the link is up.  Up: the
   negotiated tables are logged and kept (INFO ofdm.link.*).  Once up the same object runs the Qt data plane on those tables
   (general.link_type half: windows + ACK/retries; oneway / stream: general.sender's frames or streams, the other end listens;
   arq: stop-and-wait bursts + ACKs; full: the continuous carrier): SEND goes to hsl_send,
   frames for us reach udp_deliver, and the old fixed-table receivers (ofl / ofdm_rxs) are not fed while it exists. ---- */
static int hsk_last = -1;
static dx_ec *hs_ec;                             /* duplex ec: the echo canceller on the raw capture (Qt's _collect) */
static int hs_full;                              /* general.link_type full: our own TX is not muted once the far end can talk over it */
static int hs_disable;                           /* --selftest-live only: a one-node loopback cannot handshake with itself */
static int lc_on;                                /* CALIBRATE LINK: hsk is its link while the modem is off */

static long id_wrap(float **buf, long *nt, int inl);
static long id_before(float **buf, long *nt);
static float *hs_id_slot(void *u, long *n);
static void hs_id_sent(void *u, long n, const char *why);
static void hs_ident(void *u, const char *call);
static int hs_is_ident(void *u, const double *x, long n);
static int hs_id_frame(void *u, char *call, int take);
static void hs_id_frame_heard(void *u, const char *call);
static int hs_play(void *u, const float *x, long n, int ident)      /* session.play(audio, ident) */
{
    long start;
    float *b;
    (void)u;
    if (!live || rng_busy()) return -1;
    if (txq && txq_pos < txq_n) return 1;
    if (ports_tx_blocked(0)) return 1;               /* another port keyed or hearing a burst: ports.iso_0k turns */
    {   /* the TX rules before queuing: a hold is "not now", off the link's timers; a refusal is never queued or counted */
        double w;
        char why[200], m[300];
        if (!aio_tx_clearance((double)n / eng.fs, &w, why, (int)sizeof why)) {
            sprintf(m, "TX refused by the TX rules, %.1f s burst not queued: %.200s", (double)n / eng.fs, why); logf1(m);
            return -2;
        }
        if (w > 0.0) return 1;
    }
    b = (float *)malloc(sizeof(float) * (size_t)n);
    if (!b) return -1;
    memcpy(b, x, sizeof(float) * (size_t)n);
    if (!ident && hsk_last != HSL_UP) id_before(&b, &n);  /* _send_hs: the ID on its own before a handshake burst, when due */
    id_wrap(&b, &n, ident);                              /* ident.wrap(samples, inline=ident) */
    start = tx_queue(b, n);
    if (hs_ec) dx_ec_add_ref(hs_ec, start - aio_tx_latency(), b, n);   /* tx_onset_hooks: the index it goes to the sink */
    own_a = start - eng.fs / 4; own_b = start + n + eng.fs / 2;
    { double cs = (double)lv_cfed + (double)(start - lv_fed) / lv_drs.step;
      own_ca = (long)cs - eng.fs / 4; own_cb = (long)(cs + n / lv_drs.step) + eng.fs / 2; }
    lv_tx_frames++;
    strcpy(status, hsk_last == HSL_UP ? "transmitting" : "handshake: transmitting");
    return 0;
}
static int hs_busy(void *u) { (void)u; return tx_busy() || ports_tx_blocked(0); }   /* ports.iso_0k turns */
static int hs_gate(void *u, double dur, double *wait, char *why, int cap)   /* hsl_set_gate: Session.tx_hold_s */
{
    (void)u;
    return aio_tx_clearance(dur, wait, why, cap);
}
static int hs_stream(void *u, const float *x, long n)                 /* full duplex: session.play(audio, ident=False) */
{
    float *b;
    long start;
    (void)u;
    if (!live || rng_busy()) return -1;
    b = (float *)malloc(sizeof(float) * (size_t)n);
    if (!b) return -1;
    memcpy(b, x, sizeof(float) * (size_t)n);
    id_wrap(&b, &n, 0);                                  /* ident.wrap(inline=False): a due ID is owed, nothing added */
    start = tx_append(b, n);
    if (start >= 0 && hs_ec) dx_ec_add_ref(hs_ec, start, b, n);
    if (start >= 0) {
        own_a = (own_b >= 0 && own_b > start) ? own_a : start - eng.fs / 4; own_b = start + aio_tx_latency() + n + eng.fs / 2;
        { double cs = (double)lv_cfed + (double)(start + aio_tx_latency() - lv_fed) / lv_drs.step;
          if (!(own_cb >= 0 && own_cb > (long)cs)) own_ca = (long)cs - eng.fs / 4;
          own_cb = (long)(cs + n / lv_drs.step) + eng.fs / 2; }
    }
    free(b);
    return start >= 0 ? 0 : -1;
}
static long hs_pending(void *u) { (void)u; return tx_queued(); }
static void hs_log(void *u, const char *s) { (void)u; logf1(s); }
static void hs_deliver(void *u, const unsigned char *d, int n, int seq, double evm)    /* OfdmLink.on_data */
{
    char s[160];
    int m = n > RK_MAX_MSG ? RK_MAX_MSG : n;
    (void)u;
    lv_rx_frames++; eng.rx_msgs++;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    lastevm = evm / 100.0; last_lock = 1; eng.rx_ok = 1; eng.rx_len = m; eng.info.evm = evm / 100.0;
    sprintf(s, "RX ok: %d B  seq %d  EVM %.1f%%  (Qt frame, negotiated table)", n, seq, evm);
    logf1(s); event('R', lasttext); strcpy(status, "link up");
    if (headless) {                              /* ModemFeed.on_data: the window prints each piece it hears */
        int k;
        fputs("mesh rx: '", stdout);
        for (k = 0; k < n; k++) {
            int c = d[k];
            if (c == '\\' || c == '\'') printf("\\%c", c);
            else if (c >= 32 && c < 127) putchar(c);
            else printf("\\x%02x", c);
        }
        printf("' %dB\n", n); fflush(stdout);
    }
    strcpy(last_phy, "ofdm");
    ports_bridge(0, p2p_peer(), d, n);         /* ports.bridge: on to the other ports */
    if (pm) { pmc_link_rx(pm, d, n); return; }  /* it delivers (pm_deliver) */
    udp_deliver((const char *)d, n);
}
/* HubMac.on_data(origin, page): the window prints the page; the host gets it as SerialBridge._mesh_rx does, with
   '@<origin>:' in front under serial.page_addr ascii */
static void page_rx(int origin, const unsigned char *d, int n, const char *what)
{
    char s[160], *b;
    int m = n > RK_MAX_MSG ? RK_MAX_MSG : n, k;
    lv_rx_frames++; eng.rx_msgs++;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    last_lock = 1; eng.rx_ok = 1; eng.rx_len = m;
    sprintf(s, "RX ok: %d B page from node %d (%.40s)", n, origin, what);
    logf1(s); event('R', lasttext); strcpy(status, "page received");
    if (headless) {
        fputs("mesh rx: '", stdout);
        for (k = 0; k < n; k++) {
            int c = d[k];
            if (c == '\\' || c == '\'') printf("\\%c", c);
            else if (c >= 32 && c < 127) putchar(c);
            else printf("\\x%02x", c);
        }
        printf("' %dB\n", n); fflush(stdout);
    }
    strcpy(last_phy, "ofdm");
    ports_bridge(0, origin, d, n);               /* ports.bridge: on to the other ports */
    if (strcmp(sv("serial.page_addr", "off"), "ascii")) { udp_deliver((const char *)d, n); return; }
    b = (char *)malloc((size_t)n + 4);
    if (!b) return;
    sprintf(b, "@%X:", origin & 0xF);
    memcpy(b + 3, d, (size_t)n);
    udp_deliver(b, n + 3);
    free(b);
}
static void hub_page(void *u, int origin, const unsigned char *d, int n) { (void)u; page_rx(origin, d, n, "hub"); }
/* the mesh broadcast plane: a frame to us or to every node, with its origin */
static void mesh_page(void *u, int origin, int seq, const unsigned char *d, int n) { (void)u; (void)seq; page_rx(origin, d, n, "mesh"); }
/* a broadcast-plane frame not for us: ports.bridge mesh may carry it whole to another port */
static void mesh_heard0(void *u, const unsigned char *f, int bl) { (void)u; ports_mesh_heard(0, f, bl); }

static int hs_sending;                           /* a SEND the link has not finished (SENDWAIT waits for it) */
static void hs_sent(void *u, int ok)
{
    (void)u;
    if (hs_sending > 0) hs_sending--;            /* a count: a hub host may have several pages waiting */
    hs_last_ok = ok;
    ctl_events_sent(ok);
    if (pm) pmc_link_sent(pm, ok);
    if (ok) { eng.tx_msgs++; logf1("OFDM send done"); }
    else { eng.retries++; logf1("OFDM send failed: no ACK after the window retries"); event('X', "send failed"); }
}

/* ---- the complex-baseband OFDM link (iq_link.c, the Qt app's IqLink under iq_phy.IqPeerLink): an I/Q device on both sides
   (iq: socket or a stereo card /iq) with general.phy complex (top bar Modem: IQ Complex).  The Qt app picks this PHY
   from the interface alone; its IqConfig is iq_device_cfg(output.sample_rate): 48 kHz here, the band 8 % inside +-24 kHz.
   Raw I/Q in, no band filters or clock correction; TX through the complex queue.  Role and ofdm.hs_timeout_s as the real link. ---- */
static iql *iqk;
static int iqk_last = -1, iq_sending;
static int send_cap(void)                        /* one message on the running link: the complex link, a stream link, the rest */
{
    if (ports_bond_on()) return ports_bond_max();
    if (iqk) return (int)IQL_CAPACITY;
    if (hsk && !strcmp(sv("general.link_type", "half"), "stream")) return (int)HSL_MAX_STREAM;
    return HSL_MAX_SEND;
}
static int iq_mode(void) { return live && modsel == 2 && aio_rx_iq() && aio_tx_iq(); }   /* general.phy complex: the Modem picks it, never the device */
static int iq_play(void *u, const float *i, const float *q, long n)    /* Session.play_raw: after whatever is queued */
{
    long left = cq_i ? cq_n - cq_pos : 0;
    float *a, *b;
    (void)u;
    if (!live || rng_busy()) return -1;
    a = (float *)malloc(sizeof(float) * (size_t)(left + n)); b = (float *)malloc(sizeof(float) * (size_t)(left + n));
    if (!a || !b) { free(a); free(b); return -1; }
    if (left) { memcpy(a, cq_i + cq_pos, sizeof(float) * (size_t)left); memcpy(b, cq_q + cq_pos, sizeof(float) * (size_t)left); }
    memcpy(a + left, i, sizeof(float) * (size_t)n); memcpy(b + left, q, sizeof(float) * (size_t)n);
    if (cq2_i) {                                 /* TX chain 2 queued too: silence beside these samples, kept in step */
        float *a2 = (float *)calloc((size_t)(left + n), sizeof(float)), *b2 = (float *)calloc((size_t)(left + n), sizeof(float));
        if (a2 && b2 && left) { memcpy(a2, cq2_i + cq_pos, sizeof(float) * (size_t)left); memcpy(b2, cq2_q + cq_pos, sizeof(float) * (size_t)left); }
        free(cq2_i); free(cq2_q); cq2_i = a2 && b2 ? a2 : 0; cq2_q = a2 && b2 ? b2 : 0;
        if (!cq2_i) { free(a2); free(b2); }
    }
    free(cq_i); free(cq_q); cq_i = a; cq_q = b; cq_n = left + n; cq_pos = 0;
    tx_end_mark = aio_tx_total() + aio_tx_pending() + cq_n + aio_tx_latency();
    aio_tx_frame(n, 1);
    tx_topup();
    lv_tx_frames++;
    return 0;
}
/* transmit diversity: both TX chains queued alike, chain 2 beside cq; iq_play's steps for the two together */
static int iq_play2(void *u, const float *i, const float *q, const float *i2, const float *q2, long n)
{
    long left = cq_i ? cq_n - cq_pos : 0;
    size_t sz = sizeof(float) * (size_t)(left + n), sl = sizeof(float) * (size_t)left, sn = sizeof(float) * (size_t)n;
    float *a, *b, *a2, *b2;
    (void)u;
    if (!live || rng_busy()) return -1;
    if (left && !cq2_i) return -1;               /* one-chain samples still queued: chain 2 would fall behind them */
    a = (float *)malloc(sz); b = (float *)malloc(sz); a2 = (float *)malloc(sz); b2 = (float *)malloc(sz);
    if (!a || !b || !a2 || !b2) { free(a); free(b); free(a2); free(b2); return -1; }
    if (left) {
        memcpy(a, cq_i + cq_pos, sl); memcpy(b, cq_q + cq_pos, sl);
        memcpy(a2, cq2_i + cq_pos, sl); memcpy(b2, cq2_q + cq_pos, sl);
    }
    memcpy(a + left, i, sn); memcpy(b + left, q, sn); memcpy(a2 + left, i2, sn); memcpy(b2 + left, q2, sn);
    free(cq_i); free(cq_q); free(cq2_i); free(cq2_q);
    cq_i = a; cq_q = b; cq2_i = a2; cq2_q = b2; cq_n = left + n; cq_pos = 0;
    tx_end_mark = aio_tx_total() + aio_tx_pending() + cq_n + aio_tx_latency();
    aio_tx_frame(n, 1);
    tx_topup();
    lv_tx_frames++;
    return 0;
}
static long iq_pending(void *u) { (void)u; return tx_queued(); }
static void iq_log(void *u, const char *m) { (void)u; logf1(m); }
static void iq_deliver(void *u, const unsigned char *d, long n)       /* IqPeerLink.on_data */
{
    char s[160];
    long m = n > RK_MAX_MSG ? RK_MAX_MSG : n;
    (void)u;
    lv_rx_frames++; eng.rx_msgs++;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    last_lock = 1; eng.rx_ok = 1; eng.rx_len = (int)m;
    sprintf(s, "RX ok (complex): %ld B", n);
    logf1(s); event('R', lasttext); strcpy(status, "link up");
    udp_deliver((const char *)d, (int)n);
}
static void iq_sent(void *u, int ok, const char *why)
{
    char s[240];
    (void)u;
    iq_sending = 0;
    if (ok) { eng.tx_msgs++; logf1("complex send done"); }
    else { eng.retries++; sprintf(s, "complex send failed: %.200s", why); logf1(s); event('X', "send failed"); }
}
/* Settings > MIMO-OFDM, receive diversity: RX chain 2 of the complex link, its samples drained into iqk beside chain 1 */
static divrx *dvx;
static char dvx_sig[200];
static long dvx_ovf;
static void mimo_sig(char *o)
{
    sprintf(o, "%.10s|%.10s|%.4s|%.12s|%.10s", sv("mimo.rx_diversity", "off"), sv("mimo.rx2_source", "chain"), sv("mimo.rx2_chain", "2"),
            sv("mimo.max_skew_ms", "2000"), sv("mimo.tx_diversity", "off"));
}
static void dvx_stop(void) { divrx_close(dvx); dvx = 0; }
static void dvx_start(void)
{
    char addr[320], who[48], err[300], s[460];
    int rc;
    dvx_stop();
    if (!iqk) return;
    rc = ds_div_addr(addr, (int)sizeof addr, who, (int)sizeof who, err, (int)sizeof err);
    if (rc == 0) return;
    if (rc < 0) { sprintf(s, "MIMO-OFDM: receive diversity not started, one RX chain: %.300s", err); logf1(s); event('X', "MIMO-OFDM chain 2 refused"); return; }
    dvx = divrx_open(addr, aio_rate(), err, (int)sizeof err);
    if (!dvx) { sprintf(s, "MIMO-OFDM: chain 2 %.40s did not open, one RX chain: %.300s", who, err); logf1(s); event('X', "MIMO-OFDM chain 2 failed"); return; }
    dvx_ovf = aio_overflows();
    sprintf(s, "MIMO-OFDM: receive diversity %s, chain 2 = %.40s at %.200s; lined up from the first frame both chains decode",
            sv("mimo.rx_diversity", "off"), who, addr);
    logf1(s);
}
/* chain 2 into the link after chain 1's block; a gap on either side starts the line-up again */
static void dvx_pump(void)
{
    static float di[4096], dq[4096];
    long m;
    int rs = 0;
    char s[260];
    if (!dvx || !iqk) return;
    if (aio_overflows() != dvx_ovf) { dvx_ovf = aio_overflows(); divrx_flush(dvx); }   /* chain 1 lost samples */
    while ((m = divrx_read(dvx, di, dq, 4096, &rs)) > 0 || rs) {
        if (rs) { iql_div_reset(iqk); rs = 0; }
        if (m <= 0) break;
        iql_feed_div(iqk, di, dq, m);
    }
    if (divrx_msg(dvx, s, (int)sizeof s)) logf1(s);
}

static void iq_stop(void) { dvx_stop(); iql_free(iqk); iqk = 0; iqk_last = -1; iq_sending = 0; free(cq_i); free(cq_q); free(cq2_i); free(cq2_q); cq_i = cq_q = cq2_i = cq2_q = 0; cq_n = cq_pos = 0; }
static void iq_begin(void)
{
    iql_cfg c;
    iql_io io;
    char err[200], s[300];
    const char *role = sv("general.role", "auto");
    int me = (int)sf_num("general.node_id"), peer = 15;
    iq_stop();
    iql_cfg_default(&c, aio_rate(), me, peer);
    c.initiator = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : p2p_init;   /* auto: p2p_auto */
    c.hs_timeout_s = sf_num("ofdm.hs_timeout_s");
    if ((int)sf_num("ofdm.max_bits_per_bin") >= 8) c.max_bits = (int)sf_num("ofdm.max_bits_per_bin");   /* 256 / 1024-QAM: c89 only,
                                                                       opt-in; the Qt link's profile stops at 6 */
    c.frame_ms = sf_num("ofdm.frame_ms"); c.frame_max_ms = sf_num("ofdm.frame_max_ms");   /* frames sized in time */
    c.frame_min_bytes = (int)sf_num("ofdm.frame_min_bytes");
    {   /* Settings > MIMO-OFDM: 1x2 receive diversity, this end only */
        const char *dm = sv("mimo.rx_diversity", "off");
        c.div_mode = !strcmp(dm, "mrc") ? 1 : !strcmp(dm, "select") ? 2 : 0;
        c.div_max_skew_s = sf_num("mimo.max_skew_ms") / 1000.0;
        c.tx_div = !strcmp(sv("mimo.tx_diversity", "off"), "alamouti");   /* both ends */
    }
    mimo_sig(dvx_sig);
    io.u = 0; io.play = iq_play; io.tx_pending = iq_pending; io.log = iq_log; io.deliver = iq_deliver; io.sent = iq_sent;
    io.play2 = aio_tx2() ? iq_play2 : 0;     /* 0: iql_new refuses transmit diversity, the TX device has one chain */
    iqk = iql_new(&c, &io, err, (int)sizeof err);
    if (!iqk) { sprintf(s, "complex link not started: %.200s", err); logf1(s); strcpy(status, "complex link failed"); return; }
    sprintf(s, "complex link: node %d -> %d, %s, %d sps, band %+.0f..%+.0f Hz, n_fft %d, fec 2/3%s", me, peer,
            c.initiator ? "initiator" : "responder", c.fs, c.band_lo, c.band_hi, c.n_fft,
            c.tx_div ? ", Alamouti on two TX chains" : "");
    logf1(s);
    if (c.div_mode) dvx_start();
    iql_start(iqk, mono_s());
    iqk_last = IQL_NEG;
    strcpy(status, "complex: negotiating");
    event('H', "complex link negotiating");
}
static void iq_service(void)
{
    int st;
    if (!iqk) return;
    {   /* a MIMO-OFDM setting changed: the link starts again with it */
        char ms[200];
        mimo_sig(ms);
        if (strcmp(ms, dvx_sig)) { logf1("MIMO-OFDM settings changed: the complex link starts again"); hs_begin(); return; }
    }
    st = iql_poll(iqk, mono_s());
    if (st != iqk_last) {
        iql_status q;
        char s[200];
        iql_get(iqk, &q);
        if (st == IQL_UP) { strcpy(status, "link up"); event('H', "complex link up");
            sprintf(s, "complex link up: TX %d / RX %d bits per symbol", q.tx_bits, q.rx_bits); logf1(s); }
        else if (st == IQL_FAILED) { strcpy(status, "complex: negotiate failed"); event('X', "complex negotiate failed"); }
        else if (st == IQL_NEG) strcpy(status, "complex: negotiating");
        iqk_last = st;
        if (st == IQL_UP && p2p_hold_n) p2p_release();
        else if (st == IQL_FAILED && p2p_auto() && p2p_init) p2p_failed();   /* it retries on its own as a listener */
    }
}

static void hs_stop(void) { hub_free(hbk); hbk = 0; msh_free(msk); msk = 0; hsl_free(hsk); hsk = 0; hsk_last = -1; dx_ec_free(hs_ec); hs_ec = 0; hs_full = 0; iq_stop(); }

static bats_saved *bc_saved;                     /* ofdm_broadcast: the udp.bat_file tables the link comes up on */
static int bc_have_saved;
static int udp_bcast(void) { return !strcmp(sv("general.modem", "css"), "ofdm_broadcast"); }

/* OfdmLink's PHY, handshake, level and carrier sense fields from the settings: the modem link and CALIBRATE LINK */
static void hs_base_cfg(hsl_cfg *c, const char *role)
{
    hsl_defaults(c);
    c->probe.fs = eng.fs; c->probe.n_fft = (int)sf_num("ofdm.n_fft"); c->probe.cp_ratio = sf_num("ofdm.cp_ratio");
    c->probe.f_lo = sf_num("ofdm.freq_lo"); c->probe.f_hi = sf_num("ofdm.freq_hi");
    c->probe.pilot_spacing = (int)sf_num("ofdm.pilot_spacing"); c->probe.probe_s = sf_num("ofdm.probe_duration_s");
    c->probe.meas_syms = (int)sf_num("ofdm.probe_meas_syms"); c->probe.margin_db = sf_num("ofdm.snr_margin_db");
    c->probe.max_bits = (int)sf_num("ofdm.max_bits_per_bin"); c->probe.isi_derate = sf_num("ofdm.isi_derate");
    c->initiator = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : p2p_init;   /* auto: p2p_auto */
    c->hs_retries = (int)sf_num("ofdm.hs_retries");
    c->wait_probe_s = sf_num("ofdm.wait_probe_s"); c->wait_msg_s = sf_num("ofdm.wait_msg_s");
    c->hs_timeout_s = sf_num("ofdm.hs_timeout_s"); c->poll_s = sf_num("ofdm.poll_s");
    c->amplitude = sf_num("ofdm.amplitude"); c->carrier_db = sf_num("general.carrier_db");
    c->carrier_margin_db = sf_num("general.carrier_margin_db");
    c->power_save = sf_bool("general.power_save");
    c->ignore_busy = sf_bool("general.ignore_busy");
    c->keyup_tone = sf_bool("general.keyup_tone") || ds_key_line(DS_MODEM, 0, 0) == 1;   /* or the modem Output slot's key line */
    c->keyup_lead_s = sf_num("general.keyup_lead_s");
    c->keyup_hz = sf_num("general.keyup_tone_hz");
    {   /* MainWindow._apply_sense: carrier sense by our symbols (cca.c) unless general.carrier_sense level; our steady
           pitches are the key-up tone and, with a CW station ID, its tone */
        double tones[2];
        int nt = 0;
        const char *idm = sv("ham.id_mode", "cw");
        c->cs_symbol = strcmp(sv("general.carrier_sense", "symbol"), "level") != 0;
        c->sense_signal = !strcmp(sv("general.carrier_detect", "level"), "signal");
        if (c->keyup_tone) tones[nt++] = c->keyup_hz;
        if (sf_bool("ham.enabled") && !strcmp(sv("ham.ident_mode", "ascii"), "ascii") && (!strcmp(idm, "cw") || !strcmp(idm, "both")))
            tones[nt++] = sf_num("ham.cw_tone_hz");
        cca_spec_make(&c->sense, eng.fs, c->probe.n_fft, c->probe.cp_ratio, c->probe.f_lo, c->probe.f_hi, 1024, 0, 0, 0,
                      tones, nt, sf_num("general.sense_ofdm_thr"), sf_num("general.sense_chirp_thr"));
        if (c->sense_signal) { char d[200], o[260]; cca_spec_describe(&c->sense, d); sprintf(o, "carrier detect: signal (%.200s)", d); logf1(o); }
    }
    hsp_set_snr_estimator(!strcmp(sv("ofdm.snr_estimator", "mean"), "percentile"));   /* every probe the link makes */
}

/* the data plane of a link from the OFDM settings, link type lt: port 0's link and every port's, ports.c */
static void hs_data_cfg(hsl_cfg *cp, const char *lt)
{
    const char *sd = sv("general.sender", "initiator");
        cp->mode = !strcmp(lt, "half") ? HSL_MODE_HALF : !strcmp(lt, "oneway") ? HSL_MODE_ONEWAY
               : !strcmp(lt, "full") ? HSL_MODE_FULL : !strcmp(lt, "stream") ? HSL_MODE_STREAM
               : !strcmp(lt, "arq") ? HSL_MODE_ARQ : HSL_MODE_OTHER;
        cp->sender = !strcmp(sd, "responder") ? 1 : !strcmp(sd, "both") ? 2 : 0;
        cp->node_id = (int)sf_num("general.node_id"); cp->peer_id = pm_peer >= 0 ? pm_peer : 15;
        cp->learn_peer = pm_peer < 0;            /* an ad hoc pair: the peer from its first frame */
        cp->chunk_bytes = (int)sf_num("ofdm.chunk_bytes");
        cp->frame_ms = sf_num("ofdm.frame_ms");                                   /* 0 when the table lacks it */
        cp->frame_max_ms = sf_num("ofdm.frame_max_ms"); cp->frame_min_bytes = (int)sf_num("ofdm.frame_min_bytes");
        {   double mb;                                  /* the split probe under a short TX burst limit, PLUTO_ISM.md */
            if (aio_gate_max_burst(&mb)) cp->probe_burst_s = mb - 0.1;
        }
        if (cp->frame_max_ms <= 0.0) cp->frame_max_ms = 4000.0;
        if (cp->frame_min_bytes < 1) cp->frame_min_bytes = 16;
        cp->retries = (int)sf_num(pty_on ? "serial.retries" : "ofdm.retries");   /* the port's retries while it is open */
        cp->window_s = sf_num("ofdm.window_s"); cp->guard_s = sf_num("ofdm.guard_s");
        cp->gap_s = sf_num("ofdm.gap_s"); cp->hang_s = sf_num("ofdm.hang_s");
        cp->table_adapt = sf_bool("ofdm.table_adapt");
        cp->table_fall_s = sf_num("ofdm.table_fall_s"); cp->table_rise_s = sf_num("ofdm.table_rise_s");
        /* full duplex (OfdmConfig "Full duplex" + re-probe fields) */
        cp->duplex = !strcmp(sv("ofdm.duplex", "fdd"), "ec");
        cp->ec_taps = (int)sf_num("ofdm.ec_taps"); cp->ec_window = (int)sf_num("ofdm.ec_window");
        cp->duplex_split = !strcmp(sv("ofdm.duplex_split", "bits"), "hz");
        cp->duplex_guard_hz = sf_num("ofdm.duplex_guard_hz");
        cp->ack_wait_s = sf_num("ofdm.ack_wait_s"); cp->stream_poll_s = sf_num("ofdm.stream_poll_s");
        cp->tx_window_chunks = (int)sf_num("ofdm.tx_window_chunks");   /* arq: RSV1 / STA1 windows, 0 = stop-and-wait */
        /* carrier schedule (mel.c): arq DATA frames and window slots play a score */
        sprintf(cp->schedule_tx, "%.255s", sv("ofdm.schedule_tx", "")); sprintf(cp->schedule_rx, "%.255s", sv("ofdm.schedule_rx", ""));
        cp->schedule_step_carriers = (int)sf_num("ofdm.schedule_step_carriers");
        cp->schedule_boost_db = sf_num("ofdm.schedule_boost_db");
        cp->reprobe_s = sf_num("ofdm.reprobe_s"); cp->reprobe_off_s = sf_num("ofdm.reprobe_off_s");
        cp->reprobe_bits = (int)sf_num("ofdm.reprobe_bits");
        cp->half_reprobe = sf_bool("ofdm.half_reprobe");                /* c89 only: PRQ1 and probe parts on half */
        cp->rl_cap = !strcmp(sv("ofdm.rate_cap", "table"), "robustlink");
        cp->rl_auto = !strcmp(sv("ofdm.rate_cap", "table"), "auto"); cp->rl_auto_bits = (int)sf_num("ofdm.fallback_bits");
        cp->fade_misses = (int)sf_num("ofdm.fade_misses");
        {   /* OfdmConfig.responder_share: ratio "a/b" (or a:b) overrides dl_frac and is strict */
            const char *r = sv("ofdm.ratio", "");
            double ra, rb;
            char sep;
            while (*r == ' ') r++;
            cp->share = sf_num("ofdm.dl_frac"); cp->share_strict = 0;
            if (*r) {
                if (sscanf(r, "%lf %c %lf", &ra, &sep, &rb) == 3 && (sep == '/' || sep == ':') && ra > 0 && rb > 0) {
                    cp->share = rb / (ra + rb); cp->share_strict = 1;
                } else cp->share_strict = -1;
            }
        }
}

/* a mesh node's config from the general page over link config c: port 0's and every port's, ports.c */
static void hs_mesh_fill(msh_cfg *mc, const hsl_cfg *c, const char *role)
{
    msh_defaults(mc);
    mc->link = *c;
        mc->node_id = (int)sf_num("general.node_id"); mc->mesh_dst = 0;   /* the best neighbour, or the send's own */
        mc->rx_host = (int)sf_num("serial.rx_host");
        mc->role = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : -1;
        mc->beacon = sf_bool("general.beacon");
        mc->auto_link = sf_bool("general.auto_link") && !strcmp(sv("general.blockout_role", "off"), "off");
        mc->beacon_min_s = sf_num("general.beacon_min_s"); mc->beacon_max_s = sf_num("general.beacon_max_s");
        mc->first_beacon_s = sf_num("general.first_beacon_s");
        mc->seed = (unsigned long)time(0) ^ (unsigned long)mc->node_id;
        mc->airtime_windows = sf_bool("general.airtime_windows");      /* mesh_mac.Airtime on the wall clock */
        mc->hs_window_s = sf_num("general.hs_window_s"); mc->hs_slots = (int)sf_num("general.hs_slots");
        mc->hs_guard_s = sf_num("general.hs_guard_s"); mc->hs_init_offset_s = sf_num("general.hs_init_offset_s");
        mc->plane = !strcmp(sv("general.mesh_plane", "links"), "broadcast") ? MSH_PLANE_BCAST : MSH_PLANE_LINKS;
        mc->hop_limit = (int)sf_num("general.hop_limit"); mc->retries = (int)sf_num("general.mesh_retries");
        mc->slot_s = sf_num("general.slot_s"); mc->cw_slots = (int)sf_num("general.cw_slots");
        mc->cw_max_slots = (int)sf_num("general.cw_max_slots"); mc->ack_stagger_s = sf_num("general.ack_stagger_s");
        mc->id_slot_s = sf_num("general.id_slot_s");
        mc->tx_tail_s = sf_num("general.tx_tail_s"); mc->link_idle_s = sf_num("general.link_idle_s");
        mc->settle_s = 0.6;                       /* _settle_s: a ham CW ID is a burst of its own after the frame */
        if (sf_bool("ham.enabled") && !strcmp(sv("ham.ident_mode", "ascii"), "ascii")
            && (!strcmp(sv("ham.id_mode", "cw"), "cw") || !strcmp(sv("ham.id_mode", "cw"), "both"))
            && sf_num("ham.cw_gap_s") + sf_num("general.cw_id_hold_s") > mc->settle_s)
            mc->settle_s = sf_num("ham.cw_gap_s") + sf_num("general.cw_id_hold_s");
        mc->announce_round = sf_bool("general.announce_round");
        mc->announce_bat_mode = !strcmp(sv("general.announce_bat_mode", "pairwise"), "broadcast") ? MSH_BAT_BROADCAST : MSH_BAT_PAIRWISE;
        mc->announce_bat_turn_s = sf_num("general.announce_bat_turn_s"); mc->announce_cycle_s = sf_num("general.announce_cycle_s");
        {
            struct timespec w;
            clock_gettime(CLOCK_REALTIME, &w);
            mc->wall_off = (double)w.tv_sec + w.tv_nsec * 1e-9 - mono_s();
        }
        {   /* MainWindow._schedule_blockout: the settings-driven blockout trial */
            const char *br = sv("general.blockout_role", "off");
            mc->blockout_role = !strcmp(br, "announce") ? MSH_BO_ANNOUNCE : !strcmp(br, "reply") ? MSH_BO_REPLY : MSH_BO_OFF;
            mc->blockout_peer = (int)sf_num("general.blockout_peer");
            mc->blockout_at_s = sf_num("general.blockout_at_s"); mc->blockout_duration_s = sf_num("general.blockout_duration_s");
            sprintf(mc->blockout_go_file, "%.200s", sv("general.blockout_go_file", ""));
            sprintf(mc->blockout_payload, "%.250s", sv("general.blockout_payload", "blockout-demo-payload"));
        }
}

/* a hub MAC's config from the general page over link config c, topology tp: hub or hub_relay */
static void hs_hub_fill(hub_cfg *hc, const hsl_cfg *c, const char *tp)
{
    hub_defaults(hc);
    hc->link = *c;
    hc->node_id = (int)sf_num("general.node_id"); hc->hub_id = (int)sf_num("general.hub_id");
    hc->n_nodes = (int)sf_num("general.hub_nodes"); hc->relay = !strcmp(tp, "hub_relay");
    hc->turn_s = sf_num("general.hub_turn_s"); hc->cycle_s = sf_num("general.hub_cycle_s");
    hc->page_timeout_s = sf_num("general.hub_page_timeout_s");
    hc->guard_s = sf_num("general.hub_guard_s"); hc->decode_s = sf_num("general.hub_decode_s");
    hc->key_cs_s = sf_num("general.hub_key_cs_s"); hc->lost_s = sf_num("general.hub_lost_s");
    hc->miss_limit = (int)sf_num("general.hub_miss_limit"); hc->bcast_retries = (int)sf_num("general.hub_bcast_retries");
    hc->min_bcast_bits = (int)sf_num("general.hub_min_bcast_bits");
    hc->seed = (unsigned long)time(0) ^ (unsigned long)hc->node_id;
}

static void hs_begin(void)
{
    hsl_cfg c;
    hsl_io io;
    char err[200], s[260];
    const char *role = sv("general.role", "auto");
    hs_stop();
    if (live && power && !hs_disable && iq_mode()) { iq_begin(); return; }
    if (live && power && modsel == 2) { logf1("complex (I/Q) PHY: needs an I/Q device on both sides (iq:HOST:PORT, or a stereo card with /iq)"); return; }
    if (!live || !power || (modsel != 1 && pm_force < 0) || hs_disable) return;
    hs_base_cfg(&c, role);
    {   /* the data plane (OfdmConfig link fields) */
        const char *lt = sv("general.link_type", "half");
        hs_data_cfg(&c, lt);
        if (pm_force >= 0) {                              /* MeshNode._new_audio_link: arq, both ends send, ack_wait >= 15 s */
            c.initiator = pm_force; c.mode = HSL_MODE_ARQ; c.sender = 2;
            if (c.ack_wait_s < 15.0) c.ack_wait_s = 15.0;
        } else if (c.mode == HSL_MODE_OTHER) { sprintf(s, "hs: general.link_type %.20s has no data plane in the c89 build (half, oneway, stream, full and arq do): handshake only", lt); logf1(s); }
    }
    {   /* general.modem picks the PHY, general.topology the MAC: ofdm_only p2p is this point-to-point link (the Qt app's
           p2p link, engine/p2p_link.py), mesh the mesh node (mesh.c), hub / hub_relay the hub MAC (hub.c) */
        const char *tp = sv("general.topology", "p2p");
        if (strcmp(tp, "p2p") && strcmp(tp, "mesh") && strcmp(tp, "hub") && strcmp(tp, "hub_relay") && pm_force < 0) {
            sprintf(s, "hs: general.topology %.20s is not p2p, mesh, hub or hub_relay: a point-to-point link", tp); logf1(s);
        }
    }
    if (pm_force < 0 && !strcmp(sv("general.modem", "css"), "ofdm_broadcast")) {
        /* udpbridge.link_config: the broadcast carrier of the UDP data port; the engine config from the saved BAT when
           udp.bat_file names one (its node / peer ids and backend excepted), then mode bcast, udp.chunk_bytes, sender
           initiator; the sender is the initiator addressed to every station, a receiver the responder of udp.sender_id */
        const char *bf = sv("udp.bat_file", "");
        int send = strcmp(sv("udp.role", "send"), "receive") != 0;
        if (bf[0]) {
            FILE *f = fopen(bf, "r");
            char *txt = (char *)malloc(65536), why[160];
            size_t got = 0;
            if (!bc_saved) bc_saved = (bats_saved *)malloc(sizeof *bc_saved);
            if (f && txt) { got = fread(txt, 1, 65535, f); txt[got] = 0; }
            if (f) fclose(f);
            bc_have_saved = 0;
            if (!f) { sprintf(s, "udp: cannot read udp.bat_file %.200s: the link handshakes instead", bf); logf1(s); }
            else if (!txt || !bc_saved || bats_load_saved(txt, bc_saved, why, (int)sizeof why) != 0) {
                sprintf(s, "udp: udp.bat_file is not a saved BAT (%.100s): the link handshakes instead", txt && bc_saved ? why : "out of memory"); logf1(s);
            } else {
                const double *v;
                bc_have_saved = 1;
                if ((v = bats_saved_num(bc_saved, "n_fft")) != 0) c.probe.n_fft = (int)*v;
                if ((v = bats_saved_num(bc_saved, "cp_ratio")) != 0) c.probe.cp_ratio = *v;
                if ((v = bats_saved_num(bc_saved, "freq_lo")) != 0) c.probe.f_lo = *v;
                if ((v = bats_saved_num(bc_saved, "freq_hi")) != 0) c.probe.f_hi = *v;
                if ((v = bats_saved_num(bc_saved, "pilot_spacing")) != 0) c.probe.pilot_spacing = (int)*v;
                if ((v = bats_saved_num(bc_saved, "max_bits_per_bin")) != 0) c.probe.max_bits = (int)*v;
                if ((v = bats_saved_num(bc_saved, "amplitude")) != 0) c.amplitude = *v;
            }
            free(txt);
        } else bc_have_saved = 0;
        c.mode = HSL_MODE_BCAST; c.sender = 0;
        c.chunk_bytes = (int)sf_num("udp.chunk_bytes");
        if (c.chunk_bytes > 256) {
            sprintf(s, "udp: udp.chunk_bytes %d is over the c89 chunk limit: 256 used (sender and receivers must agree)", c.chunk_bytes);
            logf1(s); c.chunk_bytes = 256;
        }
        if (send) { c.initiator = 1; c.peer_id = 15; }
        else { c.initiator = 0; c.peer_id = (int)sf_num("udp.sender_id"); }
        sprintf(s, "udp: OFDM broadcast %s, %d B chunks, %s", send ? "sender" : "listener", c.chunk_bytes,
                bc_have_saved ? "up from the saved BAT (no handshake)" : "no saved BAT: handshake first");
        logf1(s);
    }
    hs_sending = 0;
    memset(&io, 0, sizeof io);                           /* callbacks a mode does not set stay null */
    io.play = hs_play; io.tx_busy = hs_busy; io.log = hs_log; io.deliver = hs_deliver; io.sent = hs_sent; io.u = 0;
    io.ident = hs_ident;
    io.stream = hs_stream; io.tx_pending = hs_pending;
    hs_full = c.mode == HSL_MODE_FULL;
    if (hs_full && c.duplex == 1) {                      /* OfdmLink.start: EchoCanceller(fs, taps=max(1, ec_taps)) */
        hs_ec = dx_ec_new(eng.fs, c.ec_taps > 0 ? c.ec_taps : 1);
        if (!hs_ec) logf1("hs: echo canceller: out of memory (duplex ec runs without it)");
    }
    {   /* MeshNode with topology hub / hub_relay: HubMac (hub_mac.py) in place of the announce round, ofdm_only half duplex */
        const char *tp = sv("general.topology", "p2p");
        if (!strcmp(tp, "hub") || !strcmp(tp, "hub_relay")) {
            if (pm_force >= 0 || c.mode == HSL_MODE_BCAST || hs_full) {
                sprintf(s, "hub: topology %.20s needs general.modem ofdm_only, OFDM half duplex (not mode full / broadcast): not started", tp);
                logf1(s); strcpy(status, "hub failed");
                return;
            } else {
                hub_cfg hc;
                hub_io hio;
                hs_hub_fill(&hc, &c, tp);
                hio.link = io; hio.link.deliver = 0; hio.page = hub_page;
                hbk = hub_new(&hc, &hio, err, (int)sizeof err);
                if (!hbk) { sprintf(s, "hub: not started: %.200s", err); logf1(s); strcpy(status, "hub failed"); return; }
                hub_set_ident_frame(hbk, hs_id_frame, hs_id_frame_heard, 0);
                hub_set_gate(hbk, hs_gate, 0);
                hsk_last = -1; hub_dst_next = -1;
                hub_start(hbk, mono_s());
                strcpy(status, hc.node_id == hc.hub_id ? "hub: running the channel" : "hub: listening for the hub");
                event('H', "hub MAC started");
                return;
            }
        }
    }
    if (pm_force < 0 && !strcmp(sv("general.topology", "p2p"), "mesh") && c.mode != HSL_MODE_BCAST && !hs_full) {
        /* MainWindow._make_mesh: MeshConfig from the general page; the mesh node trains its own arq link */
        msh_cfg mc;
        hs_mesh_fill(&mc, &c, role);
        if (mc.plane == MSH_PLANE_BCAST) io.bcast = mesh_page;    /* frames carry their origin */
        msk = msh_new(&mc, &io, err, (int)sizeof err);
        if (!msk) { sprintf(s, "mesh: node not started: %.200s", err); logf1(s); strcpy(status, "mesh failed"); return; }
        msh_set_ident_frame(msk, hs_id_frame, hs_id_frame_heard, 0);
        msh_set_gate(msk, hs_gate, 0);
        if (mc.plane == MSH_PLANE_BCAST) msh_set_heard(msk, mesh_heard0, 0);
        hsk_last = -1;
        msh_start(msk, mono_s());
        strcpy(status, "mesh: listening");
        event('H', "mesh node started");
        return;
    }
    hsk = hsl_new(&c, &io, err, (int)sizeof err);
    if (hsk && hs_ec) hsl_set_ec(hsk, hs_ec);
    if (hsk) { hsl_set_gate(hsk, hs_gate, 0); hsl_set_ident(hsk, hs_id_slot, hs_id_sent, 0); hsl_set_is_ident(hsk, hs_is_ident, 0);
               hsl_set_ident_frame(hsk, hs_id_frame, hs_id_frame_heard, 0); }
    if (!hsk) { sprintf(s, "hs: handshake not started: %.200s", err); logf1(s); strcpy(status, "handshake failed"); return; }
    hsk_last = HSL_RUNNING;
    if (c.mode == HSL_MODE_BCAST && bc_have_saved) {     /* udpbridge: link.preset = (tx, rx) if send else (rx, tx) */
        int send = c.initiator;
        if (hsl_preset(hsk, send ? bc_saved->tx : bc_saved->rx, send ? bc_saved->txl : bc_saved->rxl,
                       send ? bc_saved->rx : bc_saved->tx, send ? bc_saved->rxl : bc_saved->txl, mono_s()) != 0) {
            strcpy(status, "link failed");
            return;
        }
        strcpy(status, "link up");
        return;
    }
    hsl_start(hsk, mono_s());
    strcpy(status, "handshake");
    event('H', "handshake started");
}

static int hs_up(void) { return !hsk || hsl_poll(hsk, mono_s()) == HSL_UP; }

/* CD, carrier detect: the modem is open, powered and its link is ready for data.  p2p: the link is up.  mesh: the
   mesh node's link is up.  hub client: its link to the hub is up.  hub: general.hub_nodes - 1 clients are trained.
   Every change is pushed as "CD n" to the pty's .ctl clients, to the TCP control clients with EVENTS 1 and to the
   serial console with EVENTS 1 */
static int link_ready(void)
{
    if (hbk) {
        hub_status hs;
        int k, n = 0;
        hub_get(hbk, &hs);
        if (!hs.is_hub) return hs.link_state == HSL_UP;
        for (k = 0; k < hs.n_clients; k++) if (hs.trained[k]) n++;
        return n > 0 && n >= (int)sf_num("general.hub_nodes") - 1;
    }
    if (msk) { msh_status ms; msh_get(msk, mono_s(), &ms); return ms.plane == MSH_PLANE_BCAST || ms.link_state == HSL_UP; }
    if (iqk) return iqk_last == IQL_UP;                   /* the complex link: CD as on the real link */
    return hsk && hsk_last == HSL_UP;
}

static int cd_now(void) { return live && power && link_ready(); }

static int cd_last = -1;
static void cd_check(void)
{
    int cd = cd_now();
    const char *l = cd ? "CD 1" : "CD 0";
    if (cd == cd_last) return;
    if (cd_last >= 0 || cd) {
        if (pty_on) pty_note(l);
        if (ctl_events && ser_fd >= 0) ser_line_out(l);
        ctl_events_line(l);
        logf1(cd ? "link ready: CD 1" : "link not ready: CD 0");
    }
    cd_last = cd;
}

static double p0_floor, p0_hot_until;          /* port 0's RX level: a burst heard, for ports.iso_0k turns */
static int p0_have_floor;
static void hs_feed(const float *cf, long n2)
{
    static float m[4200];
    static unsigned char mu[4200];
    long k;
    int hear = sf_bool("ofdm.hear_own");      /* ofdm.hear_own: decode our own TX too, for a self-loop through a null sink */
    int pmute = ports_rx_muted(0);           /* another port transmits: ports.iso_0k mute or turns */
    if ((!hsk || hsk_last == HSL_FAILED) && !msk && !hbk) return;
    if (n2 > 0 && !pmute && !(own_cb >= 0 && lv_cfed >= own_ca && lv_cfed < own_cb)) {   /* a burst heard, ports turns */
        double pw = 0.0, db;
        for (k = 0; k < n2; k++) pw += (double)cf[k] * cf[k];
        db = 10.0 * log10(pw / n2 > 1e-20 ? pw / n2 : 1e-20);
        if (!p0_have_floor || db < p0_floor) { p0_floor = db; p0_have_floor = 1; } else p0_floor += 0.01 * (db - p0_floor);
        if (db > p0_floor + 10.0) p0_hot_until = mono_s() + 0.5;
    }
    if (n2 > 4200) return;
    for (k = 0; k < n2; k++) {
        long at = lv_cfed + k;
        /* Qt _collect: our own TX is muted, except in full duplex once the far end can talk over it (fdd: the own-band
           filter removes it; ec: the canceller, trained at the end of the handshake), or with ofdm.hear_own */
        int full_rx = hear || (hs_full && (!hs_ec || hsk_last == HSL_UP));
        mu[k] = (unsigned char)((own_cb >= 0 && at >= own_ca && at < own_cb && !full_rx) || pmute);
        m[k] = mu[k] ? 0.0f : cf[k];
    }
    for (k = 0; k < n2; ) {                      /* runs of the same muted state */
        long e = k;
        while (e < n2 && mu[e] == mu[k]) e++;
        if (hbk) hub_feed(hbk, m + k, e - k, mu[k]);
        else if (msk) msh_feed(msk, m + k, e - k, mu[k]);
        else hsl_feed(hsk, m + k, e - k, mu[k]);
        k = e;
    }
}

static void hs_service(void)
{
    int st;
    if (hbk) {                                   /* the hub MAC: registration / training drive the status line */
        hub_status hs;
        int lk;
        hub_poll(hbk, mono_s());
        hub_get(hbk, &hs);
        lk = hs.is_hub ? (hs.n_clients ? HSL_UP : HSL_RUNNING) : hs.link_state;
        if (lk != hsk_last) {
            char s[160];
            if (hs.is_hub) sprintf(status, hs.n_clients ? "hub: %d client(s)" : "hub: running the channel", hs.n_clients);
            else if (lk == HSL_UP) { strcpy(status, "link up"); sprintf(s, "hub: link to the hub up (arq)"); event('H', s); }
            else if (lk == HSL_RUNNING) strcpy(status, "hub: training");
            else strcpy(status, hs.registered ? "hub: registered" : "hub: listening for the hub");
            hsk_last = lk;
        }
        return;
    }
    if (msk) {                                   /* the mesh node: its link's state drives the status line */
        msh_status ms;
        msh_poll(msk, mono_s());
        msh_get(msk, mono_s(), &ms);
        if (ms.link_state != hsk_last) {
            char s[160];
            if (ms.link_state == HSL_UP) { sprintf(s, "mesh: link to %d up (arq)", ms.peer); strcpy(status, "link up"); event('H', s); logf1(s); }
            else if (ms.link_state == HSL_RUNNING) sprintf(status, "mesh: handshake with %d", ms.peer);
            else strcpy(status, "mesh: listening");
            hsk_last = ms.link_state;
        }
        return;
    }
    if (!hsk) return;
    st = hsl_poll(hsk, mono_s());
    if (st != hsk_last) {
        hsl_status q;
        char s[160];
        hsl_get(hsk, &q);
        if (st == HSL_UP) { strcpy(status, "link up"); event('H', "link up (BAT exchanged)");
            sprintf(s, "hs: link up: data on the negotiated tables (%s, capacity %d B)", pm ? "arq" : sv("general.link_type", "half"), q.capacity); logf1(s); }
        else if (st == HSL_FAILED) {
            sprintf(s, p2p_auto() ? "link failed (%.60s): listening again" : "link failed (%.60s): RESTART to retry", q.fail_reason);
            strcpy(status, "link failed"); event('X', s); logf1(s);
        }
        hsk_last = st;
        if (st == HSL_UP && p2p_hold_n) p2p_release();
        else if (st == HSL_FAILED && p2p_auto()) p2p_failed();
        return;
    }
    if (p2p_hold_n && !p2p_init && p2p_retry_at > 0.0 && mono_s() >= p2p_retry_at && hsk_last != HSL_UP) {
        char s[120];
        p2p_retry_at = 0.0; p2p_init = 1; p2p_tries++;
        sprintf(s, "p2p: starting the link again as the initiator, try %d of 3", p2p_tries); logf1(s);
        hs_begin();
    }
}

/* UdpBridge._send_loop: every datagram, as it is, onto the broadcast carrier (link.feed); none is read before the link
   is up, as the Qt bridge starts reading once wait_up returns.  A receiver reads nothing. */
static int udp_bcast_feed(void)
{
    char d[65536], why[120];
    long n;
    int k = 0;
    if (udp_fd < 0 || !hsk || hsk_last != HSL_UP || !strcmp(sv("udp.role", "send"), "receive")) return 0;
    for (;;) {
        fd_set r; struct timeval tv;
        FD_ZERO(&r); FD_SET(udp_fd, &r); tv.tv_sec = 0; tv.tv_usec = 0;
        if (select(udp_fd + 1, &r, 0, 0, &tv) <= 0) return k;
        n = (long)recv(udp_fd, d, sizeof d, 0);
        if (n <= 0) return k;
        udp_in++; k++;
        while (n > 0) {                                  /* hsl_send takes HSL_MAX_SEND at a time */
            int m = n > HSL_MAX_SEND ? HSL_MAX_SEND : (int)n;
            if (hsl_send(hsk, (const unsigned char *)d, m, why, (int)sizeof why) != 0) {
                char s[200]; sprintf(s, "udp: %.150s", why); logf1(s); break;
            }
            memmove(d, d + m, (size_t)(n - m)); n -= m;
        }
    }
}

/* Hearing other stations' IDs (the Qt app's level bursts -> Identifier.note_heard).  Beside the receivers, on the RAW stream (the band
   filter in front of them would cut a 2200 Hz ASCII ID or an 800 Hz CW tone): 50 ms blocks, busy over max(-55 dBFS, floor + 10 dB), the
   burst ends css.hang_s after the last busy block, then idn_heard() reads it.  Our own IDs heard back are tagged "own". */
static double hb_acc, hb_floor = 1e-3, hb_quiet;
static int hb_n, hb_on, hb_own, hb_over, hb_wi, hb_cnt;
static float *hb, hb_pre[2400 * 2];
static long hb_len, hb_cap;
static double id_heard_t[4];
static char id_heard_txt[4][48], id_heard_last[64];
static int id_ofdm_heard(const float *x, long n, char *text);

/* Identifier.note_heard: log another station's ID once.  The same text again within dedup_s is the same burst through
   another listener: 5 s for the level-burst listener, the link's 60 s decode span for the link's copy, which it can
   decode out of a capture that old.  kind "ascii", "cw" or "ofdm" */
static void id_heard_note(const char *kind, const char *t, int own, double dedup_s)
{
    char m[140];
    int i;
    double now = mono_s();
    for (i = 0; i < 4; i++) if (now - id_heard_t[i] < dedup_s && !strcmp(id_heard_txt[i], t)) return;
    for (i = 3; i > 0; i--) { id_heard_t[i] = id_heard_t[i - 1]; strcpy(id_heard_txt[i], id_heard_txt[i - 1]); }
    id_heard_t[0] = now; strncpy(id_heard_txt[0], t, 47); id_heard_txt[0][47] = 0;
    sprintf(id_heard_last, "%s: %.40s%s", kind, t, own ? " (own)" : "");
    sprintf(m, "ident heard (%s%s): %.40s", kind, own ? ", own" : "", t);
    logf1(m);
}

static void hs_ident(void *u, const char *call)              /* hsl_io.ident: a MSG_IDENT the link decoded */
{
    char t[24];
    (void)u;
    sprintf(t, "DE %.12s", call);
    id_heard_note("ofdm", t, 0, 60.0);                         /* hs_link MAX_DECODE_S */
}

static void hb_end(void)
{
    char t[64];
    long keep, a = 0, k, ku;
    int kind;
    double mx = 0.0;
    keep = hb_len - (long)(hb_quiet * eng.fs) + eng.fs / 10;       /* the burst without the hang's silence (and 0.1 s of tail) */
    if (keep > hb_len) keep = hb_len;
    for (k = 0; k < keep && k < 2L * eng.fs / 20; k++) if (fabs(hb[k]) > mx) mx = fabs(hb[k]);
    for (k = 0; k < keep && fabs(hb[k]) < 0.3 * mx; k++) ;
    a = k - eng.fs / 100; if (a < 0) a = 0;                        /* the signal's start, less 10 ms: the ASCII leader check wants it */
    ku = keep - a > eng.fs / 4 ? idn_after_keyup(hb + a, keep - a, eng.fs) : 0;   /* an ID behind a key-up lead */
    if (ku && keep - a - ku < eng.fs / 4) ku = 0;
    if (!hb_over && keep - a > eng.fs / 4 && (kind = idn_heard(hb + a + ku, keep - a - ku, eng.fs, sf_bool("ham.enabled") ? sf_num("ham.cw_tone_hz") : 0.0, t, sizeof t)) != 0) {
        id_heard_note(kind == 1 ? "ascii" : "cw", t, hb_own, 5.0);
    } else if (!hb_over && id_ofdm_heard(hb, keep, t)) {
        id_heard_note("ofdm", t, hb_own, 5.0);
    }
    hb_on = 0; hb_len = 0; hb_over = 0; hb_own = 0; hb_quiet = 0.0;
}

/* hsl_set_is_ident, ofdm_link._is_ident: the burst in an undecodable half window is the 10 ms blocks from the first to
   the last within 20 dB of the loudest, over -55 dBFS; read as hb_end reads a level burst: ASCII or CW behind a key-up
   lead or none, else the OFDM ID.  Not logged: the level-burst listener logs the IDs it hears. */
static int hs_is_ident(void *u, const double *x, long n)
{
    long blk = eng.fs / 100, nb = blk > 0 ? n / blk : 0, k, j, a = -1, b = -1, len, s0, ku;
    double pk = 0.0, thr, mx = 0.0;
    float *f;
    char t[64];
    int hit = 0;
    (void)u;
    if (n < eng.fs / 4 || nb < 1) return 0;
    for (k = 0; k < nb; k++) {
        double e = 0.0;
        for (j = 0; j < blk; j++) e += x[k * blk + j] * x[k * blk + j];
        if (e > pk) pk = e;
    }
    thr = 0.01 * pk;
    if (thr < pow(10.0, -110.0 / 20.0) * blk) thr = pow(10.0, -110.0 / 20.0) * blk;
    for (k = 0; k < nb; k++) {
        double e = 0.0;
        for (j = 0; j < blk; j++) e += x[k * blk + j] * x[k * blk + j];
        if (e >= thr) { if (a < 0) a = k; b = k; }
    }
    if (a < 0) return 0;
    a = a * blk - blk; if (a < 0) a = 0;
    b = (b + 1) * blk + eng.fs / 10; if (b > n) b = n;
    len = b - a;
    if (len < eng.fs / 4 || len > (long)(IDN_MAX_BURST_S * eng.fs) || !(f = (float *)malloc(sizeof(float) * (size_t)len))) return 0;
    for (k = 0; k < len; k++) f[k] = (float)x[a + k];
    for (k = 0; k < len && k < 2L * eng.fs / 20; k++) if (fabs(f[k]) > mx) mx = fabs(f[k]);
    for (k = 0; k < len && fabs(f[k]) < 0.3 * mx; k++) ;
    s0 = k - eng.fs / 100; if (s0 < 0) s0 = 0;                     /* the signal's start, less 10 ms: the ASCII leader check wants it */
    ku = len - s0 > eng.fs / 4 ? idn_after_keyup(f + s0, len - s0, eng.fs) : 0;
    if (ku && len - s0 - ku < eng.fs / 4) ku = 0;
    if (len - s0 > eng.fs / 4)
        hit = idn_heard(f + s0 + ku, len - s0 - ku, eng.fs, sf_bool("ham.enabled") ? sf_num("ham.cw_tone_hz") : 0.0, t, sizeof t) != 0;
    if (!hit) hit = id_ofdm_heard(f, len, t);
    free(f);
    return hit;
}

static void id_listen(const float *x, long n, long base)
{
    long k;
    int blk = eng.fs / 20;
    if (blk > 2400) return;
    for (k = 0; k < n; k++) {
        double v = x[k];
        hb_acc += v * v;
        if (hb_on) {
            if (hb_len >= hb_cap) {
                float *q;
                if (hb_cap >= (long)(IDN_MAX_BURST_S * eng.fs) + 4L * eng.fs) hb_over = 1;
                else if ((q = (float *)realloc(hb, sizeof(float) * (size_t)(hb_cap ? 2 * hb_cap : 4L * eng.fs))) != 0) { hb = q; hb_cap = hb_cap ? 2 * hb_cap : 4L * eng.fs; }
                else hb_over = 1;
            }
            if (hb_len < hb_cap) hb[hb_len++] = (float)v;
        } else {
            hb_pre[hb_wi] = (float)v; hb_wi = (hb_wi + 1) % (2 * blk); if (hb_cnt < 2 * blk) hb_cnt++;
        }
        if (++hb_n == blk) {
            double rms = sqrt(hb_acc / blk), thr = pow(10.0, -55.0 / 20.0), f10 = hb_floor * 3.1623;
            int busy, own = own_b >= 0 && base + k >= own_a && base + k - blk < own_b;
            if (f10 > thr) thr = f10;
            busy = rms > thr;
            if (!busy && !own) { if (rms < hb_floor) hb_floor = rms > 1e-5 ? rms : 1e-5; else hb_floor *= 1.0029; }
            if (busy && !hb_on) {                      /* the previous block too: the burst may have begun inside it */
                int m = hb_cnt, j;
                hb_on = 1; hb_len = 0; hb_quiet = 0.0; hb_own = 0;
                if (hb_cap < 4L * eng.fs) { float *q = (float *)realloc(hb, sizeof(float) * (size_t)(4L * eng.fs)); if (q) { hb = q; hb_cap = 4L * eng.fs; } }
                if (hb_cap) for (j = 0; j < m && hb_len < hb_cap; j++) hb[hb_len++] = hb_pre[(hb_wi - m + j + 2 * blk) % (2 * blk)];
            }
            if (hb_on) {
                if (own) hb_own = 1;
                hb_quiet = busy ? 0.0 : hb_quiet + 0.05;
                if (hb_quiet >= (sf_num("css.hang_s") > 0.3 ? sf_num("css.hang_s") : 0.3)) hb_end();
            }
            hb_acc = 0.0; hb_n = 0;
        }
    }
}

/* the last frame handed to the link has finished playing (SENDWAIT / the data port's TXDONE) */
static int tx_all_done(void)
{
    if (!live || !power) return 1;
    return (!tx_busy() || (hs_full && hsk_last == HSL_UP)) && !(hs_sending && (hsk || msk || hbk)) && !(iq_sending && iqk) && !(pm && pmc_busy(pm));
}

/* one live_poll call reads audio for at most LIVE_BUDGET_S of wall time, then returns so the window and the ports are
 * served; what is left stays in the RX ring for the next call.  A receiver slower than real time falls behind and the
 * ring overflows; it never stops the program.  live_behind_s is the audio heard but not yet read.
 * The CSS receiver keeps the same budget inside one read: csl_rx_deadline stops a rescan, a tier-4 pass or an
 * acquisition catch-up at its next safe point, and no more audio is read until it has finished in later polls. */
#define LIVE_BUDGET_S 0.08
static double live_behind_s, live_behind_logged = -1e9;

/* the CSS receiver still has work from an earlier read: run it within the budget; 1 = read no audio this poll */
static int css_rx_held(void)
{
    return power && modsel == 0 && crx && csl_rx_pending(crx) && csl_rx_pump(crx) > 0;
}

static void live_poll(void)
{
    static float fb_[4096], fq_[4096], ff[4096], cf[4200];
    static double cd[4200];
    ofdm_rxs_event ev;
    const char *e;
    long n, k, n2;
    double t_in = mono_s();
    if (!live) return;
    aio_wake_clear();
    e = aio_error();
    if (e[0] && strcmp(e, live_err_seen)) { strcpy(live_err_seen, e); logf1(e); strcpy(status, "audio error"); }
    id_poll();
    voice_poll();
    key_poll();
    if (power && rx_mode != modsel) live_rxs_reset();          /* modulation switched while running */
    if (crx) csl_rx_deadline(crx, t_in + LIVE_BUDGET_S, mono_s);
    while (!css_rx_held() && (n = aio_rx_read(fb_, fq_, 4096)) > 0) {
        if (!aio_rx_iq()) dgc_rx(fb_, n);                       /* diag.wav_rx: the raw input */
        if (iqk && power) { iql_feed(iqk, fb_, fq_, n, 0); dvx_pump(); }   /* the complex link: raw I/Q, its own receiver */
        id_listen(fb_, n, lv_fed);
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
        if (hs_ec && power && modsel == 1) {             /* Qt _collect: the canceller learns from the raw block, cancels once up */
            dx_ec_add_raw(hs_ec, lv_fed, ff, n);
            if (hsk_last == HSL_UP) dx_ec_cancel(hs_ec, lv_fed, ff, n);
        }
        /* onto the peer's clock, then the receivers.  The CSS modem's receivers, and the OFDM link css_promote_ofdm brings up
           beside them, hear the unfiltered stream as the Qt app's do: the band filter lifts the chirp tracker's noise score
           from ~0.055 to ~0.09 on band-limited noise, near its 0.12 carrier threshold, and one spike then held carrier sense
           busy for good (the CSS ACK of a promote REQ never went out) */
        n2 = drift_run(&lv_drs, modsel == 0 ? fb_ : ff, (int)n, cf, 4200);
        for (k = 0; k < n2; k++) { cd[k] = cf[k]; if (cring) cring[(lv_cfed + k) % ccap] = cf[k]; }
        if ((power && (modsel == 1 || pm)) || lc_on) hs_feed(cf, n2);
        if (power && modsel == 1 && rxs && !hsk && !msk && !iqk) {
            ofl_feed(rxs, cd, n2);
            while (ofl_pop(rxs, &ev)) live_event(&ev, 0);
        }
        if (power && modsel == 1 && grx && !hsk && !msk && !iqk) {
            ofdm_rxs_feed(grx, cd, n2);
            while (ofdm_rxs_pop(grx, &ev)) live_event(&ev, 0);
        }
        if (power && modsel == 0 && crx)
            css_pg_feed(cf, (int)n2, own_cb >= 0 && lv_cfed < own_cb && lv_cfed + n2 > own_ca);
        if (power && pm && pm_tap.ring)
            ofdet_tap_feed(&pm_tap, cf, n2, own_cb >= 0 && lv_cfed < own_cb && lv_cfed + n2 > own_ca, css_cs_busy());
        if (power && modsel == MOD_RL && rlrx) {
            rll_pkt pk;
            rll_feed(rlrx, cf, (int)n2);                /* stream index == lv_cfed: the own-TX window applies as is */
            while (rll_poll(rlrx, &pk, rl_log, 0)) rl_on_pkt(&pk);
        }
        lv_fed += n; lv_cfed += n2;
        if (gate_due) { gate_due = 0; gate_update(); }      /* after the feed: the receiver has seen this chunk */
        if (mono_s() - t_in > LIVE_BUDGET_S) break;
    }
    if (crx) csl_rx_deadline(crx, 0.0, 0);                     /* outside a poll the receiver runs to the end */
    live_behind_s = (double)aio_rx_unread() / (aio_rate() > 0 ? aio_rate() : 48000);
    if (live_behind_s > 1.0 && mono_s() - live_behind_logged > 10.0) {
        char m[120];
        sprintf(m, "receive is %.1f s behind real time, %ld RX overflows: this CPU is too slow for the current settings",
                live_behind_s, aio_overflows());
        logf1(m); live_behind_logged = mono_s();
    }
    hs_service();
    cd_check();
    iq_service();
    ob_poll();
    tx_topup();
    if (ctl_sendwait_pending() && !port_wait && tx_all_done()) ctl_txdone(1);
}

/* the spectrograph's FFTs: run by the window's frames, so a frame that is not drawn computes nothing, and at most
 * ui.spec_rate times a second over the last ui.spec_span seconds heard, or what the RX history holds.  rk_spectrogram_at keeps its
 * columns, so an update transforms only the audio new since the last.  The meters read the newest 0.1 s. */
static int spec_lim(double x, int lo, int hi)
{
    int v = (int)x;
    return v < lo ? lo : v > hi ? hi : v;
}
static int spec_rate(void) { return spec_lim(sf_num("ui.spec_rate"), 1, SPEC_RATE_MAX); }

/* the spectrograph is on screen and fed: its scroll steps set the idle frame rate */
static int spec_shown(void) { return live && tab == 0 && sec_open[SEC_SPEC] && sf_bool("ui.spectrograph"); }

static void spec_update(void)
{
    static float *hist;
    static long hcap;
    long want, span, h, m, k;
    if (!live || mono_s() - lv_spec_t < 1.0 / spec_rate()) return;
    want = (long)eng.fs / 10;
    if (want > hcap) {
        float *nh = (float *)realloc(hist, sizeof(float) * (size_t)want);
        if (nh) { hist = nh; hcap = want; } else want = hcap;
    }
    h = hist ? aio_history(hist, want) : 0;
    m = h < RK_MAX_SAMPLES ? h : RK_MAX_SAMPLES;
    for (k = 0; k < m; k++) eng.ch[k] = hist[h - m + k];
    eng.n_ch = m; eng.peak_db = lv_peak; eng.clips = (int)lv_clip;
    if (spec_shown()) {
        eng.spec_want_cols = spec_lim(sf_num("ui.spec_cols"), 2, RK_SPEC_COLS_MAX);
        eng.spec_want_nfft = spec_lim(sf_num("ui.spec_fft"), 64, RK_SPEC_NFFT_MAX);
        span = (long)eng.fs * spec_lim(sf_num("ui.spec_span"), 1, SPEC_SPAN_MAX);
        if (span > (long)(aio_history_s() * eng.fs)) span = (long)(aio_history_s() * eng.fs);
        rk_spectrogram_at(&eng, aio_rx_total(), span, aio_history_at);
    }
    lv_spec_t = mono_s();
}

/* ---- ISM TX rules on the open sink, txgate.c, built as the Qt app's Session._install_gate builds them: an ;rf: suffix on the TX address,
   else Settings > RF / TX Rules with "Describe the TX device here" on, else $MODEMGUI_TX_RF, says what is on air.
   With none the sink has no gate, as a sound card feeding a ham rig under its licence.  The region, access and margin
   come from the description, else the page, else $MODEMGUI_TX_REGION.  A description that does not fit the rules
   closes the audio with the reason; one that fits gates every TX frame in aio.c. ---- */
typedef struct { txg_gate g; txg_sense se; txg_station st; txg_plan pl; int on; } pgate;   /* one per port, aio_ops.h */
static pgate PG[AIO_PORTS];
static rfr_table txtable;

static void gate_close_port(int k)
{
    aio_port_ops(k)->set_gate(0);
    if (PG[k].on) { txg_gate_free(&PG[k].g); txg_sense_free(&PG[k].se); PG[k].on = 0; }
}
static void gate_close(void) { gate_close_port(0); }

/* the TX description in force and where it came from, "" for none; 0 ok, else err */
static int gate_text(const aio_ops *A, const char *tx_keys, const char *tx, char *rf, int cap, char *where, char *err)
{
    rf[0] = 0;
    if (tx_keys[0]) { sprintf(rf, "%.*s", cap - 1, tx_keys); sprintf(where, "%.200s: rf", tx); }
    else if (rfp_flag_on(rfp_get(&rfv, RFP_DESCRIBE))) {
        rfp_load(&rff);
        if (!rff.ok) { sprintf(err, "%.200s: TX RF setting: %.1000s", tx, rff.err); return -1; }
        rfp_text(&rff, &rfv, rf, cap); sprintf(where, "%.200s: TX RF setting", tx);
    } else if (getenv("MODEMGUI_TX_RF") && getenv("MODEMGUI_TX_RF")[0]) {
        sprintf(rf, "%.*s", cap - 1, getenv("MODEMGUI_TX_RF")); sprintf(where, "%.200s: TX RF setting", tx);
    } else if (A->tx_rf_auto(rf, cap)) sprintf(where, "%.200s: the radio's own settings", tx);   /* sdr: make_hint */
    return 0;
}

/* the TX rules on port k's TX, aio_ops.h: 0 ok, a gate or none; -1 and err when the description refuses the TX */
static int gate_open_port(int k, char *err, int errlen)
{
    char rf[2048], where[300], e[3000], d[1200], m[1300];
    const aio_ops *A = aio_port_ops(k);
    const char *tx = A->tx_addr(), *region, *access, *env;
    txg_hint h;
    txg_station *stp = &PG[k].st;
    txg_plan *plp = &PG[k].pl;
    double margin;
    (void)errlen;
    gate_close_port(k);
    if (!tx[0] || !strcmp(tx, "none")) return 0;
    if (gate_text(A, A->tx_rf(), tx, rf, sizeof rf, where, err)) return -1;
    if (!rf[0]) return 0;
    rfp_load(&rff);
    if (!rff.ok) { sprintf(err, "%.200s: %.1000s", where, rff.err); return -1; }
    if (txg_hint_from(&rff, rf, A->tx_iq(), (double)A->rate(), where, &h, e)) { sprintf(err, "%.1100s", e); return -1; }
    env = getenv("MODEMGUI_TX_REGION");
    region = h.region[0] ? h.region : rfp_get(&rfv, "region")[0] ? rfp_get(&rfv, "region") : env ? env : "";
    if (!rfr_load(&txtable)) { sprintf(err, "%.200s: %.1000s", tx, txtable.err); return -1; }
    if (!region[0]) {                            /* the region is a suggestion: Part 15, coax or a simulator, the user's call */
        int i, l = k ? sprintf(m, "port %d ", k) : 0;
        l += sprintf(m + l, "txrules: no TX region, so no region's limits on %.200s; one can be named, region=ID on the "
                     "address or RF / TX Rules: ", tx);
        for (i = 0; i < txtable.nset && l < 1200; i++) l += sprintf(m + l, "%s%s", i ? ", " : "", txtable.set[i].id);
        logf1(m);
        return 0;
    }
#define st (*stp)
#define pl (*plp)
    memset(&st, 0, sizeof st);
    st.centre_hz = h.centre_hz; st.bw_hz = h.bw_hz; st.eirp = h.eirp; st.has_eirp = h.has_eirp;
    st.hopping = h.hopping; st.afa = h.afa; st.can_sense = h.has_fs && A->rx_addr()[0] && strcmp(A->rx_addr(), "none");
    st.hop_dwell = h.hop_dwell; st.hop_seed = h.hop_seed;
    if (h.channels[0] && (st.nch = txg_parse_channels(h.channels, st.ch, TXG_MAXCH, e)) < 0) {
        sprintf(err, "%.200s: TX refused: %.1000s", tx, e); return -1;
    }
    access = h.access[0] ? h.access : rfp_get(&rfv, "access");
    if (txg_plan_make(&txtable, region, &st, access, &pl, e)) { sprintf(err, "%.200s: TX refused: %.1000s", tx, e); return -1; }
    margin = h.has_margin ? h.margin : rfp_get(&rfv, "margin")[0] ? atof(rfp_get(&rfv, "margin")) : TXG_DEFAULT_MARGIN;
    if (st.can_sense) txg_sense_init(&PG[k].se, h.fs_dbm);
    if (txg_gate_init(&PG[k].g, &pl, margin, h.tail_s, st.can_sense ? &PG[k].se : 0, e)) {
        txg_sense_free(&PG[k].se); sprintf(err, "%.200s: %.300s", tx, e); return -1;
    }
    PG[k].on = 1;
    A->set_gate(&PG[k].g);
    txg_describe(&pl, d);
    if (k) sprintf(m, "port %d txrules: %.1200s", k, d); else sprintf(m, "txrules: %.1200s", d);
    logf1(m);
    return 0;
#undef st
#undef pl
}
static int gate_open(char *err, int errlen) { return gate_open_port(0, err, errlen); }

static void gate_poll(void)
{
    char e[600], m[620];
    while (aio_gate_event(e, sizeof e)) {
        if (!strncmp(e, "sdr:", 4)) { logf1(e); continue; }   /* the radio's own notes, sdrsvc.h */
        sprintf(m, "txrules: %s", e); logf1(m); event('X', e);
    }
}

/* ---- ports 1 .. 3, ports.h: the host side.  They run while the modem is on with audio open, and start again when a
   ports.* setting changes ---- */
static void p_link_cfg(hsl_cfg *c, const char *role, const char *lt) { hs_base_cfg(c, role); hs_data_cfg(c, lt); }
static void hs_mesh_fill(msh_cfg *mc, const hsl_cfg *c, const char *role);
static void hs_hub_fill(hub_cfg *hc, const hsl_cfg *c, const char *tp);
static void p_log(const char *s) { logf1(s); }
static void p_deliver(int k, int origin, const unsigned char *d, int n)
{
    char s[200], l[2 * 512 + 40];
    int m = n > RK_MAX_MSG ? RK_MAX_MSG : n, i, w;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    sprintf(s, "port %d RX ok: %d B from node %d", k, n, origin); logf1(s); event('R', lasttext);
    w = sprintf(l, "PORTRX %d %d ", k, origin);          /* the control port's event stream */
    for (i = 0; i < n && i < 512; i++) w += sprintf(l + w, "%02x", d[i]);
    ctl_events_line(l);
}
static int p_send0(int dst, const unsigned char *d, int n) { (void)dst; return live_try((const char *)d, n) == LS_SENT ? 0 : -1; }
/* a bridged message for origin out on port 0: the hub page and the broadcast plane's frames carry it, the rest ours */
static int p_send0_from(int origin, int dst, const unsigned char *d, int n)
{
    char why[200], s[260];
    int rc;
    if (hbk) rc = hub_send_from(hbk, origin, dst, d, n, mono_s(), why, (int)sizeof why);
    else if (msk) rc = msh_send_from(msk, origin, !strcmp(sv("general.mesh_plane", "links"), "broadcast") ? dst : -1, d, n,
                                     mono_s(), why, (int)sizeof why);
    else return p_send0(dst, d, n);
    if (rc != 0) { sprintf(s, "bridge: port 0 refused the message: %.200s", why); logf1(s); }
    return rc;
}
static int p_relay0(const unsigned char *f, int bl) { return msk ? msh_relay(msk, f, bl, mono_s()) : -1; }
/* Settings > Link bond: a message the bond put together from its RX legs, delivered as the main link's are */
static void p_bond_rx(int origin, const unsigned char *d, int n)
{
    char s[160];
    int m = n > RK_MAX_MSG ? RK_MAX_MSG : n;
    lv_rx_frames++; eng.rx_msgs++;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    last_lock = 1; eng.rx_ok = 1; eng.rx_len = m;
    sprintf(s, "RX ok (bond): %d B from node %d", n, origin);
    logf1(s); event('R', lasttext); strcpy(status, "bond up");
    udp_deliver((const char *)d, n);
}
static void p_bond_sent(int ok, const char *why)
{
    char s[200];
    if (ok) return;
    sprintf(s, "bond: send failed: %.150s", why ? why : "?"); logf1(s); event('X', "bond send failed");
}
static int p_rx_busy0(void) { return live && (css_cs_busy() || mono_s() < p0_hot_until); }   /* port 0 hears a burst */
static int p_gate_open(int k, char *err, int errlen) { return gate_open_port(k, err, errlen); }
static void p_gate_close(int k) { gate_close_port(k); }
static int ports_up;
static char ports_sig[3000], ports_dsig[8000];
/* ports.c reads ports.pK_rx and _tx through this: the Input and Output slots used for port K, or its link's radio,
   else the stored ports.pK_rx / _tx */
static const char *p_sv(const char *key, const char *def)
{
    static char a[2][4][300];
    char w[40];
    int k, d;
    if (!strncmp(key, "ports.p", 7) && key[7] >= '1' && key[7] <= '3' && key[8] == '_' && (!strcmp(key + 9, "rx") || !strcmp(key + 9, "tx"))) {
        k = key[7] - '0'; d = key[9] == 't';
        if (ds_or(k, d, sv(key, def), a[d][k], sizeof a[d][k], w, sizeof w) != 0) return "";
        return a[d][k];
    }
    return sv(key, def);
}
static void ports_service(void)
{
    static int init;
    char sig[3000];
    int i, want = live && power;
    if (!init) {
        ports_host h;
        h.link_cfg = p_link_cfg; h.mesh_cfg = hs_mesh_fill; h.hub_cfg = hs_hub_fill; h.sv = p_sv; h.num = sf_num; h.log = p_log;
        h.deliver = p_deliver; h.send0 = p_send0; h.rx_busy0 = p_rx_busy0; h.gate_open = p_gate_open; h.gate_close = p_gate_close;
        h.send0_from = p_send0_from; h.relay0 = p_relay0; h.now = mono_s;
        h.deliver_bond = p_bond_rx; h.bond_sent = p_bond_sent;
        h.rate = eng.fs;
        ports_init(&h);
        init = 1;
    }
    sig[0] = 0;
    for (i = 0; i < nsetf; i++)
        if ((!strncmp(SETF[i].key, "ports.", 6) || !strncmp(SETF[i].key, "bond.", 5)) && strlen(sig) + strlen(setv[i]) + 2 < sizeof sig) { strcat(sig, setv[i]); strcat(sig, "|"); }
    {
        static char ds[8000];
        static double t_ds = -1.0;
        if (mono_s() - t_ds >= 0.5 || t_ds < 0.0) {   /* a slot changed: the ports restart; looked at twice a second */
            t_ds = mono_s();
            ds_ready(); ds_sig(ds, (int)sizeof ds);
            if (strcmp(ds, ports_dsig)) { strcpy(ports_dsig, ds); ports_sig[0] = 1; }
        }
    }
    if (want && (!ports_up || strcmp(sig, ports_sig))) {
        char e[400];
        ports_host h;
        h.link_cfg = p_link_cfg; h.mesh_cfg = hs_mesh_fill; h.hub_cfg = hs_hub_fill; h.sv = p_sv; h.num = sf_num; h.log = p_log;
        h.deliver = p_deliver; h.send0 = p_send0; h.rx_busy0 = p_rx_busy0; h.gate_open = p_gate_open; h.gate_close = p_gate_close;
        h.send0_from = p_send0_from; h.relay0 = p_relay0; h.now = mono_s;
        h.deliver_bond = p_bond_rx; h.bond_sent = p_bond_sent;
        h.rate = eng.fs;                         /* the session rate may have changed with the audio */
        ports_init(&h);
        strcpy(ports_sig, sig);
        if (ports_start(e, (int)sizeof e) != 0) { char m[440]; sprintf(m, "ports: %.400s", e); logf1(m); }
        ports_up = 1;
    } else if (!want && ports_up) { ports_stop(); ports_up = 0; }
    if (ports_up) ports_poll(mono_s());
}


static void live_close(void)
{
    char s[160];
    if (!live) return;
    rng_cancel();
    gate_close();
    aio_close();
    if (dgc_active()) { dgc_close(); diag_want[0] = 0; sprintf(s, "diagnostics: captures closed in %.120s", dgc_dir()); logf1(s); }
    ob_discard("audio closed");
    live = 0; audio_open = 0; power = 0;
    ofl_free(rxs); rxs = 0;
    free(grx_mem); grx_mem = 0; grx = 0;
    csl_rx_free(crx); crx = 0;
    rll_free(rlrx); rlrx = 0;
    hs_stop();
    free(txq); txq = 0; txq_n = txq_pos = 0;
    plat_fds[FD_AIO] = -1;
    sprintf(s, "audio closed: %ld frames sent, %ld received, %ld lost bursts, %ld re-decoded on the peer's clock",
            lv_tx_frames, lv_rx_frames, lv_rx_err, lv_redecoded);
    logf1(s); strcpy(status, "idle");
}

/* an address whose rate is not the sound card's: the GNU Radio medium, I/Q and rtl_fm run at 48000 */
static int addr_fixed_rate(const char *a)
{
    if (!a) return 0;
    return !strncmp(a, "gr:", 3) || !strncmp(a, "iq:", 3) || !strncmp(a, "sdr:", 4) || !strncmp(a, "rtlsdr:", 7) || strstr(a, "/iq")
        || strstr(a, "/qi");
}

/* appconfig.sample_rate: one rate for the device and both modems, output.sample_rate on the audio I/O type, else
   48000.  The engine is opened again at the new rate; every receiver is built from eng.fs at the next reset. */
static int eng_set_rate(int fs, char *err, int errlen)
{
    rk_params p = eng.par;
    int old = eng.fs, tm = eng.tx_msgs, rm = eng.rx_msgs;
    char s[120];
    if (fs == old) return 0;
    rk_close(&eng);
    if (rk_open_p(&eng, fs, &p) != 0) {
        rk_close(&eng); rk_open_p(&eng, old, &p);
        sprintf(err, "%.*s", errlen - 1, "the OFDM settings do not open at that sample rate: kept the old one");
        return -1;
    }
    eng.tx_msgs = tm; eng.rx_msgs = rm;
    sprintf(s, "sample rate %d Hz: the device and both modems run at it", fs);
    logf1(s);
    return 0;
}

static int live_open(const char *rx, const char *tx, char *err, int errlen)
{
    char s[600];
    live_close();
    {   /* Output Device > Audio: sample_rate and tx_channels apply when audio is next opened */
        const char *tc = sv("output.tx_channels", "both");
        int want = 48000;
        int sr = ds_rate(DS_MODEM, DS_RX), st = ds_rate(DS_MODEM, DS_TX);
        if (!addr_fixed_rate(rx) && !addr_fixed_rate(tx) && (int)sf_num("output.sample_rate") == 44100) want = 44100;
        if (sr || st) {                          /* the modem's sound card slots: the session rate, 48000 or 44100 */
            if (sr && st && sr != st) { sprintf(err, "%.*s", errlen - 1, "the modem's Input and Output slots ask for different sample rates"); return -1; }
            want = sr ? sr : st;
            if (want != 48000 && want != 44100) { sprintf(err, "%.*s", errlen - 1, "a modem slot's sample rate must be 48000 or 44100"); return -1; }
        }
        if (aio_addr_rate(rx) || aio_addr_rate(tx)) {   /* iq:...@RATE: the medium's rate, the same on both sides */
            int ra = aio_addr_rate(rx), rb = aio_addr_rate(tx);
            if (ra && rb && ra != rb) { sprintf(err, "%.*s", errlen - 1, "the iq: RX and TX addresses give different @RATE"); return -1; }
            want = ra ? ra : rb;
        }
        if (eng_set_rate(want, err, errlen) != 0) return -1;
        aio_set_tx_channels(!strcmp(tc, "left") ? 1 : !strcmp(tc, "right") ? 2 : 0);
    }
    if (tx) {                                    /* a bad ;rf: suffix never opens the device, as in the Qt registry */
        char b[300], k[1100];
        if (txg_split(tx, b, sizeof b, k, sizeof k) && k[0]) {
            rfp_load(&rff);
            if (!rff.ok) { sprintf(err, "%.200s: rf: %.*s", b, errlen - 230, rff.err); return -1; }
            { char w[300]; sprintf(w, "%.200s: rf", b); if (rfp_parse(&rff, k, w, err)) return -1; }
        }
    }
    if (aio_open(rx, tx, eng.fs, err, errlen) != 0) return -1;
    if (gate_open(err, errlen) != 0) { aio_close(); return -1; }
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
    sprintf(s, "audio open: rx=%.250s tx=%.250s @ %d Hz%s%s", aio_rx_addr(), aio_tx_addr(), aio_rate(),
            aio_rx_iq() && aio_tx_iq() ? " (I/Q: complex OFDM link; CSS / RL on I)"
            : aio_rx_iq() || aio_tx_iq() ? " (I/Q: real modem on I, TX analytic)" : "",
            aio_tx_spread() == 1 ? ", TX on the left channel only" : aio_tx_spread() == 2 ? ", TX on the right channel only" : "");
    logf1(s);
    if (aio_error()[0]) logf1(aio_error());
    strcpy(status, "audio open");
    diag_attach();
    return 0;
}

/* ---- the voice channel, Settings > Voice: the ne0k vocoder over the link (ne0kvoc.c, spk.c) ----
 * voice.enabled with the modem on: the microphone, voice.mic_device, is coded into 320 ms superframes of voice.mode,
 * each one link send in place of serial port data, and what arrives is decoded to the headphones, voice.phones_device.
 * Talk: ptt while voice.ptt_key or VOICE TALK ON holds, from voice.ptt_delay_on_ms after the key goes down to
 * voice.ptt_delay_off_ms after it comes up, a press let go inside the on delay sending nothing; vox while the microphone's 20 ms RMS is over voice.vox_db and
 * voice.vox_hang_s after, open all the time; each talk spurt is coded from a fresh encoder and padded to a whole
 * superframe at its end.  A send goes when the one before it has gone and carries every superframe waiting, so a
 * link slower per frame than 320 ms still keeps up; 8 waiting is the most, the oldest dropped after that.  The
 * receiver splits a payload on the sync bytes; voice.mode_byte off strips them and the receiver cuts the payload into
 * voice.mode's superframe length and puts the sync byte back.  Receive holds
 * voice.playout_ms of speech back before playing; a superframe that is late while the far end still talks is played
 * as lost, voice.lost, at most twice, then the spurt ends.  voice.sidetone plays our own coded speech back.  The
 * codebook is voice.codebook, blank = ne0k_vq_v1.bin beside the program. */
#define VQ_N 8                                   /* superframes waiting for the link */
#define VR_N 16                                  /* superframes received, waiting to play */
static nvc_book vbook;
static int vbook_ok, voice_on, v_mode, v_ptt, v_ptt_key, v_ptt_ch, v_spurt, v_txing, v_playing, v_lost_run;
static char vbook_path[SETLEN + 1100];
static nvc_enc venc;
static nvc_dec vdec, vside;
static unsigned char v_txq[VQ_N][NVC_MAX_SF], v_rxq[VR_N][NVC_MAX_SF];
static int v_txn[VQ_N], v_txh, v_txc, v_rxn[VR_N], v_rxh, v_rxc;
static double v_vox_until, v_last_rx, v_ptt_dn, v_ptt_up;
static long v_sf_tx, v_sf_rx, v_sf_lost, v_sf_drop;
static char v_sig[2400];                        /* the voice.* values the channel runs on */
static char v_dsig[8000];                       /* and the I/O slots' */
static ds_chain v_mic_ch, v_ph_ch;
static int v_mic_slot, v_ph_slot;

/* Output slots keyed by a serial line: RTS or DTR of key_device high while the modem or that port sends.  The port
   opens on the first key and stays open; the line drops when the slot stops asking for it. */
static void key_poll(void)
{
    static int fd[4] = { -1, -1, -1, -1 }, held[4], bit[4];
    static char dev[4][200];
    static double t_cfg = -1.0;
    static int line[4];
    char d[200], s[300];
    int u;
    if (mono_s() - t_cfg >= 0.5 || t_cfg < 0.0) {     /* the slots are read twice a second */
        t_cfg = mono_s();
        ds_ready();
        for (u = 0; u < 4; u++) {
            line[u] = ds_key_line(u, d, (int)sizeof d);
            if (line[u] < 2 || strcmp(d, dev[u])) {
                if (fd[u] >= 0) { if (held[u]) ioctl(fd[u], TIOCMBIC, &bit[u]); close(fd[u]); fd[u] = -1; held[u] = 0; }
                strcpy(dev[u], line[u] >= 2 ? d : "");
            }
            bit[u] = line[u] == 3 ? TIOCM_DTR : TIOCM_RTS;
        }
    }
    for (u = 0; u < 4; u++) {
        int want;
        if (line[u] < 2) continue;
        want = u == 0 ? tx_busy() : ports_tx_active(u);
        if (want && fd[u] < 0) {
            fd[u] = open(dev[u], O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (fd[u] < 0) { sprintf(s, "I/O: key line %.200s: %.60s", dev[u], strerror(errno)); logf1(s); line[u] = 0; continue; }
        }
        if (fd[u] >= 0 && want != held[u]) { ioctl(fd[u], want ? TIOCMBIS : TIOCMBIC, &bit[u]); held[u] = want; }
    }
}

/* Settings > I/O: devslot.h reads the slots through sv and sf_num */
static void ds_ready(void)
{
    static int done;
    if (!done) { ds_host h; h.sv = sv; h.num = sf_num; ds_init(&h); done = 1; }
}

/* the address for use and dir from the I/O slots and radios, else fallback; 0 ok, -1 a claimed slot refused */
static int ds_or(int use, int dir, const char *fallback, char *out, int cap, char *who, int whocap)
{
    char err[300], s[400];
    int r;
    ds_ready();
    who[0] = 0;
    r = ds_addr(use, dir, out, cap, who, whocap, err, sizeof err);
    if (r < 0) { sprintf(s, "I/O: %.300s", err); logf1(s); return -1; }
    if (r > 0 && ds_medium(use, err, (int)sizeof err) != 0) { sprintf(s, "I/O: %.300s", err); logf1(s); return -1; }
    if (r == 0) sprintf(out, "%.*s", cap - 1, fallback);
    return 0;
}

static void voice_codebook(char *out, size_t cap)
{
    const char *p = sv("voice.codebook", "");
    if (p[0]) { sprintf(out, "%.*s", (int)cap - 1, p); return; }
    {
        char rp[4096], *sl;
        sprintf(out, "ne0k_vq_v1.bin");
        if (realpath(g_argv0, rp) && (sl = strrchr(rp, '/')) != 0) {
            FILE *f;
            *sl = 0;
            sprintf(out, "%.1000s/ne0k_vq_v1.bin", rp);
            if ((f = fopen(out, "rb")) != 0) { fclose(f); return; }
            sprintf(out, "%.1000s/../Resources/ne0k_vq_v1.bin", rp);   /* the macOS app bundle */
        }
    }
}

/* voice.ptt_key: F1..F12, Space, Ctrl, or one printable character */
static void voice_key_parse(void)
{
    const char *k;
    ds_ready();
    k = ds_ptt_key(sv("voice.ptt_key", "F12"));    /* the microphone slot's PTT key */
    v_ptt_key = PK_NONE; v_ptt_ch = 0;
    if ((k[0] == 'F' || k[0] == 'f') && atoi(k + 1) >= 1 && atoi(k + 1) <= 12) v_ptt_key = PK_F1 + atoi(k + 1) - 1;
    else if (!strcmp(k, "Space") || !strcmp(k, "space")) v_ptt_ch = ' ';
    else if (!strcmp(k, "Ctrl") || !strcmp(k, "Control")) v_ptt_key = PK_CTRL;
    else if (k[0] && !k[1]) v_ptt_ch = k[0] >= 'A' && k[0] <= 'Z' ? k[0] - 'A' + 'a' : k[0];
}

static void voice_stop(void)
{
    if (!voice_on) return;
    spk_close();
    voice_on = 0; v_ptt = 0; v_spurt = 0; v_playing = 0; v_txc = v_rxc = 0; v_txing = 0;
    logf1("voice: channel closed");
}

static void voice_start(void)
{
    char err[400], s[700];
    voice_stop();
    if (!sf_bool("voice.enabled")) return;
    voice_codebook(vbook_path, sizeof vbook_path);
    if (!vbook_ok || strcmp(vbook.data ? vbook_path : "", vbook_path)) {
        if (vbook_ok) nvc_book_free(&vbook);
        vbook_ok = nvc_book_load(&vbook, vbook_path, err, sizeof err) == 0;
        if (!vbook_ok) { sprintf(s, "voice: not started: %.350s", err); logf1(s); return; }
    }
    v_mode = nvc_mode_num(sv("voice.mode", "700b"));
    if (v_mode < 0) v_mode = 0;
    {   /* the microphone and headset: the Input and Output slots used for the vocoder, else the old voice.* devices */
        char ma[300], pa[300], wm[40], wp[40];
        if (ds_or(DS_VOICE, DS_RX, sv("voice.mic_device", ""), ma, sizeof ma, wm, sizeof wm) != 0
            || ds_or(DS_VOICE, DS_TX, sv("voice.phones_device", ""), pa, sizeof pa, wp, sizeof wp) != 0) return;
        if (spk_open(ma, pa, err, sizeof err) != 0) { sprintf(s, "voice: speech audio did not open: %.350s", err); logf1(s); return; }
        v_mic_slot = ds_slot(DS_VOICE, DS_RX); v_ph_slot = ds_slot(DS_VOICE, DS_TX);
        ds_chain_init(&v_mic_ch, DS_RX, v_mic_slot, SPK_RATE);
        ds_chain_init(&v_ph_ch, DS_TX, v_ph_slot, SPK_RATE);
        if (wm[0] || wp[0]) {
            sprintf(s, "voice: microphone %.40s %.100s, headset %.40s %.100s", wm[0] ? wm : "voice.mic_device", ma[0] ? ma : "default",
                    wp[0] ? wp : "voice.phones_device", pa[0] ? pa : "default");
            logf1(s);
        }
    }
    nvc_dec_init(&vdec, &vbook, sf_bool("voice.mode_byte") ? -1 : v_mode);
    nvc_dec_init(&vside, &vbook, v_mode);
    voice_key_parse();
    voice_on = 1; v_ptt = 0; v_spurt = 0; v_txing = 0; v_playing = 0; v_txh = v_txc = v_rxh = v_rxc = 0; v_lost_run = 0;
    v_sf_tx = v_sf_rx = v_sf_lost = v_sf_drop = 0; v_vox_until = 0.0; v_last_rx = -1e9;
    sprintf(s, "voice: %s, %d B superframes every 320 ms, talk %s, codebook %.300s", nvc_mode_name(v_mode),
            nvc_sf_bytes(&vbook, v_mode) - (sf_bool("voice.mode_byte") ? 0 : 1), sv("voice.talk", "ptt"), vbook_path);
    logf1(s);
}

static void voice_queue_tx(const unsigned char *b, int n)
{
    int sfb = nvc_sf_bytes(&vbook, v_mode), k;
    for (k = 0; k + sfb <= n; k += sfb) {
        if (v_txc == VQ_N) { v_txh = (v_txh + 1) % VQ_N; v_txc--; v_sf_drop++; }   /* the link is behind: drop the oldest */
        memcpy(v_txq[(v_txh + v_txc) % VQ_N], b + k, (size_t)sfb);
        v_txn[(v_txh + v_txc) % VQ_N] = sfb;
        v_txc++;
        if (sf_bool("voice.sidetone")) {         /* our own coded voice, encode and decode, to judge the codec */
            static double y[NVC_SF_SAMPLES * 2];
            static float f[NVC_SF_SAMPLES * 2];
            long m = nvc_dec_push(&vside, b + k, sfb, y, NVC_SF_SAMPLES * 2), j;
            double lv = v_ph_slot ? 1.0 : sf_num("voice.phones_level");
            for (j = 0; j < m; j++) f[j] = (float)(y[j] * lv);
            if (v_ph_slot) ds_chain_run(&v_ph_ch, f, m);
            spk_play(f, m);
        }
    }
}

/* in place of serial port data: superframes from the link, one or more to a payload; 1 when the voice channel took it */
static int voice_rx(const char *p, int n)
{
    const unsigned char *b = (const unsigned char *)p;
    int bare = !sf_bool("voice.mode_byte"), pos = 0;
    if (!voice_on) return 0;
    if (n <= 0) return 1;
    while (pos < n) {
        int m = bare ? v_mode : (int)b[pos] - NVC_SYNC, len, k = 0;
        unsigned char *q;
        if (m < 0 || m > 2) { pos++; continue; }          /* not a sync byte: the decoder would skip it too */
        len = nvc_sf_bytes(&vbook, m) - bare;
        if (pos + len > n) break;
        if (v_rxc == VR_N) { v_rxh = (v_rxh + 1) % VR_N; v_rxc--; v_sf_drop++; }
        q = v_rxq[(v_rxh + v_rxc) % VR_N];
        if (bare) q[k++] = (unsigned char)(NVC_SYNC + v_mode);
        memcpy(q + k, b + pos, (size_t)len);
        v_rxn[(v_rxh + v_rxc) % VR_N] = len + k;
        v_rxc++; v_sf_rx++;
        pos += len;
    }
    v_last_rx = mono_s();
    return 1;
}

static void voice_play(const double *y, long m)
{
    static float f[NVC_SF_SAMPLES * 2 + 160];
    double lv = v_ph_slot ? 1.0 : sf_num("voice.phones_level");
    long j;
    if (m > NVC_SF_SAMPLES * 2 + 160) m = NVC_SF_SAMPLES * 2 + 160;
    for (j = 0; j < m; j++) f[j] = (float)(y[j] * lv);
    if (v_ph_slot) ds_chain_run(&v_ph_ch, f, m);
    spk_play(f, m);
}

static void voice_poll(void)
{
    static float mic[1600];
    static double x[1600], y[NVC_SF_SAMPLES * 2 + 160];
    static unsigned char sf[NVC_MAX_SF * 8];
    const char *talk;
    double gain, now = mono_s();
    long n, j;
    int talking, len;
    static double sig_t;
    if (power && now - sig_t >= 0.5) {          /* a voice.* key changed, from the page or SET: start over on it */
        char sig[2400];
        int i;
        sig_t = now; sig[0] = 0;
        for (i = 0; i < nsetf; i++)
            if (!strncmp(SETF[i].key, "voice.", 6) && strlen(sig) + strlen(setv[i]) + 2 < sizeof sig) { strcat(sig, setv[i]); strcat(sig, "|"); }
        {
            static char ds[8000];
            ds_ready(); ds_sig(ds, (int)sizeof ds);
            if (strcmp(sig, v_sig) || strcmp(ds, v_dsig)) {
                strcpy(v_sig, sig); strcpy(v_dsig, ds);
                if (voice_on || sf_bool("voice.enabled")) voice_start();
            }
        }
    }
    if (!voice_on) return;
    /* the microphone and the talk control */
    talk = sv("voice.talk", "ptt");
    gain = v_mic_slot ? 1.0 : pow(10.0, sf_num("voice.mic_gain_db") / 20.0);   /* a slot's level is in its chain */
    while ((n = spk_mic_read(mic, 160)) > 0) {
        double e = 0.0;
        if (v_mic_slot) ds_chain_run(&v_mic_ch, mic, n);
        for (j = 0; j < n; j++) { x[j] = mic[j] * gain; e += x[j] * x[j]; }
        if (!strcmp(talk, "vox") && 10.0 * log10(e / n + 1e-20) > sf_num("voice.vox_db")) v_vox_until = now + sf_num("voice.vox_hang_s");
        if (!strcmp(talk, "ptt"))                /* the key's delays: on before the first word, off after the last */
            talking = v_ptt ? now - v_ptt_dn >= sf_num("voice.ptt_delay_on_ms") / 1000.0
                            : v_spurt && now - v_ptt_up < sf_num("voice.ptt_delay_off_ms") / 1000.0;
        else talking = !strcmp(talk, "open") || now < v_vox_until;
        if (talking && power) {
            if (!v_spurt) { nvc_enc_init(&venc, &vbook, v_mode); v_spurt = 1; logf1("voice: talking"); }
            len = nvc_enc_push(&venc, x, n, sf, (int)sizeof sf);
            if (len > 0) voice_queue_tx(sf, len);
        } else if (v_spurt) {
            len = nvc_enc_flush(&venc, sf, (int)sizeof sf);
            if (len > 0) voice_queue_tx(sf, len);
            v_spurt = 0;
            logf1("voice: over");
        }
    }
    /* one superframe on the link at a time */
    if (v_txing && tx_all_done()) v_txing = 0;
    if (!v_txing && v_txc && power) {          /* everything waiting, in one send */
        static char pay[VQ_N * NVC_MAX_SF];
        int pn = 0, off = sf_bool("voice.mode_byte") ? 0 : 1;
        while (v_txc) {
            memcpy(pay + pn, v_txq[v_txh] + off, (size_t)(v_txn[v_txh] - off)); pn += v_txn[v_txh] - off;
            v_txh = (v_txh + 1) % VQ_N; v_txc--; v_sf_tx++;
        }
        do_sendn(pay, pn);
        v_txing = 1;
    }
    /* playout: playout_ms held back, one superframe decoded whenever less than one is left to play */
    if (!v_playing && v_rxc && (double)v_rxc * 320.0 >= sf_num("voice.playout_ms")) { v_playing = 1; v_lost_run = 0; }
    while (v_playing && spk_play_pending() < NVC_SF_SAMPLES) {
        long m;
        if (v_rxc) {
            m = nvc_dec_push(&vdec, v_rxq[v_rxh], v_rxn[v_rxh], y, NVC_SF_SAMPLES * 2);
            v_rxh = (v_rxh + 1) % VR_N; v_rxc--; v_lost_run = 0;
        } else if (now - v_last_rx < 1.0 && v_lost_run < 2) {   /* late: the far end still talks */
            m = nvc_dec_lost(&vdec, !strcmp(sv("voice.lost", "repeat_fade"), "silence"), y, NVC_SF_SAMPLES * 2);
            v_lost_run++; v_sf_lost++;
        } else {
            m = nvc_dec_flush(&vdec, y, NVC_SF_SAMPLES * 2);
            v_playing = 0;
        }
        voice_play(y, m);
        if (m == 0) break;
    }
}

static void voice_ptt(int down)
{
    if (down && !v_ptt) v_ptt_dn = mono_s();
    if (!down && v_ptt) v_ptt_up = mono_s();
    v_ptt = down;
}

/* the talk key, voice.ptt_key: 1 when the event was it */
static int voice_key(int key, int ch, int down)
{
    if (!voice_on || strcmp(sv("voice.talk", "ptt"), "ptt")) return 0;
    if ((v_ptt_key != PK_NONE && key == v_ptt_key) || (v_ptt_ch && key == PK_NONE && ch == v_ptt_ch)) {
        voice_ptt(down);
        return 1;
    }
    return 0;
}

/* VOICE [TALK ON|OFF]: the channel's state, or the talk switch, as the talk key */
static void cmd_voice(char *rest)
{
    char o[600], st[300];
    while (*rest == ' ') rest++;
    if (!strncmp(rest, "TALK", 4) || !strncmp(rest, "talk", 4)) {
        char *v = rest + 4;
        while (*v == ' ') v++;
        if (!voice_on) { co("ERR the voice channel is off: voice.enabled and POWER ON"); return; }
        voice_ptt(!strcmp(v, "ON") || !strcmp(v, "on") || !strcmp(v, "1"));
        co(v_ptt ? "OK talking" : "OK over");
        return;
    }
    spk_status(st, sizeof st);
    sprintf(o, "voice=%s mode=%s talk=%s%s sent=%ld received=%ld lost=%ld dropped=%ld queued_tx=%d queued_rx=%d audio=%.300s",
            voice_on ? "on" : "off", vbook_ok ? nvc_mode_name(v_mode) : "-", sv("voice.talk", "ptt"),
            voice_on && (v_spurt || v_ptt) ? " (talking)" : "", v_sf_tx, v_sf_rx, v_sf_lost, v_sf_drop, v_txc, v_rxc, st);
    co(o);
    co("OK");
}

static void live_power(int on)
{
    if (on && !power) {
        sf_apply();                              /* settings set while off reach the engine now */
        power = 1;
        status[0] = 0;
        live_rxs_reset();
        if (!strstr(status, "failed")) strcpy(status, "modem started");    /* a link that did not start says so */
        logf1(modsel == 0 ? "modem started: receiving CSS" : modsel == MOD_RL ? "modem started: receiving RobustLink" :
              "modem started: receiving OFDM");
        if (modsel == 0 && !strcmp(sv("general.modem", "css"), "css_promote_ofdm")) pm_start();
        if (udp_bcast()) { if (udp_fd < 0) udp_open(); }   /* the mode is the UDP streaming carrier (MainWindow._power_on) */
        else if (sf_bool("cssbcast.autostart") && !pty_on && udp_fd < 0) bcast_open();   /* Settings > CSS broadcast: Start with audio */
        else if (sf_bool("udp.autostart") && udp_fd < 0 && !pty_on && dat_fd < 0) udp_open();   /* Settings > Broadcast: Start with audio */
        else if (sf_bool("serial.autostart") && !pty_on && dat_fd < 0) {   /* Settings > Serial port: Start with audio */
            char why[300], m[400];
            if (port_open(why, sizeof why) != 0) { sprintf(m, "serial port did not open: %.300s", why); logf1(m); }
        }
    } else if (!on && power) {
        voice_stop();
        bcast_close();
        if (udp_bcast()) udp_close();                    /* MainWindow._power_off: _stop_udp */
        pm_stop();
        ob_discard("the modem stopped");
        power = 0; strcpy(status, live ? "audio open" : "idle"); logf1("modem stopped");
        csl_rx_free(crx); crx = 0;
        rll_free(rlrx); rlrx = 0;
        hs_stop();
    }
}

/* ---- amateur-radio station ID (ident.c; the Qt app's engine/ident.py Identifier).  ham.ident_mode ham + ham.enabled + a callsign
   turn it on.  Timer 1: the first transmission is an ID (the OFDM link sends it on its own before its first handshake burst; a
   frame carries it: ASCII + gap in front, gap + CW after); that starts the ham.id_interval_s timer, and nothing is owed again
   until a transmission would end within ID_MARGIN_S of the mark (or past it).  Timer 2: only an ID that fell due on a timed
   burst that could not carry it is owed; ham.id_end_delay_s after the line has gone quiet it goes out on its own.  IDENT sends
   one at once. ---- */
#define ID_MARGIN_S 30.0                         /* ident.ID_MARGIN_S (a tenth of the interval when that is shorter) */
static double id_last, id_busy_t;
static int id_have, id_owed;

static int id_due(double air)                    /* Identifier.due(air) */
{
    double iv = sf_num("ham.id_interval_s"), m = ID_MARGIN_S < 0.1 * iv ? ID_MARGIN_S : 0.1 * iv;
    return !id_have || mono_s() + air + m >= id_last + iv;
}

static int id_callsign(void)
{
    const char *c = sv("ham.callsign", "");
    while (*c == ' ') c++;
    return *c != 0;
}

static int id_active(void)
{
    return sf_bool("ham.enabled") && !strcmp(sv("ham.ident_mode", "ascii"), "ascii") && id_callsign();
}

/* ham.link_id as an ID form for an up link: frame inside the link's own framing, which no audio carries; robustlink
   the OFDM ID, MSG_IDENT at G = 1, as a burst of its own; cw CW as a burst of its own */
static const char *id_link_mode(void)
{
    const char *l = sv("ham.link_id", "frame");
    return !strcmp(l, "robustlink") ? "ofdm" : !strcmp(l, "cw") ? "cw" : "frame";
}

/* the ID's form now: ham.id_mode until the p2p link is up, then ham.link_id; id_force, while set, wins.  The hub and
   mesh links tell their up state by the frame they ask for: an up link's DATA frame is the one played with ident */
static const char *id_force;
static const char *id_mode_now(void)
{
    if (id_force) return id_force;
    if (!hsk || hsk_last != HSL_UP) return sv("ham.id_mode", "cw");
    return id_link_mode();
}

/* id_mode ofdm: MSG_IDENT on the handshake-message geometry -- the running link's, else one built from the OFDM page
   the way hsl_new builds it, the band snapped to the probe grid */
static hsm *id_ms;
static double id_ms_key[5];

static hsm *id_msgs(void)
{
    double sp, key[5];
    int N = (int)sf_num("ofdm.n_fft"), blo, bhi;
    hsm_cfg mc;
    char e[200];
    if (hsk && hsl_msgs(hsk)) return hsl_msgs(hsk);
    if (N < 32) N = 1024;
    sp = (double)eng.fs / N;
    blo = (int)ceil(sf_num("ofdm.freq_lo") / sp); if (blo < 1) blo = 1;
    bhi = (int)floor(sf_num("ofdm.freq_hi") / sp); if (bhi > N / 2 - 1) bhi = N / 2 - 1;
    if (bhi < blo) return 0;
    key[0] = eng.fs; key[1] = sf_num("ofdm.cp_ratio"); key[2] = blo * sp; key[3] = bhi * sp; key[4] = sf_num("ofdm.pilot_spacing");
    if (id_ms && !memcmp(key, id_ms_key, sizeof key)) return id_ms;
    if (id_ms) { hsm_free(id_ms); id_ms = 0; }
    hsm_defaults(&mc);
    mc.fs = eng.fs; mc.cp_ratio = key[1]; mc.f_lo = key[2]; mc.f_hi = key[3]; mc.pilot_spacing = (int)key[4];
    id_ms = hsm_new(&mc, (long)(IDN_MAX_BURST_S * eng.fs) + 16, e, (int)sizeof e);
    if (id_ms) memcpy(id_ms_key, key, sizeof key);
    return id_ms;
}

static double id_keyup_s(void)                   /* ofdm_link.keyup_lead */
{
    return (sf_bool("general.keyup_tone") || ds_key_line(DS_MODEM, 0, 0) == 1) && sf_num("general.keyup_lead_s") > 0.0 ? sf_num("general.keyup_lead_s") : 0.0;
}

/* the OFDM ID: key-up lead tone + MSG_IDENT at G = 1, scaled as a handshake message: scale_hs_tx at the link's level,
   with no link peak = ofdm.amplitude.  malloc'd, *n samples; 0 when the callsign is not one an OFDM ID carries */
static float *id_ofdm_make(long *n)
{
    hsm *ms = id_msgs();
    unsigned char body[HSM_IDENT_MAX], msg[HSM_IDENT_MAX + 8];
    int bl = hsm_ident_body(sv("ham.callsign", ""), body), ml;
    long nf, nl, i;
    double *d, pk = 0.0;
    float *b;
    *n = 0;
    if (!ms || bl < 0 || (ml = hsm_pack(HSM_MSG_IDENT, 0, body, bl, msg, (int)sizeof msg)) < 0) return 0;
    nf = hsm_tx_len(ms, ml, 1);
    if (nf <= 0 || !(d = (double *)malloc(sizeof(double) * (size_t)nf))) return 0;
    if (hsm_tx_build(ms, msg, ml, 1, d, nf) != nf) { free(d); return 0; }
    if (hsk) hsl_msg_scale(hsk, d, nf);
    else {
        double amp = sf_num("ofdm.amplitude"), m = 0.0;
        for (i = 0; i < nf; i++) if (fabs(d[i]) > m) m = fabs(d[i]);
        if (m > 0.0) for (i = 0; i < nf; i++) d[i] *= (amp > 0.0 ? amp : 0.3) / m;
    }
    for (i = 0; i < nf; i++) if (fabs(d[i]) > pk) pk = fabs(d[i]);
    nl = (long)(id_keyup_s() * eng.fs);
    b = (float *)malloc(sizeof(float) * (size_t)(nl + nf));
    if (!b) { free(d); return 0; }
    for (i = 0; i < nl; i++) b[i] = (float)(pk * sin(2.0 * 3.14159265358979323846 * sf_num("general.keyup_tone_hz") * i / eng.fs));
    for (i = 0; i < nf; i++) b[nl + i] = (float)d[i];
    free(d);
    *n = nl + nf;
    return b;
}

/* ofdm_link._is_ident's last check: a burst as long as an OFDM ID tried as MSG_IDENT; text = "DE <CALL>" */
static int id_ofdm_heard(const float *x, long n, char *text)
{
    hsm *ms = id_msgs();
    unsigned char msg[64];
    char call[HSM_IDENT_MAX + 1];
    hsm_rx_info inf;
    double *d, lo, hi;
    long i;
    int ml;
    if (!ms || n <= 0) return 0;
    lo = (double)hsm_tx_len(ms, 6, 1) / eng.fs; hi = (double)hsm_tx_len(ms, 5 + HSM_IDENT_MAX, 1) / eng.fs;
    if ((double)n / eng.fs < lo - 0.5 || (double)n / eng.fs > hi + id_keyup_s() + 1.5) return 0;
    if (!(d = (double *)malloc(sizeof(double) * (size_t)n))) return 0;
    for (i = 0; i < n; i++) d[i] = x[i];
    ml = hsm_rx(ms, d, n, 0, msg, (int)sizeof msg, &inf);
    free(d);
    if (ml <= 0 || inf.mtype != HSM_MSG_IDENT || hsm_ident_call(msg + 5, ml - 5, call) != 0) return 0;
    sprintf(text, "DE %s", call);
    return 1;
}

/* kind 0: ASCII or OFDM part + gap (before a frame); 1: gap + CW (after it); 2: on its own.  malloc'd, *n samples
   (0: nothing in this mode).  An OFDM ID whose callsign it cannot carry goes as binary ASCII, as in Qt. */
static float *id_make(int kind, long *n)
{
    const char *mode = id_mode_now(), *call = sv("ham.callsign", "");
    int fs = eng.fs, asc = !strcmp(mode, "ascii") || !strcmp(mode, "both"), cw = !strcmp(mode, "cw") || !strcmp(mode, "both");
    double amp = sf_num("ham.id_amplitude");
    long na = 0, nc = 0, ga = 0, gc = 0, tot;
    float *b;
    if (amp <= 0.0) amp = 0.3;
    *n = 0;
    if (!strcmp(mode, "ofdm")) {
        static int said;
        float *o, *q;
        long no, g;
        if (kind == 1) return 0;
        if ((o = id_ofdm_make(&no)) != 0) {
            g = kind == 0 ? (long)(sf_num("ham.ascii_gap_s") * fs) : 0;
            if (!g) { *n = no; return o; }
            q = (float *)calloc((size_t)(no + g), sizeof(float));
            if (q) { memcpy(q, o, sizeof(float) * (size_t)no); *n = no + g; }
            free(o);
            return q;
        }
        if (!said) { said = 1; logf1("ident: the callsign is not one an OFDM ID carries (1-12 of A-Z 0-9 / -): sent as binary ASCII"); }
        asc = 1;
    }
    if (asc && kind != 1) { na = idn_ascii(call, fs, sf_num("ham.ascii_baud"), amp, 0, 0); ga = (kind == 0 || cw) ? (long)(sf_num("ham.ascii_gap_s") * fs) : 0; }
    if (cw && kind != 0) { nc = idn_cw(call, fs, sf_num("ham.cw_wpm"), sf_num("ham.cw_tone_hz"), amp, 0, 0); gc = kind == 1 ? (long)(sf_num("ham.cw_gap_s") * fs) : 0; }
    tot = na + ga + gc + nc;
    if (!na && !nc) return 0;
    b = (float *)calloc((size_t)tot, sizeof(float));
    if (!b) return 0;
    if (na) idn_ascii(call, fs, sf_num("ham.ascii_baud"), amp, b, na);
    if (nc) idn_cw(call, fs, sf_num("ham.cw_wpm"), sf_num("ham.cw_tone_hz"), amp, b + na + ga + gc, nc);
    *n = tot;
    return b;
}

/* ident.wrap(samples, inline): the ID around a frame when one is due (inline 1: ASCII + gap in front, gap + CW
   after); inline 0 (timed protocols: handshake bursts, half-duplex windows) cannot take it, so a due ID is owed
   (timer 2); inside the interval nothing is owed.  *buf may be replaced (the old one freed); returns the samples put in front. */
static long id_wrap(float **buf, long *nt, int inl)
{
    long np = 0, nq = 0;
    int due;
    char s[160];
    if (!id_active() || (inl && !strcmp(id_link_mode(), "frame"))) return 0;   /* frame: the link frames the ID itself */
    due = id_due((double)*nt / eng.fs);
    if (inl && due) {
        float *pre, *post, *mg;
        id_force = id_link_mode();                       /* an up link's DATA frame: the ID in ham.link_id's form */
        pre = id_make(0, &np); post = id_make(1, &nq);
        mg = (np || nq) ? (float *)malloc(sizeof(float) * (size_t)(np + *nt + nq)) : 0;
        if (mg) {
            if (np) memcpy(mg, pre, sizeof(float) * (size_t)np);
            memcpy(mg + np, *buf, sizeof(float) * (size_t)*nt);
            if (nq) memcpy(mg + np + *nt, post, sizeof(float) * (size_t)nq);
            free(*buf); *buf = mg; *nt += np + nq; id_last = mono_s(); id_have = 1; id_owed = 0;
            sprintf(s, "ident %.20s sent (%s, with frame, %.1f s on air)", sv("ham.callsign", ""), id_mode_now(), (double)*nt / eng.fs);
            logf1(s);
        } else np = 0;
        free(pre); free(post);
        id_force = 0;
    } else if (due) id_owed = 1;
    id_busy_t = mono_s();
    return np;
}

/* OfdmLink._send_hs: when an ID is due (the start, or the burst would reach the interval mark) it goes on its own
   before the burst: send_now, wait it out, then the burst OWN_GAP_S after the ID's end (send_now marks the transmit
   end), so receivers see the ID as a burst of its own.  Here: ID + 1.2 s silence in front of it in one queue entry.
   *buf may be replaced; returns the samples put in front. */
static long id_before(float **buf, long *nt)
{
    long ni = 0, ng = (long)(1.2 * eng.fs);            /* ofdm_link.OWN_GAP_S */
    float *id, *mg;
    char s[160];
    if (!id_active() || !id_due((double)*nt / eng.fs)) return 0;
    id = id_make(2, &ni);
    mg = id ? (float *)calloc((size_t)(ni + ng + *nt), sizeof(float)) : 0;
    if (!mg) { free(id); return 0; }
    memcpy(mg, id, sizeof(float) * (size_t)ni);
    memcpy(mg + ni + ng, *buf, sizeof(float) * (size_t)*nt);
    sprintf(s, "ident %.20s sent (%s, %s, %.1f s on air)", sv("ham.callsign", ""), id_mode_now(),
            id_have ? "interval" : "start", (double)ni / eng.fs);
    free(id); free(*buf); *buf = mg; *nt += ni + ng;
    id_last = mono_s(); id_have = 1; id_owed = 0; id_busy_t = id_last;
    logf1(s);
    return ni + ng;
}

/* hsl_set_ident: OfdmLink._window_id's idt.due() + idt.standalone(lead=False), and mark_sent.  The link keys the ID up
   itself, so an OFDM ID comes without the lead id_ofdm_make puts in front of it. */
static float *hs_id_slot(void *u, long *n)
{
    unsigned char body[HSM_IDENT_MAX];
    float *b;
    long nl;
    (void)u;
    *n = 0;
    if (!id_active() || !strcmp(id_mode_now(), "frame") || !id_due(0.0)) return 0;
    b = id_make(2, n);
    if (!b) return 0;
    nl = (long)(id_keyup_s() * eng.fs);
    if (!strcmp(id_mode_now(), "ofdm") && hsm_ident_body(sv("ham.callsign", ""), body) >= 0 && nl > 0 && *n > nl) {
        memmove(b, b + nl, sizeof(float) * (size_t)(*n - nl));
        *n -= nl;
    }
    return b;
}

static void hs_id_sent(void *u, long n, const char *why)
{
    char s[200];
    (void)u;
    id_last = mono_s(); id_have = 1; id_owed = 0; id_busy_t = id_last;
    sprintf(s, "ident %.20s sent (%s, %.60s, %.1f s on air)", sv("ham.callsign", ""), id_mode_now(), why, (double)n / eng.fs);
    logf1(s);
}

/* hsl_set_ident_frame: the link asks whether an in-frame ID is due, ham.link_id frame on an up link; take marks it
   sent once the link has framed it */
static int hs_id_frame(void *u, char *call, int take)
{
    char s[160];
    (void)u;
    if (!id_active() || strcmp(id_link_mode(), "frame") || !id_due(0.0)) return 0;   /* only an up link asks */
    strncpy(call, sv("ham.callsign", ""), HSM_IDENT_MAX); call[HSM_IDENT_MAX] = 0;
    if (take) {
        id_last = mono_s(); id_have = 1; id_owed = 0; id_busy_t = id_last;
        sprintf(s, "ident %.20s sent (frame, %s)", sv("ham.callsign", ""), "in the link's framing"); logf1(s);
    }
    return (int)strlen(call);
}

static void hs_id_frame_heard(void *u, const char *call)
{
    char t[24];
    (void)u;
    sprintf(t, "DE %.12s", call);
    id_heard_note("frame", t, 0, 60.0);
}

static int tx_ready(void)                        /* the live_send preconditions that do not depend on the message */
{
    if (!live || !power || modsel == 2 || !strcmp(aio_tx_addr(), "none") || rng_busy()) return 0;
    return !(txq && txq_pos < txq_n);
}

static int id_send_now(const char *why)
{
    long n, start;
    float *b;
    char s[160];
    if (!tx_ready()) return 0;
    b = id_make(2, &n);
    if (!b) return 0;
    start = tx_queue(b, n);
    own_a = start - eng.fs / 4; own_b = start + n + eng.fs / 2;
    { double cs = (double)lv_cfed + (double)(start - lv_fed) / lv_drs.step;
      own_ca = (long)cs - eng.fs / 4; own_cb = (long)(cs + n / lv_drs.step) + eng.fs / 2; }
    id_last = mono_s(); id_have = 1; id_owed = 0; id_busy_t = id_last;
    sprintf(s, "ident %.20s sent (%s, %s, %.1f s on air)", sv("ham.callsign", ""), id_mode_now(), why, (double)n / eng.fs);
    logf1(s); strcpy(status, "transmitting");
    return 1;
}

static void id_poll(void)
{
    double d = sf_num("ham.id_end_delay_s");
    if (!id_owed || d <= 0.0 || !id_active() || !live || !power) return;
    if (tx_busy() || (crx && csl_rx_busy(crx))) { id_busy_t = mono_s(); return; }
    if (mono_s() - id_busy_t >= d) id_send_now("end of transmission");
}


/* a levelled frame onto the TX queue (taken over): the station ID with it when one is due (ident), our own-TX window
   for the receivers, the chirp schedule for the CSS tracker.  Returns its length on air. */
static long tx_air(float *buf, long nt, long first, const unsigned char *dirs, int nd, int ident)
{
    long start;
    {   /* a frame the TX rules refuse outright is never queued, so it is never counted as sent; -1 */
        double w;
        char why[200], m[300];
        if (!aio_tx_clearance((double)nt / eng.fs, &w, why, (int)sizeof why)) {
            sprintf(m, "TX refused by the TX rules, %.1f s frame not queued: %.200s", (double)nt / eng.fs, why); logf1(m);
            free(buf);
            return -1;
        }
    }
    if (ident) first += id_wrap(&buf, &nt, 1);            /* timer 1: this frame carries the ID when one is due */
    start = tx_queue(buf, nt);
    own_a = start - eng.fs / 4; own_b = start + nt + eng.fs / 2;        /* device latency is an estimate */
    {   /* the same window on the corrected stream the receivers hear */
        double cs = (double)lv_cfed + (double)(start - lv_fed) / lv_drs.step;
        own_ca = (long)cs - eng.fs / 4; own_cb = (long)(cs + nt / lv_drs.step) + eng.fs / 2;
        if (crx && nd) csl_rx_tx(crx, (long)(cs + first / lv_drs.step), nd, dirs);
    }
    return nt;
}

/* ---- the CSS broadcast port (cssbcast.c, the Qt app's CssBcastPort): opened at POWER ON by cssbcast.autostart on
   the CSS modem; while it is open the port owns the CSS link (TEXT is refused, packets go to its tty). */
static unsigned char bc_dirs[4096];
static int bc_nd;
static long bc_first;

static long bc_build(void *u, int type, int seq, const unsigned char *pl, int n, float **pcm, double *chirp_end_s)
{
    csl_cfg c;
    unsigned char raw[CSL_MAX_PKT];
    long nt, i, last = -1;
    float *buf;
    double amp = sf_num("css.amplitude");
    int nr;
    (void)u;
    *pcm = 0; *chirp_end_s = 0.0;
    css_cfg_get(&c);
    nr = csl_pack((int)sf_num("general.node_id"), CBC_BROADCAST, type, seq & 15, pl, n, raw);
    nt = csl_tx_len(&c, nr);
    buf = nt > 0 ? (float *)malloc(sizeof(float) * (size_t)nt) : 0;
    if (!buf || csl_tx_build(&c, raw, nr, buf, nt, &bc_first, bc_dirs, (int)sizeof bc_dirs, &bc_nd) != nt) { free(buf); return -1; }
    if (amp <= 0.0) amp = 0.3;
    for (i = 0; i < nt; i++) { if (fabs(buf[i]) > 1e-3) last = i; buf[i] = (float)(buf[i] * amp); }    /* unit peak */
    *chirp_end_s = (double)(last >= 0 ? last + 1 : nt) / c.fs;
    *pcm = buf;
    return nt;
}

static int bc_play(void *u, float *pcm, long n, int ident)
{
    char s[160];
    (void)u;
    if (!live || !power || (txq && txq_pos < txq_n)) { free(pcm); return -1; }
    n = tx_air(pcm, n, bc_first, bc_dirs, bc_nd, ident);
    if (n < 0) return -1;
    eng.tx_msgs++; lv_tx_frames++;
    eng.air_s = (double)n / eng.fs; clock_s += eng.air_s;
    sprintf(s, "TX CSS broadcast packet: %.2f s on air", eng.air_s);
    logf1(s); strcpy(status, "transmitting");
    return 0;
}

static int bc_tx_idle(void *u) { (void)u; return !tx_busy(); }

static int bc_pll(void *u)
{
    csl_stats st;
    (void)u;
    if (!crx) return 0;
    csl_rx_stats(crx, &st);
    return st.synced || st.in_burst;
}

static void bc_log(void *u, const char *s) { (void)u; logf1(s); }

static void bcast_close(void)
{
    if (!bcast) return;
    cbc_close(bcast); bcast = 0;
}

static void bcast_open(void)
{
    cbc_cfg c;
    char why[300], m[700];
    const char *lp = sv("cssbcast.link_path", ""), *home = getenv("HOME");
    if (bcast) return;
    if (modsel != 0) { logf1("CSS broadcast port: needs the CSS modem (general.modem css), not opened"); return; }
    if (pty_on || udp_fd >= 0) { logf1("CSS broadcast port: the serial or UDP port is open (use one of them), not opened"); return; }
    memset(&c, 0, sizeof c);
    if (!home) home = ".";
    if (!lp[0]) sprintf(c.link_path, "%.200s/bcast0", home);
    else if (lp[0] == '~' && lp[1] == '/') sprintf(c.link_path, "%.120s%.120s", home, lp + 1);
    else sprintf(c.link_path, "%.250s", lp);
    c.send = !strcmp(sv("cssbcast.role", "receive"), "send");
    c.node_id = (int)sf_num("general.node_id");
    c.sender_id = (int)sf_num("cssbcast.sender_id");
    c.text_bytes = (int)sf_num("cssbcast.text_bytes");
    c.time_every = (int)sf_num("cssbcast.time_every");
    c.gap_s = sf_num("cssbcast.gap_s");
    c.tx_latency_s = sf_num("cssbcast.tx_latency_s");
    c.chunk = (int)sf_num("css.chunk_size");
    c.user = 0; c.build = bc_build; c.play = bc_play; c.tx_idle = bc_tx_idle; c.pll = bc_pll; c.log = bc_log;
    bcast = cbc_open(&c, why, (int)sizeof why);
    if (!bcast) { sprintf(m, "CSS broadcast port did not open: %.300s", why); logf1(m); return; }
    sprintf(m, "CSS broadcast port open: %s (%.200s, TIME on %.200s.ctl)", c.send ? "tty -> CSS broadcast" : "CSS broadcast -> tty",
            c.link_path, c.link_path);
    logf1(m);
}

/* ---- css_promote_ofdm (promote.c): CSS control plane, the OFDM link (hs_begin with pm_force) on demand */
static int pm_css_send(void *u, int type, int dst, int seq, const unsigned char *pl, int n)
{
    csl_cfg c;
    unsigned char raw[CSL_MAX_PKT];
    unsigned char dirs[4096];
    long nt, first = 0, i;
    float *buf;
    double amp = sf_num("css.amplitude");
    int nr, nd = 0;
    char s[160];
    (void)u;
    if (!live || !power || (txq && txq_pos < txq_n)) return -1;
    css_cfg_get(&c);
    nr = csl_pack((int)sf_num("general.node_id"), dst, type, seq & 15, pl, n, raw);
    nt = csl_tx_len(&c, nr);
    buf = nt > 0 ? (float *)malloc(sizeof(float) * (size_t)nt) : 0;
    if (!buf || csl_tx_build(&c, raw, nr, buf, nt, &first, dirs, (int)sizeof dirs, &nd) != nt) { free(buf); return -1; }
    if (amp <= 0.0) amp = 0.3;
    for (i = 0; i < nt; i++) buf[i] = (float)(buf[i] * amp);
    nt = tx_air(buf, nt, first, dirs, nd, 1);
    if (nt < 0) return -1;
    eng.tx_msgs++; lv_tx_frames++;
    eng.air_s = (double)nt / eng.fs; clock_s += eng.air_s;
    sprintf(s, "css tx to %d: %s seq=%d %d B, airtime %.1fs", dst, csl_type_name(type), seq & 15, n, eng.air_s);
    logf1(s); strcpy(status, "transmitting");
    return 0;
}
static double pc_air_s(int payload);
static int pm_tx_clear(void *u, int n, double *wait, char *why, int cap)   /* the TX rules for one CSS packet */
{
    (void)u;
    return aio_tx_clearance(pc_air_s(n), wait, why, cap);
}
static int pm_tx_idle(void *u) { (void)u; return !tx_busy(); }
static int pm_css_busy(void *u) { (void)u; return css_cs_busy(); }
static double pm_rx_open(void *u) { (void)u; return crx && csl_rx_main_open(crx) ? 3.0 * csl_rx_frame_s(crx) : 0.0; }   /* ACK_HOLD_FRAMES 3 */
static int pm_link_new(void *u, int initiator)
{
    (void)u;
    pm_force = initiator; hs_begin(); pm_force = -1;
    return hsk ? 0 : -1;
}
static int pm_link_new_to(void *u, int initiator, int peer)   /* the mesh: the one link, to this peer */
{
    int rc;
    pm_peer = peer;
    rc = pm_link_new(u, initiator);
    pm_peer = -1;
    return rc;
}
static int pm_link_state(void *u)
{
    (void)u;
    if (!hsk) return PMC_LINK_NONE;
    switch (hsl_poll(hsk, mono_s())) { case HSL_UP: return PMC_LINK_UP; case HSL_FAILED: return PMC_LINK_FAILED; default: return PMC_LINK_RUNNING; }
}
static int pm_link_send(void *u, const unsigned char *d, int n)
{
    char why[160], s[200];
    (void)u;
    if (!hsk || hsl_send(hsk, d, n, why, (int)sizeof why) != 0) { if (hsk) { sprintf(s, "OFDM send refused: %.150s", why); logf1(s); } return -1; }
    hs_sending = 1; lv_tx_frames++;
    sprintf(s, "TX OFDM: %d B queued on the link (arq, css_promote_ofdm)", n); logf1(s);
    return 0;
}
static void pm_link_drop(void *u) { (void)u; hs_stop(); }
static void pm_deliver(void *u, int src, const unsigned char *d, int n, int ofdm)
{
    char s[160];
    int m = n > RK_MAX_MSG ? RK_MAX_MSG : n;
    (void)u;
    memcpy(lasttext, d, (size_t)m); lasttext[m] = 0;
    strcpy(last_phy, ofdm ? "ofdm" : "css");
    sprintf(s, "RX %d B from node %d over %s (css_promote_ofdm)", n, src, ofdm ? "OFDM" : "CSS");
    logf1(s); event('R', lasttext); strcpy(status, "link up");
    udp_deliver((const char *)d, n);
}
static void pm_log(void *u, const char *s) { (void)u; logf1(s); }

static void pm_stop(void) { if (pm) { pmc_free(pm); pm = 0; hs_stop(); } ofdet_tap_free(&pm_tap); }

/* MeshNode._detect: every ofdm_detect_period_s, while OFDM was given up on for a heard peer and the channel is quiet,
   judge what was heard lately; a hit asks for OFDM again */
static void pm_detect(double now)
{
    double per = sf_num("general.ofdm_detect_period_s"), coh = 0.0;
    float *x;
    long n;
    ofdet_cfg dc;
    if (!pm || !pm_tap.ring || now - pm_det_last < per) return;
    pm_det_last = now;
    if (!pmc_detect_wanted(pm) || css_cs_busy() || pm_tap.n <= 0) return;
    x = (float *)malloc(sizeof(float) * (size_t)pm_tap.n);
    if (!x) return;
    n = ofdet_tap_get(&pm_tap, x);
    ofdet_defaults(&dc);
    dc.n_fft = (int)sf_num("ofdm.n_fft"); dc.cp_ratio = sf_num("ofdm.cp_ratio");
    dc.pilot_spacing = (int)sf_num("ofdm.pilot_spacing"); dc.thr = sf_num("general.ofdm_detect_thr");
    if (ofdet_detect(&dc, x, n, pm_tap.fs, ofdet_tap_amb(&pm_tap), &coh) == 1) pmc_detect_hit(pm, coh);
    free(x);
}

static void pm_start(void)
{
    pmc_cfg c;
    csl_cfg cc;
    const char *role = sv("general.role", "auto"), *idm = sv("ham.id_mode", "cw");
    pm_stop();
    memset(&c, 0, sizeof c);
    c.mesh = !strcmp(sv("general.topology", "p2p"), "mesh");
    if (!c.mesh && strcmp(sv("general.topology", "p2p"), "p2p"))
        logf1("css_promote_ofdm: hub topologies run on ofdm_only, as in Qt: point to point, the peer learnt from the air");
    c.role = !strcmp(role, "initiator") ? 1 : !strcmp(role, "responder") ? 0 : -1;
    c.mesh_dst = 0;                              /* the send's own destination, else the best neighbour */
    c.beacon = sf_bool("general.beacon");
    c.beacon_min_s = sf_num("general.beacon_min_s"); c.beacon_max_s = sf_num("general.beacon_max_s");
    c.first_beacon_s = sf_num("general.first_beacon_s");
    c.link_new_to = pm_link_new_to;
    c.me = (int)sf_num("general.node_id"); c.peer = 15;   /* point to point: learnt from the first CSS packet */
    c.initiator = !strcmp(role, "initiator");    /* auto: the end with data asks over CSS and initiates */
    c.auto_link = sf_bool("general.auto_link") && !strcmp(sv("general.blockout_role", "off"), "off");
    c.req_retries = (int)sf_num("general.req_retries"); c.data_retries = (int)sf_num("general.data_retries");
    c.ack_wait_s = sf_num("general.mesh_ack_wait_s"); c.link_idle_s = sf_num("general.link_idle_s");
    c.hold_s = sf_num("general.hold_s");
    c.hs_timeout_s = sf_num("ofdm.hs_timeout_s"); c.hs_gate_s = 60.0;
    c.slot_s = sf_num("general.slot_s"); c.cw_slots = (int)sf_num("general.cw_slots"); c.cw_max_slots = (int)sf_num("general.cw_max_slots");
    c.ack_stagger_s = sf_num("general.ack_stagger_s"); c.id_slot_s = sf_num("general.id_slot_s"); c.tx_tail_s = sf_num("general.tx_tail_s");
    c.settle_s = 0.4;                                    /* _settle_s: a ham CW ID is a burst of its own after the frame */
    if (sf_bool("ham.enabled") && !strcmp(sv("ham.ident_mode", "ascii"), "ascii") && (!strcmp(idm, "cw") || !strcmp(idm, "both"))
        && sf_num("ham.cw_gap_s") + sf_num("general.cw_id_hold_s") > c.settle_s) c.settle_s = sf_num("ham.cw_gap_s") + sf_num("general.cw_id_hold_s");
    css_cfg_get(&cc);
    c.ack_air_s = (double)csl_tx_len(&cc, 2) / cc.fs; c.hang_s = cc.hang_s;
    c.sps_eff = csl_sps_eff(&cc); c.fs = cc.fs;
    c.seed = (unsigned long)time(0);
    c.css_send = pm_css_send; c.tx_idle = pm_tx_idle; c.css_busy = pm_css_busy; c.link_new = pm_link_new;
    c.rx_open = pm_rx_open;
    c.tx_clear = pm_tx_clear;
    c.link_state = pm_link_state; c.link_send = pm_link_send; c.link_drop = pm_link_drop; c.deliver = pm_deliver; c.log = pm_log;
    pm = pmc_new(&c);
    pm_det_last = mono_s();
    if (pm && sf_bool("general.ofdm_detect") && ofdet_tap_init(&pm_tap, cc.fs, sf_num("general.ofdm_detect_period_s") + 1.0) != 0)
        logf1("css_promote_ofdm: OFDM detector: out of memory, off");
}

/* ---- point to point, role auto: see css_peer */
static int p2p_auto(void)
{
    return !strcmp(sv("general.role", "auto"), "auto") && !strcmp(sv("general.topology", "p2p"), "p2p") && !pm &&
           pm_force < 0 && !udp_bcast();
}

static int p2p_peer(void)
{
    if (hsk && hsl_peer(hsk) < 15) return hsl_peer(hsk);
    return css_peer;
}

/* a send while the link is not up: hold it and start the link as the initiator; 1 = held */
static int p2p_hold_send(const char *m, int n)
{
    char s[160];
    if (!p2p_auto() || n <= 0 || n > HSL_MAX_SEND || p2p_hold_n) return 0;
    memcpy(p2p_hold, m, (size_t)n); p2p_hold_n = n;
    sprintf(s, "p2p: %d B held until the link is up", n); logf1(s); event('T', "held for the link");
    if (!p2p_init) {
        p2p_init = 1; p2p_tries = 1; p2p_retry_at = 0.0;
        logf1("p2p: starting the link as the initiator, try 1 of 3");
        hs_begin();
    }
    strcpy(status, "starting the link");
    return 1;
}

static void p2p_release(void)                    /* the link is up: the held message goes out */
{
    static unsigned char b[HSL_MAX_SEND];
    int n = p2p_hold_n;
    memcpy(b, p2p_hold, (size_t)n);
    p2p_hold_n = 0; p2p_retry_at = 0.0; p2p_tries = 0;
    do_sendn((const char *)b, n);
}

static void p2p_failed(void)                     /* a start failed: listen again, retry while a message is held */
{
    char s[160];
    if (p2p_init) {
        p2p_init = 0;
        if (p2p_hold_n && p2p_tries < 3) {
            p2p_retry_at = mono_s() + 5.0 + 10.0 * (double)(rand() % 1000) / 1000.0;
            sprintf(s, "p2p: no answer (try %d of 3): listening, the next try in %.0f s", p2p_tries, p2p_retry_at - mono_s());
            logf1(s);
        } else if (p2p_hold_n) {
            sprintf(s, "p2p: %d B not sent: no station answered 3 starts", p2p_hold_n); logf1(s); event('X', "send failed");
            p2p_hold_n = 0; eng.retries++;
        }
    }
    hs_begin();                                  /* stateless: listen for whoever starts next */
}

static int live_try(const char *m, int n)
{
    char s[240];
    long nt, i, first = 0;
    double pk = 0.0, amp, sc;
    float *buf;
    unsigned char dirs[4096];
    int nd = 0;
    if (!live) return LS_NOTLIVE;
    if (ports_bond_on()) {                               /* Settings > Link bond: the message goes over the bond's legs */
        char why[160];
        if (!power) { strcpy(status, "modem off"); return ls_fail("modem is off: Start modem (POWER ON) first"); }
        if (ports_bond_send((const unsigned char *)m, n, why, (int)sizeof why) != 0) { sprintf(s, "bond send refused: %.150s", why); return ls_fail(s); }
        sprintf(s, "TX bond: %d B queued on the bond's legs", n);
        logf1(s); event('T', m); strcpy(status, "transmitting");
        return LS_SENT;
    }
    if (!strcmp(aio_tx_addr(), "none")) { return ls_fail("no TX device open (AUDIO OPEN <rx> <tx>)"); }
    if (!power) { strcpy(status, "modem off"); return ls_fail("modem is off: Start modem (POWER ON) first"); }
    if (iqk) {                                           /* IqPeerLink.send: send_reliable on the complex link */
        char why[160];
        iql_status q;
        iql_get(iqk, &q);
        if (q.state != IQL_UP) {
            if (p2p_hold_send(m, n)) return LS_SENT;
            return ls_fail(q.state == IQL_FAILED ? "complex link: negotiation failed, starting again shortly" : "complex link not up yet: negotiating");
        }
        if (iql_send(iqk, (const unsigned char *)m, n, why, (int)sizeof why) != 0) { sprintf(s, "complex send refused: %.150s", why); return ls_fail(s); }
        iq_sending = 1;
        sprintf(s, "TX complex: %d B queued on the link (selective-repeat ARQ)", n);
        logf1(s); event('T', m); strcpy(status, "transmitting");
        return LS_SENT;
    }
    if (modsel == 2) { return ls_fail("complex (I/Q) PHY: needs an I/Q device on both sides (iq:HOST:PORT, or a stereo card with /iq)"); }
    if (rng_busy()) { return ls_fail("ranging in progress: TX refused"); }
    if (cal_busy()) { return ls_fail("calibration in progress: TX refused"); }
    if (bcast) { return ls_fail("the CSS broadcast port owns the CSS link: write to its tty"); }
    if (pm) {                                            /* MeshNode.send: OFDM when it comes up, else CSS */
        char why[120];
        {
            int d = hub_dst_next >= 0 && hub_dst_next < 15 ? hub_dst_next : -1;   /* serial.page_addr, else msh_dst's choice */
            hub_dst_next = -1;
            if (pmc_send_to(pm, d, (const unsigned char *)m, n, why, (int)sizeof why) != 0) { sprintf(s, "send refused: %.100s", why); return ls_fail(s); }
        }
        sprintf(s, "TX %d B queued for node %d (css_promote_ofdm: OFDM once the link is up, else CSS)", n, pmc_dst(pm, -1, mono_s()));
        logf1(s); event('T', m); strcpy(status, "transmitting");
        return LS_SENT;
    }
    if (txq && txq_pos < txq_n) { return ls_fail("TX busy: the previous transmission is still being queued"); }
    if (modsel == 0) {
        csl_cfg c;
        unsigned char raw[CSL_MAX_PKT];
        int nr;
        css_cfg_get(&c);
        {
            int lim = CSL_SEQ_CHUNKS * c.chunk - 2 < CSL_MAX_PKT - 3 ? CSL_SEQ_CHUNKS * c.chunk - 2 : CSL_MAX_PKT - 3;
            if (n > lim) { sprintf(s, "CSS TX: %d B cut to the %d B CSS packet", n, lim); logf1(s); n = lim; }
        }
        nr = css_ovr ? csl_pack((int)sf_num("general.node_id"), css_ovr_dst, css_ovr_type, css_ovr_seq & 15, (const unsigned char *)m, n, raw)
                     : csl_pack((int)sf_num("general.node_id"), css_peer, 1, css_seq++ & 15, (const unsigned char *)m, n, raw);
        nt = csl_tx_len(&c, nr);
        buf = nt > 0 ? (float *)malloc(sizeof(float) * (size_t)nt) : 0;
        if (!buf || csl_tx_build(&c, raw, nr, buf, nt, &first, dirs, (int)sizeof dirs, &nd) != nt) { free(buf); return ls_fail("CSS TX: encode failed (geometry?)"); }
        amp = sf_num("css.amplitude");
        pk = 1.0;
    } else if (modsel == MOD_RL) {
        if (!rlrx) { return ls_fail("robustlink: modem not built (see the log line at POWER ON)"); }
        nt = rll_tx_len(rlrx, n);
        if (nt <= 0) { return ls_fail("robustlink TX: message empty or longer than the frame limit (rl rx log line)"); }
        buf = (float *)malloc(sizeof(float) * (size_t)nt);
        if (!buf || rll_tx_build(rlrx, (const unsigned char *)m, n, buf, nt) != nt) { free(buf); return ls_fail("robustlink TX: encode failed"); }
        amp = sf_num("ofdm.amplitude");
        pk = 1.0;
    } else {
        if (hbk) {                                        /* MeshNode.send -> HubMac.send_page: one page, in this node's turn */
            char why[160];
            int me = (int)sf_num("general.node_id"), hid = (int)sf_num("general.hub_id");
            int dst = hub_dst_next >= 0 ? hub_dst_next : (me == hid ? 15 : hid);   /* appconfig.mesh_dst */
            hub_dst_next = -1;
            if (hub_send(hbk, dst, (const unsigned char *)m, n, mono_s(), why, (int)sizeof why) != 0) {
                sprintf(s, "send refused: %.150s", why); hs_last_ok = 0; return ls_fail(s);
            }
            hs_sending++; lv_tx_frames++;
            sprintf(s, "TX %d B page queued for node %d (hub: in this node's turn)", n, dst);
            logf1(s); event('T', m); strcpy(status, "page queued");
            return LS_SENT;
        }
        if (msk) {                                        /* MeshNode.send: on the link to the destination, once it is up */
            char why[160];
            int want = hub_dst_next >= 0 && hub_dst_next <= MSH_TO_ALL ? hub_dst_next : -1, dst;
            msh_status ms;
            hub_dst_next = -1;
            dst = msh_dst(msk, want, mono_s());
            msh_get(msk, mono_s(), &ms);
            if (msh_send(msk, want, (const unsigned char *)m, n, mono_s(), why, (int)sizeof why) != 0) { sprintf(s, "send refused: %.150s", why); return ls_fail(s); }
            hs_sending = 1; lv_tx_frames++;
            if (ms.plane == MSH_PLANE_BCAST && dst == MSH_TO_ALL) sprintf(s, "TX %d B queued for every node (mesh broadcast plane)", n);
            else if (ms.plane == MSH_PLANE_BCAST) sprintf(s, "TX %d B queued for node %d (mesh broadcast plane, ACKed)", n, dst);
            else sprintf(s, "TX %d B queued for node %d (mesh: on the arq link to it once it is up)", n, dst);
            logf1(s); event('T', m); strcpy(status, "transmitting");
            return LS_SENT;
        }
        if (hsk && !hs_up()) {
            hsl_status q;
            if (p2p_hold_send(m, n)) return LS_SENT;
            hsl_get(hsk, &q);
            if (q.state == HSL_FAILED) sprintf(s, "OFDM link failed (%.60s): RESTART to handshake again", q.fail_reason);
            else sprintf(s, "OFDM link not up yet: handshake in %s", hsl_state_name(q.sm_state));
            return ls_fail(s);
        }
        if (hsk) {                                        /* OfdmLink.send: the link frames, levels, keys and times it */
            char why[160];
            if (hsl_send(hsk, (const unsigned char *)m, n, why, (int)sizeof why) != 0) { sprintf(s, "OFDM send refused: %.150s", why); return ls_fail(s); }
            hs_sending = 1; lv_tx_frames++;
            sprintf(s, "TX OFDM: %d B queued on the link (%s)", n, sv("general.link_type", "half"));
            logf1(s); event('T', m); strcpy(status, "transmitting");
            return LS_SENT;
        }
        if (n > eng.cap_bytes) { sprintf(s, "OFDM TX: %d B cut to the %d B fixed-table frame (no link)", n, eng.cap_bytes); logf1(s); n = eng.cap_bytes; }
        nt = n > 0 ? ofdm_dx_tx_frame(eng.dx, (int)(eng.seq & 255u), 0, (const unsigned char *)m, n, eng.tx, RK_MAX_SAMPLES) : -1;
        eng.seq++;
        if (nt <= 0) { return ls_fail("TX: encode failed"); }
        buf = (float *)malloc(sizeof(float) * (size_t)nt);
        if (!buf) { return ls_fail("TX: out of memory"); }
        for (i = 0; i < nt; i++) { buf[i] = (float)eng.tx[i]; if (fabs(eng.tx[i]) > pk) pk = fabs(eng.tx[i]); }
        amp = sf_num("ofdm.amplitude");
    }
    if (amp <= 0.0) amp = 0.3;
    sc = pk > 1e-12 ? amp / pk : 0.0;
    for (i = 0; i < nt; i++) buf[i] = (float)(buf[i] * sc);
    nt = tx_air(buf, nt, first, dirs, nd, 1);
    if (nt < 0) return ls_fail("TX refused by the TX rules: the frame can never comply (see the txrules line)");
    eng.tx_msgs++; lv_tx_frames++;
    eng.air_s = (double)nt / eng.fs; clock_s += eng.air_s;
    sprintf(s, "TX %s: %d B, %.2f s on air, peak %.3f FS", modsel == 0 ? "CSS packet" : modsel == MOD_RL ? "RobustLink" : "OFDM",
            n, eng.air_s, amp);
    logf1(s); event('T', m); strcpy(status, "transmitting");
    return LS_SENT;
}

/* every sender but TEXT: a refusal is logged and the message goes no further */
static int live_sendn(const char *m, int n)
{
    int r = live_try(m, n);
    if (r == LS_REFUSED || r == LS_WAIT) logf1(ls_why);
    return r != LS_NOTLIVE;
}

/* ---- the data port on the CSS modem, point to point: serialbridge.SerialBridge over CssLink ----
 * A buffer goes out as one DATA packet to the peer, css_peer, its payload the bridge's frame: a length byte, then the data,
 * so trailing NULs survive.  With serial.ack the buffer is done only when the peer's header-only ACK echoes its seq:
 * CTS stays low through the wait, the ACK's air + 2 * css.hang_s + 10 s + the peer's ACK delay, and a missing ACK sends the same seq
 * again up to serial.retries times, RETRY <k> on the control socket each time, then TXFAIL in place of TXDONE.  The
 * receiver unframes, drops a packet whose frame was still on the air when it was handed up, ACKs every unicast DATA,
 * a duplicate too since its ACK may be what was lost, and hands a duplicate to the host only once.  An ACK goes
 * (node_id % 16) * general.ack_stagger_s after the packet, as MeshNode's Csma.ack_delay, then waits while the receiver
 * is inside a transmission, at most three main frame periods.  The Qt app's own CSS port is MeshNode._send_css: the same
 * packets, ACKed always, sent general.data_retries more times. */
#define PC_MAX_BUF 250                           /* the frame's length byte */
#define PC_ACK_HOLD_FRAMES 3
static unsigned char pc_buf[PC_MAX_BUF + 1];
static int pc_len, pc_seq, pc_try, pc_wait, pc_last_src = -1, pc_last_seq = -1, pc_owed_dst = -1, pc_owed_seq;
static double pc_deadline, pc_owed_t, pc_owed_at;
static long pc_acks_rx, pc_acks_tx, pc_retries, pc_fails, pc_dups, pc_cuts;

static int pc_css(void) { return live && power && modsel == 0 && !pm && !bcast && !hbk && !msk && dat_fd >= 0; }

static void pc_reset(void) { pc_on = 0; pc_wait = 0; pc_owed_dst = -1; pc_last_src = pc_last_seq = -1; }

static double pc_air_s(int payload)
{
    csl_cfg c;
    css_cfg_get(&c);
    return (double)csl_tx_len(&c, 2 + payload) / eng.fs;
}

/* one CSS packet with the type, seq and dst given, through live_try */
static int pc_play(int type, int seq, int dst, const unsigned char *d, int n)
{
    int r;
    css_ovr = 1; css_ovr_type = type; css_ovr_seq = seq; css_ovr_dst = dst;
    r = live_try((const char *)d, n);
    css_ovr = 0;
    if (r != LS_SENT) logf1(ls_why);
    return r == LS_SENT;
}

static void pc_finish(int ok)
{
    char s[120];
    pc_on = 0; pc_wait = 0; dat_txing = 0;
    if (!ok) { pc_fails++; eng.retries++; }
    if (ok) sprintf(s, "port: buffer seq %d done%s", pc_seq, sf_bool("serial.ack") ? ", ACKed" : ", on the air");
    else sprintf(s, "port: buffer seq %d FAILED: no ACK after %d retries", pc_seq, pc_try);
    ser_log(s);
    if (pty_on) pty_note(ok ? "TXDONE" : "TXFAIL");
    if (!ok) event('X', "port send failed");
    port_done(ok);
    pty_set_cts(1);
}

static void pc_send(const unsigned char *d, int n)
{
    char s[120];
    if (n > PC_MAX_BUF) { sprintf(s, "port: %d B cut to the %d B CSS frame", n, PC_MAX_BUF); ser_log(s); n = PC_MAX_BUF; }
    pc_buf[0] = (unsigned char)n; memcpy(pc_buf + 1, d, (size_t)n); pc_len = n + 1;
    pc_seq = css_seq++ & 15; pc_try = 0; pc_wait = 0; pc_on = 1;
    if (!pc_play(1, pc_seq, css_peer, pc_buf, pc_len)) pc_finish(0);
}

static void pc_poll(void)
{
    if (pc_owed_dst >= 0 && mono_s() >= pc_owed_at && (!crx || !csl_rx_busy(crx) || mono_s() > pc_owed_t) && tx_all_done()) {
        char s[80];
        int dst = pc_owed_dst;
        pc_owed_dst = -1;
        if (pc_play(2, pc_owed_seq, dst, pc_buf, 0)) {
            pc_acks_tx++;
            sprintf(s, "port: ack -> %d seq=%d", dst, pc_owed_seq); ser_log(s);
        }
    }
    if (!pc_on) return;
    if (!pc_wait) {                              /* airing */
        if (!tx_all_done()) return;
        if (!sf_bool("serial.ack")) { pc_finish(1); return; }
        pc_wait = 1;
        pc_deadline = mono_s() + pc_air_s(0) + 2.0 * sf_num("css.hang_s") + 10.0
                      + (css_peer % 16) * sf_num("general.ack_stagger_s");   /* the peer's ACK delay */
        return;
    }
    if (mono_s() < pc_deadline) return;
    if (pc_try < (int)sf_num("serial.retries")) {
        char s[40];
        pc_try++; pc_retries++; pc_wait = 0;
        sprintf(s, "RETRY %d", pc_try);
        if (pty_on) pty_note(s);
        sprintf(s, "port: no ACK for seq %d, retry %d", pc_seq, pc_try); ser_log(s);
        if (!pc_play(1, pc_seq, css_peer, pc_buf, pc_len)) pc_finish(0);
        return;
    }
    pc_finish(0);
}

/* css_on_pkt's packets for the data port: 1 taken, 0 not the port's */
static int pc_rx(const csl_packet *p)
{
    char s[200];
    int me = (int)sf_num("general.node_id"), n;
    unsigned char out[PC_MAX_BUF];
    csl_cfg c;
    if (!pc_css() || (p->type != 1 && p->type != 2)) return 0;
    if (p->type == 2) {
        if (p->dst == me && pc_on && pc_wait && p->seq == pc_seq) {
            pc_acks_rx++;
            sprintf(s, "ACK %d", p->seq);
            if (pty_on) pty_note(s);
            pc_finish(1);
        }
        return 1;
    }
    if (p->errored || p->len < 1) return 1;
    css_cfg_get(&c);
    n = p->data[0];
    if (p->frames && 2 + 1 + n > p->frames * c.chunk) {   /* the frame ran past the chunks read: still on the air */
        pc_cuts++;
        sprintf(s, "port: rx seq=%d cut: %d chunk(s) of %d, %d B of %d B: not delivered, not acked", p->seq, p->frames,
                (2 + 1 + n + c.chunk - 1) / c.chunk, p->len - 1, n);
        ser_log(s);
        return 1;
    }
    memset(out, 0, sizeof out);                  /* bytes short of the length are the NULs the last chunk's padding lost */
    memcpy(out, p->data + 1, (size_t)(p->len - 1 < n ? p->len - 1 : n));
    if (sf_bool("serial.ack") && (p->dst == me || (p->dst == 15 && p->src == css_peer))) {   /* an ad hoc pair: 15 is us */
        pc_owed_dst = p->src; pc_owed_seq = p->seq;
        pc_owed_at = mono_s() + (me % 16) * sf_num("general.ack_stagger_s");   /* Csma.ack_delay: ids never answer together */
        pc_owed_t = pc_owed_at + PC_ACK_HOLD_FRAMES * pc_air_s(c.chunk);
    }
    if (p->src == pc_last_src && p->seq == pc_last_seq) {
        pc_dups++;
        sprintf(s, "port: rx duplicate seq=%d dropped", p->seq); ser_log(s);
        return 1;
    }
    pc_last_src = p->src; pc_last_seq = p->seq;
    if (n > 0) udp_deliver((const char *)out, n);
    return 1;
}

/* The TEXT outbox (the Qt app's engine/outbox.py): messages go to the link in order.  One refused for now waits at
   the head and is tried again every poll until the link takes it; one refused for good is answered ERR.  Every step is
   logged.  Stopping the modem, closing audio or RESTART discards what is waiting, with a log line. */
#define OB_MAX 32
static unsigned char *ob_d[OB_MAX];
static int ob_len[OB_MAX], ob_head, ob_cnt;
static char ob_last[240];

static void ob_pop(void)
{
    free(ob_d[ob_head]); ob_d[ob_head] = 0;
    ob_head = (ob_head + 1) % OB_MAX; ob_cnt--;
}

static void ob_discard(const char *why)
{
    char s[200];
    if (!ob_cnt) return;
    sprintf(s, "outbox: %d queued message(s) discarded, %.120s", ob_cnt, why);
    while (ob_cnt) ob_pop();
    logf1(s);
}

/* one TEXT: 0 with the OK detail in reply, -1 with the ERR reason in reply */
static int ob_submit(const char *m, int n, char *reply, int rlen)
{
    char s[400];
    int k, r;
    if (!live) { do_sendn(m, n); sprintf(reply, "%.*s", rlen - 1, status); return 0; }   /* offline demo */
    if (!ob_cnt) {
        r = live_try(m, n);
        if (r == LS_SENT) { sprintf(reply, "%.*s", rlen - 1, status); return 0; }
        if (r == LS_REFUSED) {
            sprintf(s, "TEXT refused: %.230s", ls_why); logf1(s);
            sprintf(reply, "%.*s", rlen - 1, ls_why); return -1;
        }
    } else sprintf(ls_why, "%d message(s) ahead of it", ob_cnt);
    if (ob_cnt == OB_MAX) {
        sprintf(s, "outbox full: %d messages waiting", OB_MAX);
        sprintf(reply, "%.*s", rlen - 1, s);
        sprintf(s, "TEXT refused: outbox full, %d messages waiting", OB_MAX); logf1(s);
        return -1;
    }
    k = (ob_head + ob_cnt) % OB_MAX;
    ob_d[k] = (unsigned char *)malloc((size_t)(n > 0 ? n : 1));
    if (!ob_d[k]) { sprintf(reply, "%.*s", rlen - 1, "out of memory"); logf1("TEXT refused: out of memory"); return -1; }
    memcpy(ob_d[k], m, (size_t)n); ob_len[k] = n; ob_cnt++;
    if (ob_cnt == 1) sprintf(ob_last, "%.230s", ls_why);
    sprintf(s, "queued %d B: %.200s (%d waiting)", n, ls_why, ob_cnt);
    sprintf(reply, "%.*s", rlen - 1, s);
    sprintf(s, "outbox: queued %d B: %.200s (%d waiting)", n, ls_why, ob_cnt); logf1(s);
    return 0;
}

static void ob_poll(void)
{
    char s[400];
    int r, n;
    if (!ob_cnt) return;
    if (!live || !power) { ob_discard("the modem stopped"); return; }
    n = ob_len[ob_head];
    r = live_try((const char *)ob_d[ob_head], n);
    if (r == LS_WAIT) {
        if (strcmp(ls_why, ob_last)) { sprintf(ob_last, "%.230s", ls_why); sprintf(s, "outbox: %d B still waiting: %.200s", n, ls_why); logf1(s); }
        return;
    }
    if (r == LS_SENT) sprintf(s, "outbox: %d B handed to the link (%d still waiting)", n, ob_cnt - 1);
    else sprintf(s, "outbox: %d B discarded: %.200s", n, ls_why);
    ob_pop();
    ob_last[0] = 0;
    logf1(s);
}

/* I/O type -> the (rx, tx) addresses Open audio uses (the Qt app's iotype.resolve) */
static const char *sv(const char *key, const char *dflt)
{
    int i = sf_find(key);
    return i >= 0 && setv[i][0] ? setv[i] : dflt;
}

static void sf_put(const char *key, const char *v)
{
    int i = sf_find(key);
    if (i >= 0) { strncpy(setv[i], v, SETLEN - 1); setv[i][SETLEN - 1] = 0; }
}

/* An old Dock device of gnuradio or libsdr: moved onto the first radio that is off, as that radio with the main link
   role, the old output.* fields copied; the dock goes back to sound cards. */
static void dock_migrate(void)
{
    const char *t = sv("output.io_type", "audio");
    char k[64], s[300];
    int r;
    if (strcmp(t, "gnuradio") && strcmp(t, "libsdr")) return;
    for (r = 1; r <= DS_SLOTS; r++) {
        sprintf(k, "radio.r%d_on", r);
        if (!sf_bool(k)) break;
    }
    if (r > DS_SLOTS) {
        sprintf(s, "I/O: the dock's %s moved to Settings > I/O > Radios, and every radio is in use: set one by hand", t);
        logf1(s); sf_put("output.io_type", "audio"); return;
    }
#define RP(f, val) do { sprintf(k, "radio.r%d_%s", r, f); sf_put(k, val); } while (0)
    RP("on", "True"); RP("role", "modem");
    if (!strcmp(t, "gnuradio")) {
        int remote = !strcmp(sv("output.location", "local"), "remote");
        RP("type", "gnuradio"); RP("gr_signal", "audio"); RP("gr_medium", remote ? "connect" : "start");
        RP("gr_format", sv("output.gr_format", "cf32")); RP("host", sv("output.host", "127.0.0.1"));
        RP("port", sv("output.port", "5601")); RP("gr_nodes", sv("output.gr_nodes", "2"));
        RP("gr_base_port", sv("output.gr_base_port", "5601")); RP("gr_node", sv("output.gr_node", "0"));
        RP("gr_noise_amp", sv("output.gr_noise_amp", "0"));
    } else {
        RP("type", "rtlsdr"); RP("rx_mhz", sv("output.sdr_freq_mhz", "100")); RP("gain_db", sv("output.sdr_gain_db", "8.7"));
        RP("rtl_ppm", sv("output.sdr_ppm", "0")); RP("rtl_index", sv("output.sdr_device", "0"));
    }
#undef RP
    sf_put("output.io_type", "audio");
    sprintf(s, "I/O: the dock's %s is now Radio %d with the main link role, Settings > I/O > Radios", t, r);
    logf1(s);
}

static void iot_from_setting(void)
{
    dock_migrate();
    iotsel = !strcmp(sv("output.io_type", "audio"), "loopback") ? 0 : 1;
}

static int io_resolve_dock(char *rx, char *tx, char *err, int errlen)
{
    (void)err; (void)errlen;
    if (iotsel == 0) { strcpy(rx, "loop:"); strcpy(tx, "loop:-60"); return 0; }
    strcpy(rx, dev_rx); strcpy(tx, dev_tx);
    return 0;
}

/* a GNU Radio radio of use set to start the medium: started here, or the one already running shared */
static int ds_medium(int use, char *err, int errlen)
{
    char fmt[16], a[220];
    int d, nodes, base, node;
    double noise;
    for (d = 0; d < 2; d++)
        if (ds_gr_medium(use, d, &nodes, &base, &node, &noise, fmt, (int)sizeof fmt))
            return aio_gr_local(nodes, base, eng.fs, fmt, noise, node, a, (int)sizeof a, err, errlen);
    return 0;
}

/* the modem's devices: an Input or Output slot used for the modem, or the main link's radio, wins over the I/O dock
   for its direction.  rx and tx hold 220 characters.  io_said: log which slot won, once an open. */
static int io_said = 1;
static int io_resolve(char *rx, char *tx, char *err, int errlen)
{
    char a[2][220], w[2][40], e[300], s[600];
    int r[2], d;
    ds_ready();
    for (d = 0; d < 2; d++) {
        r[d] = ds_addr(DS_MODEM, d, a[d], sizeof a[d], w[d], sizeof w[d], e, sizeof e);
        if (r[d] < 0) { sprintf(err, "%.*s", errlen - 1, e); return -1; }
    }
    if (ds_medium(DS_MODEM, err, errlen) != 0) return -1;
    if (!(r[0] && r[1]) && io_resolve_dock(rx, tx, err, errlen) != 0) return -1;
    for (d = 0; d < 2; d++)
        if (r[d]) {
            strcpy(d ? tx : rx, a[d]);
            if (!io_said) { sprintf(s, "I/O: modem %s from %s: %.200s", d ? "transmits" : "receives", w[d], a[d]); logf1(s); }
        }
    io_said = 1;
    return 0;
}

static int gui_audio_open(void)
{
    char rx[220], tx[220], err[300];
    io_said = 0;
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
typedef struct { int fd, n, events, wait_tx; char in[2 * SEND_MAX + 64], peer[64]; } tcpcli;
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

/* RX of one received message: EVENTS 1 clients get raw_line, RX <bytes>; EVENTS 2 clients get RXHEX <hex>, binary safe */
static void ctl_events_rx(const char *raw_line, const char *p, int n)
{
    static char hx[2 * SEND_MAX + 8];
    int i, k;
    strcpy(hx, "RXHEX ");
    for (k = 0, i = 6; k < n && k < SEND_MAX; k++, i += 2) sprintf(hx + i, "%02x", (unsigned char)p[k]);
    for (i = 0; i < NCLI; i++) {
        const char *l = cli[i].events == 2 ? hx : raw_line;
        if (cli[i].fd >= 0 && cli[i].events) { send_text(cli[i].fd, l, (long)strlen(l)); send_text(cli[i].fd, "\n", 1); }
    }
}

/* a link send finished: EVENTS 2 clients get TXDONE, delivered and ACKed, or TXFAIL */
static void ctl_events_sent(int ok)
{
    int i;
    if (ser_tty && ser_tty_sends > 0) { ser_tty_sends--; ser_line_out(ok ? "-- delivered" : "-- not delivered: no ACK after the retries"); }
    for (i = 0; i < NCLI; i++)
        if (cli[i].fd >= 0 && cli[i].events == 2) send_text(cli[i].fd, ok ? "TXDONE\n" : "TXFAIL\n", 7);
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

static void ctl_txdone(int ok)
{
    int i;
    const char *r = ok ? "OK TXDONE" : "ERR TXFAIL";
    char b[16];
    sprintf(b, "%s\n", r);
    if (ser_wait_tx) { ser_wait_tx = 0; ser_line_out(r); }
    for (i = 0; i < NCLI; i++) if (cli[i].fd >= 0 && cli[i].wait_tx) { cli[i].wait_tx = 0; send_text(cli[i].fd, b, (int)strlen(b)); }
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
            static char line[2 * SEND_MAX + 64];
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
    long n, got, i, wl, o, first;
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
    first = aio_rx_total() - n;                 /* by index: blocks arriving while it encodes do not move first_index */
    if (first < 0) { n += first; first = 0; }
    if (n > (long)(aio_history_s() * aio_rate())) { first += n - (long)(aio_history_s() * aio_rate()); n = (long)(aio_history_s() * aio_rate()); }
    got = n > 0 ? aio_history_at(first, n, x) : 0;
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
    sprintf(s, "capture.first_index=%ld", first); co(s);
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
        if (rng_who == -2) { char l[200]; sprintf(l, "Range    %.180s", p); db_note(l); }
        if (!strncmp(p, "range.rtt_s=", 12) || !strncmp(p, "range.turnaround_s=", 19) || !strncmp(p, "range.error=", 12))
            sprintf(rng_last, "%.150s", p + 6);
    }
    if (rng_who != -2) rng_line(rng_who, "OK");
    logf1(rng_last[0] ? rng_last : "ranging finished");
    rng_who = -3;
}

#define RANGE_USAGE "RANGE RESPOND [secs] | INIT [secs] | SOLVE rtt=<s> turn=<s> [ppm=] [temp=C] [speed=m/s] [bias=m]  [band=lo-hi] [sym=0.3] " \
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
        double rtt = -1e9, turn = -1e9, d, temp, speed;
        int has_speed = 0;
        for (k = 0; k < nk; k++) {
            if (!strcmp(kv[k][0], "rtt")) rtt = atof(kv[k][1]);
            else if (!strcmp(kv[k][0], "turn")) turn = atof(kv[k][1]);
            else if (!strcmp(kv[k][0], "speed")) has_speed = 1;
            else if (strcmp(kv[k][0], "ppm") && strcmp(kv[k][0], "temp") && strcmp(kv[k][0], "bias")) { out("ERR " RANGE_USAGE); return 0; }
        }
        if (rtt < -1e8 || turn < -1e8) { out("ERR rtt= and turn= are required  (" RANGE_USAGE ")"); return 0; }
        temp = KV("temp", sf_num("css.range_temp_c"));
        speed = has_speed ? KV("speed", 0.0) : rng_speed(temp);
        if (speed <= 0.0) { out("ERR temperature is below absolute zero"); return 0; }
        d = rng_distance(rtt, turn, speed, KV("ppm", 0.0), KV("bias", 0.0));
        sprintf(o, "range.distance_m=%.3f", d); out(o);
        sprintf(o, "range.flight_ms=%.3f", (rtt - turn) / 2.0 * 1000.0); out(o);
        sprintf(o, "range.speed_m_s=%.2f", speed); out(o);
        if (has_speed) out("range.temp_c=-"); else { sprintf(o, "range.temp_c=%g", temp); out(o); }
        if (d < 0) out("range.error=negative distance: a burst was mis-timed (check self_db / peer_db)");
        out("OK");
        return 0;
    }
    if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
    if (power) { out("ERR modem is on (POWER OFF first: the link would transmit over the burst)"); return 0; }
    if (!strcmp(aio_tx_addr(), "none")) { out("ERR no TX device open"); return 0; }
    if (rng_busy()) { out("ERR ranging already running"); return 0; }
    if (cal_busy()) { out("ERR calibration is running"); return 0; }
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

/* ---- CALIBRATE: the acoustic channel (calib.c, the Qt app's engine/calibrate.py), answered when it finishes ----
   NOISE records the floor; SEND plays the probe; SELF records 1.5 s of floor, plays the probe into its own mic and keeps
   1 s of ring-out; LISTEN records and finds a peer's probe.  Recording counts RX samples from the start, as the Qt
   control host sleeps and then takes the pipe's history. */
#define CAL_USAGE "CALIBRATE NOISE [secs] | SELF | LISTEN [secs] | SEND  [band=lo-hi] [css=lo-hi]  (modem off; two " \
                  "hosts: LISTEN on the receiver, then SEND on the sender 1-5 s later, both with the same band= css=)" \
                  " | " VOL_USAGE " | LINK [rounds= gap= frames= nfft=]"
enum { CS_IDLE, CS_NOISE, CS_LISTEN, CS_SEND, CS_SELF_FLOOR, CS_SELF_PLAY, CS_SELF_RING, CS_VOL_SET, CS_VOL_IDLE, CS_VOL_PLAY, CS_LINK,
       CS_LP_SEND, CS_LP_LISTEN };
static int cal_st = CS_IDLE, cal_who = -3;
static int st_lvl_on;                            /* Help > Calibrate's Level started this CALIBRATE SELF */
static char st_lvl_rows[2048];                   /* its rows, or cal.ok=no and the reason */
static cal_probe cal_p;
static long cal_from, cal_need;                  /* recording: RX index it starts at, samples it wants */
static double cal_until;                         /* wall-clock deadline of the current stage */
static float *cal_floor;
static long cal_nfloor;

static int cal_busy(void) { return cal_st != CS_IDLE; }
static void lc_service(void);

/* CALIBRATE VOLUME, volcal.c driven as the Qt control host's _cal_volume: the OS output volume from quiet to loud with the
   digital level held; per step the volume is set, 0.3 s for the OS ramp, VC_IDLE_S of silence recorded, the burst
   played and recorded until 1.5 s after it.  The volume found before is put back afterwards, or the recommended one
   with apply=1, also when the sweep fails. */
#define VOL_USAGE "CALIBRATE VOLUME [from=0.2] [to=1.0] [steps=9] [level=-6] [band=lo-hi] [apply=0|1] [stop=1|0]  " \
                  "sweep the OS output volume with the digital level held at level= dBFS peak; recommends the system " \
                  "volume (modem off; restores the volume after unless apply=1)"
static vc_burst vc_b;
static vc_step vc_steps[VC_MAX_STEPS];
static double vc_grid[VC_MAX_STEPS], vc_level, vc_cur_vol, vc_cur_db;
static int vc_count, vc_i, vc_n, vc_apply, vc_stop, vc_cur_have_db, vc_on;
static char vc_vol0[32], vc_mute0[16];
static float *vc_idle;
static long vc_nidle, vc_i0;

/* the output side's volume rows: 0 ok, the volume read back; -1 not settable or failed, why says why */
static int vc_mix(const char *op, const char *val, double *vol, int *have_db, double *vdb, char *mute, char *why, int whylen)
{
    char buf[4096], *p, *nl;
    int got = 0;
    if (aio_mixer(op, "out", val, buf, sizeof buf, why, whylen) != 0) return -1;
    *have_db = 0;
    if (mute) mute[0] = 0;
    for (p = buf; *p; p = nl ? nl + 1 : p + strlen(p)) {
        nl = strchr(p, '\n');
        if (nl) *nl = 0;
        if (!strncmp(p, "audio.host.out.volume=", 22) && p[22] >= '0' && p[22] <= '9') { *vol = atof(p + 22); got = 1; }
        else if (!strncmp(p, "audio.host.out.volume_db=", 25)) { *vdb = atof(p + 25); *have_db = 1; }
        else if (mute && !strncmp(p, "audio.host.out.mute=", 20)) sprintf(mute, "%.10s", p + 20);
        if (!nl) break;
    }
    if (!got) { sprintf(why, "%.*s", whylen - 1, "output volume is not settable here; use CALIBRATE SELF at the current volume instead"); return -1; }
    return 0;
}

static void vc_cleanup(double target)            /* target < 0: put the volume found before back */
{
    double v, d;
    int hd;
    char why[200], val[32];
    if (!vc_on) return;
    if (target >= 0.0) sprintf(val, "%.3f", target); else sprintf(val, "%.10s", vc_vol0);
    vc_mix("SET", val, &v, &hd, &d, 0, why, sizeof why);
    if (target < 0.0 && vc_mute0[0]) { char rows[1024]; aio_mixer("MUTE", "out", vc_mute0, rows, sizeof rows, why, sizeof why); }
    vc_free_burst(&vc_b); free(vc_idle); vc_idle = 0; vc_on = 0;
}

static int vc_set_next(double now, char *why, int whylen)
{
    char val[32];
    sprintf(val, "%.3f", vc_grid[vc_i]);
    if (vc_mix("SET", val, &vc_cur_vol, &vc_cur_have_db, &vc_cur_db, 0, why, whylen) != 0) {
        char e[300]; sprintf(e, "setting the output volume to %.2f failed: %.200s", vc_grid[vc_i], why); sprintf(why, "%.*s", whylen - 1, e);
        return -1;
    }
    { char rows[1024], e[200]; aio_mixer("MUTE", "out", "off", rows, sizeof rows, e, sizeof e); }
    cal_until = now + 0.3;                       /* the OS volume ramp */
    cal_st = CS_VOL_SET;
    return 0;
}

static void cal_finish(const char *rows)
{
    char line[600];
    const char *p = rows, *nl;
    int n0;
    if (st_lvl_on) {
        static const char *const SHOW[] = { "cal.best_tx_peak_dbfs=", "cal.best_tx_reason=", "cal.ofdm_amplitude=", "cal.css_amplitude=",
                                            "cal.clock_ppm=", "cal.floor_rms_dbfs=", "cal.in_gain_change_db=", "cal.agc=", "cal.verdict=", "cal.error=", 0 };
        int j;
        sprintf(st_lvl_rows, "%.2040s", rows); st_lvl_on = 0;
        for (j = 0; SHOW[j]; j++)
            if ((p = strstr(rows, SHOW[j])) != 0) {
                n0 = (int)strcspn(p, "\n"); sprintf(line, "Level    %.*s", n0 > 180 ? 180 : n0, p); db_note(line);
            }
        p = rows;
    }
    while (*p) {
        int n;
        nl = strchr(p, '\n');
        n = nl ? (int)(nl - p) : (int)strlen(p);
        sprintf(line, "%.*s", n > 590 ? 590 : n, p);
        rng_line(cal_who, line);
        if (!strncmp(line, "cal.verdict=", 12) || !strncmp(line, "cal.error=", 10) || !strncmp(line, "cal.sent_s=", 11)) {
            char s[640]; sprintf(s, "calibrate: %.600s", line + 4); logf1(s);
        }
        p = nl ? nl + 1 : p + n;
    }
    if (cal_who != -2) rng_line(cal_who, "OK");
    cal_free_probe(&cal_p);
    free(cal_floor); cal_floor = 0; cal_nfloor = 0;
    cal_st = CS_IDLE; cal_who = -3;
}

static void cal_fail(const char *why)
{
    char s[400];
    vc_cleanup(-1.0);
    sprintf(s, "ERR %.380s", why);
    if (st_lvl_on) { sprintf(st_lvl_rows, "cal.ok=no\ncal.error=%.380s\n", why); st_lvl_on = 0; db_note(s); }
    rng_line(cal_who, s);
    logf1(s + 4);
    cal_free_probe(&cal_p);
    free(cal_floor); cal_floor = 0; cal_nfloor = 0;
    cal_st = CS_IDLE; cal_who = -3;
}

static float *cal_take(long from, long n, long *got)
{
    float *x = (float *)malloc(sizeof(float) * (size_t)(n > 0 ? n : 1));
    *got = x ? aio_history_at(from, n, x) : 0;
    return x;
}

static void cal_record(long secs_n, double now)  /* start recording secs_n samples from now on */
{
    cal_from = aio_rx_total(); cal_need = secs_n;
    cal_until = now + (double)secs_n / aio_rate() + 5.0;
}

static int cal_play(void)
{
    float *c = (float *)malloc(sizeof(float) * (size_t)cal_p.n);
    if (!c) return -1;
    memcpy(c, cal_p.sig, sizeof(float) * (size_t)cal_p.n);
    tx_queue(c, cal_p.n);
    cal_until = mono_s() + (double)cal_p.n / aio_rate() + 10.0;
    return 0;
}

static void vc_finish(void)
{
    static char rows[16384];
    char line[600], buf[4096], why[200], *p, *nl;
    double rec = -1.0, target;
    int len = vc_analyse(vc_steps, vc_n, vc_level, rows, (int)sizeof rows - 200, &rec);
    target = vc_apply && rec >= 0.0 ? rec : -1.0;
    vc_cleanup(target);
    if (target >= 0.0) len += sprintf(rows + len, "vol.applied=%.2f\n", target);
    else len += sprintf(rows + len, "vol.applied=no (restored %.20s)\n", vc_vol0);
    for (p = rows; *p; p = nl ? nl + 1 : p + strlen(p)) {
        nl = strchr(p, '\n');
        sprintf(line, "%.*s", nl ? (int)(nl - p) > 590 ? 590 : (int)(nl - p) : 590, p);
        rng_line(cal_who, line);
        if (!strncmp(line, "vol.verdict=", 12) || !strncmp(line, "vol.rec_volume=", 15) || !strncmp(line, "vol.error=", 10) ||
            !strncmp(line, "vol.applied=", 12)) { char s[640]; sprintf(s, "calibrate volume: %.600s", line + 4); logf1(s); }
        if (!nl) break;
    }
    if (live && aio_mixer("GET", "", "", buf, sizeof buf, why, sizeof why) == 0)     /* _mixer_rows_kv */
        for (p = buf; *p; p = nl ? nl + 1 : p + strlen(p)) {
            nl = strchr(p, '\n');
            sprintf(line, "%.*s", nl ? (int)(nl - p) > 590 ? 590 : (int)(nl - p) : 590, p);
            if (line[0]) rng_line(cal_who, line);
            if (!nl) break;
        }
    if (cal_who != -2) rng_line(cal_who, "OK");
    cal_st = CS_IDLE; cal_who = -3;
}

/* LINEPROBE, the Qt control host's _lineprobe / _linesweep over engine/lineprobe.py and linesweep.py: lineprobe.c and
   linesweep.c build the same comb and the same burst from the same arguments, so either app can send to the other.
   SEND plays and answers once the TX has drained; LISTEN records secs and answers with the analysis; PLAN answers at
   once.  The modem must be off. */
/* the usage text as Qt words it, in pieces under the C90 509-character string limit */
static const char *LP_USAGE[] = {
    "LINEPROBE PLAN | SEND | LISTEN  [lo=Hz] [hi=Hz] [spacing=150] [m=2] [rates=44100,48000] ",
    "[omit_every=8] [secs=] [peak=0.5]  the stage-3 multi-tone comb (engine/lineprobe.py): SEND plays ",
    "secs (default 4) of it, LISTEN records secs (default 10), finds the comb and reports per-tone ",
    "level / SNR / phase, gap and empty-slot noise, clock ppm and timing jitter (modem off; same comb ",
    "args on both hosts; lo/hi default to the OFDM band) | LINEPROBE SWEEP SEND|LISTEN|PLAN [lo=] [hi=] ",
    "[peak=0.5] [tones=12] [secs=]  stages 0-2 (engine/linesweep.py): quiet floor, single tones, level ",
    "steps, tone pairs, far pair between two sync chirps (~14 s); LISTEN (default 25 s) reports per-tone ",
    "gain / SNR / PM / THD / IMD3 and ls.finding.* lines: clock, floor/spurs, band edge, tilt + EQ ",
    "curve, noise mechanism, nonlinearity, timing jitter, codec noise, dropouts", 0 };
static void lp_usage_err(void (*out)(const char *))
{
    char b[1000];
    int i;
    strcpy(b, "ERR ");
    for (i = 0; LP_USAGE[i]; i++) strcat(b, LP_USAGE[i]);
    out(b);
}
static lp_plan lp_pl;
static ls_seq lp_sq;
static int lp_sweep;
static double lp_peak;

static void lp_service(int st)
{
    static char rows[65536];
    long got, n, i;
    int fs = aio_rate();
    double *d;
    float *x;
    if (st == CS_LP_SEND) {
        if (tx_busy()) { if (mono_s() > cal_until) cal_fail("TX did not drain"); return; }
        if (lp_sweep) { char ds[300]; ls_describe(&lp_sq, ds); sprintf(rows, "ls.sent_s=%.2f\nls.plan=%s\n", (double)ls_len(&lp_sq, fs) / fs, ds); }
        else { char ds[600]; lp_describe(&lp_pl, ds); sprintf(rows, "lp.sent_s=%.2f\nlp.peak=%g\nlp.plan=%s\n", (double)cal_need / fs, lp_peak, ds); }
        cal_finish(rows);
        return;
    }
    if (aio_rx_total() - cal_from < cal_need) {
        if (mono_s() > cal_until) cal_fail("the input delivered no audio (recording timed out)");
        return;
    }
    x = cal_take(cal_from, cal_need, &got);
    d = (double *)malloc(sizeof(double) * (size_t)(got > 0 ? got : 1));
    if (!x || !d) { free(x); free(d); cal_fail("out of memory"); return; }
    for (i = 0; i < got; i++) d[i] = x[i];
    free(x);
    if (lp_sweep) ls_analyze_rows(&lp_sq, d, got, fs, rows, (int)sizeof rows);
    else {
        long a, b;
        char err[300];
        if (lp_steady_span(&lp_pl, d, got, fs, 0.25, &a, &b, err, (int)sizeof err) != 0)
            sprintf(rows, "lp.ok=no\nlp.error=%.250s  (same comb args on both hosts? SEND within secs?)\n", err);
        else {
            n = sprintf(rows, "lp.ok=yes\nlp.span_s=%.2f-%.2f\n", (double)a / fs, (double)b / fs);
            if (lp_analyze_rows(&lp_pl, d + a, b - a, fs, "lp", rows + n, (int)sizeof rows - (int)n, err, (int)sizeof err) != 0)
                sprintf(rows, "lp.ok=no\nlp.error=%.250s  (same comb args on both hosts? SEND within secs?)\n", err);
        }
    }
    free(d);
    {
        const char *ok = strstr(rows, lp_sweep ? "ls.ok=" : "lp.ok="), *er = strstr(rows, lp_sweep ? "ls.error=" : "lp.error=");
        char s[400];
        sprintf(s, "lineprobe %s: %.20s%s%.300s", lp_sweep ? "sweep listen" : "listen", ok ? ok + 6 : "?", er ? ", " : "", er ? er : "");
        if (strchr(s, '\n')) *strchr(s + 20, '\n') = 0;
        logf1(s);
    }
    cal_finish(rows);
}

/* who: as rng_who.  1 when the answer comes later, 0 when given here */
static int cmd_lineprobe(const char *rest, int who, void (*out)(const char *))
{
    char t[300], w[3][32], o[700], err[600];
    double lo = sf_num("ofdm.freq_lo"), hi = sf_num("ofdm.freq_hi"), spacing = 150.0, peak = 0.5, secs = -1.0;
    int nw = 0, m = 2, omit = 8, tones = 12, rates[LP_MAX_RATES], nr = 0, fs = live ? aio_rate() : eng.fs, i, sweep, op;
    char rl[200];
    const char *p = rest;
    strcpy(rl, "44100,48000");
    while (*p) {                                 /* words, and key=value arguments */
        int k = 0;
        char *e;
        while (*p == ' ') p++;
        if (!*p) break;
        while (*p && *p != ' ' && k < 299) t[k++] = *p++;
        t[k] = 0;
        if (!(e = strchr(t, '='))) {
            if (nw == 3) { lp_usage_err(out); return 0; }
            for (k = 0; t[k] && k < 31; k++) w[nw][k] = (char)(t[k] >= 'a' && t[k] <= 'z' ? t[k] - 32 : t[k]);
            w[nw++][k] = 0;
            continue;
        }
        *e++ = 0;
        if (!strcmp(t, "lo")) lo = atof(e);
        else if (!strcmp(t, "hi")) hi = atof(e);
        else if (!strcmp(t, "peak")) peak = atof(e);
        else if (!strcmp(t, "secs")) secs = atof(e);
        else if (!strcmp(t, "spacing")) spacing = atof(e);
        else if (!strcmp(t, "m")) m = atoi(e);
        else if (!strcmp(t, "omit_every")) omit = atoi(e);
        else if (!strcmp(t, "rates")) sprintf(rl, "%.190s", e);
        else if (!strcmp(t, "tones")) tones = atoi(e);
        else { lp_usage_err(out); return 0; }
        if ((!strcmp(t, "spacing") || !strcmp(t, "m") || !strcmp(t, "omit_every") || !strcmp(t, "rates")) && nw && !strcmp(w[0], "SWEEP")) { lp_usage_err(out); return 0; }
        if (!strcmp(t, "tones") && !(nw && !strcmp(w[0], "SWEEP"))) { lp_usage_err(out); return 0; }
    }
    sweep = nw >= 1 && !strcmp(w[0], "SWEEP");
    {
        const char *opw = sweep ? (nw == 2 ? w[1] : "") : (nw == 1 ? w[0] : "");
        op = !strcmp(opw, "PLAN") ? 0 : !strcmp(opw, "SEND") ? 1 : !strcmp(opw, "LISTEN") ? 2 : -1;
    }
    if (op < 0) { lp_usage_err(out); return 0; }
    if (op != 0) {
        if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
        if (power) { out(sweep ? "ERR modem is on (POWER OFF first: the link would transmit over the sweep)"
                               : "ERR modem is on (POWER OFF first: the link would transmit over the comb)"); return 0; }
        if (cal_busy()) { out("ERR calibration already running"); return 0; }
        if (rng_busy()) { out("ERR ranging is running"); return 0; }
    }
    if (sweep) {
        if (ls_plan_sweep(lo, hi, peak, tones, &lp_sq, err, (int)sizeof err) != 0) { sprintf(o, "ERR %.300s  (LINEPROBE SWEEP: see HELP)", err); out(o); return 0; }
        if (secs < 0) secs = 25.0;
        if (op == 0) {
            static char rows[8192];
            char *q = rows, *nl;
            ls_plan_rows(&lp_sq, rows, (int)sizeof rows);
            while ((nl = strchr(q, '\n')) != 0) { *nl = 0; out(q); q = nl + 1; }
            out("OK");
            return 0;
        }
    } else {
        char *q = rl, *e;
        rates[nr++] = fs;
        while (*q && nr < LP_MAX_RATES) {        /* sorted({fs, *rates}) */
            long v = strtol(q, &e, 10);
            int dup = 0;
            if (e == q) { lp_usage_err(out); return 0; }
            for (i = 0; i < nr; i++) if (rates[i] == v) dup = 1;
            if (!dup) rates[nr++] = (int)v;
            q = *e == ',' ? e + 1 : e;
        }
        for (i = 1; i < nr; i++) { int v = rates[i], j = i; while (j > 0 && rates[j - 1] > v) { rates[j] = rates[j - 1]; j--; } rates[j] = v; }
        if (lp_plan_comb(lo, hi, rates, nr, spacing, m, omit, 2, &lp_pl, err, (int)sizeof err) != 0) {
            sprintf(o, "ERR %.400s  (LINEPROBE: see HELP)", err); out(o); return 0;
        }
        if (secs < 0) secs = op == 1 ? 4.0 : 10.0;
        if (!(peak >= 0.01 && peak <= 1.0 && secs >= 0.5 && secs <= 29.0)) { out("ERR peak 0.01..1, secs 0.5..29"); return 0; }
        if (op == 0) {
            static char rows[16384];
            char *q2 = rows, *nl;
            lp_plan_rows(&lp_pl, rows, (int)sizeof rows);
            while ((nl = strchr(q2, '\n')) != 0) { *nl = 0; out(q2); q2 = nl + 1; }
            out("OK");
            return 0;
        }
    }
    lp_sweep = sweep; lp_peak = peak;
    if (op == 1) {
        long N, L = (long)lp_pl.window_periods * lp_period(&lp_pl, fs), nper, ramp, k;
        double *d;
        float *c;
        if (sweep) N = ls_len(&lp_sq, fs);
        else { nper = (long)(secs * fs) / L; if (nper < 3) nper = 3; N = nper * lp_pl.window_periods * lp_period(&lp_pl, fs); }
        d = (double *)malloc(sizeof(double) * (size_t)N); c = (float *)malloc(sizeof(float) * (size_t)N);
        if (!d || !c) { free(d); free(c); out("ERR out of memory"); return 0; }
        if (sweep) ls_synth(&lp_sq, fs, d);
        else {
            lp_synth(&lp_pl, fs, N / lp_period(&lp_pl, fs), peak, d);
            ramp = (long)(0.01 * fs) < N / 4 ? (long)(0.01 * fs) : N / 4;   /* 10 ms fades: no click for an FM limiter */
            for (k = 0; k < ramp; k++) { double g = ramp > 1 ? (double)k / (ramp - 1) : 1.0; d[k] *= g; d[N - 1 - k] *= g; }
        }
        for (k = 0; k < N; k++) c[k] = (float)d[k];
        free(d);
        cal_who = who; cal_need = N;
        tx_queue(c, N);
        cal_until = mono_s() + (double)N / fs + 10.0;
        cal_st = CS_LP_SEND;
        sprintf(o, "lineprobe %s: %.2f s", sweep ? "sweep send" : "send", (double)N / fs); logf1(o);
        return 1;
    }
    if (sweep && !(ls_dur_s(&lp_sq) + 1.0 <= secs && secs <= 29.0)) { sprintf(o, "ERR secs %.0f..29 for this sweep", ls_dur_s(&lp_sq) + 1); out(o); return 0; }
    cal_who = who;
    cal_record((long)(secs * fs), mono_s());
    cal_st = CS_LP_LISTEN;
    sprintf(o, "lineprobe %s: recording %.1f s", sweep ? "sweep listen" : "listen", secs); logf1(o);
    return 1;
}

static void cal_service(void)
{
    static char rows[16384];
    double now = mono_s();
    long got, n;
    float *x;
    if (cal_st == CS_IDLE) return;
    if (cal_st == CS_LINK) { lc_service(); return; }
    if (!live) { cal_fail("audio closed while calibrating"); return; }
    if (cal_st == CS_LP_SEND || cal_st == CS_LP_LISTEN) { lp_service(cal_st); return; }
    switch (cal_st) {
    case CS_VOL_SET:
        if (now < cal_until) return;
        cal_record((long)(VC_IDLE_S * aio_rate()), now);
        cal_st = CS_VOL_IDLE;
        return;
    case CS_VOL_IDLE:
        if (aio_rx_total() - cal_from < cal_need) {
            if (now > cal_until) cal_fail("the input delivered no audio (recording timed out)");
            return;
        }
        free(vc_idle);
        vc_idle = cal_take(cal_from, cal_need, &vc_nidle);
        x = (float *)malloc(sizeof(float) * (size_t)vc_b.n);
        if (!vc_idle || !x) { free(x); cal_fail("out of memory"); return; }
        memcpy(x, vc_b.sig, sizeof(float) * (size_t)vc_b.n);
        vc_i0 = aio_rx_total();                  /* the next RX sample: the recording starts at the play call */
        tx_queue(x, vc_b.n);
        cal_until = now + (double)vc_b.n / aio_rate() + 10.0;
        cal_st = CS_VOL_PLAY;
        return;
    case CS_VOL_PLAY:
        if (tx_busy()) {
            if (now <= cal_until) return;
            cal_fail("TX did not drain"); return;
        }
        if (aio_rx_total() < vc_i0 + vc_b.n + (long)(1.5 * aio_rate())) {
            /* drained means handed to the sink, not played: the device buffer still holds some; up to 6 s more */
            if (cal_until > now + 6.0) cal_until = now + 6.0;
            if (now <= cal_until) return;
        }
        n = aio_rx_total() - vc_i0;
        x = cal_take(vc_i0, n, &got);
        if (!x) { cal_fail("out of memory"); return; }
        vc_measure_step(&vc_b, x, got, vc_idle, vc_nidle, vc_cur_vol, vc_cur_have_db, vc_cur_db, &vc_steps[vc_n]);
        free(x);
        {
            vc_step *st = &vc_steps[vc_n];
            char s[300];
            if (st->heard) sprintf(s, "calibrate volume: %.2f gain %.1f dB  SINAD %.1f dB  THD+N %.1f dB%s", st->volume,
                                   st->gain_db, st->sinad_db, st->thd_db, st->clipped ? "  mic clips" : "");
            else sprintf(s, "calibrate volume: %.2f not heard (%.200s)", st->volume, st->error);
            logf1(s);
        }
        vc_n++;
        if ((vc_stop && vc_past_knee(vc_steps, vc_n)) || ++vc_i >= vc_count) { vc_finish(); return; }
        {
            char why[300];
            if (vc_set_next(now, why, sizeof why) != 0) cal_fail(why);
        }
        return;
    case CS_NOISE: case CS_LISTEN: case CS_SELF_FLOOR:
        if (aio_rx_total() - cal_from < cal_need) {
            if (now > cal_until) cal_fail("the input delivered no audio (recording timed out)");
            return;
        }
        x = cal_take(cal_from, cal_need, &got);
        if (!x) { cal_fail("out of memory"); return; }
        if (cal_st == CS_NOISE) cal_noise_rows(&cal_p, x, got, rows, sizeof rows);
        else if (cal_st == CS_SELF_FLOOR) {
            cal_floor = x; cal_nfloor = got;
            if (cal_play() != 0) { cal_fail("out of memory"); return; }
            cal_st = CS_SELF_PLAY;
            return;
        } else {
            long a, b;
            char why[300];
            if (cal_split_floor(&cal_p, x, got, &a, &b, why, sizeof why) != 0) {
                int nl = sprintf(rows, "cal.ok=no\ncal.error=%.290s", why);
                if (strstr(why, "not found")) sprintf(rows + nl, "  (same band= / css= on both hosts?)");
                strcat(rows, "\n");
            } else
                cal_analyse(&cal_p, x, got, x + a, b - a, (int)sf_num("ofdm.n_fft"), sf_num("ofdm.cp_ratio"), rows, sizeof rows);
        }
        free(x);
        cal_finish(rows);
        return;
    case CS_SEND: case CS_SELF_PLAY:
        if (tx_busy()) {
            if (now <= cal_until) return;
            if (cal_st == CS_SEND) { cal_fail("TX did not drain"); return; }
        }
        if (cal_st == CS_SEND) {
            sprintf(rows, "cal.sent_s=%.2f\ncal.band_hz=%g-%g\ncal.css_band_hz=%g-%g\n", (double)cal_p.n / cal_p.fs,
                    cal_p.band[0], cal_p.band[1], cal_p.css_band[0], cal_p.css_band[1]);
            cal_finish(rows);
            return;
        }
        cal_until = now + 1.0;                    /* the room's ring-out */
        cal_st = CS_SELF_RING;
        return;
    case CS_SELF_RING:
        if (now < cal_until) return;
        n = (long)(((double)cal_p.n / cal_p.fs + 2.5) * cal_p.fs);
        x = cal_take(aio_rx_total() - n, n, &got);
        if (!x) { cal_fail("out of memory"); return; }
        cal_analyse(&cal_p, x, got, cal_floor, cal_nfloor, (int)sf_num("ofdm.n_fft"), sf_num("ofdm.cp_ratio"), rows, sizeof rows);
        free(x);
        cal_finish(rows);
        return;
    }
}

static int cal_band_arg(const char *v, double *lo, double *hi, void (*out)(const char *))
{
    char o[200], t;
    if (sscanf(v, "%lf-%lf%c", lo, hi, &t) != 2) { sprintf(o, "ERR bad band '%.60s' (lo-hi in Hz, e.g. 400-9000)", v); out(o); return -1; }
    if (!(50.0 <= *lo && *lo < *hi && *hi <= 24000.0)) { sprintf(o, "ERR bad band '%.60s'", v); out(o); return -1; }
    return 0;
}

static int cmd_cal_volume(const char *rest, int who, void (*out)(const char *))
{
    double lo = 0.2, hi = 1.0, level = VC_LEVEL_DB, band[2], d, d_db;
    int n = 9, hd;
    char t[300], why[300], o[300];
    const char *p = rest;
    band[0] = sf_num("ofdm.freq_lo"); band[1] = sf_num("ofdm.freq_hi");
    vc_apply = 0; vc_stop = 1;
    while (*p) {
        int k = 0;
        char *e;
        while (*p == ' ') p++;
        if (!*p) break;
        while (*p && *p != ' ' && k < 299) t[k++] = *p++;
        t[k] = 0;
        e = strchr(t, '=');
        if (!e) { out("ERR " VOL_USAGE); return 0; }
        *e++ = 0;
        if (!strcmp(t, "band")) { if (cal_band_arg(e, &band[0], &band[1], out) != 0) return 0; }
        else if (!strcmp(t, "from")) lo = atof(e);
        else if (!strcmp(t, "to")) hi = atof(e);
        else if (!strcmp(t, "steps")) n = atoi(e);
        else if (!strcmp(t, "level")) level = atof(e);
        else if (!strcmp(t, "apply")) vc_apply = !strcmp(e, "1") || !strcmp(e, "yes") || !strcmp(e, "on");
        else if (!strcmp(t, "stop")) vc_stop = !strcmp(e, "1") || !strcmp(e, "yes") || !strcmp(e, "on");
        else { out("ERR " VOL_USAGE); return 0; }
    }
    if (!(0.0 <= lo && lo < hi && hi <= 1.0 && 2 <= n && n <= VC_MAX_STEPS && -40.0 <= level && level <= -1.0)) {
        out("ERR from/to 0..1 (from < to), steps 2..21, level -40..-1 dBFS"); return 0;
    }
    if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
    if (power) { out("ERR modem is on (POWER OFF first: the link would transmit over the probe)"); return 0; }
    if (cal_busy()) { out("ERR calibration already running"); return 0; }
    if (rng_busy()) { out("ERR ranging is running"); return 0; }
    if (!strcmp(aio_tx_addr(), "none")) { out("ERR no output device open"); return 0; }
    if (vc_mix("GET", "", &d, &hd, &d_db, vc_mute0, why, sizeof why) != 0) { sprintf(o, "ERR %.280s", why); out(o); return 0; }
    sprintf(vc_vol0, "%.2f", d);
    if (vc_make_burst(&vc_b, aio_rate(), band[0], band[1], level) != 0) { out("ERR cannot build the burst for that band"); return 0; }
    vc_on = 1; vc_level = level; vc_n = 0; vc_i = 0; vc_idle = 0;
    vc_count = vc_volume_grid(lo, hi, n, vc_grid);
    cal_who = who;
    if (vc_set_next(mono_s(), why, sizeof why) != 0) {
        vc_cleanup(-1.0); cal_st = CS_IDLE; cal_who = -3;
        sprintf(o, "ERR %.280s", why); out(o); return 0;
    }
    sprintf(o, "calibrate volume: %d steps %.2f-%.2f at %.0f dBFS, %g-%g Hz, volume now %s", vc_count, lo, hi, level,
            band[0], band[1], vc_vol0);
    logf1(o);
    return 1;
}

/* who: as rng_who.  Returns 1 when the answer comes later (cal_service), 0 when given here. */
/* CALIBRATE LINK, the Qt control host's _cal_link over engine/linkcal.py run_live: rounds real handshakes with the
   peer, each a oneway link with sender both, then frames DATA frames each way and one report frame each way, so both
   hosts end with both directions' figures; per n_fft, gap seconds between rounds; linkcal.c judges and words the
   rows.  The link is hsk itself, fed and polled as the modem's link is, while the modem is off.  The initiator sends
   its frames first and then waits for the peer's frames and report; the responder waits for the initiator's frames,
   sends its own and its report, then waits for the initiator's report. */
#define LINK_USAGE "CALIBRATE LINK [rounds=4] [gap=20] [frames=4] [bytes=64] [nfft=all|512,4096] [role=initiator|" \
                   "responder]  run the modem's real OFDM handshake probe, BAT and DATA frames with the peer rounds " \
                   "times, gap seconds apart, per n_fft, and PASS or FAIL the pair by the worst round, the spread " \
                   "between rounds and the frames decoded (modem off; same arguments and OFDM PHY settings on both hosts)"
enum { LCS_HS, LCS_MINE, LCS_WAIT_PEER, LCS_REPORT, LCS_WAIT_REP, LCS_GAP };
static int lc_st, lc_init, lc_rounds, lc_frames, lc_nbytes, lc_nf[4], lc_nnf, lc_nfi, lc_rnd, lc_sent_i;
static int lc_sending, lc_got_n, lc_rep_have, lc_rep_g, lc_rep_n, lc_rep_round_ok;
static unsigned char lc_got[64];
static double lc_gap, lc_until, lc_t0, lc_air;
static lc_probe lc_rep_p, lc_my_rx;
static lc_result lc_res[4];
static int lc_here[2], lc_rep_nat[2];               /* device native rates: ours, and the peer's last report's */
static char lc_last[240] = "not run";              /* the GUI's line under Calibrate link */

static void lc_deliver(void *u, const unsigned char *d, int n, int seq, double evm)
{
    int r, i, g, m, nat[2];
    lc_probe p;
    (void)u; (void)seq; (void)evm;
    if (lc_frame_parse(d, n, &r, &i)) {
        if (r == lc_rnd && i >= 0 && i < 64 && !lc_got[i]) { lc_got[i] = 1; lc_got_n++; }
    } else if (lc_report_parse(d, n, &r, &g, &m, &p, nat) && r == lc_rnd) {
        lc_rep_have = 1; lc_rep_g = g; lc_rep_n = m; lc_rep_p = p;
        lc_rep_nat[0] = nat[0]; lc_rep_nat[1] = nat[1];
    }
}
static void lc_sent(void *u, int ok) { (void)u; (void)ok; lc_sending = 0; }

static int lc_link_new(void)
{
    hsl_cfg c;
    hsl_io io;
    char err[200], s[300];
    hs_base_cfg(&c, lc_init ? "initiator" : "responder");
    c.probe.n_fft = lc_nf[lc_nfi];
    c.mode = HSL_MODE_ONEWAY; c.sender = 2;
    c.node_id = (int)sf_num("general.node_id"); c.peer_id = 15; c.learn_peer = 1;
    c.chunk_bytes = (int)sf_num("ofdm.chunk_bytes"); c.retries = (int)sf_num("ofdm.retries");
    c.window_s = sf_num("ofdm.window_s"); c.guard_s = sf_num("ofdm.guard_s");
    c.gap_s = sf_num("ofdm.gap_s"); c.hang_s = sf_num("ofdm.hang_s");
    if (c.hs_timeout_s > 150.0) c.hs_timeout_s = 150.0;
    memset(&io, 0, sizeof io);
    io.play = hs_play; io.tx_busy = hs_busy; io.log = hs_log; io.deliver = lc_deliver; io.sent = lc_sent; io.u = 0;
    io.ident = hs_ident; io.stream = hs_stream; io.tx_pending = hs_pending;
    hsk = hsl_new(&c, &io, err, (int)sizeof err);
    if (!hsk) { sprintf(s, "lcal: link not started: %.200s", err); logf1(s); return -1; }
    hsl_set_gate(hsk, hs_gate, 0);
    hsk_last = HSL_RUNNING;
    lc_air = lc_frames * ((double)lc_nbytes / 249.0 * 3.0 + c.gap_s + 2.0) + 30.0;
    lc_until = mono_s() + c.hs_timeout_s + 10.0;
    hsl_start(hsk, mono_s());
    return 0;
}

static void lc_round_begin(void)
{
    memset(lc_got, 0, sizeof lc_got);
    lc_got_n = 0; lc_rep_have = 0; lc_sent_i = 0; lc_sending = 0; lc_rep_round_ok = 0;
    memset(&lc_my_rx, 0, sizeof lc_my_rx);
    lc_st = LCS_HS;
    if (lc_link_new() != 0) lc_until = 0.0;              /* counted as a failed handshake at the next service */
}

static void lc_finish(void)
{
    static char rows[65536];
    char *p, *nl, ppm[48] = "?", nat[128] = "?";
    int k, j, ok = 0;
    for (k = 0; k <= lc_nfi && k < lc_nnf; k++) for (j = 0; j < lc_res[k].ndir; j++) lc_judge(&lc_res[k].dir[j]);
    if (lc_summary_rows(lc_res, lc_nfi + 1 > lc_nnf ? lc_nnf : lc_nfi + 1, "lcal", rows, (int)sizeof rows) < 0)
        strcpy(rows, "lcal.error=the rows did not fit\n");
    for (p = rows; *p; p = nl + 1) {
        nl = strchr(p, '\n');
        if (!nl) break;
        *nl = 0;
        rng_line(cal_who, p);
        if (cal_who != -2 && (strstr(p, ".verdict=") || !strncmp(p, "lcal.ok=", 8) || !strncmp(p, "lcal.recommend=", 15)))
            logf1(p);
        if (!strncmp(p, "lcal.ok=", 8)) ok = !strcmp(p + 8, "yes");
        else if (!strncmp(p, "lcal.clock_ppm=", 15)) sprintf(ppm, "%.40s", p + 15);
        else if (!strncmp(p, "lcal.native_hz=", 15)) sprintf(nat, "%.120s", p + 15);
    }
    sprintf(lc_last, "%s  clock ppm %s  Hz %s", ok ? "PASS" : "FAIL", ppm, nat);
    if (cal_who != -2) rng_line(cal_who, "OK");
    hs_stop();
    lc_on = 0; cal_st = CS_IDLE; cal_who = -3;
}

/* the GUI's Stop: the rounds finished so far are judged and reported, as the Qt app's stop event does */
static void lc_stop(void)
{
    int k = lc_nfi < lc_nnf ? lc_nfi : lc_nnf - 1;
    if (cal_st != CS_LINK) return;
    if (k >= 0 && lc_res[k].nnotes < LC_MAX_NOTES) sprintf(lc_res[k].notes[lc_res[k].nnotes++], "stopped after %d rounds", lc_res[k].dir[0].n);
    logf1("link calibration stopped: judging the rounds so far");
    if (lc_nfi >= lc_nnf) lc_nfi = lc_nnf - 1;
    lc_finish();
}

/* one round's figures into the n_fft's result: our RX from the peer's probe and frames, our TX from its report */
static void lc_round_end(int up)
{
    lc_result *r = &lc_res[lc_nfi];
    lc_dir *rx = &r->dir[0], *tx = &r->dir[1];
    hsl_status q;
    hsl_get(hsk, &q);
    rx->p[rx->n] = lc_my_rx; rx->n++;
    if (!up) {
        tx->p[tx->n].heard = 0; tx->n++;
        if (r->nnotes < LC_MAX_NOTES)
            sprintf(r->notes[r->nnotes++], "round %d: handshake failed (%.60s)", lc_rnd + 1,
                    q.fail_reason[0] ? q.fail_reason : "timeout");
    } else {
        rx->got += lc_got_n; rx->sent += lc_frames;
        if (!lc_rep_have) {
            lc_probe mine;
            memset(&mine, 0, sizeof mine);
            mine.heard = 1; mine.active = q.tx_active; mine.carriers = q.n_data;
            tx->p[tx->n++] = mine;
            tx->sent = -1;
            if (r->nnotes < LC_MAX_NOTES) sprintf(r->notes[r->nnotes++], "round %d: the peer's report was not heard", lc_rnd + 1);
        } else {
            if (lc_rep_p.heard) tx->p[tx->n] = lc_rep_p;
            else { memset(&tx->p[tx->n], 0, sizeof tx->p[0]); tx->p[tx->n].heard = 1; tx->p[tx->n].active = q.tx_active;
                   tx->p[tx->n].carriers = q.n_data; }
            tx->n++;
            if (tx->sent >= 0) { tx->got += lc_rep_g; tx->sent += lc_rep_n; }
            if (!r->native[2]) r->native[2] = lc_rep_nat[0];
            if (!r->native[3]) r->native[3] = lc_rep_nat[1];
        }
    }
    hs_stop();
    lc_rnd++;
    if (lc_rnd >= lc_rounds) {
        r->secs = mono_s() - lc_t0;
        if (++lc_nfi >= lc_nnf) { lc_finish(); return; }
        lc_rnd = 0; lc_t0 = mono_s();
    }
    lc_st = LCS_GAP; lc_until = mono_s() + lc_gap;
}

static void lc_send_next(int report)
{
    unsigned char f[300];
    char why[160];
    int n;
    if (report) {
        char s[300];
        n = lc_report(lc_rnd, lc_got_n, lc_frames, &lc_my_rx, lc_here, s, (int)sizeof s);
        memcpy(f, s, (size_t)n);
    } else n = lc_frame(lc_rnd, lc_sent_i, lc_nbytes, f);
    lc_sending = 1;
    if (hsl_send(hsk, f, n, why, (int)sizeof why) != 0) { char s[220]; sprintf(s, "lcal: %.200s", why); logf1(s); lc_sending = 0; }
}

static void lc_service(void)
{
    double now = mono_s();
    hsl_status q;
    if (!live) { hs_stop(); lc_on = 0; cal_fail("audio closed while calibrating the link"); return; }
    if (lc_st == LCS_GAP) {
        if (now >= lc_until) lc_round_begin();
        return;
    }
    if (!hsk) { lc_round_end(0); return; }
    hsl_get(hsk, &q);
    if (q.probe_n && !lc_my_rx.heard) {
        lc_my_rx.heard = 1; lc_my_rx.active = q.probe_active; lc_my_rx.carriers = q.probe_data;
        lc_my_rx.has_snr = 1; lc_my_rx.snr_db = floor(q.probe_snr_db * 10.0 + 0.5) / 10.0;
        lc_my_rx.has_isi = q.probe_isi_db > -900.0;
        lc_my_rx.isi_db = lc_my_rx.has_isi ? floor(q.probe_isi_db * 10.0 + 0.5) / 10.0 : 0.0;
        lc_my_rx.has_ppm = q.probe_has_ppm; lc_my_rx.clock_ppm = q.probe_ppm;
    }
    switch (lc_st) {
    case LCS_HS:
        if (hsk_last == HSL_FAILED || now > lc_until) { lc_round_end(0); return; }
        if (hsk_last != HSL_UP) return;
        if (lc_init) { lc_st = LCS_MINE; lc_send_next(0); }
        else { lc_st = LCS_WAIT_PEER; lc_until = now + lc_air; }
        return;
    case LCS_MINE:
        if (lc_sending) return;
        if (++lc_sent_i < lc_frames) { lc_send_next(0); return; }
        if (lc_init) { lc_st = LCS_WAIT_PEER; lc_until = now + 2.0 * lc_air; }
        else { lc_st = LCS_REPORT; lc_send_next(1); }
        return;
    case LCS_WAIT_PEER:
        if (!(lc_got_n >= lc_frames && (!lc_init || lc_rep_have)) && now < lc_until) return;
        if (lc_init) { lc_st = LCS_REPORT; lc_send_next(1); }
        else { lc_st = LCS_MINE; lc_sent_i = 0; lc_send_next(0); }
        return;
    case LCS_REPORT:
        if (lc_sending) return;
        if (lc_init) { lc_round_end(1); return; }
        lc_st = LCS_WAIT_REP; lc_until = now + lc_air;
        return;
    case LCS_WAIT_REP:
        if (!lc_rep_have && now < lc_until) return;
        lc_round_end(1);
        return;
    }
}

static int cmd_cal_link(const char *rest, int who, void (*out)(const char *))
{
    const char *p = rest;
    int k, role = -1;
    lc_rounds = LC_ROUNDS; lc_gap = LC_GAP_S; lc_frames = LC_FRAMES; lc_nbytes = LC_FRAME_BYTES;
    lc_nnf = 1; lc_nf[0] = (int)sf_num("ofdm.n_fft");
    while (*p) {
        char t[120];
        int n = 0;
        while (*p == ' ') p++;
        if (!*p) break;
        while (*p && *p != ' ' && n < 119) t[n++] = *p++;
        t[n] = 0;
        if (!strncmp(t, "rounds=", 7)) lc_rounds = atoi(t + 7);
        else if (!strncmp(t, "gap=", 4)) lc_gap = atof(t + 4);
        else if (!strncmp(t, "frames=", 7)) lc_frames = atoi(t + 7);
        else if (!strncmp(t, "bytes=", 6)) lc_nbytes = atoi(t + 6);
        else if (!strncmp(t, "role=", 5) && (!strcmp(t + 5, "initiator") || !strcmp(t + 5, "responder"))) role = t[5] == 'i';
        else if (!strncmp(t, "nfft=", 5)) {
            static const int all[4] = { 512, 1024, 2048, 4096 };
            const char *q = t + 5;
            if (!strcmp(q, "all")) { for (k = 0; k < 4; k++) lc_nf[k] = all[k]; lc_nnf = 4; }
            else {
                lc_nnf = 0;
                while (*q && lc_nnf < 4) {
                    int v = atoi(q), ok = 0;
                    for (k = 0; k < 4; k++) if (v == all[k]) ok = 1;
                    if (!ok) { out("ERR nfft from 512,1024,2048,4096 or all"); return 0; }
                    lc_nf[lc_nnf++] = v;
                    while (*q && *q != ',') q++;
                    if (*q == ',') q++;
                }
                if (!lc_nnf) { out("ERR " LINK_USAGE); return 0; }
            }
        } else { out("ERR " LINK_USAGE); return 0; }
    }
    if (lc_rounds < 1 || lc_rounds > LC_MAX_ROUNDS || lc_gap < 0 || lc_gap > 600 || lc_frames < 1 || lc_frames > 50
        || lc_nbytes < 8 || lc_nbytes > 240) { out("ERR rounds 1..20, gap 0..600, frames 1..50, bytes 8..240"); return 0; }
    if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
    if (power) { out("ERR modem is on (POWER OFF first: CALIBRATE LINK runs its own links)"); return 0; }
    if (cal_busy()) { out("ERR calibration already running"); return 0; }
    if (rng_busy()) { out("ERR ranging is running"); return 0; }
    if (!strcmp(aio_tx_addr(), "none")) { out("ERR no TX device open"); return 0; }
    if (role < 0) { out("ERR role=initiator or role=responder: no peer is configured, so the two ends say who starts"); return 0; }
    lc_init = role;
    memset(lc_res, 0, sizeof lc_res);
    lc_here[0] = aio_native_rate(aio_rx_addr(), 0); lc_here[1] = aio_native_rate(aio_tx_addr(), 1);
    for (k = 0; k < lc_nnf; k++) {
        lc_res[k].n_fft = lc_nf[k]; lc_res[k].cp_ratio = sf_num("ofdm.cp_ratio"); lc_res[k].fs = aio_rate();
        lc_res[k].native[0] = lc_here[0]; lc_res[k].native[1] = lc_here[1];
        lc_res[k].ndir = 2;
        strcpy(lc_res[k].dir[0].name, "rx"); strcpy(lc_res[k].dir[1].name, "tx");
    }
    hs_stop();
    cal_who = who; cal_st = CS_LINK; lc_on = 1;
    lc_nfi = 0; lc_rnd = 0; lc_t0 = mono_s();
    lc_round_begin();
    return 1;
}

static int cmd_calibrate(const char *rest, int who, void (*out)(const char *))
{
    char w[3][64], o[200];
    double band[2], css[2], arg = 0.0;
    int nw = 0, k, have_arg = 0;
    const char *p = rest;
    band[0] = sf_num("ofdm.freq_lo"); band[1] = sf_num("ofdm.freq_hi");
    css[0] = sf_num("css.f_min"); css[1] = sf_num("css.f_max");
    {   /* VOLUME takes its own keys */
        char w0[16];
        if (sscanf(rest, "%15s", w0) == 1) {
            for (k = 0; w0[k]; k++) if (w0[k] >= 'a' && w0[k] <= 'z') w0[k] -= 32;
            if (!strcmp(w0, "VOLUME")) return cmd_cal_volume(rest + strspn(rest, " ") + 6, who, out);
            if (!strcmp(w0, "LINK")) return cmd_cal_link(rest + strspn(rest, " ") + 4, who, out);
        }
    }
    while (*p) {
        char t[300];
        int n = 0;
        while (*p == ' ') p++;
        if (!*p) break;
        while (*p && *p != ' ' && n < 299) t[n++] = *p++;
        t[n] = 0;
        if (!strncmp(t, "band=", 5)) { if (cal_band_arg(t + 5, &band[0], &band[1], out) != 0) return 0; }
        else if (!strncmp(t, "css=", 4)) { if (cal_band_arg(t + 4, &css[0], &css[1], out) != 0) return 0; }
        else if (strchr(t, '=') || nw >= 3) { out("ERR " CAL_USAGE); return 0; }
        else { sprintf(w[nw], "%.63s", t); nw++; }
    }
    for (k = 0; nw && w[0][k]; k++) if (w[0][k] >= 'a' && w[0][k] <= 'z') w[0][k] -= 32;
    if (nw > 1) {
        char *e;
        arg = strtod(w[1], &e);
        if (*e || e == w[1]) { out("ERR " CAL_USAGE); return 0; }
        have_arg = arg != 0.0;
    }
    if (!nw || nw > 2 || (strcmp(w[0], "NOISE") && strcmp(w[0], "SELF") && strcmp(w[0], "LISTEN") && strcmp(w[0], "SEND"))) {
        out("ERR " CAL_USAGE); return 0;
    }
    if (!live) { out("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 0; }
    if (power) { out("ERR modem is on (POWER OFF first: the link would transmit over the probe)"); return 0; }
    if (cal_busy()) { out("ERR calibration already running"); return 0; }
    if (rng_busy()) { out("ERR ranging is running"); return 0; }
    if ((!strcmp(w[0], "SEND") || !strcmp(w[0], "SELF")) && !strcmp(aio_tx_addr(), "none")) { out("ERR no TX device open"); return 0; }
    if (cal_make_probe(&cal_p, aio_rate(), band[0], band[1], css) != 0) { out("ERR cannot build the probe for that band"); return 0; }
    cal_who = who;
    {
        double dur = (double)cal_p.n / cal_p.fs, now = mono_s();
        if (!strcmp(w[0], "NOISE")) {
            double secs = have_arg ? arg : 3.0;
            if (secs < 0.5) secs = 0.5;
            if (secs > 25.0) secs = 25.0;
            cal_st = CS_NOISE; cal_record((long)(secs * cal_p.fs), now);
            sprintf(o, "calibrate: recording %.1f s of noise floor", secs);
        } else if (!strcmp(w[0], "LISTEN")) {
            double secs = have_arg ? arg : dur + 6.0;
            if (secs < dur + 1.0) secs = dur + 1.0;
            if (secs > 29.0) secs = 29.0;
            cal_st = CS_LISTEN; cal_record((long)(secs * cal_p.fs), now);
            sprintf(o, "calibrate: listening %.1f s for the probe (%g-%g Hz)", secs, cal_p.band[0], cal_p.band[1]);
        } else if (!strcmp(w[0], "SEND")) {
            if (cal_play() != 0) { cal_free_probe(&cal_p); cal_who = -3; out("ERR out of memory"); return 0; }
            cal_st = CS_SEND;
            sprintf(o, "calibrate: playing the probe (%.1f s, %g-%g Hz)", dur, cal_p.band[0], cal_p.band[1]);
        } else {
            cal_st = CS_SELF_FLOOR; cal_record((long)(1.5 * cal_p.fs), now);
            sprintf(o, "calibrate: self test, %.1f s probe into our own input", dur);
        }
    }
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

/* ---- DESCRIBE, PROFILE, MIXER SNAPSHOT / RESTORE (the Qt control host's commands) ---- */
static char mixsnap[2][2][16], mixsnap_ok;      /* [in|out][volume|mute] */

static void mix_snapshot(void)
{
    char buf[4096], err[200], *p, *nl;
    int k;
    memset(mixsnap, 0, sizeof mixsnap); mixsnap_ok = 0;
    if (aio_mixer("GET", "", "", buf, sizeof buf, err, sizeof err) != 0) return;
    for (p = buf; (nl = strchr(p, '\n')) != 0 || *p; p = nl ? nl + 1 : p + strlen(p)) {
        if (nl) *nl = 0;
        for (k = 0; k < 2; k++) {
            char pv[40], pm[40];
            sprintf(pv, "audio.host.%s.volume=", k ? "out" : "in"); sprintf(pm, "audio.host.%s.mute=", k ? "out" : "in");
            if (!strncmp(p, pv, strlen(pv)) && atof(p + strlen(pv)) >= 0.0 && (p[strlen(pv)] >= '0' && p[strlen(pv)] <= '9'))
                { strncpy(mixsnap[k][0], p + strlen(pv), 15); mixsnap_ok = 1; }
            if (!strncmp(p, pm, strlen(pm))) strncpy(mixsnap[k][1], p + strlen(pm), 15);
        }
        if (!nl) break;
    }
}

static int mix_restore(void)                     /* rows answered; <0: nothing to restore */
{
    char buf[4096], err[200], o[200];
    int k, any = 0;
    if (!mixsnap_ok) return -1;
    for (k = 0; k < 2; k++) {
        const char *side = k ? "out" : "in";
        if (mixsnap[k][0][0]) {
            if (aio_mixer("SET", side, mixsnap[k][0], buf, sizeof buf, err, sizeof err) != 0) sprintf(o, "restore %s failed: %.120s", side, err);
            else sprintf(o, "restore %s volume=%s", side, mixsnap[k][0]);
            co(o); any++;
        }
        if (mixsnap[k][1][0]) aio_mixer("MUTE", side, mixsnap[k][1], buf, sizeof buf, err, sizeof err);
    }
    return any;
}

static int prof_name_ok(const char *n)
{
    int k;
    if (!*n || strlen(n) > 60) return 0;
    for (k = 0; n[k]; k++)
        if (!((n[k] >= 'a' && n[k] <= 'z') || (n[k] >= 'A' && n[k] <= 'Z') || (n[k] >= '0' && n[k] <= '9') || n[k] == '_' || n[k] == '-' || n[k] == '.')) return 0;
    return n[0] != '.';
}

static void prof_path(const char *name, char *out, size_t cap) { sprintf(out, "ne0k-profiles/%.60s.prof", name); (void)cap; }

static void cmd_describe(const char *key)
{
    char o[400];
    int i = sf_find(key);
    if (!strncmp(key, "rf.", 3)) { rf_describe(key + 3); return; }
    if (i < 0) { co("ERR unknown setting"); return; }
    sprintf(o, "%.100s=%.200s", SETF[i].key, setv[i]); co(o);
    sprintf(o, "default=%.150s", SETF[i].def); co(o);
    sprintf(o, "type=%s", SETF[i].kind == 'B' ? "bool" : SETF[i].kind == 'I' ? "int" : SETF[i].kind == 'F' ? "float" : "str"); co(o);
    sprintf(o, "apply=%s", !is_implemented(SETF[i].key) ? "none" : is_live(i) ? "live" : "restart"); co(o);
    sprintf(o, "label=%.120s", SETF[i].label); co(o);
    sprintf(o, "group=%.120s", SETF[i].group ? SETF[i].group : ""); co(o);
    if (SETF[i].choices && SETF[i].choices[0]) { sprintf(o, "choices=%.300s", SETF[i].choices); co(o); }
    {                                             /* the help text, settings_help.h from ui/settings.schema.json */
        static char t[1600];
        int h;
        strcpy(t, "tip=");
        for (h = 0; HELP_TAB[h][0]; h++) if (!strcmp(HELP_TAB[h][0], SETF[i].key)) {
            strcat(t, HELP_TAB[h][1]); strcat(t, HELP_TAB[h][2]); strcat(t, HELP_TAB[h][3]);
            break;
        }
        co(t);
    }
    co("OK");
}

static void cmd_profile(char *rest)
{
    char o[400], path[160], *name;
    char op[12];
    int i, k = 0;
    while (*rest == ' ') rest++;
    while (*rest && *rest != ' ' && k < 11) { op[k] = (char)(*rest >= 'a' && *rest <= 'z' ? *rest - 32 : *rest); k++; rest++; }
    op[k] = 0;
    while (*rest == ' ') rest++;
    name = rest;
    if (!strcmp(op, "LIST")) {
        DIR *d = opendir("ne0k-profiles");
        struct dirent *e;
        int n = 0;
        if (d) {
            while ((e = readdir(d)) != 0) {
                size_t l = strlen(e->d_name);
                if (l > 5 && !strcmp(e->d_name + l - 5, ".prof")) { sprintf(o, "profile=%.*s", (int)(l - 5), e->d_name); co(o); n++; }
            }
            closedir(d);
        }
        if (!n) co("no profiles");
        co("OK"); return;
    }
    if ((strcmp(op, "SAVE") && strcmp(op, "LOAD") && strcmp(op, "SHOW") && strcmp(op, "DELETE")) || !prof_name_ok(name)) {
        co("ERR PROFILE LIST | SAVE <name> | LOAD <name> | SHOW <name> | DELETE <name>  (name: letters, digits, _ - .)"); return;
    }
    prof_path(name, path, sizeof path);
    if (!strcmp(op, "SAVE")) {
        FILE *f;
        mkdir("ne0k-profiles", 0755);
        f = fopen(path, "w");
        if (!f) { co("ERR cannot write the profile"); return; }
        fprintf(f, "name=%s\nmod=%d\n", name, modsel);
        for (i = 0; i < nsetf; i++) fprintf(f, "%s=%s\n", SETF[i].key, setv[i]);
        mix_snapshot();
        if (mixsnap_ok) for (k = 0; k < 2; k++) if (mixsnap[k][0][0]) fprintf(f, "mixer.%s.volume=%s\n", k ? "out" : "in", mixsnap[k][0]);
        fclose(f);
        sprintf(o, "profile saved %s%s", path, mixsnap_ok ? "" : " (mixer not stored: audio closed)"); co(o); co("OK"); return;
    }
    {
        FILE *f = fopen(path, "r");
        char line[512], *eq;
        int nset = 0;
        if (!f) { sprintf(o, "ERR no profile '%.60s' (PROFILE LIST)", name); co(o); return; }
        if (!strcmp(op, "DELETE")) { fclose(f); remove(path); sprintf(o, "profile deleted %.60s", name); co(o); co("OK"); return; }
        while (fgets(line, sizeof line, f)) {
            line[strcspn(line, "\r\n")] = 0;
            eq = strchr(line, '=');
            if (!eq) continue;
            *eq++ = 0;
            if (!strcmp(op, "SHOW")) { sprintf(o, "profile.%.100s=%.200s", line, eq); co(o); continue; }
            if (!strncmp(line, "mixer.", 6)) {
                char buf[400], err[200];
                if (aio_mixer("SET", line[6] == 'o' ? "out" : "in", eq, buf, sizeof buf, err, sizeof err) != 0) { sprintf(o, "profile.%.20s not applied (audio closed)", line); co(o); }
                else { sprintf(o, "profile.%.20s=%.20s", line, eq); co(o); }
                continue;
            }
            i = sf_find(line);
            if (i < 0) continue;
            strncpy(setv[i], eq, SETLEN - 1); setv[i][SETLEN - 1] = 0; sf_clamp(i); nset++;
        }
        fclose(f);
        if (!strcmp(op, "LOAD")) {
            iot_from_setting();
            mode_sync(0);
            save_settings();
            sprintf(o, "profile loaded %.60s (%d settings, saved%s)", name, nset, power ? "; RESTART to apply them to the running modem" : ""); co(o);
        }
        co("OK");
    }
}

/* diag.out_dir: the default ./logs is in the folder the program started in; "", from an older settings file, is
   ~/modemgui-diagnostics, Qt's default; a leading ~ is HOME */
static void diag_root(char *out, size_t cap)
{
    const char *v = sv("diag.out_dir", ""), *home = getenv("HOME");
    char b[600];
    if (!home) home = ".";
    if (!v[0]) sprintf(b, "%.400s/modemgui-diagnostics", home);
    else if (v[0] == '~' && (v[1] == '/' || !v[1])) sprintf(b, "%.300s%.250s", home, v + 1);
    else sprintf(b, "%.500s", v);
    strncpy(out, b, cap - 1); out[cap - 1] = 0;
}

/* Diagnostics.attach: start the captures that are switched on (audio open); again after any diag.* change -- the
   files already open carry on when the switches and the folder are unchanged */
static void diag_attach(void)
{
    char root[512], want[600], msg[1000];
    if (!live) return;
    diag_root(root, sizeof root);
    sprintf(want, "%d%d%d%d %.500s", sf_bool("diag.wav_rx"), sf_bool("diag.wav_tx"), sf_bool("diag.debug_log"),
            sf_bool("diag.event_db"), root);
    if (!strcmp(want, diag_want) && dgc_active()) return;
    strcpy(diag_want, want);
    if (dgc_open(root, aio_rate(), sf_bool("diag.wav_rx") && !aio_rx_iq(), sf_bool("diag.wav_tx"), sf_bool("diag.debug_log"),
                 sf_bool("diag.event_db"), msg, sizeof msg) != 0) { logf1(msg[0] ? msg : "diagnostics: a capture did not open"); return; }
    if (msg[0]) { char o[1100]; sprintf(o, "diagnostics: %.1000s", msg); logf1(o); }
}

#define DIAG_CHUNK_MAX (8L << 20)

/* DIAG LIST | GET <session>/<file> [offset] [nbytes]: the captures, base64 chunks of up to 8 MiB, only from inside
   the diagnostics folder */
static void cmd_diag(char *rest)
{
    char o[1200], op[12], root[512], rroot[4096];
    int k = 0;
    while (*rest == ' ') rest++;
    while (*rest && *rest != ' ' && k < 11) { op[k] = (char)(*rest >= 'a' && *rest <= 'z' ? *rest - 32 : *rest); k++; rest++; }
    op[k] = 0;
    while (*rest == ' ') rest++;
    diag_root(root, sizeof root);
    if (!realpath(root, rroot)) strcpy(rroot, root);
    if (!op[0] || !strcmp(op, "LIST")) {
        DIR *d = opendir(rroot), *d2;
        struct dirent *e, *e2;
        char sub[4200], f[4500];
        struct stat st;
        sprintf(o, "diag.root=%.1000s", rroot); co(o);
        sprintf(o, "diag.current=%.1000s", dgc_dir()[0] ? dgc_dir() : "none"); co(o);
        if (d) {
            while ((e = readdir(d)) != 0) {
                if (e->d_name[0] == '.') continue;
                sprintf(sub, "%.4000s/%.190s", rroot, e->d_name);
                if (stat(sub, &st) != 0 || !S_ISDIR(st.st_mode) || !(d2 = opendir(sub))) continue;
                while ((e2 = readdir(d2)) != 0) {
                    sprintf(f, "%.4200s/%.250s", sub, e2->d_name);
                    if (e2->d_name[0] == '.' || stat(f, &st) != 0 || !S_ISREG(st.st_mode)) continue;
                    sprintf(o, "diag.file=%.300s/%.300s %ld", e->d_name, e2->d_name, (long)st.st_size); co(o);
                }
                closedir(d2);
            }
            closedir(d);
        }
        co("OK");
    } else if (!strcmp(op, "GET")) {
        char rel[600] = "", full[5000], rfull[4096], *b, *b64;
        long off = 0, n = DIAG_CHUNK_MAX, size, got;
        size_t rl = strlen(rroot);
        FILE *f;
        struct stat st;
        if (sscanf(rest, "%599s %ld %ld", rel, &off, &n) < 1 || off < 0 || n < 0) { co("ERR DIAG GET <session>/<file> [offset] [nbytes]"); return; }
        if (n > DIAG_CHUNK_MAX) n = DIAG_CHUNK_MAX;
        sprintf(full, "%.4000s/%.600s", rroot, rel);
        if (!realpath(full, rfull) || strncmp(rfull, rroot, rl) || rfull[rl] != '/' || stat(rfull, &st) != 0 || !S_ISREG(st.st_mode)) {
            sprintf(o, "ERR no such diagnostics file: %.300s", rel); co(o); return;
        }
        size = (long)st.st_size;
        if (off > size) off = size;
        if (n > size - off) n = size - off;
        b = (char *)malloc((size_t)n + 1);
        b64 = (char *)malloc((size_t)(4 * ((n + 2) / 3)) + 16);
        f = fopen(rfull, "rb");
        if (!b || !b64 || !f) { free(b); free(b64); if (f) fclose(f); co("ERR cannot read the file"); return; }
        fseek(f, off, SEEK_SET);
        got = (long)fread(b, 1, (size_t)n, f);
        fclose(f);
        sprintf(o, "diag.size=%ld", size); co(o);
        sprintf(o, "diag.offset=%ld", off); co(o);
        sprintf(o, "diag.n=%ld", got); co(o);
        memcpy(b64, "diag.b64=", 9);
        dgc_b64((unsigned char *)b, got, b64 + 9);
        co(b64);
        free(b); free(b64);
        co("OK");
    } else co("ERR DIAG LIST | DIAG GET <session>/<file> [offset] [nbytes]");
}

/* BAT LIST | GET [peer] | PUT [name=N] <json> | CLEAR: engine/batstore.py command.  PUT stores the saved BAT under
   ne0k-bats/ beside the settings and points udp.bat_file at it. */
static void cmd_bat(char *rest)
{
    char o[400], op[12], why[200];
    int k = 0, i;
    while (*rest == ' ') rest++;
    while (*rest && *rest != ' ' && k < 11) { op[k] = (char)(*rest >= 'a' && *rest <= 'z' ? *rest - 32 : *rest); k++; rest++; }
    op[k] = 0;
    while (*rest == ' ') rest++;
    if (!op[0] || !strcmp(op, "LIST")) {
        double now = (double)time(0);
        for (i = 0; i < bats_count(); i++) {
            const bats_entry *e = bats_get(i);
            char d[200];
            bats_describe(e, d, sizeof d);
            sprintf(o, "bat.measured peer=%d by=%d age_s=%.0f snr_median_db=%.1f %s", e->peer, e->by, now - e->t,
                    e->snr_median_db, d);
            co(o);
        }
        co("OK");
    } else if (!strcmp(op, "GET")) {
        char *end, *js;
        long peer = *rest ? strtol(rest, &end, 10) : -1;
        const bats_entry *e;
        if (*rest && (*end || peer < 0)) { co("ERR BAT GET [peer]"); return; }
        e = bats_latest((int)peer);
        if (!e) {
            if (peer >= 0) sprintf(o, "ERR no probe measured from node %ld yet: the peer must send a probe (a handshake) first", peer);
            else strcpy(o, "ERR no probe measured yet: the peer must send a probe (a handshake) first");
            co(o); return;
        }
        js = (char *)malloc(2 * 2 * HSW_MAX_BYTES + 1200);
        if (!js) { co("ERR out of memory"); return; }
        strcpy(js, "bat.json=");
        if (bats_to_json(e, js + 9, 2 * 2 * HSW_MAX_BYTES + 1180) < 0) { free(js); co("ERR BAT too large"); return; }
        co(js); free(js); co("OK");
    } else if (!strcmp(op, "PUT")) {
        char name[64] = "", path[400], dir[300];
        FILE *f;
        if (!strncmp(rest, "name=", 5)) {
            for (k = 0, rest += 5; *rest && *rest != ' ' && k < 63; rest++)
                name[k++] = (char)((*rest >= 'A' && *rest <= 'Z') || (*rest >= 'a' && *rest <= 'z') || (*rest >= '0' && *rest <= '9') || *rest == '.' || *rest == '-' ? *rest : '_');
            name[k] = 0;
            while (*rest && *rest != ' ') rest++;
            while (*rest == ' ') rest++;
        }
        if (bats_parse_saved(rest, why, sizeof why) != 0) { sprintf(o, "ERR bad BAT: %.300s", why); co(o); return; }
        if (!name[0]) { time_t t = time(0); strftime(name, sizeof name, "bat_%Y%m%d_%H%M%S", localtime(&t)); }
        if (!getcwd(dir, sizeof dir - 12)) strcpy(dir, ".");
        strcat(dir, "/ne0k-bats");
        mkdir(dir, 0755);
        sprintf(path, "%s/%.60s.json", dir, name);
        if (strlen(path) >= SETLEN) { co("ERR the BAT path is longer than a setting holds"); return; }
        f = fopen(path, "w");
        if (!f) { sprintf(o, "ERR cannot write %.300s", path); co(o); return; }
        fputs(rest, f); fputc('\n', f);
        fclose(f);
        sprintf(o, "bat.file=%s", path); co(o);
        {   /* written here, not read: gen_keys_read.sh counts literal sf_find args as readers */
            const char *bk = "udp.bat_file";
            i = sf_find(bk);
        }
        if (i >= 0) { strcpy(setv[i], path); save_settings(); }
        co(is_implemented("udp.bat_file") ? "udp.bat_file=applied" : "udp.bat_file=stored (not implemented in the c89 build: the UDP port does not load it)");
        co("OK");
    } else if (!strcmp(op, "CLEAR")) {
        bats_clear(); co("OK measurements cleared");
    } else co("ERR BAT LIST | GET [peer] | PUT [name=N] <json> | CLEAR");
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
        if (nw == 1) { io_said = 0; if (io_resolve(rx, tx, err, sizeof err) != 0) { sprintf(o, "ERR open failed: %.300s", err); co(o); return 1; } }
        else if (nw == 2) strcpy(tx, "-");
        if (live_open(rx, tx, err, sizeof err) != 0) { sprintf(o, "ERR open failed: %.300s", err); co(o); return 1; }
        if (iotsel == 1 || nw > 1) {                 /* bounded: an address may be 219 chars, the picks hold 199 */
            if (strcmp(rx, "-")) { strncpy(dev_rx, rx, sizeof dev_rx - 1); dev_rx[sizeof dev_rx - 1] = 0; }
            if (strcmp(tx, "-")) { strncpy(dev_tx, tx, sizeof dev_tx - 1); dev_tx[sizeof dev_tx - 1] = 0; }
        }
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
            sf_changed_ok = 1;                   /* live_power runs sf_apply only when the modem was off */
            live_power(1);
        } else if (!strcmp(rest, "OFF") || !strcmp(rest, "off")) { live_power(0); sf_changed_ok = 1; }
        else { co("ERR POWER ON or POWER OFF"); return 1; }
        if (strstr(status, "failed")) { sprintf(o, "ERR %s: LOG says why", status); co(o); }
        else if (!sf_changed_ok) co(sf_reject_reply("the modem started on the old settings"));
        else { sprintf(o, "OK %s", status); co(o); }
    } else if (!strcmp(line, "RESTART")) {
        if (!power) { co("ERR modem is off (POWER ON starts it with the current settings)"); return 1; }
        ob_discard("RESTART");
        sf_apply(); live_rxs_reset();
        co(sf_changed_ok ? "OK restarted" : sf_reject_reply("the modem runs on the old settings"));
    } else if (!strcmp(line, "CAPTURE")) {
        cmd_capture(rest);
    } else if (!strcmp(line, "MIXER")) {
        char op[16] = "GET", side[8] = "", val[32] = "", *out = (char *)malloc(4096), *p, *nl;
        int k;
        sscanf(rest, "%15s %7s %31s", op, side, val);
        for (k = 0; op[k]; k++) if (op[k] >= 'a' && op[k] <= 'z') op[k] -= 32;
        if (!out) { co("ERR out of memory"); return 1; }
        if (!strcmp(op, "SNAPSHOT") || !strcmp(op, "RESTORE")) {
            free(out);
            if (!live) { co("ERR audio is not open (AUDIO OPEN <rx> <tx>)"); return 1; }
            if (op[0] == 'S') {
                mix_snapshot();
                if (!mixsnap_ok) { co("ERR no device volume to snapshot"); return 1; }
                for (k = 0; k < 2; k++) if (mixsnap[k][0][0]) { sprintf(o, "snapshot %s volume=%s mute=%s", k ? "out" : "in", mixsnap[k][0], mixsnap[k][1]); co(o); }
            } else if (mix_restore() < 0) { co("ERR no snapshot (MIXER SNAPSHOT first)"); return 1; }
            co("OK"); return 1;
        }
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
        {
            char rp[300];
            if (ob_submit(rest, (int)strlen(rest), rp, (int)sizeof rp) != 0) { sprintf(o, "ERR %.290s", rp); co(o); return 1; }
            sprintf(o, "OK %.290s", rp); co(o);
        }
    } else if (!strcmp(line, "IDENT")) {
        if (!id_callsign()) { co("ERR no callsign set (ham.callsign)"); return 1; }
        if (!live || !power) { co("ERR audio is not open / the modem is off (AUDIO OPEN, POWER ON)"); return 1; }
        if (!id_send_now("manual")) { co("ERR cannot transmit now (TX busy, ranging or no TX device)"); return 1; }
        co("OK ident sent");
    } else if (!strcmp(line, "SAVE")) {
        save_settings(); co("OK saved");
    } else if (!strcmp(line, "GATE")) {
        if (*rest) { gate_db = atof(rest); gate_force = 1; gate_update(); }
        sprintf(o, "rx.gate_db=%.1f", gate_db); co(o);
        sprintf(o, "rx.gate_dbfs=%.1f", rxs_thr > 0.0 ? db(rxs_thr) : -999.0); co(o);
        co("OK");
    } else if (!strcmp(line, "RANGE")) {
        cmd_range(rest, ctl_cur, co);
    } else if (!strcmp(line, "CALIBRATE")) {
        cmd_calibrate(rest, ctl_cur, co);
    } else if (!strcmp(line, "LINEPROBE")) {
        cmd_lineprobe(rest, ctl_cur, co);
    } else if (!strcmp(line, "DRIFT")) {
        cmd_drift(rest);
    } else if (!strcmp(line, "DESCRIBE")) {
        cmd_describe(rest);
    } else if (!strcmp(line, "RF")) {
        cmd_rf();
    } else if (!strcmp(line, "PROFILE")) {
        cmd_profile(rest);
    } else if (!strcmp(line, "DIAG")) {
        cmd_diag(rest);
    } else if (!strcmp(line, "VOICE")) {
        cmd_voice(rest);
    } else if (!strcmp(line, "BAT")) {
        cmd_bat(rest);
    } else if (!strcmp(line, "PORT")) {
        if (!strcmp(rest, "OPEN") || !strcmp(rest, "open")) {
            if (port_open(err, sizeof err) != 0) { sprintf(o, "ERR serial port did not open: %.300s", err); co(o); return 1; }
            sprintf(o, "OK %.180s ctl=%.190s", pty_link, pty_ctl); co(o);
        } else if (!strcmp(rest, "CLOSE") || !strcmp(rest, "close")) { port_close(); co("OK serial port closed"); }
        else co("ERR PORT OPEN or PORT CLOSE");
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
    { int k, nu = 0; for (k = 0; k < nsetf; k++) if (!is_implemented(SETF[k].key)) nu++;
      sprintf(o, "settings.not_implemented=%d of %d (SET stores them, nothing reads them; LIST shows apply=none)", nu, nsetf); co(o); }
    { char pr[16][300]; rfp_load(&rff);
      if (rff.ok) sprintf(o, "rf=%d parameters, describe %s, %d problems", rff.n,
                          rfp_flag_on(rfp_get(&rfv, RFP_DESCRIBE)) ? "on" : "off", rfp_check(&rff, &rfv, pr, 16));
      else sprintf(o, "rf=parameter file refused (RF says why)");
      co(o); }
    {   /* Session.tx_rules_status: the plan, window use, holds and refusals; empty with no gate */
        char g[2100];
        aio_gate_status(g + 9, 2000); memcpy(g, "tx_rules=", 9); co(g);
        sprintf(o, "tx_refused=%ld", aio_tx_refused()); co(o);
    }
    sprintf(o, "general.power_save=%s", pg_on ? "on" : "off"); co(o);
    if (msk) {                                   /* ControlHost: the mesh node's rows */
        msh_status ms;
        int k;
        char *p;
        double now = mono_s();
        msh_get(msk, now, &ms);
        sprintf(o, "link=mesh node %d", (int)sf_num("general.node_id")); co(o);
        strcpy(o, "link.states="); p = o + strlen(o);   /* MeshNode: one entry per link, peer/direction state */
        for (k = 0; k < ms.n_links; k++)
            p += sprintf(p, "%s%d/%s %s", k ? ", " : "", ms.lk_peer[k], ms.lk_init[k] ? "tx" : "rx",
                         ms.lk_state[k] == HSL_UP ? "up" : ms.lk_state[k] == HSL_FAILED ? "failed" : "handshake");
        if (!ms.n_links) strcpy(p, ms.plane == MSH_PLANE_BCAST ? "none, broadcast plane" : "none");
        co(o);
        strcpy(o, "link.neighbors="); p = o + strlen(o);
        for (k = 0; k < ms.n_nb && k < 16; k++) p += sprintf(p, "%s%d (0 dB)", k ? ", " : "", ms.nb_id[k]);
        if (!ms.n_nb) strcpy(p, "none");
        co(o);
        if (ms.plane == MSH_PLANE_BCAST) {
            sprintf(o, "mesh.plane=broadcast hops %d  tx %d rx %d relayed %d  acks tx %d rx %d  retries %d dups %d cancelled %d queued %d",
                    (int)sf_num("general.hop_limit"), ms.bc_tx, ms.bc_rx, ms.bc_relayed, ms.bc_acks_tx, ms.bc_acks_rx,
                    ms.bc_retries, ms.bc_dups, ms.bc_cancelled, ms.bc_queued);
            co(o);
        }
        if (sf_bool("general.announce_round")) {
            sprintf(o, "mesh.announce=%s known %#06x  go %d  tx %d rx %d", ms.an_phase, ms.an_known, ms.an_go, ms.an_tx, ms.an_rx);
            if (ms.an_turn >= 0) sprintf(o + strlen(o), "  turn %d-%d", ms.an_turn / 16, ms.an_turn % 16);
            if (ms.an_data_who >= 0) sprintf(o + strlen(o), "  data turn %d, %.0fs left", ms.an_data_who, ms.an_data_left);
            co(o);
        }
        sprintf(o, "mesh.beacons=tx %d rx %d, next in %.0fs  bursts=%d msgs=%d  links_made=%d  sent=%d delivered=%d",
                ms.beacons_tx, ms.beacons_rx, ms.next_beacon_in, ms.bursts, ms.msgs, ms.links_made, ms.tx_count, ms.rx_count); co(o);
        sprintf(o, "mesh.blockout=%s%s, %s, %.0fs left  req tx %d rx %d  end tx %d rx %d",
                ms.bo_participant ? "participant with " : ms.bo_muted ? "muted" : "none", "", ms.bo_phase, ms.bo_left,
                ms.bo_req_tx, ms.bo_req_rx, ms.bo_end_tx, ms.bo_end_rx);
        if (ms.bo_participant) sprintf(o + strlen("mesh.blockout=participant with "), "%d, %s, %.0fs left  req tx %d rx %d  end tx %d rx %d",
                ms.bo_peer, ms.bo_phase, ms.bo_left, ms.bo_req_tx, ms.bo_req_rx, ms.bo_end_tx, ms.bo_end_rx);
        co(o);
        if (ms.air_slot >= 0) {
            sprintf(o, "mesh.airtime=slot %d %s, handshake in %.0fs", ms.air_slot, ms.air_open ? "open" : "closed", ms.air_wait_s);
            co(o);
        } else if (sf_bool("general.airtime_windows")) { strcpy(o, "mesh.airtime=no destination"); co(o); }
    }
    sprintf(o, "link.ready=%d cd=%d rate_cap=%.20s", link_ready(), cd_now(), sv("ofdm.rate_cap", "table")); co(o);
    {   /* ports 1 .. 3, ports.h; the radios they and port 0 share, sdrsvc.h */
        static char pb[4000];
        int k, l;
        char *x, *y;
        for (k = 1; k < AIO_PORTS; k++) {
            if (!ports_on(k)) continue;
            l = ports_info(k, pb, (int)sizeof pb);
            for (x = pb; l > 0 && *x; x = y + 1) { y = strchr(x, '\n'); if (!y) break; *y = 0; co(x); }
        }
        if (sdrsvc_status(pb, (int)sizeof pb) > 0)
            for (x = pb; *x; x = y + 1) { char t[300]; y = strchr(x, '\n'); if (!y) break; *y = 0; sprintf(t, "sdr: %.280s", x); co(t); }
    }
    if (hbk) {                                   /* ControlHost: the mesh node's rows (MeshNode carries the hub), then the hub's */
        hub_status hs;
        int k, me = (int)sf_num("general.node_id");
        char *p;
        hub_get(hbk, &hs);
        sprintf(o, "link=mesh node %d", me); co(o);
        strcpy(o, "link.states="); p = o + strlen(o);
        if (hs.is_hub) {
            for (k = 0; k < hs.n_clients; k++) {
                hsl *l = hub_link(hbk, hs.client[k]);
                hsl_status q;
                hsl_get(l, &q);
                p += sprintf(p, "%s%d/both %s", k ? ", " : "", hs.client[k], !l ? "none" : q.state == HSL_UP ? "up" : q.state == HSL_FAILED ? "failed" : "handshake");
            }
            if (!hs.n_clients) strcpy(p, "none");
        } else if (hs.link_state >= 0) sprintf(p, "%d/both %s", (int)sf_num("general.hub_id"),
                                               hs.link_state == HSL_UP ? "up" : hs.link_state == HSL_FAILED ? "failed" : "handshake");
        else strcpy(p, "none");
        co(o);
        sprintf(o, "hub.role=%s id=%d hub=%d nodes=%d relay=%s", hs.is_hub ? "hub" : "client", me, (int)sf_num("general.hub_id"),
                (int)sf_num("general.hub_nodes"), !strcmp(sv("general.topology", "p2p"), "hub_relay") ? "on" : "off"); co(o);
        if (hs.is_hub) {
            strcpy(o, "hub.clients="); p = o + strlen(o);
            for (k = 0; k < hs.n_clients; k++) p += sprintf(p, "%s%d%s", k ? ", " : "", hs.client[k], hs.trained[k] ? " trained" : "");
            if (!hs.n_clients) strcpy(p, "none");
            co(o);
            sprintf(o, "hub.phase=%s cycle=%d broadcast_bits=%d", hs.phase, hs.cycle, hs.bcast_bits); co(o);
        } else { sprintf(o, "hub.registered=%s", hs.registered ? "yes" : "no"); co(o); }
        sprintf(o, "hub.pages=held %d waiting %d delivered %ld failed %ld received %ld relay in %ld ok %ld failed %ld broadcasts %ld",
                hs.held, hs.waiting, hs.page_ok, hs.page_fail, hs.page_rx, hs.relay_in, hs.relay_ok, hs.relay_fail, hs.bcast_tx); co(o);
        sprintf(o, "hub.msgs=tx %ld rx %ld overheard %ld  msg %.1fs slot %.1fs", hs.tx_msgs, hs.rx_msgs, hs.overheard, hs.msg_air_s,
                hs.slot_s); co(o);
        sprintf(o, "hub.origin_refused=rx %ld tx %ld", hs.origin_refused_rx, hs.origin_refused_tx); co(o);
        if (!hs.is_hub) {
            hsl *l = hub_link(hbk, 0);
            hsl_status q;
            hsl_get(l, &q);
            if (l) { sprintf(o, "ofdm.link=%s", q.state == HSL_UP ? "up" : q.state == HSL_FAILED ? "failed" : "handshake"); co(o); }
            else co("ofdm.link=none");
        }
        {   /* per link once up: the data plane, its capacity and the negotiated carriers */
            int n = hs.is_hub ? hs.n_clients : 1;
            for (k = 0; k < n; k++) {
                int peer = hs.is_hub ? hs.client[k] : (int)sf_num("general.hub_id");
                hsl *l = hub_link(hbk, hs.is_hub ? peer : 0);
                hsl_status q;
                if (!l) continue;
                hsl_get(l, &q);
                if (q.state != HSL_UP) continue;
                sprintf(o, "link.plane.%d=%s capacity=%d band=%.1f-%.1f tx_bat=%dB rx_bat=%dB", peer,
                        q.rl_plane ? "robustlink" : "table", q.capacity, q.f_lo, q.f_hi, q.my_tx_len, q.peer_tx_len); co(o);
            }
        }
    }
    if (msk && msh_link(msk)) {
        hsl_status q;
        hsl_get(msh_link(msk), &q);
        sprintf(o, "ofdm.link=%s", q.state == HSL_UP ? "up" : q.state == HSL_FAILED ? "failed" : "handshake"); co(o);
        sprintf(o, "ofdm.link.hs_state=%s", hsl_state_name(q.sm_state)); co(o);
        if (q.state == HSL_FAILED) { sprintf(o, "ofdm.link.fail_reason=%.60s", q.fail_reason); co(o); }
        if (q.state == HSL_UP) {
            sprintf(o, "ofdm.link.plane=%s", q.rl_plane ? "robustlink" : "table"); co(o);
            sprintf(o, "ofdm.link.data=arq capacity=%d tx_frames=%d rx_frames=%d rx_errors=%d retries=%d send_fails=%d foreign=%d sending=%d",
                    q.capacity, q.tx_frames, q.rx_frames, q.rx_errors, q.retry_count, q.fail_count, q.foreign_frames, q.sending); co(o);
        }
    } else if (msk) co("ofdm.link=none");
    else if (hsk) {
        hsl_status q;
        int k;
        char *p;
        hsl_get(hsk, &q);
        sprintf(o, "ofdm.link=%s", q.state == HSL_UP ? "up" : q.state == HSL_FAILED ? "failed" : "handshake"); co(o);
        sprintf(o, "ofdm.link.hs_state=%s", hsl_state_name(q.sm_state)); co(o);
        if (q.state == HSL_FAILED) { sprintf(o, "ofdm.link.fail_reason=%.60s", q.fail_reason); co(o); }
        sprintf(o, "ofdm.link.band=%.1f-%.1f", q.f_lo, q.f_hi); co(o);
        sprintf(o, "ofdm.link.capture_s=%.1f", q.capture_s); co(o);
        if (q.state == HSL_UP) { sprintf(o, "ofdm.link.plane=%s", q.rl_plane ? "robustlink" : "table"); co(o); }
        sprintf(o, "ofdm.link.tx=%d rx_probe=%d rx_msg=%d decodes=%d decode_cpu_s=%.1f", q.n_tx, q.n_probe_rx, q.n_msg_rx,
                q.n_decodes, q.decode_s); co(o);
        sprintf(o, "ofdm.link.carrier=%.200s", q.carrier); co(o);
        if (q.sense_stats[0]) { sprintf(o, "ofdm.link.sense=%.200s", q.sense_stats); co(o); }
        if (q.state == HSL_UP) {
            sprintf(o, "ofdm.link.data=%s capacity=%d tx_frames=%d rx_frames=%d rx_errors=%d lost=%d retries=%d send_fails=%d foreign=%d sending=%d",
                    sv("general.link_type", "half"), q.capacity, q.tx_frames, q.rx_frames, q.rx_errors, q.lost_frames, q.retry_count,
                    q.fail_count, q.foreign_frames, q.sending); co(o);
            sprintf(o, "ofdm.link.table=tx gen %d / rx gen %d (%d/%d changes)", q.tx_gen, q.rx_gen, q.table_changes_tx,
                    q.table_changes_rx); co(o);
            {   int fb_tx, fb_rx;
                double fr_tx, fr_rx;
                if (hsl_frame_info(hsk, &fb_tx, &fb_rx, &fr_tx, &fr_rx)) {
                    sprintf(o, "ofdm.link.frame=frame_ms %.0f tx_bytes=%d tx_kbps=%.2f rx_bytes=%d rx_kbps=%.2f", sf_num("ofdm.frame_ms"),
                            fb_tx, fr_tx / 1000.0, fb_rx, fr_rx / 1000.0); co(o);
                }
            }
            sprintf(o, "ofdm.link.reprobe=asks %ld heard %ld lost %ld carriers_back %ld out %d answered %ld parts_tx %ld tx_left %d",
                    q.reprobe_asks, q.reprobe_heard, q.reprobe_lost, q.reprobe_back, q.reprobe_out, q.reprobe_answered,
                    q.reprobe_parts_tx, q.reprobe_tx_left); co(o);
            if (q.mel_tx_on || q.mel_rx_on) {
                sprintf(o, "ofdm.link.schedule=tx %s step %ld, rx %s step %ld, frames on a score step %ld",
                        q.mel_tx_on ? "on" : "off", q.mel_tx_len ? q.mel_tx_n % q.mel_tx_len : 0L,
                        q.mel_rx_on ? "on" : "off", q.mel_rx_len ? q.mel_rx_n % q.mel_rx_len : 0L, q.mel_rx_frames); co(o);
            }
            strcpy(o, "ofdm.link.my_tx_bat="); p = o + strlen(o);
            for (k = 0; k < q.my_tx_len && k < 180; k++, p += 2) sprintf(p, "%02x", q.my_tx_bat[k]);
            co(o);
            strcpy(o, "ofdm.link.peer_tx_bat="); p = o + strlen(o);
            for (k = 0; k < q.peer_tx_len && k < 180; k++, p += 2) sprintf(p, "%02x", q.peer_tx_bat[k]);
            co(o);
        }
    } else if (iqk) {
        iql_status q;
        iql_get(iqk, &q);
        sprintf(o, "ofdm.link=%s", q.state == IQL_UP ? "up" : q.state == IQL_FAILED ? "failed" : "handshake"); co(o);
        sprintf(o, "ofdm.link.phy=complex tx_bits=%d rx_bits=%d rtd_s=%.2f", q.tx_bits, q.rx_bits, q.rtd_s); co(o);
        sprintf(o, "ofdm.link.data=arq capacity=%d tx_frames=%ld frames_ok=%ld frames_bad=%ld arq_ok=%ld arq_fail=%ld delivered=%ld table_updates=%ld probes=%ld sending=%d",
                q.capacity, q.tx_frames, q.frames_ok, q.frames_bad, q.arq_ok, q.arq_fail, q.delivered, q.table_updates, q.tx_probes, q.sending); co(o);
        sprintf(o, "ofdm.link.frame=frame_ms %.0f tx_bytes=%d tx_s=%.3f rx_bytes=%d rx_s=%.3f tx_table_held=%d", sf_num("ofdm.frame_ms"),
                q.tx_chunk, q.tx_frame_s, q.rx_chunk, q.rx_frame_s, q.tx_held); co(o);
        if (q.div_mode) {
            long got, lost;
            double rms;
            divrx_counts(dvx, &got, &lost, &rms);
            sprintf(o, "mimo.rx=%s chain2=%s lined_up=%d skew=%ld frames=%ld rescued=%ld left_out=%ld snr_db=%.1f,%.1f pick=%d lag=%ld "
                    "fed=%ld lost=%ld rms=%.4f", q.div_mode == 2 ? "select" : "mrc", dvx ? "open" : "none", q.div_locked, q.div_skew,
                    q.div_frames, q.div_rescued, q.div_dropped, q.div_snr0, q.div_snr1, q.div_pick + 1, q.div_lag, got, lost, rms);
            co(o);
        }
        if (q.tx_div) {                          /* a TX chain far under the other has no antenna or no path */
            sprintf(o, "mimo.tx=alamouti frames=%ld tx1_db=%.1f tx2_db=%.1f", q.stbc_frames, q.stbc_p1_db, q.stbc_p2_db);
            co(o);
        }
    } else if (modsel == 1) co("ofdm.link=none");
    {   /* Settings > Link bond */
        char bb[1200], *a, *z;
        if (ports_bond_info(bb, (int)sizeof bb) > 0)
            for (a = bb; *a && (z = strchr(a, '\n')) != 0; a = z + 1) { *z = 0; co(a); }
    }
    sprintf(o, "ident.last_heard=%s", id_heard_last[0] ? id_heard_last : "none"); co(o);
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
        sprintf(o, "audio.rx.behind_s=%.2f", live_behind_s); co(o);
        sprintf(o, "audio.rx.history_s=%.1f", aio_history_s()); co(o);
        sprintf(o, "audio.rx.last_error=%.300s", e[0] ? e : "none"); co(o);
        sprintf(o, "audio.tx.pending_s=%.2f", (double)aio_tx_pending() / aio_rate()); co(o);
    }
    info_load();
    sprintf(o, "modem=%s", power ? "on" : "off"); co(o);
    sprintf(o, "modem.mode=%s", MODN[modsel]); co(o);
    sprintf(o, "ofdm.grid=n_fft %d cp %g, %g-%g Hz, %d data carriers x %d bit, %d B max payload", eng.par.n_fft, eng.par.cp_ratio,
            eng.par.freq_lo, eng.par.freq_hi, eng.n_bins, eng.bits_per_bin, eng.cap_bytes); co(o);
    sprintf(o, "ofdm.amplitude=%g", sf_num("ofdm.amplitude")); co(o);
    sprintf(o, "rx.gate=%.1f dBFS (%.1f dB over the floor)", rxs_thr > 0.0 ? db(rxs_thr) : -999.0, gate_db); co(o);
    sprintf(o, "link.tx=%ld", lv_tx_frames); co(o);
    sprintf(o, "link.rx=%ld", lv_rx_frames); co(o);
    if (rlrx) {
        rll_stats st;
        rll_stats_get(rlrx, &st);
        sprintf(o, "rl.frames=%ld", st.frames); co(o);
        sprintf(o, "rl.bad_locks=%ld", st.bad); co(o);
        sprintf(o, "rl.scans=%ld hits %ld walks %ld dropped %ld pending %d", st.scans, st.hits, st.walks, st.dropped, st.pending); co(o);
        sprintf(o, "rl.peak_coherence=%.3f", st.peak_coh); co(o);
        sprintf(o, "rl.last_coherence=%.3f", st.last_coh); co(o);
        sprintf(o, "rl.last_evm_pct=%.1f", st.last_evm); co(o);
        sprintf(o, "rl.last_rc=%d", st.last_rc); co(o);
        sprintf(o, "rl.max_payload=%d", st.max_payload); co(o);
    }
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
        if (c.mary_bits > 0) {                   /* css.modulation mary, css_mary.h: the settings, then the receiver's own counters */
            cmy_cfg mc;
            cmy_geom mg;
            char why[160];
            csl_mary_cfg(&c, &mc);
            if (cmy_geometry(&mc, &mg, why, (int)sizeof why) == 0)
                sprintf(o, "css.mary=bits %d M %d preamble %d rs_t %d crc %d, %.4f s chirps over %.0f Hz at %.0f Hz", mg.bits, mg.M,
                        mc.pre, mc.rs_t, mc.crc * 8, mg.T, mg.bw, mg.fc);
            else sprintf(o, "css.mary=bits %d refused: %.150s", c.mary_bits, why);
            co(o);
        }
        if (crx && c.mary_bits > 0) {
            cmy_stats m;
            static const char *ms[] = { "search", "sync", "header", "payload" };
            csl_rx_stats(crx, &st);
            if (csl_rx_mary(crx, &m)) {
                sprintf(o, "css.receiver=mary"); co(o);
                sprintf(o, "css.mary.rx=state %s windows %ld detects %ld syncs %ld hdr_ok %ld hdr_fail %ld packets %ld crc_fail %ld "
                        "rs_fixed %ld rescans %ld roomfits %ld tier %d clock_ppm %+.1f", ms[m.state & 3], m.windows, m.detects, m.syncs,
                        m.hdr_ok, m.hdr_fail, m.packets, m.crc_fail, m.rs_fixed, m.rescans, m.roomfits, m.tier, m.clock_ppm); co(o);
                sprintf(o, "css.mary.last=score %.3f threshold %.3f cfo_hz %+.2f snr_db %.1f", m.last_score, m.threshold, m.cfo_hz,
                        m.snr_db); co(o);
            }
            sprintf(o, "css.packets=%ld", st.packets); co(o);
            sprintf(o, "css.frame_errors=%ld", st.frame_errors); co(o);
            sprintf(o, "css.carrier=%s", st.busy ? "busy" : "idle"); co(o);
            sprintf(o, "css.workspace_mb=%.0f", (double)st.workspace / 1048576.0); co(o);
            sprintf(o, "css.rx_fs=%d", st.rx_fs); co(o);
            sprintf(o, "css.rx_pending=%ld", st.pending); co(o);
        } else if (crx) {
            csl_rx_stats(crx, &st);
            sprintf(o, "css.syncs=%ld", st.syncs); co(o);
            sprintf(o, "css.frames=%ld", st.frames); co(o);
            sprintf(o, "css.frame_errors=%ld", st.frame_errors); co(o);
            sprintf(o, "css.packets=%ld", st.packets); co(o);
            sprintf(o, "css.synced=%d", st.synced); co(o);
            sprintf(o, "css.receiver=mf multi-tier (tiers 1-5)"); co(o);
            sprintf(o, "css.acquired=%d", st.acquired); co(o);
            sprintf(o, "css.grid_ppm=%+.1f", st.grid_ppm); co(o);
            sprintf(o, "css.in_transmission=%d", st.in_burst); co(o);
            {   /* ControlHost css.cs: CssLink.cs_state, which part holds the channel busy */
                char cs[420];
                css_sense_describe(css_sn, csl_rx_busy(crx), CSS_SETTLE_S, cs, (int)sizeof cs);
                sprintf(o, "css.cs=%.380s", cs); co(o);
            }
            sprintf(o, "css.transmissions=%ld", st.bursts); co(o);
            sprintf(o, "css.tier3_rescued=%ld", st.rescued); co(o);
            sprintf(o, "css.tier4_runs=%ld", st.tier4); co(o);
            sprintf(o, "css.tier4_pending=%d", st.tier4_pending); co(o);
            sprintf(o, "css.relocks=%ld", st.relocks); co(o);
            sprintf(o, "css.strong_db=%.1f", st.strong_db); co(o);
            sprintf(o, "css.carrier=%s", st.busy ? "busy" : "idle"); co(o);
            sprintf(o, "css.grids=%d", st.grids); co(o);
            sprintf(o, "css.chirps=own %ld peer %ld echo %ld unknown %ld", st.own, st.peer, st.echo, st.unknown); co(o);
            if (st.have_peer_ppm) { sprintf(o, "css.peer_ppm=%+.1f", st.peer_ppm); co(o); }
            sprintf(o, "css.workspace_mb=%.0f", (double)st.workspace / 1048576.0); co(o);
            sprintf(o, "css.rx_fs=%d", st.rx_fs); co(o);
            sprintf(o, "css.rx_pending=%ld", st.pending); co(o);
        }
    }
    sprintf(o, "range.state=%s", rng_state()); co(o);
    if (rng_last[0]) { sprintf(o, "range.last=%s", rng_last); co(o); }
    {   /* memory, from /proc: what the kernel can still give, and what this program holds */
        long av = -1, rss = -1, a, b;
        char ln[128];
        FILE *f = fopen("/proc/meminfo", "r");
        if (f) { while (fgets(ln, sizeof ln, f)) if (sscanf(ln, "MemAvailable: %ld", &a) == 1) av = a; fclose(f); }
        f = fopen("/proc/self/statm", "r");
        if (f) { if (fscanf(f, "%ld %ld", &a, &b) == 2) rss = b * (sysconf(_SC_PAGESIZE) / 1024); fclose(f); }
        if (av >= 0) sprintf(o, "mem.avail_kb=%ld", av); else strcpy(o, "mem.avail_kb=unknown");
        co(o);
        if (rss >= 0) sprintf(o, "mem.rss_kb=%ld", rss); else strcpy(o, "mem.rss_kb=unknown");
        co(o);
    }
    sprintf(o, "time=%ld", (long)time(0)); co(o);
}

/* everything that is not window input: called whenever plat_wait wakes */
/* CPU / DSP load, refreshed once a second: process CPU (every thread, so it can pass 100 %), the share of real time
 * spent in the receive / transmit DSP (live_poll), in drawing the window, and in the control console and TCP clients'
 * commands.  Process CPU comes from times(): clock() needs POSIX timers, which the guest kernel leaves out.
 * ctl_max_s and gap_max_s are the longest single pass through the commands and the longest wall time between two
 * receive polls while audio is open, both since the last INFO read them */
static double frame_s;                         /* an idle frame's cost, smoothed: paces the idle frames */
static double dsp_acc, ui_acc, ctl_acc, cpu_pct = -1.0, dsp_pct, ui_pct, ctl_pct, ctl_max_s, gap_max_s, dsp_prev = -1.0;
static double proc_cpu_s(void)
{
    struct tms t;
    long hz = sysconf(_SC_CLK_TCK);
    if (times(&t) == (clock_t)-1 || hz <= 0) return -1.0;
    return (double)(t.tms_utime + t.tms_stime) / (double)hz;
}
/* INFO's shares are since the previous INFO: the *_tot sums plus the open tick's acc; the tick then adds that acc
 * again, so INFO leaves each sum at minus it */
static double info_t = -1.0, info_c, dsp_tot, ui_tot, ctl_tot;

static void load_tick(void)
{
    static double t_last = -1.0, c_last;
    double now = mono_s(), c = proc_cpu_s();
    if (t_last < 0.0) { t_last = now; c_last = c; dsp_acc = ui_acc = ctl_acc = 0.0; info_t = now; info_c = c; return; }
    if (now - t_last < 1.0) return;
    dsp_tot += dsp_acc; ui_tot += ui_acc; ctl_tot += ctl_acc;
    cpu_pct = c >= 0.0 && c_last >= 0.0 ? 100.0 * (c - c_last) / (now - t_last) : -1.0;
    dsp_pct = 100.0 * dsp_acc / (now - t_last);
    ui_pct = 100.0 * ui_acc / (now - t_last);
    ctl_pct = 100.0 * ctl_acc / (now - t_last);
    t_last = now; c_last = c; dsp_acc = ui_acc = ctl_acc = 0.0;
}

static void info_load(void)
{
    char o[120];
    double now = mono_s(), c = proc_cpu_s(), span = info_t >= 0.0 ? now - info_t : 0.0;
    if (span > 0.0) {
        sprintf(o, "load.cpu_pct=%.1f", c >= 0.0 && info_c >= 0.0 ? 100.0 * (c - info_c) / span : -1.0); co(o);
        sprintf(o, "load.dsp_pct=%.1f", 100.0 * (dsp_tot + dsp_acc) / span); co(o);
        sprintf(o, "load.ui_pct=%.1f", 100.0 * (ui_tot + ui_acc) / span); co(o);
        sprintf(o, "load.ctl_pct=%.2f", 100.0 * (ctl_tot + ctl_acc) / span); co(o);
        info_t = now; info_c = c; dsp_tot = -dsp_acc; ui_tot = -ui_acc; ctl_tot = -ctl_acc;
    } else {
        sprintf(o, "load.cpu_pct=%.1f", cpu_pct); co(o);
        sprintf(o, "load.dsp_pct=%.1f", dsp_pct); co(o);
        sprintf(o, "load.ui_pct=%.1f", ui_pct); co(o);
        sprintf(o, "load.ctl_pct=%.2f", ctl_pct); co(o);
    }
    sprintf(o, "load.ctl_max_ms=%.1f", 1000.0 * ctl_max_s); co(o);
    sprintf(o, "load.poll_gap_max_ms=%.1f", 1000.0 * gap_max_s); co(o);
    sprintf(o, "load.frame_ms=%.1f", 1000.0 * frame_s); co(o);
    ctl_max_s = gap_max_s = 0.0;
}

static void bg_poll(void)
{
    static char remote_seen[80], console_seen[SETLEN + 40];
    char r[80];
    double t_dsp, t_ctl;
    udp_poll(); dat_poll();
    t_ctl = mono_s(); ser_poll(); tcp_poll(); t_dsp = mono_s() - t_ctl;
    ctl_acc += t_dsp;
    if (t_dsp > ctl_max_s) ctl_max_s = t_dsp;
    t_dsp = mono_s();
    if (live && dsp_prev >= 0.0 && t_dsp - dsp_prev > gap_max_s) gap_max_s = t_dsp - dsp_prev;
    dsp_prev = live ? t_dsp : -1.0;
    live_poll(); dsp_acc += mono_s() - t_dsp;
    gate_poll();
    ports_service();
    load_tick();
    rng_service();
    cal_service();
    if (db_poll()) {                         /* Help > Calibrate's benchmark ended: its rows go to the log */
        char r[200], l[220];
        int t;
        for (t = 0; t < DB_NTEST; t++) if (db_rows()[t].state != DB_IDLE) { cal_row_text(t, db_last(), r); sprintf(l, "calibrate: %.200s", r); logf1(l); }
    }
    clk_service();
    cbc_poll(bcast);
    if (pm) { pmc_poll(pm, mono_s()); pm_detect(mono_s()); }
    sprintf(r, "%.8s %.40s %d", sv("remote.enabled", "False"), sv("remote.bind", "127.0.0.1"), (int)sf_num("remote.port"));
    if (strcmp(r, remote_seen)) {                /* Settings > Remote Control: enabled -> listen (closing needs a restart) */
        strcpy(remote_seen, r);
        if (tcp_lfd < 0 && (!strcmp(sv("remote.enabled", "False"), "True") || !strcmp(sv("remote.enabled", "False"), "true")))
            tcp_open(sv("remote.bind", "127.0.0.1"), (int)sf_num("remote.port") > 0 ? (int)sf_num("remote.port") : 5555);
    }
    {   /* Settings > Serial control port: on with a device opens the console there, a change reopens it, off closes the
           one it opened; NE0K_SERIAL's console stays while the setting is off */
        static int console_on;
        char cw[SETLEN + 40];
        sprintf(cw, "%d %.10s %.199s", sf_bool("remote.console_enabled"), sv("remote.console_baud", "115200"),
                sv("remote.console_path", ""));
        if (strcmp(cw, console_seen)) {
            strcpy(console_seen, cw);
            if (console_on) { ser_close(); console_on = 0; }
            if (sf_bool("remote.console_enabled") && sv("remote.console_path", "")[0]) {
                ser_close();
                ser_open(sv("remote.console_path", ""), atol(sv("remote.console_baud", "115200")));
                console_on = ser_fd >= 0;
            }
        }
    }
    plat_timeout_ms = live ? 100 : dat_timeout_ms;
    if (dat_timeout_ms && dat_timeout_ms < plat_timeout_ms) plat_timeout_ms = dat_timeout_ms;
    if (bcast && (!plat_timeout_ms || cbc_timeout_ms(bcast) < plat_timeout_ms)) plat_timeout_ms = cbc_timeout_ms(bcast);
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
    hs_disable = 1;                              /* the data plane through a self-loop: no peer to handshake with */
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
    /* CSS: one css_modem DATA packet (one 8-byte frame, 0.05 s symbols) through the multi-tier MF receiver, far end +300 ppm */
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
        /* 30 s, not the frame's 7: the receiver hands a packet up when its transmission ends, and after a clean
           60 dB burst the room whitener (8 s median PSD, mostly chirp) makes ~25% of the following noise symbols
           read strong for ~4 s, so the end falls to the hang + one-frame rule (~11 s after the burst; Python's
           css_longrx does the same) */
        while (mono_s() - t0 < 30.0 && lv_rx_own == before) { headless_wait(); bg_poll(); }
        printf("CSS packet (0.05 s symbols, far end +300 ppm, -60 dBFS AWGN): %s\n", lv_rx_own > before ? "decoded" : "LOST");
        if (lv_rx_own == before) fails++;
        /* css.last_flag: a 4-chunk packet whose last frame carries the mark.  The receiver (strict now) hands it up on
           that chunk, so within the airtime plus decode, not after the hang + one-frame end of the transmission */
        {
            static const char marked[] = "hi c89, last chunk marked";
            csl_cfg cc;
            double air;
            strcpy(setv[sf_find("css.last_flag")], "True");
            css_cfg_get(&cc);
            air = (double)csl_tx_len(&cc, (int)sizeof marked - 1 + 2) / cc.fs;
            t0 = mono_s();                       /* the whitener settles after the last packet's burst */
            while (mono_s() - t0 < 8.0) { headless_wait(); bg_poll(); }
            before = lv_rx_own;
            live_send(marked);
            t0 = mono_s();
            while (mono_s() - t0 < air + 3.0 && lv_rx_own == before) { headless_wait(); bg_poll(); }
            printf("CSS marked 4-chunk packet, handed up on its last chunk (%.1f s airtime): %s\n", air,
                   lv_rx_own > before ? "decoded" : "LOST");
            if (lv_rx_own == before) fails++;
            sf_default(sf_find("css.last_flag"));
        }
        live_close();
        modsel = m;
        for (i2 = 0; css_set[i2][0]; i2++) sf_default(sf_find(css_set[i2][0]));
    }
    /* RobustLink: one default frame (4096 / 0.375, G16 cc) through the gate-free receiver, far end +50 ppm.  Not 300:
       the 8-symbol preamble (0.94 s) slips 13 samples at 300 ppm and the wide coherence falls under the gate (it
       holds to ~100 ppm on a clean link; laptop pairs measure +-15 ppm) */
    {
        double t0;
        long before;
        int m = modsel;
        modsel = MOD_RL;
        if (live_open("loop:", "loop:-60,ppm=50", err, sizeof err) != 0) { printf("open failed: %s\n", err); return 1; }
        live_power(1);
        t0 = mono_s();
        while (mono_s() - t0 < 0.5) { headless_wait(); bg_poll(); }
        before = lv_rx_own;
        live_send("hi c89 rl");
        t0 = mono_s();
        while (mono_s() - t0 < 16.0 && lv_rx_own == before) { headless_wait(); bg_poll(); }
        printf("RobustLink frame (G16 cc, far end +50 ppm, -60 dBFS AWGN): %s\n", lv_rx_own > before ? "decoded" : "LOST");
        if (lv_rx_own == before) fails++;
        live_close();
        modsel = m;
    }
    printf(fails ? "LIVE SELFTEST FAIL\n" : "LIVE SELFTEST PASS\n");
    return fails ? 1 : 0;
}

static void save_settings(void)
{
    FILE *f = fopen(plat_cfg_path(), "w");
    int i;
    if (!f) { logf1("cannot write the settings file"); return; }
    fprintf(f, "snr=%.0f\ntheme=%d\n", eng.snr_db, theme);   /* the modes are settings (general.phy, ...), not UI state */
    fprintf(f, "fft_theme=%d\n", fft_theme);
    fprintf(f, "ui_light=%d\nui_zoom=%d\nsections=", ui_light, ui_zoom);
    for (i = 0; i < NSEC; i++) fputc(sec_open[i] ? '1' : '0', f);
    fputc('\n', f);
    for (i = 0; i < NROLE; i++)
        fprintf(f, "color.%s=%d,%d,%d\n", ROLE_K[i], THEMES[TH_CUSTOM].c[i][0], THEMES[TH_CUSTOM].c[i][1], THEMES[TH_CUSTOM].c[i][2]);
    for (i = 0; i < nsetf; i++) fprintf(f, "%s=%s\n", SETF[i].key, setv[i]);
    for (i = 0; i < rfv.n; i++) if (rfv.v[i][0]) fprintf(f, "rf.%s=%s\n", rfv.k[i], rfv.v[i]);
    fclose(f); { char m[96]; sprintf(m, "settings saved: %.70s", plat_cfg_path()); logf1(m); }
}

static void open_settings(void)
{
    FILE *f = fopen(plat_cfg_path(), "r");
    char line[512], *eq;
    int i;
    if (!f) { logf1("no saved settings yet"); return; }
    rfv.n = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "snr=", 4)) eng.snr_db = atof(line + 4);
        else if (!strncmp(line, "mod=", 4) || !strncmp(line, "link=", 5)) continue;   /* older builds' top bar state */
        else if (!strncmp(line, "theme=", 6)) { theme = atoi(line + 6); if (theme < 0 || theme >= NTHEME) theme = 0; }
        else if (!strncmp(line, "fft_theme=", 10)) { fft_theme = atoi(line + 10); if (fft_theme < 0 || fft_theme >= NTHEME) fft_theme = 0; }
        else if (!strncmp(line, "spec_span_s=", 12)) { if ((i = sf_find("ui.spec_span")) >= 0) sprintf(setv[i], "%d", atoi(line + 12)); }
        else if (!strncmp(line, "spec_rate=", 10)) { if ((i = sf_find("ui.spec_rate")) >= 0) sprintf(setv[i], "%d", atoi(line + 10)); }
        else if (!strncmp(line, "ui_light=", 9)) ui_light = atoi(line + 9) != 0;
        else if (!strncmp(line, "ui_zoom=", 8)) { int z = atoi(line + 8); ui_zoom = 100; for (i = 0; i < NZOOM; i++) if (ZOOMS[i] == z) ui_zoom = z; }
        else if (!strncmp(line, "sections=", 9)) { for (i = 0; i < NSEC && line[9 + i]; i++) sec_open[i] = line[9 + i] != '0'; }
        else if (!strncmp(line, "color.", 6) && (eq = strchr(line, '=')) != 0) {
            int r, g, b;
            *eq = 0;
            for (i = 0; i < NROLE; i++)
                if (!strcmp(line + 6, ROLE_K[i]) && sscanf(eq + 1, "%d,%d,%d", &r, &g, &b) == 3) {
                    THEMES[TH_CUSTOM].c[i][0] = (unsigned char)(r & 255); THEMES[TH_CUSTOM].c[i][1] = (unsigned char)(g & 255);
                    THEMES[TH_CUSTOM].c[i][2] = (unsigned char)(b & 255);
                }
        }
        else if (!strncmp(line, "rf.", 3) && (eq = strchr(line, '=')) != 0) { *eq = 0; rfp_put(&rfv, line + 3, eq + 1); }
        else if ((eq = strchr(line, '=')) != 0) {
            *eq = 0;
            if ((i = sf_find(line)) >= 0) { strncpy(setv[i], eq + 1, SETLEN - 1); setv[i][SETLEN - 1] = 0; }
        }
    }
    fclose(f); { char m[96]; sprintf(m, "settings loaded: %.70s", plat_cfg_path()); logf1(m); }
    dock_migrate();                              /* an old GNU Radio or RTL-SDR dock: a radio now */
    mode_sync(0);
    sf_apply();
}

static void open_dialog(int which, int page)
{
    if (which == 1) {
        memcpy(setbak, setv, sizeof setv); setpage = page;
        memcpy(&rfv_bak, &rfv, sizeof rfv);
        theme_bak = theme; memcpy(custom_bak, THEMES[TH_CUSTOM].c, sizeof custom_bak);
        ui_light_bak = ui_light; ui_zoom_bak = ui_zoom;
        fft_theme_bak = fft_theme;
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
    if (bits >= 10) return nk_rgb(150, 190, 255);            /* 1024-QAM and 256-QAM past the white of 64-QAM */
    if (bits >= 8) return nk_rgb(200, 225, 255);
    return heat(110 + (bits > 6 ? 6 : bits) * 24);
}

/* a role of the UI profile.  Light mode keeps every hue: the ground and field turn light grey, and every other role is
 * darkened in its own hue to a brightness that reads on that ground (text darkest, then dim text, then the borders
 * and the coloured roles), so amber stays amber and Mono stays grey */
static struct nk_color tcol(int k)
{
    const unsigned char *c = THEMES[theme].c[k];
    int mx = c[0] > c[1] ? (c[0] > c[2] ? c[0] : c[2]) : (c[1] > c[2] ? c[1] : c[2]), top;
    if (!ui_light) return nk_rgb(c[0], c[1], c[2]);
    if (k == RL_BG) return nk_rgb(250, 250, 250);
    if (k == RL_FIELD) return nk_rgb(236, 236, 236);
    top = k == RL_TXT ? 40 : k == RL_DIM ? 95 : k == RL_EDGE ? 130 : 150;
    if (mx < 1) return nk_rgb(top, top, top);
    return nk_rgb(c[0] * top / mx, c[1] * top / mx, c[2] * top / mx);
}

/* a colour scaled in its own hue so its brightest channel is top; grey when it has none */
static struct nk_color hue_at(const unsigned char *c, int top)
{
    int mx = c[0] > c[1] ? (c[0] > c[2] ? c[0] : c[2]) : (c[1] > c[2] ? c[1] : c[2]);
    if (mx < 1) return nk_rgb(top, top, top);
    return nk_rgb(c[0] * top / mx, c[1] * top / mx, c[2] * top / mx);
}

/* the spectrograph's own palette, bottom-bar slider: the FFT profile's hues.  Light mode turns it over the way tcol does
 * the UI: the ground is light, the labels and markers darkened in their hue, and the ramp runs from the ground through
 * the two heat colours, darkened, to near black, so a loud cell is the darkest one as it is the brightest in dark mode */
static struct nk_color fcol(int k)
{
    const unsigned char *c = THEMES[fft_theme].c[k];
    if (!ui_light) return nk_rgb(c[0], c[1], c[2]);
    if (k == RL_BG) return nk_rgb(250, 250, 250);
    if (k == RL_FIELD) return nk_rgb(236, 236, 236);
    return hue_at(c, k == RL_TXT ? 40 : k == RL_DIM ? 95 : k == RL_EDGE ? 130 : k == RL_HEAT1 ? 190 : k == RL_HEAT2 ? 120 : 150);
}
static struct nk_color heat_fft(int v)
{
    struct nk_color bg = fcol(RL_BG), h1 = fcol(RL_HEAT1), h2 = fcol(RL_HEAT2);
    if (v < 128) return mix(bg, h1, v * 2);
    if (v < 200) return mix(h1, h2, (v - 128) * 255 / 72);
    return mix(h2, ui_light ? nk_rgb(16, 16, 16) : nk_rgb(255, 255, 255), (v - 200) * 255 / 55);
}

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
static void profile_slider(int *which, int live, const char *name)
{
    int t = *which;
    struct nk_rect b = nk_widget_bounds(&ctx);
    reg(name);
    nk_slider_int(&ctx, 0, &t, NTHEME - 1, 1);
    if (live && b.w > 1.0f && nk_input_is_mouse_down(&ctx.input, NK_BUTTON_LEFT) &&
        nk_input_has_mouse_click_down_in_rect(&ctx.input, NK_BUTTON_LEFT, b, nk_true)) {
        float f = (ctx.input.mouse.pos.x - b.x) / b.w;
        t = (int)(f * (float)(NTHEME - 1) + 0.5f);
        if (t < 0) t = 0;
        if (t > NTHEME - 1) t = NTHEME - 1;
    }
    *which = t;
}

static void text_at(struct nk_command_buffer *cv, float x, float y, struct nk_color col, const char *s)
{
    struct nk_rect r;
    r.x = x; r.y = y; r.w = (float)strlen(s) * 8.0f + 4.0f; r.h = nkfont.height;
    nk_draw_text(cv, r, s, (int)strlen(s), &nkfont, nk_rgba(0, 0, 0, 0), col);
}

/* the spectrogram is one image command, drawn by spec_blit straight into the window's pixels: each pixel shows the
 * loudest cell it covers, so a plot with more columns or rows than pixels loses no narrow tone, and the cost follows
 * the pixels, not the cells.  plot_spectro leaves the rows shown and the colour of each level here. */
static int spec_blit_tag, spec_show_rows;
static struct nk_color spec_lut[256];

static void plot_spectro(struct nk_rect b)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    int i, r, cols = eng.spec_cols, px, py, pw, ph, lo, hi;
    double top_hz;
    struct nk_image im;
    char s[120];

    nk_fill_rect(cv, b, 0, fcol(RL_BG));
    nk_stroke_rect(cv, b, 0, 1, fcol(RL_EDGE));
    if (cols == 0 || eng.spec_rows <= 0) { text_at(cv, b.x + 10, b.y + 10, fcol(RL_DIM), "no capture yet: press Test loopback, or send datagrams to the UDP port"); return; }
    spec_show_rows = (int)(spec_maxhz * eng.spec_rows / eng.spec_hz + 0.5);
    if (spec_show_rows < 4) spec_show_rows = 4;
    if (spec_show_rows > eng.spec_rows) spec_show_rows = eng.spec_rows;
    top_hz = eng.spec_hz * spec_show_rows / eng.spec_rows;
    px = (int)b.x + 36; py = (int)b.y + 4; pw = (int)b.w - 42; ph = (int)b.h - 22;
    if (pw < 1 || ph < 1) return;
    lo = spec_floor * 255 / 100; hi = spec_ceil * 255 / 100; if (hi <= lo) hi = lo + 1;
    for (i = 0; i < 256; i++) {
        int v = (i - lo) * 255 / (hi - lo);
        spec_lut[i] = heat_fft(v < 0 ? 0 : v > 255 ? 255 : v);
    }
    im = nk_image_ptr(&spec_blit_tag);
    nk_draw_image(cv, nk_rect((float)px, (float)py, (float)pw, (float)ph), &im, nk_rgb(255, 255, 255));
    for (r = 0; r <= 6; r += 2) {
        if (r * 1000 > top_hz) break;
        sprintf(s, "%dk", r);
        text_at(cv, b.x + 4, (float)(py + ph - r * 1000.0 * ph / top_hz) - 12.0f, fcol(RL_DIM), s);
    }
    if (overlay && eng.rx_ok && eng.spec_hop > 0) {
        long fc = eng.info.first_start / eng.spec_hop;
        float x = (float)(px + fc * pw / cols);
        nk_stroke_line(cv, x, (float)py, x, (float)(py + ph), 1, fcol(RL_OK));
        text_at(cv, x + 4, (float)py, fcol(RL_OK), "RX frame");
    }
    if (live) sprintf(s, "fs %d Hz  %.1f s shown  %d x %d, %d-point FFT  %d steps a second", eng.fs,
                      eng.fs ? (double)eng.spec_n / eng.fs : 0.0, cols, spec_show_rows, eng.spec_nfft, spec_rate());
    else sprintf(s, "fs %d Hz  %ld samples  %.2f s", eng.fs, eng.spec_n, eng.air_s);
    text_at(cv, (float)px, b.y + b.h - 16.0f, fcol(RL_DIM), s);
}

/* ---- call state: the links' trace, hsl_set_trace, drawn by the Event Log's Call flow and State chart views, and the
   protocol state machine charts of modes_tab.h, drawn there and by Help > Protocol charts */
#include "modes_tab.h"
#define CT_MAX 400
typedef struct { double t; short node, peer; char init, kind; char a[40], b[20]; } ct_ev;
static ct_ev ctv[CT_MAX];
static int ct_n, ct_head, ct_dirty;             /* the ring: ct_n events, the oldest at ct_head */
static int ct_view;                             /* Event Log: 0 timeline, 1 call flow, 2 state chart */
static const char *CT_VIEWS[3] = { "Timeline", "Call flow", "State chart" };

static void ct_hook(void *u, int node, int peer, int init, int kind, const char *a, const char *b)
{
    ct_ev *e;
    (void)u;
    if (ct_n == CT_MAX) { e = &ctv[ct_head]; ct_head = (ct_head + 1) % CT_MAX; }
    else e = &ctv[(ct_head + ct_n++) % CT_MAX];
    e->t = mono_s(); e->node = (short)node; e->peer = (short)peer; e->init = (char)init; e->kind = (char)kind;
    sprintf(e->a, "%.39s", a); sprintf(e->b, "%.19s", b);
    ct_dirty = 1;
}
static const ct_ev *ct_at(int i) { return &ctv[(ct_head + i) % CT_MAX]; }
static void ct_clear(void) { ct_n = 0; ct_head = 0; ct_dirty = 1; }

static int mc_find(const char *rules, const char *id)
{
    int i;
    for (i = 0; i < MC_NMACHINE; i++) if (!strcmp(MC_MACHINES[i].rules, rules) && !strcmp(MC_MACHINES[i].id, id)) return i;
    return -1;
}

static void mc_arrow(struct nk_command_buffer *cv, float x0, float y0, float x1, float y1, struct nk_color c)
{
    float dx = x1 - x0, dy = y1 - y0, l = (float)sqrt(dx * dx + dy * dy), ux, uy;
    if (l < 0.5f) return;
    ux = dx / l; uy = dy / l;
    nk_fill_triangle(cv, x1, y1, x1 - 8.0f * ux + 3.5f * uy, y1 - 8.0f * uy - 3.5f * ux, x1 - 8.0f * ux - 3.5f * uy,
                     y1 - 8.0f * uy + 3.5f * ux, c);
}

/* the lines of text, at (x, y), each FONT_H high; centred in w, or from x when w is 0 */
static void mc_lines(struct nk_command_buffer *cv, float x, float y, float w, const char *t, int from, int upto,
                     struct nk_color c)
{
    int k = 0;
    while (*t && k < upto) {
        const char *e = strchr(t, '\n');
        int n = e ? (int)(e - t) : (int)strlen(t);
        if (k >= from) {
            float tw = (float)(n * FONT_W), xx = w > 0.0f ? x + (w - tw) / 2.0f : x;
            nk_draw_text(cv, nk_rect(xx, y + (k - from) * FONT_H, tw + 2.0f, (float)FONT_H), t, n, ctx.style.font, nk_rgba(0, 0, 0, 0), c);
        }
        k++;
        t += n + (e ? 1 : 0);
    }
}

static int mc_nlines(const char *t) { int n = *t ? 1 : 0; for (; *t; t++) n += *t == '\n'; return n; }

/* Help > Tutorial's page now, MC_PAGES; the page of machine m's state sid, its map for "", -1 when it has none */
static int tut_pg;
static int mc_page_of(int m, const char *sid)
{
    int i;
    for (i = 0; i < MC_NPAGE; i++) if (MC_PAGES[i].m == m && !strcmp(MC_PAGES[i].state, sid)) return i;
    return -1;
}

/* the lines t takes wrapped at cpr characters a line, breaking at spaces as nk_label_wrap does */
static int mc_wraps(const char *t, int cpr)
{
    int n = 1, col = 0, w;
    if (cpr < 8) cpr = 8;
    while (*t) {
        for (w = 0; t[w] && t[w] != ' '; w++) ;
        if (col && col + 1 + w > cpr) { n++; col = 0; }
        col += (col ? 1 : 0) + w;
        while (col > cpr) { n++; col -= cpr; }
        t += w;
        while (*t == ' ') t++;
    }
    return n;
}

/* chart M with its top left at (ox, oy); cur, the state now, filled; seen, the states passed this run, outlined.
   The state under the mouse shows its tip, and a click on it sets *hit to its id when hit is given.
   Returns the y of cur's box, -1 when cur is not on the chart */
static float mc_draw(struct nk_command_buffer *cv, const mc_machine *M, float ox, float oy, const char *cur, const char *seen,
                     const char **hit)
{
    int i, k;
    float cur_y = -1.0f;
    for (i = 0; i < M->ne; i++) {
        const mc_edge *e = &MC_EDGES[M->e0 + i];
        const short *p = &MC_PTS[2 * e->p0];
        struct nk_color c = e->style == 'f' ? C_BAD : e->style == 'd' ? C_DIM : C_TXT;
        for (k = 1; k < e->np; k++)
            if (e->style != 'd' || k % 2) nk_stroke_line(cv, ox + p[2 * k - 2], oy + p[2 * k - 1], ox + p[2 * k], oy + p[2 * k + 1], 1.0f, c);
        if (e->arrow && e->np > 1)
            mc_arrow(cv, ox + p[2 * e->np - 4], oy + p[2 * e->np - 3], ox + p[2 * e->np - 2], oy + p[2 * e->np - 1], c);
        mc_lines(cv, ox + e->lx, oy + e->ly, 0.0f, e->text, 0, 99, e->style == 'f' ? C_BAD : C_DIM);
    }
    for (i = 0; i < M->ns; i++) {
        const mc_state *s = &MC_STATES[M->s0 + i];
        struct nk_rect r = nk_rect(ox + s->x, oy + s->y, (float)s->w, (float)s->h);
        struct nk_color fill = C_FIELD, edge = C_EDGE, txt = C_TXT;
        int on = cur && !strcmp(cur, s->id), was = seen && strstr(seen, s->id) != 0, nl = mc_nlines(s->text), nd = s->n_desc;
        if (s->kind == 'i') { nk_fill_circle(cv, nk_rect(ox + s->x - 5, oy + s->y - 5, 10, 10), C_TXT); continue; }
        if (s->kind == 'a') { mc_lines(cv, r.x - r.w / 2, r.y - 6, r.w, s->text, 0, 1, C_DIM); continue; }
        if (!strcmp(s->id, "failed")) fill = mix(C_FIELD, C_BAD, 120);
        else if (!strcmp(s->id, "done") || !strcmp(s->id, "up")) fill = mix(C_FIELD, C_OK, 120);
        else if (s->role == 'i') fill = mix(C_FIELD, C_ACC, 90);
        else if (s->role == 'r') fill = mix(C_FIELD, C_HEAT2, 90);
        if (on) { fill = C_ACC; txt = C_BG; cur_y = r.y; }
        nk_fill_rect(cv, r, 8.0f, fill);
        nk_stroke_rect(cv, r, 8.0f, on || was ? 2.0f : 1.0f, was && !on ? C_OK : edge);
        if (s->kind == 'f') nk_stroke_rect(cv, nk_rect(r.x + 3, r.y + 3, r.w - 6, r.h - 6), 6.0f, 1.0f, edge);
        mc_lines(cv, r.x, r.y + 8, r.w, s->text, 0, 1 + nd, txt);
        if (nl > 1) nk_stroke_line(cv, r.x + 4, r.y + 8 + FONT_H, r.x + r.w - 4, r.y + 8 + FONT_H, 1.0f, on ? C_BG : C_EDGE);
        if (nl > 1 + nd) {
            float yy = r.y + 8 + (1 + nd) * FONT_H;
            nk_stroke_line(cv, r.x + 4, yy, r.x + r.w - 4, yy, 1.0f, on ? C_BG : C_EDGE);
            mc_lines(cv, r.x + 8, yy + 1, 0.0f, s->text, 1 + nd, nl, txt);
        }
        if (s->tip[0] && nk_input_is_mouse_hovering_rect(&ctx.input, r) && nk_tooltip_begin(&ctx, 380.0f)) {
            nk_layout_row_dynamic(&ctx, (float)(FONT_H + 2) * (float)(1 + (int)strlen(s->tip) / 58), 1);
            nk_label_wrap(&ctx, s->tip);
            nk_tooltip_end(&ctx);
        }
        if (hit && nk_input_is_mouse_click_in_rect(&ctx.input, NK_BUTTON_LEFT, r)) *hit = s->id;
    }
    return cur_y;
}

/* the newest link in the trace: its peer, where its run begins, its handshake state now and the states it passed */
static int ct_link(int *peer, char *cur, char *seen, int seen_cap)
{
    int i, start = -1;
    *peer = -1; cur[0] = 0; seen[0] = 0;
    for (i = ct_n - 1; i >= 0 && start < 0; i--) {
        const ct_ev *e = ct_at(i);
        if (*peer < 0) *peer = e->peer;
        if (e->peer == *peer && e->kind == HSL_TR_START) start = i;
    }
    if (*peer < 0) return -1;
    if (start < 0) start = 0;
    for (i = start; i < ct_n; i++) {
        const ct_ev *e = ct_at(i);
        if (e->peer != *peer) continue;
        if (e->kind == HSL_TR_STATE) {
            sprintf(cur, "%.19s", e->b);
            if ((int)(strlen(seen) + strlen(e->b) + 2) < seen_cap) { strcat(seen, e->b); strcat(seen, " "); }
        }
        if (e->kind == HSL_TR_UP && !cur[0]) strcpy(cur, "done");
    }
    return start;
}

/* the Call flow view: this station's line, one line a peer, a row an event, oldest at the top */
#define CT_ROW 18
#define CT_MAXLANE 5
static void plot_callflow(struct nk_rect b, int lanes, const int *lane_peer)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    float xs = b.x + 92.0f, gap = lanes ? (b.w - 92.0f - 120.0f) / (float)lanes : 0.0f, y;
    double t0 = ct_n ? ct_at(0)->t : 0.0;
    char s[96];
    int i, k;
    if (gap < 160.0f) gap = 160.0f;
    if (ct_n) sprintf(s, "this station, node %d", ct_at(0)->node); else strcpy(s, "this station");
    nk_fill_rect(cv, nk_rect(xs - 75, b.y + 2, 150, 18), 4.0f, mix(C_FIELD, C_ACC, 110));
    nk_draw_text(cv, nk_rect(xs - 72, b.y + 4, 144, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_TXT);
    nk_stroke_line(cv, xs, b.y + 20, xs, b.y + b.h, 1.0f, C_EDGE);
    for (k = 0; k < lanes; k++) {
        float xp = xs + gap * (float)(k + 1);
        if (lane_peer[k] == 15) strcpy(s, "any station"); else sprintf(s, "peer, node %d", lane_peer[k]);
        nk_fill_rect(cv, nk_rect(xp - 60, b.y + 2, 120, 18), 4.0f, mix(C_FIELD, C_HEAT2, 110));
        nk_draw_text(cv, nk_rect(xp - 57, b.y + 4, 114, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_TXT);
        nk_stroke_line(cv, xp, b.y + 20, xp, b.y + b.h, 1.0f, C_EDGE);
    }
    for (i = 0; i < ct_n; i++) {
        const ct_ev *e = ct_at(i);
        float xp = xs + gap;
        y = b.y + 28.0f + (float)(i * CT_ROW);
        for (k = 0; k < lanes; k++) if (lane_peer[k] == e->peer) xp = xs + gap * (float)(k + 1);
        if (lanes >= CT_MAXLANE && k == lanes) xp = xs + gap * (float)lanes;
        sprintf(s, "%7.1f s", e->t - t0);
        nk_draw_text(cv, nk_rect(b.x + 2, y, 60, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_DIM);
        switch (e->kind) {
        case HSL_TR_START:
            sprintf(s, "handshake as %s", e->a);
            nk_draw_text(cv, nk_rect(xs + 8, y, (float)(strlen(s) * FONT_W) + 2, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_ACC);
            break;
        case HSL_TR_STATE: {
            float tw = (float)(strlen(e->b) * FONT_W) + 10.0f;
            struct nk_color c = !strcmp(e->b, "failed") ? C_BAD : !strcmp(e->b, "done") ? C_OK : C_ACC;
            nk_fill_rect(cv, nk_rect(xs - tw / 2, y, tw, 16), 6.0f, c);
            nk_draw_text(cv, nk_rect(xs - tw / 2 + 5, y + 1, tw, 15), e->b, (int)strlen(e->b), ctx.style.font, nk_rgba(0, 0, 0, 0), C_BG);
            break;
        }
        case HSL_TR_TIMEOUT:
            sprintf(s, "timeout in %s", e->a);
            nk_draw_text(cv, nk_rect(b.x + 64, y, xs - b.x - 70, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_BAD);
            break;
        case HSL_TR_TX: case HSL_TR_RX: {
            float xa = e->kind == HSL_TR_TX ? xs : xp, xb = e->kind == HSL_TR_TX ? xp : xs, tw = (float)(strlen(e->a) * FONT_W);
            nk_stroke_line(cv, xa, y + 12, xb, y + 12, 1.5f, C_TXT);
            mc_arrow(cv, xa, y + 12, xb, y + 12, C_TXT);
            nk_draw_text(cv, nk_rect((xs + xp) / 2 - tw / 2, y - 2, tw + 2, 14), e->a, (int)strlen(e->a), ctx.style.font, nk_rgba(0, 0, 0, 0),
                         e->kind == HSL_TR_TX ? C_ACC : C_OK);
            break;
        }
        case HSL_TR_UP:
            sprintf(s, "link up%s%s", e->a[0] ? ", " : "", e->a);
            nk_draw_text(cv, nk_rect(xs + 8, y, 200, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_OK);
            break;
        case HSL_TR_FAIL:
            sprintf(s, "failed: %.40s", e->a);
            nk_draw_text(cv, nk_rect(xs + 8, y, 300, 16), s, (int)strlen(s), ctx.style.font, nk_rgba(0, 0, 0, 0), C_BAD);
            break;
        }
    }
}

/* the Event Log's call views: Call flow or State chart of the links' trace, in a scrolling group */
static void ui_callview(float h)
{
    static char last_cur[24];
    int lane_peer[CT_MAXLANE], lanes = 0, i, k, peer, m = mc_find("link.handshake", "handshake");
    char cur[24], seen[200];
    for (i = 0; i < ct_n && lanes < CT_MAXLANE; i++) {
        for (k = 0; k < lanes && lane_peer[k] != ct_at(i)->peer; k++) ;
        if (k == lanes) lane_peer[lanes++] = ct_at(i)->peer;
    }
    if (ct_view == 1) {
        if (follow && ct_dirty) { nk_group_set_scroll(&ctx, "callflow", 0, 1000000); ct_dirty = 0; }
        nk_layout_row_dynamic(&ctx, h, 1);
        reg("callflow");
        if (nk_group_begin(&ctx, "callflow", NK_WINDOW_BORDER)) {
            struct nk_rect r;
            nk_layout_row_dynamic(&ctx, 36.0f + (float)(ct_n * CT_ROW), 1);
            if (nk_widget(&r, &ctx)) {
                if (!ct_n) {
                    const char *t = "No call state yet: it fills in when an OFDM link handshakes. A broadcast or stream has none.";
                    nk_draw_text(nk_window_get_canvas(&ctx), nk_rect(r.x + 8, r.y + 8, r.w - 16, 16), t, (int)strlen(t), ctx.style.font,
                                 nk_rgba(0, 0, 0, 0), C_DIM);
                } else plot_callflow(r, lanes, lane_peer);
            }
            nk_group_end(&ctx);
        }
        return;
    }
    ct_link(&peer, cur, seen, (int)sizeof seen);
    if (follow && strcmp(cur, last_cur) && m >= 0) {
        const mc_machine *M = &MC_MACHINES[m];
        for (i = 0; i < M->ns; i++) if (!strcmp(MC_STATES[M->s0 + i].id, cur)) {
            int sx = MC_STATES[M->s0 + i].x - 200, sy = MC_STATES[M->s0 + i].y - 60;
            nk_group_set_scroll(&ctx, "callstate", (nk_uint)(sx > 0 ? sx : 0), (nk_uint)(sy > 0 ? sy : 0));
        }
        strcpy(last_cur, cur);
    }
    nk_layout_row_dynamic(&ctx, h, 1);
    reg("callstate");
    if (nk_group_begin(&ctx, "callstate", NK_WINDOW_BORDER)) {
        struct nk_rect r;
        if (m < 0) {
            nk_layout_row_dynamic(&ctx, 18, 1);
            nk_label_colored(&ctx, "No chart: modes_tab.h has no link.handshake machine.", NK_TEXT_LEFT, C_DIM);
        } else {
            nk_layout_row_static(&ctx, (float)MC_MACHINES[m].h + 20.0f, MC_MACHINES[m].w + 20, 1);
            if (nk_widget(&r, &ctx)) mc_draw(nk_window_get_canvas(&ctx), &MC_MACHINES[m], r.x + 10, r.y + 10, cur[0] ? cur : 0, seen, 0);
        }
        nk_group_end(&ctx);
    }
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

/* the BAT the link negotiated: our TX table as the peer's probe graded it; *n 0 when no link is up */
static int link_bat(int *bat, int cap, int *n)
{
    hsl *lk = hsk ? hsk : msk ? msh_link(msk) : 0;
    hsl_status q;
    *n = 0;
    if (!lk || hsl_poll(lk, mono_s()) != HSL_UP) return 0;
    hsl_get(lk, &q);
    if (q.n_data <= 0 || q.n_data > cap) return 0;
    hsw_bytes_to_bat(q.my_tx_bat, q.my_tx_len, q.n_data, bat);   /* a size mismatch zero-fills and carries on, as Python */
    *n = q.n_data;
    return 1;
}

static void plot_bat(struct nk_rect b)
{
    struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
    static int lb[2048];
    int i, n = eng.n_bins, sum = 0, from_link = link_bat(lb, 2048, &n);
    const int *bt = from_link ? lb : eng.bat;
    float bw, bh;
    char s[160];

    nk_fill_rect(cv, b, 0, C_FIELD);
    nk_stroke_rect(cv, b, 0, 1, C_EDGE);
    if (!from_link) n = eng.n_bins;
    for (i = 0; i < n; i++) sum += bt[i];
    if (from_link) sprintf(s, "bits per data carrier: %d carriers, %d bit/symbol (our TX table from the peer's probe)", n, sum);
    else sprintf(s, "bits per data carrier: %d carriers, %d bit/symbol (flat table: no OFDM link up)", n, sum);
    text_at(cv, b.x + 8, b.y + 6, C_ACC, s);
    if (n <= 0) return;
    bw = (b.w - 20.0f) / (float)n;
    for (i = 0; i < n; i++) {
        bh = (float)bt[i] * (b.h - 60.0f) / 6.0f;
        nk_fill_rect(cv, nk_rect(b.x + 10.0f + bw * (float)i, b.y + b.h - 24.0f - bh, bw > 2.0f ? bw - 1.0f : bw, bh), 0, bat_color(bt[i]));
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

/* popups, every menu and combo list: never past the bottom of the window.  One takes at most POP_FRAC of the window's
 * height and what is left under its header, and longer content scrolls inside it.  pop_v sizes the popup of the next
 * widget, so it is called just before that menu or combo. */
#define POP_FRAC 0.8f
#define POP_MIN_H 60.0f
static struct nk_vec2 pop_v(float w, float want)
{
    struct nk_rect b = nk_widget_bounds(&ctx);
    float cap = (float)wh * POP_FRAC, room = (float)wh - (b.y + b.h) - 4.0f;
    if (room < cap) cap = room;
    if (cap < POP_MIN_H) cap = POP_MIN_H;
    return nk_vec2(w, want < cap ? want : cap);
}

/* a dialog's rectangle on a new layout size, Settings > UI > Size or a window resize: Nuklear keeps a window's first
 * bounds, so an open dialog is fitted again.  Each dialog is at most the window less DLG_MARGIN around it, and its
 * content scrolls past that. */
enum { DF_SETTINGS, DF_INFO, DF_PICK, DF_N };
static void dlg_fit(int id, const char *name, struct nk_rect r)
{
    static int seen_w[DF_N], seen_h[DF_N], seen_dlg[DF_N];
    if ((seen_w[id] != ww || seen_h[id] != wh || seen_dlg[id] != dlg) && nk_window_find(&ctx, name)) nk_window_set_bounds(&ctx, name, r);
    seen_w[id] = ww; seen_h[id] = wh; seen_dlg[id] = dlg;
}

static void ui_menu(unsigned fl)
{
    char s[80];
    if (nk_begin(&ctx, "bar-menu", nk_rect(0, 0, (float)ww, MENU_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        int i;
        nk_menubar_begin(&ctx);
        nk_layout_row_begin(&ctx, NK_STATIC, 22, 5);
        nk_layout_row_push(&ctx, 50);
        reg("menu.File");
        if (nk_menu_begin_label(&ctx, "File", NK_TEXT_LEFT, pop_v(200, 4 * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            reg("menu.File.Open Settings");
            if (nk_menu_item_label(&ctx, "Open Settings...      Ctrl+O", NK_TEXT_LEFT)) open_settings();
            reg("menu.File.Save Settings");
            if (nk_menu_item_label(&ctx, "Save Settings...      Ctrl+S", NK_TEXT_LEFT)) save_settings();
            reg("menu.Help.Open capture folder");
            if (nk_menu_item_label(&ctx, "Open capture folder", NK_TEXT_LEFT)) {
                char root[512], m[560];
                diag_root(root, sizeof root);
                sprintf(m, "capture folder: %.500s", root); logf1(m);
            }
            reg("menu.File.Exit");
            if (nk_menu_item_label(&ctx, "Exit                  Ctrl+Q", NK_TEXT_LEFT)) quit = 1;
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 50);
        reg("menu.Edit");
        if (nk_menu_begin_label(&ctx, "Edit", NK_TEXT_LEFT, pop_v(200, 70))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            reg("menu.Edit.Copy status");
            if (nk_menu_item_label(&ctx, "Copy status          Ctrl+C", NK_TEXT_LEFT)) logf1(status);
            reg("menu.Edit.Send ID now");
            if (nk_menu_item_label(&ctx, "Send ID now          Ctrl+I", NK_TEXT_LEFT)) do_send("DE NE0K");
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 70);
        reg("menu.Settings");
        {   /* SETMENU: the menu's order and nesting, a child indented under its heading; a heading with no page opens
               the first page under it */
            int nm = 0;
            for (i = 0; SETMENU[i].depth >= 0; i++) nm += SETMENU[i].in_menu;
            if (nk_menu_begin_label(&ctx, "Settings", NK_TEXT_LEFT, pop_v(220, (float)(nm * 26 + 8)))) {
                nk_layout_row_dynamic(&ctx, 22, 1);
                for (i = 0; SETMENU[i].depth >= 0; i++) {
                    const SetMenu *m = &SETMENU[i];
                    int pg = m->page, j;
                    if (!m->in_menu) continue;
                    for (j = i + 1; pg < 0 && SETMENU[j].depth > m->depth; j++) pg = SETMENU[j].page;
                    sprintf(s, "%s%s%s%s", m->depth ? "   " : "", m->depth > 1 ? "   " : "", m->depth ? "- " : "", m->label);
                    if (m->page >= 0) strcat(s, "...");
                    reg2("menu.Settings", SETMENU[i].name);
                    if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT) && pg >= 0) open_dialog(1, pg);
                }
                nk_menu_end(&ctx);
            }
        }
        nk_layout_row_push(&ctx, 50);
        reg("menu.View");
        if (nk_menu_begin_label(&ctx, "View", NK_TEXT_LEFT, pop_v(280, 9 * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            sprintf(s, "[%c] I/O", show_io ? 'x' : ' ');
            reg("menu.View.I/O");
            if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) show_io = !show_io;
            sprintf(s, "[%c] Event overlay on spectrograph", overlay ? 'x' : ' ');
            reg("menu.View.Event overlay");
            if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) overlay = !overlay;
            reg("menu.View.Clear events");
            if (nk_menu_item_label(&ctx, "Clear events", NK_TEXT_LEFT)) { nev = 0; ct_clear(); }
            for (i = 0; i < 4; i++) {
                sprintf(s, "(%c) %s", tab == i ? '*' : ' ', TABN[i]);
                reg2("menu.View", TABN[i]);
                if (nk_menu_item_label(&ctx, s, NK_TEXT_LEFT)) tab = i;
            }
            reg("menu.View.Reset layout");
            if (nk_menu_item_label(&ctx, "Reset layout", NK_TEXT_LEFT)) { tab = 0; show_io = 1; dlg = 0; }
            reg("menu.View.Setting help");
            if (nk_menu_item_label(&ctx, "Setting help         Ctrl+Shift+H", NK_TEXT_LEFT)) logf1("setting help: not in the C89 demo (see Settings pages)");
            nk_menu_end(&ctx);
        }
        nk_layout_row_push(&ctx, 50);
        reg("menu.Help");
        if (nk_menu_begin_label(&ctx, "Help", NK_TEXT_LEFT, pop_v(280, 6 * 26 + 8))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            reg("menu.Help.Tutorial");
            if (nk_menu_item_label(&ctx, "Tutorial...", NK_TEXT_LEFT)) open_dialog(7, 0);
            reg("menu.Help.Protocol charts");
            if (nk_menu_item_label(&ctx, "Protocol charts...", NK_TEXT_LEFT)) open_dialog(6, 0);
            reg("menu.View.Inspect UI names");
            if (nk_menu_item_label(&ctx, "Inspect UI names     Ctrl+Shift+I", NK_TEXT_LEFT)) open_dialog(4, 0);
            reg("menu.Help.Save diagnostic bundle");
            if (nk_menu_item_label(&ctx, "Save diagnostic bundle...", NK_TEXT_LEFT)) logf1("diagnostic bundle: not in the C89 demo");
            reg("menu.Help.Calibrate");
            if (nk_menu_item_label(&ctx, "Calibrate...", NK_TEXT_LEFT)) open_dialog(5, 0);
            reg("menu.Help.About");
            if (nk_menu_item_label(&ctx, "About NE0K Modem", NK_TEXT_LEFT)) open_dialog(2, 0);
            nk_menu_end(&ctx);
        }
        nk_layout_row_end(&ctx);
        nk_menubar_end(&ctx);
    }
    nk_end(&ctx);
}

/* one item of a mode menu: greyed with its reason as the tooltip when the mode table rules it out; 1 = picked */
static int mode_item(const char *label, const char *why, int on, int radio)
{
    struct nk_rect b = nk_widget_bounds(&ctx);
    int hit;
    if (why[0]) {
        if (nk_input_is_mouse_hovering_rect(&ctx.input, b)) nk_tooltip(&ctx, why);
        nk_widget_disable_begin(&ctx);
        if (radio) nk_option_label(&ctx, label, on); else nk_combo_item_label(&ctx, label, NK_TEXT_LEFT);
        nk_widget_disable_end(&ctx);
        return 0;
    }
    if (radio) { hit = nk_option_label(&ctx, label, on); return hit && !on; }
    return nk_combo_item_label(&ctx, label, NK_TEXT_LEFT);
}

/* a setting's radio rows under a menu option (modesel submenus): vals / labs "a|b" */
static void mode_sub_rows(const char *key, const char *vals, const char *labs)
{
    char v[8][24], l[8][24], s[200];
    int nv = split_choices(vals, v, 8), j, k = sf_find(key);
    split_choices(labs, l, 8);
    for (j = 0; j < nv && k >= 0; j++)
        if (mode_item(l[j], "", !strcmp(setv[k], v[j]), 1)) {
            ms_put(0, key, v[j]); mode_sync(0);
            sprintf(s, "mode: %.60s %.40s", key, v[j]); logf1(s);
        }
}

/* the top bar menu of axis ax: its options, then the submenus of the option in use (DSP > OFDM: the waveform) */
static void mode_combo(int ax, const char *name, float popw)
{
    char cur[80], why[300];
    int o, a2, po, i, n;
    const char *key, *vals, *labs;
    sprintf(cur, "%.60s%s", ms_label(ax, msel[ax]), mexact ? "" : " *");
    reg(name);
    if (!ms_in_menu(ax, msel[ax])) {                     /* n/a: this link type has no link mode */
        nk_widget_disable_begin(&ctx);
        if (nk_combo_begin_label(&ctx, cur, pop_v(popw, 40))) nk_combo_end(&ctx);
        nk_widget_disable_end(&ctx);
        return;
    }
    if (!nk_combo_begin_label(&ctx, cur, pop_v(popw, 300))) return;
    nk_layout_row_dynamic(&ctx, 20, 1);
    for (o = 0; o < ms_nopt(ax); o++) {
        if (!ms_in_menu(ax, o)) continue;
        if (mode_item(ms_label(ax, o), ms_why_not(msel, ax, o), 0, 0) && mode_pick(ax, o, why, (int)sizeof why) != 0) logf1(why);
    }
    for (a2 = 0; a2 < MS_NAXES; a2++)                    /* child axes shown under the option in use */
        if (ms_parent(a2, &po) == ax && po == msel[ax]) {
            nk_label_colored(&ctx, ms_axis_label(a2), NK_TEXT_LEFT, C_DIM);
            for (o = 0; o < ms_nopt(a2); o++)
                if (ms_in_menu(a2, o) && mode_item(ms_label(a2, o), ms_why_not(msel, a2, o), msel[a2] == o, 1) &&
                    mode_pick(a2, o, why, (int)sizeof why) != 0) logf1(why);
        }
    n = ms_nsub(ax, msel[ax]);
    if (n) nk_label_colored(&ctx, ms_label(ax, msel[ax]), NK_TEXT_LEFT, C_DIM);
    for (i = 0; i < n; i++) if (ms_sub(ax, msel[ax], i, &key, &vals, &labs)) mode_sub_rows(key, vals, labs);
    nk_combo_end(&ctx);
}

/* bar-status: a label and a menu per mode axis that has no parent, Modem, DSP, Link type, Link mode, and nothing else
 * (ui_layout.json).  The status message is in the status bar, ui_statusbar; the loopback SNR is in Audio I/O. */
static void ui_status(unsigned fl)
{
    static const float rat[8] = { 0.06f, 0.15f, 0.04f, 0.17f, 0.08f, 0.18f, 0.08f, 0.24f };
    static const char *NAME[MS_NAXES] = { "modem-combo", "dsp-combo", "waveform-combo", "linktype-combo", "linkmode-combo" };
    static const float POPW[MS_NAXES] = { 140, 170, 170, 160, 210 };
    int a;
    if (nk_begin(&ctx, "bar-status", nk_rect(0, MENU_H, (float)ww, STAT_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 8, rat);
        for (a = 0; a < MS_NAXES; a++) {
            if (ms_parent(a, 0) >= 0) continue;
            nk_label_colored(&ctx, ms_axis_label(a), NK_TEXT_LEFT, C_DIM);
            mode_combo(a, NAME[a], POPW[a]);
        }
    }
    nk_end(&ctx);
}

/* the status bar, the bottom row: the status message, as the Qt app's statusbar shows it */
static void ui_statusbar(unsigned fl)
{
    if (nk_begin(&ctx, "statusbar", nk_rect(0, (float)(wh - SB_H), (float)ww, SB_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        nk_layout_row_dynamic(&ctx, 16, 1);
        reg("message"); nk_label_colored(&ctx, status, NK_TEXT_LEFT, power ? C_OK : C_DIM);
    }
    nk_end(&ctx);
}

/* a side-panel section: a title bar with a ^ (open: click folds it) / v (folded: click opens it) triangle, then the
 * section's own group of h pixels.  1 = open: draw the contents and nk_group_end() */
static const char *sec_name[NSEC];               /* each section's sec- name, for Inspect to open it */
static int sec_begin(int id, const char *title, const char *name, int h)
{
    struct nk_color bar = mix(C_FIELD, C_TXT, 35);
    nk_layout_row_dynamic(&ctx, 20, 1);
    reg(name);
    sec_name[id] = name;
    nk_style_push_style_item(&ctx, &ctx.style.button.normal, nk_style_item_color(bar));
    nk_style_push_color(&ctx, &ctx.style.button.text_normal, C_TXT);
    nk_style_push_color(&ctx, &ctx.style.button.text_hover, C_TXT);
    if (nk_button_symbol_label(&ctx, sec_open[id] ? NK_SYMBOL_TRIANGLE_UP : NK_SYMBOL_TRIANGLE_DOWN, title, NK_TEXT_RIGHT))
        sec_open[id] = !sec_open[id];
    nk_style_pop_color(&ctx); nk_style_pop_color(&ctx); nk_style_pop_style_item(&ctx);
    if (!sec_open[id]) return 0;
    if (h <= 0) return 1;                             /* the caller lays out the contents itself (the spectrograph) */
    nk_layout_row_dynamic(&ctx, (float)(h - 24), 1);
    return nk_group_begin(&ctx, title, NK_WINDOW_BORDER | NK_WINDOW_NO_SCROLLBAR);
}

/* the FPU check, run once at start and again by the FPU command: the log gets the verdict and each failed check */
static void fpu_check(void)
{
    char m[400];
    int i;
    fpc_run(&fpu, getenv("NE0K_FPU_INJECT"));
    sprintf(m, "fpu check: %.300s", fpu.summary); logf1(m);
    for (i = 0; i < fpu.n; i++)
        if (!fpu.chk[i].ok) { sprintf(m, "fpu check: %s FAILED: %.300s", fpu.chk[i].name, fpu.chk[i].detail); logf1(m); }
    if (!fpu.ok) logf1("fpu check: WARNING: this CPU or emulator computes wrong floating point results; the modem may decode nothing or garbage");
}

static void ui_io(int top, int ph, unsigned fl)
{
    char s[100];
    int sel;
    if (nk_begin(&ctx, "dock-io", nk_rect(0, (float)top, DOCK_W, (float)ph), NK_WINDOW_BORDER | fl)) {
        static const float rat2[2] = { 0.16f, 0.84f };
        nk_size lvl;

        if (sec_begin(SEC_IOT, "I/O Type", "sec-io_type", 84)) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            reg_k("io_type", "output.io_type");
            sel = iotsel;
            if (nk_combo_begin_label(&ctx, IOT[iotsel], pop_v(220, 130))) {
                static const char *IOV[NIOT] = { "loopback", "audio" };
                int o;
                nk_layout_row_dynamic(&ctx, 20, 1);
                for (o = 0; o < NIOT; o++) if (mode_item(IOT[o], ms_gate_why(msel, "output.io_type", IOV[o]), 0, 0)) sel = o;
                nk_combo_end(&ctx);
            }
            if (sel != iotsel) {
                int k = sf_find("output.io_type");
                iotsel = sel; sprintf(s, "I/O type: %s%s", IOT[sel], live ? " (used at the next Open audio)" : ""); logf1(s);
                if (k >= 0) strcpy(setv[k], sel ? "audio" : "loopback");
            }
            nk_layout_row_dynamic(&ctx, 18, 1);
            ms_summary(msel, s, (int)sizeof s);
            reg("mode"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, mexact ? C_DIM : C_BAD);
            nk_group_end(&ctx);
        }
        if (sec_begin(SEC_AUDIO, "Audio I/O", "sec-audio", fpu.ok ? 354 : 414)) {
            char rxa[220], txa[220], er[300], sa[2][220], sw[2][40];
            int sl[2];
            ds_ready();
            for (sel = 0; sel < 2; sel++) {       /* a slot or radio used for the modem: shown in place of the picker */
                sl[sel] = ds_addr(DS_MODEM, sel, sa[sel], sizeof sa[sel], sw[sel], sizeof sw[sel], er, sizeof er) > 0;
                if (sl[sel]) { char t[220]; sprintf(t, "%.30s: %.180s", sw[sel], sa[sel]); strcpy(sa[sel], t); }
            }
            nk_layout_row(&ctx, NK_DYNAMIC, 22, 2, rat2);
            if (live) { strncpy(rxa, aio_rx_addr(), 219); rxa[219] = 0; strncpy(txa, aio_tx_addr(), 219); txa[219] = 0; }
            else if (iotsel == 1 || io_resolve(rxa, txa, er, sizeof er) != 0) { strcpy(rxa, dev_rx); strcpy(txa, dev_tx); }
            nk_label_colored(&ctx, "RX", NK_TEXT_LEFT, C_DIM);
            reg("rx");
            if (!live && sl[0]) nk_label(&ctx, sa[0], NK_TEXT_LEFT);
            else if (!live && iotsel == 1 && ndev[0]) {
                sel = nk_combo(&ctx, dev_lp[0], ndev[0], dev_sel[0], 22, pop_v(420, 300));
                if (sel != dev_sel[0]) { dev_sel[0] = sel; strcpy(dev_rx, dev_adr[0][sel]); }
            } else nk_label(&ctx, rxa, NK_TEXT_LEFT);
            nk_label_colored(&ctx, "TX", NK_TEXT_LEFT, C_DIM);
            reg("tx");
            if (!live && sl[1]) nk_label(&ctx, sa[1], NK_TEXT_LEFT);
            else if (!live && iotsel == 1 && ndev[1]) {
                sel = nk_combo(&ctx, dev_lp[1], ndev[1], dev_sel[1], 22, pop_v(420, 300));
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
            {                                         /* the loopback demo's channel noise: no effect on open audio */
                static const float rs[3] = { 0.40f, 0.45f, 0.15f };
                char sn[16];
                int snr = (int)eng.snr_db;
                nk_layout_row(&ctx, NK_DYNAMIC, 20, 3, rs);
                nk_label_colored(&ctx, "Loopback SNR", NK_TEXT_LEFT, C_DIM);
                reg("snr-slider");
                snr = nk_slide_int(&ctx, -5, snr, 50, 1);
                eng.snr_db = (double)snr;
                sprintf(sn, "%d dB", snr);
                nk_label_colored(&ctx, sn, NK_TEXT_LEFT, live ? C_DIM : C_TXT);
            }
            if (!fpu.ok) {
                nk_layout_row_dynamic(&ctx, 34, 1);
                sprintf(s, "FPU %.90s", fpu.summary);
                reg("fpu_lbl"); nk_label_colored_wrap(&ctx, s, C_BAD);
                nk_layout_row_dynamic(&ctx, 18, 1);
                reg("fpu_hint"); nk_label_colored(&ctx, "modem results may be wrong", NK_TEXT_LEFT, C_BAD);
            }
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
                    sprintf(s, "css %s  pre %ld  frames %ld/%ld  pk %ld  t3 %ld t4 %ld", st.in_burst ? "RX" : st.busy ? "busy" : st.acquired ? "grid" : "scan",
                            st.syncs, st.frames, st.frames + st.frame_errors, st.packets, st.rescued, st.tier4);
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
                nk_layout_row_dynamic(&ctx, 22, 1);
                reg("cal_btn");
                if (nk_button_label(&ctx, cal_st == CS_LINK ? "Stop calibration" : "Calibrate link")) {
                    if (cal_st == CS_LINK) lc_stop();
                    else if (!live || power) logf1("link calibration needs the audio open and the modem off");
                    else if (cmd_cal_link("", -2, logf1)) {
                        sprintf(lc_last, "%d rounds %.0f s apart; press Calibrate link on the peer too", lc_rounds, lc_gap);
                        logf1(lc_last);
                    }
                }
                nk_layout_row_dynamic(&ctx, 18, 1);
                if (cal_st == CS_LINK) sprintf(s, "link cal: round %d/%d at n_fft %d", lc_rnd + 1, lc_rounds, lc_nf[lc_nfi < lc_nnf ? lc_nfi : 0]);
                else sprintf(s, "link cal: %.78s", lc_last);
                reg("cal_lbl"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, cal_st == CS_LINK ? C_OK : !strncmp(lc_last, "FAIL", 4) ? C_BAD : C_DIM);
            }
            nk_group_end(&ctx);
        }
        if (sec_begin(SEC_CPU, "CPU / DSP", "sec-cpu", 92)) {
            if (cpu_pct < 0.0) strcpy(s, "-"); else sprintf(s, "%.0f %%", cpu_pct);
            kv("cpu_pct", "CPU", s);
            if (cpu_pct < 0.0) strcpy(s, "-"); else sprintf(s, "%.0f %% of real time", dsp_pct);
            kv("dsp_pct", "DSP", s);
            if (cpu_pct < 0.0) strcpy(s, "-"); else sprintf(s, "%.0f %%", ui_pct);
            kv("ui_pct", "Drawing", s);
            nk_group_end(&ctx);
        }
        if (sec_begin(SEC_LINK, "Link Info", "sec-link_info", 192)) {
            kv("rx_rate", "RX Linkrate", "-");
            sprintf(s, "%.0f bit/s", eng.net_bps); kv("rx_bitrate", "RX Bitrate", eng.rx_ok ? s : "-");
            kv("tx_rate", "TX Linkrate", "-");
            sprintf(s, "%d msgs", eng.tx_msgs); kv("tx_bitrate", "TX Bitrate", s);
            sprintf(s, "%.0f %%", 100.0 * (double)(OFDM_DX_HDR + eng.cfg.ecc_bytes) / (double)(eng.cfg.chunk_bytes + eng.cfg.ecc_bytes)); kv("overhead", "% Overhead", s);
            sprintf(s, "EVM %.1f%%  errata %d", lastevm * 100.0, eng.info.errata); kv("detail", "Detail", eng.n_ch ? s : "-");
            sprintf(s, "%d lost", eng.retries); kv("link_retries", "Retries", s);
            nk_group_end(&ctx);
        }
        if (sec_begin(SEC_UART, "Serial uart info", "sec-uart", 186)) {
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
        if (sec_begin(SEC_UDP, "UDP port", "sec-udp", 162)) {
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

/* Settings > Ports, under the fields: the port shown, its link and TX rules lines, and the radio window with each
   channel on it marked, sdrsvc_spectrum.  Port 0 is the station the other pages set up */
static void ui_ports_live(void)
{
    static int psel = 1, rsel = 0;
    static char pb[4000];
    static float db[512];
    char s[300], *x, *y;
    int k, l, nch = 0;
    double lo = 0.0, rate = 0.0, chz[8], cbw = 0.0;
    nk_layout_row_dynamic(&ctx, 22, 1);
    nk_label_colored(&ctx, "Running now", NK_TEXT_LEFT, C_ACC);
    nk_layout_row_dynamic(&ctx, 22, 5);
    nk_label(&ctx, "Port", NK_TEXT_LEFT);
    reg("port_sel");
    for (k = 1; k < AIO_PORTS; k++) {
        nk_bool on = psel == k;
        sprintf(s, "%d%s", k, ports_on(k) ? " (on)" : "");
        if (nk_selectable_label(&ctx, s, NK_TEXT_LEFT, &on)) psel = k;
    }
    nk_label(&ctx, "", NK_TEXT_LEFT);
    l = ports_info(psel, pb, (int)sizeof pb);
    nk_layout_row_dynamic(&ctx, 16, 1);
    reg("port_info");
    for (x = pb; l > 0 && *x; x = y + 1) { y = strchr(x, '\n'); if (!y) break; *y = 0; nk_label(&ctx, x, NK_TEXT_LEFT); }
    if (sdrsvc_status(pb, (int)sizeof pb) > 0) {
        nk_layout_row_dynamic(&ctx, 16, 1);
        for (x = pb; *x; x = y + 1) { y = strchr(x, '\n'); if (!y) break; *y = 0; nk_label_colored(&ctx, x, NK_TEXT_LEFT, C_DIM); }
    }
    nk_layout_row_dynamic(&ctx, 22, 1 + SDRSVC_MAX_RADIOS);
    nk_label(&ctx, "Radio", NK_TEXT_LEFT);
    reg("radio_sel");                            /* 0 .. 3 opened here, 4 .. 7 through sdrd */
    for (k = 0; k < SDRSVC_MAX_RADIOS; k++) { nk_bool on = rsel == k; sprintf(s, "%d", k); if (nk_selectable_label(&ctx, s, NK_TEXT_LEFT, &on)) rsel = k; }
    nk_layout_row_dynamic(&ctx, 140, 1);
    reg("radio_spec");
    {
        struct nk_rect b;
        if (nk_widget(&b, &ctx)) {
            struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
            nk_fill_rect(cv, b, 0, C_BG); nk_stroke_rect(cv, b, 0, 1, C_EDGE);
            if (!sdrsvc_spectrum(rsel, db, 512, &lo, &rate, chz, 8, &nch, &cbw) || rate <= 0.0) {
                nk_draw_text(cv, nk_rect(b.x + 6, b.y + 6, b.w - 12, 18), "no radio in this slot", 21, ctx.style.font, C_BG, C_DIM);
            } else {
                int i;
                float px = 0.0f, py = 0.0f;
                for (i = 0; i < nch; i++) {      /* each channel's pass band, shaded */
                    float x0 = b.x + (float)((chz[i] - cbw / 2 - (lo - rate / 2)) / rate) * b.w;
                    float x1 = b.x + (float)((chz[i] + cbw / 2 - (lo - rate / 2)) / rate) * b.w;
                    if (x0 < b.x) x0 = b.x;
                    if (x1 > b.x + b.w) x1 = b.x + b.w;
                    if (x1 > x0) nk_fill_rect(cv, nk_rect(x0, b.y, x1 - x0, b.h), 0, mix(C_BG, C_ACC, 60));
                }
                for (i = 0; i < 512; i++) {      /* -120 .. 0 dBFS */
                    float v = db[i] < -120.0f ? -120.0f : db[i] > 0.0f ? 0.0f : db[i];
                    float xx = b.x + b.w * i / 511.0f, yy = b.y + b.h * (-v / 120.0f);
                    if (i) nk_stroke_line(cv, px, py, xx, yy, 1.0f, C_OK);
                    px = xx; py = yy;
                }
                sprintf(s, "LO %.3f MHz, %.0f kS/s, %d channel%s", lo / 1e6, rate / 1e3, nch, nch == 1 ? "" : "s");
                nk_draw_text(cv, nk_rect(b.x + 6, b.y + 4, b.w - 12, 18), s, (int)strlen(s), ctx.style.font, C_BG, C_DIM);
            }
        }
    }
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
    char s[240];
    int i;
    float plot_h;

    if (!nk_begin(&ctx, "dock-center", nk_rect((float)x, (float)top, (float)pw, (float)ph), NK_WINDOW_BORDER | NK_WINDOW_NO_SCROLLBAR | fl)) { nk_end(&ctx); return; }
    nk_layout_row_dynamic(&ctx, 26, 4);
    for (i = 0; i < 4; i++) tab_button(i);

    plot_h = (float)ph - 8.0f - 26.0f - 26.0f - 22.0f - 6.0f * 4.0f + 14.0f;
    if (plot_h < 60.0f) plot_h = 60.0f;

    if (tab == 0 && (!sf_bool("ui.spectrograph") || !sec_begin(SEC_SPEC, "Spectrograph", "sec-spectro", 0))) {
        nk_layout_row_dynamic(&ctx, plot_h + 2.0f, 1);   /* off or folded: the space stays, empty; off hides the title bar too */
        nk_spacing(&ctx, 1);
    } else if (tab == 0) {               /* SpectroView: floor / ceil / max Hz / overlay */
        static const float rat[8] = { 0.10f, 0.15f, 0.10f, 0.15f, 0.10f, 0.15f, 0.25f, 0.0f };
        plot_h -= 24.0f;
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
    } else if (tab == 1) {               /* PianoRoll, or the call state: Call flow, State chart */
        static const float evr[4] = { 0.28f, 0.12f, 0.25f, 0.35f };
        int nt = 0, nr = 0, nx = 0;
        for (i = 0; i < nev; i++) { if (evk[i] == 'T') nt++; else if (evk[i] == 'R') nr++; else nx++; }
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 4, evr);
        reg("ev-view"); ct_view = nk_combo(&ctx, CT_VIEWS, 3, ct_view, 20, pop_v(160, 3 * 26 + 8));
        nk_label_colored(&ctx, "window", NK_TEXT_LEFT, C_DIM);
        reg("window"); nk_property_int(&ctx, "s", 5, &ev_window, 3600, 5, 1.0f);
        reg("follow"); nk_checkbox_label(&ctx, "Follow live", &follow);
        if (ct_view == 0) {
            nk_layout_row_dynamic(&ctx, plot_h - 24.0f, 1);
            { struct nk_rect b; reg("plot"); if (nk_widget(&b, &ctx)) plot_pianoroll(b); }
        } else ui_callview(plot_h - 24.0f);
        if (ct_view) {
            int pe;
            char cu[24], se[200];
            ct_link(&pe, cu, se, (int)sizeof se);
            if (pe < 0) strcpy(s, ct_view == 1 ? "no link yet.  Arrow: a burst, box: a state" : "no link yet.  Filled: the state now");
            else sprintf(s, "node %d: %s, %d events.  %s", pe, cu[0] ? cu : "starting", ct_n,
                         ct_view == 1 ? "Arrow: a burst, box: a state" : "Filled: now, outlined: passed");
        } else sprintf(s, "TX: %d   RX: %d   ERR: %d    TX, RX filled, ERR outlined X", nt, nr, nx);
        nk_layout_row_dynamic(&ctx, 20, 1);
        reg("summary"); nk_label(&ctx, s, NK_TEXT_LEFT);
    } else if (tab == 2) {               /* ProbePanel (BAT) */
        static const int lb[8] = { 0, 1, 2, 3, 4, 6, 8, 10 };
        static const char *ln[8] = { "off", "BPSK", "QPSK", "8-PSK", "16-QAM", "64-QAM", "256-QAM", "1024-QAM" };
        static const float lr[16] = { .025f, .1f, .025f, .1f, .025f, .1f, .025f, .1f, .025f, .1f, .025f, .1f, .025f, .1f, .025f, .1f };
        int fb_tx = 0, fb_rx = 0;
        double fr_tx = 0.0, fr_rx = 0.0;
        nk_layout_row(&ctx, NK_DYNAMIC, 22, 16, lr);
        reg("legend");
        for (i = 0; i < 8; i++) {         /* swatch + plain text: the label stays readable in every profile */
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
        s[0] = 0;
        if (hsk && hsl_frame_info(hsk, &fb_tx, &fb_rx, &fr_tx, &fr_rx))     /* ofdm.frame_ms: what each direction derived */
            sprintf(s, "frame %.0f ms: TX %d B a frame, %.2f kbit/s   RX %d B, %.2f kbit/s", sf_num("ofdm.frame_ms"), fb_tx,
                    fr_tx / 1000.0, fb_rx, fr_rx / 1000.0);
        else if (iqk && sf_num("ofdm.frame_ms") > 0.0) {                    /* the complex link: each table's frame */
            iql_status iq;
            iql_get(iqk, &iq);
            if (iq.state == IQL_UP)
                sprintf(s, "frame %.0f ms: TX %d B, %.2f s a frame   RX %d B, %.2f s%s", sf_num("ofdm.frame_ms"), iq.tx_chunk,
                        iq.tx_frame_s, iq.rx_chunk, iq.rx_frame_s, iq.tx_held ? "   new TX table after this message" : "");
        }
        if (hsk) {                                                          /* re-probes, once there were any */
            hsl_status rq;
            hsl_get(hsk, &rq);
            if (rq.reprobe_asks || rq.reprobe_answered)
                sprintf(s + strlen(s), "%sre-probe %ld heard of %ld asked, %ld carriers back%s", s[0] ? "   " : "",
                        rq.reprobe_heard, rq.reprobe_asks, rq.reprobe_back, rq.reprobe_out || rq.reprobe_tx_left ? ", one out" : "");
        }
        if (s[0]) {
            reg("hint"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_OK);
        } else {
            reg("hint"); nk_label_colored(&ctx, "Filled in from the on-air probe once the OFDM handshake is up; flat until then.", NK_TEXT_LEFT, C_DIM);
        }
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
    if (nk_begin(&ctx, "bar-pll", nk_rect(0, (float)(wh - SB_H - BAR_H), (float)ww, BAR_H), NK_WINDOW_NO_SCROLLBAR | fl)) {
        nk_layout_row(&ctx, NK_DYNAMIC, 20, 6, rat);
        sprintf(s, "PLL: %s", !eng.n_ch ? "audio closed" : last_lock ? "LOCKED" : "no lock");
        reg("state"); nk_label_colored(&ctx, s, NK_TEXT_LEFT, last_lock ? C_OK : C_DIM);
        if (eng.n_ch && last_lock) sprintf(s, "time to acquire: %.2f s", (double)eng.info.first_start / (double)eng.fs);
        else strcpy(s, "time to acquire: -");
        reg("timing"); nk_label(&ctx, s, NK_TEXT_LEFT);
        al = eng.n_ch && last_lock ? (nk_size)((1.0 - (lastevm > 1.0 ? 1.0 : lastevm)) * 100.0) : 0;
        reg("align"); nk_progress(&ctx, &al, 100, nk_false);
        nk_label_colored(&ctx, "FFT colours", NK_TEXT_RIGHT, C_DIM);
        profile_slider(&fft_theme, !dlg, "fft-theme-slider");
        reg("fft-theme-name"); nk_label(&ctx, THEMES[fft_theme].name, NK_TEXT_LEFT);
    }
    nk_end(&ctx);
}

/* ---- the Browse picker of a file, folder or device field (SETF fmt): one window over the Settings dialog */
#define PICK_MAX 200
static int pick_i = -1;                          /* the field being picked, -1 = closed */
static char pick_dir[SETLEN], pick_name[PICK_MAX][96], pick_lbl[PICK_MAX][112];
static int pick_isdir[PICK_MAX], pick_n;

static const char *pick_kind(int i) { return SETF[i].fmt ? SETF[i].fmt : ""; }

static int pick_match(const char *name, const char *flt)   /* flt "*.json": the name ends in .json */
{
    size_t a = strlen(name), b;
    if (!flt || flt[0] != '*') return 1;
    b = strlen(flt + 1);
    return a >= b && !strcmp(name + a - b, flt + 1);
}

/* the list for pick_dir: folders first, then files under the filter; a device field lists the serial ports in /dev,
   or the sound devices, the I/O dock's list, for the vocoder's microphone and headphones */
static void pick_scan(void)
{
    const char *f = pick_kind(pick_i), *flt = strchr(f, ':');
    int dev = !strncmp(f, "device", 6), pass, side;
    DIR *d;
    struct dirent *e;
    pick_n = 0;
    if (dev && !strncmp(SETF[pick_i].key, "voice.", 6)) {
        side = strstr(SETF[pick_i].key, "phones") != 0;
        if (!ndev[side]) dev_refresh();
        for (pass = 0; pass < ndev[side] && pick_n < PICK_MAX; pass++, pick_n++) {
            sprintf(pick_name[pick_n], "%.95s", dev_adr[side][pass]);
            sprintf(pick_lbl[pick_n], "%.111s", dev_lbl[side][pass]);
            pick_isdir[pick_n] = 0;
        }
        return;
    }
    if (dev) strcpy(pick_dir, "/dev");
    if (!pick_dir[0]) strcpy(pick_dir, ".");
    for (pass = 0; pass < 2; pass++) {
        if (!(d = opendir(pick_dir))) return;
        while ((e = readdir(d)) != 0 && pick_n < PICK_MAX) {
            char full[SETLEN + 100];
            struct stat st;
            int isd;
            if (!strcmp(e->d_name, ".") || (e->d_name[0] == '.' && strcmp(e->d_name, ".."))) continue;
            sprintf(full, "%.199s/%.95s", pick_dir, e->d_name);
            isd = stat(full, &st) == 0 && S_ISDIR(st.st_mode);
            if (dev) {
                if (pass || isd || (strncmp(e->d_name, "tty", 3) && strncmp(e->d_name, "cu.", 3) &&
                                    strncmp(e->d_name, "rfcomm", 6))) continue;
            } else if (isd != !pass || (!isd && (!strncmp(f, "folder", 6) || !pick_match(e->d_name, flt ? flt + 1 : 0))))
                continue;
            sprintf(pick_name[pick_n], "%.95s", e->d_name);
            sprintf(pick_lbl[pick_n], "%s%.100s", isd ? "[dir] " : "", e->d_name);
            pick_isdir[pick_n++] = isd;
        }
        closedir(d);
    }
}

static void pick_open(int i)
{
    char *sl;
    pick_i = i;
    strncpy(pick_dir, setv[i], SETLEN - 1); pick_dir[SETLEN - 1] = 0;
    if (strncmp(pick_kind(i), "folder", 6)) {    /* a file: start in its folder */
        sl = strrchr(pick_dir, '/');
        if (sl) *sl = 0; else pick_dir[0] = 0;
    }
    pick_scan();
}

static void ui_pick(void)
{
    float dw = 520.0f, dh = 380.0f, top = 70.0f;
    int k, folder = !strncmp(pick_kind(pick_i), "folder", 6), dev = !strncmp(pick_kind(pick_i), "device", 6);
    char s[SETLEN + 40];
    if (dw > (float)(ww - 2 * DLG_MARGIN)) dw = (float)(ww - 2 * DLG_MARGIN);
    if (dh > (float)(wh - 2 * DLG_MARGIN)) dh = (float)(wh - 2 * DLG_MARGIN);
    if (top + dh > (float)(wh - DLG_MARGIN)) top = (float)(wh - DLG_MARGIN) - dh > 0 ? (float)(wh - DLG_MARGIN) - dh : 0;
    dlg_fit(DF_PICK, "dlg-pick", nk_rect(((float)ww - dw) / 2.0f, top, dw, dh));
    if (nk_begin_titled(&ctx, "dlg-pick", folder ? "Pick a folder" : dev ? "Pick a device" : "Pick a file",
                        nk_rect(((float)ww - dw) / 2.0f, top, dw, dh),
                        NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE)) {
        nk_layout_row_dynamic(&ctx, 20, 1);
        sprintf(s, "%.30s in %.200s", SETF[pick_i].label, dev && !strncmp(SETF[pick_i].key, "voice.", 6) ? "the sound devices" : pick_dir);
        nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_ACC);
        nk_layout_row_dynamic(&ctx, dh - 120.0f >= 60.0f ? dh - 120.0f : 60.0f, 1);
        if (nk_group_begin(&ctx, "pick-list", NK_WINDOW_BORDER)) {
            nk_layout_row_dynamic(&ctx, 20, 1);
            if (!dev && !pick_n) nk_label_colored(&ctx, "nothing here", NK_TEXT_LEFT, C_DIM);
            for (k = 0; k < pick_n; k++) {
                reg2("pick-item", pick_name[k]);
                if (nk_button_label(&ctx, pick_lbl[k])) {
                    if (pick_isdir[k]) {
                        if (!strcmp(pick_name[k], "..")) {
                            char *sl = strrchr(pick_dir, '/');
                            if (sl && sl != pick_dir && strcmp(sl, "/..")) *sl = 0;
                            else if (strlen(pick_dir) + 4 < SETLEN) strcat(pick_dir, "/..");
                        } else if (strlen(pick_dir) + strlen(pick_name[k]) + 2 < SETLEN) {
                            strcat(pick_dir, "/"); strcat(pick_dir, pick_name[k]);
                        }
                        pick_scan();
                        break;
                    }
                    if (dev && !strncmp(SETF[pick_i].key, "voice.", 6)) sprintf(setv[pick_i], "%.199s", pick_name[k]);
                    else sprintf(setv[pick_i], "%.100s/%.95s", pick_dir, pick_name[k]);
                    pick_i = -1;
                    break;
                }
            }
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 26, 3);
        reg("pick-here");
        if (folder && pick_i >= 0 && nk_button_label(&ctx, "Use this folder")) { sprintf(setv[pick_i], "%.199s", pick_dir); pick_i = -1; }
        else if (!folder) nk_spacing(&ctx, 1);
        reg("pick-clear");
        if (pick_i >= 0 && nk_button_label(&ctx, "Clear")) { setv[pick_i][0] = 0; pick_i = -1; }
        reg("pick-cancel");
        if (pick_i >= 0 && nk_button_label(&ctx, "Cancel")) pick_i = -1;
    }
    nk_end(&ctx);
}

/* widget for one settings field in the right-hand page: a combo shows its choice titles when SETF has them */
static void ui_field(int i)
{
    char k = SETF[i].kind;
    int live = is_live(i), browse = SETF[i].fmt && SETF[i].fmt[0];
    static const float rat[2] = { 0.52f, 0.48f }, ratb[3] = { 0.52f, 0.34f, 0.14f };
    if (browse) nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, ratb);
    else nk_layout_row(&ctx, NK_DYNAMIC, 24, 2, rat);
    nk_label_colored(&ctx, SETF[i].label, NK_TEXT_LEFT, live ? C_TXT : C_DIM);
    reg_k(SETF[i].key, SETF[i].key);
    if (k == 'C') {
        char it[12][24], tl[12][48];
        int n = split_choices(SETF[i].choices, it, 12), nt = 0, j, cur = -1;
        int h = n * 26 + 8; if (h > 200) h = 200;
        if (SETF[i].titles && SETF[i].titles[0]) {            /* "a|b": the text shown for each choice */
            const char *p = SETF[i].titles;
            while (*p && nt < 12) {
                const char *e = strchr(p, '|');
                size_t L = e ? (size_t)(e - p) : strlen(p);
                if (L > 47) L = 47;
                memcpy(tl[nt], p, L); tl[nt][L] = 0; nt++;
                if (!e) break;
                p = e + 1;
            }
        }
        for (j = 0; j < n; j++) if (!strcmp(it[j], setv[i])) cur = j;
        if (nk_combo_begin_label(&ctx, cur >= 0 && cur < nt ? tl[cur] : setv[i], pop_v(nk_widget_width(&ctx), (float)h))) {
            nk_layout_row_dynamic(&ctx, 22, 1);
            for (j = 0; j < n; j++)
                if (nk_combo_item_label(&ctx, j < nt ? tl[j] : it[j], NK_TEXT_LEFT)) sprintf(setv[i], "%.40s", it[j]);
            nk_combo_end(&ctx);
        }
    } else if (k == 'B') {
        nk_bool b = (setv[i][0] == 'T' || setv[i][0] == '1');
        if (nk_checkbox_label(&ctx, b ? "on" : "off", &b)) strcpy(setv[i], b ? "True" : "False");
    } else {
        nk_edit_string_zero_terminated(&ctx, NK_EDIT_FIELD, setv[i], SETLEN,
            k == 'I' ? nk_filter_decimal : k == 'F' ? nk_filter_float : nk_filter_default);
    }
    if (browse) {
        reg3(SETF[i].key, "browse", SETF[i].key);
        if (nk_button_label(&ctx, strncmp(SETF[i].fmt, "device", 6) ? "Browse" : "Pick")) pick_open(i);
    }
}

/* Settings > UI: size (zoom), light / dark, the UI colour profile slider, preview, per-role RGB (editing forks the
 * Custom slot), then the spectrograph: its own palette, the same one as the FFT colours slider in the bottom bar, and
 * its detail settings, SPEC_KEYS; then the screensaver's, SAVER_KEYS. */
static const char *SPEC_KEYS[] = { "ui.spec_span", "ui.spec_cols", "ui.spec_fft", "ui.spec_rate", "ui.spec_cpu", 0 };
static const char *SAVER_KEYS[] = { "ui.screensaver_min", 0 };
static const float rat_test[2] = { 0.34f, 0.66f };
static void saver_test(void);   /* the main loop's, below */

static void ui_look(void)
{
    static const float top[3] = { 0.22f, 0.40f, 0.38f };
    static const float row[5] = { 0.28f, 0.12f, 0.20f, 0.20f, 0.20f };
    int i, k, z = 0;
    if (!nk_group_begin(&ctx, "look-page", NK_WINDOW_BORDER)) return;
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "Size (font)", NK_TEXT_LEFT, C_ACC);
    for (i = 0; i < NZOOM; i++) if (ZOOMS[i] == ui_zoom) z = i;
    reg("ui-zoom");
    z = nk_combo(&ctx, ZOOM_N, NZOOM, z, 22, pop_v(140, NZOOM * 26 + 8));
    ui_zoom = ZOOMS[z];
    nk_label_colored(&ctx, fb_zoom != ui_zoom ? "(window too small: stepped down)" : "text and widgets", NK_TEXT_LEFT, C_DIM);
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "Mode", NK_TEXT_LEFT, C_ACC);
    reg("ui-dark"); if (nk_option_label(&ctx, "Dark", !ui_light)) ui_light = 0;
    reg("ui-light"); if (nk_option_label(&ctx, "Light", ui_light)) ui_light = 1;
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "UI colours", NK_TEXT_LEFT, C_ACC);
    profile_slider(&theme, 1, "theme-slider");
    nk_label(&ctx, THEMES[theme].name, NK_TEXT_LEFT);
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, THEMES[theme].who, NK_TEXT_LEFT, C_DIM);
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "FFT colours", NK_TEXT_LEFT, C_ACC);
    profile_slider(&fft_theme, 1, "ui-fft-theme");
    nk_label(&ctx, THEMES[fft_theme].name, NK_TEXT_LEFT);
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, top);
    nk_label_colored(&ctx, "Spectrograph", NK_TEXT_LEFT, C_ACC);
    {
        int si = sf_find("ui.spectrograph"), on = sf_bool("ui.spectrograph");
        reg("ui-spectrograph");
        if (nk_checkbox_label(&ctx, "on", &on) && si >= 0) strcpy(setv[si], on ? "True" : "False");
    }
    nk_label_colored(&ctx, "off saves its FFTs and its drawing", NK_TEXT_LEFT, C_DIM);
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, "Spectrograph detail: defaults suit an i586, raise on a fast PC", NK_TEXT_LEFT, C_DIM);
    for (i = 0; SPEC_KEYS[i]; i++) if ((k = sf_find(SPEC_KEYS[i])) >= 0) ui_field(k);
    {
        char sp[120];
        int n = spec_lim(sf_num("ui.spec_fft"), 64, RK_SPEC_NFFT_MAX), fs = eng.fs > 0 ? eng.fs : 48000;
        double span = spec_lim(sf_num("ui.spec_span"), 1, SPEC_SPAN_MAX);
        if (live && aio_history_s() < span) span = aio_history_s();
        sprintf(sp, "%.0f Hz a row, %.0f ms a column, %.0f ms a step%s", (double)fs / n,
                1000.0 * span / spec_lim(sf_num("ui.spec_cols"), 2, RK_SPEC_COLS_MAX), 1000.0 / spec_rate(),
                live && aio_history_s() < spec_lim(sf_num("ui.spec_span"), 1, SPEC_SPAN_MAX) ? ": this machine keeps less audio" : "");
        nk_layout_row_dynamic(&ctx, 20, 1);
        nk_label_colored(&ctx, sp, NK_TEXT_LEFT, C_DIM);
    }
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, "Screensaver: falling circles after this many idle minutes, 0 off", NK_TEXT_LEFT, C_ACC);
    for (i = 0; SAVER_KEYS[i]; i++) if ((k = sf_find(SAVER_KEYS[i])) >= 0) ui_field(k);
    nk_layout_row(&ctx, NK_DYNAMIC, 24, 2, rat_test);
    reg("ui-saver-test");
    if (nk_button_label(&ctx, "Test screensaver")) saver_test();
    nk_label_colored(&ctx, "starts in 1.5 s; a key or click ends it", NK_TEXT_LEFT, C_DIM);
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

/* Settings > RF / TX Rules: one group per "groups" entry of rf_params.json, one row per parameter by its kind.  The
 * file is read when the page draws and again only when it changes, so an added parameter shows with no rebuild. */
static char rf_reg[RFP_MAXP][40];

static void rf_lines(const char *s, int cols, struct nk_color c)   /* text wrapped at spaces to cols characters */
{
    char line[400];
    if (cols < 20) cols = 20;
    if (cols > 390) cols = 390;
    while (*s) {
        int n = 0, cut = -1;
        while (s[n] && s[n] != '\n' && n < cols) { if (s[n] == ' ') cut = n; n++; }
        if (s[n] && s[n] != '\n' && cut > 0) n = cut;
        memcpy(line, s, (size_t)n); line[n] = 0;
        nk_layout_row_dynamic(&ctx, 16, 1);
        nk_label_colored(&ctx, line, NK_TEXT_LEFT, c);
        s += n;
        while (*s == ' ' || *s == '\n') s++;
    }
}

/* the help of the field under the mouse, shown under the dialog buttons: a tooltip popup inside a scrolled group
   makes Nuklear's command list loop on itself, so this page opens no popup but its combos */
static const char *rf_hover;
static void rf_tip(const char *help)
{
    if (help[0] && nk_widget_is_hovered(&ctx)) rf_hover = help;
}

/* RF / TX Rules fields an audio modulation reads: dev for fm, af for fm, am and ssb.  The modulation is the page's mod,
   blank = iq on the Complex I/Q modem, general.phy complex, else fm. */
static int rf_used(const char *key)
{
    const char *m = rfp_get(&rfv, "mod");
    if (!m[0]) m = !strcmp(sv("general.phy", "simple"), "complex") ? "iq" : "fm";
    if (!strcmp(key, "dev")) return !strcmp(m, "fm");
    if (!strcmp(key, "af")) return !strcmp(m, "fm") || !strcmp(m, "am") || !strcmp(m, "ssb");
    return 1;
}

static void ui_rf(int cols)
{
    static const float rat[3] = { 0.38f, 0.34f, 0.28f };
    char pr[12][300], s[2100], hint[120];
    int i, g, np;
    nk_bool b;
    rf_hover = 0;
    if (!nk_group_begin(&ctx, "rf-page", NK_WINDOW_BORDER)) return;
    rfp_load(&rff);
    rf_lines("ISM TX rules for RF transmitters.  The fields come from rf_params.json and the regions from ism_rules.json; "
             "both are read when this page opens.  The values apply at the next audio open.", cols, C_DIM);
    if (!rff.ok) {
        rf_lines(rff.err, cols, C_BAD);
        nk_group_end(&ctx);
        return;
    }
    for (i = 0; i < rff.n; i++) rfp_slot(&rfv, rff.p[i].key);
    nk_layout_row_dynamic(&ctx, 24, 1);
    b = rfp_flag_on(rfp_get(&rfv, RFP_DESCRIBE));
    reg("rf_describe");
    rf_tip("On: these values describe a TX device that cannot describe itself, such as a sound card into an FM exciter "
           "or a GNU Radio or iq: socket to a real radio; an ;rf: suffix on the TX address still wins.  Off: only region, "
           "access and margin apply, to transmitters that describe themselves.");
    if (nk_checkbox_label(&ctx, "Describe the TX device here", &b)) rfp_put(&rfv, RFP_DESCRIBE, b ? "1" : "0");
    for (g = 0; g < rff.ngroups; g++) {
        nk_layout_row_dynamic(&ctx, 22, 1);
        nk_label_colored(&ctx, rff.groups[g], NK_TEXT_LEFT, C_ACC);
        for (i = 0; i < rff.n; i++) {
            const rfp_param *d = &rff.p[i];
            char *buf = rfp_slot(&rfv, d->key);
            if (strcmp(d->group, rff.groups[g]) || !buf || !rf_used(d->key)) continue;   /* audio-only on I/Q */
            sprintf(rf_reg[i], "rf_%.32s", d->key);
            nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, rat);
            rf_tip(d->help);
            nk_label_colored(&ctx, d->label, NK_TEXT_LEFT, C_TXT);
            reg(rf_reg[i]);
            rf_tip(d->help);
            hint[0] = 0;
            if (d->kind == 'f') {
                b = rfp_flag_on(buf);
                if (nk_checkbox_label(&ctx, b ? "on" : "off", &b)) strcpy(buf, b ? "1" : "0");
            } else if (d->kind == 'c') {
                int j, h = (d->nch + 1) * 24 + 10, inlist = !buf[0];
                if (h > 240) h = 240;
                for (j = 0; j < d->nch; j++) if (!strcmp(buf, d->ch[j])) inlist = 1;
                if (nk_combo_begin_label(&ctx, buf[0] ? buf : " ", pop_v(nk_widget_width(&ctx), (float)h))) {
                    nk_layout_row_dynamic(&ctx, 20, 1);
                    if (nk_combo_item_label(&ctx, "(blank)", NK_TEXT_LEFT)) buf[0] = 0;
                    for (j = 0; j < d->nch; j++)
                        if (nk_combo_item_label(&ctx, d->ch[j], NK_TEXT_LEFT)) sprintf(buf, "%.64s", d->ch[j]);
                    nk_combo_end(&ctx);
                }
                if (d->from && rff.rules_err[0]) strcpy(hint, "choices unavailable");
                else if (!inlist) strcpy(hint, "not offered by the file");
                else if (d->from) strcpy(hint, d->from == 1 ? "ism_rules.json" : "access modes");
            } else {
                nk_edit_string_zero_terminated(&ctx, NK_EDIT_FIELD, buf, RFP_VLEN, nk_filter_default);
                if (d->kind == 'n') {
                    int l = 0;
                    if (d->has_def) l += sprintf(hint + l, "default %g; ", d->def_num);
                    if (d->has_lo && d->has_hi) l += sprintf(hint + l, "%g .. %g", d->lo, d->hi);
                    if (d->si) l += sprintf(hint + l, "%sk M G", l ? ", " : "");
                } else if (d->has_def) sprintf(hint, "default %.60s", d->def_text);
            }
            nk_label_colored(&ctx, hint, NK_TEXT_LEFT, C_DIM);
        }
    }
    nk_layout_row_dynamic(&ctx, 20, 1);
    nk_label_colored(&ctx, "Transmitter description sent to the session:", NK_TEXT_LEFT, C_ACC);
    rf_preview(s, sizeof s);
    reg("rf_preview");
    rf_lines(s, cols, C_TXT);
    np = rfp_check(&rff, &rfv, pr, 12);
    for (i = 0; i < np; i++) rf_lines(pr[i], cols, C_BAD);
    if (rff.rules_err[0]) rf_lines(rff.rules_err, cols, C_DIM);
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
    dlg_fit(DF_SETTINGS, "dlg-settings", nk_rect(((float)ww - dw) / 2.0f, 20, dw, dh));
    if (nk_begin_titled(&ctx, "dlg-settings", "Settings", nk_rect(((float)ww - dw) / 2.0f, 20, dw, dh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE)) {
        rat[0] = lr[0]; rat[1] = dw - lr[0] - 40.0f;
        nk_layout_row(&ctx, NK_STATIC, dh - 100.0f, 2, rat);
        if (nk_group_begin(&ctx, "settings-tabs", NK_WINDOW_BORDER)) {
            int seen_extra = 0;
            nk_layout_row_dynamic(&ctx, 24, 1);
            for (i = 0; SETMENU[i].depth >= 0; i++) {   /* the menu's tree; pages the menu does not name follow */
                const SetMenu *m = &SETMENU[i];
                char s[80];
                nk_bool sel = (m->page == setpage);
                if (!m->in_menu && !seen_extra++) nk_label_colored(&ctx, "Not in the menu", NK_TEXT_LEFT, C_DIM);
                sprintf(s, "%s%s%.60s", m->depth > 1 ? "  " : "", m->depth || !m->in_menu ? "- " : "", m->label);
                if (m->page < 0) {
                    reg2("settings-heading", m->label);
                    nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_ACC);
                    continue;
                }
                reg2("settings-tab", SET_T[m->page]);
                if (nk_selectable_label(&ctx, s, NK_TEXT_LEFT, &sel)) setpage = m->page;
            }
            nk_group_end(&ctx);
        }
        if (setpage == PG_LOOK) ui_look();
        else if (setpage == PG_RF) ui_rf((int)((rat[1] - 30.0f) / 6.0f));
        else if (nk_group_begin(&ctx, "settings-page", NK_WINDOW_BORDER)) {
            const char *grp = "";
            int n;
            nk_layout_row_dynamic(&ctx, 20, 1);
            nk_label_colored(&ctx, setpage == PG_OFDM ? "Bright labels reach the engine on OK; grey fields are stored in ne0k-nuklear.cfg only."
                                                      : "Grey fields are stored in ne0k-nuklear.cfg only (not wired to the demo engine).", NK_TEXT_LEFT, C_DIM);
            for (i = 0; i < nsetf; i++) {
                if (SETF[i].page != setpage || !sf_shown(i)) continue;   /* SETSHOW: a choice above leaves it unused */
                if (strcmp(grp, SETF[i].group) != 0) {
                    grp = SETF[i].group;
                    nk_layout_row_dynamic(&ctx, 22, 1);
                    nk_label_colored(&ctx, grp, NK_TEXT_LEFT, C_ACC);
                }
                for (n = 0; SETNOTE[n].page >= 0; n++)       /* the notes before this field */
                    if (SETNOTE[n].page == setpage && !strcmp(SETNOTE[n].before, SETF[i].key)) {
                        nk_layout_row_dynamic(&ctx, 20, 1);
                        nk_label_colored(&ctx, SETNOTE[n].text, NK_TEXT_LEFT, C_DIM);
                    }
                ui_field(i);
            }
            for (n = 0; SETNOTE[n].page >= 0; n++)
                if (SETNOTE[n].page == setpage && !SETNOTE[n].before[0]) {
                    nk_layout_row_dynamic(&ctx, 20, 1);
                    nk_label_colored(&ctx, SETNOTE[n].text, NK_TEXT_LEFT, C_DIM);
                }
            if (setpage == PG_PORTS) ui_ports_live();
            nk_group_end(&ctx);
        }
        nk_layout_row_dynamic(&ctx, 26, 4);
        reg("dlg-ok");
        if (nk_button_label(&ctx, "OK")) {
            char pr[1][300];
            rfp_load(&rff);
            if (rff.ok && rfp_check(&rff, &rfv, pr, 1)) setpage = PG_RF;   /* stays open on the page that says why */
            else { rf_trim(); sf_apply(); dlg = 0; }
        }
        reg("dlg-cancel");
        if (nk_button_label(&ctx, "Cancel")) {
            memcpy(setv, setbak, sizeof setv); dlg = 0;
            memcpy(&rfv, &rfv_bak, sizeof rfv);
            theme = theme_bak; memcpy(THEMES[TH_CUSTOM].c, custom_bak, sizeof custom_bak);
            ui_light = ui_light_bak; ui_zoom = ui_zoom_bak;
            fft_theme = fft_theme_bak;
        }
        reg("dlg-defaults");
        if (nk_button_label(&ctx, "Restore Defaults (this page)")) {
            if (setpage == PG_LOOK) {
                theme = 0; memcpy(THEMES[TH_CUSTOM].c, THEMES[0].c, sizeof THEMES[0].c); ui_light = 0; ui_zoom = 100;
                fft_theme = 0;
            }
            if (setpage == PG_RF) rf_defaults();
            for (i = 0; i < nsetf; i++) if (SETF[i].page == setpage) sf_default(i);
        }
        if (setpage == PG_RF) rf_lines(rf_hover ? rf_hover : "Point at a field for its help.", (int)((dw - 30.0f) / 6.0f), C_DIM);
    }
    nk_end(&ctx);
}

/* Help > About's system lines.  Memory: the machine's in use and free, free counting what the kernel can give back
   at once, and this program's resident size, in MB; disk: free space where the working directory is.  0 when the
   system does not say. */
static int sys_mem(double *total, double *avail, double *self)
{
    *total = *avail = *self = 0;
#ifdef __APPLE__
    {
        unsigned long long mem = 0;
        size_t len = sizeof mem;
        vm_statistics64_data_t vs;
        mach_msg_type_number_t cnt = HOST_VM_INFO64_COUNT;
        mach_task_basic_info_data_t ti;
        mach_msg_type_number_t tc = MACH_TASK_BASIC_INFO_COUNT;
        vm_size_t pg = 4096;
        if (sysctlbyname("hw.memsize", &mem, &len, 0, 0) != 0) return 0;
        *total = (double)mem;
        host_page_size(mach_host_self(), &pg);
        if (host_statistics64(mach_host_self(), HOST_VM_INFO64, (host_info64_t)&vs, &cnt) == KERN_SUCCESS)
            *avail = ((double)vs.free_count + (double)vs.inactive_count) * (double)pg;
        if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO, (task_info_t)&ti, &tc) == KERN_SUCCESS)
            *self = (double)ti.resident_size;
    }
#else
    {
        FILE *f = fopen("/proc/meminfo", "r");
        char l[160];
        long pages = 0, rss = 0;
        if (!f) return 0;
        while (fgets(l, sizeof l, f)) {
            if (!strncmp(l, "MemTotal:", 9)) *total = atof(l + 9) * 1024.0;
            else if (!strncmp(l, "MemAvailable:", 13)) *avail = atof(l + 13) * 1024.0;
        }
        fclose(f);
        if ((f = fopen("/proc/self/statm", "r")) != 0) {
            if (fscanf(f, "%ld %ld", &pages, &rss) == 2) *self = (double)rss * (double)sysconf(_SC_PAGESIZE);
            fclose(f);
        }
    }
#endif
    return *total > 0;
}

/* the two lines, read again at most once a second */
static void sys_lines(const char **mp, const char **dp)
{
    static char mem[160], disk[160];
    static time_t at;
    time_t now = time(0);
    if (now != at || !mem[0]) {
        double t, a, me;
        struct statvfs fs;
        char cwd[512];
        at = now;
        if (sys_mem(&t, &a, &me))
            sprintf(mem, "Memory  %.0f MB in use, %.0f MB free of %.0f MB; this program %.0f MB",
                    (t - a) / 1048576.0, a / 1048576.0, t / 1048576.0, me / 1048576.0);
        else strcpy(mem, "Memory  not read on this system");
        if (!getcwd(cwd, sizeof cwd)) strcpy(cwd, ".");
        if (statvfs(cwd, &fs) == 0)
            sprintf(disk, "Disk    %.1f GB free of %.1f GB at %s%.40s", (double)fs.f_bavail * (double)fs.f_frsize / 1073741824.0,
                    (double)fs.f_blocks * (double)fs.f_frsize / 1073741824.0, strlen(cwd) > 40 ? "..." : "",
                    strlen(cwd) > 40 ? cwd + strlen(cwd) - 40 : cwd);
        else sprintf(disk, "Disk    not read at %.60s", cwd);
    }
    *mp = mem; *dp = disk;
}

/* Help > Calibrate: the benchmark at this station's settings.  The Simple modem's sample rate, band, FFT, pilots and
   chunk, the CSS symbol length, the I/Q rate of the radio with the modem role, else 240000, and the vocoder's mode. */
static void cal_params(db_params *p)
{
    char k[48];
    int r;
    memset(p, 0, sizeof *p);
    p->fs = (int)sf_num("output.sample_rate");
    if (p->fs <= 0) p->fs = 48000;
    p->lo = sf_num("ofdm.freq_lo"); p->hi = sf_num("ofdm.freq_hi");
    p->nfft = (int)sf_num("ofdm.n_fft"); p->pilot = (int)sf_num("ofdm.pilot_spacing"); p->chunk = (int)sf_num("ofdm.chunk_bytes");
    p->iq_fs = 240000;
    for (r = 1; r <= DS_SLOTS; r++) {
        sprintf(k, "radio.r%d_on", r);
        if (!sf_bool(k)) continue;
        sprintf(k, "radio.r%d_role", r);
        if (strcmp(sv(k, ""), "modem")) continue;
        sprintf(k, "radio.r%d_rate_ksps", r);
        if (atof(sv(k, "0")) > 0.0) p->iq_fs = (int)(atof(sv(k, "0")) * 1000.0 + 0.5);
        break;
    }
    p->voc_mode = nvc_mode_num(sv("voice.mode", "700b"));
    if (p->voc_mode < 0) p->voc_mode = 0;
    rl_cfg_get(&p->rl);
    p->rl.fs = p->fs;
    css_cfg_get(&p->css);
    p->css.fs = p->fs;
    if (p->css.f_max > 0.45 * p->fs) p->css.f_max = 0.45 * p->fs;
    p->bond_spread = !strcmp(sv("bond.spread", "stripe"), "parity") ? BOND_PARITY : !strcmp(sv("bond.spread", "stripe"), "mirror") ? BOND_MIRROR : BOND_STRIPE;
    p->bond_seg = (int)sf_num("bond.seg_bytes"); p->bond_arq = strcmp(sv("bond.arq", "auto"), "off") != 0;
    p->bond_txq = (int)sf_num("bond.tx_queue_msgs"); p->bond_rxq = (int)sf_num("bond.rx_msgs"); p->bond_max = (int)sf_num("bond.max_msg_bytes");
}

/* the same, with the vocoder's codebook, read here when the voice channel has not read it yet */
static int cal_start(unsigned mask, char *err, int errlen)
{
    db_params p;
    char e2[400], l[120];
    int r;
    cal_params(&p);
    if ((mask & (1u << DB_VOC)) && !vbook_ok) {
        voice_codebook(vbook_path, sizeof vbook_path);
        vbook_ok = nvc_book_load(&vbook, vbook_path, e2, sizeof e2) == 0;
    }
    p.book = vbook_ok ? &vbook : 0;
    r = db_start(&p, mask, err, errlen);
    if (!r) {
        sprintf(l, "calibrate: benchmark started, fs %d Hz, OFDM %.0f-%.0f Hz, I/Q %d sps", p.fs, p.lo, p.hi, p.iq_fs);
        logf1(l);
    }
    return r;
}

/* the Calibrate tables' one format: test, result, CPU, what it measured, the settings it ran at */
#define CAL_FMT "%-10s %-4s %-6s %-38.38s %.38s"
static const char *const CAL_RES[] = { "", "wait", "run", "pass", "FAIL", "skip", "stop" };

static void cal_row_text(int t, const db_params *p, char *s)
{
    const db_row *r = db_rows() + t;
    char ld[24], c[64];
    db_params cur;
    if (!p) { cal_params(&cur); p = &cur; }
    ld[0] = 0;
    if (r->load >= 0.0) sprintf(ld, "%5.1f%%", 100.0 * r->load);
    db_cfg(t, p, c);
    sprintf(s, CAL_FMT, db_name(t), r->state >= 0 && r->state <= DB_STOP ? CAL_RES[r->state] : "?", ld, r->detail, c);
}

/* the Station table: Range and Level over audio only, Clock over any address */
static char st_rng_err[160], st_lvl_err[160], st_turn[16];
static char *st_errp;
static void st_out(const char *l)
{
    if (!strncmp(l, "ERR ", 4) && st_errp) sprintf(st_errp, "%.150s", l + 4);
    else logf1(l);
    db_note(l);
}

/* 1 when the open TX sink is a sound card or WAV: ranging and the level probe are acoustic */
static int st_audio_tx(void)
{
    const char *a = aio_tx_addr();
    return strcmp(a, "none") && strncmp(a, "sdr:", 4) && strncmp(a, "iq:", 3) && strncmp(a, "gr:", 3) && strncmp(a, "rtlsdr:", 7)
           && !strstr(a, "/iq") && !strstr(a, "/qi");
}

static void st_row(int k, char *s)
{
    char m[120], c[64], res[8];
    const char *v;
    double lo = sf_num("css.f_min"), hi = sf_num("css.f_max");
    m[0] = res[0] = 0;
    if (k == 0) {
        sprintf(c, "CSS %.0f-%.0f Hz sym 0.30 s %.0f C", lo, hi, sf_num("css.range_temp_c"));
        if (rng_busy()) { strcpy(res, "run"); sprintf(m, "%.40s", rng_state()); }
        else if (st_rng_err[0]) { strcpy(res, "FAIL"); sprintf(m, "%.40s", st_rng_err); }
        else if (!strncmp(rng_last, "error=", 6)) { strcpy(res, "FAIL"); sprintf(m, "%.40s", rng_last + 6); }
        else if (!strncmp(rng_last, "rtt_s=", 6)) {
            double rtt = atof(rng_last + 6), turn = atof(st_turn), sp = rng_speed(sf_num("css.range_temp_c"));
            strcpy(res, "done");
            if (turn > 0.0) sprintf(m, "%.3f m, rtt %.5f s", rng_distance(rtt, turn, sp, drift_n > 0 ? link_ppm : 0.0, 0.0), rtt);
            else sprintf(m, "rtt %.5f s: enter the peer's turn", rtt);
        } else if (!strncmp(rng_last, "turnaround_s=", 13)) { strcpy(res, "done"); sprintf(m, "turn %.5f s: give it to the initiator", atof(rng_last + 13)); }
    } else if (k == 1) {
        sprintf(c, "probe %.0f-%.0f CSS %.0f-%.0f Hz", sf_num("ofdm.freq_lo"), sf_num("ofdm.freq_hi"), lo, hi);
        if (st_lvl_on) { strcpy(res, "run"); strcpy(m, "playing the probe into the mic"); }
        else if (st_lvl_err[0]) { strcpy(res, "FAIL"); sprintf(m, "%.40s", st_lvl_err); }
        else if (st_lvl_rows[0]) {
            if ((v = strstr(st_lvl_rows, "cal.ok=yes")) == 0) {
                v = strstr(st_lvl_rows, "cal.error=");
                strcpy(res, "FAIL"); sprintf(m, "%.40s", v ? v + 10 : "no result");
            } else {
                double best = 0.0, oa = 0.0, ca = 0.0;
                if ((v = strstr(st_lvl_rows, "cal.best_tx_peak_dbfs=")) != 0) best = atof(v + 22);
                if ((v = strstr(st_lvl_rows, "cal.ofdm_amplitude=")) != 0) oa = atof(v + 19);
                if ((v = strstr(st_lvl_rows, "cal.css_amplitude=")) != 0) ca = atof(v + 18);
                strcpy(res, "done"); sprintf(m, "best %.0f dBFS, OFDM %.2f CSS %.2f", best, oa, ca);
            }
        }
        if (strchr(m, '\n')) *strchr(m, '\n') = 0;
    } else {
        sprintf(c, "ppm vs host clock, %.0f s", clk_state ? clk_len : 60.0);
        if (clk_state == 1) strcpy(res, "run");
        else if (clk_state == 2) strcpy(res, fabs(clk_ppm[0]) <= 50.0 && (!clk_ok[1] || fabs(clk_ppm[1]) <= 50.0) ? "ok" : "high");
        else if (clk_state == 3) strcpy(res, "FAIL");
        if (clk_state) sprintf(m, "%.40s", clk_res);
    }
    sprintf(s, CAL_FMT, k == 0 ? "Range" : k == 1 ? "Level" : "Clock", res, "", m, c);
}

/* Inspect: go to an item of un_walk.  A Settings item opens Settings at its page; a dock section's bar opens the
   section, a tab button picks the tab; then the dialog shuts and the item flashes, its window scrolled to it */
static void un_open(const char *path, int kind, int i)
{
    int k, pg = -1;
    if (kind == 'f') pg = SETF[i].page;
    else if (kind == 'n') pg = SETNOTE[i].page;
    else if (kind == 'm') for (k = i; SETMENU[k].depth >= 0 && pg < 0; k++) pg = SETMENU[k].page;   /* a heading: its first page */
    if (kind == 'w') {
        const Reg *g = &regs[i];
        for (k = 0; k < NSEC; k++) if (sec_name[k] && !strcmp(sec_name[k], g->name)) sec_open[k] = 1;
        for (k = 0; k < 4; k++) if (!strcmp(TABO[k], g->name)) tab = k;
    }
    sprintf(un_go, "%.95s", path);
    sprintf(un_go_win, "%.23s", kind == 'w' ? regs[i].win : kind == 't' ? txts[i].win : "dlg-settings");
    un_go_t = mono_s(); un_seek = kind != 't'; un_fr.w = 0.0f;
    if (pg >= 0) { open_dialog(1, pg); setpage = pg; }
    else dlg = 0;
}

/* one line of the Inspect list: the path, the box in layout units or "not drawn", the text; a click goes there */
static void un_row(const char *path, const char *obj, const char *text, const struct nk_rect *r, int kind, int i, void *u)
{
    char s[200], b[64];
    struct nk_rect row = nk_widget_bounds(&ctx);
    (void)obj; (void)u;
    if (r) sprintf(b, "%4.0f,%4.0f %4.0fx%-4.0f", r->x, r->y, r->w, r->h);
    else strcpy(b, kind == 'f' || kind == 'm' || kind == 'n' ? "in Settings" : "not drawn");
    sprintf(s, "%-44.60s %-19s %.56s", path, b, text);
    if (nk_input_is_mouse_hovering_rect(&ctx.input, row))
        nk_fill_rect(nk_window_get_canvas(&ctx), row, 0.0f, mix(C_FIELD, C_ACC, 70));
    nk_label_colored(&ctx, s, NK_TEXT_LEFT, r ? C_TXT : C_DIM);
    if (nk_input_is_mouse_click_in_rect(&ctx.input, NK_BUTTON_LEFT, row)) un_open(path, kind, i);
}

/* the box of the item at path this frame, for the flash: a widget, else a text outside every widget; 0 when not drawn */
static int un_box(const char *path, struct nk_rect *r)
{
    char p[UN_PATH];
    int i;
    for (i = 0; i < nreg; i++) {
        if (strcmp(regs[i].win, un_go_win)) continue;
        un_reg_path(p, &regs[i]);
        if (!strcmp(p, path)) { *r = regs[i].r; return 1; }
    }
    for (i = 0; i < ntxt; i++) {
        if (strcmp(txts[i].win, un_go_win)) continue;
        un_path(p, un_area(txts[i].win), "text", txts[i].s);
        if (!strcmp(p, path)) { *r = nk_rect(txts[i].x, txts[i].y, txts[i].w, txts[i].h); return 1; }
    }
    return 0;
}

static void ui_info(void)
{
    char s[160];
    int i;
    float dw = (dlg == 6) ? 960.0f : (dlg == 7) ? 720.0f : (dlg == 5) ? 640.0f : (dlg == 4) ? 760.0f : 560.0f,
          dh = (dlg == 6) ? 680.0f : (dlg == 7) ? 600.0f : (dlg == 4) ? 460.0f : (dlg == 5) ? 672.0f : 540.0f, top = 60.0f;
    /* never the whole window: DLG_MARGIN of the main window shows around a dialog on a small window, so it reads as a
       window of its own; on a 480 high screen the Details box, the chart or the page shrinks */
    if (dw > (float)(ww - 2 * DLG_MARGIN)) dw = (float)(ww - 2 * DLG_MARGIN);
    if (dh > (float)(wh - 2 * DLG_MARGIN)) dh = (float)(wh - 2 * DLG_MARGIN);
    if (top + dh > (float)(wh - DLG_MARGIN)) top = (float)(wh - DLG_MARGIN) - dh > 0 ? (float)(wh - DLG_MARGIN) - dh : 0;
    dlg_fit(DF_INFO, "dlg-info", nk_rect(((float)ww - dw) / 2.0f, top, dw, dh));
    if (nk_begin_titled(&ctx, "dlg-info", dlg == 2 ? "About" : dlg == 5 ? "Calibrate" : dlg == 6 ? "Protocol charts" : dlg == 7 ? "Tutorial" : "Inspect UI names",
                 nk_rect(((float)ww - dw) / 2.0f, top, dw, dh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE)) {
        nk_layout_row_dynamic(&ctx, 20, 1);
        if (dlg == 2) {
            /* the DSP C libraries linked into this binary, build.sh's CORES and PLL; NE0K_DSP_REV is the git revision of
               their sources the build saw, + when they had changes not committed */
            static const char *const DSP_LIBS[][2] = {
                { "OFDM", "ofdm_cfg dem fft mod sym sync frame dx acq rl hs probe rxs rxf fdd" },
                { "OFDM I/Q", "ofdm_cx cxmod cxsync cxdem cxprobe cxacq cxfec" },
                { "CSS", "css_enc css_pll corr pllaux retro pfft trk dec mf fft" },
                { "FEC", "rs255" },
                { "Vocoder", "ne0kvoc" },
                { 0, 0 } };
            nk_label_colored(&ctx, "NE0K audiomodem", NK_TEXT_LEFT, C_ACC);
            nk_label(&ctx, "(C) 2026 xp5-org", NK_TEXT_LEFT);
            nk_label(&ctx, "UI: Nuklear 4.13.4", NK_TEXT_LEFT);
            nk_label_colored(&ctx, "Nuklear: public domain or MIT, Micha Mettke and contributors", NK_TEXT_LEFT, C_DIM);
            nk_label_colored(&ctx, "DSP C libraries", NK_TEXT_LEFT, C_ACC);
            reg("dsp-libs");
            for (i = 0; DSP_LIBS[i][0]; i++) {
                sprintf(s, "%-9s rev %-9s %.70s", DSP_LIBS[i][0], NE0K_DSP_REV, DSP_LIBS[i][1]);
                nk_label(&ctx, s, NK_TEXT_LEFT);
            }
            nk_label_colored(&ctx, "FPU check", NK_TEXT_LEFT, C_ACC);
            reg("fpu-status");
            sprintf(s, "%s: %.140s", fpu.ok ? "pass" : "FAIL", fpu.summary);
            nk_label_colored(&ctx, s, NK_TEXT_LEFT, fpu.ok ? C_OK : C_BAD);
            nk_label_colored(&ctx, "System", NK_TEXT_LEFT, C_ACC);
            {
                const char *mem, *disk;
                sys_lines(&mem, &disk);
                reg("sys-mem"); nk_label(&ctx, mem, NK_TEXT_LEFT);
                reg("sys-disk"); nk_label(&ctx, disk, NK_TEXT_LEFT);
            }
            nk_label_colored(&ctx, "Encoder settings", NK_TEXT_LEFT, C_ACC);
            {
                int nk;
                unsigned long h = air_hash(&nk);
                reg("air-hash");
                sprintf(s, "Hash %08lx over %d keys", h, nk);
                nk_label(&ctx, s, NK_TEXT_LEFT);
                nk_label_colored(&ctx, "The same hash on both stations = the same on-air format: a link that still fails", NK_TEXT_LEFT, C_DIM);
                nk_label_colored(&ctx, "is the hardware or the channel.  The control port's AIRHASH lists the keys.", NK_TEXT_LEFT, C_DIM);
            }
        } else if (dlg == 5) {
            static int seen_log = -1;
            const db_row *r = db_rows();
            const db_params *pp = db_last();
            int busy = db_busy(), run = -1, aud;
            char err[200];
            for (i = 0; i < DB_NTEST; i++) if (r[i].state == DB_RUN) run = i;
            nk_label_colored(&ctx, "DSP benchmark: in-memory loopback, no audio I/O", NK_TEXT_LEFT, C_ACC);
            reg("cal-note");
            if (busy) sprintf(s, "Running %s, %.0f s so far.", run >= 0 ? db_name(run) : "", difftime(time(0), (time_t)db_started()));
            else if (audio_open) strcpy(s, "The modem is running and shares the CPU with the benchmark.");
            else strcpy(s, "CPU: one core per second of signal; under 100 % keeps up in real time.");
            nk_label_colored(&ctx, s, NK_TEXT_LEFT, busy ? C_ACC : audio_open ? C_BAD : C_DIM);
            nk_layout_row_dynamic(&ctx, 22, 6);
            reg("cal-run");
            if (nk_button_label(&ctx, busy ? "Running..." : "Run all") && !busy && cal_start(DB_ALL, err, sizeof err)) {
                sprintf(s, "calibrate: %.140s", err); logf1(s);
            }
            reg("cal-stop");
            if (nk_button_label(&ctx, "Stop") && busy) db_stop();
            nk_spacing(&ctx, 4);
            nk_layout_row_dynamic(&ctx, 16, 1);
            reg("cal-results");
            sprintf(s, CAL_FMT, "Test", "Res", "CPU", "Measured", "Settings");
            nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_DIM);
            for (i = 0; i < DB_NTEST; i++) {
                cal_row_text(i, pp, s);
                nk_label_colored(&ctx, s, NK_TEXT_LEFT, r[i].state == DB_PASS ? C_OK : r[i].state == DB_FAIL ? C_BAD
                                 : r[i].state == DB_RUN ? C_ACC : r[i].state == DB_IDLE ? C_DIM : C_TXT);
            }
            nk_layout_row_dynamic(&ctx, 20, 1);
            nk_label_colored(&ctx, "Station: this host's audio and I/Q", NK_TEXT_LEFT, C_ACC);
            aud = live && st_audio_tx();
            reg("st-note");
            if (!live) strcpy(s, "Open audio first.  Range and Level play from the speaker; Clock only counts samples.");
            else if (!aud) strcpy(s, "TX is not a sound card: Range and Level need one.  Clock works on any device.");
            else if (power) strcpy(s, "Modem is on: Range and Level need it off.  Clock works with it on.");
            else strcpy(s, "Range: RESPOND on the peer, then Initiate here.  Level plays the probe into this mic.");
            nk_label_colored(&ctx, s, NK_TEXT_LEFT, !live || !aud || power ? C_BAD : C_DIM);
            nk_layout_row_dynamic(&ctx, 22, 6);
            reg("st-init");
            if (nk_button_label(&ctx, "Range: initiate") && aud) { st_rng_err[0] = 0; st_errp = st_rng_err; rng_last[0] = 0; cmd_range("INIT", -2, st_out); }
            reg("st-respond");
            if (nk_button_label(&ctx, "Range: respond") && aud) { st_rng_err[0] = 0; st_errp = st_rng_err; rng_last[0] = 0; cmd_range("RESPOND", -2, st_out); }
            nk_label(&ctx, "Peer turn s", NK_TEXT_RIGHT);
            reg("st-turn");
            nk_edit_string_zero_terminated(&ctx, NK_EDIT_FIELD, st_turn, (int)sizeof st_turn, nk_filter_float);
            reg("st-level");
            if (nk_button_label(&ctx, st_lvl_on ? "Level..." : "Level: self") && aud && !st_lvl_on) {
                st_lvl_err[0] = 0; st_lvl_rows[0] = 0; st_errp = st_lvl_err;
                st_lvl_on = cmd_calibrate("SELF", -2, st_out) == 1;
            }
            reg("st-clock");
            if (nk_button_label(&ctx, clk_state == 1 ? "Clock..." : "Clock: 60 s") && clk_state != 1 && clk_start(60.0, err)) {
                clk_state = 3; clk_len = 60.0; sprintf(clk_res, "%.190s", err);
            }
            nk_layout_row_dynamic(&ctx, 16, 1);
            reg("st-results");
            sprintf(s, CAL_FMT, "Test", "Res", "", "Measured", "Settings");
            nk_label_colored(&ctx, s, NK_TEXT_LEFT, C_DIM);
            for (i = 0; i < 3; i++) {
                st_row(i, s);
                nk_label_colored(&ctx, s, NK_TEXT_LEFT, strstr(s, " FAIL ") || strstr(s, " high ") ? C_BAD
                                 : strstr(s, " run ") ? C_ACC : strstr(s, " done ") || strstr(s, " ok ") ? C_OK : C_DIM);
            }
            nk_layout_row_dynamic(&ctx, 96.0f - (672.0f - dh) >= 40.0f ? 96.0f - (672.0f - dh) : 40.0f, 1);
            if (dh >= 616.0f && nk_group_begin(&ctx, "cal-log", NK_WINDOW_BORDER)) {
                nk_layout_row_dynamic(&ctx, 16, 1);
                for (i = 0; i < db_nlog(); i++) nk_label(&ctx, db_log(i), NK_TEXT_LEFT);
                nk_group_end(&ctx);
            }
            if (db_nlog() != seen_log) { seen_log = db_nlog(); nk_group_set_scroll(&ctx, "cal-log", 0, (nk_uint)(seen_log * 20)); }
            nk_layout_row_dynamic(&ctx, 20, 1);
        } else if (dlg == 4) {
            /* the widgets and texts of this frame drawn before the dialog, then the Settings items: un_walk */
            static char find[64];
            static const float fr[3] = { 0.08f, 0.62f, 0.30f };
            int nr = nreg, nt = ntxt, nm;
            float lh = dh - 130.0f;
            nk_label_colored(&ctx, "Inspect UI names: the dot path, box and text of each item.  Click a row to go to it.", NK_TEXT_LEFT, C_ACC);
            nk_layout_row(&ctx, NK_DYNAMIC, 24, 3, fr);
            nk_label(&ctx, "Find", NK_TEXT_LEFT);
            reg("inspect-find");
            nk_edit_string_zero_terminated(&ctx, NK_EDIT_FIELD, find, sizeof find, nk_filter_default);
            nm = un_walk(find, nr, nt, 0, 0);
            sprintf(s, "%d of %d", nm, find[0] ? un_walk("", nr, nt, 0, 0) : nm);
            nk_label_colored(&ctx, s, NK_TEXT_RIGHT, C_DIM);
            nk_layout_row_dynamic(&ctx, lh >= 60.0f ? lh : 60.0f, 1);
            if (nk_group_begin(&ctx, "inspect-list", NK_WINDOW_BORDER)) {
                nk_layout_row_dynamic(&ctx, 16, 1);
                un_walk(find, nr, nt, un_row, 0);
                nk_group_end(&ctx);
            }
            nk_layout_row_dynamic(&ctx, 20, 1);
        } else if (dlg == 6) {
            /* the protocol state machine charts of modes_tab.h, laid out from the rules files in modes */
            static int pick;
            static char ttl[MC_NMACHINE][96];
            static const char *tp[MC_NMACHINE];
            static const float pr[2] = { 0.10f, 0.90f };
            const mc_machine *M;
            const char *hit = 0;
            float gh = dh - 190.0f;
            for (i = 0; i < MC_NMACHINE; i++) { sprintf(ttl[i], "%.30s: %.60s", MC_MACHINES[i].rules, MC_MACHINES[i].title); tp[i] = ttl[i]; }
            if (pick < 0 || pick >= MC_NMACHINE) pick = 0;
            M = &MC_MACHINES[pick];
            nk_label_colored(&ctx, "Protocol charts: how each part of the modem behaves.  Hover a state for its timer.", NK_TEXT_LEFT, C_ACC);
            nk_layout_row(&ctx, NK_DYNAMIC, 24, 2, pr);
            nk_label(&ctx, "Chart", NK_TEXT_LEFT);
            reg("chart-pick");
            pick = nk_combo(&ctx, tp, MC_NMACHINE, pick, 20, pop_v(dw - 120.0f, (float)(MC_NMACHINE * 26 + 8)));
            nk_layout_row_dynamic(&ctx, 2.0f * (FONT_H + 3), 1);
            reg("chart-note"); nk_label_wrap(&ctx, M->note);
            nk_layout_row_dynamic(&ctx, 18, 1);
            nk_label_colored(&ctx, "event [guard] / actions.  In a state: what keeps it there.  Red: to failed, grey: never in this build.", NK_TEXT_LEFT, C_DIM);
            nk_layout_row_dynamic(&ctx, gh >= 80.0f ? gh : 80.0f, 1);
            if (nk_group_begin(&ctx, "chart-view", NK_WINDOW_BORDER)) {
                struct nk_rect r;
                nk_layout_row_static(&ctx, (float)M->h + 20.0f, M->w + 20, 1);
                if (nk_widget(&r, &ctx)) mc_draw(nk_window_get_canvas(&ctx), M, r.x + 10, r.y + 10, 0, 0, &hit);
                nk_group_end(&ctx);
            }
            if (hit && mc_page_of(pick, hit) >= 0) { tut_pg = mc_page_of(pick, hit); open_dialog(7, 0); }   /* a state's tutorial page */
            nk_layout_row_dynamic(&ctx, 20, 1);
        } else if (dlg == 7) {
            /* Help > Tutorial, the pages of modes_tab.h: a map of each machine, then a page a state with where it is
               entered from, where it goes and numbered text.  Sized for a 640 x 480 screen: the diagram and the text
               scroll on their own, and the state chips wrap */
            static char ttl[MC_NMACHINE][64];
            static const char *tp[MC_NMACHINE];
            static const float tr4[4] = { 0.46f, 0.18f, 0.18f, 0.18f }, ind[2] = { 0.05f, 0.95f };
            const mc_page *P;
            const mc_machine *V;
            const char *hit = 0;
            struct nk_rect r;
            int part, k, n0, n1, go = -1, rows, was;
            float x, y, vh, th, cw, fh = ctx.style.font->height, py = ctx.style.text.padding.y;
            if (tut_pg < 0 || tut_pg >= MC_NPAGE) tut_pg = 0;
            was = tut_pg;
            for (i = 0; i < MC_NMACHINE; i++) { sprintf(ttl[i], "%d. %.56s", i + 1, MC_MACHINES[i].title); tp[i] = ttl[i]; }
            if (nk_window_has_focus(&ctx)) {
                if (nk_input_is_key_pressed(&ctx.input, NK_KEY_LEFT) && tut_pg > 0) tut_pg--;
                if (nk_input_is_key_pressed(&ctx.input, NK_KEY_RIGHT) && tut_pg + 1 < MC_NPAGE) tut_pg++;
            }
            nk_layout_row(&ctx, NK_DYNAMIC, 24, 4, tr4);
            reg("tut-part");
            part = nk_combo(&ctx, tp, MC_NMACHINE, MC_PAGES[tut_pg].m, 20, pop_v(320.0f, (float)(MC_NMACHINE * 26 + 8)));
            if (part != MC_PAGES[tut_pg].m) tut_pg = mc_page_of(part, "") >= 0 ? mc_page_of(part, "") : tut_pg;
            reg("tut-prev");
            if (nk_button_label(&ctx, "< Prev") && tut_pg > 0) tut_pg--;
            P = &MC_PAGES[tut_pg];
            for (n0 = tut_pg; n0 > 0 && MC_PAGES[n0 - 1].m == P->m; n0--) ;
            for (n1 = tut_pg; n1 + 1 < MC_NPAGE && MC_PAGES[n1 + 1].m == P->m; n1++) ;
            sprintf(s, "%d of %d", tut_pg - n0 + 1, n1 - n0 + 1);
            reg("tut-step"); nk_label(&ctx, s, NK_TEXT_CENTERED);
            reg("tut-next");
            if (nk_button_label(&ctx, "Next >") && tut_pg + 1 < MC_NPAGE) tut_pg++;
            P = &MC_PAGES[tut_pg];
            V = &MC_VIEWS[P->view];
            /* the machine's pages as chips, the map first: a click goes there */
            cw = dw - 34.0f;
            for (rows = 1, x = 0.0f, k = n0; k <= n1; k++) {
                float w = (float)(strlen(MC_PAGES[k].state[0] ? MC_PAGES[k].state : "map") * FONT_W) + 12.0f;
                if (x > 0.0f && x + w > cw) { rows++; x = 0.0f; }
                x += w + 4.0f;
            }
            nk_layout_row_dynamic(&ctx, (float)(rows * 20), 1);
            reg("tut-states");
            if (nk_widget(&r, &ctx)) {
                struct nk_command_buffer *cv = nk_window_get_canvas(&ctx);
                for (x = r.x, y = r.y, k = n0; k <= n1; k++) {
                    const char *t = MC_PAGES[k].state[0] ? MC_PAGES[k].state : "map";
                    float w = (float)(strlen(t) * FONT_W) + 12.0f;
                    struct nk_rect c;
                    if (x > r.x && x + w > r.x + r.w) { x = r.x; y += 20.0f; }
                    c = nk_rect(x, y + 1.0f, w, 18.0f);
                    nk_fill_rect(cv, c, 6.0f, k == tut_pg ? C_ACC : C_FIELD);
                    nk_stroke_rect(cv, c, 6.0f, 1.0f, k == n0 ? C_ACC : C_EDGE);
                    nk_draw_text(cv, nk_rect(x + 6.0f, y + 3.0f, w, 15.0f), t, (int)strlen(t), ctx.style.font, nk_rgba(0, 0, 0, 0),
                                 k == tut_pg ? C_BG : C_TXT);
                    if (nk_input_is_mouse_click_in_rect(&ctx.input, NK_BUTTON_LEFT, c)) go = k;
                    x += w + 4.0f;
                }
            }
            /* the diagram, at most half of what is left; then the text */
            th = dh - 130.0f - (float)(rows * 20);   /* what the rows above and the Close row leave */
            vh = (float)V->h + 26.0f;
            if (vh > th * 0.5f) vh = th * 0.5f;
            if (vh < 60.0f) vh = 60.0f;
            nk_layout_row_dynamic(&ctx, vh, 1);
            if (nk_group_begin(&ctx, "tut-view", NK_WINDOW_BORDER)) {
                float gw = nk_window_get_content_region_size(&ctx).x;
                if ((float)V->w + 20.0f <= gw) nk_layout_row_dynamic(&ctx, (float)V->h + 12.0f, 1);
                else nk_layout_row_static(&ctx, (float)V->h + 12.0f, V->w + 20, 1);
                if (nk_widget(&r, &ctx))
                    mc_draw(nk_window_get_canvas(&ctx), V, r.x + ((float)V->w + 20.0f <= r.w ? (r.w - (float)V->w) / 2.0f : 10.0f), r.y + 6.0f,
                            P->state[0] ? P->state : 0, 0, &hit);
                nk_group_end(&ctx);
            }
            if (hit && mc_page_of(P->m, hit) >= 0) go = mc_page_of(P->m, hit);
            nk_layout_row_dynamic(&ctx, th - vh > 60.0f ? th - vh : 60.0f, 1);
            if (nk_group_begin(&ctx, "tut-text", NK_WINDOW_BORDER)) {
                float tw = nk_window_get_content_region_size(&ctx).x - 6.0f;
                for (k = 0; k < P->nt; k++) {
                    const char *t = MC_TEXT[P->t0 + k];
                    int note = !strncmp(t, "   ", 3), head = t[0] && t[strlen(t) - 1] == ':';
                    float w = note ? tw * ind[1] : tw;
                    int nl = mc_wraps(note ? t + 3 : t, (int)(w / (float)FONT_W) - 1);
                    float rh = (float)nl * (fh + 2.0f * py) + 2.0f * py + 2.0f;
                    if (note) { nk_layout_row(&ctx, NK_DYNAMIC, rh, 2, ind); nk_spacing(&ctx, 1); }
                    else nk_layout_row_dynamic(&ctx, rh, 1);
                    nk_label_colored_wrap(&ctx, note ? t + 3 : t, note ? C_DIM : head ? C_ACC : C_TXT);
                }
                nk_group_end(&ctx);
            }
            if (go >= 0) tut_pg = go;
            if (tut_pg != was) {                 /* a new page starts at its top */
                nk_group_set_scroll(&ctx, "tut-text", 0, 0);
                nk_group_set_scroll(&ctx, "tut-view", 0, 0);
            }
        }
        nk_layout_row_dynamic(&ctx, 26, 4);
        nk_spacing(&ctx, 3);
        reg("dlg-close");
        if (nk_button_label(&ctx, "Close")) dlg = 0;
    }
    nk_end(&ctx);
}

static void ui_frame(void)
{
    unsigned fl = dlg ? NK_WINDOW_NOT_INTERACTIVE : 0;
    int was = dlg;
    int top = MENU_H + STAT_H, dw = show_io ? DOCK_W : 0, ph = wh - top - BAR_H - SB_H;
    nreg = 0; ntxt = 0; un_sec[0] = 0; un_sec_win[0] = 0;
    apply_theme();
    if (dlg) nk_window_set_focus(&ctx, dlg != 1 ? "dlg-info" : pick_i >= 0 ? "dlg-pick" : "dlg-settings");
    if (dlg != 1) pick_i = -1;
    /* windows that own popups (menus, combos) go last: Nuklear lets a window begun after the popup
     * closes see the same click, so a menu item over the dock would also press the dock widget */
    if (show_io) ui_io(top, ph, fl);
    ui_center(dw, top, ww - dw, ph, fl);
    ui_bar(fl);
    ui_statusbar(fl);
    ui_status(fl);
    ui_menu(fl);
    /* a dialog opened by this frame's click (menu item, key) is first drawn next frame, so the
     * click that opened it cannot also land on whatever sits under the pointer in the dialog */
    if (dlg == was) {
        if (dlg == 1) { ui_settings(); if (pick_i >= 0) ui_pick(); }
        else if (dlg) ui_info();
    }
    /* Inspect's item: its box for render_frame to flash, 2.5 s; a seek that found nothing stops */
    un_fr.w = 0.0f;
    if (un_go[0] && mono_s() - un_go_t < 2.5) { if (!un_box(un_go, &un_fr)) un_fr.w = 0.0f; }
    else { un_go[0] = 0; un_seek = 0; }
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
    for (; y < y1; y++) { unsigned int *d = fb + (long)y * phys_w + x; for (i = x; i < x1; i++) *d++ = c; }
}

/* a layout coordinate in window pixels: floor of v * zoom / 100 */
static int sc(int v) { return v >= 0 ? v * fb_zoom / 100 : -((-v * fb_zoom + 99) / 100); }
static int sct(int t) { t = (t < 1 ? 1 : t) * fb_zoom / 100; return t < 1 ? 1 : t; }

/* a rectangle in layout units */
static void fill_l(int x, int y, int w, int h, unsigned int c) { fill(sc(x), sc(y), sc(x + w) - sc(x), sc(y + h) - sc(y), c); }

static void line(int x0, int y0, int x1, int y1, int t, unsigned int c)
{
    int dx = x1 > x0 ? x1 - x0 : x0 - x1, dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy, e2, o;
    if (t < 1) t = 1;
    o = t / 2;
    for (;;) {
        fill(x0 - o, y0 - o, t, t, c);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;                  /* both steps test the error from before either: else x can step past x1 */
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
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

/* text in layout units, one FONT_W cell per character.  At 150 % and up a cell is at least 9 x 19 window pixels and
 * gets a 10x20 glyph, font10x20.h, whose ink is columns 1..9, on the 6x13 baseline; below that the 6x13 glyph is
 * drawn with each of its pixels scaled. */
static void text(int x, int y, const char *s, int n, unsigned int c)
{
    int i, r, b;
    if (fb_zoom >= 150) {
        int base = sc(y + FONT_ASC) - FONT2_ASC;
        for (i = 0; i < n; i++) {
            int ch = (unsigned char)s[i], px0 = sc(x + i * FONT_W), cw = sc(x + (i + 1) * FONT_W) - px0;
            const unsigned short *g;
            if (ch < 32 || ch > 126) ch = '?';
            g = FONT2[ch - 32];
            px0 += (cw - 9) / 2 - 1;
            if (px0 + FONT2_W <= cx0 || px0 >= cx1) continue;
            for (r = 0; r < FONT2_H; r++) {
                int py = base + r;
                if (py < cy0 || py >= cy1 || !g[r]) continue;
                for (b = 1; b < FONT2_W; b++)
                    if (g[r] & (0x8000 >> b)) { int px = px0 + b; if (px >= cx0 && px < cx1) fb[(long)py * phys_w + px] = c; }
            }
        }
        return;
    }
    if (fb_zoom != 100) {
        for (i = 0; i < n; i++) {
            int ch = (unsigned char)s[i], gx = x + i * FONT_W;
            const unsigned char *g;
            if (ch < 32 || ch > 126) ch = '?';
            g = FONT[ch - 32];
            for (r = 0; r < FONT_H; r++)
                for (b = 0; b < FONT_W; b++)
                    if (g[r] & (0x80 >> b)) fill_l(gx + b, y + r, 1, 1, c);
        }
        return;
    }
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
                if (g[r] & (0x80 >> b)) { int px = x + b; if (px >= cx0 && px < cx1) fb[(long)py * phys_w + px] = c; }
        }
    }
}

static void present(void);
static int fb_alloc(int w, int h);

/* the spectrogram into the w x h window pixels at x0, y0, row 0 at the bottom: each pixel the loudest cell it covers */
static void spec_blit(int x0, int y0, int w, int h)
{
    static int *xc;
    static long xcap;
    unsigned int lut[256];
    int i, x, y, xa, xb, cols = eng.spec_cols, rows = spec_show_rows, R = eng.spec_rows;
    if (cols <= 0 || rows <= 0 || rows > R || w <= 0 || h <= 0) return;
    if (w + 1 > xcap) {
        int *n = (int *)realloc(xc, sizeof(int) * (size_t)(w + 1));
        if (!n) return;
        xc = n; xcap = w + 1;
    }
    for (x = 0; x <= w; x++) xc[x] = (int)((long)x * cols / w);       /* pixel x covers columns xc[x] .. xc[x + 1] - 1 */
    for (i = 0; i < 256; i++) lut[i] = pack(spec_lut[i]);
    xa = x0 < cx0 ? cx0 : x0; xb = x0 + w > cx1 ? cx1 : x0 + w;
    for (y = y0 < cy0 ? cy0 : y0; y < y0 + h && y < cy1; y++) {
        int j = y0 + h - 1 - y, r0 = (int)((long)j * rows / h), r1 = (int)((long)(j + 1) * rows / h);
        unsigned int *d = fb + (long)y * phys_w;
        if (r1 <= r0) r1 = r0 + 1;
        for (x = xa; x < xb; x++) {
            int c, c1 = xc[x - x0 + 1], r, m = 0;
            c = xc[x - x0];
            if (c1 <= c) c1 = c + 1;
            for (; c < c1; c++) {
                const unsigned char *col = eng.spec + (long)c * R;
                for (r = r0; r < r1; r++) if (col[r] > m) m = col[r];
            }
            d[x] = lut[m];
        }
    }
}

static void render_frame(void)
{
    const struct nk_command *c;
    cx0 = 0; cy0 = 0; cx1 = phys_w; cy1 = phys_h;
    fill(0, 0, phys_w, phys_h, pack(C_BG));
    nk_foreach(c, &ctx) {
        switch (c->type) {
        case NK_COMMAND_SCISSOR: {
            const struct nk_command_scissor *s = (const struct nk_command_scissor *)c;
            cx0 = s->x < 0 ? 0 : sc(s->x); cy0 = s->y < 0 ? 0 : sc(s->y);
            cx1 = sc(s->x + s->w); cy1 = sc(s->y + s->h);
            if (cx1 > phys_w) cx1 = phys_w;
            if (cy1 > phys_h) cy1 = phys_h;
        } break;
        case NK_COMMAND_LINE: {
            const struct nk_command_line *l = (const struct nk_command_line *)c;
            line(sc(l->begin.x), sc(l->begin.y), sc(l->end.x), sc(l->end.y), sct(l->line_thickness), pack(l->color));
        } break;
        case NK_COMMAND_RECT: {
            const struct nk_command_rect *r = (const struct nk_command_rect *)c;
            int t = sct(r->line_thickness), x0 = sc(r->x), y0 = sc(r->y), w = sc(r->x + r->w) - x0, h = sc(r->y + r->h) - y0;
            unsigned int k = pack(r->color);
            fill(x0, y0, w, t, k); fill(x0, y0 + h - t, w, t, k);
            fill(x0, y0, t, h, k); fill(x0 + w - t, y0, t, h, k);
        } break;
        case NK_COMMAND_RECT_FILLED: {
            const struct nk_command_rect_filled *r = (const struct nk_command_rect_filled *)c;
            fill_l(r->x, r->y, r->w, r->h, pack(r->color));
        } break;
        case NK_COMMAND_RECT_MULTI_COLOR: {
            const struct nk_command_rect_multi_color *r = (const struct nk_command_rect_multi_color *)c;
            fill_l(r->x, r->y, r->w, r->h, pack(r->left));
        } break;
        case NK_COMMAND_CIRCLE_FILLED: {
            const struct nk_command_circle_filled *r = (const struct nk_command_circle_filled *)c;
            ellipse(sc(r->x), sc(r->y), sc(r->x + r->w) - sc(r->x), sc(r->y + r->h) - sc(r->y), 0, pack(r->color));
        } break;
        case NK_COMMAND_CIRCLE: {
            const struct nk_command_circle *r = (const struct nk_command_circle *)c;
            ellipse(sc(r->x), sc(r->y), sc(r->x + r->w) - sc(r->x), sc(r->y + r->h) - sc(r->y), sct(r->line_thickness),
                    pack(r->color));
        } break;
        case NK_COMMAND_TRIANGLE_FILLED: {
            const struct nk_command_triangle_filled *t = (const struct nk_command_triangle_filled *)c;
            struct nk_vec2i a, b, d;
            a.x = (short)sc(t->a.x); a.y = (short)sc(t->a.y); b.x = (short)sc(t->b.x); b.y = (short)sc(t->b.y);
            d.x = (short)sc(t->c.x); d.y = (short)sc(t->c.y);
            tri(a, b, d, pack(t->color));
        } break;
        case NK_COMMAND_TRIANGLE: {
            const struct nk_command_triangle *t = (const struct nk_command_triangle *)c;
            unsigned int k = pack(t->color);
            int lt = sct(t->line_thickness);
            line(sc(t->a.x), sc(t->a.y), sc(t->b.x), sc(t->b.y), lt, k);
            line(sc(t->b.x), sc(t->b.y), sc(t->c.x), sc(t->c.y), lt, k);
            line(sc(t->c.x), sc(t->c.y), sc(t->a.x), sc(t->a.y), lt, k);
        } break;
        case NK_COMMAND_IMAGE: {
            const struct nk_command_image *im = (const struct nk_command_image *)c;
            if (im->img.handle.ptr == &spec_blit_tag)
                spec_blit(sc(im->x), sc(im->y), sc(im->x + im->w) - sc(im->x), sc(im->y + im->h) - sc(im->y));
        } break;
        case NK_COMMAND_TEXT: {
            const struct nk_command_text *t = (const struct nk_command_text *)c;
            if (t->background.a) fill_l(t->x, t->y, t->w, t->h, pack(t->background));
            text(t->x, t->y, (const char *)t->string, t->length, pack(t->foreground));
        } break;
        default: break;
        }
    }
    if (un_fr.w > 0.0f && (int)((mono_s() - un_go_t) * 4.0) % 2 == 0) {   /* Inspect's item, over every window */
        int t = sct(3.0f), x0 = sc(un_fr.x - 4.0f), y0 = sc(un_fr.y - 4.0f), w = sc(un_fr.x + un_fr.w + 4.0f) - x0,
            h = sc(un_fr.y + un_fr.h + 4.0f) - y0;
        unsigned int k = pack(C_HEAT2);
        cx0 = 0; cy0 = 0; cx1 = phys_w; cy1 = phys_h;
        fill(x0, y0, w, t, k); fill(x0, y0 + h - t, w, t, k);
        fill(x0, y0, t, h, k); fill(x0 + w - t, y0, t, h, k);
    }
    nk_clear(&ctx);
    present();
    if (ui_zoom != fb_zoom) fb_alloc(phys_w, phys_h);    /* a new size from Settings > UI: the next frame lays out on it */
}

static void ui(void) { double t = mono_s(); spec_update(); ui_frame(); ui_acc += mono_s() - t; }
static void render(void) { double t = mono_s(); render_frame(); ui_acc += mono_s() - t; }

/* the window is w x h pixels; the UI is laid out on w x h / zoom of them (Settings > UI > Size) and drawn at the
 * window's own resolution, the text in the 10x20 font from 150 % up.
 * A zoom that would leave the layout under 640 x 400 is stepped down. */
static int fb_alloc(int w, int h)
{
    int z = ui_zoom;
    unsigned int *n;
    while (z > 100 && (w * 100 / z < 640 || h * 100 / z < 400)) z = z > 150 ? 150 : z > 125 ? 125 : 100;
    n = (unsigned int *)malloc((size_t)w * (size_t)h * sizeof *n);
    if (!n) return 0;
    free(fb); fb = n; ww = w * 100 / z; wh = h * 100 / z; phys_w = w; phys_h = h; fb_zoom = z;
    return 1;
}

static void present(void) { plat_present(fb, phys_w, phys_h); }

/* ======================= input ======================= */
static void key_event(const PEvent *e)
{
    int ctrl = (e->mods & PM_CTRL) != 0, shift = (e->mods & PM_SHIFT) != 0;
    int ch = e->ch >= 'A' && e->ch <= 'Z' ? e->ch - 'A' + 'a' : e->ch;
    if (voice_key(e->key, ch, e->down)) return;    /* voice.ptt_key: held to talk */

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
    case PE_MOTION: nk_input_motion(&ctx, e->x * ww / phys_w, e->y * wh / phys_h); break;
    case PE_BUTTON:
        nk_input_button(&ctx, e->button == PB_LEFT ? NK_BUTTON_LEFT : e->button == PB_RIGHT ? NK_BUTTON_RIGHT : NK_BUTTON_MIDDLE,
                        e->x * ww / phys_w, e->y * wh / phys_h, e->down);
        return e->down;
    case PE_SCROLL: nk_input_scroll(&ctx, nk_vec2(0, e->scroll)); break;
    case PE_KEY: key_event(e); break;
    case PE_RESIZE:
        if (e->x > 0 && e->y > 0 && (e->x != phys_w || e->y != phys_h)) fb_alloc(e->x, e->y);
        break;
    case PE_QUIT: quit = 1; break;
    default: break;
    }
    return 0;
}

static void *nk_malloc(nk_handle h, void *old, nk_size n) { (void)h; (void)old; return malloc(n); }
static void nk_mfree(nk_handle h, void *p) { (void)h; free(p); }

static void bench_stdout(const char *s) { puts(s); fflush(stdout); }

/* --rf-check FILE...: the checks the GUI runs on a rules or parameter file edited by hand; txrules_check.py's output */
static int rf_check_files(int n, char **paths)
{
    int i, bad = 0;
    char *out = (char *)malloc(65536);
    if (!n || !out) { fprintf(stderr, "usage: ne0k-nuklear --rf-check rf_params.json ...\n"); free(out); return 2; }
    for (i = 0; i < n; i++) {
        FILE *f = fopen(paths[i], "rb");
        char *b;
        long len;
        int np, errs, rules;
        if (!f) { printf("%s: %s\n", paths[i], strerror(errno)); bad++; continue; }
        fseek(f, 0, SEEK_END); len = ftell(f); fseek(f, 0, SEEK_SET);
        if (len > (1L << 20)) { printf("%s: %ld bytes, over the %ld byte limit\n", paths[i], len, 1L << 20); fclose(f); bad++; continue; }
        b = (char *)malloc((size_t)len + 1);
        if (!b || (long)fread(b, 1, (size_t)len, f) != len) { printf("%s: read failed\n", paths[i]); fclose(f); free(b); bad++; continue; }
        fclose(f);
        b[len] = 0;
        errs = rfp_check_text(paths[i], b, len, out, 65536, &np, &rules);
        free(b);
        if (errs) { printf("%s\n", out); bad++; }
        else printf("ok: %s: %d %s\n", paths[i], np, rules ? "rulesets" : "parameters");
    }
    free(out);
    return bad ? 1 : 0;
}

/* frames when nothing was typed or clicked: audio blocks, ports and the timer wake the loop far more often, and each
 * frame is a full layout and a full software redraw.  At most UI_IDLE_FPS a second, and spaced so idle frames take no
 * more than UI_IDLE_SHARE of the time: a frame that costs 60 ms is drawn every 1.2 s.  The window still shows a frame
 * at least every UI_IDLE_MAX_S.  Input is drawn at once. */
#define UI_IDLE_FPS 10
#define UI_IDLE_SHARE 0.05
#define UI_IDLE_MAX_S 20.0

/* the screensaver, Settings > UI > Screensaver: after ui.screensaver_min minutes with no key, click, scroll or mouse
 * move, the idle frames stop laying out the UI and draw screensaver_circles.c straight into the framebuffer.  Nuklear
 * is not called while it shows, so every window, scroll position and fold is as it was when the first input wakes it,
 * and that input goes no further.  Its frames come at most SAVER_FPS a second and take at most SAVER_SHARE of the
 * time; the modem, ports and control console are polled as before. */
#define SAVER_FPS 15
#define SAVER_SHARE 0.10
static double saver_input_t, saver_s;
static int saver_on;

static void saver_ring(void *u, int cx, int cy, int r, unsigned long rgb)
{
    int x0 = sc(cx - r), y0 = sc(cy - r);
    (void)u;
    ellipse(x0, y0, sc(cx + r) - x0, sc(cy + r) - y0, sct(1), (unsigned int)rgb);
}

static double saver_test_at;      /* Settings > UI > Test: the saver starts at this time whatever the idle minutes; 0 none */
#define SAVER_TEST_DELAY_S 1.5

/* seconds until the saver is due, 0 when it is due now, -1 when it is off and no test is armed */
static double saver_in(double now)
{
    int m = (int)sf_num("ui.screensaver_min");
    double in = -1.0;
    if (m > 0) in = saver_input_t + 60.0 * m - now;
    if (saver_test_at > 0.0 && (in < 0.0 || saver_test_at - now < in)) in = saver_test_at - now;
    return in < 0.0 && in != -1.0 ? 0.0 : in;
}

static int saver_due(double now) { return saver_in(now) == 0.0; }

static void saver_test(void) { saver_test_at = mono_s() + SAVER_TEST_DELAY_S; }

/* one saver frame on the layout area ww x wh; 0 when it is too small for one, and a normal frame is drawn */
static int saver_frame(void)
{
    if (!sc_circles_update((float)ww, (float)wh, (unsigned long)(mono_s() * 1000.0))) return 0;
    cx0 = 0; cy0 = 0; cx1 = phys_w; cy1 = phys_h;
    fill(0, 0, phys_w, phys_h, 0);
    sc_circles_paint(saver_ring, 0);
    present();
    return 1;
}

static void saver_stop(void) { if (saver_on) { saver_on = 0; sc_circles_reset(); } }

/* every window event: notes the input; 1 when it only woke the saver and goes no further.  A key or button release
 * always goes on, so a held voice.ptt_key still unkeys. */
static int saver_wake(const PEvent *e)
{
    int was = saver_on;
    if (e->type != PE_MOTION && e->type != PE_BUTTON && e->type != PE_SCROLL && e->type != PE_KEY) return 0;
    /* a test armed and not shown yet: the release of the click that armed it and the hand leaving the mouse do not
       cancel it; a key, a click or a scroll does */
    if (saver_test_at > 0.0 && !was && (e->type == PE_MOTION || ((e->type == PE_KEY || e->type == PE_BUTTON) && !e->down)))
        return 0;
    saver_test_at = 0.0;
    saver_input_t = mono_s();
    saver_stop();
    return was && !((e->type == PE_KEY || e->type == PE_BUTTON) && !e->down);
}

int main(int argc, char **argv)
{
    PEvent ev;
    int i, hold, ctl_port = 0, arg_power = 0, want_udp = 0;
    double t_drawn = 0.0, t_f;
    const char *ctl_bind = "127.0.0.1", *arg_rx = 0, *arg_tx = 0;
    struct nk_allocator al;

    hsl_set_ram(aio_ram_bytes());                          /* the OFDM links refuse to start where they would not fit */
    hsl_set_trace(ct_hook, 0);                             /* every link's call state, for the Event Log's call views */
    if (argc > 1 && !strcmp(argv[1], "--bench")) {         /* --bench [fs [lo [hi [snr [nfft [pilot]]]]]] */
        return rk_bench(argc > 2 ? atoi(argv[2]) : 22050, argc > 3 ? atof(argv[3]) : 400.0, argc > 4 ? atof(argv[4]) : 3500.0,
                        argc > 5 ? atof(argv[5]) : 25.0, 10.0, argc > 6 ? atoi(argv[6]) : 0, argc > 7 ? atoi(argv[7]) : 0, bench_stdout);
    }
    if (argc > 1 && !strcmp(argv[1], "--linkbench"))       /* --linkbench [fs [lo [hi [nfft [bits [chunk [payload]]]]]]] */
        return rk_link_bench(argc > 2 ? atoi(argv[2]) : 48000, argc > 3 ? atof(argv[3]) : 400.0, argc > 4 ? atof(argv[4]) : 4000.0,
                             25.0, 10.0, argc > 5 ? atoi(argv[5]) : 1024, argc > 6 ? atoi(argv[6]) : 2,
                             argc > 7 ? atoi(argv[7]) : 32, argc > 8 ? atoi(argv[8]) : 200, bench_stdout);
    if (argc > 1 && !strcmp(argv[1], "--cssbench"))        /* --cssbench [dur [frames [snr [trace]]]] */
        return rk_css_bench(argc > 2 ? atof(argv[2]) : 0.3, argc > 3 ? atoi(argv[3]) : 0, argc > 4 ? atof(argv[4]) : 10.0,
                            argc > 5 ? atoi(argv[5]) : 0, bench_stdout);
    if (argc > 1 && !strcmp(argv[1], "--selftest")) return rk_selftest();
    if (argc > 1 && !strcmp(argv[1], "--rf-check")) return rf_check_files(argc - 2, argv + 2);
    if (argc > 1 && !strcmp(argv[1], "--txgate-script")) return txg_script(stdin, stdout);
    signal(SIGPIPE, SIG_IGN);                          /* a control client that hangs up must not kill the modem */
    aio_set_exe(argv[0]);
    g_argv0 = argv[0];
    {   /* rf_params.json and ism_rules.json beside the executable come before the source tree's */
        char rp[4096], *sl;
        if (realpath(argv[0], rp) && (sl = strrchr(rp, '/')) != 0) { *sl = 0; rfp_set_exe_dir(rp); }
    }
    if (rk_open(&eng, 48000) != 0) { fprintf(stderr, "engine init failed\n"); return 1; }
    sf_init();
    ds_ready();                                        /* Settings > I/O slots, devslot.h */
    {                                                  /* the CSS noise floors measured here, next to the settings file */
        char np[600], *dot;
        sprintf(np, "%.580s", plat_cfg_path());
        dot = strrchr(np, '.');
        if (dot && !strchr(dot, '/')) *dot = 0;
        strcat(np, ".css_nf");
        cmf_nf_cache_file(np);
    }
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
    sf_apply();                                        /* rk_open used the engine's own defaults: the settings' now */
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
    fpu_check();
    if (want_udp || getenv("NE0K_UDP")) udp_open();   /* a single-app guest has no command line: env from the kernel cmdline */
    if (getenv("NE0K_SERIAL")) ser_open(getenv("NE0K_SERIAL"), 115200L);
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
    saver_input_t = mono_s();
    while (headless && !quit && !got_term) { headless_wait(); bg_poll(); }
    while (!headless && !quit && !got_term) {
        nk_input_begin(&ctx);
        hold = 0;
        while (!hold && plat_next(&ev)) { if (!saver_wake(&ev)) hold = handle(&ev); }
        nk_input_end(&ctx);
        /* under the saver only input reaches here and it woke the saver, unless it was a window event such as an
           expose: the saver's timer then draws its next frame and Nuklear is not called */
        if (!saver_on) { ui(); nk_clear(&ctx); nk_input_begin(&ctx); nk_input_end(&ctx); }   /* frame 1 reacts to the input */
        bg_poll();
        if (!saver_on) { ui(); render(); t_drawn = mono_s(); }                              /* frame 2 settles popups / focus, is drawn */
        if (hold) continue;                                /* the release is still queued */
        /* the idle frames: the timer is armed for the next one before every sleep, as bg_poll sets plat_timeout_ms
           from the descriptors alone and a window with no audio open would otherwise sleep until the next input */
        while (!quit && !got_term) {
            double wait_s, due, now = mono_s();
            if (saver_due(now)) {                          /* the screensaver's own rate and budget */
                wait_s = saver_s / SAVER_SHARE;
                if (wait_s < 1.0 / SAVER_FPS) wait_s = 1.0 / SAVER_FPS;
            } else if (spec_shown()) {                     /* the spectrograph's own steps and budget */
                double fps = spec_rate() > UI_IDLE_FPS ? spec_rate() : UI_IDLE_FPS;
                wait_s = frame_s / (spec_lim(sf_num("ui.spec_cpu"), 5, 90) / 100.0);
                if (wait_s < 1.0 / fps) wait_s = 1.0 / fps;
            } else {
                wait_s = frame_s / UI_IDLE_SHARE;
                if (wait_s < 1.0 / UI_IDLE_FPS) wait_s = 1.0 / UI_IDLE_FPS;
            }
            if (wait_s > UI_IDLE_MAX_S) wait_s = UI_IDLE_MAX_S;
            wait_s -= now - t_drawn;
            due = saver_in(now);                           /* the saver starts on time, not at the next idle frame */
            if (due > 0.0 && !saver_on && due < wait_s) wait_s = due;
            if (wait_s > 0.0) {                            /* drawn lately: the timer brings the next frame */
                int ms = (int)(wait_s * 1000.0) + 1;
                if (!plat_timeout_ms || ms < plat_timeout_ms) plat_timeout_ms = ms;
                if (!plat_wait(udp_fd)) break;             /* input: the outer loop */
                bg_poll();
                continue;
            }
            t_f = mono_s();
            if (saver_due(t_f) && saver_frame()) {
                saver_on = 1;
                t_drawn = mono_s();
                saver_s = saver_s > 0.0 ? 0.5 * saver_s + 0.5 * (t_drawn - t_f) : t_drawn - t_f;
                continue;
            }
            saver_stop();                                  /* ui.screensaver_min changed, or the window is too small */
            nk_input_begin(&ctx); nk_input_end(&ctx);
            ui(); render();
            t_drawn = mono_s();
            frame_s = frame_s > 0.0 ? 0.5 * frame_s + 0.5 * (t_drawn - t_f) : t_drawn - t_f;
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
