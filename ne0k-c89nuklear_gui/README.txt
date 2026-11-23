ne0k modem -- C89 Nuklear demo -- Linux, macOS
=============================================

What this is
  The modemgui layout (ne0k-pyqt6-gui) rebuilt on the Nuklear immediate-mode UI library --
  nuklear.h, MIT / public domain -- in C89, with no Python and no Qt, around the same C DSP cores
  the Qt GUI loads -- ofdm_dx / ofdm_mod / ofdm_dem / ofdm_sync / ofdm_frame / rs255, css_enc.
  The point is the size: the PySide6 build is ~150 MB, this is one small binary.
  Every frame is drawn in software with a built-in 6x13 font -- font.h, from the public-domain X11
  misc-fixed face; only the window layer differs per platform:
      plat_x11.c   Linux: Xlib.  libX11 is part of every X desktop.
      plat_mac.c   macOS: Cocoa, through the Objective-C runtime's C API.  System frameworks only.

Run
  Linux
    ./ne0k-nuklear            needs an X display -- libX11, libm; opens at 800x600, resizable
    ./ne0k-nuklear --udp      same, with the UDP data port open from the start
    ./ne0k-nuklear --selftest headless: OFDM loopback at 30/20/12 dB SNR + a CSS burst, PASS/FAIL
  macOS -- 11 or later, Apple silicon and Intel: one universal binary
    Double-click NE0K-Modem.app.  Nothing to install: no XQuartz, no Homebrew.
    The app is ad-hoc signed, not notarized.  The first time, macOS may say it cannot verify the
    developer: Control-click the app > Open -- macOS 15: System Settings > Privacy & Security >
    Open Anyway.  From a terminal the same flags work:
        NE0K-Modem.app/Contents/MacOS/ne0k-nuklear --udp | --selftest
    Command-Q quits; Command stands in for Control in the shortcuts.  Settings are saved to
    ~/Library/Application Support/ne0k-nuklear.cfg -- Linux: ne0k-nuklear.cfg in the working dir.

Sending data: the UDP data port, no chat box in the GUI
  User data does not get typed into the GUI.  Open the UDP port -- I/O dock > UDP port, or --udp:
  every datagram sent to 127.0.0.1:5000 goes on the air as one message, and every payload the
  modem decodes is sent to 127.0.0.1:5001 -- the same scheme as the Qt app's UDP port.  Ports and
  addresses are on Settings > Broadcast (udp.*); they take effect the next time the port opens.
  The console for it is a separate demo shipped beside the GUI:
      ./demos/udp_chat/udp_chat            type a line + Enter to send, decoded lines print as RX:
      ./demos/udp_chat/udp_chat -1 < file  one-shot: send each line, exit 0 when all came back
  Test loopback (Audio I/O) and Edit > Send ID still send a fixed string from the GUI itself.

Colours and size
  Default is Mono B&W high contrast, dark.  Settings > UI sets the window: Size -- 100 / 125 / 150 /
  200 %: text and widgets drawn larger; stepped down when the window is too small for it -- Dark or
  Light, light keeps each profile's hue on a light ground, and the UI colours slider, which steps
  through: Mono B&W, R amber, G green, B blue -- single-hue: fine for any colour vision -- Blue / orange,
  red-green safe, Teal / vermillion, blue-yellow safe, Custom.  The FFT colours slider in the
  bottom bar picks the spectrograph's palette from the same list, on its own.
  Nothing relies on hue alone: ramps rise in brightness, ERR markers are outlined crosses while TX
  and RX are filled bars.  Editing any colour on the UI page forks the profile into Custom;
  File > Save Settings writes it all -- theme=, fft_theme=, ui_light=, ui_zoom=, sections=, color.*=
  to ne0k-nuklear.cfg in the current folder.

Side panel
  I/O Type, Audio I/O, CPU / DSP, Link Info, Serial uart info and UDP port, each folded by its title
  bar (^ open, v folded); the Spectrograph folds the same way.  CPU / DSP: process CPU, all threads,
  the share of real time spent in the receive / transmit DSP, and in drawing the window (1 s).

Settings
  Settings has the 12 pages of the Qt app, generated from ne0k-pyqt6-gui/UI_MAP.md section 6 by
  src/gen_settings.sh into src/settings_tab.h, plus UI.  Bright labels reach the engine:
  the OFDM page -- band, FFT size, cyclic prefix, pilots, payload bytes, bits per carrier: applied on
  OK, the engine is rebuilt and rolls back if the combination is rejected -- and the udp.* fields.
  Grey fields are stored in ne0k-nuklear.cfg only.

Real devices, remote control, headless
  Open audio (I/O dock) or AUDIO OPEN on the control port puts the modem on a real device; the address
  forms are the Qt app's, so the same lines work on either GUI:
      pulse:[NAME]  alsa:[PCM]          Linux sound cards, libpulse / libasound loaded at run time
      ca:[N|NAME]  sd:[N|NAME]          macOS CoreAudio, DEVICES lists the indexes; empty = default
      <any sound card>/iq  (/qi)        stereo device as I/Q: L = I, R = Q
      iq:HOST:PORT[/cf32|/sc16]         complex baseband socket -- gr_rf_medium.py node, iq_connector.py
      gr:HOST:PORT                      the audio modem on the GNU Radio medium (I = audio, Q = 0)
      rtlsdr:FREQ[,g=][,p=][,d=]        local RTL-SDR FM receiver through rtl_fm, RX only
      cmd:"COMMAND"  file:x.wav  loop:[NOISE_DBFS][,ppm=P]  null: ppm=: a far end P ppm fast, for tests
  I/O type "GNU Radio, local" starts gnuradio/gr_rf_medium.py -- shipped in this zip; needs a Python with
  GNU Radio: apt install gnuradio, or MODEMGUI_GR_PYTHON -- unless one already runs; several GUIs on one
  machine become nodes 0, 1, ... of it.  "remote" dials Settings > Output Device host:port.
  The receiver streams: band filter -> clock-drift resampler -> the active modem's receiver.
    OFDM  default gate-free, ofdm_live.c: the preamble scan -- ofdm_dx_find, acquisition pass 1 -- says where
          frames are; a burst runs while frame starts keep coming and is decoded once, or as soon as its
          link frame is complete.  ofdm.power_save on (POWER ON / RESTART): the Qt app's gated path instead --
          ofdm_rxs, 50 ms RMS over ofdm.carrier_db, nothing under it decoded.  GATE only moves the meter.
    CSS   the Qt app's live receiver, engine/css_longrx.py, in C, at every symbol length: every sample to
          one multi-tier matched-filter scanner per frame geometry -- css_mfrx.c, the port of
          css_decoder.decode_longsym_mf: room whitening, two-stage acquisition, the symbol grid fitted
          over the last 24 chirps, whole-symbol and folded re-phase, tier 3 chunk re-scan with a local grid
          refit and every preamble offset, the previous-frame look -- for the main and the short 2-byte
          frames, plus css_trk -- chirp grids: own / peer / echo, carrier sense, the peer's clock.  No
          level gate.  The scanners decide where a transmission starts and ends; its chunks become a packet
          by chunk number; one with a missing chunk is re-scanned whole -- tier 4, a slice per audio block
          and what is still missing is reported, tier 5.  Packets are css_modem's
          [src|dst][type|seq] + payload, laid out sample for sample as css_encoder.encode() does, so the
          C89 and Qt GUIs talk to each other.  general.node_id / peer_id address them; SET general.modem
          css | ofdm_only picks the modem, the Modulation combo too.
  TX is levelled to ofdm.amplitude / css.amplitude, peak.  A frame heard during our own TX is logged as
  our own and not delivered.

  OFDM handshake, general.modem ofdm_only.  POWER ON / RESTART starts the Qt app's handshake before any
  data, as the Qt OFDM link does on every link type: each side sends a channel probe, the responder
  answers with the initiator's bit table, BAT_REPORT, the initiator acknowledges with the responder's,
  BAT_ACK, the responder sends GO.  general.role -- auto: the lower node id initiates -- the ofdm.wait_*,
  hs_retries, hs_timeout_s, poll_s and probe keys, general.keyup_tone / keyup_lead_s and ignore_busy
  apply.  Probes, messages -- RobustLink, rate ladder -- and the table wire format are the Qt app's, so a
  c89 node and a Qt node handshake with each other.  OFDM SENDs are refused until the link is up;
  INFO shows ofdm.link, handshake | up | failed, and, once up, both negotiated tables.
  Once up, data runs on the negotiated tables in the Qt link frame -- [src<<4|dst][seq][ack][len][crc16]
  [data], ofdm.chunk_bytes per OFDM frame -- so it decodes on a Qt node and the other way round.
  general.link_type half: time is cut into ofdm.window_s windows from the end of the handshake, the
  initiator sends in the even ones; one SEND, up to the window capacity, is resent up to ofdm.retries
  times until the peer ACKs it, SENDWAIT returns then.  oneway: general.sender, initiator | responder |
  both, sends, frames of up to 249 B ofdm.gap_s apart; the other end listens, bursts end after ofdm.hang_s
  of quiet.  Frames from or to other node ids are ignored.  INFO ofdm.link.data has the counters.
  With ham station ID on -- ham.enabled, ham.ident_mode ham, a callsign -- each node sends its ID on its own
  before its first handshake burst; that starts the ham.id_interval_s, 10 min, timer, and no ID is sent
  again until a transmission would end within 30 s of the mark, a tenth of a shorter interval: a
  handshake burst gets the ID in front of it, a oneway frame carries it.  A half-duplex window frame
  cannot: that ID is owed and timer 2, ham.id_end_delay_s, sends it once the line is quiet.  As in the
  Qt app.
  full: both ends on the air at once, as the Qt app.  ofdm.duplex fdd splits the band around
  ofdm.duplex_guard_hz -- by bits or Hz, ofdm.duplex_split / dl_frac / ratio -- each end filters its own half
  away, the Qt elliptic filter; ec uses the whole band both ways and subtracts an echo canceller trained on
  the echo of our own probe, ofdm.ec_taps.  Once up each end keeps its carrier on: one chunk at a time
  with a running counter, DATA when due else a filler, our ACK in every chunk; a SEND of up to 4096 B goes
  as chunk-sized pieces through a sliding window -- ofdm.ec_window, resent after at most ofdm.ack_wait_s;
  SENDWAIT returns once all are ACKed.  The tables change on the stream -- TBL1, TBF1 pieces -- and come back
  up by the data and by a re-probe -- PRQ1, ofdm.reprobe_s / reprobe_off_s / reprobe_bits.
  stream / arq / bcast handshake only, no data plane in the c89 build yet.
  Note, the Qt app does the same: the half-duplex capacity is measured without the 2 s key-up tone, so
  at the default 5 s window a SEND over ~150 B overruns the peer's window and is never ACKed; keep SENDs
  short, lengthen ofdm.window_s, or turn general.keyup_tone off on a line.

  Clock drift.  Two sound cards never agree on the sample rate -- tens of ppm between laptops, -530 ppm on the
  Bluetooth FM transmitter link.  The peer's clock is measured from every OFDM link frame of three or more
  chunks -- a line through the chunk frames' sync positions, ~10 ppm -- and from the CSS chirp grid, and the RX
  stream is resampled onto it, cubic, so later frames demodulate on the peer's own grid.  A burst that fails
  is decoded once more on its measured clock.  DRIFT shows it; DRIFT AUTO, default | OFF | RESET | <ppm>.

  Ranging -- the Qt app's RANGE, same burst and rows, so a C89 node ranges against a Qt node: Barker-13 CSS
  chirp burst, each node times both bursts in its own capture, direct-path leading edge.  Modem off; on
  one host RANGE RESPOND [secs], then RANGE INIT on the other, same band= sym=; RANGE SOLVE
  rtt=<INIT's range.rtt_s> turn=<RESPOND's range.turnaround_s> [ppm=] [bias=] gives the distance, minus
  the mean speaker-to-mic spacing.  Also the Range: respond / initiate buttons in the Audio I/O dock.

  TCP control port -- the Qt app's --control-port, same protocol: one line per command, data lines, then
  OK / ERR:  ./ne0k-nuklear --control-port 5555 --control-bind 0.0.0.0 [--rx ADDR --tx ADDR --power]
  HELP lists the commands: AUDIO OPEN|CLOSE, DEVICES, POWER, CAPTURE, base64 WAV of the last <= 29 s
  heard, MIXER, OS volume via pactl / amixer / osascript, SET / GET / LIST, SEND / SENDWAIT / READ,
  TEXT, UDP, INFO, LOG, RANGE, DRIFT.  No authentication: bind beyond 127.0.0.1 only on a trusted network,
  remote.allow = host filter.  --headless runs without a window, and is used automatically when there
  is no display but a control port was asked for; the log goes to stdout.
  --selftest-live checks the streaming path through loop: with no hardware.

What is real and what is labelled only
  REAL   OFDM link frame: RS coding, interleave, sync, QPSK carriers in 200-2700 Hz, CRC-16 link
         frame; loopback through an AWGN channel when no audio is open, or a real device as above.
  REAL   UDP data port, data port, NE0K_DATA, serial console, NE0K_SERIAL, TCP control port.
  REAL   CSS on an open device: css_modem packets out, css_encoder.encode() layout, and in -- the multi-tier
         MF receiver, tiers 1-5, main + short geometry, + css_trk; the loopback demo without audio still
         only draws a chirp pair.  css_pll, decode(), remains for CSSBENCH only.
  REAL   clock-drift tracking -- OFDM chunk timing, CSS chirp grid -- and two-way ranging, RANGE.
  LABEL  the complex (I/Q) PHY -- I/Q devices carry the real modem: TX as the analytic signal, RX = I --
         mesh / hub / broadcast / test modes, ARQ, CSS ACK / retries, the virtual serial
         port pty.  Choosing them says so in the Log instead of pretending.

The source of every file is in src/ and demos/; src/build.sh is the build script used to make this zip,
it expects the ne0k-audiomodem checkout layout.  View > Inspect UI names lists each control with its
Qt objectName.
