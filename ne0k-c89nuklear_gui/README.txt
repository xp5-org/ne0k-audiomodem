ne0k modem -- C89 Nuklear demo (Linux, macOS)
=============================================

What this is
  The modemgui layout (ne0k-pyqt6-gui) rebuilt on the Nuklear immediate-mode UI library
  (nuklear.h, MIT / public domain), in C89, with no Python and no Qt, around the same C DSP cores
  the Qt GUI loads (ofdm_dx / ofdm_mod / ofdm_dem / ofdm_sync / ofdm_frame / rs255, css_enc).
  The point is the size: the PySide6 build is ~150 MB, this is one small binary.
  Every frame is drawn in software with a built-in 6x13 font (font.h, from the public-domain X11
  misc-fixed face); only the window layer differs per platform:
      plat_x11.c   Linux: Xlib.  libX11 is part of every X desktop.
      plat_mac.c   macOS: Cocoa, through the Objective-C runtime's C API.  System frameworks only.

Run
  Linux
    ./ne0k-nuklear            needs an X display (libX11, libm); opens at 800x600, resizable
    ./ne0k-nuklear --udp      same, with the UDP data port open from the start
    ./ne0k-nuklear --selftest headless: OFDM loopback at 30/20/12 dB SNR + a CSS burst, PASS/FAIL
  macOS (11 or later, Apple silicon and Intel: one universal binary)
    Double-click NE0K-Modem.app.  Nothing to install: no XQuartz, no Homebrew.
    The app is ad-hoc signed, not notarized.  The first time, macOS may say it cannot verify the
    developer: Control-click the app > Open (macOS 15: System Settings > Privacy & Security >
    Open Anyway).  From a terminal the same flags work:
        NE0K-Modem.app/Contents/MacOS/ne0k-nuklear --udp | --selftest
    Command-Q quits; Command stands in for Control in the shortcuts.  Settings are saved to
    ~/Library/Application Support/ne0k-nuklear.cfg (Linux: ne0k-nuklear.cfg in the working dir).

Sending data: the UDP data port (no chat box in the GUI)
  User data does not get typed into the GUI.  Open the UDP port (I/O dock > UDP port, or --udp):
  every datagram sent to 127.0.0.1:5000 goes on the air as one message, and every payload the
  modem decodes is sent to 127.0.0.1:5001 -- the same scheme as the Qt app's UDP port.  Ports and
  addresses are on Settings > Broadcast (udp.*); they take effect the next time the port opens.
  The console for it is a separate demo shipped beside the GUI:
      ./demos/udp_chat/udp_chat            type a line + Enter to send, decoded lines print as RX:
      ./demos/udp_chat/udp_chat -1 < file  one-shot: send each line, exit 0 when all came back
  Test loopback (Audio I/O) and Edit > Send ID still send a fixed string from the GUI itself.

Colours
  Default is Mono B&W high contrast.  The Colours slider in the bottom bar (and Settings >
  Appearance) steps through: Mono B&W, R amber, G green, B blue (single-hue: fine for any colour
  vision), Blue / orange (red-green safe), Teal / vermillion (blue-yellow safe), Custom.
  Nothing relies on hue alone: ramps rise in brightness, ERR markers are outlined crosses while TX
  and RX are filled bars.  Editing any colour on the Appearance page forks the profile into Custom;
  File > Save Settings writes it (theme=, color.*=) to ne0k-nuklear.cfg in the current folder.

Settings
  Settings has the 12 pages of the Qt app (generated from ne0k-pyqt6-gui/UI_MAP.md section 6 by
  src/gen_settings.sh into src/settings_tab.h) plus Appearance.  Bright labels reach the engine:
  the OFDM page (band, FFT size, cyclic prefix, pilots, payload bytes, bits per carrier: applied on
  OK, the engine is rebuilt and rolls back if the combination is rejected) and the udp.* fields.
  Grey fields are stored in ne0k-nuklear.cfg only.

Real devices, remote control, headless
  Open audio (I/O dock) or AUDIO OPEN on the control port puts the modem on a real device; the address
  forms are the Qt app's, so the same lines work on either GUI:
      pulse:[NAME]  alsa:[PCM]          Linux sound cards (libpulse / libasound loaded at run time)
      ca:[N|NAME]  sd:[N|NAME]          macOS CoreAudio (DEVICES lists the indexes); empty = default
      <any sound card>/iq  (/qi)        stereo device as I/Q: L = I, R = Q
      iq:HOST:PORT[/cf32|/sc16]         complex baseband socket (gr_rf_medium.py node, iq_connector.py)
      gr:HOST:PORT                      the audio modem on the GNU Radio medium (I = audio, Q = 0)
      rtlsdr:FREQ[,g=][,p=][,d=]        local RTL-SDR FM receiver through rtl_fm (RX only)
      cmd:"COMMAND"  file:x.wav  loop:[NOISE_DBFS][,ppm=P]  null:      (ppm=: a far end P ppm fast, for tests)
  I/O type "GNU Radio, local" starts gnuradio/gr_rf_medium.py (shipped in this zip; needs a Python with
  GNU Radio: apt install gnuradio, or MODEMGUI_GR_PYTHON) unless one already runs; several GUIs on one
  machine become nodes 0, 1, ... of it.  "remote" dials Settings > Output Device host:port.
  The receiver streams: band filter -> clock-drift resampler -> the active modem's receiver.
    OFDM  50 ms gate (8 dB over the room floor, GATE changes it) -> burst decode.
    CSS   the Qt app's continuous receiver (engine/css_stream.py) in C: every sample to css_pll (the C port
          of css_decoder.decode()) and a second css_pll on the short 2-byte frames, plus css_trk (chirp
          grids: own / peer / echo, the peer's clock).  No level gate.  Packets are css_modem's
          [src|dst][type|seq] + payload, laid out sample for sample as css_encoder.encode() does, so the
          C89 and Qt GUIs talk to each other.  general.node_id / peer_id address them; SET general.modem
          css | ofdm_only picks the modem (the Modulation combo too).
  TX is levelled to ofdm.amplitude / css.amplitude (peak).  A frame heard during our own TX is logged as
  our own and not delivered.

  Clock drift.  Two sound cards never agree on the sample rate (tens of ppm between laptops, -530 ppm on the
  Bluetooth FM transmitter link).  The peer's clock is measured from every OFDM link frame of three or more
  chunks (a line through the chunk frames' sync positions, ~10 ppm) and from the CSS chirp grid, and the RX
  stream is resampled onto it (cubic), so later frames demodulate on the peer's own grid.  A burst that fails
  is decoded once more on its measured clock.  DRIFT shows it; DRIFT AUTO (default) | OFF | RESET | <ppm>.

  Ranging (the Qt app's RANGE, same burst and rows, so a C89 node ranges against a Qt node): Barker-13 CSS
  chirp burst, each node times both bursts in its own capture (direct-path leading edge).  Modem off; on
  one host RANGE RESPOND [secs], then RANGE INIT on the other (same band= sym=); RANGE SOLVE
  rtt=<INIT's range.rtt_s> turn=<RESPOND's range.turnaround_s> [ppm=] [bias=] gives the distance (minus
  the mean speaker-to-mic spacing).  Also the Range: respond / initiate buttons in the Audio I/O dock.

  TCP control port (the Qt app's --control-port, same protocol: one line per command, data lines, then
  OK / ERR):  ./ne0k-nuklear --control-port 5555 --control-bind 0.0.0.0 [--rx ADDR --tx ADDR --power]
  HELP lists the commands: AUDIO OPEN|CLOSE, DEVICES, POWER, CAPTURE (base64 WAV of the last <= 29 s
  heard), MIXER (OS volume via pactl / amixer / osascript), SET / GET / LIST, SEND / SENDWAIT / READ,
  TEXT, UDP, INFO, LOG, RANGE, DRIFT.  No authentication: bind beyond 127.0.0.1 only on a trusted network
  (remote.allow = host filter).  --headless runs without a window (and is used automatically when there
  is no display but a control port was asked for); the log goes to stdout.
  --selftest-live checks the streaming path through loop: with no hardware.

What is real and what is labelled only
  REAL   OFDM link frame: RS coding, interleave, sync, QPSK carriers in 200-2700 Hz, CRC-16 link
         frame; loopback through an AWGN channel when no audio is open, or a real device as above.
  REAL   UDP data port, data port (NE0K_DATA), serial console (NE0K_SERIAL), TCP control port.
  REAL   CSS on an open device: css_modem packets out (css_encoder.encode() layout) and in (css_pll +
         short-frame decoder + css_trk); the loopback demo without audio still only draws a chirp pair.
  REAL   clock-drift tracking (OFDM chunk timing, CSS chirp grid) and two-way ranging (RANGE).
  LABEL  the complex (I/Q) PHY (I/Q devices carry the real modem: TX as the analytic signal, RX = I),
         mesh / hub / broadcast / full duplex / test modes, ARQ, CSS ACK / retries, the virtual serial
         port pty.  Choosing them says so in the Log instead of pretending.

The source of every file is in src/ and demos/; src/build.sh is the build script used to make this zip
(it expects the ne0k-audiomodem checkout layout).  View > Inspect UI names lists each control with its
Qt objectName.
