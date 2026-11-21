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

What is real and what is labelled only
  REAL   OFDM link frame: RS coding, interleave, sync, QPSK carriers in 200-2700 Hz, CRC-16 link
         frame, loopback through an AWGN channel, decode, EVM, spectrogram (own FFT).
  REAL   UDP data port (datagrams in -> modem -> decoded datagrams out).
  REAL   CSS: the chirp transmit waveform (css_enc_chirp), shown on the spectrograph.
  LABEL  CSS receive, complex (I/Q) PHY, mesh / hub / broadcast / full duplex / test modes,
         the virtual serial port, sound-card devices.  The controls exist so the layout matches the
         Qt app; choosing them says so in the Log instead of pretending.

No sound card: the channel is in memory (TX -> AWGN -> RX).  The source of every file is in src/
and demos/; src/build.sh is the build script used to make this zip (it expects the ne0k-audiomodem
checkout layout).  View > Inspect UI names lists each control with its Qt objectName.
