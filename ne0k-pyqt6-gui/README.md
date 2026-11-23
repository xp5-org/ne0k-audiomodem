# NE0K Modem -- modemgui

Front end for the OFDM and CSS modems. The Python modems in `../tests` are the
reference; the C ports beside them (`../tests/{OFDM,CSS}/c`, `../tests/c/rs255.c`)
are what this project loads. Nothing is copied: `make` compiles them in place.

**Status: audio pipe + Linux/Docker environment only.** No GUI, no DSP wiring yet.

## Layout

```
modemgui/
  Makefile            builds build/lib{ofdm,ofdm32,cssmf,cssenc}.so from ../tests
  modemgui/
    native.py         ctypes loader: CPU check, entry-point manifest, ABI smoke test
    cli.py            `python -m modemgui ...`
    audio/
      base.py         Connector / Source / Sink / DeviceInfo / StreamSpec
      registry.py     built-ins + entry points + MODEMGUI_PLUGIN_PATH plugins
      pipe.py         AudioPipe: RX taps, history, TX queue, own-TX flag, meters
      pulse_backend.py       pulse:  sinks, sources, sink monitors (pactl/parec/pacat)
      sounddevice_backend.py sd:     PortAudio (ALSA / WASAPI / CoreAudio)
      file_backend.py        file: / loop: / null:  (no hardware)
  docker/  docker-compose.yml  tests/
```

## Audio model

Everything the modems see is **mono float32 at one fixed rate**, default 48 kHz.
A connector adapts whatever is underneath. Devices are addressed `connector:id`:

| address | meaning |
|---|---|
| `pulse:` / `pulse:<sink-or-source name>` | PulseAudio/PipeWire; empty = server default |
| `pulse:<sink>.monitor` | what a sink is playing — a software loopback, no hardware |
| `sd:<index>` / `sd:name=USB Audio` / `sd:` | PortAudio device, name match survives re-enumeration |
| `file:<path.wav>[#fast,repeat]` | WAV source/sink; paced to real time unless `fast` |
| `loop:<name>` | in-memory bus: sink `loop:x` is heard by source `loop:x` |
| `null:` | silence in / discard out |

**Source** pushes blocks; **Sink** is pulled, `pull(n)` must return exactly n
samples. `AudioPipe` owns one of each and adds: per-consumer bounded taps -- a slow
spectrograph drops *its* blocks, never the decoder's -- a 30 s history addressed by
absolute sample index, a TX queue with `stop_tx()` for immediate silence, and a
per-block `tx_active` flag so analysis can discard the node's own transmissions --
~20 dB hotter than a peer's, and not a channel measurement.

### Adding an SDR / network connector

Subclass `Connector` (`modemgui/audio/base.py`), set `name`, and ship it as
either a setuptools entry point in group `modemgui.connectors`, or a `.py` file
in a directory on `MODEMGUI_PLUGIN_PATH` exposing `CONNECTORS = [YourClass]`.
A plugin that fails to import is listed in `Registry.errors` and skipped.

The contract is audio, not IQ: a PlutoSDR or network SDR connector owns the
radio-side (de)modulation and presents mono float32 at the pipe rate. Not built yet.

GNU Radio and libsdr are I/O types now -- `gr:HOST:PORT` audio on the GNU Radio medium, `rtlsdr:FREQ,g=GAIN`
receive through rtl_fm; `PLAN.md` "I/O types" -- and the complex OFDM modem runs on `iq:` from the CLI,
`iq-send` / `iq-recv` / `iq-p2p` / `iq-mesh`.

### GNU Radio medium: live group tests

`prereqs/gnuradio/gr_rf_medium.py` is a shared RF channel -- mix-minus, one TCP port per node, impairments set per cell
over its control port, SPEC = `prereqs/gnuradio/impair.py`.  Each list below is a test group: member R runs the medium
on a `GNURADIO`-flagged host, members A and B are the modem nodes on other hosts.  Start one with
`POST /api/v1/groups {"test": "css-ofdm-audiomodem.<id>"}`; the cells are matrices in the container's `__testplan__.py`.

| Modulator | Medium | Test id (`gnuradio-...`) | What it covers |
|---|---|---|---|
| complex (I/Q) OFDM | 200 kS/s I/Q | `mesh-2node`, `iq-p2p-2node` | medium pacing; probe -> BAT, 100 kB / 20 kB pair |
| | | `iq-impair-2node` | latency, CFO, echo, fades, noise, PA, F.1487, Doppler, wow/flutter, sound-card clock |
| | | `iq-slot-2node` | targeted BAT-slot blocks / fuzz on data and control frames |
| | | `hf-iq-2node`, `hf-iq-mesh-3node` | HF long runs -- rolling Doppler, EQ narrowing -- p2p / one-way / 3-station hub mesh |
| | | `pluto-duplex-1pair` | in-band full duplex vs FDD vs half duplex, Pluto pair model |
| simple, audio, OFDM | 48 kS/s real audio (`gr:`) | `hf-audio-2node` | HF long runs: oneway, full duplex, stream |
| | | `audio-impair-2node` | the iq impairment classes on the audio path: latency, echo, fade, noise, tone, dropouts, SNR steps, multipath, clock, wow/flutter, tape |
| CSS | 48 kS/s real audio | `css-2node` | live receiver at 0.05 / 0.15 / 0.3 / 0.5 s: SNR down to -6 dB, echo, multipath, clock, impulse, CW carrier, Doppler, HF fading, dropouts; one and two way |
| RobustLink (one-way) | 48 kS/s real audio | `robustlink-1way` | RS / cc, G8-G32, low-SNR set -- wide acquisition, clock tracking, noise MRC: SNR down to -12 dB, pink noise, echo, multipath, clock, tone |
| GUI mesh node | 48 kS/s real audio | `gui-mesh-2node` | `css_only`, `ofdm_only`, `css_then_ofdm`: one acknowledged payload each way per channel |
| Doppler speed sweeps | I/Q 200 kS/s; audio 48 kS/s through an SSB path | `doppler-iq-2node`, `doppler-audio-2node`, `doppler-css-2node` | handshake pass rate vs speed, approaching, compression, and receding, expansion, 3 to 7600 m/s, bare and fading, mobile, channels, fly-bys; `doppler_curve.py` reads off the speed limits per band |
| analog AM / FM, RTL-SDR | real radios | `pluto-am-fm`, `rtlsdr-fm-rx`, `iq-connector` | Pluto TX baseband, RTL-SDR FM RX, the I/Q socket connector |

The audio-only cells run through `tests/hf_cell.py`, OFDM link, and `tests/gr_audio_cell.py` -- CSS, RobustLink, mesh
node -- via `prereqs/gnuradio/gr_hf_node.sh` / `gr_audio_node.sh`; every audio channel spec starts with `audio` so the
medium makes the path analytic before shifting or fading it.  `audio-impair`, `css`, `robustlink` and `gui-mesh` were
added 2026-11-21 and have not run yet: their pass thresholds are placeholders until a clean baseline is measured.

The Doppler sweeps use `impair.py doppler=V@FC_MHZ[@D@T0]`: the path length moves with the station's speed, so a single
delay gives both the carrier shift (FC x V/c) and the (1 + V/c) time compression; with D and T0 it is a fly-by,
closest approach D m at T0 s.  Each speed x direction runs as its own cell, and the medium member's last step,
`prereqs/gnuradio/doppler_curve.py`, fits a logistic per side and prints v90 / v50 on the swept band -- 435 MHz for I/Q,
146 MHz for the audio modems -- then carries the Hz limit over to 14.2 / 146 / 435 MHz.  Edge cells are meant to fail.
Built 2026-11-21, not run yet.

## Run it -- host, no Docker

```
make                                   # C cores
python3 -m modemgui native             # load + ABI smoke
python3 -m modemgui devices
python3 -m modemgui monitor --rx pulse: --seconds 10
python3 -m modemgui loopback --tx pulse:SINK --rx pulse:SINK.monitor   # exit 0 = heard
python3 -m pytest -q tests
```

## Docker -- Linux

Build context is the **repo root**, the C sources live in `tests/`:

```
docker compose -f modemgui/docker-compose.yml build
docker compose -f modemgui/docker-compose.yml run --rm modemgui
```

Audio reaches the container one of three ways, details in the compose file:
**A** Pulse over TCP to the host -- default, same as `../docker/README.md`; also the
only route from a macOS/Windows host -- **B** the host's Pulse/PipeWire unix socket
bind-mounted in, **C** raw `/dev/snd` for the `sd:` connector.

The entrypoint runs an incremental `make` on every start, so the loop for a C
change is edit → restart container.

## GUI -- PySide6 — framework state

`python -m modemgui gui [--rx ADDR --tx ADDR]`, needs `pip install -e .[gui]`.

```
modemgui/engine/   no Qt.  Session (owns AudioPipe + worker) -> events.py (Status, Levels,
                   Spectrum, ConstellationFrame) on a queue; spectro.py (streaming STFT);
                   selftest.py (loopback, shared with the CLI)
modemgui/ui/       PySide6 only.  bridge.py drains the queue on a QTimer and emits signals;
                   io_panel.py (device pickers, Open/Close, Test loopback, meters),
                   spectro_view.py (pyqtgraph waterfall), css_view / ofdm_view / tx_view / log_view (tabs),
                   probe_view.py (BAT bar graphs), settings_dialog.py (generated from the
                   config dataclasses), appsettings.py (QSettings persistence)
tests/test_layering.py   fails if anything outside ui/ imports Qt/pyqtgraph
tests/test_ui.py         offscreen pytest-qt smoke tests (skipped without PySide6)
```

Working now: device picker over every connector, unavailable ones explained under the
pickers, settings persisted by address *and* name, Open/Close, loopback test, peak/clip/TX
meters, live spectrogram with floor/ceil/max-Hz, C-library status in the status bar.
Stubbed: the OFDM constellation, `PLAN.md` phase 5.

### Settings, persistence and troubleshooting capture

* **BAT exchange chart**, OFDM tab: per-carrier bars, height = the SNR the probe saw, colour =
  bits given to the carrier, pilot/off/BPSK/QPSK/16/64-QAM.  The chart for what *this* end
  measured of the peer's probe appears as soon as that probe is decoded; the one for what the
  *peer* measured of our probe appears when its BAT report arrives -- bits only: the wire format
  carries no SNR.  A mesh adds one chart per participant.
* **Settings > Settings...** (Ctrl+,): General, active modem, CSS, OFDM, Diagnostics.  The pages
  are generated from the field descriptions in `engine/modemcfg.py`, so a new field there is a new
  control and a new persisted value with no UI code.  The CSS page covers the chirp band, symbol
  and gap timing, framing, Reed-Solomon, interleaver and the rate-1/2 convolutional code; the OFDM
  page covers link/mode, band, handshake timers, the PHY group the original audiotestserver
  exposes -- FFT size, cyclic prefix, pilot spacing, probe length and measurement symbols, SNR margin,
  max bits per carrier, SNR estimator, ISI de-rating -- the window/stream/full-duplex timing and
  the DSP backend.  PHY values are pushed into the reference handshake's `HS_OVERRIDES`, i.e.
  process-wide, and both ends must use the same ones.
* **Persistence**: every setting is saved to QSettings when the dialog is accepted and at exit.
  The window, dock layout, selected tab, the TX draft and the overlay toggle are restored too.
  Switching tabs never touches them.
* **Diagnostics** menu: *Save debug log*, *Record received audio, WAV,*, *Record transmitted audio,
  WAV,*, *Open capture folder*, *Save diagnostic bundle...*.  Each session gets a folder under the
  capture folder, default `~/modemgui-diagnostics/session_<time>/`, with `debug.log` -- versions,
  C-library status, settings, link events -- `rx_*.wav` and `tx_*.wav`.  The TX file is padded with
  silence to the RX sample index at each play, so the two share one timeline.  The bundle is a zip
  of that folder plus `settings.json` and `c_libraries.json` -- the thing to send back to the dev
  team.  Close audio first so the WAV headers are complete.  The Log tab shows the same log live.
  The CLI has the same capture: `serial --debug-log --capture-wav both --diag-dir DIR`.

### Virtual serial port over OFDM -- half duplex

`python -m modemgui serial --modem ofdm --link /tmp/modem0 --rx ... --tx ... --node 1 --peer 2`
puts a pty -- `/tmp/modem0`, control socket `/tmp/modem0.ctl` -- on the OFDM modem --
`engine/ofdm_link.py`, Python reference modem, so `scipy` is required and `reedsolo` or the
built `tests/c/librs255` for Reed-Solomon. It works in two phases:

1. **BAT exchange** (`ofdm_handshake.HandshakeSM`): each end probes the other (5 s), grades the
   probe into a bit-allocation table for the *peer's* transmit path, and the tables are swapped and
   proved with CRCs -- BAT_REPORT, BAT_ACK, GO. About 22 s on the default 400-4000 Hz band. The lower
   node id initiates, `--role` overrides. The modem keeps CTS low and raises `CD 1` when it is done.
2. **Fixed windows**: time is cut into `--window` seconds, default 5. The epoch is the end of GO;
   the initiator transmits in even windows, the responder in odd ones, each only between `--guard`
   seconds, default 1, after the start and before the end of its window. A frame is
   `[seq][ack][len][crc16] + data`; the ack is piggy-backed, a duplicate is re-ACKed but delivered
   once, and an unACKed frame is resent in the next own window up to `--retries` times, then `TXFAIL`.
   A window with nothing to say stays silent. Both ends must use the same window, guard, chunk and band.

The host side is the same as for CSS -- `HandshakePort`; RTS/CTS plus the extra `CD` line.

#### Other data planes (`--ofdm-mode`)

Every mode starts with the same BAT exchange; only what follows differs. Defaults in `OfdmConfig`.

| `--ofdm-mode` | who transmits | ACK | notes |
|---|---|---|---|
| `half` | both, in alternating windows | per frame | the windows described above |
| `oneway` | only `--sender`, initiator by default | none | frames of up to 250 B, `gap_s` of silence between them; a lost frame shows up as a seq gap (`lost_frames`). The listener's `send` / `TXFAIL` is refused. |
| `stream` | only `--sender` | none | one `send` is one continuous burst -- `[len u32] + data + crc16`, chunks back to back; the listener decodes the growing burst every `stream_poll_s` and delivers bytes as they become contiguous -- `on_stream(ok, n)` reports the end. Up to 65535 chunks, about 2 MB at 32 B. |
| `full` | both at once | piggybacked, sliding window | after the full-band BAT exchange each end keys a continuous carrier -- chunks back to back, no keyup, no gap -- and keeps it up; every chunk is one frame `[src\|dst, seq, ack, len, crc]` carrying data when due, else a filler, and always our current ACK. How the two directions share the line is the `duplex` setting, below. |
| `arq` | only `sender` | per frame | one-way with acknowledgement and no windows; the data plane of the mesh node. |

##### Full-duplex mechanism -- `duplex`: `fdd` or `ec`

Both ends must use the same `duplex` value -- OFDM settings, group *Full duplex*; the difference is whether the
two directions share the spectrum:

| `duplex` | spectrum | how each end hears the other | use it for |
|---|---|---|---|
| `fdd`, default | **split**: the band is cut around a `--duplex-guard` dead band (`ofdm_fdd.plan_duplex_bands`), initiator low, responder high | each half is its own carrier set with the full-band table re-indexed onto it (`_sub_bat`); the receiver filters its own half out (`ofdm_fdd.rx_filter`) | radio, a transmitter deafens its own receiver, and acoustic audio |
| `ec` | **whole band both ways**, V.34 style, each direction on the table measured for it | each end subtracts an echo canceller's estimate of its own signal -- `engine/ofdm_ec.py`: bulk delay + `ec_taps` FIR, fitted by least squares on the echo of its own BAT probe while the peer listens | SIP / dial-up / fax-modem lines (2-wire hybrids) |

Settings in the same group:

* `duplex_split`, fdd only: `bits`, default, places the cut so the responder's share of the *capacity*, bits per
  symbol from both BATs, is `dl_frac`, since a G.711 line carries little above ~3.4 kHz and a 50/50 cut in Hz
  leaves the high, responder, half short; `hz` cuts the bandwidth itself.
* `dl_frac` / `ratio`: the responder's share. In `fdd` it moves the band cut. In `ec` the PHY keeps its measured
  tables and the link enforces the share instead: the end over its share may start a data frame in only some of
  its chunks -- a duty credit, the rest are fillers that still carry ACKs. At `dl_frac` 0.5 with no `ratio`, each
  direction runs whatever its line supports; `ratio` 50/50 holds the faster direction to the slower one's rate.
  Trimming the BAT instead made back-to-back chunks undecodable 1 time in 3 on a clean loop, 2026-11-13.
* `ec_taps`, ec only: canceller length after the bulk delay (256 = 5.3 ms at 48 kHz); `0` = no canceller, for a
  4-wire line that never returns our own audio. With no echo path found in training the canceller stays off and
  passes audio through, and the link log says so.
* `ec_window`: data frames in flight unacknowledged -- LAPM's k; 1 = stop-and-wait. The receiver keeps frames past
  a gap, and only the oldest unacked frame has a resend timer -- srtt + 4 rttvar, at most `ack_wait_s`.

The canceller's taps and delay are frozen after training. Tracking through data is not done yet: a plain re-fit
under double talk locks onto false lags, because both ends' chunks carry the same preambles and pilots.

##### The full-duplex engine in C (`--backend cdx`)

`--ofdm-mode full --backend cdx` -- with `duplex` `fdd` only; `ec` falls back to the Python data plane, and the link logs that -- runs the whole full-duplex data plane in C89 (`tests/OFDM/c`), loaded through
`engine/ofdm_cdx.py`; the BAT-exchange handshake still runs on the reference modem. The OFDM tab's state line shows
`backend: c engine (libofdm: ...)` so a run says which plane it used, the global status bar only counts loaded C libs.

| C module | does | Python it replaces |
|---|---|---|
| `ofdm_fdd` | band plan, frame sizing, sub-band BAT re-index | `ofdm_fdd.plan_duplex_bands`, `chunk_for_frame_len`, `_sub_bat` |
| `ofdm_dx` | link frame (`seq ack len crc16 data`) over `ofdm_mod` / sync / `ofdm_dem` / RS | `pack_frame`, `unpack_frame`, `_frame_audio`, `_decode_from` |
| `ofdm_rxf` | rejects this end's own band before acquisition | `ofdm_fdd.rx_filter` |
| `ofdm_rxs` | 50 ms RMS burst gate, decode once per burst | `_collect`, `_bursts`, `_full_rx` |
| `ofdm_arq` | stop-and-wait, piggybacked ACK, retries, TX gap | `_on_frame`, `_send_full`, `_tx_frame_full` |

Two deliberate differences from the reference, both because a streaming receiver cannot do what the
reference does:

* **The receive filter is causal.** The reference is an elliptic filter run forward and backward --
  `sosfiltfilt`, zero phase -- which needs the whole capture. `ofdm_rxf` is a Kaiser-window linear-phase FIR
  designed in C from the same four band edges -- about 150-175 taps for a 1200 Hz guard at 48 kHz, 60 dB. Its
  delay is a constant `(taps-1)/2` samples.
* **Acquisition retries with stricter thresholds.** After the filter the noise is band-limited to the far
  sub-band, where the Schmidl-Cox metric of pure noise is much higher than the wideband tuning expects -- 3-6
  candidates against 1-2 real ones, and a spurious one can suppress a real frame. `ofdm_dx_rx_frame` tries
  0.25/NCC 0.10, then 0.40/0.20, then 0.60/0.35, and stops at the first pass that yields a complete frame.

Graded by `tests/regression/ofdm_fdd_regress.py`, `ofdm_dx_regress.py` and `ofdm_duplex_regress.py` -- C against
Python, then two complete C ends talking at once over a simulated shared channel with own-TX leakage and
dropouts -- and by the `Full-duplex C engine` testlist. Not done: the C handshake on this path, DOS/OpenWatcom
build of the new modules, and anything over the air.

#### Mesh (`--modem mesh --dst N`)

`engine/mesh_node.py`. One `MeshNode` per radio on a shared medium. `send(dst, data)` is
`src -> dst`, one way: a CSS `OFDM_HS_REQ` and its CSS ACK, everyone else that overhears the REQ stays
quiet for `hold_s`, then the BAT exchange and an `arq` OFDM link between the two, then the data. If the REQ
goes unanswered, the handshake fails or the data is not ACKed, the node resends over CSS, stop-and-wait with a
CSS ACK. OFDM links idle for `link_idle_s` are closed; there is no timed re-upgrade. The serial bridge for
`--modem mesh` sends everything written to the pty to node `--dst` and writes whatever any node sends to it,
`--mesh-phy css_only` skips OFDM. Tests use `mix:<net>/<node>`, a many-node in-memory medium whose sources
hear the sum of all other nodes' sinks.

Not ported from `meshmodem_node.py`: the conv-coded 48-byte mesh frame wrapper, data rides the same OFDM
frames as the point-to-point modes, and the multi-host test rig. Not done anywhere: band renegotiation,
`MSG_BAND` is supported by the state machine but off, the C engine for modes other than `full`, a GUI tab for the
link, over-the-air runs, everything was exercised on loop/mix buses and PulseAudio null sinks.

#### CSS receive for long symbols -- `css.symbol_dur` > 0.25 s, `css.decoder pll_c`

`engine/css_longrx.py`. The C streaming PLL stops at 0.25 s symbols. Above that, the receiver used to record
each burst and decode it cold after it ended, with no timing loop running meanwhile. Now the CSS clock is
tracked live while the burst arrives, and stays tracked through every decode step:

- The C chirp tracker -- `TrkStream`, the PLL bank -- runs on every sample, across bursts: per-station grids,
  ppm against our clock, carrier sense.
- Each burst gets a live session of `css_decoder.decode_longsym_mf`, fed sample by sample, re-acquired
  per burst and seeded with the sender's last measured clock (`mf_grid_sps_seed`).
- Tiers inside the session:
  1. the current symbol on the historic grid fit (t0, samples/symbol);
  2. each symbol searched in a predicted window with a 12-slice matched filter;
  3. on a chunk CRC failure, a re-scan of that chunk's own audio: chase the least-confident symbols,
     search each symbol over a whole symbol, refit the grid locally, try preamble offsets ±1, then
     re-centre the live grid on the result (`mf_rescan`). Three in-doubt symbols in a row, weak or off
     the grid, trigger a whole-symbol re-phase, at any symbol length, onto a strong, consistent chirp
     train -- `mf_lost_syms`; an echo cannot trip it while the direct path is on-grid;
  4. at burst end, a missing chunk number, a CRC failure tiers 1-3 did not fix, or fewer chunks than
     the burst could hold re-scans the whole burst on the session thread, merged by chunk number;
  5. still missing: the loss is declared -- `tier5` log line, `err` link event. A packet whose
     unrecovered failure might be a trailing chunk is delivered with `ok=False`, never silently short.

`INFO` shows the live clock in `css.cs` as `clock=<state> ppm=<grid> trk_ppm=<tracker>`. Tests:
`tests/test_css_longrx.py` -- the BT/FM link's −529.6 ppm clock, a weak flipped symbol, 0.3-symbol sample
slips inside a payload and inside a training run-in, two bursts, a dead fade through tiers 4-5, noise.

#### Hub & spoke -- General > Topology `hub` / `hub_relay`, ofdm_only

`engine/hub_mac.py`, in place of the mesh announce round. One leader, `hub_id`, runs the channel; every other
station answers it and nothing else. A client is configured with `hub_id` and `hub_nodes` -- stations, hub
included -- and is never sent a list of station ids. There is no failover: when the hub is gone the network is down.

Each hub cycle: BEACON -- join open while fewer than `hub_nodes - 1` clients are registered; clients JOIN in an
own-id slot -- -> per new client TRAIN + one pairwise handshake, both directions trained at once, -> BTAB, the
broadcast table, per carrier the least bits of all hub -> client tables, -> the hub's turn -- its pages, and under
`hub_relay` the pages it stored for forwarding, each followed by a DLVR report to the source -- -> POLL each client,
which sends its page and then DONE. A broadcast frame is ACKed by every client -- BACK, own-id slot -- and resent to the
missing ones; a client that still lacks it gets the page by unicast. Three silent polls drop a client and the join
window reopens.

The serial port in a hub topology is a page port, like a fax machine: one buffer is one page, RTS sends it, CTS stays
low until it was delivered, TXDONE, or failed, TXFAIL, and nothing queues behind it. A relayed page reports TXDONE
only once the hub has delivered it. With `serial.page_addr = ascii` a page may start with `@<id>:`, one hex digit
or `@*:`, every station, and a received page starts with `@<origin>:`; with `off` a client's pages go to the hub and
the hub's to every station. Test: `tests/test_hub.py` -- 3 nodes on `mix:` -- group tests `hub_sip_3node_group` and
`hub_relay_sip_3node_group`.

### TCP control port -- remote control and debug

`engine/control.py`, + `ui/control_host.py` for the desktop app. A line-based TCP port that lets another
host drive the whole modem. It covers everything the virtual serial port does, reading and setting every
settings key, the front-panel actions, and a status dump. It is **off unless you ask for it**:

```bash
python3 -m modemgui gui --control-port 7322                            # 127.0.0.1 only
python3 -m modemgui gui --control-port 7322 --control-bind 0.0.0.0     # every interface: remote hosts
python3 -m modemgui serial --link ~/modem0 ... --control-port 7322     # headless port; settings read-only
```

**The port has no authentication and no encryption.** Anyone who can reach it can key the transmitter,
change the station's settings and read the received data. It binds to 127.0.0.1 unless `--control-bind`
names another address. Open it to the network only on a trusted test LAN, or keep it on localhost and
tunnel (`ssh -L 7322:127.0.0.1:7322 laptop`).

From the remote host, `nc laptop 7322` is enough. Every command gets zero or more data lines, then one
`OK [detail]` or `ERR <why>`. The greeting is `OK ne0k-control 1 <version>`. Up to 4 clients can connect at
once; one more is told `ERR busy: 4 control clients already connected` and disconnected.

| command | what it does |
|---|---|
| `RTS 0\|1`, `STATUS` | the serial port's control lines. Same handler as the pty's `.ctl` socket, so the same lines come back (`CTS n`, `CD n`, `BUF n/N`, `ERR empty`, `ERR busy`), plus the closing `OK`/`ERR`. RTS is one line shared with `.ctl` clients |
| `WRITE <text>`, `WRITEHEX <hex>` | bytes into the TX buffer, as a tty write: only while CTS is up, only up to the free room. Answers `OK accepted/offered` |
| `SEND <text>` / `SENDWAIT <text>` | load the whole text and trigger it, RTS edge in `rts` mode. `SENDWAIT` answers after `TXDONE`, or `ERR TXFAIL` |
| `READ [n]` / `READTEXT [n]` | received bytes since the last read, as `DATA <hex>` / `TEXT <escaped>`. The pty still gets them too. Up to 1 MiB is kept, shared by all clients |
| `EVENTS 1` | stream the `.ctl` event lines (`CTS`, `CD`, `BUF`, `RX n`, `TXDONE`, `TXFAIL`, `RETRY`, `ACK`), plus `PORT 1 <path>` / `PORT 0` when the serial port opens or closes. They arrive whenever they happen, so one can land between a command and its `OK`; tell them apart by their first word |
| `SECTIONS`, `LIST [section]`, `GET s.key`, `DESCRIBE s.key` | the settings sections -- `general`, `css`, `ofdm`, `serial`, `ham`, `diag`, ...: the `modemcfg` dataclasses, the same keys a `--settings` file holds. `LIST` prints `s.key=value<TAB>type=..<TAB>apply=live\|restart` plus `lo=`/`hi=`/`choices=` |
| `SET s.key value` | checked against the field's type, range and choices. Answers `OK applied`, live, `OK pending-restart` -- the modem is on, so the running link keeps its old copy until `RESTART` -- or `OK next-start`, the modem is off. Not written to disk until `SAVE` |
| `INFO`, `LOG [n]` | `key=value` status dump -- audio, modem, link states, neighbours, serial counters, status bar text; the last n log lines |
| `AUDIO OPEN <rx> [<tx>]`, `AUDIO CLOSE`, `DEVICES` | gui: open the sound devices, same addresses as `--rx/--tx` |
| `POWER ON\|OFF`, `RESTART` | gui: the Start modem button. `RESTART` power-cycles so pending settings apply, and reopens the serial port if it was open |
| `PORT OPEN\|CLOSE`, `IDENT`, `TEXT <msg>`, `SAVE` | gui: the virtual serial port, send ID now, one message on the mesh link, persist settings |
| `HELP`, `QUIT` | |

Live sections are `ham` and `diag`. They apply at once, as the settings dialog applies them while the
modem runs. Every other section is read when the modem starts. Under `modemgui serial` the link is built
once from the command line, so `SET` is refused there, restart the process with new options. An
unattended laptop run looks like this:

```
AUDIO OPEN sd:3 sd:3                 (DEVICES lists the addresses; no spaces in an address)
SET general.node_id 3
SET serial.mode auto
POWER ON
PORT OPEN
EVENTS 1
SENDWAIT hello from the test host
READTEXT
```

Docker, `docker/Dockerfile` targets `engine` → `gui`:

```bash
docker compose -f modemgui/docker-compose.yml --profile gui run --rm gui-test   # offscreen tests
docker compose -f modemgui/docker-compose.yml --profile gui run --rm gui        # window on $DISPLAY (X11/xrdp)
```

Moving this tree elsewhere: it needs the C sources at `$(REF)` -- default `../audiotestserver/tests`,
containing `c/rs255.c`, `OFDM/c`, `CSS/c`; override with `make REF=/path/to/tests`, or set
`MODEMGUI_LIB_DIR` to prebuilt libraries.

## Not done yet

- The Docker image, both stages, has **not been built**, no Docker in the dev sandbox;
  the apt/pip steps were exercised by hand on Debian 13, the Dockerfile itself was not.
  The GUI was run only under `QT_QPA_PLATFORM=offscreen`, not against xrdp/X11 or a real
  display, and the `gui` compose service -- X11 socket, XAUTHORITY, Pulse socket -- is untested.
- Pulse and PortAudio were tested only against a local null-sink server
- Windows/macOS: `sd:` is the intended path, WASAPI/CoreAudio via PortAudio; untested.
  The `Makefile` handles `.dylib`/`.dll` extensions but a Windows toolchain is unproven.
- Resampling between a device's native rate and the pipe rate is left to the OS/Pulse.
- OFDM constellation viewer, decision A in `PLAN.md`,
  Pluto/Pico connectors, PyInstaller packaging.
- Spectrograph has no scroll-back, own-TX shading or time axis yet, the data is in
  `Spectrum.tx_active` and `AudioPipe.history`.
- **TODO: BAT file delivery over the TCP control port and the serial console (2026-11-18).** A one-way link,
  mac BT-Car FM transmitter -> m6600 RTL-SDR, can be probed, since the receiver measures the BAT, but the
  measured table cannot get back to the sender: `udp.bat_file` is only a path on the sender's disk, and a
  release node has no file push -- no ssh; the agent only deploys modem zips. Needed: control-port commands --
  e.g. `BAT GET` on the receiver -> saved-BAT JSON on one line, `BAT PUT <json>` / `BAT SAVE <path>` on the
  sender -- and the same verbs on the serial console's `.ctl` socket, so a BAT measured ahead of time can be
  loaded on both ends of a stream with no return path on the air.
  **Done 2026-11-18 (builds 109/110):** `BAT LIST | GET [peer] | PUT [name=N] <json> | CLEAR` and `UDP OPEN|CLOSE`
  on the GUI's control port (`engine/batstore.py`, `tests/test_bat_control.py`); the serial CLI's control port has
  `BAT LIST | GET | CLEAR`.  Still open: the same verbs on the serial `.ctl` socket.
- **TODO, calibration engine: TX EQ / pre-emphasis from the measured BAT slope (2026-11-18).** On the
  BT-Car FM transmitter -> RTL-SDR link (receiver de-emphasis 75 us) the probe's BAT slopes down slowly toward
  9 kHz -- 64-QAM low, 16-QAM / QPSK near the top -- so the upper carriers carry fewer bits.  The calibration engine
  should fit the per-carrier SNR tilt from the probe and offer a TX EQ / pre-emphasis curve -- or a matching
  de-emphasis choice: 50 vs 75 us, transmitter unknown -- then re-probe to confirm the flatter BAT.
- **TODO: second chunk after key-up is lost on air (2026-11-18).** One-way OFDM bcast streams over the BT-Car
  FM transmitter -> RTL-SDR link -- builds 111/112, BAT moved with `BAT GET`/`BAT PUT` -- lose the 2nd chunk of
  every burst: records P01/P02 of each 6-burst trial are missing at n_fft 512 (84/96) and 256 (83/96), with a
  2.0 s or a 0.5 s `ofdm.keyup_lead_s` alike.  Loopback with the same BAT delivers 32/32 and no corrupt record
  was ever delivered, so it is the air path: suspects are the Bluetooth/FM AGC or limiter settling after the
  first chunk, or the receiver's timing/channel estimate carried from chunk 1 into chunk 2.  Next: record the
  RX audio around a burst on m6600, `parec` on `rtlsdr.monitor`, decode it offline, and see whether chunk 2
  is distorted (level/EVM) or mistimed, sync offset.
- **TODO: n_fft 16 and 8 (2026-11-18).** The C engine has no size floor: `ofdm_cfg_build` takes any power of two
  >= 4, and the C acquisition's only limit (top_k > n_occupied) is now clamped in `ofdm_acq_c.py`.  In loopback --
  probe -> BAT -> UDP bcast stream, 48 kHz:
  - 128, 64 and 32 deliver 8/8 records on both backends, at 64-QAM and with cp 0.5 and a 0.5 s lead.  They are
    now in the `ofdm.n_fft` choices.
  - 16 -- 3 kHz carriers, 5 active over 400-20000 Hz -- loses about 1 chunk in 4 with no corrupt chunk, "bcast gap"
    lines.  Suspects are frame acquisition and SYNC on 20-sample symbols.
  - 8 decodes the probe's periodic block (44.5 dB), but the non-periodic measurement block reads -16 dB, so the
    BAT comes out all off.  `ChannelProbe._align_meas`, and `ofdm_probe.c`, matched-filters ONE 10-sample
    symbol, which is ambiguous; it should correlate over several measurement symbols.  Fix it in Python and C
    together.

  Remember the physics: carrier spacing = rate / n_fft, so 8 at 48 kHz has three 6 kHz carriers and a narrow
  band may hold none.
- **Done 2026-11-18: the engine enforces the carrier grid** (`engine/ofdmgrid.py`, `tests/test_ofdmgrid.py`).  The
  PHY always rounded freq_lo / freq_hi onto the carriers (k * fs / n_fft) silently, and accepted combinations with
  no usable carrier.  Now one function computes the same geometry as `ofdm_modem.build_config` and the C
  `ofdm_cfg_build` -- checked against both, 44.1 / 48 kHz x n_fft 32-4096 x six bands -- and:
  - refuses an n_fft outside 32-4096, or not a power of two, and a band with fewer than 2 data carriers;
  - runs the link on the band snapped to carriers, so the log line `ofdm grid: ...` and the saved BAT name the
    frequencies on the air (400-9000 Hz at n_fft 256 runs 562.5-9000 Hz);
  - refuses a SET on the control port that would make a dead grid, and answers every grid SET with an
    `ofdm.grid=` line; INFO has `ofdm.grid` too.

  The line-probe comb is built on the same grid (`lineprobe.plan_for_grid`).  Still open: the settings dialog
  does not show the snapped band or refuse a dead grid while editing.  A dead grid shows up at link start instead.

## Ham mode -- station identification

Off by default.  **Ham > Ident settings** (or Settings > Ham ID) sets the callsign and two timers; **Ham > Send ID now**
(Ctrl+I) sends one on demand.  The CLI `serial` command takes `--ident CALL --id-mode cw|ascii|both
--id-interval S --id-end-delay S`.

| Setting | Meaning |
|---|---|
| Timer 1, *ID at least every* | Checked on every outgoing frame; the first frame of a session counts. Default 600 s. |
| Timer 2, *ID after the channel is quiet for* | End-of-transmission ID, sent alone once the last frame is that old and an ID is owed. 0 = off. Default 5 s. |
| Mode `cw` | Morse -- `DE <CALL>`, wpm and tone settable -- *after* the frame, `cw_gap_s` of silence first. |
| Mode `ascii` | Binary-coded ASCII in *front* of the framing: AFSK 2200/1200 Hz, 8N1 LSB-first, `SYN SYN STX "DE <CALL>" ETX`, then `ascii_gap_s` of silence. 110/300/600 baud. |
| Mode `both` | ASCII in front, CW after. |

Both gaps are longer than the receivers' burst-end quiet time on purpose: the peer sees the ID as a burst of its own,
recognises it -- CW or ASCII; logged as `ident heard`, shown as an overlay event -- and does not count it as a decode error,
and the data frame decodes exactly as without ham mode.

OFDM half duplex has no slack for in-line audio, so a due ID takes one of our TX windows instead of the frame, the frame
goes out in the next window.  CW longer than the window falls back to ASCII; if neither fits, only the end-of-transmission
timer can send it, lengthen `window_s`.  The handshake probe/BAT exchange is never wrapped.

The operator is responsible for meeting the ID rules of their licence -- callsign format, interval, permitted ID
methods; some services require the ID code to be publicly documented, which is the paragraph above.
