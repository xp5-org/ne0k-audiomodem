# modemgui — Qt -- PySide6 plan

## Principle: the engine never imports Qt

```
modemgui/
  audio/ native.py        (done)  connectors, AudioPipe, C loaders
  engine/                 (new)   headless: STFT, modem sessions, events. No Qt.
  ui/                     (new)   PySide6 only. Talks to engine via signals/queue.
```

The engine publishes plain data, numpy arrays + dicts, on queues; `ui/` adapts them
to Qt signals in QThread workers. Consequences: engine tests run in Docker/CI with no
display, and a remote engine, below, is a transport swap, not a rewrite.

## Docker and a desktop app

Docker is the wrong *runtime* for a desktop audio/USB app on Windows/macOS -- Docker runs
in a VM: no USB passthrough for a Pico/Pluto, audio only via Pulse-over-TCP, X11 is
painful. It is the right *build/test/CI* environment, and a workable Linux run target.

| use | how |
|---|---|
| CI / tests | image + `QT_QPA_PLATFORM=offscreen`, pytest-qt, engine tests; grab widgets to PNG for regression |
| Linux dev run | compose profile `gui`: mount `/tmp/.X11-unix` + `$XAUTHORITY`, or the Wayland socket, `DISPLAY`; audio via existing Pulse socket/TCP; USB via `devices:` |
| Linux build | PyInstaller/AppImage built in the image, old glibc base = portable binary |
| Windows / macOS | run natively, PyInstaller bundle; C libs built in a CI matrix, not Docker |
| optional later | engine in container, GUI on host, joined by a local websocket, msgpack frames. Only worth it for a headless Pi/remote node; not in v1 |

Image additions for the `gui` stage: `libegl1 libxkbcommon-x11-0 libxcb-cursor0 libdbus-1-3 libgl1`, pip `PySide6 pyqtgraph pytest-qt`, kept out of the base stage so the headless image stays small.

## Status

Framework, phase 1, and the generic I/O panel + spectrograph -- phases 2-3, minus scroll-back/TX shading -- are built; see README "GUI, PySide6,".

### I/O types: libsdr and GNU Radio (2026-11-20)

The front-page I/O Type picker and Settings > Output Device used to grey GNURadio / libsdr out as "not available
yet". Three of them are now real: `engine/iotype.py` turns OutputConfig into the (RX, TX) addresses the Open button opens.

| I/O type | Opens | Code reused | Verified |
|---|---|---|---|
| libsdr, local | RX `rtlsdr:FREQ,g=GAIN` = `rtl_fm -M fm -s 240k -r 48000 -E deemp -g GAIN -` read from stdout (`audio/rtlsdr_backend.py`); TX = the front-page output, the RTL-SDR can't transmit | the m6600 `~/rtlfm_pulse.sh` pipeline from the RF laptop test, now without the Pulse null sink / pacat hop | **pytest only**, with a fake rtl_fm -- exact argv, tone end to end through AudioPipe and through the GUI's Open button, rtl_fm errors surfaced. m6600 was offline on 2026-11-20, so this has not run on a real dongle. |
| GNURadio, local | RX = TX `gr:127.0.0.1:BASE+node`; `gr_rf_medium.py` started here on first open, reused by the next GUI -- its `medium_ready.json` + pid, never a probe connection -- stopped by the GUI that started it on exit | `prereqs/gnuradio/gr_rf_medium.py`, the gnuradio-* group tests' medium, and the `iq:` connector's link -- one duplex socket, lockstep TX, 0.5 s lead | real GNU Radio 3.10 on the docker manager, in pytest: medium shared rather than started twice; two nodes hear each other at 0 dB with their own TX below -40 dB; the GUI opens it; **the p2p mesh node -- ofdm_only, arq -- carries data both ways over the medium** |
| GNURadio, remote | RX = TX `gr:HOST:PORT`, a node port on someone's medium | same | pytest, an out-of-process medium on 127.0.0.1, and **by hand across hosts**: medium on xp5kvm13 (`--bind 0.0.0.0 --samp-rate 48000`), two nodes on the manager through `iotype.resolve` -> each heard the other at exactly 0.30 amplitude, own TX 0, no gap in any 0.1 s window, medium underrun 0 |

How `gr:` works: the audio modems ride the I/Q medium as I = audio, Q = 0, and RX takes the real part. So the medium
must run at the session rate (48000 S/s), not the 200 kS/s the complex OFDM group tests use. The complex OFDM modem --
`iq:` + IqLink -- is untouched and still only reachable from the CLI, `iq-send` / `iq-recv` / `iq-p2p`.

Still open:
- libsdr remote, rtl_tcp, shows "not supported yet". The Local / Network I/O types are still placeholders.
- Real-dongle run of libsdr local on m6600: `rtlsdr:100M,g=8.7` RX, BT-Car `sd:` TX on the Mac, as in the 2026-11-18 link.
- Frozen release builds don't bundle `gr_rf_medium.py`, so local GNU Radio there needs `MODEMGUI_GR_MEDIUM`, and
  `MODEMGUI_GR_PYTHON` when the bundle's Python lacks GNU Radio. Remote GNU Radio needs neither.
- A GUI path for complex OFDM on `iq:`, an I/Q session and an IqLink in place of the mesh node, is a separate task.
- Opening local GNU Radio blocks the UI for the medium's start-up (~1-3 s) the first time.
- `pytest tests/test_sdr_backends.py`, 18 tests. Run it with GNU Radio on the system Python, a venv with
  `--system-site-packages`; without it the real-medium tests skip.

### GNU Radio live group lists: modulator coverage (2026-11-21)

Before: the medium carried the complex (I/Q) OFDM modem through six lists -- pacing, probe -> BAT, impairment, BAT-slot,
HF, 3-station HF mesh, Pluto duplex -- but the audio-only modems through one, the simple OFDM link's HF matrix.  CSS,
RobustLink and the GUI mesh node had no GNU Radio test at all -- the mesh node: one pytest, `ofdm_only`, local medium.
Added, built out but **not run yet**, thresholds are placeholders until a clean baseline:

| List (`gnuradio-...`) | Matrix (`__testplan__.py`) | Cells | Node runner |
|---|---|---|---|
| `audio-impair-2node` | `gr_audio_impair_*`, `_GR_AUDIO_IMPAIR_CELLS` | 40: oneway + full x 20 channels, the iq impairment classes on the audio path | `gr_hf_node.sh audio` -> `tests/hf_cell.py --gr` |
| `css-2node` | `gr_css_*`, `_GR_CSS_CELLS` | 40: 0.05 / 0.15 s x 12 channels, 0.3 / 0.5 s x 6, two-way at 0.05 / 0.5 s | `gr_audio_node.sh css` -> `tests/gr_audio_cell.py css` |
| `robustlink-1way` | `gr_rl_*`, `_GR_RL_CELLS` | 50: 5 modes -- rs G8 / G32, cc G16, low-SNR G32 and cc G16 -- x 10 channels | `gr_audio_node.sh rl` -> `tests/gr_audio_cell.py rl` |
| `gui-mesh-2node` | `gr_guimesh_*`, `_GR_GUIMESH_CELLS` | 15: css_only / ofdm_only / css_then_ofdm x 5 channels | `gr_audio_node.sh mesh` -> `tests/gr_audio_cell.py mesh` |

The medium side reuses `_hf_medium`, IMPAIR on the control port + set / done barriers per cell; every audio spec starts
with `audio`, analytic path.  All four lists load in the manager -- `POST /containers/scan`: 0 failed loads -- and every
cell's spec parses in `impair.parse`; nothing has executed.  Still open after the first run:
- set the pass thresholds from the clean baselines (`--min-ok`, `hf_min_bytes`), and mark cells that are
  measurements rather than gates -- the SNR ladders' low end, RobustLink rs at -12 dB;
- whether the medium's `snr=` means the same in-band SNR on the 48 kS/s audio path as on I/Q, the CSS and RobustLink
  ladders depend on it;
- RobustLink decode cost at n_fft 4096 -- offline, on node B -- per cell, and CSS 0.5 s cells' wall time, ~minutes per message;
- not covered yet: CSS / mesh with three or more nodes on the medium -- collisions, carrier sense -- hub topologies on `gr:`,
  `carrier_detect signal` on the medium, and a GUI path for the complex modem on `iq:`.

### GNU Radio Doppler speed sweeps: handshake limits vs speed (2026-11-21)

Question: at what speed does each modem's handshake stop working, approaching -- Doppler compression, shift up -- and receding --
expansion, shift down -- and how does that scale by band?  Built out, **not run yet**:

- **Model**: `impair.py doppler=V@FC_MHZ[@D_M[@T0_S]]`.  The path length is r(t) = r0 - V t, constant closing / opening
  speed, or a fly-by sqrt((V (t - T0))^2 + D^2).  The delay r(t)/c is a fractional delay with the RF carrier riding it, so
  one model gives both the shift FC V/c and the (1 + V/c) compression of the symbol clock / chirp slope.  On the audio path
  (audio=1) it is what an SSB receiver hears.  The selftest checks +-435.3 Hz at 300 m/s on 435 MHz, compression to 1e-4
  on a tone, and the fly-by's instantaneous shift against the geometry.  Runs at about 3 % of real time per path.
- **Cells** (`__testplan__._dop_cells`): 18 speeds 3 ... 7600 m/s, both directions, plus 0.  2 trials per speed (seed=N) on
  the bare channel (`los`), 1 with Rician fading K 6 dB of spread |FC V/c| and snr=15 (`mobile`), spot cells on other
  bands, and 4 fly-bys -- car 33 m/s at 30 m, rail 97 at 50 m, airliner 250 at 3 km, LEO 7600 at 500 km -- whose closest
  approach is 10 s into the cell, i.e. during the handshake.

| List (`gnuradio-...`) | Matrix | Cells | Swept band | Node |
|---|---|---|---|---|
| `doppler-iq-2node` | `gr_doppler_iq_*` | 129 | 435 MHz, iq profile; spots 146 MHz, 14.2 MHz (iq-hf) | iq-p2p, probe -> BAT then 4000 B each way, ARQ |
| `doppler-audio-2node` | `gr_doppler_audio_*` | 131 | 146 MHz SSB; spots 14.2, 435 | `tests/hf_cell.py` oneway, handshake + 10 s, HSFAIL separates the handshake |
| `doppler-css-2node` | `gr_doppler_css_*` | 131 | 146 MHz SSB; spots 14.2, 435 | `tests/gr_audio_cell.py css`, 0.05 s symbols, 2 messages |

- **Curve**: `prereqs/gnuradio/doppler_curve.py GROUP_DIR --modem iq|audio|css` runs on R after the last cell.  It fits a
  logistic in log10 speed per side to the handshake outcome and to handshake + data, and prints v90 / v50 in m/s and Hz,
  the highest speed every trial passed, and the limits carried over by Hz to 14.2 / 146 / 435 MHz.  Spot cells that
  disagree with the carried-over limit are flagged -- that would mean compression, not the shift, is the limit.  Writes
  doppler_curve.json and a .png.  A synthetic selftest passes.
- **Open**: run them, about 2-3 h per list at roughly a minute per cell; add speeds between the first failing grid
  points once the edges are known; with the medium's default noise floor the `los` curve is a shift limit, not an SNR one.
  The time compression at RF is at most 25 ppm, LEO, so a compression-only limit should show up only on the audio path,
  sound-card clock, if at all.  Not covered: acoustic (in-air) Doppler, where V/c is about 1000x larger; RobustLink and
  the GUI mesh node's `css_then_ofdm` handshake under Doppler.

### CSS status (2026-11-25), all uncommitted

The receiver is `css_longrx.CssLongRx`, one continuous matched-filter receiver at every symbol length.  It has two
scanners, main and short (header-only), and five tiers.  Level is a carrier-sense input only, never a gate.  The
defects and their tests are under "Design defects" below, D1-D9 and the 2026-11-21 live list.

Fixed and tested today:
- **D8:** a false preamble lock in a DATA frame's payload lost an ACK that followed within about 1.3 s.  A lost
  frame's window is now searched again for a real preamble, `mf_lost_window_research`.
  `tests/test_css_ack_after_data.py` has 10 tests.  Corpus replay found 0 packets invented and 0 lost.  Ported to
  c89 `css_mfrx.c`, `lost_window_preamble`, with `cmf_cfg.lost_research` on by default.
- **D9 and the duplicate BEACON:** flip rescue passed CRC-16 on garbage.  A rescued chunk must now fit the
  packet's own timing (`_misfits`), and a short frame read through the main geometry is not handed up again.
  Ported to c89 `css_live.c`.  Tests are in `test_css_longrx.py`.
- **Partial ACK mid-burst:**
  - An ACK now waits while the receiver is inside a transmission, at most `ACK_HOLD_FRAMES` frame periods.
  - The serial bridge checks its own length byte.
  - The last-chunk mark, seq bit 7, is read by every receiver.  Senders set it only with `css.last_flag`, which is
    off by default and must be turned on at every station at once.
  - Tests are in `tests/test_css_ack_hold.py`.
- **First TEXT after POWER ON:** it waits in the link's outbox, `engine/outbox.py`, until a neighbour is heard.
  Test: `tests/test_control_text.py`.
- **The status line and `PROFILE LOAD`:** the status line now reads the neighbour table.  `PROFILE LOAD` keeps every
  key the profile lacks, `general.carrier_detect` included.
- **D6:** a CRC failure no longer marks a whole transmission.
  - A failed main-geometry frame is explained when a frame read by either scanner has its preamble inside the
    failed frame's span: a header-only frame read through the main geometry, or the real frame the lost-window
    search found.  An explained failure triggers no tier 4 re-scan and marks no packet.
  - A failure that is not explained marks only the packet whose trailing chunk it could be: one ending a frame
    period after that packet's last chunk.
  - Code: `css_longrx._errors`, and c89 `css_live.c` `b_errors`.
  - T3: the three header-only-then-DATA cases pass now; the C replay gives the same results.
  - Corpus, 85 units: the same 171 packets and the same delivery times, with packets marked errored down from 5 to 1.
- **D10:** a DATA with an ACK sent right behind it now comes out when the ACK ends, not when the audio stops.
  - Cause: the ACK starts a few symbols after the DATA, so both are one transmission to the main scanner.  It locks
    on the ACK's preamble and collects a main-length frame, far longer than the ACK.  The end rule never closes a
    transmission inside a frame, so it stayed open to the audio's end, or a whole frame plus the hang after it.
  - Now a transmission also ends after `end_syms` weak symbols that begin within 3 symbols of where a frame read by
    the other geometry's scanner ended.
  - Code: `css_longrx._Scanner._ended` with `CssLongRx._other_frame_ended`, and c89 `css_live.c` `other_frame_ended`.
  - `tests/test_css_ack_after_data.py` now also checks the DATA: it comes out 2.5-2.6 s after the ACK ends, in Qt
    and in the C replay, against 6 s, the audio's end, before.  A lone DATA takes 2.47 s.
  - Corpus, 85 units: no change at all.  The C multi-chunk ladder, T3 and selftest replays are unchanged.
- **D7 and the c89 `--selftest-live` flake:** after a loud frame, the whitener's 8 s median is mostly the
  sender's chirp for a few seconds, and the noise it shapes reads just over the strong floor.  A transmission
  therefore never closed: the packet was handed up only when the audio stopped.  The c89 live selftest lost its
  first CSS packet in about half the runs because of it.  Now a symbol more than `END_DROP_DB` (10 dB) under the
  last frame's SNR counts as weak for the end rule and the chunk count, in `css_longrx` and c89 `css_live.c`
  (`CSL_END_DROP_DB`).
  - The selftest passes 7 runs of 7.
  - On a C replay, 4-chunk packets at 0.05 / 0.15 s, peak 0.5 to 0.002 over 1e-3 noise, come out whole, 0.5-1.1 s
    after the packet, where they took 7-15 s.
  - Corpus replay, 85 units: DATA delivery median 3.2 -> 2.5 s, p90 46 -> 5.1 s, max 582 -> 56 s.  Two packets
    are gained, an OFDM_HS_REQ and an ACK.  One packet the old rule gave is gone, an "ACK" with a 3 B payload that
    tier 4 had glued together from a header-only frame and an unrelated chunk 1.  ACK latency is unchanged.
 `tests/test_css_delivery.py` and `make mesh-order`.  36 pass and 3 are expected
  failures, each naming its defect.

Still open:
- **D1 / D4:** several receivers in one process fall 4-5 s behind with the numpy MF and 1.0-1.4 s with the C MF.
  `test_serial_bridge_over_mesh` fails after the 3-node fixture.  The likely fix is the free-threaded 3.14t build.
- **D2:** after exact digital silence, a header-only frame is read only by a tier 3 refit, not live.  This hits
  loopback and own-TX padding; real rooms mostly do not.
- **D3, design:** the main and short geometries cannot be told apart by CRC.  It needs a marker bit or a CRC per
  geometry.
- **Mesh CSS DATA:** it carries a length byte that the mesh receive path never checks, so a cut DATA gets through
  unless `css.last_flag` is on.
- **Other limits:**
  - the embedded C target has no whitener;
  - about 2 dB each is left in the timing-window search and in the 12-segment combining;
  - ranging has no default `bias_m` and no automatic ppm correction;
  - CSS calibration as a one-way probe is not built.
- **Pre-existing failures, also failing on HEAD:** `test_incomplete_confirm_falls_back_to_pairwise_turns`, where the
  ring link is never built, and `test_css_weak_train.py::...[new]`.

### Changes since 49240e1 (2026-11-18), not yet committed

**2026-11-21 -- GNU Radio Doppler speed sweeps** -- built, not run: `impair.py doppler=` -- speed -> shift +
compression, fly-by geometry, selftest -- `__testplan__` `_DOP_*_CELLS` + `gr_doppler_{iq,audio,css}_*` matrices,
`__testlist__gnuradio_doppler_{iq,audio,css}_2node.py`, `prereqs/gnuradio/doppler_curve.py` -- logistic per side,
limits per band, selftest.  See "GNU Radio Doppler speed sweeps" above.

**2026-11-21 -- laptops 17 ft apart -- m6600 linux node 1, MacBook Air node 2; 230 in center to center --**
- **Ranging, own echo (`engine/ranging.py`).** A node's own burst is 40-50 dB over the peer's; timed in one shared
  window its sidelobes lifted the median so the peer's burst fell under `DETECT_DB`: every responder leg failed,
  "did not hear its own reply", and the next trial keyed over it.  Each burst is now timed in its own window, and
  `_settle()` re-times a first detection once the whole burst is in (min_db - 6 dB slack).  Live: 8/8 legs.
- **Ranging, weak direct path (`ranging.leading_edge`).** The direct path reached the Mac 9 dB UNDER a reflection
  5 ms later, inside a dense +-20 ms reverb tail; the 0.4 x peak (-8 dB) edge timed the echo, and every leg read
  0.6-0.9 m long (6.26-6.64 m).  The onset threshold is now relative to the pre-arrival floor: max(90th percentile
  of the 40 ms before the search window + 6 dB, peak - 20 dB), 40 ms look-back, local peak within 1 ms, was 3.
  Builds 136/137 live: 8/8 legs, median 5.941 m, spread 4.7 cm; hand-measured 5.94 +- 0.02 m.  Tests
  `test_weak_direct_path_under_a_dense_reverb_tail`, old code 4.99 ms late, and `test_room_corpus_cases`.
- **Ranging room corpus.** `test_objoutput/css_corpus/laptop_ranging/ranging_cases.json`: each case is the
  initiator's and responder's CAPTURE of one leg + burst params + hand-measured `truth_m` / `tol_m`; replayed by
  `test_room_corpus_cases`, `CSS_RANGING_CORPUS` overrides the folder.  3 cases, all fail on the old edge.  Record
  with `CAPTURE 30`: 20 s cut the request burst, 114 m offline.
- **Every live BEACON was dropped (`css_longrx._deliver`, `css_stream._finish`).** The padding strip
  (`rstrip(b"\x00")`) also ate the header's second byte, which is 0x00 for a BEACON with seq 0 -> "did not form a
  packet"; mesh nodes never learnt a neighbour and never sent DATA.  The strip now keeps the 2-byte header.  Test
  `test_a_beacon_with_seq_0_keeps_its_zero_header_byte`.
- **Blind MF acquisition off by default -- `css_decoder`, `mf_blind_acq_s` 0.** Live it fired on room noise 9 s
  before a beacon; the scanner then sat "inside a transmission" for 270 s, carrier sense read busy and that node
  never transmitted, and the real beacon landed on the noise grid.  Corpus 371/357 off vs 370/356 on.
- **`mf_grid_lt` default off** -- the regression behind "live RX misses the packet after a decode", below.
- **Mesh test 3 PASS** -- CSS 0.5 s, `css.amplitude` 0.01 = just over the room, `carrier_detect signal`, builds
  134/135: 2 rounds both ways, 4/4 DATA (14.8-15.8 dB MF SNR, 2/2 frames) and 4/4 ACK decoded live, every
  beacon decoded, no collisions.  The chirps show only at 3.5-6 kHz on a spectrogram; in band they are 0 to +4 dB
  over the room.  Corpus `laptop_quiet/20261121_120345_fix_sig_a0.01/`.  Under `carrier_detect level` the same
  run collided: 0.01 sits under floor + 10 dB and the tracker needs ~10 s to lock.

**2026-11-20**
- **Live RX missed the packet after a decode:** a bogus per-grid ppm -- +-700 ppm, real clock steady +-14 ppm -- was
  carried into the next acquisition.  Reproduced by paced replay of the laptop recording; `mf_grid_lt` turned off.
- `tests/test_css_weak_train.py` -- weak training run-in, laptop_quiet ladder -- `tools/room_overlay.py` +
  `tests/room_cell.py`, room-noise overlay cells, `tools/ui_export.py`, `tools/uimap.py`, `UI_MAP.md`, `designer/`.
- I/O types libsdr / GNU Radio: see the section above.

**GNU Radio audio-modem lists -- 2026-11-21, built, not run:** `gnuradio-audio-impair-2node`, `gnuradio-css-2node`,
`gnuradio-robustlink-1way`, `gnuradio-gui-mesh-2node`, see "GNU Radio live group lists" above, new
`tests/gr_audio_cell.py` and `prereqs/gnuradio/gr_audio_node.sh`; README section "GNU Radio medium: live group tests".

**Other uncommitted trees**, documented in their own files: RobustLink one-way modes and the C walk
`audiotestserver/tests/OFDM/c/ofdm_rl.c` (`regression/README.md`, `ofdm_rl_regress.py`); sparse channel estimation
prototype (`tests/OFDM/SPARSE_CHANEST.md`, `sparse_chanest*.py`); OFDM C sync / demod and `ofdm_dos/core` changes;
P54C guest speedups, the reverted sync-refine trial and its TODO (`ne0k-c89nuklear_gui/PERF_P54C.md`);
`AD9850_modulator/`, picoem RP2350 firmware probe.

## Phases

1. **Foundation** — `engine/` + `ui/` split, `gui` Docker stage, offscreen smoke test that opens the main window. Settings via `QSettings` -- store the connector address *and* name; re-resolve by name, as `sd:name=` already does.
2. **I/O panel** — device picker over `Registry`: tree by connector, sinks/sources/monitors, unavailable connectors shown greyed with the reason, Refresh, a "Test" button running the existing loopback check, live peak/clip meters -- uses `Block.peak/clipped/tx_active`; attribute clipping to own-TX vs input.
3. **Spectrograph, generic,** — STFT worker on a `Tap`, ring of columns, pyqtgraph `ImageItem`, dB floor/ceiling/max-Hz/scroll from `spectrograph.json`, scroll-back from `AudioPipe.history()`, own-TX shading. This alone serves OFDM's spectrograph requirement.
4. **CSS view** — port `css_spectrographtool.py` overlays and decoder meters. It currently reads decoder state over UDP/files (`load_css_info`, `_udp_receiver`); replace that with engine events so there is one path. Largest port, ~1500 lines; do overlays first, meters second.
5. **OFDM constellation-per-symbol** — see open decision A.
6. **TX / modem control** — message entry, probe → BAT → data flow, status. Needs the Python fallback for probe/BAT, not in C yet; engine picks C where a function exists, else `tests/OFDM/ofdm_modem.py`, and says which in the UI.
7. **Connectors** — PlutoSDR -- network/USB via libiio; owns modulation, presents audio -- and Pico USB (serial/bulk). Plugins, so they ship separately.
   PlutoSDR phase 1 built 2026-11-25 as an I/Q connector, `pluto:`, with per-region ISM TX rules enforced in the pipe; plan, test plan and on-air checklist in `PLUTO_ISM.md`.
8. **Packaging** — PyInstaller per OS from a CI matrix.

## Open decisions

**A. Where do constellation points come from?** `ofdm_dem_frame` returns descrambled bytes and one mean EVM — the equalised points are discarded. Options: (1) add an opt-in output buffer to `ofdm_dem.c` -- touches the embedded-shared C; must keep byte-exact regress and stay C89; (2) re-run the reference demod in Python on frames the C already located -- slow, but zero C risk, and `constellation.py` already does it post-hoc. Constraints from past bugs: EVM must be gain-weighted; plot only the sync candidate that was reported, not every attempt. Recommendation: (2) first to get the viewer working, (1) later if CPU matters.

**B. Engine placement.** In-process, QThreads, for v1; remote engine deferred. Recommended.

**C. Plotting.** pyqtgraph for spectrogram + constellation heatmap -- fast `ImageItem`, PySide6-supported; custom QPainter only if it falls short. Recommended.

**D. Python fallback policy.** Until probe/BAT are in C, the app is not "C only". Acceptable for the GUI; label the active backend in the status bar.

## Design defects -- TODO

- **Carrier sense treats sound level as "channel busy" (2026-11-17).** On an acoustic link (speaker + mic) room noise
  always reads as someone transmitting, so a station never keys up: Mac <-> m6600 1 ft apart, `ofdm_only` p2p, both
  sides logged `no handshake slot with <peer> within 60s`. The only escape is `general.ignore_busy`, which turns
  carrier sense off entirely and lets two stations key over each other. Sound level is not an indicator of a busy
  carrier: busy must mean *our* signal is on the air -- a CSS preamble/chirp or OFDM sync/probe detected by
  correlation -- `mesh_rx.channel_busy` energy gate, `css.channel_busy`, `meshlib.detect_ofdm_activity` thresholds
  vs `ambient.rms` -- not energy above a floor. Affects `engine/mesh_rx.py`, `engine/css_link.py` carrier sense,
  `engine/mesh_node.py::_channel_busy` / `_hs_gate`, the announce round and OFDM data-frame gating.
  The RX side has the same defect: the `mesh_rx` burst gate is a fixed absolute RMS threshold -- `ofdm.carrier_db`,
  default -55 dBFS -- and the laptops' room floor is -53..-57 dBFS, so the gate never closes, a "burst" lasts the whole
  session, `bursts=1` over 6 minutes, and no handshake probe is ever decoded -- even with `ignore_busy` on. Until it
  is fixed, the calibration tool should at least set `carrier_db` from the measured floor (floor + ~6 dB).
  **Addressed 2026-11-17; on the air 2026-11-21 -- mesh test 3 PASS at 0.01 amplitude, see Status:** `general.carrier_detect = signal` -- `engine/cca.py`,
  `tests/test_cca.py`.  A small always-on detector marks each 50 ms block as "ours" or not: OFDM by cyclic-prefix
  autocorrelation at lag n_fft, CSS by dechirp + FFT, LoRa-style CAD, key-up tone and CW ID by a Goertzel bin.
  Every burst gate and pre-TX check that compared RMS with `carrier_db` now asks the capture, `_Capture.busy_blocks`
  / `busy`, so `level` -- default, wire lines -- and `signal` switch them all together.  Synthetic results: OFDM found
  at 0 dB in-band SNR, CSS at -6 dB, 0.05 s symbols, / -10 dB (0.15 s), no false flags on pink noise, tones or
  clicks; under 1 % of a core.  Real room noise, fan lines 30-49 dB above the rest at 300-800 Hz, false-triggered
  both detectors on the laptops, so the detector input is pre-whitened: a 1025-tap FIR, band-pass x 1/sqrt(noise
  PSD), PSD = per-bin median over ~32 s, learnt only from unflagged blocks (`tests/data/room_*_48k.wav`).
  The CSS streaming PLL decoder + tracker are now fed only while a burst is open, for 2 s after own TX and for the
  first 5 s (`css_link._feed_streams`); idle blocks are skipped with `css_pll_skip` / `css_trk_skip`, which keep
  the timebase.  Measured idle -- builds 83/84, signal, css: m6600 total 90 % -> 56 % (pll 44 % -> 0), Mac pll 20 %
  -> 0; the UI MainThread (24-35 %) is now the largest cost and is not addressed.  Note `PROFILE LOAD` of a profile
  saved before this setting existed resets `carrier_detect` to `level`.  Open: (2) each capture -- mesh receiver, every OfdmLink, the announce round -- runs its
  own detector: share one per session if the CPU shows; (3) a station on another FFT size / prefix ratio / chirp
  band is invisible to it, level sense heard anything; (4) speech-like pitched sounds can read as chirps or OFDM
  for a moment: that costs a decode attempt or a short deferral, never a frame.
- **ofdm_only p2p two-way does not work over the air (2026-11-17, Mac <-> m6600 1 ft).** With `ignore_busy`,
  `carrier_db -47`, `ofdm.role auto`, `auto_link true` the link came up -- m6600->Mac 59 carriers ~2470 bps,
  Mac->m6600 12 carriers ~406 bps -- but: (1) 4 DATA frames m6600->Mac were never decoded or ACKed on the Mac and
  the link closed; (2) once the Mac had its own message to send, both nodes initiated at once: each heard the
  other's probe as if it were the reply, sent RETRY and waited for a BAT that never came -- `timeout_i_wait_bat` on
  one side, `timeout_i_wait_probe` on the other -- so it never recovered. Responders are only armed by the
  auto-link keeper or an overheard BLOCKOUT_REQ, and both nodes had `ofdm.role=initiator`, so with `auto_link`
  off nobody ever listens.
  **Re-run 2026-11-17, builds 85/86, carrier_detect signal, ignore_busy OFF:** m6600->Mac 3/3 (28-62 s, link
  43/112 carriers), Mac->m6600 0/3: each direction is its own link and `_keeper` arms a responder only on the
  higher id, so the Mac's probes, 3 per send, reach a node that is not listening (`timeout_i_wait_probe`).
  Arming one on m6600 too (`serial.rx_host 2`) makes it worse: its rx and tx links to the same peer take each
  other's handshake messages (`i_wait_bat`, `r_wait_ack`), 0/1.  Needs one link per peer pair that carries data
  both ways, or a responder that hands the turn back, not more links.  CSS p2p on the same builds: 6/6, every
  DATA first try, ACK ~1 s after decode, after the staged-receive stale-busy fix in `css_link.channel_busy`.
  **Fixed 2026-11-17 (builds 87/88):** mesh arq links are connected-mode (`sender="both"`): either end sends DATA
  on the one link (`MeshNode._up_link`); in ofdm_only + auto_link the higher id never initiates, it waits for the
  keeper's link (`_await_rx_link`); `_send_arq` listens before talking and backs a resend off at random.
  `tests/test_p2p_arq_both_ways.py`, fails on the old code with the laptops' `timeout_i_wait_bat`.  On the air:
  n_fft 1024/cp 0.5 got 5/6 then 2/4 -- the Mac probes report `isi_ceiling 7.9` dB: room echo caps m6600->Mac;
  **n_fft 4096 / cp 0.375, the pair calibration's recommendation: 6/6**, Mac->m6600 ~15 s, m6600->Mac ~55 s.
  Open: (1) in the 4096 runs the Mac missed the first two copies of m6600's DATA in most rounds though its captures
  of all copies agree to 23-28 dB -- same audio in, different outcome.  The MacBook mic noise gate lifts the floor
  ~10 dB (-64 -> -54 dBFS) for ~40 s after any loud burst, and in that state the whitened detector false-flags ~20 %
  of blocks offline; the copy that decodes lands ~60 s after the Mac's own TX, the whitening stale-fallback time.
  **Refuted 2026-11-17 (builds 91/92, 4/6):** the Mac's per-burst log shows every DATA/ACK copy detected and handed
  to the decoder at full length (2.95-3.65 s bursts, 1.6-3.2 s decode) and `nothing decoded`; 0 input overflows.  So
  it is the OFDM decode, not detection.  The Mac's probe of m6600 swings from 73 carriers / median SNR 3.7 dB to 528 /
  19.5 dB between handshakes minutes apart, and even with the 528-carrier BAT no DATA copy decoded.  Sample rates:
  Mac mic 48 kHz native, Mac speakers 44.1 kHz, CoreAudio resamples the 48 kHz TX; m6600 Pulse 48 kHz both ways.
  Baseline rerun with `carrier_detect level`, no detect/whitening/gating: 3/6, same pattern -- Mac detects every
  m6600 copy, decodes almost none; probes swing both ways -- Mac hears m6600 at 60 -> 512 carriers, m6600 hears the
  Mac at 13 -> 36 carriers, vs 464-480 an hour earlier.  So the power-saving sense is not the cause.
  FFT sweep, level sense, cp 0.5, 3 rounds each: **n_fft 512: 6/6** -- one handshake, 48/28 carriers of 80,
  sends 8-16 s after the first -- 1024: 3/6 -- Mac probes 26-33 of 161 carriers, isi_ceiling ~7 dB -- 4096/0.375: 3/6.
  Shorter symbols win here although the echo budget says the opposite -- points at something that grows with
  symbol length -- sample-clock offset / drift, the 44.1 kHz resampler, a time-varying channel -- not echo.
  Capture now exists for this: `diag.wav_rx` / `wav_tx`, already there, + new `diag.event_db` -- `engine/eventdb.py`,
  SQLite: every log line and engine event with its rx-WAV sample position; INFO `diag.dir`.
  Next: capture failing bursts on the Mac and decode offline, measuring sample-clock offset and per-symbol SNR;
  and rerun with the Mac speakers at 48 kHz, Audio MIDI Setup, to take the CoreAudio resampler out.
  Rerun 2026-11-17 on Linux 93 / macOS 94 with **no PL lead tone** (`ofdm.channel line`), level sense, auto_link,
  capture on, 3 rounds each: **512/0.5: 6/6, 1024/0.5: 6/6, 4096/0.375: 5/6** -- the miss: round 1, the m6600 copy
  arrived but its ACK did not, then the Mac's send failed.  Sends 3.5-6 s once the link is up.  With the 2 s
  1000 Hz lead the same pair gave 3/6 at 1024 and 4096 -- the lead tone -- or what it does to the receive gate /
  probe scan, cf. the 1 kHz keyup false-lock -- is now the prime suspect for the long-FFT losses, ahead of clock
  drift.  Captures: m6600 `~/modemgui-diagnostics/session_20261117_083428`, Mac `session_20261117_090034`.
  The macOS CI smoke failures were the `loop:` bus zero-padding a stalled writer: fixed in `file_backend._Bus`,
  `test_loop_bus_waits_out_a_stalled_writer_instead_of_splicing_silence`.  DEVICES now prints native rates; INFO
  shows `audio.rx.overflows`.  (2) a failed
  send on the responder closes its end while the initiator still holds the link up: the initiator's next send
  burns its retries before it re-handshakes.  (3) `test_mesh` bystander/never_beacons and `test_hub` relay fail on
  HEAD as well; `test_mesh_bat` broadcast-round failed once with the change, passed twice on rerun.
- **Calibration missed the weak Mac -> m6600 direction.** Pair calibration showed SNR ~28 dB at -12 dBFS, but the
  modem's own handshake probe measured median 8.2 dB, 12 carriers, at amplitude 0.25 (-12 dBFS); a later probe
  reached 15.5 dB. The pair step has to measure what the modem's probe/BAT will see -- same signal, same
  amplitudes, same estimator -- and flag a direction whose expected carrier count / rate is low, instead of
  stopping at speaker compression, the -6 dB mask that set the Mac to 0.25.
- **DEFECT (2026-11-17): calibration passes a pair that cannot hold an OFDM link.**  Release users (non-technical)
  only have the calibration steps/tool -- built into ne0k modem or an external Python GUI button -- so whatever the
  modem will fail at, calibration must catch and say so.  Mac <-> m6600 1 ft: calibration recommended n_fft 4096 /
  cp 0.375 and called the pair fine, then on the air the modem's own handshake probes swung from 464-528 usable
  carriers, median SNR ~19 dB, to 13-73 carriers (median ~3-5 dB) between handshakes minutes apart, in both
  directions, and m6600->Mac DATA frames were detected at full length but not decoded -- 3/6 and 4/6 runs, with and
  without signal carrier sense.  `engine/calibrate.py` measures one probe at one moment with its own multitone and
  estimator, so it can neither see the swing nor what the BAT probe will see.  Calibration -- the 2-node pair step at
  least; a self-loop through own speaker/mic may not reproduce a 2-machine problem such as clock offset -- must:
  run the modem's real handshake probe + BAT both ways at the recommended n_fft/cp, several times over a minute or
  more, and report min / median usable carriers and SNR; send real DATA frames both ways at that BAT and count
  decodes; fail the pair, in plain words, when the worst probe or the frame decode rate is below what the link needs;
  report each device's native sample rate vs the modem's -- the Mac speakers run at 44.1 kHz, CoreAudio resamples
  the 48 kHz TX -- and the measured clock offset; and try the other n_fft sizes when the recommended one fails.
- **FIXED (2026-11-17): plain CSS sent OFDM_HS_REQ.**  With `general.auto_link` on, left from an OFDM run, modem
  `css`, phy_mode css_only, ran the link keeper, which opened an OFDM tx link and put a CSS OFDM_HS_REQ -- 13 s at
  0.15 s symbols, 43 s at 0.5 s -- on the air before sends.  CSS -> OFDM promotion is a planned mode, not built:
  css_only now never opens an OFDM tx link (`MeshNode._keeper`, `_open_tx_link`);
  `tests/test_css_only_no_ofdm_req.py`.
- **FIXED (2026-11-17): CSS ACK wait shorter than the long-symbol decode.**  At 0.5 s symbols both legs -- 1 round,
  16 B, 191 s DATA, 43 s ACK -- were delivered but each sender gave up 1 s / 3 s before the ACK finished decoding --
  decode ~10 s after a 43 s ACK, ~11 s after a 191 s DATA on m6600 -- and re-sent the whole 191 s DATA; SENDWAIT hit
  its 600 s cap.  `_wait_ack` now stretches the deadline while the CSS receiver is busy, receiving or decoding,
  capped at twice the wait.  CSS 0.15 s, before both fixes: 4/4 delivered, one send took 465 s -- lost ACK, 76 s
  DATA resent; after them -- Linux 97 / macOS 98, auto_link on, no REQ: 4/4, 98-110 s each, no resends.
- **FIXED (2026-11-17): noise blips froze CSS transmit at long symbols.**  m6600's 40 s-late ACK: at 0.5 s symbols
  every room-noise blip that crossed the -55 dBFS level gate (0.2-11 s) went through four matched-filter decode
  passes on the css-rx thread -- 23 s for a 0.2 s blip on the manager, ~38-40 s on m6600 -- and `channel_busy()`
  stayed True for the whole decode, `_in_burst` is only reset by the next block.  ACKs and DATA key only on a
  clear channel, so they waited: on builds 97/98 m6600's DATA keyed 170 s after the send, and its ACK of the Mac's
  DATA never went out in 5 min -- back-to-back junk decodes, one every ~40 s; the Mac every ~13 s; the GUI's RX CPU
  meter cycled 99 % / 0 % on both laptops.  The 22 s RX tap queue also overflowed during such a decode.  Fix:
  `CssLink._decode` skips a burst shorter than half the shortest frame -- `MIN_BURST_FRAC` x the header-only ACK:
  6.5 s at 0.15 s symbols, 21.6 s at 0.5 s; `short_bursts` counts them, an `err` LinkEvent records each;
  `tests/test_css_burst_gate_and_taper.py`.  Still open: a long junk burst (> half an ACK) still decodes on the
  RX thread with the channel busy; decoding off that thread is the real cure.
  Verified on Linux 99 / macOS 100 -- gate + taper, auto_link on: 0.5 s 2/2 and 0.15 s 4/4 delivered, no junk
  decodes, no resends, every ACK keyed ~1 s (0.5 s) / 2-6 s (0.15 s) after its DATA decoded; mac->m6600 at 0.5 s
  250 s = pure airtime + decode.
- **FIXED (2026-11-17, builds 103/104): CSS level carrier sense read the room as busy.**  The INFO rows below --
  `css.cs`, `mac.csma`, `mac.hold_left`, `ui.pll`, builds 101/102 -- showed it at once: `in_burst=1`,
  `last_busy_age=0.0s` on both laptops from power-on with the tracker idle (`trk=0`).  `css.carrier_db` -55 dBFS
  fixed vs a room floor of -57/-56 dBFS and -51 dBFS RMS: every 50 ms window was "busy", DATA never got DIFS,
  and a send waited for a lull -- nothing to do with power-on; round two was just quieter.  The burst never closed
  either, so the level buffer grew without bound.  `engine/levelfloor.py`: threshold = max(carrier_db, room floor
  + `css.carrier_margin_db` 10 dB), floor = 10th percentile of 5 s of window RMS, falls at once, rises 0.5 dB/s --
  0.02 dB/s inside a burst, so a 450 s frame cannot cut itself off.  Weak signals still hold the channel via
  the chirp tracker.  OFDM's `carrier_db`, mesh_rx, is the same design defect and is not changed yet.
- **FIXED (2026-11-17, decoder py + C): the Mac's repeat CSS decode failures.**  Mac sync scores were bimodal:
  1.00, good, vs 0.46-0.70 -- 25 of 68 syncs; m6600 had 2 of 52 -- the weak ones -> FRAME_ERROR / RETRO_GATE with
  every symbol at 29 dB.  They came 1.2-2.9 s after the peer keyed, the good ones 5.6 s: early locks on the
  training run-in, partial-preamble windows, read at the wrong offset.  The onset guard that blocks them anchors
  on "signal after >= 2 silent symbols" and "silent" was rms < silence_threshold 0.002 (-54 dBFS) absolute; the
  MacBook mic floor runs -64..-44 dBFS, noise gate +15 dB once open, so no symbol was silent and the guard
  never anchored.  Fix: `onset_rel_db` 6 -- silent also = under the pre-sync room floor + 6 dB; floor falls at once,
  rises 0.2 dB/sym on quiet symbols, 0.02 while loud -- `onset_sustain_syms` 2 loud symbols in a row, anchor HARD --
  a soft anchor trusts partial-preamble windows: tried, made 0.48 locks, net worse.  Corpus -- tools/
  corpus_replay.py, 80 vCPU: Mac-room mixes 81 -> 91 packets, frame errors 16 -> 6, weak syncs 33 -> 9; group
  runs 567 units identical; laptops +1; 0 regressions.  Parity case pll_015_room_lead; fixture test
  tests/test_css_onset_room.py, real capture + Mac room audio.  Today's laptop sessions -- fetched with DIAG,
  404 units, 0.15 s: 49 -> 50 packets, 0 regressions, the one changed unit a real Mac 0.49/0.53 lock now 1.00.
  Live on builds 105/106: 10/10 sends first try (56-81 s), m6600 0 weak syncs, Mac 2 -- both right after a burst
  ended -- room tail, "carrier idle" -- no packet lost.  CLOSED 2026-11-25: post-burst tail locks are gone on the
  continuous MF receiver -- corpus replay of 85 laptop units, 7.1 h: 1 lock within 3 s of a decoded frame, ACK
  median 0.13 s.  The short scanner's remaining false lock sits inside the DATA payload, not the tail: see
  tests/test_css_ack_after_data.py.
- **Corpus replay** (`tools/corpus_replay.py`): real RX recordings -- laptop diag sessions, group-run per-member
  rx.wav, CAPTURE grabs -- cut into burst units and decoded in a process pool under decode() variants; judges a
  receiver change by packets / frame errors / weak syncs and lists every unit that differs.  Corpus lives in
  test_objoutput/css_corpus/ -- group_runs = symlinks to meshsip output, laptops_*, mac_noise_mix.  New control
  command `DIAG LIST | GET` pulls laptop session files; each modem start now writes settings_<time>.json (+ rx
  sample index) beside rx_*.wav so sessions decode per segment.  Seen in passing: group-run CSS units show 330
  frame errors / 398 weak syncs against 319 packets -- worth its own look.
- **FIXED (2026-11-17): PLL bar LOCKED for minutes on an idle Mac.**  Relit by the CSS decoder's preamble sync on
  room noise, score 0.50, tracker grid locks on own-TX echoes, and CW-ident guesses on noise -- `rx`, peer -1 -- 8 s
  per relight.  CSS sync / grid lock are now LinkEvent `sync` -- pianoroll shows them; css_bcast still takes them
  for "PLL 1"; the bar locks only on a decoded frame, a peer rx or an OFDM lock.
- **Was OPEN. first CSS DATA after power-on held for minutes** -- root cause above.  Same run: m6600's first DATA keyed
  3.5 min (0.5 s) / 2 min (0.15 s) after the send, the Mac's first 0.15 s DATA 1 min 47 s after; second-round
  sends keyed within seconds, ACKs are never held.  ACKs only need one clear instant, DATA needs DIFS, 2.5 s
  idle, + backoff, so carrier sense is busy most of the time early on.  At 0.15 s `channel_busy()` also takes the
  streaming chirp tracker's `busy` -- C css_trk: on-threshold calibrated on the first 3 s of ambient, 2 s off
  hold; m6600 logged a false CW ident (`I EE EE I I E N EE D`) 8 s after power-on and keyed exactly 120 s later.
  INFO shows no CSS carrier-sense state, `link.rx_busy` is the OFDM receiver's, -- add one -- tracker busy,
  `_in_burst`, last-busy age, CSMA backoff/idle -- before guessing further.
- **FIXED (2026-11-17): speaker click at CSS chirp edges.**  Every chirp started and stopped at an arbitrary phase,
  rectangular envelope + 5 % gap, a step at each symbol edge.  `css_encoder.edge_taper` -- encoder option
  `edge_taper_cycles`, reference default 0 -- fades each chirp in/out with a raised cosine over N cycles of f_max;
  the GUI sets `css.edge_taper_cycles` = 3, 0.5 ms at 6 kHz.  A tapered 43 s ACK at 0.5 s symbols decodes at
  62 dB SNR.
- **FIXED, deployed and passed live 2026-11-21 -- builds 134/135; was "not yet on the laptops", 2026-11-18: the CSS receiver is the continuous multi-tier MF decoder at
  EVERY symbol length, with no level gate.**  User direction: CSS is always decoded on the audio path, 0.1 s or 10 s,
  always on the most robust scan path; a lighter "streaming only" receive never makes sense.  What changed:
  - `css_longrx.CssLongRx` is the only live receiver -- `CssLink.start` builds it whatever `css.decoder` says;
    `decoder` now only picks the offline one-burst decoder.  One `_Scanner` per frame geometry, main + short
    header-only, runs `decode_longsym_mf` over every RX sample from link start to stop: CFAR acquisition over the
    dead air, then the grid, whole-symbol re-phase onto a new transmission, tiers 1-3 live.
  - The DECODER cuts transmissions: one opens on 2 strong symbols / a preamble / a frame and ends on weak symbols
    only at a frame boundary once the next run-in fails to show -- `end_syms` = max(hang_s, training); weak symbols
    inside a frame or run-in -- a fade, an interferer, a tier-3 refit -- keep it open up to a whole frame period, so a
    packet is never split -- no length field: a cut packet unpacks as a short valid one.  Tier 4 runs on a finisher
    thread on the transmission's audio; tier 5 declares loss.  The short scanner and tier 4 deliver a packet once.
  - `CssLink._rx`: the level / signal sense is carrier sense and CW-ident input only.  The staged receive, skip
    the DSP outside detected bursts, the 4-shift batch burst decode and the "too short to decode" gate are gone.
    `channel_busy` = level sense OR the receiver is inside a transmission OR the chirp tracker hears chirps.
  - `css_decoder.decode_longsym_mf` gets `mf_continuous`, bounded per-symbol histories, so it can run for days.
  - `tools/corpus_replay.py` replays whole recordings through `CssLongRx` -- no level cut into units; `--training`.
  - Evidence, same laptop wavs, no gate at all: 0.3 s -- the m6600's complete Mac burst 11/11 and both of the Mac's
    m6600 bursts 11/11 live, no tier 4, where the gated live run got 0/4; 0.15 s -- the Mac's first DATA 3/3 at
    22 dB from the m6600 recording, the old streaming PLL got 1 frame live; the second is still wrecked by the
    m6600's own mid-burst ACK and is delivered marked errored.  Synthetic: 0.05 / 0.15 s DATA+ACK+DATA at -6 dB
    wideband decode 3/3.  CPU about 0.04x real time per scanner in Python, 0.1x for both scanners in C on replay.
  - Built, deployed and run live 2026-11-21, mesh test 3.  The <= 0.25 s streaming PLL (`CssStreamRx`) stays in
    the tree for its unit tests only, 3 of them fail before and after this change.
  - Tone interference -- user, 2026-11-18: "a human looking at a spectrograph can still decode a weak css chirp with
    a very busy dozen or more comb filter keying up"; fix the slice decision, not an excision stage in front.
    Test `tests/test_css_tone_interferer.py`: one CW carrier or a comb of 12-24 independently keyed CW tones at
    -2 dBFS total, 28 dB over a 0.5 s DATA burst at -30 dBFS that is 3-6 dB over the room noise.  Before: only
    the single KEYED carrier decoded; a steady carrier or any comb gave 0 frames.  Cause: the MF judged energy at
    a lag, and a straight-line tone correlates against every chirp slice it crosses as a FLAT envelope -- a floor
    above the chirp's own peak, in the up and the down template alike, "energy density = x marks the spot".
    Fix, py + C -- `css_decoder.spec_clip`, `libcssmf` `spec_clip`, cfg `mf_spec_clip` = 2.0, 0 = off: every
    analysis window's spectrum is clipped where it SPIKES over the median of its own ~200 Hz block -- a tone is a
    few bins wide; a chirp, even half inside the window, is a plateau that sets its own block median -- in the
    per-symbol segmented MF, acquisition, the lock watchdog and the whole-symbol / tier-3 envelope.  All comb
    cases now decode 4/4 at 26-31 dB; clean SNR unchanged (50.8 vs 50.9 dB); laptop corpus identical with it on
    or off; C == numpy to 5e-7.  A band-wide median clipped half-present chirps at every onset, lost the 15 s
    wake-word resume, and was replaced by the block median.  Tried and dropped: per-slice CFAR and a subband-
    whitened coherent sum -- slice-level weighting cannot help when every slice holds a tone and the tone out-
    weighs the chirp inside it; frequency resolution inside the window can.
  - Mesh regressions found by the full suite -- 2026-11-19; `test_mesh` bystander + serial bridge failed, pass on
    HEAD -- and fixed: (1) the main 8-byte geometry reads every header-only frame as hdr|crc|00.. with a zero CRC
    field, which CRC-16 passes, residue 0, -- so ACK/REQ came up twice with different payloads and were acked
    twice; `CssLongRx._unpad_short` maps it back to the 2-byte header, the `short_cfg` "CRC only passes in its own
    geometry" claim was false.  (2) the frame event's `sym` is where the live count stood, not where a tier-3
    refit frame ended, so `_ended` waited a whole frame period: the decoder now reports `end_sym`, sym + refit
    offset, and each scanner uses its own frame length.  (3) a header-only frame is a whole packet, so the short
    scanner delivers it the moment it decodes, an OFDM handshake right after an ACK kept its burst open, and the
    main scanner no longer defers on the short one.  (4) `spec_clip` vectorised -- bit-identical, 7-15x faster:
    six numpy scanners in one process starved the Python OFDM decoder, one 2.8 s frame took 23 s.  Bystander
    test timing is now near HEAD -- REQ heard 0.8 s after its end vs 0.5 s; link up at 64 s vs 58 s.  Still open:
    digitally silent loops, exact zeros between bursts, put a false preamble inside the 16-symbol run-in, so
    every header-only frame there needs a tier-3 refit (`refit_off+20`); real rooms with noise do not.
- **CLOSED 2026-11-21 by the continuous receiver above -- was DESIGN GAP, LARGE, 2026-11-18, user: CSS does not scan for chirps until a LEVEL gate trips.**  The receive
  path is `CssLink._rx`: a 50 ms wideband RMS detector -- `LevelFloor`, threshold max(carrier_db, floor +
  carrier_margin_db = 10 dB), `hang_s` 1 s.  The long-symbol live decoder -- css_longrx, tiers 1-5 -- only RUNS between
  `burst_start` / `burst_end` of that gate, and the <= 0.25 s streaming PLL is re-armed (`css_pll_rearm`) at every
  gate close.  So the whole multi-layer rescan engine -- live grid, chunk rescan, burst rescan, ~30 dB of chirp
  processing gain -- is short-circuited by a detector with none: a weak chirp the decoder could pull out of dead air
  is never looked at.  The decoder must run continuously over the dead air -- acquire on the matched filter, as
  `decode_longsym_mf` already does with its own noise floor and confirmations -- and decide burst start / end itself --
  preamble, cadence_drop; level stays a carrier-sense input only.  Evidence, laptops at distance, 2026-11-18,
  corpus `test_objoutput/css_corpus/laptop_distance/`:
  - 0.3 s, chunk 1: 0/4 messages live.  The bursts sit 7-9 dB over the room IN BAND (400-6000) but only 3-5 dB
    wideband (room rumble < 400 Hz), so the +10 dB wideband gate held at most 7-12 s of each 215 s burst; every
    gate open started a new MF session, every close ended it before one 18 s frame finished.  The SAME recordings
    with the gate forced open over each burst: 4/4 bursts, 11/11 chunks, 0 errors, 27-32 dB, both directions.
  - 0.15 s: the streaming PLL, pll_c, loses frames with RETRO_GATE timing jumps of 1000-3800 smp on the
    distance/echo audio even with no gate re-arm at all, while the MF long-symbol decoder on the same recording
    reads the Mac's 57 s DATA burst complete (3/3 frames, 21-22 dB).  So <= 0.25 s needs its own fix in the PLL's
    timing gate (reference + C), or the MF path below 0.25 s.
  - Side effects: carrier sense is the same level gate, so a weak peer reads idle and gets keyed over, the
    mid-burst ACK collision below; and the per-chunk grid ppm the MF path reports swings +-700 ppm while decoding
    clean, real offset ~12 ppm, -- a reporting / fit-window problem, not the cause.
  - Replay caution: the manager's `css_info` has training_symbols 13, 58-symbol frames at chunk 1; the release
    bundles send 16 (61).  Replay laptop audio with the node's geometry or the cadence check rejects every preamble.
- **TODO (2026-11-19, user): CSS always-on receiver -- open defects and the test cases to plan for them.**
  Findings from the full-suite run on the continuous receiver -- fixes already in code are listed under the
  "FIXED in code, not yet on the laptops" entry above; these are what is NOT fixed or NOT yet covered.
  Baseline for every comparison: a HEAD worktree -- `git worktree add --detach <dir> HEAD`, rebuild libcssmf there.
  - **D1 OPEN, regression: `test_mesh.py::test_serial_bridge_over_mesh` fails when run after the module's 3-node
    `mesh` fixture** -- passes alone in 73 s; passes on HEAD in the suite.  The receiving node falls behind real time:
    acquisition logged 14 s late, one tier-3 rescan took 28 s, the first REQ heard ~100 s after it was sent, so the
    OFDM handshake times out and DATA falls back to CSS.  The fixture's nodes are idle (no TX) the whole time.
    Not explained yet: forcing the C matched filter (`CSS_MF_BACKEND=c`) made it WORSE -- the bystander test failed
    too, 128 s -- so plain GIL starvation by the numpy MF is not the whole story.  Next: per-thread CPU, thread_time
    per scanner, and scanner lag (`fed - read_abs`) logged every few seconds, idle fixture vs active pair.
  - **D2 OPEN: digitally silent channels, exact zeros between bursts, put a false preamble inside the 16-symbol
    run-in.**  Every header-only frame after silence is then recovered only by a tier-3 refit (`refit_off+20`)
    instead of live, costing ~0.5-2 s of latency and a rescan's CPU; with 1e-3 noise the same frame decodes live.
    Loopback/mix tests and own-TX zero padding hit this; real rooms mostly do not.
  - **D3 DESIGN: the main and short geometries are not CRC-separable.**  A short frame read through the main
    geometry passes CRC-16 -- hdr|crc|00.. with a zero CRC field; residue 0.  `_unpad_short` handles the exact
    case; noise after the frame instead of zeros gives random bytes that fail CRC, fine, but nothing stops a
    longer-geometry frame from aliasing into the short decoder the other way.  Decide: a geometry marker bit,
    a CRC init/xorout per geometry, or keep the mapping and prove the reverse direction cannot pass.
  - **D4: multi-node-in-one-process CPU.**  Six numpy MF scanners starved the Python OFDM decoder (2.8 s frame ->
    23 s decode) before `spec_clip` was vectorised; the margin is still thin at 0.05 s symbols.  The real fix is the
    free-threaded build, next TODO; meanwhile any MF hot-path change needs a CPU check.
  - **D5: delivery-latency rules have no direct tests.**  Short frames are now delivered at decode and the main
    scanner no longer waits on the short one; transmission end uses the decoder's `end_sym`.  Only the mesh
    integration tests cover these today.
  Test cases to plan, each should fail on the pre-fix code where a fix exists:
  - T1 (D1, D4): N receivers in one process -- 3 idle `CssLongRx` on silence + 2 exchanging REQ/ACK/DATA at 0.05 s;
    assert each scanner's lag stays < 1 s and REQ->ACK delivery < 1.5 s after end of TX.  Same with
    `CSS_MF_BACKEND=c`.  A budget test: one receiver's CPU per 60 s of audio at 0.05 / 0.15 / 0.5 s symbols.
  - T2 (D2): header-only frame after exact digital silence, after 1e-3 noise, and right after own-TX zero padding;
    assert decoded LIVE -- `source == "mf"`, no refit -- and delivered < 1 s after end of TX.
  - T3 (D3): every packet type, BEACON/ACK/REQ/DATA of 1..chunk bytes, encoded in each geometry, decoded by both
    scanners, followed by zeros, by noise and by another frame; assert exactly one delivery with the sent bytes.
    Includes the existing `test_a_header_only_frame_is_one_packet_from_both_geometries`.
  - T4 (D5): ACK followed immediately by OFDM-like wideband signal, no silence gap; assert the ACK is delivered
    within 1 s of its end and the following main-geometry DATA is not held back.
  - T5 (D5): tier-3-refit frame followed by weak symbols; assert the transmission closes within end_syms of the
    frame's real end (`end_sym`), on both scanners, each with its own frame length.
  - T6: rerun `test_mesh.py` whole and `test_mesh_bat.py` as one module -- fixture order matters; D1 only shows that way.
  **T1-T5 written 2026-11-25, `tests/test_css_delivery.py`, uncommitted: 36 pass, 3 strict / known xfails; T6 is
  `make mesh-order`.**  Each open defect is an xfail that names it, so a fix turns it into an XPASS:
  - T2: 1e-3 noise and right after own TX (the tracker still hears it) read live, < 1 s.  After exact digital
    silence every ACK / REQ tried, seq 0-11, is read only by `mf_refit_off+20`: D2 reproduced, xfail.
  - T3: 27 cases, all pass.  A header-only short frame followed directly by another packet was D6.
  - T4: the ACK before a wideband burst comes out < 1 s after its end, pass.  The DATA after the burst: was D6,
    passes since the D8 fix.
  - T5: after a refit frame, then silence, both scanners close end_syms after the frame's end by their own frame
    length, pass.  With weak noise after it: was D7, passes since the D7 fix.
  - T1: 5 receivers in one process on the wall clock.  numpy MF: every receiver, the 3 idle ones too, falls 4-5 s
    behind when the pair's REQ arrives -- D1 / D4 reproduced in one test, strict xfail.  C MF: the pair 1.0-1.4 s
    behind during the main scanner's re-scans, non-strict xfail.  Budget, 60 s of weak noise, one receiver: 11 %,
    13 %, 20 % of a core at 0.05 / 0.15 / 0.5 s symbols; the test allows about twice that.
  - **D6 FIXED 2026-11-25, uncommitted:** see "CSS status".  Was:  one CRC failure marks the whole transmission.  The main scanner reads a
    header-only frame and the packet right after it -- an ACK then an OFDM handshake, then DATA -- as one
    transmission.  The header-only frame through the main geometry, with signal instead of zeros after it, fails CRC;
    that failure sends the transmission to a tier 4 re-scan of all of it, 12-20 s of CPU, before the next packet is
    delivered, and that packet is then delivered `ok=False` although every one of its chunks passed.  Errors are
    counted per transmission, they should be counted per packet.
  - **D7 FIXED 2026-11-25, uncommitted:** `css_longrx.END_DROP_DB` and c89 `CSL_END_DROP_DB`, see "CSS status".
    Was:  the short scanner's transmission never closes in weak noise after a strong frame.  The
    whitener reads some noise symbols strong right after the frame, so the weak run starts more than 2 symbols past
    the frame end and the quick close in `_Scanner._ended` never applies; the fallback needs end_syms + a whole frame
    of weak symbols in a row, which noise never gives.  `busy()` stays true until the audio stops.  The offline corpus
    shows its cost: main-scanner DATA delivery median 3.2 s after the frame, p90 46 s, max 582 s.
  - **Post-burst tail locks (builds 105/106, old PLL receiver): obsolete as written.**  Corpus replay on CssLongRx,
    85 units / 7.1 h: 1 preamble lock within 3 s after a decoded frame (main), 0 on short; 70 ACKs delivered, median
    0.13 s, max 4.1 s after the frame end.  The symptom has a new cause, D8.
  - **D8 FIXED 2026-11-25, uncommitted: a false preamble lock in a DATA frame's own payload lost an ACK that
    followed within ~1.3 s.**  Fix: when a frame is lost, `css_decoder._lost_window_preamble` searches the symbols
    it collected for a real preamble -- 12/13, the confidence gate, strong symbols, and an alternating training
    run-in in front of it (13/13 when no run-in is in the window) -- and COLLECT resumes after it; cfg
    `mf_lost_window_research`, default on.  `tests/test_css_ack_after_data.py`: 10 pass (gaps 0.2 / 0.5 / 0.8 s,
    hi / test / ping, no-reverb, and a DATA-alone control that the search invents nothing on); with the switch off
    the ACK is lost in every 0.5 s / 0.2 s case.  It also fixed T4's DATA after the ACK and burst (ok, 1.16 s after
    its end, no tier 4 re-scan; 4.8 s and errored with the switch off).  Corpus replay, 85 units / 7.1 h, switch off vs
    on: 169 -> 170 packets (one DATA whose third chunk failed live now reads it), 0 invented, 0 lost, ACK latency the
    same (n 70, median 0.13 s, p90 0.42 s); 24 resumes, the 22 on the short scanner inside main-geometry DATA frames
    it cannot read anyway.  Ported to c89 `css_mfrx.c` 2026-11-25, `lost_window_preamble`, `cmf_cfg.lost_research`
    default on.  The same 10 cases replayed through `css_live` with the search off then on: off loses the ACK in the
    5 cases Python loses it, on delivers every ACK 0.02-0.12 s after its end, and invents nothing on DATA alone.
    Was:  The
    short scanner collects 40 symbols from the DATA's preamble, fails CRC, drops the cadence anchor and sets
    `_post_gap` (`css_decoder.py:2433-2438`); the next lock then needs only 12/13 (`:2328`), the DATA's remaining
    payload chirps match 0.92, and the scanner collects over the ACK's preamble; tier 3 looks one symbol either side,
    so the ACK is lost.  Corpus: 13 such locks in 316 main frames, none caught an ACK because real turnaround is
    3.3-3.7 s.  Test `tests/test_css_ack_after_data.py`, 0.15 s symbols: 0.5 s gap strict xfail, 1.0 s gap and ping
    controls pass.  Proposed fix: after a lost frame, `_post_gap_ok` also requires the run-in alternation test
    (`:2303-2315`), and/or re-run the Barker gate over the collected bits at frame_error -> SEARCH (`:2548`, `:2433`)
    and go back to COLLECT on a later preamble.
  - **D9 FIXED 2026-11-25, uncommitted:** a flip-rescued chunk must fit the packet's own timing, through
    `css_longrx._misfits`.  Test: `test_a_flip_rescued_chunk_off_the_packets_timing_does_not_cost_the_packet`.
    Ported to c89 `css_live.c` as `pk_drop_misfits`.  Was:  tier 3 `live_flip3` passes CRC-16 on garbage.  With payloads abc / test the main scanner reads the
    ACK's preamble, 88 symbols fail CRC, the flip rescue passes CRC-16 on a wrong chunk (seq 46), the packet has a gap
    and `_deliver` drops the real DATA as tier 5 lost.  Same family as the duplicate-BEACON flip-rescue defect.
  - **FIXED 2026-11-19, deployed 2026-11-21 (builds 134/135): MF sensitivity -- frames plain to the eye were lost.**  Laptops at
    distance, 0.3 s, chunk 1, TX-level ladder -- corpus `test_objoutput/css_corpus/laptop_cal03/`, spectrograms there:
    the old decoder read 6/22 captures.  Theory -- noncoherent up/down + diff decode, BT 1680, 32-bit frame -- puts 50 %
    frames at -23.4 dB flat in-band SNR; the decoder sat at -15.0 on white noise, 8.4 dB loss, and the room's
    coloured noise, fan/hum band 0-2.6 kHz 20+ dB over the 3-6 kHz floor, cost more on top.  Changes:
    1. `css_decoder.NoiseWhitener` -- `mf_whiten`, default on: streaming pre-whitening at the decoder's read point
       against the per-bin median spectrum of the last 8 s -- signal included on purpose: a chirp is flat -- 513-tap
       linear-phase FIR, in-band power kept; ~1.5 % of real time per scanner.
    2. `mf_min_snr_margin_db` 4 -> 0: the strong/weak call gated the preamble's strong fraction, throwing away perfect
       Barker matches at 19-20 dB per symbol. -- `mf_pre_strong_frac` 0 was tried and lost a real packet: kept.
    3. Tier-3 chase is impulse-aware: payload symbols over 2x the median energy are flipped first -- `mf_rescan_chase_hot`,
       5 -- -- a 1 s click over 4 symbols was decided with normal confidence, so the least-confident chase never reached it.
    4. GUI live receiver uses segment trim 2 of 12 -- `css_longrx` cfg; the decoder's own auto trim 4 stays, the
       firmware wake-mode case `synth_wake_15s_suspend` needs it.
    Result: ladder 22/22, C and numpy MF, real-mic cases 7/7 -- was 6/7: the TV-noise case now decodes -- room corpus
    +1 frame and no losses, css_regress all pass, GUI CSS tests 55/55 -- new `test_a_chirp_under_loud_low_band_room_noise_
    decodes_once_whitened`; the comb control test now also turns the whitener off -- white noise 50 % at -18.6 dB,
    4.8 dB from theory, 0 false frames on 48 noise-only minutes.  Remaining gap: timing-window search + 12-segment
    noncoherent combining, ~2 dB each; the embedded C target has no whitener yet, python stage before the MF.
- **TODO (2026-11-19, user): Python -- use free-threaded builds, `3.14t` / `3.15t`, for CPU-bound work.**
  Why now: the always-on CSS receiver runs two numpy MF scanner threads per node, and the engine's other DSP --
  OFDM decode, spectrogram, chirp tracker -- shares the process.  Under the GIL these serialise: with several
  nodes in one process -- the pytest mesh fixtures, a hub -- the scanners starved the Python OFDM decoder, a
  2.8 s frame took 23 s, and fell up to ~100 s behind real time.  A free-threaded build lets each scanner and
  the OFDM link use their own core, 80 on the manager, with no change to the thread design.  To do: build
  or install a `t` interpreter, only GIL-build 3.13.3 here today, check numpy/scipy/reedsolo/PySide6 wheels
  for the `cp314t` ABI -- PySide6 is the likely gap: the engine does not import Qt, so engine-only tests and
  headless nodes can go first -- run the suite and the mesh tests under it, then the release bundles,
  macOS/Windows/Linux, -- `release_package.sh` picks the interpreter.  Keep the GIL build working meanwhile.
- **TODO (2026-11-18, user): CSS calibration must be a one-way probe + offline decode, not hours of handshakes.**
  Today the CSS distance / symbol-length check is live two-way SENDWAIT traffic: DATA + ACK + retries, 5-10 min per
  message at 0.3-0.5 s symbols, collisions and lost ACKs muddying the result -- laptops at distance, 2026-11-18:
  0.15 s ran 20+ min for 3 messages.  Make it like the OFDM BAT probe:
  - TX sends N chunks, chunk_size 1, back to back, no handshake, at each symbol_dur under test, one burst each;
  - RX records just that burst and decodes it offline -- the same live receiver, css_longrx, at every symbol length: tools/corpus_replay.py -- with an
    S/N ladder, added in-band noise, for the decode floor and margin;
  - per symbol slice: the dechirped peak vs the off-peak floor, i.e. the EQ / SNR across the sweep, which part of
    the 400-f_max band is lost, and over time -- fades, echo smear, reverb tail into the next slice;
  - verdict per direction in plain words: NOISE -- floor came up: room / mic gate / interference -- vs LOW SIGNAL -- peak
    dropped: distance, speaker roll-off -- vs ECHO / TIMING -- peak smeared or split, RETRO_GATE / phase steps -- -- what
    the user now does by hand with a spectrogram -- and the shortest symbol_dur that decodes with margin.
  Prototype pieces: scratchpad livetest.py / snrfloor.py, session 9d8e519f, corpus
  `test_objoutput/css_corpus/laptop_distance/`.
- **DEFECT (2026-11-18): CSS receiver ACKs a partial packet in the middle of the sender's burst.**  Laptops at
  distance, 0.15 s, chunk 8: the m6600 locked late on the Mac's DATA retry (17 B, 57 s), decoded 1 frame as a 5 B
  packet, no length field, and keyed its 13 s ACK 25 s before the Mac's burst ended -- both on air at once.  ACKs
  skip carrier sense, and the level sense never went BUSY on that burst (score 0.04-0.07 at distance).  Needs a
  length/last-chunk marker, and no ACK while the peer's burst is still arriving.
  **Fixed 2026-11-25, uncommitted, except on mesh:**
  - The ACK waits while the receiver is inside a transmission, at most `css_link.ACK_HOLD_FRAMES` (3) frame periods.
  - The serial bridge's `_css_unframe` checks its length byte, so a cut DATA is neither delivered nor ACKed.
  - Seq bit 7 marks the last chunk, and a packet is capped at 128 chunks.  Receivers, the Python ones and c89
    `css_live.c`, always read the mark.  Senders set it only with `css.last_flag`, default off.
  - Tests: `tests/test_css_ack_hold.py`.
  - Still open: the mesh receive path does not check the length byte that `mesh_node._frame()` writes, so mesh is
    covered only once `css.last_flag` is on.
- **OPEN (2026-11-21, laptops 17 ft) -- found during the live tests, not fixed:**
  - **FIXED 2026-11-25, uncommitted, for these four:**
    - duplicate BEACON: `test_flip_rescue_does_not_redeliver_a_short_beacon_through_the_main_geometry`, c89
      `rec_rescued`;
    - first TEXT: `engine/outbox.py`, `tests/test_control_text.py`;
    - status line and `PROFILE LOAD`: `main_window.py`, `appconfig.merge_sections`, `tests/test_ui.py`.
  - **Duplicate short-frame BEACON.** The main scanner delivers a beacon a second time through flip rescue: a
    false CRC pass with a 3 B payload.  Another face of D3, main / short geometries not CRC-separable; flip
    rescue must not accept a short frame read through the main geometry.
  - **First TEXT after power-on silently dropped.** A TEXT queued a few seconds after POWER ON never reached the air
    and logged nothing; a manual resend queued and went through.
  - **Status line says "No mesh neighbour heard yet" after neighbours are known** -- beacons decoded, neighbour table
    filled.
  - **`PROFILE LOAD` resets `general.carrier_detect` to level**, silently dropping `signal`; at 0.01 amplitude
    that brings back the collisions above.
  - **Full suite: 3 failures to triage against a HEAD worktree** (run 2026-11-21, 109 passed):
    `test_mesh.py::test_ofdm_only_never_beacons`, assert 3 == 0 -- an ofdm_only node beaconed, 
    `test_mesh.py::test_serial_bridge_over_mesh` (D1), `test_mesh_bat.py::test_incomplete_confirm_falls_back_to_pairwise_turns`.
    **Triaged 2026-11-25, `make mesh-order` on a HEAD a28af1c worktree vs the working tree:** all three fail on HEAD,
    so none comes from the uncommitted work.  In the working tree the beacon test, now
    `test_ofdm_only_never_beacons_over_css` with the `mesh_node.py` change, passes; `test_serial_bridge_over_mesh`
    (send times out, D1) and `test_incomplete_confirm_falls_back_to_pairwise_turns` (`KeyError: (1, 'tx')`: a ring
    link is never built) still fail on both.  `test_one_way_over_ofdm_with_a_bystander` failed once in the working
    tree, the send outlasting the bystander's hold, while three test processes shared the host; it passes on HEAD
    and in the working tree run alone.
  - **Ranging, remaining limits.** The answer is the distance minus the mean of the two nodes' own speaker-to-mic
    spacings, `bias_m` is not set by default; the clock ppm correction is manual (`ppm=`); a freshly deployed GUI
    needs `AUDIO OPEN` before `RANGE`; a direct path and an echo closer than the compressed pulse (~0.3 ms, 10 cm)
    cannot be split.  Not yet run at low SNR -- 0.01 amplitude, as mesh test 3: the 17 ft legs scored 27-38 dB
    against `DETECT_DB` 20.
  - **Live mesh test script -- `mesh05.py`, scratchpad:** its in-band SNR readout is unreliable, and its waits had to
    be widened to the real airtime -- BEACON 43 s, DATA 88 s, ACK 43 s at 0.5 s symbols: TX 400 s, ACK 160 s.  It
    should derive them from the frame geometry, and move into the tree if it stays.

## Risks

- PySide6 wheels + PortAudio + libs in PyInstaller on 3 OSes is the real schedule risk; get a packaged hello-world early in phase 1, not at the end.
- Spectrogram at 48 kHz in Python: keep FFT in numpy on a worker thread, hand the UI a prebuilt column; never FFT in the paint path.
- Pulse over TCP adds latency/jitter in a container; fine for display, check before trusting for timing-sensitive modem work.
