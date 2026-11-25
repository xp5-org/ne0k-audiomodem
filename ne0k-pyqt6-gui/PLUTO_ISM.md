# PlutoSDR connector and ISM TX rules

PLAN.md phase 7 "Connectors -- PlutoSDR", and COMPLEX_BB.md step 11.  Phase 1 is built: the ruleset data and gate,
the enforcement in AudioPipe, the `pluto:` I/Q connector, offline tests.  Phase 2 onward is the plan.

## Where things live

| piece | file | layer |
|---|---|---|
| ruleset data, shared with c89 | `../txrules/ism_rules.json`, or the file named by `MODEMGUI_TX_RULES` | plain JSON, read at each RF open |
| plan + gate + channel sense | `modemgui/engine/txrules.py` | engine, no Qt, no audio import |
| enforcement point | `modemgui/audio/pipe.py`: `tx_gate`, `rx_block_hooks` | audio, duck-typed: imports no engine code |
| gate construction | `Session._install_gate`, `modemgui/engine/session.py` | engine |
| Pluto connector | `modemgui/audio/pluto_backend.py`, address `pluto:` | audio, ctypes on libiio 0.x |
| tests | `tests/test_txrules.py`, `tests/test_pluto.py` | fake clock, fake libiio |

The connector enforces nothing.  It describes itself: the sink carries `tx_gate_hint` with the centre, the occupied
width, worst-case EIRP, RX calibration, region, and `burst_tail_s`.  The session turns that into a `TxGate` and puts
it on the pipe.

## Other transmitters: GNU Radio, sound card exciters, the AD9850, libsdr

The rules act on the hint, not on the connector, so every TX path gets them in one of two ways.  The keys and the
modulation rules are in `modemgui/audio/rfhint.py`.

- **A connector that drives a radio describes itself**, as `pluto:` does: it builds `tx_gate_hint` with
  `rfhint.make_hint(centre, width, eirp, region=, access=, rx_fs_dbm=, burst_tail_s=)`.  A libsdr connector, the
  AD9850 port among them, does the same and gets the gate with no session change.  For the AD9850, an FM exciter
  with a 125 MHz DDS clock: centre = the carrier, width by Carson's rule 2 x deviation + 2 x the highest audio
  frequency, EIRP from the measured output at full deviation, and `burst_tail_s` = how long the DDS keeps its
  carrier after the last sample, until its stop command lands.
- **A connector that only carries samples is told by the user.**  `gr:`, `iq:`, `sd:` and `sdiq:` cannot know
  whether a simulated medium, a GNU Radio flowgraph feeding a real SDR, a local or a remote one, or an FM
  transmitter's audio input sits behind them.  Append `;rf:` to the TX address, or set `Session.tx_rf` /
  `MODEMGUI_TX_RF` with the same keys:

  | path | example TX address |
  |---|---|
  | remote GNU Radio flowgraph with an SDR, I/Q | `iq:10.0.0.5:52001/sc16;rf:f=915M,eirp=-3,region=us-15.249` |
  | GNU Radio audio path into a real radio | `gr:10.0.0.5:52001;rf:f=915M,mod=fm,dev=5k,af=3k,pout=10,ant=0,region=us-15.249` |
  | sound card into the AD9850 or another FM exciter, today | `sd:3;rf:f=1.4M,mod=fm,dev=5k,af=3k,pout=-30,region=lab-coax` |

  `mod` is iq, fm, am or ssb and sets the occupied width unless `occ=` gives it; power is `eirp=`, or `pout=` with
  `ant=`, `loss=`, `atten=`.  The suffix is checked before the device opens.  Without a suffix or the setting such
  a sink has no rules: the simulated medium, and a ham rig under its licence.
- On a self-describing connector the suffix may set only `region`, `access`, `fs_dbm` and `tail`; its centre and
  power stay its own options.

`lab-coax` covers 9 kHz to 100 GHz, so a cabled AD9850 at 1.4 MHz runs under it at -20 dBm or less.

## Ruleset schema

Documented in full in `../txrules/README.md`, with the file search order.  The file is read each time an RF
session opens, so an edit applies at the next open with no rebuild.  A ruleset is a region id, `us-15.249`, `us-15.247-dts`,
`us-15.247-fhss`, `eu-srd`, `au-lipd`, `nz-gurl`, `jp-arib`, `lab-coax` or `none`, holding sub-bands:

- band edges `lo_hz` / `hi_hz`: the whole channel, centre ± occupied/2, must sit inside one;
- `max_eirp_dbm`, plus `min_bw_hz` for FCC DTS and `requires_hopping` for FHSS;
- `access`: alternatives in order of preference, each with any of `duty_max` + `duty_window_s`, `mu_max`,
  `max_burst_s`, `on_max_s` + `on_window_s`, `min_off_s` / `min_off_frac`, `lbt` with threshold and listen time,
  `requires_afa`, and a tighter `max_eirp_dbm`.

`plan()` takes the first alternative the station meets.  EN 300 328 at 2.4 GHz therefore picks `low_power` at
10 dBm EIRP or less, which has no time limits, and `non_adaptive` above that.  EU 868 picks `duty` because LBT
there needs AFA, which a fixed-channel link lacks.  `access=` on the address or `Session.tx_access` forces one.

**Values carry `verify: true`.**  They were written from the standards as last read and cite the clause in `src`.
Check each against the current text before transmitting at full power: the EN 300 220 LBT threshold, the ARIB
T108 timings and AU / NZ above all.  `lab-coax` and `none` are exact by construction.

## TX path

AudioPipe is the one queue every modem's audio goes through, so one check covers them all:

| modem | how its TX reaches the pipe | phase 1 |
|---|---|---|
| complex OFDM, `ofdm_cx` / `iq_link` | `Session.play` → pipe, I/Q session | **enforced** on `pluto:` |
| CSS | `Session.play` → pipe, audio session | gate works; no audio front end on Pluto yet |
| real-audio OFDM | same | same |
| station ID, `ident.py` | wrapped into the same `play` buffers | counted as on-air time like any burst |

Before a fresh buffer's first sample reaches the sink, the pipe asks the gate:

- **go**: the buffer goes out.  Buffers back to back form one burst.  The gate may end that burst at a buffer
  boundary when the next buffer would break the dwell limit or a window cap.
- **wait**: the pipe sends silence, keeps the buffer and asks again on the next pull.  A held queue is not counted
  as own TX, so LBT can still hear the channel.
- **refuse**: the buffer alone can never comply, for example a 5 s frame against a 4 s dwell.  It is dropped,
  `stats.tx_refused` counts it and `on_tx_refused` hooks get it.

Each hold or refusal reason is reported once per kind: printed as a `txrules:` log line and sent as a `TxRule`
event.  The plan goes out the same way at open.  `Session.tx_rules_status()` is the status-bar line: the plan,
window use, holds and refusals.

An RF sink with no region does not open.  Nor does one whose plan fails: wrong band, EIRP over the cap, LBT with no
calibrated sense.  The error says which, and over-power errors say how many dB of attenuation to add.

## Phases

1. **Built.**  Rulesets + gate + tests; pipe enforcement; `pluto:` I/Q connector: libiio 0.x via ctypes, AD936x
   setup, integer-ratio polyphase resampling, TX LO keyed only while there is signal, clear "unavailable" reasons;
   session wiring.
2. **Schedulers ask ahead.**  Mesh CSMA, `mesh_mac`, and the OFDM arq TX windows call `gate.next_allowed(dur)` and
   treat a hold as a busy channel.  Today the pipe holds the frame, which is legal but makes the modem's timers count
   the hold as airtime.  CSS ACK holds and `general.slot_s` need a rule for a hold longer than the ACK timeout.
   Built: Settings > RF / TX Rules, generated at run time from `txrules/rf_params.json`, sets region, access,
   margin and, with "Describe the TX device here", the description for sinks with no `;rf:` suffix.  Still to do:
   an I/O-panel line, and a status-bar slot for `TxRule`.
3. **Audio modems on Pluto.**  An SSB front end, analytic audio at an offset, and NBFM, so CSS and real OFDM run
   through `pluto:`.  `iq_connector.py --pluto-uri` and `gr_pluto_tx.py` stay the GNU Radio route.
4. **Hopping / AFA** for FCC FHSS and EU 868 LBT+AFA, if wanted; until then those alternatives refuse.
5. **c89 parity:** see `ne0k-c89nuklear_gui/PARITY_AUDIT.md`.

## Test plan

**Offline, built**, `python -m pytest tests/test_txrules.py tests/test_pluto.py`, about 1 s:

- selection: every example region by centre frequency; channel crossing a sub-band edge; EIRP over the cap with the
  attenuation fix; DTS 500 kHz minimum; FHSS needs hopping; EU 868 LBT needs AFA; EN 300 328 access by power; user
  JSON override and typo rejection;
- duty on a fake clock: EU h1.4 0.1 %/h lets three 1 s bursts through, then the exact release time; h1.3 1 % with an
  exact window edge; h1.5 10 %; a burst over the whole budget is refused;
- dwell and off-time: JP 4 s dwell refused, 50 ms pause; JP 128 µs alternative with its 360 s/h cap; EN 300 328 non-
  adaptive 10 ms sequence, gap ≥ sequence, MU scaled by power;
- LBT: busy channel waits with the level; the whole listen window must be clear; own TX and stale RX never read
  clear; random listen drawn once per burst; events not repeated per block;
- in the pipe: a 6 s stream cut into legal JP bursts; EU 868 duty hold then release an hour later; a buffer over
  dwell dropped with the reason; a held queue not counted as own TX; no gate = unchanged behaviour;
- Pluto against a fake libiio: address keys and errors; hw-rate choice; interp→decim round trip in odd chunk sizes;
  alias rejection > 50 dB; no libiio, no device, not an AD936x, auto with no Pluto; audio session refused; rate
  read-back mismatch, the FIR case; attributes written; source and sink share one board; RX tone decimated; TX LO
  keyed only for signal and unkeyed after `unkey`; session needs a region, refuses over-power and off-band, installs
  the gate, reports the plan, offers LBT only with `fs_dbm`.

Resampler cost on this host: decimation 0.2 s of CPU per second of RX, interpolation 0.03 s, at both 200 kS/s and
48 kS/s.  Real libiio 0.26 here loads, scans, and reports `No such device` / `Connection refused` for missing boards.

## On-air checklist

Do these in order.  Steps 1-4 need no antenna.

1. **Host.**  `python -m modemgui devices` lists `pluto` as available.  If it says `libiio not found`, install
   libiio 0.x: `apt install libiio0` / `brew install libiio` / the ADI installer on Windows, or set
   `MODEMGUI_LIBIIO`.  libiio 1.x is refused by name.  `iio_info -s` shows the board's URI.
2. **Open with no signal.**  `pluto:ip:192.168.2.1,f=915M,region=lab-coax,atten=60`, with the TX port into a
   dummy load or a 30 dB+ attenuator into a spectrum analyser or the second Pluto.  Expect the `txrules:` plan line,
   and no carrier on the analyser: the TX LO is powered down while idle.
3. **Burst keying.**  Send one complex OFDM message, `iq-send`.  On the analyser: a carrier and the OFDM band only
   for the burst, gone within about 30 ms after it.  If LO leakage stays between bursts, keying failed: stop and report.
4. **Calibrate.**
   - TX: power meter or analyser on the TX port at `atten=0`, a full-scale tone; put the reading in `pout=`.
     The default 7 dBm is the Pluto spec, and 2.4 GHz is usually lower.
   - RX: a known level from a signal generator, or the other Pluto through a known attenuator, at the RX port at
     the `gain=` you will use; the dBFS reading gives `fs_dbm = level_dBm - reading_dBFS`.  Without it, LBT
     alternatives are not offered.
   - Antenna gain into `ant=`, cable / attenuator loss into `loss=`.  The plan line then shows the EIRP the
     rules check.
5. **915 MHz, US.**  `pluto:ip:...,f=915M,region=us-15.249,atten=...`.  At the default `pout=7 ant=3` the session
   refuses below 11.2 dB attenuation and says so; check that message, then run at the attenuation it asks for or
   more.  15.249 has no time limit, so a 100 kB `iq-p2p` transfer runs ungated: compare with the cabled run.
   `us-15.247-dts` needs `occ=` of at least 500 kHz and refuses the 200 kS/s profile by design.
6. **2.4 GHz.**  `f=2440M`.  With `region=eu-srd` at 10 dBm EIRP or less, the plan says `low_power`, no limits.
   Raise EIRP above 10 and the plan must change to `non_adaptive`.  Every OFDM frame is longer than 10 ms, so each
   is refused with `over the 0.01 s limit`.  That is the correct result.
7. **Duty-cycle hold, region eu-srd, f=869.525M h1.5, cabled.**  Use the cable unless you are in the EU.  Send
   until the hold: `TX wait: duty 10 %/3600 s used up` must appear once, the analyser must go quiet, and
   `tx_rules_status()` must show 342 s used.  h1.4 at `f=868.95M` holds after 3.4 s of air.
8. **LBT, region jp-arib, f=922M, cabled, with fs_dbm set.**  Key the second Pluto, or a generator above -80 dBm,
   on 922 MHz: TX must hold with `LBT: channel busy` and the level.  Stop the interferer: TX must follow within about
   5 ms plus one block.
9. **Report back**: plan lines, analyser screenshots for 3, 7 and 8, the calibrated `pout` / `fs_dbm` per band, and
   any rule value you found wrong against the standard.  Rule fixes go in `txrules/ism_rules.json`.
