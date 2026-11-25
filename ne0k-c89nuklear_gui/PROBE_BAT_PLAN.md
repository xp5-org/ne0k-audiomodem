# c89: the Qt OFDM probe / BAT / handshake path (plan, 2026-11-22)

Goal: c89 `general.modem ofdm_only` behaves like the Qt app's `OfdmLink`: handshake first -- probe each way,
BAT exchange -- then data on the negotiated bit tables, wire-compatible with a Qt node.  Every piece below is
ported from the Qt code named next to it, not designed fresh.

## What the Qt app does -- reference

`modemgui/engine/ofdm_link.py` `OfdmLink._handshake` + `audiotestserver/tests/OFDM/ofdm_handshake.py`:

- Role: `ofdm.role` auto = initiator when node_id < peer_id.  Every link type -- half, oneway, stream, full, arq,
  bcast -- handshakes first; only the mesh preset skips it.
- Geometry: `hs_cfg` = HS_BAND -- n_fft 1024, cp 0.25, pilot 8, probe 5 s, meas 32, margin 9 dB, max 2 bits,
  estimator mean, isi_derate 0 -- overridden by the OFDM page -- `apply_phy`: n_fft, cp_ratio, pilot_spacing,
  probe_duration_s, probe_meas_syms, snr_margin_db, max_bits_per_bin, snr_estimator, isi_derate -- and the band --
  freq_lo/hi, snapped to carriers by ofdmgrid.  Probe, messages and data all use it; messages use n_fft 1024,
  HS_MSG_NFFT, with the same band / cp.
- Protocol -- HandshakeSM; C port `OFDM/c/ofdm_hs.c`: I PROBE, R PROBE + BAT_REPORT, I BAT_ACK(proof), R GO(proof),
  skip_fin.  wait_probe_s >= 20, wait_msg_s >= 20 (+10 responder), hs_retries, hs_timeout_s, poll_s.
- BAT on the wire: allocate -> `bat_fit_wire` -- coarsen while 90 % of capacity survives, 128 B budget -- ->
  3-bit codes (`bat_to_bytes`) -> `bat_rle_pack`, grouped 0x48 / run-length 0x52 / raw 0x00, in BAT_REPORT /
  BAT_ACK bodies; proof CRCs over the RAW bytes.  The C SM carries raw bodies: the binding packs / unpacks.
- Probe RX (`try_decode_probe`): threshold 0.25, min_syms 12 -- r_wait_ack: 60 % of a full probe -- reject a run
  that reaches the capture end, still playing, or has no active carrier (a message lead-in).
- Messages: `pack_msg` [type][proof u16][crc16(body) u16][body] on RobustLink -- ecc 10, n_lead 22, acq strong,
  track resync, mrc white, fec rs.  TX G: always-robust types G=1, own table known -> `fast_groups_for`, else
  `bootstrap_groups` -- step 2, geometry-capped.  RX tries the whole ladder (1, 2, 4, 8) at each lock.
- TX level: probe peak = amplitude; messages / data RMS-matched to the probe -- `scale_hs_tx`, clamp 0.9.
- Data: `make_data_audio` -- AdaptiveModulator on the BAT, hs_data_cfg chunk_bytes -- carrying `pack_frame`:
  [src<<4|dst][seq][ack][len][crc16 u16][data] (6-byte header).  c89's ofdm_dx frame is the OLD 5-byte one,
  no address byte, so c89 OFDM data does not decode on a Qt node today.

## Steps

1. **BAT wire codec** (`hs_wire.c`): bat_to_bytes / bytes_to_bat, bat_coarsen, bat_group_for, bat_fit_wire,
   bat_rle_pack / unpack.  Check: byte-identical to Python on random and measured-shape tables.
2. **Probe**: build + estimate + allocate through `ofdm_probe.c`, already graded against Python by
   `regression/ofdm_probe_regress.py`, with try_decode_probe's acceptance rules, giving the same BAT bytes as
   Python on the same capture.
3. **Messages** (`hs_msg.c`): RobustLink strong-acq TX at the Qt G rule, RX over the ladder.  RX is a batch
   port of try_decode_msg / RobustLink.decode on a capture, as Qt's _attempt_rx calls it, not an rl_live
   extension: rl_live is the streaming wide-acq one-way receiver and stays as it is.  Check: Python decodes C
   messages and C decodes Python's.
4. **Handshake driver** in main.c on `ofdm_hs` -- roles, waits, hold_off, carrier wait before TX, RX muted during
   own TX.  Check: c89<->c89 and c89<->Python HandshakeSM over loop:/file:.
5. **Data plane**: Qt link frame (6-byte header) on ofdm_mod / ofdm_dem with the negotiated BATs, link type
   oneway first, then half, windows + ACK/retries.  Check against a headless Qt node.

Open: c89 is fixed at 48 kHz; Qt RX also trials 44.1 kHz, HS_RATES.  Band renegotiation, MSG_BAND, is off by
default in Qt and not in the C SM; left out.

## Progress

- 2026-11-22 step 1 DONE: `hs_wire.c`, `regress/hs_wire_regress.py` -- 112 tables -- random, run-shaped,
  all-off / all-on, 1-2047 carriers, legacy 0x47 and malformed blobs: to_bytes, coarsen (g 2-128 and auto),
  fit_wire, rle pack / unpack, bytes_to_bat all byte-identical to Python.
- 2026-11-22 step 2 DONE: `hs_probe.c`, `regress/hs_probe_regress.py` -- 4 geometries (HS_BAND, 1024/0.5
  400-9000, 4096/0.375 400-9000, 2048/0.25 200-2700) x SNR 30..-5 dB x reverb x complete / cut mid-probe:
  TX waveform identical (< 1e-11), and try_decode_probe's found / not-found, symbol count, start, median SNR
  and BAT bytes identical, 44/44.  Found on the way: `ofdm_probe_estimate` returns -1 if H_re / H_im /
  snr_lin / snr_db is NULL, although ofdm_probe.h says they may be NULL -- header comment wrong; not changed.
- 2026-11-22 step 3 DONE: `hs_msg.c`, `regress/hs_msg_regress.py` -- 5 geometries -- HS_BAND, 400-9000 at cp
  0.5 / 0.375, ham 200-2700, cp 0.125 600-3000 where the geometry cap bites: pack / unpack 300 -- corrupt,
  truncated, unknown types -- geometry_step_cap + bootstrap_groups + fast_groups_for / make_msg_audio's G 385,
  TX waveform 100 (G 1/2/4/8, body 0-128 B, < 1e-9), RX 360 captures -- Python TX and C TX, SNR 20..-9 dB,
  reverb: C and Python try_decode_msg agree on every one -- 172 decode, 188 miss -- same lock start and G.
  C ofdm_hs_unpack_msg accepts types 1-6 only; hs_msg's unpack takes 1-12 like Python's _MSG_NAMES.
- 2026-11-22 step 4 DONE: `hs_link.c` -- non-blocking port of OfdmLink._handshake / _send_hs / _play+keyup /
  _attempt_rx on ofdm_hs, BAT bodies RLE-packed around the raw C SM, built with -DOFDM_HS_BAT_MAX=1544 -- and main.c:
  ofdm_only handshakes at POWER ON / RESTART, the receive stream is fed with our TX window muted, OFDM SENDs are
  refused and the data receiver is not fed until up, INFO ofdm.link.*.  `regress/hs_link_regress.py` -- virtual
  time, shared simulated room, the Qt loop transcribed onto the reference HandshakeSM + DSP: C-C, C-Qt and Qt-C,
  laptop page (400-9000 cp 0.5), 4096 / 0.375 page, 241 B tables, no key-up tone, a lost responder turn, both
  role assignments, a lost BAT_ACK, plus Qt-Qt references: 12/12 up with crossed tables equal, and every mixed
  run finishes at the same second as its Qt-Qt reference -- 32 s clean, 79 s lost turn, 95 s lost BAT_ACK.  Real time: two
  headless c89 processes over a cmd: pipe relay came up in 38 s and then passed an (old-format) data frame each way.
  The single-node --selftest-live loop skips the handshake, no peer; its CSS case fails on the build before this
  step too, not this change.
- Decode cost: like Qt, every poll_s (0.5 s) decodes the whole capture since `listen` (up to 60 s).  Lost BAT_ACK
  run: the waiting C node spent 22 s of decode CPU over the 95 s handshake -- the Qt reference node 20 s, with its
  C scan backend.
- 2026-11-22 step 5 DONE (half + oneway): `ql_frame.c` -- Qt link frame codec on ofdm_mod / ofdm_sync / ofdm_dem / RS,
  `regress/ql_frame_regress.py`: pack / unpack 400, waveform vs make_data_audio 120 (< 1e-9), decode_samples +
  _frame_from on 275 channel captures -- same stats count, chunks, frame start, EVM and frame, 167 decoded / 108 missed
  by both -- and the data plane in `hs_link.c` -- Qt _finish_up, _windows / _tx_window / _rx_window / _next_frame /
  _on_frame / _maybe_msg, _send_oneway / _listen / _oneway_rx, _defer_for_air -- main.c SEND -> hsl_send, delivery ->
  udp_deliver, SENDWAIT waits for the ACK.  `regress/hs_link_regress.py` grew the Qt data plane transcribed onto
  QtNode: half C-C / C-Qt / Qt-C / Qt-Qt, half with a lost DATA window and a lost ACK window, retry path, oneway
  initiator-sends and sender=both, laptop page, 4096 / 0.375 page: 16/16 delivered, and every mixed run matches its Qt-Qt
  reference to the second and the frame / retry count; the 12 handshake scenarios still pass.  Real time --
  `regress/hs_link_live.py`, two headless c89 over the relay: half, oneway, oneway/both all delivered.
  The real-time rig needed 4 KB pipes (hs_air2.py --copy): c89's cmd: TX is unpaced, so `cat > fifo` put ~2.2 s of pipe
  buffer between a node and the air, which pushed every half-duplex burst out of the peer's receive window -- a sound card
  is paced by the device; this is a rig artefact, not a link change.
  Found in Qt: _capacity ignored the key-up lead, fixed in both apps 2026-11-24, see PARITY_AUDIT.md 1i.  Not ported: stream / full / arq /
  bcast data planes, the half-duplex ID window slot, _is_ident, the carrier schedule.
- Station ID on link traffic, after step 5: DONE 2026-11-22.  The play callback's ident flag follows Qt's
  session.play(audio, ident); main.c wraps it.  Regress checks the flags -- never on a handshake burst; on every oneway
  frame; none in half -- 27/27 PASS.  Qt finding: with ham ID on, timer 2 fires mid-handshake and kills it, PARITY_AUDIT.md.
  Fixed in Qt and c89: the ID is no longer owed after every burst; each node sends a start ID before its first
  handshake burst and IDs again only near the id_interval_s mark -- tests in both, live PASS oneway + half; PARITY_AUDIT.md.
