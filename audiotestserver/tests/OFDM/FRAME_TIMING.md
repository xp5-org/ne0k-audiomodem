# Frames sized in time, not bytes (design, 2026-11-22)

Status: DESIGN.  Built so far, c89 only: `ofdm.frame_ms` sizing each direction's chunk from the agreed tables by the
3.2 rule with frame_min_bytes and frame_max_ms, on every link type, again at every table change: stream, half,
oneway and arq; the 3.3 header on half, oneway and arq, `qlf_pack2` in `ne0k-c89nuklear_gui/ql_frame.c`, the ACK
still in it until 3.5; full duplex and bcast keep their frames, a full chunk packing as many as fit; an arq link with
a carrier schedule or tx_window_chunks sizes its chunks once, at most 256 B; the complex link, `iq_link.c`, each
table's frames.  The half re-probe of 3.7a, decision 1 below, is built in c89 behind `ofdm.half_reprobe`.  What is
left is in that GUI's PARITY_AUDIT.md section 11.  The user put c89 first, then Qt, the Python modem, ofdm_dos and the I/Q engine.

**Design gap, raised 2026-11-30.**  The modem was meant to have one setting for the frame or window LENGTH IN
TIME -- say 4 ms on a fast I/Q link, 1 s on audio -- with the bytes per frame scaled to the link rate the BAT
gives, section 3.2 `frame_ms`.  Neither app has it.  Both still size frames in bytes, `ofdm.chunk_bytes`, so
a user who wants throughput has to work out a byte count per channel by hand, and the default is wrong for
every good channel.  Measured on the c89 GUI through the GNU Radio PlutoSDR bridge,
`prereqs/gnuradio/gr_pluto_bridge.py`, NBFM 10 kHz deviation, 300-3400 Hz, stream link, 4096 B sent, BAT
56 of 57 carriers at 51 dB SNR, bytes that reached the receiver in the 5 s after its first byte:

| chunk_bytes | max_bits_per_bin | kbit/s |
|---|---|---|
| 32, default | 2, default | 0.92 |
| 255, the u8 cap | 2 | 2.85 |
| 255 | 6 | 5.30 |

The testlists `pluto-bridge-sim` and `pluto-bridge-air` set 255 and 6 as the stopgap.  What closes the gap is
phase 1 of section 4 with the 3.2 rule: `frame_ms` / `frame_max_ms` / `frame_min_bytes` per profile, bytes
derived at both ends from the table after the BAT exchange, the `len u8` and 255 B window caps gone, in Qt,
c89 and the I/Q engine together.  A time below one symbol rounds up to whole symbols: 4 ms is a fraction of an
audio n_fft 1024 symbol, 26.7 ms, so short frame times are for the I/Q and wide SDR profiles.

## 1. The problem

Every OFDM data frame is a fixed number of payload BYTES -- `ofdm.chunk_bytes`, Qt default 32; I/Q
`IqConfig.chunk_bytes` 2040 -- and every frame pays a fixed cost in TIME and in symbols:

| per-frame cost -- audio, n_fft 1024 / cp 0.25, 26.7 ms symbols | size |
|---|---|
| Schmidl-Cox preamble | 1 symbol, 1280 samples |
| CE symbol | 1 symbol |
| inter-frame gap, gapped modes | 20 ms before + 20 ms after |
| RS parity: `_interleave_geometry` sizes it so ONE lost symbol is correctable | ~2 symbols' worth of bytes, whatever the frame length |
| seq | 2 B |
| link header `[addr][seq][ack][len u8][crc16]` | 6 B |

A 32 B frame at 6 bits/carrier is 34 B of message in 7 RS codewords = 147 B on the wire, 77% parity,
3 data symbols, plus SC + CE.  Measured with the real modulator -- 48 kHz, 400-4000 Hz, flat table:

| bits/carrier, PHY rate | 32 B | 255 B | 1024 B | 4096 B |
|---|---|---|---|---|
| 2 (5.0 kbit/s) | 0.9 kbit/s | 3.2 | 4.2 | 4.5 |
| 4 (10.1 kbit/s) | 1.1 | 4.9 | 7.7 | 8.7 |
| 6 (15.1 kbit/s) | 1.3 (8%) | 6.0 | 11.1 | 13.0 |

The better the channel, the worse the efficiency: a byte-sized frame shrinks to a few symbols and the
fixed costs dominate.  The I/Q help text shows the same curve one level up (141 / 357 kbit/s at 256 /
4080 B, 64-QAM, 200 kS/s).  At tens of Mbit/s on a wide SDR channel, 2040 B is ~0.5 ms of payload.

Byte caps stacked on top, Qt and c89 alike:
- `len u8` in the link header: frame data <= 255 B (`ofdm_link.py:266`).
- half: window capacity = `min(255, n*chunk - 6)` (`ofdm_link.py:933`, `hs_link.c:775`): 255 B per
  window however fast the channel, ~200 bit/s each way at window_s 5.
- oneway / arq / plain full: 249 B per frame (`ofdm_link.py:787`, `hs_link.c:776`).
- mesh `MESH_CHUNK` 48 B, one frame per payload.

The opposite end has the opposite problem.  RobustLink -- repetition BPSK, the one-way mode for distance
runs ~30-90 bit/s with a fixed 32 B payload: one frame is 3-9 s on the air, longer than the channel
stays put when someone walks through the room, and one lost frame costs a whole re-send.  Fixed byte
overheads -- seq, header, 16 B parity -- are seconds of air there.

So the range to cover is ~30 bit/s -- audio, RobustLink -- to tens of Mbit/s (I/Q on a wide SDR): six
orders of magnitude.  No byte count fits both ends; a time does, within each PHY.

## 2. What ADSL2 does -- the model

G.992.3 runs a fixed DMT symbol clock -- 4 kHz data symbols, a superframe of 68 data symbols + 1 sync
symbol = 17 ms.  Nothing in the framing is a configured byte count:
- The bit table gives L bits per symbol.  The framing parameters -- bytes per mux frame, RS codeword
  length N and parity R, symbols per codeword S, interleaver depth D -- are DERIVED from L at
  initialisation to meet limits stated in time and symbols: maximum delay (ms), minimum impulse noise
  protection INP, symbols, and min / max net rate.
- So a faster line carries more bytes per symbol and per codeword in the same time, and the overhead
  fraction and the delay stay put.  Online reconfiguration -- bit swap, SRA -- changes L and the framing
  follows.
- No preamble per frame: one acquisition at training, a sync symbol every superframe keeps the timebase,
  and frame boundaries are known by symbol count.
- Retransmission -- G.998.4, G.inp -- resends data transmission units of a fixed size in codewords and
  therefore in time; a lost unit is a known slot, not a re-acquisition.

We copy the principle, not the numbers: frame = a time / symbol count; bytes = what the agreed table
puts in it.  We cannot copy "no preamble" everywhere: audio bursts start and stop -- half windows, mesh
slots, acoustic re-acquisition -- so we keep a preamble per BURST and make it optional per frame.

## 3. Design

### 3.1 Four units, today one

`chunk_bytes` currently is the FEC block, the retransmission unit, the acquisition unit and, in half
mode, the window payload.  Split them:

| unit | sized by | today |
|---|---|---|
| RS codeword | RS(255): k <= 255 - parity; depth from bytes per symbol, unchanged rule | same |
| FRAME -- retransmission unit: seq + CRC, resent whole | `frame_ms` -> symbols, bytes derived from the table | chunk_bytes |
| BURST -- one preamble + CE, then frames back to back | the mode: a half window, a mesh slot, a stream; resync every `sync_ms` | one burst per frame (SC + CE each) |
| MESSAGE, one `send` | any length: u32 length + CRC-32, spans frames and windows | 255 B cap in half / arq / oneway |

### 3.2 Frame length rule

Configured in time, per profile:
- `frame_ms`: target airtime of a frame's DATA symbols.
- `frame_min_bytes`: the floor, header + CRC must stay a small fraction; a slow table lengthens the
  frame up to...
- `frame_max_ms`: the ceiling, the channel's coherence time / the loss we accept, one lost frame =
  this much air to resend.

Derivation, at both ends from what both already hold after the BAT exchange, no new message:

    N_sym  = clamp(round(frame_ms / T_sym), N(frame_min_bytes), round(frame_max_ms / T_sym))
    bytes  = largest message whose RS-interleaved wire length fits N_sym * bits_per_sym
    payload = bytes - frame header

per direction -- each direction has its own table, so its own byte count, same time.  The result is part
of a table GENERATION -- table, N_sym, bytes: a table change during the link makes a new generation and
re-derives the bytes; N_sym normally stays, so the frame TIME and every timer built on it stay valid.
Changing the table mid-transmission without dropping the link is section 3.7.

What 1 s buys on audio -- same modulator, frame = N data symbols + SC + CE, gapless:

| bits/carrier | 250 ms | 500 ms | 1000 ms | 2000 ms |
|---|---|---|---|---|
| 1 | 40 B, 43% | 124 B, 71% | 284 B, 85% | 577 B, 89% |
| 2 | 100 B, 54% | 268 B, 76% | 586 B, 87% | 1173 B, 91% |
| 4 | 218 B, 59% | 553 B, 79% | 1188 B, 89% | 2348 B, 91% |
| 6 | 334 B, 60% | 838 B, 79% | 1774 B, 88% | 3523 B, 91% |

% of the gross PHY rate. The efficiency is now set by the frame TIME, flat across rates, as in ADSL.
What decides it is symbols per frame, ~38 for ~88%, so the profile default is a symbol count's worth of
ms for that PHY: ~1 s for audio n_fft 1024, ~60 ms for the I/Q `iq` profile, 1.6 ms symbols, well under
1 ms on a 20 MHz SDR channel.  Proposed defaults are in section 5.

At the slow end: RobustLink at ~45 bit/s with frame_ms 2000 carries ~11 B; with `frame_min_bytes` 16 the
frame grows to ~3 s.  If even `frame_max_ms` cannot hold the floor, the floor loses, the frame is
`frame_max_ms`, and the log says so.

### 3.3 Frame format

    frame = [gen][seq][offset varint][flags + len varint][payload][crc]     inside the RS-coded body

- `gen`: 4-bit table generation (3.7), so a frame says which table it was sent at.
- `seq`: 16 bits -- the in-flight window, below, is far smaller -- one per direction.
- `offset`: where the payload sits in the message, so a resend can be re-packed at a different table (3.7).
- `len` as a varint -- 1 B up to 127, 2 B up to 16383; a full frame needs no len: flag bit "full".
  Replaces `len u8` and the 255 B caps.
- `addr` only on a shared medium -- mesh, hub, conference line; p2p links omit it, flag.
- CRC-16 per frame, catches an RS miscorrection, CRC-32 per message.
- `ack` leaves the data frame header: acknowledgement is the status message (3.5), sent once per round,
  not a byte in every frame.  Full-duplex continuous modes (ec / fdd) may still piggy-back it.

Header = 4-6 B, was 6 + 2 seq + the 255 cap.  At 11 B frames that is still ~30%, which is why the slow
end has `frame_min_bytes`.

### 3.4 Bursts and resync

- Gapped modes keep a preamble per frame for now, phase 1: simplest, and any frame decodes alone.
- Phase 4: a burst = one SC + CE, then frames back to back, a SYNC symbol every `sync_ms`, today
  `sync_period` symbols, re-anchoring timing and the channel estimate, frame boundaries by symbol count.
  A frame lost in the middle of a burst then costs only its own symbols: the receiver knows where the
  next one starts.  A receiver that lost lock re-acquires at the next SYNC -- a re-acquisition preamble
  every `sync_ms` in continuous modes: stream, bcast, ec, fdd.
- `sync_ms` is the coherence knob in time -- acoustic: people moving; HF: 0.5 Hz fades -- not a symbol
  count that means 0.85 s at n_fft 1024 and 50 ms on I/Q.

### 3.5 Recovery -- designed for the slow audio link

On half-duplex audio a turnaround costs seconds -- guard, preamble, maybe a station ID -- and at 50 bit/s
each byte is 160 ms.  So: few rounds, each carrying as much as it can, and nothing that has to be resent
twice.

1. ONE selective-repeat ARQ for every mode, in ROUNDS.  A round = what the sender can put on the air
   before it must listen: a half window, an arq reservation, today's RSV / STA with tx_window_chunks, a
   mesh slot, or, full duplex, a sliding window sized from the RTD.  The receiver answers each round with
   one STATUS: a bitmap of that round's frames.  The bitmap scales with the round's frame count, which is
   now fixed in time: a 3-frame slow round needs 3 bits, a fast one a few hundred.
   Merges OfdmLink's per-window stop-and-wait -- u8 seq, one frame in flight -- arq stop-and-wait, RSV/STA
   and IqLink's POLL/STAT into one mechanism.
2. The STATUS carries a table update when frames were lost or needed erasures -- already in IqLink:
   per-carrier quality, only lowers bits.  Bytes per frame drop, frame time does not.  Repeated loss at
   the floor -> re-probe.
3. Outer erasure protection per round, configured in time, ADSL's INP idea: `inp_ms` = the fade /
   impulse a round must survive without a turnaround -> P = ceil(inp_ms / frame_ms) parity frames per
   round -- RS over the round's frames, column-wise.  Off by default for fast links, a resend is cheap,
   on for slow half-duplex audio, a lost frame costs a whole extra window pair.
4. Control frames -- STATUS, RSV, ... -- at the base table and fixed in TIME (`ctl_ms`), never stretched to
   the data frame: the I/Q lesson -- a 2040 B control frame on iq-hf lost 6 of 8 POLLs; ctl_chunk_bytes 512
   fixed it.  Optional time diversity -- `ctl_repeat_s`, as I/Q -- on fading channels.
5. Timers from times, not constants: STATUS wait = measured RTD + round airtime; retry backoff from the
   RTD -- IqLink already measures it; OfdmLink should too.  `ack_wait_s` 8 becomes a floor only.
6. Resume, not restart: a message is -- message id, offset.  The receiver keeps the frames it holds across
   a lost link and a re-handshake; the sender resumes from the receiver's first STATUS.  At 50 bit/s
   restarting a 2 kB message after a drop is 5 minutes of air.
7. In-order delivery with a bounded hold: deliver bytes as soon as they are contiguous, stream already
   does, so a hole costs latency, not data.

### 3.7 Changing the table without dropping the link -- P2P requirement

Carriers drop out mid-link -- a notch moves, a tone appears, someone walks between the laptops.  P2P OFDM
must adapt to that and keep the link up.

What existed before 2026-11-22:
- Audio `OfdmLink` (Qt) and c89 `hs_link`: no change after the BAT exchange.  The table was fixed for the
  life of the link.  When a carrier died, frames failed until retries ran out and the payload failed; the
  link only came back through a new handshake -- a probe + BAT round, ~30-60 s on audio.

BUILT 2026-11-22, link type half, ahead of the frame-size phases -- Qt ofdm_link.py + engine/linktable.py,
c89 hs_link.c + ql_frame.c, per-carrier figures from ofdm_dem_set_quality in libofdm / the Python demod:
items 1, 2, 4 -- bytes per frame are still chunk_bytes, so only the window capacity moves -- 5 partly, 9 as it
was, half never drops the link.  Where it differs from the design below, and why:
- Item 1, when to grade: on a decoded frame with < 50 % RS headroom, or on TWO failed windows in a row
  taking the better figure per carrier.  One failed window can be a collision or a noise burst, and a
  carrier graded out never comes back without a re-probe -- first live run: a collision graded 16 good
  carriers out.
- Items 2 / 7, the update's carrier: a TBL1 control frame, the data of an ACK-type frame (as RSV1 / STA1),
  at the sender's own TX table: the other direction, which a dropout at this end does not touch.  A
  handshake-modem message was tried first: ~2.9 s of RobustLink plus the 2 s key-up lead does not fit a 5 s
  window's 3 s.  No control table on live carriers yet.
- Item 3, marking: no gen in the frame, that is the frame-format phase.  The receiver keeps every table it
  sent and has not seen in use (up to 3) as decode candidates, newest first, then the current one; the
  first frame that decodes at a candidate is the switch.  Unambiguous, a wrong table cannot pass RS + CRC.
  Only a frame at the CURRENT table proves the peer did not switch; an undecodable window proves nothing,
  so no candidate is dropped on one.  The sender takes any update with a newer generation -- serial, mod
  256 -- and does not check which table it names.  Found by the c89 <-> Qt dropout test: the first version
  dropped an update after 4 undecodable windows while the peer HAD switched, graded a new one against the
  old table, and the peer refused it, it named a table the peer no longer sent at: the ends stayed apart.
- Carrier sense: with noise over ofdm.carrier_db, every half-window DATA frame defers up to 40 s,
  _defer_for_air, and the windows fall behind real time; frames are then processed late.  Pre-existing,
  both apps; not table work, but it breaks the table exchange too, seen in the dropout test.  FIXED
  2026-11-23: carrier sense follows the room floor, ofdm.carrier_margin_db, ne0k-c89nuklear_gui/PARITY_AUDIT.md 1d.
- Item 6: payloads are not byte-range re-packed; a payload in flight that no longer fits the window is split
  and its rest goes in the next frame, the peer delivers two pieces.
- Item 5: no erasure decoding of the carriers about to be zeroed, RS corrects them as unknown errors.
- Item 8, re-probe to bring carriers back, is not built: a carrier graded out stays out for the link's life.
- Acquisition: a strong in-band tone -- a loop test with 6 bin-centred tones, each ~ the whole frame's level
  stops the Schmidl-Cox search finding frames at all, so there is nothing to grade; the tone guard /
  exciser is acquisition work, not table work.
Tests: Qt tests/test_table_adapt.py -- tracker rules; live: 6 carriers jammed mid-link on a loop bus, graded
out, message delivered, same link objects -- c89 regress/qt_interop_live.py jam=IMPAIR_SPEC (c89 <-> Qt).

- I/Q `IqLink`: does it.  The STAT answering a POLL carries a table graded by the receiver from the
  frames it demodulated -- per-carrier decision distance and |H|; only lowers bits, a dead carrier -> 0.
  The sender switches; the receiver tries its newest table first and keeps the older ones, no agreed
  switch instant; frames carry nothing that names their table, the receiver finds it by trying.  Zeroed
  carriers come back only by a re-probe, asked for in the STAT, without dropping the link.  GMD erasure
  decoding rides out a dead carrier until the new table lands.

Design -- ADSL2 online reconfiguration, adapted; ADSL's bit swap is receiver-initiated and takes effect at
a superframe boundary the transmitter marks by inverting the sync symbol:

1. The RECEIVER decides.  It measures every frame it demodulates -- per-carrier quality, pilot SNR,
   erasure positions -- and builds the next table for the peer's TX: drop dead carriers to 0, lower noisy
   ones, never raise, IqLink's rule.  Raising only after a re-probe.
2. The update rides the next STATUS -- half: end of window; arq: end of round; full duplex: at once, in the
   reverse stream.  It carries the new generation number and the table, at the base / control table.
   One-way modes have no back channel: the receiver can only erase, item 5; the sender cannot adapt.
3. The switch is MARKED, not guessed: every frame carries `gen` (3.3).  The sender switches at the next
   frame boundary after the update, and the frame says which generation it is.  The receiver keeps the
   last two generations plus the base, decodes `gen` first and picks the table, no trial decoding.  Where
   `gen` sits: in a short header at the base table in front of the data symbols, decodable before the
   table is known, or in the CE / SYNC symbol pattern, one of 16 known sequences, so it costs nothing in
   the data.  A lost update costs nothing: the sender keeps the old generation, the next STATUS repeats it.
4. Frame TIME is kept; bytes change.  A generation re-derives bytes per frame from the same N_sym, so the
   round schedule, window capacity in frames, timers and the STATUS bitmap size do not move.  Only if the
   new table cannot hold `frame_min_bytes` in N_sym does N_sym grow, up to `frame_max_ms`, and that is
   part of the generation, so still unambiguous.
5. Until the switch: erasures.  The receiver knows which carriers it is about to zero, so it marks those
   carriers' bytes as erasures in RS decoding -- 2x the correction of unknown errors; GMD in ofdm_cxdem
   already.  With the parity sized for one lost symbol, a few dead carriers out of 46-67 decode as
   erasures, so the frames in flight at the old table usually survive.  `inp_ms` parity covers the rest.
6. Resends are re-packed, not replayed.  A frame lost at the old generation held more bytes than a frame
   at the new one, so ARQ resends by BYTE RANGE, the frame's `offset` + len, not by frame identity: the
   sender keeps the message, the STATUS says which frames, hence which ranges, are missing, and the
   ranges go out in new frames at the current generation.  This is what makes any table change safe in
   the middle of a message.
7. Control stays reachable.  STATUS and updates go at the control table.  It must not use a carrier the
   data plane has just zeroed: the control table is "base bits on the carriers still alive" and changes
   with the generation, the update names it, so one dead carrier cannot take control with it.
8. Re-adding carriers and big changes: a re-probe inside the link -- a probe burst in the sender's own
   window or round, graded by the receiver, the new table as a normal update.  The link stays up and data
   resumes at the new generation.  Triggered by the receiver -- too many carriers at 0, or `reprobe_s`.
9. The link is dropped only by TIME: no frame and no control decoded for `link_loss_s`.  Never because a
   table went bad.  Then the keeper re-handshakes, and resume, 3.5 item 6, carries the message across.

Both directions have their own generations and change independently.

#### 3.7a Full duplex, and coming back up -- design 2026-11-23; A and B built in Qt 2026-11-23, B2 full duplex only; c89: all of it, 2026-11-23

Status of A -- Qt ofdm_link.py + engine/linktable.py, uncommitted; c89 ported with its full-duplex plane 2026-11-23, PARITY_AUDIT 1e:
- fdd works: tests/test_table_adapt.py jam test [full-fdd] passes -- carriers graded out, TBL1 in B's stream, A re-paces,
  same link; test_band_cutout.py [full-fdd] steps down 26/31 -> 13/6 bits under the rolling cutout, no second
  BAT exchange, delivered in every third.
- One rule added to the grading: in a stream a lost chunk is often never found by the frame search, so it leaves no
  failed candidate to grade, and the chunks that do decode can look clean, a 6-tone jam cost 7 chunks in 8 at
  100 % RS headroom on the rest.  Chunks lost, by the chunk counter, in two polls in a row now count as trouble,
  graded on the decoded chunks pooled: only carriers under their own floor go down.  RxTableTracker.observe(lost=).
- ec: 200-2700 Hz ec has 46 data carriers, TBL1 = 9 + 18 = 27 B, a chunk carries 26 B, A.3 said "up to 45".
  Decided 2026-11-23: split it.  A TBL1 that does not fit one chunk goes as TBF1 pieces in consecutive filler
  chunks: "TBF1", gen, index << 4 | count, max 15, then the next piece; the receiver joins them by generation and
  reads the result as a TBL1, its crc16 covers the whole.  A TBL1 that fits goes whole, so half and fdd are
  unchanged on the wire; a peer without TBF1 ignores the pieces, old seq.  ec jam test passes; ec steps down under
  the band cutout -- 88 -> 22/43 bits, 10 generations, no second BAT exchange.
- REGRESSION without B, ec: under the rolling cutout a>b delivered NOTHING for ~80 s, it delivered in every third
  with the fixed table.  Carriers graded out while the cutout crossed the lower and middle thirds never come
  back, so when it reaches the upper third it covers most of what is left.  fdd lost capacity the same way,
  B->A 31 -> 6 bits/symbol in one run, without stalling.  A is not safe to ship before B. -- Fixed by B, below.

Status of B -- Qt, same files, uncommitted; c89 hs_link.c has B1 and the two ramp keys for half, its only link type with a
data plane: A and B2 have no full-duplex plane to ride on there; interop step up PASS both ways, PARITY_AUDIT 1c:
- B1, step up from the data, in RxTableTracker for half and full; B2 (re-probe, PRQ1) in full duplex only, decision
  1 still open for half.  Ramp-rate keys, all in both directions' receiver, the end that grades: `ofdm.table_fall_s`
  0 -- least time since the last change before a step down; 0 = at once, as A -- `ofdm.table_rise_s` 10 -- the same for
  a step up from the data: one level per carrier per step, so this sets the climb rate -- `ofdm.reprobe_s` 60,
  `ofdm.reprobe_off_s` 15 -- IqLink's reprobe_s / 4, as its own key: while a carrier the last probe loaded is at 0 --
  `ofdm.reprobe_bits` 6 -- the probe's slew limit: a carrier the probe brings back starts at most here and climbs by
  the step up; 6 = the probe's own level, IqLink.
- Decision 2 taken as IqLink, no ceiling at the handshake table: the cap is max_bits_per_bin.  fdd B->A ended at 38
  bits against 31 from the handshake, carriers the handshake had at 1 went to 2.
- PRQ1 = "PRQ1", id, crc16 (7 B), in a filler chunk.  The sender plays one probe per id, between two chunks -- the
  chunk counter does not move, so nothing counts as lost; the asker holds its resend timers for the probe's length
  plus a round trip, the peer's ACKs pause.  A request whose probe is not heard within probe + 2 RTO + 2 polls
  + 2 s is sent again under a NEW id, up to 3 times -- first fdd run: the probe went out under the cutout that had
  zeroed the carriers, could not be graded, and the repeat under the same id was ignored.
- A step up is graded only when nothing is out for the peer's TX and no probe is asked for.
- Measured, tests/test_band_cutout.py: ec 88/88 -> down -> 88/92 and 88/86 after the cutout, delivers in every third, the
  A regression is gone; fdd 26/31 -> 12/12 -> 28/38.  half: 88 -> 58/44 and 58/52 at the end in two runs -- B1 only; carriers at 0 stay off:
  strict xfail.


Measured first -- Qt tests/test_band_cutout.py, 2026-11-23: a cutout a third of the band wide, 40 dB deep,
rolling 620 -> 2280 -> 620 Hz over 120 s with static under it, on a running link.  All three modes keep the
link, no second BAT exchange, and deliver in every third.  half: the table steps down (88 -> ~45 bits) and
stays down after the cutout has gone.  full fdd / ec: the table never changes, the tracker and TBL1 are half
only; EVM goes from ~3 % to 20-150 % under the cut and the sliding-window ARQ resends what breaks, fdd lost
56 chunks one way.  So two things are missing: the step down in full duplex, and the way back up in every
mode.  Both follow what Qt already does: half's table change, above, for the step down, IqLink's two rules
for the way back up.  The frame-format phase -- a marked `gen`, 3.7 item 3 -- is still later; until then the
receiver tries candidate tables, as half does today.

**A. Step down in full duplex, fdd and ec: half's mechanism, carried in the stream.**
1. Grading: the same `RxTableTracker`, fed by `frame_quality` from every decode the stream listener --
   `_ec_listen`, shared by fdd and ec -- already makes each `stream_poll_s`.  Trouble = a decoded chunk with
   < 50 % RS headroom, or chunks found but none decoded in two polls in a row, half's "two failed windows".
2. The update: TBL1 unchanged on the wire, as the data of a filler chunk -- seq = last sent, ack = next
   wanted -- in our own stream, at our TX table, sent at the next chunk and repeated up to TABLE_SENDS times
   one RTO apart until a chunk at the new table decodes.  `_on_frame_ec` must parse TBL1 BEFORE its
   "old seq = a resend, drop it" check, since a filler carries the last seq.
3. Size: TBL1 is 9 B + 3 bits per data carrier; a chunk carries chunk_bytes - HDR = 26 B, so up to 45
   carriers.  200-2700 Hz ec (44) and both fdd halves fit.  A table that does not fit gets half's rule,
   log "table change off for this link"; fragmenting it would be a wire change.
4. The switch: the sender takes the update at the next chunk it builds, at most one chunk is already queued
   at the old table.  The receiver decodes each poll at the newest candidate first, then the current one;
   the first chunk that decodes at a candidate confirms it.  While a candidate is pending each poll costs
   two decodes -- CPU: see PARITY_AUDIT 1d, in-process 3-node tests are GIL-bound.
5. What moves with the table: a chunk's payload stays chunk_bytes - HDR, so the window, seq space and ARQ
   do not change.  Its AIRTIME changes, so `n_one` / `phy_bps` in `_ec_tx`, the peer-chunk length the
   listener sizes with, and the ec duty, `_ec_duty` from both rates, are re-derived at each switch.
6. fdd: the wire table is the SUB-band table, so `_on_table` must read it with `_tx_band` -- today `_band`,
   right for half and ec only.  The band split stays as negotiated; moving the split is a new handshake.
7. backend cdx, the C engine's fdd plane: table change off, logged.

**B. Coming back up -- half, full fdd, full ec: IqLink's two rules, ported.**
1. Loaded carriers, from the data: one step up when the carrier's SNR on the data clears the NEXT level's
   floor by MARGIN_DB + 3 dB, hysteresis, pooled over HISTORY clean frames, `_grade_table`'s rule.  Sent
   only as an up-only table, every carrier >= now, so a step up never hides a step down.  This changes
   linktable's "only lower" rule.
2. Carriers at 0, by a re-probe: the RECEIVER asks for one -- a new control frame, PRQ1, carried like TBL1
   every `reprobe_s`, or every `reprobe_s / 4` while a carrier the handshake loaded is at 0, IqLink's
   `_probe_flags`.  The sender sends the handshake probe -- 5 s, never shortened -- on its own TX band: fdd its
   sub-band, which leaves the peer's band alone; ec the whole band, its canceller already handles double
   talk.  The receiver grades it with the handshake's probe grading on its RX band and merges it IqLink's
   way: only carriers now at 0 take the probe's value; the rest keep theirs -- a probe in a fade must not
   hand out a near-empty table, nor one at a fade peak raise everything.  The result goes out as a normal
   TBL1, the next generation.  During the probe the sender's stream pauses; the listener must take it as
   carrier present, no "far carrier lost", not count the gap as lost chunks, and re-lock after it.
3. New key `ofdm.reprobe_s` -- IqConfig.reprobe_s, default 60 s, 0 = never -- in both apps.

**Wire changes:** none for A, TBL1 as is; PRQ1 for B.  Qt first, then c89 (hs_link.c / ql_frame.c),
interop tested with qt_interop_live.py jam= for each mode.

**Tests:** test_band_cutout.py's GAPS go empty, its strict xfails turn into failures until they do;
test_table_adapt.py grows the step-up rule -- one step, hysteresis, clean frames only, 0-bit carriers never
come up from data -- and the probe merge; a jam-then-clear loop test for fdd and ec -- down, then back to the
handshake table.

**Order:** A (Qt) -> B1 -> B2 in full duplex (done in Qt 2026-11-23) -> B2 in half, see decision 1, -> c89 port of all of it --
B1 done 2026-11-23; A / B2 done 2026-11-23 with the c89 full-duplex data plane, fdd and ec, PARITY_AUDIT 1e.

**Open decisions:**
1. Half and the re-probe: a 5 s probe plus the 2 s key-up lead does not fit a 5 s window's ~3 s, the same
   wall the RobustLink update hit.  Either the sender spends two of its windows on it, data waits ~2
   windows, or half gets B1 only and zeroed carriers stay off there.  -- Built in c89, 2026-11-30, the first
   way with the split probe's parts: the receiver's PRQ1 takes a window's frame like TBL1; the sender plays
   the probe in its next windows as parts that each fit one, as many as a whole probe's symbols need; the
   receiver joins them, seg_join, without grading those windows, and merges as full duplex does.  Opt-in,
   `ofdm.half_reprobe`, both ends c89: a Qt half peer would take PRQ1 for data.
2. Ceiling on the way up: IqLink has none -- a carrier can climb past what the handshake gave it, up to 6 bits.
   Port as is, or cap at the handshake table? -- Built as IqLink, capped by max_bits_per_bin; see B status.
3. `reprobe_s` 60 s as IqLink, for the audio link too? -- Built at 60 s, plus `reprobe_off_s` 15 s.

### 3.8 Modes after the change

| mode | today | after |
|---|---|---|
| half | 255 B per window, stop-and-wait | floor((window - 2 guard - burst overhead) / frame) frames per window, one STATUS per window |
| oneway | 249 B frames, gap_s between | time-sized frames, back to back in a burst, gap only between bursts; no STATUS; `inp_ms` parity is its only recovery |
| stream | 32 B chunks each with SC + CE | time-sized frames, phase 1, one preamble per burst, phase 4 |
| arq | 255 B stop-and-wait, or RSV/STA | rounds as in 3.5 -- the RSV/STA path, generalised |
| full fdd / ec | chunk_bytes frames, k = ec_window | time-sized frames; window from RTD |
| bcast | chunk_bytes - 2 per chunk | time-sized frames, `inp_ms` parity, no back channel |
| mesh | MESH_CHUNK 48 B, one payload per frame | slot in ms, already; frames in the slot by time |
| I/Q | chunk_bytes 2040, ctl 512 | same model, `frame_ms` / `ctl_ms` per profile |
| RobustLink | 32 B payload | `frame_ms` with the `frame_min_bytes` floor |

## 4. Plan

1. Python reference + Qt: time-derived frame size (3.2), new frame format (3.3), caps removed, half
   window capacity in frames, `ctl_ms`.  Per-frame preamble kept.  Tests: efficiency sweep -- rate x
   frame_ms, the tables above as the oracle -- every link type on loop buses, slotimpair cells.
2. Unified round ARQ with byte-range resends + in-link table change -- 3.7: receiver-graded update,
   marked generation, erasures until the switch, control table on live carriers, in-link re-probe -- +
   resume -- 3.5 items 1, 2, 5, 6, 7.  This is where the audio p2p link first meets the "adjust without
   dropping" requirement.  Tests: slotimpair `:pin` cells killing carriers mid-message on audio -- link
   stays up, message delivered, generation changed -- slow-link loss cells -- RobustLink rate, frames dropped
   mid-round, link dropped mid-message.
3. Outer erasure `inp_ms`, 3.5 item 3.  Tests: impulse / fade cells sized just under and over inp_ms.
4. Burst framing with SYNC resync (3.4) for the continuous modes.
5. Ports: libofdm, C mod / dem / interleave, c89 hs_link + regress, qt_interop_live for every link
   type, ofdm_dos, the I/Q engine (ofdm_cx*, IqLink), RobustLink C, ofdm_rl.c.

Each phase is a wire-format change: both apps, and DOS, move together; interop test per phase.

## 5. Open decisions

- Defaults: audio `frame_ms` 1000 / `frame_max_ms` 4000 / `frame_min_bytes` 16?  I/Q `iq` 64 ms?  Wide
  SDR profiles a symbol count instead of ms?
- Keep `chunk_bytes` as a fixed-size legacy mode (0 = time-based), or remove it at the flag day?
- `inp_ms` default per mode -- on for half / oneway / bcast audio, off elsewhere?.
- Gapped audio frames: per-frame preamble forever -- any frame decodes alone, robust re-acquisition -- or
  burst framing everywhere once phase 4 lands?
- Mesh: frame-in-slot by time now, or leave MESH_CHUNK until the MAC is revisited?
- Where `gen` goes: a base-table header in front of the data, or the CE / SYNC pattern, 3.7 item 3?
- Decided 2026-11-22: in-link table change for the audio link first, ahead of phase 1; built for half, see
  3.7.  Still open there: re-probe to bring carriers back, erasures, arq / full / oneway link types.
