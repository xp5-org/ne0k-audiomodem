# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""CSS modem settings.  Plain data, no Qt: the UI edits a copy and the engine
reads it, so the same object works for the CLI and a future remote engine."""
from __future__ import annotations

import dataclasses
from pathlib import Path


class _Config:
    def to_dict(self) -> dict:
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, d: dict):
        known = {f.name: f for f in dataclasses.fields(cls)}
        out = cls()
        for k, v in d.items():
            if k in known:
                cur = getattr(out, k)
                if isinstance(cur, bool):
                    v = v if isinstance(v, bool) else str(v).lower() in ("1", "true", "yes")
                setattr(out, k, type(cur)(v))
        return out


def F(default, label: str, group: str, tip: str = "", lo=None, hi=None, choices=None, step=None, device=None):
    """A config field that also describes itself, so the settings dialog is generated from the
    dataclass and a new setting needs no UI code.  ``choices`` makes it a drop-down.  ``device`` "in" or
    "out" makes it a sound device picker filled when the dialog opens; the value is the device address,
    blank = the system default device."""
    return dataclasses.field(default=default, metadata=dict(
        label=label, group=group, tip=tip, lo=lo, hi=hi, choices=choices, step=step, device=device))


def describe(cls) -> list[dict]:
    """Field descriptions in declaration order: name, default, type and the F() metadata."""
    out = []
    for f in dataclasses.fields(cls):
        out.append(dict(name=f.name, default=f.default, kind=type(f.default), **f.metadata))
    return out


@dataclasses.dataclass
class CssConfig(_Config):
    node_id: int = F(1, "Node id", "Link", "This end's address, 0..15.", 0, 15)
    peer_id: int = F(15, "Peer id", "Link", "Where packets are addressed; 15 = broadcast.", 0, 15)
    fs: int = F(48000, "Sample rate (Hz)", "Band and timing",
                "Set from Output Device > Audio > Sample rate (not shown on the CSS page).", 8000, 192000,
                [8000, 16000, 22050, 44100, 48000, 96000])
    f_min: float = F(400.0, "Lowest chirp frequency (Hz)", "Band and timing",
                     "Chirp sweep start.  Use 400 for a phone line.", 50, 20000)
    f_max: float = F(6000.0, "Highest chirp frequency (Hz)", "Band and timing",
                     "Chirp sweep end.  Use 3300 for a phone line.", 100, 24000)
    symbol_dur: float = F(0.05, "Symbol duration (s)", "Band and timing",
                          "Longer = slower but more robust.  0.03 and below fail to decode.",
                          0.005, 2.0, step=0.01)
    symbol_gap_frac: float = F(0.05, "Symbol gap (fraction)", "Band and timing",
                               "Silence between chirps, as a fraction of the symbol.", 0.0, 0.5, step=0.01)
    edge_taper_cycles: float = F(3.0, "Chirp edge taper (cycles)", "Band and timing",
                                 "Fade each chirp in and out over this many cycles of the highest frequency "
                                 "(3 at 6 kHz = 0.5 ms), so a speaker does not click at every symbol edge.  "
                                 "0 = hard edges.", 0.0, 50.0, step=1.0)
    amplitude: float = F(0.8, "TX amplitude", "Band and timing", "Peak level, 0..1.", 0.01, 1.0, step=0.05)
    rx_rate: str = F("full", "Receive rate", "Band and timing",
                     "full: the receiver runs at the device rate.  16000: it low-passes and keeps every third sample "
                     "of 48 kHz, so receive costs about half the CPU, for slow machines; the band must end 750 Hz "
                     "below 8 kHz.  Transmit and the signal on air do not change.  Both PHY paths, mono audio and "
                     "the I channel of an I/Q device.  The c89 app only for now.", choices=["full", "16000"])
    chunk_size: int = F(8, "Payload bytes per frame", "Framing and FEC", "", 1, 255)
    short_frames: bool = F(True, "Short header-only frames", "Framing and FEC",
                           "Send ACKs and beacons (2-byte packets) as 2-byte frames, and listen for them: "
                           "15.5 s instead of 23 s at 0.15 s symbols.  Every station must have it on.")
    last_flag: bool = F(False, "Mark the last chunk", "Framing and FEC",
                        "Set bit 7 of the last frame's chunk number, and treat a packet that ends without it as cut: "
                        "no delivery, no ACK.  Every station reads the mark already; turn it on everywhere at once.")
    short_crc: bool = F(False, "Short frames' own CRC", "Framing and FEC",
                        "Header-only frames carry their CRC XORed with a fixed mask, so a short frame can never pass "
                        "as a main-geometry frame.  An on-air format change: a station with it off cannot read the "
                        "short frames of one with it on.  Turn it on everywhere at once.")
    crc_bytes: int = F(2, "Frame check bytes", "Framing and FEC",
                       "4 = CRC-32, 2 = CRC-16.  CRC-16 is 16 chirps (2.4 s at 0.15 s symbols) shorter "
                       "per frame; the packet header still has to make sense on top.  Every station "
                       "must use the same value.", 2, 4, step=2)
    diff_encode: bool = F(True, "Differential encoding", "Framing and FEC",
                          "Survives a constant phase offset.")
    rs_t: int = F(0, "Reed-Solomon t", "Framing and FEC", "Correctable bytes per frame, 0 = off.", 0, 32)
    interleave_rows: int = F(0, "Interleave rows", "Framing and FEC",
                             "Block interleaver depth for burst errors, 0 = off.", 0, 64)
    conv_code: str = F("none", "Convolutional code", "Framing and FEC",
                       "k7r12 = rate 1/2, constraint 7, Viterbi decoded.", choices=["none", "k7r12"])
    power_save: bool = F(False, "Power save carrier detect", "Power save",
                         "On: the CSS receiver runs only while the level is above the carrier threshold below "
                         "(plus a short pre-roll), so a quiet band costs no decode CPU.  For I/Q capture (PlutoSDR, "
                         "RTL-SDR) on battery.  Off (the default, and the right choice on audio): every sample is "
                         "decoded all the time; the threshold then only feeds level carrier sense.")
    carrier_db: float = F(-55.0, "Carrier threshold (dBFS)", "Power save",
                          "Level gate for I/Q capture (PlutoSDR, RTL-SDR): a burst starts when 50 ms RMS passes this, "
                          "and nothing is decoded below it, which saves CPU / battery.  On audio the CSS receiver "
                          "decodes every sample all the time (not battery friendly); there the level only feeds "
                          "level carrier sense (Modem > Carrier detect = level).", -100, 0)
    carrier_margin_db: float = F(10.0, "Carrier margin over room (dB)", "Power save",
                                 "The threshold rises to the measured room floor plus this, so room noise above the "
                                 "fixed threshold does not read busy forever.  0 = fixed threshold only.",
                                 0.0, 40.0, step=1.0)
    hang_s: float = F(1.0, "Burst end after quiet (s)", "Receive",
                      "A transmission ends after this long of weak symbols as the decoder reads them (at "
                      "least 3 symbols); the level carrier sense uses the same hang.", 0.1, 10)
    hear_own: bool = F(False, "Decode own transmissions", "Receive",
                       "For self-loop through a null sink.")
    backend: str = F("python", "DSP backend", "Engine",
                     "c = libcssenc (chirp, CRC, conv/Viterbi, interleave), libcssmf (matched filter) "
                     "and librs255, process-wide; fails if a library is missing.  python = numpy/reedsolo.",
                     choices=["python", "c"])
    decoder: str = F("pll_c", "Offline decoder", "Engine",
                     "Live receive does not use this: it is always the continuous multi-tier matched-filter "
                     "receiver (every sample decoded at every symbol length, tiers 1-5, chirp tracker "
                     "beside it).  This picks the decoder for one recorded burst only (CLI decode): "
                     "pll_c / auto = css_decoder.decode() (PLL at symbol_dur <= 0.25 s, matched filter "
                     "above), mf = matched filter at any symbol length.",
                     choices=["pll_c", "auto", "mf"])
    range_temp_c: float = F(20.0, "Air temperature (C)", "Ranging",
                            "Sets the speed of sound RANGE SOLVE turns flight time into metres with: "
                            "331.3 * sqrt(1 + T / 273.15) m/s, 343.2 at 20 C.  Each 1 C is 0.18 %, about 1 cm "
                            "at 6 m.  RANGE SOLVE temp= or speed= overrides it for one answer.", -40.0, 60.0, step=0.5)


@dataclasses.dataclass
class OfdmConfig(_Config):
    """OFDM link.  Both ends must agree on the PHY group, ``window_s``, ``guard_s``,
    ``chunk_bytes`` and the band; the BAT exchange only settles the bit loading."""
    # settings saved before the carrier schedule got its name used the "melody_" keys
    _LEGACY_KEYS = {"melody_tx": "schedule_tx", "melody_rx": "schedule_rx",
                    "melody_note_carriers": "schedule_step_carriers", "melody_boost_db": "schedule_boost_db"}

    @classmethod
    def from_dict(cls, d: dict):
        return super().from_dict({cls._LEGACY_KEYS.get(k, k): v for k, v in d.items()})

    node_id: int = F(1, "Node id", "Link", "", 0, 255)
    peer_id: int = F(2, "Peer id", "Link", "", 0, 255)
    channel: str = F("radio", "Channel", "Link",
                     "Set from Modem > Channel (not shown on the OFDM page).", choices=["radio", "line", "acoustic"])
    keyup_lead_s: float = F(2.0, "Key-up lead tone (s)", "Link",
                            "Set from Modem > Power save > Key-up tone length (not shown on the OFDM page).", 0.0, 5.0)
    role: str = F("auto", "Role", "Link", "Set from Modem > Role (not shown on the OFDM page).",
                  choices=["auto", "initiator", "responder"])
    mode: str = F("half", "Mode", "Link",
                  "Set from Modem > Link type (not shown on the OFDM page).",
                  choices=["half", "oneway", "stream", "full", "arq", "bcast"])
    sender: str = F("initiator", "Sender (oneway/stream/arq)", "Link",
                    "Set from Modem > Sender (not shown on the OFDM page).",
                    choices=["initiator", "responder", "both"])
    fs: int = F(48000, "Sample rate (Hz)", "Band and level",
                "Set from Output Device > Audio > Sample rate (not shown on the OFDM page).", choices=[48000, 44100])
    freq_lo: float = F(400.0, "Band low (Hz)", "Band and level", "", 50, 20000)
    freq_hi: float = F(4000.0, "Band high (Hz)", "Band and level", "", 100, 24000)
    amplitude: float = F(0.3, "TX amplitude", "Band and level",
                         "Peak of the probe; later bursts are RMS-matched to it.", 0.01, 1.0, step=0.05)
    wait_probe_s: float = F(40.0, "Wait for probe (s)", "Handshake", "", 5, 600)
    wait_msg_s: float = F(40.0, "Wait for message (s)", "Handshake", "", 5, 600)
    hs_retries: int = F(2, "Handshake retries", "Handshake", "", 0, 20)
    hs_timeout_s: float = F(300.0, "Handshake timeout (s)", "Handshake", "", 20, 3600)
    poll_s: float = F(0.5, "Receive poll (s)", "Handshake", "", 0.1, 10)
    n_fft: int = F(1024, "FFT size", "OFDM PHY (both ends equal)",
                   "Carrier spacing = rate / FFT size.  256 and below: short symbols for a jittery channel "
                   "(Bluetooth into an FM transmitter).  32/64/128 stream in loopback (python and C); each carrier "
                   "is rate/FFT wide (1.5 kHz at 32, 48 kHz), so a narrow band holds only a few.  16 loses chunks "
                   "and 8 fails the probe's measurement block, so they are not offered yet.",
                   choices=[32, 64, 128, 256, 512, 1024, 2048, 4096])
    cp_ratio: float = F(0.25, "Cyclic prefix ratio", "OFDM PHY (both ends equal)",
                        "The echo budget: must outlast the room's reflections.",
                        choices=[0.25, 0.375, 0.5])
    pilot_spacing: int = F(8, "Pilot spacing", "OFDM PHY (both ends equal)", "", 2, 32)
    probe_duration_s: float = F(5.0, "Probe duration (s)", "OFDM PHY (both ends equal)", "", 1, 30)
    probe_meas_syms: int = F(32, "Probe measurement symbols", "OFDM PHY (both ends equal)",
                             "Non-periodic symbols that make the probe's SNR honest. 0 = periodic only.",
                             0, 128)
    snr_margin_db: float = F(9.0, "SNR margin (dB)", "OFDM PHY (both ends equal)",
                             "Headroom over the modulation floor; covers fade migration.", 0, 30)
    max_bits_per_bin: int = F(2, "Max bits per carrier", "OFDM PHY (both ends equal)",
                              "1 BPSK, 2 QPSK, 3 8-PSK, 4 16-QAM, 6 64-QAM, 8 256-QAM, 10 1024-QAM.  8 and 10: c89 only "
                              "so far; their SNR floors are not measured yet.", choices=[1, 2, 3, 4, 6, 8, 10])
    snr_estimator: str = F("mean", "SNR estimator", "OFDM PHY (both ends equal)", "",
                           choices=["mean", "percentile"])
    isi_derate: float = F(0.0, "ISI de-rating", "OFDM PHY (both ends equal)",
                          "1 folds the measured reverberation ceiling into the allocation.",
                          choices=[0.0, 1.0])
    window_s: float = F(5.0, "Window (s)", "Half-duplex windows",
                        "Fixed TX/RX window; the initiator owns the even ones.", 1, 120)
    guard_s: float = F(1.0, "Guard (s)", "Half-duplex windows",
                       "Dead time at both ends of a window (clock skew).", 0, 10)
    chunk_bytes: int = F(32, "Payload bytes per frame", "Half-duplex windows", "", 4, 255)
    retries: int = F(3, "Window retries", "Half-duplex windows",
                     "Resent without an ACK this many times before TX fails.", 0, 20)
    table_adapt: bool = F(True, "Change the table during the link", "Half-duplex windows",
                          "When the frames we receive show carriers that dropped out (a frame failed, or used "
                          "more than half its error correction), grade a lower table for the peer's TX from the "
                          "data itself and send it (a TBL1 control frame): the peer switches at its next frame and the link "
                          "stays up.  On a clean link a loaded carrier goes one step up when the data shows "
                          "room for it (next floor + 6 dB), up to the max bits per carrier; carriers at 0 come "
                          "back by a re-probe (full duplex).  Off: we never ask; a table the peer sends is always "
                          "applied.  Link types half and full (not backend cdx).")
    table_fall_s: float = F(0.0, "Table step-down rate (s)", "Half-duplex windows",
                            "Least time between two table changes before a step DOWN is sent (since the last change "
                            "either way).  0 = at once when the frames are in trouble.", 0.0, 600.0, step=1.0)
    table_rise_s: float = F(10.0, "Table step-up rate (s)", "Half-duplex windows",
                            "Least time between two table changes before a step UP from the data is sent: each step "
                            "raises a carrier one level, so this sets how fast the link climbs back.  0 = as soon "
                            "as the frames show room.", 0.0, 600.0, step=1.0)
    reprobe_s: float = F(60.0, "Re-probe interval (s)", "Half-duplex windows",
                         "Full duplex, and half links with ofdm.half_reprobe on in the c89 build: the receiver asks "
                         "the peer for a fresh probe with a PRQ1 control frame this often; the probe brings back "
                         "only carriers now at 0 bits, and the rest keep their table, as IqLink does.  0 = never.",
                         0.0, 3600.0, step=5.0)
    reprobe_off_s: float = F(15.0, "Re-probe interval, carriers off (s)", "Half-duplex windows",
                             "Full duplex, and c89 half links with half_reprobe: the same, while a carrier the "
                             "handshake loaded is at 0 bits: how fast dropped carriers come back.  0 = reprobe_s.",
                             0.0, 3600.0, step=5.0)
    reprobe_bits: int = F(6, "Bits a carrier comes back at", "Half-duplex windows",
                          "A carrier a re-probe brings back starts at most at this many bits, or at the probe's "
                          "level when that is lower, and climbs from there by the step-up rate: the probe's slew "
                          "limit.  6 = the probe's level, as IqLink.", choices=[1, 2, 3, 4, 6])
    gap_s: float = F(1.0, "Frame gap (s)", "One-way and stream",
                     "Quiet between frames so the receiver sees separate bursts.", 0, 10)
    hang_s: float = F(0.6, "Burst end after quiet (s)", "One-way and stream", "", 0.1, 10)
    frame_ms: float = F(0.0, "Frame time (ms)", "One-way and stream",
                        "0 = frames of chunk_bytes.  Above 0 every link type sizes each direction's frames to this "
                        "much data air from the agreed tables, both ends alike: about 1000 on audio.  c89 only so "
                        "far; both ends must set the same value.", 0, 10000, step=10)
    frame_max_ms: float = F(4000.0, "Frame time ceiling (ms)", "One-way and stream",
                            "With frame_ms: the longest a frame may grow to hold frame_min_bytes on a slow table; "
                            "one lost frame costs this much air.  c89 only so far.", 0, 60000, step=100)
    frame_min_bytes: int = F(16, "Frame payload floor (bytes)", "One-way and stream",
                             "With frame_ms: a frame grows up to frame_max_ms to carry at least this many bytes, "
                             "so its header stays a small part of it.  c89 only so far.", 1, 4096)
    stream_poll_s: float = F(1.0, "Stream decode interval (s)", "One-way and stream", "", 0.5, 30)
    waveform: str = F("adaptive", "Waveform", "Waveform",
                      "Top bar DSP > OFDM submenu.  adaptive = probe, bit tables per carrier, the link types of Link "
                      "mode.  robustlink = repetition BPSK with noise-weighted combining (ofdm_modem.RobustLink): "
                      "one-way, decodes far under the room noise, ~20-200 b/s; Settings > OFDM > RobustLink.  Simple "
                      "path, P2P one-way only.", choices=["adaptive", "robustlink"])
    duplex: str = F("fdd", "Duplex mechanism", "Full duplex",
                    "How mode full carries both directions at once.  fdd = band split around a guard band, each end "
                    "filters its own half away: radio (a transmitter deafens its own receiver) and acoustic audio.  "
                    "ec = V.34 style: both ends use the WHOLE band and each subtracts an echo canceller's estimate "
                    "of its own signal, trained on the echo of its own BAT probe: SIP / dialup / fax-modem lines.  "
                    "Both ends must agree.", choices=["fdd", "ec"])
    ec_taps: int = F(256, "Echo canceller taps", "Full duplex",
                     "duplex ec: impulse response length the canceller fits after the bulk delay (256 = 5.3 ms at "
                     "48 kHz).  0 = no canceller (a 4-wire line that never returns our own audio).", 0, 4096)
    duplex_guard_hz: float = F(600.0, "Duplex guard band (Hz)", "Full duplex", "", 0, 5000)
    dl_frac: float = F(0.5, "Responder share of band", "Full duplex",
                       "fdd: the responder's share of the split (see the next setting).  ec: both directions use "
                       "the whole band, each at the rate its own BAT measured (0.5 = leave them be); below 0.5 the "
                       "responder may start a data frame in only 1 of every k chunks (k holding its share of the "
                       "payload capacity to this), above 0.5 the initiator.  Its ACKs still ride every chunk.", 0.1, 0.9, step=0.05)
    ratio: str = F("", "Data ratio initiator/responder", "Full duplex",
                   "The split of the link's data capacity as initiator/responder percent (in p2p the lower node id, "
                   "A, initiates), e.g. 50/50, 90/10 or 10/90.  Overrides the share above, and unlike it 50/50 is "
                   "enforced: the faster direction is held to an equal share.  Empty = use the share above.  Both "
                   "ends must agree.")
    ec_window: int = F(32, "ARQ window (frames)", "Full duplex",
                       "duplex ec: data frames in flight unacknowledged (LAPM's k).  The receiver keeps frames that "
                       "arrive past a gap and the sender resends only the frames whose own timer ran out.  1 = "
                       "stop-and-wait.", 1, 64)
    duplex_split: str = F("bits", "Split the share by", "Full duplex",
                          "bits = place the split so the responder's share of the CAPACITY (bits per symbol from the "
                          "exchanged BATs, both ends hold both) is the share above: a G.711 line carries little above "
                          "~3.4 kHz, so a 50/50 split in Hz leaves the high (responder) half short.  hz = split the "
                          "bandwidth itself.  Both ends must agree, like the share.", choices=["bits", "hz"])
    ack_wait_s: float = F(8.0, "Resend after (s)", "Full duplex / ARQ",
                          "Resend a frame when no ACK arrived within this.", 1, 120)
    schedule_tx: str = F("", "Score for frames we send", "Carrier schedule",
                       "Carrier score JSON (carrier_schedule_score.py, made from a MIDI file).  Each new DATA frame this end "
                       "sends plays the next score step: its bit table is cut down to the carriers of that step's "
                       "notes (+ overtones).  Frame and symbol sizes are unchanged; ACKs keep the full table.  "
                       "arq mode (mesh P2P).  Empty = off.")
    schedule_rx: str = F("", "Score for frames we receive", "Carrier schedule",
                       "The peer's schedule_tx score: the receiver knows the sequence in advance, matches each burst's "
                       "spectrum against the next expected steps and decodes with that step's table.  May differ "
                       "per direction (A->B one tune, B->A another).  Empty = off.")
    schedule_step_carriers: int = F(4, "Carriers per step", "Carrier schedule",
                                  "Every note carries this many of the link's typical carrier's bits per symbol "
                                  "(the note, its octave, the octave below, 3rd / 4th harmonic, the fifth ... until "
                                  "they add up), so all notes last the same time whatever their pitch.  Both ends "
                                  "must agree.", 1, 16)
    tx_window_chunks: int = F(0, "Max chunks per TX window", "P2P window",
                              "Link type arq: the most chunks this station reserves in one window.  The actual "
                              "length is worked out per window from the data waiting (fewer chunks when there is "
                              "less) and announced to the peer in the reserve frame; the peer arms for that many.  "
                              "The chunks then stream back to back -- no ACKs, no pauses -- with one status at the "
                              "end (all in, or which chunks to stream again).  Up to 100 (one status lists at most "
                              "100 chunks).  0 = this station sends stop-and-wait frames of up to 255 B; it still answers a "
                              "peer's windows, so the two ends may differ.", 0, 100)
    schedule_boost_db: float = F(12.0, "Step carrier boost (dB)", "Carrier schedule",
                               "Level of the note carriers over the pilots in a scheduled frame.  Pilots, CE and sync stay at "
                               "unit power; with only 2-4 note carriers against the pilots, 0 dB leaves the pilot chord "
                               "louder than the tune.  CE / sync get the same boost there, so the receiver's channel "
                               "estimate absorbs it: no receive setting, any QAM order.",
                               0, 20)
    power_save: bool = F(False, "Power save: decode only above the carrier threshold", "Power save",
                         "On: the link's receiver decodes only bursts whose 50 ms RMS passes the carrier threshold "
                         "below, the squelch, so a quiet band costs no decode CPU.  For LINE connections, SIP or "
                         "dialup, where quiet is silence.  Off, the default and the right choice on radio and audio: "
                         "every sample is searched for the OFDM frame preamble, so frames under the threshold are "
                         "found too; the threshold then only feeds level carrier sense.  Both ends may differ.")
    carrier_db: float = F(-55.0, "Carrier threshold (dBFS)", "Power save",
                          "Power save on: nothing under this is decoded.  Level carrier sense starts from it either "
                          "way.", -100, 0)
    carrier_margin_db: float = F(10.0, "Carrier margin over room (dB)", "Receive",
                                 "Level carrier sense: the threshold rises to the measured room floor plus this, so "
                                 "room noise over the carrier threshold does not read busy forever and hold every "
                                 "data frame back.  0 = fixed threshold only.", 0.0, 40.0, step=1.0)
    hear_own: bool = F(False, "Decode own transmissions", "Receive", "")
    backend: str = F("python", "DSP backend", "Engine",
                     "c = libofdmacq + librs255 (process-wide). "
                     "cdx = c, plus the full-duplex data plane (mode full) run by the C engine.",
                     choices=["python", "c", "cdx"])

    def responder_share(self) -> tuple[float, bool]:
        """(responder share of the data capacity, strict).  strict = it came from ``ratio`` and 0.5 is enforced
        too; otherwise it is ``dl_frac`` and 0.5 means "leave each direction at its own rate"."""
        r = str(self.ratio or "").strip()
        if not r:
            return float(self.dl_frac), False
        try:
            a, b = (float(x) for x in r.replace(":", "/").split("/"))
        except ValueError:
            raise ValueError(f"ratio {r!r}: want initiator/responder, e.g. 90/10") from None
        if a <= 0 or b <= 0:
            raise ValueError(f"ratio {r!r}: both directions need a share above 0")
        return b / (a + b), True


@dataclasses.dataclass
class GeneralConfig(_Config):
    # settings saved before the mixed mode got its own name called it "ofdm"
    _MODEM_ALIASES = {"ofdm": "css_promote_ofdm"}

    @classmethod
    def from_dict(cls, d: dict):
        if d.get("modem") in cls._MODEM_ALIASES:
            d = {**d, "modem": cls._MODEM_ALIASES[d["modem"]]}
        return super().from_dict(d)

    phy: str = F("simple", "Modem (PHY)", "Mode",
                 "Top bar Modem.  simple = one real audio channel: CSS and real OFDM (engine/phy.py AudioPhy).  "
                 "complex = I/Q baseband: complex OFDM only, point to point (IqPhy); needs an I/Q device on both "
                 "sides.  This setting picks the PHY, never the device: complex on a device without I/Q is an error, "
                 "not a quiet switch.", choices=["simple", "complex"])
    modem: str = F("css", "Modem", "Mode", "css = CSS only: robust, slow.  css_promote_ofdm = mixed: a CSS "
                   "control plane, beacons and CSS chirps on the air, with an OFDM link brought up per transfer and "
                   "CSS data as the fallback if OFDM fails.  ofdm_only = OFDM only: no CSS at all, nothing chirps; "
                   "beacons are OFDM frames.  ofdm_broadcast = streaming broadcast: one continuous OFDM carrier, "
                   "no handshake and no mesh; the UDP port opens with the modem (Settings > Broadcast: send = "
                   "datagrams from an encoder go on the air, receive = decoded datagrams go to a player).",
                   choices=["css", "css_promote_ofdm", "ofdm_only", "ofdm_broadcast"])
    channel: str = F("radio", "Channel", "Mode",
                     "The medium the audio crosses; fixed while the modem is on.  radio = a keyed transmitter: every "
                     "burst can start with a key-up (PL) tone (Key-up tone below) for the PTT, squelch and the "
                     "far end's receive gate.  line = SIP / dialup / fax-modem audio: no PTT, the frame goes out as "
                     "is.  acoustic = speaker and microphone in the same room: no PTT or squelch to open; "
                     "room noise is never silence, so pair it with Carrier detect = signal or the level floor.",
                     choices=["radio", "line", "acoustic"])
    topology: str = F("p2p", "Topology", "Mode", "p2p = one pair of stations; mesh = N stations that discover "
                      "each other with beacons.  hub = hub & spoke: one leader (hub_id) polls, every other station "
                      "answers it only, pages go station <-> hub (the hub may send one to every station at once).  "
                      "hub_relay = hub, plus station -> station pages the hub stores and forwards.  Hub modes are "
                      "ofdm_only; no failover: when the hub is gone the network is down.  broadcast = one-way to "
                      "every listener: the OFDM streaming carrier (modem ofdm_broadcast) or the CSS broadcast port.  "
                      "ranging / calibrate = no data link: the RANGE and CALIBRATE LINK tools run the air.  The top "
                      "bar's Link type writes this; engine/modesel.py says which modem and link mode each allows.",
                      choices=["p2p", "mesh", "hub", "hub_relay", "broadcast", "ranging", "calibrate"])
    link_type: str = F("half", "Link type", "Mode",
                       "How an OFDM link schedules its frames (CSS ignores it).  half = timed windows both ways, "
                       "oneway / stream = one sender, full = both at once (FDD or echo cancel), arq = one-way with "
                       "ACKs (the mesh data plane), bcast = continuous broadcast carrier (late joiners lock on any "
                       "chunk).",
                       choices=["half", "oneway", "stream", "full", "arq", "bcast"])
    role: str = F("auto", "Role", "Mode",
                  "Who opens the link (sends the first probe).  auto = the lower node id initiates.  The two ends "
                  "must not both be initiator or both responder.", choices=["auto", "initiator", "responder"])
    sender: str = F("initiator", "Sender (oneway/stream/arq)", "Mode",
                    "Link types oneway, stream and arq: which role transmits data; the other listens.  both = "
                    "either direction, a sender waits for the peer's burst to end (turn-taking, no ACK).",
                    choices=["initiator", "responder", "both"])
    keyup_tone: bool = F(False, "Key-up (PL) tone", "Power save",
                         "Lead every OFDM burst with a 1 kHz key-up tone: the transmit half of power save, waking a far "
                         "end that sleeps behind a squelch or VOX.  Off by default: only an old radio that "
                         "keys on VOX or needs warm-up time before its squelch opens wants it, and tests use it as a "
                         "tool.  Leave it off on a line, SIP or dialup, and on speaker and microphone: there is "
                         "nothing to key, and over the air the tone false-locks the far end's probe scan.")
    keyup_lead_s: float = F(2.0, "Key-up tone length (s)", "Power save",
                            "2 s covers a PTT radio's attack and the far squelch; a Bluetooth audio transmitter needs "
                            "only a short wake-up (0.5 s).", 0.1, 5.0)
    hub_id: int = F(1, "Hub id", "Hub & spoke", "Hub topologies: the leader's node id.  A client knows this and "
                    "the number of stations, nothing else.", 0, 14)
    hub_nodes: int = F(3, "Stations", "Hub & spoke", "Hub topologies: stations in the network, the hub included.  "
                       "The hub closes its join window once this many have joined.", 2, 15)
    hub_turn_s: float = F(60.0, "Polled turn (s)", "Hub & spoke", "Longest turn the hub grants one station.",
                          15.0, 600.0)
    hub_cycle_s: float = F(15.0, "Least cycle (s)", "Hub & spoke", "An idle network polls every station at most "
                           "this often.", 2.0, 600.0)
    hub_page_timeout_s: float = F(300.0, "Page timeout (s)", "Hub & spoke", "A page not delivered within this "
                                  "fails (TXFAIL on the serial port).  It waits for this station's next turn and, "
                                  "relayed, for the hub's delivery report.", 30.0, 3600.0)
    node_id: int = F(1, "Node id", "Addressing", "This station's address, 0..15.", 0, 15)
    peer_id: int = F(15, "Peer id", "Addressing", "p2p only: the other station.  In a mesh the peer is "
                     "not configured: it is whoever answers.", 0, 15)
    mesh_dst: int = F(0, "Pinned mesh peer", "Addressing", "Mesh only: the virtual serial port always talks "
                      "to this station instead of whoever is heard strongest; 0 = auto (best neighbour).", 0, 15)
    beacon: bool = F(True, "Send beacons", "Mesh beacons", "Mesh only: announce this node so the others can find it -- a CSS "
                     "beacon, or an OFDM beacon frame under ofdm_only.")
    beacon_min_s: float = F(20.0, "Beacon interval min (s)", "Mesh beacons",
                            "The beacon interval follows the measured clock drift of the other nodes "
                            "(faster drift, more often), kept between min and max.", 1.0, 3600.0)
    beacon_max_s: float = F(300.0, "Beacon interval max (s)", "Mesh beacons", "", 1.0, 3600.0)
    first_beacon_s: float = F(20.0, "Listen before first beacon (s)", "Mesh beacons",
                              "Stay silent and listen for up to this long (random, plus 1 s per node id) before "
                              "the first beacon, so nodes started together do not collide.", 0.0, 600.0)
    ignore_busy: bool = F(False, "Transmit without waiting for silence", "Carrier sense",
                          "Skip the checks that wait for a quiet channel before keying up: mesh carrier sense, OFDM "
                          "handshake turns and data frames, the announce round.  For a microphone and speaker, where "
                          "room noise always reads as someone transmitting and the modem would never send.  Protocol "
                          "holds stay: blockout windows, our own handshake in progress.  With it on, two stations can "
                          "key over each other.")
    carrier_detect: str = F("level", "Carrier detect", "Carrier sense",
                            "What counts as a station on the air, for the wait before keying up and for finding the "
                            "start and end of a received burst.  level = sound above the carrier threshold: right for "
                            "a wire line (SIP, phone), where silence is silence.  signal = one of this modem's own "
                            "signals recognised in the sound (OFDM by its cyclic prefix, CSS by its chirps, the "
                            "key-up tone and CW ID by pitch), at any level, also under louder noise: for a "
                            "microphone and speaker or a radio, where noise never drops below a threshold.  A small "
                            "detector then runs all the time and the decoders only on what it finds.  The wait "
                            "before keying up follows Carrier sense below unless that is level.",
                            choices=["level", "signal"])
    carrier_sense: str = F("symbol", "Carrier sense before TX", "Carrier sense",
                           "What holds a transmission back.  symbol = one of this modem's own symbols heard on the air "
                           "(OFDM by its cyclic prefix, CSS by its chirps, the key-up tone and CW ID by pitch), "
                           "whatever the noise level: room noise louder than the carrier threshold never stops a "
                           "send.  level = sound over the carrier threshold, raised to the room floor plus the "
                           "carrier margin (any loud sound holds the send back, not only stations of this modem).  "
                           "Carrier detect = signal uses its detector for both.",
                           choices=["symbol", "level"])
    sense_ofdm_thr: float = F(0.12, "OFDM detect threshold", "Carrier sense",
                              "signal detect: cyclic-prefix correlation (0..1) above which sound counts as OFDM.  A "
                              "clean burst reads cp/(1+cp), 0.2-0.33; noise reads under 0.05.  Lower hears weaker "
                              "stations and wakes the decoder on noise more often.", 0.03, 0.6, step=0.01)
    sense_chirp_thr: float = F(30.0, "CSS detect threshold", "Carrier sense",
                               "signal detect: how far the dechirped peak must stand above the noise (a ratio) for "
                               "sound to count as a CSS chirp.  Noise reads about 10.  Lower hears weaker stations "
                               "and wakes the decoder on noise more often.", 10.0, 500.0, step=1.0)
    slot_s: float = F(2.5, "Backoff slot (s)", "Mesh channel access",
                      "CSMA/CA: before sending, wait a random whole number of these slots, plus 0.1 s per "
                      "node id.  Must be longer than it takes to hear another node key up (path delay + "
                      "carrier detect), or two nodes in neighbouring slots still collide.", 0.1, 30.0)
    cw_slots: int = F(8, "Contention window (slots)", "Mesh channel access",
                      "Initial number of backoff slots to pick from.", 1, 64)
    cw_max_slots: int = F(16, "Max contention window (slots)", "Mesh channel access",
                          "Each unanswered packet doubles the window, up to this; an ACK resets it.", 1, 256)
    ack_stagger_s: float = F(0.5, "ACK stagger per node id (s)", "Mesh channel access",
                             "A node holds its ACK by id x this, so two peers never answer at the same instant.",
                             0.0, 5.0)
    ofdm_detect: bool = F(True, "Passive OFDM detector", "Mesh channel access",
                          "OFDM mesh: after giving up on OFDM, listen for OFDM on the air and ask again over CSS.")
    airtime_windows: bool = F(False, "Per-link handshake windows", "Mesh channel access",
                              "Give each link its own wall-clock window for handshakes so two never overlap.  "
                              "Needs both ends' clocks within a second or so.")
    auto_link: bool = F(True, "Train the link at power-on", "Mesh channel access",
                        "The modem handshakes (and BAT-trains) with its peer as soon as it is powered on, without "
                        "waiting for data to send.  The initiator opens the link, the responder listens for it; "
                        "Role is under OFDM settings.  Off = handshake only when something is sent.")
    announce_round: bool = F(False, "OFDM announce round", "Mesh channel access",
                             "ofdm_only: nodes announce in id order (listen, then speak after the highest lower id), "
                             "late/unheard nodes retry in a catch-up slot, then BAT training runs one initiator at a "
                             "time. Replaces the blind simultaneous handshakes.")
    announce_bat_turn_s: float = F(60.0, "BAT turn timeout (s)", "Mesh channel access", "", 10.0, 600.0)
    announce_bat_mode: str = F("pairwise", "BAT training", "Mesh channel access",
                               "ofdm_only + announce round.  pairwise: one initiator at a time, each pair probes both "
                               "ways (the robust acoustic setting).  broadcast: each node probes once while everyone "
                               "measures, then one report each and a coordinator confirm -- for a clean shared line "
                               "(SIP); pairs it leaves out fall back to pairwise.",
                               choices=["pairwise", "broadcast"])
    announce_cycle_s: float = F(180.0, "Announce cycle (s)", "Mesh channel access",
                                "Interval between catch-up windows / retry passes.", 30.0, 3600.0)
    hs_window_s: float = F(150.0, "Handshake window (s)", "Mesh channel access", "", 10.0, 600.0)
    hs_slots: int = F(4, "Window slots", "Mesh channel access", "Links are spread over this many windows.", 1, 16)
    hs_guard_s: float = F(45.0, "Handshake guard (s)", "Mesh channel access",
                          "A handshake may only START in the first (window - guard) seconds of its window, so it can "
                          "finish before the next link's window opens.", 0.0, 300.0)
    req_retries: int = F(2, "REQ resends", "Mesh tuning",
                         "CSS REQ resends when the CSS ACK does not come back.", 0, 10)
    data_retries: int = F(2, "CSS DATA resends", "Mesh tuning", "Resends of a CSS DATA frame that is not ACKed.", 0, 10)
    mesh_ack_wait_s: float = F(0.0, "CSS ACK wait (s)", "Mesh tuning",
                               "How long to wait for a CSS ACK; 0 derives it from the ACK airtime.", 0.0, 120.0)
    hold_s: float = F(150.0, "Quiet after an overheard REQ (s)", "Mesh tuning",
                      "Stay off the air this long after overhearing a REQ between two other nodes.", 0.0, 1200.0)
    link_idle_s: float = F(90.0, "OFDM link idle teardown (s)", "Mesh tuning",
                           "Tear an on-demand OFDM link down after this much silence.", 5.0, 3600.0)
    tx_tail_s: float = F(2.0, "Wait after own frame (s)", "Mesh tuning",
                         "After our own frame, wait this before backoff: the listeners' end-of-frame lag.", 0.0, 30.0)
    cw_id_hold_s: float = F(2.0, "CW ID busy hold (s)", "Mesh tuning",
                            "Ham CW ID on: carrier sense stays busy for the CW gap plus this after any burst.", 0.0, 30.0)
    id_slot_s: float = F(0.1, "Per-id backoff phase (s)", "Mesh tuning",
                         "Backoff phase per node id, id modulo 16 slots, so equal draws do not collide.", 0.0, 5.0)
    hs_init_offset_s: float = F(6.0, "Initiator window offset (s)", "Mesh tuning",
                                "Airtime windows: how far into its window the initiator starts the handshake.", 0.0, 120.0)
    ofdm_detect_period_s: float = F(5.0, "OFDM detect period (s)", "Mesh tuning",
                                    "OFDM activity detection: seconds of audio judged per check.", 0.5, 60.0)
    ofdm_detect_thr: float = F(0.5, "OFDM detect threshold", "Mesh tuning",
                               "OFDM activity detection: cyclic prefix coherence above this counts as OFDM on air.",
                               0.05, 1.0)
    blockout_role: str = F("off", "Blockout role", "Blockout",
                           "Mesh only. 'announce': at blockout_at_s after this node's mesh link starts, "
                           "broadcast an exclusive window with blockout_peer and send blockout_payload "
                           "over it (MeshNode.send_blockout). 'reply': wait to be named as the other "
                           "participant, then send blockout_payload back once (the two-way case). "
                           "'off': do nothing of our own -- a node named in someone else's announce still "
                           "mutes for the window regardless of this setting.",
                           choices=["off", "announce", "reply"])
    blockout_peer: int = F(0, "Blockout peer", "Blockout",
                           "The OTHER participant's node id (announce and reply both need this).", 0, 15)
    blockout_at_s: float = F(60.0, "Announce after (s)", "Blockout",
                             "role=announce only: seconds after this node's mesh link starts -- for "
                             "manual use (a human operator arming the feature). Ignored when "
                             "blockout_go_file is set.", 0.0, 3600.0)
    blockout_go_file: str = F("", "Announce go-file", "Blockout",
                              "role=announce only: wait for this file to exist, then announce "
                              "immediately -- no guessed delay. For a distributed test group that "
                              "already knows (via its own barrier) when every member is actually up "
                              "and listening; that synchronization belongs in the test, not as a "
                              "timer here. Empty (manual use) falls back to blockout_at_s.")
    blockout_duration_s: float = F(120.0, "Window duration (s)", "Blockout",
                                   "role=announce only: how long every other node mutes for.", 1.0, 6553.0)
    blockout_payload: str = F("blockout-demo-payload", "Payload to send", "Blockout",
                              "Text sent to blockout_peer inside the window (announce and reply both).")


@dataclasses.dataclass
class OutputConfig(_Config):
    """Where the modem's audio goes (engine/iotype.py turns this into device addresses).
    audio = the front-page devices; libsdr local = an RTL-SDR via rtl_fm (rtlsdr: connector, RX
    only, TX stays on the front-page output); gnuradio local / remote = a node of the GNU Radio
    RF medium gr_rf_medium.py (gr: connector), started here or dialled on another host."""
    io_type: str = F("audio", "I/O type", "Output",
                     "audio = the sound devices on the front page.  libsdr = receive on a local RTL-SDR (FM, "
                     "rtl_fm), transmit on the front-page output.  gnuradio = both directions on a node of the "
                     "GNU Radio RF medium.",
                     choices=["audio", "gnuradio", "libsdr"])
    sample_rate: int = F(48000, "Sample rate (Hz)", "Audio",
                         "Rate the sound devices are opened at; the CSS and OFDM modems run at it.  Audio I/O type "
                         "only: the GNU Radio medium and the RTL-SDR (rtl_fm) path always deliver 48000, and I/Q "
                         "devices have their own rate.  The OFDM handshake runs at 48000 or 44100 only.  Applies when "
                         "audio is next opened.", choices=[48000, 44100])
    tx_channels: str = F("both", "TX channels", "Audio",
                         "both = the modem signal on left and right (built-in stereo speakers); left / right = that "
                         "channel only and silence on the other, for an interface that keys the radio from the spare "
                         "channel.  Applies when audio is next opened.",
                         choices=["both", "left", "right"])
    location: str = F("local", "Location", "GNURadio / libsdr", "local = on this machine, remote = over the network.",
                      choices=["local", "remote"])
    host: str = F("127.0.0.1", "Remote IP", "GNURadio / libsdr", "Address of the remote GNURadio / libsdr end.")
    port: int = F(5601, "Port", "GNURadio / libsdr",
                  "Remote GNU Radio: this node's port on the medium (gr_rf_medium.py base port + node "
                  "index; the medium must run at 48000 S/s for the audio modems).", 1, 65535)
    gr_node: int = F(0, "Node index", "GNURadio local",
                     "Which node of the local medium this GUI is (port = base port + node).  A second GUI "
                     "on this machine takes node 1, and so on.", 0, 15)
    gr_nodes: int = F(2, "Nodes", "GNURadio local",
                      "Node ports the local medium opens when this GUI starts it.", 1, 16)
    gr_base_port: int = F(5601, "Base port", "GNURadio local", "Node 0's port on 127.0.0.1.", 1024, 65500)
    gr_format: str = F("cf32", "Wire format", "GNURadio / libsdr",
                       "cf32 = float32 I,Q (the medium's default); sc16 = int16 I,Q.  Must match the medium.",
                       choices=["cf32", "sc16"])
    gr_noise_amp: float = F(0.0, "Noise amplitude", "GNURadio local",
                            "AWGN per receiver on the local medium (0 = clean channel).", 0.0, 1.0, step=0.001)
    sdr_freq_mhz: float = F(100.0, "Frequency (MHz)", "libsdr",
                            "RTL-SDR tuning frequency for FM receive.", 24.0, 1766.0, step=0.1)
    sdr_gain_db: float = F(8.7, "Tuner gain (dB)", "libsdr",
                           "0 = tuner AGC, which clips on a coax link; 8.7 dB suits the closed laptop link.",
                           0.0, 50.0, step=0.1)
    sdr_ppm: int = F(0, "Frequency correction (ppm)", "libsdr", "", -200, 200)
    sdr_device: int = F(0, "Device index", "libsdr", "rtl_fm -d: which dongle, when several are plugged.", 0, 15)


@dataclasses.dataclass
class DiagConfig(_Config):
    """Troubleshooting capture, for sending back to the developers."""
    debug_log: bool = F(False, "Save debug log", "Capture",
                        "Timestamped engine log with versions, settings and backends.")
    wav_rx: bool = F(False, "Record received audio (WAV)", "Capture",
                     "Everything the input device delivers, while audio is open.")
    wav_tx: bool = F(False, "Record transmitted audio (WAV)", "Capture",
                     "What we played, time-aligned to the RX file.")
    event_db: bool = F(False, "Save event log (SQLite)", "Capture",
                       "Every log line and every link event (TX, RX, decodes, probes, ACKs) in events.sqlite, each "
                       "with its time and its position in the received-audio WAV.  For long runs: query it instead "
                       "of reading the log.")
    out_dir: str = F(str(Path.home() / "modemgui-diagnostics"), "Folder", "Capture", "")
    detail: str = F("detailed", "Event log detail", "Logging",
                    "basic = one short line per packet; detailed = SNR, frame and RS error counts too.",
                    choices=["basic", "detailed"])
    log_serial: bool = F(True, "Log serial port activity", "Logging",
                         "Put the virtual serial port's tx/rx lines in the log.")


@dataclasses.dataclass
class RemoteConfig(_Config):
    """TCP/IP remote control: drive the whole modem from another program or host, one text line per command."""
    enabled: bool = F(False, "Enable TCP/IP remote control", "Remote control",
                      "Listen for control connections.  Takes effect as soon as you press OK.  "
                      "There is no authentication: anyone who can reach the port controls the modem.")
    bind: str = F("127.0.0.1", "Listen address", "Remote control",
                  "127.0.0.1 = this computer only.  0.0.0.0 opens it to the whole network; do that only on a network you trust.")
    port: int = F(5555, "TCP port", "Remote control", "", 1, 65535)
    allow: str = F("", "Host filter", "Remote control",
                   "Only these clients may connect: addresses or networks, comma separated (192.168.1.20, "
                   "10.0.0.0/24, ::1).  Others are refused and logged.  Empty = any host that can reach the port.")


@dataclasses.dataclass
class HamConfig(_Config):
    """Amateur-radio station identification.  Off by default; the operator is responsible for
    meeting the ID rules of their licence (see README)."""
    ident_mode: str = F("ham", "Ident mode", "Station",
                        "ham = alphanumeric callsign and CW announce timers.  numeric = regular mode: "
                        "only the 0-15 node / peer ids (CSS and OFDM pages) identify stations; "
                        "nothing is announced.", choices=["ham", "numeric"])
    enabled: bool = F(False, "Identify this station", "Station",
                      "Transmit the callsign as set below.")
    callsign: str = F("", "Callsign", "Station", "Sent as 'DE <CALLSIGN>'.  ID mode ofdm takes 1-12 of A-Z 0-9 / -.")
    id_interval_s: float = F(600.0, "Timer 1: ID at least every (s)", "Timers",
                             "Checked on every outgoing frame; the first frame of a session counts. "
                             "600 = every 10 minutes.", 10, 7200, step=30)
    id_end_delay_s: float = F(5.0, "Timer 2: ID after the channel is quiet for (s)", "Timers",
                              "End-of-transmission ID, sent on its own once the last frame is this "
                              "old and an ID is owed.  0 = off.", 0, 600, step=1)
    id_mode: str = F("cw", "ID mode", "Mode",
                     "cw = Morse beeps after the frame.  ascii = binary-coded ASCII (AFSK) in front "
                     "of the framing.  both = ascii in front, cw after.  ofdm = an OFDM frame of its own "
                     "at the most robust RobustLink rate, about 37 bps, callsign up to 12 characters, "
                     "for OFDM links.",
                     choices=["cw", "ascii", "both", "ofdm"])
    link_id: str = F("frame", "ID on an up link", "Mode",
                     "How the ID goes once a link is up; ID mode above is the ID before the handshake.  frame = an ID "
                     "frame inside the link's own framing, on the tables in use, like an ACK frame: the link peer reads "
                     "the 12 character callsign at link speed.  robustlink = the OFDM ID at RobustLink G = 1 as a burst "
                     "of its own between frames.  cw = CW as a burst of its own between frames.",
                     choices=["frame", "robustlink", "cw"])
    id_amplitude: float = F(0.3, "ID level", "Mode", "Peak amplitude of the ID audio, 0..1.",
                            0.01, 1.0, step=0.05)
    cw_wpm: float = F(15.0, "CW speed (wpm)", "CW", "", 5, 40, step=1)
    cw_tone_hz: float = F(800.0, "CW tone (Hz)", "CW", "", 300, 3000, step=50)
    cw_gap_s: float = F(1.5, "Gap before CW (s)", "CW",
                        "Silence between the frame and the beeps; keep it longer than the receive "
                        "'burst end after quiet' so the peer finishes the data burst first.", 0, 10, step=0.1)
    ascii_baud: float = F(300.0, "ASCII baud", "Binary ASCII", "AFSK 2200/1200 Hz, 8N1.",
                          choices=[110.0, 300.0, 600.0])
    ascii_gap_s: float = F(1.25, "Gap after ASCII (s)", "Binary ASCII",
                           "Silence between the ID and the frame.  Keep it longer than the receive "
                           "'burst end after quiet' so the peer takes the ID as a burst of its own.",
                           0, 5, step=0.05)


@dataclasses.dataclass
class SerialConfig(_Config):
    """Virtual serial port: a pty with RTS/CTS on a control socket, over the active modem
    (General > Active modem).  Node/peer ids come from the CSS / OFDM pages."""
    link_path: str = F(str(Path.home() / "modem0"), "Port path", "Port",
                       "Symlink to the pty the host opens as a serial port; the RTS/CTS control "
                       "socket is this path + '.ctl'.")
    autostart: bool = F(False, "Start with audio", "Port",
                        "Open the port whenever audio is opened.")
    buffer: int = F(32, "TX buffer (bytes)", "Handshake",
                    "Bytes accepted per send; the modem raises CTS again after each.  Up to 250 on a frame-per-"
                    "send link; OFDM oneway/stream and a full-duplex p2p link take up to 1 MiB.", 1, 1 << 20)
    mode: str = F("rts", "Send trigger", "Handshake",
                  "rts = send on the RTS rising edge.  auto = send when the buffer is full or idle.  fifo = a UART "
                  "with a FIFO: CTS stays up while there is room, the next buffer follows at once (OFDM "
                  "oneway/stream, full-duplex p2p: keeps the link's window full).",
                  choices=["rts", "auto", "fifo"])
    idle_s: float = F(2.0, "Auto idle (s)", "Handshake", "auto mode: send after this long without input.",
                      0.1, 60, step=0.5)
    ack: bool = F(True, "Peer ACKs each buffer", "Reliability",
                  "Retransmit the buffer when no ACK arrives (CSS).")
    retries: int = F(3, "Retries", "Reliability", "Retransmissions before TXFAIL.", 0, 20)
    rx_host: int = F(0, "RX host filter", "Port", "Mesh only: only hand the host bytes received from this "
                     "station id; 0 = accept from any neighbour (CSS is mostly multicast/broadcast).", 0, 15)
    page_addr: str = F("off", "Page address", "Port",
                       "Hub topologies: one buffer is one page (load it, raise RTS, CTS stays low until it is "
                       "delivered or failed -- nothing queues behind it).  ascii: a page may start with '@<id>:' "
                       "(id one hex digit 0-E, or '*' = every station) naming where it goes, and a received page "
                       "starts with '@<origin>:'.  off: pages go to the hub (from the hub: to every station), "
                       "received pages arrive bare.", choices=["off", "ascii"])


@dataclasses.dataclass
class UdpConfig(_Config):
    """UDP data port: the alternative to the virtual serial port.  A sender node takes the UDP datagrams an
    encoder (ffmpeg) sends to ``listen`` and airs them on a continuous OFDM broadcast carrier (mode bcast); a
    receiver node hands what it decodes to ``dest`` (VLC, ffmpeg).  Use this or the serial port, not both."""
    autostart: bool = F(False, "Start with audio", "Port", "Open the UDP port whenever audio is opened.")
    role: str = F("send", "Role", "Port", "send = datagrams in, OFDM out.  receive = OFDM in, datagrams out.",
                  choices=["send", "receive"])
    listen_host: str = F("127.0.0.1", "Listen address", "Send", "Where the encoder sends its UDP datagrams.")
    listen_port: int = F(5000, "Listen port", "Send", "", 1, 65535)
    dest_host: str = F("127.0.0.1", "Destination address", "Receive", "Where decoded datagrams go (the player).")
    dest_port: int = F(5001, "Destination port", "Receive", "", 1, 65535)
    chunk_bytes: int = F(256, "Bytes per chunk", "Send",
                         "OFDM chunk size (2 of them are the length prefix); larger = higher net rate, but a lost chunk "
                         "costs more.  Sender and receivers must agree.", 16, 1024)
    bat_file: str = F("", "Saved BAT (JSON)", "Port",
                      "Engine config + the two BAT tables from a saved handshake.  The link comes up from it "
                      "with no handshake on the air, so a listener can join at any time.")
    sender_id: int = F(1, "Sender node id", "Receive", "", 0, 15)



@dataclasses.dataclass
class CssBcastConfig(_Config):
    """CSS broadcast port: a one-way text stream with a time code, on the virtual serial port (engine/css_bcast.py).
    The sender airs what the host writes to its tty as broadcast DATA packets, with a TIME packet every
    ``time_every`` packets; every listener writes the text to its own tty and keeps the broadcast's clock, which
    the host reads with ``TIME`` on the control socket.  No ACKs, no handshake: a listener can join at any time.
    Uses the CSS page's band, symbol and chunk settings.  Use this, the serial port or the UDP port, not two."""
    autostart: bool = F(False, "Start with audio", "Port", "Open the broadcast port whenever audio is opened.")
    role: str = F("receive", "Role", "Port", "send = tty in, CSS broadcast out.  receive = CSS in, tty out + clock.",
                  choices=["send", "receive"])
    link_path: str = F(str(Path.home() / "bcast0"), "Port path", "Port",
                       "Symlink to the pty; the control socket (TIME, STATUS) is this path + '.ctl'.")
    sender_id: int = F(1, "Sender node id", "Receive", "Only packets from this node are taken.", 0, 15)
    text_bytes: int = F(5, "Text bytes per packet", "Send",
                        "The text the host writes to the broadcast tty is aired in packets of this many bytes "
                        "(+ 2-byte header + length byte, cut into CSS chunks).  Longer = less header and preamble "
                        "overhead, but a lost frame loses the whole packet.", 1, 64)
    time_every: int = F(3, "TIME every N packets", "Send", "1 = only TIME packets.", 1, 64)
    gap_s: float = F(1.5, "Gap between packets (s)", "Send",
                     "Silence after each packet; keep it above the CSS page's 'burst end after quiet' so the "
                     "listeners' decoders re-arm for the next preamble.", 0.0, 30.0, step=0.1)
    tx_latency_s: float = F(0.0, "TX latency (s)", "Send",
                            "Played this much earlier so a TIME packet's last chirp leaves the sink on the second.", 0.0, 5.0,
                            step=0.05)

@dataclasses.dataclass
class VoiceConfig(_Config):
    """Speech over the modem: the ne0k LPC vocoder, vocoder_feasibility/README.md.  The speech side has its own
    devices, a microphone in and headphones out; the coded voice goes on air through the modem side, the front-page
    devices and Output Device > I/O type."""
    enabled: bool = F(False, "Voice channel", "Vocoder",
                      "Code the microphone and send it over the link; decode what arrives to the headphones.  The "
                      "link carries 320 ms superframes, one at a time, in place of serial port data.")
    mode: str = F("700b", "Codec mode", "Vocoder",
                  "700b = 725 bps, one 12-bit LSP stage.  900b = 925 bps, 12+8 bits.  1200b = 1200 bps, 12+10+9 "
                  "bits.  Every mode uses 40 ms groups and packs a 320 ms superframe into 29, 37 or 48 bytes.  "
                  "Pick one the link's rate carries with room to spare.",
                  choices=["700b", "900b", "1200b"])
    codebook: str = F("", "Codebook file", "Vocoder",
                      "ne0k_vq_v1.bin; blank = the one shipped beside the program.  Both ends must use the same "
                      "file.")
    mic_device: str = F("", "Microphone", "Speech audio",
                        "Speech input.  Blank = the system default input.  Not the modem's RX device.",
                        device="in")
    phones_device: str = F("", "Headphones", "Speech audio",
                           "Decoded speech output.  Blank = the system default output.  Not the modem's TX device, "
                           "or the far end hears its own voice coming back.", device="out")
    mic_gain_db: float = F(0.0, "Microphone gain (dB)", "Speech audio",
                           "Applied before the encoder.  Speech peaks near -6 dBFS code best.", -20.0, 40.0, step=1.0)
    phones_level: float = F(0.8, "Headphone level", "Speech audio", "Output scale, 0..1.", 0.0, 1.0, step=0.05)
    sidetone: bool = F(False, "Hear own coded voice", "Speech audio",
                       "While talking, play this end's own speech after encode and decode, to judge the codec.")
    talk: str = F("ptt", "Talk control", "Talk",
                  "ptt = send while the talk key or button is held.  vox = send while the microphone is above the "
                  "VOX level.  open = send all the time; for tests on a link nobody else uses.",
                  choices=["ptt", "vox", "open"])
    ptt_key: str = F("F12", "Talk key", "Talk", "Keyboard key held to talk, by its Qt name: F12, Space, Ctrl.")
    vox_db: float = F(-40.0, "VOX level (dBFS)", "Talk", "Microphone RMS that keys the voice channel.",
                      -80.0, 0.0, step=1.0)
    vox_hang_s: float = F(0.6, "VOX hang time (s)", "Talk", "Keep sending this long after the level drops.",
                          0.0, 5.0, step=0.1)
    mode_byte: bool = F(True, "Mode byte in each superframe", "Stream",
                        "Off = the mode is agreed when the link starts and each superframe is bare.  Both ends must "
                        "match.")
    lost: str = F("repeat_fade", "Lost superframe", "Stream",
                  "repeat_fade = play the last envelope again with the gain fading out over the 320 ms.  silence = "
                  "play nothing until the next good one.",
                  choices=["repeat_fade", "silence"])
    playout_ms: int = F(640, "Playout buffer (ms)", "Stream",
                        "Speech held back before playing so a late superframe still plays in time.  Two superframes "
                        "is 640.", 0, 5000)


PRESETS = {
    "Fast (POC)":   CssConfig(),
    "Robust":       CssConfig(symbol_dur=0.25, chunk_size=2),
    "Over the air": CssConfig(symbol_dur=0.5, chunk_size=2),
}

OFDM_PRESETS = {
    "Default":      {},
    "Cable / loopback": dict(snr_margin_db=6.0, max_bits_per_bin=6, isi_derate=0.0),
    "Over the air": dict(snr_margin_db=9.0, max_bits_per_bin=2, cp_ratio=0.375, isi_derate=1.0),
    "Phone line":   dict(freq_lo=400.0, freq_hi=3300.0, snr_margin_db=9.0, max_bits_per_bin=2),
}


@dataclasses.dataclass
class PortsConfig(_Config):
    """More than one channel or device at once, c89 only so far: port 0 is the station the other pages set up; ports
    1 to 3 each run an OFDM link of their own on their own RX and TX device, a second sound card, the other chain of
    a 2r2t SDR, or another channel inside the same SDR window, sdr:DEVICE,f=FREQ."""
    p1_enabled: bool = F(False, "Port 1 on", "Port 1",
                         "Run port 1 while the modem is on.  Each port is a whole OFDM station of its own.")
    p1_rx: str = F("", "Port 1 RX device", "Port 1",
                    "Any RX address: pulse:, alsa:, ca:, iq:, sdr:DEVICE,f=FREQ.  Ports on one sdr: DEVICE share "
                    "the radio: each is a channel inside its window.", device="in")
    p1_tx: str = F("", "Port 1 TX device", "Port 1", "Any TX address, with ;rf: for the TX rules.", device="out")
    p1_topology: str = F("p2p", "Port 1 topology", "Port 1", "As Modem > Topology, for this port alone.",
                          choices=["p2p", "mesh", "hub", "hub_relay"])
    p1_link_type: str = F("half", "Port 1 link type", "Port 1", "As Modem > Link type, for this port alone.",
                           choices=["half", "oneway", "stream", "arq"])
    p1_role: str = F("auto", "Port 1 role", "Port 1", "As Modem > Role, for this port alone.",
                      choices=["auto", "initiator", "responder"])
    p1_node_id: int = F(0, "Port 1 node id", "Port 1", "0 = the station's own node id.", 0, 15)
    p1_peer_id: int = F(15, "Port 1 peer id", "Port 1", "p2p: the station at the other end.", 0, 15)
    p1_hub_id: int = F(1, "Port 1 hub id", "Port 1", "hub topologies: the hub's node id on this port.", 0, 15)
    p2_enabled: bool = F(False, "Port 2 on", "Port 2",
                         "Run port 2 while the modem is on.  Each port is a whole OFDM station of its own.")
    p2_rx: str = F("", "Port 2 RX device", "Port 2",
                    "Any RX address: pulse:, alsa:, ca:, iq:, sdr:DEVICE,f=FREQ.  Ports on one sdr: DEVICE share "
                    "the radio: each is a channel inside its window.", device="in")
    p2_tx: str = F("", "Port 2 TX device", "Port 2", "Any TX address, with ;rf: for the TX rules.", device="out")
    p2_topology: str = F("p2p", "Port 2 topology", "Port 2", "As Modem > Topology, for this port alone.",
                          choices=["p2p", "mesh", "hub", "hub_relay"])
    p2_link_type: str = F("half", "Port 2 link type", "Port 2", "As Modem > Link type, for this port alone.",
                           choices=["half", "oneway", "stream", "arq"])
    p2_role: str = F("auto", "Port 2 role", "Port 2", "As Modem > Role, for this port alone.",
                      choices=["auto", "initiator", "responder"])
    p2_node_id: int = F(0, "Port 2 node id", "Port 2", "0 = the station's own node id.", 0, 15)
    p2_peer_id: int = F(15, "Port 2 peer id", "Port 2", "p2p: the station at the other end.", 0, 15)
    p2_hub_id: int = F(1, "Port 2 hub id", "Port 2", "hub topologies: the hub's node id on this port.", 0, 15)
    p3_enabled: bool = F(False, "Port 3 on", "Port 3",
                         "Run port 3 while the modem is on.  Each port is a whole OFDM station of its own.")
    p3_rx: str = F("", "Port 3 RX device", "Port 3",
                    "Any RX address: pulse:, alsa:, ca:, iq:, sdr:DEVICE,f=FREQ.  Ports on one sdr: DEVICE share "
                    "the radio: each is a channel inside its window.", device="in")
    p3_tx: str = F("", "Port 3 TX device", "Port 3", "Any TX address, with ;rf: for the TX rules.", device="out")
    p3_topology: str = F("p2p", "Port 3 topology", "Port 3", "As Modem > Topology, for this port alone.",
                          choices=["p2p", "mesh", "hub", "hub_relay"])
    p3_link_type: str = F("half", "Port 3 link type", "Port 3", "As Modem > Link type, for this port alone.",
                           choices=["half", "oneway", "stream", "arq"])
    p3_role: str = F("auto", "Port 3 role", "Port 3", "As Modem > Role, for this port alone.",
                      choices=["auto", "initiator", "responder"])
    p3_node_id: int = F(0, "Port 3 node id", "Port 3", "0 = the station's own node id.", 0, 15)
    p3_peer_id: int = F(15, "Port 3 peer id", "Port 3", "p2p: the station at the other end.", 0, 15)
    p3_hub_id: int = F(1, "Port 3 hub id", "Port 3", "hub topologies: the hub's node id on this port.", 0, 15)
    iso_01: str = F("mute", "Ports 0 and 1", "TX against the other ports",
                       "independent = full duplex across the two, nothing in common.  mute = while one transmits the other's receiver is muted.  turns = one transmits at a time across the two, and neither while the other hears a burst.  It depends on the hardware: one board or two, shared or separate antennas, filters, spacing.", choices=["independent", "mute", "turns"])
    iso_02: str = F("mute", "Ports 0 and 2", "TX against the other ports",
                       "As ports 0 and 1.", choices=["independent", "mute", "turns"])
    iso_03: str = F("mute", "Ports 0 and 3", "TX against the other ports",
                       "As ports 0 and 1.", choices=["independent", "mute", "turns"])
    iso_12: str = F("mute", "Ports 1 and 2", "TX against the other ports",
                       "As ports 0 and 1.", choices=["independent", "mute", "turns"])
    iso_13: str = F("mute", "Ports 1 and 3", "TX against the other ports",
                       "As ports 0 and 1.", choices=["independent", "mute", "turns"])
    iso_23: str = F("mute", "Ports 2 and 3", "TX against the other ports",
                       "As ports 0 and 1.", choices=["independent", "mute", "turns"])
    bridge: str = F("off", "Bridge", "Topology across ports",
                    "off = each port alone.  repeat = every message heard on one port goes out on every other once, a "
                    "repeater chain east and west.  mesh = a mesh broadcast-plane frame heard on one port goes out on "
                    "the others once, by the plane's own hop count and duplicate check.  hub_backbone = this node is "
                    "a client on the backbone port and the hub on the others: pages for another cell go up the "
                    "backbone, pages for its own spokes go down.",
                    choices=["off", "repeat", "mesh", "hub_backbone"])
    backbone_port: int = F(1, "Backbone port", "Topology across ports", "bridge hub_backbone: the port it is a client on.",
                           0, 3)


@dataclasses.dataclass
class IqConfig(_Config):
    """Complex-baseband OFDM on an I/Q device (``iq:`` connector, GNU Radio medium, an SDR).

    The ``iq`` profile: 200 ksps complex, the occupied band +-50 kHz around the carrier (a 100 kHz
    channel with guard), n_fft 256 -> 781.25 Hz carrier spacing and a 64-sample (320 us) cyclic
    prefix.  The taper is kept at CP/4 (0.08 ms = 16 samples): ofdm_cxdem windows at taper + CP/2
    and the config clamps the taper to CP/2, which would leave zero ISI margin (COMPLEX_BB.md).
    Both ends must agree on every field in "PHY"; the probe only settles the bit loading."""
    node_id: int = F(1, "Node id", "Link", "", 0, 255)
    peer_id: int = F(2, "Peer id", "Link", "", 0, 255)
    fs: int = F(200000, "Sample rate (complex sps)", "PHY",
                "Must equal the I/Q device / GNU Radio medium rate.", 50000, 2000000,
                [200000, 250000, 400000, 521000, 1000000])
    band_lo: float = F(-50000.0, "Band low (Hz, baseband)", "PHY", "Signed: below the carrier.", -1e6, 1e6)
    band_hi: float = F(50000.0, "Band high (Hz, baseband)", "PHY", "Signed: above the carrier.", -1e6, 1e6)
    n_fft: int = F(256, "FFT size", "PHY", "", choices=[64, 128, 256, 512, 1024, 2048])
    cp_ratio: float = F(0.25, "Cyclic prefix (fraction of n_fft)", "PHY", "", 0.0625, 0.5, step=0.0625)
    taper_ms: float = F(0.08, "Symbol taper (ms)", "PHY",
                        "Keep <= CP/4: the demodulator windows at taper + CP/2.", 0.0, 10.0, step=0.01)
    pilot_spacing: int = F(8, "Pilot spacing (carriers)", "PHY", "", 2, 32)
    dc_null: bool = F(True, "Leave the DC carrier empty", "PHY",
                      "An SDR's LO leak and DC offset sit on bin 0.")
    sync_period: int = F(32, "SYNC symbol every N data symbols", "PHY", "", 1, 256)
    ecc_bytes: int = F(16, "Reed-Solomon parity bytes per chunk", "PHY", "", 0, 64)
    chunk_bytes: int = F(2040, "Payload bytes per frame", "PHY",
                         "Sequence number and RS parity go on top.  Parity is sized so one lost OFDM symbol is "
                         "correctable (~176 B at 64-QAM whatever the chunk), so bigger frames amortise it: "
                         "141 / 282 / 339 / 357 kbit/s at 256 / 1020 / 2040 / 4080 B (64-QAM, gapless, 200 k).  "
                         "A short message is NUL-padded to a whole frame.", 32, 4080)
    ctl_chunk_bytes: int = F(512, "Payload bytes per control frame", "PHY",
                             "Control messages (PING, BAT, READY, POLL, STAT) at the base table go in frames of "
                             "this size instead of chunk_bytes: a 2040 B QPSK frame lasts 0.24 s on iq-hf, long "
                             "enough for a 0.5 Hz two-ray fade to move its notches mid-frame (hf-moderate lost 6 "
                             "of 8 POLLs).  0 = chunk_bytes (the old frames).  Both ends must agree.", 0, 4080)
    ctl_repeat_s: float = F(0.0, "Send each POLL / STAT twice, this far apart (s)", "PHY",
                            "Time diversity for the ARQ control frames on a fading channel: the copy goes this "
                            "long after the first (same seq; the receiver drops whichever arrives second).  On "
                            "hf-moderate (0.5 Hz fade) one 512 B frame got through ~65 % of the time, either of "
                            "two 0.6 s apart ~90 %; 0.3 s apart the fades are still correlated.  0 = once.", 0.0, 5.0)
    seq_bytes: int = F(2, "Sequence number bytes", "PHY", "", 1, 4)
    frame_gap_ms: float = F(20.0, "Gap between frames (ms)", "PHY", "", 0.0, 1000.0)
    gapless: bool = F(True, "Frames back to back within a burst", "PHY",
                      "One frame gap before and after a burst, none between its frames.  Off: a gap after "
                      "every frame (20 ms default: 256 B frames 59 vs 141 kbit/s at 64-QAM).")
    max_cfo_bins: int = F(16, "CFO search range (carriers)", "Receive",
                          "Integer CFO searched, +- this many carrier spacings (781 Hz each at 200 k / 256).", 0, 64)
    sc_threshold: float = F(0.25, "SC metric threshold", "Receive", "", 0.05, 0.95, step=0.05)
    sc_ncc_min: float = F(0.10, "SC matched-filter minimum", "Receive", "", 0.0, 0.95, step=0.05)
    fec: str = F("2/3", "Inner FEC", "PHY",
                 "K=7 convolutional code (133, 171) with soft-decision Viterbi between the RS and the mapper, "
                 "bit-interleaved over the frame.  Buys ~4-5 dB (the bit loading spends 4 / 3 / 2.5 dB of the "
                 "margin at 1/2 / 2/3 / 3/4); costs the rate in air time.  none = the RS-only frame of steps 4-10.",
                 choices=["none", "1/2", "2/3", "3/4"])
    window: str = F("mid", "FFT window position", "Receive",
                    "mid: the middle of the ISI-free stretch (echo up to cp/2 - taper, timing slack both ways).  "
                    "late: cp_len - 2 samples (echo up to cp - 2*taper - 2, ~2x as long; a late sync costs ISI).",
                    choices=["mid", "late"])
    track: bool = F(True, "Track between SYNCs", "Receive",
                    "Decision-directed: the phase falls back on the data when the pilots disagree (dead or "
                    "noisy pilots) and the channel estimate follows a fade between SYNC symbols.")
    iterate: int = F(0, "Decoder-aided re-estimation passes", "Receive",
                     "Prototype (2026-11-15, off by default): a frame whose RS decode fails is re-encoded from the "
                     "Viterbi output (and every RS codeword that did decode), H is refit per carrier from the "
                     "neighbouring symbols' re-encoded cells, and the frame is decoded again, up to this many "
                     "times.  Needs an inner code; frames that decode first time are untouched.", 0, 8)
    iterate_win: int = F(2, "Re-estimation window (+- symbols)", "Receive",
                         "Per-carrier time window of the refit: short follows a fast fade, long averages noise.",
                         1, 16)
    erasures: bool = F(True, "Erasure decoding", "Receive",
                       "A frame the errors-only RS decode cannot correct is retried with its least reliable bytes "
                       "(decision distance, dead carriers by |H|) erased: up to twice the correction on a notched "
                       "or noisy carrier.  Off = errors-only, as before 2026-11-14.")
    default_bits: int = F(2, "Bits per carrier before a probe", "Bit loading",
                          "Every data carrier, until a probe has measured the channel.", choices=[1, 2, 3, 4, 6])
    snr_margin_db: float = F(7.0, "SNR margin (dB)", "Bit loading",
                             "Subtracted before ofdm_allocate (floors 4/7/12.5/14/21 dB for BPSK..64-QAM, 8-PSK at 12.5 are "
                             "raw).  7 dB: 30/30 frames just above every 16/64-QAM step (6 dB loses "
                             "frames at the QPSK edge, 3 dB loses up to half at each step).", 0.0, 20.0)
    max_bits: int = F(6, "Most bits per carrier", "Bit loading", "", choices=[1, 2, 3, 4, 6])
    probe_syms: int = F(64, "Probe periodic symbols", "Bit loading", "", 8, 1024)
    meas_syms: int = F(32, "Probe measurement symbols", "Bit loading", "", 0, 1024)
    max_rtd_s: float = F(15.0, "Longest round trip allowed for (s)", "Link",
                         "Before the probe exchange has measured the round-trip delay, probe retries back off "
                         "(3, 6, 12 s ...) up to this, and the exchange's time budget is sized from it.  After "
                         "the first answer every retry / wait is sized from the MEASURED round trip.  15 s covers "
                         "speaker+mic (~0.3 s), G.711 paths (1-2 s) and a ham satellite hop (5+ s one way).",
                         0.5, 120.0, step=0.5)
    arq_rounds: int = F(8, "ARQ rounds per message", "Link",
                        "send_reliable: after the data and a POLL, the receiver answers with a bitmap of the frames "
                        "it holds and the missing ones are sent again, up to this many rounds (POLL-only rounds "
                        "when no answer comes count too).  0 = fire and forget.", 0, 64)
    reprobe_s: float = F(60.0, "Re-probe interval (s)", "Link",
                         "ARQ: the receiver asks for a fresh probe (STAT flag) this often, and at once when a table "
                         "update left carriers at 0 bits, then sends the probe's table: carriers come back and bits go "
                         "up when the channel recovers.  0 = never.", 0.0, 3600.0, step=5.0)
    duplex: str = F("full", "Duplex", "Link",
                    "full: keep receiving while we transmit (a mix-minus medium, FDD, or an SDR with "
                    "cancellation).  half: RX blocks captured during our own TX are zeroed (a radio that hears "
                    "itself).", choices=["full", "half"])
    excise: bool = F(True, "Notch narrowband interferers", "Receive",
                     "Stationary tones standing 12 dB over their spectral neighbourhood are notched (one carrier "
                     "wide) before the sync and the probe; a constant 2.6 ms delay either way.")
    lbt: bool = F(False, "Listen before talk", "Link",
                  "Before a burst, wait (up to lbt_max_s) until the last 20 ms of RX are within 6 dB of the noise "
                  "floor, plus a random 0-50 ms backoff.  For shared channels; off on a point-to-point link.")
    lbt_max_s: float = F(2.0, "LBT longest wait (s)", "Link", "", 0.0, 30.0, step=0.5)
    papr_clip_db: float = F(0.0, "PAPR clip (dB over RMS)", "Level",
                            "Clip each burst at this many dB over its RMS and filter the clipping noise back into "
                            "the occupied band (2 passes).  ~8 dB buys a few dB of PA headroom; 0 = off.",
                            0.0, 15.0, step=0.5)
    callsign: str = F("", "Station ID callsign", "Ident",
                      "Sent as CW (on/off keyed carrier at ident_hz) before the first burst and every ident_s.  "
                      "Required on amateur bands (e.g. FCC 97.119: every 10 minutes and at the end).")
    ident_s: float = F(600.0, "Station ID interval (s)", "Ident", "", 30.0, 3600.0, step=30.0)
    ident_wpm: float = F(20.0, "Station ID speed (wpm)", "Ident", "", 5.0, 40.0)
    ident_hz: float = F(25000.0, "Station ID offset (Hz)", "Ident", "Baseband offset of the CW carrier.",
                        -100000.0, 100000.0)
    tx_rms: float = F(0.2, "TX RMS level (full scale 1.0)", "Level",
                      "Complex RMS of every burst; OFDM peaks run ~10 dB above it, so 0.2 stays clear of "
                      "an sc16 / ADC full scale.", 0.001, 0.7, step=0.01)
    block: int = F(4000, "I/Q block (samples)", "Engine", "20 ms at 200 ksps.", 256, 65536)

# Named I/Q profiles: IqConfig field overrides.  "iq" is the defaults themselves (200 ksps, +-50 kHz).
IQ_PROFILES = {
    "iq": {},
    # Multipath: CP 0.5 x 256 = 640 us and the late window: echoes to ~470 us (impair "echo": 50 + 200 us).
    "iq-echo": {"cp_ratio": 0.5, "window": "late"},
    # HF-like long echoes: 512-point FFT (390 Hz carriers), CP 0.5 = 1.28 ms, late window: echoes to ~1.1 ms
    # (impair "echo-isi" / "hf-moderate": 1 ms).  Half the carrier spacing also halves the CFO range in Hz.
    "iq-hf": {"n_fft": 512, "cp_ratio": 0.5, "window": "late", "ctl_repeat_s": 0.6},
}


def iq_profile(name: str = "iq", **over) -> IqConfig:
    """``IqConfig`` for a named profile, with field overrides on top."""
    if name not in IQ_PROFILES:
        raise KeyError(f"unknown I/Q profile {name!r}; have {sorted(IQ_PROFILES)}")
    d = IqConfig().to_dict()
    d.update(IQ_PROFILES[name])
    d.update(over)
    return IqConfig.from_dict(d)


def iq_device_cfg(rate: int, node_id: int, peer_id: int) -> IqConfig:
    """IqConfig for the complex modem on a stereo sound card or SDR audio: the device rate is the complex sample
    rate and the band stays 8 % inside +-rate/2 (the card's anti-alias roll-off)."""
    rate = int(rate)
    edge = float(int(rate * 0.42))
    return iq_profile("iq", fs=rate, band_lo=-edge, band_hi=edge, block=max(256, rate // 50),
                      node_id=node_id, peer_id=peer_id)
