# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Amateur-radio station identification ("ham mode").

Two timers drive it, both on the TX path in ``Session.play`` so CSS, OFDM and mesh all get it:

* ``id_interval_s``  -- no more than this long between IDs while transmitting.  The first transmission of a session
  is an ID (an OFDM link sends it on its own before its first handshake burst); after that nothing is owed until a
  transmission would reach the interval mark (it ends within ``ID_MARGIN_S`` of it, or past it): that one carries
  or is preceded by the ID.
* ``id_end_delay_s`` -- only when such an ID fell due on a burst that could not carry it (a timed slot, ``inline=False``)
  and the caller found no slot for it: once the channel has been quiet this long, it is sent on its own (the
  "end of transmission" ID).  0 turns it off.

The ID itself is sent as ``id_mode``:

* ``cw``    -- Morse tone *after* the frame, separated by ``cw_gap_s`` of silence so the peer's burst
  detector ends the data burst first and sees the beeps as a burst of their own.
* ``ascii`` -- binary-coded ASCII in front of the frame, as AFSK (8N1, LSB first):
  ``SYN SYN STX "DE <CALL>" ETX``, then ``ascii_gap_s`` of silence, then the normal framing.
* ``both``  -- both of the above.
* ``ofdm``  -- an OFDM frame of its own in front of the frame: the handshake modem's RobustLink message MSG_IDENT,
  body = the callsign, 1-12 of A-Z 0-9 / -, always at the most robust step: one bit over the whole band, about
  37 bps.  Behind the key-up lead tone, then ``ascii_gap_s`` of silence.  An OFDM receiver decodes it with
  ``try_decode_msg`` and logs ``DE <CALL>``; a 12-character callsign is about 7 s on the air.  CSS links do not
  decode it.

No Qt here: the UI and the CLI edit ``HamConfig`` and hand it over.
"""
from __future__ import annotations

import threading
import time

import numpy as np

from .modemcfg import HamConfig

MORSE = {
    "A": ".-", "B": "-...", "C": "-.-.", "D": "-..", "E": ".", "F": "..-.", "G": "--.", "H": "....",
    "I": "..", "J": ".---", "K": "-.-", "L": ".-..", "M": "--", "N": "-.", "O": "---", "P": ".--.",
    "Q": "--.-", "R": ".-.", "S": "...", "T": "-", "U": "..-", "V": "...-", "W": ".--", "X": "-..-",
    "Y": "-.--", "Z": "--..", "0": "-----", "1": ".----", "2": "..---", "3": "...--", "4": "....-",
    "5": ".....", "6": "-....", "7": "--...", "8": "---..", "9": "----.", "/": "-..-.", "-": "-....-",
    "?": "..--..", ".": ".-.-.-",
}
SYN, STX, ETX = 0x16, 0x02, 0x03
ASCII_MARK_HZ, ASCII_SPACE_HZ = 2200.0, 1200.0       # Bell 202 pair: inside a phone line
LEADER_S = 0.1
KEYUP_TONE_HZ = 1000.0      # the steady lead tone OFDM puts before a frame (ofdm_link.keyup): never an ID
CW_TONE_TOL_HZ = 100.0      # a CW ID must sit this close to the configured cw_tone_hz
MIN_MARK_S = 0.015          # shortest key-down decode_cw takes as an element
HEARD_DEDUP_S = 5.0         # several listeners (announce, one link per peer) see the same burst
ID_MARGIN_S = 30.0          # a transmission ending this close to the id_interval_s mark (or past it) needs the ID first
                            # (a tenth of the interval when that is shorter)


def _hs():
    from .ofdm_link import _imports
    return _imports()[0]


def ofdm_id_frame(call: str, fs: int, band=None, amplitude: float = 0.6) -> np.ndarray:
    """MSG_IDENT on RobustLink at G = 1, scaled like a handshake message (scale_hs_tx).  No key-up lead."""
    H = _hs()
    audio = H.make_msg_audio(fs, H.MSG_IDENT, 0, H.ident_body(call), band)
    audio, _ = H.scale_hs_tx(audio, amplitude, fs, is_probe=False, band=band)
    return np.asarray(audio, np.float32)


def ofdm_id_air_s(fs: int, band=None) -> tuple[float, float]:
    """Airtime of an OFDM ID frame for the shortest and the longest callsign, without the key-up lead."""
    key = (fs, band)
    if key not in _AIR:
        H = _hs()
        _AIR[key] = tuple(len(H.make_msg_audio(fs, H.MSG_IDENT, 0, b"A" * n, band)) / fs
                          for n in (1, H.IDENT_MAX_CALL))
    return _AIR[key]


_AIR: dict = {}


def decode_ofdm_id(pcm: np.ndarray, fs: int, band=None):
    """(callsign, end) for an OFDM ID in ``pcm``: end = the sample index just past the frame.  None when there is none."""
    H = _hs()
    st: dict = {}
    got = H.try_decode_msg(np.asarray(pcm, np.float64), fs, rates=(fs,), band=band, fast_ok=False, stats_out=st)
    if not got or got[1] != H.MSG_IDENT:
        return None
    call = H.ident_call(got[3])
    if call is None:
        return None
    air = len(H.make_msg_audio(fs, H.MSG_IDENT, got[2], got[3], band))
    return call, int(st.get("frame_start", 0)) + air


def after_keyup(x: np.ndarray, fs: int) -> int:
    """Index where a key-up lead tone at the start of ``x`` ends: 0 when none starts within its first 0.3 s."""
    hop = int(0.05 * fs)
    win = np.hanning(hop)

    def tone(k: int) -> bool:
        s = np.abs(np.fft.rfft(x[k:k + hop] * win)) ** 2
        pk = int(s.argmax())
        return abs(pk * fs / hop - KEYUP_TONE_HZ) <= 50 and s[max(0, pk - 2):pk + 3].sum() > 0.6 * s.sum()

    k = 0
    while k + hop <= min(len(x), int(0.3 * fs)) and not tone(k):
        k += hop
    if k + hop > min(len(x), int(0.3 * fs)):
        return 0
    while k + hop <= len(x) and tone(k):
        k += hop
    return k


def id_text(call: str) -> str:
    return f"DE {call.strip().upper()}"


def cw_audio(text: str, fs: int, wpm: float, tone_hz: float, amp: float) -> np.ndarray:
    """Morse keying with 5 ms raised-cosine edges (no key clicks).  PARIS timing: dot = 1.2/wpm."""
    dot = int(round(1.2 / max(wpm, 1.0) * fs))
    ramp = min(int(0.005 * fs), dot // 2)
    edge = 0.5 - 0.5 * np.cos(np.pi * np.arange(ramp) / max(ramp, 1))

    def tone(n: int) -> np.ndarray:
        t = np.sin(2 * np.pi * tone_hz * np.arange(n) / fs)
        env = np.ones(n)
        env[:ramp], env[n - ramp:] = edge, edge[::-1]
        return amp * t * env

    out: list[np.ndarray] = []
    for w, word in enumerate(text.upper().split()):
        if w:
            out.append(np.zeros(7 * dot))
        for ci, ch in enumerate(word):
            code = MORSE.get(ch)
            if not code:
                continue
            if ci:
                out.append(np.zeros(3 * dot))
            for si, sym in enumerate(code):
                if si:
                    out.append(np.zeros(dot))
                out.append(tone(dot if sym == "." else 3 * dot))
    return np.concatenate(out).astype(np.float32) if out else np.zeros(0, np.float32)


def ascii_bytes(call: str) -> bytes:
    return bytes([SYN, SYN, STX]) + id_text(call).encode("ascii", "replace") + bytes([ETX])


def ascii_audio(call: str, fs: int, baud: float, amp: float) -> np.ndarray:
    bits: list[int] = []
    for b in ascii_bytes(call):
        bits += [0] + [(b >> i) & 1 for i in range(8)] + [1]     # start, 8 data LSB first, stop
    spb = fs / baud
    idx = np.minimum((np.arange(int(len(bits) * spb)) / spb).astype(int), len(bits) - 1)
    levels = np.concatenate([np.ones(int(LEADER_S * fs), np.int8), np.array(bits, np.int8)[idx],
                             np.ones(int(0.5 * spb), np.int8)])
    freq = np.where(levels == 1, ASCII_MARK_HZ, ASCII_SPACE_HZ)
    phase = 2 * np.pi * np.cumsum(freq) / fs                    # continuous phase across bits
    return (amp * np.sin(phase)).astype(np.float32)


def decode_ascii(pcm: np.ndarray, fs: int, baud: float) -> str | None:
    """Recover the ID text from ``ascii_audio`` output (or the same heard back off the air)."""
    spb = fs / baud

    def bit(pos: int, n: int) -> int:
        """Mark or space over the n samples at ``pos`` (1 past the end of the audio)."""
        seg = pcm[max(pos, 0):pos + n]
        if len(seg) < n:
            return 1
        k = np.arange(n)
        mark = abs(np.dot(seg, np.exp(-2j * np.pi * ASCII_MARK_HZ * k / fs)))
        space = abs(np.dot(seg, np.exp(-2j * np.pi * ASCII_SPACE_HZ * k / fs)))
        return int(mark >= space)

    quarter, step = max(int(spb / 4), 8), max(int(spb / 16), 1)
    pos, out = 0, bytearray()
    while pos + quarter < len(pcm):
        if bit(pos, quarter) == 1:                      # idle (mark): keep looking for a start bit
            pos += step
            continue
        edge = pos
        while edge > 0 and bit(edge - step, quarter) == 0:
            edge -= step
        word = [bit(edge + int((i + 0.25) * spb), max(int(spb / 2), 8)) for i in range(10)]
        if word[0] != 0 or word[9] != 1:
            pos += step
            continue
        out.append(sum(b << i for i, b in enumerate(word[1:9])))
        pos = edge + int(9.5 * spb)
        if out[-1] == ETX:
            break
    if STX in out and ETX in out:
        return out[out.index(STX) + 1:out.index(ETX)].decode("ascii", "replace")
    return None


def decode_cw(pcm: np.ndarray, fs: int, tone_hz: float | None = None) -> str | None:
    """Read Morse out of a burst.  The dot length is the shortest key-down; the burst must be a
    narrow tone (anything wide-band, such as a modem frame, is not CW)."""
    if len(pcm) < fs // 4:
        return None
    spec = np.abs(np.fft.rfft(pcm * np.hanning(len(pcm)))) ** 2
    freqs = np.fft.rfftfreq(len(pcm), 1 / fs)
    peak = freqs[int(np.argmax(spec))]
    near = spec[np.abs(freqs - peak) <= 60].sum() / max(spec.sum(), 1e-12)
    if near < 0.7 or (tone_hz and abs(peak - tone_hz) > CW_TONE_TOL_HZ):
        return None
    # A keyup lead tone (or two of them beating against each other on a shared line) is narrow too, and its
    # envelope fluctuations read as "E"/"T" strings.  Unless the CW tone itself is set to that pitch, a tone
    # at the keyup pitch is not an ID.
    if abs(peak - KEYUP_TONE_HZ) <= 50 and not (tone_hz and abs(tone_hz - KEYUP_TONE_HZ) <= 50):
        return None
    w = max(int(0.004 * fs), 1)
    env = np.convolve(np.abs(pcm), np.ones(w) / w, "same")
    on = env > 0.25 * env.max()
    edges = np.flatnonzero(np.diff(on.astype(int))) + 1
    runs = np.diff(np.concatenate([[0], edges, [len(on)]]))
    state = bool(on[0])
    # a key-down shorter than any real CW element (50 wpm dot = 24 ms) is a click or the edge of the next burst's
    # keyup tone; taken for the dot, one such blip read every element as a dash ("T T T")
    min_mark = int(MIN_MARK_S * fs)
    marks = [r for i, r in enumerate(runs) if (i % 2 == 0) == state and r >= min_mark]
    if not marks:
        return None
    # The dot length from the short end of the marks, not the single shortest one: a SIP jitter-buffer
    # insert (~1026 samples of silence) inside an element splits it into a mark and a 15-20 ms stub, and a
    # stub taken for the dot read every element after it as a dash (5071: "T T T T T N T T ...").
    q = float(np.percentile(marks, 25))
    dot = float(np.median([m for m in marks if 0.5 * q <= m < 2 * q]))
    # ...and bridge a gap far shorter than any element space (a dropout, not keying), so the split element
    # reads as one again; what is left shorter than half a dot is a click
    seq: list[list] = []                                  # [is_mark, length]
    for r in runs:
        if seq and not state and r < 0.4 * dot and seq[-1][0]:
            seq[-1][1] += r                                # the gap joins the mark before it...
        elif seq and state and seq[-1][0]:
            seq[-1][1] += r                                # ...and so does the mark after it
        else:
            seq.append([state, r])
        state = not state
    inv = {v: k for k, v in MORSE.items()}
    out, code = "", ""
    for is_mark, r in seq:
        if is_mark and r < max(min_mark, 0.5 * dot):
            pass
        elif is_mark:
            code += "." if r < 2 * dot else "-"
        elif code and r >= 2 * dot:
            out += inv.get(code, "?"); code = ""
            if r >= 5 * dot:
                out += " "
    if code:
        out += inv.get(code, "?")
    return out.strip() or None


MAX_ID_BURST_S = 30.0


def heard_ident(pcm: np.ndarray, fs: int, bauds=(300.0, 110.0, 600.0), tone_hz: float | None = None):
    """Is this burst another station's ID?  ('ascii'|'cw', text) or None.  Cheap for anything
    that is not: long bursts are skipped and ASCII needs the mark-tone leader first."""
    n = len(pcm)
    if n < fs // 4 or n > MAX_ID_BURST_S * fs:
        return None
    pcm = np.asarray(pcm, np.float32)
    lead = pcm[int(0.02 * fs):int(0.02 * fs) + int(0.06 * fs)]
    if len(lead) == int(0.06 * fs):
        k = np.arange(len(lead))
        pm = abs(np.dot(lead, np.exp(-2j * np.pi * ASCII_MARK_HZ * k / fs)))
        ps = abs(np.dot(lead, np.exp(-2j * np.pi * ASCII_SPACE_HZ * k / fs)))
        if pm > 4 * ps and pm > 0.2 * len(lead) * float(np.abs(lead).max()):
            for b in bauds:
                t = decode_ascii(pcm, fs, b)
                if t:
                    return "ascii", t
    t = decode_cw(pcm, fs, tone_hz)
    return ("cw", t) if t else None


class Identifier:
    """Owned by a Session.  ``wrap`` is called with every outgoing frame; a background thread
    sends the end-of-transmission ID.

    ``channel_busy`` is a hook for a MAC layer that shares the medium with other transmitters
    (mesh CSMA): the background timer defers the standalone end-of-transmission ID while it
    returns True, rather than keying over someone else's traffic.  Unset (the default) for a
    point-to-point link with nothing else on the channel."""

    def __init__(self, session, cfg: HamConfig | None = None, log=lambda m: None) -> None:
        self.session, self.cfg, self.log = session, cfg or HamConfig(), log
        self.channel_busy = lambda: False
        self.ofdm_band = None                               # id_mode ofdm: the OFDM link's (freq_lo, freq_hi)
        self.ofdm_amp = 0.6                                 # ... and its amplitude, OfdmConfig.amplitude
        self._lock = threading.Lock()
        self._last_id: float | None = None
        self._owed = False
        self._tx_end = 0.0
        self.heard: list[tuple[float, str, str]] = []       # (monotonic, kind, text) from other stations
        self.sent: list[tuple[float, str, str]] = []        # (monotonic, mode, reason)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- audio ---------------------------------------------------------------

    def _fs(self) -> int:
        return self.session.spec.rate

    def _active(self) -> bool:
        return bool(self.cfg.enabled and self.cfg.callsign.strip())

    def cw(self) -> np.ndarray:
        c = self.cfg
        return cw_audio(id_text(c.callsign), self._fs(), c.cw_wpm, c.cw_tone_hz, c.id_amplitude)

    def ascii(self) -> np.ndarray:
        c = self.cfg
        return ascii_audio(c.callsign, self._fs(), c.ascii_baud, c.id_amplitude)

    def ofdm(self, lead: bool = True) -> np.ndarray:
        """The OFDM ID frame, behind the session's key-up lead tone unless ``lead`` is False: a caller that keys
        it up itself."""
        try:
            pcm = ofdm_id_frame(self.cfg.callsign, self._fs(), self.ofdm_band, self.ofdm_amp)
        except ValueError as e:                     # a callsign MSG_IDENT cannot carry still goes out, as binary ASCII
            if not getattr(self, "_ofdm_said", False):
                self._ofdm_said = True
                self.log(f"ident: {e}; sent as binary ASCII")
            return self.ascii()
        if not lead:
            return pcm
        from .ofdm_link import keyup_lead
        n = int(keyup_lead(self.session) * self._fs())
        amp = float(np.max(np.abs(pcm))) if len(pcm) else 0.3
        pad = amp * np.sin(2 * np.pi * KEYUP_TONE_HZ * np.arange(n) / self._fs())
        return np.concatenate([pad.astype(np.float32), pcm])

    def _gap(self, s: float) -> np.ndarray:
        return np.zeros(int(s * self._fs()), np.float32)

    def standalone(self, lead: bool = True) -> np.ndarray:
        """The ID by itself: what the end-of-transmission and manual IDs send.  ``lead`` as for ``ofdm``."""
        m, parts = self.cfg.id_mode, []
        if m == "ofdm":
            return self.ofdm(lead)
        if m in ("ascii", "both"):
            parts += [self.ascii()]
        if m == "both":
            parts += [self._gap(self.cfg.ascii_gap_s)]
        if m in ("cw", "both"):
            parts += [self.cw()]
        return np.concatenate(parts)

    # -- TX path -------------------------------------------------------------

    def _due_at(self, now: float, air: float) -> bool:
        iv = self.cfg.id_interval_s
        return self._last_id is None or now + air + min(ID_MARGIN_S, 0.1 * iv) >= self._last_id + iv

    def due(self, air: float = 0.0) -> bool:
        """Timer 1: an ID must go out before (or with) a transmission of ``air`` seconds: nothing sent yet, or that
        transmission would end at or within ID_MARGIN_S (a tenth of a short interval) of the id_interval_s mark."""
        return self._active() and self._due_at(time.monotonic(), air)

    def mark_sent(self, reason: str, samples: int) -> None:
        """Book an ID the caller is about to play itself (OFDM window slots)."""
        now = time.monotonic()
        with self._lock:
            self._last_id, self._owed = now, False
            self._tx_end = max(self._tx_end, now) + samples / self._fs()
            self.sent.append((now, self.cfg.id_mode, reason))
        self.log(f"ident {self.cfg.callsign.upper()} sent ({self.cfg.id_mode}, {reason})")

    def wrap(self, samples: np.ndarray, inline: bool = True) -> np.ndarray:
        """Put the ID around ``samples`` when the interval timer says one is due.  ``inline=False``
        is for timed protocols that cannot take extra audio: a due ID is then owed (the caller finds its own slot,
        else timer 2 sends it); inside the interval nothing is owed."""
        if not self._active():
            return samples
        now = time.monotonic()
        with self._lock:
            due = self._due_at(now, len(samples) / self._fs())
            if not (inline and due):
                self._owed = self._owed or due
                out = samples
            else:
                m, c = self.cfg.id_mode, self.cfg
                pre = (np.concatenate([self.ascii(), self._gap(c.ascii_gap_s)]) if m in ("ascii", "both")
                       else np.concatenate([self.ofdm(), self._gap(c.ascii_gap_s)]) if m == "ofdm" else None)
                post = np.concatenate([self._gap(c.cw_gap_s), self.cw()]) if m in ("cw", "both") else None
                out = np.concatenate([x for x in (pre, samples, post) if x is not None])
                self._last_id, self._owed = now, False
                self.sent.append((now, m, "interval"))
                self.log(f"ident {c.callsign.upper()} sent ({m}, with frame)")
            self._tx_end = max(self._tx_end, now) + len(out) / self._fs()
        return out

    def rearm(self) -> None:
        """The frame the last interval ID rode on was lost (no ACK): put the ID on the next frame.
        Sent once per ``id_interval_s``, a collided ID would otherwise go unheard for that long."""
        with self._lock:
            self._last_id = None

    def send_now(self, reason: str = "manual") -> float:
        """Transmit the ID on its own.  Returns its airtime."""
        if not self.cfg.callsign.strip():
            raise ValueError("no callsign set")
        pcm = self.standalone()
        self.mark_sent(reason, len(pcm))
        self.session.play_raw(pcm)
        # the transmit end, as ofdm_link.keyup marks it: the next burst keeps OWN_GAP_S after the ID, so receivers
        # see the ID as a burst of its own
        self.session._keyup_end = max(getattr(self.session, "_keyup_end", 0.0), time.monotonic()) + len(pcm) / self._fs()
        return len(pcm) / self._fs()

    # -- receive ----------------------------------------------------------------

    def note_heard(self, burst: np.ndarray, fs: int, emit=None, tail_from: int | None = None) -> bool:
        """True when ``burst`` is another station's ID (logged, remembered, not for the modem).
        Runs whether or not our own ham mode is on: hearing an ID costs nothing.

        ``tail_from``: OFDM and CSS never intermix, so when the caller knows ``burst`` could be
        its OWN (or anyone's) keyup tone glued onto a wideband OFDM frame (see ofdm_link.keyup,
        KEYUP_LEAD_S), it passes the sample index where that tone could plausibly end.
        decode_cw's narrowband spectral-concentration check can be fooled by the tone's
        energy for the WHOLE burst even though the frame after it is wideband; requiring the
        tail past that index to look narrowband on its own too is what tells a real CW/ASCII id
        apart from a keyup artifact -- a genuine id is never keyup-prefixed, so this never clips
        one short."""
        tone_hz = self.cfg.cw_tone_hz if self.cfg.enabled else None
        hit = heard_ident(burst, fs, tone_hz=tone_hz)
        if hit and tail_from is not None and tail_from < len(burst):
            if not heard_ident(burst[tail_from:], fs, tone_hz=tone_hz):
                return False
        if not hit:
            return False
        kind, text = hit
        now = time.monotonic()
        with self._lock:
            if any(k == kind and t == text and now - ts < HEARD_DEDUP_S for ts, k, t in self.heard):
                return True                        # the same burst through another listener: already logged
            self.heard.append((now, kind, text))
        self.log(f"ident heard ({kind}): {text}")
        if emit:
            emit(f"ID heard: {text} ({kind})")
        return True

    def note_heard_ofdm(self, call: str, emit=None) -> bool:
        """Log another station's OFDM ID (MSG_IDENT); False when the same one was logged moments ago."""
        text, now = id_text(call), time.monotonic()
        with self._lock:
            if any(k == "ofdm" and t == text and now - ts < HEARD_DEDUP_S for ts, k, t in self.heard):
                return False
            self.heard.append((now, "ofdm", text))
        self.log(f"ident heard (ofdm): {text}")
        if emit:
            emit(f"ID heard: {text} (ofdm)")
        return True

    def hear_ofdm(self, pcm: np.ndarray, fs: int, band=None, emit=None) -> int | None:
        """Decode an OFDM ID out of ``pcm`` and log it.  The index just past it, or None when there is none."""
        got = decode_ofdm_id(pcm, fs, band)
        if not got:
            return None
        self.note_heard_ofdm(got[0], emit)
        return got[1]

    # -- end-of-transmission timer ---------------------------------------------

    def start(self) -> None:
        self._stop.clear()
        if not self._thread or not self._thread.is_alive():
            self._thread = threading.Thread(target=self._timer, name="ident-timer", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(2.0)
            self._thread = None

    def reset(self) -> None:
        with self._lock:
            self._last_id, self._owed, self._tx_end = None, False, 0.0

    def _timer(self) -> None:
        while not self._stop.wait(0.25):
            c = self.cfg
            if not (self._active() and c.id_end_delay_s > 0):
                continue
            with self._lock:
                fire = self._owed and time.monotonic() >= self._tx_end + c.id_end_delay_s
            if fire:
                if self.channel_busy():                  # someone else is on the air: wait, don't key over it
                    continue
                try:
                    self.send_now("end of transmission")
                except Exception as e:                  # audio closed under us: try again next lap
                    self.log(f"ident failed: {e}")
