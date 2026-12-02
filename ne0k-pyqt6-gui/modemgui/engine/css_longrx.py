# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Live CSS receive: the multi-tier matched-filter decoder runs over EVERY RX sample, at every symbol length.

There is no level gate in front of it and no lighter "streaming only" path.  A level gate only opens on
chirps that already stand out of the room wideband; the matched filter pulls them out 20-35 dB under it
(B*T processing gain), so gating short-circuits the whole receiver (2026-11-18, laptops at distance: 0.3 s
went 0/4 live and 4/4 on the same audio with the gate held open).  Level is carrier sense only (CssLink).

Every RX sample goes, as it arrives, to:

* ``css_pll_c.TrkStream`` -- the running chirp-tracker PLL bank (one grid per station heard, our own TX
  schedule, carrier sense, ppm against our clock).
* one always-running ``css_decoder.decode_longsym_mf`` per frame geometry (a ``_Scanner``): it scans the
  dead air for chirps itself (two-stage CFAR acquisition), then holds the symbol grid and keeps scanning
  with the grid (whole-symbol re-phase when a new transmission starts at another phase).  The decode
  tiers, with the clock in focus at each:

  1. PLL active: the current symbol on the historic grid fit (t0, samples/symbol): the CSS clock.
  2. Each symbol searched in a predicted window (+-track_search), with a 12-slice matched filter.
  3. PLL lost or in doubt (a CRC failure; weak / off-grid symbols counted as doubt): re-scan the
     failed chunk's own audio -- least-confident-symbol chase, whole-symbol search with a local grid
     refit, preamble offset +-1 -- and re-centre the live grid on what the chunk says
     (css_decoder ``mf_rescan``).
  4. Chunk still missing at the end of the transmission (a CRC-failed chunk, a gap in the chunk numbers,
     fewer chunks than the transmission could hold, or chirps with no frame read at all): a batch
     re-scan of that transmission's audio on the finisher thread, merged by chunk number.  The live
     scanners never wait for it.
  5. Still missing: the chunk / packet is declared lost.

Where a transmission starts and ends is the DECODER's call, not a level: it opens on chirps the matched
filter finds (two strong symbols, a preamble or a frame) and ends after ``hang_s`` worth of weak symbols.
Chunks are reassembled into css_modem packets by chunk number (chunk 0 starts a packet).  Bit 7 of a frame's
seq byte marks its packet's last chunk: that chunk ends the packet, which is handed up the moment it is whole.
With CssConfig.last_flag the network marks every packet, and one that ends without the mark was cut by a fade
while its sender was still on the air: it is dropped, never delivered or ACKed.

The short header-only frame geometry (CssConfig.short_frames) gets its own scanner, so an ACK decodes as
it arrives too; a packet both read (the main scanner's tier 4 also tries the short geometry) is
delivered once.  With CssConfig.short_crc the short frames carry their own CRC mask: the main scanner never
passes one, it skips the tier 3 rescue on a failed frame whose head is a valid short frame, and nothing maps a
main-geometry read back to a short frame.
"""
from __future__ import annotations

import binascii
import collections
import itertools
import json
import math
import queue
import threading
import time
import zlib
from pathlib import Path
from typing import Callable

import numpy as np

from . import cpustats

# decoder log lines worth a GUI log line (the rest -- MIC_SN per symbol etc. -- are dropped)
_LOG_PREFIX = ("MF_ACQUIRE", "MF_RESCAN", "MF_FRAME_ERROR", "MF_RELOCK", "MF_FOLD", "MF_PREV", "MF ERROR", "hook error")
_SEED_MAX_AGE_S = 1800.0         # a measured clock older than this is not used as a seed
_AUDIO_CAP_S = 1200.0            # tier 4 keeps at most this much of one transmission
_OPEN_STRONG = 2                 # consecutive strong symbols that open a transmission
# After a frame, a symbol this far under that frame's SNR is weak to the end rule and to the chunk count.  The
# room whitener's 8 s median PSD is mostly the sender's chirp for a few seconds after a loud burst, and the noise
# it shapes reads strong just over the floor.  The sender's next frame does not arrive 10 dB under the one just
# read, and when the frame itself is within 10 dB of the floor the rule changes nothing.
END_DROP_DB = 10.0


class _QStream:
    """The decoder's input: read(n) blocks until n samples arrived (or the stream was closed)."""

    def __init__(self) -> None:
        self._q: collections.deque = collections.deque()
        self._n = 0
        self._closed = False
        self.waiting = False          # the reader is blocked for more input (tests pace on it)
        self._cv = threading.Condition()

    @property
    def pending(self) -> int:
        return self._n

    def push(self, x: np.ndarray) -> None:
        with self._cv:
            self._q.append(x); self._n += len(x)
            self._cv.notify()

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def read(self, n: int):
        with self._cv:
            while self._n < n and not self._closed:
                self.waiting = True
                self._cv.wait(0.5)
            self.waiting = False
            take = min(n, self._n)
            out, got = [], 0
            while got < take:
                a = self._q.popleft()
                if got + len(a) > take:
                    k = take - got
                    self._q.appendleft(a[k:]); a = a[:k]
                out.append(a); got += len(a)
            self._n -= got
        return (np.concatenate(out) if out else np.zeros(0, np.float32)), False


class _ArrayStream(_QStream):
    def __init__(self, x: np.ndarray) -> None:
        super().__init__()
        self.push(np.asarray(x, np.float32))
        self.close()


def _packets(chunks: list[dict]) -> list[dict]:
    """Chunk records in arrival order -> packets {seq: data}: chunk 0, a number that goes back, or any chunk after
    a last-chunk mark starts one."""
    out: list[dict] = []
    for f in chunks:
        s = int(f["seq"])
        if (not out or s == 0 or s in out[-1]["chunks"] or s < max(out[-1]["chunks"])
                or _last(out[-1]) is not None):
            out.append({"chunks": {}, "recs": []})
        out[-1]["chunks"][s] = bytes.fromhex(f["bytes_hex"])
        out[-1]["recs"].append(f)
    return out


def _rescued(rec: dict) -> bool:
    """The chunk passed its CRC only through a rescue: flipped symbols, a refit, a previous-frame or tier 4
    re-read.  Each rescue tries many readings, so its CRC-16 pass is far weaker evidence than a clean one."""
    return str(rec.get("source", "mf")) not in ("mf", "tier4_mf")


def _last(p: dict) -> int | None:
    """The chunk that carries the last-chunk mark (bit 7 of the seq byte), or None: the sender does not mark
    (css.last_flag off) or the marked chunk was not read."""
    marked = [int(r["seq"]) for r in p["recs"] if r.get("last")]
    return max(marked) if marked else None


def _seq_raw(p: dict, s: int) -> int:
    """The seq byte chunk ``s`` went out with: its number, plus the last-chunk mark when set."""
    return next((int(r.get("seq_raw", s)) for r in p["recs"] if int(r["seq"]) == s), s)


def _gaps(p: dict) -> list[int]:
    have = p["chunks"]
    return [s for s in range(0, max(have) + 1) if s not in have] if have else [0]


class _Burst:
    """One transmission as a scanner saw it: from the first chirps it found to hang_s of weak symbols."""

    def __init__(self, n: int, a0: int) -> None:
        self.n, self.a0, self.a1 = n, a0, a0
        self.chunks: list[dict] = []
        self.errors: list[dict] = []
        self.rescans = {"ok": 0, "lost": 0}
        self.strong = 0
        self.preambles = 0
        self.tier4_added = 0
        self.grid_sps: float | None = None
        self.t0 = time.monotonic()


class _Scanner(threading.Thread):
    """One always-running decode_longsym_mf over the RX stream, for one frame geometry.  Its hooks (this
    thread) track the clock and cut the stream into transmissions; a finished one goes to the finisher."""

    def __init__(self, rx: "CssLongRx", info: str, tag: str, base: int, primary: bool) -> None:
        super().__init__(name=f"css-scan-{tag}", daemon=True)
        self.rx, self.info, self.tag, self.base, self.primary = rx, info, tag, base, primary
        self.q = _QStream()
        self.pushed = 0
        self.burst: _Burst | None = None
        self._strong_run = 0
        self._weak_run = 0
        self._weak_from = 0                # symbol the current weak run started on
        self._weak_from_g = 0              # ... and its RX index
        self._frame_end: int | None = None # symbol the last frame (read or CRC-failed) of this burst ended on
        self._frame_snr = 0.0              # that frame's SNR, dB: the end rule's reference (END_DROP_DB)
        self.grid_sps: float | None = None
        self.symbols = 0
        self.exited = False
        conf = json.loads(Path(info).read_text())
        # this geometry's frame, run-in included: a header-only frame is far shorter than the main one
        self.frame_syms = (int(conf.get("training_symbols", 0)) + len(conf.get("preamble") or [0] * 13)
                           + int(conf.get("frame_symbols", conf.get("base_bits", 48))))
        self.train_syms = int(conf.get("training_symbols", 0))

    def push(self, x: np.ndarray) -> None:
        self.pushed += len(x)
        self.q.push(x)

    def end(self) -> None:
        self.q.close()

    @property
    def read_abs(self) -> int:
        """Absolute RX index this scanner has read up to (it lags the feed when the CPU is busy)."""
        return self.base + self.pushed - self.q.pending

    # -- transmissions (this thread) ---------------------------------------------------------------
    def _open(self, abs_: int) -> _Burst:
        if self.burst is None:
            rx = self.rx
            rx.bursts += 1
            # reach back over the training run-in and preamble the first strong symbol may sit behind
            self.burst = _Burst(rx.bursts, max(0, self.base + abs_ - rx.lead_n))
            if self.primary:
                rx.emit_link("sync", -1, time.monotonic(), time.monotonic(),
                             f"chirps found, grid {rx.ppm(self.grid_sps):+.0f} ppm")
        return self.burst

    def _close(self, abs_: int) -> None:
        b = self.burst
        if b is None:
            return
        b.a1 = self.base + abs_
        self.rx._burst_done(self, b)       # takes its audio while the open burst still pins it in the ring
        self.burst = None
        self._frame_end = None

    # -- decoder hooks (this thread) ---------------------------------------------------------------
    def _print(self, *a, **k) -> None:
        line = " ".join(str(x) for x in a)
        if self.primary and line.startswith(_LOG_PREFIX):
            self.rx.log(f"css mf[{self.tag}]: {line[:200]}")

    def _on_symbol(self, s: dict) -> None:
        self.grid_sps = s["grid_sps"]
        self.symbols += 1
        if s["strong"] and not (self._frame_end is not None
                                and float(s.get("snr_db", 0.0)) < self._frame_snr - END_DROP_DB):
            self._strong_run += 1
            self._weak_run = 0
            if self.burst is None and self._strong_run >= _OPEN_STRONG:
                self._open(s["abs"] - (_OPEN_STRONG - 1) * self.rx.sps_eff)
            if self.burst is not None:
                self.burst.strong += 1
                self.burst.grid_sps = s["grid_sps"]
        else:
            self._strong_run = 0
            self._weak_run += 1
            if self._weak_run == 1:
                self._weak_from = int(s["sym"])
                self._weak_from_g = self.base + int(s["abs"])
            if self.burst is not None and self._weak_run >= self.rx.hang_syms and self._ended(s):
                self._close(s["abs"])
        if self.primary:
            self.rx._clock_update(s, self.burst is not None)

    def _ended(self, s: dict) -> bool:
        """hang_s of weak symbols: is that the END of the transmission, or a fade / an interferer inside it?
        Frames go back to back, so a transmission ends right after a frame, and only once the next frame's
        training run-in has had time to show and did not (a tier 3 grid refit leaves a few weak symbols
        right after a frame on a transmission that goes on: 2026-11-18 Mac at 0.3 s, 5 of them).  Weak
        symbols that began inside a frame, or in the run-in after one, are an interruption -- a fade, an
        interferer -- and the burst stays open (its chunks stay one packet: there is no length field to
        tell a cut packet from a whole one) until a whole frame period of weak symbols says the sender is
        gone.  Chirps with no frame structure found at all end on the plain hang."""
        b = self.burst
        rx = self.rx
        if self._weak_run >= rx.hang_syms + self.frame_syms:
            return True
        if self._weak_run >= rx.end_syms and rx._other_frame_ended(self.tag, self._weak_from_g):
            # the other geometry read a frame that ended where these weak symbols began: that frame was the
            # transmission's last, read here through this geometry's layout (an ACK sent right behind a DATA
            # keeps the main scanner collecting a frame far longer than the ACK, never in reach of the rule below)
            return True
        if self._frame_end is None:
            return b.preambles == 0
        return (s.get("state") != "COLLECT" and self._weak_from - self._frame_end <= 2
                and self._weak_run >= rx.end_syms)

    def _on_event(self, e: dict) -> None:
        k = e["event"]
        rx = self.rx
        now = time.monotonic()
        if k == "preamble":
            self._open(int(e.get("abs", 0)) if "abs" in e else self._last_abs()).preambles += 1
            if self.primary:
                rx.clock["state"] = "locked"
        elif k in ("frame", "frame_error"):
            # end_sym: a tier 3 refit that found the real preamble later than the live lock reports the
            # frame where it ended, not where the live count stood (2026-11-19: short frames after digital
            # silence, refit_off+20, left the burst open ~7 s and the REQ/ACK late)
            self._frame_end = int(e.get("end_sym", e.get("sym", 0)))
            self._frame_snr = float(e.get("snr_db", 0.0))
        if k == "frame_error" and e.get("reason") != "alias":
            # an alias is a short frame read through this geometry: the short scanner reads it, nothing is lost
            if self.burst is not None:
                # where the failed frame's preamble began and where the frame ended, RX index
                end = self.base + int(e.get("at", self._last_abs()))
                self.burst.errors.append(dict(e, g=end, g_pre=end - (self.frame_syms - self.train_syms) * rx.sps_eff))
            if self.primary:
                rx.clock["state"] = "doubt"
        elif k == "rescan":
            if self.burst is not None:
                self.burst.rescans["ok" if e["ok"] else "lost"] += 1
            if self.primary:
                rx.clock["state"] = "locked" if e["ok"] else "doubt"
                if e["ok"]:
                    rx.emit_link("phase", -1, now, now, f"tier3 rescan recovered chunk ({e['how']})")
        elif k == "relock" and self.primary:
            rx.emit_link("phase", -1, now, now, f"mf relock {e['delta']:+d} smp")
        elif k == "cadence_drop" and self.primary:
            rx.clock["state"] = "coast"

    def _last_abs(self) -> int:
        return max(0, self.rx.fed - self.base - self.q.pending)

    def _on_frame(self, f: dict) -> None:
        f = dict(f, t=time.time(), g=self.base + int(f.get("at_sample", self._last_abs())), geom=self.tag)
        self.rx._note_frame(f["g"] - (self.frame_syms - self.train_syms) * self.rx.sps_eff, f["g"], self.tag)
        if self.primary and int(f["seq"]) == 0 and self.burst is not None and self.burst.chunks:
            # chunk 0 starts a packet, so the chunks the open transmission holds are whole packets: close it where
            # this frame began and open a new one for this packet.  Packets aired back to back with short gaps,
            # a CSS broadcast stream, never show hang_s of weak symbols in a row (noise symbols in a 1.5 s gap
            # read strong now and then), and would otherwise stay one transmission until the stream stops.
            start = max(f["g"] - self.base - self.frame_syms * self.rx.sps_eff, self.burst.a0 - self.base)
            moved = min(self.burst.strong, self.frame_syms)     # this frame's strong symbols, counted before it read
            self.burst.strong -= moved
            self._close(start)
            b = self._open(start)
            b.strong += moved
        else:
            b = self._open(f["g"] - self.base)
        b.chunks.append(f)
        rx = self.rx
        rx.log(f"css rx chunk {f['seq']} [{self.tag}] via {f.get('source', 'mf')} snr={f.get('snr_db', 0):.1f}dB "
               f"grid {rx.ppm(f.get('grid_sps')):+.1f} ppm doubt={f.get('doubt', 0)}")
        now = time.monotonic()
        rx.emit_link("lock", -1, now, now, f"chunk {f['seq']}")
        if self.primary and f.get("last"):
            # the marked last chunk completes its packet: hand it up now, not at the end of the transmission.
            # The burst keeps the chunks; delivering them again at close is a duplicate the registry drops.
            p = _packets(b.chunks)[-1]
            if not _gaps(p):
                rx._deliver(self, b, p)
        if not self.primary and int(f["seq"]) == 0:
            # a header-only frame is a whole packet (2 bytes, one chunk): hand it up now rather than at the end
            # of the transmission, which may be much later -- an OFDM handshake that starts right after an ACK
            # keeps throwing up "strong" symbols (2026-11-19: the bystander never heard the ACK, its hold ran
            # out).  The burst keeps the chunk; delivering it again at close is a duplicate the registry drops.
            rx._deliver(self, b, {"chunks": {0: bytes.fromhex(f["bytes_hex"])}, "recs": [f]})

    def cfg(self, info: str, stream, live: bool, name: str) -> dict:
        rx = self.rx
        c = {"info": info, "input_stream": stream, "fs": rx.fs, "timeout_sec": 1e7,
             "result_out": str(rx.work / f"mf_{name}.json"), "mf_dedupe_seqs": False,
             "print": self._print if live else (lambda *a, **k: None),
             "mf_grid_sps_seed": rx._seed(),
             # Segment trim 2 of 12, not the decoder's auto 4 (sized for the firmware's wake mode, which this
             # modem never sends: per-frame preambles).  With the whitener and the impulse-aware chase doing the
             # impulse work, trim 4 only cost sensitivity: 2026-11-19 laptop ladder 22/22 vs 21/22, real-mic
             # cases 7/7 vs 6/7, room corpus +1 frame, no losses.  rx.dec still wins.
             "mf_seg_trim": 2, **rx.dec}
        if rx.short_crc and info == rx.info:
            c["mf_alias_info"] = rx.info_short
        if live:
            c.update(on_symbol=self._on_symbol, on_event=self._on_event, on_frame=self._on_frame,
                     mf_continuous=True)
        return c

    def run(self) -> None:
        rx = self.rx
        try:
            with cpustats.stage("decode"):
                rx.decoder_mod().decode_longsym_mf(self.cfg(self.info, self.q, True, f"scan_{self.tag}"),
                                                   stop_event=rx.stop_event)
        except Exception as e:                          # the decoder must never kill RX
            rx.log(f"css mf[{self.tag}]: scanner error: {e}")
        finally:
            self.exited = True
            if self.burst is not None:
                self._close(self._last_abs())


class CssLongRx:
    """The CSS receiver: feed / skip / tx_onset / busy / trk / clock, plus ``stop``.  Nothing outside it
    starts or ends a decode: the scanners run from construction to ``stop``."""

    can_skip = False                 # every sample is decoded: there is no "skip the DSP" mode

    def __init__(self, cfg, info_path: str, info_short: str | None, *, node_id: int, hear_own: bool,
                 log: Callable[[str], None], emit: Callable, emit_link: Callable, decoded_cls,
                 unpack: Callable, decoder_mod: Callable, work: Path, dec: dict | None = None,
                 stop_event: threading.Event | None = None, track: bool = True) -> None:
        self.cfg, self.node_id, self.hear_own = cfg, node_id, hear_own
        self.log, self.emit, self.emit_link = log, emit, emit_link
        self.Decoded, self.unpack, self.decoder_mod = decoded_cls, unpack, decoder_mod
        self.info, self.info_short, self.work = info_path, info_short, Path(work)
        self.dec = dict(dec or {})
        self.stop_event = stop_event or threading.Event()
        conf = json.loads(Path(info_path).read_text())
        self.fs = int(cfg.fs)
        self.sps = int(self.fs * float(conf["symbol_dur"]))
        self.sps_eff = self.sps + int(round(self.sps * float(conf.get("symbol_gap_frac", 0.0))))
        fsym = int(conf.get("frame_symbols", conf.get("base_bits", 48)))
        head = int(conf.get("training_symbols", 0)) + len(conf.get("preamble") or [0] * 13)
        self.frame_syms = head + fsym
        self.head_syms = head
        self.crc_bytes = int(conf.get("crc_bytes", 4))
        self.last_flag = bool(getattr(cfg, "last_flag", False))   # a packet without a marked last chunk is cut
        sconf = json.loads(Path(info_short).read_text()) if info_short else {}
        self.short_chunk = int(sconf.get("chunk_size", 0))
        # css.short_crc: the short geometry's CRC carries its own mask, so the main scanner never passes a short
        # frame, and one it fails on is recognised as such and not rescued: decoder mf_alias_info
        self.short_crc = bool(int(sconf.get("crc_xor", 0)))
        train = int(conf.get("training_symbols", 0))
        self.frame_s = self.frame_syms * self.sps_eff / self.fs
        # a transmission ends after this many weak symbols in a row (hang_s, at least 3 symbols)
        self.hang_syms = max(3, int(math.ceil(float(getattr(cfg, "hang_s", 1.0)) * self.fs / self.sps_eff)))
        # ... after a frame: the next frame's run-in must have failed to show (see _Scanner._ended)
        self.end_syms = max(self.hang_syms, train)
        # tier 4 reaches back this far before the first chirps found (training + preamble + margin)
        self.lead_n = (head + 2) * self.sps_eff + self.fs // 2
        self.lock = threading.Lock()
        self.trk = None
        if track:
            import css_pll_c
            self.trk = css_pll_c.TrkStream(self.fs, float(conf["symbol_dur"]), float(conf["f_min"]),
                                           float(conf["f_max"]), float(conf.get("symbol_gap_frac", 0.0)),
                                           on_chirp=self._on_chirp, on_event=self._on_trk_event)
        self.busy_changes = 0
        self.counts = {"OWN": 0, "PEER": 0, "ECHO": 0, "UNKNOWN": 0}
        self.peer_clock: dict[int, tuple[float, float]] = {}   # src -> (samples/symbol, monotonic)
        self._last_clock: tuple[float, float] | None = None
        # the live CSS clock: what the main scanner's grid (tier 1) says right now
        self.clock = {"state": "idle", "grid_sps": None, "ppm": None, "sym": None, "t": None,
                      "trk_ppm": None}
        self.fed = 0
        self.skipped = 0
        self.bursts = 0
        self.tier4_runs = 0
        self.restarts = 0
        # RX audio for tier 4: (abs index, block), kept back to the oldest open transmission
        self._audio: collections.deque = collections.deque()
        self._audio_lock = threading.Lock()
        # packets delivered recently, so the short scanner and tier 4 never hand the same one up twice
        self._delivered: collections.deque = collections.deque(maxlen=64)
        self._frame_pre: collections.deque = collections.deque(maxlen=256)   # preamble start of every frame read
        self._frame_ends: collections.deque = collections.deque(maxlen=64)   # (RX index it ended at, geometry)
        self._fin_q: queue.Queue = queue.Queue()
        self._fin = threading.Thread(target=self._finisher, name="css-fin", daemon=True)
        self._fin.start()
        self.scanners: list[_Scanner] = []
        self._start_scanners()
        self.log(f"css rx: continuous multi-tier MF receiver (tiers 1-5, no level gate) on "
                 f"{len(self.scanners)} geometr{'y' if len(self.scanners) == 1 else 'ies'} + chirp tracker, "
                 f"sps={self.sps} sps_eff={self.sps_eff} frame {self.frame_s:.1f}s "
                 f"end after {self.end_syms} weak symbols")

    def _start_scanners(self) -> None:
        geoms = [("main", self.info, True)] + ([("short", self.info_short, False)] if self.info_short else [])
        for tag, info, primary in geoms:
            s = _Scanner(self, info, tag, self.fed, primary)
            self.scanners.append(s)
            s.start()

    def ppm(self, grid_sps) -> float:
        return float("nan") if not grid_sps else (float(grid_sps) / self.sps_eff - 1) * 1e6

    @property
    def session(self):
        """The main scanner (kept for the INFO / test surface that knew one decode session)."""
        return self.scanners[0] if self.scanners else None

    @property
    def _synced(self) -> bool:
        return self.clock["state"] in ("tracking", "locked")

    # -- feeding (css-rx thread) ---------------------------------------------------------------------
    def feed(self, samples: np.ndarray, tx_active: bool) -> None:
        x = np.asarray(samples, np.float32)
        live = self.hear_own or not tx_active
        y = x if live else np.zeros_like(x)
        with self.lock, cpustats.stage("pll"):
            if self.trk is not None:
                self.trk.push(x)
        for i, s in enumerate(self.scanners):
            if s.exited and not self.stop_event.is_set():   # a decoder that died is replaced, never left dead
                self.restarts += 1
                self.log(f"css rx: scanner {s.tag} exited, restarting at {self.fed / self.fs:.1f}s")
                s = _Scanner(self, s.info, s.tag, self.fed, s.primary)
                self.scanners[i] = s
                s.start()
            s.push(y)
        with self._audio_lock:
            self._audio.append((self.fed, y))
            # keep what tier 4 may still need: back over the lead of anything a scanner has not read yet (a
            # scanner behind real time has not opened its transmission yet) and of every open transmission
            keep = min(s.read_abs for s in self.scanners) - max(self.lead_n, 2 * self.fs)
            open_a0 = [s.burst.a0 for s in self.scanners if s.burst is not None]
            if open_a0:
                keep = min(keep, min(open_a0))
            keep = max(keep, self.fed + len(y) - int(_AUDIO_CAP_S * self.fs))
            while len(self._audio) > 1 and self._audio[1][0] <= keep:
                self._audio.popleft()
        self.fed += len(x)

    def _audio_span(self, a0: int, a1: int) -> tuple[int, np.ndarray]:
        with self._audio_lock:
            parts = [(i, blk) for i, blk in self._audio if i + len(blk) > a0 and i < a1]
        if not parts:
            return a0, np.zeros(0, np.float32)
        start = max(a0, parts[0][0])
        x = np.concatenate([blk for _, blk in parts])
        return start, x[start - parts[0][0]:a1 - parts[0][0]]

    def skip(self, n: int) -> None:
        """Samples that never reached this receiver (dropped upstream): the tracker's index moves on.  The
        scanners re-acquire on their own; nothing here skips decoding on purpose."""
        if n > 0 and self.trk is not None:
            with self.lock:
                self.trk.skip(n)
            self.skipped += n

    def tx_onset(self, rx_index: int, pcm: np.ndarray) -> None:
        from .css_stream import chirp_dirs
        first, dirs = chirp_dirs(pcm, self.fs, self.cfg.f_min, self.cfg.f_max, self.cfg.symbol_dur,
                                 self.sps, self.sps_eff)
        if dirs and self.trk is not None:
            with self.lock:
                self.trk.tx(rx_index + first, dirs)

    def busy(self) -> bool:
        """Carrier sense from the decoders: the tracker hears chirps, or a scanner is inside a transmission."""
        return ((self.trk is not None and self.trk.busy)
                or any(s.burst is not None for s in self.scanners))

    def backlog_s(self) -> float:
        """Audio queued ahead of the slowest scanner (it falls behind when the CPU cannot keep up)."""
        return max((s.q.pending for s in self.scanners), default=0) / self.fs

    def state(self) -> str:
        return (f"scan={'+'.join(s.tag for s in self.scanners)} bursts={self.bursts} tier4={self.tier4_runs} "
                f"backlog={self.backlog_s():.1f}s restarts={self.restarts}")

    def _seed(self) -> float | None:
        now = time.monotonic()
        best = [v for v in self.peer_clock.values() if now - v[1] < _SEED_MAX_AGE_S]
        if self._last_clock and now - self._last_clock[1] < _SEED_MAX_AGE_S:
            best.append(self._last_clock)
        if best:
            return max(best, key=lambda v: v[1])[0]
        if self.clock.get("trk_ppm") is not None:                # nothing decoded yet: the tracker's estimate
            return self.sps_eff * (1 + self.clock["trk_ppm"] * 1e-6)
        return None

    def burst_end(self) -> None:
        """Kept for callers of the old gated receiver: the scanners decide where transmissions end."""

    def stop(self, drain: bool = False) -> None:
        """``drain``: end of the audio, not an abort -- the scanners read to the end, close what they have
        open and the finisher runs tier 4 on it (offline replays and tests); otherwise stop now."""
        if not drain:
            self.stop_event.set()
        for s in self.scanners:
            s.end()
        for s in self.scanners:
            s.join(None if drain else 10.0)
        self._fin_q.put(None)
        self._fin.join(None if drain else 30.0)
        self.stop_event.set()

    def _clock_update(self, s: dict, in_burst: bool) -> None:
        c = self.clock
        c.update(grid_sps=s["grid_sps"], ppm=self.ppm(s["grid_sps"]), sym=s["sym"], t=time.monotonic(),
                 te=s["te"], snr_db=s["snr_db"])
        if in_burst and c["state"] in ("acquiring", "coast", "idle") and s["strong"]:
            c["state"] = "tracking"

    # -- end of a transmission ------------------------------------------------------------------------
    def _burst_done(self, sc: _Scanner, b: _Burst) -> None:
        """Scanner thread: hand the finished transmission (with its audio) to the finisher."""
        if b.grid_sps and sc.primary:
            self._last_clock = (float(b.grid_sps), time.monotonic())
            if self.clock["state"] != "idle":
                self.clock["state"] = "coast"
        audio = None
        if sc.primary and self._want_tier4(b, _packets(b.chunks)):
            audio = self._audio_span(b.a0, b.a1 + self.sps_eff)
        # no waiting on the short-frame scanner: it hands each header-only frame up the moment it reads it, which
        # is before this transmission's hang can end, so _finish already sees it as covered.  (Waiting for its
        # burst to close held DATA back for as long as an OFDM exchange kept that burst open.)
        self._fin_q.put((sc, b, audio))

    def _note_frame(self, pre: int, end: int, tag: str) -> None:
        with self._audio_lock:
            self._frame_pre.append(pre)
            self._frame_ends.append((end, tag))

    def _other_frame_ended(self, tag: str, g: int) -> bool:
        """A frame read by a scanner other than ``tag`` ended within 3 symbols of RX index ``g``."""
        m = 3 * self.sps_eff
        with self._audio_lock:
            return any(t != tag and abs(e - g) <= m for e, t in self._frame_ends)

    def _errors(self, b: _Burst) -> list[dict]:
        """The transmission's live CRC failures that no frame accounts for.  A frame read by either scanner whose
        preamble starts inside a failed frame's span is what the failed read was: a header-only frame read through
        the main geometry, which locks on the same preamble, or the real frame the decoder found in a lost frame's
        window.  The frame before it ends where it starts and the frame after it starts after it ends, so neither
        counts."""
        m = 3 * self.sps_eff
        with self._audio_lock:
            pres = list(self._frame_pre)
        return [e for e in b.errors if "g" not in e
                or not any(e["g_pre"] - m <= q <= e["g"] - m for q in pres)]

    def _want_tier4(self, b: _Burst, pkts: list[dict]) -> bool:
        if self._errors(b) or any(_gaps(p) for p in pkts):
            return True
        expected = b.strong // max(1, self.frame_syms)
        if not pkts:
            # chirps but no frame read at all: worth a re-scan once there was room for a preamble
            return b.preambles > 0 or b.strong >= self.head_syms
        return len(b.chunks) < expected

    def _finisher(self) -> None:
        while True:
            item = self._fin_q.get()
            if item is None:
                return
            sc, b, audio = item
            try:
                self._finish(sc, b, audio)
            except Exception as e:
                self.log(f"css mf[{sc.tag}]: finish error: {e}")

    def _finish(self, sc: _Scanner, b: _Burst, audio) -> None:
        pkts = _packets(b.chunks)
        if audio is not None and not self.stop_event.is_set():
            if not pkts and self._covered(b.a0, b.a1):
                pass                       # the short scanner already delivered what this transmission held
            else:
                self._tier4(sc, b, pkts, *audio)
        for p in pkts:
            self._deliver(sc, b, p)
        if not pkts and audio is not None:
            if not self._covered(b.a0, b.a1):
                self.log(f"css mf[{sc.tag}]: transmission {(b.a1 - b.a0) / self.fs:.1f}s, {b.strong} strong "
                         f"symbols, {b.preambles} preamble(s): no chunks decoded (tier 5)")
                now = time.monotonic()
                self.emit_link("err", -1, now, now, "no frames decoded")

    def _tier4(self, sc: _Scanner, b: _Burst, pkts: list[dict], start: int, x: np.ndarray) -> None:
        """Batch re-scan of the whole transmission, merged into the live packets by chunk number."""
        t = time.perf_counter()
        self.tier4_runs += 1
        pad = np.zeros(self.fs, np.float32)
        x = np.concatenate([pad, x, pad])
        dec = self.decoder_mod()
        found: list[dict] = []
        infos = [self.info] + ([self.info_short] if self.info_short else [])
        for (info, shift), k in zip(itertools.product(infos, (0.0, 0.5)), itertools.count()):
            got: list[dict] = []
            lead = int(shift * self.sps_eff)
            y = np.concatenate([np.zeros(lead, np.float32), x]) if lead else x
            cfg = sc.cfg(info, _ArrayStream(y), False, f"tier4_{b.n}_{k}")
            cfg["mf_grid_sps_seed"] = b.grid_sps or cfg.get("mf_grid_sps_seed")
            off = start - self.fs - lead
            cfg["on_frame"] = lambda f, got=got, off=off: got.append(
                dict(f, source=f"tier4_{f.get('source', 'mf')}", g=off + int(f.get("at_sample", 0))))
            try:
                with cpustats.stage("decode"):
                    dec.decode_longsym_mf(cfg, stop_event=self.stop_event)
            except Exception as e:
                self.log(f"css mf[{sc.tag}]: tier4 error: {e}")
            found.append(got)
            if not pkts:
                if got:
                    pkts.extend(_packets(got))
                    b.tier4_added += len(got)
                    break
                continue
            b.tier4_added += self._merge(pkts, _packets(got))
            if not any(_gaps(p) for p in pkts) and b.tier4_added >= len(self._errors(b)):
                break
        self.log(f"css mf[{sc.tag}]: tier4 re-scan of {len(x) / self.fs:.0f}s in {time.perf_counter() - t:.1f}s: "
                 f"{sum(len(g) for g in found)} chunk(s) read, live had {len(b.chunks)}, "
                 f"{len(self._errors(b))} failed live")

    @staticmethod
    def _merge(pkts: list[dict], batch: list[dict]) -> int:
        """Fill missing chunk numbers of each live packet from the batch packet that agrees with it most."""
        added = 0
        for p in pkts:
            best, score = None, -1
            for b in batch:
                same = sum(1 for s, d in p["chunks"].items() if b["chunks"].get(s) == d)
                diff = sum(1 for s, d in p["chunks"].items() if s in b["chunks"] and b["chunks"][s] != d)
                if diff == 0 and same > score:
                    best, score = b, same
            if best is None:
                continue
            for s, d in best["chunks"].items():
                if s not in p["chunks"]:
                    p["chunks"][s] = d
                    p["recs"].append(next(r for r in best["recs"] if int(r["seq"]) == s))
                    added += 1
        return added

    def _covered(self, a0: int, a1: int) -> bool:
        tol = self.frame_syms * self.sps_eff
        with self._audio_lock:
            return any(g1 >= a0 - tol and g0 <= a1 + tol for g0, g1, _ in self._delivered)

    def _unpad_short(self, seq: int, data: bytes, rescued: bool = False) -> bytes:
        """A header-only frame read through the main (longer) geometry: its data, its own CRC, then the
        silence after it as zero bytes -- and a zero CRC field, which a CRC-16 with no final XOR passes
        (the residue of data|crc(data) is 0 and zeros keep it there).  So the main scanner reads every
        ACK / REQ as hdr|crc|00..: give it back the header the sender sent, or the two scanners hand up
        two different packets for one transmission (2026-11-19: REQs acked twice, ACKs missed).

        ``rescued``: the chunk passed its CRC only through a rescue (flipped symbols, a refit, a re-scan).
        Then the bytes after the short frame need not be zero: the rescue tries many readings of the noise
        after it and one may pass the main CRC, so a valid short frame at its head is that short frame.  A
        genuine long frame carries a valid short CRC there at a rate of 2^-16, below the rescue's own."""
        n, k = self.short_chunk, self.crc_bytes
        if len(data) <= n + k or (any(data[n + k:]) and not rescued):
            return data
        h = bytes([seq & 0xFF]) + data[:n]
        crc = (binascii.crc_hqx(h, 0xFFFF).to_bytes(2, "big") if k == 2
               else (zlib.crc32(h) & 0xFFFFFFFF).to_bytes(4, "big"))
        return data[:n] if data[n:n + k] == crc else data

    def _misfits(self, sc: _Scanner, p: dict) -> list[dict]:
        """Rescued chunks whose arrival does not fit their number.  A packet's frames go out back to back, so
        chunk s arrives (s - r) frame periods after chunk r; a clean chunk of the packet is the reference.  A
        rescue's false CRC pass on the next transmission's audio carries a number unrelated to its time."""
        clean = [r for r in p["recs"] if not _rescued(r) and "g" in r]
        if not clean:
            return []
        ref = clean[0]
        period = sc.frame_syms * self.sps_eff
        out = []
        for r in p["recs"]:
            if not _rescued(r) or "g" not in r:
                continue
            span = (int(r["seq"]) - int(ref["seq"])) * period
            if abs(int(r["g"]) - int(ref["g"]) - span) > period / 2 + 1e-3 * abs(span):
                out.append(r)
        return out

    def _deliver(self, sc: _Scanner, b: _Burst, p: dict) -> None:
        for r in self._misfits(sc, p):
            s = int(r["seq"])
            self.log(f"css mf[{sc.tag}]: chunk {s} via {r.get('source')} dropped: it arrived "
                     f"{(int(r['g']) - b.a0) / self.fs:.1f}s into the transmission, off the packet's frame timing")
            p["recs"].remove(r)
            if not any(int(q["seq"]) == s for q in p["recs"]):
                p["chunks"].pop(s, None)
        if not p["chunks"]:
            return
        gaps = _gaps(p)
        now = time.monotonic()
        if gaps:
            if sc.primary:
                self.log(f"css mf[{sc.tag}]: tier5 packet lost: chunks {gaps} missing of 0..{max(p['chunks'])}")
                self.emit_link("err", -1, now, now, f"chunk loss {gaps}")
            return
        if self.last_flag and _last(p) is None:
            # the network marks last chunks, so a packet without one was cut: its sender was still on the air
            if sc.primary:
                self.log(f"css mf[{sc.tag}]: tier5 packet cut: chunks 0..{max(p['chunks'])} read, "
                         f"no last-chunk mark")
                self.emit_link("err", -1, now, now, f"packet cut after chunk {max(p['chunks'])}")
            return
        if self.short_chunk and not self.short_crc and len(p["chunks"]) == 1:
            rescued = any(_rescued(r) for r in p["recs"])
            p["chunks"] = {s: self._unpad_short(_seq_raw(p, s), d, rescued) for s, d in p["chunks"].items()}
        raw = b"".join(p["chunks"][s] for s in sorted(p["chunks"]))
        # strip the zero padding after the payload, never the 2-byte header: a BEACON (type 0) with seq 0 has
        # a 0x00 second header byte, and stripping it left 1 byte -> "did not form a packet" (2026-11-21:
        # every live beacon dropped, so mesh nodes never learnt a neighbour and never sent DATA)
        raw = raw[:2] + raw[2:].rstrip(b"\x00")
        try:
            pk = self.unpack(raw)
        except Exception:
            if sc.primary:
                self.log(f"css mf[{sc.tag}]: {len(p['chunks'])} chunk(s) did not form a packet ({raw[:6].hex()})")
            return
        recs = p["recs"]
        g = [int(r["g"]) for r in recs if "g" in r]
        g0, g1 = (min(g), max(g)) if g else (b.a0, b.a1)
        key = (pk["src"], pk["dst"], pk["seq"], pk["type_name"], bytes(pk["payload"]))
        tol = self.frame_syms * self.sps_eff
        with self._audio_lock:
            if any(k == key and h1 >= g0 - tol and h0 <= g1 + tol for h0, h1, k in self._delivered):
                return                     # the other geometry's scanner / tier 4 already handed it up
            self._delivered.append((g0, g1, key))
        # a live CRC failure that tier 4 did not make up for may be this packet's trailing chunk (no gap shows
        # it): the packet is delivered, marked errored (tier 5), never silently short.  Only a failure where
        # that chunk would be counts -- a frame period after the packet's last chunk -- never one elsewhere in
        # the transmission.  The short scanner's failures are the long frames it cannot read, not losses.
        F = self.frame_syms * self.sps_eff
        mine = [e for e in self._errors(b) if "g" not in e or g1 < e["g"] <= g1 + F + 3 * self.sps_eff]
        unresolved = max(0, len(mine) - b.tier4_added) if sc.primary else 0
        snr = float(np.mean([r.get("snr_db", 0.0) for r in recs]))
        grid = recs[-1].get("grid_sps") or b.grid_sps
        if pk["src"] != self.node_id and grid:
            self.peer_clock[pk["src"]] = (float(grid), time.monotonic())
        d = self.Decoded(text=pk["payload"].rstrip(b"\x00").decode("utf-8", "replace"), src=pk["src"],
                         dst=pk["dst"], seq=pk["seq"], type_name=pk["type_name"], ok=unresolved == 0,
                         frames=len(recs), frames_errored=unresolved, snr_db=snr, rs_errors=0,
                         payload=pk["payload"], acq_s=None, sync_score=1.0, grid_sps=grid,
                         t_last=max(r.get("t", 0) for r in recs) or None)
        how = collections.Counter(str(r.get("source", "mf")) for r in recs)
        self.log(f"css rx src={d.src} seq={d.seq} {d.type_name} ok={d.ok} snr={snr:.1f}dB "
                 f"frames={d.frames}/{d.frames_errored}err grid {self.ppm(grid):+.1f} ppm "
                 f"via {dict(how)} [{sc.tag}] rescans={b.rescans} {len(raw)}B")
        self.emit_link("rx" if d.ok else "err", d.src, now, now, f"{d.type_name} seq={d.seq} snr={snr:.1f}dB")
        self.emit(d)

    # -- tracker callbacks (under self.lock) -------------------------------------------------------------
    def _on_chirp(self, ch: dict) -> None:
        self.counts[ch["label"]] = self.counts.get(ch["label"], 0) + 1

    def _on_trk_event(self, e: dict) -> None:
        k = e["event"]
        now = time.monotonic()
        if k == "LOCK":
            self.clock["trk_ppm"] = float(e["x"])
            self.log(f"css pll: grid {e['a']} locked, {e['x']:+.0f} ppm vs our clock")
            self.emit_link("sync", -1, now, now, f"grid {e['a']} locked {e['x']:+.0f} ppm")
        elif k == "LOST":
            self.log(f"css pll: grid {e['a']} lost after {e['b']} chirps")
        elif k == "PHASE_STEP":
            self.log(f"css pll: grid {e['a']} PHASE STEP {e['x']:+.0f} smp ({e['y'] * 1e3:+.2f} ms)")
            self.emit_link("phase", -1, now, now, f"grid {e['a']} step {e['x']:+.0f} smp")
        elif k == "PEER":
            self.clock["trk_ppm"] = float(e["x"])
            self.log(f"css pll: grid {e['a']} is node {e['b']} ({e['x']:+.0f} ppm)")
        elif k == "BUSY":
            self.busy_changes += 1
