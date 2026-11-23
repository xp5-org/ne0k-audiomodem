# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Table change during a running p2p OFDM link: the receiver's side.

A carrier that drops out mid-link (a notch moves, a tone appears, someone walks between the laptops) must not cost
the link.  The RECEIVER of a direction sees it first, in the frames it demodulates, so it grades a new table for the
peer's TX and sends it (MSG_TABLE, ofdm_link); the peer switches at its next frame.  This module is that grading,
kept free of audio so it can be tested on numbers.

What it measures: per data carrier, the decision-directed error of the frame's data symbols
(``AdaptiveDemodulator.frame_quality``), pooled over the last few frames sent at the CURRENT table.  SNR_k =
ref_k / err_k is the carrier's SNR on the data itself, in the terms of ``SNR_FLOOR_DB``.

The rules (IqLink's, the I/Q counterpart):
- down: new_k = min(current_k, the highest level whose floor SNR_k clears by ``margin_db``); a carrier under the BPSK
  floor goes to 0.
- up (IqLink ``_grade_table``): on a clean link, a LOADED carrier goes one step up when its SNR clears the next
  level's floor by ``margin_db`` + ``UP_HYST_DB``, pooled over ``HISTORY`` frames all decoded at the current table,
  up to ``max_bits``.  Sent only as an up-only table (every carrier >= now), so a step up never hides a step down.
  A carrier at 0 never comes back from the data (nothing is measured on it): that is a re-probe (ofdm_link).
- the ramp rate: a step down no sooner than ``fall_s`` after the last change, a step up no sooner than ``rise_s``
  after it (either way).  fall_s 0 = at once, as before.
- only when the data says the table is in trouble: a frame decoded with less than ``HEADROOM_PCT`` of its
  correction left (graded on the decoded frames pooled), or nothing decoded in two windows in a row (graded on the
  better of the two figures per carrier, so a collision or a noise burst cannot grade good carriers out).  A healthy
  link is never regraded on a noisy few-symbol estimate.
- never to an empty table (the link would have nothing to send on): then no update, and the caller says so.
"""
from __future__ import annotations

import numpy as np

VALID = (6, 4, 3, 2, 1)
# SNR_FLOOR_DB of ofdm_modem, copied so this stays import-free; tests/test_table_adapt.py checks they agree.
SNR_FLOOR_DB = {1: 4.0, 2: 7.0, 3: 12.5, 4: 14.0, 6: 21.0}
MARGIN_DB = 3.0          # measured on the data itself, so less than the probe's snr_margin_db (IqLink ARQ_MARGIN_DB)
HEADROOM_PCT = 50.0      # a decoded frame with less RS correction left than this counts as trouble
HISTORY = 4              # frames pooled per carrier
UP_HYST_DB = 3.0         # a step up clears the next floor by this much more than a step down needs (IqLink)


def level_for(snr_db: float, margin_db: float = MARGIN_DB, max_bits: int = 6) -> int:
    for b in VALID:
        if b <= max_bits and snr_db - margin_db >= SNR_FLOOR_DB[b]:
            return b
    return 0


class RxTableTracker:
    """Grades the peer's TX table from the frames we demodulate at it."""

    def __init__(self, bat, margin_db: float = MARGIN_DB, max_bits: int = 6, fall_s: float = 0.0,
                 rise_s: float = 10.0, clock=None) -> None:
        import time
        self.margin_db = float(margin_db)
        self.max_bits = int(max_bits)
        self.fall_s, self.rise_s = float(fall_s), float(rise_s)
        self._clock = clock or time.monotonic
        self.t_change = self._clock()               # the handshake is the first change
        self.reset(bat)

    def changed(self) -> None:
        """The caller sent (asked for) a new table: the ramp timers start again."""
        self.t_change = self._clock()

    def reset(self, bat) -> None:
        """A new current table: forget what was measured at the old one (other constellations, other carriers)."""
        self.bat = np.asarray(bat, dtype=np.int32).copy()
        self._hist: list[tuple[np.ndarray, np.ndarray]] = []
        self._prev_fail: np.ndarray | None = None       # carrier SNRs of the last window when nothing decoded
        self._prev_lost = False                          # stream: the last poll lost chunks too
        self.last_snr: np.ndarray | None = None

    @staticmethod
    def _snr(err, ref) -> np.ndarray:
        err, ref = np.asarray(err, float), np.asarray(ref, float)
        return 10 * np.log10(np.maximum(ref, 1e-20) / np.maximum(err, 1e-20))

    def observe(self, frames: list, lost: int = 0, up: bool = True) -> tuple[np.ndarray | None, str]:
        """Feed one window's ``frame_quality`` (frames demodulated at the current table).  Returns (new table, why)
        when the table should change, else (None, why).

        ``lost`` (full duplex: one stream poll for a window): chunks the stream's counter says went missing in it.  A
        lost chunk is often never even found by the frame search, so it leaves no failed candidate to grade; the
        chunks that did decode carry the same carriers.  Chunks lost in two polls in a row count as trouble, graded
        on the decoded chunks pooled: only a carrier whose own figure is under its floor goes down, so a burst that
        took whole chunks lowers nothing.

        ``up``: a step up may be graded now (the caller has no update out)."""
        lost_twice = lost > 0 and self._prev_lost
        self._prev_lost = lost > 0
        frames = [f for f in frames if np.shape(f["err"]) == self.bat.shape]
        on = self.bat > 0
        # The SC search also hands over candidates that are no frame at all (a peak in a noise burst, an ID, the
        # tail of the real frame): they fail RS with uniformly bad numbers.  When a frame decoded in this window, only
        # decoded frames count.
        ok = [f for f in frames if f["ok"]]
        if ok:
            self._prev_fail = None
            trouble = ""
            for f in ok:
                self._hist.append((np.asarray(f["err"], float), np.asarray(f["ref"], float)))
                if f.get("headroom_pct", 100.0) < HEADROOM_PCT:
                    trouble = f"RS headroom {f['headroom_pct']:.0f}%"
            self._hist = self._hist[-HISTORY:]
            snr = self._snr(sum(h[0] for h in self._hist), sum(h[1] for h in self._hist))
            snr[~on] = np.nan
            self.last_snr = snr
            if not trouble and lost_twice:
                trouble = f"{lost} chunk(s) lost, and in the poll before"
            if not trouble:
                return self._raised(snr) if up else (None, "frames clean")
            return self._lowered(snr, trouble)
        if not frames:
            return None, "no frames measured"
        # Nothing decoded: the failed candidate that looks most like a frame (best median carrier SNR) is the one that
        # was sent.  One failed window may be a collision or a burst of noise, which would grade good carriers out for
        # good (nothing comes back up without a re-probe), so it takes two in a row, and a carrier keeps the BETTER of
        # its two figures: only what stayed bad in both goes down.
        f = max(frames, key=lambda f: float(np.nanmedian(np.where(on, self._snr(f["err"], f["ref"]), np.nan))))
        snr = self._snr(f["err"], f["ref"])
        snr[~on] = np.nan
        self.last_snr = snr
        prev, self._prev_fail = self._prev_fail, snr
        if prev is None:
            return None, "frame failed (graded on the second in a row)"
        return self._lowered(np.fmax(prev, snr), "2 frames failed in a row")

    def _raised(self, snr: np.ndarray) -> tuple[np.ndarray | None, str]:
        if len(self._hist) < HISTORY:
            return None, "frames clean"
        wait = self.rise_s - (self._clock() - self.t_change)
        if wait > 0:
            return None, f"frames clean (step up held {wait:.0f} s more)"
        new = self.bat.copy()
        for k in np.flatnonzero(self.bat > 0):
            nxt = [b for b in VALID[::-1] if b > self.bat[k] and b <= self.max_bits][:1]
            if nxt and float(snr[k]) - self.margin_db - UP_HYST_DB >= SNR_FLOOR_DB[nxt[0]]:
                new[k] = nxt[0]
        if np.array_equal(new, self.bat):
            return None, "frames clean"
        return new, (f"frames clean, {int((new > self.bat).sum())} carrier(s) clear the next floor + "
                     f"{self.margin_db + UP_HYST_DB:g} dB")

    def _lowered(self, snr: np.ndarray, why: str) -> tuple[np.ndarray | None, str]:
        wait = self.fall_s - (self._clock() - self.t_change)
        if wait > 0:
            return None, f"{why}, step down held {wait:.0f} s more"
        new = self.bat.copy()
        for k in np.flatnonzero(self.bat > 0):
            new[k] = min(int(self.bat[k]), level_for(float(snr[k]), self.margin_db))
        if np.array_equal(new, self.bat):
            return None, f"{why}, but no carrier under its floor + {self.margin_db:g} dB"
        if not new.any():
            return None, f"{why}: every carrier under its floor, no table left to send on"
        return new, why


def describe_change(old, new) -> str:
    """'carriers 12,13,14 -> 0, 20 4->2; 61 carriers 214 -> 196 bits/symbol'."""
    old, new = np.asarray(old), np.asarray(new)
    ch = np.flatnonzero(old != new)
    off = [int(k) for k in ch if new[k] == 0]
    low = [f"{int(k)} {int(old[k])}->{int(new[k])}" for k in ch if new[k] != 0]
    parts = []
    if off:
        parts.append("carriers " + ",".join(map(str, off)) + " -> 0")
    if low:
        parts.append(", ".join(low))
    return (f"{'; '.join(parts)}; {int((new > 0).sum())} carriers {int(old.sum())} -> {int(new.sum())} bits/symbol")
