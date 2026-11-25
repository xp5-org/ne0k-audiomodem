"""Adaptive level carrier threshold for ``carrier_detect level``.

A fixed dBFS threshold sits on the room floor of a real speaker/mic pair (-55 dBFS fixed vs a -57 dBFS floor with
-51 dBFS RMS on the laptops, 2026-11-17): every 50 ms window read busy, so CSMA never saw the 2.5 s of idle DATA
needs and sends waited minutes for a quiet moment.  The threshold here is ``max(fixed, floor + margin)``.

The floor is a low percentile of the recent window levels.  It follows the room down at once and up slowly, and
much more slowly while a burst is open, so a long frame (minutes at 0.5 s CSS symbols) cannot lift the threshold
to its own level and cut itself off.  Weak signals below the margin are not lost to carrier sense: CSS
``channel_busy`` also asks the chirp tracker, which hears under the noise.
"""
from __future__ import annotations

import collections
import math

import numpy as np


class LevelFloor:
    def __init__(self, win_s: float, fixed_db: float, margin_db: float, hist_s: float = 5.0, pct: float = 10.0,
                 rise_db_s: float = 0.5, rise_busy_db_s: float = 0.02, hold_s: float | None = None):
        self.win_s = win_s
        # hold_s: no burst lasts longer than this, so a level held over the threshold longer is the room and the floor
        # jumps to it.  Without it a step up in room noise (a generator, a fan, a noisier channel) reads as one endless
        # burst and the floor climbs at rise_busy only (0.02 dB/s: 1000 s for 20 dB).  None = no limit (CSS: a frame of
        # 0.5 s symbols runs minutes).
        self.hold_n = None if hold_s is None else max(1, int(round(hold_s / win_s)))
        self._run = 0
        self.fixed_db = fixed_db
        self.margin_db = margin_db
        self.pct = pct
        self.rise = rise_db_s * win_s
        self.rise_busy = rise_busy_db_s * win_s
        self._hist: collections.deque = collections.deque(maxlen=max(4, int(round(hist_s / win_s))))
        self._warm = max(4, int(round(1.0 / win_s)))     # 1 s of room before the floor counts
        self.floor_db: float | None = None

    @staticmethod
    def db(rms: float) -> float:
        return 20.0 * math.log10(max(rms, 1e-10))

    def threshold_db(self) -> float:
        if self.margin_db <= 0 or self.floor_db is None:
            return self.fixed_db
        return max(self.fixed_db, self.floor_db + self.margin_db)

    def update(self, rms: float, in_burst: bool, frame: bool = False) -> float:
        """Feed one window's RMS (linear); returns the threshold (linear RMS) to judge THIS window by.  The
        threshold is the one from before the window, so a loud onset is judged against the room, not itself.
        frame: the receiver is decoding a frame of ours in this window, a station on the air, so however long it
        runs it is not the room: hold_s does not apply and the floor rises at rise_busy only."""
        thr = 10 ** (self.threshold_db() / 20)
        if self.margin_db > 0:
            self._hist.append(self.db(rms))
            if len(self._hist) >= self._warm:
                target = float(np.percentile(self._hist, self.pct))
                self._run = self._run + 1 if in_burst and not frame else 0
                in_burst = in_burst or frame
                if self.floor_db is None or target <= self.floor_db or (
                        self.hold_n is not None and self._run >= self.hold_n):
                    self.floor_db = target
                else:
                    self.floor_db = min(target, self.floor_db + (self.rise_busy if in_burst else self.rise))
        return thr
