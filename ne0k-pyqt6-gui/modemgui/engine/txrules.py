# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""TX rules per region: which sub-band a channel sits in, what it may do there, and a gate that enforces it.

Three layers, each usable alone:

  * **Data.**  ``rulesets()`` reads one JSON table, ism_rules.json, shared with the c89 GUI and read afresh at every
    call: edit it and reopen the session.  Search order and schema: txrules/README.md at the repo top.
  * **Plan.**  ``plan(ruleset_id, Station(...))`` picks the sub-band that holds the whole occupied channel and the
    first access alternative this station meets -- EIRP, bandwidth, hopping, frequency agility, channel sense -- or
    raises RulesError saying why none fits.  A plan is what the status line shows.
  * **Gate.**  ``TxGate(plan)`` answers, per burst, go / wait N s / refuse, with the reason, from its own record
    of on-air time.  AudioPipe asks it before the first sample of every queued buffer reaches the sink, so the
    limits hold whatever modem queued the audio: CSS, real OFDM, complex OFDM, station ID.

Gate rules:

  * A burst is contiguous on-air time.  Buffers queued back to back extend the burst; one that would take the burst
    past max_burst_s, or past a window cap, ends it, and that buffer is then asked for as a new burst.
  * One buffer longer than max_burst_s, or longer than a window cap allows at all, is refused: no wait helps.
  * Window caps -- duty_max x duty_window_s, the MU limit, on_max_s per on_window_s -- are checked on the window
    that ends with the burst, which is the fullest window holding it.  A burst that does not fit waits until enough
    old on-air time ages out.
  * min_off_s / min_off_frac count from the end of the previous burst.
  * LBT: once timing allows, the channel must read clear for listen_s plus a random 0..listen_rand_s drawn once per
    burst.  Own transmissions never count as clear.  No channel sense on the connector = the LBT alternative is not
    offered, and a plan that needs it fails.
  * Every limit is scaled by ``margin``: time caps shrink, off-times grow, so clock and block-rounding slop stays
    inside the rule.
  * ``tail_s`` is added to every burst's end: the sink's transmitter stays keyed that long after the last
    signal sample, and that time is on air too.
  * The gate's clock is injectable, so tests drive it with a fake one.
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import random
import time
import sys
from collections import deque
from pathlib import Path
from typing import Callable

from . import txrules_check

RULES_ENV = "MODEMGUI_TX_RULES"         # path to the rules file, used instead of the search below
RULES_FILE = "ism_rules.json"
REGION_ENV = "MODEMGUI_TX_REGION"       # default ruleset id when the session or address names none
DEFAULT_MARGIN = 0.95
GO, WAIT, REFUSE = "go", "wait", "refuse"


class RulesError(ValueError):
    """No sub-band or access alternative fits this station; the message says why."""


@dataclasses.dataclass(frozen=True)
class Lbt:
    listen_s: float = 0.0
    listen_rand_s: float = 0.0
    threshold_dbm: float | None = None
    threshold_dbm_per_mhz: float | None = None
    power_ref_dbm: float | None = None

    def threshold(self, eirp_dbm: float, bw_hz: float) -> float:
        """Channel-clear threshold in dBm over the occupied bandwidth."""
        if self.threshold_dbm is not None:
            return float(self.threshold_dbm)
        t = float(self.threshold_dbm_per_mhz) + 10 * math.log10(max(bw_hz, 1.0) / 1e6)
        if self.power_ref_dbm is not None:
            t += max(0.0, float(self.power_ref_dbm) - eirp_dbm)
        return t


@dataclasses.dataclass(frozen=True)
class Access:
    mode: str = "free"
    max_eirp_dbm: float | None = None
    duty_max: float | None = None
    duty_window_s: float | None = None
    mu_max: float | None = None
    max_burst_s: float | None = None
    on_max_s: float | None = None
    on_window_s: float | None = None
    min_off_s: float = 0.0
    min_off_frac: float = 0.0
    lbt: Lbt | None = None
    requires_afa: bool = False
    src: str = ""

    @classmethod
    def from_dict(cls, d: dict) -> "Access":
        d = dict(d)
        lbt = d.pop("lbt", None)
        known = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - known
        if bad:
            raise RulesError(f"access {d.get('mode', '?')}: unknown keys {sorted(bad)}")
        return cls(lbt=Lbt(**lbt) if lbt else None, **d)


@dataclasses.dataclass(frozen=True)
class SubBand:
    id: str
    lo_hz: float
    hi_hz: float
    max_eirp_dbm: float
    access: tuple[Access, ...]
    min_bw_hz: float = 0.0
    requires_hopping: bool = False
    src: str = ""

    @classmethod
    def from_dict(cls, d: dict) -> "SubBand":
        d = dict(d)
        acc = tuple(Access.from_dict(a) for a in d.pop("access", [{"mode": "free"}]))
        known = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - known
        if bad:
            raise RulesError(f"sub-band {d.get('id', '?')}: unknown keys {sorted(bad)}")
        sb = cls(access=acc, **d)
        if not sb.lo_hz < sb.hi_hz:
            raise RulesError(f"sub-band {sb.id}: lo_hz {sb.lo_hz:g} not below hi_hz {sb.hi_hz:g}")
        return sb


@dataclasses.dataclass(frozen=True)
class Ruleset:
    id: str
    name: str
    verify: bool
    sub_bands: tuple[SubBand, ...]

    @classmethod
    def from_dict(cls, rid: str, d: dict) -> "Ruleset":
        return cls(rid, str(d.get("name", rid)), bool(d.get("verify", True)),
                   tuple(SubBand.from_dict(s) for s in d.get("sub_bands", [])))


def rules_path(path: str | None = None) -> Path:
    """The rules file in use: ``path``, $MODEMGUI_TX_RULES, ism_rules.json beside a frozen executable, then the source
    tree's txrules/ism_rules.json.  RulesError when none exists."""
    p = path if path is not None else os.environ.get(RULES_ENV, "")
    if p:
        return Path(p)
    tried = []
    if getattr(sys, "frozen", False):
        tried.append(Path(sys.executable).resolve().parent / RULES_FILE)
    tried.append(Path(__file__).resolve().parents[3] / "txrules" / RULES_FILE)
    for c in tried:
        if c.is_file():
            return c
    raise RulesError(f"no TX rules file: tried {', '.join(map(str, tried))}; set {RULES_ENV}")


def rulesets(path: str | None = None) -> dict[str, Ruleset]:
    """Every ruleset in the rules file, read now, so an edit applies at the next session open.  The file must pass
    txrules_check, the same check the build runs; RulesError lists every problem it found."""
    p = rules_path(path)
    obj, errs = txrules_check.check_file(p)
    if errs:
        more = f" and {len(errs) - 8} more" if len(errs) > 8 else ""
        raise RulesError(f"TX rules file {p} refused: " + "; ".join(errs[:8]) + more)
    return {k: Ruleset.from_dict(k, v) for k, v in obj["rulesets"].items()}


def region_ids(path: str | None = None) -> list[str]:
    return list(rulesets(path))


@dataclasses.dataclass(frozen=True)
class Station:
    """What the transmitter is: where, how wide, how loud, and what it can do."""
    centre_hz: float
    bw_hz: float
    eirp_dbm: float | None          # worst case: full-scale output + antenna gain - cable loss
    hopping: bool = False
    afa: bool = False
    can_sense: bool = False         # the RX side can measure channel power in dBm for LBT


@dataclasses.dataclass(frozen=True)
class Plan:
    ruleset: Ruleset
    sub_band: SubBand | None        # None: ruleset "none", no limits
    access: Access
    station: Station

    @property
    def unlimited(self) -> bool:
        return self.sub_band is None

    def duty_cap(self) -> tuple[float, float] | None:
        """(fraction, window_s) on-air cap from duty_max and the MU limit, whichever is tighter."""
        a = self.access
        caps = []
        if a.duty_max is not None:
            caps.append(a.duty_max)
        if a.mu_max is not None:
            p_mw = 10 ** ((self.station.eirp_dbm or 0.0) / 10)
            caps.append(min(1.0, a.mu_max * 100.0 / max(p_mw, 1e-9)))
        if not caps or a.duty_window_s is None:
            return None
        return min(caps), float(a.duty_window_s)

    def describe(self) -> str:
        if self.sub_band is None:
            return f"TX rules {self.ruleset.id}: no limits"
        sb, a, st = self.sub_band, self.access, self.station
        parts = [f"TX rules {self.ruleset.id}/{sb.id} {sb.lo_hz / 1e6:.3f}-{sb.hi_hz / 1e6:.3f} MHz",
                 f"access {a.mode}", f"EIRP {st.eirp_dbm:.1f} of {_eirp_cap(sb, a):.1f} dBm"]
        dc = self.duty_cap()
        if dc:
            parts.append(f"duty {dc[0] * 100:g} % per {dc[1]:g} s")
        if a.max_burst_s is not None:
            parts.append(f"burst {a.max_burst_s:g} s max")
        if a.on_max_s is not None:
            parts.append(f"{a.on_max_s:g} s on per {a.on_window_s:g} s")
        if a.min_off_s or a.min_off_frac:
            parts.append(f"off {a.min_off_s:g} s" + (f" + {a.min_off_frac:g} x burst" if a.min_off_frac else ""))
        if a.lbt:
            parts.append(f"LBT {a.lbt.threshold(st.eirp_dbm, st.bw_hz):.1f} dBm for {a.lbt.listen_s * 1e3:g}"
                         + (f"+{a.lbt.listen_rand_s * 1e3:g}" if a.lbt.listen_rand_s else "") + " ms")
        if self.ruleset.verify:
            parts.append("values unverified: check the standard")
        return ", ".join(parts)


def _eirp_cap(sb: SubBand, a: Access) -> float:
    return min(sb.max_eirp_dbm, a.max_eirp_dbm) if a.max_eirp_dbm is not None else sb.max_eirp_dbm


def _mhz(hz: float) -> str:
    return f"{hz / 1e6:.3f} MHz"


def plan(ruleset_id: str, station: Station, access: str | None = None, path: str | None = None) -> Plan:
    """The sub-band and access alternative this station transmits under, or RulesError with the reason.
    ``access`` forces one alternative by mode name instead of the first that fits."""
    sets = rulesets(path)
    rs = sets.get(ruleset_id)
    if rs is None:
        raise RulesError(f"unknown TX region {ruleset_id!r}; have {', '.join(sets)}")
    if not rs.sub_bands:
        return Plan(rs, None, Access(), station)
    lo, hi = station.centre_hz - station.bw_hz / 2, station.centre_hz + station.bw_hz / 2
    inside = [s for s in rs.sub_bands if s.lo_hz <= lo and hi <= s.hi_hz]
    if not inside:
        near = min(rs.sub_bands, key=lambda s: min(abs(s.lo_hz - station.centre_hz), abs(s.hi_hz - station.centre_hz)))
        raise RulesError(f"{rs.id}: channel {_mhz(lo)}-{_mhz(hi)} is not inside any sub-band; nearest "
                         f"{near.id} {_mhz(near.lo_hz)}-{_mhz(near.hi_hz)}")
    why = []
    for sb in inside:
        if station.bw_hz < sb.min_bw_hz:
            why.append(f"{sb.id}: needs at least {sb.min_bw_hz / 1e3:g} kHz bandwidth, have {station.bw_hz / 1e3:g}")
            continue
        if sb.requires_hopping and not station.hopping:
            why.append(f"{sb.id}: rule covers frequency hopping only, this link holds one channel")
            continue
        if station.eirp_dbm is None:
            why.append(f"{sb.id}: EIRP unknown; set the TX power estimate")
            continue
        for a in sb.access:
            if access and a.mode != access:
                continue
            cap = _eirp_cap(sb, a)
            if station.eirp_dbm > cap:
                why.append(f"{sb.id}/{a.mode}: EIRP {station.eirp_dbm:.1f} dBm over {cap:.1f}; "
                           f"add {station.eirp_dbm - cap:.1f} dB attenuation")
                continue
            if a.requires_afa and not station.afa:
                why.append(f"{sb.id}/{a.mode}: needs adaptive frequency agility, this link is fixed-channel")
                continue
            if a.lbt and not station.can_sense:
                why.append(f"{sb.id}/{a.mode}: needs LBT and the connector has no calibrated channel sense")
                continue
            return Plan(rs, sb, a, station)
    raise RulesError(f"{rs.id}: no access fits -- " + "; ".join(why or [f"no alternative named {access!r}"]))


@dataclasses.dataclass(frozen=True)
class Decision:
    action: str                     # GO | WAIT | REFUSE
    wait_s: float = 0.0             # WAIT: retry after this long; LBT waits are re-asked every block
    reason: str = ""


class ChannelSense:
    """Channel power history for LBT: RX blocks in, "clear for T at threshold X?" out.

    ``fs_dbm`` is the antenna power that reads 0 dBFS at the current RX gain; a block's dBm = its mean power in
    dBFS + fs_dbm.  Own-TX blocks are stored as unknown and never read clear.  A history older than ``stale_s``
    means RX has stopped, and nothing reads clear."""

    def __init__(self, fs_dbm: float, clock: Callable[[], float] = time.monotonic, keep_s: float = 2.0,
                 stale_s: float = 0.5) -> None:
        self.fs_dbm, self.clock, self.keep_s, self.stale_s = float(fs_dbm), clock, keep_s, stale_s
        self._h: deque[tuple[float, float, float | None]] = deque()    # (t0, t1, dBm or None = own TX)

    def feed(self, dur_s: float, power_dbfs: float, own_tx: bool, now: float | None = None) -> None:
        t1 = self.clock() if now is None else now
        self._h.append((t1 - dur_s, t1, None if own_tx else power_dbfs + self.fs_dbm))
        while self._h and self._h[0][1] < t1 - self.keep_s:
            self._h.popleft()

    def clear_for(self, listen_s: float, threshold_dbm: float, now: float | None = None) -> tuple[bool, str]:
        now = self.clock() if now is None else now
        if not self._h or self._h[-1][1] < now - self.stale_s:
            return False, "no RX for channel sense"
        end = self._h[-1][1]
        covered, worst = 0.0, -999.0
        for t0, t1, dbm in reversed(self._h):
            if t1 <= end - listen_s and covered > 0:
                break
            if dbm is None:
                return False, "own transmission in the listen window"
            worst = max(worst, dbm)
            covered = end - t0
        if covered < listen_s - 1e-9:
            return False, f"listened {covered * 1e3:.2f} of {listen_s * 1e3:.2f} ms"
        if worst > threshold_dbm:
            return False, f"channel busy: {worst:.1f} dBm over {threshold_dbm:.1f}"
        return True, f"clear at {worst:.1f} dBm"


class TxGate:
    """Per-burst admission against one Plan.  Thread use: called from the sink thread under the pipe's TX lock;
    status() from any thread reads a snapshot."""

    def __init__(self, plan_: Plan, clock: Callable[[], float] = time.monotonic, sense: ChannelSense | None = None,
                 margin: float = DEFAULT_MARGIN, rng: random.Random | None = None,
                 on_event: Callable[[str, str], None] | None = None, tail_s: float = 0.0) -> None:
        if not 0 < margin <= 1:
            raise ValueError("margin must be in (0, 1]")
        self.plan, self.clock, self.sense, self.margin = plan_, clock, sense, margin
        self.tail_s = float(tail_s)                 # keyed time the sink adds after the last signal sample
        self.rng = rng or random.Random()
        self.on_event = on_event
        self._air: deque[list[float]] = deque()     # [t0, t1] on-air intervals, oldest first
        self._burst: list[float] | None = None      # the open burst's interval, also the last entry of _air
        self._last_end = -1e18
        self._last_len = 0.0
        self._listen: float | None = None           # listen time drawn for the pending burst
        self._last_msg = ""
        self._last_key = ""
        self._hold: tuple[float, float, str] | None = None     # (dur, release time, reason) of a window wait
        self.refused = 0
        self.held_s = 0.0
        self._wait_since: float | None = None
        a = plan_.access
        self._windows: list[tuple[float, float, str]] = []          # (window_s, cap_s, label)
        dc = plan_.duty_cap()
        if dc and not plan_.unlimited:
            self._windows.append((dc[1], dc[0] * dc[1] * margin, f"duty {dc[0] * 100:g} %/{dc[1]:g} s"))
        if a.on_max_s is not None and a.on_window_s:
            self._windows.append((a.on_window_s, a.on_max_s * margin, f"{a.on_max_s:g} s on per {a.on_window_s:g} s"))
        self._keep = max([w for w, _, _ in self._windows] + [1.0])
        self._max_burst = a.max_burst_s * margin if a.max_burst_s is not None else None

    # -- record ---------------------------------------------------------------

    def _used(self, t0: float, t1: float, skip=None) -> float:
        tot = 0.0
        for iv in self._air:
            if iv is skip:
                continue
            a, b = max(iv[0], t0), min(iv[1], t1)
            if b > a:
                tot += b - a
        return tot

    def _prune(self, now: float) -> None:
        while self._air and self._air[0] is not self._burst and self._air[0][1] < now - self._keep:
            self._air.popleft()

    def begin(self, now: float) -> None:
        """A burst admitted by request() starts at ``now``."""
        self._burst = [now, now]
        self._air.append(self._burst)
        self._listen = None
        self._hold = None
        if self._wait_since is not None:
            self.held_s += now - self._wait_since
            self._wait_since = None

    def on_air(self, t0: float, dur_s: float) -> None:
        """``dur_s`` of signal left the sink from ``t0`` on, inside the open burst."""
        if self._burst is None:
            self.begin(t0)
        self._burst[1] = max(self._burst[1], t0 + dur_s)

    def end_burst(self) -> None:
        if self._burst is not None:
            self._burst[1] += self.tail_s
            self._last_end, self._last_len = self._burst[1], self._burst[1] - self._burst[0]
            self._burst = None

    @property
    def in_burst(self) -> bool:
        return self._burst is not None

    # -- limits ---------------------------------------------------------------

    def _off_s(self) -> float:
        a = self.plan.access
        return (a.min_off_s + a.min_off_frac * self._last_len) / self.margin

    def _fits(self, t: float, dur: float, skip=None) -> str:
        """'' when a burst of ``dur`` starting at ``t`` meets every window cap, else the cap it breaks."""
        for w, cap, label in self._windows:
            if self._used(t + dur - w, t, skip) + dur > cap + 1e-12:
                return label
        return ""

    def _never(self, dur: float) -> str:
        if self._max_burst is not None and dur > self._max_burst + 1e-12:
            return f"burst {dur:.3f} s over the {self.plan.access.max_burst_s:g} s limit"
        for w, cap, label in self._windows:
            if dur > cap + 1e-12:
                return f"burst {dur:.3f} s over {label} = {cap:.3f} s with margin"
        return ""

    def next_allowed(self, dur: float, now: float | None = None) -> float | None:
        """Seconds from ``now`` until a burst of ``dur`` meets the timing limits, LBT aside; None = never."""
        now = self.clock() if now is None else now
        if self.plan.unlimited:
            return 0.0
        if self._never(dur):
            return None
        lo = max(now, self._last_end + self._off_s()) if self._burst is None else now
        if not self._fits(lo, dur):            # '' = fits
            return lo - now
        hi = lo + self._keep + dur
        if self._fits(hi, dur):
            return None
        for _ in range(60):
            mid = (lo + hi) / 2
            if self._fits(mid, dur):
                lo = mid
            else:
                hi = mid
        return hi - now

    # -- decisions ------------------------------------------------------------

    def _say(self, d: Decision) -> Decision:
        """Report a hold or refusal once per kind: the key drops the numbers after the second ':', so a busy
        channel whose level moves every block is one event, not one per block."""
        key = d.action + ":" + ":".join(d.reason.split(":")[:2])
        if d.action != GO and key != self._last_key and self.on_event:
            try:
                self.on_event(d.action, f"TX {d.action}: {d.reason} [{self.plan.ruleset.id}"
                              + (f"/{self.plan.sub_band.id}" if self.plan.sub_band else "") + "]")
            except Exception:
                pass
        if d.action == WAIT and self._wait_since is None:
            self._wait_since = self.clock()
        self._last_key = key if d.action != GO else ""
        self._last_msg = f"{d.action}: {d.reason}" if d.action != GO else ""
        return d

    def request(self, dur: float, now: float | None = None) -> Decision:
        """May a new burst of ``dur`` seconds start at ``now``?  GO means call begin(now) and send it."""
        now = self.clock() if now is None else now
        self._prune(now)
        if self.plan.unlimited:
            return Decision(GO)
        why = self._never(dur)
        if why:
            self.refused += 1
            return self._say(Decision(REFUSE, 0.0, why))
        off_until = self._last_end + self._off_s()
        if now < off_until:
            return self._say(Decision(WAIT, off_until - now, f"off-time {self._off_s() * 1e3:.0f} ms after the last burst"))
        hold = self._hold
        if hold is not None and hold[0] == dur and now < hold[1]:
            return self._say(Decision(WAIT, hold[1] - now, hold[2]))
        broke = self._fits(now, dur)
        if broke:
            wait = self.next_allowed(dur, now)
            wait = wait if wait is not None else self._keep
            self._hold = (dur, now + wait, f"{broke} used up")       # history is frozen while nothing is sent
            return self._say(Decision(WAIT, wait, self._hold[2]))
        lbt = self.plan.access.lbt
        if lbt:
            if self.sense is None:
                self.refused += 1
                return self._say(Decision(REFUSE, 0.0, "LBT required and no channel sense"))
            if self._listen is None:
                self._listen = lbt.listen_s + self.rng.uniform(0.0, lbt.listen_rand_s)
            thr = lbt.threshold(self.plan.station.eirp_dbm or 0.0, self.plan.station.bw_hz)
            ok, why = self.sense.clear_for(self._listen, thr, now)
            if not ok:
                return self._say(Decision(WAIT, self._listen, f"LBT: {why}"))
        return self._say(Decision(GO))

    def extend(self, total: float, now: float | None = None) -> bool:
        """May the open burst grow to ``total`` seconds?  False = end it here and request() the rest anew."""
        if self.plan.unlimited:
            return True
        if self._burst is None:
            return False
        if self._max_burst is not None and total > self._max_burst + 1e-12:
            return False
        return not self._fits(self._burst[0], total, skip=self._burst)

    # -- report ---------------------------------------------------------------

    def status(self, now: float | None = None) -> str:
        now = self.clock() if now is None else now
        if self.plan.unlimited:
            return self.plan.describe()
        bits = [self.plan.describe()]
        for w, cap, label in self._windows:
            bits.append(f"{label}: {self._used(now - w, now):.2f} of {cap:.2f} s used")
        if self.refused:
            bits.append(f"{self.refused} refused")
        if self.held_s:
            bits.append(f"held {self.held_s:.1f} s")
        if self._last_msg:
            bits.append(self._last_msg)
        return "; ".join(bits)
