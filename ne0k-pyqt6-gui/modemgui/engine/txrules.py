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

Frequency hopping and adaptive frequency agility come from the station's channel set and the rules file alone; no
band, channel count or timing is written here:

  * A hopping station hops over ``Station.channels`` in slots of ``hop_dwell_s``: slot k = floor(t / dwell) of the
    gate clock, channel = hop_order(len, seed)[k mod len], so two ends with the same channels, dwell, seed and clock
    land on the same channel.  A burst must fit inside one slot: longer than the dwell is refused, one that would
    cross the slot end waits for the next slot.
  * An agile station, afa, sends on one of its channels at a time and moves on: when LBT reads its channel busy,
    or when its channel's time is used up and another channel's is not.  A move drops the channel-sense history,
    since it was heard on the old channel, so the new one is listened to afresh.
  * A sub-band's ``hop`` object says what a hopping set must have there: min_channels, and adjacent channels at
    least max(min_spacing_hz, spacing_bw_frac x the occupied width) apart.  An access alternative's
    ``afa_min_channels`` is the agile set's least size, and ``per_channel`` counts its window caps on each channel
    on its own, as an FHSS dwell limit is.
  * Decision.channel_hz names the channel a burst goes on; the pipe retunes a sink that can, ``tune(hz)``.
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import functools
import random
import re
import threading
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
    afa_min_channels: int = 2
    per_channel: bool = False
    src: str = ""

    @classmethod
    def from_dict(cls, d: dict) -> "Access":
        d = dict(d)
        lbt = d.pop("lbt", None)
        known = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - known
        if bad:
            raise RulesError(f"access {d.get('mode', '?')}: unknown keys {sorted(bad)}")
        if "afa_min_channels" in d:
            d["afa_min_channels"] = int(d["afa_min_channels"])
        return cls(lbt=Lbt(**lbt) if lbt else None, **d)


@dataclasses.dataclass(frozen=True)
class SubBand:
    id: str
    lo_hz: float
    hi_hz: float
    max_eirp_dbm: float
    access: tuple[Access, ...]
    min_bw_hz: float = 0.0
    max_bw_hz: float | None = None
    requires_hopping: bool = False
    hop: dict | None = None         # min_channels, min_spacing_hz, spacing_bw_frac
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


_SI = {"": 1.0, "k": 1e3, "K": 1e3, "M": 1e6, "G": 1e9}
_FREQ_RE = re.compile(r"\s*([0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)([kKMG]?)\s*\Z")


def _freq(t: str, where: str) -> float:
    m = _FREQ_RE.match(t)
    if not m:
        raise RulesError(f"{where}: {t.strip()!r} is not a frequency; use Hz with k, M or G, such as 868.1M")
    return float(m.group(1)) * _SI[m.group(2)]


def parse_channels(text: str) -> tuple[float, ...]:
    """The ``channels`` parameter: centre frequencies separated by commas, slashes or spaces, or start:step:count,
    mixed freely.  An ;rf: suffix splits its keys on commas, so there the list takes slashes."""
    out: list[float] = []
    for item in (x for x in re.split(r"[,/\s]+", text.strip()) if x):
        parts = item.split(":")
        if len(parts) == 1:
            out.append(_freq(parts[0], "channels"))
        elif len(parts) == 3:
            f0, step = _freq(parts[0], "channels"), _freq(parts[1], "channels")
            if not parts[2].isdigit() or not 1 <= int(parts[2]) <= 10000:
                raise RulesError(f"channels: count {parts[2]!r} in {item!r} must be 1-10000")
            out += [f0 + k * step for k in range(int(parts[2]))]
        else:
            raise RulesError(f"channels: {item!r} is neither a frequency nor start:step:count")
    if len(set(out)) != len(out):
        raise RulesError("channels: a channel is listed twice")
    return tuple(out)


def hop_order(n: int, seed: int) -> list[int]:
    """The hop order over n channels: Fisher-Yates driven by xorshift32 from ``seed``, so c89 computes the same."""
    x = (int(seed) & 0xFFFFFFFF) or 0x2545F491
    order = list(range(n))
    for i in range(n - 1, 0, -1):
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        j = x % (i + 1)
        order[i], order[j] = order[j], order[i]
    return order


@dataclasses.dataclass(frozen=True)
class Station:
    """What the transmitter is: where, how wide, how loud, and what it can do.  ``channels``: the hop or agility
    set, centre frequencies; empty = the one channel at centre_hz."""
    centre_hz: float
    bw_hz: float
    eirp_dbm: float | None          # worst case: full-scale output + antenna gain - cable loss
    hopping: bool = False
    afa: bool = False
    can_sense: bool = False         # the RX side can measure channel power in dBm for LBT
    channels: tuple = ()
    hop_dwell_s: float = 0.0
    hop_seed: int = 1

    def chans(self) -> tuple:
        return tuple(self.channels) if (self.hopping or self.afa) and self.channels else (self.centre_hz,)


@dataclasses.dataclass(frozen=True)
class Plan:
    ruleset: Ruleset
    sub_band: SubBand | None        # None: ruleset "none", no limits
    access: Access
    station: Station

    @property
    def unlimited(self) -> bool:
        return self.sub_band is None

    @property
    def channels(self) -> tuple:
        return self.station.chans()

    @property
    def hopping(self) -> bool:
        return self.station.hopping and len(self.channels) > 0 and self.station.hop_dwell_s > 0

    @property
    def agile(self) -> bool:
        return self.station.afa and not self.station.hopping and len(self.channels) > 1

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
        if self.hopping:
            parts.append(f"hopping {len(self.channels)} channels {min(self.channels) / 1e6:.3f}-"
                         f"{max(self.channels) / 1e6:.3f} MHz, dwell {st.hop_dwell_s:g} s")
        elif self.agile:
            parts.append(f"agile over {len(self.channels)} channels")
        if a.per_channel:
            parts.append("caps per channel")
        if self.ruleset.verify:
            parts.append("values unverified: check the standard")
        return ", ".join(parts)


def _eirp_cap(sb: SubBand, a: Access) -> float:
    return min(sb.max_eirp_dbm, a.max_eirp_dbm) if a.max_eirp_dbm is not None else sb.max_eirp_dbm


def _mhz(hz: float) -> str:
    return f"{hz / 1e6:.3f} MHz"


def _hop_why(sb: SubBand, st: Station) -> str:
    """'' when the hop set meets the sub-band's hop object, else why not."""
    req = sb.hop or {}
    ch = sorted(st.chans())
    need = int(req.get("min_channels", 1))
    if len(ch) < need:
        return f"{sb.id}: hopping needs at least {need} channels, have {len(ch)}"
    sep = max(float(req.get("min_spacing_hz", 0.0)), float(req.get("spacing_bw_frac", 0.0)) * st.bw_hz)
    gaps = [b - a for a, b in zip(ch, ch[1:])]
    if gaps and min(gaps) < sep - 1e-6:
        return f"{sb.id}: hop channels {min(gaps) / 1e3:g} kHz apart, need {sep / 1e3:g}"
    return ""


def plan(ruleset_id: str, station: Station, access: str | None = None, path: str | None = None) -> Plan:
    """The sub-band and access alternative this station transmits under, or RulesError with the reason.
    ``access`` forces one alternative by mode name instead of the first that fits.  A hopping or agile station's
    whole channel set must sit inside the one sub-band."""
    sets = rulesets(path)
    rs = sets.get(ruleset_id)
    if rs is None:
        raise RulesError(f"unknown TX region {ruleset_id!r}; have {', '.join(sets)}")
    if station.hopping and not station.channels:
        raise RulesError("hopping needs a channel set: channels= and hop_dwell=")
    if station.hopping and station.hop_dwell_s <= 0:
        raise RulesError("hopping needs hop_dwell=, the seconds on each channel")
    if not rs.sub_bands:
        return Plan(rs, None, Access(), station)
    ch = station.chans()
    lo, hi = min(ch) - station.bw_hz / 2, max(ch) + station.bw_hz / 2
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
        if sb.max_bw_hz is not None and station.bw_hz > sb.max_bw_hz:
            why.append(f"{sb.id}: covers at most {sb.max_bw_hz / 1e3:g} kHz bandwidth, have {station.bw_hz / 1e3:g}")
            continue
        if sb.requires_hopping and not station.hopping:
            why.append(f"{sb.id}: rule covers frequency hopping only, this link holds one channel")
            continue
        if sb.requires_hopping and _hop_why(sb, station):
            why.append(_hop_why(sb, station))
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
            if a.requires_afa and len(station.chans()) < a.afa_min_channels:
                why.append(f"{sb.id}/{a.mode}: agility needs at least {a.afa_min_channels} channels, "
                           f"have {len(station.chans())}")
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
    channel_hz: float | None = None   # GO: the channel this burst goes on, None for a one-channel station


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

    def reset(self) -> None:
        """Forget what was heard: the receiver moved to another channel."""
        self._h.clear()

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


def _locked(fn):
    @functools.wraps(fn)
    def run(self, *a, **k):
        with self.lock:
            return fn(self, *a, **k)
    return run


class TxGate:
    """Per-burst admission against one Plan.  The sink thread drives it under the pipe's TX lock; a scheduler asks
    ``hold_s`` from its own thread before it keys up.  Every public call takes ``lock``, so the two never see the
    on-air record half updated."""

    def __init__(self, plan_: Plan, clock: Callable[[], float] = time.monotonic, sense: ChannelSense | None = None,
                 margin: float = DEFAULT_MARGIN, rng: random.Random | None = None,
                 on_event: Callable[[str, str], None] | None = None, tail_s: float = 0.0) -> None:
        if not 0 < margin <= 1:
            raise ValueError("margin must be in (0, 1]")
        self.plan, self.clock, self.sense, self.margin = plan_, clock, sense, margin
        self.lock = threading.RLock()
        self.tail_s = float(tail_s)                 # keyed time the sink adds after the last signal sample
        self.rng = rng or random.Random()
        self.on_event = on_event
        self._air: deque[list[float]] = deque()     # [t0, t1, channel index] on-air intervals, oldest first
        self._burst: list[float] | None = None      # the open burst's interval, also the last entry of _air
        self._last_end = -1e18
        self._last_len = 0.0
        self._listen: float | None = None           # listen time drawn for the pending burst
        self._last_msg = ""
        self._last_key = ""
        self._hold: tuple[float, float, str] | None = None     # (dur, release time, reason) of a window wait
        self.refused = 0
        self.held_s = 0.0
        self.moves = 0                              # agile: channel changes
        self._wait_since: float | None = None
        a = plan_.access
        self._chans = plan_.channels
        self._order = hop_order(len(self._chans), plan_.station.hop_seed) if plan_.hopping else None
        self._dwell = plan_.station.hop_dwell_s if plan_.hopping else 0.0
        self._ch = 0                                # agile: the channel in use; hopping: set per burst
        self._per_ch = bool(a.per_channel)
        self._windows: list[tuple[float, float, str]] = []          # (window_s, cap_s, label)
        dc = plan_.duty_cap()
        if dc and not plan_.unlimited:
            self._windows.append((dc[1], dc[0] * dc[1] * margin, f"duty {dc[0] * 100:g} %/{dc[1]:g} s"))
        if a.on_max_s is not None and a.on_window_s:
            self._windows.append((a.on_window_s, a.on_max_s * margin, f"{a.on_max_s:g} s on per {a.on_window_s:g} s"))
        self._keep = max([w for w, _, _ in self._windows] + [1.0])
        self._max_burst = a.max_burst_s * margin if a.max_burst_s is not None else None

    # -- channels -------------------------------------------------------------

    def _slot(self, t: float) -> int:
        return int(math.floor(t / self._dwell + 1e-9))

    def hop_channel(self, t: float) -> int:
        """Hopping: the channel index of the slot holding ``t``."""
        return self._order[self._slot(t) % len(self._order)]

    def _channel_at(self, t: float) -> int:
        return self.hop_channel(t) if self._order is not None else self._ch

    def _hz(self, ch: int) -> float | None:
        return self._chans[ch] if len(self._chans) > 1 or self._order is not None else None

    @_locked
    def rx_channel_hz(self, now: float | None = None) -> float | None:
        """Where a same-board receiver listens now: the hop slot's channel, the agile channel, None for one channel."""
        now = self.clock() if now is None else now
        return None if self.plan.unlimited else self._hz(self._channel_at(now))

    # -- record ---------------------------------------------------------------

    def _used(self, t0: float, t1: float, skip=None, ch: int | None = None) -> float:
        tot = 0.0
        for iv in self._air:
            if iv is skip or (ch is not None and iv[2] != ch):
                continue
            a, b = max(iv[0], t0), min(iv[1], t1)
            if b > a:
                tot += b - a
        return tot

    def _prune(self, now: float) -> None:
        while self._air and self._air[0] is not self._burst and self._air[0][1] < now - self._keep:
            self._air.popleft()

    @_locked
    def begin(self, now: float) -> None:
        """A burst admitted by request() starts at ``now``, on the channel request() named."""
        self._burst = [now, now, self._channel_at(now)]
        self._air.append(self._burst)
        self._listen = None
        self._hold = None
        if self._wait_since is not None:
            self.held_s += now - self._wait_since
            self._wait_since = None

    @_locked
    def on_air(self, t0: float, dur_s: float) -> None:
        """``dur_s`` of signal left the sink from ``t0`` on, inside the open burst."""
        if self._burst is None:
            self.begin(t0)
        self._burst[1] = max(self._burst[1], t0 + dur_s)

    @_locked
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

    def _fits(self, t: float, dur: float, skip=None, ch: int | None = None) -> str:
        """'' when a burst of ``dur`` starting at ``t`` meets every window cap, else the cap it breaks.  Per-channel
        caps count only the burst's own channel."""
        c = (self._channel_at(t) if ch is None else ch) if self._per_ch else None
        if self._order is not None and self._dwell and t + dur > (self._slot(t) + 1) * self._dwell + 1e-9:
            return "hop dwell slot"
        for w, cap, label in self._windows:
            if self._used(t + dur - w, t, skip, c) + dur > cap + 1e-12:
                return label + (f" on {self._chans[c] / 1e6:.3f} MHz" if c is not None and self._hz(c) else "")
        return ""

    def _never(self, dur: float) -> str:
        if self._max_burst is not None and dur > self._max_burst + 1e-12:
            return f"burst {dur:.3f} s over the {self.plan.access.max_burst_s:g} s limit"
        if self._order is not None and dur > self._dwell * self.margin + 1e-12:
            return f"burst {dur:.3f} s over the {self._dwell:g} s hop dwell"
        for w, cap, label in self._windows:
            if dur > cap + 1e-12:
                return f"burst {dur:.3f} s over {label} = {cap:.3f} s with margin"
        return ""

    def _first_fit(self, lo: float, dur: float, ch: int | None) -> float | None:
        """Earliest t >= lo at which a burst of ``dur`` fits, on channel ``ch`` (None: whichever the time gives)."""
        if self._order is not None:              # hopping: this slot if the burst fits its rest, else a later slot's start
            t = lo
            for _ in range(len(self._order) + int(self._keep / self._dwell) + 2):
                if not self._fits(t, dur):
                    return t
                t = (self._slot(t) + 1) * self._dwell
            return None
        if not self._fits(lo, dur, ch=ch):
            return lo
        hi = lo + self._keep + dur
        if self._fits(hi, dur, ch=ch):
            return None
        for _ in range(60):
            mid = (lo + hi) / 2
            if self._fits(mid, dur, ch=ch):
                lo = mid
            else:
                hi = mid
        return hi

    @_locked
    def next_allowed(self, dur: float, now: float | None = None) -> float | None:
        """Seconds from ``now`` until a burst of ``dur`` meets the timing limits, LBT aside; None = never.  An agile
        station takes the soonest of its channels."""
        now = self.clock() if now is None else now
        if self.plan.unlimited:
            return 0.0
        if self._never(dur):
            return None
        lo = max(now, self._last_end + self._off_s()) if self._burst is None else now
        if self.plan.agile and self._per_ch:
            ts = [t for t in (self._first_fit(lo, dur, c) for c in range(len(self._chans))) if t is not None]
            return min(ts) - now if ts else None
        t = self._first_fit(lo, dur, None)
        return None if t is None else t - now

    @_locked
    def hold_s(self, dur: float, now: float | None = None) -> float | None:
        """What a scheduler asks before it keys a burst of ``dur`` seconds: 0.0 = go now, N = the rules hold it N s,
        None = refused, no wait helps.  Timing limits only: LBT is answered per block by request(), in milliseconds.
        A hold is not air, so a scheduler that waits it out before keying keeps its airtime timers honest."""
        now = self.clock() if now is None else now
        if self.plan.unlimited:
            return 0.0
        if self._never(dur) or (self.plan.access.lbt and self.sense is None):
            return None
        self._prune(now)
        w = self.next_allowed(dur, now)
        return None if w is None else max(0.0, w)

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

    def _move(self, to: int, why: str, now: float) -> Decision:
        """Agile: change channel; the sense history belongs to the old one."""
        old, self._ch = self._ch, to
        self.moves += 1
        self._listen = None
        self._hold = None
        if self.sense is not None:
            self.sense.reset()
        lbt = self.plan.access.lbt
        wait = (lbt.listen_s if lbt else 0.0)
        return self._say(Decision(WAIT, wait, f"AFA: {why} on {self._chans[old] / 1e6:.3f} MHz, moving to "
                                              f"{self._chans[to] / 1e6:.3f} MHz"))

    @_locked
    def request(self, dur: float, now: float | None = None) -> Decision:
        """May a new burst of ``dur`` seconds start at ``now``?  GO means call begin(now) and send it, on
        Decision.channel_hz when that is set."""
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
        if broke and self.plan.agile and self._per_ch:
            n = len(self._chans)
            free = [c for c in ((self._ch + k) % n for k in range(1, n)) if not self._fits(now, dur, ch=c)]
            if free:
                return self._move(free[0], f"{broke} used up", now)
        if broke:
            wait = self.next_allowed(dur, now)
            wait = wait if wait is not None else self._keep
            why = "waiting for the next hop slot" if broke == "hop dwell slot" else f"{broke} used up"
            self._hold = (dur, now + wait, why)       # history is frozen while nothing is sent
            return self._say(Decision(WAIT, wait, why))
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
                if self.plan.agile and why.startswith("channel busy"):
                    return self._move((self._ch + 1) % len(self._chans), "LBT busy", now)
                return self._say(Decision(WAIT, self._listen, f"LBT: {why}"))
        return self._say(Decision(GO, channel_hz=self._hz(self._channel_at(now))))

    @_locked
    def extend(self, total: float, now: float | None = None) -> bool:
        """May the open burst grow to ``total`` seconds?  False = end it here and request() the rest anew."""
        if self.plan.unlimited:
            return True
        if self._burst is None:
            return False
        if self._max_burst is not None and total > self._max_burst + 1e-12:
            return False
        return not self._fits(self._burst[0], total, skip=self._burst, ch=self._burst[2])

    # -- report ---------------------------------------------------------------

    @_locked
    def status(self, now: float | None = None) -> str:
        now = self.clock() if now is None else now
        if self.plan.unlimited:
            return self.plan.describe()
        bits = [self.plan.describe()]
        c = self._channel_at(now) if self._per_ch else None
        for w, cap, label in self._windows:
            bits.append(f"{label}: {self._used(now - w, now, ch=c):.2f} of {cap:.2f} s used"
                        + (f" on {self._chans[c] / 1e6:.3f} MHz" if c is not None and self._hz(c) else ""))
        if self._hz(self._channel_at(now)) is not None:
            bits.append(f"channel {self._chans[self._channel_at(now)] / 1e6:.3f} MHz"
                        + (f", {self.moves} moves" if self.plan.agile else ""))
        if self.refused:
            bits.append(f"{self.refused} refused")
        if self.held_s:
            bits.append(f"held {self.held_s:.1f} s")
        if self._last_msg:
            bits.append(self._last_msg)
        return "; ".join(bits)
