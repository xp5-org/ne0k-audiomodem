# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Link calibration: judge a pair by what the modem's own OFDM probe, BAT and DATA frames do on it.

``calibrate.py`` measures the channel once with its own multitone and estimator.  A pair can pass that and still
not hold an OFDM link: the probe the handshake grades may see far fewer usable carriers, and the channel can swing
between handshakes minutes apart.  This module measures with the modem's real pieces instead:

* the handshake probe, ``make_probe_audio`` at ``ofdm.amplitude``, graded by ``try_decode_probe`` into the BAT the
  link would use, with the PHY from the settings through ``ofdm_link.apply_phy``;
* DATA frames encoded at that BAT and decoded by the link's demodulator;
* several rounds spread over a minute or more, so the spread between handshakes shows.

Two drivers feed the same ``judge``:

* ``run_live`` -- two hosts, ``CALIBRATE LINK`` on the control port of both.  Each round is one real ``OfdmLink``
  handshake, mode oneway with sender both, then DATA frames each way and a short report frame each way, so both
  hosts end with both directions' numbers and reach the same verdict.
* ``simulate`` -- the same probe, allocator and demodulator through a channel function, for tests and offline
  checks.

A direction passes only when every round's probe was heard, the worst round keeps ``NEED_ACTIVE_FRAC`` of the
carriers and ``NEED_SPREAD`` of the best round's carriers, and ``NEED_DECODE`` of the DATA frames decoded.  The
verdict says in plain words which of these failed.  SNR is reported but not judged: the BAT already drops every
carrier below the allocator's margin, so a weak but steady pair runs on fewer carriers and holds.  A pair whose
carrier count swings does not: the table from a good round fails in a bad one.
"""
from __future__ import annotations

import dataclasses
import json
import statistics
import threading
import time

import numpy as np

from . import ofdm_link
from .modemcfg import OfdmConfig

NEED_ACTIVE_FRAC = 0.25        # worst round: usable carriers / data carriers
NEED_SPREAD = 0.5              # worst round's usable carriers / best round's: below this the channel swings
NEED_DECODE = 0.9              # DATA frames decoded / sent, all rounds
ROUNDS, GAP_S, FRAMES, FRAME_BYTES = 4, 20.0, 4, 64
N_FFT_ALL = (512, 1024, 2048, 4096)
TAG, REPORT = b"LCAL", b"LCRP"


@dataclasses.dataclass
class Probe:
    """One probe as graded by the receiver: usable carriers of the data carriers, median SNR, ISI ceiling, and the
    sender's sample clock against the receiver's in ppm, try_decode_probe's clock_ppm."""
    active: int
    carriers: int
    snr_db: float | None = None
    isi_db: float | None = None
    clock_ppm: float | None = None

    @classmethod
    def from_info(cls, info: dict) -> "Probe":
        return cls(int(info.get("n_active", 0)), int(info.get("n_carriers", 0)), info.get("snr_median_db"),
                   info.get("isi_ceiling_db"), info.get("clock_ppm"))


@dataclasses.dataclass
class Direction:
    """One direction over all rounds: the probe per round, None where none was heard, and the DATA counts.
    ``sent`` None = nobody reported how many frames arrived."""
    name: str
    probes: list = dataclasses.field(default_factory=list)
    sent: int | None = 0
    got: int = 0
    ok: bool = False
    reasons: list = dataclasses.field(default_factory=list)

    def rows(self, p: str) -> list[tuple[str, str]]:
        heard = [x for x in self.probes if x is not None]
        r = [(f"{p}.ok", "yes" if self.ok else "no"),
             (f"{p}.probes", f"{len(heard)}/{len(self.probes)} heard")]
        if heard:
            act = [x.active for x in heard]
            snr = [x.snr_db for x in heard if x.snr_db is not None]
            r += [(f"{p}.carriers", f"min={min(act)} median={statistics.median(act):g} max={max(act)} "
                                    f"of {heard[0].carriers}")]
            if snr:
                r.append((f"{p}.snr_db", f"min={min(snr):.1f} median={statistics.median(snr):.1f} max={max(snr):.1f}"))
            isi = [x.isi_db for x in heard if x.isi_db is not None]
            if isi:
                r.append((f"{p}.isi_ceiling_db", f"min={min(isi):.1f}"))
            ppm = [x.clock_ppm for x in heard if x.clock_ppm is not None]
            if ppm:
                r.append((f"{p}.clock_ppm", f"min={min(ppm):+.1f} median={statistics.median(ppm):+.1f} "
                                            f"max={max(ppm):+.1f}"))
        r.append((f"{p}.rounds", " ".join("-" if x is None else
                                          f"{x.active}c/{'?' if x.snr_db is None else f'{x.snr_db:.0f}'}dB"
                                          for x in self.probes)))
        r.append((f"{p}.frames", "no report" if self.sent is None else f"{self.got}/{self.sent} decoded"))
        if self.reasons:
            r.append((f"{p}.why", "; ".join(self.reasons)))
        return r


def judge(d: Direction, need_active_frac: float = NEED_ACTIVE_FRAC, need_spread: float = NEED_SPREAD,
          need_decode: float = NEED_DECODE) -> Direction:
    """Fill ``d.ok`` and ``d.reasons``: plain words for each requirement the direction misses."""
    why = []
    lost = [i + 1 for i, x in enumerate(d.probes) if x is None]
    heard = [x for x in d.probes if x is not None]
    if not d.probes:
        why.append("no rounds ran")
    if lost:
        why.append(f"no probe heard in round {','.join(map(str, lost))}: the handshake did not complete")
    if heard:
        n = max(1, heard[0].carriers)
        worst = min(heard, key=lambda x: x.active)
        best = max(x.active for x in heard)
        if worst.active < need_active_frac * n:
            why.append(f"too few usable carriers: {worst.active} of {n} in the worst round, the link needs "
                       f"{int(np.ceil(need_active_frac * n))}")
        if best and worst.active < need_spread * best:
            why.append(f"unstable channel: usable carriers swing from {best} to {worst.active} between rounds, so "
                       f"a table measured in a good moment fails in a bad one")
    if d.sent is None:
        why.append("the peer's report of the DATA frames never arrived")
    elif d.sent and d.got < need_decode * d.sent:
        why.append(f"DATA frames lost: {d.got} of {d.sent} decoded, the link needs "
                   f"{int(np.ceil(need_decode * d.sent))}")
    elif not d.sent and heard:
        why.append("no DATA frames were sent")
    d.reasons, d.ok = why, not why
    return d


@dataclasses.dataclass
class LinkCalResult:
    n_fft: int
    cp_ratio: float
    fs: int
    dirs: list                                   # [Direction]: this host's RX first, then its TX
    secs: float = 0.0
    notes: list = dataclasses.field(default_factory=list)
    native: tuple = (None, None, None, None)     # device native rates in Hz: our RX, our TX, the peer's RX and TX

    @property
    def ok(self) -> bool:
        return bool(self.dirs) and all(d.ok for d in self.dirs)

    def verdict(self) -> str:
        if self.ok:
            return "PASS: the OFDM link should hold on this pair at these settings"
        bad = [d for d in self.dirs if not d.ok]
        return "FAIL: " + " | ".join(f"{d.name}: {'; '.join(d.reasons)}" for d in bad)

    def rows(self, prefix: str = "lcal") -> list[tuple[str, str]]:
        p = f"{prefix}.{self.n_fft}"
        r = [(f"{p}.ok", "yes" if self.ok else "no"),
             (f"{p}.phy", f"n_fft={self.n_fft} cp_ratio={self.cp_ratio:g} fs={self.fs}"),
             (f"{p}.secs", f"{self.secs:.0f}")]
        for d in self.dirs:
            r += d.rows(f"{p}.{d.name}")
        r += [(f"{p}.note", n) for n in self.notes]
        r.append((f"{p}.verdict", self.verdict()))
        return r


def _hz(v) -> str:
    return "?" if not v else str(int(v))


def summary_rows(results: list, prefix: str = "lcal") -> list[tuple[str, str]]:
    """Every n_fft's rows, then the device rates, the clock offset each way, the overall verdict and the best
    passing n_fft.  clock_ppm rx is the peer's sample clock against ours as our receiver measured it, tx ours
    against the peer's as its receiver measured it; one sound card per host gives rx close to minus tx."""
    r = []
    for res in results:
        r += res.rows(prefix)
    nat = [None, None, None, None]
    for res in results:
        nat = [a or b for a, b in zip(nat, res.native)]
    if results:
        r.append((f"{prefix}.native_hz", f"rx={_hz(nat[0])} tx={_hz(nat[1])} peer_rx={_hz(nat[2])} "
                                         f"peer_tx={_hz(nat[3])} stream={results[0].fs}"))
    ppm = []
    for i in (0, 1):
        v = [x.clock_ppm for res in results for d in res.dirs[i:i + 1] for x in d.probes
             if x is not None and x.clock_ppm is not None]
        ppm.append("?" if not v else f"{statistics.median(v):+.1f}")
    if results:
        r.append((f"{prefix}.clock_ppm", f"rx={ppm[0]} tx={ppm[1]}"))
    good = [x for x in results if x.ok]
    r.append((f"{prefix}.ok", "yes" if good else "no"))
    if good:
        best = min(good, key=lambda x: (x.cp_ratio, x.n_fft))
        r.append((f"{prefix}.recommend", f"n_fft={best.n_fft} cp_ratio={best.cp_ratio:g}"))
    else:
        r.append((f"{prefix}.recommend", "none: no tried n_fft holds a link on this pair; move the devices closer, "
                                         "raise the volume or try other n_fft sizes, nfft=all"))
    return r


# -- offline: the modem's probe, allocator and demodulator through a channel function -------------------------------

def _frames_audio(H, c: OfdmConfig, bat, band, n: int, nbytes: int):
    """(audio, chunks per frame): ``n`` DATA frames of ``nbytes`` at ``bat``, levelled like the link's."""
    per = -(-nbytes // c.chunk_bytes)
    parts = []
    for i in range(n):
        body = bytes((i * 37 + k) & 0xFF for k in range(per * c.chunk_bytes))
        a = H.make_data_audio(c.fs, body, bat, band, c.chunk_bytes, seq0=i * per)
        a, _ = H.scale_hs_tx(a, c.amplitude, c.fs, is_probe=False, band=band)
        parts += [np.zeros(int(0.5 * c.fs), np.float32), a]
    parts.append(np.zeros(int(0.5 * c.fs), np.float32))
    return np.concatenate(parts), per


def _frames_decoded(H, c: OfdmConfig, y, bat, band, n: int, per: int) -> int:
    dem = ofdm_link.H_dem(H, c, bat, band)
    with ofdm_link._quiet("decode"):
        _, chunks = dem.decode_samples(np.asarray(y, np.float64))
    return sum(all((i * per + k) in chunks for k in range(per)) for i in range(n))


def simulate(c: OfdmConfig, chan, rounds: int = ROUNDS, frames: int = FRAMES, nbytes: int = FRAME_BYTES,
             names=("a_to_b", "b_to_a")) -> LinkCalResult:
    """Both directions of a pair through ``chan(x, round, phase, direction) -> y``; ``phase`` is "probe" or
    "data", ``direction`` 0 or 1.  The result also carries ``held``: per direction, the DATA frames decoded at the
    FIRST round's table in every round, which is what a link that keeps one table for minutes would get."""
    H, _ = ofdm_link._imports()
    ofdm_link.apply_phy(c)
    band, fs = (c.freq_lo, c.freq_hi), c.fs
    probe, _ = H.scale_hs_tx(H.make_probe_audio(fs, band), c.amplitude, fs, is_probe=True, band=band)
    pad = np.zeros(fs, np.float32)
    dirs, held = [], []
    t0 = time.monotonic()
    for d, name in enumerate(names):
        dr = Direction(name, sent=0)
        first, h_got, h_sent = None, 0, 0
        for k in range(rounds):
            y = chan(np.concatenate([pad, probe, pad]), k, "probe", d)
            with ofdm_link._quiet("decode"):
                got = H.try_decode_probe(y, fs, rates=(fs,), band=band)
            if not got:
                dr.probes.append(None)
                continue
            _, wire, info = got
            dr.probes.append(Probe.from_info(info))
            bat = H.data_bat(wire, fs, band, c.chunk_bytes)
            first = bat if first is None else first
            for tbl, is_held in ((bat, False), (first, True)):
                if is_held and k == 0:
                    continue
                if not (tbl > 0).any():
                    n_ok = 0                     # graded as carrying nothing: every frame is lost
                else:
                    with ofdm_link._quiet("encode"):
                        x, per = _frames_audio(H, c, tbl, band, frames, nbytes)
                    n_ok = _frames_decoded(H, c, chan(x, k, "data", d), tbl, band, frames, per)
                if is_held:
                    h_got, h_sent = h_got + n_ok, h_sent + frames
                else:
                    dr.got, dr.sent = dr.got + n_ok, dr.sent + frames
                    if k == 0:
                        h_got, h_sent = h_got + n_ok, h_sent + frames
        dirs.append(judge(dr))
        held.append((h_got, h_sent))
    res = LinkCalResult(c.n_fft, c.cp_ratio, fs, dirs, time.monotonic() - t0)
    res.held = held
    return res


# -- live: real OfdmLink handshakes between two hosts ----------------------------------------------------------------

def _pack_report(rnd: int, got: int, sent: int, probe: Probe | None, native=(None, None)) -> bytes:
    """``native``: this host's RX and TX device rates in Hz, None unknown."""
    p = None if probe is None else [probe.active, probe.carriers, probe.snr_db, probe.isi_db, probe.clock_ppm]
    d = [None if not v else int(v) for v in native]
    return REPORT + json.dumps({"r": rnd, "g": got, "n": sent, "p": p, "d": d}, separators=(",", ":")).encode()


def _parse_report(data: bytes):
    """A tuple of round, frames got, frames sent, Probe or None, and the peer's RX and TX rates in Hz as a pair; a
    report without clock_ppm or rates reads as None for them."""
    if not data.startswith(REPORT):
        return None
    try:
        d = json.loads(data[len(REPORT):].decode())
        p = d.get("p")
        nat = d.get("d") or [None, None]
        probe = None if p is None else Probe(int(p[0]), int(p[1]), p[2], p[3], p[4] if len(p) > 4 else None)
        return (int(d["r"]), int(d["g"]), int(d["n"]), probe,
                tuple(None if not v else int(v) for v in (list(nat) + [None, None])[:2]))
    except (ValueError, KeyError, TypeError, IndexError):
        return None


def native_rates(session) -> tuple:
    """RX and TX native rates in Hz as a pair: what the connector lists for each open device, None where it lists
    none."""
    pipe = getattr(session, "pipe", None)
    reg = getattr(session, "registry", None)
    out = []
    for addr, kind in ((getattr(pipe, "rx_addr", None), "source"), (getattr(pipe, "tx_addr", None), "sink")):
        rate = None
        if addr and reg is not None:
            name, _, dev = addr.split(";")[0].partition(":")
            try:
                devs = [d for d in reg.list_devices(kind) if d.connector == name]
            except Exception:
                devs = []
            for d in devs:
                if d.address == addr.split(";")[0] or d.name == dev or (not dev and d.default):
                    rate = d.rate_hint
                    break
        out.append(rate)
    return tuple(out)


class _Round:
    """What one round's link heard: the peer's probe, its DATA frames and its report."""

    def __init__(self, rnd: int) -> None:
        self.rnd, self.probe, self.frames, self.report = rnd, None, set(), None
        self.cv = threading.Condition()

    def on_probe(self, info: dict, wire: bytes) -> None:
        with self.cv:
            self.probe = Probe.from_info(info)

    def on_data(self, data: bytes) -> None:
        with self.cv:
            if data.startswith(TAG):
                try:
                    r, i = (int(v) for v in data[len(TAG):len(TAG) + 6].decode().split(":"))
                except ValueError:
                    return
                if r == self.rnd:
                    self.frames.add(i)
            else:
                rep = _parse_report(data)
                if rep and rep[0] == self.rnd:
                    self.report = rep
            self.cv.notify_all()

    def wait(self, pred, secs: float, stop: threading.Event) -> bool:
        end = time.monotonic() + secs
        with self.cv:
            while not pred() and not stop.is_set():
                left = end - time.monotonic()
                if left <= 0:
                    return False
                self.cv.wait(min(left, 0.5))
            return pred()


def _frame(rnd: int, i: int, nbytes: int) -> bytes:
    head = TAG + f"{rnd:02d}:{i:03d}".encode()
    return head + bytes((rnd * 31 + i * 7 + k) & 0xFF for k in range(max(0, nbytes - len(head))))


BUSY = threading.Lock()        # one link calibration per process: the control port's or the GUI button's


def default_role(node_id: int, peer_id: int) -> str:
    return "initiator" if node_id < peer_id else "responder"


def run_pair(session, base: OfdmConfig, role: str | None = None, nffts=None, rounds: int = ROUNDS,
             gap_s: float = GAP_S, frames: int = FRAMES, nbytes: int = FRAME_BYTES, log=lambda m: None,
             stop: threading.Event | None = None) -> list:
    """CALIBRATE LINK and the GUI's Calibrate link button: ``run_live`` at each n_fft of ``nffts``, default
    ``base``'s, each checked against the OFDM grid first.  ``role`` defaults to the lower node id = initiator.
    RuntimeError when another link calibration is running; ofdmgrid.GridError for an n_fft the band cannot take."""
    from . import ofdmgrid
    role = role or default_role(base.node_id, base.peer_id)
    cfgs = [ofdmgrid.validate_set(base, "n_fft", n) if n != base.n_fft else base for n in (nffts or [base.n_fft])]
    if not BUSY.acquire(blocking=False):
        raise RuntimeError("a link calibration is already running")
    try:
        out = []
        for c in cfgs:
            if stop is not None and stop.is_set():
                break
            out.append(run_live(session, c, role, rounds, gap_s, frames, nbytes, log=log, stop=stop))
        return out
    finally:
        BUSY.release()


def run_live(session, base: OfdmConfig, role: str, rounds: int = ROUNDS, gap_s: float = GAP_S,
             frames: int = FRAMES, nbytes: int = FRAME_BYTES, log=lambda m: None,
             stop: threading.Event | None = None) -> LinkCalResult:
    """``rounds`` real handshakes with the peer at ``base``'s PHY, each followed by ``frames`` DATA frames each way
    and a report frame each way.  Both hosts run it with opposite ``role``, the same rounds, gap_s, frames, nbytes
    and the same OFDM PHY settings."""
    stop = stop or threading.Event()
    c = dataclasses.replace(base, mode="oneway", sender="both", role=role, hs_timeout_s=min(base.hs_timeout_s, 150.0))
    rx, tx = Direction("rx", sent=0), Direction("tx", sent=0)
    notes = []
    here = native_rates(session)
    peer = (None, None)
    t0 = time.monotonic()
    for k in range(rounds):
        if stop.is_set():
            break
        st = _Round(k)
        link = ofdm_link.OfdmLink(session, c, log=lambda m, k=k: log(f"lcal r{k + 1}: {m}"))
        link.on_probe, link.on_data = st.on_probe, st.on_data
        link.start()
        try:
            up = link.wait_up(c.hs_timeout_s) and link.up
            my_tx = None
            if up:
                bat = getattr(link, "_tx_bat", None)
                if bat is not None:
                    my_tx = Probe(int((bat > 0).sum()), int(len(bat)))
            if not up:
                notes.append(f"round {k + 1}: handshake failed ({link.fail_reason or 'timeout'})")
                rx.probes.append(st.probe)
                tx.probes.append(None)
                continue
            air = frames * (nbytes / max(1.0, link.capacity) * 3.0 + c.gap_s + 2.0) + 30.0

            def send_mine():
                for i in range(frames):
                    if stop.is_set() or not link.send(_frame(k, i, nbytes)):
                        break

            def send_report():
                link.send(_pack_report(k, len(st.frames), frames, st.probe, here))

            if role == "initiator":
                send_mine()
                st.wait(lambda: len(st.frames) >= frames and st.report is not None, 2 * air, stop)
                send_report()
            else:
                st.wait(lambda: len(st.frames) >= frames, air, stop)
                send_mine()
                send_report()
                st.wait(lambda: st.report is not None, air, stop)
            rx.probes.append(st.probe)
            rx.got, rx.sent = rx.got + len(st.frames), rx.sent + frames
            rep = st.report
            if rep is None:
                tx.probes.append(my_tx)
                tx.sent = None
                notes.append(f"round {k + 1}: the peer's report was not heard")
            else:
                # the peer graded our probe: its report has the SNR, our TX table has the carriers
                tx.probes.append(rep[3] or my_tx)
                peer = tuple(a or b for a, b in zip(rep[4], peer))
                if tx.sent is not None:
                    tx.got, tx.sent = tx.got + rep[1], tx.sent + rep[2]
        finally:
            link.stop()
        if k + 1 < rounds and stop.wait(gap_s):
            break
    return LinkCalResult(c.n_fft, c.cp_ratio, c.fs, [judge(rx), judge(tx)], time.monotonic() - t0, notes,
                         here + peer)
