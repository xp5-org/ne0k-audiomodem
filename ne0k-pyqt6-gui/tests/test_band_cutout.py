# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""HF skip on a running p2p OFDM link: a band cutout a third of the band wide rolls slowly across it (lower ->
middle -> upper -> back), with the static left where the signal was, then goes away.

The question this answers, per link mode (half, full fdd, full ec): does the link
  - ride it out without falling back to the handshake / BAT exchange (the same link object, one BAT exchange),
  - keep delivering in every third of the band the cutout passes through,
  - renegotiate its table down while the cutout is on (the in-link table change, MSG_TABLE),
  - and back up once it has gone,
or does the EVM ramp up until frames fail?

The channel is impair.py's (prereqs/gnuradio): audio=1 + a notch= moved by this test's sweep, on what each end
receives (both directions), plus AWGN that is always there.  Each scenario runs once per mode (module fixture)
and prints its timeline (cutout centre, sends ok / tried per direction, receiver EVM, table bits) in 10 s bins.

The requirement tests assert the behaviour wanted.  Where the modem does not have it yet they are strict xfails
(GAPS below, measured 2026-11-23), so the day it is built the xfail turns into a failure and GAPS must be updated.
"""
from __future__ import annotations

import os
import re
import sys
import threading
import time

import numpy as np
import pytest

pytest.importorskip("scipy")

HERE = os.path.dirname(os.path.abspath(__file__))


def _find_impair() -> str | None:
    d = HERE
    for _ in range(8):
        p = os.path.join(d, "prereqs", "gnuradio")
        if os.path.exists(os.path.join(p, "impair.py")):
            return p
        d = os.path.dirname(d)
    return None


_IMP = _find_impair()
if _IMP is None:
    pytest.skip("prereqs/gnuradio/impair.py not found", allow_module_level=True)
sys.path.insert(0, _IMP)
import impair                                                          # noqa: E402

from modemgui.audio import pipe as audiopipe                           # noqa: E402

FS = 48000
BAND = (200.0, 2700.0)
WIDTH_HZ = 1000.0                   # notch FWHM: about a third of the 2.5 kHz band
DEPTH_DB = 40.0
LO_C, HI_C = 620.0, 2280.0          # cutout centre at the lower / upper third
THIRDS = (("lower", BAND[0], 1030.0), ("middle", 1030.0, 1870.0), ("upper", 1870.0, BAND[1]))
NOISE_RMS = 0.004                   # the static: ~25 dB under the OFDM signal (amplitude 0.3 peak)
CLEAN_S, SWEEP_S, AFTER_S = 15.0, 60.0, 40.0    # before / each way of the sweep (two ways) / after
PAYLOAD = 16

MODES = {
    "half": dict(mode="half"),
    "full-fdd": dict(mode="full", duplex="fdd", channel="line"),
    "full-ec": dict(mode="full", duplex="ec", channel="line"),
}

# (requirement, mode) -> why it is not met yet.  Strict xfails: fill in from what a run measured, never guessed.
GAPS: dict[tuple[str, str], str] = {
    ("back_up", "half"): ("half has the data step-up (FRAME_TIMING.md 3.7a B1) but no re-probe (B2, open decision 1: a "
                          "5 s probe does not fit a window), so carriers graded to 0 stay off; 88 -> 58/44 and 58/52 bits after "
                          "the sweep, 40 s on, in two runs (2026-11-23)"),
}


# -- the channel ------------------------------------------------------------------------------------------------------

class Sweep:
    """Where the cutout is: None before start() and after stop(), else the centre in Hz, a triangle
    LO_C -> HI_C -> LO_C over 2 * SWEEP_S."""

    def __init__(self):
        self.t0 = self.t1 = None

    def start(self):
        self.t0 = time.monotonic()

    def stop(self):
        self.t1 = time.monotonic()

    def centre(self, now: float | None = None) -> float | None:
        now = time.monotonic() if now is None else now
        if self.t0 is None or (self.t1 is not None and now >= self.t1) or now < self.t0:
            return None
        u = ((now - self.t0) / SWEEP_S) % 2.0
        return LO_C + (HI_C - LO_C) * (1.0 - abs(u - 1.0))


def third_of(hz: float | None) -> str | None:
    if hz is None:
        return None
    return next(n for n, a, b in THIRDS if a <= hz < b or (n == "upper" and hz >= a))


class SkipChannel:
    """What one end hears: the far end through impair.PathImpair (audio=1, notch= at the sweep's centre, 0 dB deep
    while there is no cutout so the latency never changes), plus static that is always there."""

    def __init__(self, sweep: Sweep | None, seed: int, noise_rms: float = NOISE_RMS):
        self.sweep = sweep
        self.imp = impair.parse(f"audio=1,notch=1450@{WIDTH_HZ:g}@0")
        self.path = impair.PathImpair(self.imp, FS, seed)
        assert self.path.eq is not None and self.path.eq.imp is self.imp
        self.rng = np.random.default_rng(seed)
        self.noise = noise_rms

    def set_notch(self, hz: float | None) -> None:
        self.imp["notch"] = (1450.0, WIDTH_HZ, 0.0, 1450.0, 1.0) if hz is None else (hz, WIDTH_HZ, DEPTH_DB, hz, 1.0)

    def __call__(self, x: np.ndarray) -> np.ndarray:
        if self.sweep is not None:
            self.set_notch(self.sweep.centre())
        y = self.path.process(np.asarray(x, np.float32).astype(np.complex64)).real
        y = y + self.rng.standard_normal(len(y)) * self.noise
        return np.clip(y, -1, 1).astype(np.float32)


_CHANNELS: dict[int, SkipChannel] = {}
_orig_on_rx = audiopipe.AudioPipe._on_rx


def _on_rx(self, x):
    ch = _CHANNELS.get(id(self))
    _orig_on_rx(self, ch(x) if ch is not None and len(x) else x)


@pytest.fixture(scope="module")
def channel_hook():
    """Every block a pipe receives goes through its channel, so every link P2pLink builds hears the same air."""
    audiopipe.AudioPipe._on_rx = _on_rx
    yield _CHANNELS
    audiopipe.AudioPipe._on_rx = _orig_on_rx
    _CHANNELS.clear()


def _tone_db(y: np.ndarray, hz: float) -> float:
    t = np.arange(len(y)) / FS
    return 20 * np.log10(abs(np.vdot(np.exp(2j * np.pi * hz * t), y)) / len(y) + 1e-12)


def test_the_channel_cuts_the_third_it_is_on_and_leaves_the_static():
    """The tool itself: with the cutout on the lower third a 600 Hz tone drops by > 25 dB, 2300 Hz is untouched, and
    the noise is still there inside the cut (the static stays where the signal went)."""
    t = np.arange(4 * FS) / FS
    x = (0.1 * (np.sin(2 * np.pi * 600 * t) + np.sin(2 * np.pi * 2300 * t))).astype(np.float32)
    clean, cut = SkipChannel(None, 1, noise_rms=0.0), SkipChannel(None, 1, noise_rms=0.0)
    cut.set_notch(LO_C)
    yc = np.concatenate([clean(x[i:i + 1024]) for i in range(0, len(x), 1024)])[FS:]
    yn = np.concatenate([cut(x[i:i + 1024]) for i in range(0, len(x), 1024)])[FS:]
    assert _tone_db(yc, 600) - _tone_db(yn, 600) > 25
    assert abs(_tone_db(yc, 2300) - _tone_db(yn, 2300)) < 1
    st = SkipChannel(None, 2)
    st.set_notch(LO_C)
    z = np.concatenate([st(np.zeros(1024, np.float32)) for _ in range(4 * FS // 1024)])[FS:]
    f = np.fft.rfftfreq(len(z), 1 / FS)
    p = np.abs(np.fft.rfft(z)) ** 2
    inside, outside = p[(f > 500) & (f < 740)].mean(), p[(f > 2000) & (f < 2500)].mean()
    assert abs(10 * np.log10(inside / outside)) < 1.5            # flat static, notch or not
    s = Sweep(); s.t0 = 0.0
    assert [third_of(s.centre(k * SWEEP_S / 2)) for k in range(5)] == ["lower", "middle", "upper", "middle", "lower"]


# -- the scenario -----------------------------------------------------------------------------------------------------

def _run(mode: str, hook: dict) -> dict:
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.engine.p2p_link import P2pLink

    sweep, reg, ends = Sweep(), Registry(), []
    bus = f"cut{mode.replace('-', '')}{os.getpid()}"
    for k, (me, peer, rx, tx) in enumerate(((1, 2, f"loop:{bus}b", f"loop:{bus}a"),
                                            (2, 1, f"loop:{bus}a", f"loop:{bus}b"))):
        s = Session(reg, FS, 1024)
        s.keyup_tone = False
        s.open(rx, tx)
        hook[id(s._pipe)] = SkipChannel(sweep, 10 + k)
        lines: list[tuple[float, str]] = []
        evm: list[tuple[float, float]] = []          # every frame this end decoded (the link's "rx" events, all modes)
        s.event_hooks.append(lambda ev, e=evm: _evm_hook(ev, e))
        p = P2pLink(s, OfdmConfig(freq_lo=BAND[0], freq_hi=BAND[1], **MODES[mode]), me, peer,
                    log=lambda m, l=lines: l.append((time.monotonic(), m)))
        p.got, p.lines, p.sess, p.evm = [], lines, s, evm
        p.on_data = lambda src, d, p=p: p.got.append(d)
        ends.append(p)
    a, b = ends
    rep: dict = {"mode": mode, "sends": {"a>b": [], "b>a": []}, "bits": [], "links": None}
    try:
        for p in ends:
            p.start()
        lk = a._ensure()
        assert lk.wait_up(150) and b._ensure().wait_up(60), (a.link.fail_reason, b.link.fail_reason)
        la, lb = a.link, b.link
        rep["bits0"] = {"a": int(la._tx_bat.sum()), "b": int(lb._tx_bat.sum())}
        t_start = time.monotonic()
        stop_at = [t_start + CLEAN_S + 2 * SWEEP_S + AFTER_S]

        def pusher(src, dst_id, key):
            i = 0
            while time.monotonic() < stop_at[0]:
                data = f"{key} {i:05d}".ljust(PAYLOAD).encode()[:PAYLOAD]
                t0 = time.monotonic()
                ok = src.send(dst_id, data)
                rep["sends"][key].append((t0, time.monotonic(), sweep.centre(t0), bool(ok), data))
                i += 1
                if not ok:
                    time.sleep(0.5)

        def sampler():
            while time.monotonic() < stop_at[0] + 5:
                x, y = a.link, b.link
                rep["bits"].append((time.monotonic(), sweep.centre(),
                                    int(x._tx_bat.sum()) if x is not None and x._tx_bat is not None else 0,
                                    int(y._tx_bat.sum()) if y is not None and y._tx_bat is not None else 0,
                                    getattr(x, "tx_gen", 0), getattr(y, "tx_gen", 0)))
                time.sleep(1.0)

        th = [threading.Thread(target=pusher, args=(a, 2, "a>b"), daemon=True),
              threading.Thread(target=pusher, args=(b, 1, "b>a"), daemon=True),
              threading.Thread(target=sampler, daemon=True)]
        for t in th:
            t.start()
        time.sleep(CLEAN_S)
        sweep.start()
        time.sleep(2 * SWEEP_S)
        sweep.stop()
        rep["t_cut"] = (sweep.t0, sweep.t1)
        for t in th:
            t.join(max(1.0, stop_at[0] - time.monotonic() + 90))
        rep["t0"] = t_start
        rep["links"] = {"a": a.link is la, "b": b.link is lb}
        rep["state"] = {"a": a.link.state, "b": b.link.state}
        rep["gen"] = {"a": la.tx_gen, "b": lb.tx_gen}
        rep["bits1"] = {"a": int(la._tx_bat.sum()), "b": int(lb._tx_bat.sum())}
        rep["bat_exchanges"] = {k: sum("bat exchanged" in m for _, m in p.lines) for k, p in (("a", a), ("b", b))}
        rep["link_starts"] = {k: sum("p2p link to" in m for _, m in p.lines) for k, p in (("a", a), ("b", b))}
        rep["got"] = {"a>b": b"".join(b.got), "b>a": b"".join(a.got)}
        rep["evm"] = {"a>b": list(b.evm), "b>a": list(a.evm)}
        rep["retries"] = {"a": la.retry_count, "b": lb.retry_count}
        rep["lost"] = {"a": la.lost_frames, "b": lb.lost_frames}
        rep["table_lines"] = sorted(((k, t, m) for k, p in (("a", a), ("b", b)) for t, m in p.lines
                                     if "table" in m or "graded" in m or "probe" in m), key=lambda e: e[1])
    finally:
        for p in ends:
            p.stop()
            hook.pop(id(p.sess._pipe), None)
            p.sess.close()
    print(_timeline(rep), flush=True)
    return rep


_EVM = re.compile(r"evm=([0-9.]+)%")


def _evm_hook(ev, out):
    if getattr(ev, "kind", None) == "rx":
        m = _EVM.search(getattr(ev, "detail", "") or "")
        if m:
            out.append((time.monotonic(), float(m.group(1))))


def _delivered(rep, key, data) -> bool:
    return data in rep["got"][key]


def _timeline(rep) -> str:
    t0, out = rep["t0"], [f"== band cutout, {rep['mode']}: handshake table bits {rep['bits0']}, end {rep.get('bits1')}, "
                          f"gen {rep.get('gen')}, BAT exchanges {rep.get('bat_exchanges')}, "
                          f"link starts {rep.get('link_starts')}, same links {rep['links']}, "
                          f"retries {rep.get('retries')}, lost frames {rep.get('lost')}",
                          "   t   cutout   a>b ok/try evm%   b>a ok/try evm%   bits a/b  gen a/b"]
    end = t0 + CLEAN_S + 2 * SWEEP_S + AFTER_S + 10
    for w in np.arange(t0, end, 10.0):
        cen = [c for t, c, *_ in rep["bits"] if w <= t < w + 10]
        cs = "  --  " if not cen or all(c is None for c in cen) else \
            f"{np.mean([c for c in cen if c is not None]):6.0f}"
        row = [f"{w - t0:4.0f}  {cs}"]
        for key in ("a>b", "b>a"):
            ss = [s for s in rep["sends"][key] if w <= s[0] < w + 10]
            ok = sum(1 for s in ss if s[3] and _delivered(rep, key, s[4]))
            ev = [e for t, e in rep["evm"][key] if w <= t < w + 10]
            row.append(f"{ok:5d}/{len(ss):<4d} {np.mean(ev) if ev else float('nan'):5.1f}")
        bt = [r for r in rep["bits"] if w <= r[0] < w + 10]
        row.append(f"{bt[-1][2]:4d}/{bt[-1][3]:<4d} {bt[-1][4]}/{bt[-1][5]}" if bt else "")
        out.append("   ".join(row))
    out += [f"   {k} {t - t0:6.1f} {m}" for k, t, m in rep["table_lines"][:60]]
    return "\n".join(out)


@pytest.fixture(scope="module", params=list(MODES))
def run(request, channel_hook):
    return _run(request.param, channel_hook)


def _gap(request, req, mode):
    why = GAPS.get((req, mode))
    if why:
        request.applymarker(pytest.mark.xfail(strict=True, reason=why))


def test_never_falls_back_to_the_handshake(run, request):
    _gap(request, "no_fallback", run["mode"])
    assert run["links"] == {"a": True, "b": True}, _timeline(run)
    assert run["bat_exchanges"] == {"a": 1, "b": 1} and run["link_starts"] == {"a": 1, "b": 1}, _timeline(run)
    assert run["state"] == {"a": "up", "b": "up"}, _timeline(run)


def test_delivers_in_every_third_the_cutout_passes(run, request):
    _gap(request, "delivers", run["mode"])
    miss = []
    for key in ("a>b", "b>a"):
        for name, _, _ in THIRDS:
            ok = [s for s in run["sends"][key] if third_of(s[2]) == name and s[3] and _delivered(run, key, s[4])]
            if not ok:
                miss.append(f"{key} {name}")
    assert not miss, f"nothing delivered: {miss}\n" + _timeline(run)


def test_table_renegotiates_down_under_the_cutout(run, request):
    _gap(request, "steps_down", run["mode"])
    t0, t1 = run["t_cut"]
    for k, i in (("a", 2), ("b", 3)):
        during = [r[i] for r in run["bits"] if t0 <= r[0] < t1]
        assert during and min(during) < run["bits0"][k], (k, _timeline(run))
    assert run["gen"]["a"] >= 1 and run["gen"]["b"] >= 1, _timeline(run)


def test_table_comes_back_up_after_the_cutout(run, request):
    _gap(request, "back_up", run["mode"])
    t0, t1 = run["t_cut"]
    for k, i in (("a", 2), ("b", 3)):
        during = [r[i] for r in run["bits"] if t0 <= r[0] < t1]
        assert during and min(during) < run["bits0"][k], f"{k}: never went down, so never came back\n" + _timeline(run)
        assert run["bits1"][k] >= 0.9 * run["bits0"][k], (k, run["bits1"], run["bits0"], _timeline(run))
