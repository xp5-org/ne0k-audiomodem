# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Two-way CSS ranging (engine/ranging.py, from audiotestserver tests/CSS/css_ranging_*)."""
from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from modemgui.engine import ranging
from modemgui.engine.ranging import BurstParams, DETECT_DB, SPEED_OF_SOUND_M_S as C

FS = 48000


def test_distance_math():
    """css_ranging_selftest C: a known (rtt, turnaround) gives the one-way metres; a bad timing goes negative."""
    turn = 0.5
    rtt = turn + 2 * 5.0 / C
    assert ranging.distance_m(rtt, turn) == pytest.approx(5.0, abs=1e-9)
    assert ranging.distance_m(turn - 0.001, turn) < 0
    # the responder's clock runs 100 ppm fast: its turnaround reads long, ppm takes it back out
    assert ranging.distance_m(rtt, turn * (1 + 100e-6), ppm=100) == pytest.approx(5.0, abs=1e-6)
    assert ranging.distance_m(rtt, turn, bias_m=0.2) == pytest.approx(5.2)


def test_speed_of_sound_follows_temperature():
    assert ranging.speed_of_sound(0.0) == pytest.approx(331.3)
    assert ranging.speed_of_sound(20.0) == pytest.approx(343.21, abs=0.01)
    assert ranging.speed_of_sound(-10.0) == pytest.approx(325.2, abs=0.1)
    assert ranging.speed_of_sound(35.0) == pytest.approx(351.9, abs=0.1)
    assert ranging.SPEED_OF_SOUND_M_S == ranging.speed_of_sound(ranging.TEMP_C)
    with pytest.raises(ValueError):
        ranging.speed_of_sound(-300.0)


def test_burst_matches_the_reference_script():
    """A GUI node and the audiotestserver script send the same ranging waveform, so either can be either side."""
    tests = Path(__file__).resolve().parents[2] / "audiotestserver" / "tests"
    if not (tests / "CSS" / "css_ranging_analyze.py").exists():
        pytest.skip("audiotestserver not checked out beside ne0k-pyqt6-gui")
    for p in (tests, tests / "CSS"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    ref = pytest.importorskip("css_ranging_analyze")
    ep = dict(f_min=800.0, f_max=4000.0, symbol_dur=0.3, amplitude=0.3)
    mine = ranging.burst(FS, BurstParams(**ep))
    theirs = ref.ranging_burst(FS, ep)
    assert len(mine) == len(theirs)
    assert np.max(np.abs(mine - theirs)) < 1e-5


def _place(cap, x, at: float):
    """Add x into cap starting at fractional sample ``at`` (FFT delay, so sub-sample positions are exact)."""
    k = int(at)
    n = 1 << int(np.ceil(np.log2(len(x) + 64)))
    f = np.fft.rfftfreq(n)
    y = np.fft.irfft(np.fft.rfft(x, n) * np.exp(-2j * np.pi * f * (at - k)), n)[:len(x) + 32]
    cap[k:k + len(y)] += y[:max(0, min(len(y), len(cap) - k))]


def test_detection_needs_a_whole_burst_and_ignores_noise():
    p = BurstParams(symbol_dur=0.1)
    tmpl = ranging.preamble(FS, p)
    rng = np.random.default_rng(1)
    noise = rng.normal(0, 0.01, 4 * FS)
    assert all(f.score_db < DETECT_DB for f in ranging.fiducials(noise, tmpl, FS, 1))
    cap = noise.copy()
    _place(cap, ranging.burst(FS, p), 1000.3)
    got = ranging.fiducials(cap, tmpl, FS, 1)
    assert got[0].score_db > DETECT_DB + 10
    assert got[0].pos == pytest.approx(1000.3 + ranging.LEAD_S * FS, abs=0.5)
    cut = cap[:int(1000 + ranging.LEAD_S * FS + 0.7 * len(tmpl))]          # 70 % of the burst has arrived
    assert all(f.score_db < DETECT_DB for f in ranging.fiducials(cut, tmpl, FS, 1))


def _room(src, delays_m, gains, fs=FS, clock_ppm=0.0):
    """What one mic records of one burst: a sum of (path metres, gain) arrivals, sampled by a clock ``clock_ppm``
    fast.  Returns (signal, extra samples before the first arrival)."""
    out = np.zeros(len(src) + int(0.2 * fs))
    for d, g in zip(delays_m, gains):
        _place(out, src * g, d / C * fs)
    if clock_ppm:
        t = np.arange(int(len(out) * (1 + clock_ppm * 1e-6))) / (1 + clock_ppm * 1e-6)
        out = np.interp(t, np.arange(len(out)), out)
    return out


@pytest.mark.parametrize("dist,ppm", [(2.0, 0.0), (6.5, 0.0), (3.0, 120.0)])
def test_offline_two_captures_with_reflections_and_clock_skew(dist, ppm):
    """css_ranging_analyze over two synthetic captures: playback latencies differ, a wall reflection 4 ms behind
    the direct path is 1.6x LOUDER than it (the leading edge must still take the direct path), and the
    responder's sound card runs ``ppm`` fast."""
    p = BurstParams(symbol_dur=0.12)
    sig = ranging.burst(FS, p).astype(np.float64)
    spk_mic = (0.12, 0.18)                                                # each laptop's own speaker-to-mic metres
    rng = np.random.default_rng(int(dist * 10))
    n = 9 * FS
    ini, res = rng.normal(0, 0.003, n), rng.normal(0, 0.003, int(n * (1 + ppm * 1e-6)))
    t_req, turn_true = 0.6 * FS + 1777.25, 3.2                           # A plays at t_req (initiator samples)
    k = 1 + ppm * 1e-6                                                     # responder samples per initiator sample
    near = lambda s: ([s], [1.0])                                          # self-echo: one strong short path
    far = ([dist, dist + 4e-3 * C], [0.25, 0.4])                         # direct + a louder reflection
    # initiator capture: own request, then the reply
    a = _room(sig, *near(spk_mic[0])); _place(ini, a, t_req)
    t_reply = t_req + (dist / C) * FS + turn_true * FS                    # B plays turn_true after hearing A
    b = _room(sig, *far, clock_ppm=-ppm); _place(ini, b, t_reply)         # (_room adds each path's flight)
    # responder capture, on its own clock
    _place(res, _room(sig, *far, clock_ppm=ppm), t_req * k)
    _place(res, _room(sig, *near(spk_mic[1])), t_reply * k)
    r = ranging.analyse(ini, res, FS, p, ppm=ppm)
    bias = sum(spk_mic) / 2
    d = r.distance_m(bias_m=bias, ppm=ppm)
    assert d == pytest.approx(dist, abs=0.01), (d, r)
    if ppm:                                                                 # the skew, not corrected: > 4 cm
        assert abs(ranging.analyse(ini, res, FS, p).distance_m(bias_m=bias) - dist) > 0.04
    assert min(r.scores_db) > DETECT_DB


def test_weak_direct_path_under_a_dense_reverb_tail():
    """Laptops 17 ft apart (2026-11-21): the direct path reached the Mac 9 dB UNDER a reflection 5 ms behind it, with
    a dense tail of near-equal echoes over the next ~20 ms.  The fiducial must still sit on the direct path."""
    p = BurstParams(symbol_dur=0.12)
    sig = ranging.burst(FS, p).astype(np.float64)
    rng = np.random.default_rng(7)
    dist = 5.6
    lag_ms = [0, 5, 6.5, 8, 11, 13.5, 15, 19, 22]
    gain = [0.35, 1.0, 0.7, 0.9, 0.6, 0.8, 0.5, 0.6, 0.4]
    cap = rng.normal(0, 0.003, 4 * FS)
    t0 = 0.3 * FS + 123.4
    _place(cap, _room(sig, [dist + ms * 1e-3 * C for ms in lag_ms], gain), t0)
    got = ranging.fiducials(cap, ranging.preamble(FS, p), FS, 1)
    want = t0 + ranging.LEAD_S * FS + dist / C * FS
    assert got[0].pos == pytest.approx(want, abs=0.002 * FS * 0.05), (got[0].pos - want) / FS * 1000


# -- real rooms: the recorded corpus ------------------------------------------------------------------------------

def _corpus_dir() -> Path:
    import os
    env = os.environ.get("CSS_RANGING_CORPUS")
    if env:
        return Path(env)
    # GIT_SRC_DIR/ne0k-audiomodem/ne0k-pyqt6-gui/tests -> <container>/test_objoutput/css_corpus/laptop_ranging
    return Path(__file__).resolve().parents[4] / "test_objoutput" / "css_corpus" / "laptop_ranging"


def _corpus_cases() -> list:
    import json
    p = _corpus_dir() / "ranging_cases.json"
    return json.loads(p.read_text())["cases"] if p.is_file() else []


@pytest.mark.parametrize("case", _corpus_cases() or [None], ids=lambda c: c["name"] if c else "no-corpus")
def test_room_corpus_cases(case):
    """Every leg in css_corpus/laptop_ranging/ranging_cases.json, through the offline analyser, lands within its
    tolerance of the hand-measured distance (real rooms: weak direct paths, dense reverb, two sound cards)."""
    if case is None:
        pytest.skip(f"no ranging corpus at {_corpus_dir()}")
    d = _corpus_dir() / case["dir"]
    ini, fs = ranging.load_wav(d / case["initiator"])
    res, rfs = ranging.load_wav(d / case["responder"])
    p = BurstParams(**case["params"])
    got = ranging.analyse(ini, res, fs, p, rfs).distance_m()
    assert got == pytest.approx(case["truth_m"], abs=case["tol_m"]), (case["name"], got)


# -- live: two nodes over a simulated room, in real time ---------------------------------------------------------

class _Spec:
    rate = FS
    iq = False


class _Air:
    """Real-time medium: every block a node plays reaches every listener (itself included) along that pair's
    (delay, gain) taps after the node's playback latency; listeners also hear noise."""

    BLOCK = 480

    def __init__(self, taps: dict, latency: dict, noise: float = 0.002):
        self.taps, self.latency, self.noise = taps, latency, noise
        self.pipes = {n: _Pipe(self, n) for n in latency}
        self.t = 0
        self.fut = {n: np.zeros(4 * FS) for n in latency}               # listener -> samples from self.t on
        self.rng = np.random.default_rng(3)
        self.stop = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        t0 = time.monotonic()
        while not self.stop.is_set():
            B = self.BLOCK
            for tx, pipe in self.pipes.items():
                x = pipe._take(B)
                if not x.any():
                    continue
                for ln in self.pipes:
                    for d, g in self.taps[(tx, ln)]:
                        _place(self.fut[ln], x * g, self.latency[tx] + d / C * FS)
            for ln, pipe in self.pipes.items():
                f = self.fut[ln]
                pipe._hear(f[:B] + self.rng.normal(0, self.noise, B))
                self.fut[ln] = np.concatenate([f[B:], np.zeros(B)])
            self.t += B
            wait = t0 + self.t / FS - time.monotonic()
            if wait > 0:
                time.sleep(wait)


class _Pipe:
    def __init__(self, air, name):
        self.spec, self.name = _Spec(), name
        self.lock = threading.Lock()
        self.hist, self.base = np.zeros(0), 0
        self.txq = np.zeros(0)
        self.idle = threading.Event(); self.idle.set()

    def _take(self, n):
        with self.lock:
            x, self.txq = self.txq[:n], self.txq[n:]
            if not len(self.txq):
                self.idle.set()
        return np.concatenate([x, np.zeros(n - len(x))])

    def _hear(self, x):
        with self.lock:
            self.hist = np.concatenate([self.hist, x])
            if len(self.hist) > 30 * FS:
                cut = len(self.hist) - 30 * FS
                self.hist, self.base = self.hist[cut:], self.base + cut

    def history(self, n=None):
        with self.lock:
            h = self.hist if n is None else self.hist[-n:]
            return h.astype(np.float32), self.base + len(self.hist) - len(h)

    def play(self, x):
        with self.lock:
            self.txq = np.concatenate([self.txq, np.asarray(x, np.float64)])
            self.idle.clear()

    def wait_tx(self, timeout=None):
        return self.idle.wait(timeout)


def test_live_respond_and_initiate_over_a_room():
    """The control port's RANGE RESPOND / RANGE INIT over two simulated laptops 3 m apart: different playback
    latencies (37 / 81 ms, which must cancel), a reflection louder than the direct path, no coordination server."""
    dist, spk_mic = 3.0, {"A": 0.12, "B": 0.18}
    taps = {("A", "A"): [(spk_mic["A"], 0.8)], ("B", "B"): [(spk_mic["B"], 0.8)],
            ("A", "B"): [(dist, 0.2), (dist + 1.5, 0.35)], ("B", "A"): [(dist, 0.2), (dist + 1.5, 0.35)]}
    air = _Air(taps, {"A": 0.037 * FS, "B": 0.081 * FS})
    p = BurstParams(symbol_dur=0.08, amplitude=0.3)
    out = {}

    def resp():
        try:
            out["B"] = ranging.respond(air.pipes["B"], p, timeout=10, margin=0.4, tail=0.3)
        except Exception as e:                                             # surfaced by the assert below
            out["B"] = e

    try:
        time.sleep(0.3)
        th = threading.Thread(target=resp); th.start()
        time.sleep(0.5)
        a = ranging.initiate(air.pipes["A"], p, wait=10, tail=0.3)
        th.join(15)
    finally:
        air.stop.set(); air.th.join(2)
    b = out.get("B")
    assert isinstance(b, ranging.LegResult), b
    d = ranging.distance_m(a.interval_s, b.interval_s, bias_m=(spk_mic["A"] + spk_mic["B"]) / 2)
    assert d == pytest.approx(dist, abs=0.03), (d, a.rows(), b.rows())
    rows = dict(a.rows())
    assert rows["range.role"] == "initiator" and "range.rtt_s" in rows and float(rows["range.peer_db"]) > DETECT_DB
    assert "range.turnaround_s" in dict(b.rows())


def test_initiate_without_a_responder_says_so():
    air = _Air({("A", "A"): [(0.1, 0.8)]}, {"A": 0.02 * FS})
    try:
        with pytest.raises(ranging.RangingError, match="no reply within"):
            ranging.initiate(air.pipes["A"], BurstParams(symbol_dur=0.05), wait=1.5)
    finally:
        air.stop.set(); air.th.join(2)


def test_quiet_room_reply_waits_for_the_whole_request():
    """Laptops 2026-11-21: in a quiet room the first chirps of a request still arriving scored >20 dB at a
    Barker-shifted alignment that looked complete, and the responder keyed over the rest of the request (both
    chirping at once), and with the own burst ~44 dB over the peer's both bursts were timed in one window whose
    median the loud one lifted past the peer's (every responder leg failed).  The reply must start after the request has fully arrived, and the range must come out."""
    dist, spk_mic = 5.2, {"A": 0.15, "B": 0.15}
    taps = {("A", "A"): [(spk_mic["A"], 0.8)], ("B", "B"): [(spk_mic["B"], 0.8)],
            ("A", "B"): [(dist, 0.005), (dist + 2.0, 0.004)], ("B", "A"): [(dist, 0.005), (dist + 2.0, 0.004)]}
    # own burst ~44 dB over the peer's, as measured at 17 ft (75 vs 29 dB): one shared timing window lost the peer
    air = _Air(taps, {"A": 0.03 * FS, "B": 0.06 * FS}, noise=2e-5)
    p = BurstParams(symbol_dur=0.15, amplitude=0.3)
    out = {}

    def resp():
        try:
            out["B"] = ranging.respond(air.pipes["B"], p, timeout=15, margin=0.4, tail=0.3)
        except Exception as e:
            out["B"] = e

    try:
        time.sleep(0.3)
        th = threading.Thread(target=resp); th.start()
        time.sleep(0.5)
        a = ranging.initiate(air.pipes["A"], p, wait=15, tail=0.3)
        th.join(20)
    finally:
        air.stop.set(); air.th.join(2)
    b = out.get("B")
    assert isinstance(b, ranging.LegResult), b
    assert b.interval_s > len(ranging.preamble(FS, p)) / FS, b.rows()
    d = ranging.distance_m(a.interval_s, b.interval_s, bias_m=spk_mic["A"])
    assert d == pytest.approx(dist, abs=0.03), (d, a.rows(), b.rows())
