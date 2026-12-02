#!/usr/bin/env python3
"""css_sense.c, the c89 CSS link's carrier sense, against the Qt app's CssLink._rx sense loop, window for window.

    css_sense_regress.py [workdir]        (run with the Qt app's Python: numpy, scipy and modemgui importable)

The reference is CssLink._rx with the decode taken out: Qt's own LevelFloor for general.carrier_detect level, Qt's own
cca.Presence for carrier_detect signal, the pre-roll, the burst hang and channel_busy's 0.4 s settle, fed in the
1024-sample blocks the session tap delivers, an own-TX block skipped whole.  Both sides get the same audio; each scene
must give the same busy and in-burst flag on every 50 ms window, the same burst count and the same channel_busy
answer after every block.  A window may differ only where a detector sits within float rounding of its threshold, as
cca_regress.py allows: at most 0.2 % of the windows, and never a burst more or less.

Scenes, each with what it must show beyond the match:
  level-step      level sense, the room 6 dB louder from 8 s, under the margin: never busy, the floor follows it up
  level-packet    level sense, a CSS packet 25 dB over the room: busy through the packet, one burst
  level-fixed     margin 0, the fixed css.carrier_db: a -45 dBFS room reads busy throughout
  signal-packet   signal sense, a CSS packet 6 dB under pink noise: busy inside the packet, nowhere else
  signal-noise    signal sense, loud pink noise bursts and clicks: never busy, where level sense is
  signal-muted    signal sense, a packet with an own-TX stretch in the middle: muted blocks are not judged
The C side is css_sense.c + cca.c + fftc.c, built here as a shared library."""
import collections
import ctypes as C
import dataclasses
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
QT = os.path.join(os.path.dirname(SRC), "ne0k-pyqt6-gui")
sys.path[:0] = [QT, os.path.join(QT, "tests")]
from modemgui.engine import cca, css_link                  # noqa: E402
from modemgui.engine.levelfloor import LevelFloor          # noqa: E402
from modemgui.engine.modemcfg import CssConfig             # noqa: E402

FS = 48000
BLOCK = 1024
SETTLE = 0.4
fails = []


class CcaSpec(C.Structure):
    _fields_ = [("fs", C.c_int), ("band", C.c_double * 2), ("nofdm", C.c_int), ("ofdm_n", C.c_int * 4), ("ofdm_cp", C.c_int * 4),
                ("have_chirp", C.c_int), ("chirp", C.c_double * 3), ("ntones", C.c_int), ("tones", C.c_double * 4),
                ("ofdm_thr", C.c_double), ("chirp_thr", C.c_double)]


class SCfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("signal", C.c_int), ("carrier_db", C.c_double), ("margin_db", C.c_double),
                ("hang_s", C.c_double), ("symbol_dur", C.c_double), ("gap_frac", C.c_double), ("spec", CcaSpec)]


class SSt(C.Structure):
    _fields_ = [("windows", C.c_long), ("busy_windows", C.c_long), ("bursts", C.c_long), ("busy", C.c_int),
                ("in_burst", C.c_int), ("thr_db", C.c_double), ("floor_db", C.c_double), ("last_busy_age_s", C.c_double)]


class QtSense:
    """CssLink._rx minus the receiver: per 50 ms window busy by LevelFloor or Presence, pre-roll, hang, settle."""

    def __init__(self, c: CssConfig, spec):
        self.c, self.win = c, int(0.05 * c.fs)
        self.floor = LevelFloor(0.05, c.carrier_db, float(c.carrier_margin_db))
        self.sense = None if spec is None else cca.Presence(spec)
        late = 4 if self.sense is None else 4 + int(np.ceil(3.0 * c.symbol_dur * (1 + c.symbol_gap_frac) / 0.05))
        self.pre = collections.deque(maxlen=late)
        self.buf, self.quiet, self.rem = [], 0, np.zeros(0, np.float32)
        self.t, self.last_busy, self.in_burst, self.bursts = 0, None, False, 0
        self.busy_w, self.burst_w = [], []

    def feed(self, b, tx_active):
        self.t += len(b)
        if tx_active and not self.c.hear_own:
            return
        x = np.concatenate([self.rem, b])
        n = len(x) // self.win * self.win
        self.rem = x[n:]
        t_end = self.t - len(self.rem)
        k = 0
        for seg in x[:n].reshape(-1, self.win):
            k += 1
            lvl = float(np.sqrt(np.mean(seg * seg)))
            if self.sense is None:
                busy = lvl > self.floor.update(lvl, bool(self.buf))
            else:
                self.sense.push(seg)
                busy = bool(self.sense.flags(self.sense.n - self.win, self.sense.n, self.win).any())
            if busy:
                self.last_busy = t_end - (n // self.win - k) * self.win
            if busy and not self.buf:
                self.buf.extend(self.pre); self.pre.clear()
            self.in_burst = bool(busy or self.buf)
            self.busy_w.append(int(busy)); self.burst_w.append(int(self.in_burst))
            if busy or self.buf:
                self.buf.append(seg)
                self.quiet = 0 if busy else self.quiet + self.win
                if self.quiet >= self.c.hang_s * self.c.fs:
                    self.buf.clear(); self.quiet = 0; self.bursts += 1
            else:
                self.pre.append(seg)

    def channel_busy(self):
        return self.in_burst or (self.last_busy is not None and (self.t - self.last_busy) / self.c.fs < SETTLE)


class CSense:
    def __init__(self, lib, c: CssConfig, spec):
        self.L = lib
        s = SCfg(fs=c.fs, signal=int(spec is not None), carrier_db=c.carrier_db, margin_db=float(c.carrier_margin_db),
                 hang_s=c.hang_s, symbol_dur=c.symbol_dur, gap_frac=c.symbol_gap_frac)
        if spec is not None:
            sp = s.spec
            sp.fs, sp.band[0], sp.band[1] = spec.fs, spec.band[0], spec.band[1]
            sp.nofdm = len(spec.ofdm)
            for i, (n, cp) in enumerate(spec.ofdm):
                sp.ofdm_n[i], sp.ofdm_cp[i] = n, cp
            if spec.chirp:
                sp.have_chirp = 1
                for i in range(3):
                    sp.chirp[i] = spec.chirp[i]
            sp.ntones = len(spec.tones)
            for i, f in enumerate(spec.tones):
                sp.tones[i] = f
            sp.ofdm_thr, sp.chirp_thr = spec.ofdm_thr, spec.chirp_thr
        self.h = lib.css_sense_new(C.byref(s))
        if not self.h:
            raise RuntimeError("css_sense_new failed")
        self.busy_w, self.burst_w = [], []
        self.win, self.fill = int(0.05 * c.fs), 0

    def feed_window_aligned(self, b, tx_active):
        """a block from the tap, cut at window ends so each judged window's flags are read as it is judged"""
        b = np.ascontiguousarray(b, np.float32)
        if tx_active:
            self.L.css_sense_feed(self.h, b.ctypes.data_as(C.POINTER(C.c_float)), len(b), 1)
            return
        j = 0
        while j < len(b):
            piece = np.ascontiguousarray(b[j:j + self.win - self.fill])
            nw = self.L.css_sense_feed(self.h, piece.ctypes.data_as(C.POINTER(C.c_float)), len(piece), 0)
            self.fill = (self.fill + len(piece)) % self.win
            if nw:
                s = self.st(); self.busy_w.append(s.busy); self.burst_w.append(s.in_burst)
            j += len(piece)

    def st(self):
        s = SSt(); self.L.css_sense_stats_get(self.h, C.byref(s)); return s

    def channel_busy(self):
        return bool(self.L.css_sense_busy(self.h, 0, C.c_double(SETTLE)))

    def free(self):
        self.L.css_sense_free(self.h)


def build(work):
    so = os.path.join(work, "css_sense.so")
    subprocess.check_call(["gcc", "-std=c89", "-pedantic", "-Wall", "-Wextra", "-O2", "-fPIC", "-shared", "-I" + SRC,
                           os.path.join(SRC, "css_sense.c"), os.path.join(SRC, "cca.c"), os.path.join(SRC, "fftc.c"),
                           "-lm", "-o", so])
    L = C.CDLL(so)
    L.css_sense_new.restype = C.c_void_p; L.css_sense_new.argtypes = [C.POINTER(SCfg)]
    L.css_sense_free.argtypes = [C.c_void_p]
    L.css_sense_feed.restype = C.c_long; L.css_sense_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int]
    L.css_sense_busy.argtypes = [C.c_void_p, C.c_int, C.c_double]
    L.css_sense_stats_get.argtypes = [C.c_void_p, C.POINTER(SSt)]
    return L


def run(L, name, c, spec, x, muted=None, expect=None):
    """muted: (t0, t1) seconds of own TX; expect(qt) -> (ok, note) on the reference's flags"""
    q, cs = QtSense(c, spec), CSense(L, c, spec)
    x = np.asarray(x, np.float32)
    cb_diff = 0
    for i in range(0, len(x), BLOCK):
        b = x[i:i + BLOCK]
        tx = muted is not None and muted[0] * FS <= i < muted[1] * FS
        q.feed(b, tx)
        cs.feed_window_aligned(b, tx)
        cb_diff += int(q.channel_busy() != cs.channel_busy())
    st = cs.st()
    qb, cb = np.array(q.busy_w), np.array(cs.busy_w)
    qi, ci = np.array(q.burst_w), np.array(cs.burst_w)
    nw = min(len(qb), len(cb))
    db_ = int(np.sum(qb[:nw] != cb[:nw])) + abs(len(qb) - len(cb))
    di = int(np.sum(qi[:nw] != ci[:nw])) + abs(len(qi) - len(ci))
    lim = max(0, int(0.002 * max(nw, 1)))
    ok = db_ <= lim and di <= max(lim, 4 * db_) and q.bursts == st.bursts and cb_diff <= max(lim, 10 * db_)
    note = (f"{nw} windows, busy {int(qb.sum())}/{int(cb.sum())} differ {db_}, in-burst differ {di}, bursts "
            f"{q.bursts}/{st.bursts}, channel_busy differ {cb_diff} blocks")
    if expect:
        eok, enote = expect(q)
        ok = ok and eok
        note += "; " + enote
    print(f"  {'PASS' if ok else 'FAIL'} {name}: {note}")
    if not ok:
        fails.append(name)
    cs.free()


def pink(n, seed):
    import test_cca as tc
    return tc.pink(n, seed)


def win_range(q, t0, t1):
    a, b = int(t0 / 0.05), int(t1 / 0.05)
    return np.array(q.busy_w[a:b])


def main():
    work = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="csssense")
    os.makedirs(work, exist_ok=True)
    L = build(work)
    import test_cca as tc
    c = CssConfig(symbol_dur=0.05, carrier_margin_db=10.0)
    lvl = 10 ** (-70 / 20)

    # level-step: -70 dBFS room, 6 dB louder from 8 s, under the 10 dB margin: never busy, the floor follows it up
    x = pink(20 * FS, 1) / np.sqrt(np.mean(pink(FS, 1) ** 2)) * lvl
    x[8 * FS:] *= 10 ** (6 / 20)
    before = QtSense(c, None)
    for i in range(0, 8 * FS, BLOCK):
        before.feed(np.asarray(x[i:min(i + BLOCK, 8 * FS)], np.float32), False)
    run(L, "level-step", c, None, x, expect=lambda q: (
        not any(q.busy_w) and q.floor.floor_db - before.floor.floor_db > 4.0,
        f"busy windows {sum(q.busy_w)}, floor {before.floor.floor_db:.1f} dB at 8 s, {q.floor.floor_db:.1f} dB at the end"))

    # level-packet: a CSS packet 25 dB over the room
    pkt = np.asarray(css_link.encode_bytes(c, b"hello level sense"), np.float32)
    x = pink(len(pkt) + 10 * FS, 2) / np.sqrt(np.mean(pink(FS, 2) ** 2)) * lvl
    x[4 * FS:4 * FS + len(pkt)] += pkt / np.sqrt(np.mean(pkt ** 2)) * lvl * 10 ** (25 / 20)
    run(L, "level-packet", c, None, x, expect=lambda q: (
        q.bursts >= 1 and win_range(q, 4.2, 4.0 + len(pkt) / FS - 0.2).mean() > 0.9,
        f"busy share in the packet {win_range(q, 4.2, 4.0 + len(pkt) / FS - 0.2).mean():.2f}"))

    # level-fixed: margin 0, a -45 dBFS room over the -55 dBFS css.carrier_db
    cf = dataclasses.replace(c, carrier_margin_db=0.0)
    x = pink(10 * FS, 3) / np.sqrt(np.mean(pink(FS, 3) ** 2)) * 10 ** (-45 / 20)
    run(L, "level-fixed", cf, None, x, expect=lambda q: (
        np.mean(q.busy_w) > 0.95, f"busy share {np.mean(q.busy_w):.2f}"))

    # signal-packet: a CSS packet 6 dB under pink noise
    spec = cca.spec_from_config(None, c)
    xs, a, b = tc.scene(css_link.encode_bytes(c, b"hello"), -6, (c.f_min, c.f_max))
    xs = np.asarray(xs, np.float32)
    run(L, "signal-packet", c, spec, xs, expect=lambda q: (
        win_range(q, a / FS + 0.3, b / FS - 0.3).any() and not win_range(q, 0.0, a / FS - 0.5).any(),
        f"packet {a / FS:.1f}-{b / FS:.1f} s, busy in it {int(win_range(q, a / FS + 0.3, b / FS - 0.3).sum())}, "
        f"before it {int(win_range(q, 0.0, a / FS - 0.5).sum())}"))

    # signal-noise: loud pink bursts and clicks, nothing of ours
    rng = np.random.default_rng(7)
    x = pink(16 * FS, 4) * 0.002
    for t0 in (3, 7, 11):
        x[t0 * FS:(t0 + 1) * FS] += pink(FS, 10 + t0) * 0.2
    x += (rng.random(len(x)) < 2e-5) * 0.8
    lev = QtSense(c, None)
    for i in range(0, len(x), BLOCK):
        lev.feed(np.asarray(x[i:i + BLOCK], np.float32), False)
    run(L, "signal-noise", c, spec, x, expect=lambda q: (
        not any(q.busy_w) and any(lev.busy_w),
        f"signal busy {sum(q.busy_w)} windows, level busy {sum(lev.busy_w)}"))

    # signal-muted: the packet scene with 1 s of own TX in the middle of the packet
    mid = (a + b) / 2 / FS
    run(L, "signal-muted", c, spec, xs, muted=(mid - 0.5, mid + 0.5), expect=lambda q: (
        len(q.busy_w) < len(xs) // int(0.05 * FS), f"{len(q.busy_w)} windows judged of {len(xs) // int(0.05 * FS)}"))

    print("FAIL (%d)" % len(fails) if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
