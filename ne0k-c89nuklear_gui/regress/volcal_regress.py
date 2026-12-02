#!/usr/bin/env python3
"""volcal.c, the c89 CALIBRATE VOLUME, against the Qt app's engine/volcal.py on the same audio.

    volcal_regress.py [workdir]          (run with the Qt app's Python: numpy and modemgui importable)

  burst        vc_make_burst equals make_burst sample for sample at 48000 and 44100 Hz and two bands, with the same
               spans, tone bin and sent powers
  grid         vc_volume_grid equals volume_grid
  speakers     the synthetic speakers of the Qt test suite, tests/test_volcal.py: clean, saturating, fixed volume,
               a clipping mic, and one with no OS dB scale.  Every step's measurement matches measure_step, and the
               rows match analyse_volume(...).rows() line for line; a number may differ in its last digit only
  not-heard    a dead speaker: the not-heard rows
The C side is volcal.c + calib.c + nprng.c + fftc.c, built here as a shared library."""
import ctypes as C
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
QT = os.path.join(os.path.dirname(SRC), "ne0k-pyqt6-gui")
sys.path[:0] = [QT, os.path.join(QT, "tests")]
from modemgui.engine import volcal                   # noqa: E402

fails = []


class Burst(C.Structure):
    _fields_ = [("sig", C.POINTER(C.c_float)), ("n", C.c_long), ("fs", C.c_int), ("n_seg", C.c_int), ("band", C.c_double * 2),
                ("bins", C.POINTER(C.c_int)), ("nbins", C.c_int), ("empty", C.POINTER(C.c_int)), ("nempty", C.c_int),
                ("sync", C.POINTER(C.c_double)), ("nsync", C.c_long), ("mt", C.c_long * 2), ("tone", C.c_long * 2),
                ("tone_bin", C.c_int), ("level_db", C.c_double), ("tone_peak", C.c_double), ("tx_bin_p", C.c_double),
                ("tx_tone_p", C.c_double)]


class Step(C.Structure):
    _fields_ = [("volume", C.c_double), ("have_vdb", C.c_int), ("volume_db", C.c_double), ("heard", C.c_int),
                ("sync_db", C.c_double), ("gain_db", C.c_double), ("snr_db", C.c_double), ("sinad_db", C.c_double),
                ("thd_db", C.c_double), ("tone_gain_db", C.c_double), ("rx_peak_db", C.c_double), ("clipped", C.c_long),
                ("settle_db", C.c_double), ("idle_rms_db", C.c_double), ("error", C.c_char * 96)]


def check(ok, what, detail=""):
    print(f"  {'PASS' if ok else 'FAIL'} {what}" + (f": {detail}" if detail else ""))
    if not ok:
        fails.append(what)
    return ok


def build(work):
    so = os.path.join(work, "volcal.so")
    subprocess.check_call(["gcc", "-std=c89", "-pedantic", "-Wall", "-Wextra", "-O2", "-fPIC", "-shared", "-I" + SRC,
                           *[os.path.join(SRC, f) for f in ("volcal.c", "calib.c", "nprng.c", "fftc.c")], "-lm", "-o", so])
    L = C.CDLL(so)
    L.vc_make_burst.argtypes = [C.POINTER(Burst), C.c_int, C.c_double, C.c_double, C.c_double]
    L.vc_free_burst.argtypes = [C.POINTER(Burst)]
    L.vc_measure_step.argtypes = [C.POINTER(Burst), C.POINTER(C.c_float), C.c_long, C.POINTER(C.c_float), C.c_long,
                                  C.c_double, C.c_int, C.c_double, C.POINTER(Step)]
    L.vc_analyse.argtypes = [C.POINTER(Step), C.c_int, C.c_double, C.c_char_p, C.c_int, C.POINTER(C.c_double)]
    L.vc_volume_grid.argtypes = [C.c_double, C.c_double, C.c_int, C.POINTER(C.c_double)]
    return L


def f32(x):
    x = np.ascontiguousarray(x, np.float32)
    return x, x.ctypes.data_as(C.POINTER(C.c_float))


def close_rows(a, b):
    """same keys in the same order; values equal, or numbers that differ by one unit in their last digit"""
    import re
    if len(a) != len(b):
        return False, f"{len(a)} vs {len(b)} rows"
    for x, y in zip(a, b):
        if x == y:
            continue
        nx, ny = re.split(r"(-?\d+\.\d+)", x), re.split(r"(-?\d+\.\d+)", y)
        if len(nx) != len(ny):
            return False, f"{x!r} vs {y!r}"
        for p, q in zip(nx, ny):
            if p == q:
                continue
            try:
                d = len(p.split(".")[1])
                if abs(float(p) - float(q)) > 1.01 * 10 ** -d:
                    return False, f"{x!r} vs {y!r}"
            except (ValueError, IndexError):
                return False, f"{x!r} vs {y!r}"
    return True, ""


def main():
    work = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="volcal")
    os.makedirs(work, exist_ok=True)
    L = build(work)
    import test_volcal as tv

    for fs, f0, f1 in ((48000, 400.0, 4000.0), (44100, 400.0, 4000.0), (48000, 200.0, 2700.0)):
        q = volcal.make_burst(fs, f0, f1)
        b = Burst()
        rc = L.vc_make_burst(C.byref(b), fs, f0, f1, volcal.LEVEL_DB)
        cs = np.ctypeslib.as_array(b.sig, (b.n,)).copy() if rc == 0 else np.zeros(0)
        ok = (rc == 0 and len(cs) == len(q.signal) and float(np.max(np.abs(cs - q.signal))) < 1e-6
              and (b.mt[0], b.mt[1]) == q.mt and (b.tone[0], b.tone[1]) == q.tone and b.tone_bin == q.tone_bin
              and abs(b.tx_bin_p / q.tx_bin_p - 1) < 1e-9 and abs(b.tx_tone_p / q.tx_tone_p - 1) < 1e-9
              and abs(b.tone_peak - q.tone_peak) < 1e-12)
        check(ok, f"burst {fs} Hz {f0:g}-{f1:g}",
              f"{len(cs)}/{len(q.signal)} samples, max diff {float(np.max(np.abs(cs - q.signal))) if len(cs) == len(q.signal) else -1:.2e},"
              f" tone bin {b.tone_bin}/{q.tone_bin}, tx_bin_p {b.tx_bin_p:.6e}/{q.tx_bin_p:.6e}")
        if rc == 0:
            L.vc_free_burst(C.byref(b))

    g = (C.c_double * 21)()
    n = L.vc_volume_grid(0.2, 1.0, 9, g)
    check(list(g[:n]) == volcal.volume_grid(0.2, 1.0, 9), "grid", f"{list(g[:n])}")

    q = volcal.make_burst(48000, 400.0, 4000.0)
    b = Burst()
    L.vc_make_burst(C.byref(b), 48000, 400.0, 4000.0, volcal.LEVEL_DB)
    cases = {"clean": {}, "saturating": {"sat": 0.1}, "fixed volume": {"fixed": True}, "clipping mic": {"mic_gain": 8.0},
             "no OS dB": {"no_db": True}}
    for name, kw in cases.items():
        no_db = kw.pop("no_db", False)
        qsteps, csteps, worst = [], (Step * 9)(), 0.0
        for i, v in enumerate(volcal.volume_grid(0.2, 1.0, 9)):
            rec, idle = tv.speaker_room(q.signal, v, seed=i, **kw)
            vdb = None if (kw.get("fixed") or no_db) else tv.slider_db(v)
            r32, rp = f32(rec)
            i32, ip = f32(idle)
            # the c89 node records float32, so Qt is given the same float32 audio
            s = volcal.measure_step(q, r32.astype(np.float64), i32.astype(np.float64), v, vdb)
            qsteps.append(s)
            L.vc_measure_step(C.byref(b), rp, len(r32), ip, len(i32), v, int(vdb is not None), vdb or 0.0, C.byref(csteps[i]))
            c = csteps[i]
            if c.heard != s.heard or c.clipped != s.clipped:
                worst = 99.0
            for f in ("sync_db", "gain_db", "snr_db", "sinad_db", "thd_db", "tone_gain_db", "rx_peak_db", "settle_db", "idle_rms_db"):
                worst = max(worst, abs(getattr(c, f) - getattr(s, f)))
        res = volcal.analyse_volume(qsteps, q.level_db)
        want = [f"{k}={v}" for k, v in res.rows("vol")]
        buf = C.create_string_buffer(16384)
        recv = C.c_double()
        L.vc_analyse(csteps, 9, q.level_db, buf, 16384, C.byref(recv))
        got = buf.value.decode().splitlines()
        rok, why = close_rows(want, got)
        check(worst < 1e-6 and rok, f"speakers: {name}",
              f"step fields differ by {worst:.1e} dB at most; rows {'match' if rok else why}; rec_volume "
              f"{res.rec_volume} / {recv.value if recv.value >= 0 else None}; verdict {res.verdict}")
        if not rok or os.environ.get("VC_VERBOSE"):
            for x, y in zip(want, got):
                print(("    = " if x == y else "    Q ") + x + ("" if x == y else "\n    C " + y))

    steps, csteps = [], (Step * 3)()
    for i, v in enumerate(volcal.volume_grid(0.2, 1.0, 3)):
        rec = np.random.default_rng(i).standard_normal(len(q.signal) + 48000) * 1e-4
        idle = np.random.default_rng(10 + i).standard_normal(int(volcal.IDLE_S * 48000)) * 1e-4
        r32, rp = f32(rec)
        i32, ip = f32(idle)
        steps.append(volcal.measure_step(q, r32.astype(np.float64), i32.astype(np.float64), v, None))
        L.vc_measure_step(C.byref(b), rp, len(r32), ip, len(i32), v, 0, 0.0, C.byref(csteps[i]))
    want = [f"{k}={v}" for k, v in volcal.analyse_volume(steps, q.level_db).rows("vol")]
    buf = C.create_string_buffer(8192)
    recv = C.c_double()
    L.vc_analyse(csteps, 3, q.level_db, buf, 8192, C.byref(recv))
    rok, why = close_rows(want, buf.value.decode().splitlines())
    check(rok, "not-heard", "rows match" if rok else why)
    if not rok:
        print("\n".join("    Q " + x for x in want)); print("\n".join("    C " + x for x in buf.value.decode().splitlines()))
    L.vc_free_burst(C.byref(b))
    print("FAIL (%d)" % len(fails) if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
