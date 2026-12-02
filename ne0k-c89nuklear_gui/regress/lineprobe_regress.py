"""lineprobe.c / linesweep.c against the Qt app's engine/lineprobe.py and engine/linesweep.py on the same captures.

usage: lineprobe_regress.py <lp.so> [comb|sweep ...]   (from ne0k-c89nuklear_gui/, with the Qt venv's python)

  comb   plan_comb: the same tones, empty slots and crest within 0.1 dB for several bands, spacings and rate sets, and
         the refusals; analyze + report_rows on combs synthesized by Python with noise, a clock offset, timing jitter
         and a 3rd-order distortion, every numeric row within tolerance; steady_span the same span in a padded recording
  sweep  plan_sweep rows equal; analyze + classify + report_rows on Python-synthesized bursts with noise, a clock
         offset and a lowpass, every numeric row within tolerance and the same finding severities
"""
import ctypes as C
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "ne0k-pyqt6-gui"))
from modemgui.engine import lineprobe, linesweep            # noqa: E402

L = C.CDLL(os.path.abspath(sys.argv[1]))
D = C.POINTER(C.c_double)
L.lpt_plan.argtypes = [C.c_double, C.c_double, C.POINTER(C.c_int), C.c_int, C.c_double, C.c_int, C.c_int, C.c_char_p, C.c_int]
L.lpt_crest.restype = C.c_double
L.lpt_synth.argtypes = [C.c_int, C.c_long, C.c_double, D]
L.lpt_span.argtypes = [D, C.c_long, C.c_int, C.POINTER(C.c_long), C.c_char_p, C.c_int]
L.lpt_analyze.argtypes = [D, C.c_long, C.c_int, C.c_char_p, C.c_int]
L.lpt_sweep_rows.argtypes = [C.c_double, C.c_double, C.c_double, C.c_int, C.c_char_p, C.c_int]
L.lpt_sweep_len.restype = C.c_long
L.lpt_sweep_len.argtypes = [C.c_double, C.c_double, C.c_double, C.c_int, C.c_int]
L.lpt_sweep_synth.argtypes = [C.c_double, C.c_double, C.c_double, C.c_int, C.c_int, D]
L.lpt_sweep_analyze.argtypes = [C.c_double, C.c_double, C.c_double, C.c_int, D, C.c_long, C.c_int, C.c_char_p, C.c_int]
fails = []
CAP = 1 << 18


def check(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)


def rows_of(text):
    return dict(l.split("=", 1) for l in text.splitlines() if "=" in l)


NUM = re.compile(r"[-+]?\d+(?:\.\d+)?(?:e[-+]?\d+)?")


def close_rows(py, c, tol, skip=()):
    """every row in both, numbers within tol (by key prefix), words equal; returns the differences"""
    bad = []
    for k in sorted(set(py) | set(c)):
        if any(k.startswith(s) for s in skip):
            continue
        if k not in py or k not in c:
            bad.append(f"{k}: only in {'C' if k in c else 'Python'}")
            continue
        a, b = py[k], c[k]
        if NUM.sub("#", a) != NUM.sub("#", b):
            bad.append(f"{k}: {a!r} vs {b!r}")
            continue
        t = next((v for p, v in tol if k.startswith(p) or p in k), 0.15)
        for x, y in zip(NUM.findall(a), NUM.findall(b)):
            if float(x) < -150 and float(y) < -150:      # both at the float64 floor: no measurement
                continue
            if abs(float(x) - float(y)) > t:
                bad.append(f"{k}: {a!r} vs {b!r}")
                break
    return bad


def cplan(lo, hi, rates, spacing=150.0, M=2, omit=8):
    buf = C.create_string_buffer(CAP)
    r = (C.c_int * len(rates))(*rates)
    n = L.lpt_plan(lo, hi, r, len(rates), spacing, M, omit, buf, CAP)
    return n, buf.value.decode()


def s_comb():
    for lo, hi, rates, sp, M, om in ((400, 4000, (48000,), 150, 2, 8), (300, 3400, (44100, 48000), 150, 2, 8),
                                     (500, 9000, (44100, 48000), 100, 1, 6), (1000, 2000, (48000,), 75, 3, 4),
                                     (200, 2700, (8000, 48000), 50, 2, 8)):
        p = lineprobe.plan_comb(lo, hi, rates=rates, spacing_hz=sp, window_periods=M, omit_every=om)
        n, txt = cplan(lo, hi, rates, sp, M, om)
        cr = rows_of(txt)
        same = (n > 0 and cr["lp.tones_hz"] == ",".join(f"{f:g}" for f in p.tone_hz)
                and cr["lp.empty_hz"] == ",".join(f"{f:g}" for f in p.omitted_hz))
        dcrest = abs(20 * np.log10(L.lpt_crest()) - 20 * np.log10(p.crest))
        check(same and dcrest < 0.1, f"plan {lo}-{hi} {rates} {sp} Hz M={M}: tones/empty equal, crest C "
              f"{20 * np.log10(L.lpt_crest()):.2f} Py {20 * np.log10(p.crest):.2f} dB")
    n, txt = cplan(400, 4000, (44100, 48000), 160)
    check(n < 0 and "non-integer period" in txt and "150" in txt, f"refuses 160 Hz at 44.1+48 kHz: {txt[:90]!r}")
    n, txt = cplan(30000, 31000, (48000,), 150)
    check(n < 0 and "no 150 Hz grid slot" in txt, f"refuses a band past Nyquist: {txt[:70]!r}")
    rng = np.random.default_rng(7)
    for name, fs, rates, kw in (("near-clean 48k, -120 dB", 48000, (44100, 48000), {"noise": 1e-6}),
                                ("noise -40 dB", 48000, (44100, 48000), {"noise": 0.003}),
                                ("clock +180 ppm", 48000, (44100, 48000), {"freq_scale": 1 + 180e-6, "noise": 0.001}),
                                ("jitter 20 us", 48000, (48000,), {"jitter": 20e-6, "noise": 0.0005}),
                                ("cubic", 44100, (44100, 48000), {"cubic": 0.3, "noise": 0.0005})):
        p = lineprobe.plan_comb(400, 4000, rates=rates, spacing_hz=150, window_periods=2, omit_every=8)
        cplan(400, 4000, rates, 150, 2, 8)
        P = p.periods[fs]
        nper = 40
        jit = None
        if kw.get("jitter"):
            jit = np.repeat(rng.standard_normal(nper * P // P) * kw["jitter"], P)[:nper * P]
        x = lineprobe.synth(p, fs, nper, peak=0.5, freq_scale=kw.get("freq_scale", 1.0), jitter_s=jit)
        if kw.get("cubic"):
            x = x + kw["cubic"] * x ** 3
        x = x + rng.standard_normal(len(x)) * kw.get("noise", 0.0)
        pres = lineprobe.analyze(p, x, fs)
        prow = dict(lineprobe.report_rows(p, pres))
        buf = C.create_string_buffer(CAP)
        xa = np.ascontiguousarray(x, np.float64)
        rc = L.lpt_analyze(xa.ctypes.data_as(D), len(xa), fs, buf, CAP)
        crow = rows_of(buf.value.decode())
        bad = close_rows(prow, crow, [("clock_ppm", 0.05), ("timing_jitter", 0.05), ("timing_fraction", 0.02),
                                      ("timing_drift", 0.2), ("ph=", 1.0)], skip=("lp.plan",)) if rc == 0 else ["rc"]
        check(not bad, f"analyze {name}: {len(prow)} rows" + (f"  {bad[:3]}" if bad else ""))
    # steady_span in silence + comb + silence
    p = lineprobe.plan_comb(400, 4000, rates=(48000,), spacing_hz=150, window_periods=2)
    cplan(400, 4000, (48000,), 150, 2, 8)
    x = np.concatenate([np.zeros(30000), lineprobe.synth(p, 48000, 400, peak=0.5), np.zeros(20000)])
    x = x + rng.standard_normal(len(x)) * 1e-4
    a, b = lineprobe.steady_span(p, x, 48000)
    ab = (C.c_long * 2)()
    e = C.create_string_buffer(300)
    xa = np.ascontiguousarray(x)
    rc = L.lpt_span(xa.ctypes.data_as(D), len(xa), 48000, ab, e, 300)
    check(rc == 0 and (ab[0], ab[1]) == (a, b), f"steady_span: Py {a}-{b}, C {ab[0]}-{ab[1]}")
    # C synth equals Python's
    y = np.zeros(10 * p.periods[48000])
    L.lpt_synth(48000, 10, 0.5, y.ctypes.data_as(D))
    pp = lineprobe.plan_comb(400, 4000, rates=(48000,), spacing_hz=150, window_periods=2)
    yp = lineprobe.synth(pp, 48000, 10, peak=0.5)
    check(np.max(np.abs(np.abs(np.fft.rfft(y)) - np.abs(np.fft.rfft(yp)))) < 1e-3 * len(y),
          "synth: the same tone amplitudes as Python's comb")


def s_sweep():
    for lo, hi, peak, nt in ((400, 4000, 0.5, 12), (300, 3400, 0.3, 8), (200, 2700, 0.5, 12)):
        seq = linesweep.plan_sweep(lo, hi, peak=peak, n_tones=nt)
        prow = {"ls.plan": seq.describe(), **{f"ls.seg.{i}": f"{s.kind} {s.start_s:.3f}+{s.dur_s:.3f}s {s.label}"
                                              for i, s in enumerate(seq.segments)}}
        buf = C.create_string_buffer(CAP)
        L.lpt_sweep_rows(lo, hi, peak, nt, buf, CAP)
        crow = rows_of(buf.value.decode())
        check(prow == crow, f"plan_sweep {lo}-{hi} peak {peak} {nt} tones: {len(prow)} rows equal"
              + ("" if prow == crow else f"  {[k for k in prow if prow.get(k) != crow.get(k)][:3]}"))
    rng = np.random.default_rng(11)
    for name, fs, kw in (("clean 48k", 48000, {"noise": 1e-4}), ("noise + clock -150 ppm", 48000, {"noise": 0.002, "ppm": -150}),
                         ("44.1k lowpass 3 kHz", 44100, {"noise": 5e-4, "lp": 3000})):
        seq = linesweep.plan_sweep(400, 4000, peak=0.5, n_tones=12)
        x = linesweep.synth(seq, fs)
        if kw.get("ppm"):
            r = 1 + kw["ppm"] * 1e-6
            t = np.arange(int(len(x) * r)) / r
            x = np.interp(t, np.arange(len(x)), x)
        if kw.get("lp"):
            from scipy.signal import butter, lfilter
            b, a = butter(6, kw["lp"] / (fs / 2)); x = lfilter(b, a, x)
        x = np.concatenate([np.zeros(fs), x, np.zeros(fs)]) + rng.standard_normal(len(x) + 2 * fs) * kw["noise"]
        res = linesweep.analyze(seq, x, fs)
        prow = dict([("ls.ok", "yes")] + linesweep.report_rows(seq, res, linesweep.classify(res)))
        buf = C.create_string_buffer(CAP)
        xa = np.ascontiguousarray(x, np.float64)
        L.lpt_sweep_analyze(400, 4000, 0.5, 12, xa.ctypes.data_as(D), len(xa), fs, buf, CAP)
        crow = rows_of(buf.value.decode())
        sev = lambda r: {k: v.split("]")[0] for k, v in r.items() if k.startswith("ls.finding.")}
        bad = close_rows(prow, crow, [("clock_ppm", 0.5), ("found_at", 0.002), ("pm=", 0.01), ("am=", 0.01),
                                      ("pm_corr", 0.05), ("pm_ratio", 0.1)],
                         skip=("ls.finding.", "ls.quiet", "ls.plan"))
        same_sev = sev(prow) == sev(crow)
        check(not bad and same_sev, f"sweep analyze {name}: {len(prow)} rows" + (f"  {bad[:3]}" if bad else "")
              + ("" if same_sev else f"  severities Py {sev(prow)} C {sev(crow)}"))
    seq = linesweep.plan_sweep(400, 4000, peak=0.5, n_tones=12)
    n = L.lpt_sweep_len(400, 4000, 0.5, 12, 48000)
    y = np.zeros(n)
    L.lpt_sweep_synth(400, 4000, 0.5, 12, 48000, y.ctypes.data_as(D))
    res = linesweep.analyze(seq, np.concatenate([np.zeros(24000), y, np.zeros(24000)]), 48000)
    check(abs(res["clock_ppm"]) < 1 and abs(res["t0_s"] - 0.5) < 1e-3, f"Python's analyze finds a C burst: t0 {res['t0_s']:.4f} s, {res['clock_ppm']:.2f} ppm")


want = sys.argv[2:] or ["comb", "sweep"]
for s in want:
    {"comb": s_comb, "sweep": s_sweep}[s]()
print("PASS" if not fails else f"FAIL ({len(fails)})")
sys.exit(1 if fails else 0)
