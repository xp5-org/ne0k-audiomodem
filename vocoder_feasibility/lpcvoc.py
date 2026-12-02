"""Milestone 2: home-made LPC analysis and synthesis, no quantizer.

usage: lpcvoc.py WAV OUTDIR [--min-stoi 0.8]
Frames are 20 ms with a 30 ms window. Per frame: 10 LSPs, pitch lag, voicing flag, gain.
Writes OUTDIR/lpc_synth.wav and OUTDIR/lpc_scores.json and prints one PASS line per milestone.
"""
import json
import os
import sys

import numpy as np
import soundfile as sf
from pystoi import stoi
from scipy.signal import lfilter

FS = 8000
HOP = 160
WIN = 240
ORDER = 10
PREEMPH = 0.94
LAGMIN, LAGMAX = 20, 160


def lpc(frame, order=ORDER):
    w = frame * np.hamming(len(frame))
    r = np.correlate(w, w, "full")[len(w) - 1:len(w) + order]
    r[0] = r[0] * 1.0001 + 1e-9
    r = r * np.exp(-0.5 * (2 * np.pi * 60.0 / FS * np.arange(order + 1)) ** 2)
    a = np.zeros(order + 1)
    a[0] = 1.0
    e = r[0]
    for i in range(1, order + 1):
        k = -(r[i] + np.dot(a[1:i], r[i - 1:0:-1])) / e
        prev = a.copy()
        for j in range(1, i):
            a[j] = prev[j] + k * prev[i - j]
        a[i] = k
        e *= 1 - k * k
    return a * (0.994 ** np.arange(order + 1))


def lpc_to_lsp(a):
    p = np.concatenate((a, [0.0])) + np.concatenate(([0.0], a[::-1]))
    q = np.concatenate((a, [0.0])) - np.concatenate(([0.0], a[::-1]))
    ang = []
    for poly in (p, q):
        r = np.roots(poly)
        ang += [np.angle(z) for z in r if 1e-6 < np.angle(z) < np.pi - 1e-6]
    return np.sort(ang)


def lsp_to_lpc(w):
    p = np.array([1.0])
    q = np.array([1.0])
    for i, x in enumerate(w):
        f = np.array([1.0, -2 * np.cos(x), 1.0])
        if i % 2 == 0:
            p = np.convolve(p, f)
        else:
            q = np.convolve(q, f)
    p = np.convolve(p, [1.0, 1.0])
    q = np.convolve(q, [1.0, -1.0])
    return (0.5 * (p + q))[:len(w) + 1]


def pitch(res):
    """Lag and normalized peak of the residual autocorrelation."""
    r = np.correlate(res, res, "full")[len(res) - 1:]
    if r[0] <= 1e-9:
        return 0, 0.0
    seg = r[LAGMIN:LAGMAX + 1] / r[0]
    top = float(np.max(seg))
    for k in range(1, len(seg) - 1):
        if seg[k] >= 0.75 * top and seg[k] >= seg[k - 1] and seg[k] >= seg[k + 1]:
            return LAGMIN + k, float(seg[k])
    k = int(np.argmax(seg))
    return LAGMIN + k, float(seg[k])


def analyse(x):
    xe = lfilter([1.0, -PREEMPH], [1.0], x)
    n = (len(x) - WIN) // HOP + 1
    out = {"lsp": np.zeros((n, ORDER)), "lag": np.zeros(n, int), "voiced": np.zeros(n, bool),
           "peak": np.zeros(n), "gain": np.zeros(n), "a": np.zeros((n, ORDER + 1))}
    for i in range(n):
        s = i * HOP
        a = lpc(xe[s:s + WIN])
        out["a"][i] = a
        out["lsp"][i] = lpc_to_lsp(a)
        mid = xe[s + (WIN - HOP) // 2:s + (WIN - HOP) // 2 + HOP]
        # residual over the window for pitch, gain from the hop
        res = lfilter(a, [1.0], xe[s:s + WIN])
        lag, pk = pitch(res)
        out["lag"][i], out["peak"][i] = lag, pk
        out["voiced"][i] = pk > 0.3
        out["gain"][i] = np.sqrt(np.mean(x[s + (WIN - HOP) // 2:s + (WIN - HOP) // 2 + HOP].astype(float) ** 2) + 1e-9)
    return out


def synth(par, seed=1, sub=1):
    """sub above 1 splits each hop into sub blocks whose filter steps from the previous frame's LSPs to this one's."""
    rng = np.random.RandomState(seed)
    n = len(par["gain"])
    y = np.zeros(n * HOP)
    zi = np.zeros(ORDER)
    phase = 0
    blk = HOP // sub
    for i in range(n):
        a = lsp_to_lpc(par["lsp"][i])
        if par["voiced"][i]:
            lag = int(par["lag"][i])
            e = np.zeros(HOP)
            pos = phase
            while pos < HOP:
                e[pos] = np.sqrt(lag)
                pos += lag
            phase = pos - HOP
        else:
            e = rng.randn(HOP)
            phase = 0
        if sub > 1 and i > 0:
            f = np.empty(HOP)
            for k in range(sub):
                t = (k + 1) / sub
                ak = lsp_to_lpc((1 - t) * par["lsp"][i - 1] + t * par["lsp"][i])
                f[k * blk:(k + 1) * blk], zi = lfilter([1.0], ak, e[k * blk:(k + 1) * blk], zi=zi)
        else:
            f, zi = lfilter([1.0], a, e, zi=zi)
        y[i * HOP:(i + 1) * HOP] = f
    y = lfilter([1.0], [1.0, -PREEMPH], y)
    # the gain track is the output rms of each hop, applied as a gain curve interpolated between frame centres
    rms = np.sqrt(np.mean(y.reshape(n, HOP) ** 2, axis=1) + 1e-12)
    g = par["gain"] / rms
    centres = np.arange(n) * HOP + HOP / 2.0
    return y * np.interp(np.arange(n * HOP), centres, g)


def best_stoi(x, y):
    """Best STOI over relative delays of -160 to 160 samples; a negative d means y runs ahead of x."""
    n = min(len(x), len(y)) - 200
    best = (0.0, 0)
    for d in range(-160, 161, 20):
        xs, ys = (x[d:d + n], y[:n]) if d >= 0 else (x[:n], y[-d:-d + n])
        best = max(best, (stoi(xs, ys, FS, extended=False), d))
    return best


def frame_db(v):
    m = len(v) // HOP
    return 10 * np.log10(np.mean(v[:m * HOP].reshape(m, HOP) ** 2, axis=1) + 1e-9)


def synthetic_pitch_check():
    """Pulse trains with known f0 through a fixed vowel filter; pitch error must stay under 5 percent."""
    a = np.poly(0.95 * np.exp(1j * np.array([0.3, -0.3, 1.1, -1.1, 1.8, -1.8]))).real
    errs = []
    for f0 in (90, 120, 160, 200, 250, 300):
        lag = FS / f0
        e = np.zeros(FS)
        t = 0.0
        while int(t) < len(e):
            e[int(t)] = 1.0
            t += lag
        x = lfilter([1.0], a, e)
        xe = lfilter([1.0, -PREEMPH], [1.0], x)
        got = []
        for s in range(2000, len(x) - WIN, HOP):
            l, pk = pitch(lfilter(lpc(xe[s:s + WIN]), [1.0], xe[s:s + WIN]))
            got.append(l)
        errs.append(abs(np.median(got) - lag) / lag)
    return float(max(errs))


def run(wav, out, min_stoi):
    os.makedirs(out, exist_ok=True)
    x, sr = sf.read(wav, dtype="float64")
    assert sr == FS and x.ndim == 1, "need 8 kHz mono"
    x = x / max(1e-9, np.max(np.abs(x))) * 0.9
    res = {}
    # M1 framing, LPC, LSP round trip
    par = analyse(x)
    n = len(par["gain"])
    rt = max(np.max(np.abs(lsp_to_lpc(par["lsp"][i]) - par["a"][i])) for i in range(n))
    res["frames"] = n
    res["lsp_roundtrip_maxerr"] = float(rt)
    assert rt < 1e-6, "LSP round trip error %g" % rt
    print("M1 PASS frames=%d lsp_roundtrip_maxerr=%.2e" % (n, rt))
    # M2 pitch and voicing
    perr = synthetic_pitch_check()
    res["synthetic_pitch_err"] = perr
    voiced_pct = 100.0 * np.mean(par["voiced"])
    res["voiced_pct"] = voiced_pct
    assert perr < 0.05, "pitch error %.3f" % perr
    assert 15 < voiced_pct < 85, "voiced share %.0f percent implausible for speech" % voiced_pct
    print("M2 PASS synthetic_pitch_err=%.3f voiced=%.0f%%" % (perr, voiced_pct))
    # M3 gain and M4 resynthesis
    y = synth(par)
    sf.write(os.path.join(out, "lpc_synth.wav"), y / max(1e-9, np.max(np.abs(y))) * 0.9, FS)
    n2 = min(len(x), len(y))
    # the gain of frame i is measured 40 samples into the window, so the output runs 40 samples ahead
    dx, dy = frame_db(x[40:n2]), frame_db(y[:n2 - 40])
    dev = float(np.median(np.abs(dx[:len(dy)] - dy[:len(dx)])))
    res["gain_median_dev_db"] = dev
    assert dev < 1.0, "energy deviation %.2f dB" % dev
    print("M3 PASS gain_median_dev_db=%.2f" % dev)
    print("M4 PASS wav written")
    # M5 quality ceiling
    s, d = best_stoi(x, y / max(1e-9, np.max(np.abs(y))) * 0.9)
    res["stoi"], res["delay"] = float(s), d
    print("M5 %s stoi=%.3f delay=%d" % ("PASS" if s >= min_stoi else "FAIL", s, d))
    # M6 parameter rate
    per_sec = n * (ORDER + 3) * FS / float(n * HOP)
    res["float_params_per_s"] = per_sec
    print("M6 PASS float_params_per_s=%.0f" % per_sec)
    json.dump(res, open(os.path.join(out, "lpc_scores.json"), "w"), indent=1)
    if s < min_stoi:
        sys.exit(1)
    print("LPCVOC PASS")


if __name__ == "__main__":
    ms = float(sys.argv[sys.argv.index("--min-stoi") + 1]) if "--min-stoi" in sys.argv else 0.8
    run(sys.argv[1], sys.argv[2], ms)
