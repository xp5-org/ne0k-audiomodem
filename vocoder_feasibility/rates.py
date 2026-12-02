"""Listening points above 1 kbps: the TV show clip coded at 1200 and 2000 bps.

usage: rates.py CORPUS_DIR OUTDIR TV_WAV RADIO_DIR [--radio-train-min M] [--preemph P] [--quick]
Trains on the enru set of list 3b, the LibriSpeech train speakers plus M minutes of radio clips,
then codes only the TV show clip at every point below and writes one wav per point. The 725 and
975 bps points repeat list 3c so all the files come from one training run. --preemph sets the
pre-emphasis of analysis and synthesis; a lower value fits the LPC envelope closer to the low band.

Points, bits per 20 ms frame or 40 ms group:
  725_40ms           LSP 12 plain search, pitch 7, voicing 2, gain 8 per 40 ms, the list 3 coder
  975_40ms           LSP 12+10 weighted M-best, the rest as 725_40ms
  1200_40ms          LSP 12+10+9 weighted M-best, the rest as 725_40ms
  1200_20ms          LSP 12 weighted, pitch 6, voicing 1, gain 5 per 20 ms; no LSP interpolation
  2000_20ms          LSP 12+10+5 weighted M-best, pitch 7, voicing 1, gain 5 per 20 ms
  2000_20ms_low      2000_20ms with codebooks trained and searched with extra weight on LSPs
                     below about 1.5 kHz, so the bits go to the 200 Hz to 1 kHz region
  2000_20ms_low_sub  2000_20ms_low with the synthesis filter stepped in four 5 ms blocks
  unquantized_sub    the unquantized model with the same 5 ms filter steps

The 40 ms points send one LSP vector per group and interpolate the other frame; the 20 ms points
send every frame. Each later codebook stage is trained on what the stages before it missed.
Every point also gets the LPC envelope error in dB against the unquantized envelope, split into
the 200 Hz to 1 kHz band and the 1 to 3.8 kHz band, which shows where the LSP bits went.
Writes OUTDIR/listen/tv_show_<point>.wav, tv_show_original.wav, tv_show_unquantized.wav and
OUTDIR/rates.json.
"""
import json
import os
import sys

import numpy as np
import soundfile as sf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vqrate as V
from lspq import MBEST, dist, kmeans, lsp_weights, stabilise

L = V.L
CHUNK = 4096
LOW_KNEE_HZ = 1000.0
LOW_BOOST = 3.0
BANDS = (("low", 200.0, 1000.0), ("high", 1000.0, 3800.0))


def low_mult(v):
    f = v * (V.FS / 2) / np.pi
    return 1.0 + LOW_BOOST / (1.0 + (f / LOW_KNEE_HZ) ** 4)


def low_weights(v):
    return lsp_weights(v) * low_mult(v)


WEIGHTS = {"plain": None, "spacing": lsp_weights, "low": low_weights}

# name: frame group, LSP tree, stages used, search weighting, pitch bits, gain bits per frame, synthesis blocks
POINTS = [
    ("725_40ms", 2, "t40", 1, "plain", 7, 4, 1),
    ("975_40ms", 2, "t40", 2, "spacing", 7, 4, 1),
    ("1200_40ms", 2, "t40", 3, "spacing", 7, 4, 1),
    ("1200_20ms", 1, "t20", 1, "spacing", 6, 5, 1),
    ("2000_20ms", 1, "t20", 3, "spacing", 7, 5, 1),
    ("2000_20ms_low", 1, "t20l", 3, "low", 7, 5, 1),
    ("2000_20ms_low_sub", 1, "t20l", 3, "low", 7, 5, 4),
]
TREES = {"t40": (12, 10, 9), "t20": (12, 10, 5), "t20l": (12, 10, 5)}


class Tree:
    """Multi stage LSP codebooks; stage k is trained on the residual of greedy weighted stages before it.

    scale multiplies each LSP dimension before k-means, so dimensions with a larger scale get more
    codebook resolution.
    """

    def __init__(self, x, bits, wfn=lsp_weights, scale=None):
        self.bits, self.cb = bits, []
        s = np.ones(x.shape[1]) if scale is None else scale
        r = x.copy()
        for b in bits:
            cb = kmeans(r * s, b) / s
            if not self.cb:
                cb = np.sort(cb, axis=1)
            self.cb.append(cb)
            for c in range(0, len(r), CHUNK):
                y = r[c:c + CHUNK]
                k = np.argmin(dist(y, wfn(x[c:c + CHUNK]), cb), axis=1)
                r[c:c + CHUNK] = y - cb[k]

    def quantize(self, v, stages, wfn):
        out = np.empty_like(v)
        for c in range(0, len(v), CHUNK):
            x = v[c:c + CHUNK]
            n = len(x)
            w = wfn(x) if wfn else None
            m = MBEST if stages > 1 else 1
            rec = np.zeros((n, 1, x.shape[1]))
            for cb in self.cb[:stages]:
                errs, recs = [], []
                for j in range(rec.shape[1]):
                    d = dist(x - rec[:, j], w, cb)
                    top = np.argsort(d, axis=1)[:, :m]
                    errs.append(np.take_along_axis(d, top, axis=1))
                    recs.append(rec[:, j][:, None, :] + cb[top])
                errs, recs = np.hstack(errs), np.concatenate(recs, axis=1)
                keep = np.argsort(errs, axis=1)[:, :m]
                rec = np.take_along_axis(recs, keep[:, :, None], axis=1)
            out[c:c + CHUNK] = stabilise(rec[:, 0]) if stages > 1 else rec[:, 0]
        return out


def qlag(lag, bits):
    levels = 2 ** bits
    lo, hi = np.log(float(L.LAGMIN)), np.log(float(L.LAGMAX))
    t = (np.log(np.clip(lag, L.LAGMIN, L.LAGMAX)) - lo) / (hi - lo)
    return np.round(np.exp(lo + np.round(t * (levels - 1)) / (levels - 1) * (hi - lo))).astype(int)


def qgain(g, bits, g_lo, g_hi):
    db = np.clip(20 * np.log10(g + 1e-9), g_lo, g_hi)
    step = (g_hi - g_lo) / (2 ** bits - 1)
    return 10 ** ((g_lo + np.round((db - g_lo) / step) * step) / 20.0)


def bits_per_group(pt):
    _, d, tree, stages, _, pb, gb, _ = pt
    return sum(TREES[tree][:stages]) + pb + d + gb * d


def apply(p, point, trees, g_lo, g_hi):
    _, d, tree, stages, wname, pb, gb, _ = point
    wfn = WEIGHTS[wname]
    n = len(p["gain"]) - (len(p["gain"]) % d)
    q = {"voiced": p["voiced"][:n].copy(), "gain": qgain(p["gain"][:n], gb, g_lo, g_hi)}
    t = trees[tree]
    if d == 1:
        q["lsp"] = t.quantize(p["lsp"][:n], stages, wfn)
        q["lag"] = qlag(p["lag"][:n], pb)
        return q
    tx = t.quantize(p["lsp"][1:n:2], stages, wfn)
    prev = np.vstack((tx[:1], tx[:-1]))
    q["lsp"] = np.empty((n, tx.shape[1]))
    q["lsp"][1::2] = tx
    q["lsp"][0::2] = 0.5 * (prev + tx)
    lag = p["lag"][:n].reshape(-1, 2)
    vo = p["voiced"][:n].reshape(-1, 2)
    m = np.where(vo.any(axis=1), np.where(vo, lag, 0).sum(axis=1) / np.maximum(vo.sum(axis=1), 1), L.LAGMIN)
    q["lag"] = np.repeat(qlag(m, pb), 2)
    return q


def band_lsd(a_ref, lsp_q):
    """Envelope error in dB per band, gain normalized over the whole band, against the reference LPC."""
    n = len(lsp_q)
    om = np.linspace(0, np.pi, 256, endpoint=False)
    hz = om * (V.FS / 2) / np.pi
    w = np.exp(-1j * np.outer(np.arange(L.ORDER + 1), om))
    a1 = np.array([L.lsp_to_lpc(v) for v in lsp_q])
    d = 20 * np.log10(np.abs(a1 @ w) + 1e-9) - 20 * np.log10(np.abs(a_ref[:n] @ w) + 1e-9)
    d -= d.mean(axis=1, keepdims=True)
    return {name: float(np.sqrt((d[:, (hz >= lo) & (hz < hi)] ** 2).mean(axis=1)).mean()) for name, lo, hi in BANDS}


def run(corpus, out, tv_show, radio, radio_min, quick):
    listen = os.path.join(out, "listen")
    os.makedirs(listen, exist_ok=True)
    ntrain = 4 if quick else 30
    train_spk, _ = V.split_speakers(corpus)
    if quick:
        train_spk = train_spk[:6]
    train_files = [f for s in train_spk for f in V.utterances(corpus, s, ntrain)]
    _, draw = V.radio_split(radio, 1, int(radio_min * 20))
    with V.Pool(V.NPROC) as pool:
        feats = pool.map(V.features, train_files, chunksize=4)
        rd = pool.map(V.features, draw, chunksize=8)
    added, n_add = V.trim_minutes(rd, radio_min)
    feats = feats + added
    train_min = sum(len(f["gain"]) for f in feats) * 0.02 / 60
    print("R1 PASS preemph=%.2f train_minutes=%.1f radio_minutes=%.1f" % (L.PREEMPH, train_min, n_add * 0.02 / 60), flush=True)

    g = 20 * np.log10(np.concatenate([f["gain"] for f in feats]) + 1e-9)
    g_lo, g_hi = float(np.percentile(g, 1)), float(np.percentile(g, 99))
    x20 = np.concatenate([f["lsp"] for f in feats])
    x40 = np.concatenate([f["lsp"][1::2] for f in feats])
    sizes = {k: tuple(min(b, 6) for b in v) if quick else v for k, v in TREES.items()}
    scale = np.sqrt(low_mult(x20).mean(axis=0))
    trees = {"t40": Tree(x40, sizes["t40"]), "t20": Tree(x20, sizes["t20"]),
             "t20l": Tree(x20, sizes["t20l"], low_weights, scale)}
    print("R2 PASS codebooks %s low_scale=%s vectors %d / %d" % (
        " ".join("%s=%s" % kv for kv in sizes.items()), np.round(scale, 2).tolist(), len(x40), len(x20)), flush=True)

    x = V.load8k(tv_show)
    p = L.analyse(x)
    raw = {k: p[k] for k in ("lsp", "lag", "voiced", "gain")}
    res = {"preemph": L.PREEMPH, "train_minutes": train_min, "points": []}
    rows = [("unquantized", None, raw, 1), ("unquantized_sub", None, raw, 4)]
    rows += [(pt[0], pt, apply(p, pt, trees, g_lo, g_hi), pt[7]) for pt in POINTS]
    sf.write(os.path.join(listen, "tv_show_original.wav"), x / max(1e-9, np.abs(x).max()) * 0.9, V.FS)
    print("   %-18s %5s  %-6s  %s" % ("point", "bps", "STOI", "envelope dB 200-1k  1k-3.8k"))
    for name, pt, par, sub in rows:
        y = L.synth(par, sub=sub)
        sf.write(os.path.join(listen, "tv_show_%s.wav" % name), y / max(1e-9, np.abs(y).max()) * 0.9, V.FS)
        s = V.stoi_best(x[:len(y) + 200], y)
        bps = bits_per_group(pt) * 50.0 / pt[1] if pt else None
        bl = band_lsd(p["a"], par["lsp"]) if pt else {"low": 0.0, "high": 0.0}
        res["points"].append({"point": name, "bps": bps, "stoi_tv_show": float(s), "lsd_low_db": bl["low"], "lsd_high_db": bl["high"]})
        print("R3 %-18s %5s  %.3f   %5.2f  %5.2f" % (name, "%.0f" % bps if bps else "-", s, bl["low"], bl["high"]), flush=True)
    json.dump(res, open(os.path.join(out, "rates.json"), "w"), indent=1)
    print("R4 PASS listen files in %s, tv_show_<point>.wav" % listen, flush=True)
    print("RATES PASS")


if __name__ == "__main__":
    a = sys.argv
    rm = float(a[a.index("--radio-train-min") + 1]) if "--radio-train-min" in a else 134.0
    if "--preemph" in a:
        L.PREEMPH = float(a[a.index("--preemph") + 1])
    run(a[1], a[2], a[3], a[4], rm, "--quick" in a)
