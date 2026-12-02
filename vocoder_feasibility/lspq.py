"""Milestone 3c: better LSP quantizers at the 40 ms layout, under 1000 bps.

usage: lspq.py CORPUS_DIR OUTDIR TV_WAV RADIO_DIR [--radio-train-min M] [--quick]
Trains on the vqrate.py LibriSpeech train speakers plus M minutes of radio clips, the enru arm
of list 3b, and scores every variant on the LibriSpeech test speakers, the TV talk show clip and
the radio test dir. Pitch, voicing and gain are quantized as in vqrate.py, so only the LSP
quantizer differs between rows.

Variants, LSP bits per 40 ms group:
  plain12   one 12 bit codebook, plain squared distance; this is the list 3 coder
  w12       the same codebook, searched with the LSP weighted distance
  ms12+B    a second B bit codebook trained on what stage 1 missed, weighted M-best search
  ms12+8p   12+8 searched with the plain distance, to separate the two changes

The weighted distance gives each LSP the weight 1/(l[i]-l[i-1]) + 1/(l[i+1]-l[i]), so closely
spaced LSPs, which mark formant peaks, count most. Reconstructed vectors are sorted and kept
MIN_GAP apart so the synthesis filter stays stable.

Prints one line per milestone and writes OUTDIR/lspq_scores.json and OUTDIR/listen/*.wav.
"""
import json
import os
import sys

import numpy as np
import soundfile as sf
from sklearn.cluster import MiniBatchKMeans

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vqrate as V

L = V.L
MIN_GAP = 0.01
MBEST = 8
CLEAN_TOL = 0.005


def lsp_weights(v):
    pad = np.hstack((np.zeros((len(v), 1)), v, np.full((len(v), 1), np.pi)))
    d = np.maximum(np.diff(pad, axis=1), 1e-3)
    return 1.0 / d[:, :-1] + 1.0 / d[:, 1:]


def dist(v, w, cb):
    """Distance of every row of v to every codebook row, weighted by w, or plain when w is None."""
    if w is None:
        return (v ** 2).sum(1)[:, None] - 2 * v @ cb.T + (cb ** 2).sum(1)[None, :]
    return (w * v ** 2).sum(1)[:, None] - 2 * (w * v) @ cb.T + w @ (cb ** 2).T


def stabilise(v):
    v = np.sort(v, axis=1)
    v[:, 0] = np.maximum(v[:, 0], MIN_GAP)
    for i in range(1, v.shape[1]):
        v[:, i] = np.maximum(v[:, i], v[:, i - 1] + MIN_GAP)
    return np.minimum(v, np.pi - MIN_GAP * (v.shape[1] - np.arange(v.shape[1])))


def kmeans(x, b):
    km = MiniBatchKMeans(n_clusters=2 ** b, batch_size=8192, n_init=3, random_state=0, max_iter=100)
    km.fit(x)
    return km.cluster_centers_


class LspQ:
    def __init__(self, name, cb1, b2=0, weighted=False, train=None):
        self.name, self.cb1, self.weighted = name, cb1, weighted
        self.bits = 12 + b2
        self.cb2 = None
        if b2:
            first = self.stage1(train, 1)[:, 0]
            self.cb2 = kmeans(train - cb1[first], b2)

    def stage1(self, v, m):
        out = []
        for s in range(0, len(v), 4096):
            x = v[s:s + 4096]
            d = dist(x, lsp_weights(x) if self.weighted else None, self.cb1)
            out.append(np.argsort(d, axis=1)[:, :m] if m > 1 else np.argmin(d, axis=1)[:, None])
        return np.vstack(out)

    def quantize(self, v):
        out = np.empty_like(v)
        for s in range(0, len(v), 4096):
            x = v[s:s + 4096]
            w = lsp_weights(x) if self.weighted else None
            if self.cb2 is None:
                out[s:s + 4096] = self.cb1[self.stage1(x, 1)[:, 0]]
                continue
            cand = self.stage1(x, MBEST)
            best = np.full(len(x), np.inf)
            rec = np.empty_like(x)
            for j in range(cand.shape[1]):
                c1 = self.cb1[cand[:, j]]
                d2 = dist(x - c1, w, self.cb2)
                k = np.argmin(d2, axis=1)
                y = c1 + self.cb2[k]
                e = ((w if w is not None else 1.0) * (x - y) ** 2).sum(1)
                better = e < best
                best[better], rec[better] = e[better], y[better]
            out[s:s + 4096] = stabilise(rec)
        return out


class QuantV(V.Quant):
    """vqrate.Quant at d=2 whose LSP stage is chosen by variant name."""

    def __init__(self, train, variants):
        super().__init__(train, 2)
        self.variants = variants

    def lsp(self, v, b):
        return self.variants[b].quantize(v)

    def bits(self, b):
        return self.variants[b].bits + 17


def run(corpus, out, tv_show, radio, radio_min, quick):
    os.makedirs(out, exist_ok=True)
    listen = os.path.join(out, "listen")
    os.makedirs(listen, exist_ok=True)
    res = {}
    ntrain, ntest = (4, 1) if quick else (30, 3)
    train_spk, test_spk = V.split_speakers(corpus)
    if quick:
        train_spk, test_spk = train_spk[:6], test_spk[:2]
    train_files = [f for s in train_spk for f in V.utterances(corpus, s, ntrain)]
    test_files = [f for s in test_spk for f in V.utterances(corpus, s, ntest)]
    radio_test, draw = V.radio_split(radio, 12 if quick else 80, int(radio_min * 20))
    with V.Pool(V.NPROC) as pool:
        feats = pool.map(V.features, train_files, chunksize=4)
        rd = pool.map(V.features, draw, chunksize=8)
        rt = pool.map(V.features, radio_test, chunksize=2)
        tfeats = pool.map(V.features, test_files, chunksize=2)
    keep_t = [i for i, f in enumerate(rt) if len(f["gain"]) >= V.RADIO_MIN_FRAMES]
    radio_test, rfeats = [radio_test[i] for i in keep_t], [rt[i] for i in keep_t]
    added, n_add = V.trim_minutes(rd, radio_min)
    feats = feats + added
    res["train_minutes"] = sum(len(f["gain"]) for f in feats) * 0.02 / 60
    res["radio_train_minutes"] = n_add * 0.02 / 60
    print("L1 PASS train_minutes=%.1f radio_minutes=%.1f libri_test_files=%d radio_test_files=%d" % (
        res["train_minutes"], res["radio_train_minutes"], len(test_files), len(radio_test)), flush=True)

    base = V.Quant(feats, 2)
    x = base.lsp_train
    cb1 = np.sort(kmeans(x, 12), axis=1)
    variants = {"plain12": LspQ("plain12", cb1), "w12": LspQ("w12", cb1, weighted=True)}
    for b2 in ((4,) if quick else (6, 8, 10)):
        variants["ms12+%d" % b2] = LspQ("ms12+%d" % b2, cb1, b2, True, x)
    b2p = 4 if quick else 8
    variants["ms12+%dp" % b2p] = LspQ("ms12+%dp" % b2p, cb1, b2p, False, x)
    qz = QuantV(feats, variants)
    names = list(variants)
    print("L2 PASS codebooks " + " ".join("%s=%dbits" % (n, variants[n].bits) for n in names) + " train_vectors=%d" % len(x), flush=True)

    res["lsd"] = {}
    for n in names:
        row = {}
        for tag, fs in (("test", tfeats), ("radio", rfeats)):
            vals = [V.lsd(p, qz.apply(p, b=n, pg=False)) for p in fs]
            v = np.concatenate(vals)
            row[tag] = {"mean_db": float(v.mean()), "pct_over_4db": float(100 * np.mean(v > 4))}
        res["lsd"][n] = row

    V._G["quant"] = {2: qz}
    V._G["keep"] = {tv_show} | set(radio_test[:1])
    jobs = []
    for tag, files in (("test", test_files), ("tv_show", [tv_show]), ("radio", radio_test)):
        for f in files:
            jobs.append((tag, f, (2, None, "unq")))
            for n in names:
                jobs.append((tag, f, (2, n, "full")))
    with V.Pool(V.NPROC) as pool:
        got = pool.map(V.eval_clip, jobs, chunksize=1)
    agg, keep = {}, {}
    for tag, spec, s, y, xx in got:
        agg.setdefault((tag, spec[1]), []).append(s)
        if y is not None:
            keep[(tag, spec[1])] = (y, xx)
    mean = {k: float(np.mean(v)) for k, v in agg.items()}
    table = []
    for n in names:
        table.append({"variant": n, "lsp_bits": variants[n].bits, "bps": qz.bps(n),
                      "stoi_test": mean[("test", n)], "stoi_tv_show": mean[("tv_show", n)], "stoi_radio": mean[("radio", n)],
                      "lsd_test": res["lsd"][n]["test"]["mean_db"], "lsd_radio": res["lsd"][n]["radio"]["mean_db"]})
    res["table"] = table
    res["unquantized"] = {t: mean[(t, None)] for t in ("test", "tv_show", "radio")}
    print("L3 PASS variants=%d unquantized test %.3f tv_show %.3f radio %.3f" % (
        len(table), res["unquantized"]["test"], res["unquantized"]["tv_show"], res["unquantized"]["radio"]), flush=True)
    print("   %-9s %4s %5s   %-26s   %s" % ("variant", "bits", "bps", "STOI test  tv_show  radio", "LSD dB test  radio"))
    ref = table[0]
    for t in table:
        print("   %-9s %4d %5.0f   %.3f %+.3f  %.3f %+.3f  %.3f %+.3f   %.2f  %.2f" % (
            t["variant"], t["lsp_bits"], t["bps"], t["stoi_test"], t["stoi_test"] - ref["stoi_test"],
            t["stoi_tv_show"], t["stoi_tv_show"] - ref["stoi_tv_show"], t["stoi_radio"], t["stoi_radio"] - ref["stoi_radio"],
            t["lsd_test"], t["lsd_radio"]), flush=True)

    ok = [t for t in table[1:] if t["bps"] < V.MAX_BPS and t["stoi_test"] >= ref["stoi_test"] - CLEAN_TOL
          and t["stoi_tv_show"] > ref["stoi_tv_show"] and t["stoi_radio"] > ref["stoi_radio"]]
    best = max(ok, key=lambda t: t["stoi_tv_show"] + t["stoi_radio"]) if ok else None
    res["best"] = best
    if best:
        print("L4 PASS best=%s %.0f bps: test %+.3f tv_show %+.3f radio %+.3f against plain12" % (
            best["variant"], best["bps"], best["stoi_test"] - ref["stoi_test"], best["stoi_tv_show"] - ref["stoi_tv_show"],
            best["stoi_radio"] - ref["stoi_radio"]), flush=True)
    else:
        print("L4 FAIL no variant under %d bps beats plain12 on both tv_show and radio" % V.MAX_BPS, flush=True)

    for tag in ("tv_show", "radio"):
        y, xx = keep[(tag, None)]
        for nm, sig in [("original", xx), ("unquantized", y)] + [(n, keep[(tag, n)][0]) for n in names]:
            sf.write(os.path.join(listen, "%s_%s.wav" % (tag, nm)), sig / max(1e-9, np.abs(sig).max()) * 0.9, V.FS)
    print("L5 PASS listen files in %s, <clip>_<variant>.wav" % listen, flush=True)
    json.dump(res, open(os.path.join(out, "lspq_scores.json"), "w"), indent=1)
    if not best:
        sys.exit(1)
    print("LSPQ PASS")


if __name__ == "__main__":
    a = sys.argv
    rm = float(a[a.index("--radio-train-min") + 1]) if "--radio-train-min" in a else 134.0
    run(a[1], a[2], a[3], a[4], rm, "--quick" in a)
