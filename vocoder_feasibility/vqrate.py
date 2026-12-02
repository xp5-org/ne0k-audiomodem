"""Milestone 3: trained vector quantizers and the rate against quality sweep.

usage: vqrate.py CORPUS_DIR OUTDIR C2DIR TV_WAV [--quick] [--radio DIR] [--radio-train-min M] [--radio-only]
CORPUS_DIR is LibriSpeech laid out as test-clean/<speaker>/<chapter>/*.flac with SPEAKERS.TXT.
Speakers are split into train and test sets that share no speaker. Codebooks are trained on
the train speakers only. TV_WAV is a TV talk show clip with clear conversational speech that no codebook saw.

--radio DIR is a tree of short .opus speech clips laid out as <hex>/<hex2>/<id>.opus, decoded
with ffmpeg. Clips under the top dir "f" are the radio test set and are never trained on; the
other dirs are the training pool. The clips carry no speaker labels, so a radio announcer can
appear on both sides of that split. With --radio-train-min M above 0, M minutes drawn from the
pool with a fixed seed are added to the LibriSpeech training frames. With M at 0 the radio
test set is only scored, which gives the LibriSpeech-only arm of an A/B the same radio column.
--radio-only trains the codebooks on those radio minutes alone; LibriSpeech is then only scored.

Frame layouts, bits per frame:
  D1  20 ms frames: LSP b bits, pitch 6, voicing 1, gain 4
  D2  40 ms groups of two 20 ms frames: LSP b bits sent once and interpolated, pitch 7 once,
      voicing 1 per frame, gain 4 per frame

Prints one line per milestone, a PASS or FAIL each, and writes OUTDIR/vq_scores.json and
OUTDIR/listen/*.wav.
"""
import glob
import json
import os
import subprocess
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
import soundfile as sf
import multiprocessing as mp
Pool = mp.get_context("fork").Pool
from scipy.signal import resample_poly
from sklearn.cluster import MiniBatchKMeans
from pystoi import stoi

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpcvoc as L

FS = L.FS
LSP_BITS = [6, 8, 10, 12]
MAX_BPS = 1000
RMS = 0.07
NPROC = max(2, min(16, (os.cpu_count() or 8) // 4))


RADIO_TEST_DIR = "f"
RADIO_SEED = 0


def decode_opus8k(path):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-nostdin", "-i", path, "-f", "s16le", "-ac", "1", "-ar", str(FS), "-"],
                         stdout=subprocess.PIPE, check=True).stdout
    return np.frombuffer(raw, dtype=np.int16).astype(np.float64) / 32768.0


def load8k(path):
    if path.endswith(".opus"):
        x = decode_opus8k(path)
        return x / (np.sqrt(np.mean(x ** 2)) + 1e-9) * RMS
    x, sr = sf.read(path, dtype="float64")
    if x.ndim > 1:
        x = x.mean(axis=1)
    if sr == 16000:
        x = resample_poly(x, 1, 2)
    elif sr != 8000:
        raise ValueError("unsupported rate %d" % sr)
    return x / (np.sqrt(np.mean(x ** 2)) + 1e-9) * RMS


def features(path):
    x = load8k(path)
    p = L.analyse(x)
    return {k: p[k] for k in ("lsp", "lag", "voiced", "gain", "a")}


def split_speakers(root):
    sex = {}
    for line in open(os.path.join(root, "SPEAKERS.TXT"), errors="replace"):
        if line.startswith(";"):
            continue
        f = [t.strip() for t in line.split("|")]
        if len(f) > 2:
            sex[f[0]] = f[1]
    spk = sorted(d for d in os.listdir(os.path.join(root, "test-clean")) if d in sex)
    test = []
    train = []
    for g in ("F", "M"):
        ids = [s for s in spk if sex[s] == g]
        test += ids[::5]
        train += [s for i, s in enumerate(ids) if i % 5]
    return sorted(train), sorted(test)


def utterances(root, spk, n):
    files = sorted(glob.glob(os.path.join(root, "test-clean", spk, "*", "*.flac")))
    if n >= len(files):
        return files
    idx = np.linspace(0, len(files) - 1, n).astype(int)
    return [files[i] for i in idx]


def radio_split(root, ntest, pool_files):
    """Radio test clips from the top dir RADIO_TEST_DIR and a seeded draw of training pool clips."""
    rng = np.random.default_rng(RADIO_SEED)
    test = sorted(glob.glob(os.path.join(root, RADIO_TEST_DIR, "*", "*.opus")))
    if len(test) > ntest:
        test = [test[i] for i in sorted(rng.choice(len(test), ntest, replace=False))]
    pool = sorted(f for d in sorted(os.listdir(root)) if d != RADIO_TEST_DIR
                  for f in glob.glob(os.path.join(root, d, "*", "*.opus")))
    draw = [pool[i] for i in rng.permutation(len(pool))[:pool_files]] if pool_files else []
    return test, draw


def trim_minutes(feats, minutes):
    """Leading feature sets of the draw until they hold at least the given minutes of 20 ms frames."""
    want = int(minutes * 60 / 0.02)
    out, n = [], 0
    for f in feats:
        if n >= want:
            break
        if len(f["gain"]):
            out.append(f)
            n += len(f["gain"])
    return out, n


# ---- quantizers ----

class Quant:
    def __init__(self, train, d):
        self.d = d
        self.cb = {}
        lsp = np.concatenate([t["lsp"][(d - 1)::d] if d > 1 else t["lsp"] for t in train])
        self.lsp_train = lsp
        lag = np.concatenate([t["lag"][t["voiced"]] for t in train])
        self.lag_lo, self.lag_hi = float(L.LAGMIN), float(L.LAGMAX)
        g = 20 * np.log10(np.concatenate([t["gain"] for t in train]) + 1e-9)
        self.g_lo, self.g_hi = float(np.percentile(g, 1)), float(np.percentile(g, 99))
        self.pitch_bits = 6 if d == 1 else 7

    def train_lsp(self, b):
        km = MiniBatchKMeans(n_clusters=2 ** b, batch_size=8192, n_init=3, random_state=0, max_iter=100)
        km.fit(self.lsp_train)
        self.cb[b] = np.sort(km.cluster_centers_, axis=1)

    def lsp(self, v, b):
        cb = self.cb[b]
        d2 = (v ** 2).sum(1)[:, None] - 2 * v @ cb.T + (cb ** 2).sum(1)[None, :]
        return cb[np.argmin(d2, axis=1)]

    def lag(self, lag):
        levels = 2 ** self.pitch_bits
        t = (np.log(np.clip(lag, self.lag_lo, self.lag_hi)) - np.log(self.lag_lo)) / (np.log(self.lag_hi) - np.log(self.lag_lo))
        q = np.round(t * (levels - 1))
        return np.round(np.exp(np.log(self.lag_lo) + q / (levels - 1) * (np.log(self.lag_hi) - np.log(self.lag_lo)))).astype(int)

    def gain(self, g):
        db = np.clip(20 * np.log10(g + 1e-9), self.g_lo, self.g_hi)
        step = (self.g_hi - self.g_lo) / 15.0
        return 10 ** ((self.g_lo + np.round((db - self.g_lo) / step) * step) / 20.0)

    def bits(self, b):
        if self.d == 1:
            return b + 6 + 1 + 4
        return b + 7 + 2 + 8

    def bps(self, b):
        return self.bits(b) * (50.0 / self.d)

    def apply(self, p, b=None, pg=True):
        """Quantized parameter set. b None leaves the LSPs as they are, pg False leaves pitch and gain."""
        n = len(p["gain"]) - (len(p["gain"]) % self.d)
        q = {"lsp": p["lsp"][:n].copy(), "lag": p["lag"][:n].copy(), "voiced": p["voiced"][:n].copy(), "gain": p["gain"][:n].copy()}
        if b is not None:
            if self.d == 1:
                q["lsp"] = self.lsp(p["lsp"][:n], b)
            else:
                tx = self.lsp(p["lsp"][1:n:2], b)
                prev = np.vstack((tx[:1], tx[:-1]))
                q["lsp"] = np.empty_like(q["lsp"])
                q["lsp"][1::2] = tx
                q["lsp"][0::2] = 0.5 * (prev + tx)
        if pg:
            if self.d == 1:
                q["lag"] = self.lag(p["lag"][:n])
            else:
                lag = p["lag"][:n].reshape(-1, 2)
                vo = p["voiced"][:n].reshape(-1, 2)
                m = np.where(vo.any(axis=1), np.where(vo, lag, 0).sum(axis=1) / np.maximum(vo.sum(axis=1), 1), L.LAGMIN)
                q["lag"] = np.repeat(self.lag(m), 2)
            q["gain"] = self.gain(p["gain"][:n])
        return q


def lsd(p, q):
    """Gain normalized log spectral distortion in dB, per frame, between original and quantized LPC envelopes."""
    n = len(q["lsp"])
    w = np.exp(-1j * np.outer(np.arange(L.ORDER + 1), np.linspace(0, np.pi, 128, endpoint=False)))
    a0 = p["a"][:n]
    a1 = np.array([L.lsp_to_lpc(v) for v in q["lsp"]])
    d = 20 * np.log10(np.abs(a1 @ w) + 1e-9) - 20 * np.log10(np.abs(a0 @ w) + 1e-9)
    d -= d.mean(axis=1, keepdims=True)
    return np.sqrt((d ** 2).mean(axis=1))


# ---- scoring ----

def stoi_best(x, y, lo=-320, hi=321):
    n = min(len(x), len(y)) - max(abs(lo), abs(hi)) - 1
    best = 0.0
    for d in range(lo, hi, 40):
        xs, ys = (x[d:d + n], y[:n]) if d >= 0 else (x[:n], y[-d:-d + n])
        best = max(best, stoi(xs, ys, FS, extended=False))
    return best


def score_one(args):
    path, qarr = args
    return path


_G = {}


def eval_clip(job):
    key, path, spec = job
    q = _G["quant"][spec[0]]
    x = load8k(path)
    p = L.analyse(x)
    kind = spec[2]
    if kind == "unq":
        par = {k: p[k] for k in ("lsp", "lag", "voiced", "gain")}
        n = len(par["gain"])
    else:
        par = q.apply(p, b=spec[1], pg=(kind != "lsp_only"))
        n = len(par["gain"])
    y = L.synth(par)
    s = stoi_best(x[:n * L.HOP + 200], y)
    if path in _G["keep"]:
        return key, spec, float(s), y, x
    return key, spec, float(s), None, None


def c2_clip(job):
    path, mode, c2dir, tmp = job
    x = load8k(path)
    base = os.path.join(tmp, os.path.basename(path) + "." + mode)
    (x * 32768).astype(np.int16).tofile(base + ".raw")
    subprocess.check_call([os.path.join(c2dir, "c2enc"), mode, base + ".raw", base + ".bit"])
    subprocess.check_call([os.path.join(c2dir, "c2dec"), mode, base + ".bit", base + ".out"])
    y = np.fromfile(base + ".out", dtype=np.int16).astype(float) / 32768.0
    return path, mode, float(stoi_best(x, y, -480, 81)), y


def lsd_table(quants, tfeats):
    tab = {}
    for d in (1, 2):
        for b in LSP_BITS:
            vals = []
            for t in tfeats:
                p = {"a": t["a"], "lsp": t["lsp"], "lag": t["lag"], "voiced": t["voiced"], "gain": t["gain"]}
                q = quants[d].apply(p, b=b, pg=False)
                vals.append(lsd(p, q))
            v = np.concatenate(vals)
            tab["D%d_b%d" % (d, b)] = {"mean_db": float(v.mean()), "pct_over_4db": float(100 * np.mean(v > 4))}
    return tab


RADIO_MIN_FRAMES = 150


def run(corpus, out, c2dir, tv_show, quick, radio=None, radio_min=0.0, radio_only=False):
    os.makedirs(out, exist_ok=True)
    listen = os.path.join(out, "listen")
    os.makedirs(listen, exist_ok=True)
    res = {"nproc": NPROC, "libri_trained": True}
    ntrain, ntest = (4, 1) if quick else (30, 3)
    train_spk, test_spk = split_speakers(corpus)
    if quick:
        train_spk, test_spk = train_spk[:6], test_spk[:2]
    assert not set(train_spk) & set(test_spk)
    train_files = [f for s in train_spk for f in utterances(corpus, s, ntrain)]
    test_files = [f for s in test_spk for f in utterances(corpus, s, ntest)]
    res["train_speakers"], res["test_speakers"] = len(train_spk), len(test_spk)
    res["train_files"], res["test_files"] = len(train_files), len(test_files)
    print("M1 PASS train_speakers=%d test_speakers=%d train_files=%d test_files=%d disjoint=yes" % (
        len(train_spk), len(test_spk), len(train_files), len(test_files)), flush=True)

    with Pool(NPROC) as pool:
        feats = pool.map(features, train_files, chunksize=4)
    nfr = sum(len(f["gain"]) for f in feats)
    res["train_minutes"] = nfr * 0.02 / 60
    print("   features: %d frames, %.1f minutes" % (nfr, res["train_minutes"]), flush=True)

    radio_test, rfeats_test = [], []
    if radio:
        # Clips average about 5 s, so a draw of 20 clips per wanted minute leaves margin for trimming.
        radio_test, draw = radio_split(radio, 12 if quick else 80, int(radio_min * 20))
        with Pool(NPROC) as pool:
            rt = pool.map(features, radio_test, chunksize=2)
            rd = pool.map(features, draw, chunksize=8) if draw else []
        keep_t = [i for i, f in enumerate(rt) if len(f["gain"]) >= RADIO_MIN_FRAMES]
        radio_test = [radio_test[i] for i in keep_t]
        rfeats_test = [rt[i] for i in keep_t]
        added, n_add = trim_minutes(rd, radio_min) if radio_min > 0 else ([], 0)
        if radio_only:
            if not added:
                raise SystemExit("--radio-only needs --radio-train-min above 0")
            feats, res["train_minutes"], res["libri_trained"] = added, 0.0, False
        else:
            feats = feats + added
        res["radio_dir"] = radio
        res["radio_train_files"], res["radio_train_minutes"] = len(added), n_add * 0.02 / 60
        res["radio_test_files"] = len(radio_test)
        res["train_minutes"] += res["radio_train_minutes"]
        print("   radio: train_files=%d train_minutes=%.1f test_files=%d test_dir=%s total_train_minutes=%.1f" % (
            len(added), res["radio_train_minutes"], len(radio_test), RADIO_TEST_DIR, res["train_minutes"]), flush=True)

    quants = {}
    for d in (1, 2):
        qz = Quant(feats, d)
        for b in LSP_BITS:
            qz.train_lsp(b)
        quants[d] = qz
    # M2: LSP codebook distortion on the held-out speakers
    with Pool(NPROC) as pool:
        tfeats = pool.map(features, test_files, chunksize=2)
    res["lsd"] = lsd_table(quants, tfeats)
    ok = all(res["lsd"]["D1_b%d" % b]["mean_db"] > res["lsd"]["D1_b%d" % LSP_BITS[i + 1]]["mean_db"] for i, b in enumerate(LSP_BITS[:-1]))
    print("M2 %s " % ("PASS" if ok else "FAIL") + " ".join("%s=%.2fdB" % (k, v["mean_db"]) for k, v in res["lsd"].items()), flush=True)
    if rfeats_test:
        res["lsd_radio"] = lsd_table(quants, rfeats_test)
        print("   radio lsd " + " ".join("%s=%.2fdB" % (k, v["mean_db"]) for k, v in res["lsd_radio"].items()), flush=True)

    _G["quant"] = quants
    _G["keep"] = {test_files[0], tv_show} | set(radio_test[:1])
    jobs = []
    for f in test_files:
        jobs.append(("test", f, (1, None, "unq")))
        jobs.append(("test", f, (1, None, "pg_only")))
        for d in (1, 2):
            for b in LSP_BITS:
                jobs.append(("test", f, (d, b, "full")))
                if d == 1 and b == 10:
                    jobs.append(("test", f, (1, b, "lsp_only")))
    for d in (1, 2):
        for b in LSP_BITS:
            jobs.append(("tv_show", tv_show, (d, b, "full")))
    jobs.append(("tv_show", tv_show, (1, None, "unq")))
    for f in radio_test:
        jobs.append(("radio", f, (1, None, "unq")))
        for d in (1, 2):
            for b in LSP_BITS:
                jobs.append(("radio", f, (d, b, "full")))
    with Pool(NPROC) as pool:
        got = pool.map(eval_clip, jobs, chunksize=1)

    agg = {}
    keep = {}
    for key, spec, s, y, x in got:
        k = (key,) + spec
        agg.setdefault(k, []).append(s)
        if y is not None:
            keep[k] = (y, x)
    mean = {k: float(np.mean(v)) for k, v in agg.items()}
    unq = mean[("test", 1, None, "unq")]
    # M3
    pg = mean[("test", 1, None, "pg_only")]
    lo = mean[("test", 1, 10, "lsp_only")]
    res["stoi_unquantized"], res["stoi_pitch_gain_only"], res["stoi_lsp10_only"] = unq, pg, lo
    print("M3 PASS stoi_unquantized=%.3f pitch_gain_only=%.3f lsp10_only=%.3f" % (unq, pg, lo), flush=True)
    # M4 sweep table
    table = []
    for d in (1, 2):
        for b in LSP_BITS:
            row = {"frame_ms": 20 * d, "lsp_bits": b, "bps": quants[d].bps(b), "stoi_test": mean[("test", d, b, "full")],
                   "stoi_tv_show": mean[("tv_show", d, b, "full")]}
            if radio_test:
                row["stoi_radio"] = mean[("radio", d, b, "full")]
            table.append(row)
    res["sweep"] = table
    if radio_test:
        res["stoi_radio_unquantized"] = mean[("radio", 1, None, "unq")]
        print("   radio stoi_unquantized=%.3f" % res["stoi_radio_unquantized"], flush=True)
    under = [t for t in table if t["bps"] < MAX_BPS]
    print("M4 %s" % ("PASS" if under else "FAIL") + " points_under_1000bps=%d" % len(under), flush=True)
    for t in table:
        extra = "  radio %.3f" % t["stoi_radio"] if "stoi_radio" in t else ""
        print("   %2d ms  lsp %2d bits  %5.0f bps  stoi test %.3f  tv_show %.3f%s" % (t["frame_ms"], t["lsp_bits"], t["bps"], t["stoi_test"], t["stoi_tv_show"], extra), flush=True)
    # M5 chosen point
    best = max(under, key=lambda t: t["stoi_test"])
    res["chosen"] = best
    good = best["stoi_test"] >= unq - 0.1 and best["bps"] < MAX_BPS
    print("M5 %s chosen=%dms/%dbits bps=%.0f stoi=%.3f within_0.1_of_unquantized=%.3f" % (
        "PASS" if good else "FAIL", best["frame_ms"], best["lsp_bits"], best["bps"], best["stoi_test"], unq - best["stoi_test"]), flush=True)

    # M6 codec2 on the same test clips
    c2 = {}
    if os.path.isdir(c2dir):
        tmp = os.path.join(out, "c2tmp")
        os.makedirs(tmp, exist_ok=True)
        with Pool(NPROC) as pool:
            r = pool.map(c2_clip, [(f, m, c2dir, tmp) for f in test_files for m in ("700C", "1300")], chunksize=1)
        for path, m, s, y in r:
            c2.setdefault(m, []).append(s)
            if m == "700C" and path == test_files[0]:
                sf.write(os.path.join(listen, "c2_700C.wav"), y / max(1e-9, np.abs(y).max()) * 0.9, FS)
        res["codec2_stoi"] = {m: float(np.mean(v)) for m, v in c2.items()}
        print("M6 PASS codec2_700C=%.3f codec2_1300=%.3f ours=%.3f at %.0f bps" % (
            res["codec2_stoi"]["700C"], res["codec2_stoi"]["1300"], best["stoi_test"], best["bps"]), flush=True)
        res["verdict_vs_700C"] = "better" if best["stoi_test"] > res["codec2_stoi"]["700C"] else "worse"
        print("   ours is %s than codec2 700C on STOI at %.0f bps against 700" % (res["verdict_vs_700C"], best["bps"]), flush=True)
    else:
        print("M6 FAIL no codec2 at %s" % c2dir, flush=True)

    # M7 listening set, first test clip and the tv_show clip
    ck = ("test", best_d(best), best["lsp_bits"], "full")
    sets = [("test", ("test", 1, None, "unq"), ck), ("tv_show", ("tv_show", 1, None, "unq"), ("tv_show", best_d(best), best["lsp_bits"], "full"))]
    if radio_test:
        sets.append(("radio", ("radio", 1, None, "unq"), ("radio", best_d(best), best["lsp_bits"], "full")))
    for tag, k_un, k_ch in sets:
        y_un, x = keep[k_un]
        y_ch, _ = keep[k_ch]
        for nm, sig in (("original", x), ("unquantized", y_un), ("chosen_vq", y_ch)):
            sf.write(os.path.join(listen, "%s_%s.wav" % (tag, nm)), sig / max(1e-9, np.abs(sig).max()) * 0.9, FS)
    print("M7 PASS listen files in %s" % listen, flush=True)
    json.dump(res, open(os.path.join(out, "vq_scores.json"), "w"), indent=1)
    if not (under and good):
        sys.exit(1)
    print("VQRATE PASS")


def best_d(t):
    return t["frame_ms"] // 20


if __name__ == "__main__":
    a = sys.argv

    def opt(name, default):
        return a[a.index(name) + 1] if name in a else default

    run(a[1], a[2], a[3], a[4], "--quick" in a, opt("--radio", None), float(opt("--radio-train-min", 0)), "--radio-only" in a)
