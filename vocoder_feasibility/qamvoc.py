"""Milestone 4: the 40 ms, 12 bit VQ point carried as 64-QAM symbols, plain against ordered labelling.

usage: qamvoc.py CORPUS_DIR OUTDIR [--quick]
Each 40 ms group is five 64-QAM symbols:
  s1, s2  the 12 bit LSP codeword index
  s3      gain 1 four bits, voicing 1, voicing 2
  s4      gain 2 four bits, pitch high two bits
  s5      pitch low five bits, one pad bit
s3 to s5 are Gray labelled the same way in both mappings. Only s1 and s2 differ:
  plain    index bits split 6 and 6, each Gray labelled, so codeword order carries no meaning
  ordered  codewords split into 64 groups of 64 near each other, groups placed on the 8x8 grid
           and members placed on the 8x8 grid by simulated annealing, so a move to a
           neighbouring grid cell lands on a codeword that sounds close
The channel is complex Gaussian noise on the symbols at a given Es/N0, hard decision demodulation.
Both mappings see the same noise. Prints one line per milestone and writes OUTDIR/qam_scores.json.
"""
import json
import zlib
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
import soundfile as sf
import multiprocessing as mp
Pool = mp.get_context("fork").Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpcvoc as L
import vqrate as V

B = 12
SNRS = [30, 26, 22, 18, 14, 10]
GRAY = np.array([c ^ (c >> 1) for c in range(8)])
G2C = np.zeros(8, int)
for _c in range(8):
    G2C[GRAY[_c]] = _c
_G = {}


# ---- codebook, with a cache so the train set is analysed once ----

def get_codebook(corpus, out):
    cache = os.path.join(out, "qam_codebook.npz")
    if os.path.exists(cache):
        z = np.load(cache)
        return z["cb"], float(z["g_lo"]), float(z["g_hi"])
    train_spk, _ = V.split_speakers(corpus)
    files = [f for s in train_spk for f in V.utterances(corpus, s, 30)]
    with Pool(V.NPROC) as pool:
        feats = pool.map(V.features, files, chunksize=4)
    qz = V.Quant(feats, 2)
    qz.train_lsp(B)
    np.savez(cache, cb=qz.cb[B], g_lo=qz.g_lo, g_hi=qz.g_hi)
    return qz.cb[B], qz.g_lo, qz.g_hi


def make_quant(cb, g_lo, g_hi):
    q = V.Quant.__new__(V.Quant)
    q.d, q.cb, q.g_lo, q.g_hi, q.pitch_bits = 2, {B: cb}, g_lo, g_hi, 7
    q.lag_lo, q.lag_hi = float(L.LAGMIN), float(L.LAGMAX)
    return q


# ---- fields <-> parameters ----

def nearest(cb, v):
    d2 = (v ** 2).sum(1)[:, None] - 2 * v @ cb.T + (cb ** 2).sum(1)[None, :]
    return np.argmin(d2, axis=1)


def encode(q, p):
    n = len(p["gain"]) - (len(p["gain"]) % 2)
    lsp_idx = nearest(q.cb[B], p["lsp"][1:n:2])
    lag = p["lag"][:n].reshape(-1, 2)
    vo = p["voiced"][:n].reshape(-1, 2)
    m = np.where(vo.any(axis=1), np.where(vo, lag, 0).sum(axis=1) / np.maximum(vo.sum(axis=1), 1), L.LAGMIN)
    t = (np.log(np.clip(m, q.lag_lo, q.lag_hi)) - np.log(q.lag_lo)) / (np.log(q.lag_hi) - np.log(q.lag_lo))
    pitch = np.round(t * 127).astype(int)
    db = np.clip(20 * np.log10(p["gain"][:n] + 1e-9), q.g_lo, q.g_hi)
    gi = np.round((db - q.g_lo) / ((q.g_hi - q.g_lo) / 15.0)).astype(int).reshape(-1, 2)
    return {"lsp": lsp_idx, "pitch": pitch, "g1": gi[:, 0], "g2": gi[:, 1],
            "v1": vo[:, 0].astype(int), "v2": vo[:, 1].astype(int)}


def decode(q, f):
    g = len(f["lsp"])
    tx = q.cb[B][np.clip(f["lsp"], 0, 2 ** B - 1)]
    prev = np.vstack((tx[:1], tx[:-1]))
    lsp = np.empty((2 * g, L.ORDER))
    lsp[1::2] = tx
    lsp[0::2] = 0.5 * (prev + tx)
    lag = np.round(np.exp(np.log(q.lag_lo) + f["pitch"] / 127.0 * (np.log(q.lag_hi) - np.log(q.lag_lo)))).astype(int)
    step = (q.g_hi - q.g_lo) / 15.0
    gain = np.empty(2 * g)
    gain[0::2] = 10 ** ((q.g_lo + f["g1"] * step) / 20.0)
    gain[1::2] = 10 ** ((q.g_lo + f["g2"] * step) / 20.0)
    voiced = np.empty(2 * g, bool)
    voiced[0::2], voiced[1::2] = f["v1"] > 0, f["v2"] > 0
    return {"lsp": lsp, "lag": np.repeat(lag, 2), "voiced": voiced, "gain": gain}


# ---- ordered tables ----

def split_groups(cb, idx, level, out):
    if level == 6:
        out.append(idx)
        return
    x = cb[idx] - cb[idx].mean(axis=0)
    ax = np.linalg.svd(x, full_matrices=False)[2][0]
    order = idx[np.argsort(x @ ax)]
    h = len(order) // 2
    split_groups(cb, order[:h], level + 1, out)
    split_groups(cb, order[h:], level + 1, out)


def anneal(D, rng, iters=20000):
    """Place 64 items on an 8x8 grid so that the summed D over grid neighbours is small."""
    grid = rng.permutation(64).reshape(8, 8)

    def edges(r, c):
        out = []
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < 8 and 0 <= cc < 8:
                out.append((rr, cc))
        return out

    def local(r, c):
        return sum(D[grid[r, c], grid[rr, cc]] for rr, cc in edges(r, c))

    t0 = float(np.mean(D[D > 0])) * 0.5
    for it in range(iters):
        t = t0 * (0.002 / 0.5) ** (it / iters) * 2
        a, b = rng.randint(64), rng.randint(64)
        if a == b:
            continue
        ra, ca, rb, cb_ = a // 8, a % 8, b // 8, b % 8
        adj = abs(ra - rb) + abs(ca - cb_) == 1
        before = local(ra, ca) + local(rb, cb_) - (D[grid[ra, ca], grid[rb, cb_]] if adj else 0)
        grid[ra, ca], grid[rb, cb_] = grid[rb, cb_], grid[ra, ca]
        after = local(ra, ca) + local(rb, cb_) - (D[grid[ra, ca], grid[rb, cb_]] if adj else 0)
        if after > before and rng.rand() >= np.exp((before - after) / max(t, 1e-9)):
            grid[ra, ca], grid[rb, cb_] = grid[rb, cb_], grid[ra, ca]
    return grid


def build_ordered(cb):
    rng = np.random.RandomState(1)
    groups = []
    split_groups(cb, np.arange(len(cb)), 0, groups)
    groups = np.array(groups)
    cent = np.array([cb[g].mean(axis=0) for g in groups])
    dc = ((cent[:, None] - cent[None]) ** 2).sum(-1)
    g_grid = anneal(dc, rng)
    cell1 = np.zeros((len(cb), 2), int)
    cell2 = np.zeros((len(cb), 2), int)
    grp_at = g_grid
    mem_grid = np.zeros((64, 8, 8), int)
    for g in range(64):
        mem = groups[g]
        dm = ((cb[mem][:, None] - cb[mem][None]) ** 2).sum(-1)
        mg = anneal(dm, rng)
        mem_grid[g] = mem[mg]
        for r in range(8):
            for c in range(8):
                cell2[mem[mg[r, c]]] = (r, c)
    for r in range(8):
        for c in range(8):
            cell1[groups[grp_at[r, c]]] = (r, c)
    return {"cell1": cell1, "cell2": cell2, "group_at": grp_at, "mem_grid": mem_grid}


class Mapping:
    def __init__(self, kind, tab=None):
        self.kind, self.tab = kind, tab

    def lsp_cells(self, idx):
        if self.kind == "plain":
            hi, lo = idx >> 6, idx & 63
            return np.stack((G2C[hi >> 3], G2C[hi & 7]), -1), np.stack((G2C[lo >> 3], G2C[lo & 7]), -1)
        return self.tab["cell1"][idx], self.tab["cell2"][idx]

    def lsp_index(self, c1, c2):
        if self.kind == "plain":
            hi = (GRAY[c1[..., 0]] << 3) | GRAY[c1[..., 1]]
            lo = (GRAY[c2[..., 0]] << 3) | GRAY[c2[..., 1]]
            return (hi << 6) | lo
        g = self.tab["group_at"][c1[..., 0], c1[..., 1]]
        return self.tab["mem_grid"][g, c2[..., 0], c2[..., 1]]


def other_cells(f):
    s3 = (f["g1"] << 2) | (f["v1"] << 1) | f["v2"]
    s4 = (f["g2"] << 2) | (f["pitch"] >> 5)
    s5 = (f["pitch"] & 31) << 1
    return [np.stack((G2C[s >> 3], G2C[s & 7]), -1) for s in (s3, s4, s5)]


def other_fields(cells):
    v = [(GRAY[c[..., 0]] << 3) | GRAY[c[..., 1]] for c in cells]
    s3, s4, s5 = v
    return {"g1": s3 >> 2, "v1": (s3 >> 1) & 1, "v2": s3 & 1, "g2": s4 >> 2, "pitch": ((s4 & 3) << 5) | (s5 >> 1)}


def to_symbols(m, f):
    c1, c2 = m.lsp_cells(f["lsp"])
    return np.stack([c1, c2] + other_cells(f), 1)  # (G, 5, 2)


def from_symbols(m, s):
    f = other_fields([s[:, 2], s[:, 3], s[:, 4]])
    f["lsp"] = m.lsp_index(s[:, 0], s[:, 1])
    return f


def channel(s, snr_db, rng, lsp_only):
    lev = 2.0 * s - 7.0
    es = 42.0
    sig = np.sqrt(es / (2 * 10 ** (snr_db / 10.0)))
    noise = rng.randn(*lev.shape) * sig
    if lsp_only:
        noise[:, 2:] = 0
    return np.clip(np.round((lev + noise + 7.0) / 2.0), 0, 7).astype(int)


# ---- scoring ----

def neighbour_error(m, cb):
    """Mean squared LSP error after one move to a neighbouring cell in s1 or in s2, over all codewords."""
    idx = np.arange(len(cb))
    c1, c2 = m.lsp_cells(idx)
    tot, cnt = 0.0, 0
    for which in (0, 1):
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = c1.copy(), c2.copy()
            tgt = a if which == 0 else b
            tgt[:, 0] += dr
            tgt[:, 1] += dc
            ok = (tgt[:, 0] >= 0) & (tgt[:, 0] < 8) & (tgt[:, 1] >= 0) & (tgt[:, 1] < 8)
            n = m.lsp_index(a[ok], b[ok])
            tot += float(((cb[idx[ok]] - cb[n]) ** 2).sum())
            cnt += int(ok.sum())
    return tot / cnt


def job(args):
    path, snr, kind, lsp_only, keep = args
    q = _G["q"]
    p = _G["p"][path]
    m = _G["maps"][kind]
    f = encode(q, p)
    s = to_symbols(m, f)
    if snr is None:
        r = s
    else:
        rng = np.random.RandomState(zlib.crc32(("%s|%s" % (path, snr)).encode()))
        r = channel(s, snr, rng, lsp_only)
    g = from_symbols(m, r)
    par = decode(q, g)
    x = V.load8k(path)
    y = L.synth(par)
    n = len(par["gain"])
    st = V.stoi_best(x[:n * L.HOP + 200], y)
    pe = {"a": p["a"][:n], "lsp": p["lsp"][:n]}
    d = V.lsd(pe, par)
    ser = float(np.mean(np.any(r != s, axis=-1)))
    ler = float(np.mean(g["lsp"] != f["lsp"]))
    return path, snr, kind, lsp_only, float(st), float(d.mean()), float(np.mean(d > 6)), ser, ler, (y if keep else None)


def run(corpus, out, quick):
    os.makedirs(out, exist_ok=True)
    listen = os.path.join(out, "listen")
    os.makedirs(listen, exist_ok=True)
    res = {}
    cb, g_lo, g_hi = get_codebook(corpus, out)
    q = make_quant(cb, g_lo, g_hi)
    _, test_spk = V.split_speakers(corpus)
    files = [f for s in test_spk for f in V.utterances(corpus, s, 3)][::2]
    if quick:
        files = files[:2]
    with Pool(V.NPROC) as pool:
        feats = pool.map(V.features, files, chunksize=1)
    _G["q"], _G["p"] = q, dict(zip(files, feats))

    # M1 plain
    plain = Mapping("plain")
    f0 = encode(q, feats[0])
    back = from_symbols(plain, to_symbols(plain, f0))
    assert all(np.array_equal(back[k], f0[k]) for k in f0), "plain mapping does not round trip"
    ne_plain = neighbour_error(plain, cb)
    res["neighbour_err_plain"] = ne_plain
    print("M1 PASS plain Gray labelling round trips exactly, neighbour_err=%.5f" % ne_plain, flush=True)

    # M2 ordered
    tab = build_ordered(cb)
    ordered = Mapping("ordered", tab)
    back = from_symbols(ordered, to_symbols(ordered, f0))
    assert all(np.array_equal(back[k], f0[k]) for k in f0), "ordered mapping does not round trip"
    ne_ord = neighbour_error(ordered, cb)
    ratio = ne_ord / ne_plain
    res["neighbour_err_ordered"], res["neighbour_ratio"] = ne_ord, ratio
    print("M2 %s ordered neighbour_err=%.5f plain=%.5f ratio=%.2f need<=0.80" % ("PASS" if ratio <= 0.8 else "FAIL", ne_ord, ne_plain, ratio), flush=True)
    _G["maps"] = {"plain": plain, "ordered": ordered}

    jobs = [(f, None, k, False, f == files[0]) for f in files for k in ("plain", "ordered")]
    for snr in SNRS:
        for lo in (True, False):
            for k in ("plain", "ordered"):
                jobs += [(f, snr, k, lo, f == files[0] and not lo and snr == 18) for f in files]
    with Pool(V.NPROC) as pool:
        got = pool.map(job, jobs, chunksize=1)
    tab_r = {}
    keep = {}
    for path, snr, kind, lo, st, d, o, ser, ler, y in got:
        tab_r.setdefault((snr, kind, lo), []).append((st, d, o, ser, ler))
        if y is not None:
            keep[(snr, kind)] = y
    mean = {k: np.mean(v, axis=0) for k, v in tab_r.items()}

    # M3 clean
    cp, co = mean[(None, "plain", False)], mean[(None, "ordered", False)]
    same = abs(cp[0] - co[0]) < 1e-9
    res["stoi_clean"] = float(cp[0])
    print("M3 %s clean channel stoi plain=%.3f ordered=%.3f identical=%s" % ("PASS" if same else "FAIL", cp[0], co[0], same), flush=True)

    # M4 sweep
    rows = []
    for snr in SNRS:
        for lo in (True, False):
            for kind in ("plain", "ordered"):
                st, d, o, ser, ler = mean[(snr, kind, lo)]
                rows.append({"snr_db": snr, "lsp_only": lo, "map": kind, "stoi": float(st), "lsd_db": float(d),
                             "pct_frames_over_6db": float(100 * o), "symbol_err": float(ser), "lsp_index_err": float(ler)})
    res["sweep"] = rows
    print("M4 PASS sweep done, %d clips, %d snr points" % (len(files), len(SNRS)), flush=True)
    print("   snr  noisy symbols   map       symbol_err  lsp_idx_err  lsd_dB  over6dB%  stoi", flush=True)
    for r in rows:
        print("   %2d   %-12s   %-8s  %8.3f  %10.3f  %6.2f  %7.1f  %.3f" % (
            r["snr_db"], "s1 s2 only" if r["lsp_only"] else "all five", r["map"], r["symbol_err"], r["lsp_index_err"],
            r["lsd_db"], r["pct_frames_over_6db"], r["stoi"]), flush=True)

    # M5 timbre error vs snr, symbols s1 s2 only so the other fields cannot hide the effect
    bad = []
    for snr in SNRS:
        pl, od = mean[(snr, "plain", True)], mean[(snr, "ordered", True)]
        if pl[4] > 0.01 and od[1] > pl[1]:
            bad.append(snr)
    res["lsd_worse_at"] = bad
    print("M5 %s ordered lsd below plain wherever lsp index error is over 1 percent, worse at: %s" % ("PASS" if not bad else "FAIL", bad or "none"), flush=True)

    # M6 graceful, at the sweep point where the plain all five symbol error rate is nearest 10 percent
    snr10 = min(SNRS, key=lambda s: abs(mean[(s, "plain", False)][3] - 0.10))
    dl = mean[(snr10, "ordered", True)][0] - mean[(snr10, "plain", True)][0]
    da = mean[(snr10, "ordered", False)][0] - mean[(snr10, "plain", False)][0]
    do = mean[(snr10, "plain", True)][2] - mean[(snr10, "ordered", True)][2]
    res["graceful"] = {"snr_db": snr10, "stoi_gain_lsp_only": float(dl), "stoi_gain_all": float(da), "outlier_drop": float(do)}
    print("M6 %s at %d dB, where the plain symbol error rate is near 10 percent: stoi gain %.3f with s1 s2 noisy, %.3f with all noisy, frames over 6 dB drop by %.1f points" % (
        "PASS" if dl >= 0.03 and do > 0 else "FAIL", snr10, dl, da, 100 * do), flush=True)

    # M8 demo
    x = V.load8k(files[0])
    ref = np.abs(keep[(18, "plain")]).max()
    for nm, sig in (("original", x), ("clean", None), ("plain_18dB", keep[(18, "plain")]), ("ordered_18dB", keep[(18, "ordered")])):
        if nm == "clean":
            sig = L.synth(decode(q, encode(q, feats[0])))
        sf.write(os.path.join(listen, "qam_%s.wav" % nm), sig / max(1e-9, np.abs(sig).max()) * 0.9, L.FS)
    print("M8 PASS demo wavs in %s" % listen, flush=True)
    json.dump(res, open(os.path.join(out, "qam_scores.json"), "w"), indent=1)
    if bad or ratio > 0.8 or dl < 0.03 or not same:
        sys.exit(1)
    print("QAMVOC PASS")


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], "--quick" in sys.argv)
