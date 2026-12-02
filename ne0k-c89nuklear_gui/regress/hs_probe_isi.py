"""Two hs_probe builds against each other through hs_probe_chan.py's rooms: the bit tables each one allocates at ISI
derate 1 and 2, and the data frames each table carries over the same impulse response.  For a change to the
allocator: build the old and the new hs_probe.so as hs_probe_regress.py says.

    python3 regress/hs_probe_isi.py /tmp/hs_probe_old.so /tmp/hs_probe.so /tmp/hs_probe_isi.json

Prints, per derate and geometry, the all-off tables, the frames decoded of those sent and the net throughput.
1120 cases, 40 workers, about a minute."""
import sys, json, contextlib, io, itertools, multiprocessing as mp, ctypes as C, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_probe_chan as P
H, M = P.H, P.M
LIBS = {}
def init(so_old, so_new):
    for k, so in (("old", so_old), ("new", so_new)):
        P.init(so); LIBS[k] = P.L
def case(a):
    g, snr, rt, seed, der = a
    nf, cp, lo, hi, pil, ps, ms, mg, mb = P.GEOS[g]; band = (lo, hi)
    H.HS_OVERRIDES = dict(n_fft=nf, cp_ratio=cp, pilot_spacing=pil, probe_duration_s=ps, probe_meas_syms=ms,
                          snr_margin_db=mg, max_bits_per_bin=mb, snr_estimator="mean", isi_derate=der)
    cfg = P.Cfg(P.FS, nf, pil, mb, ms, cp, lo, hi, ps, mg, der)
    rng = np.random.default_rng(1000003 * seed + int(snr * 100) + int(rt * 1000) + list(P.GEOS).index(g) * 9973)
    with contextlib.redirect_stdout(io.StringIO()):
        probe = np.asarray(H.make_probe_audio(P.FS, band), float)
    rms = np.sqrt(np.mean(probe ** 2)); ir = P.room(rng, rt); x = P.through(probe, ir, rms, snr, rng)
    o = dict(g=g, snr=snr, rt=rt, seed=seed, der=der); tabs = {}
    for k in ("old", "new"):
        P.L = LIBS[k]; D, w, r = P.measure(cfg, 4, x); tabs[k] = w
        o[k] = dict(found=w is not None, beta=r.isi_ratio if r.has_beta else None)
    for k in ("old", "new"):
        if k == "new" and tabs["new"] == tabs["old"]: o["new"].update(o["old"]); continue
        if tabs[k] is None: continue
        d = P.data_test(band, tabs[k], ir, rms, snr, np.random.default_rng(seed * 7919 + 1), 8)
        o[k].update(bits=d['bits'], ok=d['ok'], bps=d['ok'] * d.get('net_bps', 0) / 8)
    return o
if __name__ == '__main__':
    jobs = list(itertools.product(P.GEOS, (3, 6, 9, 12, 15, 20, 30), (0.02, 0.05, 0.1, 0.2), range(5), (1.0, 2.0)))
    with mp.Pool(40, init, (sys.argv[1], sys.argv[2])) as p: rows = p.map(case, jobs)
    json.dump(rows, open(sys.argv[3], 'w'))
    for der in (1.0, 2.0):
        for g in list(P.GEOS) + ["ALL"]:
            rs = [r for r in rows if r['der'] == der and (g == "ALL" or r['g'] == g)]
            out = [f"derate {der:g} {g:9s} n{len(rs)}"]
            for k in ("old", "new"):
                dead = sum(1 for r in rs if r[k].get('bits', 0) == 0)
                ok = sum(r[k].get('ok', 0) for r in rs); sent = 8 * sum(1 for r in rs if r[k].get('bits', 0) > 0)
                bps = sum(r[k].get('bps', 0) for r in rs) / len(rs)
                out.append(f"{k}: all-off {dead:3d}  frames {ok:4d}/{sent:4d}  {bps:6.0f} bps")
            print(" | ".join(out))
