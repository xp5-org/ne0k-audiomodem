#!/usr/bin/env python3
"""sparse_chanest_replay.py -- the sparse_chanest receivers on REAL over-the-air OFDM probes.

The yardstick is the channel probe a modemgui diag session recorded, not data
frames: every probe symbol is known, so no decode is needed to know what was
sent, and its layout already mirrors a data burst:

    [SC][CE][P x n_probe (identical)][M_0 .. M_31 (different known BPSK each)]
                              ^^^^^ last two P  = the CE + SYNC1 pair a data frame
                                                  starts from (identical symbols,
                                                  back to back, reverb absorbed)
                                    M_0..M_31  = the 32 data symbols the modem
                                                  holds that estimate across
                                                  (sync_period 32)

Each scheme of sparse_chanest_sim.Rx is fed the two P symbols as its reference
and the M symbols as data symbols; every 8th carrier of an M symbol plays the
pilot (its value is known, as a pilot's is), the rest are scored.  Score per
carrier k: SINR_k = 1 / mean_j |h_j[k] / H_hat_j[k] - 1|^2 (h_j = Y/X, the
measured response at symbol j: noise, ISI and drift included, as on data), and
bits per carrier = mean_k log2(1 + SINR_k), as in the simulation.

Probes are found from the session's events_*.sqlite ('measured' events: the
probe this node decoded) and cut out of the matching rx_<stamp>.wav; the probe
geometry (n_fft from the event's carrier spacing, band from its carrier list,
CP tried at 0.25 / 0.375 / 0.5) is confirmed by the reference ChannelProbe
locking with its measurement block.

    python3 sparse_chanest_replay.py CORPUS_DIR [CORPUS_DIR ...] [--json out.json]
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sqlite3
import sys
import wave
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
import ofdm_handshake as hs      # noqa: E402
import ofdm_modem as om          # noqa: E402
import sparse_chanest_sim as sim  # noqa: E402

CP_TRY = (0.5, 0.25, 0.375)


def _load_wav(p):
    with wave.open(p) as w:
        fs, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, {2: np.int16, 4: np.int32}[sw]).astype(np.float64)
    return x.reshape(-1, ch)[:, 0] / (32768.0 if sw == 2 else 2.0 ** 31), fs


def find_probes(roots) -> list[dict]:
    out = []
    for root in roots:
        for db in sorted(glob.glob(os.path.join(root, "**", "events_*.sqlite"), recursive=True)):
            stamp = os.path.basename(db)[len("events_"):-len(".sqlite")]
            wav = os.path.join(os.path.dirname(db), f"rx_{stamp}.wav")
            if not os.path.exists(wav):
                continue
            c = sqlite3.connect(db)
            meta = dict(c.execute("select key, value from meta"))
            w0 = int(meta.get("wav_rx_start", 0))
            for ri, data in c.execute("select rx_index, data from events where kind = 'measured'"):
                f = np.array(json.loads(data)["freq_hz"])
                out.append(dict(wav=wav, at=int(ri) - w0, spacing=float(np.median(np.diff(f))),
                                lo=float(f[0]), hi=float(f[-1]),
                                label=f"{os.path.relpath(db, root)}@{ri}"))
    return out


def _lock(seg, fs, spacing, lo, hi):
    """Reference ChannelProbe on the segment -> (probe, cfg, meas_at, res) for the CP that locks best."""
    n_fft = int(2 ** round(math.log2(fs / spacing)))
    best = None
    for cp in CP_TRY:
        hs.HS_OVERRIDES = dict(n_fft=n_fft, cp_ratio=cp, pilot_spacing=8, probe_duration_s=5.0,
                               probe_meas_syms=32)
        # the event lists data carriers; the band edge sits half a carrier outside them
        cfg = hs.hs_cfg(fs, band=(400.0, 9000.0))
        pr = om.ChannelProbe(cfg)
        got = {}
        orig = pr._measure_H

        def spy(rx, start, n_syms=None, aligned=False, _o=orig, _g=got):
            _g["meas_at"] = start
            return _o(rx, start, n_syms, aligned)
        pr._measure_H = spy
        try:
            import contextlib
            import io
            with contextlib.redirect_stdout(io.StringIO()):
                res = pr.estimate(seg)
        except Exception:
            continue
        if not res.get("valid") or res.get("n_meas_syms", 0) < 8 or "meas_at" not in got:
            continue
        if best is None or res["coherence"] > best[3]["coherence"]:
            best = (pr, cfg, got["meas_at"], res)
    return best


def replay(p: dict) -> dict:
    x, fs = _load_wav(p["wav"])
    a = max(0, p["at"] - int(30 * fs))          # a 4096-point probe runs ~12 s
    seg = x[a:min(len(x), p["at"] + int(2 * fs))]
    lk = _lock(seg, fs, p["spacing"], p["lo"], p["hi"])
    if lk is None:
        return dict(label=p["label"], ok=False)
    pr, cfg, meas_at, res = lk
    N, CP, SYM = cfg["n_fft"], cfg["cp_len"], cfg["symbol_samples"]
    Hm = pr._measure_H(seg, meas_at, aligned=True)            # (n_meas, n_occ) = Y / X
    Hp = pr._probe_H(seg, meas_at - 2 * SYM, 2)                # the CE + SYNC1 stand-in
    n_occ = cfg["n_occupied"]
    pil = np.arange(0, n_occ, 8)
    g = dict(N=N, CP=CP, bin_lo=cfg["bin_lo"], n_occ=n_occ, P=len(Hm), spacing=8, pil=pil,
             dat=np.setdiff1d(np.arange(n_occ), pil), bins=cfg["bin_lo"] + np.arange(n_occ))
    kinds = ["ce", "sync"] + ["data"] * len(Hm)
    Y = np.vstack([Hp[0], Hp[1], Hm * sim.PILOT])
    known = np.ones(n_occ, complex)
    step = 0.5 if N <= 1024 else 1.0
    out = dict(label=p["label"], ok=True, n_fft=N, cp=cfg["cp_ratio"], n_occ=n_occ, n_meas=len(Hm),
               coherence=res["coherence"], snr_med=float(np.median(res["snr_db"])),
               isi_penalty=res.get("isi_penalty_db"), res={})
    h = Hm[:, g["dat"]]
    for scheme in sim.SCHEMES:
        rx = sim.Rx(scheme, g, step=step)
        He = rx.run(Y, kinds, known)[:, g["dat"]]
        r = h / np.where(np.abs(He) > 1e-12, He, 1e-12) - 1.0
        err_k = np.mean(np.abs(r) ** 2, axis=0)
        out["res"][scheme] = dict(
            bits=float(np.mean(np.log2(1.0 + 1.0 / np.maximum(err_k, 1e-12)))),
            sinr_med_db=float(np.median(-10 * np.log10(np.maximum(err_k, 1e-12)))),
            taps=float(np.mean(rx.taps)) if rx.taps else None,
            switched=(rx.switched / rx.data_n) if rx.data_n else None)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("roots", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--no-fallback", action="store_true",
                    help="disable the residual LS fallback (shows what the sparse fit alone does)")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
    a = ap.parse_args()
    probes = find_probes(a.roots)
    if a.no_fallback:
        import sparse_chanest
        sparse_chanest.RESID_MAX = float("inf")
    with Pool(min(a.jobs, max(1, len(probes)))) as pool:
        rows = pool.map(replay, probes, chunksize=1)
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(rows, fh, indent=1)
    sch = sim.SCHEMES
    print("bits per scored carrier (median per-carrier SINR dB)")
    print(f"{'probe':52} {'nfft':>4} {'cp':>5} {'occ':>4} {'snr':>5} {'isi':>5} " + " ".join(f"{s:>12}" for s in sch))
    for r in rows:
        if not r["ok"]:
            print(f"{r['label']:52} no lock")
            continue
        cells = " ".join(f"{r['res'][s]['bits']:5.2f}({r['res'][s]['sinr_med_db']:4.1f})" for s in sch)
        print(f"{r['label'][-52:]:52} {r['n_fft']:4d} {r['cp']:5.3f} {r['n_occ']:4d} {r['snr_med']:5.1f} "
              f"{(r['isi_penalty'] or 0):5.1f} {cells}")
        extra = []
        for s in ("nomp_hold", "auto"):
            v = r["res"][s]
            if v["taps"] is not None:
                extra.append(f"{s} {v['taps']:.0f} taps")
            if v["switched"] is not None:
                extra.append(f"auto pilot-fit {100 * v['switched']:.0f}% of symbols")
        print(" " * 53 + "; ".join(extra))


if __name__ == "__main__":
    main()
