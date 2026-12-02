# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Acquisition grid sweep: how coarse the coherence scan's grid can be before weak-signal recovery suffers.

RobustLink.decode and ChannelProbe.estimate find a frame by scoring candidate starts on a grid of `step` samples,
then refine the best hit.  The scan costs one FFT per grid row, so a coarser grid is the cheapest CPU lever on a slow
receiver; it is safe only while the grid still lands a row on the coherence plateau, whose width is the cyclic prefix
less the channel's delay spread.  This sweep measures that falloff instead of assuming it.

Synthetic part.  Each sim is a modem mode, slow or fast, at the handshake geometry 1024/0.25, the short-CP handshake
geometry 1024/0.125, the long-CP probe geometry 1024/0.5 or the one-way geometry 4096/0.375.  Each capture is one
frame behind a random lead-in, so the grid phase is random, through a direct path plus an exponential reverb tail of RT60 0, 0.1, 0.25 or 0.5 s at 0 dB direct-to-reverberant ratio, plus noise shaped
to the modem band at a given in-band SNR.  The same capture is decoded at every step, so the steps are compared
pair-wise.  Per sim, reverb and step it reports:
  * the decode rate at each SNR: payload byte-exact for RobustLink, a valid table for the probe;
  * the shift in dB of the success curve against the finest step: the summed success-rate difference times the SNR
    spacing, which is the horizontal distance between the two curves when both rise monotonically;
  * the median coarse peak coherence at the top SNR, against the mode's gate;
  * the scan cost relative to the production step, which is the idle listen cost, and the median decode time
    with a frame present, where the fine search over +-step grows as the grid coarsens.

Corpus part.  The 2026-11-22 and 2026-11-27 laptop RobustLink captures, 4096/0.375 400-9000, track clock, mrc noise,
acq wide, decoded at every step and graded against the text each log says was sent.

Verdict.  PASS when, in every sim and reverb, the production step loses at most --tol dB against the finest step, and
on the corpus the production step decodes every capture the finest step decodes.  The coarsest step that holds the
same bar is reported per row as the headroom.

    python tests/regression/acq_grid_sweep.py --out DIR [-j 40] [--trials 12] [--quick]

Exit 0 = PASS.  DIR gets sweep.json and sweep.md.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np

_TESTS_ROOT = Path(__file__).resolve().parents[1]
for _p in (_TESTS_ROOT, _TESTS_ROOT / "OFDM"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import ofdm_modem  # noqa: E402
from ofdm_modem import ChannelProbe, RobustLink, build_config  # noqa: E402

FS = 48000
CORPUS = Path("/testsrc/sourcedir/css_ofdm_audiomodem/test_objoutput/css_corpus")
CORPUS_DIRS = ("laptop_c89_20261122", "laptop_live_20261127/c89")
RT60S = (0.0, 0.1, 0.25, 0.5)
DRR_DB = 0.0
PAY = b"acq grid sweep 0123456789abcdef!"                      # 32 B, the corpus payload size

# Grid steps per geometry: divisors of symbol_samples from CP/8 up past CP.
STEPS = {
    (1024, 0.25): (32, 64, 128, 160, 256, 320, 640),
    (4096, 0.375): (64, 128, 256, 512, 704, 1408, 2816),
    (1024, 0.125): (16, 32, 64, 72, 128, 144, 288),
    (1024, 0.5): (64, 128, 192, 256, 384, 512, 768),
}

# kind, label, n_fft, cp, band, RobustLink options, SNR grid in dB.
SIMS = [
    dict(name="hs-g1", kind="rl", speed="slow", n_fft=1024, cp=0.25, band=(400.0, 4000.0),
         rl=dict(n_groups=1, fec="rs"), snrs=(-6, -4, -2, 0, 2, 4, 6, 8)),
    dict(name="hs-g8", kind="rl", speed="fast", n_fft=1024, cp=0.25, band=(400.0, 4000.0),
         rl=dict(n_groups=8, fec="rs"), snrs=(-4, -2, 0, 2, 4, 6, 8, 10)),
    dict(name="probe-1024", kind="probe", speed="fast", n_fft=1024, cp=0.25, band=(400.0, 4000.0),
         snrs=(-4, -2, 0, 2, 4, 6, 8, 10)),
    dict(name="hs-g1-cp125", kind="rl", speed="slow", n_fft=1024, cp=0.125, band=(600.0, 3000.0),
         rl=dict(n_groups=1, fec="rs"), snrs=(-6, -4, -2, 0, 2, 4, 6, 8)),
    dict(name="probe-cp125", kind="probe", speed="fast", n_fft=1024, cp=0.125, band=(600.0, 3000.0),
         snrs=(-4, -2, 0, 2, 4, 6, 8, 10)),
    dict(name="probe-cp50", kind="probe", speed="fast", n_fft=1024, cp=0.5, band=(400.0, 9000.0),
         snrs=(-4, -2, 0, 2, 4, 6, 8, 10)),
    dict(name="ow-g16cc", kind="rl", speed="slow", n_fft=4096, cp=0.375, band=(400.0, 9000.0),
         rl=dict(n_groups=16, fec="cc", acq="wide", track="clock", mrc="noise"),
         snrs=(-17, -15, -13, -11, -9, -7, -5, -3)),
    dict(name="ow-g32rs", kind="rl", speed="fast", n_fft=4096, cp=0.375, band=(400.0, 9000.0),
         rl=dict(n_groups=32, fec="rs", acq="wide", track="clock", mrc="noise"),
         snrs=(-12, -10, -8, -6, -4, -2, 0, 2)),
]

_CFG: dict = {}
_LAST_PEAK = [0.0]
_scan = ofdm_modem._grid_coherence_scan


def _scan_rec(*a, **k):
    cands, coh = _scan(*a, **k)
    _LAST_PEAK[0] = float(np.max(coh)) if len(coh) else 0.0
    return cands, coh


ofdm_modem._grid_coherence_scan = _scan_rec


def cfg_for(n_fft, cp, band):
    key = (n_fft, cp, band)
    if key not in _CFG:
        with contextlib.redirect_stdout(io.StringIO()):
            _CFG[key] = build_config(n_fft=n_fft, cp_ratio=cp, freq_lo=band[0], freq_hi=band[1],
                                     pilot_spacing=8, sample_rate=FS)
    return _CFG[key]


def prod_step(sim, cfg):
    SYM, CP = cfg["symbol_samples"], cfg["cp_len"]
    if sim["kind"] == "probe":
        return ofdm_modem._acq_grid_step(SYM, CP)
    if sim.get("rl", {}).get("acq") == "wide":
        return math.gcd(SYM, max(8, CP // 4))
    return ofdm_modem._acq_grid_step(SYM, 5 * CP // 8)


def make_rl(sim, cfg):
    o = dict(sim["rl"])
    return RobustLink(cfg, ecc_bytes=10, n_lead=4, **o)


def tx_frame(sim, cfg):
    if sim["kind"] == "probe":
        return ChannelProbe(cfg).build()
    with contextlib.redirect_stdout(io.StringIO()):
        return make_rl(sim, cfg).encode(PAY)


def reverb_ir(rt60, rng):
    if rt60 <= 0:
        return np.array([1.0])
    n = int(rt60 * FS)
    pre = int(0.001 * FS)
    t = np.arange(n)
    tail = rng.standard_normal(n) * np.exp(-6.908 * t / (rt60 * FS))
    tail *= math.sqrt(10 ** (-DRR_DB / 10) / np.sum(tail ** 2))
    h = np.zeros(pre + n)
    h[0] = 1.0
    h[pre:] += tail
    return h


def channel(x, cfg, band, rt60, snr_db, rng):
    SYM = cfg["symbol_samples"]
    lead = int(rng.integers(SYM // 2, 2 * SYM))
    y = np.concatenate([np.zeros(lead), x, np.zeros(SYM)])
    h = reverb_ir(rt60, rng)
    if len(h) > 1:
        L = len(y) + len(h) - 1
        nf = 1 << (L - 1).bit_length()
        y = np.fft.irfft(np.fft.rfft(y, nf) * np.fft.rfft(h, nf), nf)[:len(y)]
    sig = y[lead:lead + len(x)]
    n = rng.standard_normal(len(y))
    N = np.fft.rfft(n)
    f = np.fft.rfftfreq(len(n), 1.0 / FS)
    inband = (f >= band[0]) & (f <= band[1])
    n = np.fft.irfft(N * np.where(inband, 1.0, 0.05), len(n))
    # In-band SNR: signal power in the band over the band-limited noise power.
    S = np.fft.rfft(sig)
    fs_ = np.fft.rfftfreq(len(sig), 1.0 / FS)
    ps = np.sum(np.abs(S[(fs_ >= band[0]) & (fs_ <= band[1])]) ** 2) / len(sig) ** 2
    Nn = np.fft.rfft(n)
    pn = np.sum(np.abs(Nn[inband]) ** 2) / len(n) ** 2
    n *= math.sqrt(ps / pn / 10 ** (snr_db / 10))
    return y + n, lead


def one_capture(task):
    si, rt60, snr, trial = task
    sim = SIMS[si]
    band = sim["band"]
    cfg = cfg_for(sim["n_fft"], sim["cp"], band)
    rng = np.random.default_rng([si, int(rt60 * 1000), snr + 100, trial, 20261128])
    x = tx_frame(sim, cfg)
    y, lead = channel(x, cfg, band, rt60, snr, rng)
    rows = []
    for step in STEPS[(sim["n_fft"], sim["cp"])]:
        t0 = time.perf_counter()
        _LAST_PEAK[0] = 0.0
        with contextlib.redirect_stdout(io.StringIO()):
            if sim["kind"] == "probe":
                p = ChannelProbe(cfg)
                p.acq_step = step
                r = p.estimate(y)
                ok = bool(r.get("valid"))
                snr_est = float(np.mean(r["snr_db"])) if ok else None
            else:
                rl = make_rl(sim, cfg)
                rl.acq_step = step
                out = rl.decode(y)
                ok = out == PAY
                snr_est = None
        rows.append(dict(step=step, ok=ok, peak=round(_LAST_PEAK[0], 3), snr_est=snr_est,
                         dt=round(time.perf_counter() - t0, 3)))
    return dict(sim=sim["name"], rt60=rt60, snr=snr, trial=trial, rows=rows)


def corpus_files():
    out = []
    for d in CORPUS_DIRS:
        for w in sorted((CORPUS / d).glob("rl_*.wav")):
            m = re.match(r"rl_(m2l|l2m)_a([0-9.]+)_fec(rs|cc)_groups(\d+)\.wav", w.name)
            lg = w.with_suffix(".log")
            if not m or not lg.exists():
                continue
            txt = lg.read_text(errors="replace")
            mm = re.search(r'"msg":\s*"([^"]*)"', txt)
            if not mm:
                continue
            out.append(dict(path=str(w), name=f"{d.split('/')[0][-8:]}/{w.stem}", fec=m.group(3),
                            G=int(m.group(4)), msg=mm.group(1)))
    return out


def one_corpus(c):
    from scipy.io import wavfile
    fs, x = wavfile.read(c["path"])
    x = x.astype(np.float64)
    if x.ndim > 1:
        x = x[:, 0]
    x /= max(1e-12, float(np.max(np.abs(x))))
    cfg = cfg_for(4096, 0.375, (400.0, 9000.0))
    rows = []
    for step in STEPS[(4096, 0.375)]:
        rl = RobustLink(cfg, ecc_bytes=10, n_groups=c["G"], fec=c["fec"], acq="wide", track="clock", mrc="noise")
        rl.acq_step = step
        _LAST_PEAK[0] = 0.0
        t0 = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            out = rl.decode(x)
        st = rl.last_stats or {}
        rows.append(dict(step=step, ok=out is not None and c["msg"].encode() in out, peak=round(_LAST_PEAK[0], 3),
                         coh=st.get("coherence") if out is not None else None,
                         start=st.get("frame_start") if out is not None else None,
                         dt=round(time.perf_counter() - t0, 3)))
    return dict(name=c["name"], rows=rows)


def summarize(caps, corp, tol, trials):
    lines, verdict, summary = [], True, []
    lines.append("# Acquisition grid sweep\n")
    lines.append(f"Trials per cell {trials}; reverb DRR {DRR_DB:g} dB; shift tolerance {tol:g} dB.\n")
    for sim in SIMS:
        cfg = cfg_for(sim["n_fft"], sim["cp"], sim["band"])
        steps = STEPS[(sim["n_fft"], sim["cp"])]
        ps = prod_step(sim, cfg)
        gate = (ofdm_modem._COH_GATE if sim["kind"] == "probe"
                else ofdm_modem._RL_GATE_WIDE if sim.get("rl", {}).get("acq") == "wide" else ofdm_modem._RL_GATE)
        snrs = sim["snrs"]
        dsnr = snrs[1] - snrs[0]
        lines.append(f"\n## {sim['name']}: {sim['speed']}, {sim['kind']}, n_fft {sim['n_fft']} cp {sim['cp']}, "
                     f"CP {cfg['cp_len']} samples, band {sim['band'][0]:g}-{sim['band'][1]:g} Hz, "
                     f"production step {ps}, gate {gate}\n")
        hdr = "| RT60 s | step | cost | " + " | ".join(f"{s:+d} dB" for s in snrs) + " | shift dB | peak@top |"
        lines.append(hdr)
        lines.append("|" + "---|" * (hdr.count("|") - 1))
        dt_ms = {}
        for rt in RT60S:
            sel = [c for c in caps if c["sim"] == sim["name"] and c["rt60"] == rt]
            if not sel:
                continue
            rate, peak = {}, {}
            for st in steps:
                for s in snrs:
                    v = [r["ok"] for c in sel if c["snr"] == s for r in c["rows"] if r["step"] == st]
                    rate[(st, s)] = sum(v) / max(1, len(v))
                pk = [r["peak"] for c in sel if c["snr"] == snrs[-1] for r in c["rows"] if r["step"] == st]
                peak[st] = float(np.median(pk)) if pk else 0.0
            fine = steps[0]
            shift = {st: dsnr * sum(rate[(fine, s)] - rate[(st, s)] for s in snrs) for st in steps}
            for st in steps:
                mark = " **prod**" if st == ps else ""
                dts = [r["dt"] for c in sel for r in c["rows"] if r["step"] == st and r["ok"]]
                dt_ms[st] = dt_ms.get(st, []) + dts
                lines.append(f"| {rt:g} | {st}{mark} | {ps / st:.2f}x | "
                             + " | ".join(f"{rate[(st, s)]:.2f}" for s in snrs)
                             + f" | {shift[st]:+.1f} | {peak[st]:.2f} |")
            prod_ok = shift.get(ps, 0.0) <= tol
            verdict &= prod_ok
            head = max([st for st in steps if all(shift[t] <= tol for t in steps if t <= st)], default=fine)
            summary.append(dict(sim=sim["name"], rt60=rt, prod_step=ps, prod_shift_db=round(shift.get(ps, 0.0), 2),
                                prod_ok=prod_ok, coarsest_ok_step=head,
                                shift_db={str(k): round(v, 2) for k, v in shift.items()},
                                peak_top={str(k): round(v, 3) for k, v in peak.items()}))
        lines.append("\nMedian Python decode time of a successful capture, ms, by step: " + ", ".join(
            f"{st} {1000 * float(np.median(v)):.0f}" for st, v in dt_ms.items() if v)
            + ".  The scan shrinks with the step; the fine search over +-step at stride 4 grows with it.")
    if corp:
        steps = STEPS[(4096, 0.375)]
        ps = prod_step(dict(kind="rl", rl=dict(acq="wide")), cfg_for(4096, 0.375, (400.0, 9000.0)))
        lines.append(f"\n## Corpus: laptop RobustLink, 4096/0.375, acq wide, production step {ps}\n")
        lines.append("| capture | " + " | ".join(str(s) for s in steps) + " |")
        lines.append("|" + "---|" * (len(steps) + 1))
        for c in corp:
            lines.append(f"| {c['name']} | " + " | ".join(
                (f"ok {r['coh']:.2f}" if r["ok"] else "--") for r in c["rows"]) + " |")
        tot = {st: sum(1 for c in corp for r in c["rows"] if r["step"] == st and r["ok"]) for st in steps}
        lines.append("| **decoded** | " + " | ".join(f"{tot[s]}/{len(corp)}" for s in steps) + " |")
        lost = [c["name"] for c in corp
                if next(r for r in c["rows"] if r["step"] == steps[0])["ok"]
                and not next(r for r in c["rows"] if r["step"] == ps)["ok"]]
        verdict &= not lost
        summary.append(dict(sim="corpus", decoded={str(k): v for k, v in tot.items()}, n=len(corp),
                            lost_at_prod=lost))
    lines.append("\n## Verdict\n")
    for s in summary:
        if s["sim"] == "corpus":
            lines.append(f"- corpus: production step loses {len(s['lost_at_prod'])} of the captures the finest "
                         f"step decodes; decoded per step {s['decoded']}")
        else:
            lines.append(f"- {s['sim']} RT60 {s['rt60']:g} s: production step {s['prod_step']} shift "
                         f"{s['prod_shift_db']:+.1f} dB {'ok' if s['prod_ok'] else 'OVER'}; coarsest step within "
                         f"tolerance {s['coarsest_ok_step']}")
    lines.append(f"\n**{'PASS' if verdict else 'FAIL'}**\n")
    return verdict, "\n".join(lines), summary


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("-j", "--jobs", type=int, default=min(40, max(1, (os.cpu_count() or 2) // 2)))
    ap.add_argument("--trials", type=int, default=12)
    ap.add_argument("--tol", type=float, default=1.0, help="allowed success-curve shift in dB")
    ap.add_argument("--quick", action="store_true", help="3 trials, RT60 0 and 0.25 only, no corpus")
    ap.add_argument("--no-corpus", action="store_true")
    a = ap.parse_args()
    global RT60S
    if a.quick:
        a.trials, RT60S = 3, (0.0, 0.25)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    tasks = [(si, rt, s, t) for si, sim in enumerate(SIMS) for rt in RT60S for s in sim["snrs"]
             for t in range(a.trials)]
    files = [] if (a.quick or a.no_corpus) else corpus_files()
    print(f"{len(tasks)} synthetic captures x 7 steps each, {len(files)} corpus captures, {a.jobs} jobs", flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=a.jobs) as ex:
        caps = list(ex.map(one_capture, tasks, chunksize=2))
        print(f"synthetic done in {time.time() - t0:.0f} s", flush=True)
        corp = list(ex.map(one_corpus, files))
    print(f"all done in {time.time() - t0:.0f} s", flush=True)
    ok, md, summary = summarize(caps, corp, a.tol, a.trials)
    (out / "sweep.json").write_text(json.dumps(dict(summary=summary, captures=caps, corpus=corp), indent=1))
    (out / "sweep.md").write_text(md)
    print(md)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
