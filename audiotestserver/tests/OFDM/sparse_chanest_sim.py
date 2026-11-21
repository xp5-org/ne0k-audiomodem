#!/usr/bin/env python3
"""sparse_chanest_sim.py -- LS vs MP/OMP channel estimation on the modem's own frame layout.

Offline prototype harness for sparse_chanest.py.  Same geometry as ofdm_modem
(build_config: n_fft 1024, CP 0.25, pilots every 8, SYNC every 32 data symbols,
FFT window at the end of the CP) on two bands:

    audio  400-4000 Hz  (modemgui default)  77 carriers, 10 pilots
    ham    200-2700 Hz  (ham tests)         53 carriers,  7 pilots

Frame: [pre][CE][SYNC][32 data][SYNC][32 data][SYNC][32 data] -- 100 symbols,
2.7 s.  `pre` stands in for the SC preamble (random, so the CE takes real ISI).
Data are 16-QAM on every data carrier; pilots are ofdm_modem's PILOT_SYM.
No W-OFDM taper (the receiver window sits after it either way).

The signal is simulated as its ANALYTIC (positive-frequency) version, which is
exact for a real channel acting on a real passband signal and lets a path carry a
time-varying delay -- true frequency-proportional Doppler, not a phase rotation.
Every path is a fractional delay read off a 4x upsampled copy.  A sample-clock
offset (default 30 ppm, "an unremarkable pair of sound cards") warps the whole
received signal.  The reference "true" H per symbol is the noiseless received
symbol divided by what was sent (so ISI/ICI count as channel error for everyone).

Receivers (all share the same received samples):

  ls_hold     today's demodulator: H = mean(CE, SYNC1), later SYNCs overwrite,
              pilot phase intercept + slope per data symbol (_estimate_cpe_ramp).
  omp_hold    as ls, but each full-band reference is replaced by its OMP fit
              (noise-threshold stop, LS fallback when the fit says "dense").
  mp1_hold    as omp_hold with MP1.
  omp_track   OMP support from the reference, tap gains refit per data symbol
              from the pilots (sparse_chanest.track_taps), on top of the ramp.
  pilot_spl   the paper's baseline: per-symbol cubic spline through the pilots.
  pilot_omp   the paper's scheme as written: per-symbol OMP on the pilots alone,
              N_c from the reference (99 % energy), delays < N / pilot_spacing.
  pilot_nomp  pilot_omp with continuous (refined) delays.
  nomp_hold / nomp_track   omp_* with continuous delays.
  auto        nomp_hold, switching a data symbol to pilot_nomp when the held channel
              misses the pilots by more than AUTO_EXCESS x the noise and more than
              AUTO_FLOOR of the channel power, and the reference fit is sparse (no LS
              fallback, taps <= pilots / 2).  The selectable-estimator rule under test.

Metrics over data carriers of data symbols: H NMSE (dB); bits per data carrier,
mean over carriers of log2(1 + SINR_k) with SINR_k from that carrier's EVM (what
the bit loader can use: a deep null the loader switches off costs little here,
where a mean EVM lets it dominate); 16-QAM BER; and for the sparse fits the
tap count and how often the LS fallback fired.

    python3 sparse_chanest_sim.py                       # full matrix, all CPUs
    python3 sparse_chanest_sim.py --channels hf_poor --snr 20 --seeds 4
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import zlib
from multiprocessing import Pool

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.signal import fftconvolve, resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))      # rs255_c, needed by ofdm_modem
sys.path.insert(0, HERE)
import ofdm_modem as om          # noqa: E402
import sparse_chanest as sc      # noqa: E402

FS = 48000
UP = 4
BANDS = {"audio": (400.0, 4000.0), "ham": (200.0, 2700.0)}
N_BLOCKS = 3
PILOT = complex(om.AdaptiveDemodulator.PILOT_SYM)
QAM16_PTS, QAM16_BITS = om._MOD_TABLES[4]

AUTO_EXCESS = 4.0     # auto: pilot miss / noise power that means "the channel moved" ...
AUTO_FLOOR = 10 ** (-15 / 10)   # ... and pilot miss / channel power over a pilot-only fit's floor

SCHEMES = ("ls_hold", "mp1_hold", "omp_hold", "nomp_hold", "omp_track", "nomp_track",
           "pilot_spl", "pilot_omp", "pilot_nomp", "auto")


# --------------------------------------------------------------------------- geometry / tx

def geometry(band: str, n_fft: int = 1024, cp_ratio: float = 0.25) -> dict:
    lo, hi = BANDS[band]
    c = om.build_config(n_fft=n_fft, cp_ratio=cp_ratio, freq_lo=lo, freq_hi=hi, sample_rate=FS)
    n_occ = c["n_occupied"]
    pil = np.arange(0, n_occ, c["pilot_spacing"])
    return dict(N=n_fft, CP=c["cp_len"], bin_lo=c["bin_lo"], n_occ=n_occ, P=c["sync_period"],
                spacing=c["pilot_spacing"], pil=pil,
                dat=np.setdiff1d(np.arange(n_occ), pil), bins=c["bin_lo"] + np.arange(n_occ))


def build_tx(g: dict, rng) -> dict:
    n_occ, N, CP = g["n_occ"], g["N"], g["CP"]
    known = rng.choice([-1.0, 1.0], n_occ).astype(complex)
    kinds = ["pre", "ce"]
    for _ in range(N_BLOCKS):
        kinds += ["sync"] + ["data"] * g["P"]
    X = np.zeros((len(kinds), n_occ), complex)
    dbits = []
    for s, k in enumerate(kinds):
        if k == "pre":
            X[s] = np.exp(1j * (np.pi / 4 + np.pi / 2 * rng.integers(0, 4, n_occ)))
        elif k in ("ce", "sync"):
            X[s] = known
        else:
            idx = rng.integers(0, 16, len(g["dat"]))
            X[s, g["dat"]] = QAM16_PTS[idx]
            X[s, g["pil"]] = PILOT
            dbits.append(idx)
    sym = N + CP
    x = np.zeros(len(kinds) * sym, complex)
    for s in range(len(kinds)):
        full = np.zeros(N, complex)
        full[g["bin_lo"]:g["bin_lo"] + n_occ] = X[s]
        td = np.fft.ifft(full) * math.sqrt(N)
        x[s * sym:(s + 1) * sym] = np.concatenate([td[-CP:], td])
    return dict(x=x, X=X, kinds=kinds, known=known, dbits=dbits, sym=sym)


# --------------------------------------------------------------------------- channels

def _fading(T: float, spread_hz: float, rng, t: np.ndarray) -> np.ndarray:
    """Unit-power Rayleigh gain with a Gaussian Doppler spectrum, 2 sigma = spread (ITU-R F.1487)."""
    fs_f = max(50.0, 20.0 * spread_hz)
    n = int(math.ceil((T + 1.0) * fs_f))
    w = rng.standard_normal(n) + 1j * rng.standard_normal(n)
    f = np.fft.fftfreq(n, 1.0 / fs_f)
    s = spread_hz / 2.0
    gsh = np.fft.ifft(np.fft.fft(w) * np.exp(-f ** 2 / (4 * s * s)))
    gsh /= math.sqrt(np.mean(np.abs(gsh) ** 2))
    tt = np.arange(n) / fs_f
    return np.interp(t, tt, gsh.real) + 1j * np.interp(t, tt, gsh.imag)


def _early(rng, n_refl: int = 7, span_ms: float = 5.0):
    d = np.sort(rng.uniform(0.4e-3, span_ms * 1e-3, n_refl))
    a = 0.6 * np.exp(-d / 3e-3) * rng.uniform(0.5, 1.0, n_refl) * rng.choice([-1, 1], n_refl)
    return [(0.2e-3, 1.0)] + list(zip(d, a))


def make_channel(name: str, rng, t: np.ndarray):
    """-> (paths [(tau(t) seconds array, gain(t) array)], tail IR or None)."""
    T = float(t[-1])
    one = np.ones_like(t)
    paths, tail = [], None
    if name == "awgn":
        paths = [(0.2e-3 * one, one)]
    elif name in ("room_early", "room_tail", "room_moving"):
        paths = [(d * one, a * one) for d, a in _early(rng)]
        if name == "room_tail":
            rt60, tail_db = 0.30, 10.0
            n = np.arange(int(5e-3 * FS), int(0.40 * FS))
            h = rng.standard_normal(len(n)) * np.exp(-6.9 * (n / FS) / rt60)
            e_early = sum(float(a[0]) ** 2 for _, a in paths)
            h *= math.sqrt(e_early * 10 ** (-tail_db / 10) / np.sum(h ** 2))
            tail = np.zeros(n[-1] + 1)
            tail[n] = h
        if name == "room_moving":
            # someone swaying 0.1 m at 0.8 Hz: echo delay +-0.58 ms, Doppler up to ~3 Hz per kHz
            ph = rng.uniform(0, 2 * np.pi)
            tau = 2.5e-3 + (2 * 0.1 / 343.0) * np.sin(2 * np.pi * 0.8 * t + ph)
            paths.append((tau, 0.5 * one))
    elif name.startswith("hf_"):
        d2, spread = {"hf_moderate": (1.0e-3, 0.5), "hf_poor": (2.0e-3, 1.0),
                      "hf_flutter": (2.0e-3, 10.0)}[name]
        for d in (0.3e-3, 0.3e-3 + d2):
            paths.append((d * one, math.sqrt(0.5) * _fading(T, spread, rng, t)))
    else:
        raise ValueError(name)
    # unit mean energy
    e = np.mean(sum(np.abs(gn) ** 2 for _, gn in paths)) + (0 if tail is None else np.sum(tail ** 2))
    paths = [(tau, gn / math.sqrt(e)) for tau, gn in paths]
    if tail is not None:
        tail = tail / math.sqrt(e)
    return paths, tail


def _frac_read(xu: np.ndarray, pos: np.ndarray) -> np.ndarray:
    pos = np.clip(pos, 0, len(xu) - 1)
    return np.interp(pos, np.arange(len(xu)), xu.real) + 1j * np.interp(pos, np.arange(len(xu)), xu.imag)


def apply_channel(x: np.ndarray, paths, tail, ppm: float) -> np.ndarray:
    t = np.arange(len(x)) / FS
    xu = resample_poly(x, UP, 1)
    y = np.zeros(len(x), complex)
    for tau, gn in paths:
        y += gn * _frac_read(xu, (t - tau) * FS * UP)
    if tail is not None:
        y += fftconvolve(x, tail)[:len(x)]
    if ppm:
        yu = resample_poly(y, UP, 1)
        y = _frac_read(yu, t * (1.0 + ppm * 1e-6) * FS * UP)
    return y


# --------------------------------------------------------------------------- receivers

def _fd(y: np.ndarray, g: dict, sym: int, n_sym: int) -> np.ndarray:
    N, CP = g["N"], g["CP"]
    out = np.zeros((n_sym, g["n_occ"]), complex)
    for s in range(n_sym):
        w = y[s * sym + CP: s * sym + CP + N]
        out[s] = np.fft.fft(w)[g["bins"]] / math.sqrt(N)
    return out


def _ramp(Yrow: np.ndarray, H: np.ndarray, g: dict) -> np.ndarray:
    """ofdm_modem._estimate_cpe_ramp on one symbol -> e^{j(a + b i)} per occupied index."""
    N = g["N"]
    sym_fd = np.zeros(N // 2 + 1, complex)
    sym_fd[g["bins"]] = Yrow * math.sqrt(N)
    a, b = om._estimate_cpe_ramp(sym_fd, N, g["bin_lo"], list(g["pil"]), H, PILOT)
    return np.exp(1j * (a + b * np.arange(g["n_occ"])))


class Rx:
    """Walks the frame like _demod_frame.  Scheme names: <fit>_<mode> or pilot_<fit>.

    fit  ls | omp | mp1 | nomp (OMP with continuous, refined delays)
    mode hold  -- reference held until the next SYNC, pilot ramp per symbol (today's)
         track -- reference's support held, tap gains refit from pilots per symbol
    pilot_spl / pilot_omp / pilot_nomp -- per-symbol fit from the pilots alone (paper)
    """

    def __init__(self, scheme: str, g: dict, rho: float | None = None, step: float = 0.5):
        self.s, self.g, self.rho, self.step = scheme, g, rho, step
        self.taps, self.dense = [], 0
        self.refs = 0
        self.nc = len(g["pil"]) // 2
        self.switched = 0
        self.data_n = 0
        if scheme == "auto":
            self.fit, self.mode = "nomp", "auto"
        elif scheme.startswith("pilot_"):
            self.fit, self.mode = scheme.split("_", 1)[1], "pilot"
        else:
            self.fit, self.mode = scheme.split("_", 1)

    def _sparse(self, h, sigma2):
        g = self.g
        method = "mp1" if self.fit == "mp1" else "omp"
        H, sp = sc.estimate(h, g["bins"], g["N"], method=method, max_delay=g["N"] / 2,
                            step=self.step, sigma2=sigma2, refine=(self.fit == "nomp"))
        self.refs += 1
        if sp is not None:
            self.taps.append(len(sp.taus))
            self.dense += int(sp.dense)
        return H, sp

    def run(self, Y: np.ndarray, kinds, known) -> np.ndarray:
        g = self.g
        bins, N, p = g["bins"], g["N"], g["pil"]
        H = sp = f = sigma2 = None
        rho = 0.01 if self.rho is None else self.rho
        out = []
        ce = kinds.index("ce")
        h_ce = Y[ce] / known
        first_sync = True
        for s in range(ce + 1, len(kinds)):
            k = kinds[s]
            if k == "sync":
                h = Y[s] / known
                if first_sync:
                    sigma2 = max(sc.noise_from_pair(h_ce, h), 1e-12)
                    h_ref, s2 = 0.5 * (h_ce + h), sigma2 / 2
                    first_sync = False
                else:
                    h_ref, s2 = h, sigma2
                if self.fit in ("ls", "spl"):
                    H, sp = h_ref, None
                else:
                    pil_fit = self.fit if self.mode != "pilot" else ("nomp" if self.fit == "nomp" else "omp")
                    self_fit, self.fit = self.fit, pil_fit
                    H, sp = self._sparse(h_ref, s2)
                    self.fit = self_fit
                    f = None if (sp is None or sp.dense) else sp.gains.copy()
                    # Tracking refits |support| gains from len(p) pilots each symbol: only
                    # well-posed with at most half as many taps as pilots.  Else: hold.
                    if self.mode == "track" and f is not None and len(f) > len(p) // 2:
                        f = None
                    if self.mode in ("pilot", "auto"):
                        self.nc = (len(sc.energy_support(sp).taus) if f is not None else len(p) // 2)
                continue
            if k != "data":
                continue
            if self.mode == "pilot":
                hp = Y[s, p] / PILOT
                if self.fit == "spl":
                    ii = np.arange(g["n_occ"])
                    out.append(CubicSpline(p, hp.real)(ii) + 1j * CubicSpline(p, hp.imag)(ii))
                    continue
                taus = sc.delays(N / g["spacing"], self.step)
                nc = max(1, min(self.nc, len(p) // 2))
                q = sc.pursuit(hp, bins[p], N, taus, method="omp", n_taps=nc, max_frac=1.0,
                               refine=(self.fit == "nomp"))
                out.append(q.response(bins, N))
                continue
            corr = _ramp(Y[s], H, g)
            if self.mode == "auto":
                # Hold the full-band NOMP fit while the pilots agree with it.  Once the
                # held channel misses the pilots by more than the noise explains
                # (AUTO_EXCESS x sigma2) AND by more than a pilot-only fit's own error
                # floor (AUTO_FLOOR relative, ~-15 dB: 7-10 pilots, few taps), the
                # channel has moved since the SYNC: refit this symbol from the pilots.
                self.data_n += 1
                hp = Y[s, p] / PILOT
                hc = (H * corr)[p]
                pw = float(np.mean(np.abs(hc) ** 2)) or 1e-12
                miss = float(np.mean(np.abs(hp - hc) ** 2))
                # ... and only when the reference fit is sparse (not the LS fallback) with at
                # most half as many taps as pilots: a dense room cannot be refit from pilots.
                if (f is not None and self.nc <= len(p) // 2
                        and miss > max(AUTO_EXCESS * sigma2, AUTO_FLOOR * pw)):
                    self.switched += 1
                    q = sc.pursuit(hp, bins[p], N, sc.delays(N / g["spacing"], self.step),
                                   method="omp", n_taps=max(1, self.nc), max_frac=1.0, refine=True)
                    out.append(q.response(bins, N))
                    continue
            if self.mode == "track" and f is not None:
                hp = Y[s, p] / PILOT / corr[p]
                A = sc.atoms(bins[p], sp.taus, N)
                if self.rho is None:
                    # innovation excess over noise = how far the taps moved: rho ~ excess / tap energy
                    exc = float(np.mean(np.abs(hp - A @ f) ** 2)) - sigma2 - sp.resid
                    inst = min(1.0, max(1e-4, exc / max(float(np.sum(np.abs(f) ** 2)), 1e-12)))
                    rho = 0.7 * rho + 0.3 * inst
                f = sc.track_taps(hp, bins[p], N, sp.taus, f, sigma2, rho=rho)
                H = sc.atoms(bins, sp.taus, N) @ f
            out.append(H * corr)
        return np.array(out)


# --------------------------------------------------------------------------- one trial

def trial(args) -> dict:
    band, chan, snr_db, seed, ppm, rho = args
    rng = np.random.default_rng([seed, zlib.crc32(chan.encode()) % 10007, int(snr_db * 10)])
    g = geometry(band)
    tx = build_tx(g, rng)
    pad = np.zeros(int(0.45 * FS), complex)
    x = np.concatenate([tx["x"], pad])
    t = np.arange(len(x)) / FS
    paths, tail = make_channel(chan, rng, t)
    y0 = apply_channel(x, paths, tail, ppm)
    sig2 = 10 ** (-snr_db / 10)        # per-bin noise variance (bin domain = fft / sqrt(N))
    y = y0 + math.sqrt(sig2 / 2) * (rng.standard_normal(len(y0)) + 1j * rng.standard_normal(len(y0)))
    n_sym = len(tx["kinds"])
    Y0 = _fd(y0, g, tx["sym"], n_sym)
    Y = _fd(y, g, tx["sym"], n_sym)
    data_rows = [i for i, k in enumerate(tx["kinds"]) if k == "data"]
    Htrue = Y0[data_rows][:, g["dat"]] / tx["X"][data_rows][:, g["dat"]]
    Xd = tx["X"][data_rows][:, g["dat"]]
    Yd = Y[data_rows][:, g["dat"]]
    bits_tx = np.concatenate([QAM16_BITS[i] for i in tx["dbits"]])
    res = {}
    for scheme in SCHEMES:
        rx = Rx(scheme, g, rho=rho)
        He = rx.run(Y, tx["kinds"], tx["known"])[:, g["dat"]]
        nmse = float(np.sum(np.abs(He - Htrue) ** 2) / np.sum(np.abs(Htrue) ** 2))
        eq = Yd / np.where(np.abs(He) > 1e-9, He, 1.0)
        err_k = np.mean(np.abs(eq - Xd) ** 2, axis=0) / np.mean(np.abs(Xd) ** 2)
        evm = float(np.mean(err_k))
        # what the bit loader can use: Shannon bits per data carrier from per-carrier SINR
        cap = float(np.mean(np.log2(1.0 + 1.0 / np.maximum(err_k, 1e-12))))
        dec = np.argmin(np.abs(eq.reshape(-1, 1) - QAM16_PTS[None, :]) ** 2, axis=1)
        ber = float(np.mean(QAM16_BITS[dec].reshape(-1) != bits_tx.reshape(-1)))
        res[scheme] = dict(nmse=nmse, evm=evm, cap=cap, ber=ber,
                           switched=(rx.switched / rx.data_n) if rx.data_n else None,
                           taps=float(np.mean(rx.taps)) if rx.taps else None,
                           dense=(rx.dense / rx.refs) if rx.refs else None)
    return dict(band=band, chan=chan, snr=snr_db, seed=seed, res=res)


# --------------------------------------------------------------------------- main

DEFAULT_MATRIX = [("audio", c) for c in ("awgn", "room_early", "room_tail", "room_moving")] + \
                 [("ham", c) for c in ("hf_moderate", "hf_poor", "hf_flutter")] + \
                 [("ham", c) for c in ("room_early", "room_moving")]


def _db(v):
    return 10 * math.log10(max(v, 1e-30))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--channels", nargs="*", help="limit to these channel names")
    ap.add_argument("--bands", nargs="*", help="limit to these bands")
    ap.add_argument("--snr", nargs="*", type=float, default=[10, 15, 20, 25, 30])
    ap.add_argument("--seeds", type=int, default=12)
    ap.add_argument("--ppm", type=float, default=30.0)
    ap.add_argument("--rho", type=float, default=None,
                    help="track: fixed per-symbol tap mobility (default: adaptive from the pilot innovation)")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--json", help="write raw per-trial results here")
    a = ap.parse_args()
    matrix = [(b, c) for b, c in DEFAULT_MATRIX
              if (not a.channels or c in a.channels) and (not a.bands or b in a.bands)]
    jobs = [(b, c, s, k, a.ppm, a.rho) for b, c in matrix for s in a.snr for k in range(a.seeds)]
    with Pool(a.jobs) as pool:
        rows = pool.map(trial, jobs, chunksize=1)
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(rows, fh)
    print(f"# ppm {a.ppm}  rho {a.rho}  seeds {a.seeds}  16-QAM data; "
          f"H NMSE dB / bits per data carrier / 16-QAM BER  (taps, LS-fallback %)")
    for b, c in matrix:
        print(f"\n## {b} / {c}")
        print(f"{'SNR':>4} " + " ".join(f"{s:>19}" for s in SCHEMES))
        for s in a.snr:
            cell = [r for r in rows if r["band"] == b and r["chan"] == c and r["snr"] == s]
            parts = []
            for sch in SCHEMES:
                v = [r["res"][sch] for r in cell]
                nm = _db(np.mean([x["nmse"] for x in v]))
                si = np.mean([x["cap"] for x in v])
                be = np.mean([x["ber"] for x in v])
                parts.append(f"{nm:5.1f}/{si:4.2f}/{be:.0e}")
            print(f"{s:4.0f} " + " ".join(f"{p:>19}" for p in parts))
        tp = []
        for sch in ("mp1_hold", "omp_hold", "nomp_hold"):
            v = [r["res"][sch] for r in rows if r["band"] == b and r["chan"] == c]
            taps = [x["taps"] for x in v if x["taps"] is not None]
            dn = [x["dense"] for x in v if x["dense"] is not None]
            tp.append(f"{sch}: {np.mean(taps):.1f} taps, fallback {100 * np.mean(dn):.0f}%")
        sw = [r["res"]["auto"]["switched"] for r in rows if r["band"] == b and r["chan"] == c]
        tp.append(f"auto per-symbol pilot fit on {100 * np.mean(sw):.0f}% of data symbols")
        print("     " + "; ".join(tp))


if __name__ == "__main__":
    main()
