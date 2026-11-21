"""sparse_chanest.py -- sparse (matching-pursuit) channel estimation, offline prototype.

PROTOTYPE: numpy only, not wired into ofdm_modem / libofdm.  sparse_chanest_sim.py
compares it with the estimator the demodulator uses today.

Source: Kang & Iltis, "Matching pursuits channel estimation for an underwater
acoustic OFDM modem", ICASSP 2008 (../../../../kang_iltis_ofdm_ICASSP_08.pdf, the
copy beside the container's testlists).  Their receiver writes the pilots' time-domain
part as r = T f + n (eq. 7-8) and runs MP / OMP over the tap vector f.  Here the
same model is written in the FREQUENCY domain, which is equivalent and fits a
passband (real) modem whose occupied bins are a slice of the FFT rather than all
of it:

    h_ls[k] = Y[k] / X[k] = sum_l f_l exp(-j 2 pi k tau_l / N) + noise,   k in K

K is the set of observed bins (absolute FFT index: every occupied bin on a CE or
SYNC symbol, the pilot bins on a data symbol).  The dictionary column for delay
tau is a_tau[k] = exp(-j 2 pi k tau / N).  The delay grid is FRACTIONAL (step <
1 sample): the band is ~3.6 kHz of a 48 kHz rate, so the delay resolution is ~13
samples and true echoes almost never sit on an integer sample.  All columns have
the same norm |K| (constant-modulus known symbols), which is the paper's "e"
pre-normalisation (Table 1).

Estimators (each returns the frequency response on `bins_out`):

  ls          H = Y / X, per bin.  Today's estimator.
  mp1         MP, a column may be picked again (paper Table 1, "MP1").
  mp2         MP, each column once ("MP2").  The paper's worst; kept for parity.
  omp         orthogonal MP: least squares on the chosen support every step
              (eq. 12).  The paper's best.

Stopping, where the paper assumes a known N_c:
  - `n_taps` fixed, as in the paper's simulations, or
  - automatic: stop when the next tap's energy estimate |a^H r|^2 / |K| is under
    `gamma * sigma2` (gamma ~ 2 ln L, the universal threshold), sigma2 the
    per-bin noise variance (see noise_from_pair).
  - cap at `max_frac * |K|` taps.  Hitting the cap means the channel is NOT
    sparse at this bandwidth (a dense room tail): `dense=True` comes back and
    the caller falls back to LS.  That flag is the "selectable estimator"
    switch: sparse where it fits, LS where it does not.

Tracking between SYNCs (`track_taps`): the support found on the full-band
reference is held and only the tap GAINS are refit per data symbol from the
pilots, pulled toward the previous symbol's gains (a random-walk prior, i.e. a
one-step Kalman without covariance propagation).  With 7-10 pilots per symbol a
fresh per-symbol OMP (the paper's scheme, which has 66 pilots) can fit only a
few taps and aliases at N / pilot_spacing samples of delay; holding the support
from the full-band symbol is what makes per-symbol tracking possible here.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


# --------------------------------------------------------------------------- dictionary

def delays(max_delay: float, step: float = 0.5, min_delay: float = 0.0) -> np.ndarray:
    """Delay grid in samples, [min_delay, max_delay) every `step`."""
    return np.arange(min_delay, max_delay, step, dtype=float)


def atoms(bins: np.ndarray, taus: np.ndarray, n_fft: int) -> np.ndarray:
    """|bins| x |taus| dictionary, a[k, l] = exp(-j 2 pi bins[k] taus[l] / N)."""
    return np.exp(-2j * np.pi * np.outer(np.asarray(bins, float), taus) / n_fft)


# --------------------------------------------------------------------------- pursuit

@dataclass
class Sparse:
    taus: np.ndarray                 # chosen delays, samples
    gains: np.ndarray                # complex tap gains f
    resid: float                     # residual power per bin
    dense: bool = False              # hit the tap cap: not sparse here, use LS
    iters: int = 0
    order: list = field(default_factory=list)   # dictionary indices in pick order

    def response(self, bins, n_fft) -> np.ndarray:
        if len(self.taus) == 0:
            return np.zeros(len(bins), complex)
        return atoms(bins, self.taus, n_fft) @ self.gains


def _threshold(sigma2: float | None, gamma: float | None, L: int) -> float:
    if sigma2 is None:
        return 0.0
    g = 2.0 * math.log(max(L, 2)) if gamma is None else gamma
    return g * sigma2


def _refine_tau(r: np.ndarray, bins: np.ndarray, n_fft: int, tau: float, half: float,
                iters: int = 4) -> float:
    """Move one delay off the grid: maximise |a(tau)^H r|^2 by successive parabolic
    steps (a derivative-free stand-in for NOMP's Newton step)."""
    b = np.asarray(bins, float)

    def J(t):
        return abs(np.vdot(np.exp(-2j * np.pi * b * t / n_fft), r)) ** 2

    d = half
    for _ in range(iters):
        jm, j0, jp = J(tau - d), J(tau), J(tau + d)
        den = jm - 2.0 * j0 + jp
        if den >= 0.0:
            break
        tau += float(np.clip(0.5 * d * (jm - jp) / den, -d, d))
        d *= 0.5
    return tau


def _omp_refined(h, bins, n_fft, taus, want, thr, cap, n_taps, cycles: int = 1):
    """OMP whose chosen delays are continuous ("Newtonized"): each new tap is refined
    off the grid, then every tap is re-refined against the others (one cyclic pass,
    NOMP's step) and the gains are refit by least squares."""
    A = atoms(bins, taus, n_fft)
    K, L = A.shape
    half = (taus[1] - taus[0]) / 2 if L > 1 else 0.25
    r = h.copy()
    sel: list[int] = []
    tt: list[float] = []
    f = np.zeros(0, complex)
    stopped = False
    while len(tt) < want:
        c = A.conj().T @ r / K
        mag = np.abs(c) ** 2
        if sel:
            mag[sel] = -1.0
        q = int(np.argmax(mag))
        if n_taps is None and mag[q] < thr / K:
            stopped = True
            break
        sel.append(q)
        tt.append(_refine_tau(r, bins, n_fft, float(taus[q]), half))
        for _ in range(cycles):
            Am = atoms(bins, np.array(tt), n_fft)
            f, *_ = np.linalg.lstsq(Am, h, rcond=None)
            for i in range(len(tt)):
                ri = h - Am @ f + Am[:, i] * f[i]
                tt[i] = _refine_tau(ri, bins, n_fft, tt[i], half)
                Am[:, i] = np.exp(-2j * np.pi * np.asarray(bins, float) * tt[i] / n_fft)
        Am = atoms(bins, np.array(tt), n_fft)
        f, *_ = np.linalg.lstsq(Am, h, rcond=None)
        r = h - Am @ f
    resid = float(np.mean(np.abs(r) ** 2))
    dense = n_taps is None and not stopped and len(tt) >= cap
    return Sparse(taus=np.array(tt), gains=np.asarray(f, complex), resid=resid, dense=dense,
                  iters=len(tt), order=sel)


def pursuit(h: np.ndarray, bins: np.ndarray, n_fft: int, taus: np.ndarray, *,
            method: str = "omp", n_taps: int | None = None, sigma2: float | None = None,
            gamma: float | None = None, max_frac: float = 0.5, beta: float = 1.5,
            refine: bool = False) -> Sparse:
    """Sparse fit of h (LS observations on `bins`) over the delay grid `taus`.

    method: "omp" | "mp1" | "mp2".  n_taps: fixed N_c (paper); else automatic
    stop on sigma2 (needs sigma2).  MP1 runs up to beta * N_c iterations (paper).
    refine (omp only): continuous delays, see _omp_refined.
    """
    h = np.asarray(h, complex)
    A = atoms(bins, taus, n_fft)
    K, L = A.shape
    cap = max(1, int(max_frac * K))
    want = cap if n_taps is None else min(int(n_taps), cap)
    thr = _threshold(sigma2, gamma, L)
    if refine and method == "omp":
        return _omp_refined(h, bins, n_fft, taus, want, thr, cap, n_taps)
    r = h.copy()
    f = np.zeros(L, complex)
    sel: list[int] = []
    it = 0
    max_it = int(math.ceil(beta * want)) if method == "mp1" else want
    stopped_by_noise = False
    while it < max_it:
        c = A.conj().T @ r / K                       # = (w_k)_l of Table 1
        mag = np.abs(c) ** 2
        if method == "mp2" or method == "omp":
            if sel:
                mag[sel] = -1.0
        q = int(np.argmax(mag))
        # c[q] estimates a tap gain with noise variance sigma2 / K: stop once the
        # best remaining candidate is indistinguishable from noise.
        if n_taps is None and mag[q] < thr / K:
            stopped_by_noise = True
            break
        it += 1
        if method == "omp":
            sel.append(q)
            As = A[:, sel]
            fs, *_ = np.linalg.lstsq(As, h, rcond=None)
            r = h - As @ fs
            f[:] = 0
            f[sel] = fs
        else:
            f[q] += c[q]
            r = r - A[:, q] * c[q]
            if q not in sel:
                sel.append(q)
            if method == "mp1" and len(sel) >= want:
                break
    nz = np.flatnonzero(f)
    resid = float(np.mean(np.abs(r) ** 2))
    dense = (n_taps is None and not stopped_by_noise and len(nz) >= cap)
    return Sparse(taus=taus[nz], gains=f[nz], resid=resid, dense=dense, iters=it, order=sel)


def energy_support(sp: Sparse, frac: float = 0.99) -> Sparse:
    """Keep the strongest taps holding `frac` of the energy (the paper's N_c rule, sec. 4.3)."""
    if len(sp.gains) == 0:
        return sp
    e = np.abs(sp.gains) ** 2
    o = np.argsort(e)[::-1]
    keep = o[: int(np.searchsorted(np.cumsum(e[o]) / e.sum(), frac) + 1)]
    keep = np.sort(keep)
    return Sparse(taus=sp.taus[keep], gains=sp.gains[keep], resid=sp.resid,
                  dense=sp.dense, iters=sp.iters)


def noise_from_pair(h_a: np.ndarray, h_b: np.ndarray) -> float:
    """Per-bin noise variance of ONE LS estimate, from two estimates of the same channel
    (CE and the first SYNC, which carry the same known sequence back to back)."""
    return float(np.mean(np.abs(np.asarray(h_a) - np.asarray(h_b)) ** 2) / 2.0)


# --------------------------------------------------------------------------- tracking

def track_taps(h_pilot: np.ndarray, pbins: np.ndarray, n_fft: int, taus: np.ndarray,
               f_prev: np.ndarray, sigma2: float, rho: float = 0.05,
               floor: float = 1e-6) -> np.ndarray:
    """Refit tap gains on a held support from pilot LS observations.

    Minimises |h_p - A f|^2 / sigma2 + |f - f_prev|^2 / q with q = rho * sum|f_prev|^2
    / n_taps: per symbol the taps move by sqrt(rho) of the MEAN tap amplitude.  The
    mobility is the same for every tap on purpose -- scaling it by each tap's own
    energy pins a tap that has faded out at zero, and an HF path fades out and
    back every second.  rho -> inf is plain LS on the pilots, rho -> 0 holds the
    gains.  A |support| x |support| solve per symbol."""
    A = atoms(pbins, taus, n_fft)
    e = float(np.sum(np.abs(f_prev) ** 2)) or 1.0
    q = max(rho, floor) * e / len(f_prev)
    M = A.conj().T @ A / sigma2 + np.eye(len(f_prev)) / q
    b = A.conj().T @ h_pilot / sigma2 + f_prev / q
    return np.linalg.solve(M, b)


# --------------------------------------------------------------------------- convenience

RESID_MAX = 2.0     # estimate(): unexplained residual / sigma2 that means "dense, use LS"


def estimate(h: np.ndarray, bins: np.ndarray, n_fft: int, *, method: str = "omp",
             max_delay: float | None = None, step: float = 0.5, sigma2: float | None = None,
             n_taps: int | None = None, max_frac: float = 0.5, fallback: bool = True,
             refine: bool = False, resid_max: float | None = None):
    """One full-band estimate: returns (H on bins, Sparse | None).  None = LS used.

    Falls back to LS (sp.dense = True) when the fit hit the tap cap, found no tap, or
    leaves more than `resid_max` x sigma2 per bin unexplained.  The last test is the
    one that catches a real room: OTA probes (laptop link, 2026-11-17) stopped on the
    noise threshold at 39-71 taps with the dense tail still in the residual, spread
    thin across many components each too small to pick, and that fit lost a full
    bit per carrier against plain LS."""
    if method == "ls":
        return np.asarray(h, complex), None
    taus = delays(max_delay if max_delay is not None else n_fft / 2, step)
    sp = pursuit(h, bins, n_fft, taus, method=method, n_taps=n_taps, sigma2=sigma2,
                 max_frac=max_frac, refine=refine)
    # dense = not sparse at this bandwidth; no taps = nothing stood above the noise
    # threshold (a reference in a deep fade): either way LS is the honest answer.
    if resid_max is None:
        resid_max = RESID_MAX
    unexplained = sigma2 is not None and sp.resid > resid_max * sigma2
    if fallback and (sp.dense or len(sp.taus) == 0 or unexplained):
        sp.dense = True
        return np.asarray(h, complex), sp
    return sp.response(bins, n_fft), sp
