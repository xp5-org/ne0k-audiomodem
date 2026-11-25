"""ofdm_acq_c.py — ctypes bridge to the C acquisition core (c/libofdmacq.so).

Loaded in-process rather than run as a subprocess: the C in tests/OFDM/c/ is
freestanding (caller-owned memory, no malloc/stdio), the artifact that ships
to the 32-bit target. In-process ctypes runs that exact object code and
passes the capture as a pointer into the numpy buffer with no copy.

Set OFDM_ACQ_BACKEND=c to route _grid_coherence_scan through this; anything
else (the default) keeps the numpy implementation. Both are held to the same
handshake sim.

OFDM_ACQ_LIB=32 selects the float32 build (libofdmacq32.*), the target
precision, instead of the default double build that matches the numpy oracle.

Both libraries are resolved through `cbackend`, which picks the build for this
host's CPU (`libofdmacq.x86_64-linux.so`, `libofdmacq.arm64-darwin.dylib`, …).
With OFDM_ACQ_BACKEND=c set, a missing or wrong-architecture library raises
rather than falling back.
"""
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
from __future__ import annotations

import ctypes
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

import cbackend

_C_DIR = cbackend.BACKENDS["ofdm_acq"].directory


def _backend():
    """The cbackend entry for the precision OFDM_ACQ_LIB currently selects."""
    return cbackend.BACKENDS["ofdm_acq32"
                             if os.environ.get("OFDM_ACQ_LIB", "") == "32"
                             else "ofdm_acq"]

# PRBS seed the demodulator descrambles with. Imported rather than restated:
# must match the modulator's scrambling constant exactly.
from ofdm_modem import _SEED_DATA                                # noqa: E402


def _lib_path() -> Path:
    """Where the selected precision's library is expected for this host.

    Used only for messages and as a cache key; `available()` resolves the
    real path through cbackend, which also accepts a legacy unsuffixed build
    when its header says it matches this CPU.
    """
    return _backend().path


class _Info(ctypes.Structure):
    _fields_ = [("n_cand", ctypes.c_int),
                ("n_pos", ctypes.c_int),
                ("start_step", ctypes.c_int)]


class _RLStats(ctypes.Structure):
    _fields_ = [("evm_pct", ctypes.c_double),
                ("margin_min", ctypes.c_double),
                ("coherence", ctypes.c_double),
                ("n_bits", ctypes.c_int),
                ("n_sym", ctypes.c_int),
                ("plen", ctypes.c_int),
                ("cc_iters", ctypes.c_int)]


class _DemOut(ctypes.Structure):
    _fields_ = [("evm", ctypes.c_double),
                ("data_syms", ctypes.c_int),
                ("n_bytes", ctypes.c_int)]


def _load(path: Path):
    lib = ctypes.CDLL(str(path))
    lib.ofdm_acq_workspace.restype  = ctypes.c_size_t
    lib.ofdm_acq_workspace.argtypes = [ctypes.c_int] * 6
    lib.ofdm_acq_init.restype  = ctypes.c_int
    lib.ofdm_acq_init.argtypes = [
        ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.c_size_t,
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int]
    lib.ofdm_acq_run.restype  = ctypes.c_int
    lib.ofdm_acq_run.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int,
        ctypes.POINTER(ctypes.c_double), ctypes.c_int, ctypes.POINTER(_Info)]
    lib.ofdm_acq_ring_rows.restype  = ctypes.c_int
    lib.ofdm_acq_ring_rows.argtypes = [ctypes.c_void_p]
    lib.ofdm_acq_nfft.restype  = ctypes.c_int
    lib.ofdm_acq_nfft.argtypes = [ctypes.c_void_p]
    lib.ofdm_acq_row.restype  = ctypes.c_int
    lib.ofdm_acq_row.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int,
        ctypes.c_int, ctypes.POINTER(ctypes.c_float)]

    _dp = ctypes.POINTER(ctypes.c_double)
    _ip = ctypes.POINTER(ctypes.c_int)
    _up = ctypes.POINTER(ctypes.c_ubyte)
    lib.ofdm_dem_workspace.restype  = ctypes.c_size_t
    # 10 ints, as ofdm_dem.h.  With 9 declared ctypes passed the 10th, n_bits_total, as a variadic argument: harmless
    # on x86-64, but Apple arm64 lays variadic args out differently, so C read garbage and rejected every frame
    # -- "ofdm_dem_workspace rejected this geometry" on the macOS mesh node, 2026-11-09
    lib.ofdm_dem_workspace.argtypes = [ctypes.c_int] * 10
    lib.ofdm_dem_init.restype  = ctypes.c_int
    lib.ofdm_dem_init.argtypes = [
        ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.c_size_t,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,     # geometry
        _dp, _dp, _dp, _dp,                                          # ce, sync
        _ip, ctypes.c_int, ctypes.c_double, ctypes.c_double,         # pilots
        _ip, ctypes.c_int,                                           # bits_per_bin
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_uint,     # framing
        _ip, _ip, ctypes.c_int, _dp, _dp, _up]                       # tables
    if hasattr(lib, "ofdm_dem_set_quality"):          # per-carrier quality (2026-11-22); older builds lack it
        lib.ofdm_dem_set_quality.restype = None
        lib.ofdm_dem_set_quality.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double),
                                             ctypes.POINTER(ctypes.c_double)]
    lib.ofdm_dem_frame.restype  = ctypes.c_int
    lib.ofdm_dem_frame.argtypes = [
        ctypes.c_void_p, _dp, ctypes.c_int, ctypes.c_int,
        _up, ctypes.c_int, ctypes.POINTER(_DemOut)]
    lib.ofdm_dem_total_body_syms.restype  = ctypes.c_int
    lib.ofdm_dem_total_body_syms.argtypes = [ctypes.c_void_p]

    # RobustLink walk (ofdm_rl.h).  A library built before ofdm_rl existed --
    # another host's build on the shared mount -- simply lacks it; rl_available()
    # reports that and RobustLink stays on numpy.
    if hasattr(lib, "ofdm_rl_walk"):
        lib.ofdm_rl_workspace.restype  = ctypes.c_size_t
        lib.ofdm_rl_workspace.argtypes = [ctypes.c_int] * 6
        lib.ofdm_rl_init.restype  = ctypes.c_int
        lib.ofdm_rl_init.argtypes = [
            ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.c_size_t,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            _dp, _dp, ctypes.c_uint, ctypes.c_int, ctypes.c_int,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int]
        lib.ofdm_rl_walk.restype  = ctypes.c_int
        lib.ofdm_rl_walk.argtypes = [
            ctypes.c_void_p, _dp, ctypes.c_int, ctypes.c_int,
            _up, ctypes.c_int, ctypes.POINTER(_RLStats)]
        lib.ofdm_rl_group_stats.restype  = ctypes.c_int
        lib.ofdm_rl_group_stats.argtypes = [ctypes.c_void_p, _dp, _dp, ctypes.c_int]
        lib.ofdm_rl_q_coherence.restype  = ctypes.c_double
        lib.ofdm_rl_q_coherence.argtypes = [
            ctypes.c_void_p, _dp, ctypes.c_int, ctypes.c_int, ctypes.c_int]
        lib.ofdm_rl_frame_bits.restype  = ctypes.c_long
        lib.ofdm_rl_frame_bits.argtypes = [
            ctypes.c_void_p, _up, ctypes.c_int, _up, ctypes.c_long]
    return lib


_LIB: dict = {}
_FAILED: dict = {}          # key -> (monotonic time of the failed probe, its reason)
_RETRY_S = 5.0              # a failed probe is tried again after this: one missed stat (an NFS hiccup) must
                            # not leave the process without its decoder for good
_LOAD_LOCK = threading.Lock()


def available() -> bool:
    """True if a library for the selected precision AND this host's CPU is
    present and loadable.

    Never raises: a missing library means the numpy path stays in use. A stale
    library loads but warns. A wrong-architecture library is not available and
    is reported as such by `require()`.  Only a successful load is kept; a
    failed probe is repeated after _RETRY_S.
    """
    b   = _backend()
    key = b.key
    if _LIB.get(key) is not None:
        return True
    with _LOAD_LOCK:
        if _LIB.get(key) is not None:
            return True
        failed = _FAILED.get(key)
        if failed and time.monotonic() - failed[0] < _RETRY_S:
            return False
        rec = b.probe()
        if not rec["ok"]:
            _FAILED[key] = (time.monotonic(), rec["reason"])
            return False
        _FAILED.pop(key, None)
        lib = _load(Path(rec["path"]))
        if rec["stale"]:
            print(f"WARNING: {Path(rec['path']).name} is older than "
                  f"{', '.join(rec['stale'])} — run `make -C {_C_DIR}` "
                  f"(loading it anyway)", file=sys.stderr, flush=True)
        _LIB[key] = lib
        return True


def require() -> None:
    """Raise `cbackend.BackendUnavailable` unless the selected precision is
    usable here. For the OFDM_ACQ_BACKEND=c path, which must not silently
    fall back to numpy.  The reason is the failed probe's own."""
    if not available():
        key = _backend().key
        raise cbackend.BackendUnavailable(_FAILED.get(key, (0.0, None))[1] or _backend().probe()["reason"])


def _dp(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


class AcqScan:
    """One configured scan plan. Owns the C workspace for its lifetime.

    The workspace is allocated once here and reused across calls; `self._mem`
    is held as an attribute so the GC keeps it alive as long as the C handle
    points into it.
    """

    def __init__(self, n_fft, cp_len, bin_lo, n_occupied, known, nsyms, step,
                 q=None, top_k=40):
        require()
        lib = _LIB[_backend().key]
        self._lib = lib
        self.n_fft, self.cp_len, self.step = int(n_fft), int(cp_len), int(step)
        self.n_occupied, self.nsyms = int(n_occupied), int(nsyms)

        nbytes = lib.ofdm_acq_workspace(self.n_fft, self.cp_len,
                                        self.n_occupied, self.nsyms,
                                        self.step, int(top_k))
        if nbytes == 0:
            raise RuntimeError("ofdm_acq_workspace rejected these parameters "
                               f"(n_fft={n_fft} cp_len={cp_len} "
                               f"n_occupied={n_occupied} nsyms={nsyms} "
                               f"step={step} top_k={top_k})")
        self.workspace_bytes = int(nbytes)
        self._mem = ctypes.create_string_buffer(int(nbytes))
        self._h   = ctypes.c_void_p()

        k = np.ascontiguousarray(known, dtype=np.complex128)
        self._kre = np.ascontiguousarray(k.real, dtype=np.float64)
        self._kim = np.ascontiguousarray(k.imag, dtype=np.float64)
        if q is None:
            self._q = None
            qp = None
        else:
            self._q = np.ascontiguousarray(q, dtype=np.float64)
            qp = _dp(self._q)

        rc = lib.ofdm_acq_init(
            ctypes.byref(self._h),
            ctypes.cast(self._mem, ctypes.c_void_p), nbytes,
            _dp(self._kre), _dp(self._kim), qp,
            self.n_fft, self.cp_len, int(bin_lo), self.n_occupied,
            self.nsyms, self.step, int(top_k))
        if rc != 0:
            raise RuntimeError(f"ofdm_acq_init failed rc={rc}")
        self.ring_rows = lib.ofdm_acq_ring_rows(self._h)
        self._info = _Info()

    def __call__(self, rx):
        """Returns (cand_starts, metric), same contract as the numpy scan."""
        r = np.ascontiguousarray(rx, dtype=np.float64)
        n = len(r)
        SYM  = self.n_fft + self.cp_len
        span = (SYM // self.step) * (self.nsyms - 1)
        n_pos = ((n - self.cp_len - self.n_fft) // self.step + 1
                 if n >= self.cp_len + self.n_fft else 0)
        n_cand = max(0, n_pos - span)
        if n_cand == 0:
            return np.zeros(0, dtype=int), np.zeros(0)
        out = np.empty(n_cand, dtype=np.float64)
        rc = self._lib.ofdm_acq_run(self._h, _dp(r), n, _dp(out), n_cand,
                                    ctypes.byref(self._info))
        if rc != 0:
            raise RuntimeError(f"ofdm_acq_run failed rc={rc}")
        if self._info.n_cand != n_cand:
            raise RuntimeError(f"n_cand mismatch: C says {self._info.n_cand}, "
                               f"python computed {n_cand}")
        return np.arange(n_cand) * self.step, out

    def row(self, rx, pos):
        """One H row as complex64 — for diffing the FFT+normalise stage alone."""
        r = np.ascontiguousarray(rx, dtype=np.float64)
        buf = np.empty(2 * self.n_occupied, dtype=np.float32)
        rc = self._lib.ofdm_acq_row(
            self._h, _dp(r), len(r), int(pos),
            buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        if rc != 0:
            raise RuntimeError(f"ofdm_acq_row failed rc={rc}")
        return buf.view(np.complex64).copy()


# Plans are keyed by geometry and reused: re-carving the workspace (which
# rebuilds the FFT twiddles) on every call would be wasteful.
_PLANS: dict = {}


def grid_coherence_scan_c(rx, n_fft, cp_len, bin_lo, n_occupied, known, nsyms,
                          step, q=None, top_k=40):
    # As the numpy reference (k = min(top_k, n_occupied)): small FFTs have fewer
    # occupied carriers than 40, and plan_ok refuses top_k > n_occ.
    top_k = min(int(top_k), int(n_occupied))
    # Every plan parameter belongs in the key.  The tail of this tuple once sat
    # inside the comment above, so the key was only (n_fft, q, known) and an
    # acq="strong" plan (top_k 40) was reused for acq="wide" (all carriers).
    key = (n_fft, cp_len, bin_lo, n_occupied, nsyms, step, top_k,
           None if q is None else tuple(np.asarray(q, dtype=float).tolist()),
           known.tobytes())
    plan = _PLANS.get(key)
    if plan is None:
        plan = AcqScan(n_fft, cp_len, bin_lo, n_occupied, known, nsyms, step,
                       q=q, top_k=top_k)
        _PLANS[key] = plan
        # Announce each new geometry once, so which backend ran is visible in the log.
        print(f"ACQ_BACKEND=c lib={_lib_path().name} n_fft={n_fft} "
              f"nsyms={nsyms} step={step} ring_rows={plan.ring_rows} "
              f"workspace={plan.workspace_bytes / 1024:.0f}KB", flush=True)
    return plan(rx)


class DemodPlan:
    """One configured data-frame demodulator. Owns its C workspace.

    Constellation tables are handed to the C at init rather than compiled
    into it, so ofdm_modem.py stays the single definition of the Gray coding.
    """

    def __init__(self, dem, mod_tables):
        require()
        lib = _LIB[_backend().key]
        self._lib = lib

        # Flatten the constellation tables in ascending bits-per-carrier order.
        bs = sorted(mod_tables)
        pts = np.concatenate([np.asarray(mod_tables[b][0], dtype=np.complex128)
                              for b in bs])
        bits = np.concatenate([np.asarray(mod_tables[b][1],
                                          dtype=np.uint8).reshape(-1)
                               for b in bs])
        self._tb = np.ascontiguousarray(bs, dtype=np.int32)
        self._tn = np.ascontiguousarray([len(mod_tables[b][0]) for b in bs],
                                        dtype=np.int32)
        self._pre = np.ascontiguousarray(pts.real, dtype=np.float64)
        self._pim = np.ascontiguousarray(pts.imag, dtype=np.float64)
        self._tbits = np.ascontiguousarray(bits, dtype=np.uint8)

        ce = np.ascontiguousarray(dem.ce_known, dtype=np.complex128)
        sy = np.ascontiguousarray(dem.sync_known, dtype=np.complex128)
        self._cere = np.ascontiguousarray(ce.real); self._ceim = np.ascontiguousarray(ce.imag)
        self._syre = np.ascontiguousarray(sy.real); self._syim = np.ascontiguousarray(sy.imag)
        self._pil = np.ascontiguousarray(dem.pilot_offsets, dtype=np.int32)
        self._bpb = np.ascontiguousarray(dem.bits_per_bin, dtype=np.int32)

        self.payload_bytes = int(dem.payload_bytes)
        nbytes = lib.ofdm_dem_workspace(
            int(dem.n_fft), int(dem.cp_len), int(dem.n_occupied),
            len(self._pil), len(self._bpb), int(dem.data_syms_per_pkt),
            int(dem.sync_period), self.payload_bytes,
            int(len(pts)), int(len(bits)))
        if nbytes == 0:
            raise RuntimeError("ofdm_dem_workspace rejected this geometry")
        self.workspace_bytes = int(nbytes)
        self._mem = ctypes.create_string_buffer(int(nbytes))
        self._h = ctypes.c_void_p()

        rc = lib.ofdm_dem_init(
            ctypes.byref(self._h),
            ctypes.cast(self._mem, ctypes.c_void_p), nbytes,
            int(dem.n_fft), int(dem.cp_len), int(dem.bin_lo), int(dem.n_occupied),
            _dp(self._cere), _dp(self._ceim), _dp(self._syre), _dp(self._syim),
            self._pil.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            len(self._pil),
            float(np.real(dem.PILOT_SYM)), float(np.imag(dem.PILOT_SYM)),
            self._bpb.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            len(self._bpb),
            int(dem.data_syms_per_pkt), int(dem.sync_period),
            self.payload_bytes, int(_SEED_DATA),
            self._tb.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            self._tn.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            len(self._tb),
            _dp(self._pre), _dp(self._pim),
            self._tbits.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)))
        if rc != 0:
            raise RuntimeError(f"ofdm_dem_init failed rc={rc}")
        self._out = np.empty(self.payload_bytes, dtype=np.uint8)
        self._info = _DemOut()
        self.total_body_syms = lib.ofdm_dem_total_body_syms(self._h)
        # per data carrier err / ref of each frame (AdaptiveDemodulator.frame_quality), when the library has it
        self.q_err = self.q_ref = None
        if hasattr(lib, "ofdm_dem_set_quality"):
            n = int(dem.n_data_carriers)
            self.q_err, self.q_ref = np.zeros(n), np.zeros(n)
            lib.ofdm_dem_set_quality(self._h, _dp(self.q_err), _dp(self.q_ref))

    def frame(self, samples, frame_start):
        """Returns (descrambled_bytes, evm_linear, data_syms) or None.

        None means the C declined the frame the same way the numpy path does:
        capture too short, or no data symbol survived.
        """
        r = np.ascontiguousarray(samples, dtype=np.float64)
        rc = self._lib.ofdm_dem_frame(
            self._h, _dp(r), len(r), int(frame_start),
            self._out.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)),
            self.payload_bytes, ctypes.byref(self._info))
        if rc in (-2, -3):
            return None
        if rc != 0:
            raise RuntimeError(f"ofdm_dem_frame failed rc={rc}")
        return (self._out[:self._info.n_bytes].tobytes(),
                float(self._info.evm), int(self._info.data_syms))


def demod_frame_c(dem, samples, frame_start):
    """Route AdaptiveDemodulator._demod_frame through the C core.

    Same contract as the numpy path: (raw_bytes, evm, data_syms) or None.

    The plan is cached ON THE DEMODULATOR, not in a module-level dict keyed by
    id(dem): CPython reuses id() once an object is collected, so a demodulator
    built after an earlier one was freed could receive the earlier one's plan
    (a different BAT and geometry) and decode against the wrong table. Caching
    on the object ties the plan's lifetime to the thing it describes. The lib
    name is part of the key so switching precision mid-process rebuilds.
    """
    from ofdm_modem import _MOD_TABLES
    lib = _lib_path().name
    cached = getattr(dem, "_c_demod_plan", None)
    if cached is not None and cached[0] == lib:
        return _with_quality(dem, cached[1], samples, frame_start)

    plan = DemodPlan(dem, _MOD_TABLES)
    dem._c_demod_plan = (lib, plan)
    # Announce once per demodulator, so which backend ran is visible in the log.
    print(f"DEM_BACKEND=c lib={lib} n_fft={dem.n_fft} "
          f"n_occ={dem.n_occupied} data_syms={dem.data_syms_per_pkt} "
          f"workspace={plan.workspace_bytes / 1024:.0f}KB", flush=True)
    return _with_quality(dem, plan, samples, frame_start)


def _with_quality(dem, plan, samples, frame_start):
    """plan.frame, plus the frame's per-carrier err / ref on the demodulator (dem._cq, read by decode_samples into
    frame_quality), as the numpy path leaves them."""
    got = plan.frame(samples, frame_start)
    if got is not None and plan.q_err is not None:
        dem._cq = (plan.q_err.copy(), plan.q_ref.copy(), got[2])
    return got


# - RobustLink walk (ofdm_rl) -

_RL_TRACK = {"resync": 0, "dd": 1, "clock": 2}
_RL_FEC   = {"rs": 0, "cc": 1}
_RL_MRC   = {"white": 0, "noise": 1}
# Largest coded frame the C sizes its workspace for (bytes of payload).  The
# coded walk keeps every symbol's spectrum for re-estimation, ~3 * n_sym *
# n_occupied * 16 B, and at G=1 a symbol carries one coded bit -- 64 B is
# ~40 MB at 734 carriers, 4096 would be gigabytes.  The uncoded walk keeps no
# per-symbol state, so it takes the reference's own 4096 bound.
RL_CC_MAX_PAYLOAD = int(os.environ.get("OFDM_RL_MAX_PAYLOAD", "64"))


def rl_available() -> bool:
    """available() AND the loaded library has the RobustLink walk."""
    return available() and hasattr(_LIB[_backend().key], "ofdm_rl_walk")


class RLPlan:
    """One configured RobustLink walk (fixed geometry, options and G)."""

    def __init__(self, rl, n_groups=None, max_payload=None):
        require()
        lib = _LIB[_backend().key]
        if not hasattr(lib, "ofdm_rl_walk"):
            raise cbackend.BackendUnavailable(
                f"{_lib_path().name} predates ofdm_rl -- run make -C {_C_DIR}")
        from ofdm_modem import _SEED_RL_PN
        self._lib = lib
        self.G = int(n_groups or rl.n_groups)
        if max_payload is None:
            max_payload = RL_CC_MAX_PAYLOAD if rl.fec == "cc" else 4096
        self.max_payload = int(max_payload)
        kn = np.ascontiguousarray(rl.known, dtype=np.complex128)
        self._kre = np.ascontiguousarray(kn.real)
        self._kim = np.ascontiguousarray(kn.imag)
        args = (int(rl.n_fft), int(rl.n_occupied), int(rl.ecc_bytes), self.G,
                _RL_FEC[rl.fec], self.max_payload)
        nbytes = lib.ofdm_rl_workspace(*args)
        if nbytes == 0:
            raise RuntimeError(f"ofdm_rl_workspace rejected {args}")
        self.workspace_bytes = int(nbytes)
        self._mem = ctypes.create_string_buffer(int(nbytes))
        self._h = ctypes.c_void_p()
        rc = lib.ofdm_rl_init(
            ctypes.byref(self._h), ctypes.cast(self._mem, ctypes.c_void_p), nbytes,
            int(rl.n_fft), int(rl.cp_len), int(rl.bin_lo), int(rl.n_occupied),
            _dp(self._kre), _dp(self._kim), int(_SEED_RL_PN),
            int(rl.ecc_bytes), self.G, _RL_TRACK[rl.track], _RL_FEC[rl.fec],
            _RL_MRC[rl.mrc], self.max_payload)
        if rc != 0:
            raise RuntimeError(f"ofdm_rl_init failed rc={rc}")
        self._out = np.empty(max(4096, self.max_payload), dtype=np.uint8)
        self._st = _RLStats()
        self.track, self.fec = rl.track, rl.fec

    def walk(self, rx, best):
        """(rc, payload bytes or None, stats dict)."""
        r = np.ascontiguousarray(rx, dtype=np.float64)
        rc = self._lib.ofdm_rl_walk(
            self._h, _dp(r), len(r), int(best),
            self._out.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)),
            len(self._out), ctypes.byref(self._st))
        st = self._st
        ev = np.empty(self.G); pw = np.empty(self.G)
        self._lib.ofdm_rl_group_stats(self._h, _dp(ev), _dp(pw), self.G)
        stats = {
            "n_groups": self.G, "track": self.track, "backend": "c",
            "n_bits": int(st.n_bits),
            "evm_pct": float(st.evm_pct) if st.evm_pct >= 0 else None,
            "group_power_db": [round(float(p), 1) for p in pw],
        }
        if self.fec == "cc":
            stats["fec"] = "cc"
            stats["cc_iters"] = int(st.cc_iters)
        else:
            stats["margin_min"] = (round(float(st.margin_min), 4)
                                   if st.margin_min >= 0 else None)
            stats["evm_pct_per_group"] = [round(float(e), 1) if e >= 0 else None
                                          for e in ev]
        out = self._out[:rc].tobytes() if rc >= 0 else None
        return rc, out, stats

    def q_coherence(self, rx, start, top_k):
        r = np.ascontiguousarray(rx, dtype=np.float64)
        return float(self._lib.ofdm_rl_q_coherence(self._h, _dp(r), len(r),
                                                   int(start), int(top_k)))

    def frame_bits(self, payload: bytes) -> np.ndarray:
        """RobustLink.encode's symbol-major bit layout, from the C."""
        p = np.frombuffer(bytes(payload), dtype=np.uint8).copy()
        cap = 64 * (len(p) + 300) * self.G + 64
        out = np.empty(cap, dtype=np.uint8)
        n = self._lib.ofdm_rl_frame_bits(
            self._h, p.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)), len(p),
            out.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)), cap)
        if n < 0:
            raise RuntimeError(f"ofdm_rl_frame_bits rc={n}")
        return out[:n].copy()


def rl_plan(rl):
    """The RLPlan for rl's current options and G, cached on the object (same
    reasoning as demod_frame_c: not keyed by id())."""
    lib = _lib_path().name
    key = (lib, rl.n_fft, rl.cp_len, rl.bin_lo, rl.n_occupied, rl.ecc_bytes,
           rl.n_groups, rl.track, rl.fec, rl.mrc)
    cache = rl.__dict__.setdefault("_c_rl_plans", {})
    plan = cache.get(key)
    if plan is None:
        plan = cache[key] = RLPlan(rl)
        print(f"RL_BACKEND=c lib={lib} G={rl.n_groups} track={rl.track} "
              f"fec={rl.fec} mrc={rl.mrc} "
              f"workspace={plan.workspace_bytes / 1024:.0f}KB", flush=True)
    return plan


def rl_walk_c(rl, rx, best):
    """Route RobustLink._walk_bits through the C: bytes or None, and
    rl.last_stats set as the numpy walk sets it."""
    rc, out, stats = rl_plan(rl).walk(rx, best)
    stats["rc"] = rc
    rl.last_stats = stats
    return out
