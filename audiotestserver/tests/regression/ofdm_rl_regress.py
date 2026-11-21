# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""RobustLink walk backend equivalence: numpy reference vs the C core (ofdm_rl).

RobustLink.decode runs the acquisition scan (ofdm_acq, graded by
ofdm_acq_regress.py), a fine coherence search and then the frame walk.  With
OFDM_ACQ_BACKEND=c all three run in C.  This suite decodes the same synthetic
captures both ways under every keyword option of the class -- track
resync/dd/clock, mrc white/noise, fec rs/cc, acq strong/wide -- and checks
that the two backends make the same decisions.

    python tests/regression/ofdm_rl_regress.py           # both C precisions
    python tests/regression/ofdm_rl_regress.py --lib 32  # float32 only
    python tests/regression/ofdm_rl_regress.py -v        # per-case detail

Exit code 0 = all pass.  SKIP (still 0) if the C is not built or predates
ofdm_rl -- run `make -C tests/OFDM/c both` first.

WHAT IT GRADES.  Not soft-value bits: summation order differs and the clock
search builds its phasors recursively, so the soft values agree only to
round-off.  The bar is the decisions:
  * the same frame decodes (or fails) on both;
  * a decoded payload is byte-identical;
  * the same frame_start out of the fine search;
  * EVM within 0.5 percentage points (double build) / 1.0 (float32);
  * for fec=cc, the same number of re-estimation passes.
A frame both reject is agreement, stats aside (see OFDM_RL_EBIG in ofdm_rl.h).
Plus the transmit-side bit layout (ofdm_rl_frame_bits) bit-exact against
RobustLink.encode's, and edge cases (truncated, empty, noise-only captures)
rejected by both.

Captures: a 2-tap echo, a sample-clock offset (resampled), band-limited noise
with a 12 dB hump at 1.5-2.5 kHz (the shape the 17 ft room had) at a few
SNRs, so the dd / clock / noise-MRC / re-estimation paths are all exercised.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import os
import sys
from pathlib import Path

import numpy as np

_TESTS_ROOT = Path(__file__).resolve().parents[1]
for _p in (_TESTS_ROOT, _TESTS_ROOT / "OFDM"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from ofdm_modem import RobustLink, build_config, _cc_encode, _cc_block_map  # noqa: E402

PAY = bytes(np.random.default_rng(1234).integers(0, 256, 32, dtype=np.uint8))
FS = 48000

OPTS = [dict(acq="strong", track="resync", mrc="white")]          # handshake default
OPTS += [dict(acq="wide", track=t, mrc=m)
         for t in ("resync", "dd", "clock") for m in ("white", "noise")]

# (n_fft, G, fec, snr_db, ppm): a 1024 geometry for coverage, one 4096 case
# for the production one-way geometry.
CASES = [
    (1024, 4, "rs", 10.0, -12.0), (1024, 4, "rs", -2.0, -12.0),
    (1024, 8, "cc", 4.0, -40.0), (1024, 8, "cc", -4.0, -40.0),
    (1024, 2, "cc", -8.0, 30.0), (1024, 1, "rs", -6.0, 0.0),
    (4096, 16, "cc", -6.0, -12.0),
]


def _cfg(n_fft):
    with contextlib.redirect_stdout(io.StringIO()):
        return build_config(n_fft=n_fft, cp_ratio=0.375, freq_lo=400.0,
                            freq_hi=9000.0, pilot_spacing=8, sample_rate=FS)


def _rl(cfg, G, fec, **o):
    return RobustLink(cfg, ecc_bytes=10, n_groups=G, fec=fec, n_lead=4, **o)


def _channel(x, snr_db, ppm, rng):
    d = int(0.0012 * FS)                                     # 1.2 ms echo
    y = x.copy(); y[d:] += 0.45 * x[:-d]
    if ppm:
        t = np.arange(int(len(y) / (1 + ppm * 1e-6))) * (1 + ppm * 1e-6)
        y = np.interp(t, np.arange(len(y)), y)
    n = rng.standard_normal(len(y) + 4096)
    N = np.fft.rfft(n)
    f = np.fft.rfftfreq(len(n), 1.0 / FS)
    shape = np.where((f > 300) & (f < 9500), 1.0, 0.05)
    shape = shape * np.where((f > 1500) & (f < 2500), 10 ** (12 / 20), 1.0)
    n = np.fft.irfft(N * shape, len(n))[:len(y)]
    sig = slice(int(0.5 * FS), len(y) - int(0.5 * FS))
    n *= np.sqrt(np.mean(y[sig] ** 2) / np.mean(n ** 2) / 10 ** (snr_db / 10))
    return y + n


def _decode(rl, y, backend):
    os.environ["OFDM_ACQ_BACKEND"] = backend
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            out = rl.decode(y)
    finally:
        os.environ["OFDM_ACQ_BACKEND"] = ""
    s = rl.last_stats or {}
    return out, s.get("evm_pct"), s.get("frame_start"), s.get("cc_iters")


def _frame_bits_ref(rl, payload):
    bits, _ = rl._bytes_to_bits(payload)
    G = rl.n_groups
    if rl.fec == "cc":
        coded = _cc_encode(bits)
        ns, si, gi = _cc_block_map(len(coded), G)
        mat = np.zeros((ns, G), np.uint8)
        mat[si[:len(coded)], gi[:len(coded)]] = coded
        return mat.reshape(-1)
    ns = -(-len(bits) // G)
    ref = np.zeros(ns * G, np.uint8)
    ref[:len(bits)] = bits
    return ref


def run(lib_tag, verbose):
    os.environ["OFDM_ACQ_LIB"] = lib_tag
    import ofdm_acq_c
    ofdm_acq_c._LIB.clear()
    if not ofdm_acq_c.rl_available():
        print(f"    SKIP: {ofdm_acq_c._lib_path().name} missing or predates ofdm_rl")
        return None
    evm_tol = 1.0 if lib_tag == "32" else 0.5
    fails = 0
    n = 0
    rng = np.random.default_rng(7)
    py_ok = c_ok = 0

    def report(ok, msg):
        nonlocal fails
        if not ok:
            fails += 1
        if verbose or not ok:
            print(f"    {'ok  ' if ok else 'FAIL'} {msg}")

    for n_fft, G, fec, snr, ppm in CASES:
        cfg = _cfg(n_fft)
        with contextlib.redirect_stdout(io.StringIO()):
            x = _rl(cfg, G, fec).encode(PAY)
        x = np.concatenate([np.zeros(FS // 2), x, np.zeros(FS // 2)])
        y = _channel(x, snr, ppm, rng)
        for o in OPTS:
            if n_fft == 4096 and o["acq"] == "wide" and o["track"] == "resync":
                continue                                      # keep the 4096 case short
            a = _decode(_rl(cfg, G, fec, **o), y, "")
            b = _decode(_rl(cfg, G, fec, **o), y, "c")
            n += 1
            py_ok += a[0] == PAY
            c_ok += b[0] == PAY
            # Both rejecting is agreement, whatever the stats of the last
            # failed attempt say: a header decoding to garbage above the C's
            # max_payload stops the C walk at once (OFDM_RL_EBIG) where the
            # reference walks on to the capture's end, so that attempt's EVM
            # covers a different span.
            same = (a[0] is None and b[0] is None) or (
                a[0] == b[0] and a[2] == b[2]
                and (a[1] is None) == (b[1] is None)
                and (a[1] is None or abs(a[1] - b[1]) <= evm_tol)
                and a[3] == b[3])
            ev = lambda e: "-" if e is None else f"{e:5.1f}"
            report(same, f"N{n_fft} {fec} G{G:<2} {snr:+5.1f} dB {ppm:+4.0f} ppm "
                         f"{o['acq']}/{o['track']}/{o['mrc']}: "
                         f"py {'OK ' if a[0] == PAY else '-- '} evm {ev(a[1])} fs {a[2]} it {a[3]} | "
                         f"c {'OK ' if b[0] == PAY else '-- '} evm {ev(b[1])} fs {b[2]} it {b[3]}")

    # edge cases: both must reject
    cfg = _cfg(1024)
    for fec in ("rs", "cc"):
        with contextlib.redirect_stdout(io.StringIO()):
            x = _rl(cfg, 8, fec).encode(PAY)
        x = np.concatenate([np.zeros(FS // 4), x, np.zeros(FS // 4)])
        cases = {"truncated": x[: len(x) * 2 // 3], "empty": np.zeros(0),
                 "short": x[:2000], "noise": 0.1 * rng.standard_normal(len(x))}
        for name, y in cases.items():
            for o in (OPTS[0], dict(acq="wide", track="clock", mrc="noise")):
                a = _decode(_rl(cfg, 8, fec, **o), y, "")
                b = _decode(_rl(cfg, 8, fec, **o), y, "c")
                n += 1
                report(a[0] is None and b[0] is None,
                       f"edge {name:9s} {fec} {o['track']}/{o['mrc']}: py {a[0]!r:.20} c {b[0]!r:.20}")

    # transmit-side bit layout
    for fec in ("rs", "cc"):
        for G in (1, 3, 8, 64):
            for L in (1, 32, 64):
                rl = _rl(cfg, G, fec)
                p = bytes(np.random.default_rng(L * 31 + G).integers(0, 256, L, dtype=np.uint8))
                with contextlib.redirect_stdout(io.StringIO()):
                    got = ofdm_acq_c.rl_plan(rl).frame_bits(p)
                n += 1
                report(np.array_equal(_frame_bits_ref(rl, p), got),
                       f"frame_bits {fec} G{G} {L}B")
    print(f"    {n} checks; decoded py {py_ok} / c {c_ok}")
    return fails


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--lib", choices=("", "32", "both"), default="both",
                    help="C precision: '' double, '32' float32, both (default)")
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="print every case, not just failures")
    args = ap.parse_args()
    libs = ["", "32"] if args.lib == "both" else [args.lib]
    total = 0
    ran = False
    for lib in libs:
        print(f"--- C backend: {'float32 (target)' if lib == '32' else 'double (oracle-matched)'} ---")
        f = run(lib, args.verbose)
        if f is None:
            continue
        ran = True
        total += f
        print(f"    {'all pass' if f == 0 else f'{f} FAILURE(S)'}")
    if not ran:
        print("\nOFDM RL REGRESS SKIP (C not built)")
        return 0
    print(f"\nOFDM RL REGRESS {'PASS' if total == 0 else f'FAIL ({total})'}")
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
