# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Start-up check of the floating point unit the modem's DSP runs on.

An emulator with a faulty or short FPU makes the modem decode nothing or garbage with no other sign, so the app
measures the FPU when it starts and the Audio I/O panel shows a warning beside the modem buttons when a check fails.
The c89 port's twin is fpucheck.c: the same checks, the same names, the same reference values.  Each check runs
both the Python float path, the CPU's scalar double unit, and numpy, which runs the vector unit the DSP uses.
NE0K_FPU_INJECT names checks whose measured value is corrupted before it is judged, so tests drive the failure path.
"""
from __future__ import annotations

import dataclasses
import math
import os
import time

import numpy as np

NAMES = ("fdiv", "precision", "rounding", "convert", "libm", "fft", "repeat")
FFT_N = 256
DOT_N = 2048
DOT_WANT = -23693248194.0
LIBM_REF = (("sin(0.5)", math.sin, (0.5,), 0.479425538604203),
            ("cos(0.5)", math.cos, (0.5,), 0.8775825618903728),
            ("sin(1000)", math.sin, (1000.0,), 0.8268795405320025),
            ("exp(1.5)", math.exp, (1.5,), 4.4816890703380645),
            ("exp(-20)", math.exp, (-20.0,), 2.061153622438558e-09),
            ("log(10)", math.log, (10.0,), 2.302585092994046),
            ("sqrt(2)", math.sqrt, (2.0,), 1.4142135623730951),
            ("atan2(1,2)", math.atan2, (1.0, 2.0), 0.4636476090008061),
            ("pow(2,0.5)", math.pow, (2.0, 0.5), 1.4142135623730951),
            ("tan(1.2)", math.tan, (1.2,), 2.5721516221263188))
NP_FN = {"sin": np.sin, "cos": np.cos, "exp": np.exp, "log": np.log, "sqrt": np.sqrt, "tan": np.tan}


@dataclasses.dataclass
class Check:
    name: str
    ok: bool
    detail: str


@dataclasses.dataclass
class FpuResult:
    checks: list
    mant_bits: int
    ms: float

    @property
    def ok(self) -> bool:
        return all(c.ok for c in self.checks)

    @property
    def summary(self) -> str:
        """One line: "ok: ..." or "FAULT: " and the failed checks, as fpucheck.c words it."""
        if self.ok:
            return (f"ok: {self.mant_bits}-bit double, fdiv, rounding, convert, libm, fft, repeat in "
                    f"{self.ms:.1f} ms")
        bad = []
        for c in self.checks:
            if not c.ok:
                extra = ""
                if c.name == "precision":
                    extra = f" {self.mant_bits}-bit" if self.mant_bits < 120 else " not rounding to nearest"
                bad.append(c.name + extra)
        return "FAULT: " + ", ".join(bad)

    def rows(self) -> list[tuple[str, str]]:
        return [(f"fpu.{c.name}", ("ok " if c.ok else "FAIL ") + c.detail) for c in self.checks] + \
               [("fpu", self.summary)]


def _num(s: str) -> float:
    return float(s)              # inputs parsed at run time: nothing is folded when the module is compiled


def _lcg(seed: int, n: int) -> np.ndarray:
    out, s = np.empty(n, np.int64), seed
    for i in range(n):
        s = (s * 1103515245 + 12345) & 0xFFFFFFFF
        out[i] = s
    return out


def _rel_ok(got: float, want: float, tol: float) -> bool:
    return abs(got - want) <= tol * max(abs(want), 1.0)


def _fdiv(inj) -> Check:
    x, y, one, three = _num("4195835"), _num("3145727"), _num("1"), _num("3")
    q = x / y
    rem = x - q * y
    t = one / three * three
    v = np.array([x, one]) / np.array([y, three])          # the vector divider
    vrem = float(x - v[0] * y)
    vt = float(v[1] * three)
    if "fdiv" in inj:
        rem = 256.0
    ok = abs(rem) < 1e-6 and abs(vrem) < 1e-6 and _rel_ok(q, 1.333820449136241, 1e-15) and t == 1.0 and vt == 1.0
    return Check("fdiv", ok, f"4195835/3145727 = {q:.15f}, remainder {rem:g}, vector {vrem:g}, 1/3*3 = {t!r}")


def _precision(inj) -> tuple[Check, int]:
    one, e, bits = _num("1"), _num("1"), 0
    while bits < 120 and one + e * 0.5 != one:
        e *= 0.5
        bits += 1
    vone = np.ones(4)
    vbits, ve = 0, 1.0
    while vbits < 120 and not np.all(vone + ve * 0.5 == vone):
        ve *= 0.5
        vbits += 1
    if "precision" in inj:
        bits = 23
    bits = min(bits, vbits) if bits == 52 else bits
    if bits >= 120:
        detail = "1 + e never rounds back to 1: the FPU does not round to nearest"
    else:
        detail = f"{bits}-bit double mantissa" + (", short accuracy" if bits < 52 else
                                                  ", wider than IEEE double" if bits > 52 else "")
    return Check("precision", bits == 52, detail), bits


def _rounding(inj) -> Check:
    one, ulp = _num("1"), math.ldexp(_num("1"), -52)       # exact in any rounding mode, unlike parsing a decimal
    a, b, d, m = one + ulp * 0.5, one + ulp * 1.5, one + ulp * 0.75, -one - ulp * 0.75
    v = np.full(3, one) + np.array([0.5, 1.5, 0.75]) * ulp
    if "rounding" in inj:
        d = one
    ok = [a == 1.0, b == 1.0 + 2 * ulp, d == 1.0 + ulp, m == -1.0 - ulp]
    vok = bool(v[0] == 1.0 and v[1] == 1.0 + 2 * ulp and v[2] == 1.0 + ulp)
    words = ", ".join(f"{n} {'ok' if k else 'wrong'}" for n, k in
                      zip(("1+ulp/2", "1+1.5ulp", "1+0.75ulp", "-1-0.75ulp"), ok))
    return Check("rounding", all(ok) and vok, words + f", vector {'ok' if vok else 'wrong'}")


def _convert(inj) -> Check:
    a, b, s, big, h = _num("-2.7"), _num("2.9999"), _num("0.999"), _num("2147483647"), _num("-0.5")
    ia, ib, isamp, ibig = int(a), int(b), int(s * 32767.0), int(big)
    pcm = (np.array([s, -s, 0.5]) * 32767.0).astype(np.int16)          # how blocks become 16-bit samples
    if "convert" in inj:
        isamp = 32735
    ok = (ia == -2 and ib == 2 and isamp == 32734 and ibig == 2147483647 and float(ibig) == big
          and math.floor(h) == -1 and math.ceil(h) == 0 and pcm.tolist() == [32734, -32734, 16383])
    return Check("convert", ok, f"(int)-2.7 = {ia}, (int)2.9999 = {ib}, 0.999*32767 -> {isamp}, "
                                f"2^31-1 -> {ibig}, int16 {pcm.tolist()}")


def _libm(inj) -> Check:
    got = [fn(*map(float, args)) for _, fn, args, _ in LIBM_REF]
    if "libm" in inj:
        got[2] = 0.8268
    for (name, _, args, want), g in zip(LIBM_REF, got):
        if not abs(g - want) <= 1e-13 * abs(want):
            return Check("libm", False, f"{name} = {g!r}, want {want!r}")
    for (name, _, args, want) in LIBM_REF:                 # the vector math numpy runs over whole blocks
        fn = NP_FN.get(name.split("(")[0])
        if fn is None:
            continue
        g = float(fn(np.full(8, args[0]))[5])
        if not abs(g - want) <= 1e-13 * abs(want):
            return Check("libm", False, f"numpy {name} = {g!r}, want {want!r}")
    return Check("libm", True, "sin cos exp log sqrt atan2 pow tan within 1e-13, scalar and numpy")


def _fft(inj) -> Check:
    j = np.arange(FFT_N)
    x = np.cos(2 * np.pi * 5 * j / FFT_N) + _num("0.5") * np.sin(2 * np.pi * 17 * j / FFT_N)
    y = np.fft.fft(x)
    b5, b17 = float(y[5].real), float(y[17].imag)
    mask = np.ones(FFT_N, bool); mask[[5, 17, FFT_N - 5, FFT_N - 17]] = False
    leak = float(np.max(np.abs(y.real[mask]) + np.abs(y.imag[mask])))
    nz = ((_lcg(777, FFT_N) >> 8) / 16777216.0) - 0.5
    back = np.fft.ifft(np.fft.fft(nz))
    err = float(np.max(np.abs(back.real - nz) + np.abs(back.imag)))
    if "fft" in inj:
        err = 1e-3
    ok = abs(b5 - FFT_N / 2) < 1e-9 and abs(b17 + FFT_N / 4) < 1e-9 and leak < 1e-9 and err < 1e-12
    return Check("fft", ok, f"256-point: tone bins {b5:.12g} {b17:.12g}, leakage {leak:.2g}, round trip error {err:.2g}")


def _repeat(inj) -> Check:
    s = _lcg(12345, 2 * DOT_N)
    v = (((s >> 16) & 0xFFFF) - 32768).astype(np.float64)
    a, b = v[:DOT_N], v[DOT_N:]
    d1 = float(np.dot(a, b))
    d2 = float(np.dot(a, b))
    d3 = math.fsum(float(p) for p in a * b)
    if "repeat" in inj:
        d2 += 1.0
    ok = d1 == DOT_WANT and d2 == d1 and d3 == DOT_WANT
    return Check("repeat", ok, f"2048-term dot {d1:.0f} then {d2:.0f}, scalar {d3:.0f}, want {DOT_WANT:.0f}")


def run(inject: str | None = None) -> FpuResult:
    """Every check, in fpucheck.c's order; inject defaults to NE0K_FPU_INJECT."""
    if inject is None:
        inject = os.environ.get("NE0K_FPU_INJECT", "")
    inj = {w.strip() for w in inject.split(",") if w.strip()}
    t0 = time.perf_counter()
    prec, bits = _precision(inj)
    checks = [_fdiv(inj), prec, _rounding(inj), _convert(inj), _libm(inj), _fft(inj), _repeat(inj)]
    return FpuResult(checks, bits, (time.perf_counter() - t0) * 1000.0)


_LAST: FpuResult | None = None


def last() -> FpuResult:
    """The start-up result; runs the checks the first time it is asked."""
    global _LAST
    if _LAST is None:
        _LAST = run()
    return _LAST


def rerun() -> FpuResult:
    global _LAST
    _LAST = run()
    return _LAST
