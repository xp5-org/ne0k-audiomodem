#!/usr/bin/env python3
"""CSS live receiver cost on the host: CPU seconds per second of audio, and what was decoded.

    From ne0k-c89nuklear_gui/, build the library as regress/flip_rescue_regress.py says, then
    python3 regress/css_rx_bench.py /tmp/csl.so [--reps 3] [--case idle|traffic|all] [--short 0|1] [--rx-fs 16000]
                                                [--budget-ms 80]

  idle     30 s of white noise at -40 dBFS, nothing on air: the cost of listening.
  traffic  45 s of the same noise with 4 DATA packets of 8 bytes at 10 dB SNR in the band, 3 s apart: the cost of
           receiving, and the packets as a check that a change keeps the decisions.

The geometry is the GUI's CSS default: 0.05 s symbols, gap 0.05, 400-6000 Hz, chunk 8, CRC-16, short frames on.
Audio goes in 50 ms blocks as the GUI's poll feeds it.  Each case prints the best of --reps runs as x real time,
the packets, and a digest of the log lines, which changes when any receiver decision does.

--budget-ms runs it as the GUI's poll does with a time budget: each poll sets csl_rx_deadline that far ahead, runs
what the receiver has queued, and reads the next block only once the queue is empty.  The worst poll is then the
longest the receiver held the loop, and the digest must equal the one without a budget."""
import argparse
import ctypes as C
import hashlib
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import csl_harness as H          # noqa: E402

FS = H.FS
BLOCK = FS // 20


def noise(n, seed, dbfs=-40.0):
    return np.random.default_rng(seed).standard_normal(n) * 10.0 ** (dbfs / 20.0)


def traffic(c, secs):
    x = noise(int(secs * FS), 1)
    sig_rms = 10.0 ** (-40.0 / 20.0) * np.sqrt((6000.0 - 400.0) / (FS / 2.0)) * 10.0 ** (10.0 / 20.0)
    at = 2.0
    for k in range(4):
        a, _, _ = H.tx(c, H.pack(2, 1, "DATA", k, bytes(range(k, k + 8))))
        a = H.chirps(a)
        a = a / np.sqrt(np.mean(a ** 2)) * sig_rms
        i = int(at * FS)
        if i + len(a) > len(x):
            break
        x[i:i + len(a)] += a
        at += len(a) / FS + 3.0
    return x


NOW_FN = C.CFUNCTYPE(C.c_double)
_now = NOW_FN(time.perf_counter)


def run(c, x, budget_s=0.0):
    out, lines = [], []
    on_pkt = H.PKT_FN(lambda u, p: out.append((p[0].seq, H.L.csl_type_name(p[0].type).decode(),
                                               bytes(p[0].data[:p[0].len]).hex(), p[0].errored)))
    on_log = H.LOG_FN(lambda u, s: lines.append(s.decode("utf-8", "replace")))
    err = C.create_string_buffer(200)
    r = H.L.csl_rx_new(C.byref(c), 1, on_pkt, on_log, None, err, len(err))
    assert r, err.value
    x = np.ascontiguousarray(x, np.float32)
    ptr = x.ctypes.data_as(C.POINTER(C.c_float))
    t0 = time.process_time()
    worst = 0.0
    i = 0
    while i < len(x):
        t1 = time.process_time()
        if budget_s > 0.0:
            H.L.csl_rx_deadline(r, time.perf_counter() + budget_s, _now)
            if H.L.csl_rx_pump(r) > 0:              # the GUI reads no more audio while the receiver has some queued
                worst = max(worst, time.process_time() - t1)
                continue
        H.L.csl_rx_feed(r, C.cast(C.byref(ptr.contents, i * 4), C.POINTER(C.c_float)), min(BLOCK, len(x) - i), 0)
        worst = max(worst, time.process_time() - t1)
        i += BLOCK
    H.L.csl_rx_deadline(r, 0.0, NOW_FN(0))
    H.L.csl_rx_drain(r)
    cpu = time.process_time() - t0
    H.L.csl_rx_free(r)
    return cpu, worst, out, lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("lib")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--case", default="all", choices=("idle", "traffic", "all"))
    ap.add_argument("--short", type=int, default=1)
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--rx-fs", type=int, default=0, help="csl_cfg.rx_fs: 16000 receives at 16 kHz, 0 at 48 kHz")
    ap.add_argument("--budget-ms", type=float, default=0.0, help="csl_rx_deadline per poll, as the GUI sets it; 0 = none")
    a = ap.parse_args()
    H.load(a.lib)
    H.L.csl_rx_deadline.argtypes = [C.c_void_p, C.c_double, NOW_FN]
    H.L.csl_rx_pump.restype = C.c_long
    H.L.csl_rx_pump.argtypes = [C.c_void_p]
    c = H.cfg(0.05, short_frames=a.short, rx_fs=a.rx_fs)
    cases = [("idle", noise(int(a.secs * FS), 0)), ("traffic", traffic(c, 1.5 * a.secs))]
    for name, x in cases:
        if a.case not in ("all", name):
            continue
        best = None
        for _ in range(a.reps):
            cpu, worst, out, lines = run(c, x, a.budget_ms / 1e3)
            if best is None or cpu < best[0]:
                best = (cpu, worst, out, lines)
        cpu, worst, out, lines = best
        dig = hashlib.sha1("\n".join(lines).encode()).hexdigest()[:12]
        print("%-8s %.3fx real time  cpu %.2f s for %.0f s  worst block %.0f ms  log %d lines %s  packets %d"
              % (name, cpu / (len(x) / FS), cpu, len(x) / FS, worst * 1e3, len(lines), dig, len(out)))
        for p in out:
            print("         ", p)


if __name__ == "__main__":
    main()
