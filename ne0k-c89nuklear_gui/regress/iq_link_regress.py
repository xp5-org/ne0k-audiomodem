# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""iq_link.c, the complex-baseband OFDM link, in virtual time: two C nodes over a simulated I/Q channel.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared \
        -I$O -I../audiotestserver/tests/c -o /tmp/iq_link.so iq_link.c $O/ofdm_cx*.c $O/ofdm_cfg.c $O/ofdm_fft.c \
        $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c \
        ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/iq_link_regress.py /tmp/iq_link.so [scenario ...]

The channel: each node's queued TX, a block at a time, reaches the other end with a gain, a carrier offset, AWGN and,
per scenario, a notch over part of the band, 15 dB deep: the data's 64-QAM carriers there fail and the
QPSK control frames still decode; switched on after the link is up.  Checked: both ends negotiate, every
message is delivered whole, both ways; the notch scenario must also see a table update.
"""
import ctypes as C
import sys

import numpy as np

L = C.CDLL(sys.argv[1])
D, I, VP = C.c_double, C.c_int, C.c_void_p


class Cfg(C.Structure):
    _fields_ = [("node_id", I), ("peer_id", I), ("initiator", I), ("hs_timeout_s", D), ("fs", I), ("band_lo", D),
                ("band_hi", D), ("n_fft", I), ("cp_ratio", D), ("taper_ms", D), ("pilot_spacing", I), ("dc_null", I),
                ("sync_period", I), ("ecc_bytes", I), ("chunk_bytes", I), ("ctl_chunk_bytes", I), ("seq_bytes", I),
                ("ctl_repeat_s", D), ("frame_gap_ms", D), ("gapless", I), ("fec", I), ("max_cfo_bins", I),
                ("sc_threshold", D), ("sc_ncc_min", D), ("window_late", I), ("track", I), ("iterate", I),
                ("iterate_win", I), ("erasures", I), ("default_bits", I), ("max_bits", I), ("probe_syms", I),
                ("meas_syms", I), ("snr_margin_db", D), ("max_rtd_s", D), ("reprobe_s", D), ("arq_rounds", I),
                ("duplex_full", I), ("tx_rms", D)]


PLAY = C.CFUNCTYPE(I, VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long)
PEND = C.CFUNCTYPE(C.c_long, VP)
LOG = C.CFUNCTYPE(None, VP, C.c_char_p)
DELIV = C.CFUNCTYPE(None, VP, C.POINTER(C.c_ubyte), C.c_long)
SENT = C.CFUNCTYPE(None, VP, I, C.c_char_p)


class Io(C.Structure):
    _fields_ = [("u", VP), ("play", PLAY), ("tx_pending", PEND), ("log", LOG), ("deliver", DELIV), ("sent", SENT)]


class Status(C.Structure):
    _fields_ = [("state", I), ("fail_reason", C.c_char * 160), ("tx_bits", I), ("rx_bits", I), ("rtd_s", D),
                ("sending", I), ("frames_ok", C.c_long), ("frames_bad", C.c_long), ("arq_ok", C.c_long),
                ("arq_fail", C.c_long), ("delivered", C.c_long), ("tx_frames", C.c_long), ("tx_probes", C.c_long),
                ("table_updates", C.c_long), ("capacity", I)]


L.iql_cfg_default.argtypes = [C.POINTER(Cfg), I, I, I]
L.iql_new.restype = VP
L.iql_new.argtypes = [C.POINTER(Cfg), C.POINTER(Io), C.c_char_p, I]
L.iql_start.argtypes = [VP, D]
L.iql_feed.argtypes = [VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long, I]
L.iql_poll.argtypes = [VP, D]
L.iql_poll.restype = I
L.iql_send.argtypes = [VP, C.c_char_p, C.c_long, C.c_char_p, I]
L.iql_get.argtypes = [VP, C.POINTER(Status)]
L.iql_free.argtypes = [VP]
UP, FAILED = 2, 3


class Node:
    def __init__(self, name, node, peer, fs, verbose):
        self.name, self.q, self.got, self.sent, self.logs = name, [], [], [], []
        self.cfg = Cfg()
        L.iql_cfg_default(C.byref(self.cfg), fs, node, peer)
        self.cfg.hs_timeout_s = 120.0
        self.verbose = verbose
        self._cb = (PLAY(self._play), PEND(self._pend), LOG(self._log), DELIV(self._deliv), SENT(self._sent))
        self.io = Io(None, *self._cb)
        err = C.create_string_buffer(200)
        self.h = L.iql_new(C.byref(self.cfg), C.byref(self.io), err, 200)
        if not self.h:
            raise SystemExit(f"{name}: iql_new: {err.value.decode()}")

    def _play(self, u, i, q, n):
        a = np.ctypeslib.as_array(i, (n,)).astype(np.float64)
        b = np.ctypeslib.as_array(q, (n,)).astype(np.float64)
        self.q.append(a + 1j * b)
        return 0

    def _pend(self, u):
        return int(sum(len(x) for x in self.q))

    def _log(self, u, m):
        s = m.decode(errors="replace")
        self.logs.append(s)
        if self.verbose:
            print(f"  [{self.name}] {s}")

    def _deliv(self, u, d, n):
        self.got.append(bytes(np.ctypeslib.as_array(d, (n,))) if n else b"")

    def _sent(self, u, ok, why):
        self.sent.append((bool(ok), why.decode(errors="replace")))

    def pop(self, n):
        out = np.zeros(n, np.complex128)
        k = 0
        while k < n and self.q:
            x = self.q[0]
            m = min(n - k, len(x))
            out[k:k + m] = x[:m]
            k += m
            if m == len(x):
                self.q.pop(0)
            else:
                self.q[0] = x[m:]
        return out

    def status(self):
        s = Status()
        L.iql_get(self.h, C.byref(s))
        return s


def run(name, snr_db=25.0, cfo_hz=37.0, notch=None, msgs_a=(), msgs_b=(), verbose=False, fs=48000, limit_s=400.0):
    rng = np.random.default_rng(abs(hash(name)) % 2 ** 32)
    a, b = Node("A", 1, 2, fs, verbose), Node("B", 2, 1, fs, verbose)
    blk = fs // 50
    t, k = 0.0, 0
    sig = a.cfg.tx_rms
    nstd = sig / (10 ** (snr_db / 20)) / np.sqrt(2)
    L.iql_start(a.h, 0.0); L.iql_start(b.h, 0.0)
    pend_a, pend_b = list(msgs_a), list(msgs_b)
    up_at = jam_at = None
    lw = None
    while t < limit_s:
        xa, xb = a.pop(blk), b.pop(blk)
        n0 = k * blk
        ph = np.exp(2j * np.pi * cfo_hz * (n0 + np.arange(blk)) / fs)
        ra, rb = xb * ph, xa * np.conj(ph)
        # notch[2] >= 0: seconds after the link came up; < 0: once the first message each way is through, so the
        # receivers' preferred table is the control one when the channel turns (a clean exchange ends with a STAT)
        jam_on = notch is not None and up_at is not None and (
            t >= up_at + notch[2] if notch[2] >= 0 else (len(a.sent) >= 1 and len(b.sent) >= 1))
        if jam_on and jam_at is None:
            jam_at = t
        if jam_on:
            ra, rb = _notch(ra, fs, notch, lw), _notch(rb, fs, notch, lw)
        ra = ra + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
        rb = rb + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
        for nd, r in ((a, ra), (b, rb)):
            fi = np.ascontiguousarray(r.real, np.float32)
            fq = np.ascontiguousarray(r.imag, np.float32)
            L.iql_feed(nd.h, fi.ctypes.data_as(C.POINTER(C.c_float)), fq.ctypes.data_as(C.POINTER(C.c_float)), blk, 0)
        k += 1
        t = k * blk / fs
        sa, sb = L.iql_poll(a.h, t), L.iql_poll(b.h, t)
        if sa == UP and sb == UP and up_at is None:
            up_at = t
            print(f"  up at {t:.1f} s: A tx {a.status().tx_bits} rx {a.status().rx_bits}, B tx {b.status().tx_bits} rx "
                  f"{b.status().rx_bits} bits/sym, rtd A {a.status().rtd_s:.2f} B {b.status().rtd_s:.2f}")
        first = notch is not None and notch[2] < 0 and (len(a.sent) < 1 or len(b.sent) < 1)
        if up_at is not None and (notch is None or first or (jam_at is not None and t >= jam_at + 0.5)):
            for nd, pend in ((a, pend_a), (b, pend_b)):
                if first and len(nd.sent) >= 1:
                    continue                  # the rest waits for the channel to turn
                if pend and not nd.status().sending and len(nd.sent) == (len(msgs_a) if nd is a else len(msgs_b)) - len(pend):
                    err = C.create_string_buffer(160)
                    if L.iql_send(nd.h, pend[0], len(pend[0]), err, 160) == 0:
                        pend.pop(0)
            if (not pend_a and not pend_b and len(a.sent) == len(msgs_a) and len(b.sent) == len(msgs_b)
                    and not a.status().sending and not b.status().sending):
                break
    sa_, sb_ = a.status(), b.status()
    ok = (up_at is not None and b.got == list(msgs_a) and a.got == list(msgs_b)
          and all(s[0] for s in a.sent + b.sent))
    if notch is not None:
        ok = ok and (sa_.table_updates + sb_.table_updates) > 0
    print(f"{'PASS' if ok else 'FAIL'} {name}: up {up_at}, t {t:.1f} s; A sent {a.sent} got {[len(g) for g in a.got]}; "
          f"B sent {b.sent} got {[len(g) for g in b.got]}; table updates A {sa_.table_updates} B {sb_.table_updates}; "
          f"frames ok/bad A {sa_.frames_ok}/{sa_.frames_bad} B {sb_.frames_ok}/{sb_.frames_bad}")
    if not ok and not verbose:
        for nd in (a, b):
            print(f"  -- {nd.name} log tail")
            for line in nd.logs[-25:]:
                print("    " + line)
    L.iql_free(a.h); L.iql_free(b.h)
    return ok


def _notch(x, fs, notch, _):
    lo, hi, _t, depth = notch
    X = np.fft.fft(x)
    f = np.fft.fftfreq(len(x), 1.0 / fs)
    X[(f >= lo) & (f <= hi)] *= 10 ** (-depth / 20)
    return np.fft.ifft(X)


MSG = bytes((i * 31 + 7) & 0xFF for i in range(5000))
SCEN = {
    "neg": dict(),
    "data": dict(msgs_a=(MSG, b"second"), msgs_b=(b"reply from B" * 20,)),
    "lowsnr": dict(snr_db=12.0, msgs_a=(MSG[:3000],), msgs_b=(b"low snr reply",)),
    "notch-after-ctl": dict(notch=(-12000.0, 3000.0, -1.0, 22.0), msgs_a=(b"clean first", MSG[:1500]),
                            msgs_b=(b"clean reply", b"y" * 1800)),
    "notch": dict(notch=(-12000.0, 3000.0, 1.0, 15.0), msgs_a=(MSG, MSG[:2500], MSG[:1000]), msgs_b=(b"x" * 900,)),
}

if __name__ == "__main__":
    want = [a for a in sys.argv[2:] if not a.startswith("-")] or list(SCEN)
    verbose = "-v" in sys.argv
    res = [run(n, verbose=verbose, **SCEN[n]) for n in want]
    print(f"{sum(res)}/{len(res)} PASS")
    sys.exit(0 if all(res) else 1)
