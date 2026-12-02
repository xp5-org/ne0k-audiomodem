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

The div- scenarios are 1x2 receive diversity, iql_feed_div: every receive chain fades on its own, a few taps whose
gains wander with a 1.5 s coherence, and chain 2 starts later than chain 1, so the link has to line the two up.
div-off-fade is the one-antenna reference on the same fading, printed and not graded; div-mrc-fade and div-sel-fade
must deliver, line chain 2 up within 8 samples of its true skew and combine frames; div-mrc-dead2 has a chain 2 with
no signal on a flat channel and must deliver as one antenna does.

The stbc- scenarios are Alamouti transmit diversity, tx_div: each end sends on two TX chains through play2 and every TX
chain reaches every RX chain through its own fade.  stbc-2x1-flat and stbc-2x1-fade receive on one chain,
stbc-2x2-fade on two with MRC; stbc-2x1-tx2dead has a TX chain 2 that reaches nobody.  Each must deliver and
Alamouti decode frames at both ends, and in stbc-2x1-tx2dead both ends must read chain 2 at least 10 dB under chain 1.
"""
import ctypes as C
import sys
import zlib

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
                ("duplex_full", I), ("tx_rms", D), ("frame_ms", D), ("frame_max_ms", D), ("frame_min_bytes", I),
                ("div_mode", I), ("div_max_skew_s", D), ("tx_div", I), ("oneway", I)]


PLAY = C.CFUNCTYPE(I, VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long)
PLAY2 = C.CFUNCTYPE(I, VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long)
PEND = C.CFUNCTYPE(C.c_long, VP)
LOG = C.CFUNCTYPE(None, VP, C.c_char_p)
DELIV = C.CFUNCTYPE(None, VP, C.POINTER(C.c_ubyte), C.c_long)
SENT = C.CFUNCTYPE(None, VP, I, C.c_char_p)


class Io(C.Structure):
    _fields_ = [("u", VP), ("play", PLAY), ("play2", PLAY2), ("tx_pending", PEND), ("log", LOG), ("deliver", DELIV),
                ("sent", SENT)]


class Status(C.Structure):
    _fields_ = [("state", I), ("fail_reason", C.c_char * 160), ("tx_bits", I), ("rx_bits", I), ("rtd_s", D),
                ("sending", I), ("frames_ok", C.c_long), ("frames_bad", C.c_long), ("arq_ok", C.c_long),
                ("arq_fail", C.c_long), ("delivered", C.c_long), ("tx_frames", C.c_long), ("tx_probes", C.c_long),
                ("table_updates", C.c_long), ("capacity", I),
                ("tx_chunk", I), ("rx_chunk", I), ("tx_held", I), ("tx_frame_s", D), ("rx_frame_s", D),
                ("div_mode", I), ("div_locked", I), ("div_pick", I), ("div_skew", C.c_long), ("div_frames", C.c_long),
                ("div_rescued", C.c_long), ("div_dropped", C.c_long), ("div_fed", C.c_long), ("div_lag", C.c_long),
                ("div_snr0", D), ("div_snr1", D), ("tx_div", I), ("stbc_frames", C.c_long), ("stbc_p1_db", D),
                ("stbc_p2_db", D)]


L.iql_cfg_default.argtypes = [C.POINTER(Cfg), I, I, I]
L.iql_new.restype = VP
L.iql_new.argtypes = [C.POINTER(Cfg), C.POINTER(Io), C.c_char_p, I]
L.iql_start.argtypes = [VP, D]
L.iql_feed.argtypes = [VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long, I]
L.iql_feed_div.argtypes = [VP, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_long]
L.iql_poll.argtypes = [VP, D]
L.iql_poll.restype = I
L.iql_send.argtypes = [VP, C.c_char_p, C.c_long, C.c_char_p, I]
L.iql_get.argtypes = [VP, C.POINTER(Status)]
L.iql_free.argtypes = [VP]
UP, FAILED = 2, 3


class Node:
    def __init__(self, name, node, peer, fs, verbose, div_mode=0, tx_div=0):
        self.name, self.q, self.got, self.sent, self.logs = name, [], [], [], []
        self.q2 = []                                  # TX chain 2, tx_div: the same lengths as q
        self.cfg = Cfg()
        L.iql_cfg_default(C.byref(self.cfg), fs, node, peer)
        self.cfg.hs_timeout_s = 120.0
        self.cfg.div_mode = div_mode
        self.cfg.tx_div = tx_div
        self.verbose = verbose
        self._cb = (PLAY(self._play), PLAY2(self._play2) if tx_div else PLAY2(), PEND(self._pend), LOG(self._log),
                    DELIV(self._deliv), SENT(self._sent))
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

    def _play2(self, u, i, q, i2, q2, n):
        self._play(u, i, q, n)
        a = np.ctypeslib.as_array(i2, (n,)).astype(np.float64)
        b = np.ctypeslib.as_array(q2, (n,)).astype(np.float64)
        self.q2.append(a + 1j * b)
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

    def pop2(self, n):
        """chain 1 and chain 2 of the next n samples; chain 2 silent without tx_div"""
        if not self.cfg.tx_div:
            return self.pop(n), np.zeros(n, np.complex128)
        out2 = np.zeros(n, np.complex128)
        k = 0
        while k < n and self.q2:
            x = self.q2[0]
            m = min(n - k, len(x))
            out2[k:k + m] = x[:m]
            k += m
            if m == len(x):
                self.q2.pop(0)
            else:
                self.q2[0] = x[m:]
        return self.pop(n), out2

    def status(self):
        s = Status()
        L.iql_get(self.h, C.byref(s))
        return s


class Fade:
    """one receive chain's channel: taps whose complex gains wander as a Gauss-Markov process, coherence coh_s, mean
    power 1 over an exponential delay profile; dead: no signal at all, noise only"""

    def __init__(self, rng, fs, blk, taps=4, coh_s=1.5, dead=False):
        self.rng, self.dead = rng, dead
        self.pdp = np.exp(-0.7 * np.arange(taps))
        self.pdp /= self.pdp.sum()
        self.rho = np.exp(-blk / fs / coh_s)
        self.h = self._draw()
        self.tail = np.zeros(taps - 1, np.complex128)

    def _draw(self):
        return np.sqrt(self.pdp / 2) * (self.rng.standard_normal(len(self.pdp)) + 1j * self.rng.standard_normal(len(self.pdp)))

    def __call__(self, x):
        if self.dead:
            return np.zeros_like(x)
        self.h = self.rho * self.h + np.sqrt(1 - self.rho ** 2) * self._draw()
        z = np.concatenate([self.tail, x])
        y = np.convolve(z, self.h)[len(self.tail):len(self.tail) + len(x)]
        self.tail = z[-len(self.tail):]
        return y


def run(name, snr_db=25.0, cfo_hz=37.0, notch=None, msgs_a=(), msgs_b=(), verbose=False, fs=48000, limit_s=400.0,
        div=None):
    """div: dict(mode 0 / 1 MRC / 2 selection, skew_s chain 2 starts that late, fade True for a faded chain 1 and
    chain 2, dead2 True for a chain 2 with no signal, fade_seed, need_lock, ref True: printed, not graded; tx2 True
    for transmit diversity, every TX chain to every RX chain its own fade, tx2dead True for a TX chain 2 that reaches
    nobody); both nodes alike"""
    rng = np.random.default_rng(zlib.crc32(name.encode()))      # the same noise every run of a scenario
    dm = div.get("mode", 0) if div else 0
    tx2 = 1 if div and div.get("tx2") else 0
    a, b = Node("A", 1, 2, fs, verbose, dm, tx2), Node("B", 2, 1, fs, verbose, dm, tx2)
    blk = fs // 50
    t, k = 0.0, 0
    sig = a.cfg.tx_rms
    nstd = sig / (10 ** (snr_db / 20)) / np.sqrt(2)
    L.iql_start(a.h, 0.0); L.iql_start(b.h, 0.0)
    pend_a, pend_b = list(msgs_a), list(msgs_b)
    up_at = jam_at = None
    lw = None
    if div:
        frng = np.random.default_rng(div.get("fade_seed", 7))   # the fading alike for every mode of one family
        fades = {nd: (Fade(frng, fs, blk) if div.get("fade") else None,
                      Fade(frng, fs, blk, dead=div.get("dead2", False)) if div.get("fade") or div.get("dead2") else None)
                 for nd in (a, b)}
        skip2 = {a: int(div.get("skew_s", 0.0) * fs), b: int(div.get("skew_s", 0.0) * fs * 1.7)}
        if tx2:                                  # [TX chain][RX chain] at each receiving node
            def mk(dead=False):
                return Fade(frng, fs, blk, dead=dead) if div.get("fade") or dead else (lambda x: x)
            # TX chain 1's paths are the one-chain run's fades of the same seed, so the two compare draw for draw
            fades2 = {nd: [[fades[nd][0] or (lambda x: x), fades[nd][1] or (lambda x: x)],
                           [mk(div.get("tx2dead", False)), mk(div.get("tx2dead", False))]] for nd in (a, b)}
    while t < limit_s:
        (xa, xa2), (xb, xb2) = a.pop2(blk), b.pop2(blk)
        n0 = k * blk
        ph = np.exp(2j * np.pi * cfo_hz * (n0 + np.arange(blk)) / fs)
        ra, rb = xb * ph, xa * np.conj(ph)
        ra2, rb2 = xb2 * ph, xa2 * np.conj(ph)
        # notch[2] >= 0: seconds after the link came up; < 0: once the first message each way is through, so the
        # receivers' preferred table is the control one when the channel turns (a clean exchange ends with a STAT)
        jam_on = notch is not None and up_at is not None and (
            t >= up_at + notch[2] if notch[2] >= 0 else (len(a.sent) >= 1 and len(b.sent) >= 1))
        if jam_on and jam_at is None:
            jam_at = t
        if jam_on:
            ra, rb = _notch(ra, fs, notch, lw), _notch(rb, fs, notch, lw)
        if div and tx2:
            r2, y1 = {}, {}
            for nd, r, rr in ((a, ra, ra2), (b, rb, rb2)):
                F = fades2[nd]
                y1[nd] = F[0][0](r) + F[1][0](rr)
                r2[nd] = F[0][1](r) + F[1][1](rr) + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
            ra, rb = y1[a], y1[b]
        elif div:
            r2 = {}
            for nd, r in ((a, ra), (b, rb)):
                f1, f2 = fades[nd]
                r2[nd] = (f2(r) if f2 else r) + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
                if f1:
                    if nd is a:
                        ra = f1(r)
                    else:
                        rb = f1(r)
        ra = ra + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
        rb = rb + nstd * (rng.standard_normal(blk) + 1j * rng.standard_normal(blk))
        if div and dm:
            for nd in (a, b):
                x = r2[nd]
                if skip2[nd] > 0:                     # chain 2 not started yet
                    m = min(skip2[nd], len(x))
                    skip2[nd] -= m
                    x = x[m:]
                if len(x):
                    fi = np.ascontiguousarray(x.real, np.float32)
                    fq = np.ascontiguousarray(x.imag, np.float32)
                    L.iql_feed_div(nd.h, fi.ctypes.data_as(C.POINTER(C.c_float)), fq.ctypes.data_as(C.POINTER(C.c_float)), len(x))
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
    if div and dm:
        for nm, st in (("A", sa_), ("B", sb_)):
            print(f"  div {nm}: locked {st.div_locked} skew {st.div_skew} frames {st.div_frames} rescued {st.div_rescued} "
                  f"dropped {st.div_dropped} snr {st.div_snr0:.1f} / {st.div_snr1:.1f} dB pick {st.div_pick} lag {st.div_lag}")
        if div.get("need_lock", True):
            ok = ok and sa_.div_locked and sb_.div_locked and sa_.div_frames > 0 and sb_.div_frames > 0
            # the line-up comes from sync hits: a sample or two off is inside the window, the channel estimate takes it.
            # With tx2 each RX chain's sync may lock on either TX chain, and TX chain 2 is cyclically delayed by
            # cp_len / 8 samples, 8 here: the line-up may be off by that much more
            tol = 8 + (8 if tx2 else 0)
            ok = ok and abs(sa_.div_skew + int(div.get("skew_s", 0.0) * fs)) <= tol
            ok = ok and abs(sb_.div_skew + int(div.get("skew_s", 0.0) * fs * 1.7)) <= tol
    if tx2:
        for nm, st in (("A", sa_), ("B", sb_)):
            print(f"  stbc {nm}: frames {st.stbc_frames} tx1 {st.stbc_p1_db:.1f} dB tx2 {st.stbc_p2_db:.1f} dB")
        ok = ok and sa_.stbc_frames > 0 and sb_.stbc_frames > 0
        if div.get("tx2dead"):                   # the far end sees chain 2 missing
            ok = ok and sa_.stbc_p1_db - sa_.stbc_p2_db >= 10.0 and sb_.stbc_p1_db - sb_.stbc_p2_db >= 10.0
    if div and div.get("ref"):
        print(f"REF  {name}, not graded: {'delivered' if ok else 'not delivered'}")
        ok = True
    print(f"{'PASS' if ok else 'FAIL'} {name}: up {up_at}, t {t:.1f} s; A sent {a.sent} got {[len(g) for g in a.got]}; "
          f"B sent {b.sent} got {[len(g) for g in b.got]}; table updates A {sa_.table_updates} B {sb_.table_updates}; "
          f"frames ok/bad A {sa_.frames_ok}/{sa_.frames_bad} B {sb_.frames_ok}/{sb_.frames_bad}")
    if not ok and not verbose:
        for nd in (a, b):
            print(f"  -- {nd.name} log tail")
            for line in nd.logs[-25:]:
                print("    " + line)
    run.last = dict(up=up_at, t=t, frames_ok=sa_.frames_ok + sb_.frames_ok, frames_bad=sa_.frames_bad + sb_.frames_bad,
                    div_frames=sa_.div_frames + sb_.div_frames, rescued=sa_.div_rescued + sb_.div_rescued)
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
    # 1x2 receive diversity, mimo.rx_diversity: both ends faded, chain 2 independent and starting late
    "div-off-fade": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"faded reply" * 20,), div=dict(mode=0, fade=True, ref=True)),
    "div-mrc-fade": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"faded reply" * 20,),
                         div=dict(mode=1, fade=True, skew_s=0.37)),
    "div-sel-fade": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"faded reply" * 20,),
                         div=dict(mode=2, fade=True, skew_s=0.37)),
    "div-mrc-dead2": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"one antenna" * 20,),
                          div=dict(mode=1, dead2=True, skew_s=0.1, need_lock=False)),
    # Alamouti transmit diversity, mimo.tx_diversity: both TX chains of each end, every path its own fade
    "stbc-2x1-flat": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"two chains" * 20,), div=dict(mode=0, tx2=True)),
    "stbc-2x1-fade": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"faded reply" * 20,), div=dict(mode=0, tx2=True, fade=True)),
    "stbc-2x2-fade": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"faded reply" * 20,),
                          div=dict(mode=1, tx2=True, fade=True, skew_s=0.37)),
    "stbc-2x1-tx2dead": dict(snr_db=14.0, msgs_a=(MSG[:3000],), msgs_b=(b"one antenna" * 20,),
                             div=dict(mode=0, tx2=True, tx2dead=True)),
}

if __name__ == "__main__":
    want = [a for a in sys.argv[2:] if not a.startswith("-")] or list(SCEN)
    verbose = "-v" in sys.argv
    res = [run(n, verbose=verbose, **SCEN[n]) for n in want]
    print(f"{sum(res)}/{len(res)} PASS")
    sys.exit(0 if all(res) else 1)
