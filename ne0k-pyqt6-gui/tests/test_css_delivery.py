# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""When the live CSS receiver (engine/css_longrx.py) hands a packet up, and how often: the delivery-latency rules
of the always-on receiver, PLAN.md "CSS always-on receiver" D1-D5, test cases T1-T5.

- A header-only frame (REQ, ACK, BEACON) is a whole packet: the short-geometry scanner delivers it the moment it
  reads it, not when the transmission ends.
- The main scanner never waits on the short one: a main-geometry DATA comes out end_syms after its own frame ends,
  whatever the short scanner's transmission is doing.
- A transmission ends end_syms weak symbols after the frame's real end (the decoder's end_sym), on each scanner
  with its own frame length, also when a tier 3 refit moved the frame.
- One transmission is one delivery, whichever scanners read it.

Latency is measured in audio: the receiver is fed in 100 ms blocks and each block is drained before the next, so
the samples fed when a packet comes out, minus the sample its signal ended on, is its delay on a real-time link."""
import dataclasses
import threading
import time

import numpy as np
import pytest
from scipy.signal import butter, sosfilt

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000
BLOCK = 4800
C = CssConfig(symbol_dur=0.05, node_id=1, peer_id=2)          # chunk_size 8, short_frames on
PEER = dataclasses.replace(C, node_id=2, peer_id=1)
LEVEL = 0.5


def _cm():
    _, cm, _ = cl._imports()
    return cm


def _pkt(mtype, seq, payload=b"", dst=1, short=None, src=PEER):
    """(pcm, key) for one packet from node 2; key is what its Decoded must carry."""
    cm = _cm()
    raw = cm.pack_packet(src.node_id, dst, mtype, seq % 16, payload)
    pcm = cl.encode_packet(src, raw, f"t_{mtype}_{seq}_{len(payload)}_{short}", short=short)
    return pcm.astype(np.float32) * LEVEL, (src.node_id, dst, seq % 16, cm.TYPE_NAMES[mtype], bytes(payload))


def _span(pcm):
    """First and one-past-last sample of the chirps (the encoder pads its output with silence)."""
    nz = np.flatnonzero(np.abs(pcm) > 1e-4)
    return int(nz[0]), int(nz[-1]) + 1


def _chirps(pcm):
    a, b = _span(pcm)
    return pcm[a:b]


def _wideband(n, rms, seed):
    """OFDM-like: Gaussian, flat across the CSS band, at the frame's level."""
    sos = butter(8, [C.f_min, C.f_max], "bandpass", fs=FS, output="sos")
    y = sosfilt(sos, np.random.default_rng(seed).standard_normal(n + FS))[FS:]
    return (y * rms / np.sqrt(np.mean(y ** 2))).astype(np.float32)


class _Rx:
    """One CssLongRx at node 1 with both geometries, recording each delivery with the samples fed at that moment
    and each transmission's close (scanner, first, last sample)."""

    def __init__(self, c=C):
        cm = _cm()
        import css_decoder
        self.out, self.lines, self.closed = [], [], []
        self.rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=c.node_id, hear_own=False,
                            log=self.lines.append, emit=self._emit, emit_link=lambda *a: None,
                            decoded_cls=Decoded, unpack=cm.unpack_packet, decoder_mod=lambda: css_decoder,
                            work=cl._work, stop_event=threading.Event())
        real = self.rx._burst_done

        def done(sc, b, real=real):
            self.closed.append((sc.tag, b.a0, b.a1))
            real(sc, b)
        self.rx._burst_done = done

    def _emit(self, d):
        self.out.append((d, self.rx.fed))

    def run(self, x, own=(), pace=True):
        """Feed x in 100 ms blocks; ``own``: (a, b) sample spans this node was transmitting (tx_active)."""
        for i in range(0, len(x), BLOCK):
            tx = any(a < i + BLOCK and i < b for a, b in own)
            self.rx.feed(x[i:i + BLOCK], tx)
            if pace:
                self.drain()
        self.rx.stop(drain=True)
        return self

    def drain(self):
        for s in self.rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                time.sleep(0.001)
        t = time.monotonic()
        while not self.rx._fin_q.empty() and time.monotonic() - t < 30:
            time.sleep(0.001)

    @staticmethod
    def key(d):
        return d.src, d.dst, d.seq, d.type_name, bytes(d.payload)

    def got(self, key):
        return [(d, fed) for d, fed in self.out if self.key(d) == key]

    def chunk_lines(self, tag):
        return [l for l in self.lines if l.startswith("css rx chunk ") and f"[{tag}]" in l]

    def why(self):
        return ([(self.key(d), d.ok, fed) for d, fed in self.out],
                [l for l in self.lines if l.startswith("css rx") or "tier" in l or "RESCAN" in l][-20:])


def _end_s(rx):
    """Audio a transmission takes to close after its frame: end_syms weak symbols."""
    return rx.end_syms * rx.sps_eff / FS



# -- T2 (D2): a header-only frame after silence is read live and handed up at once ----------------------------------

@pytest.mark.parametrize("before", ["silence", "noise", "own_tx"])
def test_a_header_only_frame_after_silence_is_read_live_and_handed_up_at_once(before):
    """A REQ after exact digital silence, after 1e-3 noise, and right after this node's own transmission (the RX
    path zeroes its own TX, but the chirp tracker still hears it): decoded LIVE by the short scanner (source mf, no tier 3
    refit) and delivered less than 1 s after its last chirp."""
    pcm, key = _pkt(_cm().TYPE_OFDM_HS_REQ, 5)
    req = _chirps(pcm)
    lead = 6 * FS if before == "own_tx" else 2 * FS          # room for our own 3.6 s ACK in front
    x = np.concatenate([np.zeros(lead, np.float32), req, np.zeros(6 * FS, np.float32)])
    own = ()
    if before == "noise":
        x += np.random.default_rng(1).standard_normal(len(x)).astype(np.float32) * 1e-3
    elif before == "own_tx":
        mine = _chirps(_pkt(_cm().TYPE_ACK, 3, dst=2, src=C)[0])
        a = lead - len(mine) - FS // 10                       # our ACK ends 0.1 s before the peer's REQ starts
        x[a:a + len(mine)] = mine
        own = ((a, a + len(mine)),)
    h = _Rx().run(x, own)
    got = h.got(key)
    assert len(got) == 1, h.why()
    late = (got[0][1] - (lead + len(req))) / FS
    assert late < 1.0, (late, h.why())
    short = [l for l in h.chunk_lines("short") if l.startswith("css rx chunk 0 ")]
    assert short and " via mf " in short[0], (short, h.why())


# -- T3 (D3): every packet type, in each geometry, is one delivery with the bytes sent --------------------------------

def _t3_cases():
    cm = _cm()
    out = []
    for name, mtype, dst in (("BEACON", cm.TYPE_BEACON, cm.BROADCAST_ID), ("ACK", cm.TYPE_ACK, 1),
                             ("REQ", cm.TYPE_OFDM_HS_REQ, 1)):
        out += [(f"{name}-short", mtype, dst, b"", None), (f"{name}-main", mtype, dst, b"", False)]
    for n in (1, 6, 8):                     # one frame with room to spare, one full frame, two frames
        out.append((f"DATA{n}", cm.TYPE_DATA, 1, bytes(range(0x41, 0x41 + n)), None))
    return out


def _t3_params():
    for case in _t3_cases():
        for after in ("zeros", "noise", "frame"):
            yield pytest.param(case, after, id=f"{case[0]}-{after}")


@pytest.mark.parametrize("case,after", _t3_params())
def test_every_packet_type_in_each_geometry_is_one_delivery(case, after):
    """D3: the main and short geometries are not CRC-separable (a short frame through the main geometry is
    hdr|crc|00.. with a zero CRC field, which CRC-16 passes).  Whatever reads it, a packet is handed up exactly
    once, with the bytes sent -- followed by zeros, by noise, or by another packet right after it."""
    _, mtype, dst, payload, short = case
    pcm, key = _pkt(mtype, 4, payload, dst=dst, short=short)
    parts = [np.zeros(2 * FS, np.float32), pcm]
    keys = [key]
    if after == "frame":
        nxt, k2 = _pkt(_cm().TYPE_DATA, 9, b"next!")
        a, _ = _span(nxt)
        parts.append(nxt[a:])
        keys.append(k2)
    parts.append(np.zeros(6 * FS, np.float32))
    x = np.concatenate(parts)
    if after == "noise":
        e = 2 * FS + _span(pcm)[1]
        x[e:] += np.random.default_rng(2).standard_normal(len(x) - e).astype(np.float32) * 0.02
    h = _Rx().run(x, pace=False)
    got = sorted((h.key(d) for d, _ in h.out), key=str)
    assert got == sorted(keys, key=str), h.why()
    assert all(d.ok for d, _ in h.out), h.why()


# -- T4 (D5): an ACK right before a wideband burst, then DATA: neither is held back ----------------------------------

def _ack_burst_data():
    """An ACK, then with no silence an OFDM-like wideband burst at its level (the handshake that follows it), then a
    main-geometry DATA, then silence.  Returns the receiver run over it and the end sample of the ACK and the DATA."""
    cm = _cm()
    ack, kack = _pkt(cm.TYPE_ACK, 7)
    data, kdata = _pkt(cm.TYPE_DATA, 8, b"after the burst")
    ack, data = _chirps(ack), _chirps(data)
    burst = _wideband(4 * FS, float(np.sqrt(np.mean(ack ** 2))), 3)
    lead = 2 * FS
    x = np.concatenate([np.zeros(lead, np.float32), ack, burst, data, np.zeros(6 * FS, np.float32)])
    ack_end = lead + len(ack)
    return _Rx().run(x), kack, ack_end, kdata, ack_end + len(burst) + len(data)


def test_an_ack_followed_at_once_by_a_wideband_burst_comes_out_within_1_s():
    """The burst reads as strong symbols and keeps both scanners' transmissions open: the short scanner must still
    hand the ACK up the moment it reads it, within 1 s of its last chirp (2026-11-19: the bystander never heard the
    ACK, its hold ran out)."""
    h, kack, ack_end, _, _ = _ack_burst_data()
    ga = h.got(kack)
    assert len(ga) == 1, h.why()
    assert (ga[0][1] - ack_end) / FS < 1.0, ((ga[0][1] - ack_end) / FS, h.why())


def test_the_data_after_an_ack_and_a_wideband_burst_comes_out_end_syms_after_it_ok():
    """The main-geometry DATA after the burst comes out end_syms + 1 s after its last chirp, ok: nothing that
    happened before it in the same transmission holds it back or marks it (2026-11-19: DATA waited for the short
    scanner's transmission to close).  The main scanner's false frame over the ACK and the burst fails CRC; the
    decoder then finds the DATA's preamble inside that frame's window (css_decoder _lost_window_preamble) instead
    of a tier 4 re-scan of the whole transmission."""
    h, _, _, kdata, data_end = _ack_burst_data()
    gd = h.got(kdata)
    assert len(gd) == 1, h.why()
    late = (gd[0][1] - data_end) / FS
    assert late < _end_s(h.rx) + 1.0, (late, _end_s(h.rx), h.why())
    assert gd[0][0].ok, h.why()


# -- T5 (D5): a refit frame then weak symbols: each scanner closes end_syms after the frame's real end ----------------

@pytest.mark.parametrize("after", [
    "zeros",
    "noise"])     # after a strong frame the whitener makes noise read strong; css_longrx.END_DROP_DB counts it weak
def test_after_a_refit_frame_each_scanner_closes_end_syms_after_the_frame_really_ended(after):
    """A REQ with four up-chirps in front of it, then silence or weak noise.  Four 1s and the training run-in spell
    11/13 of Barker-13 inside the run-in, so the live lock is early and a tier 3 refit reads the frame, end_sym
    carrying the refit's offset; exact digital silence did the same before D2 was fixed.  Each scanner must close
    its transmission end_syms weak symbols after the frame really ended, by its own frame length, not a whole frame
    period later (2026-11-19: refit_off+20 left the burst open ~7 s and the REQ/ACK late)."""
    req = _chirps(_pkt(_cm().TYPE_OFDM_HS_REQ, 2)[0])
    eff = int(FS * C.symbol_dur) + int(round(int(FS * C.symbol_dur) * C.symbol_gap_frac))
    lead = 2 * FS
    up = np.concatenate([req[:eff - (eff - int(FS * C.symbol_dur))], np.zeros(eff - int(FS * C.symbol_dur), np.float32)])
    x = np.concatenate([np.zeros(lead - 4 * eff, np.float32), np.tile(up, 4), req, np.zeros(10 * FS, np.float32)])
    if after == "noise":
        e = lead + len(req)
        x[e:] += np.random.default_rng(4).standard_normal(len(x) - e).astype(np.float32) * 2e-3
    h = _Rx().run(x)
    got = [h.key(d) for d, _ in h.out]
    assert len(got) == 1 and got[0][3] == "OFDM_HS_REQ", h.why()
    assert any("refit" in l for l in h.chunk_lines("short")), ("precondition: a refit frame", h.why())
    rx = h.rx
    for sc in rx.scanners:
        mine = [c for c in h.closed if c[0] == sc.tag]
        assert mine, (sc.tag, h.closed, h.why())
        real_end = lead + sc.frame_syms * rx.sps_eff     # the frame starts at the first chirp
        over = (mine[0][2] - real_end) / rx.sps_eff
        assert over <= rx.end_syms + 4, (sc.tag, over, rx.end_syms, h.closed, h.why())


# -- T1 (D1, D4): several receivers in one process keep up with real time --------------------------------------------

def _feed_live(rxs, streams, seconds):
    """Feed every receiver its stream in 100 ms blocks on the wall clock, as the RX threads of nodes in one process
    do.  Returns the wall time each block was fed and per receiver its worst backlog (after the first 2 s) and the
    audio time it was seen at."""
    t0 = time.monotonic()
    fed_at, worst = [], [(0.0, 0.0)] * len(rxs)
    for k, i in enumerate(range(0, int(seconds * FS), BLOCK)):
        while time.monotonic() < t0 + k * BLOCK / FS:
            time.sleep(0.002)
        for r, x in zip(rxs, streams):
            r.rx.feed(x[i:i + BLOCK], False)
        fed_at.append(time.monotonic())
        if i >= 2 * FS:
            for j, r in enumerate(rxs):
                worst[j] = max(worst[j], (max(r.rx.fed - s.read_abs for s in r.rx.scanners) / FS, i / FS))
    return fed_at, worst


class _LiveRx(_Rx):
    def _emit(self, d):
        self.out.append((d, time.monotonic()))


@pytest.mark.parametrize("mf", [
    pytest.param("numpy", marks=pytest.mark.xfail(strict=True, reason=(
        "D1/D4 open: with the numpy matched filter every receiver in the process, the idle ones too, falls 4-5 s "
        "behind when the pair's first frame arrives (GIL)"))),
    pytest.param("c", marks=pytest.mark.xfail(strict=False, reason=(
        "D1/D4 open: with the C matched filter the pair still falls 1.0-1.4 s behind while the main scanner "
        "re-scans a header-only frame it read through its own geometry (2026-11-25, manager)")))])
def test_five_receivers_in_one_process_keep_up_and_deliver_on_time(mf, monkeypatch):
    """Three idle receivers on silence and a pair exchanging REQ / ACK / DATA at 0.05 s symbols, all in one process
    on the wall clock (the pytest mesh fixtures, a hub).  Every scanner stays within 1 s of real time, and each
    header-only packet comes out within 1.5 s of its last chirp (D1: a receiver behind the 3-node fixture fell up
    to ~100 s behind; CSS_MF_BACKEND=c made it worse, so both matched filters are run)."""
    if mf == "c":
        monkeypatch.setenv("CSS_MF_BACKEND", "c")
    else:
        monkeypatch.delenv("CSS_MF_BACKEND", raising=False)
    cm = _cm()
    req, kreq = _pkt(cm.TYPE_OFDM_HS_REQ, 1)
    ack, kack = _pkt(cm.TYPE_ACK, 1, dst=2, src=C)
    data, kdata = _pkt(cm.TYPE_DATA, 2, b"payload")
    req, ack, data = _chirps(req), _chirps(ack), _chirps(data)
    secs = 25.0                                                # DATA is 2 frames, 12.3 s
    n = int(secs * FS)
    rng = np.random.default_rng(6)
    a = rng.standard_normal(n).astype(np.float32) * 1e-3       # node 1 hears node 2: REQ at 1 s, DATA at 9 s
    b = rng.standard_normal(n).astype(np.float32) * 1e-3       # node 2 hears node 1: ACK at 5.5 s
    ends = {}
    for x, sig, at, key in ((a, req, 1.0, kreq), (b, ack, 5.5, kack), (a, data, 9.0, kdata)):
        i = int(at * FS)
        x[i:i + len(sig)] += sig
        ends[key] = i + len(sig)
    rxs = [_LiveRx(), _LiveRx(dataclasses.replace(C, node_id=2, peer_id=1))] + [_LiveRx() for _ in range(3)]
    silent = np.zeros(n, np.float32)
    try:
        fed_at, worst = _feed_live(rxs, [a, b, silent, silent, silent], secs)
        time.sleep(1.0)
    finally:
        for r in rxs:
            r.rx.stop()
    assert max(w for w, _ in worst) < 1.0, ("worst scanner lag (s) per receiver, at audio time (s)", worst)
    for r, key in ((rxs[0], kreq), (rxs[1], kack)):
        got = r.got(key)
        assert len(got) == 1, (key, r.why())
        late = got[0][1] - fed_at[(ends[key] - 1) // BLOCK]
        assert late < 1.5, (key, late, r.why())
    assert len(rxs[0].got(kdata)) == 1, rxs[0].why()
    assert not any(r.out for r in rxs[2:]), [r.why() for r in rxs[2:]]


@pytest.mark.parametrize("sym", [0.05, 0.15, 0.5])
def test_one_receiver_costs_well_under_a_core(sym):
    """CPU budget: one receiver (both geometries, tracker) over 60 s of weak noise, fed as fast as it reads.  Several
    run in one process under the GIL, so each must cost a small fraction of a core (D4)."""
    c = dataclasses.replace(C, symbol_dur=sym)
    x = (np.random.default_rng(7).standard_normal(60 * FS) * 1e-3).astype(np.float32)
    h = _Rx(c)
    t, w = time.process_time(), time.monotonic()
    h.run(x, pace=False)
    cpu = time.process_time() - t
    print(f"css rx budget sym={sym}: {cpu:.1f} s CPU per 60 s of audio ({cpu / 60:.0%} of a core), "
          f"{time.monotonic() - w:.1f} s wall")
    assert not h.out, h.why()
    assert cpu / 60 < BUDGET[sym], (sym, cpu / 60)


# measured 2026-11-25 on the manager, numpy MF: 11 %, 13 %, 20 % of a core; about twice that is the budget
BUDGET = {0.05: 0.25, 0.15: 0.25, 0.5: 0.4}
