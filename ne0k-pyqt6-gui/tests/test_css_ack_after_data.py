# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""An ACK that follows a peer's DATA closely, through a room tail: the live CSS receiver (engine/css_longrx.py)
must hand it up within 1 s of its last chirp.

Laptop symbol length 0.15 s.  A one-frame DATA from node 2, a room tail (exponential reverb plus noise), and
an ACK from node 2 starting 0.5 s after the DATA's last chirp.  The short-geometry scanner's frame is 40
payload symbols, the main frame's 88: after the DATA's preamble the short scanner collects 40 symbols, fails
CRC, and goes back to the Barker search for the remaining 48 payload symbols of the DATA frame.  Those are
real chirps, strong, and some payloads spell Barker-13 within the match tolerance: the scanner locks a
preamble a few symbols before the DATA ends and collects 40 symbols from it.  An ACK whose preamble ends
inside those 40 symbols is never searched for, the false frame fails CRC, and the tier 3 re-scan only
looks one symbol either side of the false lock.  The ACK is lost.

Latency is measured in audio: the receiver is fed in 100 ms blocks and each block is drained before the next."""
import dataclasses
import threading
import time

import numpy as np
import pytest
from scipy.signal import fftconvolve

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000
BLOCK = 4800
C = CssConfig(symbol_dur=0.15, node_id=1, peer_id=2)          # chunk_size 8, short_frames on
PEER = dataclasses.replace(C, node_id=2, peer_id=1)
LEVEL = 0.5


def _cm():
    return cl._imports()[1]


def _pkt(mtype, seq, payload=b""):
    """(chirps, key) for one packet from node 2 to node 1, the encoder's silence padding cut off."""
    cm = _cm()
    raw = cm.pack_packet(PEER.node_id, C.node_id, mtype, seq, payload)
    pcm = cl.encode_packet(PEER, raw, f"ackdata_{mtype}_{seq}_{payload.hex()}").astype(np.float32) * LEVEL
    nz = np.flatnonzero(np.abs(pcm) > 1e-4)
    return pcm[nz[0]:nz[-1] + 1], (PEER.node_id, C.node_id, seq, cm.TYPE_NAMES[mtype], bytes(payload))


def _room(x, rt60, seed):
    """x through a room: the direct path plus an exponential reverb tail, then a -50 dBFS noise floor."""
    rng = np.random.default_rng(seed)
    y = x
    if rt60 > 0:
        t = np.arange(int(1.5 * rt60 * FS)) / FS
        ir = rng.standard_normal(len(t)) * 10 ** (-3 * t / rt60)
        ir *= 0.5 / np.sqrt(np.sum(ir ** 2))
        ir[0] = 1.0
        y = fftconvolve(x, ir)[:len(x)]
    return (y + rng.standard_normal(len(x)) * 3e-3).astype(np.float32)


class _Rx:
    """One CssLongRx at node 1, both geometries; each delivery with the samples fed when it came out."""

    def __init__(self):
        import css_decoder
        self.out, self.lines = [], []
        self.rx = CssLongRx(C, cl._info(C), cl._info(C, short=True), node_id=C.node_id, hear_own=False,
                            log=self.lines.append, emit=lambda d: self.out.append((d, self.rx.fed)),
                            emit_link=lambda *a: None, decoded_cls=Decoded, unpack=_cm().unpack_packet,
                            decoder_mod=lambda: css_decoder, work=cl._work, stop_event=threading.Event())

    def run(self, x):
        for i in range(0, len(x), BLOCK):
            self.rx.feed(x[i:i + BLOCK], False)
            self._drain()
        self.rx.stop(drain=True)
        return self

    def _drain(self):
        for s in self.rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                time.sleep(0.001)

    def got(self, key):
        return [(d, fed) for d, fed in self.out
                if (d.src, d.dst, d.seq, d.type_name, bytes(d.payload)) == key]

    def why(self):
        return ([(d.type_name, d.seq, d.ok, fed / FS) for d, fed in self.out],
                [l for l in self.lines if l.startswith("css rx") or "RESCAN" in l or "tier" in l][-12:])


@pytest.mark.parametrize("payload,gap_s,rt60", [
    pytest.param(b"hi", 0.5, 0.3, id="hi-0.5s-room"),
    pytest.param(b"hi", 0.5, 0.0, id="hi-0.5s-no-reverb"),
    pytest.param(b"hi", 0.2, 0.3, id="hi-0.2s-room"),
    pytest.param(b"hi", 0.8, 0.3, id="hi-0.8s-room"),
    pytest.param(b"test", 0.5, 0.3, id="test-0.5s-room"),
    pytest.param(b"ping", 0.5, 0.3, id="ping-0.5s-room"),
    pytest.param(b"hi", 1.0, 0.3, id="hi-1.0s-room"),
])
def test_an_ack_after_a_peer_data_and_a_room_tail_comes_out_within_1_s(payload, gap_s, rt60):
    """The ACK starts gap_s after the DATA's last chirp and must come out once, within 1 s of its own last
    chirp.  The false lock comes from the DATA's own payload, so which payloads lock falsely depends on their
    bits (hi and test do, ping does not); at 1 s the ACK's preamble ends after the false frame's 40 symbols.
    When the false frame fails CRC the decoder searches the symbols it collected for a real preamble and
    resumes collecting after it (css_decoder _lost_window_preamble)."""
    cm = _cm()
    data, kdata = _pkt(cm.TYPE_DATA, 3, payload)
    ack, kack = _pkt(cm.TYPE_ACK, 3)
    lead, gap = 2 * FS, int(gap_s * FS)
    x = np.zeros(lead + len(data) + gap + len(ack) + 6 * FS, np.float32)
    x[lead:lead + len(data)] = data
    a0 = lead + len(data) + gap
    x[a0:a0 + len(ack)] = ack
    h = _Rx().run(_room(x, rt60, 1))
    got = h.got(kack)
    assert len(got) == 1, h.why()
    late = (got[0][1] - (a0 + len(ack))) / FS
    assert late < 1.0, (late, h.why())
    # the DATA's one chunk carries no last-chunk mark, so it comes out when the transmission ends, which is the
    # ACK's end here (3 s: the end rule's weak symbols plus the finisher), not when the audio stops (D10)
    gd = h.got(kdata)
    assert len(gd) == 1, h.why()
    late = (gd[0][1] - (a0 + len(ack))) / FS
    assert late < 3.0, ("DATA held back past the ACK behind it", late, h.why())


@pytest.mark.parametrize("payload", [b"hi", b"test", b"ping"])
def test_a_data_alone_is_one_packet_and_the_lost_window_search_invents_nothing(payload):
    """The same DATA and room tail with no ACK after it: the short scanner's false frame fails CRC and its
    window holds no real preamble, so the search must find none -- exactly one packet, the DATA."""
    cm = _cm()
    data, kdata = _pkt(cm.TYPE_DATA, 3, payload)
    lead = 2 * FS
    x = np.zeros(lead + len(data) + 8 * FS, np.float32)
    x[lead:lead + len(data)] = data
    h = _Rx().run(_room(x, 0.3, 1))
    assert [(d.type_name, d.seq) for d, _ in h.out] == [("DATA", 3)], h.why()
    assert len(h.got(kdata)) == 1, h.why()
