# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""ACK after DATA at real turnarounds, 3.3-3.7 s, at every symbol length from 0.05 s to 1 s.

tests/test_css_ack_after_data.py covers gaps of 0.2-1.0 s at 0.15 s symbols.  A real station turns round in
3.3-3.7 s, and how many symbols that is depends on the symbol length: 66-74 at 0.05 s, 3-4 at 1 s.  The lost
window search, css_decoder _lost_window_preamble, looks for a real preamble inside a false frame's window, one
frame of the geometry: 2 s at 0.05 s symbols, 40 s at 1 s.  A preamble past the window is in the live search,
which never stops reading.  At 1 s the run-in is 4 symbols, and the relock at the ACK's onset, 3.7 s = 3.7
symbols off the DATA's grid, cost two of them: the run-in test rejected a 13/13 preamble and the ACK was lost.
A run-in that does not alternate now counts as absent, so the 13/13 bar applies.  An ACK must come out once,
within 1 s plus 2 symbols of its last chirp, and the DATA in front of it once."""
import dataclasses

import numpy as np
import pytest

from test_css_ack_after_data import BLOCK, FS, LEVEL, _room
from modemgui.engine import css_link as cl
from modemgui.engine.modemcfg import CssConfig


def _cfg(sym):
    c = CssConfig(symbol_dur=sym, node_id=1, peer_id=2)
    return c, dataclasses.replace(c, node_id=2, peer_id=1)


def _pkt(peer, me, mtype, seq, payload=b""):
    cm = cl._imports()[1]
    raw = cm.pack_packet(peer.node_id, me.node_id, mtype, seq, payload)
    pcm = cl.encode_packet(peer, raw, f"realgap_{peer.symbol_dur}_{mtype}_{seq}_{payload.hex()}")
    pcm = pcm.astype(np.float32) * LEVEL
    nz = np.flatnonzero(np.abs(pcm) > 1e-4)
    return pcm[nz[0]:nz[-1] + 1], (peer.node_id, me.node_id, seq, cm.TYPE_NAMES[mtype], bytes(payload))


def _run(c, x):
    import threading
    import time
    import css_decoder
    from modemgui.engine.css_longrx import CssLongRx
    from modemgui.engine.events import Decoded
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=c.node_id, hear_own=False, log=lines.append,
                   emit=lambda d: out.append((d, rx.fed)), emit_link=lambda *a: None, decoded_cls=Decoded,
                   unpack=cl._imports()[1].unpack_packet, decoder_mod=lambda: css_decoder, work=cl._work,
                   stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
        for s in rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 60:
                time.sleep(0.001)
    rx.stop(drain=True)
    return out, lines


def _key(d):
    return d.src, d.dst, d.seq, d.type_name, bytes(d.payload)


SYMS = [0.05, 0.15, 0.3, 0.5, 1.0]


@pytest.mark.parametrize("gap_s", [0.5, 3.3, 3.7])
@pytest.mark.parametrize("sym", SYMS)
def test_an_ack_at_a_real_turnaround_comes_out_once_and_on_time(sym, gap_s):
    c, peer = _cfg(sym)
    cm = cl._imports()[1]
    data, kdata = _pkt(peer, c, cm.TYPE_DATA, 3, b"hi")
    ack, kack = _pkt(peer, c, cm.TYPE_ACK, 3)
    lead, gap = 2 * FS, int(gap_s * FS)
    x = np.zeros(lead + len(data) + gap + len(ack) + int((6 + 8 * sym) * FS), np.float32)
    x[lead:lead + len(data)] = data
    a0 = lead + len(data) + gap
    x[a0:a0 + len(ack)] = ack
    out, lines = _run(c, _room(x, 0.3, 1))
    why = ([(d.type_name, d.seq, d.ok, fed / FS) for d, fed in out],
           [l for l in lines if l.startswith("css rx") or "RESCAN" in l or "tier" in l][-14:])
    got = [(d, fed) for d, fed in out if _key(d) == kack]
    assert len(got) == 1, why
    late = (got[0][1] - (a0 + len(ack))) / FS
    assert late < 1.0 + 2 * sym, (late, why)
    assert len([d for d, _ in out if _key(d) == kdata]) == 1, why


@pytest.mark.parametrize("sym", SYMS)
def test_a_data_alone_at_each_symbol_length_is_one_packet(sym):
    """The control: no ACK behind the DATA, so the lost window search, however far it reaches, invents nothing."""
    c, peer = _cfg(sym)
    cm = cl._imports()[1]
    data, kdata = _pkt(peer, c, cm.TYPE_DATA, 3, b"hi")
    lead = 2 * FS
    x = np.zeros(lead + len(data) + int((8 + 8 * sym) * FS), np.float32)
    x[lead:lead + len(data)] = data
    out, lines = _run(c, _room(x, 0.3, 1))
    assert [_key(d) for d, _ in out] == [kdata], ([(_key(d), d.ok) for d, _ in out],
                                                 [l for l in lines if l.startswith("css rx")][-10:])
