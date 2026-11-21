# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""CSS receive: no level gate in front of the decoder -- a level burst never starts, ends or skips a CSS decode, and a
noise blip costs no decode pass.  CSS transmit: chirp edges are tapered.

2026-11-17 laptops, 0.5 s symbols: every room-noise blip that tripped the level gate went through four matched-filter
decode passes on the css-rx thread (the ACK went out 40 s late).  2026-11-18 laptops at distance: the same gate
never stayed open through a 0.3 s burst 3-5 dB over the room wideband, so 0/4 messages got through, where the
same audio decodes 4/4 when the decoder sees all of it.  Now the decoder scans every sample itself.

The same day: speakers clicked at chirp ends -- each chirp stopped at an arbitrary phase of the top frequency."""
import time

import numpy as np
import pytest

pytest.importorskip("scipy")

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine import css_link as cl
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000


@pytest.fixture
def link():
    reg = Registry()
    s = Session(reg, FS, 1024)
    s.open("loop:gate_rx", "loop:gate_tx")
    lk = cl.CssLink(s, CssConfig(symbol_dur=0.05, amplitude=0.3))
    got: list = []
    s._emit = got.append
    lk._ensure_backend()
    lk._start_rx(s.pipe)
    lk.got = got
    try:
        yield lk
    finally:
        lk.stream.stop()
        s.close()


def _feed(lk, x, block=4800):
    for i in range(0, len(x), block):
        lk.stream.feed(x[i:i + block], False)
        for sc in lk.stream.scanners:
            t = time.monotonic()
            while not sc.q.waiting and time.monotonic() - t < 30:
                time.sleep(0.0005)


def test_level_burst_never_decodes_css(link, monkeypatch):
    calls = []
    monkeypatch.setattr(cl, "decode_samples", lambda c, x: calls.append(len(x)) or [])
    noise = (np.random.default_rng(0).standard_normal(int(0.3 * FS)) * 0.01).astype(np.float32)
    link._level_burst(noise, 10.0, 10.3)
    link._level_burst(cl.encode_ack(link.cfg, 2, 5), 10.0, 20.0)
    assert calls == []


def test_noise_blips_cost_no_decode_pass(link):
    rng = np.random.default_rng(1)
    x = (rng.standard_normal(20 * FS) * 0.002).astype(np.float32)
    for t in (3, 8, 14):                                   # loud 0.2 s blips over a quiet room
        x[t * FS:t * FS + FS // 5] += (rng.standard_normal(FS // 5) * 0.3).astype(np.float32)
    _feed(link, x)
    time.sleep(0.5)
    assert link.stream.tier4_runs == 0
    assert not [e for e in link.got if isinstance(e, Decoded)]


def test_a_weak_ack_decodes_with_no_gate_at_all(link):
    """An ACK 6 dB UNDER the room noise (wideband): a level gate never opens on it; the receiver reads it."""
    ack = cl.encode_ack(link.cfg, 2, 5)
    rng = np.random.default_rng(2)
    x = np.concatenate([np.zeros(3 * FS, np.float32), ack, np.zeros(3 * FS, np.float32)])
    s = np.sqrt(np.mean(ack ** 2))
    x = x + (rng.standard_normal(len(x)) * s * 2.0).astype(np.float32)
    _feed(link, x)
    t = time.monotonic()
    while time.monotonic() - t < 30 and not [e for e in link.got if isinstance(e, Decoded)]:
        time.sleep(0.1)
    dec = [e for e in link.got if isinstance(e, Decoded)]
    assert dec and dec[0].ok and dec[0].type_name == "ACK" and dec[0].seq == 5, dec


def _edges(x, min_gap=20):
    """Samples right before and right after every symbol gap: a run of >= ``min_gap`` exact zeros (a sine crossing
    inside a chirp also quantises to a lone 0 sample, which is not a gap)."""
    z = np.concatenate([[False], x == 0, [False]]).astype(np.int8)
    starts = np.flatnonzero(np.diff(z) == 1)          # first zero of a run (index into x)
    ends = np.flatnonzero(np.diff(z) == -1)           # one past its last zero
    out = []
    for a, b in zip(starts, ends):
        if b - a >= min_gap:
            if a > 0:
                out.append(x[a - 1])
            if b < len(x):
                out.append(x[b])
    return np.abs(np.array(out))


def test_chirp_edges_are_tapered_and_frames_still_decode():
    hard = cl.encode_bytes(CssConfig(symbol_dur=0.05, amplitude=0.5, edge_taper_cycles=0), b"taper", 3, 2)
    soft = cl.encode_bytes(CssConfig(symbol_dur=0.05, amplitude=0.5, edge_taper_cycles=3), b"taper", 3, 2)
    assert len(hard) == len(soft)
    assert np.percentile(_edges(hard), 90) > 0.15          # hard edges: steps of a good part of full scale
    assert _edges(soft).max() < 0.02                        # tapered: every edge starts/ends near zero
    out = cl.decode_samples(CssConfig(symbol_dur=0.05, amplitude=0.5, edge_taper_cycles=3), soft)
    assert out and out[0].ok and out[0].payload.rstrip(b"\x00") == b"taper"
