# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The tier 3 chase reaches a weak symbol wherever it sits in the frame, with the impulse chase on, its default.

The chase flips the payload symbols over 2x the frame's median energy first, up to mf_rescan_chase_hot, then the
least-confident ones.  It measured the energy on the whitened audio, whose gain climbs through a burst as the
whitener's 8 s history fills with it: 4x across one clean frame after white noise, 22x after exact silence.  So
the last symbols of every clean frame ranked hot, took every slot, and a weak symbol early in the frame was never
flipped.  Now the energy is the audio before the whitener, and mf_rescan_chase_keep slots stay with the
least-confident symbols even when real impulses fill the list.

Weak symbols come from css_weaksym, a generator that stands in for corpus captures until those are collected."""
import dataclasses
import json
import threading
from pathlib import Path

import numpy as np
import pytest

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.css_stream import chirp_dirs
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000
BLOCK = 4800
PAYLOAD = b"weak!!"                      # 2 header bytes + 6 = one chunk-8 frame


def _frame(sym, before):
    """A one-frame DATA at ``sym`` s symbols: (audio, first chirp start, sps, sps_eff, head symbols, cfg)."""
    c = CssConfig(symbol_dur=sym, node_id=1, peer_id=2)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    pcm = cl.encode_bytes(tx, PAYLOAD, 6, 1).astype(np.float64)
    sps = int(FS * sym)
    eff = sps + int(round(sps * c.symbol_gap_frac))
    s0, _ = chirp_dirs(pcm, FS, c.f_min, c.f_max, sym, sps, eff)
    info = json.loads(Path(cl._info(c)).read_text())
    head = int(info.get("training_symbols", 0)) + len(info["preamble"])
    lead = np.zeros(int(4 * FS))
    if before == "noise":
        lead = np.random.default_rng(7).standard_normal(len(lead)) * 2e-3
    x = np.concatenate([lead, 0.5 * pcm, np.zeros(int((4 + 6 * sym) * FS))])
    return x, len(lead) + s0, sps, eff, head, c


def _rx(c, x, dec=None, noise=1e-3):
    _, cm, _ = cl._imports()
    import css_decoder
    x = x + np.random.default_rng(3).standard_normal(len(x)) * noise
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=1, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec=dict(dec or {}), stop_event=threading.Event())
    x = x.astype(np.float32)
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
    rx.stop(drain=True)
    return [(d.type_name, bytes(d.payload), d.ok) for d in out], lines


def _weak(pos, mode="mix", **kw):
    import css_weaksym
    return lambda x, s0, sps, eff, head: css_weaksym.weaken(x, s0 + (head + pos) * eff, sps, mode, **kw)


@pytest.mark.parametrize("before", ["silence", "noise"])
@pytest.mark.parametrize("pos", [3, 20, 44, 84])
def test_one_weak_symbol_anywhere_in_a_clean_frame_is_flipped_with_the_impulse_chase_on(pos, before):
    """0.05 s symbols, default chase settings: a wrong low-confidence symbol early, in the middle, late."""
    x, s0, sps, eff, head, c = _frame(0.05, before)
    _weak(pos)(x, s0, sps, eff, head)
    got, lines = _rx(c, x)
    assert any("[main] via mf_live_flip1" in l for l in lines), [l for l in lines if "css " in l][-12:]
    assert got == [("DATA", PAYLOAD, True)], (got, [l for l in lines if "css rx" in l])


@pytest.mark.parametrize("sym", [0.15, 0.3])
def test_an_early_weak_symbol_is_flipped_at_longer_symbols(sym):
    x, s0, sps, eff, head, c = _frame(sym, "silence")
    _weak(4)(x, s0, sps, eff, head)
    got, lines = _rx(c, x)
    assert any("[main] via mf_live_flip" in l for l in lines), [l for l in lines if "css " in l][-12:]
    assert got == [("DATA", PAYLOAD, True)], (got, [l for l in lines if "css rx" in l])


def test_a_weak_symbol_beside_a_four_symbol_click_is_still_flipped():
    """A click over 4 payload symbols fills the impulse list; the slot kept for the least-confident symbol still
    reaches the weak one 30 symbols earlier."""
    import css_weaksym
    x, s0, sps, eff, head, c = _frame(0.05, "noise")
    css_weaksym.weaken(x, s0 + (head + 60) * eff, sps, "click", db=12.0, n=4, rng=np.random.default_rng(5))
    _weak(30)(x, s0, sps, eff, head)
    got, lines = _rx(c, x)
    assert got == [("DATA", PAYLOAD, True)], (got, [l for l in lines if "css rx" in l or "RESCAN" in l])


@pytest.mark.parametrize("mode,kw", [("fade", {"db": -40.0}), ("notch", {"frac": 0.85}),
                                     ("shift", {"frac": 0.45})])
def test_other_weak_symbol_shapes_are_rescued(mode, kw):
    x, s0, sps, eff, head, c = _frame(0.05, "silence")
    _weak(10, mode, **kw)(x, s0, sps, eff, head)
    got, lines = _rx(c, x)
    assert got == [("DATA", PAYLOAD, True)], (got, [l for l in lines if "css rx" in l or "RESCAN" in l])


def test_the_generator_makes_low_confidence_symbols():
    """The generator's own check: mix lowers the matched filter's up-down contrast itself; fade and notch lower the
    symbol's energy, so the room noise makes it uncertain; shift moves it in its slot."""
    cl._imports()
    import css_weaksym
    from css_encoder import generate_chirp
    sps = int(FS * 0.05)
    up = generate_chirp(400, 6000, 0.05, FS).astype(np.float64)
    dn = up[::-1]

    def conf(seg):
        u, d = abs(np.dot(seg, up)), abs(np.dot(seg, dn))
        return (u - d) / (u + d)
    for mode, kw, hi in (("mix", {}, 0.0), ("mix", {"other": 0.45}, 0.3)):
        x = up.copy()
        css_weaksym.weaken(x, 0, sps, mode, **kw)
        assert conf(x) < hi, (mode, kw, conf(x))
    for mode, kw, hi in (("fade", {"db": -20.0}, 0.011), ("notch", {"frac": 0.85, "at_frac": 0.1}, 0.2)):
        x = up.copy()
        css_weaksym.weaken(x, 0, sps, mode, **kw)
        assert np.sum(x ** 2) / np.sum(up ** 2) < hi, (mode, kw)
    x = np.concatenate([up, np.zeros(sps)])
    css_weaksym.weaken(x, 0, sps, "shift", frac=0.5)
    assert np.allclose(x[sps // 2:sps], up[:sps - sps // 2])


def _uncertain(x, s0, sps, eff, head, wrong, other=0.4, other_wrong=0.53):
    """Every payload symbol mixed with its reverse so it reads right but uncertain, and the ``wrong`` ones read
    wrong and least certain of all."""
    import css_weaksym
    for k in range(88):
        css_weaksym.weaken(x, s0 + (head + k) * eff, sps, "mix", other=other_wrong if k in wrong else other)


def test_a_frame_uncertain_everywhere_is_not_chased_even_when_three_flips_pass_its_crc():
    """The chase spends the CRC-16: each trial is a 2^-16 chance that garbage passes, up to 31 a call.  The
    corpus replay of 37 units ran 1,014 chases and passed one, garbage: refit flip3 on a frame of median
    confidence 0.38, decoding as chunk 46 with the last flag, D9's pattern.  This frame has that profile and
    three flips do make it pass, so only the clean-frame rule keeps it out."""
    x, s0, sps, eff, head, c = _frame(0.05, "silence")
    _uncertain(x, s0, sps, eff, head, wrong=(21, 27, 39))
    got, lines = _rx(c, x)
    assert not any("_flip" in l for l in lines), [l for l in lines if "css rx" in l]
    assert got == [], got
    got, lines = _rx(c, x, dec={"mf_rescan_chase_floor": 0.0, "mf_rescan_chase_ratio": 9.0})
    assert got == [("DATA", PAYLOAD, True)] and any("_flip3" in l for l in lines), \
        (got, [l for l in lines if "css rx" in l or "RESCAN" in l])


def test_a_clean_frame_with_one_wrong_symbol_is_still_chased_at_the_floor():
    """A weak symbol beside many moderately clean ones: the frame's median just over the floor still chases."""
    x, s0, sps, eff, head, c = _frame(0.05, "silence")
    _uncertain(x, s0, sps, eff, head, wrong=(30,), other=0.15, other_wrong=0.58)
    got, lines = _rx(c, x)
    assert got == [("DATA", PAYLOAD, True)] and any("_flip1" in l for l in lines), \
        (got, [l for l in lines if "css rx" in l or "RESCAN" in l])
