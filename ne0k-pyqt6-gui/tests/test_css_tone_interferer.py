# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Loud narrow tones over a weak CSS burst must not stop the receiver: no "noise gating", no energy-marks-the-spot.

The 2026-11-18 laptops lost every 0.3 s message because a wideband LEVEL gate decided what the decoder got to see.
These keep that out from the other side: solid narrowband signals -- one CW carrier, or a comb of a dozen or more
CW stations keying independently -- at -2 dBFS total, 28 dB over a 0.5 s-symbol DATA burst at -30 dBFS RMS that
sits only 3-6 dB over the room noise.  Anything that gates, ranges, AGCs or picks bursts by level or energy sees
only the tones.  A person reading a spectrogram still sees the diagonal chirps between the horizontal lines, so the
decoder must too: before the per-window spectral clip (css_decoder.spec_clip, mf_spec_clip) every case below
except the single keyed carrier decoded nothing -- a straight line correlated against each chirp slice as a flat
floor above the chirp's own peak, in the up and the down template alike."""
import threading

import numpy as np
import pytest

pytest.importorskip("scipy")

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000
TX = CssConfig(symbol_dur=0.5, chunk_size=1, node_id=2, peer_id=1)
RX = CssConfig(symbol_dur=0.5, chunk_size=1, node_id=1, peer_id=2)
MORSE = {"C": "-.-.", "Q": "--.-", "D": "-..", "E": ".", "N": "-.", "0": "-----", "L": ".-..", "A": ".-"}


def _keying(text: str, wpm: float, n: int) -> np.ndarray:
    """On/off envelope of ``text`` in morse, 5 ms raised-cosine edges, repeated over n samples."""
    dot = int(1.2 / wpm * FS)
    k: list[int] = []
    for word in text.split():
        for ch in word:
            for el in MORSE[ch]:
                k += [1] * (dot * (3 if el == "-" else 1)) + [0] * dot
            k += [0] * 2 * dot
        k += [0] * 4 * dot
    w = np.hanning(int(0.005 * FS))
    return np.resize(np.convolve(np.array(k, float), w / w.sum(), "same"), n)


def _mix(cw_dbfs: float, css_dbfs: float, noise_dbfs: float, keyed: bool, seed: int = 4) -> np.ndarray:
    p = cl.encode_bytes(TX, b"hi", 3, 1).astype(np.float64)
    p *= 10 ** (css_dbfs / 20) / np.sqrt(np.mean(p[p != 0] ** 2))          # RMS over the chirps
    x = np.concatenate([np.zeros(8 * FS), p, np.zeros(12 * FS)])
    x += np.random.default_rng(seed).standard_normal(len(x)) * 10 ** (noise_dbfs / 20)
    env = _keying("CQ CQ DE N0CALL", 20, len(x)) if keyed else np.ones(len(x))
    t = np.arange(len(x)) / FS
    x += 10 ** (cw_dbfs / 20) * np.sqrt(2) * np.sin(2 * np.pi * 700.0 * t) * env   # 700 Hz: inside the CSS band
    return np.clip(x, -1, 1).astype(np.float32)


def _receive(x: np.ndarray, dec: dict | None = None) -> tuple[list, list[str]]:
    _, cm, _ = cl._imports()
    import css_decoder
    out, lines = [], []
    rx = CssLongRx(RX, cl._info(RX), None, node_id=1, hear_own=False, log=lines.append, emit=out.append,
                   emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec=dec, stop_event=threading.Event())
    for i in range(0, len(x), 4800):
        rx.feed(x[i:i + 4800], False)
    rx.stop(drain=True)
    return [d for d in out if d.ok and d.payload.rstrip(b"\x00") == b"hi"], lines


def _comb(n: int, keyed: bool, noise_dbfs: float = -36.0, seed: int = 7) -> np.ndarray:
    """n CW tones across the CSS band, -2 dBFS RMS together, each keying its own text at its own speed and offset."""
    x = _mix(-300.0, -30.0, noise_dbfs, keyed=False).astype(np.float64)        # chirps + room, no tone
    t = np.arange(len(x)) / FS
    rng = np.random.default_rng(seed)
    freqs = np.linspace(500, 5500, n) + rng.uniform(-40, 40, n)
    amp = 10 ** (-2.0 / 20) * np.sqrt(2) / np.sqrt(n)
    words = ["CQ CQ DE N0CALL", "DE N0CALL", "CQ DE N0CALL N0CALL", "N0CALL DE N0CALL"]
    for i, f in enumerate(freqs):
        env = np.roll(_keying(words[i % 4], 15 + 3 * (i % 7), len(x)), int(rng.integers(0, len(x)))) if keyed else 1.0
        x += amp * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi)) * env
    return np.clip(x, -1, 1).astype(np.float32)


@pytest.mark.parametrize("noise_dbfs", [-36.0, -33.0])
def test_weak_chirps_decode_under_loud_keyed_cw(noise_dbfs):
    x = _mix(-2.0, -30.0, noise_dbfs, keyed=True)
    got, lines = _receive(x)
    assert got and got[0].frames == 4, [l for l in lines if "pll" not in l][-12:]


def test_weak_chirps_decode_under_a_steady_carrier():
    got, lines = _receive(_mix(-2.0, -30.0, -36.0, keyed=False))
    assert got and got[0].frames == 4, [l for l in lines if "pll" not in l][-12:]


@pytest.mark.parametrize("n,keyed,noise_dbfs", [(12, True, -36.0), (24, True, -36.0), (16, True, -33.0),
                                                (12, False, -36.0)])
def test_weak_chirps_decode_under_a_busy_cw_comb(n, keyed, noise_dbfs):
    got, lines = _receive(_comb(n, keyed, noise_dbfs))
    assert got and got[0].frames == 4, [l for l in lines if "pll" not in l][-12:]


def test_the_comb_still_blinds_the_decoder_without_the_spectral_clip():
    """The input still reproduces the loss: with mf_spec_clip off the 12-tone comb decodes nothing.  The room
    whitener (mf_whiten) notches steady tones too, so it goes off as well: this is the unprotected decoder."""
    got, _ = _receive(_comb(12, True), dec={"mf_spec_clip": 0, "mf_whiten": False})
    assert not got
