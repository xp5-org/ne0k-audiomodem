# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Weak chirp trains a person reads on a spectrogram and the continuous receiver must read too (2026-11-20).

Laptops back online, 0.3 s symbols, chunk 3, CSS amplitude 0.01 with the Mac's OS volume stepped down.  The user
read every Mac -> m6600 capture by eye ("find the pieces that most likely align with the pattern, then fit
everything else to it in segments"); the receiver read none of the quiet ones.  Causes and fixes (css_decoder
decode_longsym_mf, all on by default, each with a cfg switch):

* mf_grid_robust / mf_grid_lt: the 24-symbol grid fit kept peaks hundreds of samples off (its cut was 3 x a std
  the outliers inflate), so its slope swung -1312..+827 ppm inside one clean burst whose clock was -14 ppm.  That
  rate was reported, seeded and coasted through the silence after the packet -> the next packet arrived off the
  tracking window and, being weak, never re-phased (the live "packet after a decode is lost").  Now an iterated
  MAD cut, and the slope is combined with a long-baseline robust clock fit.
* mf_fold_relock_syms: the re-phase scan wanted every one of 3 slots >= 10x the envelope median; now, failing
  that, the MF envelope of the last 16 slots is folded at several clock rates and summed -- a weak regular train
  is one phase peak (z 15-27 at -22 dB, noise z ~4) -- and a confirmed train waives the preamble's
  strong-symbol gate (Barker, cstr, cadence and CRC-16 still decide).  A continuous receiver that has not
  acquired after 16 symbols starts a blind grid so the fold can run (mf_blind_acq_s).  That one is off by
  default since 2026-11-21 (live it locked onto room noise and held carrier sense busy), so the weak-train test
  switches it on itself.
* mf_prev_frame: once a transmission's first frame decodes, the frame one period earlier is re-read from the
  retained audio (its preamble may have passed while the grid sat on another station's ACK tail).

Fixture: the -22.1 dB step (Mac out volume 0.42), whole burst stitched from two 29 s CAPTUREs, stored at 16 kHz
(the band ends at 6 kHz).  Corpus and the rest of the ladder: test_objoutput/css_corpus/laptop_quiet/
20261120_231754_reval/whole (verdicts.json holds the user's readings)."""
import json
import threading
import wave
from pathlib import Path

import numpy as np
import pytest
from scipy.signal import resample_poly

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

FS = 48000
FIX = Path(__file__).with_name("data") / "css_weak_mac2m6600_m22db_16k.wav"
OFF = {"mf_fold_relock_syms": 0, "mf_grid_lt": False, "mf_grid_robust": False, "mf_prev_frame": False,
       "mf_grid_max_ppm": 0, "mf_blind_acq_s": 0.0}
# the opt-in blind grid, 16 symbols of 0.3 s; without it nothing acquires a train this weak
BLIND = {"mf_blind_acq_s": 4.8}
# the m6600's settings for that run; the release bundles send a 16-symbol training run-in
M6600 = CssConfig(symbol_dur=0.3, chunk_size=3, fs=FS, f_min=400.0, f_max=6000.0, crc_bytes=2, short_frames=True,
                  diff_encode=True, symbol_gap_frac=0.05, node_id=1, peer_id=2)


def _info16(c, short=False):
    p = Path(cl._info(c, short=short))
    d = json.loads(p.read_text())
    d["training_symbols"] = 16
    q = p.with_name(p.stem + "_t16.json")
    q.write_text(json.dumps(d))
    return str(q)


def _run(c, info, info_short, x, dec):
    _, cm, _ = cl._imports()
    import css_decoder
    out, lines = [], []
    rx = CssLongRx(c, info, info_short, node_id=c.node_id, hear_own=False, log=lines.append, emit=out.append,
                   emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec=dec, stop_event=threading.Event())
    for i in range(0, len(x), 4800):
        rx.feed(x[i:i + 4800], False)
    rx.feed(np.zeros(3 * FS, np.float32), False)
    rx.stop(drain=True)
    return out, lines


@pytest.fixture(scope="module")
def weak_burst():
    with wave.open(str(FIX)) as w:
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64) / 32768
    return resample_poly(x, 3, 1).astype(np.float32)


@pytest.mark.parametrize("variant", ["new", "off"])
def test_a_weak_train_plain_to_the_eye_decodes(weak_burst, variant):
    """Mac -> m6600, css.amplitude 0.01 at OS volume -22.1 dB: only the top of each chirp shows over the room.
    The receiver with the blind grid on reads frame 1 live (blind grid -> fold-confirmed train -> preamble); with the four
    switches off it reads nothing (the control that keeps this fixture honest).  Frame 2 sits at the cliff: from
    the original 48 kHz capture a tier-3 2-bit chase rescues it and the whole packet ('i') is delivered, but any
    perturbation (this 16 kHz copy, a 24 or 32 kHz round trip) tips it, so it is not asserted here."""
    out, lines = _run(M6600, _info16(M6600), _info16(M6600, short=True), weak_burst, BLIND if variant == "new" else OFF)
    chunks = [l for l in lines if l.startswith("css rx chunk") and "[main]" in l]
    if variant == "new":
        assert any(l.startswith("css rx chunk 0 ") for l in chunks), [l for l in lines if "css rx" in l]
    else:
        assert not chunks, chunks


def _two_packets(snr_db, seed, gap_s=20.0):
    """'a' then 'b' (0.1 s, chunk 1), white in-band noise at snr_db, the second one 0.37 symbol off the first's
    grid after a silent gap -- a new transmission at an arbitrary phase, as every real one is."""
    tx = CssConfig(symbol_dur=0.1, chunk_size=1, fs=FS, node_id=2, peer_id=1, amplitude=0.1)
    a = cl.encode_bytes(tx, b"a", 1, 1).astype(np.float64)
    b = cl.encode_bytes(tx, b"b", 2, 1).astype(np.float64)
    off = int(0.37 * 5040)
    x = np.concatenate([np.zeros(4 * FS), a, np.zeros(int(gap_s * FS) + off), b, np.zeros(4 * FS)])
    rng = np.random.default_rng(seed)
    n = rng.standard_normal(len(x))
    N = np.fft.rfft(n)
    f = np.fft.rfftfreq(len(n), 1 / FS)
    pn = float(np.sum(np.abs(N[(f >= 400) & (f <= 6000)]) ** 2)) / len(n) ** 2 * 2
    sig_p = float(np.mean(a[np.abs(a) > 0] ** 2))
    n *= np.sqrt(sig_p / 10 ** (snr_db / 10) / pn)
    return (x + n).astype(np.float32)


RX01 = CssConfig(symbol_dur=0.1, chunk_size=1, fs=FS, node_id=1, peer_id=2, amplitude=0.1)


@pytest.mark.parametrize("seed", [2, 4, 5])
def test_the_packet_after_a_decode_is_found_again(seed):
    """-12 dB in-band.  Before: the grid coasted the gap on a short-fit rate tens to hundreds of ppm off and the
    weak second packet never re-phased (2 of 12 seeds delivered 'b'; the fixed receiver 10 of 12).  The reported
    clock must also be the channel's (0 ppm), not the short fit's."""
    out, lines = _run(RX01, cl._info(RX01), cl._info(RX01, short=True), _two_packets(-12.0, seed), {})
    got = sorted((d.text, d.ok) for d in out if d.src == 2)
    assert got == [("a", True), ("b", True)], (got, [l for l in lines if "DATA" in l or "MF_" in l])
    for d in out:
        if d.src == 2 and d.grid_sps:
            ppm = (float(d.grid_sps) / 5040 - 1) * 1e6
            assert abs(ppm) < 30, ppm


def test_the_packet_after_a_decode_control_without_the_fixes():
    out, _ = _run(RX01, cl._info(RX01), cl._info(RX01, short=True), _two_packets(-12.0, 2), OFF)
    assert sorted((d.text, d.ok) for d in out if d.src == 2) == [("a", True)]
