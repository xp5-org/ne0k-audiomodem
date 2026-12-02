# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""css.short_crc, D3: the header-only short geometry's CRC carries its own mask, css_fec.SHORT_CRC_XOR, so the main
and short geometries are told apart by CRC.  With it on the main scanner never passes a short frame, it skips the
tier 3 rescue on a failed frame whose head is a valid short frame, and nothing maps a main-geometry read back to a
short frame, so a genuine one-chunk long packet is never cut to its first two bytes."""
import binascii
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


def _cfg(short_crc, **kw):
    return CssConfig(symbol_dur=0.05, node_id=1, peer_id=2, short_crc=short_crc, **kw)


def _rx(c, x, short=True, dec=None):
    _, cm, _ = cl._imports()
    import css_decoder
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True) if short else None, node_id=1, hear_own=False,
                   log=lines.append, emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded,
                   unpack=cm.unpack_packet, decoder_mod=lambda: css_decoder, work=cl._work, dec=dict(dec or {}),
                   stop_event=threading.Event())
    x = np.asarray(x, np.float32)
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
    rx.stop(drain=True)
    return [(d.src, d.dst, d.seq, d.type_name, bytes(d.payload), d.ok) for d in out], lines


def _air(pcm, tail=None, seed=0, noise=0.003):
    x = np.concatenate([np.zeros(2 * FS), 0.5 * np.asarray(pcm, np.float64),
                        np.zeros(6 * FS) if tail is None else tail])
    return x + np.random.default_rng(seed).standard_normal(len(x)) * noise


def _weaken(pcm, c, sym):
    """Payload symbol ``sym`` of the first frame mostly the other direction, low confidence."""
    info = json.loads(Path(cl._info(c)).read_text())
    sps = int(FS * c.symbol_dur)
    eff = sps + int(round(sps * c.symbol_gap_frac))
    s0, _ = chirp_dirs(pcm, FS, c.f_min, c.f_max, c.symbol_dur, sps, eff)
    i = s0 + (int(info.get("training_symbols", 0)) + len(info["preamble"]) + sym) * eff
    seg = pcm[i:i + sps].copy()
    pcm[i:i + sps] = 0.42 * seg - 0.58 * seg[::-1]


def test_the_mask_fails_the_main_check_on_every_short_frame():
    """A short frame read through the main geometry, the silence after it as zero bytes: the plain CRC passes every
    one with CRC-16, residue 0, the masked one none, CRC-16 or CRC-32."""
    cl._imports()
    import css_fec
    rng = np.random.default_rng(3)
    for k in (2, 4):
        heads = [bytes([s]) + bytes(rng.integers(0, 256, 2, dtype=np.uint8)) for s in (0, 0x80) for _ in range(2048)]
        for mask in (0, css_fec.SHORT_CRC_XOR[k]):
            passed = 0
            for h in heads:
                short = css_fec.crc_mask(h + css_fec.frame_check(h, k), 2, k, mask)
                main = short + b"\x00" * (1 + 8 + k - len(short))
                passed += css_fec.check_crc(main, 8, k)[0]
                assert css_fec.check_crc(css_fec.crc_mask(short, 2, k, mask), 2, k)[0]
            if mask or k == 2:
                assert passed == (len(heads) if mask == 0 else 0), (k, mask, passed)


def test_short_crc_writes_the_mask_into_the_short_geometry_only():
    cl._imports()
    import css_fec
    on, off = _cfg(True), _cfg(False)
    assert json.loads(Path(cl._info(on, short=True)).read_text())["crc_xor"] == css_fec.SHORT_CRC_XOR[on.crc_bytes]
    for c, short in ((on, False), (off, True), (off, False)):
        assert json.loads(Path(cl._info(c, short=short)).read_text())["crc_xor"] == 0


@pytest.mark.parametrize("short_crc", [False, True])
def test_the_main_scanner_alone_never_hands_up_a_masked_short_frame(short_crc):
    """Without short_crc the main scanner reads a REQ as hdr|crc|00.. and maps it back to the header; with it the
    main CRC fails on the masked short frame, so a receiver without the short scanner hands up nothing."""
    c = _cfg(short_crc)
    _, cm, _ = cl._imports()
    pcm = cl.encode_type(dataclasses.replace(c, node_id=2, peer_id=1), 1, cm.TYPE_OFDM_HS_REQ, 5)
    got, lines = _rx(c, _air(pcm, noise=0.0), short=False)
    if short_crc:
        assert got == [], got
        assert not any(l.startswith("css rx chunk") for l in lines), [l for l in lines if "css rx" in l]
    else:
        assert [g[:4] for g in got] == [(2, 1, 5, "OFDM_HS_REQ")], got


@pytest.mark.parametrize("after", ["zeros", "noise", "data"])
@pytest.mark.parametrize("mtype,dst,seq", [("TYPE_OFDM_HS_REQ", 1, 5), ("TYPE_ACK", 1, 3), ("TYPE_BEACON", 15, 0)])
def test_a_header_only_frame_is_one_packet_with_short_crc(mtype, dst, seq, after):
    """T3 with short_crc: every header-only type, followed by silence, by noise and by a DATA; exactly one delivery
    of the header, and the DATA after it whole."""
    c = _cfg(True)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    _, cm, _ = cl._imports()
    pcm = cl.encode_type(tx, dst if dst != 15 else cm.BROADCAST_ID, getattr(cm, mtype), seq).astype(np.float64)
    if after == "zeros":
        x = np.concatenate([np.zeros(2 * FS), 0.5 * pcm, np.zeros(8 * FS)])
    elif after == "noise":
        x = _air(pcm, seed=1)
    else:
        data = cl.encode_bytes(tx, b"hello", 7, 1).astype(np.float64)
        x = _air(pcm, tail=np.concatenate([np.zeros(FS // 2), 0.5 * data, np.zeros(8 * FS)]), seed=2)
    got, lines = _rx(c, x)
    want = [(2, dst, seq, mtype[5:], b"", True)]
    if after == "data":
        want.append((2, 1, 7, "DATA", b"hello", True))
    assert got == want, (got, [l for l in lines if "css rx" in l or "ALIAS" in l])


def test_flip_rescue_never_runs_on_a_masked_short_beacon_read_through_the_main_geometry():
    """The BEACON flip-rescue case with short_crc: the beacon's masked short frame, then 0x5a and a weak loud symbol,
    as one main-geometry frame.  Without the mask the main scanner rescues it and only the short-frame mapping
    keeps a second BEACON with a 3-byte payload out; with the mask the head is a valid short frame, the decoder runs
    no rescue, and one BEACON comes out."""
    import css_fec
    c = _cfg(True)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    _, cm, _ = cl._imports()
    hdr = cm.pack_packet(2, cm.BROADCAST_ID, cm.TYPE_BEACON, 0)
    short = css_fec.crc_mask(b"\x00" + hdr + css_fec.frame_check(b"\x00" + hdr, 2), 2, 2, css_fec.SHORT_CRC_XOR[2])
    pcm = cl.encode_packet(tx, short[1:] + b"\x5a", "flip_beacon_sc", short=False).astype(np.float64)
    _weaken(pcm, c, 44)
    got, lines = _rx(c, _air(pcm), dec={"mf_rescan_chase_hot": 0})
    assert any("[main]: MF_FRAME_ERROR reason=alias" in l for l in lines), [l for l in lines if "css " in l]
    assert not any("[main] via mf_live_flip" in l for l in lines)
    assert got == [(2, 15, 0, "BEACON", b"", True)], (got, [l for l in lines if "css rx" in l])


@pytest.mark.parametrize("short_crc", [False, True])
def test_a_rescued_one_chunk_long_packet_with_a_short_crc_at_its_head(short_crc):
    """c6: a one-chunk DATA whose payload starts with the plain short CRC of its own header, one weak symbol so its
    CRC passes only through the flip rescue.  The old rule took a rescued main chunk with a valid short frame at its
    head for that short frame and cut the packet to its header, about once in 65,536 genuine rescued one-chunk
    packets.  With short_crc nothing maps a main read back, and the DATA comes out whole."""
    c = _cfg(short_crc)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    _, cm, _ = cl._imports()
    hdr = cm.pack_packet(2, 1, cm.TYPE_DATA, 4)
    payload = binascii.crc_hqx(b"\x00" + hdr, 0xFFFF).to_bytes(2, "big") + b"xyz"
    pcm = cl.encode_packet(tx, hdr + payload, "c6_long", short=False).astype(np.float64)
    _weaken(pcm, c, 60)
    got, lines = _rx(c, _air(pcm), dec={"mf_rescan_chase_hot": 0})
    assert any("[main] via mf_live_flip" in l for l in lines), [l for l in lines if "css " in l]
    if short_crc:
        assert got == [(2, 1, 4, "DATA", payload, True)], (got, [l for l in lines if "css rx" in l])
    else:
        assert [(g[3], g[4]) for g in got] == [("DATA", b"")], got      # the old rule's cut, kept as the control
