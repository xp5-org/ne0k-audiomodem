# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""A CSS receiver never ACKs, and never delivers, a packet its sender is still transmitting.

css_modem packets carry no length field, and the last-chunk mark is set only with css.last_flag, so without it a
receiver that loses the sender after a frame (a fade right after chunk 0) ends the transmission there and hands chunk 0 up as a whole packet while the
rest is still on the air.  ACKs skip carrier sense, so that ACK keys over the sender's remaining frames.  The serial
bridge's own length byte tells a cut packet from a whole one; the ACK also waits while the receiver is inside a
transmission."""
import dataclasses
import json
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine import css_link as cl
from modemgui.engine.modemcfg import CssConfig
from modemgui.engine.serialbridge import HandshakePort, SerialBridge, frame

FS = 48000
# hang_s 0.5 at 0.05 s symbols: 10 weak symbols, so the end-after-a-frame rule (the training run-in, 16 symbols)
# decides, as it does at 0.15 s and longer
RX = CssConfig(symbol_dur=0.05, chunk_size=8, fs=FS, node_id=2, peer_id=1, hang_s=0.5)
TX = dataclasses.replace(RX, node_id=1, peer_id=2)
DATA = bytes(range(65, 65 + 29))       # framed: 2 B header + length byte + 29 B = 4 chunks of 8


def _faded_burst(seed=0):
    """The sender's DATA with its audio gone for one frame period right after chunk 0, then the rest."""
    pcm = cl.encode_bytes(TX, frame(DATA), 3, 2).astype(np.float32)
    info = json.loads(Path(cl._info(RX)).read_text())
    fsyms = int(info.get("training_symbols", 0)) + len(info["preamble"]) + int(info["frame_symbols"])
    period = fsyms * int(round(FS * RX.symbol_dur * (1 + RX.symbol_gap_frac)))
    s0 = int(np.nonzero(np.abs(pcm) > 1e-4)[0][0])
    pcm[s0 + period:s0 + 2 * period] = 0.0
    lead, tail = FS, 3 * FS
    x = np.concatenate([np.zeros(lead, np.float32), 0.5 * pcm, np.zeros(tail, np.float32)])
    x += np.random.default_rng(seed).standard_normal(len(x)).astype(np.float32) * 0.05
    return x, (lead + len(pcm)) / FS


@pytest.fixture
def rig(tmp_path):
    """Sessions on loop: buses of this file's own: the buses are process-wide, and audio left on another test's
    bus name reaches that test's receiver."""
    reg = Registry()
    made = []

    def mk(rx, tx):
        s = Session(reg, FS, 1024); s.open(rx, tx)
        made.append(s); return s
    yield mk, tmp_path
    for s in made:
        s.close()


def test_a_packet_cut_by_a_fade_is_neither_acked_nor_delivered_mid_burst(rig):
    mk, d = rig
    events: list[tuple[float, str]] = []
    rx = mk("loop:ackhold_air", "loop:ackhold_back")
    b = SerialBridge(rx, RX, str(d / "B"), buf_size=64,
                     log=lambda m: events.append((time.monotonic(), m)))
    b.start()
    try:
        port = HandshakePort(str(d / "B"))
        tx = mk("loop:ackhold_none", "loop:ackhold_air")
        x, air = _faded_burst()
        time.sleep(0.5)
        t0 = time.monotonic()
        tx.play_raw(x)
        end = t0 + air
        got = b""
        while time.monotonic() < end + 10:
            got += port.read(len(DATA), 1.0)
        acks = [t - t0 for t, m in events if m.startswith("ack ->")]
        early = [a for a in acks if t0 + a < end]
        assert not early, (f"ACK keyed {[round(a, 1) for a in early]} s into a {air:.1f} s burst",
                           [m for _, m in events][-12:])
        assert got in (b"", DATA), f"partial packet delivered: {got!r}"
        if not got:
            assert any(" cut: " in m for _, m in events), [m for _, m in events][-12:]
    finally:
        b.stop()


class _OpenScanner:
    primary = True

    def __init__(self, open_s: float) -> None:
        self.until = time.monotonic() + open_s

    @property
    def burst(self):
        return object() if time.monotonic() < self.until else None


class _BusyStream:
    def __init__(self, open_s: float) -> None:
        self.scanners = [_OpenScanner(open_s)]
        self.frame_syms, self.sps_eff, self.fs = 117, 2520, FS


def test_an_ack_waits_while_the_receiver_is_inside_a_transmission(monkeypatch):
    played: list[float] = []

    class _Sess:
        def _emit(self, ev):
            pass

        def play(self, pcm):
            played.append(time.monotonic())

    link = cl.CssLink(_Sess(), RX)
    monkeypatch.setattr(cl, "encode_ack", lambda c, dst, seq: np.zeros(FS // 10, np.float32))
    link.backend = "test"
    link.stream = _BusyStream(1.0)
    t0 = time.monotonic()
    th = threading.Thread(target=link.send_ack, args=(1, 3))
    th.start(); th.join(10)
    assert played and played[0] - t0 >= 0.95, played


# -- the last-chunk mark (css.last_flag): bit 7 of the seq byte on a packet's last frame -------------------------

def _rx_run(cfg, x):
    """Feed x to a live receiver in 100 ms blocks, each drained before the next, then end the audio."""
    from modemgui.engine.css_longrx import CssLongRx
    from modemgui.engine.events import Decoded
    _, cm, _ = cl._imports()
    import css_decoder
    out, lines = [], []
    rx = CssLongRx(cfg, cl._info(cfg), cl._info(cfg, short=True), node_id=cfg.node_id, hear_own=False,
                   log=lines.append, emit=lambda d: out.append((rx.fed, d)), emit_link=lambda *a: None,
                   decoded_cls=Decoded, unpack=cm.unpack_packet, decoder_mod=lambda: css_decoder, work=cl._work,
                   stop_event=threading.Event())
    for i in range(0, len(x), 4800):
        rx.feed(x[i:i + 4800], False)
        for s in rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                time.sleep(0.001)
    rx.stop(drain=True)
    return out, lines


def _air(pcm, seed=0):
    x = np.concatenate([np.zeros(FS, np.float32), 0.5 * pcm.astype(np.float32), np.zeros(3 * FS, np.float32)])
    x += np.random.default_rng(seed).standard_normal(len(x)).astype(np.float32) * 0.05
    return x, FS + len(pcm)


def test_the_encoder_marks_only_the_last_chunk_and_caps_a_packet_at_128_chunks(capsys):
    import re
    enc, cm, _ = cl._imports()
    raw = cm.pack_packet(1, 2, cm.TYPE_DATA, 3, frame(DATA))
    capsys.readouterr()
    for flag in (False, True):
        enc.encode(cl._enc_cfg(dataclasses.replace(TX, last_flag=flag), raw, cl._work / "lastflag"))
        seqs = [int(v) for v in re.findall(r"encoded frame \d+ seq=(\d+)", capsys.readouterr().out)]
        assert seqs == ([0, 1, 2, 3 | 0x80] if flag else [0, 1, 2, 3]), seqs
    with pytest.raises(ValueError, match="at most 128"):
        cl.encode_packet(dataclasses.replace(TX, chunk_size=1, short_frames=False), b"x" * 129, "cap")


def test_a_marked_packet_is_handed_up_once_as_soon_as_its_last_chunk_reads():
    """Receivers read the mark whatever their own css.last_flag: a marked packet is whole at its last chunk."""
    pcm = cl.encode_bytes(dataclasses.replace(TX, last_flag=True), frame(DATA), 3, 2)
    x, end = _air(pcm)
    out, lines = _rx_run(RX, x)
    data = [(at, d) for at, d in out if d.type_name == "DATA"]
    assert [d.payload.rstrip(b"\x00") for _, d in data] == [frame(DATA)], lines[-12:]
    # handed up from the live scanner on its last chunk, before the transmission's hang could end it
    assert data[0][0] < end + RX.hang_s * FS, (data[0][0] / FS, end / FS)


def test_an_unmarked_packet_still_decodes_when_the_receiver_does_not_require_the_mark():
    x, _ = _air(cl.encode_bytes(TX, frame(DATA), 3, 2))
    out, lines = _rx_run(RX, x)
    assert [d.payload.rstrip(b"\x00") for _, d in out if d.type_name == "DATA"] == [frame(DATA)], lines[-12:]


def test_with_last_flag_a_packet_cut_by_a_fade_is_dropped():
    strict = dataclasses.replace(RX, last_flag=True)
    pcm = cl.encode_bytes(dataclasses.replace(TX, last_flag=True), frame(DATA), 3, 2).astype(np.float32)
    info = json.loads(Path(cl._info(RX)).read_text())
    fsyms = int(info.get("training_symbols", 0)) + len(info["preamble"]) + int(info["frame_symbols"])
    period = fsyms * int(round(FS * RX.symbol_dur * (1 + RX.symbol_gap_frac)))
    s0 = int(np.nonzero(np.abs(pcm) > 1e-4)[0][0])
    pcm[s0 + period:s0 + 2 * period] = 0.0
    x, _ = _air(pcm)
    out, lines = _rx_run(strict, x)
    assert not [d for _, d in out if d.type_name == "DATA"], [(d.payload, d.frames) for _, d in out]
    assert any("packet cut" in l for l in lines), [l for l in lines if "css rx" in l or "tier" in l]


def test_with_last_flag_a_marked_header_only_ack_is_delivered():
    """A header-only packet is one chunk: its seq byte is 0x80, which the short-frame CRC check must use."""
    strict = dataclasses.replace(RX, last_flag=True)
    pcm = cl.encode_ack(dataclasses.replace(TX, last_flag=True), 2, 5)
    x, _ = _air(pcm)
    out, lines = _rx_run(strict, x)
    acks = [d for _, d in out if d.type_name == "ACK"]
    assert len(acks) == 1 and acks[0].seq == 5, ([(d.type_name, d.payload) for _, d in out], lines[-10:])
