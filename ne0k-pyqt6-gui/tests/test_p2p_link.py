# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""p2p ofdm_only: one plain OfdmLink to the peer (engine/p2p_link.py), mode = general.link_type -- not a MeshNode.

general.modem picks the PHY and general.topology mesh or not; before 2026-11-22 the window ran p2p as a MeshNode,
which forced mode "arq" whatever the link type said, and a c89 node (which runs the plain link) could not decode it.
"""
import pytest

pytest.importorskip("scipy")             # the reference OFDM modem needs it

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.modemcfg import OfdmConfig
from modemgui.engine.p2p_link import P2pLink
from modemgui.engine.serialbridge import HandshakePort, SerialBridge


def _pair(bus, **kw):
    reg, out = Registry(), []
    for me, peer, rx, tx in ((1, 2, f"loop:{bus}b", f"loop:{bus}a"), (2, 1, f"loop:{bus}a", f"loop:{bus}b")):
        s = Session(reg, 48000, 1024); s.open(rx, tx)
        lk = P2pLink(s, OfdmConfig(freq_lo=200.0, freq_hi=2700.0, **kw), me, peer)
        lk.got = []
        lk.on_data = lambda src, d, l=lk: l.got.append((src, d))
        out.append((lk, s))
    for lk, _ in out:
        lk.start()
    return out


def test_half_link_type_is_honoured_and_both_ends_deliver():
    made = _pair("p2h", mode="half")
    (a, _), (b, _) = made
    try:
        assert a.link.cfg.mode == "half" and b.link.cfg.mode == "half"          # not arq
        assert a.link.role == "initiator" and b.link.role == "responder"       # role auto: the lower id
        assert a.link.wait_up(120) and b.link.wait_up(30), (a.link.fail_reason, b.link.fail_reason)
        assert a.link_states() == {"2/half": "up"} and b.link_states() == {"1/half": "up"}
        assert a.send(2, b"from A over half")
        assert b.got == [(1, b"from A over half")]
        assert b.send(1, b"from B")
        assert a.got == [(2, b"from B")]
        assert not a.send(5, b"nobody")                                         # only the one peer
        assert a.tx_count == 1 and b.rx_count == 1
    finally:
        for lk, s in made:
            lk.stop(); s.close()


def test_serial_bridge_on_a_plain_full_link_takes_a_big_fifo_buffer(tmp_path):
    """The p2p full-duplex group tests (mesh_modem_prep: link type full, serial fifo 4096) on the plain link: the
    bridge accepts the big buffer, keeps it once the link is up (full splits a send over its window) and delivers."""
    reg, made = Registry(), []
    try:
        for name, node, peer, rx, tx in (("A", 1, 2, "loop:pfb", "loop:pfa"), ("B", 2, 1, "loop:pfa", "loop:pfb")):
            s = Session(reg, 48000, 1024); s.open(rx, tx)
            br = SerialBridge(s, OfdmConfig(node_id=node, peer_id=peer, mode="full", freq_lo=200.0, freq_hi=2700.0),
                              str(tmp_path / name), buf_size=4096, mode="fifo", idle_s=0.5)
            br.start(); made.append((br, s))
        pa, pb = HandshakePort(str(tmp_path / "A")), HandshakePort(str(tmp_path / "B"))
        assert pa.wait_cd(True, 150) and pb.wait_cd(True, 30)
        assert made[0][0].buf_size == 4096
        msg = bytes(range(32, 127)) * 4                                         # several stream chunks
        pa.write(msg)
        got = b""
        for _ in range(20):
            got += pb.read(len(msg) - len(got), 10)
            if len(got) >= len(msg):
                break
        assert got == msg
    finally:
        for br, s in made:
            br.stop(); s.close()
