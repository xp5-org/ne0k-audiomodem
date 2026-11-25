# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""UdpBridge on the broadcast carrier with a saved BAT (udp.bat_file): the link config comes from the file and the
link is preset from its tables, the sender as saved and a receiver with the two swapped.  The constructor named an
undefined iq_link here, so ofdm_broadcast with udp.bat_file set never opened (NameError)."""
import json
from types import SimpleNamespace

from modemgui.engine.modemcfg import OfdmConfig
from modemgui.engine.udpbridge import BROADCAST, UdpBridge


def _saved(tmp_path):
    p = tmp_path / "bat.json"
    p.write_text(json.dumps({"config": {"n_fft": 1024, "cp_ratio": 0.25, "freq_lo": 234.375, "freq_hi": 2671.875,
                                        "node_id": 9, "peer_id": 9},
                             "tx_bat": "92" * 17 + "40", "rx_bat": "49" * 17 + "20"}))
    return str(p)


def _cfg(path, role):
    return SimpleNamespace(role=role, listen_host="127.0.0.1", listen_port=0, dest_host="127.0.0.1", dest_port=0,
                           bat_file=path, chunk_bytes=128, sender_id=1)


def test_bat_file_presets_the_broadcast_link(tmp_path):
    path = _saved(tmp_path)
    send = UdpBridge(SimpleNamespace(), OfdmConfig(node_id=1, peer_id=2), _cfg(path, "send"))
    recv = UdpBridge(SimpleNamespace(), OfdmConfig(node_id=2, peer_id=1), _cfg(path, "receive"))
    tx, rx = bytes.fromhex("92" * 17 + "40"), bytes.fromhex("49" * 17 + "20")
    assert send.link.preset == (tx, rx)
    assert recv.link.preset == (rx, tx)
    for br, peer in ((send, BROADCAST), (recv, 1)):
        c = br.link.cfg
        assert (c.mode, c.chunk_bytes, c.peer_id, c.n_fft, c.freq_lo) == ("bcast", 128, peer, 1024, 234.375)
