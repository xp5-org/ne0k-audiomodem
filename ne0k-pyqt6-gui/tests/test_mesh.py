# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
import time

import pytest

pytest.importorskip("scipy")

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.mesh_node import MeshConfig, MeshNode, _Job
from modemgui.engine.modemcfg import CssConfig, OfdmConfig


@pytest.fixture(scope="module")
def mesh():
    """Three nodes on one shared medium (each hears the sum of the other two)."""
    reg, nodes = Registry(), {}
    for nid in (1, 2, 3):
        s = Session(reg, 48000, 1024)
        s.open(f"mix:m3/{nid}", f"mix:m3/{nid}")
        n = MeshNode(s, MeshConfig(node_id=nid, hold_s=60.0), CssConfig(), OfdmConfig(),
                     log=lambda m, i=nid: print(f"[{i}] {m}", flush=True))
        n.got = []
        n.on_data = lambda src, d, n=n: n.got.append((src, d))
        n.session_ = s
        nodes[nid] = n
    for n in nodes.values():
        n.start()
    yield nodes
    for n in nodes.values():
        n.stop(); n.session_.close()


def test_one_way_over_ofdm_with_a_bystander(mesh):
    n1, n2, n3 = mesh[1], mesh[2], mesh[3]
    payload = b"mesh one-way \x00\xff " + bytes(range(60))
    assert n1.send(2, payload)
    assert n2.got == [(1, payload)]
    assert n3.got == [] and n1.got == []
    assert n1.css_fallbacks == 0 and n1.reqs == 1
    lk = n1.links[(2, "tx")]
    assert lk.up and lk.cfg.mode == "arq" and n2.links[(1, "rx")].up
    assert time.monotonic() < n3._hold_until              # the bystander kept off the air
    assert (3, "tx") not in n1.links and not n3.links


def test_ofdm_only_never_beacons_over_css():
    """phy_mode=ofdm_only must refuse to key the CSS radio even when mesh.beacon=True: its beacon is an OFDM BEACON
    frame (MeshConfig.beacon), never a CSS one."""
    reg, made, logs = Registry(), [], {1: [], 2: []}
    try:
        for nid, mode in ((1, "ofdm_only"), (2, "css_then_ofdm")):
            s = Session(reg, 48000, 1024)
            # each on its own medium: node 1's OFDM beacons, back to back at this interval, would hold the control's
            # carrier sense busy for good
            s.open(f"mix:mo_bcn{nid}/{nid}", f"mix:mo_bcn{nid}/{nid}")
            n = MeshNode(s, MeshConfig(node_id=nid, phy_mode=mode, beacon=True,
                                        first_beacon_s=0.01, beacon_min_s=0.01, beacon_max_s=0.02,
                                        slot_s=0.01, id_slot_s=0.01),
                         CssConfig(), OfdmConfig(), log=logs[nid].append)
            n.start(); made.append((n, s))
        n1, n2 = made[0][0], made[1][0]
        # node_id-proportional first-beacon stagger (Rechirp.first_stagger_s=1.0) means node 2's
        # first beacon isn't due for ~2s, and a BEACON's actual CSS airtime is ~8s -- give it room.
        time.sleep(20.0)
        assert not any("CSS beacon" in m for m in logs[1])
        assert n1.css is None or not n1.csma.pending("beacon:")
        logged = sum("tx OFDM beacon" in m for m in logs[1])   # logged as it keys, counted once it has aired
        assert n1.beacons_tx > 0 and n1.beacons_tx <= logged <= n1.beacons_tx + 1
        assert n1.ofdm_only_violations == []     # the enqueue-time gate kept it from ever queuing
        assert n2.beacons_tx > 0                  # control: beaconing works normally for everyone else
    finally:
        for n, s in made:
            n.stop(); s.close()


def test_ofdm_only_ignores_css_handshake_and_data():
    """An ofdm_only node takes no part in CSS: it runs no CSS listener at all, so a peer's CSS REQ and DATA are
    never heard, never ACKed (acking IS a CSS transmission) and never land."""
    reg, made = Registry(), []
    try:
        for nid, mode in ((1, "css_then_ofdm"), (2, "ofdm_only")):
            s = Session(reg, 48000, 1024)
            s.open(f"mix:mo_ign/{nid}", f"mix:mo_ign/{nid}")
            n = MeshNode(s, MeshConfig(node_id=nid, phy_mode=mode, req_retries=0, data_retries=0),
                         CssConfig(), OfdmConfig())
            n.got = []
            n.on_data = lambda src, d, n=n: n.got.append((src, d))
            n.start(); made.append((n, s))
        n1, n2 = made[0][0], made[1][0]
        # n1 (css_then_ofdm) tries to reach n2 (ofdm_only): n2 must ignore the REQ (no OFDM link),
        # then ignore the CSS DATA fallback too -- the transfer must simply fail, not land quietly.
        assert n2.css._thread is None                 # no CSS listener under ofdm_only
        assert n1.send(2, b"should never land") is False
        assert n2.got == []
        assert n2.ofdm_only_violations == []          # nothing CSS ever reached it to refuse
    finally:
        for n, s in made:
            n.stop(); s.close()


def test_ofdm_only_mac_backstop():
    """Even a job that slipped past every upstream gate must never actually key the radio."""
    reg = Registry()
    s = Session(reg, 48000, 1024)
    s.open("mix:mo_bs/1", "mix:mo_bs/1")
    n = MeshNode(s, MeshConfig(node_id=1, phy_mode="ofdm_only", slot_s=0.01, id_slot_s=0.01),
                 CssConfig(), OfdmConfig())
    try:
        n.start()
        called = []
        job = _Job(lambda *a: called.append(a) or 0.0, (1, 2, 3))
        with n._lock:
            n.csma.enqueue(job, "bypass:", 0.0)
        assert job.done.wait(3.0)
        assert called == []                       # _mac's backstop refused to call job.fn
        assert job.err is not None
        assert any("OFDM_ONLY VIOLATION" in v for v in n.ofdm_only_violations)
    finally:
        n.stop(); s.close()


def test_serial_bridge_over_mesh(tmp_path):
    from modemgui.engine.serialbridge import HandshakePort, SerialBridge
    reg, made = Registry(), []
    try:
        for nid, dst in ((1, 2), (2, 1)):
            s = Session(reg, 48000, 1024)
            s.open(f"mix:mb/{nid}", f"mix:mb/{nid}")
            node = MeshNode(s, MeshConfig(node_id=nid), CssConfig(), OfdmConfig())
            br = SerialBridge(s, node, str(tmp_path / str(nid)), buf_size=64, dst=dst)
            br.start(); made.append((br, s))
        pa = HandshakePort(str(tmp_path / "1"))
        pb = HandshakePort(str(tmp_path / "2"))
        assert pa.wait_cts(True, 5)
        assert pa.send(b"serial over mesh\r\n", timeout=300)
        assert pb.read(100, 20) == b"serial over mesh\r\n"
    finally:
        for br, s in made:
            br.stop(); s.close()


def test_announce_mask_older_than_our_announce_does_not_flag_us():
    """Node 1 announces first knowing nobody (mask 0x0002).  Node 2, announcing after it, must not read that as
    'node 1 has not heard me' for the rest of the session; a mask from a LATER announce that lacks us still does."""
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.engine.ofdm_announce import AnnounceRound
    an = AnnounceRound(None, OfdmConfig(), 2, log=lambda m: None)
    an.masks[1], an.heard_end[1] = 0b0010, 100.0
    assert an._flagged()                       # we never announced: an announce lacking us does count
    an._own_ann_start = 101.0
    assert not an._flagged()                   # node 1's announce ended before ours began
    an.masks[3], an.heard_end[3] = 0b1010, 110.0
    assert an._flagged()                       # node 3 announced after us and did not hear us
    an.masks[3] = 0b1110
    assert not an._flagged()


def _blockout_node(fails):
    """A MeshNode shell for send_blockout: each send() pops the next handshake outcome from ``fails``
    ("" = delivered, else the requester link's fail_reason)."""
    import threading as _th
    import types as _ty
    from modemgui.engine import mesh_node as mn
    n = object.__new__(mn.MeshNode)
    n.mesh = _ty.SimpleNamespace(phy_mode="ofdm_only")
    n._hold_until, n._stop, n.rx_count, n.last_hs_fail = 0.0, _th.Event(), 0, ""
    n.announced, n.sends = [], 0
    n.log = lambda m: None
    n._blockout_budget_s = lambda p: 600.0
    n._announce_blockout = lambda peer, dur, again=False: n.announced.append((peer, round(dur), again))
    n.release_link = n._ensure_rx_link = lambda peer: None

    def send(peer, payload):
        n.sends += 1
        n.last_hs_fail = fails.pop(0)
        return n.last_hs_fail == ""
    n.send = send
    n.end_blockout = lambda: None
    return n


def test_blockout_req_is_repeated_while_the_peer_answers_no_probe():
    n = _blockout_node(["timeout_i_wait_probe", ""])
    assert n.send_blockout(2, b"x", duration_s=600.0, announce_end=True)
    assert n.sends == 2 and [a[2] for a in n.announced] == [False, True] and n.announced[0][:2] == (2, 600)


def test_blockout_req_not_repeated_after_other_failures_or_past_three():
    n = _blockout_node(["timeout_i_wait_bat"])
    assert not n.send_blockout(2, b"x", duration_s=600.0, announce_end=True) and len(n.announced) == 1
    n = _blockout_node(["timeout_i_wait_probe"] * 5)
    assert not n.send_blockout(2, b"x", duration_s=600.0, announce_end=True) and len(n.announced) == 3


def test_ofdm_only_answers_a_new_neighbour_before_handshaking():
    """A node that hears a neighbour for the first time beacons back within a couple of seconds (its own beacon may
    have aired before the peer listened), once per neighbour, and as the initiator holds its handshake until that
    answer is out (a handshake keeps the channel busy, so the peer would never hear us and never open a responder) and
    for ANSWER_HOLD_S after any beacon of ours (the peer's answer to it would land on our probe)."""
    import ofdm_handshake as H
    reg = Registry()
    s = Session(reg, 48000, 1024)
    s.open("mix:mo_ans/1", "mix:mo_ans/1")
    n = MeshNode(s, MeshConfig(node_id=1, phy_mode="ofdm_only", beacon=True, first_beacon_s=600.0,
                               beacon_min_s=300.0, beacon_max_s=300.0), CssConfig(), OfdmConfig())
    try:
        n.rechirp.next_at = time.monotonic() + 500.0
        n._on_ofdm_msg((48000, H.MSG_BEACON, 0, bytes([2])))
        assert n.beacon_owed and n.rechirp.next_at - time.monotonic() < 3.0
        n.ring_dst_fn = lambda: 2
        n.mesh.auto_link = True
        opened = []
        n._open_tx_link = lambda dst: opened.append(dst)
        n.rechirp.next_at = time.monotonic() + 500.0       # the answer has not aired yet
        n._on_ofdm_msg((48000, H.MSG_BEACON, 0, bytes([2])))
        assert n.rechirp.next_at - time.monotonic() > 400.0  # heard again: no second answer
        n._stop.clear()
        t = __import__("threading").Thread(target=n._keeper, daemon=True); t.start()
        time.sleep(2.5)
        assert opened == []                                  # held: our answer is owed
        n.beacon_owed = False
        n._beacon_end = time.monotonic()                     # it just aired: the peer's own answer may follow
        time.sleep(2.5)
        assert opened == []
        n._beacon_end = -1e9
        time.sleep(2.5)
        assert opened and opened[0] == 2
    finally:
        n._stop.set(); s.close()
