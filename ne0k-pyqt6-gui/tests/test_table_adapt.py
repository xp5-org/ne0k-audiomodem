# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Table change during a running p2p link (half): carriers that drop out are graded out by the receiver (MSG_TABLE)
and the sender switches at its next frame, without dropping the link.  engine/linktable.py + ofdm_link.py."""
import numpy as np
import pytest

from modemgui.engine import linktable as LT


def _q(err, ref, ok=True, headroom=100.0):
    return {"err": np.asarray(err, float), "ref": np.asarray(ref, float), "ok": ok, "headroom_pct": headroom,
            "n_sym": 4}


def test_floors_match_the_modem():
    pytest.importorskip("scipy")
    from modemgui.engine.ofdm_link import _imports
    _imports()
    import ofdm_modem
    assert LT.SNR_FLOOR_DB == {b: v for b, v in ofdm_modem.SNR_FLOOR_DB.items()}


def test_clean_frames_never_regrade_even_with_a_noisy_carrier():
    t = LT.RxTableTracker([4, 4, 4, 4])
    new, why = t.observe([_q([1e-3, 1e-3, 1.0, 1e-3], [4, 4, 4, 4])])          # carrier 2 at 6 dB, frame fine
    assert new is None and why == "frames clean"


def test_trouble_drops_dead_carriers_and_lowers_noisy_ones_never_raises():
    t = LT.RxTableTracker([4, 4, 2, 4, 0])
    # carrier 0: 26 dB (stays 4: never raised to 6); 1: dead (-6 dB) -> 0; 2: 26 dB at QPSK stays 2;
    # 3: 15 dB -> under 16-QAM's 14 + 3 -> QPSK (7 + 3 <= 15); 4 off stays off
    err = [4 * 10 ** -2.6, 4 * 10 ** 0.6, 4 * 10 ** -2.6, 4 * 10 ** -1.5, 0]
    assert t.observe([_q(err, [4, 4, 4, 4, 0], ok=False)])[0] is None             # one failed window is not enough
    new, why = t.observe([_q(err, [4, 4, 4, 4, 0], ok=False)])
    assert why == "2 frames failed in a row"
    assert new.tolist() == [4, 0, 2, 2, 0]
    assert LT.describe_change([4, 4, 2, 4, 0], new).startswith("carriers 1 -> 0; 3 4->2")


def test_low_rs_headroom_counts_as_trouble_and_empty_tables_are_refused():
    t = LT.RxTableTracker([2, 2])
    new, _ = t.observe([_q([1e-3, 2.0], [2, 2], headroom=25.0)])
    assert new.tolist() == [2, 0]
    t = LT.RxTableTracker([2, 2])
    t.observe([_q([2.0, 2.0], [2, 2], ok=False)])
    new, why = t.observe([_q([2.0, 2.0], [2, 2], ok=False)])
    assert new is None and "no table left" in why


def test_a_one_off_burst_cannot_grade_good_carriers_out():
    t = LT.RxTableTracker([2, 2, 2])
    t.observe([_q([3.0, 1e-3, 3.0], [2, 2, 2], ok=False)])             # a collision: carriers 0 and 2 look dead
    new, _ = t.observe([_q([1e-3, 3.0, 1e-3], [2, 2, 2], ok=False)])   # next window only carrier 1 is bad
    assert new is None                                                  # nothing was bad in BOTH: no change
    t = LT.RxTableTracker([2, 2, 2])
    t.observe([_q([3.0, 3.0, 1e-3], [2, 2, 2], ok=False)])
    t.observe([_q([1e-3, 1e-3, 1e-3], [2, 2, 2])])                     # a frame decodes cleanly: the streak is over
    assert t.observe([_q([3.0, 3.0, 1e-3], [2, 2, 2], ok=False)])[0] is None


def test_spurious_candidates_do_not_count_when_a_frame_decoded():
    t = LT.RxTableTracker([2, 2, 2])
    good = _q([1e-3, 1e-3, 1e-3], [2, 2, 2])
    junk = _q([3.0, 3.0, 3.0], [2, 2, 2], ok=False)                 # an SC peak in noise: fails RS, all carriers bad
    assert t.observe([junk, good, junk]) == (None, "frames clean")
    # nothing decoded: the frame-like candidate (one dead carrier) is graded, not the junk
    t.observe([junk, _q([1e-3, 3.0, 1e-3], [2, 2, 2], ok=False), junk])
    new, _ = t.observe([junk, _q([1e-3, 3.0, 1e-3], [2, 2, 2], ok=False), junk])
    assert new.tolist() == [2, 0, 2]


def _stub_link():
    """An OfdmLink with just the table-change state (no audio): for the candidate / generation rules."""
    import threading
    from modemgui.engine.ofdm_link import OfdmLink
    from modemgui.engine.modemcfg import OfdmConfig
    lk = OfdmLink.__new__(OfdmLink)
    lk.cfg = OfdmConfig(mode="oneway")         # not half: _on_table skips the window capacity
    lk.log, lk.lines = None, []
    lk.log = lk.lines.append
    lk._lock, lk._inflight, lk._tail, lk.capacity = threading.Lock(), None, None, 200
    lk._rx_pend, lk._table_due, lk.rx_gen, lk.tx_gen = [], False, 0, 0
    lk._ev = lambda *a, **k: None
    lk.table_changes_rx = lk.table_changes_tx = 0
    lk._tracker = LT.RxTableTracker([2, 2, 2, 2])
    lk._rx_bat, lk._rx_wire = np.array([2, 2, 2, 2]), b"\x00"
    lk._tx_bat, lk._tx_wire, lk._band = np.array([2, 2, 2, 2]), b"\x00", (200.0, 2700.0)
    lk._tx_band = lk._rx_band = lk._band          # full fdd reads the update on its own sub-band
    return lk


def test_undecodable_windows_never_drop_a_sent_table():
    """2026-11-22 c89 <-> Qt: the receiver dropped its update after 4 undecodable windows while the peer HAD switched
    to it, then graded a new one on the wrong table that the peer refused: the ends stayed apart for good."""
    lk = _stub_link()
    g1 = dict(bat=np.array([2, 0, 2, 2]), wire=b"g1", gen=1, sent=0)
    lk._rx_pend = [g1]
    for _ in range(8):                                  # sent, then nothing decodes at any table
        g1["sent"] += 1
        lk._table_unseen(decoded=False)
    assert lk._rx_pend == [g1] and not lk._table_due    # stopped sending, still a decode candidate
    lk._table_confirmed(g1)                             # a frame decodes at it after all
    assert lk.rx_gen == 1 and lk._rx_pend == [] and list(lk._rx_bat) == [2, 0, 2, 2]


def test_a_frame_at_the_current_table_proves_the_peer_did_not_switch():
    lk = _stub_link()
    g2, g1 = dict(bat=np.array([2, 0, 0, 2]), wire=b"g2", gen=2, sent=1), dict(bat=np.array([2, 0, 2, 2]), wire=b"g1", gen=1, sent=4)
    lk._rx_pend = [g2, g1]
    lk._table_unseen(decoded=True)
    assert lk._rx_pend == [g2] and lk._table_due        # the older one never landed; the newest is sent again
    g2["sent"] = 4
    lk._table_unseen(decoded=True)
    assert lk._rx_pend == [] and not lk._table_due      # sent 4 times and the peer still on the current: dropped


def test_a_regrade_starts_from_the_lowest_candidate_and_takes_the_next_generation():
    lk = _stub_link()
    lk._rx_pend = [dict(bat=np.array([2, 0, 2, 2]), wire=b"g1", gen=1, sent=4)]
    bad = _q([1e-3, 0.0, 3.0, 1e-3], [2, 0, 2, 2], ok=False)          # measured at the newest candidate
    lk._grade([bad]); lk._grade([bad])                                  # two failed windows
    assert [p["gen"] for p in lk._rx_pend] == [2, 1]
    assert list(lk._rx_pend[0]["bat"]) == [2, 0, 0, 2]


def test_the_sender_takes_any_newer_generation_whatever_table_it_names():
    pytest.importorskip("scipy")
    from modemgui.engine.ofdm_link import _imports
    from ofdm_modem import bat_to_bytes
    H, _ = _imports()
    lk = _stub_link()
    n = H.hs_data_cfg(lk.cfg.fs, lk._band, lk.cfg.chunk_bytes)["n_data_carriers"]
    lk._tx_bat = np.full(n, 2); lk._tx_wire = bat_to_bytes(lk._tx_bat)
    t1, t2 = np.full(n, 2), np.full(n, 2)
    t1[5] = 0; t2[5] = t2[6] = 0
    lk._on_table(H, 1, 0x1234, bat_to_bytes(t1))         # proof names nothing we sent: not checked
    assert lk.tx_gen == 1 and lk._tx_bat[5] == 0
    lk._on_table(H, 1, 0, bat_to_bytes(t2))              # same generation again: ignored
    assert lk._tx_bat[6] == 2
    lk._on_table(H, 2, H.crc16(bat_to_bytes(np.full(n, 2))), bat_to_bytes(t2))   # newer, names our OLD table: taken
    assert lk.tx_gen == 2 and lk._tx_bat[6] == 0
    lk._on_table(H, 1, 0, bat_to_bytes(np.full(n, 2)))   # older: ignored
    assert lk.tx_gen == 2


def test_a_table_too_big_for_a_chunk_goes_in_pieces_and_is_joined_by_generation():
    """full duplex: duplex ec on 200-2700 Hz has 46 data carriers, so its TBL1 is 27 B and a stream chunk carries 26 B
    (chunk_bytes 32 - HDR 6): it goes as TBF1 pieces in consecutive filler chunks.  One that fits goes whole."""
    pytest.importorskip("scipy")
    from modemgui.engine import ofdm_link as OL
    OL._imports()                                                                  # puts ofdm_modem on the path
    from ofdm_modem import bat_to_bytes
    room = 32 - OL.HDR
    lk = _stub_link()
    lk._tbf = {}
    body = lk._tbl_payload(dict(gen=3, wire=bat_to_bytes(np.full(46, 2))))
    assert len(body) == 27
    parts = OL.OfdmLink._tbl_split(body, 3, room)
    assert len(parts) == 2 and all(len(q) <= room and q[:4] == OL.TBF_MAGIC for q in parts)
    assert OL.OfdmLink._tbl_split(body[:room], 3, room) == [body[:room]]          # fits: whole, as before
    assert lk._tbf_take(parts[1]) is None                                          # order does not matter
    assert lk._tbf_take(parts[1]) is None                                          # a repeat is harmless
    got = lk._tbf_take(parts[0])
    assert got == body and OL.OfdmLink._tbl_parse(got)[0] == 3
    other = OL.OfdmLink._tbl_split(lk._tbl_payload(dict(gen=4, wire=bat_to_bytes(np.full(46, 1)))), 4, room)
    assert lk._tbf_take(other[0]) is None and lk._tbf_take(parts[0]) is None      # gens never mix
    assert OL.OfdmLink._tbl_parse(lk._tbf_take(other[1]))[0] == 4
    assert lk._tbf_take(b"TBF1" + bytes([5, 0x20])) is None                        # no piece: not a fragment
    assert lk._tbf_take(b"TBF1" + bytes([5, 0x32]) + b"x") is None                 # index past count: ignored
    bad = bytearray(parts[1]); bad[-1] ^= 1                                        # a damaged join fails the crc
    lk._tbf_take(parts[0])
    assert OL.OfdmLink._tbl_parse(lk._tbf_take(bytes(bad))) is None


# -- live: two links on a loop bus, carriers jammed in one direction once the link is up ------------------------------

def _data_carrier_hz(fs, band, chunk):
    from modemgui.engine.ofdm_link import _imports
    H, _ = _imports()
    cfg = H.hs_data_cfg(fs, band, chunk)
    occ = [i for i in range(cfg["n_occupied"]) if i % cfg["pilot_spacing"]]
    return [(cfg["bin_lo"] + i) * cfg["sc_spacing_hz"] for i in occ]


def _wait(cond, s):
    import time
    end = time.monotonic() + s
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.25)
    return cond()


@pytest.mark.parametrize("mode", ["half", "full-fdd", "full-ec"])
def test_jammed_carriers_are_graded_out_and_the_link_stays_up(mode):
    """half: the TBL1 rides an ACK-type frame in our window.  full (fdd / ec, 2026-11-23): the same grading from the
    stream listener's decodes, the TBL1 rides a filler chunk of our stream, the peer switches at its next chunk."""
    pytest.importorskip("scipy")
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.engine.p2p_link import P2pLink

    band, fs = (200.0, 2700.0), 48000
    kw = dict(mode="half") if mode == "half" else dict(mode="full", duplex=mode[5:], channel="line")
    bus = "tad" + mode.replace("-", "")
    reg, made = Registry(), []
    for me, peer, rx, tx in ((1, 2, f"loop:{bus}b", f"loop:{bus}a"), (2, 1, f"loop:{bus}a", f"loop:{bus}b")):
        s = Session(reg, fs, 1024)
        if mode != "half":
            s.keyup_tone = False                                      # a line: no PL lead (as test_duplex_p2p)
        s.open(rx, tx)
        lk = P2pLink(s, OfdmConfig(freq_lo=band[0], freq_hi=band[1], **kw), me, peer)
        lk.got, lk.lines = [], []
        lk.on_data = lambda src, d, l=lk: l.got.append((src, d))
        lk.log = lambda m, l=lk: l.lines.append(m)
        made.append((lk, s))
    (a, _), (b, _) = made
    rx = lambda: b"".join(d for _, d in b.got)                        # full duplex delivers a byte stream
    log = lambda: "\n".join(["--B"] + b.lines[-50:] + ["--A"] + a.lines[-50:])
    try:
        for lk, _ in made:
            lk.start()
        assert a.link.wait_up(150) and b.link.wait_up(30), (a.link.fail_reason, b.link.fail_reason)
        la, lb = a.link, b.link
        assert a.send(2, b"before the jam") and _wait(lambda: rx().endswith(b"before the jam"), 10)
        bits0 = la._tx_bat.copy()

        # Jam 6 data carriers of the A -> B direction at B's input (a tone on each, well over the frame's level
        # there): two runs of 3, a quarter and two thirds of the way up A's TX band (fdd: its sub-band)
        hz = _data_carrier_hz(fs, la._tx_band, la.cfg.chunk_bytes)
        assert len(hz) == len(bits0)
        q, t = len(hz) // 4, (2 * len(hz)) // 3
        jam_k = [q, q + 1, q + 2, t, t + 1, t + 2]
        assert all(int(bits0[k]) == 2 for k in jam_k), bits0.tolist()
        f = np.array([hz[k] for k in jam_k])                         # on the bins: those carriers only
        n0 = [0]
        add = lb._cap.add

        def jammed(x, add=add):
            tt = (n0[0] + np.arange(len(x))) / fs
            n0[0] += len(x)
            return add(x + 0.02 * np.sin(2 * np.pi * f[:, None] * tt).sum(axis=0).astype(x.dtype))
        lb._cap.add = jammed

        if mode != "half":                                           # the stream never stops: grading needs no send
            assert _wait(lambda: la.tx_gen >= 1, 90), log()
        assert a.send(2, b"through the jam, one"), log()
        assert a.send(2, b"through the jam, two"), log()
        assert _wait(lambda: rx().endswith(b"through the jam, onethrough the jam, two"), 20), (rx(), log())
        assert a.link is la and b.link is lb                          # never re-handshaked: the same links
        assert la.state == lb.state == "up"
        assert _wait(lambda: la.tx_gen >= 1 and lb.rx_gen == la.tx_gen and not lb._rx_pend, 30), \
            (la.tx_gen, lb.rx_gen, lb._rx_pend, log())
        assert all(int(la._tx_bat[k]) < 2 for k in jam_k), la._tx_bat.tolist()       # every jammed carrier went down
        assert sum(int(la._tx_bat[k]) == 0 for k in jam_k) >= 4, la._tx_bat.tolist()  # most of them out
        rest = [k for k in range(len(bits0)) if k not in jam_k and bits0[k] == 2]
        assert sum(int(la._tx_bat[k]) == 2 for k in rest) >= len(rest) - 4, la._tx_bat.tolist()  # the rest untouched
        assert np.array_equal(la._tx_bat, lb._rx_bat)
        assert la._tx_bat.sum() > 0 and la.capacity > 0
        assert any("table: frames from 1 in trouble" in m for m in b.lines)
        assert any("graded our TX, now gen" in m for m in a.lines)
        if mode != "half":
            assert any("TBL1 gen=" in m for m in b.lines)                               # it rode B's stream
            assert any("carrier at gen" in m for m in a.lines)                          # A re-paced its chunks
    finally:
        for lk, s in made:
            lk.stop(); s.close()


# -- the way back up (FRAME_TIMING 3.7a part B) ------------------------------------------------------------------


def _at(snr_db):
    """frame_quality for carriers at these SNRs (ref 1)."""
    snr = np.asarray(snr_db, float)
    return _q(10 ** (-snr / 10), np.ones_like(snr))


def test_a_clean_link_steps_loaded_carriers_one_level_up_after_the_rise_time():
    now = [0.0]
    t = LT.RxTableTracker([2, 2, 2, 0, 1], max_bits=6, rise_s=10.0, clock=lambda: now[0])
    # 0: 30 dB clears every floor, but goes ONE step (2 -> 3); 1: 17 dB under 3's 12.5 + 6 = 18.5 (stays, though it
    # clears 15.5 for a step down: the hysteresis); 2: 19 dB -> 3; 3: at 0, never up from the data; 4: 14 dB -> 2
    q = _at([30, 17, 19, 40, 14])
    now[0] = 20.0
    for _ in range(LT.HISTORY - 1):
        assert t.observe([q]) == (None, "frames clean")                 # HISTORY frames pooled first
    new, why = t.observe([q])
    assert new.tolist() == [3, 2, 3, 0, 2] and "clear the next floor" in why
    assert t.observe([q], up=False) == (None, "frames clean")           # an update out: no step up


def test_the_step_up_waits_for_the_rise_time_and_the_cap():
    now = [0.0]
    t = LT.RxTableTracker([2, 2], max_bits=6, rise_s=10.0, clock=lambda: now[0])
    now[0] = 4.0
    for _ in range(LT.HISTORY):
        new, why = t.observe([_at([30, 30])])
    assert new is None and "held 6 s more" in why
    now[0] = 10.0
    assert t.observe([_at([30, 30])])[0].tolist() == [3, 3]
    t.changed()                                                          # sent: the timer starts again
    t.reset([3, 3])
    for _ in range(LT.HISTORY):
        assert t.observe([_at([30, 30])])[0] is None
    t = LT.RxTableTracker([2, 2], max_bits=2, rise_s=0.0)               # max bits per carrier: the ceiling
    for _ in range(LT.HISTORY):
        assert t.observe([_at([40, 40])])[0] is None


def test_the_step_down_waits_for_the_fall_time():
    now = [0.0]
    t = LT.RxTableTracker([2, 2], fall_s=30.0, clock=lambda: now[0])
    now[0] = 10.0
    new, why = t.observe([_q([1e-3, 2.0], [2, 2], headroom=25.0)])
    assert new is None and "step down held 20 s more" in why
    now[0] = 30.0
    assert t.observe([_q([1e-3, 2.0], [2, 2], headroom=25.0)])[0].tolist() == [2, 0]
    t = LT.RxTableTracker([2, 2])                                        # fall_s 0 (default): at once
    assert t.observe([_q([1e-3, 2.0], [2, 2], headroom=25.0)])[0].tolist() == [2, 0]


def test_a_step_up_goes_out_as_the_next_generation_only_from_a_settled_table():
    from modemgui.engine.ofdm_link import _imports
    _imports()
    lk = _stub_link()
    lk._prq = None
    lk._tracker = LT.RxTableTracker([2, 2, 2, 2], rise_s=0.0)
    for _ in range(LT.HISTORY):
        lk._grade([_at([30, 30, 10, 30])])
    assert len(lk._rx_pend) == 1 and lk._rx_pend[0]["bat"].tolist() == [3, 3, 2, 3]
    assert lk._rx_pend[0]["gen"] == 1 and lk._table_due
    assert any("show room" in x for x in lk.lines)
    lk._grade([_at([30, 30, 30, 30])])                                   # out, not seen in use: no second step
    assert len(lk._rx_pend) == 1


def test_a_reprobe_request_is_framed_and_checked():
    from modemgui.engine.ofdm_link import OfdmLink, PRQ_MAGIC, _imports
    _imports()
    b = OfdmLink._prq_payload(7)
    assert b[:4] == PRQ_MAGIC and len(b) == 7 and OfdmLink._prq_parse(b) == 7
    assert OfdmLink._prq_parse(b[:4] + b"\x08" + b[5:]) is None          # damaged
    assert OfdmLink._prq_parse(b + b"\x00") is None


def test_the_probe_brings_back_only_carriers_at_zero_at_most_reprobe_bits():
    from modemgui.engine.ofdm_link import _imports
    _imports()
    lk = _stub_link()
    lk._prq = None
    lk.cfg.reprobe_bits, lk.cfg.max_bits_per_bin = 2, 6
    lk._rx_bat = np.array([2, 0, 3, 0, 0])
    lk._tracker = LT.RxTableTracker(lk._rx_bat)

    class FakeH:
        @staticmethod
        def data_bat(wire, fs, band, chunk):
            return np.asarray(wire, dtype=np.int32)
    # the probe says 0: 6 (keeps its 2: lowering and raising loaded carriers is the data's job), 1: 4 (back at 2, the
    # slew limit), 2: 1 (keeps 3: a probe in a fade must not lower), 3: 1 (back at 1), 4: 0 (stays off)
    lk._probe_merge(FakeH, (None, [6, 4, 1, 1, 0], {"bat_summary": "x", "snr_median_db": 20}))
    assert lk._rx_pend[0]["bat"].tolist() == [2, 2, 3, 1, 0]
    assert lk._neg_rx.tolist() == [6, 4, 1, 1, 0]
    assert any("re-probed" in x and "2 carrier(s) back" in x for x in lk.lines)
    lk._rx_pend.clear()
    lk._probe_merge(FakeH, (None, [6, 0, 1, 0, 0], {}))                  # nothing at 0 comes back: no update
    assert not lk._rx_pend and "nothing to bring back" in lk.lines[-1]
