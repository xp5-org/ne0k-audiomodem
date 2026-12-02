# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The modem schedulers ask the ISM TX gate before they key up, so a gate hold never counts as air time, and the
half-duplex station ID slot that grows when the ID is longer than a window.

Gate and CSMA cases run on a fake clock; the half-window cases drive OfdmLink._tx_window on a stub with no audio."""
import threading
import time

import numpy as np
import pytest

from modemgui.audio.base import StreamSpec
from modemgui.audio.pipe import AudioPipe
from modemgui.engine import ofdm_link as ol
from modemgui.engine.mesh_mac import Csma
from modemgui.engine.modemcfg import OfdmConfig
from modemgui.engine.txrules import ChannelSense, Station, TxGate, plan


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def burst(g, clk, dur):
    d = g.request(dur)
    if d.action == "go":
        g.begin(clk.t)
        g.on_air(clk.t, dur)
        clk.t += dur
        g.end_burst()
    return d


# -- TxGate.hold_s: what a scheduler asks before keying ------------------------------------------------------

def test_hold_s_free_region_is_zero():
    g = TxGate(plan("lab-coax", Station(1.4e6, 10e3, -30.0)), clock=Clock())
    assert g.hold_s(30.0) == 0.0


def test_hold_s_duty_hold_matches_the_gate_and_is_not_air():
    clk = Clock()
    g = TxGate(plan("eu-srd", Station(868.95e6, 100e3, 10.0)), clock=clk)
    for _ in range(3):
        assert burst(g, clk, 1.0).action == "go"
        clk.t += 1.0
    w = g.hold_s(1.0)
    assert w == pytest.approx(g.next_allowed(1.0)) and w > 3000
    used = g._used(clk.t - 3600, clk.t)
    clk.t += 10.0                                         # ten seconds of hold: nothing is added to the record
    assert g._used(clk.t - 3600, clk.t) == pytest.approx(used)
    assert g.hold_s(1.0) == pytest.approx(w - 10.0)


def test_hold_s_off_time_after_a_burst():
    clk = Clock()
    g = TxGate(plan("jp-arib", Station(922e6, 200e3, 10.0, can_sense=True)), clock=clk,
               sense=ChannelSense(0.0, clock=clk))
    g.begin(clk.t); g.on_air(clk.t, 1.0); clk.t += 1.0; g.end_burst()
    assert g.hold_s(1.0) == pytest.approx(0.05 / 0.95)


def test_hold_s_refusals_are_none():
    clk = Clock()
    jp = plan("jp-arib", Station(922e6, 200e3, 10.0, can_sense=True))
    assert TxGate(jp, clock=clk, sense=ChannelSense(0.0, clock=clk)).hold_s(5.0) is None   # over the 4 s dwell
    assert TxGate(jp, clock=clk).hold_s(1.0) is None                                     # LBT and no sense


def test_session_without_gate_never_holds():
    from modemgui.audio import Registry
    from modemgui.engine import Session
    s = Session(Registry(), 48000, 1024)
    assert s.tx_gate is None and s.tx_hold_s(99.0) == 0.0


def test_gate_calls_from_two_threads_do_not_tear_the_record():
    clk = Clock()
    g = TxGate(plan("eu-srd", Station(869.525e6, 100e3, 10.0)), clock=clk)
    stop, errs = threading.Event(), []

    def ask():
        while not stop.is_set():
            try:
                g.hold_s(0.5); g.status()
                time.sleep(0.0005)
            except Exception as e:                       # deque mutated during iteration, without the lock
                errs.append(e)
    t = threading.Thread(target=ask); t.start()
    for _ in range(300):
        g.begin(clk.t); g.on_air(clk.t, 0.001); clk.t += 0.002; g.end_burst(); g._prune(clk.t)
    stop.set(); t.join()
    assert not errs


# -- AudioPipe.wait_tx: held time is not air time ------------------------------------------------------------

class _Snk:
    error = None


def test_wait_tx_does_not_count_held_time():
    p = AudioPipe(spec=StreamSpec(1000, 100, iq=True))
    p._snk = _Snk()
    p.tx_gate = TxGate(plan("lab-coax", Station(1e6, 1e3, -30.0)), clock=Clock())
    p.play(np.ones(100, np.complex64))
    p._tx_held = True
    t0 = time.monotonic()
    box = {}
    th = threading.Thread(target=lambda: box.setdefault("r", p.wait_tx(0.2)))
    th.start()
    time.sleep(0.6)
    assert th.is_alive()                                  # 0.6 s held, a 0.2 s budget untouched
    p._tx_held = False
    th.join(2.0)
    assert box["r"] is False and time.monotonic() - t0 >= 0.65     # the 0.1 s slice the release lands in counts whole


def test_wait_tx_returns_when_the_pipe_closes_while_held():
    p = AudioPipe(spec=StreamSpec(1000, 100, iq=True))
    p._snk = _Snk()
    p.tx_gate = TxGate(plan("lab-coax", Station(1e6, 1e3, -30.0)), clock=Clock())
    p.play(np.ones(100, np.complex64))
    p._tx_held = True
    threading.Timer(0.3, lambda: setattr(p, "_snk", None)).start()
    t0 = time.monotonic()
    assert p.wait_tx(0.1) is False and time.monotonic() - t0 < 2.0


# -- mesh CSMA: a hold is a busy channel ----------------------------------------------------------------------

def test_csma_hold_freezes_the_countdown_like_busy():
    import random
    c = Csma(3, slot_s=1.0, cw_slots=4, id_slot_s=0.0, tx_tail_s=0.0, rng=random.Random(5))
    c.enqueue("job", "data:1")
    t = 0.0
    assert c.poll(t, False, held=True) is None
    for _ in range(200):                                  # 20 s of hold: nothing released, no countdown drawn
        t += 0.1
        assert c.poll(t, False, held=True) is None
    assert c._backoff is None
    hold_end = t
    out = None
    while out is None and t < 60:
        t += 0.1
        out = c.poll(t, False)
    assert out == ("job", "data:1")
    assert t >= hold_end + 1.0 - 1e-9                     # one idle slot, DIFS, after the hold ended


def test_csma_hold_keeps_an_ack_back_too():
    c = Csma(0, tx_tail_s=0.0)
    c.enqueue("ack", "ack:1")
    assert c.poll(1.0, False, held=True) is None
    assert c.poll(1.1, False) == ("ack", "ack:1")


# -- half windows: cleared with the gate before anything is taken or counted ----------------------------------

class _Ident:
    def due(self, air=0.0):
        return False


class _Sess:
    def __init__(self, hold):
        self.hold, self.ident, self.keyup_tone = hold, _Ident(), False
        self.tx_gate = None if hold is None else object()

    def tx_hold_s(self, dur):
        return self.hold(dur)

    def _emit(self, ev):
        pass


def half_link(hold, air=1.0):
    lk = ol.OfdmLink.__new__(ol.OfdmLink)
    lk.cfg = OfdmConfig(node_id=1, peer_id=2, mode="half")
    lk.session = _Sess(hold)
    lk._lock, lk._stop = threading.Lock(), threading.Event()
    lk._inflight, lk._pending, lk._tail = None, None, None
    lk._tx_seq = lk._rx_next = 0
    lk._owe_ack = lk._resend_go = lk._table_due = False
    lk._rx_pend = []
    lk.capacity, lk.tx_frames, lk.retry_count, lk.fail_count, lk.tx_refused = 100, 0, 0, 0, 0
    lk.on_retry = None
    lk._tx_bat = None
    lk.logs, lk.played = [], []
    lk.log = lk.logs.append
    lk._frame_air = lambda H, n: air
    lk._frame_audio = lambda H, body, bat=None: np.zeros(int(air * lk.cfg.fs), np.float32)
    lk._play = lambda audio, what, ident=False: lk.played.append(what) or air
    return lk


def queue(lk, data=b"payload"):
    box = {}
    lk._pending = (data, threading.Event(), box)
    return box


def test_ungated_window_encodes_nothing_ahead_of_key_up():
    lk = half_link(None)
    def no_measure(H, n):
        raise AssertionError("measured a frame with no gate")
    lk._frame_air = no_measure
    queue(lk)
    assert lk._tx_window(None, 0, time.monotonic() + 3.0) == 0
    assert len(lk.played) == 1 and lk.tx_frames == 1


def test_window_hold_past_the_window_skips_it_and_spends_no_retry():
    lk = half_link(lambda dur: 30.0)
    queue(lk)
    w_end = time.monotonic() + 3.0
    for _ in range(4):
        assert lk._tx_window(None, 0, w_end) == 0
    assert lk.played == [] and lk.tx_frames == 0 and lk._inflight is None and lk._pending is not None
    assert lk.retry_count == 0 and lk.fail_count == 0
    assert sum("TX rules hold" in m for m in lk.logs) == 1


def test_window_short_hold_is_waited_out_then_sent_once():
    t_clear = time.monotonic() + 0.3
    lk = half_link(lambda dur: max(0.0, t_clear - time.monotonic()))
    queue(lk)
    t0 = time.monotonic()
    assert lk._tx_window(None, 0, time.monotonic() + 3.0) == 0
    assert time.monotonic() - t0 >= 0.25
    assert lk.played and lk.played[0].startswith("DATA seq=0") and lk.tx_frames == 1
    assert lk._inflight["sends"] == 1 and lk.retry_count == 0


def test_window_frame_refused_outright_fails_the_send():
    lk = half_link(lambda dur: None)
    box = queue(lk)
    assert lk._tx_window(None, 0, time.monotonic() + 3.0) == 0
    assert lk.played == [] and lk.tx_frames == 0 and lk.tx_refused == 1
    assert lk.fail_count == 1 and box["ok"] is False and lk._pending is None


def test_window_ack_hold_keeps_the_ack_owed():
    lk = half_link(lambda dur: 30.0)
    lk._owe_ack = True
    assert lk._tx_window(None, 0, time.monotonic() + 3.0) == 0
    assert lk._owe_ack and lk.played == []


def test_play_refused_takes_the_frame_off_tx_frames():
    lk = half_link(lambda dur: None)
    del lk._play                                          # the real _play
    lk._defer_for_air = lambda: None
    lk.tx_frames = 1
    assert lk._play(np.zeros(4800, np.float32), "DATA seq=0 ack=0 3B") == 0.0
    assert lk.tx_frames == 0 and lk.tx_refused == 1


# -- the station ID slot that grows past one window -----------------------------------------------------------

@pytest.mark.parametrize("need,windows", [(2.9, 0), (3.0, 0), (3.01, 1), (8.0, 1), (8.01, 2), (13.0, 2), (13.01, 3)])
def test_id_ext_windows_5s_window_1s_guard(need, windows):
    # one window leaves 3 s; each added window adds 5 s
    assert ol.id_ext_windows(need, 5.0, 1.0) == windows


def test_ofdm_id_windows_at_the_default_window():
    """The measured OFDM ID at 48 kHz, 4.78 s for 1 character, 6.12 s for 7 and 7.23 s for 12, after its IDX1 frame,
    about 0.6 s, and the 1.2 s own gap, at window_s 5, guard_s 1: up to 7 characters take a 10 s slot, one added
    window, and 12 a 15 s slot.  A 2 s lead on both bursts adds a window to each."""
    for id_air, windows in ((4.78, 1), (6.12, 1), (7.23, 2)):
        assert ol.id_ext_windows(0.6 + ol.OWN_GAP_S + id_air, 5.0, 1.0) == windows
    assert ol.id_ext_windows(2.6 + ol.OWN_GAP_S + 2.0 + 4.78, 5.0, 1.0) == 2
    assert ol.id_ext_windows(2.6 + ol.OWN_GAP_S + 2.0 + 7.23, 5.0, 1.0) == 3


def test_idx_frame_roundtrip_and_rejects():
    for n in range(1, ol.IDX_MAX_WINDOWS + 1):
        assert ol.OfdmLink._idx_parse(ol.OfdmLink._idx_payload(n)) == n
    good = ol.OfdmLink._idx_payload(2)
    assert ol.OfdmLink._idx_parse(good[:-1] + bytes([good[-1] ^ 1])) is None      # crc
    assert ol.OfdmLink._idx_parse(ol.OfdmLink._idx_payload(ol.IDX_MAX_WINDOWS + 1)) is None
    assert ol.OfdmLink._idx_parse(b"IDX1 is user text") is None


def test_rx_idx_skips_windows_and_delivers_nothing():
    lk = half_link(lambda dur: 0.0)
    got = []
    lk.on_data = got.append
    lk._ev = lambda *a, **k: None
    lk._mel_rx_n = lk._mel_rx_prev = 0
    lk._on_frame(0, 0, ol.OfdmLink._idx_payload(3))
    assert lk._ext_rx == 3 and got == [] and not lk._owe_ack
