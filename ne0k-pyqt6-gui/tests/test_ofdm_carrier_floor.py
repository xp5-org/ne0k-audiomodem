# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""OFDM level carrier sense follows the room floor (ofdm.carrier_margin_db, LevelFloor as CSS).

2026-11-22 live c89<->Qt dropout test: with room noise over ofdm.carrier_db (-55 dBFS) every half-duplex DATA frame
waited out _defer_for_air's 40 s (the 0.6 s RMS never fell under the fixed threshold), and the windows fell minutes
behind.  Same in both apps; the test had to run with ofdm.carrier_db -30."""
import time

import numpy as np
import pytest

from modemgui.engine.levelfloor import LevelFloor
from modemgui.engine.ofdm_link import LEVEL_HOLD_S, _Capture

FS = 48000


def _noise(rng, s, db):
    return (rng.standard_normal(int(s * FS)) * 10 ** (db / 20)).astype(np.float32)


def _feed(cap, x, blk=1024):
    for i in range(0, len(x), blk):
        cap.add(x[i:i + blk])


def test_fixed_threshold_reads_room_noise_as_busy_and_the_floor_does_not():
    rng = np.random.default_rng(1)
    fixed = _Capture(FS, keep_s=20.0)
    adapt = _Capture(FS, keep_s=20.0, level=LevelFloor(0.05, -55.0, 10.0))
    room = _noise(rng, 4.0, -45.0)                       # 10 dB over carrier_db
    _feed(fixed, room)
    _feed(adapt, room)
    thr = 10 ** (-55.0 / 20)
    assert fixed.busy(0.6, fixed.thr(thr))               # the stall: busy for ever
    assert not adapt.busy(0.6, adapt.thr(thr))
    assert -47 < adapt.level.floor_db < -43
    _feed(adapt, _noise(rng, 0.6, -30.0))                # a station 15 dB over the room
    assert adapt.busy(0.6, adapt.thr(thr))


def test_quiet_room_keeps_the_fixed_threshold():
    rng = np.random.default_rng(2)
    cap = _Capture(FS, keep_s=20.0, level=LevelFloor(0.05, -55.0, 10.0))
    _feed(cap, _noise(rng, 3.0, -80.0))
    thr = 10 ** (-55.0 / 20)
    assert cap.thr(thr) == thr
    _feed(cap, _noise(rng, 0.6, -50.0))                  # 5 dB over carrier_db: busy, as before
    assert cap.busy(0.6, cap.thr(thr))


def test_muted_own_transmission_does_not_drag_the_floor_down():
    rng = np.random.default_rng(3)
    cap = _Capture(FS, keep_s=30.0, level=LevelFloor(0.05, -55.0, 10.0))
    _feed(cap, _noise(rng, 3.0, -45.0))
    floor = cap.level.floor_db
    cap.muted = True
    _feed(cap, np.zeros(int(6.0 * FS), np.float32))      # 6 s of our own burst, muted by _collect
    cap.muted = False
    assert abs(cap.level.floor_db - floor) < 0.5
    _feed(cap, _noise(rng, 0.6, -45.0))
    assert not cap.busy(0.6, cap.thr(10 ** (-55.0 / 20)))


def test_a_step_up_in_room_noise_is_the_room_after_the_hold():
    rng = np.random.default_rng(5)
    cap = _Capture(FS, keep_s=40.0, level=LevelFloor(0.05, -55.0, 10.0, hold_s=LEVEL_HOLD_S))
    slow = _Capture(FS, keep_s=40.0, level=LevelFloor(0.05, -55.0, 10.0))      # no hold: the CSS setting
    q = _noise(rng, 3.0, -70.0)
    _feed(cap, q); _feed(slow, q)
    thr = 10 ** (-55.0 / 20)
    loud = _noise(rng, LEVEL_HOLD_S - 2.0, -45.0)
    _feed(cap, loud); _feed(slow, loud)
    assert cap.busy(0.6, cap.thr(thr))                   # under the hold: still a burst (a frame is never cut off)
    more = _noise(rng, 4.0, -45.0)
    _feed(cap, more); _feed(slow, more)
    assert not cap.busy(0.6, cap.thr(thr))               # past it: the room
    assert slow.busy(0.6, slow.thr(thr))                 # without it: busy for minutes (the live stall, 2026-11-23)


def test_digital_silence_is_the_room_and_a_frame_on_a_quiet_line_stays_busy():
    """An idle wire line (SIP, the loop bus) is exact zeros: that IS the room.  The first version skipped zero windows
    as if they were our muted TX, learned the peer's frames as the floor and stopped hearing them."""
    rng = np.random.default_rng(6)
    cap = _Capture(FS, keep_s=40.0, level=LevelFloor(0.05, -55.0, 10.0, hold_s=LEVEL_HOLD_S))
    thr = 10 ** (-55.0 / 20)
    for _ in range(6):                                   # 3 s frames, 2 s of silence between
        _feed(cap, np.zeros(int(2.0 * FS), np.float32))
        _feed(cap, _noise(rng, 3.0, -20.0))
        assert cap.busy(0.6, cap.thr(thr))
    assert cap.level.floor_db < -100


def test_margin_zero_is_the_old_fixed_threshold():
    rng = np.random.default_rng(4)
    cap = _Capture(FS, keep_s=20.0, level=LevelFloor(0.05, -55.0, 0.0))
    _feed(cap, _noise(rng, 3.0, -45.0))
    assert cap.busy(0.6, cap.thr(10 ** (-55.0 / 20)))


# -- live: a half link on a loop bus with room noise over carrier_db at both ends --------------------------------------

def _half_pair(margin_db, noise_db=-45.0, cs_mode="level"):
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.engine.p2p_link import P2pLink

    band, fs = (200.0, 2700.0), 48000
    reg, made = Registry(), []
    rng = np.random.default_rng(7)
    for me, peer, rx, tx in ((1, 2, "loop:cfb", "loop:cfa"), (2, 1, "loop:cfa", "loop:cfb")):
        s = Session(reg, fs, 1024); s.open(rx, tx)
        s.cs_mode = cs_mode
        lk = P2pLink(s, OfdmConfig(freq_lo=band[0], freq_hi=band[1], mode="half", carrier_db=-55.0,
                                   carrier_margin_db=margin_db), me, peer)
        lk.got, lk.lines = [], []
        lk.on_data = lambda src, d, l=lk: l.got.append((src, d))
        lk.log = lambda m, l=lk: l.lines.append(m)
        made.append((lk, s))
    return made, rng, noise_db


def _add_room(link, rng, level):
    """Room noise at ``level[0]`` dBFS into the link's capture; change ``level[0]`` to step it."""
    add = link._cap.add

    def noisy(x, add=add):
        return add(x + (rng.standard_normal(len(x)) * 10 ** (level[0] / 20)).astype(x.dtype))
    link._cap.add = noisy


@pytest.mark.parametrize("cs_mode", ["symbol", "level"])
def test_half_link_sends_without_waiting_out_carrier_sense_when_the_room_gets_loud(cs_mode):
    """The room is quiet (-70 dBFS) through the handshake and steps up to -45 (10 dB over carrier_db) once the link is
    up, as on the live medium (IMPAIR snr=).  The floor learned the quiet room; the step reads as one long burst, and
    LevelFloor's slow in-burst rise alone (0.02 dB/s) left it busy for minutes: hold_s (LEVEL_HOLD_S) catches that."""
    pytest.importorskip("scipy")
    made, rng, noise_db = _half_pair(10.0, cs_mode=cs_mode)
    (a, _), (b, _) = made
    level = [-70.0]
    try:
        for lk, _ in made:
            lk.start()
        assert a.link.wait_up(150) and b.link.wait_up(30), (a.link.fail_reason, b.link.fail_reason)
        for lk, _ in made:
            _add_room(lk.link, rng, level)
        time.sleep(3.0)                                  # the quiet room into the floor
        assert all(lk.link.carrier_state().startswith(cs_mode) for lk, _ in made)
        if cs_mode == "level":
            assert all(lk.link._cap.level.floor_db < -65 for lk, _ in made)
        level[0] = noise_db
        time.sleep(LEVEL_HOLD_S + 3.0)                   # the step, held past any burst
        thr = 10 ** (-55.0 / 20)
        for lk, _ in made:                               # the room alone is over carrier_db ...
            x = lk.link._cap.get(lk.link._cap.n - int(0.6 * FS))
            assert float(np.sqrt(np.mean(x * x))) > thr
            assert not lk.link._cs_busy(0.6)             # ... and does not hold our TX back
            assert lk.link._air_busy(0.6)                # receive keeps carrier_db: a burst is never missed
        for src, dst, msg in ((a, b, b"through the room, A"), (b, a, b"through the room, B"),
                              (a, b, b"and again, A")):
            t0 = time.monotonic()
            assert src.send(dst.link.cfg.node_id, msg), "\n".join(["--A"] + a.lines[-30:] + ["--B"] + b.lines[-30:])
            dt = time.monotonic() - t0
            assert dst.got[-1][1] == msg
            assert dt < 25.0, f"{msg!r} took {dt:.0f} s (carrier sense held it: a 5 s window is ~15 s a frame)"
        assert a.link.state == b.link.state == "up"
    finally:
        for lk, s in made:
            lk.stop(); s.close()
