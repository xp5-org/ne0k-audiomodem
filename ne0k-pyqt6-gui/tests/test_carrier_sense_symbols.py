# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Carrier sense before keying up hears OUR symbols (cca.cs_for), not level (general.carrier_sense = symbol).

2026-11-23: room noise over carrier_db held every OFDM frame back for _defer_for_air's 40 s (p2p), and in mesh the
level burst gate read the room as one endless burst so channel_busy() never cleared.  Carrier sense now asks the cca
detector (OFDM cyclic prefix, CSS chirps, our key-up tone / CW ID by pitch): noise of any loudness, or any loud sound
that is not ours, never holds a send back; a frame of ours under that noise does.  carrier_sense = level keeps the
level sense, with the room floor (test_ofdm_carrier_floor.py)."""
import types

import numpy as np
import pytest

pytest.importorskip("scipy")

from modemgui.engine import cca, ofdm_link
from modemgui.engine.ident import KEYUP_TONE_HZ
from modemgui.engine.mesh_rx import MeshReceiver
from modemgui.engine.modemcfg import OfdmConfig

FS = 48000
BAND = (400.0, 4000.0)
THR = 10 ** (-55 / 20)                               # carrier_db -55
CFG = OfdmConfig(node_id=1, n_fft=1024, cp_ratio=0.5, freq_lo=BAND[0], freq_hi=BAND[1])


@pytest.fixture(scope="module")
def H():
    h, _ = ofdm_link._imports()
    old = dict(h.HS_OVERRIDES)
    h.HS_OVERRIDES = dict(n_fft=1024, cp_ratio=0.5)
    yield h
    h.HS_OVERRIDES = old


def _ses(cs_mode="symbol", sense_mode="level"):
    return types.SimpleNamespace(pipe=None, cs_mode=cs_mode, sense_mode=sense_mode, sense_spec=None, keyup_tone=True)


def _noise(rng, s, db):
    return (rng.standard_normal(int(s * FS)) * 10 ** (db / 20)).astype(np.float32)


def _feed(cap, x, blk=2048):
    for i in range(0, len(x), blk):
        cap.add(x[i:i + blk])


def _frame_in_noise(H, rng, room_db=-45.0, snr_db=10.0):
    sig = np.asarray(H.make_msg_audio(FS, H.MSG_GO, 1, b"", BAND), np.float64)
    sig = sig / np.sqrt(np.mean(sig ** 2)) * 10 ** ((room_db + snr_db) / 20)
    return (sig + rng.standard_normal(len(sig)) * 10 ** (room_db / 20)).astype(np.float32)


def test_carrier_sense_is_symbol_based_by_default():
    cap = ofdm_link._Capture(FS, cs=cca.cs_for(_ses(), CFG, tones=(KEYUP_TONE_HZ,)))
    assert cap.cs is not None and cap.cs_kind() == "symbol"
    assert (1024, 512) in cap.cs.spec.ofdm and KEYUP_TONE_HZ in cap.cs.spec.tones
    assert cca.cs_for(_ses(cs_mode="level"), CFG) is None                     # carrier_sense level: no detector


def test_room_noise_louder_than_carrier_db_does_not_hold_a_send(H):
    rng = np.random.default_rng(1)
    cap = ofdm_link._Capture(FS, cs=cca.cs_for(_ses(), CFG, tones=(KEYUP_TONE_HZ,)))
    lvl = ofdm_link._Capture(FS)                                              # the old fixed level sense
    room = _noise(rng, 4.0, -45.0)                                            # 10 dB over carrier_db
    _feed(cap, room); _feed(lvl, room)
    assert lvl.busy(0.6, THR)                                                 # the stall
    assert not cap.cs_busy(0.6, THR)
    _feed(cap, _frame_in_noise(H, rng))                                       # a frame of ours, 10 dB over the room
    assert cap.cs_busy(0.6, THR)
    _feed(cap, _noise(rng, 1.5, -45.0))
    assert not cap.cs_busy(0.6, THR)                                          # the room again: free


def test_loud_sounds_that_are_not_ours_do_not_hold_a_send_and_our_tone_does():
    """Symbol based, not noise based: 30 dB of broadband noise over the room, or a loud foreign tone, is not a station
    of this modem; our key-up tone is."""
    rng = np.random.default_rng(2)
    cap = ofdm_link._Capture(FS, cs=cca.cs_for(_ses(), CFG, tones=(KEYUP_TONE_HZ,)))
    _feed(cap, _noise(rng, 3.0, -45.0))
    _feed(cap, _noise(rng, 2.0, -15.0))                                       # a roar, 40 dB over carrier_db
    assert not cap.cs_busy(0.6, THR)
    t = np.arange(int(1.0 * FS)) / FS
    _feed(cap, (0.3 * np.sin(2 * np.pi * 700.0 * t)).astype(np.float32) + _noise(rng, 1.0, -45.0))
    assert not cap.cs_busy(0.6, THR)                                          # a whistle that is not ours
    _feed(cap, (0.3 * np.sin(2 * np.pi * KEYUP_TONE_HZ * t)).astype(np.float32) + _noise(rng, 1.0, -45.0))
    assert cap.cs_busy(0.6, THR)                                              # our key-up lead: a station keying


def test_mesh_carrier_sense_clears_in_room_noise_and_hears_a_frame(H):
    """Mesh (carrier_detect level): the burst gate still reads the room as one endless burst (receive under noise
    needs carrier_detect signal, test_cca), but channel_busy() -- what the MAC waits on -- hears symbols."""
    rng = np.random.default_rng(3)
    r = MeshReceiver(_ses(), CFG, 1, log=lambda m: None)
    _feed(r._cap, _noise(rng, 4.0, -45.0))
    assert r._busy_blocks(r._cap.n - FS, r._cap.n).all()                      # the level gate: unchanged
    r._in_burst = True                                                        # what _run sets from that gate
    assert not r.channel_busy()
    assert r.carrier_state().startswith("symbol")
    _feed(r._cap, _frame_in_noise(H, rng))
    assert r.channel_busy()


def test_mesh_carrier_sense_level_follows_the_room_floor():
    rng = np.random.default_rng(4)
    r = MeshReceiver(_ses(cs_mode="level"), CFG, 1, log=lambda m: None)
    assert r._cap.cs is None and r.carrier_state().startswith("level")
    _feed(r._cap, _noise(rng, 4.0, -45.0))
    assert not r.channel_busy()                                               # floor -45, threshold -35
    _feed(r._cap, _noise(rng, 0.6, -25.0))
    assert r.channel_busy()


def test_signal_mode_keeps_its_own_detector_for_both():
    ses = _ses(sense_mode="signal")
    ses.sense_spec = cca.spec_from_config(CFG, None)
    r = MeshReceiver(ses, CFG, 1, log=lambda m: None)
    assert r._cap.sense is not None and r._cap.cs is r._cap.sense and r._cap.cs_kind() == "signal"


def test_one_detector_per_session_fed_by_the_session():
    """Every capture of a session (p2p link, mesh receiver, announce round, each mesh link) shares one detector, fed
    once by the session: a detector per capture starved a 3-node in-process mesh (hub relay decodes 2 s -> 8 s)."""
    import time
    from modemgui.audio import Registry
    from modemgui.engine import Session
    s = Session(Registry(), FS, 1024)
    s.open("loop:cs1", "loop:cs1")
    try:
        a, b = cca.cs_for(s, CFG, tones=(KEYUP_TONE_HZ,)), cca.cs_for(s, CFG, tones=(KEYUP_TONE_HZ,))
        assert a is b and a.shared
        cap = ofdm_link._Capture(FS, cs=a)
        cap.add(np.zeros(4096, np.float32))
        n0 = a.n
        time.sleep(1.0)
        assert a.n - n0 >= FS // 2                    # the session's worker feeds it, from the live audio
        r = MeshReceiver(s, CFG, 1, log=lambda m: None)
        assert r._cap.cs is a
    finally:
        s.close()
