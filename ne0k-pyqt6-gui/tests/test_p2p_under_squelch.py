# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""p2p ofdm_only with the peer's signal 20 dB under the carrier threshold: ofdm.power_save off, the default, finds the
data frames by their preamble at any level, so both link types deliver.  The level squelch is power save only, for
LINE connections: the 2026-11-27 laptop link heard the peer 13 dB under carrier_db and the squelch dropped every frame.

amplitude 0.01 peak puts the OFDM signal near -51 dBFS RMS on the loop bus; carrier_db -30 is the squelch over it."""
import pytest

pytest.importorskip("scipy")             # the reference OFDM modem needs it

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.modemcfg import OfdmConfig
from modemgui.engine.p2p_link import P2pLink

QUIET = dict(amplitude=0.01, carrier_db=-30.0, freq_lo=200.0, freq_hi=2700.0)


def _pair(bus, **kw):
    reg, out = Registry(), []
    for me, peer, rx, tx in ((1, 2, f"loop:{bus}b", f"loop:{bus}a"), (2, 1, f"loop:{bus}a", f"loop:{bus}b")):
        s = Session(reg, 48000, 1024); s.open(rx, tx)
        s.keyup_tone = False
        lk = P2pLink(s, OfdmConfig(**QUIET, **kw), me, peer)
        lk.got = []
        lk.on_data = lambda src, d, l=lk: l.got.append((src, d))
        out.append((lk, s))
    for lk, _ in out:
        lk.start()
    return out


@pytest.mark.parametrize("mode", ["half", "arq"])
def test_frames_under_the_carrier_threshold_are_delivered(mode):
    made = _pair("sq" + mode, mode=mode, **({"sender": "both"} if mode == "arq" else {}))
    (a, _), (b, _) = made
    try:
        assert not a.link.cfg.power_save
        assert a.link.wait_up(120) and b.link.wait_up(30), (a.link.fail_reason, b.link.fail_reason)
        assert a.send(2, b"under the squelch")
        assert b.got == [(1, b"under the squelch")]
        assert b.send(1, b"and back")
        assert a.got == [(2, b"and back")]
    finally:
        for lk, s in made:
            lk.stop(); s.close()
