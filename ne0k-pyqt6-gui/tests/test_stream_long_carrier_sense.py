# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""A stream longer than LEVEL_HOLD_S is not talked over: level carrier sense, link type stream, sender both.

2026-11-23, found porting stream to the c89 GUI: the level room floor, LevelFloor with hold_s 12 s, takes a level held
over the threshold longer than any burst for the room getting louder and jumps the floor to it.  A stream is one burst
as long as its payload, so 12 s into one the floor jumped to the stream's own level, the listening end read the channel
as free and keyed its own send over the tail: a 1500 B stream of 13.4 s lost its last ~100 B, Qt-Qt alike.  The
receiver knows better: it is decoding the peer's stream chunk by chunk, and that is a station on the air.

Checked: the stream plays longer than LEVEL_HOLD_S, the other end asks to send while it plays, the stream arrives whole
and the other end's send still goes out and arrives, after it."""
import re
import threading
import time

import pytest

pytest.importorskip("scipy")

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.modemcfg import OfdmConfig
from modemgui.engine.ofdm_link import LEVEL_HOLD_S, OfdmLink


def _air(logs, what):
    for line in logs:
        m = re.search(rf"tx {what} \(([\d.]+)s\)", line)
        if m:
            return float(m.group(1))
    return None


def test_long_stream_is_not_talked_over_with_level_carrier_sense():
    reg, made, ends = Registry(), [], []
    try:
        for node, peer, rx, tx in ((1, 2, "loop:lsb", "loop:lsa"), (2, 1, "loop:lsa", "loop:lsb")):
            s = Session(reg, 48000, 1024)
            s.cs_mode = "level"                                  # general.carrier_sense level: the room-floor sense
            s.open(rx, tx)
            logs = []
            link = OfdmLink(s, OfdmConfig(node_id=node, peer_id=peer, mode="stream", sender="both"), log=logs.append)
            link.logs, link.got, link.ends = logs, [], []
            link.on_data = link.got.append
            link.on_stream = lambda ok, n, lk=link: lk.ends.append((ok, n))
            made.append((link, s)); ends.append(link)
        a, b = ends
        for lk in ends:
            lk.start()
        assert a.wait_up(120) and b.wait_up(30), (a.fail_reason, b.fail_reason)
        assert a._cap.cs_kind() == "level" and b._cap.cs_kind() == "level"

        long_msg = bytes((i * 29 + 3) & 0xFF for i in range(2500))
        reply = b"reply from B"
        res = {}
        ta = threading.Thread(target=lambda: res.__setitem__("a", a.send(long_msg)), daemon=True)
        ta.start()
        t0 = time.monotonic()                                    # B asks while A's stream is on the air
        while _air(a.logs, "STREAM 2500B") is None and time.monotonic() - t0 < 60:
            time.sleep(0.1)
        time.sleep(3.0)
        tb = threading.Thread(target=lambda: res.__setitem__("b", b.send(reply)), daemon=True)
        tb.start()
        ta.join(120); tb.join(150)
        deadline = time.monotonic() + 60
        while (not b.ends or not a.ends) and time.monotonic() < deadline:
            time.sleep(0.5)

        air = _air(a.logs, "STREAM 2500B")
        assert air is not None and air > LEVEL_HOLD_S + 2, air   # the case: a stream longer than the floor's hold
        assert res == {"a": True, "b": True}
        assert b.ends == [(True, len(long_msg))], (b.ends, [l for l in b.logs if "stream" in l])
        assert b"".join(b.got) == long_msg
        assert a.ends == [(True, len(reply))] and b"".join(a.got) == reply
    finally:
        for lk, s in made:
            lk.stop(); s.close()
