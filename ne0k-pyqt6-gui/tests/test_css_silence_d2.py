# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""D2: a header-only frame after exact digital silence is read live, never only by a tier 3 refit.

Exact zeros give every symbol conf 0, and the hard decision reads that as 1.  Barker-13 opens with five 1s, so
four silent symbols, the first weak chirp and the alternating training run-in spelled 11/13 inside the run-in;
the confidence gate has no noise baseline in silence and let it through.  The payload was then read early and only
the refit at offset +20 found the frame, 0.5-2 s late.  A symbol with no decision now matches nothing.  Loopback,
mixing tests and our own TX zero padding make exact silence; real rooms mostly do not."""
import numpy as np
import pytest

from test_css_delivery import FS, C, _Rx, _chirps, _cm, _pkt


def _live_once(x, key, end, tag="short"):
    h = _Rx().run(x)
    got = h.got(key)
    assert len(got) == 1, h.why()
    late = (got[0][1] - end) / FS
    first = [l for l in h.chunk_lines(tag) if l.startswith("css rx chunk 0 ")]
    assert first and " via mf " in first[0], (first, h.why())
    return late, h


@pytest.mark.parametrize("seq", range(12))
@pytest.mark.parametrize("mtype", ["TYPE_ACK", "TYPE_OFDM_HS_REQ"])
def test_every_ack_and_req_after_exact_silence_reads_live(mtype, seq):
    """The PLAN's repro: every ACK / REQ tried, seq 0-11, after exact digital silence was read only by
    mf_refit_off+20.  Now each is read live by the short scanner and handed up under 1 s after its last chirp."""
    pcm, key = _pkt(getattr(_cm(), mtype), seq)
    req = _chirps(pcm)
    lead = 2 * FS
    x = np.concatenate([np.zeros(lead, np.float32), req, np.zeros(6 * FS, np.float32)])
    late, h = _live_once(x, key, lead + len(req))
    assert late < 1.0, (late, h.why())
    assert not any("refit" in l for l in h.chunk_lines("short")), h.why()


def test_a_beacon_with_seq_0_after_exact_silence_reads_live():
    cm = _cm()
    pcm, key = _pkt(cm.TYPE_BEACON, 0, dst=cm.BROADCAST_ID)
    b = _chirps(pcm)
    x = np.concatenate([np.zeros(2 * FS, np.float32), b, np.zeros(6 * FS, np.float32)])
    late, h = _live_once(x, key, 2 * FS + len(b))
    assert late < 1.0, (late, h.why())


@pytest.mark.parametrize("gap_s", [0.0, 0.3, 1.5])
def test_a_req_right_after_our_own_zeroed_tx_reads_live(gap_s):
    """Our own TX reaches the scanners as zeros with hear_own off; the tracker still hears it: the peer's REQ starts
    gap_s after our ACK ends, with exact silence in between too."""
    pcm, key = _pkt(_cm().TYPE_OFDM_HS_REQ, 5)
    req = _chirps(pcm)
    mine = _chirps(_pkt(_cm().TYPE_ACK, 3, dst=2, src=C)[0])
    lead = len(mine) + int(gap_s * FS) + FS
    x = np.concatenate([np.zeros(lead, np.float32), req, np.zeros(6 * FS, np.float32)])
    a = FS
    x[a:a + len(mine)] = mine
    h = _Rx().run(x, own=((a, a + len(mine)),))
    got = h.got(key)
    assert len(got) == 1, h.why()
    assert (got[0][1] - (lead + len(req))) / FS < 1.0, h.why()
    first = [l for l in h.chunk_lines("short") if l.startswith("css rx chunk 0 ")]
    assert first and " via mf " in first[0], (first, h.why())


def test_a_data_after_exact_silence_reads_live_on_the_main_scanner():
    """The main geometry has the same run-in: a one-chunk DATA after exact silence is read live too."""
    pcm, key = _pkt(_cm().TYPE_DATA, 4, b"hi")
    d = _chirps(pcm)
    x = np.concatenate([np.zeros(2 * FS, np.float32), d, np.zeros(6 * FS, np.float32)])
    late, h = _live_once(x, key, 2 * FS + len(d), tag="main")
    assert late < 3.0, (late, h.why())
