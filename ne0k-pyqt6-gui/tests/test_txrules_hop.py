# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Frequency hopping and adaptive frequency agility in the TX rules, driven by the rules file and the station's
channel set alone.  Fake clock throughout."""
import json

import numpy as np
import pytest

from modemgui.audio.base import StreamSpec
from modemgui.audio.pipe import AudioPipe
from modemgui.audio import rfhint
from modemgui.engine import txrules as tr
from modemgui.engine.txrules import GO, REFUSE, WAIT, ChannelSense, RulesError, Station, TxGate, plan


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


FHSS50 = tr.parse_channels("902.2M:500k:50")


def hopper(chans=FHSS50, bw=200e3, eirp=30.0, dwell=0.4, seed=1, **kw):
    return Station(chans[0], bw, eirp, hopping=True, channels=chans, hop_dwell_s=dwell, hop_seed=seed, **kw)


def go(g, clk, dur):
    d = g.request(dur)
    if d.action == GO:
        g.begin(clk.t)
        g.on_air(clk.t, dur)
        clk.t += dur
        g.end_burst()
    return d


# -- the channel set and the hop order ------------------------------------------------------------------------

def test_parse_channels_forms():
    assert len(FHSS50) == 50 and FHSS50[0] == 902.2e6 and FHSS50[-1] == pytest.approx(926.7e6)
    assert tr.parse_channels("868.1M/868.3M, 868.5M") == (868.1e6, 868.3e6, 868.5e6)
    assert tr.parse_channels("915M:1M:2 920M") == (915e6, 916e6, 920e6)
    for bad, want in (("868.1M,868.1M", "twice"), ("868Q", "not a frequency"), ("1M:2M", "neither"),
                      ("1M:1k:0", "1-10000")):
        with pytest.raises(RulesError, match=want):
            tr.parse_channels(bad)


def test_hop_order_is_a_seeded_permutation_pinned_for_c89():
    assert tr.hop_order(10, 1) == [3, 1, 0, 2, 6, 7, 8, 5, 4, 9]
    assert tr.hop_order(50, 7)[:10] == [49, 9, 30, 47, 40, 12, 8, 23, 10, 22]
    assert sorted(tr.hop_order(50, 7)) == list(range(50)) and tr.hop_order(50, 7) != tr.hop_order(50, 8)
    assert tr.hop_order(5, 0) == tr.hop_order(5, 0x2545F491)          # seed 0 takes the fixed nonzero start


# -- plans from the rules file ----------------------------------------------------------------------------------

def test_fcc_fhss_narrow_50_channels():
    p = plan("us-15.247-fhss", hopper())
    assert p.sub_band.id == "915" and p.access.per_channel and p.hopping and len(p.channels) == 50
    assert "hopping 50 channels" in p.describe() and "caps per channel" in p.describe()


def test_fcc_fhss_needs_the_channel_count_and_spacing_from_the_file():
    with pytest.raises(RulesError, match="hopping needs at least 50 channels, have 40"):
        plan("us-15.247-fhss", hopper(chans=tr.parse_channels("902.2M:500k:40")))
    with pytest.raises(RulesError, match="20 kHz apart, need 200"):
        plan("us-15.247-fhss", hopper(chans=tr.parse_channels("902.2M:20k:60")))
    with pytest.raises(RulesError, match="rule covers frequency hopping only"):
        plan("us-15.247-fhss", Station(915e6, 200e3, 30.0))


def test_fcc_fhss_wide_channels_take_the_25_channel_rule_and_its_power():
    p = plan("us-15.247-fhss", hopper(chans=tr.parse_channels("902.5M:1M:25"), bw=300e3, eirp=28.0))
    assert p.sub_band.id == "915w" and p.access.on_window_s == 10.0
    with pytest.raises(RulesError, match="EIRP 33.0 dBm over 30.0"):
        plan("us-15.247-fhss", hopper(chans=tr.parse_channels("902.5M:1M:25"), bw=300e3, eirp=33.0))


def test_hopping_needs_channels_and_a_dwell():
    with pytest.raises(RulesError, match="needs a channel set"):
        plan("us-15.247-fhss", Station(915e6, 200e3, 30.0, hopping=True))
    with pytest.raises(RulesError, match="hop_dwell"):
        plan("us-15.247-fhss", hopper(dwell=0.0))


def test_whole_set_must_sit_in_one_sub_band():
    with pytest.raises(RulesError, match="not inside any sub-band"):
        plan("us-15.247-fhss", hopper(chans=tr.parse_channels("925M:500k:50")))


def test_eu_afa_needs_the_files_channel_count():
    one = Station(868.3e6, 100e3, 10.0, afa=True, can_sense=True)
    with pytest.raises(RulesError, match="agility needs at least 2 channels, have 1"):
        plan("eu-srd", one, access="lbt")
    two = Station(868.3e6, 100e3, 10.0, afa=True, can_sense=True, channels=(868.1e6, 868.3e6))
    p = plan("eu-srd", two, access="lbt")
    assert p.agile and p.channels == (868.1e6, 868.3e6) and "agile over 2 channels" in p.describe()


def test_new_band_rules_need_no_code(tmp_path):
    """A region written only in the file: hop counts, spacing and per-channel caps all come from it."""
    f = tmp_path / "r.json"
    f.write_text(json.dumps({"rulesets": {"zz-test": {"name": "test band", "verify": False, "sub_bands": [{
        "id": "a", "lo_hz": 400e6, "hi_hz": 401e6, "max_eirp_dbm": 10.0, "requires_hopping": True,
        "hop": {"min_channels": 3, "min_spacing_hz": 100e3}, "src": "test",
        "access": [{"mode": "dwell", "on_max_s": 1.0, "on_window_s": 10.0, "per_channel": True}]}]}}}))
    st = hopper(chans=tr.parse_channels("400.2M:200k:3"), bw=50e3, eirp=0.0, dwell=1.0, seed=3)
    p = plan("zz-test", st, path=str(f))
    assert p.access.per_channel and len(p.channels) == 3
    with pytest.raises(RulesError, match="at least 3 channels"):
        plan("zz-test", hopper(chans=tr.parse_channels("400.2M:200k:2"), bw=50e3, eirp=0.0, dwell=1.0), path=str(f))


# -- the gate: hop slots, per-channel caps, agile moves --------------------------------------------------------

def test_hop_burst_goes_on_the_slot_channel():
    clk = Clock(1000.0)                                         # slot 2500 at dwell 0.4
    g = TxGate(plan("us-15.247-fhss", hopper()), clock=clk)
    d = g.request(0.3)
    assert d.action == GO and d.channel_hz == FHSS50[tr.hop_order(50, 1)[2500 % 50]]
    assert g.rx_channel_hz() == d.channel_hz


def test_hop_burst_over_the_dwell_is_refused_and_one_crossing_the_slot_waits():
    clk = Clock(1000.0)
    g = TxGate(plan("us-15.247-fhss", hopper()), clock=clk)
    d = g.request(0.39)
    assert d.action == REFUSE and "over the 0.4 s hop dwell" in d.reason       # 0.38 with margin
    clk.t = 1000.2
    d = g.request(0.3)
    assert d.action == WAIT and d.reason == "waiting for the next hop slot"
    assert clk.t + d.wait_s == pytest.approx(1000.4)
    clk.t += d.wait_s
    assert g.request(0.3).action == GO
    assert g.hold_s(0.3) == 0.0 and g.hold_s(0.39) is None


def test_hop_burst_never_extends_across_a_slot():
    clk = Clock(1000.0)
    g = TxGate(plan("us-15.247-fhss", hopper()), clock=clk)
    assert g.request(0.1).action == GO
    g.begin(clk.t); g.on_air(clk.t, 0.1)
    assert g.extend(0.35) and not g.extend(0.45)


def test_per_channel_cap_from_the_file(tmp_path):
    """3 channels, 1 s slots, 1 s per channel per 10 s: a channel is back after 3 s, too soon, so its slot waits; a
    total cap would have stopped after the first burst."""
    f = tmp_path / "r.json"
    f.write_text(json.dumps({"rulesets": {"zz-test": {"name": "t", "verify": False, "sub_bands": [{
        "id": "a", "lo_hz": 400e6, "hi_hz": 401e6, "max_eirp_dbm": 10.0, "requires_hopping": True,
        "hop": {"min_channels": 3}, "src": "test",
        "access": [{"mode": "dwell", "on_max_s": 1.0, "on_window_s": 10.0, "per_channel": True}]}]}}}))
    clk = Clock(3000.0)
    g = TxGate(plan("zz-test", hopper(chans=tr.parse_channels("400.2M:200k:3"), bw=50e3, eirp=0.0, dwell=1.0, seed=3),
                    path=str(f)), clock=clk)
    sent = []
    while clk.t < 3030.0:
        d = go(g, clk, 0.9)
        if d.action == GO:
            sent.append(d.channel_hz)
        clk.t = (int(clk.t) + 1) * 1.0                       # next slot start
    per = {c: sent.count(c) for c in set(sent)}
    assert len(per) == 3 and all(n == 3 for n in per.values())   # each channel once per 10 s over 30 s
    assert "caps per channel" in g.status()


def test_afa_moves_off_a_busy_channel_and_listens_afresh():
    clk = Clock()
    sense = ChannelSense(0.0, clock=clk)
    chans = (868.1e6, 868.3e6, 868.5e6)
    g = TxGate(plan("eu-srd", Station(868.1e6, 100e3, 10.0, afa=True, can_sense=True, channels=chans), access="lbt"),
               clock=clk, sense=sense)
    sense.feed(0.1, -60.0, False, now=clk.t)                   # -60 dBm: busy against -90
    d = g.request(0.5)
    assert d.action == WAIT and "AFA: LBT busy on 868.100 MHz, moving to 868.300 MHz" in d.reason
    assert not sense._h and g.moves == 1                       # the old channel's history is gone
    clk.t += 0.01
    sense.feed(0.01, -100.0, False, now=clk.t)
    d = g.request(0.5)
    assert d.action == GO and d.channel_hz == 868.3e6


def test_afa_moves_when_its_channel_time_is_used_up(tmp_path):
    f = tmp_path / "r.json"
    f.write_text(json.dumps({"rulesets": {"zz-test": {"name": "t", "verify": False, "sub_bands": [{
        "id": "a", "lo_hz": 400e6, "hi_hz": 401e6, "max_eirp_dbm": 10.0, "src": "test",
        "access": [{"mode": "duty", "duty_max": 0.1, "duty_window_s": 100.0, "per_channel": True,
                    "requires_afa": True, "afa_min_channels": 2}]}]}}}))
    clk = Clock()
    g = TxGate(plan("zz-test", Station(400.2e6, 50e3, 0.0, afa=True, channels=(400.2e6, 400.6e6)), path=str(f)),
               clock=clk)
    sent = []
    for _ in range(6):
        d = go(g, clk, 4.0)
        if d.action == WAIT and "AFA" in d.reason:
            d = go(g, clk, 4.0)
        sent.append((d.action, d.channel_hz))
    assert sent[:4] == [(GO, 400.2e6), (GO, 400.2e6), (GO, 400.6e6), (GO, 400.6e6)]   # 9.5 s per channel per 100 s
    assert sent[4][0] == WAIT


def test_one_channel_station_names_no_channel():
    g = TxGate(plan("eu-srd", Station(869.525e6, 100e3, 10.0)), clock=Clock())
    d = g.request(1.0)
    assert d.action == GO and d.channel_hz is None and g.rx_channel_hz() is None


# -- the pipe retunes the sink ----------------------------------------------------------------------------------

class _TuneSnk:
    error = None

    def __init__(self):
        self.tuned = []

    def tune(self, hz):
        self.tuned.append(hz)


def test_pipe_retunes_the_sink_per_hop():
    clk = Clock(1000.0)
    p = AudioPipe(spec=StreamSpec(1000, 100, iq=True))
    p._snk = _TuneSnk()
    p.tx_gate = TxGate(plan("us-15.247-fhss", hopper()), clock=clk)
    for _ in range(3):
        p.play(np.ones(300, np.complex64))                    # 0.3 s each, one per 0.4 s slot
    for _ in range(40):
        p._pull(100)
        clk.t += 0.1
    order = tr.hop_order(50, 1)
    want = [FHSS50[order[k % 50]] for k in (2500, 2501, 2502)]
    assert p._snk.tuned == want and p.tx_channel_hz == want[-1]


# -- the transmitter description ---------------------------------------------------------------------------------

def test_rf_suffix_carries_the_channel_set():
    h = rfhint.hint_from("f=915M,eirp=20,region=us-15.247-fhss,hop=1,channels=902.2M:500k:50,hop_dwell=0.3,hop_seed=7",
                         StreamSpec(rate=200000, block=1024, iq=True))
    assert h["hopping"] and h["channels"] == "902.2M:500k:50" and h["hop_dwell_s"] == 0.3 and h["hop_seed"] == 7
    h = rfhint.hint_from("f=868.3M,eirp=10,region=eu-srd,afa=1,channels=868.1M/868.3M/868.5M",
                         StreamSpec(rate=200000, block=1024, iq=True))
    assert h["afa"] and tr.parse_channels(h["channels"]) == (868.1e6, 868.3e6, 868.5e6)
