"""TX rules: sub-band selection per region, and the gate enforcing duty cycle, dwell, off-time, MU and LBT.

Every timing test runs on a fake clock, so an hour-long duty window takes milliseconds."""
import json
import random

import numpy as np
import pytest

from modemgui.audio.base import StreamSpec
from modemgui.audio.pipe import AudioPipe
from modemgui.engine import txrules as tr
from modemgui.engine.txrules import GO, REFUSE, WAIT, ChannelSense, RulesError, Station, TxGate, plan


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


EU_AFA = (868.1e6, 868.3e6, 868.5e6)          # an agile set inside h1.3


def st(fc, bw=200e3, eirp=0.0, **kw):
    return Station(fc, bw, eirp, **kw)


# -- data and selection ---------------------------------------------------------

def test_builtin_rulesets_parse_and_cover_the_examples():
    sets = tr.rulesets()
    for rid in ("us-15.249", "us-15.247-dts", "eu-srd", "au-lipd", "nz-gurl", "jp-arib", "lab-coax", "none"):
        assert rid in sets
    for rs in sets.values():
        for sb in rs.sub_bands:
            assert sb.lo_hz < sb.hi_hz and sb.access and sb.src


@pytest.mark.parametrize("region,fc,sub", [
    ("eu-srd", 868.3e6, "h1.3"), ("eu-srd", 868.95e6, "h1.4"), ("eu-srd", 869.525e6, "h1.5"),
    ("eu-srd", 869.85e6, "h1.6"), ("eu-srd", 2440e6, "2g4"), ("us-15.249", 915e6, "915"),
    ("us-15.249", 2440e6, "2g4"), ("au-lipd", 920e6, "915"), ("nz-gurl", 920e6, "915"), ("jp-arib", 922e6, "920"),
])
def test_sub_band_by_region_and_centre(region, fc, sub):
    p = plan(region, st(fc, bw=100e3, eirp=-10.0, can_sense=True))
    assert p.sub_band.id == sub


def test_channel_must_fit_inside_the_sub_band():
    with pytest.raises(RulesError, match="not inside any sub-band; nearest h1.4"):
        plan("eu-srd", st(869.15e6, bw=200e3))           # 869.05-869.25 crosses h1.4's top edge
    with pytest.raises(RulesError, match="not inside"):
        plan("eu-srd", st(915e6))
    with pytest.raises(RulesError, match="not inside"):
        plan("au-lipd", st(910e6))                         # AU starts at 915


def test_eirp_over_the_cap_says_how_much_attenuation():
    with pytest.raises(RulesError, match=r"EIRP 5.0 dBm over -1.2; add 6.2 dB attenuation"):
        plan("us-15.249", st(915e6, eirp=5.0))
    with pytest.raises(RulesError, match="EIRP unknown"):
        plan("us-15.249", st(915e6, eirp=None))


def test_fcc_dts_needs_500k_and_fhss_needs_hopping():
    with pytest.raises(RulesError, match="500 kHz"):
        plan("us-15.247-dts", st(915e6, bw=200e3, eirp=20))
    assert plan("us-15.247-dts", st(915e6, bw=600e3, eirp=20)).access.mode == "free"
    with pytest.raises(RulesError, match="hopping"):
        plan("us-15.247-fhss", st(915e6, eirp=20))


def test_eu868_lbt_needs_afa_so_duty_is_chosen():
    p = plan("eu-srd", st(868.3e6, bw=100e3, eirp=10.0, can_sense=True))
    assert p.access.mode == "duty"
    with pytest.raises(RulesError, match="frequency agility"):
        plan("eu-srd", st(868.3e6, bw=100e3, eirp=10.0, can_sense=True), access="lbt")
    assert plan("eu-srd", st(868.3e6, bw=100e3, eirp=10.0, can_sense=True, afa=True, channels=EU_AFA), access="lbt").access.lbt


def test_en300328_access_follows_power():
    assert plan("eu-srd", st(2440e6, eirp=8.0)).access.mode == "low_power"
    assert plan("eu-srd", st(2440e6, eirp=15.0)).access.mode == "non_adaptive"
    assert plan("eu-srd", st(2440e6, eirp=15.0, can_sense=True), access="lbt").access.mode == "lbt"
    with pytest.raises(RulesError, match="over 20.0"):
        plan("eu-srd", st(2440e6, eirp=21.0))


def test_jp_lbt_needs_channel_sense():
    with pytest.raises(RulesError, match="channel sense"):
        plan("jp-arib", st(922e6, eirp=10.0))


def test_rules_file_is_the_whole_table(tmp_path, monkeypatch):
    f = tmp_path / "rules.json"
    f.write_text(json.dumps({"rulesets": {
        "us-15.249": {"name": "replaced", "verify": False, "sub_bands": [
            {"id": "915", "lo_hz": 902e6, "hi_hz": 928e6, "max_eirp_dbm": 3.0, "src": "test",
             "access": [{"mode": "duty", "duty_max": 0.5, "duty_window_s": 10.0}]}]},
        "xx-test": {"name": "new", "verify": False, "sub_bands": []}}}))
    monkeypatch.setenv(tr.RULES_ENV, str(f))
    assert tr.region_ids() == ["us-15.249", "xx-test"]
    p = plan("us-15.249", st(915e6, eirp=2.0))
    assert p.access.duty_max == 0.5 and p.ruleset.name == "replaced"
    with pytest.raises(RulesError, match="unknown TX region 'eu-srd'"):
        plan("eu-srd", st(869.5e6, eirp=0.0))


def test_rules_file_edit_applies_at_next_read(tmp_path, monkeypatch):
    f = tmp_path / "rules.json"
    rs = {"x": {"name": "a", "verify": False, "sub_bands": []}}
    f.write_text(json.dumps({"rulesets": rs}))
    monkeypatch.setenv(tr.RULES_ENV, str(f))
    assert tr.rulesets()["x"].name == "a"
    rs["x"]["name"] = "b"
    f.write_text(json.dumps({"rulesets": rs}))
    assert tr.rulesets()["x"].name == "b"


def test_default_file_is_the_shared_one(monkeypatch):
    monkeypatch.delenv(tr.RULES_ENV, raising=False)
    p = tr.rules_path()
    assert p.parent.name == "txrules" and p.name == tr.RULES_FILE
    assert (p.parent.parent / "ne0k-c89nuklear_gui").is_dir()


def test_bad_or_missing_rules_file_is_a_clear_error(tmp_path):
    with pytest.raises(RulesError, match="nope.json"):
        tr.rulesets(str(tmp_path / "nope.json"))
    f = tmp_path / "bad.json"
    f.write_text("{not json")
    with pytest.raises(RulesError, match="bad.json"):
        tr.rulesets(str(f))


def test_user_file_typo_is_an_error(tmp_path):
    f = tmp_path / "rules.json"
    f.write_text(json.dumps({"rulesets": {"x": {"name": "x", "verify": False, "sub_bands": [
        {"id": "a", "lo_hz": 1e9, "hi_hz": 1.1e9, "max_eirp_dbm": 0, "src": "t", "acess": []}]}}}))
    with pytest.raises(RulesError, match="unknown key 'acess', did you mean 'access'"):
        tr.rulesets(str(f))


# -- gate: duty cycle --------------------------------------------------------------

def run_burst(g, clk, dur):
    d = g.request(dur)
    if d.action == GO:
        g.begin(clk.t)
        g.on_air(clk.t, dur)
        clk.t += dur
        g.end_burst()
    return d


def test_eu868_h14_duty_0p1_percent_per_hour():
    clk = Clock()
    g = TxGate(plan("eu-srd", st(868.95e6, bw=100e3, eirp=10.0)), clock=clk)
    budget = 0.001 * 3600 * 0.95                            # 3.42 s with margin
    sent = 0.0
    while True:
        d = run_burst(g, clk, 1.0)
        if d.action != GO:
            break
        sent += 1.0
        clk.t += 1.0
    assert sent == 3.0 and sent + 1.0 > budget
    assert d.action == WAIT and "duty 0.1 %/3600 s used up" in d.reason
    # bursts at 1000, 1002, 1004: 0.58 s of the first must leave the hour, t + 1 - 3600 >= 1000.58
    assert clk.t + d.wait_s == pytest.approx(4599.58, abs=1e-3)
    clk.t += d.wait_s
    assert g.request(1.0).action == GO


def test_duty_wait_is_exact_on_the_window():
    clk = Clock(0.0)
    pl = plan("eu-srd", st(868.3e6, bw=100e3, eirp=10.0))       # h1.3: 1 % per hour = 34.2 s with margin
    g = TxGate(pl, clock=clk)
    assert run_burst(g, clk, 34.0).action == GO
    d = g.request(1.0)
    assert d.action == WAIT
    # used(t+1-3600, t) + 1 <= 34.2 needs 0.8 s of the first burst out of the window: t + 1 - 3600 >= 0.8
    assert clk.t + d.wait_s == pytest.approx(3599.8, abs=1e-3)
    clk.t += d.wait_s + 1e-6
    assert g.request(1.0).action == GO


def test_burst_longer_than_the_whole_budget_is_refused():
    clk = Clock()
    g = TxGate(plan("eu-srd", st(868.95e6, bw=100e3, eirp=10.0)), clock=clk)
    d = g.request(4.0)
    assert d.action == REFUSE and "over duty" in d.reason and g.refused == 1


def test_h15_ten_percent_allows_more():
    clk = Clock()
    g = TxGate(plan("eu-srd", st(869.525e6, bw=200e3, eirp=20.0)), clock=clk)
    for _ in range(300):
        assert run_burst(g, clk, 1.0).action == GO
    assert g.request(60.0).action == WAIT                 # 360 s - margin = 342 s per hour


# -- gate: dwell, off-time, MU ------------------------------------------------------

def jp_gate(clk, level_dbm=-100.0, alt=None):
    sense = ChannelSense(fs_dbm=0.0, clock=clk)
    g = TxGate(plan("jp-arib", st(922e6, eirp=10.0, can_sense=True), access=alt), clock=clk, sense=sense,
               rng=random.Random(1))
    return g, sense


def listen(sense, clk, dur, dbm, own=False, block=0.001):
    t = 0.0
    while t < dur - 1e-12:
        clk.t += block
        sense.feed(block, dbm, own)
        t += block


def test_jp_dwell_4s_refuses_longer_bursts():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -100.0)
    d = g.request(3.9)
    assert d.action == REFUSE and "over the 4 s limit" in d.reason
    assert g.request(3.7).action == GO


def test_jp_off_time_50ms_after_a_burst():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -100.0)
    assert run_burst(g, clk, 1.0).action == GO
    listen(sense, clk, 0.02, -100.0)
    d = g.request(1.0)
    assert d.action == WAIT and "off-time" in d.reason
    assert d.wait_s == pytest.approx(0.05 / 0.95 - 0.02, abs=1e-6)
    listen(sense, clk, 0.04, -100.0)
    assert g.request(1.0).action == GO


def test_jp_short_cs_has_hourly_cap():
    clk = Clock()
    g, sense = jp_gate(clk, alt="lbt_short")
    assert "360 s on per 3600 s" in g.status()
    assert g.request(0.39).action == REFUSE                  # 0.4 s x 0.95
    listen(sense, clk, 0.001, -100.0)
    sent = 0.0
    for _ in range(2000):
        listen(sense, clk, 0.003, -100.0)
        d = run_burst(g, clk, 0.3)
        sent += 0.3 if d.action == GO else 0.0
    assert sent == pytest.approx(342.0 - 342.0 % 0.3, abs=0.31)   # 360 s x 0.95, then it waits


def test_en300328_non_adaptive_mu_and_gap():
    clk = Clock()
    g = TxGate(plan("eu-srd", st(2440e6, bw=1e6, eirp=15.0)), clock=clk)
    assert g.request(0.012).action == REFUSE                  # 10 ms Tx-sequence x 0.95
    assert run_burst(g, clk, 0.009).action == GO
    d = g.request(0.009)
    assert d.action == WAIT and "off-time" in d.reason        # gap >= the sequence just sent
    assert d.wait_s == pytest.approx(0.009 / 0.95, abs=1e-6)
    # MU 10 % at 31.6 mW = 31.6 % per second; with the 1:1 gap the duty cap is what binds
    pl = g.plan
    assert pl.duty_cap()[0] == pytest.approx(0.1 * 100 / 10 ** 1.5, rel=1e-6)
    clk.t += d.wait_s
    sent = 0.009
    for _ in range(200):
        d = run_burst(g, clk, 0.009)
        if d.action == GO:
            sent += 0.009
        else:
            clk.t += max(d.wait_s, 1e-4)
        if clk.t > 1001.0:
            break
    assert sent <= pl.duty_cap()[0] * 0.95 + 0.009


def test_free_access_always_goes():
    g = TxGate(plan("us-15.247-dts", st(915e6, bw=600e3, eirp=30.0)), clock=Clock())
    for _ in range(100):
        assert g.request(10.0).action == GO
    assert g.next_allowed(1e6) == 0.0


def test_none_region_is_unlimited():
    g = TxGate(plan("none", st(915e6)), clock=Clock())
    assert g.plan.unlimited and g.request(1e9).action == GO and "no limits" in g.status()


# -- gate: LBT ----------------------------------------------------------------------------

def test_lbt_busy_channel_waits_with_level_in_the_reason():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -70.0)
    d = g.request(0.5)
    assert d.action == WAIT and "LBT: channel busy: -70.0 dBm over -80.0" in d.reason


def test_lbt_needs_the_whole_listen_time_clear():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -70.0)
    listen(sense, clk, 0.003, -95.0)
    assert g.request(0.5).action == WAIT                     # busy block still inside the 5 ms
    listen(sense, clk, 0.003, -95.0)
    assert g.request(0.5).action == GO


def test_lbt_own_tx_is_never_clear():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -120.0, own=True)
    d = g.request(0.5)
    assert d.action == WAIT and "own transmission" in d.reason


def test_lbt_stale_rx_is_not_clear():
    clk = Clock()
    g, sense = jp_gate(clk)
    listen(sense, clk, 0.01, -100.0)
    clk.t += 1.0
    assert "no RX" in g.request(0.5).reason


def test_lbt_random_listen_drawn_once_per_burst():
    clk = Clock()
    sense = ChannelSense(0.0, clock=clk)
    g = TxGate(plan("eu-srd", st(868.3e6, bw=100e3, eirp=10.0, can_sense=True, afa=True, channels=EU_AFA), access="lbt"),
               clock=clk, sense=sense, rng=random.Random(7))
    listen(sense, clk, 0.0001, -100.0, block=0.0001)
    g.request(0.1)
    first = g._listen
    assert 0.00016 <= first <= 0.00516
    listen(sense, clk, 0.0001, -100.0, block=0.0001)
    g.request(0.1)
    assert g._listen == first


def test_events_report_each_kind_once():
    clk = Clock()
    seen = []
    sense = ChannelSense(0.0, clock=clk)
    g = TxGate(plan("jp-arib", st(922e6, eirp=10.0, can_sense=True)), clock=clk, sense=sense,
               on_event=lambda a, m: seen.append((a, m)))
    for lvl in (-70.0, -71.0, -72.5, -69.0):
        listen(sense, clk, 0.006, lvl)
        g.request(0.5)
    assert len(seen) == 1 and seen[0][0] == WAIT and "jp-arib/920" in seen[0][1]


# -- enforced in the pipe --------------------------------------------------------------------

class _Snk:
    error = None


def gated_pipe(region, station, clk, rate=1000, alt=None, sense=None):
    p = AudioPipe(spec=StreamSpec(rate, 100, iq=True))
    p._snk = _Snk()
    p.tx_gate = TxGate(plan(region, station, access=alt), clock=clk, sense=sense)
    return p


def pull_for(p, clk, seconds, n=100):
    """Drive the sink: n samples per pull, clock advanced by the pull's duration; returns on-air samples."""
    out = []
    for _ in range(int(round(seconds * p.spec.rate / n))):
        y = p._pull(n)
        clk.t += n / p.spec.rate
        out.append(y)
    return np.concatenate(out)


def test_pipe_cuts_a_long_stream_into_legal_bursts_jp():
    clk = Clock()
    sense = ChannelSense(0.0, clock=clk)
    p = gated_pipe("jp-arib", st(922e6, eirp=10.0, can_sense=True), clk, sense=sense)
    p.rx_block_hooks.append(lambda b: None)
    for _ in range(6):
        p.play(np.ones(1000, np.complex64))                   # six 1 s buffers back to back
    y = []
    for _ in range(100):                                     # 10 s, RX clear the whole time
        sense.feed(0.1, -100.0, False, now=clk.t)
        y.append(p._pull(100))
        clk.t += 0.1
    on = np.concatenate(y) != 0
    runs = np.diff(np.flatnonzero(np.diff(np.r_[0, on.astype(int), 0])))[::2]
    assert on.sum() == 6000
    assert max(runs) <= 3800                                  # 4 s dwell x 0.95, cut at a buffer boundary
    assert len(runs) >= 2


def test_pipe_duty_holds_then_releases_eu868():
    clk = Clock()
    p = gated_pipe("eu-srd", st(868.95e6, bw=100e3, eirp=10.0), clk)
    for _ in range(5):
        p.play(np.ones(1000, np.complex64))
    y = pull_for(p, clk, 20.0)
    assert np.count_nonzero(y) == 3000                        # 3.42 s budget: three 1 s buffers
    assert p.tx_pending == 2000 and not p.wait_tx(0)
    assert "duty" in p.tx_gate.status()
    clk.t += 3600
    pull_for(p, clk, 3.0)
    assert p.tx_pending == 0 and p.wait_tx(0)


def test_pipe_refuses_a_buffer_over_dwell_and_says_why():
    clk = Clock()
    sense = ChannelSense(0.0, clock=clk)
    p = gated_pipe("jp-arib", st(922e6, eirp=10.0, can_sense=True), clk, sense=sense)
    why = []
    p.on_tx_refused.append(lambda r, buf: why.append((r, len(buf))))
    p.play(np.ones(5000, np.complex64))
    sense.feed(0.1, -100.0, False, now=clk.t)
    y = p._pull(100)
    assert not y.any() and p.stats.tx_refused == 1 and p.wait_tx(0)
    assert why and "over the 4 s limit" in why[0][0] and why[0][1] == 5000


def test_pipe_held_queue_is_not_own_tx_for_lbt():
    clk = Clock()
    sense = ChannelSense(0.0, clock=clk)
    p = gated_pipe("jp-arib", st(922e6, eirp=10.0, can_sense=True), clk, sense=sense)
    p._tx_guard = 0.0
    p.play(np.ones(500, np.complex64))
    sense.feed(0.1, -60.0, False, now=clk.t)
    assert not p._pull(100).any()                            # busy: held
    assert p._tx_held and not p._tx_now()
    clk.t += 0.1
    sense.feed(0.1, -100.0, False, now=clk.t)
    assert p._pull(100).all()


def test_pipe_without_gate_unchanged():
    p = AudioPipe(spec=StreamSpec(1000, 100, iq=True))
    p._snk = _Snk()
    p.play(np.ones(250, np.complex64))
    assert np.count_nonzero(p._pull(100)) == 100 and np.count_nonzero(p._pull(200)) == 150
