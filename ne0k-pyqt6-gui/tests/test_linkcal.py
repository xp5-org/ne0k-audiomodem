"""engine/linkcal.py: link calibration judged by the modem's own OFDM probe, BAT and DATA frames.

The defect it closes, PLAN.md 2026-11-17: Mac <-> m6600 at 1 ft, the acoustic calibration measured one good moment,
recommended an n_fft and called the pair fine; on the air the handshake probes swung from about 500 usable carriers
to 13-73 between handshakes minutes apart and DATA frames were lost.  The regression below is that pair in the
simulator: the old calibration passes it, link calibration fails it, and a link that keeps the table from the good
round really does lose frames in the bad ones."""
import numpy as np
import pytest

pytest.importorskip("scipy")

from modemgui.engine import calibrate as cal
from modemgui.engine import linkcal, ofdm_link
from modemgui.engine.modemcfg import OfdmConfig

from test_calibrate import play_room, room_ir

FS = 48000
H, _ = ofdm_link._imports()
CFG = OfdmConfig(channel="line")

# Each channel maps a round, the probe or data phase and the direction to a speaker kind and an SNR in dB.  "good"
# is a decent speaker, "tiny" one where only 3-4 kHz is alive, the shape of the weak Mac -> m6600 probes.
CHANNELS = {
    "steady_good": lambda k, ph, d: ("good", 25),
    "steady_weak_but_holds": lambda k, ph, d: ("tiny", 3),
    "swinging_pair": lambda k, ph, d: ("good", 25) if k == 0 else ("tiny", 3),
    "swing_in_last_round": lambda k, ph, d: ("good", 25) if k < 3 else ("tiny", 0),
    "one_direction_dead": lambda k, ph, d: ("good", 25) if d == 0 else ("tiny", -6),
    "too_few_carriers": lambda k, ph, d: ("tiny", -4),
}


def chan_of(sched):
    def chan(x, k, phase, d):
        kind, snr = sched(k, phase, d)
        return H._sim_channel(np.asarray(x, float), FS, kind, snr, seed=100 * k + 10 * d + (phase == "data"))
    return chan


def link_holds(res) -> bool:
    """What a real link would do on this channel: every probe heard, the fresh table's frames decode, and the
    frames sent at the first round's table keep decoding in every later round."""
    held = all(g >= linkcal.NEED_DECODE * n for g, n in res.held)
    return held and all(None not in d.probes and d.got >= linkcal.NEED_DECODE * d.sent for d in res.dirs)


def test_judge_names_each_failure_in_plain_words():
    P = linkcal.Probe
    d = linkcal.judge(linkcal.Direction("rx", [P(60, 67, 30.0), None, P(10, 67, 4.0)], sent=8, got=5))
    why = " ".join(d.reasons)
    assert not d.ok
    assert "round 2" in why and "too few usable carriers: 10 of 67" in why
    assert "swing from 60 to 10" in why and "5 of 8 decoded" in why
    ok = linkcal.judge(linkcal.Direction("rx", [P(60, 67, 30.0), P(55, 67, 25.0)], sent=8, got=8))
    assert ok.ok and not ok.reasons
    lost = linkcal.judge(linkcal.Direction("tx", [P(60, 67)], sent=None))
    assert not lost.ok and "report" in lost.reasons[0]


def test_report_frame_round_trip():
    raw = linkcal._pack_report(3, 4, 4, linkcal.Probe(27, 67, 6.5, None, -12.34), (44100, 48000))
    assert len(raw) < 240
    assert linkcal._parse_report(raw) == (3, 4, 4, linkcal.Probe(27, 67, 6.5, None, -12.34), (44100, 48000))
    assert linkcal._parse_report(linkcal._frame(3, 1, 64)) is None
    # a report without clock_ppm and rates reads as unknown for them
    old = b'LCRP{"r":1,"g":2,"n":2,"p":[27,67,6.5,null]}'
    assert linkcal._parse_report(old) == (1, 2, 2, linkcal.Probe(27, 67, 6.5, None, None), (None, None))


def test_clock_offset_each_way_and_device_rates():
    """Each receiver reads the sender's clock offset off the probe's drift: +-40 ppm comes back as -+40 within a
    few ppm, the sign calibrate.py's clock_ppm uses, and the summary names both device rates."""
    def chan(x, k, phase, d):
        y = H._apply_ppm(np.asarray(x, float), 40.0 if d == 0 else -40.0)
        return H._sim_channel(y, FS, "good", 25, seed=100 * k + 10 * d + (phase == "data"))
    res = linkcal.simulate(CFG, chan, rounds=2)
    res.native = (48000, 44100, None, 48000)
    a, b = ([p.clock_ppm for p in d.probes] for d in res.dirs)
    assert all(-44 < v < -36 for v in a) and all(36 < v < 44 for v in b), (a, b)
    rows = dict(linkcal.summary_rows([res]))
    assert rows["lcal.native_hz"] == "rx=48000 tx=44100 peer_rx=? peer_tx=48000 stream=48000"
    assert rows["lcal.clock_ppm"].startswith("rx=-") and " tx=+" in rows["lcal.clock_ppm"]
    assert rows[f"lcal.{CFG.n_fft}.a_to_b.clock_ppm"].startswith("min=-")


@pytest.mark.parametrize("name", list(CHANNELS))
def test_verdict_agrees_with_whether_the_link_holds(name):
    res = linkcal.simulate(CFG, chan_of(CHANNELS[name]))
    rows = dict(res.rows())
    assert res.ok == link_holds(res), (name, res.held, rows)
    assert ("PASS" if res.ok else "FAIL") in rows[f"lcal.{CFG.n_fft}.verdict"]


def test_weak_pair_that_used_to_pass_now_fails():
    # the old calibration measured the pair once, in its good moment: same speaker, a clean room
    probe = cal.make_probe(FS, CFG.freq_lo, CFG.freq_hi, (400.0, 6000.0))
    speaker = lambda x: H._sim_channel(np.asarray(x, float), FS, "good", 200.0, seed=1)     # noqa: E731
    rec, floor = play_room(probe.signal, room_ir(0.12), speaker=speaker)
    old = cal.analyse(probe, rec, floor)
    assert old.ok and old.verdict == "ok", old.rows()

    res = linkcal.simulate(CFG, chan_of(CHANNELS["swinging_pair"]))
    assert not res.ok
    assert all("unstable channel" in " ".join(d.reasons) for d in res.dirs), res.rows()
    assert not link_holds(res), res.held                     # the table from the good round fails in the bad ones


def test_live_rounds_over_a_loop_line():
    """run_live on both ends of a clean loopback line: real handshakes, DATA frames and report frames each way, and
    both hosts reach the same PASS with both directions' numbers."""
    import threading
    from modemgui.audio import Registry
    from modemgui.engine import Session
    reg, out, sess = Registry(), {}, []
    try:
        for nid, rx, tx in ((1, "loop:lcb", "loop:lca"), (2, "loop:lca", "loop:lcb")):
            s = Session(reg, FS, 1024)
            s.open(rx, tx)
            s.keyup_tone = False
            sess.append(s)
        base = OfdmConfig(channel="line")

        def run(i, role, s):
            c = OfdmConfig(**{**base.to_dict(), "node_id": i, "peer_id": 3 - i})
            out[role] = linkcal.run_live(s, c, role, rounds=2, gap_s=1.0, frames=2, nbytes=48,
                                         log=lambda m, i=i: print(f"[{i}] {m}", flush=True))
        th = [threading.Thread(target=run, args=(1, "initiator", sess[0])),
              threading.Thread(target=run, args=(2, "responder", sess[1]))]
        for t in th:
            t.start()
        for t in th:
            t.join(900)
    finally:
        for s in sess:
            s.close()
    for role in ("initiator", "responder"):
        res = out[role]
        assert res.ok, (role, res.rows())
        for d in res.dirs:
            assert d.got == d.sent == 4 and len(d.probes) == 2 and None not in d.probes, (role, d)
            assert all(p.snr_db is not None for p in d.probes), (role, d)
            assert all(p.clock_ppm is not None and abs(p.clock_ppm) < 3 for p in d.probes), (role, d)
        rows = dict(linkcal.summary_rows([res]))
        assert "lcal.native_hz" in rows and rows["lcal.clock_ppm"] != "rx=? tx=?", rows
