#!/usr/bin/env python3
"""css_live.c / css_mfrx.c receiver cases, the C side of the Qt tests named in each case.

    From ne0k-c89nuklear_gui/, build the library as regress/flip_rescue_regress.py says, then
    python3 regress/css_rx_regress.py /tmp/csl.so [case ...]

  d2      tests/test_css_silence_d2.py: ACKs seq 0-11 and REQs after exact digital silence are read live by the
          short scanner, never only by a tier 3 refit, and come out under 1 s after their last chirp.  Exact zeros
          give conf 0, the hard decision reads 1, and Barker-13 opens with five 1s.
  gap     tests/test_css_ack_real_gap.py: a DATA then its ACK at a real turnaround, 3.3 and 3.7 s, at 0.05, 0.3 and
          1 s symbols; the ACK comes out once within 1 s plus 2 symbols.  At 1 s the run-in is 4 symbols and the
          relock at the ACK's onset cost two, so the lost window search rejected a 13/13 preamble.
  weak    tests/test_css_weak_chase.py: one weak symbol early, mid and late in a clean 0.05 s frame, with the impulse
          chase at its default and with csl_cfg.chase_hot -1; and a weak symbol beside a 4-symbol click.  The chase
          measured energy on the whitened audio, whose gain climbs through a burst, so the frame's last symbols took
          every slot.
  uncertain  tests/test_css_weak_chase.py: every payload symbol read right but uncertain, three read wrong and
          least certain; three flips pass the CRC, yet no chase may run: the frame is not clean, and each trial
          spends a 2^-16 chance on garbage.  Also one wrong symbol in a frame just clean enough, which is chased.
Weak symbols come from audiotestserver/tests/CSS/css_weaksym.py.  Exit 0 = every case passed."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "audiotestserver", "tests", "CSS"))
import csl_harness as H          # noqa: E402
import css_weaksym               # noqa: E402

H.load(sys.argv[1])
FS = H.FS


def air(*parts, noise=0.0, seed=0, lead=2.0, tail=6.0):
    x = np.concatenate([np.zeros(int(lead * FS)), *parts, np.zeros(int(tail * FS))])
    return x + np.random.default_rng(seed).standard_normal(len(x)) * noise if noise else x


def case_d2():
    bad, msgs = 0, []
    c = H.cfg(0.05)
    for mtype, seqs in (("ACK", range(12)), ("OFDM_HS_REQ", range(4))):
        for seq in seqs:
            x, _, _ = H.tx(c, H.pack(2, 1, mtype, seq))
            ch = 0.5 * H.chirps(x)
            got, lines = H.receive(c, air(ch))
            end = 2 * FS + len(ch)
            live = [l for l in lines if l.startswith("css rx chunk 0 [short]")]
            ok = (len(got) == 1 and got[0][3] == mtype and got[0][2] == seq and (got[0][6] - end) / FS < 1.0
                  and live and " via mf " in live[0])
            bad += not ok
            if not ok:
                msgs.append(f"{mtype} seq {seq}: got {got} live {live[:1]}")
    return not bad, f"d2: {16 - bad}/16 read live" + ("".join("\n    " + m for m in msgs)), []


def case_gap():
    bad, msgs = 0, []
    for sym, gaps in ((0.05, (3.3, 3.7)), (0.3, (3.3, 3.7)), (1.0, (3.7,))):
        c = H.cfg(sym)
        data = 0.5 * H.chirps(H.tx(c, H.pack(2, 1, "DATA", 3, b"hi"))[0])
        ack = 0.5 * H.chirps(H.tx(c, H.pack(2, 1, "ACK", 3))[0])
        for g in gaps:
            x = air(data, np.zeros(int(g * FS)), ack, noise=3e-3, seed=1, tail=6 + 8 * sym)
            got, lines = H.receive(c, x)
            end = 2 * FS + len(data) + int(g * FS) + len(ack)
            acks = [p for p in got if p[3] == "ACK"]
            datas = [p for p in got if p[3] == "DATA"]
            ok = len(acks) == 1 and (acks[0][6] - end) / FS < 1.0 + 2 * sym and len(datas) == 1
            bad += not ok
            msgs.append(f"{sym} s gap {g} s: {'ok' if ok else 'FAIL'} "
                        f"{[(p[3], p[2], round((p[6] - end) / FS, 2)) for p in got]}")
    return not bad, "gap:" + "".join("\n    " + m for m in msgs), []


def _weak_frame(c, pos, before_noise, click=None):
    sps, eff = H.sps(c)
    x, first, nd = H.tx(c, H.pack(2, 1, "DATA", 6, b"weak!!"))
    head = nd - 88
    rng = np.random.default_rng(5)
    if click is not None:
        css_weaksym.weaken(x, first + (head + click) * eff, sps, "click", db=12.0, n=4, rng=rng)
    css_weaksym.weaken(x, first + (head + pos) * eff, sps, "mix")
    lead = np.random.default_rng(7).standard_normal(4 * FS) * 2e-3 if before_noise else np.zeros(4 * FS)
    y = np.concatenate([lead, 0.5 * x, np.zeros(4 * FS)])
    return y + np.random.default_rng(3).standard_normal(len(y)) * 1e-3


def case_weak():
    bad, msgs = 0, []
    for hot in (0, -1):
        for pos in (3, 44, 84):
            for noise in (0, 1):
                c = H.cfg(0.05, chase_hot=hot)
                got, lines = H.receive(c, _weak_frame(c, pos, noise))
                flip = any("[main] via mf_live_flip" in l for l in lines)
                ok = flip and [(p[3], p[4], p[5]) for p in got] == [("DATA", b"weak!!", 0)]
                bad += not ok
                msgs.append(f"chase_hot {hot} pos {pos} noise {noise}: {'ok' if ok else 'FAIL'} flip={flip} "
                            f"{[(p[3], p[4]) for p in got]}")
    c = H.cfg(0.05)
    got, lines = H.receive(c, _weak_frame(c, 30, 1, click=60))
    ok = [(p[3], p[4], p[5]) for p in got] == [("DATA", b"weak!!", 0)]
    bad += not ok
    msgs.append(f"weak beside a 4-symbol click: {'ok' if ok else 'FAIL'} {[(p[3], p[4]) for p in got]}")
    return not bad, "weak:" + "".join("\n    " + m for m in msgs), []


def _uncertain_frame(c, wrong, other, other_wrong):
    sps, eff = H.sps(c)
    x, first, nd = H.tx(c, H.pack(2, 1, "DATA", 6, b"weak!!"))
    head = nd - 88
    for k in range(88):
        css_weaksym.weaken(x, first + (head + k) * eff, sps, "mix", other=other_wrong if k in wrong else other)
    y = np.concatenate([np.zeros(4 * FS), 0.5 * x, np.zeros(4 * FS)])
    return y + np.random.default_rng(3).standard_normal(len(y)) * 1e-3


def case_uncertain():
    c = H.cfg(0.05)
    got, lines = H.receive(c, _uncertain_frame(c, (21, 27, 39), 0.4, 0.53))
    flips = [l for l in lines if "_flip" in l]
    ok1 = not got and not flips
    got2, lines2 = H.receive(c, _uncertain_frame(c, (30,), 0.15, 0.58))
    ok2 = [(p[3], p[4], p[5]) for p in got2] == [("DATA", b"weak!!", 0)] and any("_flip1" in l for l in lines2)
    return ok1 and ok2, (f"uncertain: everywhere-uncertain frame {'not chased' if ok1 else 'FAIL'} "
                         f"{[(p[3], p[4]) for p in got]} {flips[:1]}; clean enough frame "
                         f"{'chased' if ok2 else 'FAIL'} {[(p[3], p[4]) for p in got2]}"), []


CASES = {"d2": case_d2, "gap": case_gap, "weak": case_weak, "uncertain": case_uncertain}
fail = 0
for name in (sys.argv[2:] or CASES):
    ok, msg, _ = CASES[name]()
    fail += not ok
    print(("PASS " if ok else "FAIL ") + msg)
print("css_rx_regress:", "PASS" if not fail else f"FAIL ({fail})")
sys.exit(1 if fail else 0)
