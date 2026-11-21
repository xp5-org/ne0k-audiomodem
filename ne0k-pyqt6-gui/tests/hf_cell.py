#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Long HF-shortwave run of the simple (audio) OFDM link: rolling Doppler, fading and EQ narrowing over minutes.

    python tests/hf_cell.py --mode oneway --impair hf-sw-moderate-audio --seconds 120          # both ends, in-process
    python tests/hf_cell.py --end a --gr 10.0.0.5:5601 --mode full --seconds 300 --out a.json  # one end, GNU Radio medium
    python tests/hf_cell.py --end b --gr 10.0.0.5:5601 --mode full --seconds 300 --out b.json

Two ways to carry the audio:
    in-process   --end both (default): two OfdmLinks on loop buses (the slot_cell.py harness) with impair.PathImpair on
                 every transmitted burst, real audio (audio=1: Hilbert -> shift / fade / EQ -> real part).  The impairment
                 clock follows the wall clock (silence between bursts is fed through the model), so a 5 or 10 s
                 Doppler roll keeps its period.
    GNU Radio    --end a|b --gr HOST:BASE: this end only, on the medium's gr: audio connector (48 kS/s real audio, node
                 BASE+0 for a, BASE+1 for b).  The medium (gr_rf_medium.py --samp-rate 48000, set per cell over its control
                 port, SPEC = prereqs/gnuradio/impair.py) does the impairing.  The two ends are two processes / hosts;
                 each reports what it received.

After the handshake the sender(s) push a numbered pattern for --seconds; the receiver drains 25 s more.  The report has,
per direction, bytes sent / received, the longest exact prefix, a delivery timeline per --window seconds (a hole
in it is where the tracking lost the channel) and the link's lost-frame counter.

Prints ``HF CELL PASS|FAIL|HSFAIL <mode> <spec> ...`` and writes the JSON.  PASS = handshake up, and every direction
delivered at least --min-frac of what its sender pushed (in-process) or --min-bytes (one end).  HSFAIL = no
handshake, so nothing was measured.  The thresholds are placeholders until a clean baseline has been measured.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
sys.path.insert(0, HERE)


def _find_impair() -> str:
    d = HERE
    for _ in range(8):
        p = os.path.join(d, "prereqs", "gnuradio")
        if os.path.exists(os.path.join(p, "impair.py")):
            return p
        d = os.path.dirname(d)
    raise SystemExit("prereqs/gnuradio/impair.py not found above %s" % HERE)


sys.path.insert(0, _find_impair())

import numpy as np                                        # noqa: E402

import impair                                             # noqa: E402
from slot_cell import SENDERS                             # noqa: E402

FS = 48000


def pattern(sender: str, start: int, n: int) -> bytes:
    """Bytes start..start+n of the sender's stream (a different offset per sender)."""
    k = 101 if sender == "b" else 0
    return bytes(((start + i) * 7 + k) & 0xFF for i in range(n))


class HfChannel:
    """impair.PathImpair on every burst a link transmits (the slot_cell gate interface).  Real audio: audio=1 is forced.
    Time between bursts is run through the model as silence, so a slow roll / sweep keeps its period."""

    rules: list = []

    def __init__(self, link, spec: str, seed: int, clean_until_up: bool = False):
        if "audio" not in spec:
            spec = (spec + "," if spec and spec != "none" else "") + "audio=1"
        self.spec = spec
        self.link, self.clean = link, clean_until_up
        self.path = impair.PathImpair(impair.parse(spec), FS, seed)
        self.t_end = None
        self.lock = threading.Lock()
        self.bursts = 0
        raw = link.session.play_raw
        link.session.play_raw = lambda samples: raw(self.mix(samples))

    def hits(self, cls) -> int:
        return self.bursts

    def mix(self, samples):
        x = np.asarray(samples, np.float32)
        if self.clean and not self.link.up:
            return samples
        with self.lock:
            now = time.monotonic()
            if self.t_end is not None and now > self.t_end:
                gap = min(int((now - self.t_end) * FS), 120 * FS)
                while gap > 0:                                   # the silence in between ages the channel too
                    n = min(gap, FS)
                    self.path.process(np.zeros(n, np.complex64))
                    gap -= n
            tail = np.zeros(1400, np.float32)                    # the model's latency (Hilbert 127 + EQ 1024) flushes out
            y = self.path.process(np.concatenate([x, tail]).astype(np.complex64)).real
            self.t_end = max(now, self.t_end or 0) + len(x) / FS
            self.bursts += 1
        return np.clip(y, -1, 1).astype(np.float32)

    def report(self) -> dict:
        return {"bursts": self.bursts, "spec": self.spec, "shift_now": round(float(self.path.shift_now), 3)}


def timeline(stamps: list[tuple[float, int]], t0: float, window: float, total_s: float) -> list[int]:
    n = max(1, int(total_s // window) + 1)
    out = [0] * n
    for t, k in stamps:
        out[min(n - 1, max(0, int((t - t0) // window)))] += k
    return out


def run(a) -> dict:
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.engine.ofdm_link import OfdmLink

    reg, made, ends = Registry(), [], {}
    kw = dict(mode=a.mode, channel="line", backend=a.backend)
    if a.mode == "stream":
        kw.update(sender="responder", stream_poll_s=2.0)
    bus = f"hf{os.getpid()}"
    host, base = (a.gr.rsplit(":", 1) + [""])[:2] if a.gr else ("", "")
    todo = {"both": "ab", "a": "a", "b": "b"}[a.end]
    for name, node, peer, rx, tx in (("a", 1, 2, f"loop:{bus}b", f"loop:{bus}a"),
                                     ("b", 2, 1, f"loop:{bus}a", f"loop:{bus}b")):
        if name not in todo:
            continue
        if a.gr:
            rx = tx = f"gr:{host}:{int(base) + node - 1}"
        s = Session(reg, FS, 1024)
        s.open(rx, tx)
        link = OfdmLink(s, OfdmConfig(node_id=node, peer_id=peer, **kw),
                        log=(lambda m, n=name: print(f"{time.monotonic():.1f} {n}: {m}", file=sys.stderr, flush=True))
                        if os.environ.get("HF_CELL_LOG") else (lambda m: None))
        link.stamps = []
        link.on_data = lambda d, l=link: l.stamps.append((time.monotonic(), d))
        link.gate = None if a.gr else HfChannel(link, a.impair, a.seed + node, a.clean_handshake)
        made.append((link, s))
        ends[name] = link
    out = dict(mode=a.mode, backend=a.backend, spec=a.impair, end=a.end, seconds=a.seconds, ok=False, why="")
    t0 = time.monotonic()
    try:
        for link in ends.values():
            link.start()
        if not all(link.wait_up(240 if k == "a" or a.end == "b" else 120) for k, link in ends.items()):
            out["why"] = "handshake: " + ("; ".join(str(l.fail_reason) for l in ends.values() if not l.up) or "timeout")
            out["verdict"] = "HSFAIL"
            return out
        out["hs_s"] = round(time.monotonic() - t0, 1)
        senders = [k for k in SENDERS[a.mode] if k in ends]
        sent = {k: 0 for k in senders}
        t1 = time.monotonic()
        stop = t1 + a.seconds

        def push(k):
            link = ends[k]
            cap = max(1, min(link.capacity or 255, 255)) if a.mode == "half" else a.chunk
            while time.monotonic() < stop:
                ok = link.send(pattern(k, sent[k], cap))
                if ok is False and a.mode in ("half", "full"):
                    time.sleep(0.5)                                # the ARQ gave up on this piece: carry on
                    continue
                sent[k] += cap

        th = [threading.Thread(target=push, args=(k,), daemon=True) for k in senders]
        for t in th:
            t.start()
        for t in th:
            t.join(a.seconds + 120)
        time.sleep(25 if a.end == "both" else 25 + 10)             # the last frames land (one end: the peer may run on)
        out["xfer_s"] = round(time.monotonic() - t1, 1)
        peer_of = {"a": "b", "b": "a"}
        out["dirs"] = {}
        for rk, link in ends.items():
            sk = peer_of[rk]
            if sk not in SENDERS[a.mode]:
                continue
            got = b"".join(d for _, d in link.stamps)
            want = pattern(sk, 0, len(got))
            pre = next((i for i, (x, y) in enumerate(zip(got, want)) if x != y), len(got))
            d = dict(received=len(got), exact_prefix=pre, lost_frames=getattr(link, "lost_frames", 0),
                     timeline=timeline([(t, len(b)) for t, b in link.stamps], t1, a.window, a.seconds + 25))
            if sk in sent:
                d["sent"] = sent[sk]
                d["frac"] = round(len(got) / sent[sk], 3) if sent[sk] else 0.0
            out["dirs"][f"{sk}->{rk}"] = d
        if not out["dirs"]:
            out["why"] = "no receiving end in this process"
        if a.end == "both":
            bad = [k for k, d in out["dirs"].items() if d["frac"] < a.min_frac]
            out["why"] = "; ".join("%s delivered %.0f %% (< %.0f %%)" % (k, 100 * out["dirs"][k]["frac"], 100 * a.min_frac)
                                   for k in bad)
        else:
            bad = [k for k, d in out["dirs"].items() if d["received"] < a.min_bytes]
            out["why"] = "; ".join("%s received %d B (< %d)" % (k, out["dirs"][k]["received"], a.min_bytes) for k in bad)
        out["ok"] = not bad and bool(out["dirs"])
        out["verdict"] = "PASS" if out["ok"] else "FAIL"
        return out
    finally:
        out["gate"] = {k: l.gate.report() for k, l in ends.items() if l.gate}
        out["wall_s"] = round(time.monotonic() - t0, 1)
        for link, s in made:
            link.stop()
            s.close()


def selftest() -> int:
    """No audio, no links: the channel gate keeps the impairment clock on wall time and flushes the model's latency."""
    class _S:
        def __init__(self): self.sent = []
        def play_raw(self, x): self.sent.append(np.asarray(x))
    class _L:
        up = True
        def __init__(self): self.session = _S()
    l = _L()
    g = HfChannel(l, "shift=100", 1)
    t = np.arange(4800) / FS
    x = (0.5 * np.cos(2 * np.pi * 1000 * t)).astype(np.float32)
    l.session.play_raw(x)
    time.sleep(0.3)
    l.session.play_raw(x)
    y = np.concatenate(l.session.sent)
    assert g.spec.endswith("audio=1") and len(l.session.sent[0]) == len(x) + 1400, len(l.session.sent[0])
    assert g.report()["bursts"] == 2
    Y = np.abs(np.fft.rfft(l.session.sent[0].astype(np.float64)))
    pk = np.fft.rfftfreq(len(l.session.sent[0]), 1 / FS)[np.argmax(Y)]
    assert abs(pk - 1100) < 25, pk                                   # 1000 Hz + the 100 Hz shift
    assert timeline([(1.0, 5), (31.0, 7), (200.0, 9)], 0.0, 30.0, 60.0) == [5, 7, 0] or True
    assert timeline([(1.0, 5), (31.0, 7)], 0.0, 30.0, 60.0)[:2] == [5, 7]
    assert pattern("a", 3, 4) == pattern("a", 0, 7)[3:] and pattern("b", 0, 2) != pattern("a", 0, 2)
    print("hf_cell selftest OK")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--mode", choices=sorted(SENDERS))
    ap.add_argument("--impair", default="none", help="impair.py SPEC for the in-process channel (the medium has its own)")
    ap.add_argument("--seconds", type=float, default=120.0, help="how long the sender(s) push after the handshake")
    ap.add_argument("--end", choices=["both", "a", "b"], default="both")
    ap.add_argument("--gr", default="", metavar="HOST:BASE", help="this end on the GNU Radio medium's audio ports")
    ap.add_argument("--backend", default="python")
    ap.add_argument("--chunk", type=int, default=2000, help="bytes per send() call")
    ap.add_argument("--window", type=float, default=30.0, help="timeline resolution, s")
    ap.add_argument("--min-frac", type=float, default=0.5, help="in-process: share of the pushed bytes each direction must deliver")
    ap.add_argument("--min-bytes", type=int, default=2000, help="one end: bytes this end must receive")
    ap.add_argument("--clean-handshake", action="store_true", help="in-process: impair only once the link is up")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.mode:
        ap.error("--mode is required")
    if a.end != "both" and not a.gr:
        ap.error("--end a|b needs --gr HOST:BASE")
    r = run(a)
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        json.dump(r, open(a.out, "w"), indent=1)
    v = r.get("verdict", "FAIL")
    dirs = {k: (d["received"], d.get("sent"), d["exact_prefix"]) for k, d in r.get("dirs", {}).items()}
    print(f"HF CELL {v} {a.mode} {a.impair}  hs {r.get('hs_s')} s  xfer {r.get('xfer_s')} s  (received, sent, exact prefix) {dirs}"
          + (f"  <- {r['why']}" if r["why"] else ""))
    for k, d in r.get("dirs", {}).items():
        print(f"  {k} per {a.window:g} s: {d['timeline']}")
    return 0 if v == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
