#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""One end of an audio-only modem cell on the GNU Radio medium (gr: connector, 48 kS/s real audio).

The audio modems the GNU Radio group lists did not cover yet, each run by two of these (one per node host), the medium
(gr_rf_medium.py, impairment set per cell over its control port) in between:

    css   CssLink (the live receiver, css_longrx.CssLongRx, at every symbol length): end a sends --amount numbered
          text messages, end b decodes them.  --mode oneway (a -> b) or twoway (a's N, then b's N back).
    rl    RobustLink one-way (audiotestserver tests/OFDM/ofdm_modem.py, repetition BPSK + MRC): end a plays --amount
          seeded payload frames back to back, end b records the span and decodes every frame offline from the
          recording.  --rl "G=16,fec=cc,acq=wide,track=clock,mrc=noise" picks the mode; --n-fft / --cp / --band
          the geometry (defaults = the laptops' 17 ft run: 4096 / 0.375 / 400-9000 Hz).
    mesh  the GUI's MeshNode (engine/mesh_node.py) with --mode css_only | ofdm_only | css_then_ofdm: a -> b one
          payload, then b -> a, each acknowledged (send() blocks until the ACK or gives up).

    python tests/gr_audio_cell.py css  --end a --gr 10.0.0.5:5611 --mode oneway --amount 3 --sym 0.15 --out a.json
    python tests/gr_audio_cell.py css  --end b --gr 10.0.0.5:5611 --mode oneway --amount 3 --sym 0.15 --out b.json
    python tests/gr_audio_cell.py rl   --end a --gr 10.0.0.5:5621 --amount 2 --rl G=16,fec=cc,mrc=noise,track=clock
    python tests/gr_audio_cell.py mesh --end b --gr 10.0.0.5:5631 --mode css_then_ofdm

Node a sits on BASE+0, b on BASE+1.  Both ends derive every length (message airtime, frame length, slot) from the
same arguments, so they need no channel between them other than the medium.  Prints ``GR CELL PASS|FAIL <kind>
<mode> ...`` and writes --out JSON (what was sent, what was received, per message / frame).  A receiving end
passes when at least --min-ok of what was sent arrived intact; a sending-only end passes when it sent everything.

css --clock-truth PPM: the receiving end also checks its clock lock against the channel's known clock, the sender's
clock against ours with fast = positive, from prereqs/gnuradio/gr_clock_truth.py.  Every delivered message's packet
clock must sit within --clock-tol of it, and must move at most --clock-hold from the message before.  "none" = the
channel's rate is not constant: only the hold is checked.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
GUI = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, GUI)

import numpy as np                                        # noqa: E402

FS = 48000
BLOCK = 960


def _ofdm_dir() -> str:
    d = GUI
    for _ in range(4):
        p = os.path.join(d, "audiotestserver", "tests", "OFDM")
        if os.path.exists(os.path.join(p, "ofdm_modem.py")):
            return p
        d = os.path.dirname(d)
    raise SystemExit("audiotestserver/tests/OFDM/ofdm_modem.py not found above %s" % GUI)


def _addr(gr: str, end: str) -> str:
    host, base = gr.rsplit(":", 1)
    return "gr:%s:%d" % (host, int(base) + (0 if end == "a" else 1))


def _report(a, verdict: str, detail: str, out: dict) -> int:
    out.update(kind=a.kind, mode=a.mode, end=a.end, verdict=verdict, detail=detail)
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as fh:
            json.dump(out, fh, indent=1, default=str)
    print("GR CELL %s %s %s end=%s %s" % (verdict, a.kind, a.mode, a.end, detail), flush=True)
    return 0 if verdict == "PASS" else 1


def _session(addr: str):
    from modemgui.audio import Registry
    from modemgui.engine import Session
    s = Session(Registry(plugins=False), FS, BLOCK)
    s.open(addr, addr)
    return s


def _pipe(addr: str, history_s: float):
    """A bare AudioPipe whose history holds the whole RobustLink span (the Session's keeps 30 s)."""
    from modemgui.audio import AudioPipe, Registry, StreamSpec
    p = AudioPipe(Registry(plugins=False), StreamSpec(FS, BLOCK), history_s=history_s)
    p.open(addr, addr)
    p.start()
    return p


# -- css --------------------------------------------------------------------------------------------------------------

def _css_cfg(a, me: int, peer: int):
    from modemgui.engine.modemcfg import CssConfig
    c = CssConfig(symbol_dur=a.sym, chunk_size=a.chunk, amplitude=a.amp)
    c.node_id, c.peer_id, c.hear_own = me, peer, False
    c.backend = a.backend
    if a.band:
        c.f_min, c.f_max = (float(v) for v in a.band.split("-"))
    return c


def _texts(n: int, who: str) -> list[str]:
    rnd = random.Random(4242 + ord(who))
    return ["%s%02d-%04x" % (who, i, rnd.randrange(65536)) for i in range(n)]


def run_css(a) -> int:
    from modemgui.engine import Decoded
    from modemgui.engine.css_link import CssLink
    me, peer = (1, 2) if a.end == "a" else (2, 1)
    s = _session(_addr(a.gr, a.end))
    link = CssLink(s, _css_cfg(a, me, peer), log=lambda m: print("[css]", m, flush=True) if a.verbose else None)
    link.start()
    out = {"sent": [], "got": [], "sym": a.sym, "band": a.band, "amp": a.amp, "clock_truth": a.clock_truth}
    t_end = time.monotonic() + a.seconds

    def send_all(texts):
        for t in texts:
            air = link.send(t)
            out["sent"].append({"text": t, "airtime_s": round(air, 2)})
            print("SENT %s airtime %.1fs" % (t, air), flush=True)
            s.pipe.wait_tx(air + 10)
            time.sleep(a.gap)

    def listen(want: list[str], until: float):
        need = set(want)
        while time.monotonic() < until and need:
            for ev in s.drain():
                if isinstance(ev, Decoded):
                    rec = {"text": ev.text, "src": ev.src, "seq": ev.seq, "ok": bool(ev.ok),
                           "snr_db": round(float(ev.snr_db), 1), "t": round(time.monotonic(), 1),
                           "clock_ppm": _sender_ppm(link, ev.grid_sps), "trk_ppm": _sender_ppm(link, None)}
                    out["got"].append(rec)
                    print("RX %r src=%s ok=%s snr=%.1f clock %s ppm" % (ev.text, ev.src, ev.ok, ev.snr_db,
                                                                        _fmt(rec["clock_ppm"])), flush=True)
                    need.discard(ev.text)
            time.sleep(0.1)

    try:
        mine, theirs = _texts(a.amount, a.end), _texts(a.amount, "b" if a.end == "a" else "a")
        if a.end == "a":
            send_all(mine)
            if a.mode == "twoway":
                listen(theirs, t_end)
        else:
            listen(theirs, t_end if a.mode == "oneway" else time.monotonic() + a.seconds / 2)
            if a.mode == "twoway":
                time.sleep(a.gap)
                send_all(mine)
                time.sleep(2.0)
    finally:
        link.stop()
        s.close()
    if a.end == "a" and a.mode == "oneway":
        ok = len(out["sent"]) == a.amount
        return _report(a, "PASS" if ok else "FAIL", "sent=%d/%d" % (len(out["sent"]), a.amount), out)
    got = {g["text"] for g in out["got"] if g["ok"]} & set(theirs)
    out["delivered"] = len(got)
    min_ok = a.amount if a.min_ok is None else a.min_ok
    snr = [g["snr_db"] for g in out["got"] if g["text"] in got]
    first = {}
    for g in out["got"]:
        if g["ok"] and g["text"] in got and g["text"] not in first:
            first[g["text"]] = g["clock_ppm"]
    clock_ok, clock_msg = clock_check([first[t] for t in theirs if t in first], a.clock_truth, a.clock_tol, a.clock_hold)
    out["clock"] = clock_msg
    return _report(a, "PASS" if len(got) >= min_ok and clock_ok else "FAIL",
                   "delivered=%d/%d (need %d) sent=%d snr=%s %s" % (len(got), a.amount, min_ok, len(out["sent"]),
                                                                    "%.1f" % np.median(snr) if snr else "-", clock_msg), out)


def _fmt(v):
    return "-" if v is None else "%+.1f" % v


def _sender_ppm(link, grid_sps):
    """The sender's clock against ours, fast = positive, from a packet's grid; grid None = the receiver's tracked
    clock now.  The Python receiver's ppm of a grid is samples per symbol over nominal, the opposite sign."""
    rx = getattr(link, "stream", None)
    if rx is None:
        return None
    if grid_sps is None:
        v = (getattr(rx, "clock", None) or {}).get("ppm")
    else:
        v = rx.ppm(grid_sps)
    return None if v is None or v != v else round(-float(v), 2)


def clock_check(vals, truth, tol, hold):
    """vals = the packet clock of each delivered message, in order.  -> (ok, text)."""
    if truth is None:
        return True, "clock=unchecked"
    have = [v for v in vals if v is not None]
    if len(have) < len(vals):
        return False, "clock=missing on %d message(s)" % (len(vals) - len(have))
    bad = []
    if truth is not None and truth != "none":
        bad += ["%+.1f off truth %+.1f" % (v, truth) for v in have if abs(v - truth) > tol]
    bad += ["step %+.1f -> %+.1f" % (p, q) for p, q in zip(have, have[1:]) if abs(q - p) > hold]
    txt = "clock=[%s] truth=%s tol=%g hold=%g" % (" ".join("%+.1f" % v for v in have),
                                                  "none" if truth in (None, "none") else "%+.1f" % truth, tol, hold)
    return not bad, txt + ("" if not bad else " BAD: " + "; ".join(bad))


# -- rl ---------------------------------------------------------------------------------------------------------------

def _rl_opts(spec: str) -> tuple[int, dict]:
    kv = dict(item.split("=", 1) for item in spec.split(",") if item)
    g = int(kv.pop("G", kv.pop("g", "16")))
    bad = set(kv) - {"fec", "acq", "track", "mrc", "n_lead"}
    if bad:
        raise SystemExit("--rl: unknown keys %s" % sorted(bad))
    if "n_lead" in kv:
        kv["n_lead"] = int(kv["n_lead"])
    return g, kv


def _rl_build(a):
    od = _ofdm_dir()
    sys.path[:0] = [os.path.dirname(od), od]
    import ofdm_handshake as hs
    import ofdm_modem as om
    lo, hi = (float(v) for v in a.band.split("-")) if a.band else (400.0, 9000.0)
    hs.HS_OVERRIDES = dict(n_fft=a.n_fft, cp_ratio=a.cp, pilot_spacing=8)
    cfg = hs.hs_cfg(FS, band=(lo, hi))
    g, kv = _rl_opts(a.rl)
    with contextlib.redirect_stdout(io.StringIO()):
        rl = om.RobustLink(cfg, ecc_bytes=10, n_groups=g, **kv)
    pays = [bytes(np.random.default_rng(1234 + i).integers(0, 256, a.payload, dtype=np.uint8)) for i in range(a.amount)]
    with contextlib.redirect_stdout(io.StringIO()):
        frames = [rl.encode(p) for p in pays]
    peak = max(float(np.max(np.abs(f))) for f in frames)
    frames = [(f / peak * a.amp).astype(np.float32) for f in frames]
    return rl, pays, frames


def run_rl(a) -> int:
    rl, pays, frames = _rl_build(a)
    gap = np.zeros(int(a.gap * FS), np.float32)
    span_s = sum(len(f) for f in frames) / FS + a.gap * (len(frames) + 1)
    out = {"rl": a.rl, "n_fft": a.n_fft, "cp": a.cp, "band": a.band, "payload": a.payload, "amp": a.amp,
           "frame_s": [round(len(f) / FS, 2) for f in frames], "span_s": round(span_s, 1)}
    print("RL %s: %d frame(s) of %d B, %.1f s each, span %.1f s" % (a.rl, len(frames), a.payload,
                                                                    len(frames[0]) / FS, span_s), flush=True)
    p = _pipe(_addr(a.gr, a.end), a.seconds + 60)
    try:
        if a.end == "a":
            time.sleep(1.0)
            p.play(np.concatenate([gap] + [np.concatenate([f, gap]) for f in frames]))
            ok = p.wait_tx(span_s + 30)
            time.sleep(1.0)
            return _report(a, "PASS" if ok else "FAIL", "played=%s span=%.1fs" % (ok, span_s), out)
        x0, i0 = p.history(1)
        start = i0 + len(x0)                              # absolute index of the next RX sample
        t_end = time.monotonic() + a.seconds
        while time.monotonic() < t_end:                   # a starts within the barrier slack: listen the whole limit
            time.sleep(0.5)                               # or until a full span plus slack has gone by with signal
            x, i0 = p.history()
            if i0 + len(x) - start > (span_s + a.slack) * FS and np.max(np.abs(x[-int(a.slack * FS):])) < 1e-4 \
                    and np.max(np.abs(x)) > 1e-3:
                break
        x, i0 = p.history()
        x = np.asarray(x[max(0, start - i0):], np.float64)
    finally:
        p.close()
    if a.save:
        from modemgui.engine.ranging import save_wav
        save_wav(a.save, x / max(1e-9, float(np.max(np.abs(x)))) * 0.9, FS)
    got, pos, rows = 0, 0, []
    for k, (p, f) in enumerate(zip(pays, frames)):
        t0 = time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            data = rl.decode(x[pos:]) if len(x) - pos > len(f) // 2 else None
        st = dict(rl.last_stats or {})
        ok = data == p
        rows.append({"frame": k, "ok": ok, "len": None if data is None else len(data), "evm": st.get("evm"),
                     "coherence": st.get("coherence"), "decode_s": round(time.monotonic() - t0, 1)})
        print("RL FRAME %d %s evm=%s coh=%s" % (k, "ok" if ok else ("MISMATCH" if data else "lost"),
                                                st.get("evm"), st.get("coherence")), flush=True)
        if data is None:
            break
        got += ok
        pos += int(st.get("frame_start", 0)) + len(f) - int(0.5 * a.gap * FS)
    out["frames"] = rows
    min_ok = a.amount if a.min_ok is None else a.min_ok
    return _report(a, "PASS" if got >= min_ok else "FAIL",
                   "decoded=%d/%d (need %d) recorded=%.1fs" % (got, a.amount, min_ok, len(x) / FS), out)


# -- mesh -------------------------------------------------------------------------------------------------------------

def run_mesh(a) -> int:
    from modemgui.engine.mesh_node import MeshConfig, MeshNode
    from modemgui.engine.modemcfg import CssConfig, OfdmConfig
    me, peer = (1, 2) if a.end == "a" else (2, 1)
    s = _session(_addr(a.gr, a.end))
    s.keyup_tone = False                                  # wire-like channel: no PL lead
    css = CssConfig(symbol_dur=a.sym, chunk_size=a.chunk, amplitude=a.amp)
    css.backend = a.backend
    if a.band:
        css.f_min, css.f_max = (float(v) for v in a.band.split("-"))
    n = MeshNode(s, MeshConfig(node_id=me, phy_mode=a.mode, auto_link=a.mode == "ofdm_only", beacon=False),
                 css, OfdmConfig(channel="line"), log=lambda m: print("[%d] %s" % (me, m), flush=True))
    n.ring_dst_fn = lambda: peer
    got = []
    n.on_data = lambda src, d: got.append((src, d))
    mine = b"%s->%s over GNU Radio " % (a.end.encode(), b"b" if a.end == "a" else b"a") + bytes(range(a.payload))
    theirs = b"%s->%s over GNU Radio " % (b"b" if a.end == "a" else b"a", a.end.encode()) + bytes(range(a.payload))
    out = {"phy_mode": a.mode, "sym": a.sym}
    t_end = time.monotonic() + a.seconds
    sent = False
    n.start()
    try:
        def wait_rx():
            while time.monotonic() < t_end and (peer, theirs) not in got:
                time.sleep(0.2)
        if a.end == "a":
            t0 = time.monotonic(); sent = bool(n.send(peer, mine)); out["send_s"] = round(time.monotonic() - t0, 1)
            wait_rx()
        else:
            wait_rx()
            t0 = time.monotonic(); sent = bool(n.send(peer, mine)); out["send_s"] = round(time.monotonic() - t0, 1)
    finally:
        n.stop()
        s.close()
    rx_ok = (peer, theirs) in got
    out.update(sent_acked=sent, received=rx_ok, got=[(src, d.hex()) for src, d in got])
    return _report(a, "PASS" if sent and rx_ok else "FAIL",
                   "sent_acked=%s received=%s send_s=%s" % (sent, rx_ok, out.get("send_s")), out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=["css", "rl", "mesh"])
    ap.add_argument("--end", required=True, choices=["a", "b"])
    ap.add_argument("--gr", required=True, metavar="HOST:BASE", help="the medium's first node port (a = BASE, b = BASE+1)")
    ap.add_argument("--mode", default="oneway",
                    help="css: oneway | twoway;  rl: oneway;  mesh: css_only | ofdm_only | css_then_ofdm")
    ap.add_argument("--amount", type=int, default=2, help="css: messages per sender; rl: frames")
    ap.add_argument("--seconds", type=float, default=600.0, help="give up after this long")
    ap.add_argument("--min-ok", type=int, default=None, help="delivered messages / frames needed to pass (default all)")
    ap.add_argument("--amp", type=float, default=0.3, help="TX amplitude (digital peak)")
    ap.add_argument("--band", default="", help="F_LO-F_HI Hz (css / mesh CSS band; rl band, default 400-9000)")
    ap.add_argument("--gap", type=float, default=1.0, help="silence between messages / frames (s)")
    ap.add_argument("--sym", type=float, default=0.05, help="css / mesh: CSS symbol_dur (s)")
    ap.add_argument("--chunk", type=int, default=2, help="css / mesh: CSS chunk_size")
    ap.add_argument("--clock-truth", default=None, type=lambda v: v if v == "none" else float(v),
                    help="css end b: the channel's clock in ppm, sender fast = positive, or none; unset = no clock check")
    ap.add_argument("--clock-tol", type=float, default=20.0, help="css: packet clock within this many ppm of the truth")
    ap.add_argument("--clock-hold", type=float, default=10.0, help="css: packet clock moves at most this many ppm per message")
    ap.add_argument("--backend", default="c", choices=["c", "python"], help="css / mesh: CSS codec backend")
    ap.add_argument("--rl", default="G=16,fec=cc,acq=wide,track=clock,mrc=noise", help="rl: G and RobustLink options")
    ap.add_argument("--n-fft", type=int, default=4096)
    ap.add_argument("--cp", type=float, default=0.375)
    ap.add_argument("--payload", type=int, default=32, help="rl: bytes per frame;  mesh: extra payload bytes")
    ap.add_argument("--slack", type=float, default=5.0, help="rl: trailing silence that ends the recording (s)")
    ap.add_argument("--save", default="", help="rl end b: also save the recording as a wav")
    ap.add_argument("--out", default="")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args(argv)
    if a.kind == "css" and a.mode not in ("oneway", "twoway"):
        ap.error("css --mode is oneway or twoway")
    if a.kind == "mesh" and a.mode not in ("css_only", "ofdm_only", "css_then_ofdm"):
        ap.error("mesh --mode is css_only, ofdm_only or css_then_ofdm")
    return {"css": run_css, "rl": run_rl, "mesh": run_mesh}[a.kind](a)


if __name__ == "__main__":
    raise SystemExit(main())
