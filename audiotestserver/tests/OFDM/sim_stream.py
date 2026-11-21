#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""A simulated full OFDM run as one recording, decoded offline at full speed, with the audio-room overlay.

The run is what ofdm_handshake.py simtest does over the air, recorded: both ends' probe, the RobustLink messages the
handshake state machines exchange (BAT report / ack ...) and bulk data frames each way at 48 and 256 byte chunks, every
item through the sim channel (speaker colouration, noise, startup click).  Items are merged back to back into one 48 kHz
wav and the whole run is repeated --repeat times with fresh channel noise, so the recording is long and holds many
frames.  Decoding cuts the (possibly overlaid) wav at the recorded item boundaries and runs the receiver for that kind:
try_decode_probe (the probe), try_decode_msg (RobustLink: every ladder step) and try_decode_data (the adaptive data path).

    sim_stream.py gen OUT_DIR [--name sim] [--repeat 3] [--data-s 4] [--snr 14]
    sim_stream.py decode OUT_DIR [--name sim] [-j 8]                       # clean baseline, must be perfect
    sim_stream.py room OUT_DIR [--name sim] [--levels 0,-6,-12,-20] [--bands 2-3,3-4,4-6] [--synth 1500,3000]
                  [--at 5] [--room parakeets_background.wav] [-j 8] [--max-lost -20:50]
    sim_stream.py --selftest

`room` adds parakeets_background.wav (bird chirps, full scale = 0 dB, hard clipped at +-1) to the merged run, one cell per
chirp pitch band x level x offset, and tabulates per receiver stage: probes decoded, RobustLink messages decoded, data
frames delivered.  That separates the three modem layers (probe acquisition, RobustLink, data) the way the one-packet
CSS corpus cannot.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import json
import os
import pickle
import sys
import wave
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TESTS = HERE.parent
GUI_TOOLS = HERE.parents[2] / "ne0k-gui" / "tools"          # ne0k-audiomodem/ne0k-gui/tools (room_overlay.py)
for p in (str(HERE), str(TESTS), str(GUI_TOOLS)):
    if p not in sys.path:
        sys.path.insert(0, p)

FS = 48000


def _hs():
    import ofdm_handshake as hs
    return hs


def save_wav(p: Path, x: np.ndarray) -> None:
    with wave.open(str(p), "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(FS)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())


def load_wav(p: Path) -> np.ndarray:
    with wave.open(str(p)) as w:
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float32) / 32768.0


# -- recording the exchange -------------------------------------------------------------------------------------

def record_exchange(data_s: float, seed: int = 99) -> list[dict]:
    """simtest's handshake + data phase, keeping each transmission: [{kind, tx, tx_fs, chan, exp}]."""
    hs = _hs()
    ini = hs.HandshakeSM("initiator", wait_probe_s=200, wait_msg_s=200)
    rsp = hs.HandshakeSM("responder", wait_probe_s=200, wait_msg_s=200)
    spk = {"initiator": 48000, "responder": 44100}
    chan = {"initiator": "good", "responder": "weak"}
    rng = np.random.RandomState(seed)
    items, now = [], [0.0]

    def capture_of(audio, fs_tx, side):
        air = hs._sim_channel(audio, fs_tx, chan[side], snr_db=14, seed=int(rng.randint(1e6)))
        return np.concatenate([hs._sim_leading_junk(FS, int(rng.randint(1e6))), hs._resample(air, fs_tx, FS),
                               np.random.RandomState(int(rng.randint(1e6))).randn(int(0.3 * FS)) * 1e-4])

    def deliver(frm, to, side):
        acts, frm.actions = frm.actions, []
        for a in acts:
            if a[0] in ("done", "fail"):
                continue
            fs_tx = spk[side]
            if a[0] == "send_probe":
                audio = hs.make_probe_audio(fs_tx)
            else:
                audio = hs.make_msg_audio(fs_tx, a[1], a[2], a[3], my_tx_bat=frm.my_tx_bat)
            audio, _ = hs.scale_hs_tx(audio, 0.3, fs_tx, is_probe=(a[0] == "send_probe"))
            cap = capture_of(audio, fs_tx, side)
            now[0] += len(audio) / fs_tx + 2.0
            exp = to.expecting() or ""
            if a[0] == "send_probe":
                if "probe" not in exp:
                    continue
                got = hs.try_decode_probe(cap, FS)
                if got is None:
                    continue
                items.append({"kind": "probe", "tx": audio, "tx_fs": fs_tx, "chan": chan[side], "exp": {"rate": fs_tx},
                              "side": side})
                to.heard_probe(got[1], now[0])
            else:
                if "msg" not in exp:
                    continue
                got = hs.try_decode_msg(cap, FS)
                if got is None:
                    continue
                items.append({"kind": "msg", "tx": audio, "tx_fs": fs_tx, "chan": chan[side],
                              "exp": {"mtype": got[1], "proof": got[2]}, "side": side,
                              "name": hs._MSG_NAMES.get(got[1], str(got[1]))})
                to.heard_msg(got[1], got[2], got[3], now[0])

    ini.start(now[0]); rsp.start(now[0])
    for _ in range(30):
        if (ini.done or ini.failed) and (rsp.done or rsp.failed):
            break
        deliver(ini, rsp, "initiator")
        deliver(rsp, ini, "responder")
        now[0] += 3.0
        ini.tick(now[0]); rsp.tick(now[0])
    if not (ini.done and rsp.done):
        raise SystemExit("handshake did not converge in the sim")
    for chunk in hs.DATA_SIM_CHUNKS:
        for side, sm in (("initiator", ini), ("responder", rsp)):
            tx_rate = spk[side]
            bat = hs.data_bat(sm.my_tx_bat, tx_rate, chunk_bytes=chunk)
            rates = hs.data_link_rates(bat, tx_rate, chunk_bytes=chunk)
            payload = hs.data_payload_for(data_s, bat, tx_rate, chunk_bytes=chunk)
            audio = hs.make_data_audio(tx_rate, payload, bat, chunk_bytes=chunk)
            audio, _ = hs.scale_hs_tx(audio, 0.3, tx_rate, is_probe=False)
            items.append({"kind": "data", "tx": audio, "tx_fs": tx_rate, "chan": chan[side], "side": side,
                          "exp": {"payload": payload, "bat": bat, "chunk": chunk, "n_frames": len(payload) // rates["chunk_bytes"]}})
    return items


def merge(items: list[dict], repeat: int, snr: float, seed: int = 5) -> tuple[np.ndarray, list[dict]]:
    """The run back to back, `repeat` times with fresh channel noise.  Returns (audio, segments [{i, kind, t0, t1, ...}])."""
    hs = _hs()
    rng = np.random.RandomState(seed)
    parts, segs, n = [np.zeros(int(1.0 * FS))], [], int(1.0 * FS)
    for r in range(repeat):
        for k, it in enumerate(items):
            air = hs._sim_channel(it["tx"], it["tx_fs"], it["chan"], snr_db=snr, seed=int(rng.randint(1e6)))
            cap = np.concatenate([hs._sim_leading_junk(FS, int(rng.randint(1e6))), hs._resample(air, it["tx_fs"], FS),
                                  np.random.RandomState(int(rng.randint(1e6))).randn(int(0.3 * FS)) * 1e-4])
            segs.append({"rep": r, "item": k, "kind": it["kind"], "n0": n, "n1": n + len(cap)})
            parts.append(cap)
            n += len(cap)
    return np.concatenate(parts).astype(np.float32), segs


# -- decoding ---------------------------------------------------------------------------------------------------

def decode_segment(args) -> dict:
    """(capture, kind, tx_fs, exp) -> {ok, frames, n_frames}.  Top level so a process pool can run it."""
    cap, kind, tx_fs, exp = args
    hs = _hs()
    cap = cap.astype(np.float64)
    if kind == "probe":
        got = hs.try_decode_probe(cap, FS)
        return {"ok": bool(got is not None and got[0] == exp["rate"])}
    if kind == "msg":
        got = hs.try_decode_msg(cap, FS)
        return {"ok": bool(got is not None and got[1] == exp["mtype"] and got[2] == exp["proof"])}
    text, stats = hs.try_decode_data(cap, FS, tx_fs, exp["bat"], chunk_bytes=exp["chunk"])
    got = (text or "").encode("utf-8", errors="replace")
    return {"ok": got == exp["payload"], "frames": len({s["seq"] for s in stats}), "n_frames": exp["n_frames"]}


def decode_all(audio: np.ndarray, segs: list[dict], items: list[dict], jobs: int) -> list[dict]:
    work = [(audio[s["n0"]:s["n1"]], s["kind"], items[s["item"]]["tx_fs"], items[s["item"]]["exp"]) for s in segs]
    if jobs <= 1:
        return [decode_segment(w) for w in work]
    with cf.ProcessPoolExecutor(jobs) as ex:
        return list(ex.map(decode_segment, work, chunksize=1))


def summarize(segs: list[dict], res: list[dict]) -> dict:
    out = {}
    for s, r in zip(segs, res):
        k = out.setdefault(s["kind"], {"n": 0, "ok": 0, "frames": 0, "n_frames": 0})
        k["n"] += 1
        k["ok"] += int(r["ok"])
        k["frames"] += r.get("frames", 0)
        k["n_frames"] += r.get("n_frames", 0)
    return out


def fmt(sm: dict) -> str:
    parts = []
    for kind in ("probe", "msg", "data"):
        if kind in sm:
            v = sm[kind]
            parts.append("%s %d/%d" % (kind, v["ok"], v["n"]) + (" (frames %d/%d)" % (v["frames"], v["n_frames"]) if kind == "data" else ""))
    return "  ".join(parts)


# -- commands ---------------------------------------------------------------------------------------------------

def load_run(out: Path, name: str):
    audio = load_wav(out / (name + ".wav"))
    with open(out / (name + ".run.pkl"), "rb") as f:
        d = pickle.load(f)
    return audio, d["segs"], d["items"]


def cmd_gen(a) -> int:
    a.out.mkdir(parents=True, exist_ok=True)
    items = record_exchange(a.data_s)
    audio, segs = merge(items, a.repeat, a.snr)
    save_wav(a.out / (a.name + ".wav"), audio)
    with open(a.out / (a.name + ".run.pkl"), "wb") as f:
        pickle.dump({"segs": segs, "items": items}, f)
    (a.out / (a.name + ".manifest.json")).write_text(json.dumps(
        {"fs": FS, "repeat": a.repeat, "snr": a.snr,
         "segments": [{"rep": s["rep"], "kind": s["kind"], "name": items[s["item"]].get("name", ""),
                       "side": items[s["item"]]["side"], "t0": round(s["n0"] / FS, 2), "t1": round(s["n1"] / FS, 2)} for s in segs]},
        indent=1))
    print("%s: %d items x %d = %d segments, %.0f s" % (a.out / (a.name + ".wav"), len(items), a.repeat, len(segs), len(audio) / FS))
    return 0


def cmd_decode(a) -> int:
    audio, segs, items = load_run(a.out, a.name)
    res = decode_all(audio, segs, items, a.jobs)
    sm = summarize(segs, res)
    print("clean: " + fmt(sm))
    bad = [(s, r) for s, r in zip(segs, res) if not r["ok"]]
    for s, r in bad[:10]:
        print("  FAIL rep %d %s at %.1f s" % (s["rep"], s["kind"], s["n0"] / FS))
    return 1 if bad else 0


def cmd_room(a) -> int:
    import room_overlay as ro
    audio, segs, items = load_run(a.out, a.name)
    base = summarize(segs, decode_all(audio, segs, items, a.jobs))
    print("clean: " + fmt(base))
    if any(v["ok"] != v["n"] for v in base.values()):
        print("ROOM OFDM FAIL: the clean run does not decode perfectly, nothing can be attributed to the room")
        return 1
    room, rfs = ro.load_mono(Path(a.room))
    room = ro.resample(room, rfs, FS)
    levels = [float(v) for v in a.levels.split(",")]
    picks = ro.pick_by_band(ro.find_chirps(room, FS), ro.parse_bands(a.bands), 1)
    cells = []
    for at in [float(v) for v in a.at.split(",")]:
        for band, evs in picks.items():
            for e in evs:
                cells.append((band, at, ro.room_window(room, FS, e["t0"], at, len(audio))))
        for hz in [int(v) for v in a.synth.split(",") if v]:
            b = ro.synth_chirp(hz, FS)
            layer = np.zeros(len(audio), np.float32)
            i0 = int(at * FS)
            layer[i0:i0 + len(b)] = b
            cells.append(("synth-%d" % hz, at, layer))
    table: dict = {}
    for band, at, layer in cells:
        for lv in levels:
            sm = summarize(segs, decode_all(ro.overlay(audio, layer, lv), segs, items, a.jobs))
            t = table.setdefault((band, lv), {k: [0, 0, 0, 0] for k in ("probe", "msg", "data")})
            for kind, v in sm.items():
                t[kind][0] += v["ok"]; t[kind][1] += v["n"]; t[kind][2] += v["frames"]; t[kind][3] += v["n_frames"]
            print("  %-12s %+4.0f dB at %.0f s: %s" % (band, lv, at, fmt(sm)), flush=True)
    print("\nobstruction by pitch band x level (summed over offsets):")
    print("%-12s %7s %12s %12s %16s" % ("band", "level", "probe", "RobustLink", "data frames"))
    for (band, lv), t in sorted(table.items(), key=lambda kv: (kv[0][0], -kv[0][1])):
        print("%-12s %+6.0fdB %5d/%-6d %5d/%-6d %7d/%-8d" % (band, lv, t["probe"][0], t["probe"][1], t["msg"][0], t["msg"][1],
                                                           t["data"][2], t["data"][3]))
    bad = []
    for spec in [s for s in a.max_lost.split(",") if s]:
        lv, _, pct = spec.partition(":")
        tot = [0, 0]
        for (band, l), t in table.items():
            if abs(l - float(lv)) < 1e-9:
                tot[0] += t["data"][2]; tot[1] += t["data"][3]
        if tot[1] and 100.0 * (1 - tot[0] / tot[1]) > float(pct):
            bad.append("%.0f%% of data frames lost at %s dB (limit %s%%)" % (100.0 * (1 - tot[0] / tot[1]), lv, pct))
    print("ROOM OFDM %s" % ("FAIL: " + "; ".join(bad) if bad else "OK"))
    return 1 if bad else 0


def selftest() -> int:
    hs = _hs()
    items = record_exchange(1.0)
    kinds = [i["kind"] for i in items]
    assert kinds.count("probe") >= 2 and kinds.count("msg") >= 2 and kinds.count("data") == 4, kinds
    audio, segs = merge(items, 2, 20.0)
    assert len(segs) == 2 * len(items) and segs[0]["n0"] == FS and segs[-1]["n1"] == len(audio)
    assert all(a["n1"] == b["n0"] for a, b in zip(segs, segs[1:]))
    res = decode_all(audio, segs, items, 4)
    sm = summarize(segs, res)
    assert all(v["ok"] == v["n"] for v in sm.values()), fmt(sm)
    # the room hard-clipped on top breaks decoding: full-scale noise burst over everything
    loud = np.clip(audio + np.random.RandomState(1).randn(len(audio)).astype(np.float32), -1, 1)
    sm2 = summarize(segs, decode_all(loud, segs, items, 4))
    assert sm2["data"]["ok"] < sm2["data"]["n"], fmt(sm2)
    print("sim_stream selftest OK: clean %s | loud %s" % (fmt(sm), fmt(sm2)))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", choices=["gen", "decode", "room"])
    ap.add_argument("out", nargs="?", type=Path)
    ap.add_argument("--name", default="sim")
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--data-s", type=float, default=4.0, help="payload airtime per data item")
    ap.add_argument("--snr", type=float, default=14.0)
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 4))
    ap.add_argument("--levels", default="0,-6,-12,-20")
    ap.add_argument("--bands", default="2-3,3-4,4-6", help="chirp pitch bands in kHz")
    ap.add_argument("--synth", default="1500,3000")
    ap.add_argument("--at", default="5")
    ap.add_argument("--room", default=str(GUI_TOOLS.parents[2] / "parakeets_background.wav"))
    ap.add_argument("--max-lost", default="", help="LEVEL:PCT: exit 1 if more than PCT %% of data frames are lost at LEVEL dB")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.cmd or not a.out:
        ap.error("command and OUT_DIR are required")
    return {"gen": cmd_gen, "decode": cmd_decode, "room": cmd_room}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
