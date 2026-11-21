#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""A simulated full CSS run as one recording: many packets encoded with the real encoder, put through a channel
(resample + clock offset + noise), merged with gaps into a single wav (repeated until it is long enough), then decoded
offline at full speed through the live receiver (CssLongRx, 100 ms blocks, no level gate: tools/corpus_replay.py).

    css_sim_stream.py OUT_DIR [--name sim] [--packets 12] [--minutes 3] [--snr 25] [--ppm -529.6] [--gap 2.5]
                      [--symbol-dur 0.15] [--css '{"chunk_size": 8}'] [--no-decode]

Writes OUT_DIR/<name>.wav (48 kHz mono), <name>.css.json (the receiver's CssConfig: corpus_replay.py and
room_overlay.py take the pair as a recording) and <name>.manifest.json (every packet: seq, text, start/end second), then
prints sent vs decoded.  Exit 1 if the clean recording does not decode every packet (the baseline must be perfect
before an impairment is blamed for a loss).
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import wave
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

FS = 48000


def save_wav(p: Path, x: np.ndarray, fs: int = FS) -> None:
    with wave.open(str(p), "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(fs)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())


def channel(pcm: np.ndarray, snr_db: float, ppm: float, rng) -> np.ndarray:
    """Receiver's view of one transmission: a clock offset (resampled) and white noise at snr_db re its own rms."""
    y = pcm.astype(np.float64)
    if ppm:
        n = int(round(len(y) * (1 + ppm * 1e-6)))
        y = np.interp(np.linspace(0, len(y) - 1, n), np.arange(len(y)), y)
    s = np.sqrt(np.mean(y ** 2)) or 1.0
    return y + rng.standard_normal(len(y)) * s * 10 ** (-snr_db / 20)


def texts(n: int, first_seq: int = 0) -> list[tuple[int, str]]:
    """Distinct short messages so a decode can be matched to what was sent (lengths vary)."""
    return [((first_seq + i) % 256, "NE0K-SIM %03d %s" % ((first_seq + i) % 256, "abcdefghij"[: 1 + i % 10]))
            for i in range(n)]


def build(a) -> tuple[np.ndarray, list[dict], dict, dict]:
    from modemgui.engine import css_link as cl
    from modemgui.engine.modemcfg import CssConfig
    over = json.loads(a.css) if a.css else {}
    base = dict(symbol_dur=a.symbol_dur, chunk_size=8, fs=FS, f_min=400.0, f_max=6000.0, amplitude=0.1,
                crc_bytes=2, short_frames=True, diff_encode=True, rs_t=0, interleave_rows=0, conv_code="none",
                backend="c", decoder="pll_c")
    base.update(over)
    tx = CssConfig(**dict(base, node_id=1, peer_id=2))
    rx = CssConfig(**dict(base, node_id=2, peer_id=1))
    rng = np.random.default_rng(a.seed)
    parts, man, t, seq0 = [np.zeros(int(2.0 * FS), np.float32)], [], 2.0, 0
    min_s = a.minutes * 60.0
    while True:
        for seq, text in texts(a.packets, seq0):
            pcm = cl.encode_text(tx, text, seq)
            air = channel(pcm, a.snr, a.ppm, rng).astype(np.float32)
            gap = np.zeros(int(a.gap * FS), np.float32)
            gap += (rng.standard_normal(len(gap)) * 1e-4).astype(np.float32)
            man.append({"seq": seq, "text": text, "t0": round(t, 3), "t1": round(t + len(air) / FS, 3)})
            parts += [air, gap]
            t += (len(air) + len(gap)) / FS
        seq0 += a.packets
        if t >= min_s:
            break
    return np.concatenate(parts), man, dataclasses.asdict(rx), dataclasses.asdict(tx)


def decode(wav: Path, css: dict) -> dict:
    import corpus_replay as cr
    cr._worker_init()
    unit = cr.units_of({"wav": str(wav), "css": css, "start": 0, "end": None})[0]
    return cr.decode_unit(unit, {"base": {}})["res"]["base"]


def compare(man: list[dict], res: dict) -> tuple[int, int, list]:
    """(sent, decoded exactly, missing): a packet counts when a decoded (seq, text) matches it, once."""
    got = [(p[2], p[4]) for p in res["packets"] if p[5]]
    miss = []
    for m in man:
        key = next((g for g in got if g[0] == m["seq"] and m["text"].startswith(g[1][:len(g[1])])), None)
        if key is None:
            miss.append(m)
        else:
            got.remove(key)
    return len(man), len(man) - len(miss), miss


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--name", default="sim")
    ap.add_argument("--packets", type=int, default=12, help="packets per train")
    ap.add_argument("--minutes", type=float, default=0.0, help="repeat the train until the wav is at least this long")
    ap.add_argument("--snr", type=float, default=25.0)
    ap.add_argument("--ppm", type=float, default=-529.6, help="receiver clock offset (the BT/FM link's measured value)")
    ap.add_argument("--gap", type=float, default=2.5, help="silence between packets (s)")
    ap.add_argument("--symbol-dur", type=float, default=0.15)
    ap.add_argument("--css", default="", help="JSON CssConfig overrides for both ends")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-decode", action="store_true")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    x, man, rx, _tx = build(a)
    wav = a.out / (a.name + ".wav")
    save_wav(wav, x)
    (a.out / (a.name + ".css.json")).write_text(json.dumps(rx))
    (a.out / (a.name + ".manifest.json")).write_text(json.dumps({"fs": FS, "packets": man}, indent=1))
    print("%s: %d packets, %.0f s" % (wav, len(man), len(x) / FS))
    if a.no_decode:
        return 0
    res = decode(wav, rx)
    sent, ok, miss = compare(man, res)
    print("decoded %d/%d packets exactly (%d decoded in all, %d frame errors, %d tier-4 rescans)" % (
        ok, sent, len(res["packets"]), res["frame_errors"], res["tier4"]))
    for m in miss[:10]:
        print("  missing seq %d at %.1f s: %s" % (m["seq"], m["t0"], m["text"]))
    return 0 if ok == sent else 1


if __name__ == "__main__":
    sys.exit(main())
