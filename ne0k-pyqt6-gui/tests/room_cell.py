#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""One audio-room symbol-obstruction cell for the simple (audio) OFDM link: two OfdmLinks on in-memory loop buses
(the slot_cell.py harness), handshake clean, then a transfer with the room's bird chirps overlaid on every
transmitted burst at full clip.

    python tests/room_cell.py --mode half --band 3-4k --level 0 --out cell.json
    python tests/room_cell.py --mode oneway --synth 2500 --level -12

The room is GIT_SRC_DIR/parakeets_background.wav.  --band picks the loudest chirps whose pitch is in that kHz band
(tools/room_overlay.find_chirps), --synth uses a controlled full-scale FM burst at that Hz instead.  Each burst the
link sends (once it is up) gets the next chirp's surroundings added at --level dB (0 = the file's own full scale, so
the chirps clip) and the sum is hard clipped at +-1 like an ADC.  Obstruction is counted per burst: the share of
20 ms blocks where the room is louder than the burst itself.

Prints ``ROOM CELL PASS|FAIL|HSFAIL <mode> <band> <level> ...`` and writes the JSON.  PASS = every payload byte-exact;
FAIL = the link lost data under the overlay (the measurement); HSFAIL = no handshake, so nothing was measured.
Exit 0 when the verdict is --expect (pass | fail | any; HSFAIL never matches).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, HERE)

import numpy as np                                        # noqa: E402

import room_overlay as ro                                 # noqa: E402
import slot_cell                                          # noqa: E402

FS = 48000
BLK = int(0.02 * FS)


class RoomGate:
    """Adds the room to every burst a link transmits once it is up (the slot_cell gate interface)."""

    rules: list = []

    def __init__(self, link, source: list, level_db: float, at_frac: float, label: str):
        self.link, self.source, self.level, self.at_frac, self.spec = link, source, level_db, at_frac, label
        self.k = 0
        self.lock = threading.Lock()
        self.stats = {"bursts": 0, "blocks": 0, "obstructed": 0, "clipped": 0, "samples": 0}
        raw = link.session.play_raw
        link.session.play_raw = lambda samples: raw(self.mix(samples))

    def hits(self, cls) -> int:
        return self.stats["bursts"]

    def mix(self, samples):
        x = np.asarray(samples, np.float32)
        if not self.link.up or len(x) < BLK or not self.source:
            return samples
        with self.lock:
            layer = self.source[self.k % len(self.source)](len(x), self.at_frac * len(x) / FS)
            self.k += 1
        y = ro.overlay(x, layer, self.level)
        add = layer * 10 ** (self.level / 20.0)
        nb = len(x) // BLK
        xb = x[:nb * BLK].reshape(nb, BLK)
        ab = add[:nb * BLK].reshape(nb, BLK)
        live = np.sqrt((xb ** 2).mean(1)) > 1e-3                    # blocks with modem signal in them
        louder = np.sqrt((ab ** 2).mean(1)) > np.sqrt((xb ** 2).mean(1))
        with self.lock:
            s = self.stats
            s["bursts"] += 1
            s["blocks"] += int(live.sum())
            s["obstructed"] += int((live & louder).sum())
            s["clipped"] += int((np.abs(x + add) > 1.0).sum())
            s["samples"] += len(x)
        return y

    def report(self) -> dict:
        s = dict(self.stats)
        s["obstructed_frac"] = round(s["obstructed"] / s["blocks"], 3) if s["blocks"] else 0.0
        s["clipped_frac"] = round(s["clipped"] / s["samples"], 4) if s["samples"] else 0.0
        return s


def sources(room, a):
    """Callables (n, at_s) -> layer of n samples with the chosen chirp at_s in."""
    if a.synth:
        def one(n, at_s, hz=a.synth):
            burst = ro.synth_chirp(hz, FS)
            layer = np.zeros(n, np.float32)
            i = int(at_s * FS)
            layer[i:i + len(burst)] = burst[:max(0, n - i)]
            return layer
        return [one]
    if not a.band or a.band == "none":
        return []
    lo, hi = (float(v) * 1000 for v in a.band.rstrip("k").split("-"))
    evs = [e for e in ro.find_chirps(room, FS) if lo <= e["f_med"] < hi]
    evs.sort(key=lambda e: -e["peak"])
    if not evs:
        raise SystemExit("no chirps with pitch in %s in the room file; use --synth" % a.band)
    return [lambda n, at_s, e=e: ro.room_window(room, FS, e["t0"], at_s, n) for e in evs[:8]]


def summary(d: str) -> int:
    import csv
    import glob
    rows = []
    for f in sorted(glob.glob(os.path.join(d, "*.json")), key=os.path.getmtime):
        try:
            r = json.load(open(f))
        except Exception as e:
            rows.append(dict(cell=os.path.basename(f)[:-5], verdict="ERROR", why=str(e)))
            continue
        g = r.get("gate", {})
        dirs = r.get("dirs", {})
        rows.append(dict(cell=os.path.basename(f)[:-5], verdict=r.get("verdict", "?"), mode=r.get("mode"),
                         room=r.get("spec"), bursts=sum(v["bursts"] for v in g.values()),
                         obstructed=round(max([v["obstructed_frac"] for v in g.values()] or [0]), 3),
                         clipped=round(max([v["clipped_frac"] for v in g.values()] or [0]), 4),
                         delivered=" ".join(f"{k} {v['delivered']}/{r.get('nbytes')}" for k, v in dirs.items()),
                         retries=sum(v["retries"] for v in dirs.values()), lost=sum(v["lost_frames"] for v in dirs.values()),
                         why=r.get("why", "")))
    if rows:
        with open(os.path.join(os.path.dirname(os.path.abspath(d)), "room_summary.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print("%-26s %-6s %-8s %-18s %6s %6s %6s %-22s %4s %5s" % (
        "cell", "", "mode", "room", "bursts", "obstr", "clip", "delivered", "rtx", "lost"))
    for r in rows:
        print("%-26s %-6s %-8s %-18s %6s %6s %6s %-22s %4s %5s%s" % (
            r["cell"], r["verdict"], r.get("mode"), r.get("room"), r.get("bursts", ""), r.get("obstructed", ""),
            r.get("clipped", ""), r.get("delivered", ""), r.get("retries", ""), r.get("lost", ""),
            ("  <- " + r["why"]) if r.get("why") else ""))
    print("ROOM SUMMARY %d PASS, %d FAIL, %d HSFAIL of %d cells" % tuple(
        [sum(r["verdict"] == v for r in rows) for v in ("PASS", "FAIL", "HSFAIL")] + [len(rows)]))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--summary", metavar="DIR")
    ap.add_argument("--mode", choices=sorted(slot_cell.SENDERS))
    ap.add_argument("--backend", default="python")
    ap.add_argument("--room", default=str(ro.ROOM_DEFAULT))
    ap.add_argument("--band", default="none", help="chirp pitch band in kHz, e.g. 3-4k (none = no overlay: the control)")
    ap.add_argument("--synth", type=int, default=0, help="Hz: a controlled full-scale FM burst instead of the room")
    ap.add_argument("--level", type=float, default=0.0, help="dB re the room file's full scale; 0 = full clip")
    ap.add_argument("--at-frac", type=float, default=0.3, help="where in each burst the chirp lands (0..1)")
    ap.add_argument("--bytes", type=int, default=1000)
    ap.add_argument("--timeout", type=float, default=150.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--expect", choices=["pass", "fail", "any"], default="any")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.summary:
        return summary(a.summary)
    if not a.mode:
        ap.error("--mode is required")
    room = np.zeros(0, np.float32)
    if not a.synth and a.band != "none":
        room, fs = ro.load_mono(__import__("pathlib").Path(a.room))
        room = ro.resample(room, fs, FS)
    src = sources(room, a)
    label = ("synth%dHz" % a.synth if a.synth else "band%s" % a.band if src else "quiet") + "@%+gdB" % a.level

    def attach(link, spec, seed):
        return RoomGate(link, src, a.level, a.at_frac, label)

    r = slot_cell.run(a.mode, label, a.bytes, a.timeout, a.seed, bus=f"rc{os.getpid()}", backend=a.backend, attach=attach)
    r["verdict"] = "HSFAIL" if "hs_s" not in r else "PASS" if r["ok"] else "FAIL"
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        json.dump(r, open(a.out, "w"), indent=1)
    g = {k: v for k, v in r.get("gate", {}).items()}
    print(f"ROOM CELL {r['verdict']} {a.mode}{'/' + a.backend if a.backend != 'python' else ''} {label}  hs {r.get('hs_s')} s  "
          f"xfer {r.get('xfer_s')} s  room {g}" + (f"  <- {r['why']}" if r["why"] else ""))
    if r["verdict"] == "HSFAIL":
        return 1
    return 0 if a.expect == "any" or r["verdict"].lower() == a.expect else 1


if __name__ == "__main__":
    sys.exit(main())
