#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Replay real recorded RX audio through the GUI's live CSS receiver (css_longrx.CssLongRx: the continuous multi-tier
matched-filter scanners, every symbol length) offline, in parallel, under one or more decoder settings, and compare
what each decodes.

The audiotestserver idea applied to the GUI: real recordings (laptop diag sessions, group-test per-node rx.wav,
CAPTURE grabs) are the yardstick for receiver changes, not synthetic noise.

Corpus: a directory tree; each recording is ``<name>.wav`` (mono 16-bit) with its CSS settings beside it as
``<name>.css.json`` (CssConfig fields) -- or a diag session folder (rx_*.wav + settings_*.json snapshots written at
every modem start; segments follow the snapshots, CSS segments only).

Units: a unit is a whole recording segment (one settings snapshot's stretch of a diag session), fed in 100 ms blocks
exactly as the RX thread feeds the live receiver.  Nothing cuts it by level first: a level cut is the gate that
hid 3-5 dB bursts from the laptops' receiver (2026-11-18), and a replay tool must not repeat it.  Units are
independent, so they spread over a process pool.

    corpus_replay.py CORPUS --variant base='{}' --variant x='{"mf_lost_syms": 4}' [-j N] [--training 16] [--json out.json]

Variants are decode_longsym_mf cfg overrides.  --training N rewrites the frame geometry's training run-in (the
release bundles send 16 symbols; this checkout's encoder 13).  Prints per-variant totals (packets decoded, frames,
FRAME_ERRORs, tier 4 re-scans) and every unit where the variants disagree.  Exit 1 if any unit decodes under the
first variant but not under another (a regression).
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import dataclasses
import json
import os
import re
import sys
import wave
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GUI = HERE.parent
sys.path.insert(0, str(GUI))

FS_DEFAULT = 48000


def _load_wav(p: Path) -> tuple[np.ndarray, int]:
    with wave.open(str(p)) as w:
        fs, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, {2: np.int16, 4: np.int32}[sw]).astype(np.float32)
    x = x.reshape(-1, ch)[:, 0] / (32768.0 if sw == 2 else 2.0 ** 31)
    return x, fs


def _css_fields() -> set[str]:
    from modemgui.engine.modemcfg import CssConfig
    return {f.name for f in dataclasses.fields(CssConfig)}


# -- corpus discovery -----------------------------------------------------------------------------------------

def discover(root: Path) -> list[dict]:
    """Recordings with their CSS settings: [{wav, css, start, end}] (sample ranges into the wav)."""
    recs = []
    for wavp in sorted(root.rglob("*.wav")):
        side = wavp.with_suffix(".css.json")
        if side.exists():
            recs.append({"wav": str(wavp), "css": json.loads(side.read_text()), "start": 0, "end": None})
            continue
        member = wavp.parent.parent / "settings.json"       # group test member: <member>/audio/rx.wav
        if wavp.name == "rx.wav" and wavp.parent.name == "audio" and member.exists():
            try:
                d = json.loads(member.read_text())
            except Exception:
                continue
            g = d.get("general", {})
            if g.get("modem") == "css" and d.get("css"):
                css = dict(d["css"])
                css.setdefault("node_id", g.get("node_id", 1))
                recs.append({"wav": str(wavp), "css": css, "start": 0, "end": None})
            continue
        stamp = wavp.stem.split("_", 1)[-1]
        evdb = wavp.parent / f"events_{stamp}.sqlite"
        base = next((p / "base.css.json" for p in wavp.parents if (p / "base.css.json").exists()), None)
        if evdb.exists() and base is not None and not list(wavp.parent.glob("settings_*.json")):
            recs += _segments_from_eventdb(wavp, evdb, json.loads(base.read_text()))
            continue
        snaps = sorted(wavp.parent.glob("settings_*.json"))
        segs = []
        for s in snaps:
            try:
                d = json.loads(s.read_text())
            except Exception:
                continue
            if d.get("rx_wav") != wavp.name:
                continue
            st = d.get("settings", {})
            mode = str(st.get("general", {}).get("modem", ""))
            segs.append((int(d.get("rx_wav_index", 0)), mode, st.get("css", {})))
        segs.sort(key=lambda t: t[0])
        for i, (a, mode, css) in enumerate(segs):
            b = segs[i + 1][0] if i + 1 < len(segs) else None
            if "css" in mode and css:
                recs.append({"wav": str(wavp), "css": css, "start": a, "end": b})
    return recs


def _segments_from_eventdb(wavp: Path, evdb: Path, base_css: dict) -> list[dict]:
    """Sessions recorded before settings_*.json snapshots: the event db logs every line with its RX sample index;
    each 'css dsp backend: ... symbol_dur=Xs' line opens a CSS segment (to the next such line, an OFDM start or a
    power-off).  Settings the log does not carry come from a base.css.json in a parent folder."""
    import sqlite3
    try:
        db = sqlite3.connect(f"file:{evdb}?mode=ro", uri=True)
        start = int(dict(db.execute("select key, value from meta")).get("wav_rx_start", 0))
        rows = db.execute("select rx_index, line from log where line like '%css dsp backend:%' "
                          "or line like '%modem powered off%' or line like '%ofdm%started%' order by id").fetchall()
        db.close()
    except Exception:
        return []
    marks = []
    for idx, line in rows:
        m = re.search(r"symbol_dur=([\d.]+)s", line)
        sd = float(m.group(1)) if m and "css dsp backend" in line else None
        if sd is not None and marks and marks[-1][1] == sd:
            continue                    # logged once per decoder / restart with the same settings: one segment
        marks.append((int(idx) - start, sd))
    out = []
    for i, (a, sd) in enumerate(marks):
        if sd is None:
            continue
        b = next((m[0] for m in marks[i + 1:] if m[0] > a), None)
        out.append({"wav": str(wavp), "css": dict(base_css, symbol_dur=sd), "start": max(0, a), "end": b})
    return out


def units_of(rec: dict) -> list[dict]:
    """The whole segment, no level cut (see the module docstring)."""
    x, fs = _load_wav(Path(rec["wav"]))
    a, b = rec["start"], rec["end"] if rec["end"] is not None else len(x)
    if b - a < fs:
        return []
    return [{"wav": rec["wav"], "css": rec["css"], "a": a, "b": b, "burst_s": (b - a) / fs, "t": a / fs}]


# -- worker -----------------------------------------------------------------------------------------------------

_W: dict = {}


def _worker_init():
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    from modemgui.engine import css_link as cl
    cl.set_backend("c")
    import css_pll_c
    css_pll_c.load(False)
    _W["cl"] = cl
    _W["cm"] = cl._imports()[1]
    _W["fields"] = _css_fields()


def _geometry(cl, cfg, short: bool, training: int | None) -> str:
    p = cl._info(cfg, short=short)
    if training is None:
        return p
    d = json.loads(Path(p).read_text())
    d["training_symbols"] = int(training)
    q = Path(p).with_name(Path(p).stem + f"_t{training}.json")
    q.write_text(json.dumps(d))
    return str(q)


def decode_unit(unit: dict, variants: dict[str, dict], training: int | None = None) -> dict:
    import threading
    import css_decoder
    from modemgui.engine.modemcfg import CssConfig
    from modemgui.engine.css_longrx import CssLongRx
    from modemgui.engine.events import Decoded
    cl, cm = _W["cl"], _W["cm"]
    css = {k: v for k, v in unit["css"].items() if k in _W["fields"]}
    x, fs = _load_wav(Path(unit["wav"]))
    x = x[unit["a"]:unit["b"]]

    def run(cfg, dec):
        out, logs = [], []
        rx = CssLongRx(cfg, _geometry(cl, cfg, False, training),
                       _geometry(cl, cfg, True, training) if cl.short_cfg(cfg) is not None else None,
                       node_id=cfg.node_id, hear_own=False, log=logs.append, emit=out.append,
                       emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                       decoder_mod=lambda: css_decoder, work=cl._work, dec=dict(dec), stop_event=threading.Event())
        blk = int(0.1 * fs)
        for i in range(0, len(x), blk):
            rx.feed(x[i:i + blk], False)
        rx.feed(np.zeros(3 * fs, np.float32), False)
        rx.stop(drain=True)
        return {"packets": [(d.type_name, d.src, d.seq, d.frames, d.text[:40], bool(d.ok)) for d in out],
                "frame_errors": sum("MF_FRAME_ERROR" in l for l in logs),
                "tier4": rx.tier4_runs, "transmissions": rx.bursts}

    names = list(variants)
    res = {}
    if "crc_bytes" in css:
        cfg = CssConfig(**css)
    else:                       # older recordings: CRC-32 then, CRC-16 now -- keep whichever the baseline decodes
        best = None
        for crc in (2, 4):
            c = CssConfig(**dict(css, crc_bytes=crc))
            r = run(c, variants[names[0]])
            if best is None or len(r["packets"]) > len(best[1]["packets"]):
                best = (c, r)
        cfg, res[names[0]] = best
    for name in names:
        if name not in res:
            res[name] = run(cfg, variants[name])
    return {"unit": {k: unit[k] for k in ("wav", "a", "b", "t", "burst_s")}, "crc_bytes": cfg.crc_bytes, "res": res}


# -- main -------------------------------------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("corpus", type=Path)
    ap.add_argument("--variant", action="append", default=[],
                    help="name=JSON decode_longsym_mf overrides; the first is the baseline (default: base={})")
    # half the logical CPUs: one worker per physical core on a hyperthreaded host; more stalls the machine
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--training", type=int, default=None,
                    help="training_symbols of the recorded sender (release bundles: 16)")
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    variants = {}
    for v in a.variant or ["base={}"]:
        k, _, j = v.partition("=")
        variants[k] = json.loads(j or "{}")
    recs = discover(a.corpus)
    units = [u for r in recs for u in units_of(r)]
    print(f"{len(recs)} recordings, {len(units)} units, {len(variants)} variants, {a.jobs} jobs", flush=True)
    results = []
    with cf.ProcessPoolExecutor(a.jobs, initializer=_worker_init) as ex:
        futs = [ex.submit(decode_unit, u, variants, a.training) for u in units]
        for i, f in enumerate(cf.as_completed(futs), 1):
            try:
                results.append(f.result())
            except Exception as e:
                results.append({"error": f"{type(e).__name__}: {e}"})
            if i % 25 == 0 or i == len(futs):
                print(f"  {i}/{len(futs)} units", flush=True)
    names = list(variants)
    tot = {n: {"packets": 0, "ok": 0, "frames": 0, "frame_errors": 0, "tier4": 0} for n in names}
    regress, diffs, errors = [], [], 0
    for r in results:
        if "error" in r:
            errors += 1; continue
        for n in names:
            v = r["res"][n]
            tot[n]["packets"] += len(v["packets"])
            tot[n]["frames"] += sum(p[3] for p in v["packets"])
            tot[n]["ok"] += sum(1 for p in v["packets"] if p[5])
            tot[n]["frame_errors"] += v["frame_errors"]
            tot[n]["tier4"] += v["tier4"]
        keys = {n: {tuple(p[:3]) for p in r["res"][n]["packets"]} for n in names}
        if any(keys[n] != keys[names[0]] for n in names[1:]):
            u = r["unit"]
            line = (f"{Path(u['wav']).parent.name}/{Path(u['wav']).name} t={u['t']:.1f}s burst={u['burst_s']:.0f}s: "
                    + "  ".join(f"{n}={len(r['res'][n]['packets'])}pk/{r['res'][n]['frame_errors']}fe"
                                f"/{r['res'][n]['tier4']}t4" for n in names))
            diffs.append(line)
            if any(keys[names[0]] - keys[n] for n in names[1:]):
                regress.append(line)
    print(f"\nunits: {len(results)}  errors: {errors}")
    for n in names:
        print(f"  {n:>8}: " + "  ".join(f"{k}={v}" for k, v in tot[n].items()))
    print(f"\nunits that differ: {len(diffs)}")
    for l in diffs:
        print("  " + l)
    print(f"\nregressions (decoded by {names[0]} only): {len(regress)}")
    for l in regress:
        print("  " + l)
    if a.json:
        a.json.write_text(json.dumps({"variants": variants, "totals": tot, "results": results}, indent=1, default=str))
    return 1 if regress else 0


if __name__ == "__main__":
    sys.exit(main())
