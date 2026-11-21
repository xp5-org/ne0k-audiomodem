#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Audio-room impulse test: overlay a loud real-room background (parakeets_background.wav, bird chirps at full
scale) onto a recorded modem signal and count what the receiver loses, by chirp pitch.

    room_overlay.py RECORDING.wav --css settings.json [--room GIT_SRC_DIR/parakeets_background.wav]
                    [--levels 0,-6,-12,-20] [--bands 0.3-1,1-2,2-3,3-4,4-6,6-12] [--per-band 3]
                    [--synth 1000,2000,3000,4500,6000] [--at 5] [-j 8] [--out DIR] [--json out.json]
    room_overlay.py --selftest

Method
  * The room file is scanned for chirps (a spectrogram: frames whose peak bin stands well above the rest of the
    band; contiguous frames make one event with a start time, a median pitch and a sample peak).  Events are
    grouped by pitch band and the loudest --per-band of each band are used, so every cell hits the receiver with a
    known pitch.  --synth adds controlled bursts (a 120 ms FM tone at each frequency, full scale) for the pitches the
    recording of the room happens not to contain.
  * Each cell takes the stretch of the room file around one chirp, placed so the chirp lands --at seconds into the
    recording, scales it by the level (dB re the room file's own full scale; 0 = full clip, the file already peaks at
    +-32767), adds it to the recording and HARD CLIPS the sum at +-1.0 like an ADC would.
  * Every overlaid recording (and the untouched one, cell "clean") is replayed through the live CSS receiver exactly
    as corpus_replay.py does (tools/corpus_replay.decode_unit: 100 ms blocks, the continuous multi-tier matched
    filter, no level gate) and the table shows packets, frames and FRAME_ERRORs against the clean decode.

"Symbol loss" is read from frames: a frame the clean recording decodes and the overlaid one does not is lost,
and MF_FRAME_ERROR lines count frames the receiver found but could not decode.  The CSS frame geometry tells how
many symbols a frame holds if you need the per-symbol figure.  Output: a table by pitch band x level, plus
DIR/<cell>.wav so any cell can be listened to or replayed under another decoder variant.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import json
import math
import os
import shutil
import sys
import wave
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

ROOM_DEFAULT = HERE.parents[2] / "parakeets_background.wav"          # GIT_SRC_DIR/parakeets_background.wav
BANDS_DEFAULT = "0.3-1,1-2,2-3,3-4,4-6,6-12"


# -- audio io ---------------------------------------------------------------------------------------------------

def load_mono(p: Path) -> tuple[np.ndarray, int]:
    with wave.open(str(p)) as w:
        fs, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, {2: np.int16, 4: np.int32}[sw]).astype(np.float32)
    return x.reshape(-1, ch)[:, 0] / (32768.0 if sw == 2 else 2.0 ** 31), fs


def save_mono(p: Path, x: np.ndarray, fs: int) -> None:
    with wave.open(str(p), "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(fs)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())


def resample(x: np.ndarray, fs_in: int, fs_out: int) -> np.ndarray:
    if fs_in == fs_out:
        return x
    from scipy.signal import resample_poly
    g = math.gcd(fs_in, fs_out)
    return resample_poly(x, fs_out // g, fs_in // g).astype(np.float32)


# -- chirp finder -----------------------------------------------------------------------------------------------

def find_chirps(x: np.ndarray, fs: int, fmin: float = 300.0, fmax: float = 12000.0, nperseg: int = 1024,
                tonality_db: float = 12.0, above_floor_db: float = 15.0, gap_s: float = 0.04,
                min_s: float = 0.03) -> list[dict]:
    """Tonal events: [{t0, t1, f_med, f_lo, f_hi, peak}] (peak = sample peak of the event, 0..1)."""
    from scipy.signal import spectrogram
    fmax = min(fmax, fs / 2 - 200)
    hop = nperseg // 2
    chunk = (int(20 * fs) // hop) * hop
    f_all = np.fft.rfftfreq(nperseg, 1 / fs)
    sel = (f_all >= fmin) & (f_all <= fmax)
    f_sel = f_all[sel]
    t_frames, f_peak, ton, lvl = [], [], [], []
    for a in range(0, len(x), chunk):
        seg = x[a:a + chunk + nperseg]
        if len(seg) < nperseg:
            break
        _, t, S = spectrogram(seg, fs, nperseg=nperseg, noverlap=nperseg - hop, scaling="spectrum", mode="psd")
        P = 10 * np.log10(S[sel] + 1e-20)
        k = P.argmax(axis=0)
        pk = P[k, np.arange(P.shape[1])]
        t_frames.append(t + a / fs)
        f_peak.append(f_sel[k])
        ton.append(pk - np.median(P, axis=0))
        lvl.append(pk)
    if not t_frames:
        return []
    t, fpk, ton, lvl = (np.concatenate(v) for v in (t_frames, f_peak, ton, lvl))
    floor = np.median(lvl)
    hit = (ton >= tonality_db) & (lvl >= floor + above_floor_db)
    events, cur = [], None
    for i in np.flatnonzero(hit):
        if cur is not None and t[i] - cur["last"] <= gap_s:
            cur["idx"].append(i); cur["last"] = t[i]
        else:
            if cur is not None:
                events.append(cur)
            cur = {"idx": [i], "last": t[i]}
    if cur is not None:
        events.append(cur)
    out = []
    for e in events:
        idx = e["idx"]
        t0, t1 = t[idx[0]] - nperseg / 2 / fs, t[idx[-1]] + nperseg / 2 / fs
        if t1 - t0 < min_s:
            continue
        f = fpk[idx]
        a, b = max(0, int(t0 * fs)), min(len(x), int(t1 * fs))
        out.append({"t0": float(t0), "t1": float(t1), "f_med": float(np.median(f)), "f_lo": float(f.min()),
                    "f_hi": float(f.max()), "peak": float(np.abs(x[a:b]).max()) if b > a else 0.0})
    return out


def parse_bands(s: str) -> list[tuple[float, float]]:
    out = []
    for t in s.split(","):
        lo, hi = t.split("-")
        out.append((float(lo) * 1000, float(hi) * 1000))
    return out


def pick_by_band(events: list[dict], bands: list[tuple[float, float]], per_band: int) -> dict[str, list[dict]]:
    got = {}
    for lo, hi in bands:
        inb = [e for e in events if lo <= e["f_med"] < hi]
        inb.sort(key=lambda e: -e["peak"])
        got["%g-%gk" % (lo / 1000, hi / 1000)] = inb[:per_band]
    return got


# -- overlay ----------------------------------------------------------------------------------------------------

def synth_chirp(freq: float, fs: int, dur: float = 0.12, sweep: float = 0.1) -> np.ndarray:
    """A bird-like FM tone burst: freq*(1-sweep) -> freq*(1+sweep), raised-cosine edges, full scale."""
    n = int(dur * fs)
    t = np.arange(n) / fs
    f = freq * (1 - sweep + 2 * sweep * t / dur)
    y = np.sin(2 * np.pi * np.cumsum(f) / fs)
    env = np.ones(n)
    r = max(1, int(0.01 * fs))
    env[:r] = 0.5 - 0.5 * np.cos(np.pi * np.arange(r) / r)
    env[-r:] = env[:r][::-1]
    return (y * env).astype(np.float32)


def room_window(room: np.ndarray, fs: int, t_chirp: float, at_s: float, n: int) -> np.ndarray:
    """n samples of the room file, starting so the chirp at t_chirp lands at_s seconds in (zero padded at the edges)."""
    s = int(round((t_chirp - at_s) * fs))
    out = np.zeros(n, np.float32)
    a, b = max(0, s), min(len(room), s + n)
    if b > a:
        out[a - s:b - s] = room[a:b]
    return out


def overlay(rec: np.ndarray, layer: np.ndarray, level_db: float) -> np.ndarray:
    """rec + layer at level_db (0 = the layer's own full scale), hard clipped at +-1 like an ADC."""
    return np.clip(rec + layer * 10 ** (level_db / 20.0), -1.0, 1.0).astype(np.float32)


def build_cells(rec, fs, room, room_fs, picks, synth_hz, levels, ats):
    """ats: seconds into the recording where each chirp lands; one cell per chirp x level x at (a single-packet
    recording is only hit when a chirp lines up with the packet, so several offsets give a hit rate)."""
    if not isinstance(ats, (list, tuple)):
        ats = [ats]
    cells = [{"id": "clean", "band": "-", "level_db": None, "pitch": None, "audio": rec}]
    n = len(rec)
    for at_s in ats:
        for band, evs in picks.items():
            for j, e in enumerate(evs):
                layer = room_window(room, fs, e["t0"], at_s, n)
                for lv in levels:
                    cells.append({"id": "room-%s-%d-%+gdB-at%g" % (band, j, lv, at_s), "band": band, "level_db": lv,
                                  "pitch": round(e["f_med"]), "at": at_s, "audio": overlay(rec, layer, lv)})
        for hz in synth_hz:
            burst = synth_chirp(hz, fs)
            layer = np.zeros(n, np.float32)
            a = int(at_s * fs)
            layer[a:a + len(burst)] = burst[:max(0, n - a)]
            for lv in levels:
                cells.append({"id": "synth-%dHz-%+gdB-at%g" % (hz, lv, at_s), "band": "synth-%d" % hz, "level_db": lv,
                              "pitch": hz, "at": at_s, "audio": overlay(rec, layer, lv)})
    return cells


# -- replay -----------------------------------------------------------------------------------------------------

def replay(cells: list[dict], css: dict, outdir: Path, jobs: int) -> None:
    import corpus_replay as cr
    outdir.mkdir(parents=True, exist_ok=True)
    units = []
    for c in cells:
        p = outdir / (c["id"] + ".wav")
        save_mono(p, c["audio"], c["fs"])
        (outdir / (c["id"] + ".css.json")).write_text(json.dumps(css))
        for u in cr.units_of({"wav": str(p), "css": css, "start": 0, "end": None}):
            u["cell"] = c["id"]
            units.append(u)
    res = {}
    with cf.ProcessPoolExecutor(jobs, initializer=cr._worker_init) as ex:
        futs = {ex.submit(cr.decode_unit, u, {"base": {}}): u["cell"] for u in units}
        for i, f in enumerate(cf.as_completed(futs), 1):
            try:
                res[futs[f]] = f.result()["res"]["base"]
            except Exception as e:
                res[futs[f]] = {"error": "%s: %s" % (type(e).__name__, e)}
            print("  %d/%d cells" % (i, len(futs)), flush=True)
    for c in cells:
        r = res.get(c["id"], {"error": "no result"})
        c["res"] = r
        if "error" not in r:
            c["packets"] = len(r["packets"])
            c["ok"] = sum(1 for p in r["packets"] if p[5])
            c["frames"] = sum(p[3] for p in r["packets"])
            c["frame_errors"] = r["frame_errors"]


def aggregate(cells: list[dict]) -> dict:
    """{(band, level): {"n", "lost_pct", "fe"}}: mean share of the clean frames lost over every chirp x offset."""
    base = next(c for c in cells if c["id"] == "clean")
    agg: dict = {}
    for c in cells[1:]:
        if "frames" not in c or not base.get("frames"):
            continue
        a = agg.setdefault((c["band"], c["level_db"]), {"n": 0, "lost": 0.0, "fe": 0})
        a["n"] += 1
        a["lost"] += 100.0 * max(0, base["frames"] - c["frames"]) / base["frames"]
        a["fe"] += c["frame_errors"]
    return {k: {"n": v["n"], "lost_pct": v["lost"] / v["n"], "fe": v["fe"]} for k, v in agg.items()}


def report(cells: list[dict]) -> str:
    base = next(c for c in cells if c["id"] == "clean")
    if "frames" not in base:
        return "clean recording failed to replay: %s" % base["res"].get("error")
    lines = ["clean: %d packets (%d ok), %d frames, %d frame errors" %
             (base["packets"], base["ok"], base["frames"], base["frame_errors"]), "",
             "%-34s %6s %8s %5s %7s %7s %7s" % ("cell", "pitch", "level", "pkts", "frames", "lost", "FRM_ERR")]
    for c in cells[1:]:
        if "frames" not in c:
            lines.append("%-34s %s" % (c["id"], c["res"].get("error")))
            continue
        lost = max(0, base["frames"] - c["frames"])
        lines.append("%-34s %6s %+7.0fdB %5d %7d %6.0f%% %7d" % (
            c["id"], c["pitch"], c["level_db"], c["packets"], c["frames"],
            100.0 * lost / base["frames"] if base["frames"] else 0.0, c["frame_errors"]))
    agg = aggregate(cells)
    lines += ["", "obstruction by pitch band x level (mean over every chirp x offset):",
              "%-14s %8s %5s %9s %7s" % ("band", "level", "n", "lost", "FRM_ERR")]
    for (band, lv), v in sorted(agg.items(), key=lambda kv: (kv[0][0], -kv[0][1])):
        lines.append("%-14s %+7.0fdB %5d %8.0f%% %7d" % (band, lv, v["n"], v["lost_pct"], v["fe"]))
    return "\n".join(lines)


# -- selftest ---------------------------------------------------------------------------------------------------

def _selftest() -> None:
    fs = 48000
    rng = np.random.default_rng(3)
    room = (0.01 * rng.standard_normal(fs * 12)).astype(np.float32)
    truth = [(2.0, 2000.0), (5.0, 4000.0), (8.0, 6000.0)]
    for t0, hz in truth:                                               # three chirps, 0.12 s each, full scale
        b = synth_chirp(hz, fs)
        room[int(t0 * fs):int(t0 * fs) + len(b)] += b
    ev = find_chirps(room, fs)
    assert len(ev) == 3, ev
    for e, (t0, hz) in zip(sorted(ev, key=lambda e: e["t0"]), truth):
        assert abs(e["t0"] - t0) < 0.08 and abs(e["f_med"] - hz) / hz < 0.08, (e, t0, hz)
        assert e["peak"] > 0.8
    picks = pick_by_band(ev, parse_bands(BANDS_DEFAULT), 3)
    assert [len(v) for k, v in picks.items()] == [0, 0, 1, 0, 1, 1], {k: len(v) for k, v in picks.items()}
    # window: the 4 kHz chirp at 5 s lands 1 s into a 6 s recording; padded at the front when the file starts too late
    w = room_window(room, fs, 5.0, 1.0, 6 * fs)
    assert np.abs(w[int(1.0 * fs):int(1.12 * fs)]).max() > 0.8 and np.abs(w[:int(0.9 * fs)]).max() < 0.1
    w = room_window(room, fs, 0.2, 1.0, 2 * fs)
    assert np.all(w[:int(0.8 * fs)] == 0)
    # overlay: hard clip at +-1, level scales the layer, -6 dB is about half
    rec = np.full(100, 0.7, np.float32)
    lay = np.full(100, 0.4, np.float32)
    assert overlay(rec, lay, 0.0).max() == 1.0 and abs(overlay(rec, lay, -6.0)[0] - (0.7 + 0.4 * 0.5012)) < 1e-4
    assert abs(overlay(-rec, -lay, 0.0)).max() == 1.0
    # resample keeps pitch
    y = resample(np.sin(2 * np.pi * 1000 * np.arange(fs) / fs).astype(np.float32), fs, 16000)
    assert len(y) == 16000 and abs(np.argmax(np.abs(np.fft.rfft(y))) - 1000) <= 1
    # cells: clean + room cells x levels + synth cells x levels
    cells = build_cells(np.zeros(6 * fs, np.float32), fs, room, fs, picks, [1000, 3000], [0, -12], [1.0, 3.0])
    assert len(cells) == 1 + 2 * (3 * 2 + 2 * 2) and cells[0]["id"] == "clean" and len({c["id"] for c in cells}) == len(cells)
    assert max(np.abs(c["audio"]).max() for c in cells) <= 1.0
    # the report reads a baseline
    for c in cells:
        c.update({"fs": fs, "res": {}, "packets": 4, "ok": 4, "frames": 40, "frame_errors": 0})
    cells[1]["frames"] = 30
    assert "25%" in report(cells)
    ag = aggregate(cells)
    assert abs(ag[(cells[1]["band"], cells[1]["level_db"])]["lost_pct"] - 12.5) < 1e-9      # 25 % and 0 % over two offsets
    print("room_overlay selftest OK")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", type=Path, nargs="?")
    ap.add_argument("--css", type=Path, help="CssConfig fields (settings.json css section, or a *.css.json)")
    ap.add_argument("--room", type=Path, default=ROOM_DEFAULT)
    ap.add_argument("--levels", default="0,-6,-12,-20", help="dB re the room file's full scale; 0 = full clip")
    ap.add_argument("--bands", default=BANDS_DEFAULT, help="chirp pitch bands in kHz")
    ap.add_argument("--per-band", type=int, default=3)
    ap.add_argument("--synth", default="", help="Hz list: controlled full-scale FM bursts instead of / besides the room")
    ap.add_argument("--at", default="5", help="seconds into the recording where the chirp lands (a list: one cell each)")
    ap.add_argument("--max-lost", default="", help="LEVEL:PCT[,LEVEL:PCT]: exit 1 if the mean frames lost at that level (all bands) exceeds PCT")
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 4))
    ap.add_argument("--out", type=Path, default=Path("room_overlay_out"))
    ap.add_argument("--json", type=Path)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        _selftest()
        return 0
    if not a.recording or not a.css:
        ap.error("RECORDING and --css are required")
    css = json.loads(a.css.read_text())
    css = css.get("css", css)
    rec, fs = load_mono(a.recording)
    room, room_fs = load_mono(a.room)
    room = resample(room, room_fs, fs)
    levels = [float(v) for v in a.levels.split(",")]
    synth = [int(float(v)) for v in a.synth.split(",") if v.strip()]
    events = find_chirps(room, fs)
    picks = pick_by_band(events, parse_bands(a.bands), a.per_band)
    print("room file: %.0f s, %d chirps found; per band: %s" % (
        len(room) / fs, len(events), ", ".join("%s=%d" % (k, len(v)) for k, v in picks.items())), flush=True)
    cells = build_cells(rec, fs, room, fs, picks, synth, levels, [float(v) for v in a.at.split(",")])
    for c in cells:
        c["fs"] = fs
    replay(cells, css, a.out, a.jobs)
    print("\n" + report(cells))
    if a.json:
        a.json.write_text(json.dumps([{k: v for k, v in c.items() if k != "audio"} for c in cells], indent=1, default=str))
    base = cells[0]
    if not base.get("frames"):
        print("ROOM CSS FAIL: the clean recording decodes no frame, so nothing can be measured")
        return 1
    bad = []
    for spec in [t for t in a.max_lost.split(",") if t]:
        lv, _, pct = spec.partition(":")
        pool = [v for (b, l), v in aggregate(cells).items() if abs(l - float(lv)) < 1e-9]
        if pool:
            mean = sum(v["lost_pct"] * v["n"] for v in pool) / sum(v["n"] for v in pool)
            if mean > float(pct):
                bad.append("%.0f%% of frames lost at %s dB (limit %s%%)" % (mean, lv, pct))
    print("ROOM CSS %s" % ("FAIL: " + "; ".join(bad) if bad else "OK"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
