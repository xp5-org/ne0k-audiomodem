"""VOCODER-7b: check the reference codec ne0kvoc.py against the golden vectors of list 7a.

usage: ne0kvoc_check.py GOLDEN_DIR CODEBOOK OUTDIR
Checks, one PASS or FAIL line each:
  C1  ne0kvoc.py imports numpy and the standard library only
  C2  encoding each golden input in each mode gives the golden .n0k bit exact; the golden encode used the scipy
      research analysis, so this proves the numpy-only analysis gives the same bits
  C3  decoding each golden .n0k gives the golden .f32 samples exactly
  C4  STOI of every decode is at or above the 7a score less 0.002, and the TV show clip meets each mode's floor
      unless the golden set came from a quick run
  C5  a lost superframe: the output keeps its length; with repeat_fade the lost groups fall 3 dB each, with
      silence the middle of the lost span is zero
  C6  five junk bytes before a superframe are skipped and the decode matches the clean one
  C7  the command line enc and dec round trip a golden input to the same bytes and samples
"""
import ast
import json
import os
import subprocess
import sys

import numpy as np
from pystoi import stoi

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ne0kvoc as N

STDLIB_OK = {"os", "struct", "sys", "wave", "zlib", "numpy"}
fails = []


def result(tag, ok, text):
    print("%s %s %s" % (tag, "PASS" if ok else "FAIL", text), flush=True)
    if not ok:
        fails.append(tag)


def stoi_best(x, y):
    n = min(len(x), len(y)) - 321
    best = 0.0
    for d in range(-320, 321, 40):
        xs, ys = (x[d:d + n], y[:n]) if d >= 0 else (x[:n], y[-d:-d + n])
        best = max(best, stoi(xs, ys, N.FS, extended=False))
    return best


def group_diff(a, b, cb, mode):
    _, sa, _ = N.unpack(a, cb)
    _, sb, _ = N.unpack(b, cb)
    ga = [g for s in sa for g in s]
    gb = [g for s in sb for g in s]
    return sum(1 for x, y in zip(ga, gb) if x != y) + abs(len(ga) - len(gb)), max(len(ga), len(gb))


def run(gdir, cbpath, out):
    os.makedirs(out, exist_ok=True)
    cb = N.Codebook(cbpath)
    scores = json.load(open(os.path.join(gdir, "scores.json")))
    clips = [c for c in ("tv_show", "radio") if c in scores]

    tree = ast.parse(open(os.path.join(HERE, "ne0kvoc.py")).read())
    mods = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            mods.add((node.module or "").split(".")[0])
    result("C1", mods <= STDLIB_OK, "imports %s" % " ".join(sorted(mods)))

    ok2, ok3, ok4, notes2, notes4 = True, True, True, [], []
    for clip in clips:
        x = N.read_wav(os.path.join(gdir, "%s_in.wav" % clip))
        xp = N.pad_input(x)
        for mode in N.MODES:
            gold = open(os.path.join(gdir, "%s_%s.n0k" % (clip, mode)), "rb").read()
            mine = N.encode(x, mode, cb)
            if mine != gold:
                ok2 = False
                d, n = group_diff(mine, gold, cb, mode)
                notes2.append("%s/%s %d of %d groups differ" % (clip, mode, d, n))
            ref = np.fromfile(os.path.join(gdir, "%s_%s.f32" % (clip, mode)), "<f4")
            y, m, skipped = N.decode(gold, cb)
            y32 = y.astype("<f4")
            if m != mode or skipped or len(y32) != len(ref) or not np.array_equal(y32, ref):
                ok3 = False
                print("   %s/%s decode differs: mode %s skipped %d max %.3g" % (
                    clip, mode, m, skipped, float(np.max(np.abs(y32[:len(ref)] - ref[:len(y32)]))) if len(ref) else -1))
            s = stoi_best(xp[:len(y) + 200], y)
            want = scores[clip][mode]["stoi"] - 0.002
            floor = scores["floors"][mode] if clip == "tv_show" and not scores.get("quick") else 0.0
            notes4.append("%s/%s %.3f" % (clip, mode, s))
            if s < want or s < floor:
                ok4 = False
                notes4[-1] += " under %.3f" % max(want, floor)
    result("C2", ok2, "encode bit exact for %d clips x %d modes%s" % (len(clips), len(N.MODES),
                                                                       ": " + "; ".join(notes2) if notes2 else ""))
    result("C3", ok3, "decode matches the golden samples")
    result("C4", ok4, "STOI " + ", ".join(notes4))

    gold = open(os.path.join(gdir, "tv_show_700b.n0k"), "rb").read()
    mode, sfs, _ = N.unpack(gold, cb)
    lost_at = 3
    clean = N.decode_superframes(sfs, mode, cb)
    holed = [None if i == lost_at else s for i, s in enumerate(sfs)]
    fade = N.decode_superframes(holed, mode, cb, "repeat_fade")
    quiet = N.decode_superframes(holed, mode, cb, "silence")
    span = N.FRAMES_PER_SUPER * N.HOP
    s0 = lost_at * span
    grp = N.GROUP * N.HOP
    rms = [float(np.sqrt(np.mean(fade[s0 + k * grp + grp // 4:s0 + (k + 1) * grp - grp // 4] ** 2))) for k in range(1, N.SUPER)]
    falling = all(b < a for a, b in zip(rms, rms[1:]))
    mid = quiet[s0 + grp:s0 + span - grp]
    ok5 = len(fade) == len(clean) == len(quiet) and falling and float(np.max(np.abs(mid))) == 0.0
    result("C5", ok5, "lost superframe %d: length %d, repeat_fade group RMS %s, silence peak %.3g" % (
        lost_at, len(fade), " ".join("%.4f" % r for r in rms), float(np.max(np.abs(mid)))))

    sf_len = 1 + cb.payload_bytes(mode)
    junk = gold[:2 * sf_len] + bytes([0, 1, 2, 3, 4]) + gold[2 * sf_len:]
    yj, mj, skipped = N.decode(junk, cb)
    yc, _, _ = N.decode(gold, cb)
    result("C6", skipped == 5 and np.array_equal(yj, yc), "junk bytes skipped %d, decode equal %s" % (
        skipped, np.array_equal(yj, yc)))

    wav = os.path.join(gdir, "tv_show_in.wav")
    n0k, f32, wout = (os.path.join(out, "cli_tv_show_1200b" + e) for e in (".n0k", ".f32", ".wav"))
    py = sys.executable
    r1 = subprocess.run([py, os.path.join(HERE, "ne0kvoc.py"), "enc", wav, "1200b", n0k, "--codebook", cbpath],
                        capture_output=True, text=True)
    r2 = subprocess.run([py, os.path.join(HERE, "ne0kvoc.py"), "dec", n0k, wout, "--codebook", cbpath, "--f32", f32],
                        capture_output=True, text=True)
    same = (r1.returncode == 0 and r2.returncode == 0
            and open(n0k, "rb").read() == open(os.path.join(gdir, "tv_show_1200b.n0k"), "rb").read()
            and np.array_equal(np.fromfile(f32, "<f4"), np.fromfile(os.path.join(gdir, "tv_show_1200b.f32"), "<f4")))
    result("C7", same, "cli: %s | %s" % (r1.stdout.strip() or r1.stderr.strip()[-200:],
                                        r2.stdout.strip() or r2.stderr.strip()[-200:]))

    print("NE0KVOC %s" % ("PASS" if not fails else "FAIL " + " ".join(fails)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(run(sys.argv[1], sys.argv[2], sys.argv[3]))
