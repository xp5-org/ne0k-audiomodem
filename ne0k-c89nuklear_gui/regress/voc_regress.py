"""VOCODER-7c: the C89 codec, ne0kvoc.c through voctool, against the golden vectors of list 7a.

    python3 regress/voc_regress.py <voctool> <golden dir> <codebook> [work dir]   (from ne0k-c89nuklear_gui/)

V1  encoding each golden input in each mode gives the golden .n0k: every group's fields equal, at least 99.5% of them
V2  decoding each golden .n0k gives the golden .f32 within 1e-6 of full scale, the same length
V3  fed 37 samples and 7 bytes at a time, the encoder and decoder give what one call gives
V4  a lost superframe keeps the length; repeat_fade falls group by group, silence is zero inside the lost span
V5  five junk bytes before a superframe are skipped and the decode matches the clean one
V6  the time per 40 ms group, encode and decode, under the group's 40 ms on this host
PASS = all of them."""
import os, subprocess, sys, tempfile

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "vocoder_feasibility"))
import ne0kvoc as N  # noqa: E402

TOOL, GDIR, CB = (os.path.abspath(a) for a in sys.argv[1:4])
D = os.path.abspath(sys.argv[4]) if len(sys.argv) > 4 else tempfile.mkdtemp(prefix="voc_regress_")
os.makedirs(D, exist_ok=True)
fails = []
cb = N.Codebook(CB)
CLIPS = [c for c in ("tv_show", "radio") if os.path.exists(os.path.join(GDIR, c + "_in.wav"))]


def result(tag, ok, text):
    print("%s %s %s" % (tag, "PASS" if ok else "FAIL", text), flush=True)
    if not ok:
        fails.append(tag)


def tool(*a):
    r = subprocess.run([TOOL] + [str(x) for x in a] + ["--codebook", CB], capture_output=True, text=True)
    if r.returncode != 0:
        raise SystemExit("voctool %s: %s" % (" ".join(map(str, a)), r.stderr.strip()))
    return r.stdout.strip()


def groups(data):
    _, sfs, _ = N.unpack(data, cb)
    return [g for s in sfs for g in s]


def f32(path):
    return np.fromfile(path, "<f4")


notes1, notes2, ok1, ok2 = [], [], True, True
for clip in CLIPS:
    for mode in N.MODES:
        gold = open(os.path.join(GDIR, "%s_%s.n0k" % (clip, mode)), "rb").read()
        out = os.path.join(D, "%s_%s.n0k" % (clip, mode))
        tool("enc", os.path.join(GDIR, clip + "_in.wav"), mode, out)
        ga, gb = groups(open(out, "rb").read()), groups(gold)
        same = sum(1 for x, y in zip(ga, gb) if x == y)
        frac = same / max(1, len(gb))
        notes1.append("%s/%s %d/%d" % (clip, mode, same, len(gb)))
        ok1 &= len(ga) == len(gb) and frac >= 0.995
        tool("dec", os.path.join(GDIR, "%s_%s.n0k" % (clip, mode)), os.path.join(D, "dec.wav"), "--f32", os.path.join(D, "dec.f32"))
        y, ref = f32(os.path.join(D, "dec.f32")), f32(os.path.join(GDIR, "%s_%s.f32" % (clip, mode)))
        err = float(np.max(np.abs(y - ref))) if len(y) == len(ref) else float("inf")
        notes2.append("%s/%s %.2g" % (clip, mode, err))
        ok2 &= err <= 1e-6
result("V1", ok1, "groups equal: " + ", ".join(notes1))
result("V2", ok2, "decode max error: " + ", ".join(notes2))

clip, mode = CLIPS[0], "1200b"
wav, gold_path = os.path.join(GDIR, clip + "_in.wav"), os.path.join(GDIR, "%s_%s.n0k" % (clip, mode))
tool("enc", wav, mode, os.path.join(D, "one.n0k"))
tool("enc", wav, mode, os.path.join(D, "chunk.n0k"), "--chunk", 37)
tool("dec", gold_path, os.path.join(D, "a.wav"), "--f32", os.path.join(D, "one.f32"))
tool("dec", gold_path, os.path.join(D, "b.wav"), "--f32", os.path.join(D, "chunk.f32"), "--chunk", 7)
same_e = open(os.path.join(D, "one.n0k"), "rb").read() == open(os.path.join(D, "chunk.n0k"), "rb").read()
same_d = np.array_equal(f32(os.path.join(D, "one.f32")), f32(os.path.join(D, "chunk.f32")))
result("V3", same_e and same_d, "streaming: encode %s, decode %s" % ("equal" if same_e else "DIFFERS", "equal" if same_d else "DIFFERS"))

gold7 = os.path.join(GDIR, "%s_700b.n0k" % clip)
lost_at, span, grp = 3, N.FRAMES_PER_SUPER * N.HOP, N.GROUP * N.HOP
tool("dec", gold7, os.path.join(D, "c.wav"), "--f32", os.path.join(D, "clean.f32"))
tool("dec", gold7, os.path.join(D, "f.wav"), "--f32", os.path.join(D, "fade.f32"), "--drop", lost_at)
tool("dec", gold7, os.path.join(D, "s.wav"), "--f32", os.path.join(D, "quiet.f32"), "--drop", lost_at, "--lost", "silence")
clean, fade, quiet = (f32(os.path.join(D, n)) for n in ("clean.f32", "fade.f32", "quiet.f32"))
s0 = lost_at * span
rms = [float(np.sqrt(np.mean(fade[s0 + k * grp + grp // 4:s0 + (k + 1) * grp - grp // 4] ** 2))) for k in range(1, N.SUPER)]
falling = all(b < a for a, b in zip(rms, rms[1:]))
mid = quiet[s0 + grp:s0 + span - grp]
ref = N.decode_superframes([None if i == lost_at else s for i, s in enumerate(N.unpack(open(gold7, "rb").read(), cb)[1])], "700b", cb)
match = len(ref) == len(fade) and float(np.max(np.abs(ref.astype("<f4") - fade))) <= 1e-6
result("V4", len(fade) == len(clean) == len(quiet) and falling and float(np.max(np.abs(mid))) == 0.0 and match,
       "lost superframe %d: length %d, repeat_fade group RMS %s, silence peak %.3g, as the reference %s" % (
           lost_at, len(fade), " ".join("%.4f" % r for r in rms), float(np.max(np.abs(mid))), match))

g = open(gold7, "rb").read()
sfl = 1 + cb.payload_bytes("700b")
junk = os.path.join(D, "junk.n0k")
open(junk, "wb").write(g[:2 * sfl] + bytes([0, 1, 2, 3, 4]) + g[2 * sfl:])
outj = tool("dec", junk, os.path.join(D, "j.wav"), "--f32", os.path.join(D, "junk.f32"))
result("V5", "5 bytes skipped" in outj and np.array_equal(f32(os.path.join(D, "junk.f32")), clean), "junk: " + outj)

t = tool("time", "1200b", 20)
parts = t.split()
enc_ms, dec_ms = float(parts[parts.index("encode") + 1]), float(parts[parts.index("decode") + 1])
result("V6", enc_ms < 40.0 and dec_ms < 40.0, t)

print("VOC %s" % ("PASS" if not fails else "FAIL " + " ".join(fails)))
sys.exit(1 if fails else 0)
