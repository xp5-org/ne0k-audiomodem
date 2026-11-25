#!/usr/bin/env python3
"""calib.c against the Qt app's engine/calibrate.py: the same probe samples and the same CALIBRATE rows.

    calib_regress.py [workdir]          (run with the Qt app's Python: numpy and modemgui importable)

1. probe   for a few rates / bands: the C probe's tone slots, empty slots, segment marks and samples equal
           make_probe()'s (samples within float32 rounding), so a SEND from either app is the probe the other's
           LISTEN looks for.
2. rooms   the Qt test suite's synthetic rooms (tests/test_calibrate.py: echo, noise, clock offset, speaker drive,
           woofer compression, AGC) through both analyses; every row must match: the same keys in the same order,
           the same words, and each number within one unit of its last printed digit (two FFT libraries).
3. noise / split  the NOISE rows and LISTEN's split_floor() on the same recordings.

The C side is a small driver built here from calib.c + nprng.c + fftc.c (no audio, no GUI)."""
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
QT = os.path.join(os.path.dirname(SRC), "ne0k-pyqt6-gui")
sys.path[:0] = [QT, os.path.join(QT, "tests")]
from modemgui.engine import calibrate as cal          # noqa: E402

FS = 48000

DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "calib.h"
static float *rd(const char *path, long *n)
{
    FILE *f = fopen(path, "rb"); float *x; long sz;
    if (!f) { *n = 0; return 0; }
    fseek(f, 0, SEEK_END); sz = ftell(f); fseek(f, 0, SEEK_SET);
    *n = sz / 4; x = (float *)malloc((size_t)(sz > 0 ? sz : 4));
    if (fread(x, 4, (size_t)*n, f) != (size_t)*n) *n = 0;
    fclose(f);
    return x;
}
int main(int argc, char **argv)
{
    cal_probe p; double css[2]; static char rows[65536]; int i;
    if (argc < 7) return 2;
    css[0] = atof(argv[5]); css[1] = atof(argv[6]);
    if (cal_make_probe(&p, atoi(argv[2]), atof(argv[3]), atof(argv[4]), css) != 0) { printf("ERR probe\n"); return 1; }
    if (!strcmp(argv[1], "probe")) {
        FILE *f = fopen(argv[7], "wb");
        fwrite(p.sig, 4, (size_t)p.n, f); fclose(f);
        printf("bins"); for (i = 0; i < p.nbins; i++) printf(" %d", p.bins[i]); printf("\n");
        printf("empty"); for (i = 0; i < p.nempty; i++) printf(" %d", p.empty[i]); printf("\n");
        printf("steps"); for (i = 0; i < CAL_NSTEP; i++) printf(" %ld:%ld", p.steps[i].s, p.steps[i].e); printf("\n");
        printf("agc"); for (i = 0; i < 3; i++) printf(" %ld:%ld", p.agc[i].s, p.agc[i].e); printf("\n");
        printf("sweeps"); for (i = 0; i < CAL_NSWEEP; i++) printf(" %ld:%ld", p.sweeps[i].s, p.sweeps[i].e); printf("\n");
        printf("sync2 %ld\nrange %.6f %.6f\n", p.sync2, p.sweep_range[0], p.sweep_range[1]);
    } else if (!strcmp(argv[1], "analyse")) {
        long nr, nf; float *r = rd(argv[7], &nr), *fl = rd(argv[8], &nf);
        cal_analyse(&p, r, nr, fl, nf, atoi(argv[9]), atof(argv[10]), rows, sizeof rows);
        fputs(rows, stdout);
    } else if (!strcmp(argv[1], "noise")) {
        long nr; float *r = rd(argv[7], &nr);
        cal_noise_rows(&p, r, nr, rows, sizeof rows);
        fputs(rows, stdout);
    } else if (!strcmp(argv[1], "split")) {
        long nr, a, b; char why[300]; float *r = rd(argv[7], &nr);
        if (cal_split_floor(&p, r, nr, &a, &b, why, sizeof why) == 0) printf("split %ld %ld\n", a, b);
        else printf("why %s\n", why);
    }
    cal_free_probe(&p);
    return 0;
}
"""

NUM = re.compile(r"[-+]?\d+(?:\.\d+)?")
fails = []


def check(cond, what):
    print(f"   {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        fails.append(what)


def same_rows(py, c):
    """'' or why not: keys in order, words equal, numbers within one unit of the last printed digit."""
    if [k for k, _ in py] != [k for k, _ in c]:
        miss = sorted(set(k for k, _ in py) ^ set(k for k, _ in c))
        return f"keys differ: {miss[:6]}" if miss else "key order differs"
    for (k, a), (_, b) in zip(py, c):
        if NUM.sub("#", a) != NUM.sub("#", b):
            return f"{k}: {a!r} vs {b!r}"
        for x, y in zip(NUM.findall(a), NUM.findall(b)):
            ulp = 10.0 ** -(len(x.split(".")[1]) if "." in x else 0)
            if abs(float(x) - float(y)) > ulp * 1.01:
                return f"{k}: {a!r} vs {b!r}"
    return ""


def rows_of(text):
    return [tuple(l.split("=", 1)) for l in text.splitlines() if "=" in l]


def main():
    work = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="calreg")
    os.makedirs(work, exist_ok=True)
    drv = os.path.join(work, "calib_drv")
    with open(drv + ".c", "w") as f:
        f.write(DRIVER)
    subprocess.check_call(["gcc", "-std=c89", "-pedantic", "-Wall", "-Wextra", "-Wdeclaration-after-statement", "-O2",
                           "-I" + SRC, drv + ".c", os.path.join(SRC, "calib.c"), os.path.join(SRC, "nprng.c"), os.path.join(SRC, "fftc.c"),
                           "-lm", "-o", drv])

    def run(*a):
        return subprocess.run([drv, *map(str, a)], capture_output=True, text=True, check=True).stdout

    def f32(name, x):
        p = os.path.join(work, name)
        np.asarray(x, np.float32).tofile(p)
        return p

    print("1. probe")
    for fs, f0, f1, css in ((48000, 400.0, 4000.0, (400.0, 6000.0)), (48000, 200.0, 2700.0, (400.0, 6000.0)),
                            (44100, 300.0, 3000.0, (300.0, 3000.0)), (96000, 400.0, 9000.0, (500.0, 12000.0))):
        pr = cal.make_probe(fs, f0, f1, css)
        out = os.path.join(work, "probe.f32")
        txt = dict(l.split(" ", 1) for l in run("probe", fs, f0, f1, css[0], css[1], out).splitlines())
        x = np.fromfile(out, np.float32)
        tag = f"fs={fs} band={f0:g}-{f1:g} css={css[0]:g}-{css[1]:g}"
        check(txt["bins"].split() == [str(b) for b in pr.bins] and txt["empty"].split() == [str(b) for b in pr.empty],
              f"{tag}: {len(pr.bins)} tone slots and {len(pr.empty)} empty slots as numpy picks them")
        marks = " ".join(f"{s}:{e}" for s, e, _ in pr.steps), " ".join(f"{s}:{e}" for s, e, _ in pr.agc), \
            " ".join(f"{s}:{e}" for s, e, _ in pr.sweeps)
        check((txt["steps"], txt["agc"], txt["sweeps"], int(txt["sync2"])) == (*marks, pr.sync2),
              f"{tag}: segment marks")
        d = float(np.max(np.abs(x - pr.signal))) if len(x) == len(pr.signal) else 9.9
        check(d < 2e-7, f"{tag}: {len(x)} samples, max |C - numpy| {d:.1e}")

    print("2. rooms")
    import test_calibrate as tc
    pr = cal.make_probe(FS, 400.0, 4000.0, (400.0, 6000.0))
    rooms = [
        ("clean, 40 ppm", dict(ir=tc.room_ir(0.12), ppm=40.0)),
        ("long echo", dict(ir=tc.room_ir(0.6, reverb_db=-3.0))),
        ("noisy -30 dBFS", dict(ir=tc.room_ir(0.12), noise_db=-30.0)),
        ("speaker drive 4", dict(ir=tc.room_ir(0.12), drive=4.0)),
        ("woofer", dict(ir=tc.room_ir(0.12), speaker=tc.woofer)),
        ("agc", dict(ir=tc.room_ir(0.12), agc=(0.1, 0.05))),
    ]
    for name, kw in rooms:
        ir = kw.pop("ir")
        rec, floor = tc.play_room(pr.signal, ir, **kw)
        rec32, floor32 = np.float32(rec), np.float32(floor)      # what an audio device hands both apps
        py = cal.analyse(pr, rec32, floor32).rows("cal", (1024, 0.25))
        c = rows_of(run("analyse", FS, 400, 4000, 400, 6000, f32("rec.f32", rec32), f32("floor.f32", floor32), 1024, 0.25))
        why = same_rows(py, c)
        verdict = dict(py).get("cal.verdict", dict(py).get("cal.error"))
        check(not why, f"{name}: {len(py)} rows (verdict {verdict}){'  ' + why if why else ''}")
    rec, floor = tc.play_room(pr.signal[:FS], tc.room_ir(0.12))
    py = cal.analyse(pr, np.float32(rec), np.float32(floor)).rows("cal")
    c = rows_of(run("analyse", FS, 400, 4000, 400, 6000, f32("rec.f32", np.float32(rec)), f32("floor.f32", np.float32(floor)), 1024, 0.25))
    check(not same_rows(py, c), f"too short: {dict(c).get('cal.error')!r} {same_rows(py, c)}")
    noise = np.float32(np.random.default_rng(9).standard_normal(len(pr.signal) + FS) * 0.01)
    py = cal.analyse(pr, noise, noise[:FS]).rows("cal")
    c = rows_of(run("analyse", FS, 400, 4000, 400, 6000, f32("rec.f32", noise), f32("floor.f32", noise[:FS]), 1024, 0.25))
    check(not same_rows(py, c), f"noise only: {dict(c).get('cal.error')!r} {same_rows(py, c)}")

    print("3. noise / split")
    x = np.float32(np.random.default_rng(4).standard_normal(3 * FS) * 0.003)
    r = cal.analyse(pr, x[:0], x)
    py = [("cal.floor_rms_dbfs", f"{r.floor_rms_db:.1f}"), ("cal.floor_band_dbfs", f"{r.floor_band_db:.1f}"),
          ("cal.band_hz", f"{pr.band[0]:g}-{pr.band[1]:g}")]
    c = rows_of(run("noise", FS, 400, 4000, 400, 6000, f32("n.f32", x)))
    check(not same_rows(py, c), f"NOISE rows {c} {same_rows(py, c)}")
    for name, lead, tail in (("quiet before", 2.0, 0.5), ("quiet after", 0.3, 2.0), ("no quiet", 0.3, 0.2)):
        rec, _ = tc.play_room(pr.signal, tc.room_ir(0.12), lead_s=lead)
        rec = np.float32(np.concatenate([rec, np.zeros(int(tail * FS))]))
        fl, why = cal.split_floor(pr, rec)
        out = run("split", FS, 400, 4000, 400, 6000, f32("s.f32", rec)).strip()
        want = f"why {why}" if why else None
        if not why:                                  # the floor slice's bounds
            a = 0 if len(fl) and np.array_equal(fl, rec[:len(fl)]) else len(rec) - len(fl)
            want = f"split {a} {a + len(fl)}"
        check(out == want, f"split_floor, {name}: {out}")

    print("FAIL (%d)" % len(fails) if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
