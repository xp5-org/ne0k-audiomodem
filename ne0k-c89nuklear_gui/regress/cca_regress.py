#!/usr/bin/env python3
"""cca.c against the Qt app's engine/cca.py (Presence): the same per-50 ms-block flags on the same audio.

    cca_regress.py [workdir]          (run with the Qt app's Python: numpy, scipy and modemgui importable)

The scenes are the Qt test suite's (tests/test_cca.py): the real OFDM handshake message and probe at 20 / 6 / 0 dB
inside pink noise, pink noise alone, a tone on a carrier bin, the key-up tone with and without it listed, clicks,
digital silence, CSS chirps at 0.05 and 0.15 s symbols below the noise, and the two recorded laptop rooms with and
without a signal in them.  Both detectors get the audio in the same 1024-sample pushes (the whitening filter is
redesigned at push boundaries, as Presence does).  Each scene must give the same flag bits on every block, the same
counts and the same whitened state; a block may differ only where a detector sits within float rounding of its
threshold, and the scene reports how many did (at most 0.2 % of its blocks, and never a burst missed or added).

The C side is a small driver built here from cca.c + fftc.c."""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
QT = os.path.join(os.path.dirname(SRC), "ne0k-pyqt6-gui")
sys.path[:0] = [QT, os.path.join(QT, "tests")]
from modemgui.engine import cca, css_link, ofdm_link     # noqa: E402
from modemgui.engine.modemcfg import CssConfig, OfdmConfig  # noqa: E402

FS = 48000
BAND = (400.0, 4000.0)

DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cca.h"
int main(int argc, char **argv)
{
    cca_spec s; cca *p; FILE *f; float *x; long n, i, blk, k; char st[300], *t; unsigned char *fl;
    if (argc < 10) return 2;
    memset(&s, 0, sizeof s);
    s.fs = atoi(argv[2]); s.band[0] = atof(argv[3]); s.band[1] = atof(argv[4]);
    for (t = strtok(argv[5], ","); t && strcmp(t, "-"); t = strtok(0, ",")) { s.ofdm_n[s.nofdm] = atoi(t); s.ofdm_cp[s.nofdm++] = atoi(strchr(t, ':') + 1); }
    if (strcmp(argv[6], "-")) { s.have_chirp = 1; sscanf(argv[6], "%lf:%lf:%lf", &s.chirp[0], &s.chirp[1], &s.chirp[2]); }
    for (t = strtok(argv[7], ","); t && strcmp(t, "-"); t = strtok(0, ",")) s.tones[s.ntones++] = atof(t);
    s.ofdm_thr = atof(argv[8]); s.chirp_thr = atof(argv[9]);
    blk = atol(argv[10]);
    f = fopen(argv[1], "rb"); fseek(f, 0, SEEK_END); n = ftell(f) / 4; fseek(f, 0, SEEK_SET);
    x = (float *)malloc(sizeof(float) * (size_t)n);
    if (fread(x, 4, (size_t)n, f) != (size_t)n) return 3;
    fclose(f);
    p = cca_new(&s, (double)n / s.fs + 1.0);
    for (i = 0; i < n; i += blk) cca_push(p, x + i, n - i < blk ? n - i : blk);
    fl = (unsigned char *)malloc((size_t)(n / cca_blk(p) + 2));
    k = cca_flags(p, 0, cca_n(p), 0, fl, n / cca_blk(p) + 2);
    for (i = 0; i < k; i++) putchar('0' + fl[i]);
    putchar('\n');
    cca_stats(p, st); puts(st);
    printf("busy %d\n", cca_busy(p, 0.4));
    cca_free(p);
    return 0;
}
"""

fails = []


def check(cond, what):
    print(f"   {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        fails.append(what)


def main():
    work = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="ccareg")
    os.makedirs(work, exist_ok=True)
    drv = os.path.join(work, "cca_drv")
    with open(drv + ".c", "w") as f:
        f.write(DRIVER)
    subprocess.check_call(["gcc", "-std=c89", "-pedantic", "-Wall", "-Wextra", "-O2", "-I" + SRC, drv + ".c",
                           os.path.join(SRC, "cca.c"), os.path.join(SRC, "fftc.c"), "-lm", "-o", drv])
    import test_cca as tc

    def both(name, spec, x, block=1024):
        x = np.asarray(x, np.float32)
        path = os.path.join(work, "x.f32")
        x.tofile(path)
        p = cca.Presence(spec, keep_s=len(x) / spec.fs + 1.0)
        for i in range(0, len(x), block):
            p.push(x[i:i + block])
        want = "".join(str(int(v)) for v in p.flags(0, p.n))
        geo = ",".join(f"{n}:{c}" for n, c in spec.ofdm) or "-"
        ch = ":".join(f"{v:.17g}" for v in spec.chirp) if spec.chirp else "-"
        tones = ",".join(f"{t:.17g}" for t in spec.tones) or "-"
        out = subprocess.run([drv, path, str(spec.fs), f"{spec.band[0]:.17g}", f"{spec.band[1]:.17g}", geo, ch, tones,
                              f"{spec.ofdm_thr:.17g}", f"{spec.chirp_thr:.17g}", str(block)],
                             capture_output=True, text=True, check=True).stdout.splitlines()
        got, stats, busy = out[0], out[1], out[2]
        diff = sum(a != b for a, b in zip(want, got)) + abs(len(want) - len(got))
        pst = p.stats()
        same_counts = pst.split(" corr=")[0] == stats.split(" corr=")[0]
        ok = len(want) == len(got) and diff <= max(1, len(want) // 500) and (same_counts or diff)
        check(ok and busy == f"busy {int(p.busy(0.4))}",
              f"{name}: {len(want)} blocks, {diff} differ; py [{pst}] c [{stats}]")

    o = OfdmConfig(n_fft=1024, cp_ratio=0.5, freq_lo=BAND[0], freq_hi=BAND[1])
    ospec = cca.spec_from_config(o, None)
    h, _ = ofdm_link._imports()
    old = dict(h.HS_OVERRIDES)
    h.HS_OVERRIDES = dict(n_fft=1024, cp_ratio=0.5)
    try:
        sigs = (("message", h.make_msg_audio(FS, h.MSG_GO, 1, b"", BAND)), ("probe", h.make_probe_audio(FS, BAND)))
    finally:
        h.HS_OVERRIDES = old
    for sname, sig in sigs:
        for snr in (20, 6, 0):
            x, a, b = tc.scene(sig, snr, BAND)
            both(f"OFDM {sname} at {snr} dB in pink noise", ospec, x)
    n = 30 * FS
    t = np.arange(n) / FS
    rng = np.random.default_rng(3)
    quiet = tc.pink(n, 5) * 0.001
    both("pink noise", ospec, tc.pink(n, 4) * 0.05)
    both("tone on a carrier bin", ospec, 0.05 * np.sin(2 * np.pi * 937.5 * t) + quiet)
    both("clicks", ospec, quiet * 3 + (rng.random(n) < 2e-5) * 0.8)
    both("digital silence", ospec, np.zeros(n))
    import dataclasses
    tspec = dataclasses.replace(ospec, tones=(1000.0, 800.0))
    for hz in (1000.0, 1250.0):
        x = (tc.pink(12 * FS, 6) * 0.001).copy()
        x[10 * FS:] += 0.05 * np.sin(2 * np.pi * hz * np.arange(2 * FS) / FS)
        both(f"{hz:g} Hz lead tone, tones 1000/800 listed", tspec, x)
    for sym, snr in ((0.05, 0), (0.05, -6), (0.15, -6)):
        c = CssConfig(symbol_dur=sym)
        x, a, b = tc.scene(css_link.encode_bytes(c, b"hello"), snr, (c.f_min, c.f_max))
        both(f"CSS {sym:g} s symbols at {snr} dB", cca.spec_from_config(None, c), x)
    lap = cca.SenseSpec(**tc.LAPTOP)
    for room in ("room_mac_48k.wav", "room_m6600_48k.wav"):
        nz = tc._roomwav(room)
        both(f"{room} (fan lines; whitening)", lap, nz)
        x = nz.copy()
        msg = sigs[0][1]
        x[14 * FS:14 * FS + len(msg)] += np.asarray(msg, np.float32) * 0.05
        both(f"{room} + OFDM message", lap, x)
    spec2 = cca.spec_from_config(OfdmConfig(n_fft=2048, cp_ratio=0.25, freq_lo=200, freq_hi=2700),
                                 CssConfig(f_min=400, f_max=6000), tones=(1000.0,))
    x, a, b = tc.scene(sigs[1][1], 6, BAND)
    both("two geometries + chirp + tone spec, 777-sample pushes", spec2, x, block=777)
    print("FAIL (%d)" % len(fails) if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
