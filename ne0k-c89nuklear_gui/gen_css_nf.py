#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""gen_css_nf.py -- write css_nf_tab.h: the CSS receiver's MF noise floor for the geometries a user is likely to pick.

css_mfrx.c measures the floor as the p99 of the matched filter's score on 128-1024 seeded noise windows: 15G host
instructions at 0.05 s, minutes on a P54C, inside POWER ON.  The value depends only on the sample rate, the symbol
length, the band and the segment trim, so this measures it once per key on the host, with cmf_noise_floor_for, and
the receiver looks it up.  Keys missing here are measured on the target once and kept in its cache file.

    gen_css_nf.py [out.h]      from ne0k-c89nuklear_gui/; needs gcc
"""
import ctypes, os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "css_nf_tab.h")
T = os.path.join(HERE, "..", "audiotestserver", "tests")
C = os.path.join(T, "CSS", "c")

# The audio rate both GUIs run and the c89 receiver's css.rx_rate 16000, css_live's segment trim, the symbol lengths
# the CSS page offers and three bands: the GUI default, the ham band and the nuklear app's narrow band.
RATES, SEG_TRIM = (48000, 16000), 2
DURS = (0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.5, 1.0)
BANDS = ((400.0, 6000.0), (200.0, 2700.0), (400.0, 2700.0))

SRCS = ["css_live.c", "css_mfrx.c", "css_mary.c", "fftc.c", "hs_dec.c", C + "/css_enc.c", T + "/c/rs255.c"] + [
    C + "/" + f for f in ("css_pll.c", "css_corr.c", "css_pllaux.c", "css_retro.c", "css_pfft.c", "css_trk.c",
                          "css_dec.c", "css_mf.c", "css_fft.c")]


def main():
    with tempfile.TemporaryDirectory() as tmp:
        tab = os.path.join(tmp, "css_nf_tab.h")
        open(tab, "w").write("static const cmf_nf CMF_NF_TAB[1] = { { 0, 0, 0.0, 0.0, 0.0, 0.0 } };\n")
        so = os.path.join(tmp, "nf.so")
        subprocess.check_call(["gcc", "-std=c99", "-O2", "-fPIC", "-shared", "-DOFDM_C89_MATH", "-I" + tmp, "-I.",
                               "-I" + T + "/OFDM/c", "-I" + T + "/c", "-I" + C, "-o", so] + SRCS + ["-lm"], cwd=HERE)
        lib = ctypes.CDLL(so)
        f = lib.cmf_noise_floor_for
        f.restype = ctypes.c_double
        f.argtypes = [ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int]
        rows = []
        for fs in RATES:
            for lo, hi in BANDS:
                for d in DURS:
                    db = f(fs, d, lo, hi, SEG_TRIM)
                    if db < 0:
                        sys.exit("cmf_noise_floor_for failed at %d Hz %g s %g-%g Hz" % (fs, d, lo, hi))
                    print("%d Hz %5.2f s %6.0f-%-6.0f trim %d: %.3f dB" % (fs, d, lo, hi, SEG_TRIM, db), flush=True)
                    rows.append("    { %d, %d, %r, %r, %r, %.17g }," % (fs, SEG_TRIM, d, lo, hi, db))
    with open(OUT, "w") as o:
        o.write("/* SPDX-License-Identifier: MIT */\n/* Copyright (c) 2026 XP5-ORG */\n")
        o.write("/* css_nf_tab.h -- written by gen_css_nf.py: the MF noise floor per key, fs, seg_trim, dur, f_min, f_max, dB */\n")
        o.write("static const cmf_nf CMF_NF_TAB[%d] = {\n%s\n};\n" % (len(rows), "\n".join(rows)))
    print("wrote", OUT, len(rows), "entries")


if __name__ == "__main__":
    main()
