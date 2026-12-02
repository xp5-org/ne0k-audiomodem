#!/usr/bin/env python3
"""linkcal.c against the Qt app's engine/linkcal.py: the same verdict, rows, DATA frames and report frames.

    linkcal_regress.py [workdir]          (run with the Qt app's Python: numpy and modemgui importable)

1. rows     random rounds per direction, some probes lost, some reports lost, one to three n_fft each: the C rows of
            CALIBRATE LINK equal summary_rows() line for line, keys, words and numbers.
2. frames   lc_frame equals linkcal._frame byte for byte, and each side parses the other's.
3. reports  lc_report and linkcal._pack_report parse on both sides to the same numbers, clock_ppm and device
            rates included, and a report without them still parses.

The C side is a small driver built here from linkcal.c alone."""
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
QT = os.path.join(os.path.dirname(SRC), "ne0k-pyqt6-gui")
sys.path[:0] = [QT]
from modemgui.engine import linkcal as lc          # noqa: E402

DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "linkcal.h"
static int hexin(const char *h, unsigned char *o) { int n = 0; unsigned v; while (h[0] && h[1] && sscanf(h, "%2x", &v) == 1) { o[n++] = (unsigned char)v; h += 2; } return n; }
int main(void)
{
    static char line[4096], out[200000];
    static lc_result res[4];
    int nres = 0, cur = -1, di = -1;
    while (fgets(line, sizeof line, stdin)) {
        line[strcspn(line, "\n")] = 0;
        if (!strncmp(line, "CASE ", 5)) {
            lc_result *r = &res[nres++];
            memset(r, 0, sizeof *r);
            sscanf(line + 5, "%d %d %lf %lf %d %d %d %d", &r->n_fft, &r->fs, &r->cp_ratio, &r->secs, &r->native[0],
                   &r->native[1], &r->native[2], &r->native[3]);
            cur = nres - 1; di = -1;
        } else if (!strncmp(line, "DIR ", 4)) {
            lc_dir *d = &res[cur].dir[++di];
            res[cur].ndir = di + 1;
            sscanf(line + 4, "%15s %d %d", d->name, &d->sent, &d->got);
            d->n = 0;
        } else if (!strncmp(line, "P ", 2)) {
            lc_dir *d = &res[cur].dir[di];
            lc_probe *p = &d->p[d->n++];
            sscanf(line + 2, "%d %d %d %d %lf %d %lf %d %lf", &p->heard, &p->active, &p->carriers, &p->has_snr, &p->snr_db,
                   &p->has_isi, &p->isi_db, &p->has_ppm, &p->clock_ppm);
        } else if (!strncmp(line, "NOTE ", 5)) {
            lc_result *r = &res[cur];
            sprintf(r->notes[r->nnotes++], "%.119s", line + 5);
        } else if (!strcmp(line, "END")) {
            int k, j;
            for (k = 0; k < nres; k++) for (j = 0; j < res[k].ndir; j++) lc_judge(&res[k].dir[j]);
            if (lc_summary_rows(res, nres, "lcal", out, sizeof out) < 0) { puts("OVERFLOW"); return 1; }
            fputs(out, stdout); puts("----"); fflush(stdout);
            nres = 0;
        } else if (!strncmp(line, "FRAME ", 6)) {
            unsigned char f[300]; int r, i, nb, n, k;
            sscanf(line + 6, "%d %d %d", &r, &i, &nb);
            n = lc_frame(r, i, nb, f);
            for (k = 0; k < n; k++) printf("%02x", f[k]);
            puts(""); fflush(stdout);
        } else if (!strncmp(line, "PFRAME ", 7)) {
            unsigned char f[300]; int r = -1, i = -1, n = hexin(line + 7, f), ok = lc_frame_parse(f, n, &r, &i);
            printf("%d %d %d\n", ok, r, i); fflush(stdout);
        } else if (!strncmp(line, "REPORT ", 7)) {
            lc_probe p; char s[400]; int r, g, n, nat[2];
            memset(&p, 0, sizeof p);
            sscanf(line + 7, "%d %d %d %d %d %d %d %lf %d %lf %d %lf %d %d", &r, &g, &n, &p.heard, &p.active, &p.carriers,
                   &p.has_snr, &p.snr_db, &p.has_isi, &p.isi_db, &p.has_ppm, &p.clock_ppm, &nat[0], &nat[1]);
            lc_report(r, g, n, &p, nat, s, sizeof s);
            puts(s); fflush(stdout);
        } else if (!strncmp(line, "PREPORT ", 8)) {
            unsigned char f[400]; lc_probe p; int r = -1, g = -1, n = -1, nat[2], len = hexin(line + 8, f);
            int ok = lc_report_parse(f, len, &r, &g, &n, &p, nat);
            printf("%d %d %d %d %d %d %d %d %.3f %d %.3f %d %.3f %d %d\n", ok, r, g, n, p.heard, p.active, p.carriers, p.has_snr,
                   p.snr_db, p.has_isi, p.isi_db, p.has_ppm, p.clock_ppm, nat[0], nat[1]);
            fflush(stdout);
        }
    }
    return 0;
}
"""


def build(work):
    c = os.path.join(work, "lcdrv.c")
    exe = os.path.join(work, "lcdrv")
    with open(c, "w") as f:
        f.write(DRIVER)
    subprocess.check_call(["cc", "-std=c89", "-pedantic", "-Wall", "-Wextra", "-Wdeclaration-after-statement", "-Werror", "-O2", "-I", SRC, c,
                           os.path.join(SRC, "linkcal.c"), "-lm", "-o", exe])
    return exe


def rand_probe(rng, carriers):
    if rng.random() < 0.12:
        return None
    snr = None if rng.random() < 0.15 else round(rng.uniform(-2.0, 45.0), 1)
    isi = None if rng.random() < 0.3 else round(rng.uniform(3.0, 45.0), 1)
    ppm = None if rng.random() < 0.25 else round(rng.uniform(-150.0, 150.0), 2)
    return lc.Probe(rng.randint(0, carriers), carriers, snr, isi, ppm)


def rand_native(rng):
    return tuple(rng.choice((None, 44100, 48000, 96000)) for _ in range(2))


def rand_result(rng, n_fft):
    rounds = rng.randint(0, 6)
    carriers = rng.choice((33, 67, 161, 528))
    dirs = []
    for name in ("rx", "tx"):
        probes = [rand_probe(rng, carriers) for _ in range(rounds)]
        sent = rng.choice((None, 0, 4 * rounds, 8 * rounds)) if rng.random() < 0.3 else 4 * rounds
        got = 0 if not sent else rng.randint(max(0, sent - 3), sent) if rng.random() < 0.6 else rng.randint(0, sent)
        dirs.append(lc.judge(lc.Direction(name, probes, sent=sent, got=got)))
    notes = [f"round {k + 1}: the peer's report was not heard" for k in range(rounds) if rng.random() < 0.1]
    return lc.LinkCalResult(n_fft, rng.choice((0.25, 0.375, 0.5)), 48000, dirs, rng.uniform(0, 400), notes,
                            rand_native(rng) + rand_native(rng))


def case_lines(res):
    out = [f"CASE {res.n_fft} {res.fs} {res.cp_ratio!r} {res.secs!r} " + " ".join(str(v or 0) for v in res.native)]
    for d in res.dirs:
        out.append(f"DIR {d.name} {-1 if d.sent is None else d.sent} {d.got}")
        for p in d.probes:
            if p is None:
                out.append("P 0 0 0 0 0 0 0 0 0")
            else:
                out.append(f"P 1 {p.active} {p.carriers} {int(p.snr_db is not None)} {0.0 if p.snr_db is None else p.snr_db!r} "
                           f"{int(p.isi_db is not None)} {0.0 if p.isi_db is None else p.isi_db!r} "
                           f"{int(p.clock_ppm is not None)} {0.0 if p.clock_ppm is None else p.clock_ppm!r}")
    out += [f"NOTE {n}" for n in res.notes]
    return out


def main():
    work = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="lcreg")
    os.makedirs(work, exist_ok=True)
    exe = build(work)
    drv = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def ask(lines, until=None):
        for ln in lines:
            drv.stdin.write(ln + "\n")
        drv.stdin.flush()
        if until is None:
            return drv.stdout.readline().rstrip("\n")
        got = []
        while True:
            ln = drv.stdout.readline()
            if not ln or ln.rstrip("\n") == until:
                return got
            got.append(ln.rstrip("\n"))

    rng = random.Random(20261126)
    bad = 0
    n_cases = 400
    for t in range(n_cases):
        results = [rand_result(rng, n) for n in rng.sample(lc.N_FFT_ALL, rng.randint(1, 3))]
        want = [f"{k}={v}" for k, v in lc.summary_rows(results)]
        lines = sum((case_lines(r) for r in results), []) + ["END"]
        got = ask(lines, until="----")
        if got != want:
            bad += 1
            if bad <= 3:
                print(f"rows case {t}: MISMATCH")
                for a, b in zip(want + [""] * len(got), got + [""] * len(want)):
                    if a != b:
                        print("  qt :", a)
                        print("  c89:", b)
                        break
    print(f"1. rows: {n_cases - bad}/{n_cases} cases equal")

    fbad = 0
    for rnd, i, nb in ((0, 0, 64), (3, 7, 48), (19, 49, 240), (1, 2, 8)):
        c_hex = ask([f"FRAME {rnd} {i} {nb}"])
        py = lc._frame(rnd, i, nb)
        if c_hex != py.hex():
            fbad += 1
            print("frame mismatch", rnd, i, nb)
        if ask([f"PFRAME {py.hex()}"]) != f"1 {rnd} {i}":
            fbad += 1
            print("c89 cannot parse the qt frame", rnd, i)
        st = lc._Round(rnd)
        st.on_data(bytes.fromhex(c_hex))
        if st.frames != {i}:
            fbad += 1
            print("qt cannot parse the c89 frame", rnd, i)
    print(f"2. frames: {'equal' if not fbad else f'{fbad} mismatches'}")

    rbad = 0
    for _ in range(200):
        p = rand_probe(rng, rng.choice((67, 528)))
        rnd, g, n = rng.randint(0, 19), rng.randint(0, 50), rng.randint(0, 50)
        nat = rand_native(rng)
        raw = lc._pack_report(rnd, g, n, p, nat)
        cl = ask([f"PREPORT {raw.hex()}"]).split()
        want = [1, rnd, g, n, int(p is not None), p.active if p else 0, p.carriers if p else 0,
                int(bool(p) and p.snr_db is not None), int(bool(p) and p.isi_db is not None),
                int(bool(p) and p.clock_ppm is not None), nat[0] or 0, nat[1] or 0]
        have = [int(cl[k]) for k in (0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 14)]
        num_ok = (not p or ((p.snr_db is None or abs(float(cl[8]) - p.snr_db) < 1e-6)
                            and (p.isi_db is None or abs(float(cl[10]) - p.isi_db) < 1e-6)
                            and (p.clock_ppm is None or abs(float(cl[12]) - p.clock_ppm) < 1e-6)))
        if have != want or not num_ok:
            rbad += 1
            print("c89 parse of qt report differs:", raw, cl)
        tail = f"{nat[0] or 0} {nat[1] or 0}"
        if p is None:
            line = f"REPORT {rnd} {g} {n} 0 0 0 0 0 0 0 0 0 {tail}"
        else:
            line = (f"REPORT {rnd} {g} {n} 1 {p.active} {p.carriers} {int(p.snr_db is not None)} {0.0 if p.snr_db is None else p.snr_db!r} "
                    f"{int(p.isi_db is not None)} {0.0 if p.isi_db is None else p.isi_db!r} "
                    f"{int(p.clock_ppm is not None)} {0.0 if p.clock_ppm is None else p.clock_ppm!r} {tail}")
        craw = ask([line]).encode()
        if craw != raw or lc._parse_report(craw) != (rnd, g, n, p, nat):
            rbad += 1
            print("c89 report differs:", craw, raw)
    old = b'LCRP{"r":1,"g":2,"n":2,"p":[27,67,6.5,null]}'
    if ask([f"PREPORT {old.hex()}"]).split()[:15] != "1 1 2 2 1 27 67 1 6.500 0 0.000 0 0.000 0 0".split():
        rbad += 1
        print("c89 cannot parse a report without clock_ppm and rates")
    print(f"3. reports: {'equal' if not rbad else f'{rbad} mismatches'}")
    drv.stdin.close()
    drv.wait()
    ok = not (bad or fbad or rbad)
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
