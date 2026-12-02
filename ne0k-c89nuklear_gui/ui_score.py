"""ui_score.py: score a new set of c89 GUI screenshots against a baseline, pixel for pixel.

    python3 ui_score.py NEW [--base DIR] [--diff OUT] [--mask DIR]
        one line a screenshot: the share of pixels that match, the changed pixels, and the box around them;
        then the score, the mean match over every screenshot both sets have
    python3 ui_score.py --noise RUN_A RUN_B --mask DIR
        two runs of the same code: the pixels that differ between them are live content, a clock, the CPU share, the
        spectrograph; write them as one mask a screenshot into DIR, so the score leaves them out

NEW and the baseline are folders of NN_name.png, as regress/ui_shots.py writes them: the c89-ui-shots testlist leaves
them in test_objoutput/c89_ui_shots/ui_<host>/.  The baseline defaults to the newest folder in ui/baseline/.
--diff writes OUT/NN_name.png a screenshot: the baseline dimmed, changed pixels red.
A mask is a PNG the size of its screenshot: a pixel that is not black is left out of the score.
Only the standard library is needed: it reads and writes 8-bit grey, grey-alpha, RGB and RGBA PNGs, not interlaced."""
import glob
import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
BASE_ROOT = os.path.join(HERE, "ui", "baseline")


# ---- PNG, 8-bit, not interlaced

def png_read(path: str):
    """(width, height, rows): rows a list of bytes, one grey value a pixel"""
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError(path + ": not a PNG")
    i, idat, w = 8, [], 0
    while i < len(data):
        n, kind = struct.unpack(">I4s", data[i:i + 8])
        body = data[i + 8:i + 8 + n]
        if kind == b"IHDR":
            w, h, depth, ctype, _, _, interlace = struct.unpack(">IIBBBBB", body)
            if depth != 8 or interlace or ctype not in (0, 2, 4, 6):
                raise ValueError("%s: only 8-bit grey, grey-alpha, RGB, RGBA, not interlaced" % path)
        elif kind == b"IDAT":
            idat.append(body)
        elif kind == b"IEND":
            break
        i += 12 + n
    bpp = {0: 1, 2: 3, 4: 2, 6: 4}[ctype]
    raw = zlib.decompress(b"".join(idat))
    stride = w * bpp
    rows, prev, p = [], bytearray(stride), 0
    for _ in range(h):
        ft, line = raw[p], bytearray(raw[p + 1:p + 1 + stride])
        p += 1 + stride
        for x in range(stride):
            a = line[x - bpp] if x >= bpp else 0
            b = prev[x]
            c = prev[x - bpp] if x >= bpp else 0
            if ft == 1:
                line[x] = (line[x] + a) & 255
            elif ft == 2:
                line[x] = (line[x] + b) & 255
            elif ft == 3:
                line[x] = (line[x] + ((a + b) >> 1)) & 255
            elif ft == 4:
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                line[x] = (line[x] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 255
        prev = line
        if bpp == 1:
            rows.append(bytes(line))
        elif bpp == 2:
            rows.append(bytes(line[0::2]))
        else:
            rows.append(bytes((line[k] * 299 + line[k + 1] * 587 + line[k + 2] * 114) // 1000
                              for k in range(0, stride, bpp)))
    return w, h, rows


def png_write(path: str, w: int, h: int, rgb_rows) -> None:
    raw = b"".join(b"\x00" + bytes(r) for r in rgb_rows)

    def chunk(kind, body):
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xffffffff)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) +
                chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


# ---- scoring

def shots(folder: str) -> dict:
    return {os.path.basename(p): p for p in sorted(glob.glob(os.path.join(folder, "[0-9][0-9]_*.png")))}


def newest_base() -> str:
    dirs = sorted(d for d in glob.glob(os.path.join(BASE_ROOT, "*")) if os.path.isdir(d))
    if not dirs:
        raise SystemExit("no baseline in %s" % BASE_ROOT)
    return dirs[-1]


def compare(a: str, b: str, mask=None, diff=None) -> dict:
    wa, ha, ra = png_read(a)
    wb, hb, rb = png_read(b)
    if (wa, ha) != (wb, hb):
        return {"size": "%dx%d against %dx%d" % (wb, hb, wa, ha), "match": 0.0}
    rm = None
    if mask and os.path.exists(mask):
        wm, hm, rm = png_read(mask)
        if (wm, hm) != (wa, ha):
            rm = None
    changed = counted = 0
    x0, y0, x1, y1 = wa, ha, -1, -1
    out = []
    for y in range(ha):
        la, lb = ra[y], rb[y]
        lm = rm[y] if rm else None
        row = bytearray()
        for x in range(wa):
            skip = lm is not None and lm[x] != 0
            if not skip:
                counted += 1
            d = la[x] != lb[x] and not skip
            if d:
                changed += 1
                if x < x0:
                    x0 = x
                if x > x1:
                    x1 = x
                if y < y0:
                    y0 = y
                if y > y1:
                    y1 = y
            if diff:
                g = la[x] // 3
                row += bytes((255, 0, 0)) if d else bytes((g, g + 30 if skip else g, g))
        if diff:
            out.append(row)
    if diff:
        png_write(diff, wa, ha, out)
    r = {"match": 1.0 - changed / counted if counted else 1.0, "changed": changed, "counted": counted}
    if changed:
        r["box"] = (x0, y0, x1 - x0 + 1, y1 - y0 + 1)
    return r


def noise(run_a: str, run_b: str, mask_dir: str) -> int:
    os.makedirs(mask_dir, exist_ok=True)
    a, b = shots(run_a), shots(run_b)
    for name in sorted(set(a) & set(b)):
        wa, ha, ra = png_read(a[name])
        wb, hb, rb = png_read(b[name])
        if (wa, ha) != (wb, hb):
            print("%s: sizes differ, no mask" % name)
            continue
        rows, n = [], 0
        for y in range(ha):
            row = bytearray()
            for x in range(wa):
                v = 255 if ra[y][x] != rb[y][x] else 0
                n += v == 255
                row += bytes((v, v, v))
            rows.append(row)
        png_write(os.path.join(mask_dir, name), wa, ha, rows)
        print("%s: %d live pixels masked" % (name, n))
    return 0


def main(argv: list) -> int:
    def opt(name):
        return argv[argv.index(name) + 1] if name in argv and argv.index(name) + 1 < len(argv) else None
    takes = {"--base", "--diff", "--mask", "--noise"}
    rest = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] not in takes)]
    if "--noise" in argv:
        if not opt("--mask") or len(rest) < 1:
            sys.stderr.write("--noise RUN_A RUN_B --mask DIR\n")
            return 2
        return noise(opt("--noise"), rest[0], opt("--mask"))
    if not rest:
        sys.stderr.write(__doc__)
        return 2
    base = opt("--base") or newest_base()
    mask_dir = opt("--mask") or (os.path.join(base, "mask") if os.path.isdir(os.path.join(base, "mask")) else None)
    diff_dir = opt("--diff")
    if diff_dir:
        os.makedirs(diff_dir, exist_ok=True)
    b, n = shots(base), shots(rest[0])
    print("baseline %s, %d screenshots%s" % (os.path.relpath(base), len(b), ", mask " + mask_dir if mask_dir else ""))
    scores = []
    for name in sorted(set(b) | set(n)):
        if name not in n:
            print("  %-36s missing from the new set" % name)
            scores.append(0.0)
            continue
        if name not in b:
            print("  %-36s new, not in the baseline" % name)
            continue
        r = compare(b[name], n[name], os.path.join(mask_dir, name) if mask_dir else None,
                    os.path.join(diff_dir, name) if diff_dir else None)
        scores.append(r["match"])
        if "size" in r:
            print("  %-36s size changed: %s" % (name, r["size"]))
        elif r["changed"]:
            x, y, w, h = r["box"]
            print("  %-36s %8.4f %%  %6d px changed, inside %d,%d %dx%d" % (name, 100 * r["match"], r["changed"], x, y, w, h))
        else:
            print("  %-36s 100.0000 %%  identical" % name)
    score = 100.0 * sum(scores) / len(scores) if scores else 0.0
    same = sum(1 for s in scores if s == 1.0)
    print("SCORE %.4f %%: %d of %d screenshots identical" % (score, same, len(scores)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
