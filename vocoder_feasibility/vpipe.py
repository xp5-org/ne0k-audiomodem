"""Milestone 1: codec2 bits through frames, decode, score against the original.

usage: vpipe.py WAV OUTDIR C2BIN_DIR [--transport none|file]
Writes OUTDIR/<mode>.bit, <mode>.wav, scores.json. Bit rate is measured from the file size.
The transport hook is where the modem self-loop goes; none passes the frames straight back.
"""
import json
import os
import subprocess
import sys

import numpy as np
import soundfile as sf
from pystoi import stoi

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vframes

# codec2 file frames are padded to whole bytes: 700C is 28 bits in 4 bytes, 1300 is 52 bits in 7.
# Only the real bits go on air, so they are packed tight before framing and padded again after.
MODES = {"700C": (28, 4), "1300": (52, 7)}


def tight(data, bits, nbytes):
    out = 0
    n = 0
    for i in range(0, len(data), nbytes):
        fr = int.from_bytes(data[i:i + nbytes], "big") >> (nbytes * 8 - bits)
        out = (out << bits) | fr
        n += 1
    tot = n * bits
    pad = (-tot) % 8
    return (out << pad).to_bytes((tot + pad) // 8, "big"), n


def loose(data, bits, nbytes, n):
    tot = int.from_bytes(data, "big") >> ((len(data) * 8) - n * bits)
    out = b""
    for i in range(n - 1, -1, -1):
        fr = (tot >> (i * bits)) & ((1 << bits) - 1)
        out += (fr << (nbytes * 8 - bits)).to_bytes(nbytes, "big")
    return out


def run(wav, out, c2dir):
    os.makedirs(out, exist_ok=True)
    x, sr = sf.read(wav, dtype="int16")
    assert sr == 8000 and x.ndim == 1, "need 8 kHz mono"
    raw = os.path.join(out, "in.raw")
    x.tofile(raw)
    secs = len(x) / 8000.0
    res = {"seconds": secs, "modes": {}}
    for m in MODES:
        bit = os.path.join(out, m + ".bit")
        subprocess.check_call([os.path.join(c2dir, "c2enc"), m, raw, bit])
        fdata = open(bit, "rb").read()
        bits, nbytes = MODES[m]
        data, nfr = tight(fdata, bits, nbytes)
        frames = vframes.pack(data)
        back, missing, bad = vframes.unpack(frames)
        assert back == data and not missing and not bad
        back = loose(back, bits, nbytes, nfr)
        assert back == fdata, "tight packing changed the stream"
        rx = os.path.join(out, m + ".rx.bit")
        open(rx, "wb").write(back)
        dec = os.path.join(out, m + ".raw")
        subprocess.check_call([os.path.join(c2dir, "c2dec"), m, rx, dec])
        direct = os.path.join(out, m + ".direct.raw")
        subprocess.check_call([os.path.join(c2dir, "c2dec"), m, bit, direct])
        y = np.fromfile(dec, dtype=np.int16)
        assert open(dec, "rb").read() == open(direct, "rb").read(), "transport changed audio"
        sf.write(os.path.join(out, m + ".wav"), y, 8000)
        n = min(len(x), len(y))
        best = max((stoi(x[:n - d].astype(float), y[d:n].astype(float), 8000, extended=False), d)
                   for d in range(0, 400, 20)) if n > 8000 else (0, 0)
        res["modes"][m] = {"file_bytes": len(fdata), "air_bytes": len(data), "bps": nfr * bits / secs, "frames": len(frames),
                           "stoi": round(best[0], 3), "delay_samples": best[1]}
    json.dump(res, open(os.path.join(out, "scores.json"), "w"), indent=1)
    print(json.dumps(res, indent=1))
    for m, r in res["modes"].items():
        nominal = int(m.rstrip("C"))
        assert abs(r["bps"] - nominal) / nominal < 0.02, "%s rate %.0f off nominal" % (m, r["bps"])
    print("VPIPE PASS")


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3])
