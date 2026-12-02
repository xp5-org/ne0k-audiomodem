"""Make and check the vocoder byte stream that the modem hop carries.

usage: vstream.py prep   WAV OUTDIR C2DIR MODE          writes OUTDIR/MODE.air and MODE.meta.json
       vstream.py verify WAV OUTDIR C2DIR MODE RXFILE   decodes the received bytes and scores them

The air file is the codec2 bitstream with only the real bits per frame, packed tight, so its
size over the clip length is the true vocoder rate.
"""
import json
import os
import subprocess
import sys

import numpy as np
import soundfile as sf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vpipe

wav, out, c2dir, mode = sys.argv[2:6]
os.makedirs(out, exist_ok=True)
bits, nbytes = vpipe.MODES[mode]
x, sr = sf.read(wav, dtype="int16")
assert sr == 8000 and x.ndim == 1
raw = os.path.join(out, "in.raw")
x.tofile(raw)
secs = len(x) / 8000.0
fbit = os.path.join(out, mode + ".bit")
if sys.argv[1] == "prep":
    subprocess.check_call([os.path.join(c2dir, "c2enc"), mode, raw, fbit])
    air, nfr = vpipe.tight(open(fbit, "rb").read(), bits, nbytes)
    open(os.path.join(out, mode + ".air"), "wb").write(air)
    meta = {"mode": mode, "frames": nfr, "air_bytes": len(air), "seconds": secs, "bps": nfr * bits / secs}
    json.dump(meta, open(os.path.join(out, mode + ".meta.json"), "w"))
    print("STREAM PREP %s frames=%d air_bytes=%d bps=%.1f" % (mode, nfr, len(air), meta["bps"]))
else:
    from pystoi import stoi
    meta = json.load(open(os.path.join(out, mode + ".meta.json")))
    rx = open(sys.argv[6], "rb").read()
    fdata = vpipe.loose(rx, bits, nbytes, meta["frames"])
    open(os.path.join(out, mode + ".rx.bit"), "wb").write(fdata)
    dec = os.path.join(out, mode + ".hop.raw")
    subprocess.check_call([os.path.join(c2dir, "c2dec"), mode, os.path.join(out, mode + ".rx.bit"), dec])
    direct = os.path.join(out, mode + ".direct.raw")
    subprocess.check_call([os.path.join(c2dir, "c2dec"), mode, fbit, direct])
    same = open(dec, "rb").read() == open(direct, "rb").read()
    y = np.fromfile(dec, dtype=np.int16)
    sf.write(os.path.join(out, mode + ".hop.wav"), y, 8000)
    n = min(len(x), len(y)) - 500
    best = max(stoi(x[:n - d].astype(float), y[d:n].astype(float), 8000, extended=False) for d in range(0, 400, 40))
    print("STREAM VERIFY %s identical_to_direct=%d stoi=%.3f" % (mode, int(same), best))
    print("STREAM PASS" if same else "STREAM FAIL decode differs from direct")
    sys.exit(0 if same else 1)
