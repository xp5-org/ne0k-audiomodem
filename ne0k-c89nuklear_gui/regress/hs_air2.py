"""Real-time two-node air for c89 headless instances over cmd: pipes.
usage: hs_air2.py DIR (started by hs_link_live.py) [gain_db] [noise_dbfs] [rt60]
Node X: rx 'cmd:cat DIR/rxX', tx 'cmd:python3 hs_air2.py --copy DIR/txX'  (X = A, B; 4 KB pipes, see --copy).  s16le mono 48 kHz.
Each node hears the other through gain + reverb + room noise; its own TX is not fed back (the c89 own-window mute
then only sees noise, like a speaker/mic pair whose echo is below the floor)."""
import os, sys, time, fcntl
F_SETPIPE_SZ = 1031
if len(sys.argv) > 2 and sys.argv[1] == "--copy":
    # TX side of a node: `cmd:python3 hs_air2.py --copy DIR/txX`.  c89's cmd: TX is unpaced (the pipe's back-pressure paces
    # it), so `cat > fifo` would hold two full 64 KB pipes (~1.4 s plus cat's block) between the node and the air -- far
    # more latency than a sound card.  4 KB pipes here keep it under ~0.1 s, sound-card scale.
    try: fcntl.fcntl(0, F_SETPIPE_SZ, 4096)
    except OSError: pass
    out = os.open(sys.argv[2], os.O_WRONLY)
    try: fcntl.fcntl(out, F_SETPIPE_SZ, 4096)
    except OSError: pass
    while True:
        b = os.read(0, 1920)
        if not b: break
        while b: b = b[os.write(out, b):]
    sys.exit(0)
import numpy as np
from scipy.signal import lfilter
D = sys.argv[1]; G = float(sys.argv[2]) if len(sys.argv) > 2 else -20; NZ = float(sys.argv[3]) if len(sys.argv) > 3 else -70
RT = float(sys.argv[4]) if len(sys.argv) > 4 else 0.08
FS, BLK = 48000, 960
for n in ("txA", "rxA", "txB", "rxB"):
    p = os.path.join(D, n)
    if not os.path.exists(p): os.mkfifo(p)
fd = {n: os.open(os.path.join(D, n), os.O_RDWR) for n in ("txA", "rxA", "txB", "rxB")}
for f in fd.values():
    try: fcntl.fcntl(f, F_SETPIPE_SZ, 4096)
    except OSError: pass
rng = np.random.default_rng(1)
def mkir():
    n = int(RT * FS); t = np.arange(n) / FS
    tail = rng.standard_normal(n) * np.exp(-6.9 * t / RT); tail[0] = 0
    ir = tail / np.sqrt(np.sum(tail ** 2)) * 10 ** (-12 / 20); ir[0] = 1.0       # reverb 12 dB under the direct path
    return ir / np.sqrt(np.sum(ir ** 2)) * 10 ** (G / 20)
irs = {"A": mkir(), "B": mkir()}; zi = {k: np.zeros(len(v) - 1) for k, v in irs.items()}
def rd(f, n):
    b = b""
    while len(b) < 2 * n:
        b += os.read(f, 2 * n - len(b))
    return np.frombuffer(b, "<i2").astype(np.float64) / 32768
t0 = time.monotonic(); k = 0; rec = {"A": [], "B": []}
log = open(os.path.join(D, "air.log"), "w")
while True:
    a, b = rd(fd["txA"], BLK), rd(fd["txB"], BLK)
    ya, zi["B"] = lfilter(irs["B"], [1.0], b, zi=zi["B"])           # what A hears: B's TX
    yb, zi["A"] = lfilter(irs["A"], [1.0], a, zi=zi["A"])
    for y, n in ((ya, "rxA"), (yb, "rxB")):
        y = y + rng.standard_normal(BLK) * 10 ** (NZ / 20)
        os.write(fd[n], (np.clip(y, -1, 1) * 32767).astype("<i2").tobytes())
    k += 1
    if k % 250 == 0:
        log.write(f"{k * BLK / FS:7.1f}s (wall {time.monotonic() - t0:7.1f}s) txA rms {20*np.log10(np.sqrt(np.mean(a**2))+1e-12):6.1f} txB rms {20*np.log10(np.sqrt(np.mean(b**2))+1e-12):6.1f}\n"); log.flush()
    dt = t0 + k * BLK / FS - time.monotonic()
    if dt > 0: time.sleep(dt)
