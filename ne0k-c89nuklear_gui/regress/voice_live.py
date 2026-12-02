"""VOCODER-7e: the voice channel between two c89 headless nodes, live, over hs_air2.py.

    python3 regress/voice_live.py <ne0k-nuklear> <voctool> <codebook> <speech.wav> [work dir] [--mode 700b] [--bare]
            [--max-s 12]
    (from ne0k-c89nuklear_gui/; speech.wav is 8 kHz mono 16-bit, the golden tv_show_in.wav or the talk file
    voc_stt_regress.py --talk writes)

Node A talks: voice.mic_device file:<the first --max-s seconds of the clip, 0 all of it>, voice.talk open.  Node B
listens: voice.phones_device file:<out.wav>.  WORK/heard.wav is B's recording cut to A's microphone timeline, as long
as the microphone file, for voc_stt_regress.py --air to score.
Both run ofdm_only point to point on hs_air2.py's channel.  --bare turns voice.mode_byte off on both ends.
L1  the link comes up and A's VOICE status counts superframes sent
L2  B receives at least 95% of what A sent, with at most 2 played as lost
L3  B's headphones, aligned on voctool's decode of the same speech, match it: correlation at least 0.9
PASS = all of them."""
import os, subprocess, sys, tempfile, time, wave  # noqa: E401

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "regress"))
from c89node import Node  # noqa: E402


def free_port():
    import socket
    s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close()
    return p


args = [a for a in sys.argv[1:] if not a.startswith("--")]
MODE = sys.argv[sys.argv.index("--mode") + 1] if "--mode" in sys.argv else "700b"
MAXS = float(sys.argv[sys.argv.index("--max-s") + 1]) if "--max-s" in sys.argv else 12.0
args = [a for i, a in enumerate(sys.argv[1:], 1) if not a.startswith("--") and sys.argv[i - 1] not in ("--mode", "--max-s")]
BARE = "--bare" in sys.argv
BIN, TOOL, CB, CLIP = (os.path.abspath(a) for a in args[:4])
D = os.path.abspath(args[4]) if len(args) > 4 else tempfile.mkdtemp(prefix="voice_live_")
os.makedirs(D, exist_ok=True)
fails = []


def result(tag, ok, text):
    print("%s %s %s" % (tag, "PASS" if ok else "FAIL", text), flush=True)
    if not ok:
        fails.append(tag)


def read_wav(p):
    with wave.open(p, "rb") as w:
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32768.0


def voice(n):
    r = n.ctl("VOICE")
    line = next((l for l in r if l.startswith("voice=")), "")
    return dict(kv.split("=", 1) for kv in line.split() if "=" in kv)


# the clip as A's microphone, and the codec's own decode of it for L3
x = read_wav(CLIP)
if MAXS > 0:
    x = x[:int(MAXS * 8000)]
mic = os.path.join(D, "mic.wav")
with wave.open(mic, "wb") as w:
    w.setnchannels(1); w.setsampwidth(2); w.setframerate(8000)
    w.writeframes(np.round(x * 32767).astype("<i2").tobytes())
subprocess.run([TOOL, "enc", mic, MODE, os.path.join(D, "ref.n0k"), "--codebook", CB], check=True, capture_output=True)
subprocess.run([TOOL, "dec", os.path.join(D, "ref.n0k"), os.path.join(D, "ref.wav"), "--codebook", CB, "--f32",
                os.path.join(D, "ref.f32")], check=True, capture_output=True)
ref = np.fromfile(os.path.join(D, "ref.f32"), "<f4").astype(np.float64)

for f in ("txA", "rxA", "txB", "rxB"):
    if not os.path.exists(os.path.join(D, f)):
        os.mkfifo(os.path.join(D, f))
airpy = os.path.join(HERE, "regress", "hs_air2.py")
if not os.path.exists(os.path.join(D, "air.py")):
    os.symlink(airpy, os.path.join(D, "air.py"))
air = subprocess.Popen([sys.executable, airpy, D], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(1.0)
out = os.path.join(D, "out.wav")
common = {"general.modem": "ofdm_only", "general.keyup_tone": "False", "voice.enabled": "True", "voice.mode": MODE,
          "voice.codebook": CB, "voice.talk": "open", "voice.playout_ms": 3000, "voice.mode_byte": "False" if BARE else "True"}
nodes = {}
try:
    for nm, nid, peer, kv in (("A", 1, 2, {"voice.mic_device": "file:" + mic, "voice.phones_device": "null:"}),
                              ("B", 2, 1, {"voice.mic_device": "null:", "voice.phones_device": "file:" + out})):
        nd = Node(BIN, D, free_port())
        for k, v in dict(common, **{"general.node_id": nid, "general.peer_id": peer}).items():
            nd.ok(f"SET {k} {v}")
        nodes[nm] = nd
    A, B = nodes["A"], nodes["B"]
    # A talks from the moment its channel opens: hold its microphone until the link is up
    A.ok("SET voice.enabled False")
    for nm, nd in nodes.items():
        nd.ok(f'AUDIO OPEN "cmd:cat rx{nm}" "cmd:python3 air.py --copy tx{nm}"')
        nd.ok("POWER ON")
    t0 = time.time()
    while time.time() - t0 < 180 and not all(nd.info().get("ofdm.link") == "up" for nd in nodes.values()):
        time.sleep(2)
    up = all(nd.info().get("ofdm.link") == "up" for nd in nodes.values())
    if up:
        A.ok("SET voice.enabled True")
        time.sleep(1.0)
        t1 = time.time()
        while time.time() - t1 < 60 + len(x) / 8000.0 and float(voice(A).get("sent", 0)) < len(ref) / 2560 + 2:
            time.sleep(1)
        time.sleep(12)                            # the link's last frames, and B's playout
    va, vb = voice(A), voice(B)
    result("L1", up and int(va.get("sent", 0)) > 0, "link %s after %.0f s, A: %s" % ("up" if up else "NOT up", time.time() - t0, va))
    sent, got, lost = int(va.get("sent", 0)), int(vb.get("received", 0)), int(vb.get("lost", 0))
    result("L2", sent > 0 and got >= 0.95 * sent and lost <= 2, "A sent %d superframes, B received %d, played %d as lost" % (sent, got, lost))
    B.ok("POWER OFF")                             # closes the headphones file
    time.sleep(0.5)
finally:
    for nd in nodes.values():
        nd.stop()
    air.terminate()

y = read_wav(out) if os.path.exists(out) else np.zeros(0)
corr, lag = 0.0, None
if len(y) > len(ref):
    best = None
    for k in range(0, len(y) - len(ref) + 1, 80):  # coarse: every half frame, then refine around the best
        seg = y[k:k + len(ref)]
        c = float(np.dot(seg, ref)) / (np.linalg.norm(seg) * np.linalg.norm(ref) + 1e-12)
        if best is None or c > best[0]:
            best = (c, k)
    for k in range(max(0, best[1] - 80), min(len(y) - len(ref), best[1] + 80) + 1):
        seg = y[k:k + len(ref)]
        c = float(np.dot(seg, ref)) / (np.linalg.norm(seg) * np.linalg.norm(ref) + 1e-12)
        if c > best[0]:
            best = (c, k)
    corr, lag = best
heard = np.zeros(len(x))
if lag is not None:                               # B's recording on A's microphone timeline
    seg = y[lag:lag + len(x)]
    heard[:len(seg)] = seg
with wave.open(os.path.join(D, "heard.wav"), "wb") as w:
    w.setnchannels(1); w.setsampwidth(2); w.setframerate(8000)
    w.writeframes(np.round(np.clip(heard, -1, 32767 / 32768.0) * 32767).astype("<i2").tobytes())
result("L3", corr >= 0.9, "headphones %.1f s, aligned at %s s, correlation %.3f with the codec's own decode" % (
    len(y) / 8000.0, None if lag is None else round(lag / 8000.0, 2), corr))
print("VOICE %s" % ("PASS" if not fails else "FAIL " + " ".join(fails)))
sys.exit(1 if fails else 0)
