#!/usr/bin/env python3
"""output.sample_rate and output.tx_channels on the c89 node, as the Qt app's Session takes them at the next audio open.

    audio_out_regress.py <c89 binary> [workdir]

Each case runs a headless node on the control port, sends one CSS packet into a file: sink and reads the WAV back:
  channels-both     tx_channels both: a mono WAV, as Qt's pulse sink opens one channel for both
  channels-left     tx_channels left: a stereo WAV, the packet on the left channel, the right one silent, and the
                    audio open line says so
  channels-right    the same on the right channel
  channels-iq       an I/Q sink, file:X.wav/iq, is never spread: its two channels stay I and Q
  rate-44100        sample_rate 44100: the engine reopens at 44100, the WAV header says 44100, and a second node at
                    44100 reading that WAV decodes the packet
  rate-io-type      sample_rate 44100 with a gr: device, the GNU Radio medium: the session stays at 48000, appconfig.sample_rate
Exit 0 = every case passed."""
import os
import shutil
import sys
import tempfile
import time
import wave

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from c89node import Node  # noqa: E402

BIN = os.path.abspath(sys.argv[1])
D = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="audio_out_")
os.makedirs(D, exist_ok=True)
PORT = [7310]
fails = []


def node(name):
    PORT[0] += 1
    w = os.path.join(D, name)
    shutil.rmtree(w, ignore_errors=True)
    return Node(BIN, w, PORT[0])


def check(ok, what, detail=""):
    print(f"  {'PASS' if ok else 'FAIL'} {what}" + (f": {detail}" if detail else ""))
    if not ok:
        fails.append(what)
    return ok


def read_wav(path):
    with wave.open(path) as w:
        n, ch, fs = w.getnframes(), w.getnchannels(), w.getframerate()
        x = np.frombuffer(w.readframes(n), "<i2").astype(np.float64) / 32768.0
    return fs, ch, x.reshape(-1, ch)


def send_css(n, sets, rx, tx, text="hello audio out"):
    """settings, AUDIO OPEN rx tx, CSS on, one packet out; -> (log lines since the open, airtime)"""
    for k, v in sets.items():
        n.ok(f"SET {k} {v}")
    m = n.mark()
    n.ok(f"AUDIO OPEN {rx} {tx}")
    n.ok("SET general.modem css"); n.ok("POWER ON"); time.sleep(1)
    m2 = n.mark()
    n.ok(f"SEND {text}")
    hit = n.wait_log(r"TX CSS packet: \d+ B, ([0-9.]+) s on air", 20, m2)
    air = float(hit[1].split(" s on air")[0].split()[-1]) if hit else 0.0
    time.sleep(air + 1.5)
    n.ok("AUDIO CLOSE")
    time.sleep(0.5)
    return [l for _, l in n.lines_since(m)], air


def rms(v):
    return float(np.sqrt(np.mean(v * v))) if len(v) else 0.0


def case_channels(mode):
    n = node(f"ch_{mode}")
    wav = os.path.join(D, f"ch_{mode}.wav")
    lines, air = send_css(n, {"output.tx_channels": mode}, "null:", f"file:{wav}")
    n.stop()
    fs, ch, x = read_wav(wav)
    opened = [l for l in lines if l.startswith("audio open:")]
    if mode == "both":
        check(ch == 1 and rms(x[:, 0]) > 1e-3 and air > 0, f"channels-{mode}", f"{ch} channel(s), rms {rms(x[:, 0]):.4f}")
    else:
        on, off = (0, 1) if mode == "left" else (1, 0)
        said = any(f"TX on the {mode} channel only" in l for l in opened)
        check(ch == 2 and rms(x[:, on]) > 1e-3 and rms(x[:, off]) == 0.0 and said, f"channels-{mode}",
              f"{ch} channels, rms on {rms(x[:, on]):.4f} off {rms(x[:, off]):.6f}, open line says so {said}")


def case_iq():
    n = node("ch_iq")
    wav = os.path.join(D, "ch_iq.wav")
    lines, air = send_css(n, {"output.tx_channels": "left"}, "null:", f"file:{wav}/iq")
    n.stop()
    fs, ch, x = read_wav(wav)
    spread = any("channel only" in l for l in lines if l.startswith("audio open:"))
    check(ch == 2 and rms(x[:, 0]) > 1e-3 and rms(x[:, 1]) > 1e-3 and not spread, "channels-iq",
          f"I rms {rms(x[:, 0]):.4f} Q rms {rms(x[:, 1]):.4f}, spread {spread}")


def case_rate():
    n = node("rate44")
    wav = os.path.join(D, "rate44.wav")
    text = "forty-four one"
    lines, air = send_css(n, {"output.sample_rate": 44100, "general.node_id": 1, "general.peer_id": 2},
                          "null:", f"file:{wav}", text=text)
    n.stop()
    fs, ch, x = read_wav(wav)
    reopened = any("sample rate 44100 Hz" in l for l in lines)
    at = any(l.startswith("audio open:") and "@ 44100 Hz" in l for l in lines)
    r = node("rate44rx")
    for k, v in {"output.sample_rate": 44100, "general.node_id": 2, "general.peer_id": 1}.items():
        r.ok(f"SET {k} {v}")
    m = r.mark()
    r.ok(f"AUDIO OPEN file:{wav} null:"); r.ok("SET general.modem css"); r.ok("POWER ON")
    hit = r.wait_log(r"RX ok \(CSS\)", air + 25, m)
    got = r.wait_log(r"\b" + text.replace("-", r"\-"), 1, m) if hit else None
    r.stop()
    check(fs == 44100 and reopened and at and hit is not None, "rate-44100",
          f"WAV {fs} Hz, engine reopened {reopened}, open at 44100 {at}, 44100 node decoded it {hit is not None}"
          + (f" ({hit[1][:90]})" if hit else ""))


def case_io_type():
    # a gr: device, the GNU Radio medium, keeps 48000 with sample_rate 44100: a listener stands in for the node
    import socket, threading
    ls = socket.socket(); ls.bind(("127.0.0.1", 0)); ls.listen(2)
    port = ls.getsockname()[1]
    conns = []

    def serve():
        while True:
            try:
                c, _ = ls.accept()
            except OSError:
                return
            conns.append(c)
            threading.Thread(target=lambda c=c: [None for _ in iter(lambda: c.recv(65536), b"")], daemon=True).start()
    threading.Thread(target=serve, daemon=True).start()
    n = node("rate_gr")
    n.ok("SET output.sample_rate 44100")
    m = n.mark()
    n.ok(f"AUDIO OPEN gr:127.0.0.1:{port} gr:127.0.0.1:{port}")
    time.sleep(0.5)
    lines = [l for _, l in n.lines_since(m)]
    n.ok("AUDIO CLOSE"); time.sleep(0.3)
    n.stop()
    ls.close()
    for c in conns:
        c.close()
    at = any(l.startswith("audio open:") and "@ 48000 Hz" in l for l in lines)
    check(at, "rate-io-type", "a gr: device keeps 48000" if at else "; ".join(l for l in lines if "audio open" in l))


print(f"audio_out_regress: {BIN}  workdir {D}")
for mode in ("both", "left", "right"):
    case_channels(mode)
case_iq()
case_rate()
case_io_type()
print("PASS" if not fails else f"FAIL ({len(fails)}): {', '.join(fails)}")
sys.exit(1 if fails else 0)
