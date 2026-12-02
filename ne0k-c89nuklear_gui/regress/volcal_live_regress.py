#!/usr/bin/env python3
"""CALIBRATE VOLUME on a running c89 node: the control command, the OS mixer and the sweep end to end.

    volcal_live_regress.py <c89 binary> [workdir]

  refusals   loop: has no OS mixer: "not settable"; bad from= / steps=; the modem on
  sweep      on a PulseAudio / PipeWire null sink made for the test (module-null-sink, removed at the end): TX on the
             sink, RX on its monitor, so the sink's volume is the OS volume the sweep turns.  The reply carries the
             vol.* rows with every step heard, a gain span that follows the slider, a recommended volume, and the
             sink's volume put back afterwards; apply=1 leaves the recommended volume set
The null sink makes no sound; nothing else on the audio server changes.  Needs pactl and a running server: without
one the sweep case is reported as not run, and the script fails.
The numbers themselves are volcal_regress.py's: there the C analysis matches the Qt app's on the same audio."""
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from c89node import Node  # noqa: E402

BIN = os.path.abspath(sys.argv[1])
D = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="volcal_live_")
os.makedirs(D, exist_ok=True)
fails = []


def check(ok, what, detail=""):
    print(f"  {'PASS' if ok else 'FAIL'} {what}" + (f": {detail}" if detail else ""))
    if not ok:
        fails.append(what)
    return ok


def kv(lines):
    return dict(l.split("=", 1) for l in lines if "=" in l)


def sink_volume(name):
    out = subprocess.run(["pactl", "get-sink-volume", name], capture_output=True, text=True).stdout
    import re
    p = [int(x) for x in re.findall(r"(\d+)%", out)]
    return sum(p) / len(p) / 100.0 if p else None


w = os.path.join(D, "n")
shutil.rmtree(w, ignore_errors=True)
n = Node(BIN, w, 7391)

n.ok("AUDIO OPEN loop: loop:")
r = n.ctl("CALIBRATE VOLUME")
check(r[-1].startswith("ERR") and "not settable" in r[-1], "refusals: loop: has no OS mixer", r[-1])
r = n.ctl("CALIBRATE VOLUME from=0.9 to=0.5")
check(r[-1].startswith("ERR") and "from/to" in r[-1], "refusals: from > to", r[-1])
r = n.ctl("CALIBRATE VOLUME steps=40")
check(r[-1].startswith("ERR") and "steps 2..21" in r[-1], "refusals: steps", r[-1])
r = n.ctl("CALIBRATE VOLUME bogus=1")
check(r[-1].startswith("ERR CALIBRATE VOLUME"), "refusals: unknown key", r[-1])
n.ok("POWER ON")
r = n.ctl("CALIBRATE VOLUME")
check(r[-1].startswith("ERR") and "modem is on" in r[-1], "refusals: modem on", r[-1])
n.ok("POWER OFF")
n.ok("AUDIO CLOSE")

sink = f"ne0k_volcal_{os.getpid()}"
mod = None
if shutil.which("pactl"):
    p = subprocess.run(["pactl", "load-module", "module-null-sink", f"sink_name={sink}",
                        "sink_properties=device.description=ne0k-volcal-test"], capture_output=True, text=True)
    mod = p.stdout.strip() if p.returncode == 0 else None
if not mod:
    check(False, "sweep", "not run: no pactl / audio server to make a null sink on")
else:
    try:
        subprocess.run(["pactl", "set-sink-volume", sink, "65%"], check=True)
        n.ok(f"AUDIO OPEN pulse:{sink}.monitor pulse:{sink}")
        r = n.ctl("CALIBRATE VOLUME from=0.3 to=1.0 steps=5")
        d = kv(r)
        steps = [k for k in d if k.startswith("vol.step")]
        heard = [k for k in steps if "heard=no" not in d[k]]
        try:
            span = float(d.get("vol.control_db", "0"))
        except ValueError:
            span = 0.0
        back = sink_volume(sink)
        check(r[-1] == "OK" and d.get("vol.ok") == "yes" and len(steps) == 5 and len(heard) == 5 and span > 6.0
              and "vol.rec_volume" in d and back is not None and abs(back - 0.65) < 0.011
              and d.get("vol.applied", "").startswith("no (restored"),
              "sweep: restore", f"{len(heard)}/{len(steps)} steps heard, control_db {span}, rec_volume "
              f"{d.get('vol.rec_volume')}, verdict {d.get('vol.verdict')}, sink back at {back}, applied {d.get('vol.applied')}")
        if r[-1] != "OK" or os.environ.get("VC_VERBOSE"):
            print("\n".join("    " + l for l in r))
        r = n.ctl("CALIBRATE VOLUME from=0.3 to=1.0 steps=3 apply=1")
        d = kv(r)
        back = sink_volume(sink)
        try:
            rv = float(d.get("vol.rec_volume", "-1"))
        except ValueError:
            rv = -1.0
        check(r[-1] == "OK" and rv >= 0 and back is not None and abs(back - rv) < 0.011 and d.get("vol.applied") == f"{rv:.2f}",
              "sweep: apply=1", f"rec_volume {rv}, sink now {back}, applied {d.get('vol.applied')}")
        n.ok("AUDIO CLOSE")
    finally:
        subprocess.run(["pactl", "unload-module", mod], capture_output=True)
n.stop()
print("PASS" if not fails else f"FAIL ({len(fails)}): {', '.join(fails)}")
sys.exit(1 if fails else 0)
