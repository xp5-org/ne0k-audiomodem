#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""listengui.py -- testrunnerapp's "SIP call monitor" window meshgui.py, tkinter for a desktop that is NOT a test node.

Joins the mesh conference receive-only (sipbridge.py listen) and shows meshgui's window: call ACTIVE /
DISCONNECTED, RX/TX bit/s, latency (ping), dropped RTP frames, and the Monitor audio toggle.
Works on Windows/macOS/Linux; needs numpy, sounddevice and tkinte.

    python listengui.py                                   # mesh conference 3000 on the external SIP server
    python listengui.py --to HOST[:PORT] --number 3000
    python listengui.py --to HOST:5060 --number 1000 --keypad      # dial an IVR and press its options

--keypad adds the numberpad to the window and makes the call sendrecv with telephone-event, because a receive-only
call cannot press keys. Keys reach the call through sipbridge's --dtmf-file.

Monitor audio OFF/ON flips sipbridge's --mute-file; the call and the audio device stay open.
meshgui.py is the one in prereqs/meshsip; it is not copied.
"""
import argparse
import atexit
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.join(HERE, "sipbridge.py")


def find_meshgui(hint):
    for d in ([hint] if hint else []) + [os.path.join(HERE, p, "prereqs", "meshsip") for p in
                                         ("..", "../..", "../../..", "../../../..")] + [HERE]:
        if os.path.isfile(os.path.join(d, "meshgui.py")):
            return os.path.abspath(d)
    sys.exit("listengui: meshgui.py not found (it lives in <project>/prereqs/meshsip); pass --meshgui DIR")


class Listener:
    """Owns the one sipbridge listen subprocess for the whole session; Monitor audio only flips its mute file."""

    def __init__(self, a, stats):
        self.a, self.stats, self.proc = a, stats, None
        self.mute = os.path.join(os.path.dirname(stats), "mute")
        open(self.mute, "w").close()                         # start muted, like meshgui's OFF button
        self.mod = None                                      # truthy while audio is ON: meshgui's button reads this
        self.source = f"conference {a.number} @ {a.to}"
        self.dtmf = os.path.join(os.path.dirname(stats), "dtmf") if a.keypad else None
        self.argv = [sys.executable, BRIDGE, "listen", "--to", a.to, "--number", a.number,
                     "--player", a.player, "--mute-file", self.mute, "--stats-file", stats,
                     *(["--dtmf-file", self.dtmf] if self.dtmf else [])]
        self.errlog = os.path.join(os.path.dirname(stats), "sipbridge.err")
        self.start()

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        """Place the call. Also redials after the far end hung up, which an IVR does when no option is keyed."""
        if self.alive():
            return
        if self.dtmf:
            open(self.dtmf, "w").close()
        try:
            os.remove(self.stats)                            # a dead call must not look fresh
        except OSError:
            pass
        self.proc = subprocess.Popen(self.argv, stdout=subprocess.DEVNULL, stderr=open(self.errlog, "w"))

    def stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None

    def toggle(self):
        if self.mod:
            open(self.mute, "w").close()
            self.mod = None
            return True, "off"
        try:
            os.remove(self.mute)
        except OSError:
            pass
        self.mod = "on"
        return True, "on: speakers"

    def close(self):
        self.stop()
        shutil.rmtree(os.path.dirname(self.stats), ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--to", default="127.0.0.1:15064", help="SIP server HOST[:PORT] (port defaults to 15064)")
    ap.add_argument("--number", default="3000", help="conference number (default 3000)")
    ap.add_argument("--player", default="auto", help="sipbridge --player when Monitor audio is ON")
    ap.add_argument("--meshgui", help="directory containing meshgui.py")
    ap.add_argument("--keypad", action="store_true", help="show a numberpad that sends DTMF into the call")
    a = ap.parse_args()
    if ":" not in a.to:
        a.to += ":15064"                                     # sipbridge splits HOST:PORT and dies on a bare host

    sys.path.insert(0, find_meshgui(a.meshgui))
    import meshgui

    if platform.system() == "Windows":
        def run(self):                                       # meshgui pings with Linux flags; Windows: -n 1 -w ms
            while True:
                try:
                    r = subprocess.run(["ping", "-n", "1", "-w", "1000", self.host], capture_output=True, text=True)
                    m = re.search(r"time[=<]\s*([\d.]+)\s*ms", r.stdout)
                    self.rtt = float(m.group(1)) if m else None
                except OSError:
                    self.rtt = None
                    return
                time.sleep(2)
        meshgui.Pinger.run = run

    stats_dir = tempfile.mkdtemp(prefix="listengui_")
    lis = Listener(a, os.path.join(stats_dir, "listen-conference_call.json"))
    atexit.register(lis.close)
    g = argparse.Namespace(stats_dir=stats_dir, node="listen", role="", prefix="mesh", direction="rx",
                           ping_host=a.to.rsplit(":", 1)[0], dtmf_file=lis.dtmf)
    app = meshgui.App(g)
    app.mon = lis
    if a.keypad:
        import tkinter as tk
        row = tk.Frame(app.root)
        row.grid(row=5, column=0, sticky="ew", pady=(6, 0))
        btn = tk.Button(row, font=("Helvetica", 13), pady=6)
        btn.pack(fill="x")

        def sync():
            btn.config(text="Hang up" if lis.alive() else "Call", bg="#e8a09a" if lis.alive() else "#9fe39f")
            app.root.after(400, sync)

        def hang_or_call():
            lis.stop() if lis.alive() else lis.start()
        btn.config(command=hang_or_call)
        sync()
    app.root.title(f"SIP call monitor - listening to conference {a.number}")
    app.note.config(text=app.mon.source)
    app.root.mainloop()
    lis.close()


if __name__ == "__main__":
    main()
