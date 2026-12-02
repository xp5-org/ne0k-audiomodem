#!/usr/bin/env python3
"""The c89 main window against ui/main.uischema.json, the definition that says where every element goes.

    python3 regress/layout_regress.py <ne0k-nuklear binary> [--dump] [--port 7583] [--display :82]

The GUI runs on its own Xvfb display with --control-port.  LAYOUT lists every named widget of the last frame drawn
with the window it is drawn in; each centre tab is clicked with xdotool on the real window and listed the same way.
ui_main.drawn_layout reads what a frame draws from the definition, the same file ui_check.py holds main.c to.  Per
region and centre tab the names drawn there must be the names defined, in the definition's order: a widget drawn
where the definition does not put it fails, so does a defined one that is missing, unless its options.when says the
state it is drawn in.  An element with options.c89 false is not expected.
One 'CHECK <region> ok|FAIL' line per region and tab, then 'LAYOUT PASS' or 'LAYOUT FAIL'; exit 1 on any FAIL.
--dump prints what is drawn per region instead, to compare with the definition by eye."""
import argparse
import difflib
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ui_main  # noqa: E402

DEF_FILE = "ui/main.uischema.json"


def matches(got, want):
    """'' when got is want in order, the optional entries allowed to be absent; else what differs"""
    listed = [n for n, _ in want]
    stray = [n for n in got if n not in listed]
    if stray:
        return f"{', '.join(stray)} drawn here but {DEF_FILE} does not put {'it' if len(stray) == 1 else 'them'} here"
    i = 0
    for name, opt in want:
        if i < len(got) and got[i] == name:
            i += 1
        elif not opt:
            if name in got:
                return f"{name} out of order: drawn {got}"
            return f"{name} is defined but not drawn"
    if i < len(got):
        extra = got[i]
        return f"{extra} is drawn here but {DEF_FILE} does not put it here" + (
            "" if extra not in [n for n, _ in want] else " (out of order)")
    return ""


def merge(a, b):
    """two listings of one region at two scroll positions, each in drawing order, in one list that keeps both orders.
    They are not plain overlapping slices: a section's header button is listed while its group is still below the
    fold and laid out by no one, so a later listing slots that group's rows in between headers already seen"""
    out = []
    for op, i1, i2, j1, j2 in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
        out += a[i1:i2] if op == "equal" else a[i1:i2] + [n for n in b[j1:j2] if n not in a]
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("bin")
    ap.add_argument("--dump", action="store_true")
    ap.add_argument("--port", type=int, default=7583)
    ap.add_argument("--display", default=":82")
    a = ap.parse_args()
    for tool in ("Xvfb", "xdotool"):
        if not shutil.which(tool):
            print(f"CHECK tool {tool} FAIL not on PATH\nLAYOUT FAIL")
            return 1
    want = ui_main.drawn_layout()
    home = tempfile.mkdtemp(prefix="layout_")
    env = dict(os.environ, DISPLAY=a.display, HOME=home, NE0K_CONTROL="")
    xv = subprocess.Popen(["Xvfb", a.display, "-screen", "0", "1280x800x24", "-nolisten", "tcp"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    gui = subprocess.Popen([a.bin, "--control-port", str(a.port), "--control-bind", "127.0.0.1"], cwd=home, env=env,
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    bad = []

    def ctl(cmd):
        for _ in range(60):
            try:
                s = socket.create_connection(("127.0.0.1", a.port), timeout=10)
                break
            except OSError:
                time.sleep(0.25)
        f = s.makefile("rw")
        f.readline()
        f.write(cmd + "\n")
        f.flush()
        out = []
        while True:
            line = f.readline().rstrip("\n")
            if not line or line == "OK" or line.startswith("ERR"):
                break
            out.append(line)
        s.close()
        return out

    def drawn():
        per, st, rects = {}, {}, {}
        for line in ctl("LAYOUT"):
            p = line.split(" ", 2)
            if p[1] == "@state":
                st = dict(kv.split("=") for kv in p[2].split(" ")[2:])
                continue
            per.setdefault(p[1], []).append(p[2])
        for line in ctl("UI"):
            p = line.split(" ")
            if p[1] != "@state":
                rects.setdefault(" ".join(p[1:-4]), tuple(float(v) for v in p[-4:]))
        return per, st, rects

    def xd(*args):
        return subprocess.run(["xdotool", *args], capture_output=True, text=True, env=dict(env), timeout=15).stdout.strip()

    try:
        wid, t0 = "", time.time()
        while not wid and time.time() - t0 < 15:
            time.sleep(0.3)
            wid = (xd("search", "--name", "NE0K Modem").split() or [""])[0]
        if not wid:
            print("CHECK window FAIL not up\nLAYOUT FAIL")
            return 1
        xd("windowmove", wid, "0", "0")
        time.sleep(1.5)
        centre = sorted({r for r, t in want if t is not None})
        tabs = [n for r in centre for n, _ in want[(r, None)]]
        seen = {}
        per, st, rects = drawn()
        for k, tab in enumerate(tabs):
            if k:
                x, y, w, h = rects[tab]
                xd("mousemove", "--window", wid, str(int(x + w / 2)), str(int(y + h / 2)))
                time.sleep(0.15)
                xd("click", "--window", wid, "1")
                time.sleep(0.8)
                per, st, rects = drawn()
            if int(st.get("tab", -1)) != k:
                bad.append(f"tab {tab}")
                print(f"CHECK tab {tab} FAIL click did not select it (tab={st.get('tab')})")
                continue
            for win, names in per.items():
                if win in centre:
                    heads = [n for n in names if n in tabs]
                    seen[(win, None)] = heads
                    seen[(win, tab)] = [n for n in names if n not in tabs]
                else:
                    seen.setdefault((win, None), names)
        # a folding section is a group, and Nuklear lays out no group wholly below a window's visible part: a region
        # that falls short is wheeled down over its first widget, each position's names merged in order, then back up
        for (win, tab), names in list(seen.items()):
            if tab is not None or win in centre or (win, None) not in want or not matches(names, want[(win, None)]):
                continue
            per, st, rects = drawn()
            first = next((n for n in per.get(win, []) if n in rects), None)
            if not first:
                continue
            x, y, w, h = rects[first]
            xd("mousemove", "--window", wid, str(int(x + w / 2)), str(int(y + h / 2)))
            got, steps, prev = list(per.get(win, [])), 0, (list(per.get(win, [])), dict(rects))
            for _ in range(60):
                xd("click", "--window", wid, "5")
                time.sleep(0.3)
                p2, _, r2 = drawn()
                now = p2.get(win, [])
                steps += 1
                if not now or (now, {n: r2.get(n) for n in now}) == (prev[0], {n: prev[1].get(n) for n in prev[0]}):
                    break                                   # nothing moved: the bottom
                got, prev = merge(got, now), (now, r2)
            for _ in range(steps):
                xd("click", "--window", wid, "4")
            time.sleep(0.5)
            print(f"{win}: scrolled {steps} wheel steps, {len(got)} names")
            seen[(win, None)] = got
        if a.dump:
            for (win, tab), names in seen.items():
                print(f"{win}{' / ' + tab if tab else ''}: {json.dumps(names)}")
            return 0
        for key in sorted(set(want) | set(seen), key=lambda k: (k[0], k[1] or "")):
            label = key[0] + (f" / {key[1]}" if key[1] else "")
            if key not in want:
                bad.append(label)
                print(f"CHECK {label} FAIL window not in {DEF_FILE}: {seen[key]}")
                continue
            why = matches(seen.get(key, []), want[key])
            print(f"CHECK {label} {'FAIL ' + why if why else 'ok'}")
            if why:
                bad.append(label)
    finally:
        gui.terminate()
        try:
            gui.wait(5)
        except subprocess.TimeoutExpired:
            gui.kill()
        xv.terminate()
        shutil.rmtree(home, ignore_errors=True)
    print("LAYOUT FAIL" if bad else "LAYOUT PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
