"""ui_view.py: where every box and text of the c89 main window sits, and which texts do not fit their box.

    python3 ui_view.py --launch BIN OUT [--size 1280x800] [--display :86] [--port 7586]
        start the GUI on its own Xvfb display, capture the front screen and each centre tab into OUT
    python3 ui_view.py --port 5555 OUT
        capture a GUI already running with --control-port 5555, as it is now
    python3 ui_view.py OUT            a window: the screenshot with the boxes drawn over it, the problems listed beside
    python3 ui_view.py OUT --text     the problems printed in the terminal

A capture is one JSON file a view, OUT/NN_name.json, with a screenshot OUT/NN_name.png when the GUI ran on Xvfb.
It holds the control port's UI list, each named widget and its box, and its TEXTS list, each text Nuklear drew with its
box and the width the whole text needs, taken in nk_draw_text before Nuklear cuts the text to the box.

Problems:
    cut        the text needs more width than its box; Nuklear draws only the characters that fit
    tall       the font is taller than the text's box, so the row clips it
    overlap    two named widgets of one window share pixels
    offscreen  a named widget reaches past the window
Only the standard library is needed for the checks; the window needs tkinter, a capture needs Xvfb, xdotool and
ImageMagick import, the tools regress/ui_shots.py uses."""
import glob
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time

TABS = ["dock-spectrograph", "dock-event log", "dock-bat", "dock-log"]


# ---- capture

def ctl(port: int, cmd: str) -> list:
    s = socket.create_connection(("127.0.0.1", port), timeout=10)
    f = s.makefile("rw")
    f.readline()
    f.write(cmd + "\n")
    f.flush()
    out = []
    while True:
        line = f.readline().rstrip("\n")
        if not line or line.startswith("OK") or line.startswith("ERR"):
            if line.startswith("ERR"):
                out.append(line)
            break
        out.append(line)
    s.close()
    return out


def parse_state(line: str) -> dict:
    p = line.split()
    st = {"w": int(p[2]), "h": int(p[3])}
    for kv in p[4:]:
        k, _, v = kv.partition("=")
        st[k] = float(v)
    return st


def snapshot(port: int) -> dict:
    widgets, texts, state = [], [], {}
    for line in ctl(port, "UI"):
        p = line.split(" ")
        if len(p) >= 3 and p[1] == "@state":
            state.update(parse_state(line))
            continue
        x, y, w, h = (float(v) for v in p[-4:])
        widgets.append({"name": " ".join(p[1:-4]), "x": x, "y": y, "w": w, "h": h})
    lay = {}
    for line in ctl(port, "LAYOUT"):
        p = line.split(" ", 2)
        if len(p) == 3 and p[1] != "@state":
            lay.setdefault(p[2], p[1])
    for wd in widgets:
        wd["win"] = lay.get(wd["name"], "-")
    tx = ctl(port, "TEXTS")
    if tx and tx[0].startswith("ERR"):
        sys.stderr.write("this GUI build has no TEXTS command, so the texts are not checked: %s\n" % tx[0])
        tx = []
    for line in tx:
        if line.startswith("TEXTS @state"):
            state.update({k: v for k, v in parse_state(line).items() if k not in state})
            continue
        p = line.split(" ", 9)
        if len(p) < 9 or p[0] != "TEXT":
            continue
        texts.append({"win": p[1], "x": float(p[2]), "y": float(p[3]), "w": float(p[4]), "h": float(p[5]),
                      "need": float(p[6]), "cut": p[7] == "cut", "len": int(p[8]), "text": p[9] if len(p) > 9 else ""})
    return {"state": state, "widgets": widgets, "texts": texts}


def save(out: str, n: int, name: str, snap: dict, shot_from=None) -> None:
    base = os.path.join(out, "%02d_%s" % (n, name.replace(" ", "_")))
    snap["view"] = name
    if shot_from:
        shot_from(base + ".png")
        if os.path.exists(base + ".png"):
            snap["png"] = os.path.basename(base + ".png")
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump(snap, f, indent=1)
    print("captured %s: %d widgets, %d texts, %d cut" % (os.path.basename(base), len(snap["widgets"]), len(snap["texts"]),
                                                       sum(t["cut"] for t in snap["texts"])))


def capture_running(port: int, out: str) -> int:
    os.makedirs(out, exist_ok=True)
    save(out, 1, "now", snapshot(port))
    return 0


def capture_launch(binary: str, out: str, size: str, display: str, port: int) -> int:
    for tool in ("Xvfb", "xdotool", "import"):
        if not shutil.which(tool):
            sys.stderr.write("%s is not on PATH\n" % tool)
            return 1
    os.makedirs(os.path.join(out, "home"), exist_ok=True)
    env = dict(os.environ, DISPLAY=display, HOME=os.path.join(out, "home"), NE0K_CONTROL="")
    xenv = dict(os.environ, DISPLAY=display)
    xv = subprocess.Popen(["Xvfb", display, "-screen", "0", size + "x24", "-nolisten", "tcp"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    gui = subprocess.Popen([os.path.abspath(binary), "--control-port", str(port), "--control-bind", "127.0.0.1"],
                           cwd=out, env=env, stdout=open(os.path.join(out, "gui.log"), "w"), stderr=subprocess.STDOUT)

    def xd(*args):
        return subprocess.run(["xdotool", *args], capture_output=True, text=True, env=xenv, timeout=15).stdout.strip()

    try:
        wid, t0 = "", time.time()
        while not wid and time.time() - t0 < 15:
            time.sleep(0.3)
            wid = (xd("search", "--name", "NE0K Modem").split() or [""])[0]
        if not wid:
            sys.stderr.write("the GUI window did not come up; see %s\n" % os.path.join(out, "gui.log"))
            return 1
        time.sleep(1.5)

        def shot(path):
            subprocess.run(["import", "-window", wid, path], env=xenv, timeout=20)

        save(out, 1, "front", snapshot(port), shot)
        for i, tab in enumerate(TABS):
            w = {d["name"]: d for d in snapshot(port)["widgets"]}
            if tab not in w:
                sys.stderr.write("no %s widget to click\n" % tab)
                continue
            d = w[tab]
            xd("mousemove", "--window", wid, str(int(d["x"] + d["w"] / 2)), str(int(d["y"] + d["h"] / 2)))
            time.sleep(0.15)
            xd("click", "--window", wid, "1")
            time.sleep(0.8)
            save(out, i + 2, tab.replace("dock-", "tab_"), snapshot(port), shot)
    finally:
        gui.send_signal(signal.SIGTERM)
        try:
            gui.wait(5)
        except subprocess.TimeoutExpired:
            gui.kill()
        xv.terminate()
    return 0


# ---- checks

def problems(snap: dict) -> list:
    st, out = snap["state"], []
    ch = st.get("char_h", 0)
    W, H = st.get("w", 0), st.get("h", 0)
    for t in snap["texts"]:
        if t["cut"]:
            over = t["need"] - t["w"]
            cw = st.get("char_w") or 1
            out.append({"kind": "cut", "win": t["win"], "box": t,
                        "msg": "%r needs %.0f px, box %.0f: about %d characters cut" % (t["text"], t["need"], t["w"],
                                                                                      int(over / cw + 0.999))})
        if ch and t["h"] + 0.5 < ch and t["h"] > 0:
            out.append({"kind": "tall", "win": t["win"], "box": t,
                        "msg": "%r: font %.0f px tall, box %.0f" % (t["text"], ch, t["h"])})
    ws = [w for w in snap["widgets"] if w["w"] > 0 and w["h"] > 0]
    for i, a in enumerate(ws):
        if W and H and (a["x"] < 0 or a["y"] < 0 or a["x"] + a["w"] > W + 0.5 or a["y"] + a["h"] > H + 0.5):
            out.append({"kind": "offscreen", "win": a["win"], "box": a,
                        "msg": "%s at %.0f,%.0f %.0fx%.0f reaches past the %dx%d window" % (a["name"], a["x"], a["y"],
                                                                                         a["w"], a["h"], W, H)})
        for b in ws[i + 1:]:
            if a["win"] != b["win"] or a["name"] == b["name"]:
                continue
            ox = min(a["x"] + a["w"], b["x"] + b["w"]) - max(a["x"], b["x"])
            oy = min(a["y"] + a["h"], b["y"] + b["h"]) - max(a["y"], b["y"])
            if ox > 1 and oy > 1:
                inner = (ox >= min(a["w"], b["w"]) - 1 and oy >= min(a["h"], b["h"]) - 1)
                if not inner:
                    out.append({"kind": "overlap", "win": a["win"], "box": {"x": max(a["x"], b["x"]), "y": max(a["y"], b["y"]),
                                                                             "w": ox, "h": oy},
                                "msg": "%s and %s share %.0fx%.0f px" % (a["name"], b["name"], ox, oy)})
    return out


def load(out: str) -> list:
    snaps = []
    for path in sorted(glob.glob(os.path.join(out, "[0-9][0-9]_*.json"))):
        with open(path, encoding="utf-8") as f:
            s = json.load(f)
        s["dir"] = out
        snaps.append(s)
    return snaps


def report(snaps: list) -> int:
    total = 0
    for s in snaps:
        pr = problems(s)
        total += len(pr)
        st = s["state"]
        print("== %s  %dx%d zoom %d%%: %d widgets, %d texts, %d problems" % (s["view"], st.get("w", 0), st.get("h", 0),
                                                                             st.get("zoom", 100), len(s["widgets"]),
                                                                             len(s["texts"]), len(pr)))
        for p in sorted(pr, key=lambda p: (p["kind"], p["win"])):
            b = p["box"]
            print("  %-9s %-18s at %4.0f,%-4.0f %s" % (p["kind"], p["win"], b["x"], b["y"], p["msg"]))
    print("%d problems" % total)
    return 0


# ---- window

def window(snaps: list) -> None:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("c89 main window layout")
    root.geometry("1500x900")
    top = ttk.Frame(root)
    top.pack(fill="x")
    view = tk.StringVar(value=snaps[0]["view"])
    show_w, show_t = tk.BooleanVar(value=True), tk.BooleanVar(value=False)
    body = ttk.PanedWindow(root, orient="horizontal")
    body.pack(fill="both", expand=True)
    cf = ttk.Frame(body)
    cv = tk.Canvas(cf, background="#202020")
    xs = ttk.Scrollbar(cf, orient="horizontal", command=cv.xview)
    ys = ttk.Scrollbar(cf, orient="vertical", command=cv.yview)
    cv.configure(xscrollcommand=xs.set, yscrollcommand=ys.set)
    ys.pack(side="right", fill="y")
    xs.pack(side="bottom", fill="x")
    cv.pack(fill="both", expand=True)
    body.add(cf, weight=4)
    lf = ttk.Frame(body)
    lst = tk.Listbox(lf, width=70)
    lst.pack(fill="both", expand=True)
    info = tk.Label(lf, text="", anchor="w", justify="left", wraplength=480)
    info.pack(fill="x")
    body.add(lf, weight=2)
    state = {"img": None, "pr": [], "hi": None}
    colour = {"cut": "#ff3030", "tall": "#ff9a00", "overlap": "#ff30ff", "offscreen": "#ffff00"}

    def draw(*_):
        s = next(x for x in snaps if x["view"] == view.get())
        cv.delete("all")
        state["img"] = None
        if s.get("png"):
            try:
                state["img"] = tk.PhotoImage(file=os.path.join(s["dir"], s["png"]))
                cv.create_image(0, 0, image=state["img"], anchor="nw")
            except tk.TclError:
                pass
        W, H = s["state"].get("w", 0), s["state"].get("h", 0)
        cv.create_rectangle(0, 0, W, H, outline="#808080")
        if show_w.get():
            for w in s["widgets"]:
                r = cv.create_rectangle(w["x"], w["y"], w["x"] + w["w"], w["y"] + w["h"], outline="#3aa0ff")
                cv.tag_bind(r, "<Enter>", lambda e, w=w: info.config(
                    text="%s  window %s\n%.0f,%.0f  %.0fx%.0f" % (w["name"], w["win"], w["x"], w["y"], w["w"], w["h"])))
        if show_t.get():
            for t in s["texts"]:
                if not t["cut"]:
                    cv.create_rectangle(t["x"], t["y"], t["x"] + t["w"], t["y"] + t["h"], outline="#30c060", dash=(2, 2))
        state["pr"] = problems(s)
        lst.delete(0, "end")
        for p in state["pr"]:
            b = p["box"]
            c = colour[p["kind"]]
            cv.create_rectangle(b["x"], b["y"], b["x"] + b["w"], b["y"] + b["h"], outline=c, width=2)
            if p["kind"] == "cut":
                cv.create_line(b["x"] + b["w"], b["y"] + b["h"] / 2, b["x"] + b["need"],
                               b["y"] + b["h"] / 2, fill=c, dash=(4, 2), arrow="last")
            lst.insert("end", "%-9s %s" % (p["kind"], p["msg"]))
            lst.itemconfig("end", foreground=c if p["kind"] != "offscreen" else "#a08000")
        cv.configure(scrollregion=(0, 0, max(W, 10) + 200, max(H, 10) + 20))
        info.config(text="%s: %d widgets, %d texts, %d problems.  Blue = named widget, dashed green = a text that fits, "
                         "red = cut text with an arrow to the width it needs, orange = clipped in height, "
                         "magenta = overlap, yellow = past the window." % (s["view"], len(s["widgets"]), len(s["texts"]),
                                                                          len(state["pr"])))

    def pick(_e):
        sel = lst.curselection()
        if not sel:
            return
        b = state["pr"][sel[0]]["box"]
        if state["hi"]:
            cv.delete(state["hi"])
        state["hi"] = cv.create_rectangle(b["x"] - 4, b["y"] - 4, b["x"] + b["w"] + 4, b["y"] + b["h"] + 4,
                                          outline="#ffffff", width=3)
        info.config(text=state["pr"][sel[0]]["msg"])

    ttk.Label(top, text="View").pack(side="left")
    ttk.Combobox(top, textvariable=view, values=[s["view"] for s in snaps], state="readonly", width=24).pack(side="left")
    ttk.Checkbutton(top, text="widget boxes", variable=show_w, command=draw).pack(side="left")
    ttk.Checkbutton(top, text="text boxes that fit", variable=show_t, command=draw).pack(side="left")
    view.trace_add("write", draw)
    lst.bind("<<ListboxSelect>>", pick)
    draw()
    root.mainloop()


def main(argv: list) -> int:
    def opt(name, default=None):
        return argv[argv.index(name) + 1] if name in argv and argv.index(name) + 1 < len(argv) else default
    flags = {"--launch", "--port", "--size", "--display"}
    rest = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] not in flags)]
    if "--launch" in argv:
        if not rest:
            sys.stderr.write("--launch BIN OUT\n")
            return 2
        return capture_launch(opt("--launch"), rest[0], opt("--size", "1280x800"), opt("--display", ":86"),
                              int(opt("--port", "7586")))
    if "--port" in argv:
        if not rest:
            sys.stderr.write("--port N OUT\n")
            return 2
        return capture_running(int(opt("--port")), rest[0])
    if not rest:
        sys.stderr.write(__doc__)
        return 2
    snaps = load(rest[0])
    if not snaps:
        sys.stderr.write("no NN_*.json capture in %s\n" % rest[0])
        return 1
    if "--text" in argv:
        return report(snaps)
    try:
        window(snaps)
    except Exception as e:  # no display, or no tkinter
        sys.stderr.write("no window: %s; printing the problems instead\n" % e)
        return report(snaps)
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    sys.exit(main(sys.argv[1:]))
