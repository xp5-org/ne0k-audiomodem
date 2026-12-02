#!/usr/bin/env python3
"""The c89 GUI page by page, driven the way a user clicks, with a screenshot of each.

    python3 regress/ui_shots.py <ne0k-nuklear binary> <out dir> [--port 7581] [--display :78] [--size 1280x800]
                                [--symbols <the binary before strip>]

The GUI runs on its own Xvfb display with --control-port.  The control port's UI command lists every widget of the last
frame drawn, by its Inspect UI name, with its rectangle in window pixels; each step clicks the centre of one with
xdotool on the real window, waits a few frames, checks the GUI's state and the widgets it now shows, and grabs the
window with ImageMagick import into OUT/NN_name.png.  No OCR and no backdoor: the click is X input, the state is read.

What it clicks and what it expects come from the definition in ui/, the files ui_check.py holds main.c to: the centre
tabs and the menu bar's menus with their items from ui/main.uischema.json, the Settings pages from
ui/settings.uischema.json, and each dialog a menu item opens, with its dlg number and Close button, from
ui/dialogs.uischema.json.  A menu whose items differ from the definition fails, so does a Settings page list that does.
Covered: every centre tab, every menu, every Settings page through the dialog's own tab list and Cancel, every dialog
a menu item of the same title opens, and the Power button.  One 'CHECK <name> ok|FAIL' line per check,
'SHOT <file> sd=<spread>' per screenshot, then 'UI SHOTS PASS' or 'UI SHOTS FAIL'; exit 1 on any FAIL.  A screenshot whose
pixels have a standard deviation under 0.02 counts as blank and fails; the mono theme draws in a handful of colours.
With gdb on PATH the GUI runs under it, so when the control port stops answering the GUI is interrupted and every
thread's stack goes to OUT/gui_hang_bt.txt; --symbols names the functions in it.  gdb is the GUI's parent because
the kernel's ptrace scope lets a process trace only its own descendants.  OUT/shots.txt lists the screenshots with what each shows."""
import argparse
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import ui_main  # noqa: E402


def definition():
    """(centre tabs, [(menu, items)], Settings page titles, [(dlg, title, menu item, close widget or None)]) from ui/"""
    lay = ui_main.drawn_layout()
    tabs = [n for n, _ in lay[("dock-center", None)]]
    menus = ui_main.menus()
    with open(os.path.join(HERE, "ui", "settings.uischema.json"), encoding="utf-8") as f:
        pages = [c.get("label") for c in json.load(f).get("elements", [])]
    with open(os.path.join(HERE, "ui", "dialogs.uischema.json"), encoding="utf-8") as f:
        cats = json.load(f).get("elements", [])
    items = [i for _, lst in menus for i in lst]
    dlgs = []
    for c in cats:
        title = c.get("label")
        item = next((i for i in items if i.endswith("." + title)), None)
        ctl = [ui_main._name(e.get("scope")) for e in c.get("elements", []) if e.get("type") == "Control"]
        if item:
            dlgs.append(((c.get("options") or {}).get("dlg"), title, item, "dlg-close" if "dlg-close" in ctl else None))
    return tabs, menus, pages, dlgs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("bin")
    ap.add_argument("out")
    ap.add_argument("--port", type=int, default=7581)
    ap.add_argument("--display", default=":78")
    ap.add_argument("--size", default="1280x800")
    ap.add_argument("--symbols", default="")
    a = ap.parse_args()
    for tool in ("Xvfb", "xdotool", "import", "convert"):
        if not shutil.which(tool):
            print(f"CHECK tool {tool} FAIL not on PATH")
            print("UI SHOTS FAIL")
            return 1
    shutil.rmtree(a.out, ignore_errors=True)
    os.makedirs(os.path.join(a.out, "home"))
    env = dict(os.environ, DISPLAY=a.display, HOME=os.path.join(a.out, "home"), NE0K_CONTROL="")
    xv = subprocess.Popen(["Xvfb", a.display, "-screen", "0", a.size + "x24", "-nolisten", "tcp"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    cmd = [a.bin, "--control-port", str(a.port), "--control-bind", "127.0.0.1"]
    gdb = shutil.which("gdb")
    if gdb:
        pre = ["set pagination off", "set confirm off", "handle SIGPIPE nostop noprint pass", "handle SIGINT stop print"]
        if a.symbols and os.path.exists(a.symbols):
            pre.append(f"symbol-file {a.symbols}")
        cmd = [gdb, "-q", "-batch"] + [x for c in pre for x in ("-ex", c)] + \
              ["-ex", "run", "-ex", "echo \\n== stacks ==\\n", "-ex", "thread apply all bt 40", "-ex", "kill", "--args"] + cmd
    gui_log = os.path.join(a.out, "gui.log")
    gui = subprocess.Popen(cmd, cwd=a.out, env=env, stdout=open(gui_log, "w"), stderr=subprocess.STDOUT)

    def gui_pid():
        """the GUI's own pid: gdb's child when it runs under gdb"""
        if not gdb:
            return gui.pid
        for _ in range(20):
            try:
                kids = open(f"/proc/{gui.pid}/task/{gui.pid}/children").read().split()
            except OSError:
                kids = []
            if kids:
                return int(kids[0])
            time.sleep(0.1)
        return gui.pid
    bad, shots, n = [], [], [0]
    TABS, MENUS, PAGES, DLGS = definition()

    def check(name, ok, detail=""):
        print(f"CHECK {name} {'ok' if ok else 'FAIL'} {detail}".rstrip(), flush=True)
        if not ok:
            bad.append(name)
        return ok

    def hang_stack():
        """the GUI stopped answering: interrupt it under gdb, its threads' stacks into OUT/gui_hang_bt.txt, printed too"""
        bt = os.path.join(a.out, "gui_hang_bt.txt")
        if gdb:
            os.kill(gui_pid(), signal.SIGINT)
            try:
                gui.wait(30)
            except subprocess.TimeoutExpired:
                pass
            txt = open(gui_log, errors="replace").read()
            txt = txt[txt.find("== stacks =="):] if "== stacks ==" in txt else txt[-8000:]
        else:
            txt = "no gdb on PATH: no stack"
        with open(bt, "w") as f:
            f.write(txt)
        print("GUI HANG: the control port did not answer in 10 s; stacks in " + bt)
        print("\n".join(l for l in txt.splitlines() if l.startswith(("#", "Thread")))[:6000], flush=True)

    def ctl(cmd):
        s = socket.create_connection(("127.0.0.1", a.port), timeout=10)
        f = s.makefile("rw")
        try:
            f.readline()
        except socket.timeout:
            check("control port answers", False, f"before {cmd}")
            hang_stack()
            raise SystemExit
        f.write(cmd + "\n")
        f.flush()
        out = []
        while True:
            line = f.readline().strip()
            if not line or line.startswith("OK") or line.startswith("ERR"):
                break
            out.append(line)
        s.close()
        return out

    rects = {}

    def ui():
        """({name: (cx, cy)}, state) of the last frame drawn; rects keeps each name's (x, y, w, h)"""
        w, st = {}, {}
        rects.clear()
        for line in ctl("UI"):
            p = line.split(" ")
            if len(p) >= 3 and p[1] == "@state":
                st = dict(kv.split("=") for kv in p[4:])
                continue
            name, nums = " ".join(p[1:-4]), p[-4:]
            x, y, ww, hh = (float(v) for v in nums)
            w.setdefault(name, (int(x + ww / 2), int(y + hh / 2)))
            rects.setdefault(name, (x, y, ww, hh))
        return w, {k: int(v) for k, v in st.items()}

    xenv = dict(os.environ, DISPLAY=a.display)

    def xd(*args):
        return subprocess.run(["xdotool", *args], capture_output=True, text=True, env=xenv, timeout=15).stdout.strip()

    def settle(s=0.6):
        time.sleep(s)

    def click(name, w):
        if not check(f"widget {name} shown", name in w):
            return False
        x, y = w[name]
        xd("mousemove", "--window", wid, str(x), str(y))
        settle(0.15)
        xd("click", "--window", wid, "1")
        settle()
        return True

    def shot(name, what):
        n[0] += 1
        f = os.path.join(a.out, f"{n[0]:02d}_{name}.png")
        subprocess.run(["import", "-window", wid, f], env=xenv, timeout=20)
        k = subprocess.run(["convert", f, "-format", "%[fx:standard_deviation]", "info:"], capture_output=True, text=True,
                           timeout=20).stdout.strip()
        try:
            sd = float(k)
        except ValueError:
            sd = 0.0
        print(f"SHOT {os.path.basename(f)} sd={sd:.3f}", flush=True)
        check(f"screenshot {name} not blank", sd >= 0.02, f"sd={sd:.3f}")
        shots.append((os.path.basename(f), what))

    try:
        wid, t0 = "", time.time()
        while not wid and time.time() - t0 < 15:
            settle(0.3)
            wid = (xd("search", "--name", "NE0K Modem").split() or [""])[0]
        if not check("window up", bool(wid)):
            raise SystemExit
        xd("windowmove", wid, "0", "0")
        w, st = {}, {}
        while "power_btn" not in w and time.time() - t0 < 20:
            settle(0.3)
            try:
                w, st = ui()
            except OSError:
                pass
        check("control port lists the widgets", "power_btn" in w, f"{len(w)} widgets")
        shot("main", "main window, Spectrograph tab")

        for i, t in enumerate(TABS):
            w, st = ui()
            if click(t, w):
                w, st = ui()
                check(f"tab {t} selected", st.get("tab") == i, f"tab={st.get('tab')}")
                shot(t.replace("dock-", "tab_").replace(" ", "_"), f"centre tab {t[5:]}")

        def menu_open(menu, items, w):
            """the menu just clicked open: its drawn items against the definition's"""
            got = [k for k in w if k.startswith("menu.") and k.count(".") >= 2]
            miss = [i for i in items if i not in got]
            extra = [k for k in got if k not in items]
            name = menu[5:]
            check(f"menu {name} items as defined", not miss and not extra,
                  f"{len(got)} items" + (f"; missing {miss}" if miss else "") + (f"; not defined {extra}" if extra else ""))

        def menu_close(w):
            xd("key", "--window", wid, "Escape")
            settle()
            w, st = ui()
            if any(k.startswith("menu.") and k.count(".") >= 2 for k in w):   # Nuklear menus close on a click outside
                xd("mousemove", "--window", wid, "640", "500"); xd("click", "--window", wid, "1"); settle()

        for menu, items in MENUS:
            if menu == "menu.Settings":
                continue
            w, st = ui()
            if click(menu, w):
                w, st = ui()
                menu_open(menu, items, w)
                shot("menu_" + menu[5:].lower(), f"{menu[5:]} menu open")
                menu_close(w)

        w, st = ui()
        if click("menu.Settings", w):
            w, st = ui()
            items = dict(MENUS).get("menu.Settings", [])
            menu_open("menu.Settings", items, w)
            shot("menu_settings", "Settings menu open")
            if items and click(items[0], w):
                w, st = ui()
                check("Settings dialog open", st.get("dlg") == 1, f"dlg={st.get('dlg')}")
                seen = set()

                def shown_tabs():
                    w, st = ui()
                    t = {k[len("settings-tab."):]: v for k, v in w.items() if k.startswith("settings-tab.")}
                    seen.update(t)
                    return w, t

                moved_by = {}
                rows = [rects[k] for k in rects if k.startswith(("settings-tab.", "settings-heading."))]
                list_top = min(r[1] for r in rows) if rows else 0.0      # the list opens scrolled to its top

                def visible(name):
                    """UI lists every row with its unclipped box, scrolled out or not: a row is clickable only inside
                    the list, which ends above the OK button"""
                    r = rects.get(name)
                    ok = rects.get("dlg-ok")
                    return bool(r and ok and r[1] >= list_top - 1 and r[1] + r[3] <= ok[1] - 8)

                def find_tab(pg):
                    """wheel the page list over a row it shows until pg is inside it"""
                    name = "settings-tab." + pg
                    for _ in range(40):
                        w, t = shown_tabs()
                        if name not in rects or visible(name):
                            return w
                        down = rects[name][1] > list_top
                        over = next((n for n in t if visible("settings-tab." + n)), None)
                        if over is None:
                            return w
                        x, y = t[over]
                        xd("mousemove", "--window", wid, str(x), str(y)); xd("click", "--window", wid, "5" if down else "4")
                        settle(0.3)
                        if shown_tabs()[1] == t:
                            return w
                        moved_by["wheel"] = moved_by.get("wheel", 0) + 1
                    return shown_tabs()[0]

                for i, pg in enumerate(PAGES):
                    w = find_tab(pg)
                    if click("settings-tab." + pg, w):
                        w, st = ui()
                        check(f"Settings page {pg} selected", st.get("page") == i, f"page={st.get('page')}")
                        shot("settings_" + "".join(c if c.isalnum() else "_" for c in pg.lower()), f"Settings page {pg}")
                print(f"page list scrolled by {moved_by or 'nothing'}", flush=True)
                extra = sorted(seen - set(PAGES))
                check("Settings dialog lists the defined pages", not extra and set(PAGES) <= seen,
                      f"{len(seen)} pages" + (f"; not defined {extra}" if extra else ""))
                w, st = ui()
                if click("dlg-cancel", w):
                    w, st = ui()
                    check("Settings dialog closed by Cancel", st.get("dlg") == 0, f"dlg={st.get('dlg')}")

        for dlg, title, item, close in DLGS:
            menu = next(m for m, lst in MENUS if item in lst)
            what = f"{title} dialog"
            w, st = ui()
            if click(menu, w):
                w, st = ui()
                if click(item, w):
                    w, st = ui()
                    check(f"{what} open", st.get("dlg") == dlg, f"dlg={st.get('dlg')}")
                    shot("dlg_" + "".join(c if c.isalnum() else "_" for c in title.lower()), what)
                    if close and click(close, w):
                        pass
                    else:
                        xd("key", "--window", wid, "Escape"); settle()
                    w, st = ui()
                    check(f"{what} closed", st.get("dlg") == 0, f"dlg={st.get('dlg')}")

        w, st = ui()
        before = dict(l.split("=", 1) for l in ctl("INFO") if "=" in l).get("status", "")
        if click("power_btn", w):
            settle(1.5)
            after = dict(l.split("=", 1) for l in ctl("INFO") if "=" in l).get("status", "")
            check("Power button starts the modem", after != before, f"status {before!r} -> {after!r}")
            shot("power_on", "main window after Power")
    except SystemExit:
        pass
    finally:
        if gui.poll() is None:
            try:
                os.kill(gui_pid(), signal.SIGTERM)
            except OSError:
                pass
            try:
                gui.wait(10)
            except subprocess.TimeoutExpired:
                gui.kill()
        xv.terminate()
    with open(os.path.join(a.out, "shots.txt"), "w") as f:
        for name, what in shots:
            f.write(f"{name}\t{what}\n")
    print(f"{len(shots)} screenshots in {a.out}")
    print("UI SHOTS " + ("FAIL" if bad else "PASS"), flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
