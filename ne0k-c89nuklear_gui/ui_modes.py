"""ui_modes.py: dev-time only, the preview's drawing of what main.c draws from modes_tab.h, no C build.

ui_preview.py calls it for Help > Protocol charts, Help > Tutorial and the Event Log's Call flow and State chart views,
which C draws at run time from modes_tab.h rather than from ui/:
    read()              modes_tab.h as Python lists: MC_STATES, MC_EDGES, MC_PTS, MC_MACHINES, MC_VIEWS, MC_TEXT, MC_PAGES
    chart()             mc_draw: a chart's edges, labels and states, the state now filled and those passed outlined
    charts_dialog()     ui_info's dlg 6 rows
    tutorial_dialog()   ui_info's dlg 7 rows for one page
    callflow()          plot_callflow on a sample trace: the initiator's side of mode_seq.py's clean scenario
The drawing goes to the preview's Canvas: rect, text, line, poly and oval, clipped to the box it is given.  The chart
picker, Prev, Next and the state chips carry tags, chart:N and tut:N, so a click in the preview turns the page.
Only the standard library is needed."""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TAB = os.path.join(HERE, "modes_tab.h")
LH = 13                                       # FONT_H
TINT = {"i": "#26344c", "r": "#4c3426", "b": "#1e1e1e", "done": "#1f4422", "failed": "#4c2020"}
OKC, BADC, EDGE = "#4cc04c", "#ff3a3a", "#5a5a5a"
TOKEN = re.compile(r'"((?:[^"\\]|\\.)*)"|\'(.)\'|(-?\d+)')


def _unc(s):
    return s.replace('\\n', '\n').replace('\\"', '"').replace('\\\\', '\\')


def _rows(src, name):
    """the brace rows, or for a flat array the values, of static const ... name[] = { ... };"""
    m = re.search(r"\b" + name + r"\[\]\s*=\s*\{(.*?)\n\};", src, re.S)
    if not m:
        return []
    body = m.group(1)
    vals = lambda t: [_unc(a) if a or (not b and not c) else (b if b else int(c)) for a, b, c in TOKEN.findall(t)]
    if "{" not in body:
        return vals(body)
    return [vals(r) for r in re.findall(r"\{([^{}]*)\}", body)]


def read(path=TAB):
    """modes_tab.h as {array name: rows}, each row a list of its fields; {} when there is none"""
    try:
        with open(path, encoding="utf-8") as f:
            src = f.read()
    except OSError:
        return {}
    out = {n: _rows(src, n) for n in ("MC_STATES", "MC_EDGES", "MC_MACHINES", "MC_VIEWS", "MC_TEXT", "MC_PAGES")}
    out["MC_PTS"] = _rows(src, "MC_PTS")
    return out


class Clip:
    """a Canvas seen through a box: what lies outside it is not drawn"""

    def __init__(self, c, x, y, w, h):
        self.c, self.x0, self.y0, self.x1, self.y1 = c, x, y, x + w, y + h

    def inside(self, x, y, w=0, h=0):
        return x + w >= self.x0 and x <= self.x1 and y + h >= self.y0 and y <= self.y1

    def rect(self, x, y, w, h, fill=None, outline=None):
        if not self.inside(x, y, w, h):
            return
        xa, ya = max(x, self.x0), max(y, self.y0)
        self.c.rect(xa, ya, min(x + w, self.x1) - xa, min(y + h, self.y1) - ya, fill=fill, outline=outline)

    def text(self, x, y, s, col):
        if not s or y < self.y0 or y + LH > self.y1 or x > self.x1:
            return
        if x < self.x0:
            k = int((self.x0 - x + 5) // 6)
            s, x = s[k:], x + 6 * k
        n = int((self.x1 - x) // 6)
        if n > 0:
            self.c.text(x, y, s[:n], col)

    def line(self, xa, ya, xb, yb, col, width=1):
        t0, t1, dx, dy = 0.0, 1.0, xb - xa, yb - ya
        for p, q in ((-dx, xa - self.x0), (dx, self.x1 - xa), (-dy, ya - self.y0), (dy, self.y1 - ya)):
            if p == 0:
                if q < 0:
                    return
            else:
                r = q / p
                if p < 0:
                    t0 = max(t0, r)
                else:
                    t1 = min(t1, r)
        if t0 <= t1:
            self.c.line(xa + t0 * dx, ya + t0 * dy, xa + t1 * dx, ya + t1 * dy, col, width)

    def poly(self, pts, col):
        if all(self.inside(x, y) for x, y in pts):
            self.c.poly(pts, col)

    def oval(self, x, y, w, h, col):
        if self.inside(x, y, w, h):
            self.c.oval(x, y, w, h, col)


def _arrow(k, x0, y0, x1, y1, col):
    dx, dy = x1 - x0, y1 - y0
    ln = (dx * dx + dy * dy) ** 0.5
    if ln < 0.5:
        return
    ux, uy = dx / ln, dy / ln
    k.poly([(x1, y1), (x1 - 8 * ux + 3.5 * uy, y1 - 8 * uy - 3.5 * ux), (x1 - 8 * ux - 3.5 * uy, y1 - 8 * uy + 3.5 * ux)], col)


def _lines(k, x, y, w, text, frm, upto, col):
    for i, ln in enumerate(text.split("\n")[frm:upto]):
        k.text(x + (w - len(ln) * 6) / 2 if w > 0 else x, y + i * LH, ln, col)


def chart(k, tab, M, ox, oy, cur=None, seen=()):
    """mc_draw: M is a row of MC_MACHINES or MC_VIEWS: rules, id, title, note, w, h, s0, ns, e0, ne"""
    s0, ns, e0, ne = M[6], M[7], M[8], M[9]
    pts = tab["MC_PTS"]
    for e in tab["MC_EDGES"][e0:e0 + ne]:
        p0, npt, lx, ly, text, style, arrow = e
        col = BADC if style == "f" else EDGE if style == "d" else "#e6e6e6"
        p = [(ox + pts[2 * (p0 + j)], oy + pts[2 * (p0 + j) + 1]) for j in range(npt)]
        for j in range(1, npt):
            if style != "d" or j % 2:
                k.line(p[j - 1][0], p[j - 1][1], p[j][0], p[j][1], col)
        if arrow and npt > 1:
            _arrow(k, p[-2][0], p[-2][1], p[-1][0], p[-1][1], col)
        _lines(k, ox + lx, oy + ly, 0, text, 0, 99, BADC if style == "f" else "#8c8c8c")
    for s in tab["MC_STATES"][s0:s0 + ns]:
        sid, text, tip, x, y, w, h, kind, role, nd = s
        if kind == "i":
            k.oval(ox + x - 5, oy + y - 5, 10, 10, "#e6e6e6")
            continue
        if kind == "a":
            _lines(k, ox + x - w / 2, oy + y - 6, w, text, 0, 1, "#8c8c8c")
            continue
        on, was = cur == sid, sid in seen
        fill = TINT["failed"] if sid == "failed" else TINT["done"] if sid in ("done", "up") else TINT.get(role, TINT["b"])
        txt = "#e6e6e6"
        if on:
            fill, txt = "#ffffff", "#000000"
        r = (ox + x, oy + y, w, h)
        k.rect(*r, fill=fill, outline=OKC if was and not on else "#8c8c8c")
        if kind == "f":
            k.rect(r[0] + 3, r[1] + 3, w - 6, h - 6, outline="#8c8c8c")
        nl = len(text.split("\n")) if text else 0
        _lines(k, r[0], r[1] + 8, w, text, 0, 1 + nd, txt)
        if nl > 1:
            k.line(r[0] + 4, r[1] + 8 + LH, r[0] + w - 4, r[1] + 8 + LH, EDGE)
        if nl > 1 + nd:
            yy = r[1] + 8 + (1 + nd) * LH
            k.line(r[0] + 4, yy, r[0] + w - 4, yy, EDGE)
            _lines(k, r[0] + 8, yy + 1, 0, text, 1 + nd, nl, txt)


def _group(c, x, y, w, h):
    c.rect(x, y, w, h, outline="#3c3c3c")
    return Clip(c, x + 1, y + 1, w - 2, h - 2)


def charts_dialog(c, tab, x0, y0, dw, dh, pick=0, pdx=6, spy=3):
    """ui_info dlg 6, from the heading under the title to the chart group; returns the boxes it drew, by name"""
    boxes = []
    if not tab.get("MC_MACHINES"):
        c.text(x0 + pdx, y0 + 34, "modes_tab.h not found: run python3 modes/mode_uml.py", BADC)
        return boxes
    M = tab["MC_MACHINES"][pick]
    x, w, y = x0 + pdx, dw - 2 * pdx, y0 + 30
    c.text(x, y + 3, "Protocol charts: how each part of the modem behaves.  Hover a state for its timer.", "#ffffff")
    y += 20 + spy
    c.text(x, y + 5, "Chart", "#e6e6e6")
    c.rect(x + w * 0.10, y, w * 0.90, 24, fill="#1e1e1e", outline="#3c3c3c",
           tag="chart:%d" % ((pick + 1) % len(tab["MC_MACHINES"])))
    c.text(x + w * 0.10 + 4, y + 5, "%s: %s" % (M[0], M[2]), "#e6e6e6")
    boxes.append(("chart-pick", x + w * 0.10, y, w * 0.90, 24))
    y += 24 + spy
    note, line = [], ""
    for wd in M[3].split():
        if len(line) + len(wd) + 1 > w // 6:
            note.append(line)
            line = wd
        else:
            line = (line + " " + wd).strip()
    note.append(line)
    for i, ln in enumerate(note[:2]):
        c.text(x, y + i * 16, ln, "#e6e6e6")
    boxes.append(("chart-note", x, y, w, 32))
    y += 2 * (LH + 3) + spy
    c.text(x, y + 2, "event [guard] / actions.  In a state: what keeps it there.  Red: to failed, grey: never in this build.",
           "#8c8c8c")
    y += 18 + spy
    gh = max(80, dh - 190)
    k = _group(c, x, y, w, gh)
    boxes.append(("chart-view", x, y, w, gh))
    chart(k, tab, M, x + 10, y + 10)
    return boxes


def _wraps(t, cpr):
    n, col = 1, 0
    for wd in t.split():
        if col and col + 1 + len(wd) > cpr:
            n, col = n + 1, 0
        col += (1 if col else 0) + len(wd)
        while col > cpr:
            n, col = n + 1, col - cpr
    return n


def _wrap(t, cpr):
    out, line = [], ""
    for wd in t.split():
        if line and len(line) + 1 + len(wd) > cpr:
            out.append(line)
            line = wd
        else:
            line = (line + " " + wd).strip()
    return out + [line] if line else out


def tutorial_dialog(c, tab, x0, y0, dw, dh, page=0, pdx=6, spy=3):
    """ui_info dlg 7 for MC_PAGES[page]; returns the boxes it drew, by name"""
    boxes = []
    pages = tab.get("MC_PAGES") or []
    if not pages:
        c.text(x0 + pdx, y0 + 34, "modes_tab.h has no tutorial pages: run python3 modes/mode_uml.py", BADC)
        return boxes
    page = min(page, len(pages) - 1)
    m, state, view, t0, nt = pages[page]
    V = tab["MC_VIEWS"][view]
    n0 = min(i for i, p in enumerate(pages) if p[0] == m)
    n1 = max(i for i, p in enumerate(pages) if p[0] == m)
    x, w, y = x0 + pdx, dw - 2 * pdx, y0 + 30
    cols = [0.46, 0.18, 0.18, 0.18]
    cx = x
    for k_, (fr, name, text) in enumerate(zip(cols, ("tut-part", "tut-prev", "tut-step", "tut-next"),
                                             ("%d. %s" % (m + 1, tab["MC_MACHINES"][m][2]), "< Prev",
                                              "%d of %d" % (page - n0 + 1, n1 - n0 + 1), "Next >"))):
        cw = w * fr - (3 if k_ < 3 else 0)
        if name != "tut-step":
            go = {"tut-part": n1 + 1 if n1 + 1 < len(pages) else 0, "tut-prev": max(page - 1, 0),
                  "tut-next": min(page + 1, len(pages) - 1)}[name]
            c.rect(cx, y, cw, 24, fill="#1e1e1e", outline="#3c3c3c", tag="tut:%d" % go)
        c.text(cx + (4 if name == "tut-part" else (cw - len(text) * 6) / 2), y + 5, text, "#e6e6e6")
        boxes.append((name, cx, y, cw, 24))
        cx += w * fr + 1
    y += 24 + spy
    chips, rx, ry = [], 0, 0
    for k_ in range(n0, n1 + 1):
        t = pages[k_][1] or "map"
        cw = len(t) * 6 + 12
        if rx > 0 and rx + cw > dw - 34:
            rx, ry = 0, ry + 20
        chips.append((t, rx, ry, cw, k_ == page, k_ == n0, k_))
        rx += cw + 4
    rows = ry // 20 + 1
    for t, cx, cy, cw, on, first, k_ in chips:
        c.rect(x + cx, y + cy + 1, cw, 18, fill="#ffffff" if on else "#1e1e1e", outline="#ffffff" if first else EDGE,
               tag="tut:%d" % k_)
        c.text(x + cx + 6, y + cy + 3, t, "#000000" if on else "#e6e6e6")
    boxes.append(("tut-states", x, y, w, rows * 20))
    y += rows * 20 + spy
    th = dh - 130 - rows * 20
    vh = min(V[5] + 26, th * 0.5)
    vh = max(vh, 60)
    k = _group(c, x, y, w, vh)
    boxes.append(("tut-view", x, y, w, vh))
    chart(k, tab, V, x + ((w - V[4]) / 2 if V[4] + 20 <= w else 10), y + 6, cur=state or None)
    y += vh + spy
    gh = max(th - vh, 60)
    k = _group(c, x, y, w, gh)
    boxes.append(("tut-text", x, y, w, gh))
    ty, tw = y + 4, w - 10
    for line in tab["MC_TEXT"][t0:t0 + nt]:
        note = line.startswith("   ")
        s = line[3:] if note else line
        lx = x + 4 + (tw * 0.05 if note else 0)
        cpr = int((tw * 0.95 if note else tw) // 6) - 1
        col = "#8c8c8c" if note else "#ffffff" if s.endswith(":") else "#e6e6e6"
        for ln in _wrap(s, cpr):
            k.text(lx, ty, ln, col)
            ty += LH + 2
        ty += 3
    return boxes


def sample_trace():
    """the initiator's side of mode_seq.py's clean scenario as call trace events: (t, kind, a, b), kind as hs_link.h's
    HSL_TR_*: B start, S state, O timeout, T sent, R heard, U up, F failed"""
    sys.path.insert(0, os.path.join(HERE, "modes"))
    try:
        import json
        import mode_seq
        with open(os.path.join(HERE, "modes", "link.handshake.json"), encoding="utf-8") as f:
            rules = mode_seq.Rules(json.load(f))
        run = mode_seq.Run(rules, rules.seq["scenarios"][0]).run()
    except Exception:                                   # no rules, or a simulator that stops: an empty view
        return []
    ev = [(0.0, "B", "initiator", "")]
    for e in run.trace:
        if e["who"] != "initiator":
            continue
        if e["kind"] == "move":
            ev.append((e["t"], "S", e["text"].split("->")[0].strip(), e["text"].split("->")[-1].strip()))
        elif e["kind"] == "send":
            ev.append((e["t"], "T", e["text"], ""))
        elif e["kind"] == "heard":
            ev.append((e["t"], "R", e["text"], ""))
        elif e["kind"] == "timeout":
            ev.append((e["t"], "O", e["text"], ""))
        elif e["kind"] == "end":
            ev.append((e["t"], "U" if e["text"] == "done" else "F", "" if e["text"] == "done" else e["text"], ""))
    return ev


def callflow(c, x, y, w, h, ev=None):
    """plot_callflow on a sample trace: this station's line, one peer, a row an event"""
    k = Clip(c, x, y, w, h)
    ev = sample_trace() if ev is None else ev
    if not ev:
        k.text(x + 8, y + 8, "No call state yet: it fills in when an OFDM link handshakes. A broadcast or stream has none.",
               "#8c8c8c")
        return
    xs, gap = x + 92, max(160, w - 92 - 120)
    xp = xs + gap
    k.rect(xs - 75, y + 2, 150, 18, fill="#26344c")
    k.text(xs - 72, y + 4, "this station, node 1", "#e6e6e6")
    k.rect(xp - 60, y + 2, 120, 18, fill="#4c3426")
    k.text(xp - 57, y + 4, "peer, node 2", "#e6e6e6")
    k.line(xs, y + 20, xs, y + h, EDGE)
    k.line(xp, y + 20, xp, y + h, EDGE)
    for i, (t, kind, a, b) in enumerate(ev):
        yy = y + 28 + i * 18
        k.text(x + 2, yy, "%7.1f s" % t, "#8c8c8c")
        if kind == "B":
            k.text(xs + 8, yy, "handshake as " + a, "#ffffff")
        elif kind == "S":
            tw = len(b) * 6 + 10
            k.rect(xs - tw / 2, yy, tw, 16, fill=BADC if b == "failed" else OKC if b == "done" else "#ffffff")
            k.text(xs - tw / 2 + 5, yy + 1, b, "#000000")
        elif kind == "O":
            k.text(x + 64, yy, "timeout in " + a, BADC)
        elif kind in "TR":
            xa, xb = (xs, xp) if kind == "T" else (xp, xs)
            k.line(xa, yy + 12, xb, yy + 12, "#e6e6e6", 2)
            _arrow(k, xa, yy + 12, xb, yy + 12, "#e6e6e6")
            k.text((xs + xp) / 2 - len(a) * 3, yy - 2, a, "#ffffff" if kind == "T" else OKC)
        elif kind == "U":
            k.text(xs + 8, yy, "link up" + (", " + a if a else ""), OKC)
        elif kind == "F":
            k.text(xs + 8, yy, "failed: " + a, BADC)
