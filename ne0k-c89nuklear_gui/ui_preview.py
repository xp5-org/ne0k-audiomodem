"""ui_preview.py: draw the c89 main window and Settings dialog from ui/*.uischema.json, no C build; redraw on every save.

    python3 ui_preview.py      a window: the preview, the baseline screenshot beside it, the problems below

Edit ui/main.uischema.json or ui/settings.uischema.json in any editor: the preview checks the files twice a second and
redraws when one changes.  A file that is not valid JSON leaves the last good preview and says why.

What it draws and from where:
    window padding, row spacing and group padding, ctx.style.window          main.c
    each window's border and scrollbar, its nk_begin flags                  main.c; Nuklear's border 2, group 1, bar 10
    the window size, 800x600, MENU_H, STAT_H, BAR_H, SB_H, DOCK_W, DLG_MARGIN   main.c, read each redraw
    FONT_W and FONT_H, the size of one character                          font.h
    the regions, what each holds and in which order                       ui/main.uischema.json
    the Settings pages, groups and fields                                 ui/settings.uischema.json, defaults from
                                                                          ui/settings.schema.json
    Help > Protocol charts and Tutorial, the Event Log's Call flow and     modes_tab.h through ui_modes.py; the call
    State chart                                                           views on mode_seq.py's clean handshake;
                                                                          a click on a chip, Prev, Next or the chart
                                                                          picker turns the page
The main window's rows come from main.c through ui_csrc.py: each widget's row height, column widths, fixed text and
the other cells of its row, a section's height from its sec_begin call.  The definition gives the order; Controls in a
run that share a C row are drawn in that row, a Control moved away from its row partners gets a row of its own.  Text
C builds at run time shows as the element's label or name, dim.  The Settings dialog follows ui_field: 24 px a field,
the label 52 % and the field 48 %, a group heading 22 px, 4 px between rows.  It is an estimate of what C will draw.

Problems listed below the preview:
    no fit     a label needs more width than its box at FONT_W a character
    c89        what ui_check.py says main.c must change to match the definition
Only the standard library is needed; the window needs tkinter."""
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ui_csrc  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
UI = os.path.join(HERE, "ui")
FILES = [os.path.join(UI, n) for n in ("main.uischema.json", "main.schema.json", "settings.uischema.json",
                                        "settings.schema.json", "dialogs.uischema.json", "dialogs.schema.json")]
FILES.append(os.path.join(HERE, "..", "txrules", "rf_params.json"))   # the RF / TX Rules page rfpage.c draws
PDX, PDY, SPX, SPY, GPX, GPY = 6, 3, 4, 3, 4, 2   # Nuklear's window padding, row spacing, group padding
WIN_BORDER, GROUP_BORDER, SCROLLBAR = 2, 1, 10      # Nuklear's defaults; main.c leaves them


def style_from_c() -> None:
    """the padding and spacing main.c sets on ctx.style.window, read each load"""
    global PDX, PDY, SPX, SPY, GPX, GPY
    try:
        with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
            src = f.read()
    except OSError:
        return
    for field, names in (("padding", ("PDX", "PDY")), ("spacing", ("SPX", "SPY")), ("group_padding", ("GPX", "GPY"))):
        m = re.search(r"ctx\.style\.window\." + field + r"\s*=\s*nk_vec2\s*\(\s*([\d.]+)\s*,\s*([\d.]+)\s*\)", src)
        if m:
            globals()[names[0]], globals()[names[1]] = float(m.group(1)), float(m.group(2))
BG, FIELD, TXT, DIM, ACC, BAR = "#000000", "#1e1e1e", "#e6e6e6", "#8c8c8c", "#ffffff", "#3c3c3c"
BAD, TODO = "#ff3a3a", "#5a5a5a"
MENU_INDENT = 14                                   # a submenu item, one level in: room for its dot
AREAS = ("spectro", "plot", "bat", "logview", "callflow", "callstate")   # a cell as tall as the space left
EV_VIEWS = ("plot", "callflow", "callstate")       # the Event Log's views, in the order of CT_VIEWS in main.c


def c_sizes() -> dict:
    out = {"ww": 800, "wh": 600, "MENU_H": 30, "STAT_H": 34, "BAR_H": 28, "SB_H": 22, "DOCK_W": 244,
           "FONT_W": 6, "FONT_H": 13, "DLG_MARGIN": 0}
    for name in ("main.c", "font.h"):
        try:
            with open(os.path.join(HERE, name), encoding="utf-8") as f:
                src = f.read()
        except OSError:
            continue
        for k in list(out):
            m = re.search(r"#define\s+" + k + r"\s+(\d+)", src)
            if m:
                out[k] = int(m.group(1))
        m = re.search(r"static int ww\s*=\s*(\d+),\s*wh\s*=\s*(\d+)", src)
        if m:
            out["ww"], out["wh"] = int(m.group(1)), int(m.group(2))
    return out


def scope_name(scope: str) -> str:
    s = (scope or "")[len("#/properties/"):]
    return s.replace("/properties/", ".").replace("~1", "/").replace("~0", "~")


def rule_holds(rule, defs: dict) -> bool:
    """a JSON Forms SHOW rule, the c89 SETSHOW, against every setting at its schema default"""
    if not rule:
        return True
    c = rule.get("condition") or {}
    for x in (c.get("conditions") if c.get("type") == "AND" else [c]):
        sch, v = x.get("schema") or {}, (defs.get(scope_name(x.get("scope"))) or {}).get("default")
        if v not in ([sch["const"]] if "const" in sch else sch.get("enum", [])):
            return False
    return True


RF_AUDIO_ONLY = {"dev": ("fm",), "af": ("fm", "am", "ssb")}    # main.c rf_used


class Canvas:
    """the drawing calls the preview makes, to a tkinter Canvas or to a pixel buffer for --png"""

    def __init__(self, cv=None, w=800, h=600):
        self.cv, self.w, self.h = cv, w, h
        self.items, self.problems, self.boxes = [], [], []
        self.by_region = {}

    def rect(self, x, y, w, h, fill=None, outline=None, dash=None, tag=None):
        if self.cv is not None:
            self.cv.create_rectangle(x, y, x + w, y + h, fill=fill or "", outline=outline or "", dash=dash,
                                     tags=(tag,) if tag else ())
        self.items.append(("rect", x, y, w, h, fill, outline))

    def text(self, x, y, s, colour=TXT, box_w=None, font_w=6, name=""):
        if box_w is not None and len(s) * font_w > box_w + 0.5:
            self.problems.append(("no fit", "%s: %r needs %d px, box %d" % (name or s, s, len(s) * font_w, box_w),
                                  (x, y, box_w)))
            fits = max(0, int(box_w // font_w))
            shown = s[:fits]
            colour = BAD
        else:
            shown = s
        if self.cv is not None:
            self.cv.create_text(x, y, text=shown, anchor="nw", fill=colour, font=("Courier", -10))
        self.items.append(("text", x, y, shown, colour))

    def line(self, xa, ya, xb, yb, colour=TXT, width=1):
        if self.cv is not None:
            self.cv.create_line(xa, ya, xb, yb, fill=colour, width=width)
        self.items.append(("line", xa, ya, xb, yb, colour, width))

    def poly(self, pts, colour=TXT):
        if self.cv is not None:
            self.cv.create_polygon(*[v for p in pts for v in p], fill=colour, outline="")
        self.items.append(("poly", pts, colour))

    def oval(self, x, y, w, h, colour=TXT):
        if self.cv is not None:
            self.cv.create_oval(x, y, x + w, y + h, fill=colour, outline="")
        self.items.append(("oval", x, y, w, h, colour))


class Preview:
    def __init__(self):
        self.sz = c_sizes()
        self.docs = {}
        self.err = ""
        self.tab = 0
        self.page = 0
        self.show_todo = False      # elements c89 has no widget for yet
        self.show_when = False      # elements drawn only in a state, options.when
        self.ev_view = 0            # the Event Log's view: Timeline, Call flow, State chart, as CT_VIEWS in main.c
        self.chart_pick = 0         # Help > Protocol charts' chart, and Help > Tutorial's page, turned by clicks
        self.tut_page = 0
        self.full = False           # long pages and lists drawn whole, the canvas as tall as they need
        self.need_h = 0

    def load(self) -> bool:
        docs = {}
        for p in FILES:
            try:
                with open(p, encoding="utf-8") as f:
                    docs[os.path.basename(p)] = json.load(f)
            except FileNotFoundError:
                docs[os.path.basename(p)] = None
            except ValueError as e:
                self.err = "%s: %s" % (os.path.basename(p), e)
                return False
        self.docs, self.err, self.sz = docs, "", c_sizes()
        style_from_c()
        return True

    # ---- main window

    def regions(self) -> dict:
        out = {}

        def walk(el):
            o = el.get("options") or {}
            if o.get("region"):
                out[o["region"]] = el
            for e in el.get("elements", []):
                walk(e)
        if self.docs.get("main.uischema.json"):
            walk(self.docs["main.uischema.json"])
        return out

    def draw_main(self, c: Canvas) -> None:
        s = self.sz
        ww, wh = s["ww"], s["wh"]
        top = s["MENU_H"] + s["STAT_H"]
        ph = wh - top - s["BAR_H"] - s["SB_H"]
        try:
            self.crows = ui_csrc.read()
        except Exception as e:  # main.c the reader cannot follow: draw with no C rows and say so
            self.crows = {}
            c.problems.append(("c src", "main.c rows not read: %s" % e, (0, 0, 0)))
        self.cname = ui_csrc.by_name(self.crows)
        regs = self.regions()
        c.rect(0, 0, ww, wh, fill=BG)
        box = {"bar-menu": (0, 0, ww, s["MENU_H"]), "bar-status": (0, s["MENU_H"], ww, s["STAT_H"]),
               "dock-io": (0, top, s["DOCK_W"], ph), "dock-center": (s["DOCK_W"], top, ww - s["DOCK_W"], ph),
               "bar-pll": (0, wh - s["SB_H"] - s["BAR_H"], ww, s["BAR_H"]), "statusbar": (0, wh - s["SB_H"], ww, s["SB_H"])}
        try:
            flags = ui_csrc.window_flags()
        except Exception:  # main.c the reader cannot follow: no borders, no scrollbars
            flags = {}
        for name, (x, y, w, h) in box.items():
            el = regs.get(name)
            first = len(c.boxes)
            fl = flags.get(name, {"NO_SCROLLBAR"})
            bd = WIN_BORDER if "BORDER" in fl else 0
            sb = 0 if "NO_SCROLLBAR" in fl else SCROLLBAR
            x, y, w, h = x + bd, y + bd, w - 2 * bd - sb, h - 2 * bd
            if bd:
                c.rect(x - bd, y - bd, w + 2 * bd + sb, h + 2 * bd, outline=BAR)
            if el is None:
                c.text(x + PDX, y + PDY, "%s: no region in main.uischema.json" % name, BAD)
                continue
            kids = el.get("elements", [])
            if name == "bar-menu":
                self.menubar(c, kids, x + PDX, y + PDY)
            elif name == "bar-status":
                self.modebar(c, kids, x + PDX, y + PDY, w - 2 * PDX)
            elif name == "dock-center":
                self.center(c, kids, x + PDX, y + PDY, w - 2 * PDX, y + h - PDY)
            elif name in ("bar-pll", "statusbar"):
                rh = max([r["h"] for r in self.crows.get(name, [])] or [20])
                self.items(c, kids, name, x + PDX, y + max(0, (h - rh) // 2), w - 2 * PDX, y + h)
            else:
                self.items(c, kids, name, x + PDX, y + PDY, w - 2 * PDX, y + h - PDY)
            c.by_region[name] = c.boxes[first:]

    def label_of(self, el: dict) -> str:
        o = el.get("options") or {}
        if el.get("type") == "Control":
            return el.get("label") or scope_name(el.get("scope"))
        return el.get("label") or o.get("name") or el.get("type", "")

    def cell(self, c, cell, x, y, w, h, el=None):
        """one Nuklear cell: its look from the C widget call, its text from C or, for text C builds at run time, the
        definition's label or the name, dim"""
        fw = self.sz["FONT_W"]
        kind = cell["kind"] if cell else "label"
        name = (cell or {}).get("name") or (scope_name(el.get("scope")) if el else "")
        if name in AREAS:
            kind = "area"
        if name:
            c.boxes.append((name, x, y, w, h))
        text = (cell or {}).get("text")
        live = not text
        if live:
            text = (el.get("label") if el and el.get("label") else name) if (el or name) else ""
        col = DIM if live else TXT
        if kind == "button":
            c.rect(x, y, w, h, fill=FIELD, outline=BAR)
            c.text(x + 4, y + (h - 13) // 2, text, col, w - 8, fw, name)
        elif kind == "combo":
            c.rect(x, y, w, h, fill=FIELD, outline=BAR)
            c.text(x + 4, y + (h - 13) // 2, text, col, w - 22, fw, name)
            c.text(x + w - 12, y + (h - 13) // 2, "v", DIM)
        elif kind in ("slider", "progress"):
            c.rect(x, y + h // 2 - 2, w, 4, fill=BAR)
            c.rect(x + w // 2, y + 2, 8, h - 4, fill=DIM)
        elif kind == "property":
            c.rect(x, y, w, h, fill=FIELD, outline=BAR)
            c.text(x + 4, y + (h - 13) // 2, "<", DIM)
            c.text(x + w - 10, y + (h - 13) // 2, ">", DIM)
        elif kind == "check":
            c.rect(x, y + 3, h - 6, h - 6, outline=DIM)
            c.text(x + h, y + (h - 13) // 2, text, col, w - h, fw, name)
        elif kind == "area" and name in ("callflow", "callstate"):
            self.call_view(c, name, x, y, w, h)
        elif kind == "area":
            c.rect(x, y, w, h, fill=FIELD, outline=BAR)
            c.text(x + 4, y + 4, name, DIM)
        elif kind == "space":
            pass
        else:
            c.text(x, y + (h - 13) // 2, text, col if cell and cell.get("name") else DIM, w, fw, name)

    def widths(self, row, w):
        n = row["cols"]
        r = row.get("ratio")
        if r and row.get("static"):
            return [float(v) for v in r[:n]] + [80.0] * (n - len(r))
        avail = w - SPX * (n - 1)
        if r and len(r) >= n:
            rest = [v for v in r[:n]]
            zero = [i for i, v in enumerate(rest) if v == 0]
            left = max(0.0, 1.0 - sum(rest))
            return [avail * (v if v else left / max(1, len(zero))) for v in rest]
        return [avail / n] * n

    def row_lines(self, c, row, cells, x, y, w, bottom, els=None):
        """cells into the row's columns, wrapping into more lines of the same layout; returns the y after it"""
        ws = self.widths(row, w)
        h = row["h"]
        for k in range(0, max(1, len(cells)), row["cols"]):
            if y + h > bottom:
                return bottom + 1
            cx = x
            for i, cl in enumerate(cells[k:k + row["cols"]]):
                if cl is not None:
                    self.cell(c, cl, cx, y, ws[i], h, (els or {}).get(cl.get("name")))
                cx += ws[i] + SPX
            y += h + SPY
        return y

    def items(self, c, kids, region, x, y, w, bottom):
        """elements in definition order; Controls that share a C row in a run draw that row once, with its fixed
        text; a Control away from its row partners gets a row of its own, at its C height"""
        rows = self.crows.get(region, [])
        i, kids = 0, list(kids)
        while i < len(kids) and y <= bottom:
            el = kids[i]
            t = el.get("type")
            o = el.get("options") or {}
            if t == "Group":
                name = o.get("name", "")
                hdr = next((r for r in rows if r["cells"] and r["cells"][0]["kind"] == "section"
                            and r["cells"][0].get("name") == name), None)
                fw = self.sz["FONT_W"]
                c.rect(x, y, w, 20, fill=BAR, outline=BAR if o.get("c89") is not False else TODO)
                c.boxes.append((name, x, y, w, 20))
                c.text(x + 4, y + 3, "^", TXT)
                c.text(x + 18, y + 3, self.label_of(el), TXT, w - 22, fw, name)
                y += 20 + SPY
                body_h = (hdr or {}).get("body_h") or 0
                gb = min(bottom, y + body_h - 24) if body_h > 0 else bottom
                if body_h > 0:
                    c.rect(x, y, w, gb - y, outline=BAR)
                gi = GROUP_BORDER if body_h > 0 else 0
                end = self.items(c, el.get("elements", []), region, x + gi + GPX, y + gi + GPY, w - 2 * (gi + GPX),
                                 gb - gi - GPY)
                if end - SPY > gb - gi - GPY and body_h > 0:
                    c.problems.append(("no fit", "%s: its rows need more than the %d px sec_begin gives it"
                                       % (name, body_h - 24), (x, gb, w)))
                y = (gb + SPY) if body_h > 0 else end
                i += 1
                continue
            if t in ("HorizontalLayout", "VerticalLayout"):
                y = self.items(c, el.get("elements", []), region, x, y, w, bottom)
                i += 1
                continue
            name = scope_name(el.get("scope"))
            if name in EV_VIEWS:                       # the Event Log draws one of its views, the one picked
                if EV_VIEWS.index(name) != self.ev_view:
                    i += 1
                    continue
                if name != "plot":                     # ui_callview's group, the height of what is left
                    h = max(40, bottom - y - self.after_h(kids[i + 1:], rows))
                    c.boxes.append((name, x, y, w, h))
                    self.call_view(c, name, x, y, w, h)
                    y += h + SPY
                    i += 1
                    continue
            elif o.get("when") and not self.show_when or o.get("c89") is False and not self.show_todo:
                i += 1
                continue
            if o.get("c89") is False:
                if y + 18 <= bottom:
                    c.rect(x, y, w, 18, outline=TODO, dash=(3, 3))
                    c.text(x + 4, y + 2, name + "  no c89 widget yet", TODO)
                y += 18 + SPY
                i += 1
                continue
            loc = self.cname.get(name)
            if not loc or loc[0] != region:
                c.rect(x, y, w, 20, outline=BAD, dash=(2, 2))
                c.text(x + 4, y + 3, name + ("  C draws it in " + loc[0] if loc else "  no such widget in main.c"),
                       BAD)
                y += 20 + SPY
                i += 1
                continue
            row = rows[loc[1]]
            run = {name: el}
            j = i + 1
            while j < len(kids) and kids[j].get("type") == "Control":
                n2 = scope_name(kids[j].get("scope"))
                l2 = self.cname.get(n2)
                if not l2 or l2[0] != region or l2[1] != loc[1] or n2 in run:
                    break
                run[n2] = kids[j]
                j += 1
            order = iter(list(run))                    # the registered slots of the row, in the definition's order
            cells, seen = [], set()
            for cl in row["cells"]:
                if cl.get("name") is None:
                    cells.append(cl)
                elif cl.get("name") in run and cl.get("name") not in seen:
                    # a name C gives a row twice, one cell for each side of a ?: choice, takes one slot
                    seen.add(cl.get("name"))
                    n2 = next(order)
                    cells.append(next(x for x in row["cells"] if x.get("name") == n2))
            if any(cl.get("name") in AREAS for cl in cells):
                h = max(40, bottom - y - self.after_h(kids[j:], rows))
                self.cell(c, next(cl for cl in cells if cl.get("name") in run), x, y, w, h, el)
                y += h + SPY
            else:
                y = self.row_lines(c, row, cells, x, y, w, bottom, run)
            i = j
        return y

    def after_h(self, rest, rows):
        """the height the rows after a plot take, so the plot fills what is left above them"""
        h = 0
        seen = set()
        for el in rest:
            loc = self.cname.get(scope_name(el.get("scope")))
            if loc and loc[1] not in seen:
                seen.add(loc[1])
                h += rows[loc[1]]["h"] + SPY if loc[1] < len(rows) else 0
        return h

    def modebar(self, c, kids, x, y, w):
        """bar-status: an axis label and its menu a Control, in the ratio row main.c gives ui_status"""
        rows = self.crows.get("bar-status", [])
        row = rows[0] if rows else {"h": 22, "cols": 2 * max(1, len(kids)), "ratio": None, "cells": []}
        ws = self.widths(row, w)
        fw = self.sz["FONT_W"]
        cx = x
        for i, el in enumerate(kids):
            if 2 * i + 1 >= len(ws):
                c.text(cx, y, self.label_of(el) + ": no column left in the C row", BAD)
                break
            lab = self.label_of(el)
            c.text(cx, y + (row["h"] - 13) // 2, lab, DIM, ws[2 * i], fw, scope_name(el.get("scope")))
            cx += ws[2 * i] + SPX
            self.cell(c, {"kind": "combo", "text": None, "name": scope_name(el.get("scope"))}, cx, y, ws[2 * i + 1],
                      row["h"], {"label": "..."})
            cx += ws[2 * i + 1] + SPX

    def menubar(self, c, kids, x, y):
        """the menu titles at the column widths ui_menu pushes, nk_layout_row_push"""
        fw = self.sz["FONT_W"]
        try:
            cm = {m["name"]: m for m in ui_csrc.menus()}
        except Exception:  # main.c the reader cannot follow: fall back to the text widths
            cm = {}
        for el in kids:
            t = self.label_of(el)
            w = (cm.get((el.get("options") or {}).get("name")) or {}).get("w") or len(t) * fw + 16
            c.text(x + 8, y + 4, t, TXT, w - 8, fw, (el.get("options") or {}).get("name", ""))
            x += w + SPX

    def center(self, c, kids, x, y, w, bottom):
        cats = next((e for e in kids if e.get("type") == "Categorization"), None)
        if not cats:
            c.text(x, y, "dock-center: no Categorization of tabs", BAD)
            return
        tabs = cats.get("elements", [])
        if not tabs:
            return
        fw = self.sz["FONT_W"]
        self.tab = min(self.tab, len(tabs) - 1)
        each = (w - SPX * (len(tabs) - 1)) / len(tabs)
        for i, t in enumerate(tabs):
            bx = x + i * (each + SPX)
            on = i == self.tab
            text = t.get("label", "")
            c.rect(bx, y, each, 26, fill=ACC if on else FIELD, outline=BAR, tag="tab%d" % i)
            c.text(bx + (each - len(text) * fw) / 2, y + 6, text, BG if on else TXT, each - 8, fw,
                   (t.get("options") or {}).get("name", ""))
        y += 26 + SPY
        self.items(c, tabs[self.tab].get("elements", []), "dock-center", x, y, w, bottom)

    # ---- Settings dialog

    def pages(self) -> list:
        ui = self.docs.get("settings.uischema.json") or {}
        return ui.get("elements", [])

    def dialog_pages(self) -> list:
        """the Settings window's page list, in the Settings menu's order and nesting: a dict a row, label, depth,
        heading, page; page None on a heading with no page of its own.  A menu item no page has the label of is a new
        page with nothing on it yet; pages the menu never names follow under "not in the menu"."""
        pages = self.pages()
        menu = next((g for g in self.menu_groups() if (g.get("options") or {}).get("name") == "menu.Settings"), None)
        if not menu:
            return [{"label": p.get("label", ""), "depth": 0, "heading": False, "page": p} for p in pages]
        by_label = {p.get("label"): p for p in pages}
        out, used = [], set()
        for el, depth, head in self.menu_rows(menu.get("elements", [])):
            if el.get("type") == "Group":
                out.append({"label": el.get("label", ""), "depth": depth, "heading": True, "page": None})
                continue
            name = scope_name(el.get("scope"))
            key = name.split("menu.Settings.", 1)[-1]
            label = el.get("label") or key
            pg = by_label.get(key) or by_label.get(label)
            if pg is not None:
                used.add(id(pg))
            out.append({"label": label, "depth": depth, "heading": head, "name": name, "new": pg is None,
                        "page": pg if pg is not None else {"label": label, "elements": []}})
        rest = [p for p in pages if id(p) not in used]
        if rest:
            out.append({"label": "not in the menu", "depth": 0, "heading": True, "page": None, "orphan": True})
            out += [{"label": p.get("label", ""), "depth": 1, "heading": False, "page": p, "orphan": True} for p in rest]
        return out

    def page_views(self) -> list:
        """the rows of dialog_pages that are a page, in order"""
        return [r for r in self.dialog_pages() if r["page"] is not None]

    def settings_views(self) -> list:
        """(view name, page index, row) for every row of the page list, the View list's settings entries: indented
        and dotted the way the menu nests them; a heading with no page of its own shows the first page under it"""
        out, i = [], 0
        for r in self.dialog_pages():
            out.append(("settings, " + "    " * r["depth"] + ("\u2022 " if r["depth"] else "") + r["label"], i, r))
            if r["page"] is not None:
                i += 1
        return out

    def page_view(self, pred) -> str:
        """the view name of the first page row pred accepts, "" when none does"""
        return next((n for n, _, r in self.settings_views() if r["page"] is not None and pred(r)), "")

    def defaults(self) -> dict:
        out = {}
        sc = self.docs.get("settings.schema.json") or {}
        for sec, obj in sc.get("properties", {}).items():
            for f, p in obj.get("properties", {}).items():
                out[sec + "." + f] = p
        return out

    def draw_settings(self, c: Canvas, extra=None) -> int:
        """the Settings window; full length grows it until the page and the page list fit: a first pass on a canvas
        nobody sees measures what still overflows.  Returns the px the page still needs."""
        if self.full and extra is None:
            over = self.draw_settings(Canvas(None, self.sz["ww"], self.sz["wh"]), 0)
            return self.draw_settings(c, over + 2 * PDY if over else 0)
        s = self.sz
        ww, wh, fw = s["ww"], s["wh"], s["FONT_W"]
        dw, dh = min(ww - 40, 760), min(wh - 60, 560)
        x0, y0 = (ww - dw) // 2, 20
        rows = self.dialog_pages()
        pages = [r["page"] for r in rows if r["page"] is not None]
        need_list = 4 + len(rows) * (24 + SPY)
        if self.full and pages:
            pg = pages[min(self.page, len(pages) - 1)]
            need = 24 + sum((22 + SPY if g.get("type") == "Group" else 0) +
                            (24 + SPY) * len(g.get("elements", []) if g.get("type") == "Group" else [g])
                            for g in pg.get("elements", [])) + 2 * PDY
            dh = max(dh, need + 100)
        if self.full:
            dh = max(dh, need_list + 100) + (extra or 0)
        self.need_h = y0 + dh + 20
        c.rect(0, 0, ww, max(wh, self.need_h), fill=BG)
        c.rect(x0, y0, dw, dh, fill=BG, outline=ACC)
        c.text(x0 + 6, y0 + 4, "Settings", TXT)
        if not pages:
            c.text(x0 + 8, y0 + 30, "no pages in settings.uischema.json", BAD)
            return 0
        self.page = min(self.page, len(pages) - 1)
        lx, ly, lw, lh = x0 + PDX, y0 + 30, 170, dh - 100
        c.rect(lx, ly, lw, lh, outline=BAR)
        i = 0
        for k, r in enumerate(rows):
            ry = ly + 2 + k * (24 + SPY)
            if ry + 24 > ly + lh:
                c.text(lx + 6, ly + lh - 14, "... %d more, scrolls" % (len(rows) - k), DIM)
                break
            ix = lx + 2 + r["depth"] * MENU_INDENT
            iw = lw - 4 - r["depth"] * MENU_INDENT
            if r["depth"]:
                c.text(ix - 8, ry + 5, "\u2022", DIM)
            bad = r.get("new") or r.get("orphan")
            if r["page"] is None:
                c.text(ix + 4, ry + 5, r["label"], BAD if r.get("orphan") else ACC, iw - 8, fw, "settings-heading")
                continue
            c.rect(ix, ry, iw, 24, fill=BAR if i == self.page else None, outline=BAD if bad else None,
                   tag="page%d" % i)
            c.text(ix + 4, ry + 5, r["label"], BAD if bad else (ACC if r["heading"] else TXT), iw - 8, fw,
                   "settings-tab")
            i += 1
        if len(rows) * (24 + SPY) > lh:
            c.problems.append(("no fit", "Settings page list: %d rows need %d px, the list is %d" % (
                len(rows), need_list, lh), (lx, ly, lw)))
        rx, rw = lx + lw + SPX, dw - lw - 40
        c.rect(rx, ly, rw, lh, outline=BAR)
        page = pages[self.page]
        sel = [r for r in rows if r["page"] is not None][self.page]
        y, bottom = ly + PDY, ly + lh - PDY
        if sel.get("new"):
            c.text(rx + PDX, y + 3, "new in the menu: no page of settings.uischema.json has the label %r yet"
                   % sel["label"], BAD, rw - 2 * PDX, fw, "page hint")
            y += 20 + SPY
        elif sel.get("orphan"):
            c.text(rx + PDX, y + 3, "the Settings menu does not name this page", BAD, rw - 2 * PDX, fw, "page hint")
            y += 20 + SPY
        drawn = (page.get("options") or {}).get("drawnBy")
        if not drawn:
            hint = "Bright labels reach the engine on OK; grey fields are stored in ne0k-nuklear.cfg only." \
                if page.get("label") == "OFDM" else "Grey fields are stored in ne0k-nuklear.cfg only (not wired to the demo engine)."
            if any((e.get("options") or {}).get("c89") is False for g in page.get("elements", [])
                   for e in g.get("elements", [])):
                c.text(rx + PDX, y + 3, hint, DIM, rw - 2 * PDX, fw, "page hint")
                y += 20 + SPY
                hint = "Dim label, grey box: a setting the c89 build has no field for yet."
            c.text(rx + PDX, y + 3, hint, DIM, rw - 2 * PDX, fw, "page hint")
            y += 20 + SPY
        if drawn:
            c.text(rx + PDX, y, "drawn by %s in C, not from this file" % drawn, DIM)
            y += 24
        defs = self.defaults()
        elements = self.rf_groups() if drawn == "rfpage.c" else page.get("elements", [])
        for g in elements:
            items = g.get("elements", []) if g.get("type") == "Group" else [g]
            if not self.show_when and any(e.get("type") == "Control" for e in items):   # as main.c: a note goes
                # with the field after it, a heading
                vis, keep = [], []      # with the first field shown
                for el in reversed(items):
                    if el.get("type") == "Label":
                        if keep and keep[-1]:
                            vis.append(el)
                        continue
                    shown = rule_holds(el.get("rule"), defs)
                    keep.append(shown)
                    if shown:
                        vis.append(el)
                items = list(reversed(vis))
                if not items:
                    continue
            if g.get("type") == "Group":
                if y < bottom:
                    c.text(rx + PDX, y + 4, g.get("label", ""), ACC, rw - 2 * PDX, fw, "group")
                y += 22 + SPY
            for el in items:
                if el.get("type") == "Label":
                    if y < bottom:
                        c.text(rx + PDX, y + 5, el.get("text", ""), DIM, rw - 2 * PDX, fw, "note")
                    y += 20 + SPY
                    continue
                hidden = not rule_holds(el.get("rule"), defs)    # SETSHOW: C leaves it out at the defaults
                if hidden and not self.show_when:
                    continue
                if y < bottom:
                    key = scope_name(el.get("scope"))
                    p = el.get("_prop") or defs.get(key, {})
                    o = el.get("options") or {}
                    todo = o.get("c89") is False or hidden
                    lw2 = int((rw - 2 * PDX) * 0.52)
                    c.text(rx + PDX, y + 5, el.get("label") or key, DIM if todo else TXT, lw2 - 4, fw, key)
                    v = p.get("default", "")
                    titled = {str(ch.get("const")): ch.get("title") for ch in p.get("oneOf", [])}
                    v = ("on" if v else "off") if isinstance(v, bool) else titled.get(str(v)) or str(v)
                    browse = o.get("format") in ("file", "folder", "device")
                    fx, fwid = rx + PDX + lw2, rw - 2 * PDX - lw2 - (60 + SPX if browse else 0)
                    c.rect(fx, y, fwid, 24, fill=FIELD, outline=TODO if todo else BAR)
                    c.text(fx + 4, y + 5, v or ("." if browse else ""), TXT, fwid - 8 - (14 if "enum" in p else 0),
                           fw, key)
                    if "enum" in p:
                        c.text(fx + fwid - 14, y + 5, "v", DIM)
                    if browse:
                        c.rect(fx + fwid + SPX, y, 60, 24, fill=BAR, outline=BAR)
                        c.text(fx + fwid + SPX + 6, y + 5, "Browse" if o["format"] != "device" else "Pick", TXT, 48,
                               fw, key + " browse")
                y += 24 + SPY
        gone = (page.get("options") or {}).get("removed") or []
        if gone:
            if y < bottom:
                c.text(rx + PDX, y + 4, "Removed from this page", BAD, rw - 2 * PDX, fw, "group")
            y += 22 + SPY
            for r in gone:
                if y < bottom:
                    c.text(rx + PDX, y + 5, "%s: %s" % (r.get("key"), r.get("why")), DIM, rw - 2 * PDX, fw, "removed")
                y += 20 + SPY
        if y > bottom:
            c.text(rx + rw - 120, bottom - 14, "scrolls: %d px more" % (y - bottom), DIM)
        by = y0 + dh - 34
        for i, t in enumerate(("OK", "Cancel", "Restore Defaults (this page)")):
            bw = (dw - 2 * PDX - 3 * SPX) / 4
            c.rect(x0 + PDX + i * (bw + SPX), by, bw, 26, fill=FIELD, outline=BAR)
            c.text(x0 + PDX + i * (bw + SPX) + 6, by + 6, t, TXT, bw - 12, fw, "dlg button")
        return max(0, int(y - bottom))

    def rf_mod(self) -> str:
        """the RF page's modulation at the defaults: mod, blank = iq on the Complex modem, else fm"""
        d = self.defaults()
        return "iq" if (d.get("general.phy") or {}).get("default") == "complex" else "fm"

    def rf_groups(self) -> list:
        """the RF / TX Rules page as rfpage.c builds it at run time: a Group a "groups" entry of rf_params.json"""
        rf = self.docs.get("rf_params.json") or {}
        out = []
        for name in rf.get("groups", []):
            els = []
            for prm in rf.get("params", []):
                if prm.get("group") != name:
                    continue
                if not self.show_when and prm.get("key") in RF_AUDIO_ONLY and self.rf_mod() not in RF_AUDIO_ONLY[prm["key"]]:
                    continue                           # main.c rf_used: an audio modulation's field, hidden on I/Q
                prop = {"default": prm.get("default") if prm.get("default") is not None else ""}
                if prm.get("kind") == "choice":
                    prop["enum"] = [ch.get("value", ch) if isinstance(ch, dict) else ch
                                    for ch in prm.get("choices", [])] or [""]
                    if prop["default"] == "":
                        prop["default"] = prop["enum"][0] or "from ism_rules.json " + str(prm.get("choices_from", ""))
                if prm.get("kind") == "flag":
                    prop["default"] = bool(prm.get("default"))
                els.append({"type": "Control", "scope": "#/properties/rf." + str(prm.get("key")),
                            "label": prm.get("label") or prm.get("key"), "_prop": prop})
            out.append({"type": "Group", "label": name, "elements": els})
        return out

    # ---- the menus and the dialogs they open

    def menu_groups(self) -> list:
        bar = self.regions().get("bar-menu") or {}
        return [e for e in bar.get("elements", []) if e.get("type") == "Group"]

    def draw_menu(self, c: Canvas, idx: int) -> None:
        """the main window with one menu open: its items in the definition's order, their text, the popup size and
        the column widths from ui_menu in main.c"""
        self.draw_main(c)
        fw = self.sz["FONT_W"]
        groups = self.menu_groups()
        if idx >= len(groups):
            return
        cm = {m["name"]: m for m in ui_csrc.menus()}
        x = PDX
        for g in groups[:idx]:
            x += (cm.get((g.get("options") or {}).get("name"), {}).get("w") or 50) + SPX
        g = groups[idx]
        m = cm.get((g.get("options") or {}).get("name"), {"w": 50, "popup": (200, 100), "items": [], "title": g.get("label")})
        c.rect(x, PDY, m["w"], 22, fill=BAR)
        c.text(x + 8, PDY + 4, m.get("title") or g.get("label", ""), TXT)
        pw, ph = m["popup"]
        y0 = PDY + 22
        items = self.menu_rows(g.get("elements", []))
        ctext = {i["name"]: i for i in m["items"]}
        need = PDY + len(items) * (22 + SPY) + PDY
        if need > ph + 0.5:
            c.problems.append(("no fit", "%s: %d items need %d px, ui_menu gives the popup %d" % (
                g.get("label"), len(items), need, ph), (x, y0, pw)))
        h = max(ph, need) if self.full else ph
        c.rect(x, y0, pw, h, fill=BG, outline=ACC)
        y = y0 + PDY
        for k, (el, depth, head) in enumerate(items):
            if y + 22 > y0 + h:
                c.text(x + PDX, y0 + h - 14, "... %d more, cut" % (len(items) - k), BAD)
                break
            if el.get("type") == "Group":
                # a submenu heading with no page of its own: its label, the items under it indented
                o = el.get("options") or {}
                c.text(x + PDX + 4, y + 4, el.get("label", ""), ACC, pw - 2 * PDX - 8, fw, o.get("name"))
                c.boxes.append((o.get("name"), x + PDX, y, pw - 2 * PDX, 22))
                y += 22 + SPY
                continue
            name = scope_name(el.get("scope"))
            ci = ctext.get(name)
            text = el.get("label") or (ci["text"] if ci else name.split(".", 2)[-1])
            target = self.opens_view((ci or {}).get("opens")) or self.page_view(lambda r: r.get("name") == name)
            ix = x + PDX + depth * MENU_INDENT
            iw = pw - 2 * PDX - depth * MENU_INDENT
            c.rect(ix, y, iw, 22, fill=FIELD if target else None,
                   outline=None if ci else BAD, tag=("open:" + target) if target else None)
            if depth:
                c.text(ix - 8, y + 4, "\u2022", DIM)
            c.text(ix + 4, y + 4, text, (ACC if head else TXT) if ci else BAD, iw - 8, fw, name)
            if target:
                c.text(x + pw - PDX - 12, y + 4, ">", DIM)
            c.boxes.append((name, ix, y, iw, 22))
            y += 22 + SPY
        self.need_h = max(self.sz["wh"], y0 + h + 10)

    @staticmethod
    def menu_rows(elements: list, depth: int = 0) -> list:
        """a menu's elements as rows of (element, depth, heading): a submenu Group is a heading row, its parent Control
        when its first element has options.parent, else its label, then its other elements one level in"""
        rows = []
        for el in elements:
            if el.get("type") != "Group":
                rows.append((el, depth, False))
                continue
            kids = el.get("elements", [])
            if kids and (kids[0].get("options") or {}).get("parent"):
                rows.append((kids[0], depth, True))
                kids = kids[1:]
            else:
                rows.append((el, depth, True))
            rows += Preview.menu_rows(kids, depth + 1)
        return rows

    def opens_view(self, opens):
        if not opens:
            return ""
        if opens[0] == "settings":
            pages = self.pages()
            if opens[1] >= len(pages):
                return ""
            return self.page_view(lambda r: r["page"] is pages[opens[1]])
        for cat in (self.docs.get("dialogs.uischema.json") or {}).get("elements", []):
            if (cat.get("options") or {}).get("dlg") == opens[1]:
                return "dialog, %s" % cat.get("label")
        return ""

    def call_view(self, c: Canvas, name: str, x, y, w, h) -> None:
        """the Event Log's Call flow or State chart, as ui_callview draws them, on mode_seq.py's clean scenario"""
        import ui_modes
        c.rect(x, y, w, h, fill=BG, outline=BAR)
        if name == "callflow":
            ui_modes.callflow(c, x + 1, y + 1, w - 2, h - 2)
            return
        tab = ui_modes.read()
        m = next((i for i, M in enumerate(tab.get("MC_MACHINES", [])) if M[0] == "link.handshake" and M[1] == "handshake"), -1)
        if m < 0:
            c.text(x + 8, y + 8, "No chart: modes_tab.h has no link.handshake machine.", DIM)
            return
        ev = ui_modes.sample_trace()
        seen = [b for _, k, a, b in ev if k == "S"]
        cur = seen[-1] if seen else None
        M = tab["MC_MACHINES"][m]
        s = next((st for st in tab["MC_STATES"][M[6]:M[6] + M[7]] if st[0] == cur), None)
        sx, sy = (max(0, s[3] - 200), max(0, s[4] - 60)) if s else (0, 0)    # Follow live scrolls to the state now
        ui_modes.chart(ui_modes.Clip(c, x + 1, y + 1, w - 2, h - 2), tab, M, x + 11 - sx, y + 11 - sy, cur, seen)
        c.text(x + 6, y + h - 16, "sample: the initiator's clean handshake, mode_seq.py", DIM)

    def draw_dialog(self, c: Canvas, idx: int) -> None:
        """a dialog over the main window: its text and widgets from dialogs.uischema.json, its size from ui_info"""
        under = Canvas(None, self.sz["ww"], self.sz["wh"])
        self.draw_main(under)
        self.draw_main(c)
        fw = self.sz["FONT_W"]
        cats = (self.docs.get("dialogs.uischema.json") or {}).get("elements", [])
        if idx >= len(cats):
            return
        cat = cats[idx]
        n = (cat.get("options") or {}).get("dlg")
        d = ui_csrc.dialogs().get(n, {"size": (560, 230)})
        dw, dh = d["size"]
        lines = [e for e in cat.get("elements", [])]
        # ui_info's fit to the window: DLG_MARGIN of it left showing, dialogs 5 and up shorter, moved up to fit
        ww, wh, mg = self.sz["ww"], self.sz["wh"], self.sz["DLG_MARGIN"]
        dw = min(dw, ww - 2 * mg)
        if n is not None and n >= 5:
            dh = min(dh, wh - 2 * mg)
        y0 = 60 if 60 + dh <= wh - mg else max(0, wh - mg - dh)
        x0 = (ww - dw) / 2
        order = ui_csrc.frame_order()
        listed = sorted(under.boxes, key=lambda b: next((k for k, r in enumerate(order)
                                                          if b in under.by_region.get(r, [])), len(order)))
        if self.full and n not in (6, 7):
            dsch = (self.docs.get("dialogs.schema.json") or {}).get("properties") or {}
            need = 30 + sum(20 + SPY for e in lines if e.get("type") == "Label") + 30 + 2 * PDY
            for e in lines:
                k = scope_name(e.get("scope"))
                if e.get("type") == "Control" and k not in ("inspect-list", "dlg-close"):
                    need += (20 + SPY if e.get("label") else 0) + (16 + SPY) * len(dsch.get(k, {}).get("examples") or [1])
            if any(scope_name(e.get("scope")) == "inspect-list" for e in lines):
                need += len(listed) * (16 + SPY) + 2 * PDY
            dh = max(dh, need)
        c.rect(x0, y0, dw, dh, fill=BG, outline=ACC)
        c.rect(x0, y0, dw, 24, fill=BAR)
        c.text(x0 + 6, y0 + 5, cat.get("label", ""), TXT, dw - 12, fw, "title")
        y, bottom = y0 + 30, y0 + dh - 30 - PDY
        if n in (6, 7):                                # drawn by C from modes_tab.h: ui_modes.py draws it the same way
            import ui_modes
            tab = ui_modes.read()
            if n == 6:
                self.chart_pick %= max(1, len(tab.get("MC_MACHINES") or [1]))
                c.boxes += ui_modes.charts_dialog(c, tab, x0, y0, dw, dh, self.chart_pick, PDX, SPY)
            else:
                self.tut_page %= max(1, len(tab.get("MC_PAGES") or [1]))
                c.boxes += ui_modes.tutorial_dialog(c, tab, x0, y0, dw, dh, self.tut_page, PDX, SPY)
            lines = [e for e in lines if e.get("type") == "Control" and scope_name(e.get("scope")) == "dlg-close"]
        for e in lines:
            if e.get("type") == "Label":
                st = (e.get("options") or {}).get("style")
                if y + 20 <= bottom:
                    c.text(x0 + PDX, y + 3, e.get("text", ""), ACC if st == "heading" else DIM if st == "dim" else TXT,
                           dw - 2 * PDX, fw, "dialog line")
                y += 20 + SPY
            elif e.get("type") == "Control" and scope_name(e.get("scope")) not in ("inspect-list", "dlg-close"):
                prop = ((self.docs.get("dialogs.schema.json") or {}).get("properties") or {}).get(
                    scope_name(e.get("scope")), {})
                todo = (prop.get("options") or {}).get("c89") is False
                ex = prop.get("examples") or [prop.get("description", "")]
                if e.get("label") or todo:
                    if y + 20 <= bottom:
                        c.text(x0 + PDX, y + 3, (e.get("label") or "") + ("  [not in c89 yet]" if todo else ""),
                               ACC, dw - 2 * PDX, fw, scope_name(e.get("scope")))
                    y += 20 + SPY
                for line in ex:
                    if y + 16 <= bottom:
                        c.rect(x0 + PDX, y, dw - 2 * PDX, 16, outline=TODO if todo else None)
                        c.text(x0 + 3 * PDX, y + 1, line, DIM if todo else TXT, dw - 4 * PDX, fw, "dialog line")
                    y += 16 + SPY
            elif scope_name(e.get("scope")) == "inspect-list":
                lh = (len(listed) * (16 + SPY) + 2 * PDY) if self.full else 360
                c.rect(x0 + PDX, y, dw - 2 * PDX, lh, outline=BAR)
                ly = y + PDY
                try:                              # the dot paths main.c's Inspect shows, ui_main.paths
                    sys.path.insert(0, HERE)
                    import ui_main
                    dot = ui_main.paths(self.docs.get("main.uischema.json"),
                                        (self.docs.get("main.schema.json") or {}).get("properties"))
                except (ImportError, OSError, ValueError, KeyError):
                    dot = {}
                for name, bx, by, bw, bh in listed:
                    if ly + 16 > y + lh:
                        break
                    c.text(x0 + 2 * PDX, ly + 1, "%-44s %4.0f,%4.0f  %4.0fx%-3.0f" % (dot.get(name, name)[:44], bx, by, bw, bh),
                           TXT, None, fw)
                    ly += 16 + SPY
                y += lh + SPY + 20 + SPY
        for e in lines:
            if e.get("type") == "Control" and scope_name(e.get("scope")) == "dlg-close":
                bw = (dw - 2 * PDX - 3 * SPX) / 4
                c.rect(x0 + PDX + 3 * (bw + SPX), y0 + dh - 26 - PDY, bw, 26, fill=FIELD, outline=BAR)
                c.text(x0 + PDX + 3 * (bw + SPX) + 6, y0 + dh - 26 - PDY + 6, e.get("label") or "Close", TXT, bw - 12, fw,
                       "dlg-close")
        self.need_h = max(self.sz["wh"], y0 + dh + 10)

    def draw(self, c: Canvas, kind: str, idx: int) -> None:
        self.need_h = self.sz["wh"]
        if kind == "main":
            self.tab, self.ev_view = idx, 0
            self.draw_main(c)
        elif kind == "evlog":
            self.tab, self.ev_view = idx // 100, idx % 100
            self.draw_main(c)
        elif kind == "menu":
            self.tab = 0
            self.draw_menu(c, idx)
        elif kind == "dialog":
            self.tab = 0
            self.draw_dialog(c, idx)
        else:
            self.page = idx
            self.draw_settings(c)

    def c89_problems(self) -> list:
        try:
            sys.path.insert(0, HERE)
            import ui_check
            import ui_main
            out = []
            if self.docs.get("main.uischema.json"):
                out += ui_main.check()
            if self.docs.get("dialogs.uischema.json"):
                out += ui_main.check_dialogs()
            if self.docs.get("settings.uischema.json"):
                out += ui_check.check(ui_check.c89_side())
            return out
        except Exception as e:  # a definition the checker cannot read: say so, keep drawing
            return ["check failed: %s" % e]


def views(p: Preview) -> list:
    tabs = []
    cats = None
    for el in (p.regions().get("dock-center") or {}).get("elements", []):
        if el.get("type") == "Categorization":
            cats = el
    for i, t in enumerate((cats or {}).get("elements", [])):
        tabs.append(("main, tab %s" % t.get("label", i), "main", i))
        if (t.get("options") or {}).get("name") == "dock-event log":      # its other views, as the view picker
            tabs += [("main, tab %s, %s" % (t.get("label", i), v), "evlog", 100 * i + k) for k, v in ((1, "Call flow"),
                                                                                                    (2, "State chart"))]
    menus = [("menu, %s" % g.get("label", i), "menu", i) for i, g in enumerate(p.menu_groups())]
    dlgs = [("dialog, %s" % cat.get("label", i), "dialog", i)
            for i, cat in enumerate((p.docs.get("dialogs.uischema.json") or {}).get("elements", []))]
    return (tabs or [("main", "main", 0)]) + menus + dlgs + [(n, "settings", i) for n, i, _ in p.settings_views()]


def baseline_for(view: str) -> str:
    base = sorted(d for d in os.listdir(os.path.join(UI, "baseline")) if os.path.isdir(os.path.join(UI, "baseline", d))) \
        if os.path.isdir(os.path.join(UI, "baseline")) else []
    if not base:
        return ""
    folder = os.path.join(UI, "baseline", base[-1])
    named = {"dialog, about": "about", "dialog, c library inventory": "libraries", "dialog, inspect ui names": "inspect"}
    key = named.get(view.lower()) or view.replace("main, tab ", "tab_").replace("settings, ", "settings_").replace(
        "menu, ", "menu_").lower()
    key = re.sub(r"[^a-z0-9]+", "_", key)
    for f in sorted(os.listdir(folder)):
        if f.endswith(".png") and re.sub(r"_+", "_", f[3:-4]) == key:
            return os.path.join(folder, f)
    if view.startswith("main"):
        return os.path.join(folder, "01_main.png") if os.path.exists(os.path.join(folder, "01_main.png")) else ""
    return ""


def window() -> None:
    import tkinter as tk
    from tkinter import ttk

    p = Preview()
    p.load()
    root = tk.Tk()
    root.title("c89 UI preview, from ui/*.uischema.json")
    root.geometry("1660x900")
    top = ttk.Frame(root)
    top.pack(fill="x")
    view = tk.StringVar()
    show_base = tk.BooleanVar(value=True)
    show_todo, show_when = tk.BooleanVar(value=False), tk.BooleanVar(value=False)
    combo = ttk.Combobox(top, textvariable=view, state="readonly", width=40, height=45)
    ttk.Label(top, text="View").pack(side="left")
    combo.pack(side="left")
    ttk.Checkbutton(top, text="baseline beside it", variable=show_base, command=lambda: redraw()).pack(side="left")
    ttk.Checkbutton(top, text="not built in c89 yet", variable=show_todo, command=lambda: redraw()).pack(side="left")
    ttk.Checkbutton(top, text="drawn only in a state, rule fields dim", variable=show_when, command=lambda: redraw()).pack(side="left")
    full = tk.BooleanVar(value=True)
    ttk.Checkbutton(top, text="full length", variable=full, command=lambda: redraw()).pack(side="left")
    status = ttk.Label(top, text="")
    status.pack(side="left", padx=12)
    body = ttk.PanedWindow(root, orient="vertical")
    body.pack(fill="both", expand=True)
    pics = ttk.Frame(body)
    sb = ttk.Scrollbar(pics, orient="vertical")
    cv = tk.Canvas(pics, width=p.sz["ww"], height=p.sz["wh"], background=BG, highlightthickness=0,
                   yscrollcommand=sb.set)
    sb.configure(command=lambda *a: (cv.yview(*a), bv.yview(*a)))
    cv.pack(side="left", padx=4, pady=4, fill="y")
    bv = tk.Canvas(pics, width=p.sz["ww"], height=p.sz["wh"], background="#202020", highlightthickness=0)
    bv.pack(side="left", padx=4, pady=4, fill="y")
    sb.pack(side="left", fill="y")
    body.add(pics, weight=4)
    lst = tk.Listbox(body, height=8)
    body.add(lst, weight=1)
    state = {"mtimes": None, "img": None}

    def current():
        vs = views(p)
        names = [v[0] for v in vs]
        combo.configure(values=names)
        if view.get() not in names:
            view.set(names[0])
        return next(v for v in vs if v[0] == view.get())

    def redraw(*_):
        name, kind, idx = current()
        p.show_todo, p.show_when, p.full = show_todo.get(), show_when.get(), full.get()
        cv.delete("all")
        cv.configure(width=p.sz["ww"])
        c = Canvas(cv, p.sz["ww"], p.sz["wh"])
        p.draw(c, kind, idx)
        cv.configure(scrollregion=(0, 0, p.sz["ww"], p.need_h))
        bv.configure(scrollregion=(0, 0, p.sz["ww"], p.need_h))
        bv.delete("all")
        state["img"] = None
        b = baseline_for(name) if show_base.get() else ""
        if b:
            try:
                state["img"] = tk.PhotoImage(file=b)
                bv.create_image(0, 0, image=state["img"], anchor="nw")
                bv.create_text(6, p.sz["wh"] - 16, text="baseline " + os.path.basename(b), anchor="nw", fill="#ffff00")
            except tk.TclError:
                pass
        elif show_base.get():
            bv.create_text(10, 10, text="no baseline shot for this view", anchor="nw", fill="#a0a0a0")
        lst.delete(0, "end")
        if p.err:
            lst.insert("end", "NOT RELOADED, last good file kept: " + p.err)
            lst.itemconfig("end", foreground=BAD)
        for kind_, msg, _ in c.problems:
            lst.insert("end", "%-7s %s" % (kind_, msg))
            lst.itemconfig("end", foreground="#c00000")
        for msg in p.c89_problems():
            lst.insert("end", "c89     " + msg)
        status.config(text="%d labels do not fit; window %dx%d, FONT_W %d" % (len(c.problems), p.sz["ww"], p.sz["wh"],
                                                                             p.sz["FONT_W"]))

    def click(e):
        cx, cy = cv.canvasx(e.x), cv.canvasy(e.y)
        for item in cv.find_overlapping(cx, cy, cx, cy):
            for t in cv.gettags(item):
                vs = views(p)
                if t.startswith("open:") and t[5:] in [v[0] for v in vs]:
                    view.set(t[5:])
                elif t.startswith("tut:"):
                    p.tut_page = int(t[4:])
                elif t.startswith("chart:"):
                    p.chart_pick = int(t[6:])
                elif t.startswith("tab"):
                    view.set(next(v[0] for v in vs if v[1] == "main" and v[2] == int(t[3:])))
                elif t.startswith("page"):
                    k = int(t[4:])
                    view.set(next(n for n, i, r in p.settings_views() if i == k and r["page"] is not None))
        redraw()

    def poll():
        m = tuple(os.path.getmtime(f) if os.path.exists(f) else 0 for f in FILES + [os.path.join(HERE, "main.c")])
        if m != state["mtimes"]:
            state["mtimes"] = m
            p.load()
            redraw()
        root.after(500, poll)

    combo.bind("<<ComboboxSelected>>", redraw)
    cv.bind("<Button-1>", click)

    def pan_to(frac):
        cv.yview_moveto(frac)
        bv.yview_moveto(frac)

    def wheel(e):
        step = -1 if getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0 else 1
        cv.yview_scroll(step * 3, "units")
        bv.yview_moveto(cv.yview()[0])

    def grab(e):
        state["grab"] = (e.y_root, cv.yview()[0])

    def drag(e):
        y_root, frac = state.get("grab") or (e.y_root, cv.yview()[0])
        pan_to(max(0.0, frac - (e.y_root - y_root) / max(1.0, float(p.need_h))))

    for w in (cv, bv):                          # pan: the wheel, or drag with the right or middle button
        w.configure(yscrollincrement=20)
        w.bind("<MouseWheel>", wheel)
        w.bind("<Button-4>", wheel)
        w.bind("<Button-5>", wheel)
        for b in (2, 3):
            w.bind("<ButtonPress-%d>" % b, grab)
            w.bind("<B%d-Motion>" % b, drag)
    poll()
    root.mainloop()


def main(argv: list) -> int:
    window()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
