"""ui_csrc.py: the rows main.c lays out, read from the source with no build, for ui_preview.py.

Each function that begins a Nuklear window is read in source order: a nk_layout_row_dynamic, nk_layout_row or
nk_layout_row_static call starts a row of its height and column widths; the widget calls after it fill its cells, and a
row whose cells run past its columns goes on into a second row of the same layout, as Nuklear does.  A reg() name
belongs to the widget call after it.  kv, sec_begin, mode_combo, profile_slider and tab_button lay out what they draw
themselves, read the same way from their own bodies.  A widget call in the else branch of the one before it is the
same cell drawn another way, so it is skipped.  Text a cell draws is its string literal when it has one."""
import os
import re

import ui_main

HERE = os.path.dirname(os.path.abspath(__file__))
WIDGETS = ("nk_label", "nk_label_colored", "nk_label_wrap", "nk_button_label", "nk_button_symbol_label",
           "nk_button_symbol", "nk_combo", "nk_combo_begin_label", "nk_slide_int", "nk_slide_float", "nk_progress",
           "nk_property_int", "nk_property_float", "nk_checkbox_label", "nk_option_label", "nk_edit_string",
           "nk_edit_string_zero_terminated", "nk_selectable_label", "nk_spacing", "nk_chart_begin", "nk_menu_begin_label")
HELPERS = ("kv", "sec_begin", "mode_combo", "profile_slider", "tab_button")
KIND = {"nk_button_label": "button", "nk_button_symbol_label": "button", "nk_button_symbol": "button",
        "nk_combo": "combo", "nk_combo_begin_label": "combo", "nk_slide_int": "slider", "nk_slide_float": "slider",
        "nk_progress": "progress", "nk_property_int": "property", "nk_property_float": "property",
        "nk_checkbox_label": "check", "nk_option_label": "check", "nk_edit_string": "edit",
        "nk_edit_string_zero_terminated": "edit", "nk_selectable_label": "label", "nk_spacing": "space",
        "nk_chart_begin": "area", "nk_menu_begin_label": "menu", "mode_combo": "combo", "profile_slider": "slider",
        "tab_button": "button"}


def _num(text: str, env: dict):
    text = text.strip().rstrip("f")
    try:
        return float(text)
    except ValueError:
        pass
    m = re.fullmatch(r"\(?\s*float\s*\)?\s*\(?(.+?)\)?", text)
    if m and m.group(1) != text:
        return _num(m.group(1), env)
    return env.get(text)


def _expr(text: str, env: dict, default=100.0) -> float:
    """a small C expression of numbers, #define names, + - * / and parentheses, such as NPAGE * 26 + 8"""
    toks = re.findall(r"\d+(?:\.\d+)?f?|\w+|[-+*/()]", text or "")
    out = []
    for t in toks:
        if re.fullmatch(r"\d+(?:\.\d+)?f?", t):
            out.append(t.rstrip("f"))
        elif t in "+-*/()":
            out.append(t)
        elif t in env:
            out.append(repr(env[t]))
        else:
            return default
    try:
        return float(eval("".join(out), {"__builtins__": {}}, {}))  # only numbers and operators reach here
    except (SyntaxError, ZeroDivisionError, TypeError):
        return default


def _floats(body: str, src: str, name: str):
    for text in (body, src):
        m = re.search(r"\b" + re.escape(name) + r"\s*\[[^\]]*\]\s*=\s*\{([^}]*)\}", text)
        if m:
            try:
                return [float(v.strip().rstrip("f")) for v in m.group(1).split(",") if v.strip()]
            except ValueError:
                return None
    return None


def _lit(arg: str):
    """the string literal an argument draws; of a choice c ? "a" : "b", the second, the idle state the baseline shows"""
    found = re.findall(r'"((?:[^"\\]|\\.)*)"', arg or "")
    if not found:
        return None
    return found[-1] if "?" in (arg or "") and len(found) > 1 else found[0]


def read() -> dict:
    """{nuklear window: [row, ...]}; a row is {h, cols, ratio, cells, sec}; a cell is {kind, text, name}"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    masked = ui_main._mask(src)
    funcs = ui_main._functions(src, masked)
    defines = {m.group(1): float(m.group(2)) for m in re.finditer(r"#define\s+(\w+)\s+(\d+(?:\.\d+)?)\b", src)}
    out = {}
    for fname, f in funcs.items():
        m = re.search(r'\bnk_begin(?:_titled)?\s*\(\s*&ctx\s*,\s*"([^"]+)"', f["body"])
        if not m or not fname.startswith("ui_"):
            continue
        rows = []
        _scan(fname, funcs, src, defines, rows, {"pending": None, "sec": None})
        out[m.group(1)] = [r for r in rows if r["cells"]]
    return out


def _scan(fname, funcs, src, defines, rows, st, args=None, depth=0):
    f = funcs[fname]
    body, mbody = f["body"], f["mbody"]
    env = dict(defines)
    names = dict(zip(f["params"], args or []))
    calls = "|".join(map(re.escape, WIDGETS + HELPERS + ("nk_layout_row_dynamic", "nk_layout_row", "nk_layout_row_static",
                                                          "reg", "reg2", "reg3", "reg_k", "nk_group_end")))
    for m in re.finditer(r"\b(" + calls + r")\s*\(", mbody):
        call = m.group(1)
        a = ui_main._args(body, mbody, m.end())
        before = mbody[max(0, m.start() - 12):m.start()]
        if call == "nk_layout_row_dynamic":
            h, n = _num(a[1], env), _num(a[2], env)
            rows.append({"h": h or 22, "cols": int(n or 1), "ratio": None, "cells": [], "sec": st["sec"]})
        elif call == "nk_layout_row":
            h, n = _num(a[2], env), _num(a[3], env)
            ratio = _floats(body, src, a[4].strip()) if len(a) > 4 else None
            rows.append({"h": h or 22, "cols": int(n or 1), "ratio": ratio, "static": "NK_STATIC" in a[1],
                         "cells": [], "sec": st["sec"]})
        elif call == "nk_layout_row_static":
            h, w, n = _num(a[1], env), _num(a[2], env), _num(a[3], env)
            rows.append({"h": h or 22, "cols": int(n or 1), "ratio": [w or 80] * int(n or 1), "static": True,
                         "cells": [], "sec": st["sec"]})
        elif call in ("reg", "reg2", "reg3", "reg_k"):
            v = _lit(a[0]) if _lit(a[0]) is not None else names.get(a[0].strip())
            v = _lit(v) if v and v.startswith('"') else v
            if v is None:
                continue
            if call in ("reg2", "reg3") and len(a) > 1 and a[1].strip() not in ("0", "NULL"):
                sub = _lit(a[1])
                v = v + "." + (sub if sub is not None else "*")
            st["pending"] = v
        elif call == "nk_group_end":
            st["sec"] = None
        elif call in HELPERS and depth < 4 and call in funcs:
            g = funcs[call]
            if call == "sec_begin":
                nm = _lit(a[2]) or names.get(a[2].strip())
                h = _num(a[3], env) if len(a) > 3 else None
                if h is None:
                    hm = re.findall(r"\?\s*(\d+)\s*:\s*(\d+)", a[3]) if len(a) > 3 else []
                    h = float(hm[0][0]) if hm else 0
                rows.append({"h": 20, "cols": 1, "ratio": None, "cells": [{"kind": "section", "text": _lit(a[1]) or "",
                                                                            "name": _lit(nm) if nm and nm.startswith('"') else nm}],
                             "sec": None, "body_h": h})
                st["sec"] = _lit(nm) if nm and nm.startswith('"') else nm
                st["pending"] = None
                continue
            if call == "kv":
                rows.append({"h": 18, "cols": 2, "ratio": [0.42, 0.58], "cells": [
                    {"kind": "label", "text": _lit(a[1]) or a[1], "name": None},
                    {"kind": "label", "text": _lit(a[2]) or "-", "name": _lit(a[0])}], "sec": st["sec"]})
                st["pending"] = None
                continue
            nm = None
            if call == "mode_combo":
                nm = _lit(a[1]) or a[1].strip()
            elif call == "profile_slider":
                nm = _lit(a[2])
            elif call == "tab_button":
                nm = "tab:" + a[0].strip()
            _cell(rows, st, KIND[call], None, nm or st["pending"])
            st["pending"] = None
        elif call in WIDGETS:
            if re.search(r"else\s*$", before) and rows and rows[-1]["cells"]:
                continue
            text = _lit(a[1]) if len(a) > 1 else None
            if call in ("nk_button_symbol_label", "nk_checkbox_label", "nk_option_label", "nk_menu_begin_label",
                        "nk_selectable_label", "nk_label", "nk_label_colored", "nk_label_wrap", "nk_button_label"):
                text = next((_lit(x) for x in a[1:] if _lit(x) is not None), None)
            _cell(rows, st, KIND.get(call, "label"), text, st["pending"])
            st["pending"] = None


def _cell(rows, st, kind, text, name):
    if not rows:
        rows.append({"h": 22, "cols": 1, "ratio": None, "cells": [], "sec": st["sec"]})
    rows[-1]["cells"].append({"kind": kind, "text": text, "name": name})


def by_name(regions: dict) -> dict:
    """{reg name: (window, row index, cell index)}"""
    out = {}
    for win, rows in regions.items():
        for ri, r in enumerate(rows):
            for ci, c in enumerate(r["cells"]):
                if c.get("name") and c["name"] not in out:
                    out[c["name"]] = (win, ri, ci)
    return out


if __name__ == "__main__":
    for win, rows in read().items():
        print("==", win)
        for r in rows:
            print("  h%-3s cols %d %s %s" % (int(r["h"]), r["cols"], r.get("ratio") or "", r.get("sec") or ""),
                  [(c["kind"], c.get("name") or "", c.get("text") or "") for c in r["cells"]])


# ---- the menu bar and the dialogs it opens

def _sprintf(fmt: str, sub, index: int) -> str:
    """the text a sprintf(s, fmt, ...) item shows in the idle state: %s the item's own name, %c a check mark"""
    out, i = "", 0
    while i < len(fmt):
        if fmt[i] == "%" and i + 1 < len(fmt):
            k = i + 1
            while k < len(fmt) and fmt[k] in "-.0123456789":
                k += 1
            conv = fmt[k] if k < len(fmt) else ""
            if conv == "s":
                out += sub or ""
            elif conv == "c":
                out += "x" if out.endswith("[") else ("*" if index == 0 else " ")
            elif conv == "%":
                out += "%"
            i = k + 1
        else:
            out += fmt[i]
            i += 1
    return out


def menus() -> list:
    """[{name, title, w, popup: (w, h), items: [{name, text, opens}]}] in the order ui_menu draws them; opens is
    ("settings", page), ("dialog", n) or None"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    masked = ui_main._mask(src)
    funcs = ui_main._functions(src, masked)
    f = funcs.get("ui_menu")
    if not f:
        return []
    body, mbody = f["body"], f["mbody"]
    defines = {m.group(1): float(m.group(2)) for m in re.finditer(r"#define\s+(\w+)\s+(\d+(?:\.\d+)?)\b", src)}
    out, push, pending, fmt = [], 50.0, None, ""
    calls = r"\b(nk_layout_row_push|reg|reg2|reg3|reg_k|nk_menu_begin_label|nk_menu_item_label|sprintf|for)\s*\("
    loop_vals, loop_end = None, -1
    for m in re.finditer(calls, mbody):
        call = m.group(1)
        if loop_vals is not None and m.start() > loop_end:
            loop_vals = None
        a = ui_main._args(body, mbody, m.end())
        if call == "for":
            i, d = m.end(), 1
            while d and i < len(mbody):
                d += (mbody[i] == "(") - (mbody[i] == ")")
                i += 1
            j = mbody.find("{", i)
            if j >= 0 and mbody[i:j].strip() == "":
                k, d = j + 1, 1
                while d and k < len(mbody):
                    d += (mbody[k] == "{") - (mbody[k] == "}")
                    k += 1
                loop_end = k
                loop_vals = []
            continue
        if call == "nk_layout_row_push":
            push = _num(a[1], defines) or push
        elif call == "sprintf":
            fmt = _lit(a[1]) or ""
        elif call in ("reg", "reg2", "reg3", "reg_k"):
            if call in ("reg2", "reg3"):
                arr = re.fullmatch(r"(\w+)\s*\[\s*\w+\s*\]", a[1].strip())
                vals = (ui_main._strings(body, arr.group(1)) or ui_main._strings(src, arr.group(1))) if arr else None
                pending = (_lit(a[0]), vals or [_lit(a[1]) or ""])
            else:
                pending = (_lit(a[0]), None)
        elif call == "nk_menu_begin_label":
            v = re.search(r"nk_vec2\s*\(\s*([^,]+),\s*([^)]+)\)", ",".join(a))
            pw = _num(v.group(1), defines) if v else 200
            ph = v.group(2) if v else "100"
            ph_n = _expr(ph, defines)
            out.append({"name": pending[0] if pending else None, "title": _lit(a[1]) or "", "w": push,
                        "popup": (pw or 200, ph_n), "items": []})
            pending = None
        elif call == "nk_menu_item_label" and out:
            stmt = mbody[m.start():mbody.find(";", m.end()) + 1]
            stmt_full = body[m.start():m.start() + len(stmt) + 80]
            od = re.search(r"open_dialog\s*\(\s*(\d+)\s*,\s*(\w+)\s*\)", stmt_full)
            text = _lit(a[1])
            base, vals = pending if pending else (None, None)
            for idx, sub in enumerate(vals if vals else [None]):
                t = text if text is not None else _sprintf(fmt, sub, idx)
                name = base + "." + sub if base and sub else base
                opens = None
                if od:
                    opens = ("settings", idx) if od.group(1) == "1" else ("dialog", int(od.group(1)))
                out[-1]["items"].append({"name": name, "text": t, "opens": opens})
            pending = None
    return out


def dialogs() -> dict:
    """{dlg number: {title, size: (w, h), lines: [(text, style)], controls: [names]}} as ui_info draws them"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    masked = ui_main._mask(src)
    funcs = ui_main._functions(src, masked)
    f = funcs.get("ui_info")
    if not f:
        return {}
    body, mbody = f["body"], f["mbody"]
    def tern(expr):
        """'(dlg == 4) ? 460.0f : (dlg == 5) ? 530.0f : 540.0f' or a plain number: {dlg: value}, None the default"""
        out = dict((int(k), float(v)) for k, v in re.findall(r"\(\s*dlg\s*==\s*(\d+)\s*\)\s*\?\s*([\d.]+)f?", expr))
        last = re.search(r"([\d.]+)f?\s*$", expr.strip())
        out[None] = float(last.group(1)) if last else None
        return out
    sz = re.search(r"\bdw\s*=\s*([^,;]+?)\s*,\s*dh\s*=\s*([^;]+?)\s*,\s*top\s*=", body)
    dws, dhs = (tern(sz.group(1)), tern(sz.group(2))) if sz else ({None: 560.0}, {None: 230.0})
    tm = re.search(r'nk_begin_titled\s*\(\s*&ctx\s*,\s*"dlg-info"\s*,\s*((?:dlg\s*==\s*\d+\s*\?\s*"[^"]*"\s*:\s*)*)"([^"]*)"', body)
    pick = dict((int(a), b) for a, b in re.findall(r'dlg\s*==\s*(\d+)\s*\?\s*"([^"]*)"', tm.group(1))) if tm else {}
    out = {}
    for m in re.finditer(r"dlg\s*==\s*(\d+)\s*\)\s*\{", mbody):
        n = int(m.group(1))
        i, d = m.end(), 1
        while d and i < len(mbody):
            d += (mbody[i] == "{") - (mbody[i] == "}")
            i += 1
        seg, mseg = body[m.end():i - 1], mbody[m.end():i - 1]
        lines, controls = [], []
        for c in re.finditer(r"\b(nk_label|nk_label_colored|nk_group_begin|reg|reg_k)\s*\(", mseg):
            a = ui_main._args(seg, mseg, c.end())
            if c.group(1) == "nk_group_begin":
                controls.append(_lit(a[1]) or "list")
                continue
            if c.group(1) in ("reg", "reg_k"):  # a named widget the lines after it draw, such as a list
                if _lit(a[0]):
                    controls.append(_lit(a[0]))
                continue
            t = _lit(a[1])
            if t is None:
                continue
            style = "heading" if c.group(1) == "nk_label_colored" and "C_ACC" in ",".join(a) else \
                "dim" if c.group(1) == "nk_label_colored" else "text"
            lines.append((t, style))
        title = pick.get(n, tm.group(2) if tm else "")
        w, h = dws.get(n, dws[None]) or 560.0, dhs.get(n, dhs[None]) or 230.0
        out[n] = {"title": title, "size": (w, h), "lines": lines, "controls": controls + ["dlg-close"]}
    return out


def frame_order() -> list:
    """the Nuklear windows of the main window in the order ui_frame draws them, so the order of the widget list"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    masked = ui_main._mask(src)
    funcs = ui_main._functions(src, masked)
    win = {}
    for name, f in funcs.items():
        m = re.search(r'\bnk_begin(?:_titled)?\s*\(\s*&ctx\s*,\s*"([^"]+)"', f["body"])
        if m:
            win[name] = m.group(1)
    fr = funcs.get("ui_frame")
    if not fr:
        return []
    out = []
    for m in re.finditer(r"\b(ui_\w+)\s*\(", fr["mbody"]):
        w = win.get(m.group(1))
        if w and w not in out:
            out.append(w)
    return out


def window_flags() -> dict:
    """{nuklear window: set of NK_WINDOW_* flags its nk_begin call passes}"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    out = {}
    for m in re.finditer(r'\bnk_begin(?:_titled)?\s*\(\s*&ctx\s*,\s*"([^"]+)"([^;]*)', src):
        out.setdefault(m.group(1), set(re.findall(r"NK_WINDOW_(\w+)", m.group(2))))
    return out
