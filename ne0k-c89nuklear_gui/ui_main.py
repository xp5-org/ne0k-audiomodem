"""ui_main.py: the c89 main window against ui/main.uischema.json, read from main.c with no build.  ui_check.py runs it.

The definition, in the JSON Forms format, https://jsonforms.io: the root is a VerticalLayout of the window's rows in
screen order.  A region is a HorizontalLayout or VerticalLayout whose options.region is the Nuklear window it is,
bar-menu, bar-status, dock-io, dock-center, bar-pll, statusbar; the middle row holds dock-io and dock-center.  In a
region the elements are in drawing order:
    Control          one named widget; its scope is #/properties/NAME in ui/main.schema.json, NAME the c89 reg() name
    Group            a folding section or a menu: options.name is its reg() name, its elements what it holds
    Categorization   the centre tabs, one Category a tab, options.name the tab button's reg() name
options.c89 false marks an element the c89 build has no widget for yet; options.qt carries the Qt objectName when it
differs or false when Qt has none; options.when says the state an element is drawn in.  C89 sizes every box; the
definition says which boxes there are, in which region, in which order.

main.c is read the way it draws: each function that begins a Nuklear window is a region, and its reg() and reg2()
calls in source order, followed through the helpers that pass a name on to reg(), such as sec_begin, kv,
profile_slider, mode_combo and tab_button, give the names it draws in order.  A name taken from a static array in a loop,
such as NAME[a], SET_T[i] or SETMENU[i].name, is each entry of the array, also from settings_tab.h; an entry the
definition does not list is taken as skipped
at run time.  regress/layout_regress.py checks the drawn window itself against this same definition, through
drawn_layout, and regress/ui_shots.py clicks the tabs, menus and dialogs it defines."""
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
UI = os.path.join(HERE, "ui")
MAIN_UISCHEMA = os.path.join(UI, "main.uischema.json")
MAIN_SCHEMA = os.path.join(UI, "main.schema.json")
LAYOUT_JSON = os.path.join(HERE, "..", "ne0k-pyqt6-gui", "ui_layout.json")
ROWS = [["bar-menu"], ["bar-status"], ["dock-io", "dock-center"], ["bar-pll"], ["statusbar"]]


# ---- main.c, read without building it

def _mask(src: str) -> str:
    """comments and string contents blanked, same length, so braces and parentheses can be counted"""
    out = list(src)
    i, n = 0, len(src)
    while i < n:
        if src.startswith("/*", i):
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            for k in range(i, j):
                if out[k] != "\n":
                    out[k] = " "
            i = j
        elif src[i] == '"' or src[i] == "'":
            q, j = src[i], i + 1
            while j < n and src[j] != q:
                j += 2 if src[j] == "\\" else 1
            for k in range(i + 1, min(j, n)):
                out[k] = " "
            i = j + 1
        else:
            i += 1
    return "".join(out)


def _functions(src: str, masked: str) -> dict:
    funcs = {}
    for m in re.finditer(r"^static\s+[^;{}()]*?\b(\w+)\s*\(([^()]*)\)\s*\{", masked, re.M):
        i, d = m.end(), 1
        while d and i < len(masked):
            d += (masked[i] == "{") - (masked[i] == "}")
            i += 1
        params = []
        for p in m.group(2).split(","):
            w = re.findall(r"(\w+)\s*(?:\[[^\]]*\])?\s*$", p.strip())
            params.append(w[0] if w and p.strip() != "void" else "")
        funcs[m.group(1)] = {"params": params, "body": src[m.end():i - 1], "mbody": masked[m.end():i - 1]}
    return funcs


def _strings(text: str, name: str):
    m = re.search(r"\b" + re.escape(name) + r"\s*\[[^\]]*\]\s*=\s*\{(.*?)\}\s*;", text, re.S)
    return re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(1)) if m else None


def _args(body: str, mbody: str, start: int) -> list:
    i, d, parts, last = start, 1, [], start
    while d and i < len(mbody):
        c = mbody[i]
        if c == "(":
            d += 1
        elif c == ")":
            d -= 1
        elif c == "," and d == 1:
            parts.append(body[last:i].strip())
            last = i + 1
        i += 1
    parts.append(body[last:i - 1].strip())
    return parts


def _tables() -> str:
    """settings_tab.h, the generated tables main.c includes: SET_T and SETMENU"""
    try:
        with open(os.path.join(HERE, "settings_tab.h"), encoding="utf-8") as f:
            return f.read()
    except OSError:
        return ""


def _struct_strings(text: str, arr: str, field: str, src: str):
    """the field column of a static array of structs: ARR[i].field, field a const char * member of its typedef"""
    m = re.search(r"\b(\w+)\s+" + re.escape(arr) + r"\s*\[[^\]]*\]\s*=\s*\{(.*?)\n\}\s*;", text, re.S)
    if not m:
        return None
    td = re.search(r"typedef\s+struct\s*\{([^}]*)\}\s*" + re.escape(m.group(1)) + r"\s*;", src)
    if not td:
        return None
    strs = [f.strip(" *") for decl in td.group(1).split(";") if "char" in decl
            for f in decl.split("char", 1)[1].split(",")]
    if field not in strs:
        return None
    k = strs.index(field)
    out = []
    for row in re.findall(r"\{([^{}]*)\}", m.group(2)):
        s = re.findall(r'"((?:[^"\\]|\\.)*)"', row)
        if len(s) == len(strs):
            out.append(s[k])
    return out


def _value(arg: str, env: dict, fbody: str, src: str):
    """[(name, optional)] an argument can be, or None when it is not a name known from the source"""
    arg = arg.strip()
    m = re.fullmatch(r'"((?:[^"\\]|\\.)*)"', arg)
    if m:
        return [(m.group(1), False)]
    if arg in env:
        return env[arg]
    m = re.fullmatch(r"(\w+)\s*\[[^\]]+\]", arg)
    if m:
        vals = _strings(fbody, m.group(1)) or _strings(src, m.group(1)) or _strings(_tables(), m.group(1))
        if vals is not None:
            return [(v, True) for v in vals]
    m = re.fullmatch(r"(\w+)\s*\[[^\]]+\]\s*\.\s*(\w+)", arg)
    if m:
        vals = _struct_strings(src, m.group(1), m.group(2), src) or _struct_strings(_tables(), m.group(1), m.group(2), src)
        if vals is not None:
            return [(v, True) for v in vals]
    return None


def _names(fname: str, funcs: dict, src: str, env: dict, depth: int = 0) -> list:
    f = funcs[fname]
    out = []
    for m in re.finditer(r"\b(\w+)\s*\(", f["mbody"]):
        callee = m.group(1)
        if callee in ("reg", "reg2", "reg3", "reg_k"):
            a = _args(f["body"], f["mbody"], m.end())
            v1 = _value(a[0], env, f["body"], src)
            if v1 is None:
                continue
            if callee in ("reg2", "reg3") and len(a) > 1 and a[1] not in ("0", "NULL"):
                v2 = _value(a[1], env, f["body"], src)
                if v2 is None:
                    continue
                out += [(x + "." + y, o1 or o2) for x, o1 in v1 for y, o2 in v2]
            else:
                out += v1
        elif callee in funcs and callee != fname and depth < 6 and callee not in ("reg", "reg2", "reg3", "reg_k"):
            g = funcs[callee]
            if "nk_begin" in g["mbody"]:
                continue
            a = _args(f["body"], f["mbody"], m.end())
            sub_env = {}
            for p, x in zip(g["params"], a):
                v = _value(x, env, f["body"], src)
                if p and v is not None:
                    sub_env[p] = v
            if re.search(r"\breg2?\s*\(", g["mbody"]) or re.search(r"\b(" + "|".join(map(re.escape, funcs)) + r")\s*\(", g["mbody"]):
                out += _names(callee, funcs, src, sub_env, depth + 1)
    return out


def c89_regions() -> dict:
    """{nuklear window: [(name, optional)]} in source order, each name once"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    masked = _mask(src)
    funcs = _functions(src, masked)
    regions = {}
    for fname, f in funcs.items():
        m = re.search(r'\bnk_begin(?:_titled)?\s*\(\s*&ctx\s*,\s*"([^"]+)"', f["body"])
        if not m or not fname.startswith("ui_"):
            continue
        seen, lst = set(), []
        for n, opt in _names(fname, funcs, src, {}):
            if n not in seen:
                seen.add(n)
                lst.append((n, opt))
        regions[m.group(1)] = lst
    return regions


# ---- the definition

def _scope(name: str) -> str:
    return "#/properties/" + name.replace("~", "~0").replace("/", "~1")


def _name(scope: str) -> str:
    return (scope or "")[len("#/properties/"):].replace("~1", "/").replace("~0", "~")


def _opts(it: dict) -> dict:
    o = {k: it[k] for k in ("qt", "c89", "when") if k in it}
    return o


def write(regions: dict) -> str:
    with open(LAYOUT_JSON, encoding="utf-8") as f:
        lay = json.load(f)
    props = {}

    def control(it):
        it = {"name": it} if isinstance(it, str) else it
        props[it["name"]] = {"description": it.get("label", it["name"])}
        el = {"type": "Control", "scope": _scope(it["name"])}
        if it.get("label"):
            el["label"] = it["label"]
        o = _opts(it)
        if o:
            el["options"] = o
        return el

    def items(lst):
        """a flat item list into Controls, a sec-* item opening a Group of the items after it"""
        out, grp = [], None
        for it in lst:
            d = {"name": it} if isinstance(it, str) else it
            if d["name"].startswith("sec-"):
                props[d["name"]] = {"description": d.get("label", d["name"])}
                grp = {"type": "Group", "label": d.get("label") or titles.get(d["name"], d["name"]),
                       "options": dict(_opts(d), name=d["name"]),
                       "elements": []}
                out.append(grp)
            elif grp is not None:
                grp["elements"].append(control(it))
            else:
                out.append(control(it))
        return out

    def menus(lst):
        drawn = [n for n, _ in regions.get("bar-menu", [])]
        out = []
        for it in lst:
            d = {"name": it} if isinstance(it, str) else it
            props[d["name"]] = {"description": d.get("label", d["name"])}
            g = {"type": "Group", "label": d["name"].split(".", 1)[-1], "options": dict(_opts(d), name=d["name"], menu=True),
                 "elements": [control(n) for n in drawn if n.startswith(d["name"] + ".")]}
            out.append(g)
        return out

    by = {r["name"]: r for r in lay["regions"]}
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        titles = dict((m.group(2), m.group(1)) for m in
                      re.finditer(r'sec_begin\s*\([^,]+,\s*"([^"]*)",\s*"([^"]+)"', f.read()))

    def merged(name, lay_items):
        """the region's items in main.c's order, with ui_layout.json's labels and options, and its items c89 has no
        widget for yet put after the item they follow there"""
        info = {}
        for it in lay_items:
            d = {"name": it} if isinstance(it, str) else it
            info[d["name"]] = d
        drawn = regions.get(name, [])
        listed_opt = {n for n, o in drawn if o and n in info}
        out = []
        for n, opt in drawn:
            if opt and listed_opt and n not in info:
                continue                                  # an array entry ui_layout.json leaves out: skipped at run time
            d = dict(info.get(n, {}), name=n)
            d.pop("c89", None)                            # main.c draws it, whatever ui_layout.json says
            out.append(d)
        names = [d["name"] for d in out]
        prev = None
        for it in lay_items:
            d = {"name": it} if isinstance(it, str) else it
            if d["name"] in names:
                prev = d["name"]
                continue
            if d.get("c89", True) is False:
                twin = next((n for n in (d["name"].replace(".", "_"), d["name"].split(".")[-1]) if n in names), None)
                if twin:                                   # the same element under its c89 name: keep the Qt name
                    t = out[names.index(twin)]
                    t.setdefault("qt", d.get("qt", d["name"]))
                    prev = twin
                    continue
                at = names.index(prev) + 1 if prev in names else 0
                out.insert(at, d)
                names.insert(at, d["name"])
                prev = d["name"]
        return out

    def region(name, vertical):
        r = by[name]
        el = {"type": "VerticalLayout" if vertical else "HorizontalLayout",
              "options": dict({k: r[k] for k in ("where", "qt") if k in r}, region=name)}
        if r.get("tabs"):
            tabs = [t["tab"] for t in r["tabs"]]
            home = {}
            for t in r["tabs"]:
                for it in t["items"]:
                    home[it if isinstance(it, str) else it["name"]] = t["tab"]
            flat = merged(name, [t for t in tabs] + [it for t in r["tabs"] for it in t["items"]])
            content, cur = {t: [] for t in tabs}, tabs[0]
            for d in flat:
                if d["name"] in tabs:
                    continue
                cur = home.get(d["name"], cur)
                content[cur].append(d)
            el["elements"] = [{"type": "Categorization", "options": {"tabs": True}, "elements": [
                {"type": "Category", "label": t.replace("dock-", ""), "options": {"name": t},
                 "elements": items(content[t])} for t in tabs]}]
            for t in tabs:
                props[t] = {"description": "centre tab button " + t}
        elif name == "bar-menu":
            el["elements"] = menus(r["items"])
        else:
            el["elements"] = items(merged(name, r["items"]))
        return el

    rows = []
    for row in ROWS:
        if len(row) == 1:
            rows.append(region(row[0], row[0] == "dock-io"))
        else:
            rows.append({"type": "HorizontalLayout", "elements": [region(n, n == "dock-io") for n in row]})
    ui = {"type": "VerticalLayout", "options": {"window": "ne0k main window"}, "elements": rows}
    schema = {"$schema": "http://json-schema.org/draft-07/schema#", "title": "ne0k main window elements",
              "type": "object", "properties": props}
    os.makedirs(UI, exist_ok=True)
    for path, doc in ((MAIN_SCHEMA, schema), (MAIN_UISCHEMA, ui)):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=2, ensure_ascii=False)
            f.write("\n")
    return "wrote %s and %s" % (os.path.relpath(MAIN_SCHEMA, HERE), os.path.relpath(MAIN_UISCHEMA, HERE))


def defined_regions(ui: dict) -> dict:
    """{region: [(name, c89 has it)]} in drawing order: a Group's name before its elements; the tab buttons, then each
    tab's elements"""
    out = {}

    def flat(el):
        t = el.get("type")
        o = el.get("options") or {}
        has = o.get("c89", True) is not False
        if t == "Control":
            return [(_name(el.get("scope")), has)]
        if t == "Group":
            return [(o.get("name"), has)] + [x for e in el.get("elements", []) for x in flat(e)]
        if t == "Categorization":
            cats = el.get("elements", [])
            return [((c.get("options") or {}).get("name"), True) for c in cats] + \
                   [x for c in cats for e in c.get("elements", []) for x in flat(e)]
        return [x for e in el.get("elements", []) for x in flat(e)]

    def walk(el):
        o = el.get("options") or {}
        if o.get("region"):
            out[o["region"]] = flat({"type": "VerticalLayout", "elements": el.get("elements", [])})
        else:
            for e in el.get("elements", []):
                walk(e)

    walk(ui)
    return out


def drawn_layout(ui: dict = None) -> dict:
    """{(region, tab or None): [(name, optional)]}: what one frame of the main window draws with every menu closed, in
    drawing order, for regress/layout_regress.py.  A menu Group is its button alone, its items being in a popup; the
    centre pane's tab buttons are under (region, None) and each tab's elements under (region, tab button); an element
    with options.c89 false is left out, and options.when makes it optional"""
    if ui is None:
        with open(MAIN_UISCHEMA, encoding="utf-8") as f:
            ui = json.load(f)
    out = {}

    def flat(el, region, tab):
        t, o = el.get("type"), el.get("options") or {}
        if o.get("c89", True) is False:
            return
        lst = out.setdefault((region, tab), [])
        if t == "Control":
            lst.append((_name(el.get("scope")), bool(o.get("when"))))
            return
        if t == "Group":
            lst.append((o.get("name"), bool(o.get("when"))))
            if o.get("menu") or o.get("submenu"):
                return
        if t == "Categorization":
            cats = [c for c in el.get("elements", []) if (c.get("options") or {}).get("c89", True) is not False]
            lst += [((c.get("options") or {}).get("name"), False) for c in cats]
            for c in cats:
                name = (c.get("options") or {}).get("name")
                out.setdefault((region, name), [])
                for e in c.get("elements", []):
                    flat(e, region, name)
            return
        for e in el.get("elements", []):
            flat(e, region, tab)

    def walk(el):
        o = el.get("options") or {}
        if o.get("region"):
            out.setdefault((o["region"], None), [])
            for e in el.get("elements", []):
                flat(e, o["region"], None)
        else:
            for e in el.get("elements", []):
                walk(e)

    walk(ui)
    return out


def menus(ui: dict = None) -> list:
    """[(menu button, [item names c89 draws])] of the menu bar, in order.  The c89 build has no cascading submenus: a
    submenu Group is a heading row, which opens the first page under it, then its items indented; when its first item
    has options.parent, that item is the heading row, as gen_settings.py lays the menu out"""
    if ui is None:
        with open(MAIN_UISCHEMA, encoding="utf-8") as f:
            ui = json.load(f)
    res = []

    def items(el):
        o = el.get("options") or {}
        if o.get("c89", True) is False and el.get("type") == "Control":
            return []
        if el.get("type") == "Control":
            return [_name(el.get("scope"))]
        kids = el.get("elements", [])
        own = not (kids and (kids[0].get("options") or {}).get("parent"))   # else its first item is the heading row
        head = [o.get("name")] if el.get("type") == "Group" and o.get("submenu") and o.get("name") and own else []
        return head + [n for e in el.get("elements", []) for n in items(e)]

    def walk(el):
        o = el.get("options") or {}
        if el.get("type") == "Group" and o.get("menu"):
            res.append((o.get("name"), [n for e in el.get("elements", []) for n in items(e)]))
            return
        for e in el.get("elements", []):
            walk(e)

    walk(ui)
    return res


# ---- Inspect UI names: the dot path of each main-window name, the rules un_reg_path in main.c follows

AREA = {"bar-menu": "menu", "bar-status": "topbar", "statusbar": "statusbar", "dock-io": "io", "dock-center": "center",
        "bar-pll": "pll"}


def slug(s: str) -> str:
    """un_slug: lower case, letters, digits and dots kept, any other run of characters one _ between two words"""
    out, us = "", False
    for ch in s.lower():
        if not (ch.isascii() and (ch.isalnum() or ch == ".")):
            us = True
            continue
        if us and out and out[-1] != "." and ch != ".":
            out += "_"
        out += ch
        us = False
    return out


def _leaf(area: str, name: str) -> str:
    """un_path: area.name, the name's own menu. prefix and a -combo at its end dropped"""
    if name.startswith("dlg-"):
        name = name[4:]
    if area == "menu" and name.startswith("menu."):
        name = name[5:]
    if name.endswith("-combo") and len(name) > 6:
        name = name[:-6]
    return area + "." + slug(name)


def paths(ui: dict = None, props: dict = None) -> dict:
    """{main-window name: dot path}: a widget with a settings key in main.schema.json is that key; a sec- Group is
    area.section; in a section area.section.name, the section once when the name is the section; on the centre pane
    center.tab.name and center.tabs.tab for the tab buttons; else area.name"""
    if ui is None:
        with open(MAIN_UISCHEMA, encoding="utf-8") as f:
            ui = json.load(f)
    if props is None:
        with open(MAIN_SCHEMA, encoding="utf-8") as f:
            props = json.load(f).get("properties", {})
    out = {}

    def put(name, area, sec, tab):
        key = (props.get(name) or {}).get("key")
        if key:
            out[name] = key
        elif name.startswith("sec-"):
            out[name] = area + "." + slug(name[4:])
        elif area == "center" and name.startswith("dock-"):
            out[name] = "center.tabs." + slug(name[5:])
        elif area == "center":
            out[name] = _leaf("center." + slug(tab or ""), name)
        elif sec and slug(sec) == slug(name):
            out[name] = area + "." + slug(sec)
        elif sec:
            out[name] = _leaf(area + "." + slug(sec), name)
        else:
            out[name] = _leaf(area, name)

    def walk(el, area, sec, tab):
        t, o = el.get("type"), el.get("options") or {}
        area = AREA.get(o.get("region"), area)
        if t == "Control":
            put(_name(el.get("scope")), area, sec, tab)
            return
        if t == "Group" and (o.get("name") or "").startswith("sec-"):
            put(o["name"], area, sec, tab)
            sec = o["name"][4:]
        if t == "Category" and o.get("name"):
            put(o["name"], area, sec, tab)
            tab = el.get("label")
        for e in el.get("elements", []):
            walk(e, area, sec, tab)

    walk(ui, "window", None, None)
    return out


def check_keys(props: dict) -> list:
    """a main-window widget that edits a setting: main.c registers it with reg_k(name, key) and main.schema.json gives
    the same key, one that settings_tab.h has"""
    with open(os.path.join(HERE, "main.c"), encoding="utf-8") as f:
        src = f.read()
    with open(os.path.join(HERE, "settings_tab.h"), encoding="utf-8") as f:
        tab = f.read()
    errs = []
    have = dict(re.findall(r'\breg_k\s*\(\s*"([^"]+)"\s*,\s*"([^"]+)"\s*\)', src))
    want = {n: p["key"] for n, p in props.items() if p.get("key")}
    for n in sorted(set(have) | set(want)):
        if have.get(n) != want.get(n):
            errs.append("main %s: key %s in main.c, %s in main.schema.json" % (n, have.get(n), want.get(n)))
        elif ('"%s"' % want[n]) not in tab:
            errs.append("main %s: key %s is not a setting of settings_tab.h" % (n, want[n]))
    return errs


def check() -> list:
    errs = []
    with open(MAIN_UISCHEMA, encoding="utf-8") as f:
        ui = json.load(f)
    with open(MAIN_SCHEMA, encoding="utf-8") as f:
        props = json.load(f).get("properties", {})
    want = defined_regions(ui)
    have = c89_regions()
    for reg_name, lst in want.items():
        for n, _ in lst:
            if n not in props:
                errs.append("main %s: %s has no property in main.schema.json" % (reg_name, n))
    order = [r for row in ROWS for r in row]
    if list(want) != order:
        errs.append("main: regions defined %s, c89 draws %s" % (list(want), order))
    for r in order:
        if r not in have:
            errs.append("main %s: no function of main.c begins this window" % r)
            continue
        w = [n for n, has in want.get(r, []) if has]
        wset = set(w)
        h = [(n, opt) for n, opt in have[r]]
        hnames = {n for n, _ in h}
        for n in w:
            if n not in hnames:
                errs.append("main %s: %s defined, main.c never registers it there" % (r, n))
        for n, opt in h:
            if n not in wset and not opt:
                errs.append("main %s: main.c registers %s, the definition does not place it" % (r, n))
        common = [n for n in w if n in hnames]
        hord = [n for n, _ in h if n in set(common)]
        if common != hord:
            i = next(k for k, (a, b) in enumerate(zip(common, hord)) if a != b)
            errs.append("main %s: order differs at %s: defined %s, main.c %s" % (r, common[i], common[i:i + 3], hord[i:i + 3]))
    for r in have:
        if r not in order and r.startswith(("bar-", "dock-", "status")):
            errs.append("main: main.c begins window %s, which no region of the definition is" % r)
    errs += check_keys(props)
    return errs


# ---- the dialogs the menus open, About, C library inventory, Inspect UI names: ui/dialogs.uischema.json
# A Categorization whose options.window is dlg-info, one Category a dialog with options.dlg the number main.c's
# open_dialog gives it.  Its elements in drawing order: a Label a line of text, options.style heading or dim, and a
# Control a named widget, the Inspect list and the Close button.  main.c's ui_info draws them; C sizes the window.

DLG_UISCHEMA = os.path.join(UI, "dialogs.uischema.json")
DLG_SCHEMA = os.path.join(UI, "dialogs.schema.json")


def write_dialogs() -> str:
    import ui_csrc
    cats, props = [], {}
    for n, d in sorted(ui_csrc.dialogs().items()):
        els = []
        for text, style in d["lines"]:
            el = {"type": "Label", "text": text}
            if style != "text":
                el["options"] = {"style": style}
            els.append(el)
        for name in d["controls"]:
            props[name] = {"description": "the Close button" if name == "dlg-close" else "the widget list, one line a widget"}
            els.append({"type": "Control", "scope": _scope(name), "label": "Close" if name == "dlg-close" else name})
        cats.append({"type": "Category", "label": d["title"], "options": {"dlg": n}, "elements": els})
    ui = {"type": "Categorization", "options": {"window": "dlg-info"}, "elements": cats}
    schema = {"$schema": "http://json-schema.org/draft-07/schema#", "title": "ne0k dialog elements", "type": "object",
              "properties": props}
    for path, doc in ((DLG_SCHEMA, schema), (DLG_UISCHEMA, ui)):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=2, ensure_ascii=False)
            f.write("\n")
    return "wrote %s and %s" % (os.path.relpath(DLG_SCHEMA, HERE), os.path.relpath(DLG_UISCHEMA, HERE))


def check_dialogs() -> list:
    import ui_csrc
    errs = []
    with open(DLG_UISCHEMA, encoding="utf-8") as f:
        ui = json.load(f)
    have = ui_csrc.dialogs()
    seen = set()
    for cat in ui.get("elements", []):
        n = (cat.get("options") or {}).get("dlg")
        title = cat.get("label")
        if n not in have:
            errs.append("dialog %s: options.dlg %r, main.c's ui_info draws no such dialog" % (title, n))
            continue
        seen.add(n)
        d = have[n]
        if title != d["title"]:
            errs.append("dialog %d: title defined %r, main.c %r" % (n, title, d["title"]))
        want = [(e.get("text"), (e.get("options") or {}).get("style", "text")) for e in cat.get("elements", [])
                if e.get("type") == "Label"]
        if want != d["lines"]:
            k = next((i for i, (a, b) in enumerate(zip(want, d["lines"])) if a != b), min(len(want), len(d["lines"])))
            errs.append("dialog %s: text differs at line %d: defined %r, main.c %r" % (
                title, k + 1, want[k] if k < len(want) else None, d["lines"][k] if k < len(d["lines"]) else None))
        ctl = [_name(e.get("scope")) for e in cat.get("elements", []) if e.get("type") == "Control"]
        if ctl != d["controls"]:
            errs.append("dialog %s: widgets defined %s, main.c %s" % (title, ctl, d["controls"]))
    for n in have:
        if n not in seen:
            errs.append("dialog %d %s: main.c draws it, the definition has no Category for it" % (n, have[n]["title"]))
    return errs
