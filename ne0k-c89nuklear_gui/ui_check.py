"""ui_check.py: dev-time only, check the c89 Settings dialog against its definition, no build.

    python3 ui_check.py           exit 0 when the c89 build draws what ui/ defines, else one line a difference
    python3 ui_check.py --write [settings|main|dialogs]
                                  write ui/ from what the c89 build draws now, to start from; overwrites your edits

The main window is ui/main.uischema.json and ui/main.schema.json, the dialogs the menus open ui/dialogs.uischema.json;
ui_main.py checks both and its doc says how.
The Settings dialog definition, in the JSON Forms format, https://jsonforms.io:
    ui/settings.schema.json     JSON Schema draft-07: one object a section, one property a setting, with its type,
                                enum, default, minimum, maximum and description, the help text
    ui/settings.uischema.json   the layout: a Categorization, one Category a Settings page in the order of the page
                                list, Groups in a Category, Controls in a Group; a Control's scope names the setting
                                and its label is the text drawn beside the field

The c89 side read here: settings_tab.h, which gen_settings.py --ui writes from this definition, with SET_T the page list,
the SETF rows and PG_LOOK / PG_RF; settings_help.h.  main.c draws a page's SETF rows in table order and a group
heading each time the group changes; a row of page -1 is stored and never drawn.  A Category's options.was names the
page title the c89 build had before a rename.
Two pages are drawn by hand: UI by ui_look in main.c, whose settings fields are ui.spectrograph, SPEC_KEYS and SAVER_KEYS, the
schema section look the widgets it draws besides; RF / TX Rules by rfpage.c from rf_params.json, with no SETF rows.
Their Categories carry options.drawnBy.
Only the standard library is needed."""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
UI = os.path.join(HERE, "ui")
SCHEMA = os.path.join(UI, "settings.schema.json")
UISCHEMA = os.path.join(UI, "settings.uischema.json")
PG_LOOK, PG_RF = 14, 15
DRAWN_BY = {PG_LOOK: "ui_look", PG_RF: "rfpage.c"}
ROW = re.compile(r'^\s*\{\s*(-?\d+),\s*"((?:[^"\\]|\\.)*)",\s*"((?:[^"\\]|\\.)*)",\s*"([^"]+)",\s*\(char\)\'(.)\',\s*'
                 r'"((?:[^"\\]|\\.)*)",\s*"((?:[^"\\]|\\.)*)",\s*([-0-9.e+]+),\s*([-0-9.e+]+)'
                 r'(?:,\s*"((?:[^"\\]|\\.)*)",\s*"((?:[^"\\]|\\.)*)")?\s*\}')
JTYPE = {"C": "string", "I": "integer", "F": "number", "B": "boolean", "T": "string"}
LAYOUTS = ("Categorization", "Category", "Group", "VerticalLayout", "HorizontalLayout", "Control", "Label")


def read(name: str) -> str:
    with open(os.path.join(HERE, name), encoding="utf-8") as f:
        return f.read()


def unesc(s: str) -> str:
    return s.replace('\\"', '"').replace("\\\\", "\\")


def setf_rows() -> list:
    def row(m) -> dict:
        return {"page": int(m.group(1)), "group": unesc(m.group(2)), "label": unesc(m.group(3)), "key": m.group(4),
                "kind": m.group(5), "def": unesc(m.group(6)), "choices": unesc(m.group(7)),
                "lo": float(m.group(8)), "hi": float(m.group(9))}
    return [row(m) for m in map(ROW.match, read("settings_tab.h").splitlines()) if m]


def c_strings(src: str, name: str) -> list:
    m = re.search(r"\b" + name + r"\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", src, re.S)
    return re.findall(r'"((?:[^"\\]|\\.)*)"', re.sub(r"/\*.*?\*/", "", m.group(1), flags=re.S)) if m else []


def helps() -> dict:
    out = {}
    pat = r'\{\s*"([^"]+)",\s*"((?:[^"\\]|\\.)*)",\s*"((?:[^"\\]|\\.)*)",\s*"((?:[^"\\]|\\.)*)"\s*\}'
    for name in ("settings_help.h",):
        for m in re.finditer(pat, read(name)):
            out[m.group(1)] = unesc(m.group(2) + m.group(3) + m.group(4))
    return out


def c89_side() -> dict:
    """the tables main.c draws the Settings dialog from: settings_tab.h, which gen_settings.py --ui writes from ui/"""
    global PG_LOOK, PG_RF, DRAWN_BY
    src, tab = read("main.c"), read("settings_tab.h")
    for name in ("PG_LOOK", "PG_RF"):
        m = re.search(r"#define\s+" + name + r"\s+(\d+)", tab) or re.search(r"#define\s+" + name + r"\s+(\d+)", src)
        if m:
            globals()[name] = int(m.group(1))
    DRAWN_BY = {PG_LOOK: "ui_look", PG_RF: "rfpage.c"}
    return {"titles": c_strings(tab, "SET_T") or c_strings(src, "SET_T"), "rows": setf_rows(), "help": helps(),
            "look_keys": ["ui.spectrograph"] + c_strings(src, "SPEC_KEYS") + c_strings(src, "SAVER_KEYS")}


def scope_of(key: str) -> str:
    sec, field = key.split(".", 1)
    return "#/properties/%s/properties/%s" % (sec, field)


def key_of(scope: str):
    m = re.fullmatch(r"#/properties/([A-Za-z0-9_]+)/properties/([A-Za-z0-9_]+)", scope or "")
    return m.group(1) + "." + m.group(2) if m else None


def value(kind: str, text: str):
    if kind == "B":
        return text in ("True", "true", "1")
    if kind == "I":
        return int(float(text))
    if kind == "F":
        return float(text)
    return text


def prop_of(r: dict, help_text) -> dict:
    p = {"type": JTYPE[r["kind"]]}
    if r["kind"] == "C":
        p["enum"] = r["choices"].split("|")
    p["default"] = value(r["kind"], r["def"])
    if r["kind"] in "IF" and r["hi"] > r["lo"]:
        p["minimum"] = int(r["lo"]) if r["kind"] == "I" else r["lo"]
        p["maximum"] = int(r["hi"]) if r["kind"] == "I" else r["hi"]
    if help_text:
        p["description"] = help_text
    return p


# ---- write: the definition as the c89 build draws it now

def write(c: dict) -> None:
    rows = c["rows"]
    props = {}
    for r in rows:
        sec, field = r["key"].split(".", 1)
        props.setdefault(sec, {"type": "object", "properties": {}})["properties"][field] = prop_of(r, c["help"].get(r["key"]))
    schema = {"$schema": "http://json-schema.org/draft-07/schema#", "title": "ne0k settings",
              "type": "object", "properties": props}
    by_key = {r["key"]: r for r in rows}
    cats = []
    for p, title in enumerate(c["titles"]):
        cat = {"type": "Category", "label": title, "elements": []}
        if p in DRAWN_BY:
            cat["options"] = {"drawnBy": DRAWN_BY[p]}
        if p == PG_LOOK:
            cat["elements"] = [{"type": "Control", "scope": scope_of(k), "label": by_key[k]["label"]}
                               for k in c["look_keys"] if k in by_key]
        elif p != PG_RF:
            grp = None
            for r in rows:
                if r["page"] != p:
                    continue
                if grp is None or grp["label"] != r["group"]:
                    grp = {"type": "Group", "label": r["group"], "elements": []}
                    cat["elements"].append(grp)
                grp["elements"].append({"type": "Control", "scope": scope_of(r["key"]), "label": r["label"]})
        cats.append(cat)
    os.makedirs(UI, exist_ok=True)
    for path, doc in ((SCHEMA, schema), (UISCHEMA, {"type": "Categorization", "elements": cats})):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=2, ensure_ascii=False)
            f.write("\n")
    print("wrote %s and %s" % (os.path.relpath(SCHEMA, HERE), os.path.relpath(UISCHEMA, HERE)))


# ---- check: the c89 build against the definition

def check(c: dict) -> list:
    errs = []
    with open(SCHEMA, encoding="utf-8") as f:
        schema = json.load(f)
    with open(UISCHEMA, encoding="utf-8") as f:
        ui = json.load(f)

    defined, known = {}, set()
    for sec, obj in schema.get("properties", {}).items():
        for field, p in obj.get("properties", {}).items():
            known.add(sec + "." + field)
            if not obj.get("drawnBy"):
                defined[sec + "." + field] = p

    def walk(el, where):
        t = el.get("type")
        if t not in LAYOUTS:
            errs.append("uischema %s: type %r is not a JSON Forms element" % (where, t))
            return
        if t == "Control":
            k = key_of(el.get("scope"))
            if not k or k not in known:
                errs.append("uischema %s: scope %r names no setting in the schema" % (where, el.get("scope")))
        for i, sub in enumerate(el.get("elements", [])):
            walk(sub, "%s/%s" % (where, sub.get("label", i)))

    walk(ui, "root")
    cats = ui.get("elements", [])
    if ui.get("type") != "Categorization" or any(e.get("type") != "Category" for e in cats):
        errs.append("uischema: the root must be a Categorization of Categories, one a Settings page")
        return errs

    titles = c["titles"]
    want = [e.get("label") for e in cats]
    if want != titles:
        errs.append("page list: defined %s, c89 SET_T draws %s" % (want, titles))

    rows = c["rows"]
    by_key = {r["key"]: r for r in rows}
    for k in by_key:
        if k not in defined:
            errs.append("%s: in SETF, not in the schema" % k)
    for k in defined:
        if k not in by_key:
            errs.append("%s: in the schema, not in SETF" % k)
    for k, p in defined.items():
        if k in by_key:
            got = prop_of(by_key[k], c["help"].get(k))
            for f in ("type", "enum", "default", "minimum", "maximum", "description"):
                if p.get(f) != got.get(f):
                    errs.append("%s: %s defined %r, c89 has %r" % (k, f, p.get(f), got.get(f)))

    placed = {key_of(e.get("scope")) for cat in cats for g in cat.get("elements", [])
              for e in ([g] if g.get("type") == "Control" else g.get("elements", []))}
    for cat in cats:
        title = cat.get("label")
        was = (cat.get("options") or {}).get("was")
        p = titles.index(title) if title in titles else titles.index(was) if was in titles else -1
        if p < 0:
            continue
        drawn = (cat.get("options") or {}).get("drawnBy")
        if drawn != DRAWN_BY.get(p):
            errs.append("page %s: options.drawnBy %r, c89 draws it by %r" % (title, drawn, DRAWN_BY.get(p)))
        if p == PG_RF:
            if cat.get("elements"):
                errs.append("page %s: rfpage.c draws it from rf_params.json, so it has no Controls" % title)
            continue
        if p == PG_LOOK:
            keys = [key_of(e.get("scope")) for g in cat.get("elements", [])
                    for e in ([g] if g.get("type") == "Control" else g.get("elements", [])) if e.get("type") == "Control"]
            keys = [k for k in keys if k in defined]
            if keys != c["look_keys"]:
                errs.append("page %s: defined %s, ui_look draws %s" % (title, keys, c["look_keys"]))
            continue
        want_rows, n = [], 0
        for g in cat.get("elements", []):
            if g.get("type") != "Group":
                errs.append("page %s: %s directly in the Category; c89 draws fields under a group heading" % (title, g.get("type")))
                continue
            for e in g.get("elements", []):
                if e.get("type") == "Control":
                    want_rows.append((g.get("label"), key_of(e.get("scope")), e.get("label")))
        have = [(r["group"], r["key"], r["label"]) for r in rows if r["page"] == p]
        placed.update(k for _, k, _ in want_rows)
        for k in [k for _, k, _ in have if k not in {w[1] for w in want_rows}]:
            want_page = next((cats[q].get("label") for q in range(len(cats)) for g in cats[q].get("elements", [])
                              for e in g.get("elements", []) if key_of(e.get("scope")) == k), None)
            if want_page != title:
                errs.append("%s: c89 draws it on %s, defined on %s" % (k, title, want_page or "no page"))
        for want_row in want_rows:
            if want_row[1] in by_key and by_key[want_row[1]]["page"] != p:
                continue
            got = next((h for h in have if h[1] == want_row[1]), None)
            if got and got[0] != want_row[0]:
                errs.append("%s: group defined %r, c89 has %r" % (want_row[1], want_row[0], got[0]))
            if got and got[2] != want_row[2]:
                errs.append("%s: label defined %r, c89 has %r" % (want_row[1], want_row[2], got[2]))
        common = [w[1] for w in want_rows if w[1] in {h[1] for h in have}]
        have_order = [h[1] for h in have if h[1] in set(common)]
        if common != have_order:
            n = next(i for i, (a, b) in enumerate(zip(common, have_order)) if a != b)
            errs.append("page %s: order differs from %s: defined %s, c89 has %s" % (title, common[n], common[n:n + 3],
                                                                                   have_order[n:n + 3]))
        labels = [w[0] for w in want_rows]
        split = sorted({g for i, g in enumerate(labels) if i and labels[i - 1] != g and g in labels[:i]})
        for g in split:
            errs.append("page %s: group %r is split by other groups, so its heading is drawn twice" % (title, g))
    pages_of = {}
    for cat in cats:
        for e in cat.get("elements", []):
            for ctl in [e] + e.get("elements", []):
                if ctl.get("type") == "Control":
                    pages_of.setdefault(key_of(ctl.get("scope")), []).append(cat.get("label"))
    for k, on in pages_of.items():
        if len(on) > 1:
            errs.append("%s: on %d places, %s, so it is drawn more than once" % (k, len(on), ", ".join(on)))
    for k in by_key:
        if by_key[k]["page"] not in (PG_LOOK, PG_RF, -1) and k not in placed and k not in c["look_keys"]:
            errs.append("%s: on no page of the uischema" % k)
    return errs


def main(argv: list) -> int:
    import ui_main
    c = c89_side()
    if "--write" in argv:
        if not [a for a in argv if a in ("settings", "main", "dialogs")] or "settings" in argv:
            write(c)
        only = [a for a in argv if a in ("settings", "main", "dialogs")]
        if not only or "main" in only:
            print(ui_main.write(ui_main.c89_regions()))
        if not only or "dialogs" in only:
            print(ui_main.write_dialogs())
        return 0
    errs = []
    if not (os.path.exists(SCHEMA) and os.path.exists(UISCHEMA)):
        errs.append("no Settings definition in ui/: python3 ui_check.py --write settings starts one from the c89 build")
    else:
        errs += check(c)
    if not (os.path.exists(ui_main.MAIN_SCHEMA) and os.path.exists(ui_main.MAIN_UISCHEMA)):
        errs.append("no main window definition in ui/: python3 ui_check.py --write main starts one from ui_layout.json")
    else:
        errs += ui_main.check()
    if not os.path.exists(ui_main.DLG_UISCHEMA):
        errs.append("no dialog definition in ui/: python3 ui_check.py --write dialogs starts one from main.c")
    else:
        errs += ui_main.check_dialogs()
    for e in errs:
        print(e)
    print("OK: the c89 main window and Settings dialog match ui/" if not errs else "FAIL: %d differences" % len(errs))
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
