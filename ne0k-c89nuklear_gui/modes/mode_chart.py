#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""mode_chart.py -- check a modes/*.json rules file against the C and draw its machines.

  python3 mode_chart.py link.handshake.json            check, then write out/<id>.<machine>.dot and .svg
  python3 mode_chart.py --check link.handshake.json    check only; exit 1 on any mismatch
  python3 mode_chart.py --format link.handshake.json   rewrite the file compact first: a short object on one line

The checks:
  - every transition's from and to is a state of its machine, every timer it names is in timers
  - every ofdm.* and general.* key named anywhere is in settings_tab.h, and settings[].default matches its default there
  - every timer's and transition's code anchor, "file: text", is found word for word in that file
  - the handshake machine's states are hs_link.c hsl_state_name's list, and message types match ofdm_hs.h
SVG needs Graphviz dot; without it only the .dot files are written.
"""
import json, os, re, shutil, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
GUI = os.path.dirname(HERE)
SRC = {
    "hs_link.c": os.path.join(GUI, "hs_link.c"),
    "settings_tab.h": os.path.join(GUI, "settings_tab.h"),
    "ofdm_hs.h": os.path.join(GUI, "..", "audiotestserver", "tests", "OFDM", "c", "ofdm_hs.h"),
}
KEY_RE = re.compile(r"\b((?:ofdm|general)\.[a-z0-9_]+)")


ROOT = os.path.join(GUI, "..", "audiotestserver", "tests")
DIRS = [GUI] + [os.path.join(ROOT, x, "c") for x in ("OFDM", "CSS", "MESH", "QAM")]


def src_where(name):
    """a source file by name: the three named above, else the first of the GUI dir and the tests/*/c dirs that has it"""
    if name in SRC:
        return SRC[name]
    for d in DIRS:
        if os.path.isfile(os.path.join(d, name)):
            return os.path.join(d, name)
    return ""


def read(name):
    with open(src_where(name), encoding="utf-8", errors="replace") as f:
        return f.read()


def settings_table():
    out = {}
    for m in re.finditer(r'"([a-z]+\.[a-z0-9_]+)", \(char\)\'(.)\', "([^"]*)"', read("settings_tab.h")):
        out.setdefault(m.group(1), (m.group(2), m.group(3)))
    return out


def same_default(kind, text, want):
    if kind == "B":
        return (text == "True") == bool(want) and isinstance(want, bool)
    if kind in "FI":
        try:
            return abs(float(text) - float(want)) < 1e-9
        except (TypeError, ValueError):
            return False
    if kind == "C":
        try:
            return text == str(want) or abs(float(text) - float(want)) < 1e-9
        except (TypeError, ValueError):
            return False
    return text == str(want)


def strings(x):
    if isinstance(x, str):
        yield x
    elif isinstance(x, dict):
        for v in x.values():
            yield from strings(v)
    elif isinstance(x, list):
        for v in x:
            yield from strings(v)


def check(d):
    errs = []
    timers = d.get("timers", {})
    tab = settings_table()
    for s in sorted({k for t in strings(d) for k in KEY_RE.findall(t)}):
        if s not in tab:
            errs.append("setting %s is not in settings_tab.h" % s)
    for s in d.get("settings", []):
        if s["key"] in tab and not same_default(tab[s["key"]][0], tab[s["key"]][1], s.get("default")):
            errs.append("setting %s: default %r here, %r in settings_tab.h" % (s["key"], s.get("default"), tab[s["key"]][1]))
    cache = {}
    for name, t in timers.items():
        c = t.get("code")
        if not c:
            continue
        f, _, text = c.partition(": ")
        if not src_where(f):
            errs.append("timer %s: unknown file %s" % (name, f))
            continue
        cache.setdefault(f, read(f))
        if text not in cache[f]:
            errs.append("timer %s: %r is no longer in %s" % (name, text, f))
    for m in d.get("machines", []):
        ids = [s["id"] for s in m["states"]]
        if m.get("initial") not in ids:
            errs.append("%s: initial state %s missing" % (m["id"], m.get("initial")))
        for s in m["states"]:
            if s.get("fn"):
                f, _, text = s["fn"].partition(": ")
                if not src_where(f) or text not in cache.setdefault(f, read(f)):
                    errs.append("%s.%s: %r is no longer in %s" % (m["id"], s["id"], text, f))
            if s.get("timer") and s["timer"] not in timers:
                errs.append("%s.%s: timer %s missing" % (m["id"], s["id"], s["timer"]))
        for i, t in enumerate(m["transitions"]):
            where = "%s transition %s" % (m["id"], t.get("id", i))
            for c in ([t["code"]] if isinstance(t.get("code"), str) else t.get("code", [])):
                f, _, text = c.partition(": ")
                if not src_where(f) or text not in cache.setdefault(f, read(f)):
                    errs.append("%s: %r is no longer in %s" % (where, text, f))
            if t["from"] != "*" and t["from"] not in ids:
                errs.append("%s: from %s is not a state" % (where, t["from"]))
            if t["to"] not in ids:
                errs.append("%s: to %s is not a state" % (where, t["to"]))
            if t.get("arm") and t["arm"] not in timers:
                errs.append("%s: arm %s is not a timer" % (where, t["arm"]))
            ev = t.get("on", "")
            if ev.startswith(("after:", "elapsed:")) and ev.split(":", 1)[1] not in timers:
                errs.append("%s: %s names no timer" % (where, ev))
            if d.get("events") and ev.split(":")[0] not in d["events"] and m["id"] != "listen" and m["id"] != "link_up":
                errs.append("%s: event %s is not in events" % (where, ev))
        if m["id"] == "handshake":
            mm = re.search(r"hsl_state_name\(int s\)\s*\{\s*static const char \*nm\[\] = \{([^}]*)\}", read("hs_link.c"))
            code = re.findall(r'"([a-z_]+)"', mm.group(1)) if mm else []
            if sorted(code) != sorted(ids):
                errs.append("handshake states %s, hs_link.c hsl_state_name has %s" % (sorted(ids), sorted(code)))
    hs = read("ofdm_hs.h")
    for name, msg in d.get("messages", {}).items():
        if "type" in msg:
            mm = re.search(r"#define OFDM_HS_MSG_%s\s+(\d+)" % name, hs)
            if not mm or int(mm.group(1)) != msg["type"]:
                errs.append("message %s: type %s here, %s in ofdm_hs.h" % (name, msg["type"], mm.group(1) if mm else "none"))
    return errs


def q(s):
    """a dot string; the \\n and \\l line breaks put in by wrap and dot are kept"""
    return '"' + s.replace('"', '\\"') + '"'


def wrap(s, n=34):
    out, line = [], ""
    for w in s.split():
        if line and len(line) + 1 + len(w) > n:
            out.append(line)
            line = w
        else:
            line = (line + " " + w).strip()
    if line:
        out.append(line)
    return "\\n".join(out)


def edge_parts(t):
    parts = [t["on"]]
    if t.get("if"):
        parts.append("if " + t["if"])
    for a in t.get("do", []):
        parts.append("> " + a)
    if t.get("arm"):
        parts.append("arm " + t["arm"])
    if t.get("reason"):
        parts.append("reason: " + t["reason"])
    return parts


def edge_text(t):
    return ", ".join(edge_parts(t))


ROLE_COLOUR = {"initiator": "#dbe9ff", "responder": "#ffe9d6", "both": "#eeeeee"}


def dot(d, m):
    timers = d.get("timers", {})
    L = ["digraph %s {" % q(m["id"]),
         '  graph [rankdir=TB, fontname="Helvetica", fontsize=12, labelloc=t, label=%s, nodesep=0.5, ranksep=0.55];'
         % q(d["title"] + ": " + m["title"]),
         '  node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=10, fillcolor="#eeeeee"];',
         '  edge [fontname="Helvetica", fontsize=8];']
    ids = [s["id"] for s in m["states"]]
    for s in m["states"]:
        lab = "%s\\n%s" % (s["id"], wrap(s.get("label", "")))
        if s.get("listens"):
            lab += "\\nlistens: " + ", ".join(s["listens"])
        if s.get("timer"):
            t = timers.get(s["timer"], {})
            lab += "\\ntimer %s = %s s" % (s["timer"], t.get("seconds", "?"))
        stays = [t for t in m["transitions"] if t["from"] == s["id"] and t["to"] == s["id"] and t.get("reachable") is not False]
        if stays:
            lab += "\\n\\nstays here:\\l" + "".join("- " + wrap(edge_text(t), 44).replace("\\n", "\\l  ") + "\\l" for t in stays)
        attrs = ["label=%s" % q(lab), "fillcolor=%s" % q(ROLE_COLOUR.get(s.get("role", "both"), "#eeeeee"))]
        if s.get("final"):
            attrs.append("peripheries=2")
        if s["id"] == "failed":
            attrs.append('fillcolor="#ffd6d6"')
        if s["id"] in ("done", "up"):
            attrs.append('fillcolor="#d6f5d6"')
        L.append("  %s [%s];" % (q(s["id"]), ", ".join(attrs)))
    if m["id"] == "handshake":
        for role in ("initiator", "responder"):
            L.append("  subgraph %s { rank=same; }" % q("r_" + role))
    for t in m["transitions"]:
        if t["from"] == t["to"] and t.get("reachable") is not False:
            continue                                  # drawn inside the state's box
        lab = "\\n".join(wrap(p, 30) for p in edge_parts(t))
        attrs = ["label=%s" % q(lab)]
        if t.get("reachable") is False:
            attrs += ['style=dashed', 'color="#999999"', 'fontcolor="#999999"']
        elif t["to"] == "failed":
            attrs += ['color="#c03030"', 'fontcolor="#c03030"']
        srcs = ids if t["from"] == "*" else [t["from"]]
        if t["from"] == "*":
            L.append('  "any" [shape=plaintext, style="", label="any waiting state"];')
            srcs = ["any"]
        for f in srcs:
            L.append("  %s -> %s [%s];" % (q(f), q(t["to"]), ", ".join(attrs)))
    L.append("}")
    return "\n".join(L) + "\n"


def compact(v, ind=0, width=150):
    """JSON with every object or list that holds no object and fits width on one line"""
    one = json.dumps(v, ensure_ascii=False)
    if not isinstance(v, (dict, list)):
        return one
    flat = not any(isinstance(x, dict) for x in (v.values() if isinstance(v, dict) else v))
    if flat and ind + len(one) <= width:
        return one
    pad, sub = " " * ind, " " * (ind + 2)
    if isinstance(v, dict):
        items = ["%s%s: %s" % (sub, json.dumps(k, ensure_ascii=False), compact(x, ind + 2, width))
                 for k, x in v.items()]
        return "{\n" + ",\n".join(items) + "\n" + pad + "}"
    return "[\n" + ",\n".join(sub + compact(x, ind + 2, width) for x in v) + "\n" + pad + "]"


def main(argv):
    only_check = "--check" in argv
    files = [a for a in argv if not a.startswith("--")]
    if not files:
        print(__doc__)
        return 2
    bad = 0
    for fn in files:
        path = fn if os.path.exists(fn) else os.path.join(HERE, fn)
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        if "--format" in argv:
            with open(path, "w", encoding="utf-8") as f:
                f.write(compact(d) + "\n")
            print("formatted " + path)
        errs = check(d)
        for e in errs:
            print("%s: %s" % (os.path.basename(path), e))
        bad += len(errs)
        if not errs:
            print("%s: OK, %d machines match the C and settings_tab.h" % (os.path.basename(path), len(d["machines"])))
        if only_check:
            continue
        out = os.path.join(HERE, "out")
        os.makedirs(out, exist_ok=True)
        for m in d["machines"]:
            base = os.path.join(out, "%s.%s" % (d["id"], m["id"]))
            with open(base + ".dot", "w", encoding="utf-8") as f:
                f.write(dot(d, m))
            if shutil.which("dot"):
                subprocess.run(["dot", "-Tsvg", base + ".dot", "-o", base + ".svg"], check=True)
                print("wrote " + base + ".svg")
            else:
                print("wrote " + base + ".dot; no Graphviz dot for the SVG")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
