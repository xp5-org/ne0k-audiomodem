#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""mode_uml.py -- protocol state machine charts of modes/*.json, laid out once by Graphviz, for the c89 GUI.

  python3 mode_uml.py            write ../modes_tab.h from every modes/*.json, and out/<id>.<machine>.uml.svg previews
  python3 mode_uml.py --check    exit 1 when ../modes_tab.h was not written from the rules files and this script as
                                 they are now; no Graphviz needed, so the c89 builds run it
  python3 mode_uml.py --check-full   regenerate the header with dot and compare it byte for byte

The charts are UML protocol state machines: a black dot for the start, rounded states, each transition labelled
event [guard] / actions.  Graphviz dot places them with Courier 10, whose 6-unit advance and 13-unit line match the
GUI font cell, so a label fits the box drawn for it.  Splines are flattened to polylines here, since the GUI renderer
draws lines, triangles and circles only.  The preview SVG is drawn from the same numbers the header holds.
Writing the header needs Graphviz dot; nothing else does.  The header's third line is a SHA-256 of its inputs: every
rules file read as JSON, so spacing and key order do not count, and this script's own text.  --check recomputes that
from the files alone, so a build tells a stale header without dot and without depending on dot's version.
"""
import glob, hashlib, json, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = os.path.join(os.path.dirname(HERE), "modes_tab.h")
CW, LH, PAD = 6, 13, 6                      # GUI font cell and box padding, layout units
WRAP_STATE, WRAP_EDGE = 30, 30
MAX_LIT = 500                               # C89 promises string literals of 509 characters


def wrap(s, n):
    out, line = [], ""
    for w in s.split():
        while len(w) > n:
            if line:
                out.append(line)
                line = ""
            out.append(w[:n])
            w = w[n:]
        if line and len(line) + 1 + len(w) > n:
            out.append(line)
            line = w
        else:
            line = (line + " " + w).strip()
    if line:
        out.append(line)
    return out


def event_text(on):
    if on.startswith("heard_msg:"):
        return "heard " + on.split(":", 1)[1]
    if on == "heard_probe":
        return "heard PROBE"
    if on.startswith("after:"):
        return "after " + on.split(":", 1)[1]
    if on.startswith("elapsed:"):
        return on.split(":", 1)[1] + " passed"
    if on == "go_aired":
        return "GO aired"
    return on


def edge_label(t):
    s = event_text(t["on"])
    if t.get("if"):
        s += " [" + t["if"] + "]"
    acts = [a for a in t.get("do", []) if not a.startswith("keep ")]
    if t.get("arm"):
        acts.append("arm " + t["arm"])
    if acts:
        s += " / " + "; ".join(acts)
    return wrap(s, WRAP_EDGE)


def internal(m, s):
    """transitions that keep the state: UML's internal transitions, listed in the state's lower compartment"""
    return [t for t in m["transitions"] if t["from"] == s["id"] and t["to"] == s["id"] and t.get("reachable") is not False]


def state_parts(m, s):
    """name, description lines, internal transition lines"""
    inner = []
    for t in internal(m, s):
        inner += wrap(" ".join(edge_label(t)), WRAP_STATE + 6)
    return [s["id"]], wrap(s.get("label", ""), WRAP_STATE), inner


def state_lines(m, s):
    a, b, c = state_parts(m, s)
    return a + b + c


def state_tip(s, d):
    parts = [s.get("label", s["id"])]
    if s.get("listens"):
        parts.append("Listens for: " + ", ".join(s["listens"]) + ".")
    if s.get("timer"):
        t = d["timers"].get(s["timer"], {})
        parts.append("Timer %s: %s s." % (s["timer"], t.get("seconds", "?")))
    if s.get("note"):
        parts.append(s["note"])
    return " ".join(parts)


def q(s):
    """a dot string; the \\n and \\l line breaks in it are dot's own"""
    return '"' + s.replace('"', '\\"') + '"'


def cstr(s):
    s = s[:MAX_LIT]
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'


def layout(d, m):
    """dot -Tjson on the chart; returns states, edges and size in GUI units, y down"""
    states = m["states"]
    ids = [s["id"] for s in states]
    L = ['digraph g {', '  graph [rankdir=TB, nodesep=0.35, ranksep=0.45, splines=spline, pad=0.15];',
         '  node [fontname="Courier", fontsize=10, shape=box, style=rounded, fixedsize=true, margin=0];',
         '  edge [fontname="Courier", fontsize=10, arrowsize=0.7];',
         '  "__start" [shape=point, width=0.16, height=0.16, fixedsize=true, label=""];']
    sizes = {}
    for s in states:
        lines = state_lines(m, s)
        w = max(len(x) for x in lines) * CW + 2 * PAD + 4
        h = len(lines) * LH + 2 * PAD + 4
        sizes[s["id"]] = (w, h)
        L.append('  %s [width=%.4f, height=%.4f, label=%s];' % (q(s["id"]), w / 72.0, h / 72.0, q("\\n".join(lines))))
    L.append('  "__start" -> %s;' % q(m["initial"]))
    edges = [{"label": [], "from": "__start", "to": m["initial"], "style": "n", "key": ""}]
    if any(t["from"] == "*" for t in m["transitions"]):
        L.append('  "__any" [shape=plaintext, fixedsize=false, label="any waiting state", width=1.2, height=0.25];')
    for t in m["transitions"]:
        if t["from"] == t["to"] and t.get("reachable") is not False:
            continue                                  # drawn inside the state
        lab = edge_label(t)
        frm = "__any" if t["from"] == "*" else t["from"]
        style = "d" if t.get("reachable") is False else "f" if t["to"] == "failed" else "n"
        key = "\\l".join(lab) + "\\l"
        L.append('  %s -> %s [label=%s%s];' % (q(frm), q(t["to"]), q(key), ', style=dashed' if style == "d" else ""))
        edges.append({"label": lab, "from": frm, "to": t["to"], "style": style, "key": key})
    L.append("}")
    js = json.loads(subprocess.run(["dot", "-Tjson"], input="\n".join(L), capture_output=True, text=True, check=True).stdout)
    bb = [float(v) for v in js["bb"].split(",")]
    H = bb[3]
    Y = lambda y: H - y
    names = {}
    out_states = []
    for o in js.get("objects", []):
        names[o["_gvid"]] = o["name"]
        if o["name"] in ("__start", "__any"):
            x, y = (float(v) for v in o["pos"].split(","))
            out_states.append({"id": o["name"], "kind": "i" if o["name"] == "__start" else "a", "x": round(x), "y": round(Y(y)),
                               "w": 10 if o["name"] == "__start" else 110, "h": 10 if o["name"] == "__start" else 16,
                               "lines": [] if o["name"] == "__start" else ["any waiting state"], "tip": "", "role": "b", "split": [0, 0, 0]})
            continue
        if o["name"] not in ids:
            continue
        s = states[ids.index(o["name"])]
        x, y = (float(v) for v in o["pos"].split(","))
        w, h = sizes[s["id"]]
        out_states.append({"id": s["id"], "kind": "f" if s.get("final") else "n", "x": round(x - w / 2), "y": round(Y(y) - h / 2),
                           "w": w, "h": h, "lines": state_lines(m, s), "tip": state_tip(s, d), "role": s.get("role", "both")[0],
                           "split": [len(x) for x in state_parts(m, s)]})
    out_edges = []
    left = list(edges)
    for e in js.get("edges", []):
        tail, head, lab = names[e["tail"]], names[e["head"]], e.get("label", "")
        src = [x for x in left if x["from"] == tail and x["to"] == head and x["key"] == lab]
        if not src:
            raise SystemExit("mode_uml.py: dot gave an edge %s -> %s %r not in the chart" % (tail, head, lab))
        src = src[0]
        left.remove(src)
        poly, end = flatten(e["pos"])
        lx, ly = (float(v) for v in e["lp"].split(",")) if "lp" in e else (0.0, 0.0)
        wlab = max([len(x) for x in src["label"]] or [0]) * CW
        hlab = len(src["label"]) * LH
        out_edges.append({"pts": [(round(x), round(Y(y))) for x, y in poly], "lx": round(lx - wlab / 2), "ly": round(Y(ly) - hlab / 2),
                          "label": src["label"], "style": src["style"], "arrow": end is not None})
    return {"w": round(bb[2]), "h": round(H), "states": out_states, "edges": out_edges}


def flatten(pos):
    """a dot edge pos: its cubic Bezier pieces as a polyline, 8 steps a piece, and the arrow end or None"""
    end = None
    pts = []
    for tok in pos.split():
        if tok.startswith("e,"):
            end = tuple(float(v) for v in tok[2:].split(","))
        elif tok.startswith("s,"):
            continue
        else:
            pts.append(tuple(float(v) for v in tok.split(",")))
    poly = [pts[0]]
    for i in range(1, len(pts) - 2, 3):                # cubic Bezier pieces, 8 steps each
        p0, p1, p2, p3 = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
        for j in range(1, 9):
            u = j / 8.0
            a, b, c, dd = (1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u * u * (1 - u), u ** 3
            poly.append((a * p0[0] + b * p1[0] + c * p2[0] + dd * p3[0], a * p0[1] + b * p1[1] + c * p2[1] + dd * p3[1]))
    if end:
        poly.append(end)
    return poly, end



# ---- Help > Tutorial: a map of each machine, then a page a state, sized for a 640 x 480 screen

NB = 24                                     # a name-only box: one line, the GUI draws text from 8 below its top
WRAP_FOCUS, WRAP_TAG = 24, 24


def name_box(m, sid):
    """an id, kind and role for a state name, or the start dot and the any-state note"""
    if sid == "__start":
        return {"id": sid, "kind": "i", "w": 10, "h": 10, "lines": [], "tip": "", "role": "b", "split": [0, 0, 0]}
    if sid == "*":
        return {"id": "__any", "kind": "a", "w": 17 * CW, "h": 16, "lines": ["any waiting state"], "tip": "", "role": "b", "split": [0, 0, 0]}
    st = [x for x in m["states"] if x["id"] == sid][0]
    return {"id": sid, "kind": "f" if st.get("final") else "n", "w": len(sid) * CW + 2 * PAD, "h": NB, "lines": [sid],
            "tip": st.get("label", ""), "role": st.get("role", "both")[0], "split": [1, 0, 0]}


def mini(d, m):
    """the whole machine, names only and no labels, left to right or top down, whichever fits 600 x 200 better"""
    best = None
    for rd in ("LR", "TB"):
        L = ['digraph g {', '  graph [rankdir=%s, nodesep=0.15, ranksep=0.3, pad=0.05];' % rd,
             '  node [fontname="Courier", fontsize=10, shape=box, style=rounded, fixedsize=true, margin=0];',
             '  edge [arrowsize=0.6];', '  "__start" [shape=point, width=0.14, height=0.14, fixedsize=true, label=""];']
        for st in m["states"]:
            L.append('  %s [width=%.4f, height=%.4f, label=%s];' % (q(st["id"]), (len(st["id"]) * CW + 2 * PAD) / 72.0, NB / 72.0, q(st["id"])))
        L.append('  "__start" -> %s;' % q(m["initial"]))
        pairs = []
        for t in m["transitions"]:
            k = (t["from"], t["to"])
            if t["from"] in (t["to"], "*") or k in [x[0] for x in pairs]:
                continue
            pairs.append((k, t.get("reachable") is False))
        style = {}
        for (a, b), dead in pairs:
            style[(a, b)] = "d" if dead else "f" if b == "failed" else "n"
            L.append('  %s -> %s;' % (q(a), q(b)))
        L.append("}")
        js = json.loads(subprocess.run(["dot", "-Tjson"], input="\n".join(L), capture_output=True, text=True, check=True).stdout)
        bb = [float(v) for v in js["bb"].split(",")]
        score = max(bb[2] / 600.0, bb[3] / 200.0)
        if best is None or score < best[0]:
            best = (score, js, bb, style)
    _, js, bb, style = best
    H = bb[3]
    names, states, edges = {}, [], []
    for o in js.get("objects", []):
        names[o["_gvid"]] = o["name"]
        x, y = (float(v) for v in o["pos"].split(","))
        b = name_box(m, o["name"])
        if b["kind"] == "i":
            b["x"], b["y"] = round(x), round(H - y)
        else:
            b["x"], b["y"] = round(x - b["w"] / 2), round(H - y - b["h"] / 2)
        states.append(b)
    for e in js.get("edges", []):
        poly, end = flatten(e["pos"])
        k = (names[e["tail"]], names[e["head"]])
        edges.append({"pts": [(round(x), round(H - y)) for x, y in poly], "lx": 0, "ly": 0, "label": [],
                      "style": style.get(k, "n"), "arrow": end is not None})
    return {"w": round(bb[2]), "h": round(H), "states": states, "edges": edges}


def out_of(m, sid):
    """the transitions a state takes: its own, and those of any waiting state when it is not final"""
    st = [x for x in m["states"] if x["id"] == sid][0]
    return [t for t in m["transitions"] if t["from"] == sid or (t["from"] == "*" and not st.get("final"))]


def numbered(m, sid):
    """the state's transitions numbered as its page shows them: grouped by where they go, then those that stay"""
    ts = out_of(m, sid)
    away = [t for t in ts if t["to"] != sid]
    order = []
    for t in away:
        if t["to"] not in order:
            order.append(t["to"])
    out = [t for to in order for t in away if t["to"] == to] + [t for t in ts if t["to"] == sid]
    return list(enumerate(out, 1))


def short_event(t):
    s = event_text(t["on"])
    return s + ", unused" if t.get("reachable") is False else s


def focus(d, m, st):
    """one state's page diagram: where it is entered from on the left, the state, where it goes on the right, each
    arrow tagged with the numbers of the page's text; transitions that keep the state are a loop over it"""
    sid = st["id"]
    nums = numbered(m, sid)
    desc = wrap(st.get("label", ""), WRAP_FOCUS)
    cw = max([len(sid)] + [len(x) for x in desc]) * CW + 2 * PAD + 4
    ch = 8 + (1 + len(desc)) * LH + 6
    srcs = ["__start"] if m["initial"] == sid else []
    for t in m["transitions"]:
        if t["to"] == sid and t["from"] != sid and t["from"] not in srcs:
            srcs.append(t["from"])
    tgts, tags, dead = [], {}, {}
    for n, t in nums:
        if t["to"] == sid:
            continue
        if t["to"] not in tgts:
            tgts.append(t["to"])
            tags[t["to"]], dead[t["to"]] = [], True
        tags[t["to"]] += wrap("%d %s" % (n, short_event(t)), WRAP_TAG)
        dead[t["to"]] = dead[t["to"]] and t.get("reachable") is False
    stay = [n for n, t in nums if t["to"] == sid]
    lboxes = [name_box(m, x) for x in srcs]
    lw = max([b["w"] for b in lboxes] or [0])
    cx = lw + 40 if lboxes else 0
    gap = max([max(len(x) for x in tags[k]) * CW for k in tgts] or [0]) + 30
    rx = cx + cw + gap
    top = 2 * LH + 4 if stay else 4
    # right column rows: the tag lines above each arrow, the box on it
    rows, y = [], 0
    for k in tgts:
        above = max(len(tags[k]) * LH + 4, NB // 2 + 3)
        rows.append((k, y + above))
        y += above + NB // 2 + 6
    rh = y
    lh = len(lboxes) * (NB + 8)
    body = max(rh, lh, ch)
    yc = top + body / 2.0
    states, edges = [], []
    cy = round(yc - ch / 2)
    center = {"id": sid, "kind": "f" if st.get("final") else "n", "x": cx, "y": cy, "w": cw, "h": ch, "lines": [sid] + desc,
              "tip": state_tip(st, d), "role": st.get("role", "both")[0], "split": [1, len(desc), 0]}
    ly0 = yc - lh / 2.0
    for i, b in enumerate(lboxes):
        my = round(ly0 + i * (NB + 8) + (NB + 8) / 2.0)
        if b["kind"] == "i":
            b["x"], b["y"] = lw - 5, my
            x0 = lw
        elif b["kind"] == "a":
            b["x"], b["y"] = lw - b["w"] // 2, my
            x0 = lw
        else:
            b["x"], b["y"] = lw - b["w"], my - NB // 2
            x0 = lw
        ya = min(max(my, cy + 6), cy + ch - 6)
        style = "d" if all(t.get("reachable") is False for t in m["transitions"] if t["from"] == srcs[i] and t["to"] == sid) else "n"
        edges.append({"pts": [(x0, my), (cx - 14, my), (cx, ya)], "lx": 0, "ly": 0, "label": [], "style": style, "arrow": True})
        states.append(b)
    ry0 = yc - rh / 2.0
    for k, my in rows:
        my = round(ry0 + my)
        b = name_box(m, k)
        b["x"], b["y"] = rx, my - NB // 2
        ya = min(max(my, cy + 6), cy + ch - 6)
        style = "d" if dead[k] else "f" if k == "failed" else "n"
        edges.append({"pts": [(cx + cw, ya), (cx + cw + 14, my), (rx, my)], "lx": cx + cw + 20, "ly": my - len(tags[k]) * LH - 1,
                      "label": tags[k], "style": style, "arrow": True})
        states.append(b)
    if stay:
        xa, xb, yl = cx + cw * 2 // 3, cx + cw // 3, cy - LH
        edges.append({"pts": [(xa, cy), (xa, yl), (xb, yl), (xb, cy)], "lx": xa + 6, "ly": yl - LH,
                      "label": ["stays: " + " ".join(str(n) for n in stay)], "style": "n", "arrow": True})
    states.append(center)
    w = max([rx + max([name_box(m, k)["w"] for k in tgts] or [0])] + [cx + cw] +
            [e["lx"] + max(len(x) for x in e["label"]) * CW for e in edges if e["label"]])
    return {"w": round(w), "h": round(top + body + 4), "states": states, "edges": edges}


def timer_text(d, name):
    t = d["timers"].get(name, {})
    s = "%s, %s s" % (name, t.get("seconds", "?"))
    if "default_s" in t and str(t["default_s"]) != str(t.get("seconds")):
        s += ", %s s by default" % t["default_s"]
    return s


def item_text(d, m, sid, n, t):
    s = "%d. %s" % (n, event_text(t["on"]))
    if t["from"] == "*":
        s = "%d. In any waiting state, %s" % (n, event_text(t["on"]))
    if t.get("if"):
        s += ", if " + t["if"]
    acts = [a for a in t.get("do", [])]
    if t.get("arm"):
        acts.append(("restart " if t["to"] == sid else "start ") + t["arm"])
    if t["to"] == sid:
        acts.append("stay")
    else:
        acts.append("go to %s" % t["to"] + (", reason %s" % t["reason"] if t.get("reason") else ""))
    s += ": " + "; ".join(acts) + "."
    if t.get("reachable") is False:
        s += " Never taken in this build."
    out = [s]
    if t.get("note"):
        out.append("   " + t["note"])
    return out


def state_text(d, m, st):
    sid = st["id"]
    roles = {"i": "the initiator only", "r": "the responder only"}
    head = st.get("label", sid) + "."
    if st.get("role", "both")[0] in roles:
        head += " On " + roles[st["role"][0]] + "."
    if st.get("listens"):
        head += " Listens for: " + ", ".join(st["listens"]) + "."
    if st.get("timer"):
        head += " Timer: " + timer_text(d, st["timer"]) + "."
    out = [head]
    if st.get("timer") and d["timers"].get(st["timer"], {}).get("note"):
        out.append("   " + d["timers"][st["timer"]]["note"])
    if st.get("fn"):
        out.append("Code: " + st["fn"] + ".")
    notes = st.get("note", [])
    for n in ([notes] if isinstance(notes, str) else notes):
        out.append("   " + n)
    for mth in st.get("math", []):
        out.append("   Math: " + mth)
    for tp in st.get("todo", []):
        out.append("   [todo : elaborate on %s]" % tp)
    came = []
    for t in m["transitions"]:
        if t["to"] == sid and t["from"] != sid:
            f = "any waiting state" if t["from"] == "*" else t["from"]
            w = "%s on %s" % (f, event_text(t["on"]))
            if st.get("final") and t.get("reason"):
                w += ", reason " + t["reason"]
            came.append(w)
    if m["initial"] == sid:
        came.insert(0, "the start")
    if came:
        out.append("Entered from: " + "; ".join(came) + ".")
    nums = numbered(m, sid)
    if nums:
        out.append("What happens here:")
        for n, t in nums:
            out += item_text(d, m, sid, n, t)
    elif st.get("final"):
        out.append("A final state: this machine stops here.")
    return out


def overview_text(d, m, first):
    out = []
    if first:
        out.append(d["title"] + ". " + d["summary"])
        for tp in d.get("todo", []):
            out.append("   [todo : elaborate on %s]" % tp)
    out.append(m["title"] + ". " + m.get("note", ""))
    for tp in m.get("todo", []):
        out.append("   [todo : elaborate on %s]" % tp)
    out.append("States, in the order the pages show them:")
    for st in m["states"]:
        out.append("   %s: %s" % (st["id"], st.get("label", "")))
    out.append("Click a state on the map, or use Next, for its page.")
    return out


def tutorial(ms):
    """[(machine index, state id or '', view layout, text lines)], the overview of each machine then its states"""
    pages, seen = [], set()
    for i, (d, m, lay) in enumerate(ms):
        pages.append((i, "", mini(d, m), overview_text(d, m, d["id"] not in seen)))
        seen.add(d["id"])
        for st in m["states"]:
            pages.append((i, st["id"], focus(d, m, st), state_text(d, m, st)))
    for p in pages:
        for line in p[3]:
            if len(line) > MAX_LIT:
                raise SystemExit("mode_uml.py: a tutorial line is longer than %d characters: %s..." % (MAX_LIT, line[:60]))
    return pages


def fingerprint():
    """SHA-256 of what the header is generated from: each rules file as canonical JSON, then this script"""
    h = hashlib.sha256()
    for fn in sorted(glob.glob(os.path.join(HERE, "*.json"))):
        with open(fn, encoding="utf-8") as f:
            d = json.load(f)
        h.update(os.path.basename(fn).encode() + b"\0")
        h.update(json.dumps(d, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8") + b"\0")
    with open(os.path.abspath(__file__), "rb") as f:
        h.update(f.read())
    return h.hexdigest()


def fp_line(fp):
    return "/* inputs sha256 %s: the rules files as JSON and mode_uml.py, what --check compares */" % fp


def machines():
    out = []
    for fn in sorted(glob.glob(os.path.join(HERE, "*.json"))):
        with open(fn, encoding="utf-8") as f:
            d = json.load(f)
        for m in d.get("machines", []):
            out.append((d, m, layout(d, m)))
    return out


def header(ms, pages):
    o = ["/* GENERATED by modes/mode_uml.py from the rules files in modes, one JSON file a mode -- do not edit; python3 modes/mode_uml.py rewrites it. */",
         "/* Protocol state machine charts: states and edges in layout units, y down, laid out by Graphviz dot. */",
         fp_line(fingerprint()),
         "#ifndef NE0K_MODES_TAB_H", "#define NE0K_MODES_TAB_H", "",
         "/* kind: n state, f final state, i start dot, a any-state note; role: i initiator, r responder, b both */",
         "/* text: the name line, n_desc description lines, then the internal transitions, which keep the state */",
         "typedef struct { const char *id, *text, *tip; short x, y, w, h; char kind, role, n_desc; } mc_state;",
         "/* style: n plain, f to failed, d dashed, not reached in the c89 build; pts: np points from MC_PTS[p0] */",
         "typedef struct { int p0, np; short lx, ly; const char *text; char style, arrow; } mc_edge;",
         "typedef struct { const char *rules, *id, *title, *note; short w, h; int s0, ns, e0, ne; } mc_machine;", ""]
    S, E, P, M = [], [], [], []

    def put(lay):
        s0, e0 = len(S), len(E)
        for s in lay["states"]:
            S.append("    { %s, %s, %s, %d, %d, %d, %d, '%s', '%s', %d }," % (cstr(s["id"]), cstr("\n".join(s["lines"])), cstr(s["tip"]),
                     s["x"], s["y"], s["w"], s["h"], s["kind"], s["role"], s.get("split", [1, 0, 0])[1]))
        for e in lay["edges"]:
            p0 = len(P) // 2
            for x, y in e["pts"]:
                P.extend([x, y])
            E.append("    { %d, %d, %d, %d, %s, '%s', %d }," % (p0, len(e["pts"]), e["lx"], e["ly"], cstr("\n".join(e["label"])),
                     e["style"], 1 if e["arrow"] else 0))
        return s0, len(S) - s0, e0, len(E) - e0

    for d, m, lay in ms:
        M.append("    { %s, %s, %s, %s, %d, %d, %d, %d, %d, %d }," % ((cstr(d["id"]), cstr(m["id"]), cstr(m["title"]), cstr(m.get("note", "")),
                 lay["w"], lay["h"]) + put(lay)))
    V, T, G = [], [], []
    for i, sid, lay, text in pages:
        d, m, _ = ms[i]
        G.append("    { %d, %s, %d, %d, %d }," % (i, cstr(sid), len(V), len(T), len(text)))
        V.append("    { %s, %s, \"\", \"\", %d, %d, %d, %d, %d, %d }," % ((cstr(d["id"]), cstr(sid or m["id"]), lay["w"], lay["h"]) + put(lay)))
        T += ["    %s," % cstr(x) for x in text]
    o.append("static const mc_state MC_STATES[] = {")
    o += S
    o.append("};")
    o.append("static const mc_edge MC_EDGES[] = {")
    o += E
    o.append("};")
    o.append("static const short MC_PTS[] = {")
    for i in range(0, len(P), 16):
        o.append("    " + ", ".join(str(v) for v in P[i:i + 16]) + ",")
    o.append("};")
    o.append("static const mc_machine MC_MACHINES[] = {")
    o += M
    o.append("};")
    o.append("#define MC_NMACHINE %d" % len(M))
    o += ["", "/* Help > Tutorial: for each machine a map, its whole chart with names only, then a page a state.  A state's page",
          "   diagram is where it is entered from on the left, the state, and where it goes on the right, each arrow tagged",
          "   with the numbers of the page's text; what keeps the state is a loop over it.  view: the page's diagram in",
          "   MC_VIEWS; text: nt lines from MC_TEXT[t0], a line starting with three spaces is a note to the line before */",
          "typedef struct { int m; const char *state; int view, t0, nt; } mc_page;",
          "static const mc_machine MC_VIEWS[] = {"] + V + ["};", "static const char *const MC_TEXT[] = {"] + T + ["};",
          "static const mc_page MC_PAGES[] = {"] + G + ["};", "#define MC_NPAGE %d" % len(G)]
    o += ["", "#endif", ""]
    return "\n".join(o)


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def preview(d, m, lay):
    """the chart as the GUI draws it, from the header's numbers"""
    W, H = lay["w"] + 20, lay["h"] + 20
    col = {"i": "#dbe9ff", "r": "#ffe9d6", "b": "#f4f4ec"}
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Courier, monospace" font-size="10">' % (W, H),
         '<rect width="100%" height="100%" fill="#fff"/>', '<g transform="translate(10,10)">']
    for e in lay["edges"]:
        c = "#c03030" if e["style"] == "f" else "#999" if e["style"] == "d" else "#333"
        dash = ' stroke-dasharray="4,3"' if e["style"] == "d" else ""
        for (xa, ya), (xb, yb) in zip(e["pts"], e["pts"][1:]):   # segments, as the GUI strokes them
            o.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s"%s/>' % (xa, ya, xb, yb, c, dash))
        if e["arrow"] and len(e["pts"]) > 1:
            import math
            (x0, y0), (x1, y1) = e["pts"][-2], e["pts"][-1]
            a = math.atan2(y1 - y0, x1 - x0)
            o.append('<polygon fill="%s" points="%.1f,%.1f %.1f,%.1f %.1f,%.1f"/>' % (c, x1, y1, x1 - 8 * math.cos(a) + 3.5 * math.sin(a),
                     y1 - 8 * math.sin(a) - 3.5 * math.cos(a), x1 - 8 * math.cos(a) - 3.5 * math.sin(a), y1 - 8 * math.sin(a) + 3.5 * math.cos(a)))
        for i, line in enumerate(e["label"]):
            o.append('<text x="%d" y="%d" fill="%s">%s</text>' % (e["lx"], e["ly"] + (i + 1) * LH - 3, c, esc(line)))
    for s in lay["states"]:
        if s["kind"] == "i":
            o.append('<circle cx="%d" cy="%d" r="5" fill="#000"/>' % (s["x"], s["y"]))
            continue
        if s["kind"] == "a":
            o.append('<text x="%d" y="%d" text-anchor="middle" fill="#555">any waiting state</text>' % (s["x"], s["y"] + 4))
            continue
        fill = "#ffd6d6" if s["id"] == "failed" else "#d6f5d6" if s["id"] in ("done", "up") else col.get(s["role"], "#f4f4ec")
        o.append('<rect x="%d" y="%d" width="%d" height="%d" rx="8" fill="%s" stroke="#333"/>' % (s["x"], s["y"], s["w"], s["h"], fill))
        if s["kind"] == "f":
            o.append('<rect x="%d" y="%d" width="%d" height="%d" rx="6" fill="none" stroke="#333"/>' % (s["x"] + 3, s["y"] + 3, s["w"] - 6, s["h"] - 6))
        for i, line in enumerate(s["lines"]):
            inner = i >= s["split"][0] + s["split"][1]
            o.append('<text x="%d" y="%d" text-anchor="%s"%s>%s</text>' % (s["x"] + PAD + 2 if inner else s["x"] + s["w"] // 2,
                     s["y"] + PAD + 2 + (i + 1) * LH - 3, "start" if inner else "middle", ' font-weight="bold"' if i == 0 else "", esc(line)))
        na, nb, nc = s["split"]
        for k in ([1] if len(s["lines"]) > 1 else []) + ([na + nb] if nc else []):
            yy = s["y"] + PAD + 2 + k * LH + 1
            o.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="#999"/>' % (s["x"] + 4, yy, s["x"] + s["w"] - 4, yy))
    o.append("</g></svg>")
    return "\n".join(o) + "\n"


def tut_preview(d, m, pages):
    """a machine's tutorial pages one under another: each diagram as preview draws it, then its text"""
    W, y, o = 640, 0, []
    for _, sid, lay, text in pages:
        o.append('<text x="4" y="%d" font-weight="bold" fill="#036">%s</text>' % (y + 14, esc(m["title"] + ": " + (sid or "map"))))
        y += 20
        body = preview(d, m, lay).split("\n")[2:-2]          # inside its translate group, without the svg and backdrop
        o.append('<g transform="translate(0,%d)">' % y + "\n".join(body) + "</g></g>")
        y += lay["h"] + 24
        for line in text:
            for k, part in enumerate(wrap(line, 104)):
                o.append('<text x="%d" y="%d" fill="%s">%s</text>' % (4 if not line.startswith("   ") else 22, y + 11,
                         "#666" if line.startswith("   ") else "#000", esc(part)))
                y += LH
        y += 16
        o.append('<line x1="0" y1="%d" x2="%d" y2="%d" stroke="#bbb"/>' % (y - 8, W, y - 8))
    return ('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Courier, monospace" font-size="10">'
            '<rect width="100%%" height="100%%" fill="#fff"/>\n' % (W, y)) + "\n".join(o) + "\n</svg>\n"


def main(argv):
    if "--check" in argv:
        have = open(HEADER, encoding="utf-8").read().split("\n")[:3] if os.path.exists(HEADER) else []
        if fp_line(fingerprint()) not in have:
            print("modes_tab.h is out of date: a rules file or mode_uml.py changed since it was written; run python3 modes/mode_uml.py")
            return 1
        print("modes_tab.h: OK, written from the rules files and mode_uml.py as they are")
        return 0
    ms = machines()
    pages = tutorial(ms)
    text = header(ms, pages)
    if "--check-full" in argv:
        have = open(HEADER, encoding="utf-8").read() if os.path.exists(HEADER) else ""
        if have != text:
            print("modes_tab.h is out of date: run python3 modes/mode_uml.py")
            return 1
        print("modes_tab.h: OK, %d charts" % len(ms))
        return 0
    with open(HEADER, "w", encoding="utf-8") as f:
        f.write(text)
    print("wrote %s, %d charts" % (HEADER, len(ms)))
    out = os.path.join(HERE, "out")
    os.makedirs(out, exist_ok=True)
    for d, m, lay in ms:
        p = os.path.join(out, "%s.%s.uml.svg" % (d["id"], m["id"]))
        with open(p, "w", encoding="utf-8") as f:
            f.write(preview(d, m, lay))
    for i, (d, m, lay) in enumerate(ms):
        p = os.path.join(out, "%s.%s.tut.svg" % (d["id"], m["id"]))
        with open(p, "w", encoding="utf-8") as f:
            f.write(tut_preview(d, m, [x for x in pages if x[0] == i]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
