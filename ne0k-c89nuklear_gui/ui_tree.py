"""ui_tree.py: show the Settings dialog definition in ui/ as a tree: pages, groups, fields.

    python3 ui_tree.py            a window: a tree on top, the picked field's type, default, range and help below
    python3 ui_tree.py --text     the same tree printed in the terminal
    python3 ui_tree.py FILE       another uischema; its schema is settings.schema.json beside it

It reads ui/settings.uischema.json for the layout and ui/settings.schema.json for each field's details, and changes
neither.  Only the standard library is needed; the window needs tkinter."""
import json
import os
import re
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load(uischema_path: str):
    with open(uischema_path, encoding="utf-8") as f:
        ui = json.load(f)
    base = os.path.basename(uischema_path).replace(".uischema.json", "")
    schema_path = os.path.join(os.path.dirname(uischema_path), base + ".schema.json")
    props = {}
    if os.path.exists(schema_path):
        with open(schema_path, encoding="utf-8") as f:
            for sec, obj in json.load(f).get("properties", {}).items():
                if "properties" in obj:
                    for field, p in obj["properties"].items():
                        props[sec + "." + field] = p
                else:
                    props[sec] = obj
    return ui, props


def key_of(scope: str) -> str:
    m = re.fullmatch(r"#/properties/([A-Za-z0-9_]+)/properties/([A-Za-z0-9_]+)", scope or "")
    if m:
        return m.group(1) + "." + m.group(2)
    if (scope or "").startswith("#/properties/"):
        return scope[len("#/properties/"):].replace("~1", "/").replace("~0", "~")
    return str(scope)


def node_text(el: dict) -> str:
    t = el.get("type")
    if t == "Control":
        o = el.get("options") or {}
        return (el.get("label") or key_of(el.get("scope"))) + ("   [no c89 widget yet]" if o.get("c89") is False else "") + \
            ("   [when %s]" % o["when"] if o.get("when") else "")
    o = el.get("options") or {}
    label = el.get("label") or el.get("text") or ""
    if o.get("region"):
        label = "%s  %s, %s" % (t, o["region"], o.get("where", ""))
    elif t in ("Group", "Category") and o.get("name"):
        label = "%s  %s" % (label, o["name"])
    elif t == "Categorization" and not label:
        label = "Categorization  tabs"
    elif not label:
        label = t
    drawn = o.get("drawnBy")
    return label + ("   [drawn by %s]" % drawn if drawn else "") + ("   [no c89 widget yet]" if o.get("c89") is False else "")


def summary(p: dict) -> str:
    if not p:
        return "not in the schema"
    s = p.get("type", "")
    if "enum" in p:
        s += " " + "|".join(str(v) for v in p["enum"])
    if "minimum" in p or "maximum" in p:
        s += " %s..%s" % (p.get("minimum", ""), p.get("maximum", ""))
    if "default" in p:
        s += "  =%s" % json.dumps(p["default"])
    return s


def print_tree(ui: dict, props: dict) -> None:
    def walk(el, prefix):
        kids = el.get("elements", [])
        for i, sub in enumerate(kids):
            last = i == len(kids) - 1
            line = prefix + ("└── " if last else "├── ") + node_text(sub)
            if sub.get("type") == "Control" and "/properties/" in sub.get("scope", "")[2:]:
                k = key_of(sub.get("scope"))
                line = "%-62s %-30s %s" % (line, k, summary(props.get(k)))
            elif sub.get("type") == "Control":
                k = key_of(sub.get("scope"))
                if k != node_text(sub).split("   [")[0]:
                    line = "%-62s %s" % (line, k)
            print(line)
            walk(sub, prefix + ("    " if last else "│   "))
    print(node_text(ui) if (ui.get("options") or {}).get("window") else "Settings")
    walk(ui, "")


def window(ui: dict, props: dict, title: str) -> None:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("Settings layout: " + title)
    root.geometry("1100x760")
    pane = ttk.PanedWindow(root, orient="vertical")
    pane.pack(fill="both", expand=True)

    top = ttk.Frame(pane)
    tree = ttk.Treeview(top, columns=("key", "type", "default"), selectmode="browse")
    tree.heading("#0", text="Page / group / field")
    tree.heading("key", text="Key")
    tree.heading("type", text="Type")
    tree.heading("default", text="Default")
    tree.column("#0", width=430)
    tree.column("key", width=260)
    tree.column("type", width=90)
    tree.column("default", width=120)
    sb = ttk.Scrollbar(top, orient="vertical", command=tree.yview)
    tree.configure(yscrollcommand=sb.set)
    tree.pack(side="left", fill="both", expand=True)
    sb.pack(side="right", fill="y")
    pane.add(top, weight=4)

    detail = tk.Text(pane, height=9, wrap="word")
    pane.add(detail, weight=1)

    keys = {}

    def add(parent, el):
        for sub in el.get("elements", []):
            if sub.get("type") == "Control":
                k = key_of(sub.get("scope"))
                p = props.get(k, {})
                iid = tree.insert(parent, "end", text=node_text(sub),
                                  values=(k, p.get("type", "?"), json.dumps(p["default"]) if "default" in p else ""))
                keys[iid] = k
            else:
                iid = tree.insert(parent, "end", text=node_text(sub), open=False)
            add(iid, sub)

    add("", ui)

    def show(_event=None):
        sel = tree.selection()
        detail.delete("1.0", "end")
        if not sel:
            return
        k = keys.get(sel[0])
        if not k:
            n = len(tree.get_children(sel[0]))
            detail.insert("end", "%s\n%d entries" % (tree.item(sel[0], "text"), n))
            return
        p = props.get(k, {})
        detail.insert("end", "%s   %s\n%s\n\n%s" % (k, tree.item(sel[0], "text"), summary(p), p.get("description", "")))

    def expand(state: bool):
        def rec(iid):
            tree.item(iid, open=state)
            for c in tree.get_children(iid):
                rec(c)
        for c in tree.get_children(""):
            rec(c)

    bar = ttk.Frame(root)
    ttk.Button(bar, text="Expand all", command=lambda: expand(True)).pack(side="left")
    ttk.Button(bar, text="Collapse all", command=lambda: expand(False)).pack(side="left")
    bar.pack(fill="x", before=pane)
    tree.bind("<<TreeviewSelect>>", show)
    root.mainloop()


def main(argv: list) -> int:
    files = [a for a in argv if not a.startswith("--")]
    path = files[0] if files else os.path.join(HERE, "ui", "settings.uischema.json")
    ui, props = load(path)
    if "--text" in argv:
        print_tree(ui, props)
        return 0
    try:
        window(ui, props, os.path.basename(path))
    except Exception as e:  # no display, or no tkinter
        sys.stderr.write("no window: %s; printing the tree instead\n" % e)
        print_tree(ui, props)
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    sys.exit(main(sys.argv[1:]))
