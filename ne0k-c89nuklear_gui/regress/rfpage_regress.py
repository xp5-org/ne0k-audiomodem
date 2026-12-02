"""RF / TX Rules page, c89 against Qt: the same txrules/rf_params.json read at run time, the same refusals, the same text.

    python3 regress/rfpage_regress.py <ne0k-nuklear binary> [work dir]        run from ne0k-c89nuklear_gui/

1. --rf-check against txrules_check.py: the shipped file, every hand-edit case of tests/test_txrules_file.py
   BadParams, and broken text; the problem lists must be equal line for line.  Python's JSON syntax messages change
   between Python versions, so for those only the "not JSON" part and the line are compared.
2. One headless node on a copy of the file, over the control port:
   - SET rf.KEY refuses a bad value with the message rfhint.check_values gives for it;
   - the combination checks, required fields, power and eirp with pout, come back from RF as Qt lists them;
   - the ;rf: text RF shows is rfhint.session_values' tx_rf for the same values;
   - a parameter added to the file shows in LIST rf, DESCRIBE and SET with no rebuild, and SAVE writes it;
   - a parameter dropped from the file keeps its saved value; a broken file makes RF, SET and INFO say why.
PASS = all of it holds."""
import importlib.util, json, os, shutil, socket, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(HERE)
GUI = os.path.join(REPO, "ne0k-pyqt6-gui")
sys.path.insert(0, os.path.join(HERE, "regress"))
sys.path.insert(0, GUI)
from c89node import Node  # noqa: E402

BIN = os.path.abspath(sys.argv[1])
D = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="rfpage_regress_")
os.makedirs(D, exist_ok=True)
SHIPPED = os.path.join(REPO, "txrules", "rf_params.json")
RULES = os.path.join(REPO, "txrules", "ism_rules.json")
fails = []


def check(ok, what, detail=""):
    print(("ok   " if ok else "FAIL ") + what + ("" if ok else f"\n       {detail}"))
    if not ok:
        fails.append(what)


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


tc = load("txrules_check", os.path.join(GUI, "modemgui", "engine", "txrules_check.py"))
tf = load("test_txrules_file", os.path.join(GUI, "tests", "test_txrules_file.py"))


def c_check(data, name):
    p = os.path.join(D, name)
    with open(p, "wb") as f:
        f.write(data)
    r = subprocess.run([BIN, "--rf-check", p], capture_output=True, text=True, timeout=30)
    out = [l for l in r.stdout.splitlines() if l]
    return r.returncode, out, p


def py_check(data, p):
    obj, errs = tc.check_bytes(data, p)
    return errs


def syntax_part(line):
    """'path: not JSON: msg at line L column C' -> ('not JSON', L): the message text is Python's own."""
    if "not JSON:" not in line:
        return line
    tail = line.split(" at line ")[-1].split(" column ")[0]
    return ("not JSON", tail)


# -- 1. the file checks -----------------------------------------------------------------------------------------
print("1. --rf-check against txrules_check.py")
rc, out, p = c_check(open(SHIPPED, "rb").read(), "shipped.json")
check(rc == 0 and out == [f"ok: {p}: {len(json.load(open(SHIPPED))['params'])} parameters"], "shipped rf_params.json passes", out)
r = subprocess.run([BIN, "--rf-check"], capture_output=True, text=True, timeout=30)
check(r.returncode == 2, "--rf-check with no file exits 2", r.returncode)

n_same = 0
for label, fn, want in tf.BadParams.CASES:
    data = json.dumps(tf.pmut(fn), indent=1).encode()
    rc, out, p = c_check(data, "case.json")
    py = py_check(data, p)
    ok = rc == 1 and out == py                  # with no params both check it as a rules file
    n_same += ok
    check(ok, f"BadParams {label}", f"\n       c89: {out}\n       py:  {py}")

good = json.dumps(tf.pgood(), indent=1)
TEXTS = [
    ("empty file", b""),
    ("only spaces", b"  \n "),
    ("truncated", good[:-5].encode()),
    ("trailing comma", good[:-2].encode() + b",}"),
    ("single quotes", b"{'groups': []}"),
    ("line comment", b'{"groups": ["G"] // x\n}'),
    ("extra data", good.encode() + b" {}"),
    ("raw control character in a string", good.replace('"clock"', '"clo\x01ck"').encode()),
    ("bad escape", good.replace('"clock"', '"clo\\qck"').encode()),
    ("NaN", good.replace('"lo": -100', '"lo": NaN').encode()),
    ("Infinity", good.replace('"hi": 100', '"hi": Infinity').encode()),
    ("-Infinity", good.replace('"lo": -100', '"lo": -Infinity').encode()),
    ("huge number", good.replace('"hi": 100', '"hi": 1e999').encode()),
    ("duplicate key", good.replace('"label": "PPM"', '"label": "PPM", "label": "X"').encode()),
    ("not UTF-8", good.replace('"clock"', '"cl\xffck"').encode("latin-1")),
    ("BOM", b"\xef\xbb\xbf" + good.encode()),
    ("U+2028 in help", good.replace('"clock"', '"clo\\u2028ck"').encode()),
    ("escaped non-ASCII key", good.replace('"key": "ppm"', '"key": "pp\\u00b5"').encode()),
    ("over 1 MB", good.replace('"t"', json.dumps("x" * (1 << 20))).encode()),
    ("top level a list", b"[]"),
]
for label, data in TEXTS:
    rc, out, p = c_check(data, "text.json")
    py = py_check(data, p)
    same = [syntax_part(l) for l in out if not l.startswith("ok: ")] == [syntax_part(l) for l in py]
    check(same and (rc == 0) == (not py), f"text: {label}", f"\n       c89: {out[:3]}\n       py:  {py[:3]}")

# -- 2. the control port ----------------------------------------------------------------------------------------
print("2. control port: SET / GET / LIST / DESCRIBE rf.KEY and RF on a headless node")
from modemgui.audio import AudioError, rfhint  # noqa: E402,F401

work = os.path.join(D, "node")
shutil.rmtree(work, ignore_errors=True)
os.makedirs(work)
PF = os.path.join(work, "rf_params.json")
shutil.copy(SHIPPED, PF)
os.environ[rfhint.PARAMS_ENV] = PF              # the Python side reads the same copy
stamp = [time.time() - 100]


def write_params(obj_or_text):
    with open(PF, "w") as f:
        f.write(obj_or_text if isinstance(obj_or_text, str) else json.dumps(obj_or_text, indent=1))
    stamp[0] += 5                                # a new whole-second mtime for the c89 reader, a new ns one for Python
    os.utime(PF, (stamp[0], stamp[0]))


write_params(json.load(open(SHIPPED)))
s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
n = Node(BIN, work, port, env_extra={"MODEMGUI_RF_PARAMS": PF, "MODEMGUI_TX_RULES": RULES})


def kv(lines):
    return dict(l.split("=", 1) for l in lines if "=" in l)


def rf_status():
    lines = n.ctl("RF")
    return kv(lines), [l.split("=", 1)[1] for l in lines if l.startswith("problem=")]


def clear():
    for l in n.ctl("LIST rf")[:-1]:
        k = l.split("=", 1)[0]
        n.ctl(f"SET {k} ")


def set_all(values):
    clear()
    for k, v in values.items():
        r = n.ctl(f"SET rf.{k} {v}")
        if not r[-1].startswith("OK"):
            return r[-1]
    return None


st, _ = rf_status()
check(st.get("params", "").startswith(PF) and st.get("rules") == RULES, "RF names both files", st)
keys = [l.split("=", 1)[0] for l in n.ctl("LIST rf")[:-1]]
check(keys == ["rf.describe"] + [f"rf.{d['key']}" for d in rfhint.params()], "LIST rf is the file's keys in order", keys)
d = kv(n.ctl("DESCRIBE rf.region"))
regions = list(json.load(open(RULES))["rulesets"])
check(d.get("choices") == "regions:" + "|".join(regions), "DESCRIBE rf.region offers the ism_rules.json regions", d.get("choices"))

# one value at a time: SET refuses what check_values refuses, with its text
ONE = [("f", "915Q"), ("eirp", "99"), ("margin", "2"), ("dev", "5,000"), ("mod", "xx"), ("af", "abc"), ("tail", "-1"),
       ("access", "a;b"), ("f", "915M"), ("dev", "5k"), ("mod", "fm"), ("region", "nowhere"), ("margin", "0.9"),
       ("occ", "12.5k"), ("atten", "1M")]
for k, v in ONE:
    clear()
    r = n.ctl(f"SET rf.{k} {v}")
    py = rfhint.check_values({k: v})
    if py:
        check(r[-1] == "ERR " + py[0], f"SET rf.{k} {v} refused as Qt", f"c89: {r[-1]}\n       py:  {py[0]}")
    else:
        check(r[-1].startswith("OK stored") and kv(n.ctl(f"GET rf.{k}")).get(f"rf.{k}") == v, f"SET rf.{k} {v} stored", r)
r = n.ctl("SET rf.hop maybe")
check(r[-1] == "ERR rf.hop=maybe, want 0 or 1", "a flag takes 0 or 1 on the control port", r[-1])
r = n.ctl("SET rf.nosuch 1")
check(r[-1].startswith("ERR unknown setting"), "an unknown rf key is refused", r[-1])

# combinations: what RF lists is check_values', and the text is session_values' tx_rf
COMBOS = [
    {"describe": "1", "eirp": "0"},
    {"describe": "1", "f": "915M"},
    {"describe": "1", "f": "915M", "eirp": "0", "pout": "7"},
    {"describe": "1", "f": "1.4M", "mod": "fm", "dev": "5k", "af": "3k", "pout": "-30", "region": "lab-coax"},
    {"describe": "1", "f": "2.4G", "mod": "iq", "eirp": "10", "region": "us-15.247", "hop": "1", "tail": "0.2"},
    {"describe": "0", "f": "915M", "region": "eu-srd", "margin": "0.9"},
]
for vals in COMBOS:
    bad = set_all(vals)
    st, probs = rf_status()
    py = rfhint.check_values(dict(vals, describe=vals["describe"] == "1"))
    check(bad is None and probs == py, f"RF problems for {vals}", f"c89: {bad or probs}\n       py:  {py}")
    if not py:
        sv = rfhint.session_values(dict(vals, describe=vals["describe"] == "1"))
        want = f";rf:{sv['tx_rf']}" if sv["tx_rf"] else "(not describing a TX device)"
        check(st.get("text") == want, f"RF text for {vals}", f"c89: {st.get('text')}\n       py:  {want}")

# a parameter added to the file: no rebuild
obj = json.load(open(SHIPPED))
obj["params"].append({"key": "ppm", "label": "Clock error (ppm)", "group": "Carrier", "kind": "number", "lo": -100,
                      "hi": 100, "help": "Exciter reference error"})
obj["params"].append({"key": "pa", "label": "Power amplifier", "group": "Power", "kind": "choice", "choices": ["none", "rfpa5"]})
write_params(obj)
keys = [l.split("=", 1)[0] for l in n.ctl("LIST rf")[:-1]]
check("rf.ppm" in keys and "rf.pa" in keys, "an added parameter shows in LIST rf", keys)
d = kv(n.ctl("DESCRIBE rf.ppm"))
check(d.get("lo") == "-100" and d.get("hi") == "100" and d.get("tip") == "Exciter reference error", "DESCRIBE rf.ppm reads the file", d)
r = n.ctl("SET rf.ppm 500")
py = rfhint.check_values({"ppm": "500"})
check(py and r[-1] == "ERR " + py[0], "SET rf.ppm 500 is out of range as in Qt", f"{r[-1]} / {py}")
vals = {"describe": "1", "f": "1.4M", "mod": "fm", "dev": "5k", "pout": "-30", "region": "lab-coax", "ppm": "4", "pa": "rfpa5"}
bad = set_all(vals)
st, probs = rf_status()
sv = rfhint.session_values(dict(vals, describe=True))
check(bad is None and not probs and st.get("text") == ";rf:" + sv["tx_rf"] and "ppm=4" in st["text"], "the added parameters reach the ;rf: text",
      f"{bad} {probs} {st.get('text')} / {sv['tx_rf']}")
r = n.ctl("SAVE")
cfg = open(os.path.join(work, "ne0k-nuklear.cfg")).read()
check(r[-1] == "OK saved" and "rf.ppm=4\n" in cfg and "rf.pa=rfpa5\n" in cfg and "rf.describe=1\n" in cfg, "SAVE writes the rf section", cfg[-300:])

# dropped from the file: the saved value stays
obj["params"] = [p for p in obj["params"] if p["key"] != "ppm"]
write_params(obj)
lst = n.ctl("LIST rf")
check(any(l.startswith("rf.ppm=4\t") and "not in the parameter file" in l for l in lst) and kv(n.ctl("GET rf.ppm")).get("rf.ppm") == "4",
      "a dropped parameter keeps its saved value", lst[-4:])
st, _ = rf_status()
check("ppm" not in st.get("text", "") and "pa=rfpa5" in st.get("text", ""), "a dropped parameter leaves the ;rf: text", st.get("text"))

# a broken file
write_params("{")
st, _ = rf_status()
check(st.get("params", "").startswith("refused") and "not JSON" in st["params"], "RF says why a broken file is refused", st.get("params"))
r = n.ctl("SET rf.f 1M")
check(r[-1].startswith("ERR") and "not JSON" in r[-1], "SET rf.KEY on a broken file says why", r[-1])
info = n.info()
check(info.get("rf", "").startswith("parameter file refused"), "INFO shows the refusal", info.get("rf"))
write_params(json.load(open(SHIPPED)))
st, _ = rf_status()
check(st.get("params", "").startswith(PF), "a fixed file is read again", st.get("params"))
n.stop()

# no env: the files beside the binary, as a release unpacks them, come before the source tree
beside = os.path.join(os.path.dirname(BIN), "rf_params.json")
if os.path.isfile(beside):
    env = {k: v for k, v in os.environ.items() if k not in (rfhint.PARAMS_ENV, "MODEMGUI_TX_RULES")}
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
    saved = dict(os.environ)
    os.environ.clear(); os.environ.update(env)
    n = Node(BIN, os.path.join(D, "node_beside"), port)
    os.environ.clear(); os.environ.update(saved)
    st, _ = rf_status()
    check(st.get("params", "").startswith(beside + " ") and st.get("rules") == os.path.join(os.path.dirname(BIN), "ism_rules.json"),
          "with no env the files beside the binary are read", st)
    n.stop()
else:
    print(f"skip: no rf_params.json beside {BIN}, the search order is not checked")

print(f"\n{len(fails)} failures" if fails else "\nRFPAGE REGRESS PASS")
sys.exit(1 if fails else 0)
