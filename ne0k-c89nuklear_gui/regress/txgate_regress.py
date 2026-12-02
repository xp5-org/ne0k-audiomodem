"""ISM TX rules, c89 against Qt: the rules file checks, the plan, the TX gate, and the gate on a running node.

    python3 regress/txgate_regress.py <ne0k-nuklear binary> [work dir] [--seed N] [--scripts N]   run from ne0k-c89nuklear_gui/

1. --rf-check against txrules_check.py on the shipped ism_rules.json and on every BadText and BadStructure case of
   tests/test_txrules_file.py: the problem lists must be equal line for line.
2. Plans: a grid of stations over every shipped sub-band, its edges and outside it, every access name, EIRP known
   and unknown, hopping, agility and channel sense on and off, and channel sets: hop counts, spacing, agile sets and
   malformed channel texts.  txg_plan_make against txrules.plan: the same
   describe() line or the same RulesError text.
3. Gates: random scripts of request / begin / on_air / extend / end / next / hold / rxch / status, with channel sense
   fed for the LBT alternatives, hopping and agile channel sets where the rules need them, run through txrules.TxGate
   on a fake clock and through --txgate-script.  Every reply line must
   be the same, event lines included.
4. A headless node on loop: with an ;rf: suffix and a small rules file: the plan line, TX wait on the duty window,
   TX refuse on an over-long frame, which is never queued nor counted as sent, the INFO tx_rules line, and AUDIO
   OPEN refused for a channel outside the rules.
PASS = all of it holds."""
import importlib.util, json, os, random, re, shutil, socket, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(HERE)
GUI = os.path.join(REPO, "ne0k-pyqt6-gui")
sys.path.insert(0, os.path.join(HERE, "regress"))
sys.path.insert(0, GUI)
from c89node import Node  # noqa: E402

args = sys.argv[1:]
SEED = int(args[args.index("--seed") + 1]) if "--seed" in args else 1
NSCRIPTS = int(args[args.index("--scripts") + 1]) if "--scripts" in args else 300
pos = [a for i, a in enumerate(args) if not a.startswith("--") and (i == 0 or args[i - 1] not in ("--seed", "--scripts"))]
BIN = os.path.abspath(pos[0])
D = os.path.abspath(pos[1]) if len(pos) > 1 else tempfile.mkdtemp(prefix="txgate_regress_")
os.makedirs(D, exist_ok=True)
RULES = os.path.join(REPO, "txrules", "ism_rules.json")
os.environ["MODEMGUI_TX_RULES"] = RULES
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
from modemgui.engine import txrules  # noqa: E402


def c_check(data, name="case.json"):
    p = os.path.join(D, name)
    with open(p, "wb") as f:
        f.write(data)
    r = subprocess.run([BIN, "--rf-check", p], capture_output=True, text=True, timeout=30)
    return r.returncode, [l for l in r.stdout.splitlines() if l and not l.startswith("ok: ")], p


def syntax_part(line):
    """'path: not JSON: msg at line L column C' -> ('not JSON', L): the message wording is Python's own."""
    if "not JSON:" not in line:
        return line
    return ("not JSON", line.split(" at line ")[-1].split(" column ")[0])


# -- 1. the rules file checks -----------------------------------------------------------------------------------
print("1. --rf-check on rules files against txrules_check.py")
r = subprocess.run([BIN, "--rf-check", RULES], capture_output=True, text=True, timeout=30)
nsets = len(json.load(open(RULES))["rulesets"])
check(r.returncode == 0 and r.stdout.strip() == f"ok: {RULES}: {nsets} rulesets", "shipped ism_rules.json passes", r.stdout)
for label, text, want in tf.BadText.CASES:
    data = text.encode() if isinstance(text, str) else text
    rc, out, p = c_check(data)
    _, py = tc.check_bytes(data, p)
    check(rc == 1 and [syntax_part(l) for l in out] == [syntax_part(l) for l in py], f"BadText {label}",
          f"\n       c89: {out}\n       py:  {py}")
for label, fn, want in tf.BadStructure.CASES:
    data = json.dumps(tf.mut(fn), indent=1).encode()
    rc, out, p = c_check(data)
    _, py = tc.check_bytes(data, p)
    check(rc == 1 and out == py, f"BadStructure {label}", f"\n       c89: {out}\n       py:  {py}")


# -- 2. plans ---------------------------------------------------------------------------------------------------
def c_script(lines):
    r = subprocess.run([BIN, "--txgate-script"], input="\n".join(lines) + "\n", capture_output=True, text=True, timeout=120)
    return r.stdout.splitlines()


class FakeRng:
    v = 0.0

    def uniform(self, a, b):
        return self.v


def py_script(lines):
    """The --txgate-script commands on txrules.py; the same reply lines."""
    out, st = [], {"t": 0.0, "plan": None, "gate": None}
    rng = FakeRng()
    clock = lambda: st["t"]  # noqa: E731
    sets = None
    for line in lines:
        a = line.split()
        if not a or a[0].startswith("#"):
            continue
        c, a = a[0], a[1:]
        g = st["gate"]
        if c == "rules":
            try:
                sets = txrules.rulesets()
                out.append(f"rules ok {len(sets)}")
            except txrules.RulesError as e:
                out.append(f"rules error {e}")
        elif c == "plan":                       # plan region centre bw eirp hop afa sense access [channels dwell seed]
            try:
                chans = txrules.parse_channels(a[8]) if len(a) > 8 and a[8] != "-" else ()
                s = txrules.Station(float(a[1]), float(a[2]), None if a[3] == "none" else float(a[3]), a[4] == "1",
                                    a[5] == "1", a[6] == "1", channels=chans,
                                    hop_dwell_s=float(a[9]) if len(a) > 9 else 0.0, hop_seed=int(a[10]) if len(a) > 10 else 1)
                st["plan"] = txrules.plan(a[0], s, None if a[7] == "-" else a[7])
                out.append("plan " + st["plan"].describe())
            except txrules.RulesError as e:
                st["plan"] = None
                out.append(f"error {e}")
        elif c == "gate" and st["plan"] is not None:
            sense = None if a[2] == "none" else txrules.ChannelSense(float(a[2]), clock)
            try:
                st["gate"] = txrules.TxGate(st["plan"], clock, sense, float(a[0]), rng,
                                            lambda k, m: out.append(f"event {k} {m}"), float(a[1]))
                out.append("gate ok")
            except ValueError as e:
                st["gate"] = None
                out.append(f"error {e}")
        elif c == "t":
            st["t"] = float(a[0])
        elif g is None:
            out.append("error no gate")
        elif c == "listen":
            rng.v = float(a[0])
        elif c == "request":
            d = g.request(float(a[0]), st["t"])
            out.append(("go" if d.channel_hz is None else f"go ch {d.channel_hz:.1f}") if d.action == "go"
                       else f"wait {d.wait_s:.6f} {d.reason}" if d.action == "wait" else f"refuse {d.reason}")
        elif c == "hold":
            w = g.hold_s(float(a[0]), st["t"])
            out.append("none" if w is None else f"{w:.6f}")
        elif c == "rxch":
            hz = g.rx_channel_hz(st["t"])
            out.append("none" if hz is None else f"{hz:.1f}")
        elif c == "begin":
            g.begin(st["t"])
        elif c == "onair":
            g.on_air(float(a[0]), float(a[1]))
        elif c == "end":
            g.end_burst()
        elif c == "extend":
            out.append("1" if g.extend(float(a[0]), st["t"]) else "0")
        elif c == "next":
            w = g.next_allowed(float(a[0]), st["t"])
            out.append("none" if w is None else f"{w:.6f}")
        elif c == "status":
            out.append(g.status(st["t"]))
        elif c == "inburst":
            out.append("1" if g.in_burst else "0")
        elif c == "feed":
            if g.sense is not None:
                g.sense.feed(float(a[0]), float(a[1]), a[2] == "1", st["t"])
        elif c == "clear":
            if g.sense is None:
                out.append("error no sense")
            else:
                ok, why = g.sense.clear_for(float(a[0]), float(a[1]), st["t"])
                out.append(f"{1 if ok else 0} {why}")
        else:
            out.append(f"error bad command {line}")
    return out


def compare(lines, what):
    c, p = c_script(lines), py_script(lines)
    if c == p:
        return True
    for k, (x, y) in enumerate(zip(c, p)):
        if x != y:
            check(False, what, f"line {k}: script {lines[:4]}...\n       c89: {x}\n       py:  {y}")
            return False
    check(False, what, f"{len(c)} lines against {len(p)}\n       c89 tail: {c[-3:]}\n       py tail:  {p[-3:]}")
    return False


print("2. plans against txrules.plan")
rules = json.load(open(RULES))["rulesets"]
plan_lines = ["rules"]
for rid, rs in list(rules.items()) + [("nowhere", {"sub_bands": []})]:
    subs = rs["sub_bands"] or [{"lo_hz": 433.05e6, "hi_hz": 434.79e6, "access": []}]
    modes = sorted({a["mode"] for s in subs for a in s.get("access", [{"mode": "free"}])}) + ["-", "bogus"]
    for s in subs:
        lo, hi = s["lo_hz"], s["hi_hz"]
        for centre in ((lo + hi) / 2, lo + 1e3, hi - 1e3, lo - 1e6, hi + 1e6):
            for bw in (1e3, 200e3, 600e3, 5e6):
                for eirp in ("none", "-30", "0", "14", "20", "40"):
                    for hop, afa, sense in ((0, 0, 0), (1, 0, 0), (0, 1, 1), (1, 1, 1), (0, 0, 1)):
                        for m in modes:
                            plan_lines.append(f"plan {rid} {centre!r} {bw!r} {eirp} {hop} {afa} {sense} {m}")
# channel sets: hop counts and spacing, wide and narrow FHSS, agile sets, bad texts
CHSETS = ["902200000.0:500000.0:50", "902200000.0:500000.0:40", "902200000.0:20000.0:60", "902500000.0:1000000.0:25",
          "925M:500k:50", "868.1M/868.3M/868.5M", "868.3M", "868.95M/869.05M", "869.45M/869.55M", "915M:1M:2/920M",
          "868Q", "1M:2M", "1M:1k:0", "868.1M/868.1M", ".5G:1M:3", "5.:1k:2", "1e9:1e5:3"]
for rid, centre in (("us-15.247-fhss", 915e6), ("eu-srd", 868.3e6), ("eu-srd", 869.5e6), ("us-15.249", 915e6),
                    ("none", 1e9), ("lab-coax", 1e9)):
    for chs in CHSETS:
        for bw in (25e3, 100e3, 200e3, 300e3, 600e3):
            for hop, afa, sense in ((1, 0, 0), (0, 1, 1), (1, 1, 1), (0, 0, 0)):
                for dwell, seed in (("0.4", "1"), ("0", "7")):
                    for m in ("-", "lbt", "dwell"):
                        plan_lines.append(f"plan {rid} {centre!r} {bw!r} 20 {hop} {afa} {sense} {m} {chs} {dwell} {seed}")
c, p = c_script(plan_lines), py_script(plan_lines)
bad = [(l, x, y) for l, x, y in zip(plan_lines[1:], c[1:], p[1:]) if x != y]
check(len(c) == len(p) == len(plan_lines) and not bad, f"{len(plan_lines) - 1} plans give the same line",
      f"{len(bad)} differ; first: {bad[:1]}" if bad else f"{len(c)} / {len(p)} lines")
check(sum(1 for x in p if x.startswith("plan ")) > 200 and sum(1 for x in p if x.startswith("error ")) > 200,
      "the grid has both plans and refusals", f"{sum(1 for x in p if x.startswith('plan '))} plans")

# -- 3. gate scripts --------------------------------------------------------------------------------------------
print(f"3. gate scripts against txrules.TxGate: {NSCRIPTS} random scripts, seed {SEED}")
rnd = random.Random(SEED)
plans = []
for rid, rs in rules.items():
    for s in rs["sub_bands"] or [{"lo_hz": 1e8, "hi_hz": 2e8}]:
        for a in s.get("access", [{"mode": "free"}]):
            lbt = "lbt" in a
            hop = 1 if s.get("requires_hopping") else 0
            bw = max(s.get("min_bw_hz", 0), 100e3)
            lo = s["lo_hz"] + bw
            if hop:                                     # a set that meets the sub-band's hop object
                need = int(s.get("hop", {}).get("min_channels", 1))
                step = max(s.get("hop", {}).get("min_spacing_hz", 0), s.get("hop", {}).get("spacing_bw_frac", 0) * bw, bw) * 1.5
                extra = f" {lo!r}:{step!r}:{need} 0.4 {len(plans) + 1}"
            elif a.get("requires_afa"):
                extra = f" {lo!r}/{lo + 2 * bw!r}/{lo + 4 * bw!r} 0 1"
            else:
                extra = ""
            plans.append((rid, (s["lo_hz"] + s["hi_hz"]) / 2, bw, "-40", hop, 1, 1 if lbt else 0, a["mode"], lbt, extra))


def script(rnd):
    rid, centre, bw, eirp, hop, afa, sense, mode, lbt, extra = rnd.choice(plans)
    margin = rnd.choice(["0.95", "1", "0.5", "0.8"])
    tail = rnd.choice(["0", "0", "0.05", "0.3"])
    fs = rnd.choice(["-20", "10"]) if lbt or rnd.random() < 0.2 else "none"
    L = ["rules", f"plan {rid} {centre!r} {bw!r} {eirp} {hop} {afa} {sense} {mode}{extra}", f"gate {margin} {tail} {fs}"]
    t = rnd.uniform(0, 100)
    for _ in range(rnd.randint(5, 60)):
        L.append(f"t {t!r}")
        if fs != "none":                          # a quiet or busy channel, now and then own TX
            for _ in range(rnd.randint(0, 3)):
                L.append(f"feed {rnd.choice(['0.02', '0.0002', '0.005'])} {rnd.choice(['-120', '-60', '-100', '-75'])} {1 if rnd.random() < 0.1 else 0}")
            if rnd.random() < 0.2:
                L.append(f"clear {rnd.choice(['0.00016', '0.005', '0.02'])} {rnd.choice(['-90', '-80', '-70'])}")
        dur = rnd.choice([0.001, 0.005, 0.01, 0.05, 0.2, 0.4, 0.9, 1.0, 1.43, 3.0, 5.0, 40.0])
        op = rnd.random()
        if op < 0.6:
            L.append(f"listen {rnd.choice(['0', '0.001', '0.004'])}")
            L.append(f"request {dur!r}")
            L.append("inburst")
            # the pipe's move after a go: begin, on_air in blocks, maybe extend, end; the reply decides nothing here,
            # the same commands run on both sides whatever they answered
            if rnd.random() < 0.7:
                L.append("begin")
                t2 = t
                for _ in range(rnd.randint(1, 4)):
                    blk = rnd.choice([0.02, 0.1, dur])
                    L.append(f"onair {t2!r} {blk!r}")
                    t2 += blk
                    L.append(f"t {t2!r}")
                    if rnd.random() < 0.4:
                        L.append(f"extend {(t2 - t + rnd.choice([0.02, 0.5, 2.0]))!r}")
                if rnd.random() < 0.8:
                    L.append("end")
                t = t2
        elif op < 0.7:
            L.append(f"next {dur!r}")
        elif op < 0.75:
            L.append(rnd.choice([f"hold {dur!r}", "rxch"]))
        elif op < 0.85:
            L.append("status")
        else:
            L.append("end")
        t += rnd.choice([0.0, 0.001, 0.05, 0.1, 0.5, 2.0, 30.0, 400.0, 3600.0])
    L.append(f"t {t!r}")
    L.append("status")
    return L


nsame = 0
for k in range(NSCRIPTS):
    L = script(rnd)
    nsame += compare(L, f"gate script {k}")
check(nsame == NSCRIPTS, f"{nsame} of {NSCRIPTS} gate scripts give the same lines")

# hand cases, the scenarios of tests/test_txrules.py, so a failure reads as a rule and not as noise
HAND = {
    "eu duty: a burst, then the window holds": ["rules", "plan eu-srd 868300000.0 100000.0 10 0 0 0 duty", "gate 0.95 0 none",
        "t 0", "request 30", "begin", "onair 0 30", "t 30", "end", "t 31", "request 10", "next 10", "status"],
    "max burst refused": ["rules", "plan jp-arib 922000000.0 200000.0 10 0 0 1 lbt", "gate 0.95 0 -20", "t 0", "request 5", "status"],
    "lbt busy then clear": ["rules", "plan jp-arib 922000000.0 200000.0 10 0 0 1 lbt", "gate 0.95 0 -20",
        "t 1", "feed 0.02 -50 0", "listen 0", "request 1", "t 1.1", "feed 0.1 -120 0", "listen 0", "request 1", "status"],
    "off-time after a burst": ["rules", "plan eu-srd 2440000000.0 1000000.0 10 0 1 1 lbt", "gate 0.95 0 -30",
        "t 5", "feed 0.02 -120 0", "request 0.005", "begin", "onair 5 0.005", "t 5.005", "end", "t 5.0051", "request 0.005"],
    "fhss dwell": ["rules", "plan us-15.247-fhss 915000000.0 100000.0 10 1 0 0 - 902200000.0:500000.0:50 0.4 1", "gate 1 0 none",
        "t 0", "request 0.3", "begin", "onair 0 0.3", "t 0.3", "extend 0.5", "end", "t 0.4", "request 0.3", "next 0.3", "status"],
    "hop slot wait and channel": ["rules", "plan us-15.247-fhss 915000000.0 200000.0 30 1 0 0 - 902.2M:500k:50 0.4 7",
        "gate 0.95 0 none", "t 1000.2", "request 0.3", "hold 0.3", "t 1000.4", "rxch", "request 0.3", "begin", "onair 1000.4 0.3",
        "extend 0.45", "end", "hold 0.39", "status"],
    "hop needs a set": ["rules", "plan us-15.247-fhss 915000000.0 200000.0 30 1 0 0 - - 0.4 1",
        "plan us-15.247-fhss 915000000.0 200000.0 30 1 0 0 - 902.2M:500k:40 0.4 1",
        "plan us-15.247-fhss 915000000.0 200000.0 30 1 0 0 - 902.2M:20k:60 0.4 1",
        "plan us-15.247-fhss 915000000.0 300000.0 33 1 0 0 - 902.5M:1M:25 0.4 1"],
    "afa moves off a busy channel": ["rules", "plan eu-srd 868100000.0 100000.0 10 0 1 1 lbt 868.1M/868.3M/868.5M 0 1",
        "gate 0.95 0 0", "t 5", "feed 0.1 -60 0", "listen 0", "request 0.5", "rxch", "t 5.01", "feed 0.01 -100 0", "listen 0",
        "request 0.5", "status"],
    "tail counts as on air": ["rules", "plan eu-srd 868300000.0 100000.0 10 0 0 0 duty", "gate 0.95 2 none",
        "t 0", "request 30", "begin", "onair 0 30", "end", "t 33", "status", "request 4"],
    "unknown region": ["rules", "plan xx 1 1 1 0 0 0 -", "gate 1 0 none", "request 1"],
    "bad margin": ["rules", "plan lab-coax 1000000.0 1000.0 -30 0 0 0 -", "gate 1.5 0 none"],
}
for what, L in HAND.items():
    compare(L, f"hand: {what}") and check(True, f"hand: {what}")

# -- 4. a node ---------------------------------------------------------------------------------------------------
print("4. headless node: the gate on a loop: sink")
work = os.path.join(D, "node")
shutil.rmtree(work, ignore_errors=True)
os.makedirs(work)
small = {"about": "txgate_regress", "rulesets": {"t-duty": {"name": "test duty", "verify": False, "sub_bands": [
    {"id": "b", "lo_hz": 433.05e6, "hi_hz": 434.79e6, "max_eirp_dbm": 10.0, "src": "test",
     "access": [{"mode": "duty", "duty_max": 0.2, "duty_window_s": 60.0, "max_burst_s": 10.0, "min_off_s": 0.5}]}]}}}
RF = os.path.join(work, "rules.json")
json.dump(small, open(RF, "w"), indent=1)
s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
n = Node(BIN, work, port, env_extra={"MODEMGUI_TX_RULES": RF, "MODEMGUI_RF_PARAMS": os.path.join(REPO, "txrules", "rf_params.json")})
os.environ["MODEMGUI_TX_RULES"] = RF
want_plan = txrules.plan("t-duty", txrules.Station(434e6, 2 * (5e3 + 3e3), 0.0)).describe()
n.ctl("SET general.modem css")                  # CSS sends TEXT at once; OFDM would handshake first
m = n.mark()
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=434M,mod=fm,dev=5k,af=3k,eirp=0,region=t-duty")
check(r[-1].startswith("OK"), "AUDIO OPEN with an ;rf: suffix", r)
hit = n.wait_log(r"txrules: TX rules", 5, m)
check(hit is not None and hit[1] == "txrules: " + want_plan, "the plan line is Qt's describe()", f"{hit} / {want_plan}")
info = n.info()
check(info.get("tx_rules", "").startswith(want_plan), "INFO tx_rules starts with the plan", info.get("tx_rules"))
n.ctl("POWER ON")
m = n.mark()
n.ctl("TEXT hi 0")                                # about 6.8 s of CSS: fits the 11.4 s the window allows
sent = n.wait_log(r"TX CSS packet: .* ([\d.]+) s on air", 20, m)
time.sleep(float(re.search(r"([\d.]+) s on air", sent[1]).group(1)) + 1.5 if sent else 8)
n.ctl("TEXT hi 1")                                # a second one does not fit until the first ages out
hold = n.wait_log(r"txrules: TX wait: ", 20, m)
check(hold is not None and hold[1] == "txrules: TX wait: duty 20 %/60 s used up [t-duty/b]", "the second frame waits on the duty window", hold)
info = n.info()
check(re.search(r"duty 20 %/60 s: [67]\.\d\d of 11\.40 s used; .*wait: duty 20 %/60 s used up$", info.get("tx_rules", "")) is not None,
      "INFO tx_rules shows the window use and the hold", info.get("tx_rules"))
n.ctl("AUDIO CLOSE")
small["rulesets"]["t-duty"]["sub_bands"][0]["access"][0]["max_burst_s"] = 0.2
json.dump(small, open(RF, "w"), indent=1)
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=434M,mod=fm,dev=5k,af=3k,eirp=0,region=t-duty")
n.ctl("POWER ON")
m = n.mark()
tx0 = n.info().get("link.tx")
n.ctl("TEXT hi 2")
ref = n.wait_log(r"txrules: TX refuse: ", 30, m)
check(ref is not None and re.match(r"txrules: TX refuse: burst \d+\.\d{3} s over the 0\.2 s limit \[t-duty/b\]$", ref[1]),
      "an over-long frame is refused with Qt's text", ref)
check(int(n.info().get("tx_refused", "0")) >= 1, "INFO counts the refusal", n.info().get("tx_refused"))
check(tx0 is not None and n.info().get("link.tx") == tx0, "the refused frame is never queued nor counted as sent",
      f"link.tx {tx0} -> {n.info().get('link.tx')}")
n.ctl("AUDIO CLOSE")
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=100M,mod=fm,dev=5k,af=3k,eirp=0,region=t-duty")
try:
    txrules.plan("t-duty", txrules.Station(100e6, 16e3, 0.0))
    want = ""
except txrules.RulesError as e:
    want = str(e)
check(r[-1].startswith("ERR") and r[-1].endswith("TX refused: " + want), "a channel outside the rules does not open",
      f"{r[-1]} / {want}")
m0 = n.mark()
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=434M,mod=fm,dev=5k,af=3k,eirp=0")
note = n.wait_log(r"txrules: no TX region", 5, m0)
check(r[-1].startswith("OK") and n.info().get("tx_rules", "x") == "" and note is not None and "t-duty" in note[1],
      "no region: the TX opens with no region's limits, and the log suggests the regions", f"{r[-1]} / {note}")
n.ctl("AUDIO CLOSE")
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=434M,mod=xx,region=t-duty")
check(r[-1].startswith("ERR") and "mod='xx', want one of" in r[-1], "a bad suffix never opens the device", r[-1])
r = n.ctl("AUDIO OPEN loop: loop:")
info = n.info()
check(r[-1].startswith("OK") and info.get("tx_rules", "x") == "", "no description: no gate", info.get("tx_rules"))
n.ctl("AUDIO CLOSE")

# the RF / TX Rules page describes the sink when no suffix does
for k, v in (("describe", "1"), ("f", "434M"), ("mod", "fm"), ("dev", "5k"), ("af", "3k"), ("pout", "0"), ("region", "t-duty")):
    n.ctl(f"SET rf.{k} {v}")
m = n.mark()
r = n.ctl("AUDIO OPEN loop: loop:")
hit = n.wait_log(r"txrules: TX rules", 5, m)
check(r[-1].startswith("OK") and hit is not None and hit[1].startswith("txrules: TX rules t-duty/b"), "the RF page's description gates a plain sink", hit)
n.ctl("AUDIO CLOSE")
n.ctl("SET rf.describe 0")

# listen-before-talk on the RX the node hears: a quiet loop reads clear, a loud one busy
small["rulesets"]["t-lbt"] = {"name": "test lbt", "verify": False, "sub_bands": [
    {"id": "b", "lo_hz": 433.05e6, "hi_hz": 434.79e6, "max_eirp_dbm": 10.0, "src": "test",
     "access": [{"mode": "lbt", "max_burst_s": 10.0, "lbt": {"threshold_dbm": -80.0, "listen_s": 0.005}}]}]}
json.dump(small, open(RF, "w"), indent=1)
r = n.ctl("AUDIO OPEN loop: loop:;rf:f=434M,mod=fm,dev=5k,af=3k,eirp=0,fs_dbm=0,region=t-lbt")
n.ctl("POWER ON")
m = n.mark()
n.ctl("TEXT hi 3")
sent = n.wait_log(r"TX CSS packet", 20, m)
time.sleep(2)
check(sent is not None and n.wait_log(r"txrules: TX wait", 0.1, m) is None and "TX rules t-lbt/b" in n.info().get("tx_rules", ""),
      "LBT on a quiet channel sends", n.info().get("tx_rules"))
n.ctl("AUDIO CLOSE")
r = n.ctl("AUDIO OPEN loop:-10 loop:-10;rf:f=434M,mod=fm,dev=5k,af=3k,eirp=0,fs_dbm=0,region=t-lbt")
n.ctl("POWER ON")
time.sleep(1)
m = n.mark()
n.ctl("TEXT hi 4")
busy = n.wait_log(r"txrules: TX wait: LBT: ", 20, m)
check(busy is not None and re.match(r"txrules: TX wait: LBT: channel busy: -\d+\.\d dBm over -80\.0 \[t-lbt/b\]$", busy[1]),
      "LBT on a loud channel waits with Qt's text", busy)
n.stop()

print(f"\n{len(fails)} failures" if fails else "\nTXGATE REGRESS PASS")
sys.exit(1 if fails else 0)
