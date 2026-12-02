"""CALIBRATE LINK on two headless c89 nodes in real time over hs_air2.py.
    python3 regress/linkcal_live.py <ne0k-nuklear binary> <empty work dir> [rounds] [gain_db noise_dbfs] [expect=pass|fail]
Both nodes, modem off, run CALIBRATE LINK with the same rounds, a 1 s gap, 2 frames of 48 B: each round is a real
handshake, DATA frames each way and a report frame each way.  PASS = each node answers within the time limit, its
verdict is the expected one, every round heard the peer's probe, and both nodes print the same carrier counts per
direction: A's rx is B's tx and the other way round, and the clock offset each way reads within 3 ppm of zero on
the one clock the air runs on.  Control ports 5621 / 5622 on 127.0.0.1."""
import os
import re
import socket
import subprocess
import sys
import threading
import time

BIN, D = sys.argv[1], sys.argv[2]
ROUNDS = int(sys.argv[3]) if len(sys.argv) > 3 else 2
AIR_ARGS = sys.argv[4:6] if len(sys.argv) > 5 else []
EXPECT = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("expect=")), "pass")
os.makedirs(D, exist_ok=True)
for n in ("txA", "rxA", "txB", "rxB"):
    p = os.path.join(D, n)
    if not os.path.exists(p):
        os.mkfifo(p)
AIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hs_air2.py")
if not os.path.exists(os.path.join(D, "air.py")):
    os.symlink(AIR, os.path.join(D, "air.py"))
air = subprocess.Popen([sys.executable, AIR, D] + AIR_ARGS)
time.sleep(1.0)
procs = {}
for nm, nid, peer, port in (("A", 1, 2, 5621), ("B", 2, 1, 5622)):
    home = os.path.join(D, "home" + nm)
    os.makedirs(home, exist_ok=True)
    env = dict(os.environ, HOME=home, XDG_CONFIG_HOME=home)
    out = open(os.path.join(D, f"node{nm}.log"), "w")
    procs[nm] = (subprocess.Popen([BIN, "--headless", "--control-port", str(port), "--control-bind", "127.0.0.1"],
                                  env=env, stdout=out, stderr=subprocess.STDOUT, cwd=D), port, nid, peer)
time.sleep(1.5)


def ctl(port, cmds, timeout=10.0):
    s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    f = s.makefile("rw")
    f.readline()
    res = []
    for c in cmds:
        f.write(c + "\n")
        f.flush()
        lines = []
        while True:
            ln = f.readline()
            if not ln:
                break
            ln = ln.strip()
            lines.append(ln)
            if ln.startswith("OK") or ln.startswith("ERR"):
                break
        res.append((c, lines))
    s.close()
    return res


for nm, (p, port, nid, peer) in procs.items():
    cmds = ["SET general.modem ofdm_only", f"SET general.node_id {nid}", f"SET general.peer_id {peer}",
            f"AUDIO OPEN \"cmd:cat rx{nm}\" \"cmd:python3 air.py --copy tx{nm}\""]
    for c, ln in ctl(port, cmds):
        print(nm, c, "->", ln[-1] if ln else "?")
limit = ROUNDS * 200.0 + 60.0
rows = {}


def run(nm, port, role):
    try:
        rows[nm] = ctl(port, [f"CALIBRATE LINK rounds={ROUNDS} gap=1 frames=2 bytes=48 role={role}"], timeout=limit)[0][1]
    except OSError as e:
        rows[nm] = [f"ERR {e}"]


t0 = time.time()
low = min(nid for _, _, nid, _ in procs.values())   # no peer is configured: the lower id starts
th = [threading.Thread(target=run, args=(nm, port, "initiator" if nid == low else "responder"))
      for nm, (p, port, nid, _) in procs.items()]
for t in th:
    t.start()
for t in th:
    t.join(limit + 30)
el = time.time() - t0
for nm, (p, *_) in procs.items():
    p.terminate()
air.terminate()
kv = {nm: dict(ln.split("=", 1) for ln in rows.get(nm, []) if "=" in ln) for nm in procs}
for nm in procs:
    print(f"---- node {nm}")
    for ln in rows.get(nm, []):
        print("  ", ln[:220])
ok = True
for nm in procs:
    k = kv[nm]
    if (k.get("lcal.ok") == "yes") != (EXPECT == "pass"):
        print(f"{nm}: verdict {k.get('lcal.ok')} but expected {EXPECT}")
        ok = False
    if not rows.get(nm) or rows[nm][-1] != "OK":
        print(f"{nm}: no OK at the end")
        ok = False
if EXPECT == "pass":
    for nm in procs:
        heard = [v for key, v in kv[nm].items() if key.endswith(".probes")]
        if not heard or any(not re.match(rf"{ROUNDS}/{ROUNDS} heard", v) for v in heard):
            print(f"{nm}: probes {heard}")
            ok = False
    for nm in procs:
        # the air is one clock: each probe's offset reads near zero, and the device rates row is there
        cp = kv[nm].get("lcal.clock_ppm", "")
        vals = [float(t.split("=")[1]) for t in cp.split() if t.split("=")[1] != "?"]
        if len(vals) != 2 or any(abs(v) > 3.0 for v in vals):
            print(f"{nm}: clock_ppm {cp!r}")
            ok = False
        if "lcal.native_hz" not in kv[nm]:
            print(f"{nm}: no lcal.native_hz row")
            ok = False
    for a, b in (("A", "B"), ("B", "A")):
        ra = {key.split(".")[1]: v for key, v in kv[a].items() if key.endswith(".rx.carriers")}
        tb = {key.split(".")[1]: v for key, v in kv[b].items() if key.endswith(".tx.carriers")}
        if ra != tb:
            print(f"{a} rx carriers {ra} != {b} tx carriers {tb}")
            ok = False
print(f"CALIBRATE LINK {ROUNDS} rounds in {el:.0f} s")
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
