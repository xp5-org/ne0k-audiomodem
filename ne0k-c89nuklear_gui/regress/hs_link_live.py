"""Two headless c89 nodes (ofdm_only) handshake in real time over hs_air2.py, then send data on the negotiated tables.
    python3 regress/hs_link_live.py <ne0k-nuklear binary> <empty work dir> [timeout_s] [section.key=value ...]
PASS = both INFO ofdm.link=up with crossed tables equal, and each sender's payload is the other end's INFO last_rx.
With ham.enabled=True (and a callsign): also each node sends one start ID before its first handshake burst and no other ID
(the 10-minute timer never runs out in this test).  With ham.id_mode=ofdm too, that ID is the OFDM ID frame, MSG_IDENT on
RobustLink at G = 1, and each node must log the other's: "ident heard (ofdm): DE <the peer's callsign>".
A.section.key=value / B.section.key=value set a key on one node only, such as A.ham.callsign=VK2ABC/P1234.
hold=S keeps the link up S seconds after the data, a short ham.id_interval_s so IDs come due on the up link: each node
must then log the other's in-link ID in the form ham.link_id sets, "ident heard (frame)" for frame, ofdm for
robustlink, cw for cw, and its own "ident <CALL> sent (<form>" once the link is up.
Control ports 5611 / 5612 on 127.0.0.1."""
import os, sys, time, socket, subprocess, re
BIN, D = sys.argv[1], sys.argv[2]; TMO = float(sys.argv[3]) if len(sys.argv) > 3 else 200
HOLD = float(next((a[5:] for a in sys.argv[4:] if a.startswith("hold=")), 0))
EXTRA = [a.split("=", 1) for a in sys.argv[4:] if not a.startswith(("A.", "B.", "hold="))]
ONLY = {nm: [a[2:].split("=", 1) for a in sys.argv[4:] if a.startswith(nm + ".")] for nm in ("A", "B")}
os.makedirs(D, exist_ok=True)
for n in ("txA", "rxA", "txB", "rxB"):
    p = os.path.join(D, n)
    if not os.path.exists(p): os.mkfifo(p)
AIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hs_air2.py")
if not os.path.exists(os.path.join(D, "air.py")): os.symlink(AIR, os.path.join(D, "air.py"))   # nodes run in D: short cmd: addresses
air = subprocess.Popen([sys.executable, AIR, D])
time.sleep(1.0)
procs = {}
for nm, nid, peer, port in (("A", 1, 2, 5611), ("B", 2, 1, 5612)):
    home = os.path.join(D, "home" + nm); os.makedirs(home, exist_ok=True)
    env = dict(os.environ, HOME=home, XDG_CONFIG_HOME=home)
    out = open(os.path.join(D, f"node{nm}.log"), "w")
    procs[nm] = (subprocess.Popen([BIN, "--headless", "--control-port", str(port), "--control-bind", "127.0.0.1"],
                                  env=env, stdout=out, stderr=subprocess.STDOUT, cwd=D), port, nid, peer)
time.sleep(1.5)
def ctl(port, cmds):
    s = socket.create_connection(("127.0.0.1", port), timeout=10); f = s.makefile("rw")
    f.readline()                                                   # the greeting: OK ne0k-control ...
    res = []
    for c in cmds:
        f.write(c + "\n"); f.flush()
        lines = []
        while True:
            l = f.readline().strip()
            lines.append(l)
            if l.startswith("OK") or l.startswith("ERR"): break
        res.append((c, lines))
    s.close(); return res
for nm, (p, port, nid, peer) in procs.items():
    cmds = ["SET general.modem ofdm_only", f"SET general.node_id {nid}", "SET general.role " + ("initiator" if nm == "A" else "responder")]
    cmds += [f"SET {k} {v}" for k, v in EXTRA + ONLY[nm]]
    cmds += [f"AUDIO OPEN \"cmd:cat rx{nm}\" \"cmd:python3 air.py --copy tx{nm}\"", "POWER ON"]
    for c, l in ctl(port, cmds): print(nm, c, "->", l[-1])
t0 = time.time(); state = {}
while time.time() - t0 < TMO:
    time.sleep(2)
    for nm, (p, port, *_) in procs.items():
        info = dict(l.split("=", 1) for l in ctl(port, ["INFO"])[0][1] if "=" in l)
        state[nm] = info
    if all(s.get("ofdm.link") in ("up", "failed") for s in state.values()): break
el = time.time() - t0
A, B = state["A"], state["B"]
ok = (A.get("ofdm.link") == B.get("ofdm.link") == "up" and A.get("ofdm.link.my_tx_bat") == B.get("ofdm.link.peer_tx_bat")
      and B.get("ofdm.link.my_tx_bat") == A.get("ofdm.link.peer_tx_bat"))
for nm, s in state.items():
    print(nm, {k: v for k, v in s.items() if k.startswith("ofdm.link")})
# data on the negotiated tables: each end sends (oneway: only the sender(s)), PASS needs every payload delivered once
lt = dict(EXTRA).get("general.link_type", "half"); sd = dict(EXTRA).get("general.sender", "initiator")
senders = ["A", "B"] if lt == "half" or sd == "both" else (["A"] if sd == "initiator" else ["B"])
want = {nm: f"hello from {nm} over the negotiated table" for nm in senders}
t_data = time.time()
if ok:
    for nm in senders: print(nm, "SEND ->", ctl(procs[nm][1], ["SEND " + want[nm]])[0][1][-1])
    last = {}
    while time.time() - t_data < 120:
        time.sleep(2)
        for nm, (p, port, *_) in procs.items():
            last[nm] = dict(l.split("=", 1) for l in ctl(port, ["INFO"])[0][1] if "=" in l)
        if all(last["B" if s == "A" else "A"].get("last_rx") == want[s] for s in senders): break
    for nm in procs: print(nm, "last_rx=" + last[nm].get("last_rx", "?"), " ofdm.link.data=" + last[nm].get("ofdm.link.data", "?"))
dok = ok and all(last["B" if s == "A" else "A"].get("last_rx") == want[s] for s in senders)
if dok and HOLD > 0:
    # traffic both ways while the link holds, so window frames and the ID timer keep running
    t_h = time.time()
    while time.time() - t_h < HOLD:
        for nm in senders: ctl(procs[nm][1], ["SEND keepalive from " + nm])
        time.sleep(6)
for nm, (p, port, *_) in procs.items(): p.terminate()
air.terminate()
time.sleep(0.5)
for nm in procs:
    print(f"---- node {nm} log (hs / data lines)")
    for l in open(os.path.join(D, f"node{nm}.log")):
        if re.search(r"hs|link|RX |heard|frame|tx DATA|tx ACK|window|send|bat exch", l): print("  ", l.rstrip()[:200])
print(f"handshake {'up' if ok else 'FAILED'} in {el:.0f} s; data ({lt}{'/' + sd if lt == 'oneway' else ''}) "
      f"{'delivered' if dok else 'NOT delivered'} in {time.time() - t_data:.0f} s")
ok = dok
# ham station ID on (ham.enabled=True ...): each node IDs on its own before its first handshake burst (the start ID, which
# starts the id_interval_s timer) and nothing else: no ID inside the interval, so no end-of-transmission ID either
if dict(EXTRA).get("ham.enabled", "").lower() in ("true", "1"):
    for nm in procs:
        lines = open(os.path.join(D, f"node{nm}.log")).read().splitlines()
        sent = [i for i, l in enumerate(lines) if re.search(r"ident \S+ sent", l)]
        hs_tx = [i for i, l in enumerate(lines) if "hs tx " in l]        # logged as the burst is built, before hs_play
        start = [i for i in sent if "start" in lines[i]]
        up = next((i for i, l in enumerate(lines) if re.search(r"link up|ofdm.link=up|hs: link up|handshake done", l)), len(lines))
        if HOLD > 0:
            # a short id_interval_s also comes due inside a long handshake: only the start ID's place is judged here,
            # the IDs sent before the link was up are listed, and the in-link IDs are judged below
            pre = [i for i in sent if i < up]
            print(f"ident {nm}: {len(pre)} ID(s) before the link was up: " + "; ".join(lines[i].strip()[:70] for i in pre))
            sent = pre[:1]
        idok = (len(sent) == 1 and len(start) == 1 and bool(hs_tx) and hs_tx[0] < start[0]
                and (len(hs_tx) < 2 or start[0] < hs_tx[1]))              # it went out with our first handshake burst
        print(f"ident {nm}: {len(sent)} ID(s) sent: " + "; ".join(lines[i].strip()[:90] for i in sent)
              + f" -> {'ok' if idok else 'WRONG'}")
        ok = ok and idok
    keys = {nm: dict(EXTRA + ONLY[nm]) for nm in procs}
    if dict(EXTRA).get("ham.id_mode") == "ofdm":
        for nm in procs:
            peer = "B" if nm == "A" else "A"
            want = "DE " + keys[peer].get("ham.callsign", "").strip().upper()
            heard = [l.strip() for l in open(os.path.join(D, f"node{nm}.log"))
                     if "ident heard (ofdm" in l and ", own" not in l]
            hok = any(l.endswith(want) for l in heard)
            print(f"ident {nm} heard: {heard[:3]} -> {'ok' if hok else 'MISSING ' + want}")
            ok = ok and hok
    if HOLD > 0:
        form = {"frame": "frame", "robustlink": "ofdm", "cw": "cw"}[dict(EXTRA).get("ham.link_id", "frame")]
        for nm in procs:
            peer = "B" if nm == "A" else "A"
            lines = open(os.path.join(D, f"node{nm}.log")).read().splitlines()
            up = next((i for i, l in enumerate(lines) if re.search(r"link up|ofdm.link=up|hs: link up|handshake done", l)), len(lines))
            mine = [l.strip() for l in lines[up:] if re.search(rf"ident \S+ sent \({form}\b", l)]
            want = "DE " + keys[peer].get("ham.callsign", "").strip().upper()
            heard = [l.strip() for l in lines[up:] if f"ident heard ({form})" in l and l.strip().endswith(want)]
            lok = bool(mine) and bool(heard)
            print(f"ident {nm} on the up link, {form}: {len(mine)} sent, heard {heard[:2]} -> {'ok' if lok else 'MISSING'}")
            ok = ok and lok
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
