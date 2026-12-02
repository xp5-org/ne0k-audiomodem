"""c89 <-> Qt live link: one headless c89 node and the real Qt desktop app on a shared GNU Radio medium.

usage: qt_interop_live.py <c89 binary> <work dir> [c89|qt (who initiates, default c89)] [timeout s] [key=value ...]
                          [jam=IMPAIR_SPEC [clear=1]] [phy=iq] [long=N]

The medium is gr_rf_medium.py (prereqs/gnuradio, run with a Python that has GNU Radio), 2 nodes at 48 kS/s, mix-minus,
--gain 1, --noise-amp 0.001 (-60 dBFS).  The c89 node opens gr:127.0.0.1:P+0, the Qt app (python -m modemgui gui
--control-port, QT_QPA_PLATFORM=offscreen, its own HOME) opens gr:127.0.0.1:P+1.  Both: general.modem ofdm_only, p2p,
ham band 200-2700 Hz, role auto (initiator = the lower node id: node 1).  key=value pairs are SET on both;
c89.key=value / qt.key=value on one end only, such as c89.ham.callsign=VK2ABC/P1234 qt.ham.callsign=N0CALL.

Checked, each step only if the one before passed:
  1. handshake: c89 INFO ofdm.link=up, and the Qt app's link.states names the c89 node as up
  2. c89 -> Qt: c89 SEND <text>, the text shows in the Qt app's log (its on_data)
  3. Qt -> c89: Qt TEXT <text>, c89 INFO last_rx equals it
  3b. with long=N: c89 SEND of N bytes, up to the c89 SEND limit of 4096 -- the Qt log's "ofdm rx NB from <c89>" lines add
     up to N, arq / oneway deliver piece by piece -- and a
     SEND one byte over the limit must get ERR.  Half takes one window's capacity per send: use a link type that splits.
  4. with jam=SPEC (an impair.py spec, e.g. jam=audio,notch=1450@140@60: carriers that drop out mid-link): the medium
     gets IMPAIR SPEC over its control port once 2 and 3 passed, then a message each way again.  PASS needs both
     delivered on the SAME links (never re-handshaked), and the table change during the link (half) to have happened
     and agree: each end's TX generation equals the other end's RX generation, at least one of them >= 1.
     The medium's notch is a smooth shape (~34 dB at most), so a real dropout needs noise too (snr=).  That noise is
     ~15 dB over the default ofdm.carrier_db: carrier sense must follow the room floor (ofdm.carrier_margin_db), and
     PASS also needs no frame held to _defer_for_air's 40 s limit on either end ("channel still busy" in the log).
     PASS both ways 2026-11-22 with ofdm.carrier_db=-30 (the stall was not fixed yet).
  3c. with ham.enabled=true ham.id_mode=ofdm: each end's start ID is the OFDM ID frame, MSG_IDENT on RobustLink at
     G = 1, and each end logs the other's "ident heard (ofdm): DE <its callsign>".
  5. with clear=1 too (FRAME_TIMING.md 3.7a B1, the step up): once 4 passed, the medium's impairment is lifted (IMPAIR
     with no spec) and a message goes each way per round, up to 8 rounds, until both ends have graded a step UP
     ("show room") and the peer has taken it.  PASS needs both step ups, generations that agree and are newer than
     after 4, and still the same links.  Carriers the jam took to 0 stay off (half has no re-probe).
phy=iq: both ends open iq:HOST:PORT on the same medium, complex cf32 at 48 kS/s, so both run the complex-baseband OFDM
link instead: c89 iq_link.c, the Qt app its mesh node over iq_phy.IqPeerLink / IqLink, one peer link kept by the
keeper.  Steps 1-3 as above; INFO must show c89 ofdm.link.phy=complex.  With jam=SPEC, an I/Q impair.py spec such as
jam=notch=-5000@14000@20,snr=26 -- 64-QAM carriers under the notch fail, the QPSK control frames still decode -- step 4
is the complex link's: a message each way through the impairment, 1800 B from each end, delivered, at least one STAT table taken by a
sender (c89 INFO table_updates, the Qt log's "peer sent a table"), and no second negotiation on either end.  The Qt responder gets no serial.rx_host there:
on this PHY that opens a second peer link on the one IqLink.
The Qt window runs p2p ofdm_only as one plain OfdmLink, mode = general.link_type (engine/p2p_link.py), the link
c89's hs_link ports.  PASS both ways since 2026-11-22 (PARITY_AUDIT.md 1b), ~4 min a direction.
"""
import atexit, os, re, socket, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from c89node import Node

BIN, D = sys.argv[1], sys.argv[2]
WHO = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] in ("c89", "qt") else "c89"
rest = sys.argv[4 if len(sys.argv) > 3 and sys.argv[3] in ("c89", "qt") else 3:]
TMO = float(rest[0]) if rest and "=" not in rest[0] else 240.0
EXTRA = [a.split("=", 1) for a in rest if "=" in a and not a.startswith(("jam=", "clear=", "phy=", "long=", "c89.", "qt."))]
ONLY = {nm: [a[len(nm) + 1:].split("=", 1) for a in rest if a.startswith(nm + ".")] for nm in ("c89", "qt")}
LONG = int(next((a.split("=", 1)[1] for a in rest if a.startswith("long=")), "0"))
SEND_MAX = 4096
PHY_IQ = "phy=iq" in rest
JAM = next((a.split("=", 1)[1] for a in rest if a.startswith("jam=")), "")
CLEAR = any(a in ("clear=1", "clear=true") for a in rest)
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
QT_DIR = os.path.join(REPO, "ne0k-pyqt6-gui")
QT_PY = os.environ.get("QT_PYTHON", "/opt/venv/bin/python")
GR_PY = os.environ.get("MODEMGUI_GR_PYTHON", "/usr/bin/python3")
MEDIUM = os.environ.get("MODEMGUI_GR_MEDIUM",
                        os.path.abspath(os.path.join(REPO, "..", "..", "prereqs", "gnuradio", "gr_rf_medium.py")))


def free_ports(n):
    """n consecutive free TCP ports (the medium's node ports are base, base+1, ...)."""
    for base in range(23000, 60000, 7):
        ok = True
        for p in range(base, base + n):
            s = socket.socket()
            try:
                s.bind(("127.0.0.1", p))
            except OSError:
                ok = False
            s.close()
        if ok:
            return base
    raise RuntimeError("no free ports")


os.makedirs(D, exist_ok=True)
base = free_ports(3)
c_port, q_port = free_ports(1) + 4, None
ctl_port = base + 2                                        # the medium's IMPAIR control port (jam=)
med_log = open(os.path.join(D, "medium.log"), "w")
med = subprocess.Popen([GR_PY, MEDIUM, "--nodes", "2", "--bind", "127.0.0.1", "--base-port", str(base),
                        "--samp-rate", "48000", "--format", "cf32", "--gain", "1", "--noise-amp", "0.001"]
                       + (["--ctl-port", str(ctl_port)] if JAM else []),
                       stdout=med_log, stderr=subprocess.STDOUT)

def _cleanup():                                            # also on an exception: never leave a medium or node running
    for n in list(globals().get("nodes", {}).values()) + [x for x in (globals().get("c"),) if x is not None]:
        try:
            n.p.kill()
        except Exception:
            pass
    if med.poll() is None:
        med.kill()


atexit.register(_cleanup)
time.sleep(4.0)
if med.poll() is not None:
    print("FAIL: the GNU Radio medium exited (medium.log)"); sys.exit(1)

c_id, q_id = (1, 2) if WHO == "c89" else (2, 1)
c = Node(BIN, os.path.join(D, "c89"), c_port)
q_port = c_port + 1
q = Node(None, os.path.join(D, "qt"), q_port, cwd=QT_DIR, connect_s=60.0,
         env_extra={"QT_QPA_PLATFORM": "offscreen", "PYTHONPATH": QT_DIR, "MODEMGUI_GR_PYTHON": GR_PY},
         argv=[QT_PY, "-m", "modemgui", "gui", "--control-port", str(q_port), "--control-bind", "127.0.0.1"])
nodes = {"c89": c, "qt": q}
common = [("general.phy", "complex" if PHY_IQ else "simple"),     # the Modem setting picks the PHY, never the device
          ("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
          ("ofdm.freq_lo", "200"), ("ofdm.freq_hi", "2700")] + [tuple(kv) for kv in EXTRA]
for nm, n, me, peer, port in (("c89", c, c_id, q_id, base), ("qt", q, q_id, c_id, base + 1)):
    cmds = ([f"SET {k} {v}" for k, v in common + [tuple(kv) for kv in ONLY[nm]]]
            + [f"SET general.node_id {me}", f"SET general.peer_id {peer}"])
    if nm == "qt":
        cmds += ["SET output.sample_rate 48000"]
        if me > peer and not PHY_IQ:                       # responder: listen for the peer from the start
            cmds += [f"SET serial.rx_host {peer}"]         # (main_window._listen_rx_host; an initiator keeping an rx
                                                           # link too runs two handshakes against one peer)
    for cmd in cmds:
        print(nm, cmd, "->", n.ctl(cmd)[-1])
scheme = "iq" if PHY_IQ else "gr"
addr = {"c89": f"{scheme}:127.0.0.1:{base}", "qt": f"{scheme}:127.0.0.1:{base + 1}"}
for nm, n in nodes.items():                                # both on the air before either starts its modem
    print(nm, "AUDIO OPEN ->", n.ctl(f"AUDIO OPEN {addr[nm]} {addr[nm]}")[-1])
for nm, n in nodes.items():
    print(nm, "POWER ON ->", n.ctl("POWER ON")[-1])

# 1. handshake
t0, ci, qi = time.time(), {}, {}
while time.time() - t0 < TMO:
    time.sleep(3)
    ci, qi = c.info(), q.info()
    qup = re.search(rf"\b{c_id}/\w+ up\b", qi.get("link.states", ""))
    if ci.get("ofdm.link") in ("up", "failed") and (qup or ci.get("ofdm.link") == "failed"):
        break
el = time.time() - t0
qup = bool(re.search(rf"\b{c_id}/\w+ up\b", qi.get("link.states", "")))
hs_ok = ci.get("ofdm.link") == "up" and qup and (not PHY_IQ or ci.get("ofdm.link.phy", "").startswith("complex"))
print(f"c89: ofdm.link={ci.get('ofdm.link')} {{{', '.join(f'{k}={v}' for k, v in ci.items() if k.startswith('ofdm.link.'))}}}")
print(f"qt:  link={qi.get('link')} link.states={qi.get('link.states')} audio.rx.peak_dbfs={qi.get('audio.rx.peak_dbfs')}")
print(f"handshake ({WHO} initiates): {'up' if hs_ok else 'NOT up'} after {el:.0f} s")

# 2. c89 -> Qt, 3. Qt -> c89
c2q = q2c = False
if hs_ok:
    msg = "hello Qt from c89"
    m0 = q.mark()
    print("c89 SEND ->", c.ctl("SEND " + msg)[-1])
    c2q = q.wait_log(re.escape(msg), 120, m0) is not None
    if not c2q:
        c2q = any(msg in l for l in q.ctl("LOG 400"))
    print(f"c89 -> Qt: {'delivered' if c2q else 'NOT delivered'}")
    msg2 = "hello c89 from Qt"
    print("qt TEXT ->", q.ctl("TEXT " + msg2)[-1])
    end = time.time() + 120
    while time.time() < end and not q2c:
        time.sleep(2)
        q2c = c.info().get("last_rx") == msg2
    print(f"Qt -> c89: {'delivered' if q2c else 'NOT delivered'}")

# 3b. a long c89 send: the c89 SEND limit is the link's, not the old 200 B demo buffer
long_ok = True
if LONG:
    long_ok = False
    if hs_ok and c2q and q2c:
        over = c.ctl("SEND " + "x" * (SEND_MAX + 1))[-1]
        print(f"c89 SEND {SEND_MAX + 1} B ->", over)
        big = "c89 long send " + "".join(chr(48 + (i * 13) % 75) for i in range(LONG - 14))
        m0 = q.mark()
        print(f"c89 SEND {len(big)} B ->", c.ctl("SEND " + big)[-1])
        # arq and oneway hand each piece on as it lands, Qt as c89: add up the delivery lines
        end, have = time.time() + max(240.0, LONG / 8.0), 0
        while time.time() < end and have < len(big):
            time.sleep(2)
            have = sum(int(m.group(1)) for _, l in q.lines_since(m0)
                       for m in [re.search(rf"ofdm rx (\d+)B from {c_id}\b", l)] if m)
        got = have == len(big)
        print(f"   Qt delivered {have} of {len(big)} B")
        print(f"c89 -> Qt {len(big)} B: {'delivered' if got else 'NOT delivered'}")
        long_ok = got and over.startswith("ERR")

# 3c. the OFDM station ID each way
id_ok = True
if dict(EXTRA).get("ham.id_mode") == "ofdm" and dict(EXTRA).get("ham.enabled", "").lower() in ("true", "1"):
    calls = {nm: dict(common + [tuple(kv) for kv in ONLY[nm]]).get("ham.callsign", "").strip().upper() for nm in nodes}
    heard = {"c89": [l for _, l in c.lines_since(0) if "ident heard (ofdm" in l and ", own" not in l],
             "qt": [l for l in q.ctl("LOG 2000") if "ident heard (ofdm" in l]}
    for nm in nodes:
        want = "DE " + calls["qt" if nm == "c89" else "c89"]
        hok = any(l.rstrip().endswith(want) for l in heard[nm])
        print(f"{nm} heard the OFDM ID: {[l.strip()[-60:] for l in heard[nm][:3]]} -> {'ok' if hok else 'MISSING ' + want}")
        id_ok = id_ok and hok

# 4 on the complex link: the ARQ's table update through the impairment
jam_ok = True
if JAM and PHY_IQ:
    jam_ok = False
    if hs_ok and c2q and q2c:
        with socket.create_connection(("127.0.0.1", ctl_port), timeout=10) as sk, sk.makefile("rw") as f:
            f.write(f"IMPAIR {JAM}\n"); f.flush()
            print("medium IMPAIR ->", f.readline().strip())
        time.sleep(2.0)
        big3 = "c89 through the notch " + "".join(chr(48 + (i * 7) % 75) for i in range(1778))
        big4 = "Qt through the notch " + "".join(chr(48 + (i * 11) % 75) for i in range(1779))
        m0 = q.mark()
        print(f"c89 SEND {len(big3)} B ->", c.ctl("SEND " + big3)[-1])
        j_c2q = q.wait_log(re.escape(f"ofdm rx {len(big3)}B from {c_id}"), 240, m0) is not None
        print(f"c89 -> Qt through the notch: {'delivered' if j_c2q else 'NOT delivered'}")
        n0 = len(c.lines_since(0))
        print("qt TEXT 1800 B ->", q.ctl("TEXT " + big4)[-1])
        end, j_q2c = time.time() + 240, False
        while time.time() < end and not j_q2c:
            time.sleep(2)
            j_q2c = any(f"RX ok (complex): {len(big4)} B" in l for _, l in c.lines_since(0)[n0:]) and \
                c.info().get("last_rx", "").startswith("Qt through the notch")
        print(f"Qt -> c89 through the notch: {'delivered' if j_q2c else 'NOT delivered'}")
        ci = c.info()
        cu = re.search(r"table_updates=(\d+)", ci.get("ofdm.link.data", ""))
        qlines = [l for _, l in q.lines_since(0)]
        qu = sum(1 for l in qlines if "peer sent a table" in l)
        negs = sum(1 for _, l in c.lines_since(0) if "negotiate as" in l) + sum(1 for l in qlines if "NEG done" in l)
        for _, l in c.lines_since(0):
            if "ARQ msg" in l and ("table" in l or "resend" in l or "failed" in l):
                print("   c89:", l[:150])
        for l in qlines:
            if "ARQ msg" in l:
                print("   qt: ", l[:150])
        print(f"table updates taken: c89 {cu.group(1) if cu else '?'}, qt {qu}; negotiations in all: {negs} (2 = never redone)")
        jam_ok = j_c2q and j_q2c and ((cu and int(cu.group(1)) > 0) or qu > 0) and negs == 2 and ci.get("ofdm.link") == "up"

# 4. carriers drop out mid-link: the table change (half)
if JAM and not PHY_IQ:
    jam_ok = False
    if hs_ok and c2q and q2c:
        with socket.create_connection(("127.0.0.1", ctl_port), timeout=10) as sk, sk.makefile("rw") as f:
            f.write(f"IMPAIR {JAM}\n"); f.flush()
            print("medium IMPAIR ->", f.readline().strip())
        link_c, link_q = ci.get("ofdm.link.hs_state"), None
        msg3, msg4 = "c89 through the dropout", "Qt through the dropout"
        m0 = q.mark()
        print("c89 SEND ->", c.ctl("SEND " + msg3)[-1])
        j_c2q = q.wait_log(re.escape(msg3), 240, m0) is not None
        print(f"c89 -> Qt after the dropout: {'delivered' if j_c2q else 'NOT delivered'}")
        print("qt TEXT ->", q.ctl("TEXT " + msg4)[-1])
        end, j_q2c = time.time() + 240, False
        while time.time() < end and not j_q2c:
            time.sleep(2)
            j_q2c = c.info().get("last_rx") == msg4
        print(f"Qt -> c89 after the dropout: {'delivered' if j_q2c else 'NOT delivered'}")
        def gens():
            ci, qi = c.info(), q.info()
            return (ci, qi, re.search(r"tx gen (\d+) / rx gen (\d+)", ci.get("ofdm.link.table", "")),
                    re.search(r"tx gen (\d+) / rx gen (\d+)", qi.get("link.table", "")))
        ci, qi, ct, qt = gens()
        for rnd in range(2):          # a switch still in flight: the receiver confirms it on the peer's next frame
            if ct and qt and ct.group(1) == qt.group(2) and ct.group(2) == qt.group(1):
                break
            print(f"generations apart (c89 {ci.get('ofdm.link.table')}, qt {qi.get('link.table')}): one more frame each way")
            m0 = q.mark(); c.ctl(f"SEND settle {rnd} from c89"); q.wait_log(f"settle {rnd} from c89", 240, m0)
            q.ctl(f"TEXT settle {rnd} from Qt")
            end = time.time() + 240
            while time.time() < end and c.info().get("last_rx") != f"settle {rnd} from Qt":
                time.sleep(2)
            ci, qi, ct, qt = gens()
        print(f"c89 ofdm.link.table={ci.get('ofdm.link.table')}  qt link.table={qi.get('link.table')}")
        hs_again = sum(1 for _, l in c.lines_since(0) if "bat exchanged" in l) + \
                   sum(1 for _, l in q.lines_since(0) if "bat exchanged" in l)
        gens_ok = bool(ct and qt) and ct.group(1) == qt.group(2) and ct.group(2) == qt.group(1) and \
            max(int(ct.group(1)), int(ct.group(2))) >= 1
        print(f"table generations {'agree' if gens_ok else 'DISAGREE or unchanged'}; handshakes in all: {hs_again} (2 = never redone)")
        # carrier sense in the noise: neither end may wait out the 40 s limit before a frame (the stall this check
        # missed until 2026-11-23: the old code PASSED here while every frame lost 40 s); INFO shows the threshold
        held = [(nm, l) for nm, n in (("c89", c), ("qt", q)) for _, l in n.lines_since(0) if "channel still busy" in l]
        for nm, l in held:
            print(f"carrier sense held a frame ({nm}): {l[:160]}")
        print(f"carrier sense: c89 {ci.get('ofdm.link.carrier')}  qt {qi.get('link.carrier')}; "
              f"{len(held)} frame(s) held to the 40 s limit")
        jam_ok = j_c2q and j_q2c and gens_ok and hs_again == 2 and ci.get("ofdm.link") == "up" and not held

# 5. the jam lifted: the table steps back up (half B1)
clear_ok = True
if CLEAR:
    clear_ok = False
    if JAM and jam_ok:
        with socket.create_connection(("127.0.0.1", ctl_port), timeout=10) as sk, sk.makefile("rw") as f:
            f.write("IMPAIR \n"); f.flush()
            print("medium IMPAIR (cleared) ->", f.readline().strip())
        g0 = (int(ct.group(1)), int(ct.group(2)))
        mc, mq = len(c.lines_since(0)), q.mark()
        up_c = up_q = False
        for rnd in range(8):
            m0 = q.mark(); c.ctl(f"SEND clear {rnd} from c89")
            q.wait_log(f"clear {rnd} from c89", 240, m0)
            q.ctl(f"TEXT clear {rnd} from Qt")
            end = time.time() + 240
            while time.time() < end and c.info().get("last_rx") != f"clear {rnd} from Qt":
                time.sleep(2)
            up_c = any("show room" in l for _, l in c.lines_since(0)[mc:])
            up_q = any("show room" in l for _, l in q.lines_since(mq))
            ci, qi, ct, qt = gens()
            agree = bool(ct and qt) and ct.group(1) == qt.group(2) and ct.group(2) == qt.group(1)
            print(f"round {rnd}: step up c89 {up_c} qt {up_q}; c89 {ci.get('ofdm.link.table')}  qt {qi.get('link.table')}")
            if up_c and up_q and agree and int(ct.group(1)) > g0[0] and int(ct.group(2)) > g0[1]:
                break
        for nm, n, since in (("c89", c, None), ("qt", q, mq)):
            for _, l in (n.lines_since(0)[mc:] if since is None else n.lines_since(since)):
                if "show room" in l or "graded our TX" in l:
                    print(f"  {nm}: {l[:200]}")
        hs_again = sum(1 for _, l in c.lines_since(0) if "bat exchanged" in l) + \
                   sum(1 for _, l in q.lines_since(0) if "bat exchanged" in l)
        clear_ok = (up_c and up_q and agree and int(ct.group(1)) > g0[0] and int(ct.group(2)) > g0[1]
                    and hs_again == 2 and ci.get("ofdm.link") == "up")
        print(f"after the jam: {'stepped back up' if clear_ok else 'NOT stepped up'}; handshakes in all: {hs_again}")

for n in nodes.values():
    n.stop()
med.terminate()
try:
    med.wait(5)
except subprocess.TimeoutExpired:
    med.kill()
for nm, n in nodes.items():
    print(f"---- {nm} log (hs / link / data lines)")
    for _, l in n.lines_since(0):
        if re.search(r"hs|link|ofdm|RX |frame|tx DATA|tx ACK|window|send|bat|mesh|table|error|Error|Traceback", l):
            print("  ", l[:200])
ok = hs_ok and c2q and q2c and long_ok and id_ok and jam_ok and clear_ok
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
