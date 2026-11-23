"""c89 <-> Qt live link: one headless c89 node and the real Qt desktop app on a shared GNU Radio medium.

usage: qt_interop_live.py <c89 binary> <work dir> [c89|qt (who initiates, default c89)] [timeout s] [key=value ...]
                          [jam=IMPAIR_SPEC [clear=1]]

The medium is gr_rf_medium.py (prereqs/gnuradio, run with a Python that has GNU Radio), 2 nodes at 48 kS/s, mix-minus,
--gain 1, --noise-amp 0.001 (-60 dBFS).  The c89 node opens gr:127.0.0.1:P+0, the Qt app (python -m modemgui gui
--control-port, QT_QPA_PLATFORM=offscreen, its own HOME) opens gr:127.0.0.1:P+1.  Both: general.modem ofdm_only, p2p,
ham band 200-2700 Hz, role auto (initiator = the lower node id: node 1).  key=value pairs are SET on both.

Checked, each step only if the one before passed:
  1. handshake: c89 INFO ofdm.link=up, and the Qt app's link.states names the c89 node as up
  2. c89 -> Qt: c89 SEND <text>, the text shows in the Qt app's log (its on_data)
  3. Qt -> c89: Qt TEXT <text>, c89 INFO last_rx equals it
  4. with jam=SPEC (an impair.py spec, e.g. jam=audio,notch=1450@140@60: carriers that drop out mid-link): the medium
     gets IMPAIR SPEC over its control port once 2 and 3 passed, then a message each way again.  PASS needs both
     delivered on the SAME links (never re-handshaked), and the table change during the link (half) to have happened
     and agree: each end's TX generation equals the other end's RX generation, at least one of them >= 1.
     The medium's notch is a smooth shape (~34 dB at most), so a real dropout needs noise too (snr=).  That noise is
     ~15 dB over the default ofdm.carrier_db: carrier sense must follow the room floor (ofdm.carrier_margin_db), and
     PASS also needs no frame held to _defer_for_air's 40 s limit on either end ("channel still busy" in the log).
     PASS both ways 2026-11-22 with ofdm.carrier_db=-30 (the stall was not fixed yet).
  5. with clear=1 too (FRAME_TIMING.md 3.7a B1, the step up): once 4 passed, the medium's impairment is lifted (IMPAIR
     with no spec) and a message goes each way per round, up to 8 rounds, until both ends have graded a step UP
     ("show room") and the peer has taken it.  PASS needs both step ups, generations that agree and are newer than
     after 4, and still the same links.  Carriers the jam took to 0 stay off (half has no re-probe).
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
EXTRA = [a.split("=", 1) for a in rest if "=" in a and not a.startswith(("jam=", "clear="))]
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
common = [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
          ("ofdm.freq_lo", "200"), ("ofdm.freq_hi", "2700")] + [tuple(kv) for kv in EXTRA]
for nm, n, me, peer, port in (("c89", c, c_id, q_id, base), ("qt", q, q_id, c_id, base + 1)):
    cmds = [f"SET {k} {v}" for k, v in common] + [f"SET general.node_id {me}", f"SET general.peer_id {peer}"]
    if nm == "qt":
        cmds += ["SET output.sample_rate 48000"]
        if me > peer:                                      # responder: listen for the peer from the start
            cmds += [f"SET serial.rx_host {peer}"]         # (main_window._listen_rx_host; an initiator keeping an rx
                                                           # link too runs two handshakes against one peer)
    for cmd in cmds:
        print(nm, cmd, "->", n.ctl(cmd)[-1])
addr = {"c89": f"gr:127.0.0.1:{base}", "qt": f"gr:127.0.0.1:{base + 1}"}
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
hs_ok = ci.get("ofdm.link") == "up" and qup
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

# 4. carriers drop out mid-link: the table change (half)
jam_ok = True
if JAM:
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
ok = hs_ok and c2q and q2c and jam_ok and clear_ok
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
