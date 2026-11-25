"""Hub & spoke across apps: c89 and Qt nodes in one relayed network on a shared GNU Radio medium.

usage: hub_interop_live.py <c89 binary> <work dir> HUB SRC DST [topology] [timeout s] [key=value ...]
       HUB / SRC / DST: c89 | qt -- the app for the hub (node 1) and for stations 2 (the source) and 3 (the destination)
       topology: hub_relay (default) or hub

The medium is gr_rf_medium.py with 3 nodes at 48 kS/s, cf32, --gain 1, --noise-amp 0.001, as qt_interop_live.py; node k
opens gr:127.0.0.1:P+k-1.  Every node: general.modem ofdm_only, the topology, hub_id 1, hub_nodes 3, hub_cycle_s 10, ham
band 200-2700 Hz, serial.page_addr ascii, serial.mode rts, serial.buffer 128 (one page: the default 32 cuts it); key=value pairs are SET on all three.  The Qt app runs as
python -m modemgui gui --control-port, QT_QPA_PLATFORM=offscreen, its own HOME, as gaps_regress.py.

Checked, each step only if the one before passed:
  1. both stations log "hub: trained with the hub" (the hub's join, TRAIN and handshake, both apps' wording)
  2. station -> station (hub_relay): '@3:<text>' written to station 2's PORT pty, RTS 1: station 3's pty gives
     '@2:<text>', the hub logs "stored for relay" and "relay id=N 2->3 DELIVERED", and station 2's ctl says TXDONE (the
     hub's DLVR).  Under topology hub: the page is refused at once (TXFAIL), and '@1:<text>' reaches the hub instead.
  3. hub -> every station: TEXT on the hub (to 0xF): both stations print it (the broadcast table, BACK from each).
PASS needs all three.  Logs: <work dir>/<role>/ (each node's own), medium.log."""
import atexit, os, re, select, socket, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from c89node import Node  # noqa: E402

argv = sys.argv[1:]
BIN, D = os.path.abspath(argv[0]), os.path.abspath(argv[1])
APPS = {"hub": argv[2], "src": argv[3], "dst": argv[4]}
rest = argv[5:]
TOPO = next((a for a in rest if a in ("hub", "hub_relay")), "hub_relay")
TMO = next((float(a) for a in rest if re.fullmatch(r"[0-9.]+", a)), 600.0)
EXTRA = [a.split("=", 1) for a in rest if "=" in a]
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
QT_DIR = os.path.join(REPO, "ne0k-pyqt6-gui")
QT_PY = os.environ.get("QT_PYTHON", "/opt/venv/bin/python")
GR_PY = os.environ.get("MODEMGUI_GR_PYTHON", "/usr/bin/python3")
MEDIUM = os.environ.get("MODEMGUI_GR_MEDIUM",
                        os.path.abspath(os.path.join(REPO, "..", "..", "prereqs", "gnuradio", "gr_rf_medium.py")))
os.makedirs(D, exist_ok=True)
SOCK = os.path.join("/tmp", f"hubi{os.getpid()}")          # AF_UNIX paths stop at 107 bytes
os.makedirs(SOCK, exist_ok=True)
live = []


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def free_ports(n):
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


def cleanup():
    for n in live:
        try:
            n.p.kill()
        except Exception:
            pass


atexit.register(cleanup)


def start(app, role):
    d = os.path.join(D, role)
    if app == "c89":
        n = Node(BIN, d, free_port())
    else:
        p = free_port()
        n = Node(None, d, p, cwd=QT_DIR, connect_s=60.0,
                 env_extra={"QT_QPA_PLATFORM": "offscreen", "PYTHONPATH": QT_DIR, "MODEMGUI_GR_PYTHON": GR_PY},
                 argv=[QT_PY, "-m", "modemgui", "gui", "--control-port", str(p), "--control-bind", "127.0.0.1"])
    n.app, n.role = app, role
    live.append(n)
    return n


def last(r):
    return r[-1] if r else ""


def need(ok, why):
    if not ok:
        raise AssertionError(why)


def ctl_lines(sk, buf, timeout, want_re):
    end = time.monotonic() + timeout
    rx = re.compile(want_re)
    while time.monotonic() < end:
        for l in buf[0].split("\n")[:-1]:
            if rx.search(l):
                return l
        rd, _, _ = select.select([sk], [], [], 0.2)
        if rd:
            b = sk.recv(4096)
            if not b:
                break
            buf[0] += b.decode("utf-8", "replace")
    return None


def pty_read(fd, timeout, want):
    end, got = time.monotonic() + timeout, b""
    while time.monotonic() < end and want not in got:
        rd, _, _ = select.select([fd], [], [], 0.5)
        if rd:
            try:
                got += os.read(fd, 4096)
            except OSError:
                break
    return got


def port_open(n):
    r = n.ctl("PORT OPEN")
    need(last(r).startswith("OK"), f"{n.role} ({n.app}) PORT OPEN: {last(r)}")
    m = re.search(r"OK (\S+) ctl=(\S+)", last(r))
    need(m, f"{n.role} ({n.app}) PORT OPEN reply: {last(r)}")
    sk = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sk.connect(m.group(2))
    fd = os.open(m.group(1), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    return fd, sk


PIECE = re.compile(r"mesh rx: '(.*)' \d+B")


def printed(n, m0):
    return "".join(mm.group(1) for _, l in n.lines_since(m0) for mm in [PIECE.search(l)] if mm)


base = free_ports(3)
mlog = open(os.path.join(D, "medium.log"), "w")
med = subprocess.Popen([GR_PY, MEDIUM, "--nodes", "3", "--bind", "127.0.0.1", "--base-port", str(base), "--samp-rate", "48000",
                        "--format", "cf32", "--gain", "1", "--noise-amp", "0.001"], stdout=mlog, stderr=subprocess.STDOUT)
atexit.register(med.kill)
time.sleep(4.0)
need(med.poll() is None, "GNU Radio medium exited (medium.log)")
nodes = {r: start(APPS[r], r) for r in ("hub", "src", "dst")}
ids = {"hub": 1, "src": 2, "dst": 3}
t_start = time.monotonic()
results = []
try:
    for r, n in nodes.items():
        kv = [("general.modem", "ofdm_only"), ("general.topology", TOPO), ("general.node_id", ids[r]), ("general.peer_id", 1 if r != "hub" else 2),
              ("general.hub_id", 1), ("general.hub_nodes", 3), ("general.hub_cycle_s", 10),
              ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700), ("serial.page_addr", "ascii"), ("serial.mode", "rts"), ("serial.buffer", 128),
              ("serial.ack", "False"), ("serial.autostart", "False"), ("serial.link_path", os.path.join(SOCK, f"m_{r}"))] + EXTRA
        for k, v in kv:
            rr = n.ctl(f"SET {k} {v}")
            need(not last(rr).startswith("ERR"), f"{r} ({n.app}) SET {k} {v}: {last(rr)}")
        rr = n.ctl(f"AUDIO OPEN gr:127.0.0.1:{base + ids[r] - 1} gr:127.0.0.1:{base + ids[r] - 1}")
        need(last(rr).startswith("OK"), f"{r} ({n.app}) AUDIO OPEN: {last(rr)}")
    for r in ("src", "dst", "hub"):                 # stations listen before the hub's first beacon
        rr = nodes[r].ctl("POWER ON")
        need(last(rr).startswith("OK"), f"{r} POWER ON: {last(rr)}")
    # 1. both stations trained
    t1 = time.monotonic()
    for r in ("src", "dst"):
        hit = nodes[r].wait_log(r"hub: trained with the hub", max(30.0, TMO - (time.monotonic() - t1)), 0)
        need(hit is not None, f"station {ids[r]} ({APPS[r]}) never logged 'hub: trained with the hub'")
    results.append(f"1. both stations trained after {time.monotonic() - t1:.0f}s")
    print(results[-1], flush=True)
    # 2. station 2 -> station 3 through the hub (or refused under topology hub)
    fs, ss = port_open(nodes["src"])
    fd_d, sd = port_open(nodes["dst"])
    fh, sh = port_open(nodes["hub"]) if TOPO == "hub" else (None, None)
    text = f"relay {APPS['src']}->{APPS['dst']} via {APPS['hub']} " + "".join(chr(97 + (i * 5) % 26) for i in range(60))
    mh = nodes["hub"].mark()
    buf = [""]
    os.write(fs, f"@3:{text}".encode())
    time.sleep(0.5)
    ss.sendall(b"RTS 1\n")
    t2 = time.monotonic()
    if TOPO == "hub_relay":
        got = pty_read(fd_d, TMO, f"@2:{text}".encode())
        need(f"@2:{text}".encode() in got, f"station 3 ({APPS['dst']}) pty never gave '@2:<text>' (got {got[:80]!r})")
        done = ctl_lines(ss, buf, 240, r"^TX(DONE|FAIL)")
        need(done == "TXDONE", f"station 2 ({APPS['src']}) ctl: {done} (want TXDONE once the hub reports delivery)")
        hub = nodes["hub"]
        need(hub.wait_log(r"stored for relay", 5, mh) is not None, f"hub ({APPS['hub']}): no 'stored for relay' line")
        need(hub.wait_log(r"relay id=\d+ 2->3 DELIVERED", 5, mh) is not None, f"hub ({APPS['hub']}): no 'relay id=N 2->3 DELIVERED'")
        results.append(f"2. station 2 ({APPS['src']}) -> station 3 ({APPS['dst']}) relayed by the hub ({APPS['hub']}) in "
                       f"{time.monotonic() - t2:.0f}s, DLVR -> TXDONE")
    else:
        done = ctl_lines(ss, buf, 60, r"^TX(DONE|FAIL)")
        need(done == "TXFAIL", f"station 2 ({APPS['src']}) ctl: {done} (topology hub: a page to another station is refused)")
        buf = [""]
        os.write(fs, f"@1:{text}".encode())
        time.sleep(0.5)
        ss.sendall(b"RTS 0\n"); ss.sendall(b"RTS 1\n")
        got = pty_read(fh, TMO, f"@2:{text}".encode())
        need(f"@2:{text}".encode() in got, f"hub ({APPS['hub']}) pty never gave '@2:<text>' (got {got[:80]!r})")
        results.append(f"2. topology hub: station -> station refused (TXFAIL), station 2 -> hub delivered in {time.monotonic() - t2:.0f}s")
    print(results[-1], flush=True)
    ss.sendall(b"RTS 0\n")
    # 3. hub -> every station
    down = f"hub {APPS['hub']} to every station " + "z" * 30
    m_s, m_d = nodes["src"].mark(), nodes["dst"].mark()
    rr = nodes["hub"].ctl(f"TEXT {down}")
    need(last(rr).startswith("OK"), f"hub TEXT: {last(rr)}")
    t3 = time.monotonic()
    while time.monotonic() - t3 < TMO and not (down in printed(nodes["src"], m_s) and down in printed(nodes["dst"], m_d)):
        time.sleep(2.0)
    need(down in printed(nodes["src"], m_s), f"station 2 ({APPS['src']}) never printed the hub's broadcast")
    need(down in printed(nodes["dst"], m_d), f"station 3 ({APPS['dst']}) never printed the hub's broadcast")
    results.append(f"3. hub ({APPS['hub']}) -> both stations in {time.monotonic() - t3:.0f}s")
    print(results[-1], flush=True)
    ok, why = True, ""
except AssertionError as e:
    ok, why = False, str(e)
print(f"hub {APPS['hub']} / station 2 {APPS['src']} / station 3 {APPS['dst']}, {TOPO}: {'PASS' if ok else 'FAIL ' + why} "
      f"({time.monotonic() - t_start:.0f}s)", flush=True)
if not ok:
    for r, n in nodes.items():
        print(f"--- {r} ({n.app}) hub lines, last 40")
        for _, l in [x for x in n.lines_since(0) if "hub" in x[1] or "rx frame" in x[1] or "relay" in x[1]][-40:]:
            print("   ", l)
for n in nodes.values():
    try:
        n.stop()
    except Exception:
        pass
med.kill()
sys.exit(0 if ok else 1)
