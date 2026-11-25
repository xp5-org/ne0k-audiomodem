"""Parity gaps, c89 against Qt: the same control-port probe on both apps, per feature the c89 build is missing.

usage: gaps_regress.py <c89 binary> [work dir] [--only SECTION ...] [--apps c89,qt]   (from ne0k-c89nuklear_gui/)

Every section runs on the c89 node and on the real Qt app (python -m modemgui gui --control-port, offscreen, its own
HOME).  Qt is the reference: a section that fails on Qt is a broken probe, not a c89 gap.  The table at the end is
section x app; PASS needs every cell to pass.

One node per app, loop: audio:
  defaults   settings_tab.h carries no build-host path: diag.out_dir and the link paths default to "" (c89 puts them
             under HOME at run time, as Qt's defaults do)
  bat        BAT LIST / CLEAR, GET with nothing measured is refused, PUT of a saved-BAT JSON writes the file and points
             udp.bat_file at it, a bad JSON is refused
  diag       diag.wav_rx / wav_tx on, an ofdm_only p2p initiator's probe on loop:, then DIAG LIST names rx_*.wav and tx_*.wav, DIAG GET of the
             TX file is a WAV holding the probe, and a path outside the diagnostics folder is refused
  port       PORT OPEN gives the pty and its .ctl socket; STATUS answers CTS; bytes written to the pty show as BUF 2/N,
             and RTS 1 puts them on the air: CTS drops and CAPTURE holds the burst (no peer on loop:, so TXDONE / TXFAIL is
             not judged: Qt's mesh path waits for a mesh ACK even with serial.ack off); PORT CLOSE
  calibrate  CALIBRATE NOISE 1 (cal.floor_rms_dbfs), SEND (cal.sent_s), SELF (cal.ok and the per-band rows), modem off
  cs         general.carrier_sense is implemented (SET, DESCRIBE apply), and after POWER ON (ofdm_only p2p, loop:) the link's
             carrier state reads as Qt's carrier_state() for symbol / level sense and for carrier_detect signal:
             "symbol: ofdm 1024+256 thr 0.12 tones 1000" -- the detector spec both apps build from the settings; on
             c89 the detector's stats show it running on the capture

Two nodes on a GNU Radio medium (gr_rf_medium.py, as qt_interop_live.py), pairs sender->receiver qt->qt (the
reference), c89->qt, qt->c89:
  cssbcast   cssbcast.autostart, role send / receive: text written to the sender's pty comes out of the receiver's pty,
             and the receiver's ctl TIME reports a lock from the TIME packets
  promote    general.modem css_promote_ofdm, p2p: TEXT from the sender arrives, and over OFDM -- the Qt receiver logs
             "ofdm rx NB from <id>", a c89 receiver's INFO says last_rx.phy=ofdm
  batair     ofdm_only half link up, then BAT GET on both ends returns a saved-BAT JSON measured from the peer's probe
  calair     CALIBRATE LISTEN on the receiver, SEND on the sender 2 s later (modem off, same band= css=): the receiver
             finds the sender's probe (cal.ok=yes, sync over 25 dB) and reports every step row and a verdict -- the two
             apps build the same probe samples
  udpbcast   general.modem ofdm_broadcast with the UDP data port: an ofdm_only half link measures the tables, the
             sender's BAT GET goes to both ends by BAT PUT (udp.bat_file), then udp.role send / receive with
             udp.chunk_bytes 128 and udp.sender_id 1: datagrams sent to the sender's udp.listen_port come out of the
             receiver's udp.dest_port, no handshake on the air (the receiver logs "bcast lock at seq=")
  arqwin     ofdm_only p2p link_type arq with ofdm.tx_window_chunks 4: a 600 B TEXT goes in reserved windows (the
             sender logs "window N: reserve K chunks") and arrives whole
  arqsched   ofdm_only p2p link_type arq, sender both, one carrier score on both ends (ofdm.schedule_tx / schedule_rx,
             3 carriers per step): a 70 B TEXT each way plays the score steps (the sender logs "schedule steps") and
             arrives; a Qt receiver logs "rx frame on score steps", a c89 one counts it in INFO ofdm.link.schedule
  mesh       general.topology mesh, ofdm_only: each node logs "heard OFDM beacon from <peer>", then a TEXT arrives
             over OFDM ("ofdm rx NB from 1" on Qt, last_rx.phy=ofdm on c89)
  meshpromote general.modem css_promote_ofdm on topology mesh: a TEXT arrives over OFDM, as promote does on p2p
  hub        general.topology hub, hub_id 1, hub_nodes 2: the client logs "hub: trained with the hub", a client
             TEXT reaches the hub and a hub TEXT reaches the client
"""
import atexit, base64, io, json, os, re, select, socket, subprocess, sys, tempfile, time, wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from c89node import Node  # noqa: E402

argv = sys.argv[1:]
ONLY = set()
if "--only" in argv:
    i = argv.index("--only")
    j = next((k for k in range(i + 1, len(argv)) if argv[k].startswith("--")), len(argv))
    ONLY = set(argv[i + 1:j])
    argv = argv[:i] + argv[j:]
APPS = ["c89", "qt"]
if "--apps" in argv:
    i = argv.index("--apps")
    APPS = argv[i + 1].split(",")
    argv = argv[:i] + argv[i + 2:]
BIN = os.path.abspath(argv[0])
D = os.path.abspath(argv[1]) if len(argv) > 1 else tempfile.mkdtemp(prefix="gaps_regress_")
os.makedirs(D, exist_ok=True)
SOCK = tempfile.mkdtemp(prefix="gs", dir=os.path.dirname(D))   # pty links + <link>.ctl: AF_UNIX paths stop at 107 bytes
CDIR = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(CDIR, ".."))
QT_DIR = os.path.join(REPO, "ne0k-pyqt6-gui")
QT_PY = os.environ.get("QT_PYTHON", "/opt/venv/bin/python")
GR_PY = os.environ.get("MODEMGUI_GR_PYTHON", "/usr/bin/python3")
MEDIUM = os.environ.get("MODEMGUI_GR_MEDIUM",
                        os.path.abspath(os.path.join(REPO, "..", "..", "prereqs", "gnuradio", "gr_rf_medium.py")))
ONE = ["defaults", "bat", "diag", "port", "calibrate", "cs"]
TWO = ["cssbcast", "promote", "batair", "calair", "udpbcast", "arqwin", "arqsched", "mesh", "meshpromote", "hub"]
PAIRS = [("qt", "qt"), ("c89", "qt"), ("qt", "c89")]
results = {}                                    # (section, cell) -> (ok, why)
live = []


def want(s):
    return not ONLY or s in ONLY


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


def start(app, name):
    d = os.path.join(D, name)
    if app == "c89":
        n = Node(BIN, d, free_port())
    else:
        p = free_port()
        n = Node(None, d, p, cwd=QT_DIR, connect_s=60.0,
                 env_extra={"QT_QPA_PLATFORM": "offscreen", "PYTHONPATH": QT_DIR, "MODEMGUI_GR_PYTHON": GR_PY},
                 argv=[QT_PY, "-m", "modemgui", "gui", "--control-port", str(p), "--control-bind", "127.0.0.1"])
    n.app, n.d = app, d
    live.append(n)
    return n


def _cleanup():
    for n in live:
        try:
            n.p.kill()
        except Exception:
            pass


atexit.register(_cleanup)


def record(section, cell, ok, why=""):
    results[(section, cell)] = (bool(ok), why)
    print(f"   {'ok  ' if ok else 'FAIL'} {section:9s} {cell:9s} {why}")


class Probe(Exception):
    pass


def need(cond, why):
    if not cond:
        raise Probe(why)


def last(r):
    return r[-1] if r else ""


def kv(r):
    return dict(l.split("=", 1) for l in r if "=" in l and not l.startswith(("OK", "ERR")))


OPTIONAL = {"css.node_id"}                      # Qt's per-modem node id; c89 has general.node_id only


def sets(n, pairs):
    for k, v in pairs:
        r = n.ctl(f"SET {k} {v}")
        if k in OPTIONAL and "unknown setting" in last(r):
            continue
        need(not last(r).startswith("ERR"), f"SET {k} {v}: {last(r)}")


def open_loop(n):
    r = n.ctl("AUDIO OPEN loop:g loop:g")
    need(last(r).startswith("OK"), f"AUDIO OPEN loop: {last(r)}")


def close_audio(n):
    n.ctl("POWER OFF")
    n.ctl("AUDIO CLOSE")


# -- one-node sections -----------------------------------------------------------------------------------------------

def s_defaults(n):
    if n.app == "qt":                           # Qt builds its defaults from HOME at run time
        return "Qt defaults come from Path.home() at run time"
    tab = open(os.path.join(CDIR, "settings_tab.h")).read()
    bad = [m.group(1) + "=" + m.group(2) for m in re.finditer(r'"(diag\.out_dir|\w+\.link_path)", \(char\)\'T\', "([^"]+)"', tab)]
    need(not bad, "build-host path baked into settings_tab.h: " + ", ".join(bad))
    r = n.ctl("GET diag.out_dir")
    need(last(r).startswith("OK"), f"GET diag.out_dir: {last(r)}")
    return "no baked paths"


def s_bat(n):
    r = n.ctl("BAT LIST")
    need(last(r).startswith("OK"), f"BAT LIST: {last(r)}")
    r = n.ctl("BAT CLEAR")
    need(last(r).startswith("OK"), f"BAT CLEAR: {last(r)}")
    r = n.ctl("BAT GET")
    need(last(r).startswith("ERR") and "no probe measured" in last(r), f"BAT GET with nothing measured: {last(r)}")
    r = n.ctl("BAT PUT {not json")
    need(last(r).startswith("ERR") and "bad BAT" in last(r), f"BAT PUT of bad JSON: {last(r)}")
    saved = {"config": {"n_fft": 512, "cp_ratio": 0.25, "freq_lo": 200.0, "freq_hi": 2700.0},
             "tx_bat": "22" * 24, "rx_bat": "22" * 24}
    r = n.ctl("BAT PUT name=gaps " + json.dumps(saved, separators=(",", ":")))
    need(last(r).startswith("OK"), f"BAT PUT: {last(r)}")
    d = kv(r)
    path = d.get("bat.file", "")
    need(path and os.path.isfile(path), f"BAT PUT: no bat.file written ({r})")
    back = json.load(open(path))
    need(back.get("tx_bat") == saved["tx_bat"], "BAT PUT: the stored file differs from what was sent")
    g = kv(n.ctl("GET udp.bat_file"))
    need(g.get("udp.bat_file") == path, f"udp.bat_file={g.get('udp.bat_file')!r}, want {path}")
    return f"PUT -> {os.path.basename(path)}"


def s_diag(n):
    out = os.path.join(n.d, "diagout")
    # an ofdm_only p2p initiator keys its probe a few seconds after POWER ON in both apps (a CSS TEXT on Qt goes through
    # the mesh MAC, which may hold it past any fixed wait)
    keep = [(k, kv(n.ctl(f"GET {k}")).get(k)) for k in ("general.modem", "general.topology", "general.role", "general.link_type")]
    sets(n, [("diag.out_dir", out), ("diag.wav_rx", "True"), ("diag.wav_tx", "True"), ("general.modem", "ofdm_only"),
             ("general.topology", "p2p"), ("general.role", "initiator"), ("general.link_type", "half")])
    open_loop(n)
    r = n.ctl("POWER ON")
    need(last(r).startswith("OK"), f"POWER ON: {last(r)}")
    time.sleep(14.0)
    close_audio(n)
    time.sleep(1.0)
    r = n.ctl("DIAG LIST")
    need(last(r).startswith("OK"), f"DIAG LIST: {last(r)}")
    files = [l.split("=", 1)[1].split()[0] for l in r if l.startswith("diag.file=")]
    rx = [f for f in files if re.search(r"/rx_\d+\.wav$", f)]
    tx = [f for f in files if re.search(r"/tx_\d+\.wav$", f)]
    need(rx and tx, f"DIAG LIST: want rx_*.wav and tx_*.wav, got {files}")
    sets(n, [("diag.wav_rx", "False"), ("diag.wav_tx", "False")] +   # later sections open audio too, and run as they found it
         [(k, v) for k, v in keep if v is not None])
    best = None                                  # Qt may start a new TX file when the modem restarts: judge the longest
    for f in tx:
        r = n.ctl(f"DIAG GET {f}")
        need(last(r).startswith("OK"), f"DIAG GET {f}: {last(r)}")
        d = kv(r)
        raw = base64.b64decode(d.get("diag.b64", ""))
        need(int(d.get("diag.size", -1)) == len(raw), f"diag.size {d.get('diag.size')} != {len(raw)} bytes sent")
        w = wave.open(io.BytesIO(raw))
        x = np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float32) / 32768.0
        if best is None or len(x) > len(best[1]):
            best = (w.getframerate(), x)
    fr, x = best
    need(fr == 48000 and len(x) > 48000, f"TX WAV: {fr} Hz, {len(x)} samples (longest of {len(tx)})")
    pk = float(np.abs(x).max()) if len(x) else 0.0
    need(pk > 0.02, f"TX WAV peak {pk:.3f}: no probe in it")
    r = n.ctl("DIAG GET ../../../etc/passwd")
    need(last(r).startswith("ERR"), f"DIAG GET outside the folder: {last(r)}")
    return f"{len(files)} files, TX peak {pk:.2f}"


def _ctl_lines(sk, buf, timeout, want_re):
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


def s_port(n):
    link = os.path.join(SOCK, f"m_{n.app}")
    sets(n, [("general.modem", "css"), ("serial.link_path", link), ("serial.ack", "False"),
             ("serial.mode", "rts"), ("serial.autostart", "False")])
    open_loop(n)
    r = n.ctl("POWER ON")
    need(last(r).startswith("OK"), f"POWER ON: {last(r)}")
    time.sleep(1.0)
    r = n.ctl("PORT OPEN")
    need(last(r).startswith("OK"), f"PORT OPEN: {last(r)}")
    m = re.search(r"OK (\S+) ctl=(\S+)", last(r))
    need(m, f"PORT OPEN reply has no '<tty> ctl=<socket>': {last(r)}")
    tty, ctl = m.group(1), m.group(2)
    sk = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sk.connect(ctl)
    buf = [""]
    sk.sendall(b"STATUS\n")
    need(_ctl_lines(sk, buf, 5, r"^CTS [01]") is not None, f"ctl STATUS: no CTS line ({buf[0]!r})")
    fd = os.open(tty, os.O_RDWR | os.O_NOCTTY)
    os.write(fd, b"hi")
    need(_ctl_lines(sk, buf, 5, r"^BUF 2/") is not None, f"no BUF 2/N after writing 2 bytes ({buf[0]!r})")
    buf[0] = ""
    sk.sendall(b"RTS 1\n")
    busy = _ctl_lines(sk, buf, 30, r"^CTS 0")             # TX busy: the buffer is going on the air
    time.sleep(12.0)
    fs, x = n.capture(14)                                  # loop: our own TX comes back
    pk = float(np.abs(x).max()) if len(x) else 0.0
    sk.sendall(b"RTS 0\n")
    os.close(fd)
    sk.close()
    r = n.ctl("PORT CLOSE")
    close_audio(n)
    need(busy is not None, f"RTS 1: CTS never dropped ({buf[0]!r})")
    need(pk > 0.02, f"RTS 1: nothing on the air (capture peak {pk:.3f})")
    need(last(r).startswith("OK"), f"PORT CLOSE: {last(r)}")
    return f"{tty} on the air, peak {pk:.2f}"


def s_calibrate(n):
    open_loop(n)
    n.ctl("POWER OFF")
    r = n.ctl("CALIBRATE NOISE 1")
    need(last(r).startswith("OK") and "cal.floor_rms_dbfs" in kv(r), f"CALIBRATE NOISE: {r[-3:]}")
    r = n.ctl("CALIBRATE SEND")
    need(last(r).startswith("OK") and "cal.sent_s" in kv(r), f"CALIBRATE SEND: {r[-3:]}")
    r = n.ctl("CALIBRATE SELF")
    d = kv(r)
    need(last(r).startswith("OK") and "cal.ok" in d, f"CALIBRATE SELF: {r[-3:]}")
    rows = [k for k in d if k.startswith("cal.")]
    close_audio(n)
    need(len(rows) >= 8, f"CALIBRATE SELF: only {len(rows)} cal.* rows")
    return f"SELF cal.ok={d['cal.ok']} rows={len(rows)}"


def s_cs(n):
    r = n.ctl("SET general.carrier_sense symbol")
    need(last(r).startswith("OK") and "not implemented" not in " ".join(r), f"SET general.carrier_sense symbol: {last(r)}")
    d = kv(n.ctl("DESCRIBE general.carrier_sense"))
    need(d.get("apply", "none") != "none", f"DESCRIBE general.carrier_sense apply={d.get('apply')}")
    nfft = int(float(kv(n.ctl("GET ofdm.n_fft")).get("ofdm.n_fft", "1024")))
    cp = float(kv(n.ctl("GET ofdm.cp_ratio")).get("ofdm.cp_ratio", "0.25"))
    geo = "/".join(f"{g}+{round(g * cp)}" for g in sorted({nfft, 1024}))
    sets(n, [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.link_type", "half"),
             ("general.keyup_tone", "True"), ("ham.enabled", "False")])
    open_loop(n)
    got = []
    for cs, cd, want in (("symbol", "level", f"symbol: ofdm {geo} thr 0.12 tones 1000"),
                         ("symbol", "signal", f"signal: ofdm {geo} thr 0.12 tones 1000"),
                         ("level", "level", "level: thr ")):
        sets(n, [("general.carrier_sense", cs), ("general.carrier_detect", cd)])
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"POWER ON: {last(r)}")
        time.sleep(3.0)
        i = n.info()
        car = i.get("ofdm.link.carrier" if n.app == "c89" else "link.carrier", "")
        n.ctl("POWER OFF")
        need(car.startswith(want) if cs == "level" else car == want, f"{cs}/{cd}: carrier {car!r}, want {want!r}")
        if n.app == "c89" and cs == "symbol":       # the detector runs on the capture
            st = i.get("ofdm.link.sense", "")
            need(re.search(r"blocks=[1-9]", st), f"{cs}/{cd}: detector stats {st!r}")
        got.append(car.split(":")[0])
    sets(n, [("general.carrier_sense", "symbol"), ("general.carrier_detect", "level")])
    close_audio(n)
    return f"{'/'.join(got)} as Qt describes them ({geo})"


# -- two-node sections on a GNU Radio medium ------------------------------------------------------------------------

def medium(tag):
    base = free_ports(2)
    log = open(os.path.join(D, f"medium_{tag}.log"), "w")
    m = subprocess.Popen([GR_PY, MEDIUM, "--nodes", "2", "--bind", "127.0.0.1", "--base-port", str(base),
                          "--samp-rate", "48000", "--format", "cf32", "--gain", "1", "--noise-amp", "0.001"],
                         stdout=log, stderr=subprocess.STDOUT)
    time.sleep(4.0)
    if m.poll() is not None:
        raise Probe(f"GNU Radio medium exited (medium_{tag}.log)")
    return m, base


def pair_run(section, fn):
    for a, b in PAIRS:
        if a not in APPS or b not in APPS:     # --apps qt: the qt->qt reference only
            continue
        cell = f"{a}->{b}"
        med = na = nb = None
        try:
            med, base = medium(f"{section}_{a}_{b}")
            na, nb = start(a, f"{section}_{a}_{b}_A"), start(b, f"{section}_{a}_{b}_B")
            record(section, cell, True, fn(na, nb, base))
        except Probe as e:
            record(section, cell, False, str(e))
        except Exception as e:
            record(section, cell, False, f"{type(e).__name__}: {e}")
        finally:
            for n in (na, nb):
                if n is not None:
                    n.stop()
            if med is not None:
                med.kill()


def gr_open(n, port):
    r = n.ctl(f"AUDIO OPEN gr:127.0.0.1:{port} gr:127.0.0.1:{port}")
    need(last(r).startswith("OK"), f"{n.app} AUDIO OPEN gr: {last(r)}")


def p_cssbcast(a, b, base):
    la, lb = os.path.join(SOCK, f"b{a.app}A"), os.path.join(SOCK, f"b{b.app}B")
    for n, role, me, link in ((a, "send", 1, la), (b, "receive", 2, lb)):
        sets(n, [("general.modem", "css"), ("general.node_id", me), ("css.node_id", me), ("cssbcast.autostart", "True"),
                 ("cssbcast.role", role), ("cssbcast.sender_id", 1), ("cssbcast.link_path", link)])
    gr_open(a, base)
    gr_open(b, base + 1)
    for n in (b, a):
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"{n.app} POWER ON: {last(r)}")
    end = time.monotonic() + 10
    while time.monotonic() < end and not (os.path.exists(la) and os.path.exists(lb)):
        time.sleep(0.2)
    need(os.path.exists(la), f"sender {a.app}: no broadcast pty at {la}")
    need(os.path.exists(lb), f"receiver {b.app}: no broadcast pty at {lb}")
    fa, fb = os.open(la, os.O_RDWR | os.O_NOCTTY), os.open(lb, os.O_RDWR | os.O_NOCTTY)
    os.write(fa, b"HELLO")
    got, end = b"", time.monotonic() + 120
    while time.monotonic() < end and b"HELLO" not in got:
        rd, _, _ = select.select([fb], [], [], 0.5)
        if rd:
            got += os.read(fb, 256)
    os.close(fa)
    need(b"HELLO" in got, f"receiver {b.app} pty got {got!r} in 120 s")
    sk = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sk.connect(lb + ".ctl")
    buf = [""]
    sk.sendall(b"TIME\n")
    t = _ctl_lines(sk, buf, 5, r"^TIME ")
    sk.close()
    os.close(fb)
    need(t and "NOLOCK" not in t, f"receiver {b.app} ctl TIME: {t}")
    return f"HELLO through, {t}"


def p_promote(a, b, base):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "css_promote_ofdm"), ("general.topology", "p2p"), ("general.node_id", me),
                 ("general.peer_id", peer), ("css.node_id", me), ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700)])
    gr_open(a, base)
    gr_open(b, base + 1)
    for n in (b, a):
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"{n.app} POWER ON: {last(r)}")
    time.sleep(5.0)
    msg = "promote " + "x" * 52
    m0 = b.mark()
    r = a.ctl(f"TEXT {msg}")
    need(last(r).startswith("OK"), f"{a.app} TEXT: {last(r)}")
    if b.app == "qt":
        need(b.wait_log(re.escape(msg), 240, m0) is not None, "Qt receiver: the text never arrived")
        need(b.wait_log(r"ofdm rx \d+B from 1", 2, m0) is not None, "Qt receiver: arrived over CSS, not OFDM")
    else:
        end = time.monotonic() + 240
        while time.monotonic() < end and b.info().get("last_rx") != msg:
            time.sleep(1.0)
        info = b.info()
        need(info.get("last_rx") == msg, f"c89 receiver: last_rx={info.get('last_rx')!r}")
        need(info.get("last_rx.phy") == "ofdm", f"c89 receiver: last_rx.phy={info.get('last_rx.phy')!r}, want ofdm")
    return "delivered over OFDM"


def p_batair(a, b, base):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
                 ("general.link_type", "half"), ("general.node_id", me), ("general.peer_id", peer),
                 ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700)])
    gr_open(a, base)
    gr_open(b, base + 1)
    for n in (b, a):
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"{n.app} POWER ON: {last(r)}")

    def up(n, peer):
        i = n.info()
        return i.get("ofdm.link") == "up" if n.app == "c89" else bool(re.search(rf"\b{peer}/\w+ up\b", i.get("link.states", "")))
    end = time.monotonic() + 180
    while time.monotonic() < end and not (up(a, 2) and up(b, 1)):
        time.sleep(2.0)
    need(up(a, 2) and up(b, 1), "the half link never came up")
    out = []
    for n, peer in ((a, 2), (b, 1)):
        r = n.ctl(f"BAT GET {peer}")
        need(last(r).startswith("OK"), f"{n.app} BAT GET {peer}: {last(r)}")
        j = json.loads(kv(r).get("bat.json", "{}"))
        need(j.get("tx_bat") and bytes.fromhex(j["tx_bat"]), f"{n.app} BAT GET: no tx_bat")
        need(j.get("measured_from") == peer, f"{n.app} BAT GET: measured_from={j.get('measured_from')}")
        need(j.get("config", {}).get("n_fft"), f"{n.app} BAT GET: no config.n_fft")
        out.append(f"{n.app} {len(j['tx_bat']) // 2}B")
    return ", ".join(out)


def p_calair(a, b, base):
    import threading
    gr_open(a, base)
    gr_open(b, base + 1)
    for n in (a, b):
        n.ctl("POWER OFF")
    box = {}
    args = "band=400-4000 css=400-6000"
    t = threading.Thread(target=lambda: box.update(r=b.ctl(f"CALIBRATE LISTEN 26 {args}")))
    t.start()
    time.sleep(2.0)
    r = a.ctl(f"CALIBRATE SEND {args}")
    need(last(r).startswith("OK") and "cal.sent_s" in kv(r), f"{a.app} CALIBRATE SEND: {r[-3:]}")
    t.join(60)
    r = box.get("r") or ["(no reply)"]
    d = kv(r)
    for n in (a, b):
        close_audio(n)
    need(last(r).startswith("OK") and d.get("cal.ok") == "yes", f"{b.app} CALIBRATE LISTEN: {d.get('cal.error', r[-3:])}")
    steps = [k for k in d if k.startswith("cal.step")]
    need(float(d.get("cal.sync_db", 0)) > 25 and len(steps) == 7 and "cal.verdict" in d,
         f"{b.app} LISTEN: sync {d.get('cal.sync_db')} dB, {len(steps)} steps")
    return f"sync {d['cal.sync_db']} dB, ppm {d.get('cal.clock_ppm')}, best {d.get('cal.best_tx_peak_dbfs')} dBFS, " \
           f"verdict {d['cal.verdict']}"


def power_on(*nodes):
    for n in nodes:
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"{n.app} POWER ON: {last(r)}")


PIECE = re.compile(r"mesh rx: '(.*)' \d+B")


def pieces(n, m0):
    """What the receiver's window printed since m0, joined: a long text arrives as one line per frame / window
    (Qt ModemFeed, and c89 on its OFDM links)."""
    return "".join(m.group(1) for _, l in n.lines_since(m0) for m in [PIECE.search(l)] if m)


def delivered(b, msg, m0, timeout, phy=None, src=1):
    """The receiver got ``msg``: its window printed it (mesh rx: '...', joined over pieces), or on c89 the INFO names it
    as last_rx (CSS has no piece line).  ``phy`` ofdm: and it came over OFDM (Qt logs "ofdm rx NB from <src>", c89
    last_rx.phy)."""
    end = time.monotonic() + timeout
    got = lambda: msg in pieces(b, m0) or (b.app == "c89" and b.info().get("last_rx") == msg)
    while time.monotonic() < end and not got():
        time.sleep(1.0)
    need(got(), f"{b.app} receiver: the text never arrived (pieces {len(pieces(b, m0))} chars"
                + (f", last_rx={b.info().get('last_rx')!r})" if b.app == "c89" else ")"))
    if phy == "ofdm" and b.app == "qt":
        need(b.wait_log(rf"ofdm rx \d+B from {src}", 2, m0) is not None, "Qt receiver: arrived, not over OFDM")
    elif phy and b.app == "c89":
        info = b.info()
        need(info.get("last_rx.phy") == phy, f"c89 receiver: last_rx.phy={info.get('last_rx.phy')!r}, want {phy}")


def link_up(n, peer):
    i = n.info()
    return i.get("ofdm.link") == "up" if n.app == "c89" else bool(re.search(rf"\b{peer}/\w+ up\b", i.get("link.states", "")))


def p_udpbcast(a, b, base):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
                 ("general.link_type", "half"), ("general.node_id", me), ("general.peer_id", peer),
                 ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700), ("udp.autostart", "False")])
    gr_open(a, base)
    gr_open(b, base + 1)
    power_on(b, a)
    end = time.monotonic() + 180
    while time.monotonic() < end and not (link_up(a, 2) and link_up(b, 1)):
        time.sleep(2.0)
    need(link_up(a, 2) and link_up(b, 1), "the half link (to measure the tables) never came up")
    r = a.ctl("BAT GET 2")
    need(last(r).startswith("OK"), f"{a.app} BAT GET 2: {last(r)}")
    saved = kv(r).get("bat.json", "")
    for n in (a, b):
        n.ctl("POWER OFF")
        r = n.ctl("BAT PUT name=udpbcast " + saved)
        need(last(r).startswith("OK"), f"{n.app} BAT PUT: {last(r)}")
    pin, pout = free_ports(2), None
    pout = pin + 1
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", pout))
    rx.settimeout(0.5)
    for n, role in ((a, "send"), (b, "receive")):
        sets(n, [("general.modem", "ofdm_broadcast"), ("udp.role", role), ("udp.chunk_bytes", 128), ("udp.sender_id", 1),
                 ("udp.listen_host", "127.0.0.1"), ("udp.listen_port", pin if n is a else pin + 2),
                 ("udp.dest_host", "127.0.0.1"), ("udp.dest_port", pout if n is b else pin + 3)])
    m0 = b.mark()
    power_on(b, a)
    time.sleep(3.0)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    grams = [(b"<%02d>" % i) + bytes(((i * 37 + j) % 26) + 97 for j in range(96)) for i in range(16)]
    got, end, k = b"", time.monotonic() + 150, 0
    while time.monotonic() < end:
        if k < len(grams):
            tx.sendto(grams[k], ("127.0.0.1", pin))
            k += 1
        try:
            got += rx.recv(65535)
        except socket.timeout:
            pass
        if k == len(grams) and sum(g in got for g in grams) == len(grams):
            break
    tx.close(); rx.close()
    whole = sum(g in got for g in grams)
    need(b.wait_log(r"bcast lock at seq=\d+", 1, m0) is not None, f"receiver {b.app}: no 'bcast lock at seq=' logged")
    need(whole >= len(grams) // 2, f"receiver {b.app}: {whole}/{len(grams)} datagrams whole at udp.dest_port "
                                   f"({len(got)} B in all)")
    return f"{whole}/{len(grams)} datagrams whole, {len(got)} B"


def p_arqwin(a, b, base):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
                 ("general.link_type", "arq"), ("general.sender", "initiator"), ("general.node_id", me),
                 ("general.peer_id", peer), ("ofdm.tx_window_chunks", 4), ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700)])
    gr_open(a, base)
    gr_open(b, base + 1)
    power_on(b, a)
    end = time.monotonic() + 180
    while time.monotonic() < end and not (link_up(a, 2) and link_up(b, 1)):
        time.sleep(2.0)
    need(link_up(a, 2) and link_up(b, 1), "the arq link never came up")
    msg = "arqwin " + "".join(chr(97 + (i * 7) % 26) for i in range(593))
    ma, m0 = a.mark(), b.mark()
    r = a.ctl(f"TEXT {msg}")
    need(last(r).startswith("OK"), f"{a.app} TEXT: {last(r)}")
    delivered(b, msg, m0, 240)
    w = a.wait_log(r"window \d+: reserve \d+ chunks", 1, ma)
    need(w is not None, f"sender {a.app}: no 'window N: reserve K chunks' logged (the window path was not used)")
    return f"600 B in reserved windows ({w[1].strip()[-40:]})"


def p_arqsched(a, b, base):
    score = os.path.join(D, "score.json")
    with open(score, "w") as f:
        json.dump({"version": 1, "name": "gaps", "steps": [{"notes": [n]} for n in (60, 64, 67, 72, 76, 79)]}, f)
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "ofdm_only"), ("general.topology", "p2p"), ("general.role", "auto"),
                 ("general.link_type", "arq"), ("general.sender", "both"), ("general.node_id", me),
                 ("general.peer_id", peer), ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700), ("ofdm.schedule_tx", score),
                 ("ofdm.schedule_rx", score), ("ofdm.schedule_step_carriers", 3)])
    gr_open(a, base)
    gr_open(b, base + 1)
    power_on(b, a)
    end = time.monotonic() + 180
    while time.monotonic() < end and not (link_up(a, 2) and link_up(b, 1)):
        time.sleep(2.0)
    need(link_up(a, 2) and link_up(b, 1), "the arq link never came up")
    out = []
    for tx, rx, src, txt in ((a, b, 1, "arqsched ab " + "s" * 58), (b, a, 2, "arqsched ba " + "t" * 58)):
        mt, m0 = tx.mark(), rx.mark()
        r = tx.ctl(f"TEXT {txt}")
        need(last(r).startswith("OK"), f"{tx.app} TEXT: {last(r)}")
        delivered(rx, txt, m0, 240, src=src)
        need(tx.wait_log(r"DATA seq=\d+ ack=\d+ \d+B.* schedule steps", 2, mt) is not None,
             f"sender {tx.app}: no 'schedule steps' DATA frame logged (the score was not used)")
        if rx.app == "qt":
            hit = rx.wait_log(r"rx frame on score steps \S+", 2, m0)
            need(hit is not None, "Qt receiver: no 'rx frame on score steps' (not decoded on the score)")
            out.append(f"{tx.app}->qt {hit[1].strip()[-12:]}")
        else:
            sc = rx.info().get("ofdm.link.schedule", "")
            mm = re.search(r"frames on a score step (\d+)", sc)
            need(mm and int(mm.group(1)) >= 1, f"c89 receiver: INFO ofdm.link.schedule={sc!r}")
            out.append(f"{tx.app}->c89 {mm.group(1)} frames on a step")
    return ", ".join(out)


def p_mesh(a, b, base, modem="ofdm_only"):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", modem), ("general.topology", "mesh"), ("general.node_id", me),
                 ("general.peer_id", peer), ("css.node_id", me), ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700)])
    gr_open(a, base)
    gr_open(b, base + 1)
    ma, mb = a.mark(), b.mark()
    power_on(b, a)
    for n, me in ((a, 1), (b, 2)):              # a mesh node, not a p2p link standing in for one
        lk = n.info().get("link", "")
        need(lk == f"mesh node {me}", f"{n.app}: INFO link={lk!r}, want 'mesh node {me}'")
    if modem == "ofdm_only":
        need(a.wait_log(r"heard OFDM beacon from 2", 120, ma) is not None, f"{a.app}: never logged 'heard OFDM beacon from 2'")
        need(b.wait_log(r"heard OFDM beacon from 1", 60, mb) is not None, f"{b.app}: never logged 'heard OFDM beacon from 1'")
    end = time.monotonic() + 120                # the sender's TEXT needs a neighbour (MainWindow._mesh_dst)
    while time.monotonic() < end and not re.match(r"2\b", a.info().get("link.neighbors", "")):
        time.sleep(2.0)
    need(re.match(r"2\b", a.info().get("link.neighbors", "")),
         f"{a.app}: INFO link.neighbors={a.info().get('link.neighbors')!r}, node 2 never heard")
    msg = f"{modem} mesh " + "y" * 48
    m0 = b.mark()
    r = a.ctl(f"TEXT {msg}")
    need(last(r).startswith("OK"), f"{a.app} TEXT: {last(r)}")
    delivered(b, msg, m0, 300, phy="ofdm")
    return "beacons heard both ways, delivered over OFDM" if modem == "ofdm_only" else "delivered over OFDM"


def p_meshpromote(a, b, base):
    return p_mesh(a, b, base, modem="css_promote_ofdm")


def p_hub(a, b, base):
    for n, me, peer in ((a, 1, 2), (b, 2, 1)):
        sets(n, [("general.modem", "ofdm_only"), ("general.topology", "hub"), ("general.node_id", me),
                 ("general.peer_id", peer), ("general.hub_id", 1), ("general.hub_nodes", 2),
                 ("general.hub_cycle_s", 10), ("ofdm.freq_lo", 200), ("ofdm.freq_hi", 2700)])
    gr_open(a, base)
    gr_open(b, base + 1)
    mb = b.mark()
    power_on(a, b)
    need(b.wait_log(r"hub: trained with the hub", 240, mb) is not None, f"client {b.app}: never logged 'hub: trained with the hub'")
    up = "hub up " + "u" * 40
    m0 = a.mark()
    r = b.ctl(f"TEXT {up}")
    need(last(r).startswith("OK"), f"client {b.app} TEXT: {last(r)}")
    delivered(a, up, m0, 240, src=2)
    down = "hub down " + "d" * 40
    m0 = b.mark()
    r = a.ctl(f"TEXT {down}")
    need(last(r).startswith("OK"), f"hub {a.app} TEXT: {last(r)}")
    delivered(b, down, m0, 240)
    return "client trained, pages both ways"


# -- run -------------------------------------------------------------------------------------------------------------
print(f"gaps_regress: work dir {D}")
FN1 = {"defaults": s_defaults, "bat": s_bat, "diag": s_diag, "port": s_port, "calibrate": s_calibrate, "cs": s_cs}
if any(want(s) for s in ONE):
    for app in APPS:
        n = start(app, f"one_{app}")
        for s in ONE:
            if not want(s):
                continue
            try:
                record(s, app, True, FN1[s](n))
            except Probe as e:
                record(s, app, False, str(e))
            except Exception as e:
                record(s, app, False, f"{type(e).__name__}: {e}")
            try:
                close_audio(n)
            except Exception:
                pass
        n.stop()
FN2 = {"cssbcast": p_cssbcast, "promote": p_promote, "batair": p_batair, "calair": p_calair,
       "udpbcast": p_udpbcast, "arqwin": p_arqwin, "arqsched": p_arqsched, "mesh": p_mesh, "meshpromote": p_meshpromote, "hub": p_hub}
for s in TWO:
    if want(s):
        pair_run(s, FN2[s])

cells = sorted({c for _, c in results}, key=lambda c: (len(c), c))
print("\nsection    " + "  ".join(f"{c:9s}" for c in cells))
for s in ONE + TWO:
    if any(k[0] == s for k in results):
        print(f"{s:10s} " + "  ".join(f"{('PASS' if results[(s, c)][0] else 'FAIL') if (s, c) in results else '-':9s}"
                                      for c in cells))
bad = [k for k, v in results.items() if not v[0]]
qt_bad = [k for k in bad if "c89" not in k[1]]
if qt_bad:
    print("Qt reference failed (a broken probe, not a c89 gap): " + ", ".join(f"{s}/{c}" for s, c in qt_bad))
print("PASS" if not bad else f"FAIL: {len(bad)} cells")
sys.exit(0 if not bad else 1)
