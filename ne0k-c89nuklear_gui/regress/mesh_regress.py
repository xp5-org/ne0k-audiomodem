"""mesh.c (the c89 ofdm_only mesh node) in virtual time: beacons, the neighbour table, carrier sense, the auto link.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -pedantic -Wall -Wno-long-long -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544 -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o $SP/mesh.so mesh.c hs_link.c batstore.c cca.c fftc.c hs_msg.c hs_probe.c hs_wire.c ql_frame.c dx_filt.c dx_ec.c $O/ofdm_fdd.c $O/ofdm_hs.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    /usr/bin/python3 regress/mesh_regress.py $SP/mesh.so [scenario ...]

Two nodes (ids 1 and 2) share a simulated channel (gain, room reverb, room noise; a node's capture is muted while it
transmits).  The Qt side is the reference's own message codec: Qt's _send_ofdm_beacon audio (make_msg_audio MSG_BEACON,
scale_hs_tx, keyup) and mesh_rx's try_decode_msg.  Exit 0 = every scenario passed."""
import sys, os, time, ctypes as C, numpy as np, contextlib, io
from scipy.signal import lfilter
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
os.environ.setdefault("OFDM_ACQ_BACKEND", "c")
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H
L = C.CDLL(sys.argv[1])
FS = 48000
DT = 0.05
MSG_BEACON = 11

class Hsp(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("max_bits", C.c_int), ("meas_syms", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double), ("probe_s", C.c_double),
                ("margin_db", C.c_double), ("isi_derate", C.c_double)]
class CcaSpec(C.Structure):
    _fields_ = [("fs", C.c_int), ("band", C.c_double * 2), ("nofdm", C.c_int), ("ofdm_n", C.c_int * 4), ("ofdm_cp", C.c_int * 4),
                ("have_chirp", C.c_int), ("chirp", C.c_double * 3), ("ntones", C.c_int), ("tones", C.c_double * 4),
                ("ofdm_thr", C.c_double), ("chirp_thr", C.c_double)]
class Cfg(C.Structure):
    _fields_ = [("probe", Hsp), ("initiator", C.c_int), ("hs_retries", C.c_int),
                ("wait_probe_s", C.c_double), ("wait_msg_s", C.c_double), ("hs_timeout_s", C.c_double), ("poll_s", C.c_double),
                ("amplitude", C.c_double), ("carrier_db", C.c_double), ("ignore_busy", C.c_int), ("keyup_tone", C.c_int),
                ("keyup_lead_s", C.c_double),
                ("mode", C.c_int), ("sender", C.c_int), ("node_id", C.c_int), ("peer_id", C.c_int), ("chunk_bytes", C.c_int),
                ("retries", C.c_int), ("window_s", C.c_double), ("guard_s", C.c_double), ("gap_s", C.c_double), ("hang_s", C.c_double),
                ("table_adapt", C.c_int), ("carrier_margin_db", C.c_double),
                ("table_fall_s", C.c_double), ("table_rise_s", C.c_double),
                ("duplex", C.c_int), ("ec_taps", C.c_int), ("ec_window", C.c_int), ("duplex_split", C.c_int),
                ("duplex_guard_hz", C.c_double), ("share", C.c_double), ("share_strict", C.c_int),
                ("ack_wait_s", C.c_double), ("stream_poll_s", C.c_double), ("reprobe_s", C.c_double),
                ("reprobe_off_s", C.c_double), ("reprobe_bits", C.c_int),
                ("cs_symbol", C.c_int), ("sense_signal", C.c_int), ("sense", CcaSpec), ("tx_window_chunks", C.c_int),
                ("schedule_tx", C.c_char * 260), ("schedule_rx", C.c_char * 260), ("schedule_step_carriers", C.c_int),
                ("schedule_boost_db", C.c_double), ("bcast_rx", C.c_int)]
class MCfg(C.Structure):
    _fields_ = [("link", Cfg), ("node_id", C.c_int), ("mesh_dst", C.c_int), ("rx_host", C.c_int), ("role", C.c_int),
                ("beacon", C.c_int), ("auto_link", C.c_int), ("beacon_min_s", C.c_double), ("beacon_max_s", C.c_double),
                ("first_beacon_s", C.c_double), ("seed", C.c_ulong)]
class MSt(C.Structure):
    _fields_ = [("n_nb", C.c_int), ("nb_id", C.c_int * 16), ("nb_t", C.c_double * 16), ("beacons_tx", C.c_int),
                ("beacons_rx", C.c_int), ("bursts", C.c_int), ("msgs", C.c_int), ("peer", C.c_int), ("link_state", C.c_int),
                ("initiator", C.c_int), ("links_made", C.c_int), ("tx_count", C.c_int), ("rx_count", C.c_int),
                ("pending", C.c_int), ("next_beacon_in", C.c_double)]
PLAY = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int)
BUSY = C.CFUNCTYPE(C.c_int, C.c_void_p)
LOG = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
DELIVER = C.CFUNCTYPE(None, C.c_void_p, C.POINTER(C.c_ubyte), C.c_int, C.c_int, C.c_double)
SENT = C.CFUNCTYPE(None, C.c_void_p, C.c_int)
STREAM = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_float), C.c_long)
PENDING = C.CFUNCTYPE(C.c_long, C.c_void_p)
BCAST = C.CFUNCTYPE(None, C.c_void_p, C.c_int, C.c_int, C.POINTER(C.c_ubyte), C.c_int)
class Io(C.Structure):
    _fields_ = [("play", PLAY), ("tx_busy", BUSY), ("log", LOG), ("deliver", DELIVER), ("sent", SENT), ("u", C.c_void_p),
                ("stream", STREAM), ("tx_pending", PENDING), ("bcast", BCAST)]
L.msh_defaults.argtypes = [C.POINTER(MCfg)]
L.msh_new.restype = C.c_void_p; L.msh_new.argtypes = [C.POINTER(MCfg), C.POINTER(Io), C.c_char_p, C.c_int]
L.msh_free.argtypes = [C.c_void_p]
L.msh_start.argtypes = [C.c_void_p, C.c_double]
L.msh_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int]
L.msh_poll.argtypes = [C.c_void_p, C.c_double]
L.msh_send.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_double, C.c_char_p, C.c_int]
L.msh_get.argtypes = [C.c_void_p, C.c_double, C.POINTER(MSt)]

PHY = dict(fs=FS, n_fft=1024, cp_ratio=0.25, f_lo=400.0, f_hi=4000.0, pilot_spacing=8, probe_s=5.0, meas_syms=32,
           margin_db=9.0, max_bits=2, isi_derate=0.0)
T = 0.0

class Radio:
    def __init__(self): self.q = np.zeros(0, np.float32); self.active = False
    def play(self, x): self.q = np.concatenate([self.q, np.asarray(x, np.float32)])
    def busy(self): return len(self.q) > 0
    def tick(self, n):
        out = np.zeros(n, np.float32); k = min(n, len(self.q)); out[:k] = self.q[:k]; self.q = self.q[k:]
        self.active = k > 0
        return out

class Path:
    def __init__(self, rng, gain_db=-20, rt60=0.12, noise_dbfs=-70):
        n = max(1, int(rt60 * FS)); t = np.arange(n) / FS
        tail = rng.standard_normal(n) * np.exp(-6.9 * t / max(rt60, 1e-3)); tail[0] = 0.0
        ir = tail / max(np.sqrt(np.sum(tail ** 2)), 1e-12) * 10 ** (-12 / 20); ir[0] = 1.0
        self.ir = ir / np.sqrt(np.sum(ir ** 2)) * 10 ** (gain_db / 20); self.zi = np.zeros(len(ir) - 1); self.rng = rng
        self.nz = 10 ** (noise_dbfs / 20); self.nzi = np.zeros(1)
    def run(self, x):
        y, self.zi = lfilter(self.ir, [1.0], x.astype(np.float64), zi=self.zi)
        w, self.nzi = lfilter([1.0], [1, -0.9], self.rng.standard_normal(len(x)), zi=self.nzi)
        return (y + w * self.nz * np.sqrt(1 - 0.81)).astype(np.float32)

class CMesh:
    def __init__(self, name, me, start_at=0.0, **o):
        self.name, self.me, self.radio, self.logs, self.got, self.sent, self.idents = name, me, Radio(), [], [], [], []
        self.start_at, self.on = start_at, False
        c = MCfg(); L.msh_defaults(C.byref(c))
        for k, v in PHY.items(): setattr(c.link.probe, k, v)
        c.link.amplitude = 0.3; c.link.keyup_tone = 1; c.link.keyup_lead_s = 2.0
        c.link.chunk_bytes = 32; c.link.retries = 3; c.link.gap_s = 1.0; c.link.hang_s = 0.6
        c.node_id = me; c.seed = 1000 + me
        for k, v in o.items(): setattr(c, k, v)
        def play(u, x, n, ident): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); self.idents.append(ident); return 0
        def busy(u): return int(self.radio.busy())
        def log(u, s): self.logs.append(f"{T:7.2f} {self.name} {s.decode()}")
        def deliver(u, d, n, seq, evm): self.got.append(bytes(d[:n]))
        def sent(u, ok): self.sent.append(bool(ok))
        def stream(u, x, n): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); return 0
        def pending(u): return len(self.radio.q)
        self._cb = (PLAY(play), BUSY(busy), LOG(log), DELIVER(deliver), SENT(sent), STREAM(stream), PENDING(pending))
        self.io = Io(*self._cb[:5], None, *self._cb[5:])
        err = C.create_string_buffer(200)
        self.h = L.msh_new(C.byref(c), C.byref(self.io), err, 200)
        if not self.h: raise RuntimeError(err.value.decode())
        self.poll()
    def feed(self, x, muted=False):
        if not self.on: return                              # not powered on yet: deaf and silent
        x = np.ascontiguousarray(x, np.float32); L.msh_feed(self.h, x.ctypes.data_as(C.POINTER(C.c_float)), len(x), int(muted))
    def poll(self):
        if not self.on and T >= self.start_at: L.msh_start(self.h, T); self.on = True
        if self.on: L.msh_poll(self.h, T)
    def send(self, data):
        why = C.create_string_buffer(160)
        if L.msh_send(self.h, data, len(data), T, why, 160) != 0:
            self.logs.append(f"{T:7.2f} {self.name} send refused: {why.value.decode()}"); return False
        return True
    def st(self):
        s = MSt(); L.msh_get(self.h, T, C.byref(s)); return s
    def neighbors(self):
        s = self.st(); return [s.nb_id[i] for i in range(s.n_nb)]
    def free(self): L.msh_free(self.h)

class QtBeacon:
    """Qt's ofdm_only node reduced to its beacon: _send_ofdm_beacon's audio, played once at `at`, and mesh_rx's message
    decode (try_decode_msg over the closed burst) for what it hears."""
    def __init__(self, name, me, at):
        self.name, self.me, self.radio, self.logs, self.at = name, me, Radio(), [], at
        self.cap = np.zeros(0, np.float32); self.heard = []
    def tx(self):
        band = (PHY["f_lo"], PHY["f_hi"])
        a = H.make_msg_audio(FS, MSG_BEACON, 0, bytes([self.me]), band)
        a, _ = H.scale_hs_tx(a, 0.3, FS, is_probe=False, band=band)
        pk = float(np.max(np.abs(a)))
        lead = pk * np.sin(2 * np.pi * 1000.0 * np.arange(int(2.0 * FS)) / FS)
        self.radio.play(np.concatenate([lead, a]))
        self.logs.append(f"{T:7.2f} {self.name} tx OFDM beacon")
    def feed(self, x, muted=False): self.cap = np.concatenate([self.cap, np.zeros_like(x) if muted else x])
    def poll(self):
        if self.at is not None and T >= self.at: self.at = None; self.tx()
    def decode(self):
        with contextlib.redirect_stdout(io.StringIO()):
            got = H.try_decode_msg(self.cap.astype(np.float64), FS, band=(PHY["f_lo"], PHY["f_hi"]))
        if got and got[1] == MSG_BEACON and got[3][:1] != bytes([self.me]):
            self.heard.append(got[3][0]); self.logs.append(f"{T:7.2f} {self.name} heard OFDM beacon from {got[3][0]}")
        return got

def run_air(a, b, tmax, done, rng, noise=None):
    """step the two nodes until done() or tmax; `noise` = (t0, t1, dbfs): a foreign carrier on both receivers"""
    global T
    pab, pba = Path(rng), Path(rng)
    n = int(DT * FS)
    while T < tmax:
        ta, tb = a.radio.tick(n), b.radio.tick(n)
        ra, rb = pba.run(tb), pab.run(ta)
        if noise and noise[0] <= T < noise[1]:
            w = (rng.standard_normal(n) * 10 ** (noise[2] / 20)).astype(np.float32); ra = ra + w; rb = rb + w
        a.feed(np.zeros(n, np.float32) if a.radio.active else ra, a.radio.active)
        b.feed(np.zeros(n, np.float32) if b.radio.active else rb, b.radio.active)
        T += DT
        a.poll(); b.poll()
        if done(): return True
    return False

def logs_of(*xs): return "\n".join("    " + l for l in sorted(sum((x.logs for x in xs), []), key=lambda s: float(s.split()[0])))

def s_beacon_c_c(rng):
    a, b = CMesh("A", 1, auto_link=0), CMesh("B", 2, auto_link=0)
    ok = run_air(a, b, 80.0, lambda: a.neighbors() == [2] and b.neighbors() == [1], rng)
    sa, sb = a.st(), b.st()
    note = f"A heard {a.neighbors()} B heard {b.neighbors()}  beacons tx A {sa.beacons_tx} B {sb.beacons_tx}  at {T:.0f}s"
    ok = ok and all(i == 0 for i in a.idents + b.idents)            # _send_ofdm_beacon: session.play(audio, ident=False)
    return ok, note, (a, b)

def s_beacon_qt_c(rng):
    a, b = QtBeacon("Q", 1, at=3.0), CMesh("B", 2, auto_link=0, beacon=0)
    ok = run_air(a, b, 30.0, lambda: b.neighbors() == [1], rng)
    return ok, f"C heard {b.neighbors()} at {T:.0f}s", (a, b)

def s_beacon_c_qt(rng):
    a, b = CMesh("A", 1, auto_link=0, first_beacon_s=0.0), QtBeacon("Q", 2, at=None)
    run_air(a, b, 20.0, lambda: a.st().beacons_tx > 0 and not a.radio.busy() and T > 8.0, rng)
    got = b.decode()
    ok = bool(got) and got[1] == MSG_BEACON and got[3] == bytes([1])
    return ok, f"Qt try_decode_msg: {got and (got[1], got[3].hex())}", (a, b)

def s_beacon_busy(rng):
    """carrier sense: a carrier on the air from 0 to 40 s holds the first beacon (due at 2 s for node 2) until it ends"""
    a, b = CMesh("A", 1, auto_link=0, beacon=0), CMesh("B", 2, auto_link=0, first_beacon_s=0.0)
    first = [None]
    def done():
        if first[0] is None and b.st().beacons_tx: first[0] = T
        return a.neighbors() == [2]
    ok = run_air(a, b, 70.0, done, rng, noise=(0.0, 40.0, -30.0))
    ok = ok and first[0] is not None and first[0] >= 40.0
    return ok, f"B's first beacon at {first[0]}s (carrier until 40 s), A heard {a.neighbors()}", (a, b)

def s_text_c_c(rng):
    """the GUI's mesh: beacons, the lower id handshakes the arq link to its best neighbour, TEXT both ways"""
    a, b = CMesh("A", 1), CMesh("B", 2)
    msg_a, msg_b = b"ofdm_only mesh " + b"y" * 48, b"and back " + b"z" * 30
    stage = [0]
    def done():
        sa = a.st()
        if stage[0] == 0 and a.neighbors() == [2]:
            if a.send(msg_a): stage[0] = 1
        elif stage[0] == 1 and b"".join(b.got) == msg_a and a.sent:
            if b.send(msg_b): stage[0] = 2
        elif stage[0] == 2 and b"".join(a.got) == msg_b and b.sent:
            return True
        return False
    ok = run_air(a, b, 500.0, done, rng)
    sa, sb = a.st(), b.st()
    ok = ok and all(a.sent) and all(b.sent) and sa.initiator == 1 and sb.initiator == 0 and sa.peer == 2 and sb.peer == 1
    return ok, (f"stage {stage[0]} at {T:.0f}s  A->B {len(b''.join(b.got))}/{len(msg_a)} B  B->A {len(b''.join(a.got))}/{len(msg_b)} B"
                f"  sent A {a.sent} B {b.sent}  links A {sa.links_made} B {sb.links_made}"), (a, b)

def text_both_ways(a, b, rng, tmax=500.0):
    msg_a, msg_b = b"ofdm_only mesh " + b"y" * 48, b"and back " + b"z" * 30
    stage = [0]
    def done():
        if stage[0] == 0 and a.neighbors() == [2]:
            if a.send(msg_a): stage[0] = 1
        elif stage[0] == 1 and b"".join(b.got) == msg_a and a.sent:
            if b.send(msg_b): stage[0] = 2
        elif stage[0] == 2 and b"".join(a.got) == msg_b and b.sent:
            return True
        return False
    ok = run_air(a, b, tmax, done, rng)
    sa, sb = a.st(), b.st()
    ok = ok and all(a.sent) and all(b.sent)
    return ok, (f"stage {stage[0]} at {T:.0f}s  A->B {len(b''.join(b.got))}/{len(msg_a)} B  B->A {len(b''.join(a.got))}/{len(msg_b)} B"
                f"  sent A {a.sent} B {b.sent}  beacons tx A {sa.beacons_tx} B {sb.beacons_tx}  links A {sa.links_made} B {sb.links_made}")

def s_late_start(rng):
    """node 1 hears node 2 before its own first beacon is due: it answers with a beacon before it handshakes, or node 2
    (which never heard it) opens no responder and node 1's handshake is busy air that also holds its beacon back"""
    a, b = CMesh("A", 1, start_at=1.0, first_beacon_s=600.0), CMesh("B", 2, first_beacon_s=0.0)
    ok, note = text_both_ways(a, b, rng)
    return ok and b.neighbors() == [1], note, (a, b)

def s_deaf_start(rng):
    """node 2's only beacon airs before node 1 is powered on; node 1's beacon is new to node 2, which answers it, so node 1
    learns of node 2 within seconds instead of at node 2's next beacon (beacon_max_s away)"""
    a, b = CMesh("A", 1, start_at=12.0, first_beacon_s=0.0), CMesh("B", 2, first_beacon_s=0.0)
    ok, note = text_both_ways(a, b, rng, tmax=200.0)
    return ok, note, (a, b)

SCEN = {"beacon-c-c": s_beacon_c_c, "beacon-qt-c": s_beacon_qt_c, "beacon-c-qt": s_beacon_c_qt,
        "beacon-busy-c-c": s_beacon_busy, "text-c-c": s_text_c_c,
        "late-start-c-c": s_late_start, "deaf-start-c-c": s_deaf_start}

def run(name):
    global T
    T = 0.0
    wall = time.time()
    ok, note, nodes = SCEN[name](np.random.default_rng(abs(hash(name)) % 2 ** 32))
    print(f"{name:18s} {'PASS' if ok else 'FAIL'}  {note}  wall {time.time() - wall:.0f}s")
    if not ok or os.environ.get("MSH_VERBOSE"): print(logs_of(*nodes))
    for x in nodes:
        if isinstance(x, CMesh): x.free()
    return ok

names = sys.argv[2:] or list(SCEN)
res = [run(nm) for nm in names]
print("PASS" if all(res) else f"{res.count(False)} FAILED")
sys.exit(0 if all(res) else 1)
