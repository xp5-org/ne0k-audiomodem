"""mesh.c (the c89 ofdm_only mesh node) in virtual time: beacons, the neighbour table, carrier sense, the auto link.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -pedantic -Wall -Wno-long-long -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544 -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o $SP/mesh.so mesh.c hs_link.c batstore.c cca.c fftc.c hs_msg.c hs_dec.c hs_probe.c hs_wire.c ql_frame.c dx_filt.c dx_ec.c mel.c $O/ofdm_fdd.c $O/ofdm_hs.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    /usr/bin/python3 regress/mesh_regress.py $SP/mesh.so [scenario ...]

Two or three nodes share a simulated channel (gain, room reverb, room noise; a node's capture is muted while it
transmits).  The Qt side is the reference's own message codec: Qt's _send_ofdm_beacon audio (make_msg_audio MSG_BEACON,
scale_hs_tx, keyup) and mesh_rx's try_decode_msg, and the same for MeshNode's BLOCKOUT_REQ / BLOCKOUT_END broadcasts.
Exit 0 = every scenario passed."""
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
MSG_BO_REQ, MSG_BO_END = 8, 9
BO_ROLE = {"off": 0, "announce": 1, "reply": 2}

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
                ("schedule_boost_db", C.c_double), ("bcast_rx", C.c_int), ("rl_cap", C.c_int), ("power_save", C.c_int),
                ("rl_auto", C.c_int), ("rl_auto_bits", C.c_int), ("fade_misses", C.c_int), ("frame_ms", C.c_double),
                ("frame_max_ms", C.c_double), ("frame_min_bytes", C.c_int),
                ("probe_burst_s", C.c_double), ("half_reprobe", C.c_int)]
class MCfg(C.Structure):
    _fields_ = [("link", Cfg), ("node_id", C.c_int), ("mesh_dst", C.c_int), ("rx_host", C.c_int), ("role", C.c_int),
                ("beacon", C.c_int), ("auto_link", C.c_int), ("beacon_min_s", C.c_double), ("beacon_max_s", C.c_double),
                ("first_beacon_s", C.c_double), ("seed", C.c_ulong), ("blockout_role", C.c_int), ("blockout_peer", C.c_int),
                ("blockout_at_s", C.c_double), ("blockout_duration_s", C.c_double), ("blockout_go_file", C.c_char * 208),
                ("blockout_payload", C.c_char * 256), ("airtime_windows", C.c_int), ("hs_slots", C.c_int),
                ("hs_window_s", C.c_double), ("hs_guard_s", C.c_double), ("hs_init_offset_s", C.c_double),
                ("wall_off", C.c_double), ("plane", C.c_int), ("hop_limit", C.c_int), ("retries", C.c_int),
                ("cw_slots", C.c_int), ("cw_max_slots", C.c_int), ("slot_s", C.c_double), ("ack_stagger_s", C.c_double),
                ("id_slot_s", C.c_double), ("tx_tail_s", C.c_double), ("settle_s", C.c_double), ("link_idle_s", C.c_double),
                ("announce_round", C.c_int), ("announce_bat_mode", C.c_int), ("announce_bat_turn_s", C.c_double),
                ("announce_cycle_s", C.c_double)]
class MSt(C.Structure):
    _fields_ = ([("n_nb", C.c_int), ("nb_id", C.c_int * 16), ("nb_t", C.c_double * 16), ("beacons_tx", C.c_int),
                ("beacons_rx", C.c_int), ("bursts", C.c_int), ("msgs", C.c_int), ("peer", C.c_int), ("link_state", C.c_int),
                ("initiator", C.c_int), ("links_made", C.c_int), ("tx_count", C.c_int), ("rx_count", C.c_int),
                ("pending", C.c_int), ("next_beacon_in", C.c_double), ("bo_active", C.c_int), ("bo_muted", C.c_int),
                ("bo_participant", C.c_int), ("bo_peer", C.c_int), ("bo_left", C.c_double), ("bo_req_tx", C.c_int),
                ("bo_end_tx", C.c_int), ("bo_req_rx", C.c_int), ("bo_end_rx", C.c_int), ("bo_phase", C.c_char_p),
                ("air_slot", C.c_int), ("air_open", C.c_int), ("air_wait_s", C.c_double), ("n_links", C.c_int),
                ("lk_peer", C.c_int * 14), ("lk_init", C.c_int * 14), ("lk_state", C.c_int * 14), ("plane", C.c_int)]
                + [(k, C.c_int) for k in ("bc_tx", "bc_rx", "bc_relayed", "bc_acks_tx", "bc_acks_rx", "bc_retries", "bc_dups",
                                          "bc_cancelled", "bc_queued")]
                + [("an_phase", C.c_char_p), ("an_known", C.c_int), ("an_go", C.c_int), ("an_tx", C.c_int), ("an_rx", C.c_int),
                   ("an_turn", C.c_int), ("an_data_who", C.c_int), ("an_data_left", C.c_double)])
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
                ("stream", STREAM), ("tx_pending", PENDING), ("bcast", BCAST), ("ident", C.c_void_p)]
L.msh_defaults.argtypes = [C.POINTER(MCfg)]
L.msh_new.restype = C.c_void_p; L.msh_new.argtypes = [C.POINTER(MCfg), C.POINTER(Io), C.c_char_p, C.c_int]
L.msh_free.argtypes = [C.c_void_p]
L.msh_start.argtypes = [C.c_void_p, C.c_double]
L.msh_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int]
L.msh_poll.argtypes = [C.c_void_p, C.c_double]
L.msh_send.argtypes = [C.c_void_p, C.c_int, C.c_char_p, C.c_int, C.c_double, C.c_char_p, C.c_int]
L.msh_get.argtypes = [C.c_void_p, C.c_double, C.POINTER(MSt)]
L.msh_best_neighbor.argtypes = [C.c_void_p, C.c_double]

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

IDN_DUE = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_char), C.c_int)
IDN_HEARD = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
IDN_CALL = {"A": b"VK2ABC/P1234", "B": b"N0CALL", "C": b"K1ABC/MM"}

class CMesh:
    def __init__(self, name, me, start_at=0.0, idn=None, **o):
        self.name, self.me, self.radio, self.logs, self.got, self.sent, self.idents = name, me, Radio(), [], [], [], []
        self.pages = []                                     # broadcast plane: (origin, data) as delivered
        self.start_at, self.on = start_at, False
        c = MCfg(); L.msh_defaults(C.byref(c))
        for k, v in PHY.items(): setattr(c.link.probe, k, v)
        c.link.amplitude = 0.3; c.link.keyup_tone = 1; c.link.keyup_lead_s = 2.0
        c.link.chunk_bytes = 32; c.link.retries = 3; c.link.gap_s = 1.0; c.link.hang_s = 0.6
        c.node_id = me; c.seed = 1000 + me
        for k, v in LINK_KW.items(): setattr(c.link, k, v)
        for k, v in o.items(): setattr(c, k, v)
        def play(u, x, n, ident): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); self.idents.append(ident); return 0
        def busy(u): return int(self.radio.busy())
        def log(u, s): self.logs.append(f"{T:7.2f} {self.name} {s.decode()}")
        def deliver(u, d, n, seq, evm): self.got.append(bytes(d[:n]))
        def sent(u, ok): self.sent.append(bool(ok))
        def stream(u, x, n): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); return 0
        def pending(u): return len(self.radio.q)
        def bcast(u, src, seq, d, n): self.pages.append((src, bytes(d[:n]))); self.got.append(bytes(d[:n]))
        self._cb = (PLAY(play), BUSY(busy), LOG(log), DELIVER(deliver), SENT(sent), STREAM(stream), PENDING(pending), BCAST(bcast))
        self.io = Io(*self._cb[:5], None, *self._cb[5:])
        err = C.create_string_buffer(200)
        self.h = L.msh_new(C.byref(c), C.byref(self.io), err, 200)
        if not self.h: raise RuntimeError(err.value.decode())
        self.idn_sent, self.idn_heard = 0, []           # in-frame station IDs framed / heard
        if idn:                                        # main.c hs_id_frame: an in-frame ID every idn s, on every mesh link
            self.idn_next = 0.0
            def due(u, call, take):
                if T < self.idn_next: return 0
                cs = IDN_CALL[self.name]; C.memmove(call, cs + b"\0", len(cs) + 1)
                if take: self.idn_next = T + idn; self.idn_sent += 1
                return len(cs)
            def heard(u, call): self.idn_heard.append(call.decode())
            self._cb3 = (IDN_DUE(due), IDN_HEARD(heard))
            L.msh_set_ident_frame(self.h, self._cb3[0], self._cb3[1], None)
        self.poll()
    def feed(self, x, muted=False):
        if not self.on: return                              # not powered on yet: deaf and silent
        x = np.ascontiguousarray(x, np.float32); L.msh_feed(self.h, x.ctypes.data_as(C.POINTER(C.c_float)), len(x), int(muted))
    def poll(self):
        if not self.on and T >= self.start_at: L.msh_start(self.h, T); self.on = True
        if self.on: L.msh_poll(self.h, T)
    def send(self, data, dst=-1):
        why = C.create_string_buffer(160)
        if L.msh_send(self.h, dst, data, len(data), T, why, 160) != 0:
            self.logs.append(f"{T:7.2f} {self.name} send refused: {why.value.decode()}"); return False
        return True
    def st(self):
        s = MSt(); L.msh_get(self.h, T, C.byref(s)); return s
    def links(self):
        """{peer: state} for every link kept, 1 = HSL_UP"""
        s = self.st(); return {s.lk_peer[i]: s.lk_state[i] for i in range(s.n_links)}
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

class QtMsg(QtBeacon):
    """Qt's MeshNode broadcast of any message (_announce_blockout / end_blockout / _send_ofdm_beacon audio): `plan` is a
    list of (at, mtype, body), each played once; what it hears is decoded with try_decode_msg."""
    def __init__(self, name, me, plan):
        super().__init__(name, me, None); self.plan = list(plan)
    def poll(self):
        while self.plan and T >= self.plan[0][0]:
            _, mt, body = self.plan.pop(0)
            band = (PHY["f_lo"], PHY["f_hi"])
            a = H.make_msg_audio(FS, mt, 0, body, band)
            a, _ = H.scale_hs_tx(a, 0.3, FS, is_probe=False, band=band)
            pk = float(np.max(np.abs(a)))
            self.radio.play(np.concatenate([pk * np.sin(2 * np.pi * 1000.0 * np.arange(int(2.0 * FS)) / FS), a]))
            self.logs.append(f"{T:7.2f} {self.name} tx msg {mt} {body.hex()}")

PATH_KW, LINK_KW = {}, {}

def quiet(fn):
    """every path 45 dB down, about -65 dBFS, under carrier_db -55, and ofdm.power_save off on both halves: no key-up
    lead, which the preamble scan cannot hear as carrier"""
    def q(rng):
        PATH_KW.update(gain_db=-45, noise_dbfs=-90); LINK_KW.update(keyup_tone=0)
        try: return fn(rng)
        finally: PATH_KW.clear(); LINK_KW.clear()
    return q

def run_airn(nodes, tmax, done, rng):
    """N nodes on one channel: each hears every other node through its own path, muted while it transmits"""
    global T
    paths = {(i, j): Path(rng, **PATH_KW) for i in range(len(nodes)) for j in range(len(nodes)) if i != j}
    n = int(DT * FS)
    while T < tmax:
        tx = [x.radio.tick(n) for x in nodes]
        for j, x in enumerate(nodes):
            r = np.zeros(n, np.float32)
            for i in range(len(nodes)):
                if i != j: r = r + paths[(i, j)].run(tx[i])
            x.feed(np.zeros(n, np.float32) if x.radio.active else r, x.radio.active)
        T += DT
        for x in nodes: x.poll()
        if done(): return True
    return False

def run_air(a, b, tmax, done, rng, noise=None):
    """step the two nodes until done() or tmax; `noise` = (t0, t1, dbfs): a foreign carrier on both receivers"""
    global T
    pab, pba = Path(rng, **PATH_KW), Path(rng, **PATH_KW)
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

def bo_node(name, me, role="off", peer=0, at=10.0, dur=240.0, payload=b"blockout-demo-payload", go="", **o):
    c = CMesh(name, me, auto_link=0, blockout_role=BO_ROLE[role], blockout_peer=peer, blockout_at_s=at,
              blockout_duration_s=dur, blockout_payload=payload, blockout_go_file=go.encode(), **o)
    return c

def has(x, frag): return any(frag in l for l in x.logs)

def qt_airtime(clock, **kw):
    """mesh_mac.Airtime, Qt's own, on a given clock"""
    import importlib.util
    f = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "ne0k-pyqt6-gui" / "modemgui" / "engine" / "mesh_mac.py")
    sp = importlib.util.spec_from_file_location("qt_mesh_mac", f); mm = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(mm)
    return mm.Airtime(clock=clock, **kw)

AIR = dict(hs_window_s=60.0, hs_slots=4, hs_guard_s=20.0, hs_init_offset_s=6.0)

def first_log_t(x, frag):
    for l in x.logs:
        if frag in l: return float(l.split()[0])
    return None

def s_airtime_math(rng):
    """the window, open flag and wait the c89 node reports for its pair match Qt's Airtime at every second of two cycles,
    for both ends of two pairs and one end of two more; mesh_dst 0 means the best neighbour, so no node names 0"""
    global T
    bad, n = [], 0
    for me, dst in ((1, 2), (2, 1), (3, 9), (9, 3), (0, 15), (15, 4)):
        for off in (0.0, 1234.5):
            x = CMesh("X", me, auto_link=0, beacon=0, mesh_dst=dst, airtime_windows=1, wall_off=off, **AIR)
            qa = qt_airtime(lambda: T + off, window_s=AIR["hs_window_s"], slots=AIR["hs_slots"],
                            guard_s=AIR["hs_guard_s"], init_offset_s=AIR["hs_init_offset_s"])
            for t in range(0, 2 * 240):
                T = float(t) + 0.25
                s = x.st(); n += 1
                want = (qa.slot(me, dst), int(qa.open(me, dst)), qa.wait_s(me, dst, me < dst))
                got = (s.air_slot, s.air_open, s.air_wait_s)
                if got[:2] != want[:2] or abs(got[2] - want[2]) > 1e-6:
                    bad.append(f"{me}-{dst} off {off} t {T}: c89 {got} Qt {want}")
            x.free(); x.h = None
    return not bad, f"{n} points, {len(bad)} differ" + ("; " + bad[0] if bad else ""), ()

def s_airtime_c_c(rng):
    """airtime windows on both ends: the pair 1-2 owns slot 2, 120..180 s of a 240 s cycle; the initiator hears its
    neighbour within seconds but handshakes only from 126 s, before 160 s, and TEXT then goes both ways"""
    a = CMesh("A", 1, airtime_windows=1, **AIR)
    b = CMesh("B", 2, airtime_windows=1, **AIR)
    ok, note = text_both_ways(a, b, rng, tmax=500.0)
    t_hs, t_nb = first_log_t(a, "auto link to 2: initiator"), first_log_t(a, "heard OFDM beacon from 2")
    ok = ok and t_hs is not None and t_nb is not None and t_nb < 60.0 and 126.0 <= t_hs < 160.0 \
        and has(a, "airtime: handshake with 2 waits")
    return ok, f"{note}  neighbour at {t_nb}  handshake at {t_hs}", (a, b)

def s_airtime_gate(rng):
    """only the responder keeps windows, slot 2 = 120..180 s of each 240 s cycle: it acts on no probe heard outside them,
    since a probe outside the pair's window is some other link's, and the link comes up from a probe inside one"""
    a = CMesh("A", 1)
    b = CMesh("B", 2, airtime_windows=1, **AIR)
    up = []
    def done():
        if b.st().link_state == 1 and not up: up.append(T)    # HSL_UP
        return bool(up) and a.st().link_state == 1
    ok = run_air(a, b, 700.0, done, rng)
    rx_t = [float(l.split()[0]) for l in b.logs if "hs rx" in l]
    outside = [t for t in rx_t if not 120.0 <= t % 240.0 <= 180.0]
    t_up = up[0] if up else None
    ok = ok and t_up is not None and 120.0 <= t_up % 240.0 and rx_t and not outside and has(a, "auto link to 2: initiator")
    return ok, (f"B up at {t_up}  B hs rx at {[round(t) for t in rx_t]}  outside its windows {len(outside)}"
                f"  probes from A {sum('hs tx probe' in l for l in a.logs)}  links A {a.st().links_made}"), (a, b)

def s_blockout_c_c_c(rng):
    """two-way window: node 1 announces with node 2 and sends; node 2 replies and ends it; node 3 is muted throughout
    (no beacon of its own while muted), then resumes on node 2's BLOCKOUT_END"""
    pay = b"blockout-demo-payload"
    a = bo_node("A", 1, "announce", peer=2, at=12.0, beacon=0)
    b = bo_node("B", 2, "reply", peer=1, beacon=0)
    c = CMesh("C", 3, auto_link=0, first_beacon_s=0.0, beacon_min_s=40.0, beacon_max_s=40.0)   # first beacon clear of the REQ
    mute = [None, None]; c_tx_muted = [0]; last_tx = [c.st().beacons_tx]
    def done():
        s = c.st()
        if s.bo_muted and mute[0] is None: mute[0] = T
        if mute[0] is not None and mute[1] is None and not s.bo_muted: mute[1] = T
        if s.bo_muted and s.beacons_tx > last_tx[0]: c_tx_muted[0] += 1
        last_tx[0] = s.beacons_tx
        return b"".join(b.got) == pay and b"".join(a.got) == pay and b.st().bo_end_tx > 0 and mute[1] is not None
    ok = run_airn([a, b, c], 700.0, done, rng)
    sa, sb, sc = a.st(), b.st(), c.st()
    ok = (ok and sa.bo_req_tx >= 1 and sb.bo_req_rx >= 1 and sc.bo_req_rx >= 1 and sc.bo_end_rx >= 1 and c_tx_muted[0] == 0
          and has(c, "overheard blockout 1<->2") and has(c, "blockout end (from 2): resuming")
          and has(b, "blockout with 1: window") and has(b, "blockout end sent") and not sa.bo_active and not sc.bo_active)
    return ok, (f"at {T:.0f}s  A->B {len(b''.join(b.got))}/{len(pay)} B->A {len(b''.join(a.got))}/{len(pay)}  REQ tx {sa.bo_req_tx}"
                f"  END tx B {sb.bo_end_tx}  C muted {mute[0]}..{mute[1]} beacons while muted {c_tx_muted[0]}"
                f"  phases A {sa.bo_phase.decode()} B {sb.bo_phase.decode()}"), (a, b, c)

def s_blockout_qt_c(rng):
    """Qt's BLOCKOUT_REQ (announcer 5, peer 6, 60 s) mutes a c89 bystander, which holds its beacon; Qt's END resumes it"""
    q = QtMsg("Q", 5, [(3.0, MSG_BO_REQ, bytes([5, 6]) + (600).to_bytes(2, "little")), (25.0, MSG_BO_END, bytes([5]))])
    c = CMesh("C", 3, auto_link=0, first_beacon_s=600.0)
    seen = {}
    def done():
        s = c.st()
        if s.bo_muted and "mute" not in seen: seen["mute"] = (T, s.bo_left)
        if "mute" in seen and not s.bo_muted and "end" not in seen: seen["end"] = T
        return "end" in seen
    ok = run_air(q, c, 45.0, done, rng)
    ok = ok and has(c, "overheard blockout 5<->6: muting 60s") and has(c, "blockout end (from 5): resuming") \
        and 50.0 < seen["mute"][1] <= 60.0 and seen["end"] >= 25.0
    return ok, f"muted at {seen.get('mute')} (t, s left), resumed at {seen.get('end')}", (q, c)

def s_blockout_c_qt(rng):
    """the c89 announcer's BLOCKOUT_REQ, and a replier's BLOCKOUT_END, are the bytes Qt's try_decode_msg reads"""
    a = bo_node("A", 1, "announce", peer=7, at=1.0, dur=123.4, beacon=0)
    q = QtMsg("Q", 7, [])
    run_air(a, q, 14.0, lambda: a.st().bo_req_tx > 0 and not a.radio.busy() and T > 2.0, rng)
    got = q.decode()
    ok1 = bool(got) and got[1] == MSG_BO_REQ and got[3][:4] == bytes([1, 7]) + (1234).to_bytes(2, "little")
    L.msh_free(a.h); a.h = None
    global T
    T = 0.0
    b = bo_node("B", 2, "reply", peer=9, beacon=0)
    q2 = QtMsg("Q2", 9, [(1.0, MSG_BO_REQ, bytes([9, 2]) + (900).to_bytes(2, "little"))])
    ok2 = run_air(q2, b, 14.0, lambda: b.st().bo_participant == 1 and b.st().peer == 9, rng)
    ok2 = ok2 and has(b, "blockout with 9: window 90s") and has(b, "blockout link to 9: responder, listening")
    return ok1 and ok2, f"REQ to Qt: {got and (got[1], got[3].hex())}; c89 joined Qt's window with a responder link: {ok2}", (a, q, q2, b)

def s_blockout_gofile(rng):
    """blockout_go_file: the announce waits for the file (made at 15 s), not for blockout_at_s (1 s)"""
    import tempfile
    gf = os.path.join(tempfile.mkdtemp(prefix="msh_go_"), "go")
    a = bo_node("A", 1, "announce", peer=2, at=1.0, go=gf, beacon=0)
    b = CMesh("B", 2, auto_link=0, beacon=0)
    first = [None]
    def done():
        if T >= 15.0 and not os.path.exists(gf): open(gf, "w").close()
        if first[0] is None and a.st().bo_req_tx: first[0] = T
        return b.st().bo_participant == 1
    ok = run_air(a, b, 40.0, done, rng)
    ok = ok and first[0] is not None and first[0] >= 15.0
    return ok, f"first REQ at {first[0]}s (file at 15 s), B participant {b.st().bo_participant}", (a, b)

def s_blockout_noreply(rng):
    """the peer takes the payload but never replies: the announcer's listener times out and it ends the window itself"""
    pay = b"one way only"
    a = bo_node("A", 1, "announce", peer=2, at=5.0, payload=pay, beacon=0)
    b = CMesh("B", 2, auto_link=0, beacon=0)
    ok = run_airn([a, b], 600.0, lambda: has(a, "blockout: no reply from 2 -- ending the window") and a.st().bo_end_tx > 0
                  and b.st().bo_end_rx > 0, rng)
    ok = ok and b"".join(b.got) == pay and b.st().bo_end_rx >= 1 and not b.st().bo_active
    return ok, f"at {T:.0f}s B got {b''.join(b.got)!r}, A END tx {a.st().bo_end_tx}, B END rx {b.st().bo_end_rx}", (a, b)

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

def s_text_idn(rng):
    """text-c-c with in-frame station IDs: each end's DATA on the mesh link carries its IDN1 frame ahead of it"""
    a, b = CMesh("A", 1, idn=2.0), CMesh("B", 2, idn=2.0)
    ok, note = text_both_ways(a, b, rng)
    ok = ok and "N0CALL" in a.idn_heard and "VK2ABC/P1234" in b.idn_heard
    return ok, note + f"  in-frame IDs: A framed {a.idn_sent} heard {a.idn_heard[:2]}, B framed {b.idn_sent} heard {b.idn_heard[:2]}", (a, b)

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

def s_stale_neighbour(rng):
    """appconfig.mesh_dst: a neighbour the table lists stays the destination after 3 * beacon_max_s of silence, node 0
    included, and only an empty table refuses a send"""
    global T
    a = CMesh("A", 1, auto_link=0, beacon_min_s=10.0, beacon_max_s=10.0)
    b = CMesh("B", 0, auto_link=0)
    ok = run_air(a, b, 80.0, lambda: 0 in a.neighbors(), rng)
    live = L.msh_best_neighbor(a.h, T)
    T += 3 * 10.0 + 5.0                                     # B gone quiet: nothing heard inside the live window
    stale = L.msh_best_neighbor(a.h, T)
    sent = a.send(b"hi")
    lone = CMesh("C", 3, auto_link=0); lone.poll()
    empty, refused = L.msh_best_neighbor(lone.h, T), not lone.send(b"hi")
    lone.free()
    ok = ok and live == 0 and stale == 0 and sent and empty == -1 and refused
    return ok, f"best live {live} stale {stale} send {sent}; empty table {empty} refused {refused}", (a, b)

def mesh3(rng, tmax, **o):
    """three nodes that all hear each other, one OFDM link per peer: every node keeps an up link to both others, then
    TEXT goes 1->2, 1->3, 3->2 and 2->1, each on its own pair's link"""
    xs = [CMesh(nm, me, **o) for nm, me in (("A", 1), ("B", 2), ("C", 3))]
    plan = [(0, 2, b"one to two " + b"a" * 40), (0, 3, b"one to three " + b"b" * 30), (2, 2, b"three to two " + b"c" * 20),
            (1, 1, b"two to one " + b"d" * 10)]
    stage, t_up = [0], [None]
    got0 = {}
    def done():
        if t_up[0] is None:
            if all(sorted(k for k, v in x.links().items() if v == 1) == sorted({1, 2, 3} - {x.me}) for x in xs): t_up[0] = T
            else: return False
        if stage[0] == len(plan): return True
        i, dst, msg = plan[stage[0]]
        src, rx = xs[i], xs[dst - 1]
        if stage[0] not in got0:
            got0[stage[0]] = (len(rx.got), len(src.sent))
            if not src.send(msg, dst): del got0[stage[0]]
            return False
        g, sn = got0[stage[0]]
        if b"".join(rx.got[g:]) == msg and len(src.sent) > sn:
            stage[0] += 1
        return False
    ok = run_airn(xs, tmax, done, rng)
    others = [b"".join(x.got) for x in xs]
    ok = ok and all(all(x.sent) for x in xs)
    lk = "  ".join(f"{x.name} {x.links()}" for x in xs)
    return ok, (f"all links up at {t_up[0]}  stage {stage[0]}/{len(plan)} at {T:.0f}s  sent "
                f"{[x.sent for x in xs]}  links {lk}  made {[x.st().links_made for x in xs]}"), tuple(xs)

AIR3 = dict(hs_window_s=60.0, hs_slots=5, hs_guard_s=20.0, hs_init_offset_s=6.0)   # pairs 1-2, 1-3, 2-3 own slots 3, 4, 0

def s_mesh3_air(rng): return mesh3(rng, 1500.0, airtime_windows=1, **AIR3)
def s_mesh3_plain(rng): return mesh3(rng, 1500.0)

def run_airm(nodes, tmax, done, rng, hear=None, gain_db=-20.0, noise_dbfs=-70.0):
    """N nodes on one channel through flat paths, cheap enough for 15 nodes; hear[j] = the indexes node j hears,
    None = every other node"""
    global T
    g, nz, n = 10 ** (gain_db / 20), 10 ** (noise_dbfs / 20), int(DT * FS)
    hear = hear or [[i for i in range(len(nodes)) if i != j] for j in range(len(nodes))]
    while T < tmax:
        tx = [x.radio.tick(n) for x in nodes]
        for j, x in enumerate(nodes):
            if x.radio.active: x.feed(np.zeros(n, np.float32), True); continue
            r = (rng.standard_normal(n) * nz).astype(np.float32)
            for i in hear[j]:
                if nodes[i].radio.active: r = r + g * tx[i]
            x.feed(r, False)
        T += DT
        for x in nodes: x.poll()
        if done(): return True
    return False

BC = dict(plane=1)

def bc_run(xs, plan, tmax, rng, runner):
    """plan: (sender index, dst id, message); each node sends its own items in order, all nodes at once.  Done when
    every item is reported sent and every addressee, every other node for dst 15, holds the message from its origin"""
    todo = [[(d, m) for i, d, m in plan if i == k] for k in range(len(xs))]
    t_done = [None]
    def holds(rx, src, m): return m in b"".join(d for o, d in rx.pages if o == src.me)
    def delivered():
        for i, d, m in plan:
            for rx in xs:
                if rx is xs[i] or (d != 15 and rx.me != d): continue
                if not holds(rx, xs[i], m): return False
        return True
    def done():
        for k, x in enumerate(xs):
            if todo[k] and not x.st().pending:
                d, m = todo[k].pop(0)
                x.send(m, d)
        if any(todo) or any(x.st().pending for x in xs): return False
        if delivered(): t_done[0] = T; return True
        return False
    ok = runner(xs, tmax, done, rng)
    want = [sum(1 for i, d, m in plan if i == k) for k in range(len(xs))]
    ok = ok and all(len(x.sent) == w and all(x.sent) for x, w in zip(xs, want))
    st = [x.st() for x in xs]
    tot = lambda k: sum(getattr(s, k) for s in st)
    return ok, (f"done at {t_done[0]}  frames tx {tot('bc_tx')} relayed {tot('bc_relayed')} acks {tot('bc_acks_tx')}"
                f"  retries {tot('bc_retries')} cancelled {tot('bc_cancelled')} dups {tot('bc_dups')}"
                f"  beacons {tot('beacons_tx')}  sent {[x.sent for x in xs]}"), tuple(xs)

def s_bcast3(rng):
    xs = [CMesh(nm, me, **BC) for nm, me in (("A", 1), ("B", 2), ("C", 3))]
    plan = [(0, 2, b"one to two " + b"a" * 49), (0, 15, b"one to all " + b"b" * 29), (2, 2, b"three to two " + b"c" * 17),
            (1, 1, b"two to one, two frames " + bytes(range(65, 91)) * 7)]
    return bc_run(xs, plan, 900.0, rng, run_airn)

def s_bcast15(rng, **o):
    """15 nodes that all hear each other: each sends one broadcast and one unicast to the next node, all at once"""
    xs = [CMesh(chr(65 + me), me, **BC, **o) for me in range(0, 15)]     # ids 0..14: 15 is every node
    plan = [(k, 15, b"hello all from %d" % x.me) for k, x in enumerate(xs)]
    plan += [(k, xs[(k + 1) % len(xs)].me, b"to %d from %d" % (xs[(k + 1) % len(xs)].me, x.me)) for k, x in enumerate(xs)]
    return bc_run(xs, plan, 3600.0, rng, run_airm)

def s_bcast2(rng):
    xs = [CMesh(nm, me, **BC) for nm, me in (("A", 1), ("B", 2))]
    return bc_run(xs, [(0, 2, b"one to two"), (1, 1, b"two to one")], 600.0, rng, run_airn)

def s_bcast_line(rng):
    """1 - 2 - 3 - 4: each node hears only its neighbours; a unicast and its ACK cross two relays"""
    xs = [CMesh(nm, me, **BC) for nm, me in (("A", 1), ("B", 2), ("C", 3), ("D", 4))]
    hear = [[1], [0, 2], [1, 3], [2]]
    plan = [(0, 4, b"one to four over two relays"), (3, 15, b"four to all")]
    return bc_run(xs, plan, 1800.0, rng, lambda a, t, d, r: run_airm(a, t, d, r, hear=hear))

ANN = dict(announce_round=1, announce_bat_turn_s=60.0, announce_cycle_s=180.0)

def ann_phases(xs): return "  ".join(f"{x.name} {x.st().an_phase.decode()} go {x.st().an_go}" for x in xs)

def s_announce2(rng):
    """general.announce_round, two nodes: the round, catch-up, the 1-2 BAT turn, then TEXT both ways in the data turns"""
    a, b = CMesh("A", 1, **ANN), CMesh("B", 2, start_at=3.0, **ANN)
    ok, note = text_both_ways(a, b, rng, tmax=900.0)
    sa, sb = a.st(), b.st()
    ok = ok and sa.an_known == 0b110 and sb.an_known == 0b110 and sa.beacons_tx == 0 and sb.beacons_tx == 0 \
        and has(a, "announce: round done") and has(a, "announce: BAT turn with 2 -> link up") and has(b, "announce: data turns")
    return ok, note + f"  known A {sa.an_known:#x} B {sb.an_known:#x}  {ann_phases((a, b))}", (a, b)

def s_announce3(rng):
    """three nodes, pairwise BAT turns by pair 1-2, 1-3, 2-3: every link up from the turns, then TEXT on each pair's link"""
    ok, note, xs = mesh3(rng, 2400.0, **ANN)
    ok = ok and all(has(x, "announce: BAT turns, 3 pairs") for x in xs) and not any(has(x, "tx OFDM beacon") for x in xs)
    return ok, note + "  " + ann_phases(xs), xs

def s_announce_bcast3(rng):
    """announce_bat_mode broadcast, three nodes: one probe each, two reports, the coordinator's confirm, links up on the
    confirmed tables with no handshake, then TEXT on each pair's link"""
    ok, note, xs = mesh3(rng, 2400.0, announce_bat_mode=1, **ANN)
    pre = [has(x, "link up from a saved BAT") for x in xs]
    ok = ok and has(xs[0], "tx BAT confirm") and all(has(x, "announce: broadcast BAT done") for x in xs)
    return ok, note + f"  preset links {pre}  " + ann_phases(xs), xs

def s_idle_reap(rng):
    """general.link_idle_s with auto_link off: the link of a send closes once it has been quiet that long"""
    a, b = CMesh("A", 1, auto_link=0, link_idle_s=30.0), CMesh("B", 2, auto_link=0, link_idle_s=30.0)
    stage = [0]
    def done():
        if stage[0] == 0 and a.neighbors() == [2] and a.send(b"short one", 2): stage[0] = 1
        elif stage[0] == 1 and a.sent: stage[0] = 2; stage.append(T)
        elif stage[0] == 2 and has(a, "closing idle/failed link to 2 (quiet"): stage.append(T); return True
        return False
    ok = run_air(a, b, 600.0, done, rng)
    gap = stage[2] - stage[1] if len(stage) > 2 else None
    ok = ok and all(a.sent) and gap is not None and 28.0 <= gap <= 40.0 and 2 not in a.links()
    return ok, f"sent {a.sent} at {stage[1] if len(stage) > 1 else None}, closed {gap if gap is None else round(gap, 1)} s after", (a, b)

def tail_gap(rng, tail):
    """the broadcast plane: two frames of one send to every node, the second's start after the first's end"""
    xs = [CMesh(nm, me, tx_tail_s=tail, **BC) for nm, me in (("A", 1), ("B", 2))]
    ok, note, _ = bc_run(xs, [(0, 15, b"x" * 200)], 600.0, rng, run_airn)
    tx = [l for l in xs[0].logs if " tx " in l and " to all " in l]
    t = [float(l.split()[0]) for l in tx]
    air = [float(l.split("(")[1].split(" s")[0]) for l in tx]
    return ok, (t[1] - t[0] - air[0]) if len(t) > 1 else None, xs

def s_bcast_tail(rng):
    """general.tx_tail_s on the broadcast plane: the backoff after our own frame starts only after its tail"""
    ok2, g2, xs = tail_gap(rng, 2.0)
    for x in xs: x.free(); x.h = None
    ok8, g8, ys = tail_gap(rng, 12.0)
    ok = ok2 and ok8 and g2 is not None and g8 is not None and g8 >= 12.0 and g8 - g2 >= 8.0
    return ok, f"quiet between own frames: tail 2 s {g2 if g2 is None else round(g2, 1)} s, tail 12 s {g8 if g8 is None else round(g8, 1)} s", ys

SCEN = {"beacon-c-c": s_beacon_c_c, "beacon-qt-c": s_beacon_qt_c, "beacon-c-qt": s_beacon_c_qt,
        "beacon-busy-c-c": s_beacon_busy, "text-c-c": s_text_c_c, "text-idn-c-c": s_text_idn,
        "late-start-c-c": s_late_start, "deaf-start-c-c": s_deaf_start, "stale-neighbour-c-c": s_stale_neighbour,
        "blockout-c-c-c": s_blockout_c_c_c, "blockout-qt-c": s_blockout_qt_c, "blockout-c-qt": s_blockout_c_qt,
        "blockout-gofile-c-c": s_blockout_gofile, "blockout-noreply-c-c": s_blockout_noreply,
        "beacon-quiet-c-c": quiet(s_beacon_c_c), "text-quiet-c-c": quiet(s_text_c_c),
        "blockout-quiet-c-c-c": quiet(s_blockout_c_c_c),
        "airtime-math": s_airtime_math, "airtime-c-c": s_airtime_c_c, "airtime-gate-c-c": s_airtime_gate,
        "mesh3-air-c-c-c": s_mesh3_air, "mesh3-plain-c-c-c": s_mesh3_plain,
        "bcast2-c-c": s_bcast2, "bcast3-c-c-c": s_bcast3, "bcast-line4-c": s_bcast_line, "bcast15-c": s_bcast15,
        "bcast15-nohop-c": lambda rng: s_bcast15(rng, hop_limit=0),
        "announce2-c-c": s_announce2, "announce3-c-c-c": s_announce3, "announce-bcast3-c-c-c": s_announce_bcast3,
        "idle-reap-c-c": s_idle_reap, "bcast-tail-c-c": s_bcast_tail}

def run(name):
    global T
    T = 0.0
    wall = time.time()
    ok, note, nodes = SCEN[name](np.random.default_rng(abs(hash(name)) % 2 ** 32))
    print(f"{name:18s} {'PASS' if ok else 'FAIL'}  {note}  wall {time.time() - wall:.0f}s")
    if not ok or os.environ.get("MSH_VERBOSE"): print(logs_of(*nodes))
    for x in nodes:
        if isinstance(x, CMesh) and x.h: x.free()
    return ok

names = sys.argv[2:] or list(SCEN)
res = [run(nm) for nm in names]
print("PASS" if all(res) else f"{res.count(False)} FAILED")
sys.exit(0 if all(res) else 1)
