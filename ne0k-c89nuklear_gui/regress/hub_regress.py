"""hub.c (the c89 hub & spoke MAC) in virtual time: C nodes on one shared simulated channel.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544 -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -I. -o $SP/hub.so hub.c mel.c hs_link.c batstore.c cca.c fftc.c hs_msg.c hs_dec.c hs_probe.c hs_wire.c ql_frame.c dx_filt.c dx_ec.c $O/ofdm_fdd.c $O/ofdm_hs.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    /usr/bin/python3 regress/hub_regress.py $SP/hub.so [scenario ...]

Every node hears the sum of the others (gain, room reverb, room noise each); a node's capture is muted while it
transmits.  Scenarios:
  hub2       topology hub, 2 nodes: the client joins and is trained, a client page reaches the hub, a hub page (to every
             station: the broadcast table, BACK) reaches the client
  relay3     hub_relay, hub 1 + stations 2 and 3: a page 2 -> 3 is stored by the hub, forwarded in its turn, and the
             source gets DLVR (its send reports delivered); a broadcast from the hub reaches both stations; the hub's
             hub_turn_s 20 is in its POLLs
  norelay3   topology hub, 3 nodes: a client page to another station is refused at once
  sched2     topology hub, 2 nodes, both ends holding the same carrier score (schedule_tx = schedule_rx): a client page
             and a hub page to the client (unicast) ride score steps and are decoded on them
  rlcap2     hub2 with rl_cap on both ends, ofdm.rate_cap robustlink: every message at G = 1, both links report the
             robustlink plane, and the client page and hub broadcast arrive as RobustLink frames of chunk_bytes
  hub2-quiet hub2 with every path 45 dB down, about -65 dBFS, under carrier_db -55: ofdm.power_save off finds the
             messages and frames by their preambles at any level
Exit 0 = every scenario passed."""
import sys, os, time, json, tempfile, ctypes as C, numpy as np
from scipy.signal import lfilter
L = C.CDLL(sys.argv[1])
FS = 48000
DT = 0.05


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


class HCfg(C.Structure):
    _fields_ = [("link", Cfg), ("node_id", C.c_int), ("hub_id", C.c_int), ("n_nodes", C.c_int), ("relay", C.c_int),
                ("turn_s", C.c_double), ("cycle_s", C.c_double), ("page_timeout_s", C.c_double), ("bat_turn_s", C.c_double),
                ("seed", C.c_ulong)]


PLAY = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int)
BUSY = C.CFUNCTYPE(C.c_int, C.c_void_p)
LOG = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
DELIVER = C.CFUNCTYPE(None, C.c_void_p, C.POINTER(C.c_ubyte), C.c_int, C.c_int, C.c_double)
SENT = C.CFUNCTYPE(None, C.c_void_p, C.c_int)
STREAM = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_float), C.c_long)
PENDING = C.CFUNCTYPE(C.c_long, C.c_void_p)
BCAST = C.CFUNCTYPE(None, C.c_void_p, C.c_int, C.c_int, C.POINTER(C.c_ubyte), C.c_int)
PAGE = C.CFUNCTYPE(None, C.c_void_p, C.c_int, C.POINTER(C.c_ubyte), C.c_int)


class Io(C.Structure):
    _fields_ = [("play", PLAY), ("tx_busy", BUSY), ("log", LOG), ("deliver", DELIVER), ("sent", SENT), ("u", C.c_void_p),
                ("stream", STREAM), ("tx_pending", PENDING), ("bcast", BCAST), ("ident", C.c_void_p)]


class HIo(C.Structure):
    _fields_ = [("link", Io), ("page", PAGE)]


class HSt(C.Structure):
    _fields_ = [("is_hub", C.c_int), ("registered", C.c_int), ("n_clients", C.c_int), ("client", C.c_int * 15),
                ("trained", C.c_int * 15), ("link_state", C.c_int), ("held", C.c_int), ("waiting", C.c_int),
                ("pending", C.c_int), ("cycle", C.c_int), ("bcast_bits", C.c_int), ("phase", C.c_char * 16),
                ("tx_msgs", C.c_long), ("rx_msgs", C.c_long), ("page_ok", C.c_long), ("page_fail", C.c_long),
                ("page_rx", C.c_long), ("relay_in", C.c_long), ("relay_ok", C.c_long), ("relay_fail", C.c_long),
                ("bcast_tx", C.c_long), ("overheard", C.c_long), ("msg_air_s", C.c_double), ("slot_s", C.c_double),
                ("origin_refused_rx", C.c_long), ("origin_refused_tx", C.c_long)]


L.hub_defaults.argtypes = [C.POINTER(HCfg)]
L.hub_new.restype = C.c_void_p
L.hub_new.argtypes = [C.POINTER(HCfg), C.POINTER(HIo), C.c_char_p, C.c_int]
L.hub_free.argtypes = [C.c_void_p]
L.hub_start.argtypes = [C.c_void_p, C.c_double]
L.hub_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int]
L.hub_poll.argtypes = [C.c_void_p, C.c_double]
L.hub_send.argtypes = [C.c_void_p, C.c_int, C.c_char_p, C.c_int, C.c_double, C.c_char_p, C.c_int]
L.hub_get.argtypes = [C.c_void_p, C.POINTER(HSt)]

PHY = dict(fs=FS, n_fft=1024, cp_ratio=0.25, f_lo=200.0, f_hi=2700.0, pilot_spacing=8, probe_s=5.0, meas_syms=32,
           margin_db=9.0, max_bits=2, isi_derate=0.0)
T = 0.0
SCORE = os.path.join(tempfile.mkdtemp(prefix="hub_score_"), "score.json")
with open(SCORE, "w") as f:
    json.dump({"version": 1, "name": "hub", "steps": [{"notes": [n]} for n in (60, 64, 67, 72, 67, 64)]}, f)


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
        self.ir = ir / np.sqrt(np.sum(ir ** 2)) * 10 ** (gain_db / 20); self.zi = np.zeros(len(ir) - 1)
    def run(self, x):
        y, self.zi = lfilter(self.ir, [1.0], x.astype(np.float64), zi=self.zi)
        return y


IDN_DUE = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_char), C.c_int)
IDN_HEARD = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
IDN_CALL = {"H1": b"VK2ABC/P1234", "C2": b"N0CALL", "C3": b"K1ABC/MM"}

class CHub:
    def __init__(self, name, me, hub_id, n_nodes, relay, turn_s=60.0, idn=None, **link):
        self.name, self.me, self.radio, self.logs, self.pages, self.sent = name, me, Radio(), [], [], []
        self.idn_sent, self.idn_heard = 0, []           # in-frame station IDs framed / heard
        c = HCfg(); L.hub_defaults(C.byref(c))
        for k, v in PHY.items(): setattr(c.link.probe, k, v)
        c.link.amplitude = 0.3; c.link.keyup_tone = 1; c.link.keyup_lead_s = 2.0
        c.link.chunk_bytes = 32; c.link.retries = 3; c.link.gap_s = 1.0; c.link.hang_s = 0.6
        for k, v in link.items(): setattr(c.link, k, v)
        c.node_id, c.hub_id, c.n_nodes, c.relay = me, hub_id, n_nodes, int(relay)
        c.cycle_s = 10.0; c.turn_s = turn_s; c.page_timeout_s = 600.0; c.seed = 77 + me
        def play(u, x, n, ident): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); return 0
        def busy(u): return int(self.radio.busy())
        def log(u, s): self.logs.append(f"{T:7.2f} {self.name} {s.decode()}")
        def sent(u, ok): self.sent.append(bool(ok))
        def page(u, origin, d, n): self.pages.append((origin, bytes(d[:n])))
        self._cb = (PLAY(play), BUSY(busy), LOG(log), DELIVER(0), SENT(sent), STREAM(0), PENDING(0), BCAST(0), PAGE(page))
        self.io = HIo(Io(self._cb[0], self._cb[1], self._cb[2], self._cb[3], self._cb[4], None, self._cb[5], self._cb[6],
                         self._cb[7]), self._cb[8])
        err = C.create_string_buffer(200)
        self.h = L.hub_new(C.byref(c), C.byref(self.io), err, 200)
        if not self.h: raise RuntimeError(err.value.decode())
        if idn:                                        # main.c hs_id_frame: an in-frame ID every idn s, on every hub link
            self.idn_next = 0.0
            def due(u, call, take):
                if T < self.idn_next: return 0
                cs = IDN_CALL[self.name]; C.memmove(call, cs + b"\0", len(cs) + 1)
                if take: self.idn_next = T + idn; self.idn_sent += 1
                return len(cs)
            def heard(u, call): self.idn_heard.append(call.decode())
            self._cb3 = (IDN_DUE(due), IDN_HEARD(heard))
            L.hub_set_ident_frame(self.h, self._cb3[0], self._cb3[1], None)
        L.hub_start(self.h, T)
    def feed(self, x, muted):
        x = np.ascontiguousarray(x, np.float32); L.hub_feed(self.h, x.ctypes.data_as(C.POINTER(C.c_float)), len(x), int(muted))
    def poll(self): L.hub_poll(self.h, T)
    def send(self, dst, data):
        why = C.create_string_buffer(160)
        if L.hub_send(self.h, dst, data, len(data), T, why, 160) != 0:
            self.logs.append(f"{T:7.2f} {self.name} send refused: {why.value.decode()}"); return False
        return True
    def st(self):
        s = HSt(); L.hub_get(self.h, C.byref(s)); return s
    def logged(self, pat): return any(pat in l for l in self.logs)


PATH_KW = {}            # hub2-quiet: every path 45 dB down, about -65 dBFS, under carrier_db -55
NOISE = [-70.0]


def run(nodes, rng, until, tmax):
    """Step the shared channel until until() is true or tmax; returns the time it took"""
    global T
    n = int(DT * FS)
    paths = {(a.name, b.name): Path(rng, **PATH_KW) for a in nodes for b in nodes if a is not b}
    t0 = T
    while T - t0 < tmax:
        out = {x.name: x.radio.tick(n) for x in nodes}
        for b in nodes:
            y = rng.standard_normal(n) * 10 ** (NOISE[0] / 20)
            for a in nodes:
                if a is not b: y = y + paths[(a.name, b.name)].run(out[a.name])
            b.feed(np.zeros(n, np.float32) if b.radio.active else y.astype(np.float32), b.radio.active)
        T += DT
        for x in nodes: x.poll()
        if until(): return True
    return False


def dump(nodes):
    for l in sorted(sum((x.logs for x in nodes), []), key=lambda s: float(s.split()[0])): print("   ", l)


def trained(c): return c.logged("hub: trained with the hub")


def s_hub2(rng, link={}, hub_dst=15):
    a = CHub("H1", 1, 1, 2, False, **link); b = CHub("C2", 2, 1, 2, False, **link)
    nodes = [a, b]
    if not run(nodes, rng, lambda: trained(b) and a.logged("hub: broadcast table over"), 400):
        return False, "client never trained", nodes
    up = b"hub up " + b"u" * 40
    b.send(1, up)
    if not run(nodes, rng, lambda: b.sent and (2, up) in a.pages, 300):
        return False, f"client page: sent {b.sent} hub pages {a.pages}", nodes
    down = b"hub down " + b"d" * 40
    a.send(hub_dst, down)
    if not run(nodes, rng, lambda: a.sent and (1, down) in b.pages, 300):
        return False, f"hub broadcast: sent {a.sent} client pages {b.pages}", nodes
    ok = b.sent == [True] and a.sent == [True] and (hub_dst != 15 or (a.logged("hub: broadcast id=") and b.logged("-> broadcast")))
    return ok, f"client page and hub {'broadcast' if hub_dst == 15 else 'unicast'} delivered (sent C2 {b.sent} H1 {a.sent})", nodes


def s_hub2_idn(rng):
    """hub2 with in-frame station IDs: the client's page carries its IDN1 frame to the hub on their link, and the hub's
    broadcast carries the hub's IDN1 frame to the client on the broadcast link"""
    a = CHub("H1", 1, 1, 2, False, idn=2.0); b = CHub("C2", 2, 1, 2, False, idn=2.0)
    nodes = [a, b]
    if not run(nodes, rng, lambda: trained(b) and a.logged("hub: broadcast table over"), 400):
        return False, "client never trained", nodes
    up = b"hub up " + b"u" * 40
    b.send(1, up)
    if not run(nodes, rng, lambda: b.sent and (2, up) in a.pages, 300):
        return False, f"client page: sent {b.sent} hub pages {a.pages}", nodes
    down = b"hub down " + b"d" * 40
    a.send(15, down)
    if not run(nodes, rng, lambda: a.sent and (1, down) in b.pages and "VK2ABC/P1234" in b.idn_heard, 300):
        return False, f"hub broadcast: sent {a.sent} client pages {b.pages} client heard {b.idn_heard}", nodes
    ok = "N0CALL" in a.idn_heard and "VK2ABC/P1234" in b.idn_heard and b.sent == [True] and a.sent == [True]
    return ok, (f"pages delivered; hub framed {a.idn_sent} heard {a.idn_heard[:2]}, client framed {b.idn_sent} "
                f"heard {b.idn_heard[:2]}"), nodes


def s_relay3(rng):
    a = CHub("H1", 1, 1, 3, True, turn_s=20.0); b = CHub("S2", 2, 1, 3, True); c = CHub("S3", 3, 1, 3, True)
    nodes = [a, b, c]
    if not run(nodes, rng, lambda: trained(b) and trained(c) and a.st().n_clients == 2, 700):
        return False, "stations never both trained", nodes
    msg = b"relay 2->3 " + bytes(range(65, 91)) * 4
    b.send(3, msg)
    if not run(nodes, rng, lambda: b.sent and (2, msg) in c.pages, 500):
        return False, f"relay: S2 sent {b.sent} S3 pages {c.pages}", nodes
    if b.sent != [True] or not a.logged("stored for relay") or not a.logged("hub: relay id=") or not b.logged("relayed to 3"):
        return False, f"relay bookkeeping: S2 sent {b.sent}", nodes
    bc = b"to every station " + b"b" * 30
    a.send(15, bc)
    if not run(nodes, rng, lambda: a.sent and (1, bc) in b.pages and (1, bc) in c.pages, 500):
        return False, f"broadcast: H1 sent {a.sent} S2 {b.pages[-1:]} S3 {c.pages[-1:]}", nodes
    if not a.logged("hub: tx POLL to=2 00c8"):              # hub_turn_s 20 -> the POLL grants 200 tenths of a second
        return False, "POLL does not carry hub_turn_s 20 (00c8)", nodes
    return a.sent == [True], f"2 -> 3 relayed with DLVR, broadcast to both, POLL grants 20 s (H1 sent {a.sent})", nodes


def s_norelay3(rng):
    a = CHub("H1", 1, 1, 3, False); b = CHub("S2", 2, 1, 3, False)
    ok = not b.send(3, b"no relay") and b.logged("refused -- topology hub (no relay)")
    return ok, "a client page to another station refused under topology hub", [a, b]


def s_sched2(rng):
    ok, note, nodes = s_hub2(rng, dict(schedule_tx=SCORE.encode(), schedule_rx=SCORE.encode()), hub_dst=2)
    a, b = nodes
    played = a.logged("schedule steps") and b.logged("schedule steps")
    return ok and played, note + ("" if played else " -- no frame played score steps"), nodes


def s_rlcap2(rng):
    ok, note, nodes = s_hub2(rng, dict(rl_cap=1))
    a, b = nodes
    plane = a.logged("robustlink G=1") and b.logged("robustlink G=1")
    ladder = [l for x in nodes for l in x.logs if (" G=" in l and " G=1" not in l)]
    return ok and plane and not ladder, note + ("" if plane else " -- a link did not report the robustlink plane") + \
        (f" -- message above G=1: {ladder[0]}" if ladder else ""), nodes


def s_hub2_quiet(rng):
    PATH_KW.update(gain_db=-45, noise_dbfs=-90); NOISE[0] = -90.0
    try: return s_hub2(rng)
    finally: PATH_KW.clear(); NOISE[0] = -70.0


SCEN = {"hub2": s_hub2, "relay3": s_relay3, "norelay3": s_norelay3, "sched2": s_sched2, "rlcap2": s_rlcap2, "hub2-quiet": s_hub2_quiet,
        "hub2-idn": s_hub2_idn}
fails = 0
for name in sys.argv[2:] or list(SCEN):
    T = 0.0
    wall = time.time()
    try:
        ok, note, nodes = SCEN[name](np.random.default_rng(abs(hash(name)) % 2 ** 32))
    except Exception as e:
        ok, note, nodes = False, f"{type(e).__name__}: {e}", []
    print(f"{name:10s} {'PASS' if ok else 'FAIL'}  {note}  (virtual {T:.0f}s, wall {time.time() - wall:.0f}s)", flush=True)
    if not ok or os.environ.get("HUB_VERBOSE"):
        dump(nodes)
    fails += not ok
    for x in nodes: L.hub_free(x.h)
print("PASS" if not fails else f"FAIL: {fails}")
sys.exit(1 if fails else 0)
