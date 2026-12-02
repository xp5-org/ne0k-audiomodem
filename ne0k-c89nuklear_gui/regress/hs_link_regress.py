"""hs_link.c (the c89 OFDM handshake driver) against itself and against the Qt app's handshake, in virtual time.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544 -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o /tmp/hs_link.so hs_link.c mel.c batstore.c cca.c fftc.c hs_msg.c hs_dec.c hs_probe.c hs_wire.c ql_frame.c dx_filt.c dx_ec.c $O/ofdm_fdd.c $O/ofdm_hs.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_probe.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/hs_link_regress.py /tmp/hs_link.so [scenario ...]

Two nodes share a simulated half-duplex channel (per-direction gain, room reverb, room noise; each node's capture is
muted while it transmits, as Qt's _collect does).  A node is either the C driver (ctypes) or QtNode below: Qt's
OfdmLink._handshake / _send_hs / _play / keyup / _attempt_rx transcribed line for line onto the reference
HandshakeSM and the reference DSP (ofdm_handshake), sleeping in virtual time.  A scenario passes when both ends come
up holding each other's tables (A.my_tx == B.peer_tx and the other way).  Exit 0 = every scenario passed."""
import sys, os, time, ctypes as C, numpy as np, contextlib, io
from scipy.signal import lfilter
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
os.environ.setdefault("OFDM_ACQ_BACKEND", "c")          # Qt backend "c": the reference's scans on libofdmacq
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
L = C.CDLL(sys.argv[1])
import importlib.util as _iu                              # Qt's LevelFloor itself (the file alone: no Qt imports)
_sp = _iu.spec_from_file_location("levelfloor", str(__import__("pathlib").Path(__file__).resolve().parents[2]
                                  / "ne0k-pyqt6-gui" / "modemgui" / "engine" / "levelfloor.py"))
_lf = _iu.module_from_spec(_sp); _sp.loader.exec_module(_lf)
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
NB = 4096 * 3 // 8 + 8
class St(C.Structure):
    _fields_ = [("state", C.c_int), ("sm_state", C.c_int), ("retries", C.c_int), ("n_tx", C.c_int), ("n_probe_rx", C.c_int),
                ("n_msg_rx", C.c_int), ("n_decodes", C.c_int), ("started", C.c_double), ("finished", C.c_double),
                ("decode_s", C.c_double), ("fail_reason", C.c_char * 64), ("my_tx_bat", C.c_ubyte * NB),
                ("peer_tx_bat", C.c_ubyte * NB), ("my_tx_len", C.c_int), ("peer_tx_len", C.c_int), ("n_data", C.c_int),
                ("f_lo", C.c_double), ("f_hi", C.c_double),
                ("capacity", C.c_int), ("tx_frames", C.c_int), ("rx_frames", C.c_int), ("rx_errors", C.c_int), ("lost_frames", C.c_int),
                ("retry_count", C.c_int), ("fail_count", C.c_int), ("foreign_frames", C.c_int), ("sending", C.c_int),
                ("tx_gen", C.c_int), ("rx_gen", C.c_int), ("table_changes_tx", C.c_int), ("table_changes_rx", C.c_int),
                ("carrier_thr_db", C.c_double), ("carrier_floor_db", C.c_double),
                ("carrier", C.c_char * 200), ("sense_stats", C.c_char * 200),
                ("dx_chunks", C.c_long), ("dx_underruns", C.c_long), ("dx_resends", C.c_long), ("dx_acked_bytes", C.c_long),
                ("dx_rx_bytes", C.c_long), ("dx_refilled", C.c_long), ("dx_probes", C.c_long),
                ("tx_lo", C.c_double), ("tx_hi", C.c_double), ("rx_lo", C.c_double), ("rx_hi", C.c_double),
                ("bcast_chunks", C.c_long), ("bcast_bytes", C.c_long), ("bcast_dropped", C.c_long),
                ("bcast_backlog", C.c_long), ("bcast_chunk", C.c_int),
                ("rsv_windows", C.c_long), ("rsv_resent", C.c_long),
                ("mel_tx_on", C.c_int), ("mel_rx_on", C.c_int), ("mel_tx_len", C.c_int), ("mel_rx_len", C.c_int),
                ("mel_tx_n", C.c_long), ("mel_rx_n", C.c_long), ("mel_rx_frames", C.c_long),
                ("last_activity", C.c_double), ("rl_plane", C.c_int), ("peer_frames", C.c_long),
                ("probe_n", C.c_int), ("probe_active", C.c_int), ("probe_data", C.c_int),
                ("probe_snr_db", C.c_double), ("probe_isi_db", C.c_double), ("probe_has_ppm", C.c_int),
                ("probe_ppm", C.c_double), ("tx_active", C.c_int), ("rx_active", C.c_int), ("capture_s", C.c_double),
                ("reprobe_asks", C.c_long), ("reprobe_heard", C.c_long), ("reprobe_lost", C.c_long),
                ("reprobe_back", C.c_long), ("reprobe_answered", C.c_long), ("reprobe_parts_tx", C.c_long),
                ("reprobe_out", C.c_int), ("reprobe_tx_left", C.c_int)]
L.hsl_defaults.argtypes = [C.POINTER(Cfg)]
L.hsl_new.restype = C.c_void_p; L.hsl_new.argtypes = [C.POINTER(Cfg), C.POINTER(Io), C.c_char_p, C.c_int]
L.hsl_free.argtypes = [C.c_void_p]
L.hsl_start.argtypes = [C.c_void_p, C.c_double]
L.hsl_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_long, C.c_int]
L.hsl_poll.argtypes = [C.c_void_p, C.c_double]
L.hsl_get.argtypes = [C.c_void_p, C.POINTER(St)]
L.hsl_send.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_char_p, C.c_int]
L.hsl_preset.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_char_p, C.c_int, C.c_double]
L.hsl_set_ec.argtypes = [C.c_void_p, C.c_void_p]
FP = C.POINTER(C.c_float)
L.dx_ec_new.restype = C.c_void_p; L.dx_ec_new.argtypes = [C.c_int, C.c_int]
L.dx_ec_free.argtypes = [C.c_void_p]; L.dx_ec_on.argtypes = [C.c_void_p]
L.dx_ec_add_ref.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]
L.dx_ec_add_raw.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]
L.dx_ec_cancel.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]
MODES = {"half": 0, "oneway": 1, "full": 3, "stream": 4, "arq": 5, "bcast": 6}
DUPLEX = {"fdd": 0, "ec": 1}
SENDERS = {"initiator": 0, "responder": 1, "both": 2}
DOPTS = dict(mode="half", sender="initiator", chunk_bytes=32, retries=3, window_s=5.0, guard_s=1.0, gap_s=1.0, hang_s=0.6,
             stream_poll_s=1.0, ack_wait_s=8.0)

def pack_frame(seq, ack, data, src, dst):                # ofdm_link.pack_frame
    head = bytes([(src << 4) | dst, seq & 0xFF, ack & 0xFF, len(data)])
    return head + H.crc16(head + data).to_bytes(2, "big") + data
def unpack_frame(raw):                                   # ofdm_link.unpack_frame
    if len(raw) < 6: return None
    addr, seq, ack, n = raw[0], raw[1], raw[2], raw[3]
    if len(raw) < 6 + n: return None
    data = raw[6:6 + n]
    if H.crc16(raw[:4] + data) != int.from_bytes(raw[4:6], "big"): return None
    return addr >> 4, addr & 0xF, seq, ack, data

T = 0.0                                                   # virtual monotonic clock

class Radio:
    """a node's TX queue (the session pipe): play() appends, tick() hands DT of it to the air.  Each played buffer's
    onset is reported at the receive sample count when its first sample goes out (AudioPipe.tx_onset_hooks)."""
    def __init__(self): self.q = np.zeros(0, np.float32); self.active = False; self.bufs = []; self.onset = None; self.rx_n = 0
    def play(self, x):
        x = np.asarray(x, np.float32); self.bufs.append((len(self.q), x)); self.q = np.concatenate([self.q, x])
    def busy(self): return len(self.q) > 0
    def tick(self, n):
        out = np.zeros(n, np.float32); k = min(n, len(self.q)); out[:k] = self.q[:k]; self.q = self.q[k:]
        self.active = k > 0
        fresh = [(self.rx_n + off, x) for off, x in self.bufs if off < k]
        self.bufs = [(off - k, x) for off, x in self.bufs if off >= k]
        if self.onset:
            for idx, x in fresh: self.onset(idx, x)
        self.rx_n += n
        return out

IDN_DUE = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_char), C.c_int)
IDN_HEARD = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
IDN_CALL = {"A": b"VK2ABC/P1234", "B": b"N0CALL"}

class CNode:
    def __init__(self, name, phy, initiator, opts):
        self.name, self.radio, self.logs = name, Radio(), []
        self.got, self.sent, self.idents = [], [], []       # idents: session.play's ident flag per burst
        self.idn_sent, self.idn_heard = 0, []               # in-frame station IDs framed / heard
        c = Cfg(); L.hsl_defaults(C.byref(c))
        for k, v in phy.items(): setattr(c.probe, k, v)
        c.initiator = int(initiator)
        opts = dict(opts); preset = opts.pop("preset", None); idn = opts.pop("idn", None)
        for k, v in opts.items():
            setattr(c, k, MODES[v] if k == "mode" else SENDERS[v] if k == "sender" else DUPLEX[v] if k == "duplex" else v)
        if c.cs_symbol or c.sense_signal:              # main.c: cca.spec_from_config(ofdm, tones=(KEYUP_TONE_HZ,))
            tones = (C.c_double * 1)(1000.0)
            L.cca_spec_make(C.byref(c.sense), c.probe.fs, c.probe.n_fft, C.c_double(c.probe.cp_ratio), C.c_double(c.probe.f_lo),
                            C.c_double(c.probe.f_hi), 1024, C.c_double(0), C.c_double(0), C.c_double(0), tones, 1,
                            C.c_double(0.12), C.c_double(30.0))
        def play(u, x, n, ident): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); self.idents.append(ident); return 0
        def busy(u): return int(self.radio.busy())
        def log(u, s): self.logs.append(f"{T:7.2f} {self.name} {s.decode()}")
        def deliver(u, d, n, seq, evm): self.got.append(bytes(d[:n]))
        def sent(u, ok): self.sent.append(bool(ok))
        def stream(u, x, n): self.radio.play(np.ctypeslib.as_array(x, (n,)).copy()); return 0
        def pending(u): return len(self.radio.q)
        self._cb = (PLAY(play), BUSY(busy), LOG(log), DELIVER(deliver), SENT(sent))
        self._cb2 = (STREAM(stream), PENDING(pending))
        self.io = Io(*self._cb, None, *self._cb2)
        self.ec = None
        if opts.get("mode") == "full" and opts.get("duplex") == "ec":      # main.c: the canceller on the raw capture
            self.ec = L.dx_ec_new(FS, max(1, opts.get("ec_taps", 256)))
            def onset(idx, x):
                x = np.ascontiguousarray(x, np.float32); L.dx_ec_add_ref(self.ec, idx, x.ctypes.data_as(FP), len(x))
            self.radio.onset = onset
        err = C.create_string_buffer(200)
        self.h = L.hsl_new(C.byref(c), C.byref(self.io), err, 200)
        if not self.h: raise RuntimeError(err.value.decode())
        if self.ec: L.hsl_set_ec(self.h, self.ec)
        if idn:                                        # main.c hs_id_frame: an in-frame ID every idn s of virtual time
            self.idn_next = 0.0
            def due(u, call, take):
                if T < self.idn_next: return 0
                cs = IDN_CALL[self.name]; C.memmove(call, cs + b"\0", len(cs) + 1)
                if take: self.idn_next = T + idn; self.idn_sent += 1
                return len(cs)
            def heard(u, call): self.idn_heard.append(call.decode())
            self._cb3 = (IDN_DUE(due), IDN_HEARD(heard))
            L.hsl_set_ident_frame(self.h, self._cb3[0], self._cb3[1], None)
        if preset:                                     # udpbridge: up on a saved BAT, no handshake (flat 2-bit tables)
            st = St(); L.hsl_get(self.h, C.byref(st))
            wire = M.bat_to_bytes(np.full(st.n_data, 2))
            if L.hsl_preset(self.h, wire, len(wire), wire, len(wire), T) != 0: raise RuntimeError("hsl_preset refused")
        else:
            L.hsl_start(self.h, T)
    def feed_raw(self, x, idx, own_active, mode, duplex, up):
        """Qt's _collect: the canceller learns from the raw block and cancels once up, then our own TX is muted except in
        full duplex once the far end can talk over it (fdd always, ec once up)"""
        x = np.ascontiguousarray(x, np.float32)
        if self.ec:
            L.dx_ec_add_raw(self.ec, idx, x.ctypes.data_as(FP), len(x))
            if up: L.dx_ec_cancel(self.ec, idx, x.ctypes.data_as(FP), len(x))
        full_rx = mode == "full" and (self.ec is None or up)
        mute = own_active and not full_rx
        self.feed(np.zeros_like(x) if mute else x, mute)
    def feed(self, x, muted=False):
        x = np.ascontiguousarray(x, np.float32); L.hsl_feed(self.h, x.ctypes.data_as(C.POINTER(C.c_float)), len(x), int(muted))
    def poll(self): return L.hsl_poll(self.h, T)
    def send(self, data):
        why = C.create_string_buffer(160)
        if L.hsl_send(self.h, data, len(data), why, 160) != 0:
            self.logs.append(f"{T:7.2f} {self.name} send refused: {why.value.decode()}"); self.sent.append(False)
    def stats(self):
        s = St(); L.hsl_get(self.h, C.byref(s))
        d = dict(capacity=s.capacity, tx=s.tx_frames, rx=s.rx_frames, err=s.rx_errors, lost=s.lost_frames, retry=s.retry_count, fail=s.fail_count)
        if s.tx_gen or s.rx_gen: d.update(gen=(s.tx_gen, s.rx_gen))
        if s.rl_plane: d.update(plane="robustlink")
        if s.bcast_chunks: d.update(bcast=s.bcast_chunks, bcast_bytes=s.bcast_bytes, dropped=s.bcast_dropped)
        if s.rsv_windows: d.update(rsv=s.rsv_windows, rsv_resent=s.rsv_resent)
        if s.mel_tx_on or s.mel_rx_on: d.update(mel_rx=s.mel_rx_frames, mel_steps=(s.mel_tx_n, s.mel_rx_n))
        if s.dx_chunks:
            d.update(chunks=s.dx_chunks, underruns=s.dx_underruns, resends=s.dx_resends, refilled=s.dx_refilled, probes=s.dx_probes,
                     gen=(s.tx_gen, s.rx_gen), band=f"{s.tx_lo:.0f}-{s.tx_hi:.0f}/{s.rx_lo:.0f}-{s.rx_hi:.0f}")
        return d
    def result(self):
        s = St(); L.hsl_get(self.h, C.byref(s))
        return dict(up=s.state == 1, failed=s.state == 2, my=bytes(s.my_tx_bat[:s.my_tx_len]), peer=bytes(s.peer_tx_bat[:s.peer_tx_len]),
                    why=s.fail_reason.decode(), t=s.finished - s.started, decode_s=s.decode_s, n_tx=s.n_tx)

class QtNode:
    """OfdmLink._handshake and what it calls, transcribed onto virtual time (each yield = Qt sleeping that long)"""
    def __init__(self, name, phy, initiator, opts):
        self.name, self.radio, self.logs = name, Radio(), []; self.idents = []
        self.o = dict(hs_retries=2, wait_probe_s=40.0, wait_msg_s=40.0, hs_timeout_s=300.0, poll_s=0.5, amplitude=0.3,
                      carrier_db=-55.0, ignore_busy=0, keyup_tone=1, keyup_lead_s=2.0, node_id=1, peer_id=15,
                      carrier_margin_db=10.0, **DOPTS)
        self.o.update(opts)
        self.lv = _lf.LevelFloor(0.05, self.o["carrier_db"], float(self.o["carrier_margin_db"]), hold_s=12.0)   # _Capture.level
        self._lv_rem = np.zeros(0, np.float32); self._lv_mut = 0; self._lv_busy = False
        n = phy["n_fft"]; sp = FS / n                                         # ofdmgrid.snap
        import math
        self.band = (max(1, math.ceil(phy["f_lo"] / sp)) * sp, min(n // 2 - 1, math.floor(phy["f_hi"] / sp)) * sp)
        self.role = "initiator" if initiator else "responder"
        self.cap = np.zeros(0, np.float32); self.keyup_end = 0.0
        self.done = None; self.fail_reason = ""; self.decode_s = 0.0; self.n_tx = 0
        self.got, self.sent = [], []
        self._hs_rx_end = 0; self._ref = (0, T); self.up = False
        self.tx_frames = self.rx_frames = self.rx_errors = self.lost_frames = self.retry_count = self.fail_count = 0
        self._pending = self._inflight = None; self._tx_seq = self._rx_next = 0; self._owe_ack = self._resend_go = False
        self.gen = self._run(); self.wake = T
        self.sgen = None; self.swake = T
        self.rx_until = 0                                                     # _Capture.rx_until
        self._txbusy = False; self._ack_evt = False; self._owe = False; self.rng = np.random.default_rng(len(name) + int(initiator))
    def log(self, s): self.logs.append(f"{T:7.2f} {self.name} {s}")
    def feed(self, x, muted=False):
        self.cap = np.concatenate([self.cap, x])
        win = int(0.05 * FS); i = 0                                          # _Capture._level_feed
        while i < len(x):
            k = min(win - len(self._lv_rem), len(x) - i)
            self._lv_rem = np.concatenate([self._lv_rem, x[i:i + k]]); self._lv_mut += k if muted else 0; i += k
            if len(self._lv_rem) == win:
                if not self._lv_mut:
                    rms = float(np.sqrt(np.mean(self._lv_rem.astype(np.float64) ** 2)))
                    frame = len(self.cap) - (len(x) - i) <= self.rx_until
                    self._lv_busy = rms > self.lv.update(rms, self._lv_busy, frame)
                self._lv_rem = np.zeros(0, np.float32); self._lv_mut = 0
    def poll(self):
        self._ref = (len(self.cap), T)                                        # _Capture._ref
        while self.gen is not None and T >= self.wake - 1e-9:
            try: self.wake = T + next(self.gen)
            except StopIteration: self.gen = None
        while self.sgen is not None and T >= self.swake - 1e-9:              # send() runs on the caller's thread in Qt
            try: self.swake = T + next(self.sgen)
            except StopIteration: self.sgen = None
    def _air_busy(self, look_s=0.4):
        if self.o["ignore_busy"]: return False
        if len(self.cap) <= self.rx_until: return True                       # decoding a frame of ours still on the air
        x = self.cap[-int(look_s * FS):]
        return len(x) > 0 and float(np.sqrt(np.mean(x.astype(np.float64) ** 2))) > self._cs_thr()   # _cs_busy: every use here gates our TX
    def _play(self, audio, what, ident=False):
        if what.startswith(("DATA", "STREAM")):
            yield from self._defer_for_air()
        # keyup(): OWN_GAP_S after our previous burst, then the lead tone
        while True:
            wait = self.keyup_end + 1.2 - T
            if wait <= 0: break
            yield min(wait, 0.2)
        lead = self.o["keyup_lead_s"] if self.o["keyup_tone"] else 0.0
        if lead > 0:
            amp = float(np.max(np.abs(audio))) if len(audio) else 0.3
            audio = np.concatenate([amp * np.sin(2 * np.pi * 1000.0 * np.arange(int(lead * FS)) / FS), audio])
        self.keyup_end = T + len(audio) / FS
        self.log(f"tx {what} ({len(audio) / FS:.1f}s)"); self.n_tx += 1
        self.radio.play(audio); self.idents.append(int(ident))                # session.play(audio, ident=ident)
        while self.radio.busy(): yield DT                                     # pipe.wait_tx
        yield 0.3                                                              # sink tail
    def _send_hs(self, act, sm):
        if act[0] == "send_probe":
            with contextlib.redirect_stdout(io.StringIO()): audio = H.make_probe_audio(FS, self.band)
            what = "probe"
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                audio = H.make_msg_audio(FS, act[1], act[2], act[3], self.band, my_tx_bat=sm.my_tx_bat)
            what = H._MSG_NAMES.get(act[1], str(act[1]))
        audio, _ = H.scale_hs_tx(audio, self.o["amplitude"], FS, is_probe=(act[0] == "send_probe"), band=self.band)
        t_turn = T; deadline = t_turn + 15.0
        while self._air_busy() and T < deadline: yield 0.25
        yield from self._play(audio, what)
        if act[0] == "send_msg" and act[1] == H.MSG_GO: self._go_end = T
        sm.hold_off(T - t_turn)
    def _handshake(self):
        o = self.o
        self._hs_t0 = T
        now = lambda: T - self._hs_t0
        wait_msg = max(20.0, o["wait_msg_s"]) + (10.0 if self.role == "responder" else 0.0)
        sm = self.sm = H.HandshakeSM(self.role, max_retries=o["hs_retries"], wait_probe_s=max(20.0, o["wait_probe_s"]),
                                     wait_msg_s=wait_msg, skip_fin=True)
        listen = max(0, len(self.cap) - int(20.0 * FS))
        self._go_end = None
        if self.role == "initiator": yield 3.0
        sm.start(now())
        last = -1e9
        while now() < o["hs_timeout_s"]:
            acts, sm.actions = sm.actions, []
            for a in acts:
                if a[0] in ("send_probe", "send_msg"):
                    yield from self._send_hs(a, sm)
                    listen = len(self.cap)
                elif a[0] == "fail":
                    self.fail_reason = a[1]
            if sm.done or sm.failed or (self.role == "responder" and sm.state == "r_linger" and self._go_end): break
            if now() - last >= o["poll_s"]:
                last = now()
                t0 = time.process_time(); listen = self._attempt_rx(sm, listen); self.decode_s += time.process_time() - t0
            sm.tick(now())
            yield 0.1
        ok = sm.done or (self.role == "responder" and sm.state == "r_linger" and self._go_end)
        ok = bool(ok and sm.my_tx_bat and sm.peer_tx_bat)
        self.fail_reason = self.fail_reason or ("" if ok else sm.state)
        self.done = (ok, T - self._hs_t0)
        self.log(f"link {'up' if ok else 'failed ' + self.fail_reason}")
        if ok:
            self.epoch = self._go_end if self.role == "responder" else T
            self._finish_up()
    def _attempt_rx(self, sm, listen):
        expect = sm.expecting()
        if not expect: return listen
        cap = self.cap[listen:]
        if len(cap) > int(60 * FS):
            listen += len(cap) - int(60 * FS); cap = cap[-int(60 * FS):]
        if len(cap) <= int(4.0 * FS): return listen
        rates, band = (FS,), self.band
        if "msg" in expect:
            with contextlib.redirect_stdout(io.StringIO()):
                got = H.try_decode_msg(cap, FS, rates=rates, band=band)
            if got:
                _, mtype, proof, body = got
                self.log(f"hs rx {H._MSG_NAMES.get(mtype)}")
                self._mark_rx(listen)
                sm.heard_msg(mtype, proof, body, T - self._hs_t0)
                return len(self.cap)
        if "probe" in expect:
            full = int(H.hs_cfg(FS, band)["n_probe_syms"]); near_full = max(12, int(0.6 * full))
            min_syms = near_full if sm.state == "r_wait_ack" else 12
            with contextlib.redirect_stdout(io.StringIO()):
                got = H.try_decode_probe(cap, FS, rates=rates, min_syms=min_syms, band=band)
                if got and got[2]["n_syms"] < near_full and got[2].get("tail_s", 99.0) < 6.0: got = None
                if got and got[2].get("n_active", 1) == 0:
                    cut = got[2].get("start_mic", 0)
                    got2 = (H.try_decode_probe(cap[:cut], FS, rates=rates, min_syms=min_syms, band=band)
                            if cut > int(4.0 * FS) else None)
                    got = got2 if got2 and got2[2].get("n_active", 1) > 0 else None
            if got:
                _, bat_bytes, info = got
                self.log(f"hs rx probe {info['bat_summary']} snr median {info['snr_median_db']} dB")
                self._mark_rx(listen)
                sm.heard_probe(bat_bytes, T - self._hs_t0)
        return listen
    # ---- the data plane: OfdmLink._run's dispatch and what it calls, transcribed ----
    def _run(self):
        yield from self._handshake()
        if not (self.done and self.done[0]): return
        m = self.o["mode"]
        if m == "half": yield from self._windows()
        elif m == "arq": yield from self._listen_full()
        elif self.role != self.o["sender"] or self.o["sender"] == "both": yield from self._listen(stream=(m == "stream"))
    def _thr(self): return 10 ** (self.o["carrier_db"] / 20)
    def _cs_thr(self):                                                       # OfdmLink._cs_thr -> _Capture.thr
        fixed, lv = self._thr(), self.lv
        if lv.margin_db <= 0 or lv.floor_db is None: return fixed
        return max(fixed, 10 ** ((lv.floor_db + lv.margin_db) / 20))
    def t_of(self, idx): n, t = self._ref; return t - (n - idx) / FS
    def idx_of(self, t): n, tr = self._ref; return int(n - (tr - t) * FS)
    def _bursts(self, i0, i1=None, gap_s=0.5):
        win = int(0.05 * FS); base = max(i0, 0)
        x = self.cap[base:len(self.cap) if i1 is None else i1]
        n = len(x) // win
        if not n: return []
        rms = np.sqrt(np.mean(x[:n * win].astype(np.float64).reshape(n, win) ** 2, axis=1))
        busy = np.flatnonzero(rms > self._thr())
        out = []; gap = int(gap_s / 0.05)
        for k in busy:
            if out and k - out[-1][1] <= gap: out[-1][1] = int(k)
            else: out.append([int(k), int(k)])
        return [(base + a * win, base + (b + 1) * win) for a, b in out]
    def _mark_rx(self, listen):
        spans = self._bursts(listen)
        if spans: self._hs_rx_end = spans[-1][1]
    def _defer_for_air(self, max_s=40.0):
        end = T + max_s
        while T < end:
            if self._air_busy(0.6): yield 0.2; continue
            yield (self.o["node_id"] % 8) * 0.25
            if not self._air_busy(0.6): return
    def _finish_up(self):
        o, sm = self.o, self.sm
        with contextlib.redirect_stdout(io.StringIO()):
            self._tx_bat = H.data_bat(sm.my_tx_bat, FS, self.band, o["chunk_bytes"])
            self._rx_bat = H.data_bat(sm.peer_tx_bat, FS, self.band, o["chunk_bytes"])
            self._dem = M.AdaptiveDemodulator(H.hs_data_cfg(FS, self.band, o["chunk_bytes"]), self._rx_bat)
        if o["mode"] == "half":                                                  # _capacity
            lead = o["keyup_lead_s"] if o["keyup_tone"] else 0.0                   # keyup_lead()
            usable = o["window_s"] - 2 * o["guard_s"] - lead; n = 0
            with contextlib.redirect_stdout(io.StringIO()):
                while n < 64:
                    air = len(H.make_data_audio(FS, b"\0" * ((n + 1) * o["chunk_bytes"]), self._tx_bat, self.band, o["chunk_bytes"])) / FS
                    if air > usable: break
                    n += 1
            self.capacity = min(255, n * o["chunk_bytes"] - 6)
        elif o["mode"] == "stream":
            self.capacity = 65535 * o["chunk_bytes"] - 6                          # MAX_CHUNKS * chunk_bytes - 6
        else:
            self.capacity = 255 - 6
        self.up = True
        self.log(f"bat exchanged tx={int((self._tx_bat > 0).sum())} carriers rx={int((self._rx_bat > 0).sum())} carriers "
                 f"capacity={self.capacity}B ({o['mode']})")
    def _pack(self, seq, ack, data): return pack_frame(seq, ack, data, self.o["node_id"] & 0xF, self.o["peer_id"] & 0xF)
    def _for_us(self, src, dst):
        me, peer = self.o["node_id"], self.o["peer_id"]
        if not (0 <= me < 15 and 0 <= peer < 15) or me == peer: return True
        return src == peer and dst in (me, 15)
    def _frame_from(self, chunks):
        if not (chunks and sorted(chunks) == list(range(len(chunks)))): return None
        fr = unpack_frame(b"".join(chunks[k] for k in sorted(chunks)))
        if fr is None: self.log("rx frame CRC fail"); return None
        src, dst, seq, ack, data = fr
        if not self._for_us(src, dst): return False
        self.log(f"rx frame ok seq={seq} ack={ack} {len(data)}B ({src}->{dst})")
        return seq, ack, data
    def _frame_audio(self, body):
        with contextlib.redirect_stdout(io.StringIO()):
            a = H.make_data_audio(FS, body, self._tx_bat, self.band, self.o["chunk_bytes"])
        return H.scale_hs_tx(a, self.o["amplitude"], FS, is_probe=False, band=self.band)[0]
    def _decode(self, x):
        with contextlib.redirect_stdout(io.StringIO()):
            return self._dem.decode_samples(np.asarray(x))
    def _windows(self):
        o = self.o; mine = 0 if self.role == "initiator" else 1; k = 0
        while True:
            w0 = self.epoch + k * o["window_s"]
            if k % 2 == mine:
                if T < w0 + o["guard_s"]: yield w0 + o["guard_s"] - T
                yield from self._tx_window(k)
            else:
                if T < w0 + o["window_s"] + o["guard_s"] / 2: yield w0 + o["window_s"] + o["guard_s"] / 2 - T
                self._rx_window(w0 - o["guard_s"] / 2, w0 + o["window_s"] + o["guard_s"] / 2)
            k += 1
    def _next_frame(self):
        o = self.o
        if self._inflight is None and self._pending is not None:
            self._inflight = dict(seq=self._tx_seq, data=self._pending, sends=0); self._tx_seq = (self._tx_seq + 1) & 0xFF
        f = self._inflight
        if f and f["sends"] > o["retries"]:
            self.fail_count += 1; self.log(f"no ACK after {o['retries']} retries")
            self._inflight = None; self._complete(False); f = None
        if f:
            f["sends"] += 1
            if f["sends"] > 1: self.retry_count += 1
            self._owe_ack = False
            return f["seq"], self._rx_next, f["data"]
        if self._owe_ack:
            self._owe_ack = False
            return (self._tx_seq - 1) & 0xFF, self._rx_next, b""
        return None
    def _complete(self, ok):
        if self._pending is not None: self._pending = None; self.sent.append(ok)
    def _tx_window(self, k):
        if self._resend_go:
            self._resend_go = False; sm = self.sm
            with contextlib.redirect_stdout(io.StringIO()):
                audio = H.make_msg_audio(FS, H.MSG_GO, H.crc16(sm.my_tx_bat), b"", self.band, my_tx_bat=sm.my_tx_bat)
            audio, _ = H.scale_hs_tx(audio, self.o["amplitude"], FS, is_probe=False, band=self.band)
            yield from self._play(audio, "GO (resent)"); return
        fr = self._next_frame()
        if fr is None: return
        seq, ack, data = fr
        audio = self._frame_audio(self._pack(seq, ack, data)); self.tx_frames += 1
        yield from self._play(audio, f"DATA seq={seq} ack={ack} {len(data)}B" if data else f"ACK ack={ack}")
        self.log(f"window {k} tx seq={seq} ack={ack} {len(data)}B")
    def _rx_window(self, t_from, t_to):
        i0, i1 = self.idx_of(t_from), self.idx_of(t_to)
        if not self._bursts(i0, i1): return
        cap = self.cap[max(i0, 0):i1]
        stats, chunks = self._decode(cap)
        fr = self._frame_from(chunks)
        if fr is False: return
        if fr is None:
            self.log(f"rx window undecodable ({len(chunks)} chunks)")
            if self.role == "responder":                                         # _maybe_msg
                with contextlib.redirect_stdout(io.StringIO()):
                    got = H.try_decode_msg(cap, FS, rates=(FS,), band=self.band)
                if got and got[1] in (H.MSG_RETRY, H.MSG_BAT_ACK):
                    self.log("initiator missed GO -- resending in the next window"); self._resend_go = True
            return
        seq, ack, data = fr; self.rx_frames += 1
        self.log(f"rx seq={seq} ack={ack} {len(data)}B")
        f = self._inflight
        if f and ack == ((f["seq"] + 1) & 0xFF):
            self._inflight = None; self._complete(True)
        if data:
            self._owe_ack = True
            if seq == ((self._rx_next - 1) & 0xFF): self.log(f"rx duplicate seq={seq} dropped")
            else:
                self._rx_next = (seq + 1) & 0xFF; self.got.append(data)
    def _listen(self, stream=False):
        o = self.o; hang = max(o["hang_s"], 3.0) if stream else o["hang_s"]        # STREAM_STALL_S
        scan = self.idx_of(self._go_end) if self.role == "responder" and self._go_end else self._hs_rx_end
        scan = max(scan, 0); st = None
        while True:
            yield 0.25
            n = len(self.cap); spans = self._bursts(scan, n, gap_s=hang)
            if not spans: scan = max(scan, n - FS); continue
            a, b = spans[0]
            closed = (n - b) >= hang * FS
            if stream: scan, st = self._stream_step(a, n, closed, scan, st)
            elif closed:
                self._oneway_rx(a, b); scan = b
    def _stream_step(self, a, n, closed, scan, st):                              # OfdmLink._stream_step
        o = self.o
        if st is None: st = dict(a=a, frm=a, next=0, buf=bytearray(), total=None, sent=0, t_poll=-1e9)
        if not closed and T - st["t_poll"] < o["stream_poll_s"]: return scan, st
        st["t_poll"] = T
        base = max(st["frm"] - int(0.2 * FS), 0)
        stats, chunks = self._decode(self.cap[base:])
        starts = {s["seq"]: base + int(s["frame_start"]) for s in stats}
        buf = st["buf"]
        while st["next"] in chunks:
            k = st["next"]; buf += chunks[k]; st["next"] += 1; st["frm"] = starts[k] + 1
        if st["next"]: self.rx_until = len(self.cap) + int((o["stream_poll_s"] + 3.0) * FS)
        if st["total"] is None and len(buf) >= 4:
            st["total"] = 4 + int.from_bytes(buf[:4], "big") + 2
            if st["total"] > 65535 * o["chunk_bytes"]: return self._stream_end(st, False, "bad stream length", n)
        if st["total"]:
            end = min(len(buf), st["total"] - 2)
            if end > 4 + st["sent"]:
                piece = bytes(buf[4 + st["sent"]:end]); st["sent"] += len(piece); self.got.append(piece)
            if len(buf) >= st["total"]:
                data = bytes(buf[4:st["total"] - 2])
                ok = H.crc16(data) == int.from_bytes(buf[st["total"] - 2:st["total"]], "big")
                return self._stream_end(st, ok, "" if ok else "crc mismatch", self._after_frame(st["frm"], n) if ok else n)
        if closed:
            want = f" of {st['total'] - 6}" if st["total"] else ""
            return self._stream_end(st, False, f"truncated: {st['sent']}{want} bytes", n)
        return scan, st
    def _after_frame(self, i0, n):
        spans = self._bursts(i0, n, gap_s=0.1)
        return spans[0][1] if spans else n
    def _stream_end(self, st, ok, why, n):
        self.rx_until = 0
        if ok: self.rx_frames += 1
        else: self.rx_errors += 1
        self.log(f"stream end ok={ok} {st['sent']}B {why}")
        return n, None
    # ---- arq: _listen_full / _full_rx / deliver / _on_frame / _tx_frame_full / _send_arq ----
    def _listen_full(self):
        o = self.o
        scan = self.idx_of(self._go_end) if self.role == "responder" and self._go_end else self._hs_rx_end
        scan = max(scan, 0)
        while True:
            yield 0.25
            n = len(self.cap); spans = self._bursts(scan, n, gap_s=o["hang_s"])
            if not spans: scan = max(scan, n - FS); continue
            a, b = spans[0]
            if (n - b) >= o["hang_s"] * FS:
                yield from self._full_rx(a, b); scan = b
    def _full_rx(self, a, b):
        stats, chunks = self._decode(self.cap[max(a - int(0.2 * FS), 0):b + int(0.3 * FS)])
        fr = self._frame_from(chunks)
        if fr is False: return
        if fr is None:
            self.rx_errors += 1; self.log(f"rx frame undecodable: {len(chunks)} chunk(s) from {len(stats)} demodulated frame(s)"); return
        seq, ack, data = fr
        self.rx_frames += 1
        self._on_frame_arq(seq, ack, data)
        owe, self._owe = self._owe, False
        if owe: yield from self._tx_frame_full((self._tx_seq - 1) & 0xFF, self._rx_next, b"")      # ACK at once
    def _on_frame_arq(self, seq, ack, data):
        f = self._inflight
        if f and ack == ((f["seq"] + 1) & 0xFF):
            self.log(f"ack seq={f['seq']}"); self._inflight = None; self._ack_evt = True
        if data:
            self._owe = True
            if seq == ((self._rx_next - 1) & 0xFF): self.log(f"rx duplicate seq={seq} dropped")
            else:
                if seq != self._rx_next: self.log(f"rx seq gap: expected {self._rx_next} got {seq} (resync)")
                self._rx_next = (seq + 1) & 0xFF; self.got.append(data)
    def _tx_frame_full(self, seq, ack, data):
        while self._txbusy: yield DT                                                   # _txlock
        self._txbusy = True
        audio = self._frame_audio(self._pack(seq, ack, data)); self.tx_frames += 1
        yield from self._play(audio, f"DATA seq={seq} ack={ack} {len(data)}B" if data else f"ACK ack={ack}", ident=True)
        yield self.o["gap_s"]
        self._txbusy = False
    def _send_arq(self, data):
        o = self.o
        for i in range(0, max(len(data), 1), self.capacity):
            piece = data[i:i + self.capacity]
            if not piece: break
            seq, self._tx_seq = self._tx_seq, (self._tx_seq + 1) & 0xFF
            self._inflight = dict(seq=seq); self._ack_evt = False
            ok = False
            for attempt in range(o["retries"] + 1):
                if attempt: self.retry_count += 1
                if o["sender"] == "both":
                    if attempt: yield float(self.rng.uniform(0.0, 2.0 * o["gap_s"] + 1.0))
                    end = T + 30.0
                    while self._air_busy(o["hang_s"]) and T < end: yield 0.1
                yield from self._tx_frame_full(seq, self._rx_next, piece)
                end = T + o["ack_wait_s"]
                while not self._ack_evt and T < end: yield DT
                if self._ack_evt: ok = True; break
            self._inflight = None
            if not ok:
                self.fail_count += 1; self.log(f"no ACK after {o['retries']} retries"); self.sent.append(False); return
        self.sent.append(True)
    def _oneway_rx(self, a, b):
        stats, chunks = self._decode(self.cap[max(a - int(0.2 * FS), 0):b + int(0.3 * FS)])
        fr = self._frame_from(chunks)
        if fr is False: return
        if fr is None: self.rx_errors += 1; self.log(f"rx burst undecodable ({len(chunks)} chunks)"); return
        seq, ack, data = fr
        if seq == ((self._rx_next - 1) & 0xFF): return
        gap = (seq - self._rx_next) & 0xFF; self._rx_next = (seq + 1) & 0xFF
        self.lost_frames += gap; self.rx_frames += 1
        self.log(f"rx seq={seq} {len(data)}B")
        if data: self.got.append(data)
    def _send_oneway(self, data):
        o = self.o
        if o["sender"] not in (self.role, "both"): self.sent.append(False); return
        if not data: self.sent.append(True); return
        if o["sender"] == "both" and self.role == "responder":
            if T < self.epoch + 4.0: yield self.epoch + 4.0 - T
        if o["sender"] == "both":
            end = T + 30.0
            while self._air_busy(o["hang_s"]) and T < end: yield 0.1
            if self._air_busy(1.5): yield 0.6
        if o["mode"] == "stream":
            body = len(data).to_bytes(4, "big") + data + H.crc16(data).to_bytes(2, "big")
            audio = self._frame_audio(body); self.tx_frames += 1
            yield from self._play(audio, f"STREAM {len(data)}B", ident=True)
            yield o["gap_s"]
            self.sent.append(True); return
        for i in range(0, len(data), self.capacity):
            piece = data[i:i + self.capacity]
            seq, self._tx_seq = self._tx_seq, (self._tx_seq + 1) & 0xFF
            audio = self._frame_audio(self._pack(seq, 0, piece)); self.tx_frames += 1
            yield from self._play(audio, f"DATA seq={seq} {len(piece)}B", ident=True)
            yield o["gap_s"]
        self.sent.append(True)
    def send(self, data):
        if self.o["mode"] == "half":
            if len(data) > max(1, self.capacity) or self._pending is not None or self._inflight is not None:
                self.sent.append(False); return
            self._pending = bytes(data)
        elif self.o["mode"] == "arq":
            if self.o["sender"] not in (self.role, "both"): self.sent.append(False); return
            self.sgen = self._send_arq(bytes(data)); self.swake = T
        else:
            self.sgen = self._send_oneway(bytes(data)); self.swake = T
    def stats(self):
        return dict(capacity=self.capacity, tx=self.tx_frames, rx=self.rx_frames, err=self.rx_errors, lost=self.lost_frames,
                    retry=self.retry_count, fail=self.fail_count)
    def result(self):
        ok = bool(self.done and self.done[0]); sm = self.sm
        return dict(up=ok, failed=self.done is not None and not ok, my=sm.my_tx_bat or b"", peer=sm.peer_tx_bat or b"",
                    why=self.fail_reason, t=self.done[1] if self.done else -1, decode_s=self.decode_s, n_tx=self.n_tx)

class Path:
    """one direction of the air: gain, a room impulse response (reverb tail 12 dB under the direct path), room noise; `drops` = [(t0, t1)] spans silenced"""
    def __init__(self, rng, gain_db, rt60, noise_dbfs, drops=(), delay_s=0.0):
        n = max(1, int(rt60 * FS)); t = np.arange(n) / FS
        tail = rng.standard_normal(n) * np.exp(-6.9 * t / max(rt60, 1e-3)); tail[0] = 0.0
        ir = tail / max(np.sqrt(np.sum(tail ** 2)), 1e-12) * 10 ** (-12 / 20); ir[0] = 1.0      # reverb 12 dB under the direct path
        ir = np.concatenate([np.zeros(int(delay_s * FS)), ir])                                  # an own-echo path's bulk delay
        self.ir = ir / np.sqrt(np.sum(ir ** 2)) * 10 ** (gain_db / 20); self.zi = np.zeros(len(ir) - 1); self.rng = rng
        self.nz = 10 ** (noise_dbfs / 20); self.nzi = np.zeros(1); self.drops = list(drops)
    def run(self, x):
        if any(a <= T < b for a, b in self.drops): x = np.zeros_like(x)
        y, self.zi = lfilter(self.ir, [1.0], x.astype(np.float64), zi=self.zi)
        w, self.nzi = lfilter([1.0], [1, -0.9], self.rng.standard_normal(len(x)), zi=self.nzi)
        return (y + w * self.nz * np.sqrt(1 - 0.81)).astype(np.float32)

PHY_HS = dict(fs=FS, n_fft=1024, cp_ratio=0.25, f_lo=400.0, f_hi=4000.0, pilot_spacing=8, probe_s=5.0, meas_syms=32,
              margin_db=9.0, max_bits=2, isi_derate=0.0)
PHY_LAP = dict(PHY_HS, cp_ratio=0.5, f_hi=9000.0)                     # the laptop OTA page
PHY_4K = dict(PHY_HS, n_fft=4096, cp_ratio=0.375, f_hi=9000.0, margin_db=6.0, max_bits=4)

def phy_overrides(p):
    return {"n_fft": p["n_fft"], "cp_ratio": p["cp_ratio"], "pilot_spacing": p["pilot_spacing"],
            "probe_duration_s": p["probe_s"], "probe_meas_syms": p["meas_syms"], "snr_margin_db": p["margin_db"],
            "max_bits_per_bin": p["max_bits"], "snr_estimator": "mean", "isi_derate": float(p["isi_derate"])}

# name: (A kind, B kind, phy, A->B (gain, rt60, noise), B->A, drops A->B, drops B->A, opts)
SCEN = {
    "c-c":            ("c", "c", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), (), {}),
    "c-qt":           ("c", "qt", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), (), {}),
    "qt-c":           ("qt", "c", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), (), {}),
    "c-qt-laptop":    ("c", "qt", PHY_LAP, (-26, 0.2, -68), (-22, 0.2, -68), (), (), {}),
    "qt-c-4096":      ("qt", "c", PHY_4K, (-20, 0.15, -70), (-24, 0.15, -70), (), (), {}),
    "c-qt-noline":    ("c", "qt", PHY_HS, (-20, 0.05, -70), (-20, 0.05, -70), (), (), {"keyup_tone": 0}),
    # lost bursts: R's first probe+report turn (I re-probes, R repeats its turn), and I's first BAT_ACK (RETRY path)
    "c-qt-drop-rturn": ("c", "qt", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), [(3.0, 40.0)], {}),
    "qt-c-drop-rturn": ("qt", "c", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), [(3.0, 40.0)], {}),
    "c-c-drop-ack":   ("c", "c", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), "ack", (), {}),
    # Qt on both ends: the reference timing for the scenarios above
    "qt-qt":          ("qt", "qt", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), (), {}),
    "qt-qt-drop-rturn": ("qt", "qt", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), (), [(3.0, 40.0)], {}),
    "qt-qt-drop-ack": ("qt", "qt", PHY_HS, (-20, 0.12, -70), (-20, 0.12, -70), "ack", (), {}),
}
# the data plane once up: a 9th entry = what each end sends (one payload at a time) and drops relative to link-up
# half: _capacity takes the 2 s key-up lead out of the 5 s window, so at the defaults one frame carries ~90-120 B; payloads
# under that.  half-fill-* below sends exactly the advertised capacity: the frame plus its lead must land in the peer's window.
MSG_A = [bytes((i * 7 + j) & 0xFF for j in range(n)) for i, n in enumerate((40, 70, 1))]
MSG_B = [b"ack me " * 2, bytes(range(60))]
LONG_A = [bytes((j * 13) & 0xFF for j in range(600)), b"tail frame"]
G0 = (-20, 0.12, -70)
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("c-c", "c", "c"), ("qt-qt", "qt", "qt")):
    SCEN["half-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="half", a=MSG_A, b=MSG_B))
    SCEN["oneway-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="oneway", sender="initiator", a=LONG_A, b=[]))
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("qt-qt", "qt", "qt")):
    # A's first DATA window lost (B never ACKs it: A resends), then B's window after that lost (A misses B's ACK)
    SCEN["half-drop-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="half", a=MSG_A[:2], b=MSG_B[:1], drop_ab=(0.5, 6.0), drop_ba=(10.5, 16.0)))
    SCEN["oneway-both-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="oneway", sender="both", a=LONG_A[:1], b=MSG_B))
# room noise over carrier_db (-45 dBFS RMS vs the -55 default): level carrier sense must follow the room floor (Qt
# LevelFloor, carrier_margin_db), else every DATA frame waits out _defer_for_air's 40 s and the windows lag minutes.
# HSL_CARRIER_MARGIN_DB=0 runs any scenario at the old fixed threshold (both ends): half-noise-* then FAILS.
# The room starts quiet (-70) and steps up to -45 once the link is up, as the live medium does (IMPAIR snr=): the floor
# must follow a step up too, not only a room that was loud from the start (the first fix missed that, live 2026-11-23).
GN = (-5, 0.12, -70)                                      # ~25 dB SNR in the noise: the table carries the messages
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("c-c", "c", "c"), ("qt-qt", "qt", "qt")):
    # table_adapt off: the step makes the receiver ask for a lower table (TBL1), which QtNode (transcribed before the
    # table change) would deliver as data; this scenario is about carrier sense alone (qt_interop_live covers both)
    SCEN["half-noise-" + nm] = (ak, bk, PHY_HS, GN, GN, (), (), {"table_adapt": 0},
                                dict(mode="half", a=MSG_A, b=MSG_B, tmax=120.0, noise_up=-45))
# general.carrier_sense symbol (cca.c): the room's noise is not one of our symbols, so it never holds a send back --
# also with the level threshold fixed (carrier_margin_db 0), where level sense waits out every DATA frame
SCEN["half-noise-sym-c-c"] = ("c", "c", PHY_HS, GN, GN, (), (), {"table_adapt": 0, "cs_symbol": 1},
                              dict(mode="half", a=MSG_A, b=MSG_B, tmax=120.0, noise_up=-45))
SCEN["half-noise-sym-fixed-c-c"] = ("c", "c", PHY_HS, GN, GN, (), (), {"table_adapt": 0, "cs_symbol": 1, "carrier_margin_db": 0.0},
                                    dict(mode="half", a=MSG_A, b=MSG_B, tmax=120.0, noise_up=-45))
SCEN["half-sig-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"cs_symbol": 1, "sense_signal": 1}, dict(mode="half", a=MSG_A, b=MSG_B))
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("c-c", "c", "c"), ("qt-qt", "qt", "qt")):
    # each end sends two payloads of its own advertised capacity, filled in once up: a full frame behind its key-up lead
    # must still land inside the peer's receive window
    SCEN["half-fill-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="half", a=[], b=[], fill=2))
SCEN["half-c-qt-laptop"] = ("c", "qt", PHY_LAP, (-26, 0.2, -68), (-22, 0.2, -68), (), (), {}, dict(mode="half", a=MSG_A, b=MSG_B))
# stream: one burst per send, delivered while it plays; arq: stop-and-wait bursts + ACK frames; added 2026-11-23
STREAM_A = [bytes((j * 29 + 3) & 0xFF for j in range(1500)), b"short stream"]
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("c-c", "c", "c"), ("qt-qt", "qt", "qt")):
    SCEN["stream-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="stream", sender="initiator", a=STREAM_A, b=[]))
    SCEN["arq-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="arq", sender="initiator", a=LONG_A, b=[]))
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("qt-qt", "qt", "qt")):
    # a stream under 12 s, the level floor's hold_s: the turn-taking alone; stream-both-long-* below covers a longer one
    SCEN["stream-both-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="stream", sender="both", a=[STREAM_A[0][:900]], b=MSG_B))
    SCEN["arq-both-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="arq", sender="both", a=LONG_A[:1], b=MSG_B))
for nm, ak, bk in (("c-qt", "c", "qt"), ("qt-c", "qt", "c"), ("c-c", "c", "c"), ("qt-qt", "qt", "qt")):
    # a stream over LEVEL_HOLD_S, 12 s: the listening end decodes it, so its level carrier sense must not read the stream
    # as the room and key its own send over the tail.  Failed on every pair before the fix of 2026-11-23: the last ~100 B
    # of a 13.4 s stream lost; Qt tests/test_stream_long_carrier_sense.py is the same case on the real Qt link
    SCEN["stream-both-long-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="stream", sender="both", a=STREAM_A[:1], b=MSG_B))
    # A's first DATA lost, resent after ack_wait_s; a later span on B->A may take an ACK: A resends, B drops the duplicate
    SCEN["arq-drop-" + nm] = (ak, bk, PHY_HS, G0, G0, (), (), {}, dict(mode="arq", sender="initiator", a=LONG_A, b=[],
                                                                         drop_ab=(0.5, 6.0), drop_ba=(14.0, 22.0)))
SCEN["oneway-qt-c-4096"] = ("qt", "c", PHY_4K, (-20, 0.15, -70), (-24, 0.15, -70), (), (), {}, dict(mode="oneway", sender="initiator", a=LONG_A, b=[]))
# full duplex (c-c; Qt <-> c89 is qt_interop_live link=full): both ends on the air at once, each hears itself too --
# fdd: its own carrier acoustically, 20 dB over the peer (the own-band filter must take it out); ec: a hybrid's echo,
# 10 dB down and 3 ms late (the canceller trains on the echo of our probe and takes it out once up).  `own` = (gain dB,
# reverb s, delay s) of that path.  The data: a 300 B and a 50 B send one way, 200 B the other, at the same time.
FULL_A = [bytes((i * 11 + j * 3) & 0xFF for j in range(n)) for i, n in enumerate((300, 50))]
FULL_B = [bytes((j * 5 + 1) & 0xFF for j in range(200))]
SCEN["full-fdd-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"duplex": "fdd"}, dict(mode="full", own=(0.0, 0.05, 0.0), a=FULL_A, b=FULL_B))
SCEN["full-ec-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"duplex": "ec", "ec_taps": 256},
                       dict(mode="full", own=(-10.0, 0.004, 0.003), a=FULL_A, b=FULL_B))
# a fade on A->B once up (both ends keep their carriers): the window resends what the fade took, the link stays up
SCEN["full-fdd-drop-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"duplex": "fdd"},
                             dict(mode="full", own=(0.0, 0.05, 0.0), a=FULL_A, b=FULL_B, drop_ab=(2.0, 5.0)))
# bcast: the sender's continuous carrier, the listener follows its chunk counter; c-c only here (the Qt
# OfdmLink pairing is gaps_regress udpbcast, on the real app).  Over the handshake, and up from a preset (flat 2-bit
# tables on both ends, as udp.bat_file brings it up): no handshake burst on the air, the receiver locks on the first
# chunk.  bcast-drop: a span of chunks lost mid-stream counts as lost frames, the rest arrives (data judged as a
# subsequence: what got through is in order and nothing else).
BC_A = [bytes((j * 17 + i) & 0xFF for j in range(n)) for i, n in enumerate((500, 300, 1))]
# in-frame station IDs, ham.link_id frame: an IDN1 frame every 8 s of the up link, on the link's own tables
SCEN["half-idn-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"idn": 8.0}, dict(mode="half", a=MSG_A, b=MSG_B, idn=True))
SCEN["full-idn-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"duplex": "fdd", "idn": 8.0},
                        dict(mode="full", own=(0.0, 0.05, 0.0), a=FULL_A, b=FULL_B, idn=True))
SCEN["arq-idn-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"idn": 8.0},
                       dict(mode="arq", sender="both", a=MSG_A, b=MSG_B, idn=True))
SCEN["bcast-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"chunk_bytes": 64}, dict(mode="bcast", sender="initiator", a=BC_A, b=[]))
SCEN["bcast-preset-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"chunk_bytes": 64, "preset": True},
                            dict(mode="bcast", sender="initiator", a=BC_A, b=[]))
SCEN["bcast-drop-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"chunk_bytes": 64, "preset": True},
                          dict(mode="bcast", sender="initiator", a=[bytes((j * 7) & 0xFF for j in range(1500))], b=[],
                               drop_ab=(6.0, 9.0), lossy=True, tmax=120.0))
# arq with ofdm.tx_window_chunks (RSV1 / STA1 windows, item 2 of the parity list): the sender must reserve windows
SCEN["bcast-idn-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"chunk_bytes": 64, "preset": True, "idn": 8.0},
                         dict(mode="bcast", sender="initiator", a=BC_A, b=[], idn=True))
SCEN["arqwin-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"tx_window_chunks": 4},
                      dict(mode="arq", sender="initiator", a=LONG_A, b=[], rsv=True))
SCEN["arqwin-drop-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"tx_window_chunks": 4},
                           dict(mode="arq", sender="initiator", a=LONG_A, b=[], rsv=True, drop_ab=(3.0, 6.0)))

# carrier schedule (mel.c): both ends hold the score; every DATA frame / window slot plays its steps and the receiver
# decodes them on those steps (mel_rx_frames counts the frames taken on a score step)
import json as _json, tempfile as _tf
SCORE = os.path.join(_tf.mkdtemp(prefix="hsl_score_"), "score.json")
with open(SCORE, "w") as _f:
    _json.dump({"version": 1, "name": "regress", "steps": [{"notes": [n]} for n in (60, 62, 64, 65, 67, 69, 71, 72)]
                + [{"notes": [60, 64, 67]}, {"notes": [57, 60, 64]}]}, _f)
MEL = {"schedule_tx": SCORE.encode(), "schedule_rx": SCORE.encode()}
SCEN["mel-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(MEL), dict(mode="arq", sender="initiator", a=LONG_A, b=[], mel=True))
SCEN["mel-both-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(MEL), dict(mode="arq", sender="both", a=LONG_A[:1], b=MSG_B, mel=True))
SCEN["mel-drop-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(MEL), dict(mode="arq", sender="initiator", a=LONG_A, b=[], mel=True,
                                                                          drop_ab=(3.0, 6.0)))
SCEN["melwin-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(MEL, tx_window_chunks=4),
                      dict(mode="arq", sender="initiator", a=LONG_A, b=[], rsv=True, mel=True))

# receive under the squelch: the peer's signal 45 dB down, about -65 dBFS RMS, 10 dB under carrier_db -55 at 25 dB SNR,
# as the 2026-11-27 laptop link heard it.  ofdm.power_save off, the default, finds frames by their preamble at any
# level, so each pair passes; with power_save 1 the level squelch hears nothing of the data plane.  rl: ofdm.rate_cap
# robustlink, each arq frame one RobustLink message at G = 1
GQ = (-45, 0.12, -90)
QUIET_A = [b"under the squelch", bytes((j * 5) & 0xFF for j in range(40))]
SCEN["arq-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {}, dict(mode="arq", sender="initiator", a=LONG_A[:1], b=[]))
SCEN["half-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {}, dict(mode="half", a=MSG_A, b=MSG_B))
SCEN["oneway-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {}, dict(mode="oneway", sender="initiator", a=LONG_A, b=[]))
SCEN["stream-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {}, dict(mode="stream", sender="initiator", a=STREAM_A, b=[]))
SCEN["arq-rl-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), {"rl_cap": 1}, dict(mode="arq", sender="initiator", a=QUIET_A, b=[]))
SCEN["arq-rl-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {"rl_cap": 1}, dict(mode="arq", sender="initiator", a=QUIET_A, b=[]))
SCEN["arq-rl-both-quiet-c-c"] = ("c", "c", PHY_HS, GQ, GQ, (), (), {"rl_cap": 1},
                                 dict(mode="arq", sender="both", a=QUIET_A[:1], b=[b"and back"]))

# rate cap auto: an arq link falls back to the RobustLink plane when the weaker table carries fewer than rl_auto_bits bits
# a data symbol.  rich: a clear channel keeps the tables at the default 32; thin: a threshold over any table forces it;
# weak: a noisy path whose tables come out thin by themselves
AUTO = {"rl_auto": 1}
SCEN["arq-auto-rich-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), AUTO, dict(mode="arq", sender="initiator", a=QUIET_A, b=[], plane="table"))
SCEN["arq-auto-thin-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(AUTO, rl_auto_bits=2000),
                             dict(mode="arq", sender="both", a=QUIET_A[:1], b=[b"and back"], plane="robustlink"))
GW = (-20, 0.12, -48)
SCEN["arq-auto-weak-c-c"] = ("c", "c", PHY_HS, GW, GW, (), (), AUTO, dict(mode="arq", sender="initiator", a=QUIET_A, b=[], plane="robustlink"))
# fade fallback: the path fades once the link is up on rich tables.  both: noise on both directions, the frame in flight
# is longer than a RobustLink frame, the receiver never got it: the poll, then the frame again in RobustLink frames.
# acks: only B->A fades, so B holds the frame and its ACKs are lost: the poll, and B's answer says it holds it, so no
# byte arrives twice
FADE_A = [bytes((j * 11 + 3) & 0xFF for j in range(60)), b"after the fade"]
FADE_NZ = float(os.environ.get("HSL_FADE_NZ", "-45"))
SCEN["arq-fade-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), AUTO,
                        dict(mode="arq", sender="initiator", a=FADE_A, b=[], plane="robustlink", noise_up=FADE_NZ,
                             log_a=("fade fallback: no ACK", "the peer lacks seq="), log_b=("fade fallback: heard the peer",)))
SCEN["arq-fade-acks-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), AUTO,
                             dict(mode="arq", sender="initiator", a=FADE_A, b=[], plane="robustlink", noise_ba=FADE_NZ,
                                  log_a=("fade fallback: no ACK", "the peer holds seq="), log_b=("rx fallback poll",)))
SCEN["arq-fade-both-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), AUTO,
                             dict(mode="arq", sender="both", a=FADE_A, b=[b"and back after the fade, longer than one frame"],
                                  plane="robustlink", noise_up=FADE_NZ))
SCEN["half-auto-thin-c-c"] = ("c", "c", PHY_HS, G0, G0, (), (), dict(AUTO, rl_auto_bits=2000), dict(mode="half", a=MSG_A, b=MSG_B))

def subseq(got, want):
    """got is want with whole chunks missing: every byte of got appears in want in order"""
    it = iter(want)
    return all(any(b == w for w in it) for b in got)


def run(name):
    global T
    ak, bk, phy, ab, ba, dab, dba, opts = SCEN[name][:8]
    data = SCEN[name][8] if len(SCEN[name]) > 8 else None
    opts = dict(opts)
    if os.environ.get("HSL_CARRIER_MARGIN_DB"): opts["carrier_margin_db"] = float(os.environ["HSL_CARRIER_MARGIN_DB"])
    if data: opts.update(mode=data["mode"], sender=data.get("sender", "initiator"))
    H.HS_OVERRIDES = phy_overrides(phy)
    rng = np.random.default_rng(abs(hash(name)) % 2 ** 32)
    T = 0.0
    mk = lambda k, nm, ini, me, peer: (CNode if k == "c" else QtNode)(nm, phy, ini, dict(opts, node_id=me, peer_id=peer))
    # node ids 1 (A) and 2 (B): role auto -> A initiates
    a = mk(ak, "A", L.hsl_role_auto(1, 2) == 1, 1, 2); b = mk(bk, "B", L.hsl_role_auto(2, 1) == 1, 2, 1)
    t_up = None; t_done = None; qa = qb = None; hs_bursts = (0, 0); issued = {"A": 0, "B": 0}
    drop_ack = dab == "ack"
    pab = Path(rng, *ab, drops=() if drop_ack else dab); pba = Path(rng, *ba, drops=dba)
    n = int(DT * FS); acks_seen = 0; wall = time.time()
    full = bool(data) and data["mode"] == "full"
    if full:
        own_a, own_b = Path(rng, data["own"][0], data["own"][1], -150, delay_s=data["own"][2]), \
                       Path(rng, data["own"][0], data["own"][1], -150, delay_s=data["own"][2])
    while T < (330.0 if data is None else 700.0):
        ta, tb = a.radio.tick(n), b.radio.tick(n)
        if drop_ack and a.radio.active and any("tx BAT_ACK" in l for l in a.logs) and acks_seen == 0:
            pab.drops = [(T, T + 60.0)]; acks_seen = 1                           # lose the first BAT_ACK (and A's tail)
        if drop_ack and acks_seen == 1 and pab.drops and T > pab.drops[0][0] + 1 and not a.radio.active:
            pab.drops = []; acks_seen = 2
        ra, rb = pba.run(tb), pab.run(ta)
        if full:
            ra, rb = ra + own_a.run(ta), rb + own_b.run(tb)
            a.feed_raw(ra, a.radio.rx_n - n, a.radio.active, "full", opts.get("duplex"), a.result()["up"])
            b.feed_raw(rb, b.radio.rx_n - n, b.radio.active, "full", opts.get("duplex"), b.result()["up"])
        else:
            a.feed(np.zeros(n, np.float32) if a.radio.active else ra, a.radio.active)
            b.feed(np.zeros(n, np.float32) if b.radio.active else rb, b.radio.active)
        T += DT
        a.poll(); b.poll()
        A, B = a.result(), b.result()
        if A["failed"] or B["failed"]: break
        if A["up"] and B["up"] and data is None: break
        if A["up"] and B["up"] and t_up is None:
            if data.get("fill"):                          # payloads of each end's advertised capacity
                ca, cb = a.stats()["capacity"], b.stats()["capacity"]
                data = dict(data, a=[bytes((k * 31 + j) & 0xFF for j in range(ca)) for k in range(data["fill"])],
                            b=[bytes((k * 17 + j * 3) & 0xFF for j in range(cb)) for k in range(data["fill"])])
            t_up = T; qa, qb = list(data["a"]), list(data["b"]); hs_bursts = (len(a.idents), len(b.idents))
            if "drop_ab" in data: pab.drops = [(t_up + data["drop_ab"][0], t_up + data["drop_ab"][1])]
            if "drop_ba" in data: pba.drops = [(t_up + data["drop_ba"][0], t_up + data["drop_ba"][1])]
            if "noise_up" in data: pab.nz = pba.nz = 10 ** (data["noise_up"] / 20)
            if "noise_ab" in data: pab.nz = 10 ** (data["noise_ab"] / 20)
            if "noise_ba" in data: pba.nz = 10 ** (data["noise_ba"] / 20)
        if t_up is not None:
            for x, q, nm in ((a, qa, "A"), (b, qb, "B")):
                if q and len(x.sent) == issued[nm]: x.send(q.pop(0)); issued[nm] += 1
            lossy_done = data.get("lossy") and not qa and T > t_up + 60.0 and len(b"".join(b.got)) > 0 and not a.radio.busy()
            if lossy_done or (not qa and not qb and len(a.sent) == issued["A"] and len(b.sent) == issued["B"]
                    and b"".join(b.got) == b"".join(data["a"]) and b"".join(a.got) == b"".join(data["b"])):
                # the tables change during the link, half on show room / in trouble, full on the stream; compare them
                # once no update is in flight, i.e. each end's TX generation = the peer's RX generation, at most 30 s
                # after the data is in.  half-c-c failed about 1 run in 2 on a gen 1 still in flight, HEAD alike, 2026-11-23
                t_done = t_done or T
                ga, gb = a.stats().get("gen", (0, 0)), b.stats().get("gen", (0, 0))
                if (ga[0] == gb[1] and gb[0] == ga[1]) or T > t_done + 30.0: break
            if T > t_up + data.get("tmax", 300.0): break
    A, B = a.result(), b.result()
    ga, gb = a.stats().get("gen", (0, 0)), b.stats().get("gen", (0, 0))
    inflight = not (ga[0] == gb[1] and gb[0] == ga[1])
    # a table switch the peer has not confirmed yet: half confirms on the next frame, and with the data done there may be
    # none, so the two ends legitimately hold different generations; the tables are compared only when they agree
    ok = A["up"] and B["up"] and len(A["my"]) > 0 and (inflight or (A["my"] == B["peer"] and B["my"] == A["peer"]))
    dnote = f"\n    tables not compared: a switch still unconfirmed at the end (gen A {ga} B {gb})" if inflight else ""
    if data:
        sa, sb = a.stats(), b.stats()
        if data.get("lossy"):                             # lost chunks allowed: what came is in order, and some was lost
            ga_, wa_ = b"".join(b.got), b"".join(data["a"])
            dok = (0 < len(ga_) < len(wa_) and subseq(ga_, wa_) and sb.get("lost", 0) > 0 and all(a.sent))
        else:
            dok = (b"".join(b.got) == b"".join(data["a"]) and b"".join(a.got) == b"".join(data["b"])
                   and all(a.sent) and all(b.sent) and len(a.sent) == len(data["a"]) and len(b.sent) == len(data["b"]))
        if "plane" in data:                               # rate cap auto: both ends on the plane the tables call for
            dok = dok and sa.get("plane", "table") == data["plane"] and sb.get("plane", "table") == data["plane"]
        for k, x in (("log_a", a), ("log_b", b)):         # lines each end must have logged
            dok = dok and all(any(w in l for l in x.logs) for w in data.get(k, ()))
        if data.get("idn"):                               # in-frame IDs: each listening end heard the other's callsign
            ears = ((b, "A"),) if data["mode"] == "bcast" else ((b, "A"), (a, "B"))
            idok = all(IDN_CALL[src].decode() in x.idn_heard for x, src in ears)
            dnote += f"\n    in-frame IDs: A framed {a.idn_sent} heard {a.idn_heard[:2]}  B framed {b.idn_sent} heard {b.idn_heard[:2]}"
            dok = dok and idok
        if data.get("rsv"):                               # the window path: the sender reserved windows
            dok = dok and sa.get("rsv", 0) > 0
        if data.get("mel"):                               # frames played score steps and were taken on them
            dok = dok and sb.get("mel_rx", 0) > 0 and any("schedule steps" in l for l in a.logs) \
                and (not data["b"] or sa.get("mel_rx", 0) > 0)
        # station ID (session.play's ident flag): never on a handshake burst; after link-up only on oneway frames, every one
        # of them but the in-frame IDN1 frames, which carry the ID themselves
        ido = data["mode"] == "bcast" or all(sum(x.idents[:k]) == 0 and sum(x.idents[k:]) == (st["tx"] - getattr(x, "idn_sent", 0) if data["mode"] in ("oneway", "stream", "arq") else 0)
                  and (full or len(x.idents) - k >= st["tx"]) for x, k, st in ((a, hs_bursts[0], sa), (b, hs_bursts[1], sb)))
        dok = dok and ido
        ok = ok and dok
        dnote += (f"\n    data {data['mode']}{'/' + data.get('sender', '') if data['mode'] != 'half' else ''}: "
                 f"{'ok' if dok else 'WRONG'}{'' if ido else ' (IDENT FLAGS)'} in {T - t_up if t_up else -1:.0f}s  A->B {len(b''.join(b.got))}/{len(b''.join(data['a']))} B "
                 f"B->A {len(b''.join(a.got))}/{len(b''.join(data['b']))} B  sent A {a.sent} B {b.sent}  A {sa}  B {sb}")
    print(f"{name:18s} {'PASS' if ok else 'FAIL'}  A({ak}) {'up' if A['up'] else 'down ' + A['why']} {A['t']:.0f}s tx {A['n_tx']}"
          f"  B({bk}) {'up' if B['up'] else 'down ' + B['why']} {B['t']:.0f}s tx {B['n_tx']}  tables {len(A['my'])}/{len(A['peer'])} B"
          f"  decode CPU A {A['decode_s']:.1f}s B {B['decode_s']:.1f}s  wall {time.time() - wall:.0f}s" + dnote)
    if not ok or os.environ.get("HSL_VERBOSE"):
        for l in sorted(a.logs + b.logs, key=lambda s: float(s.split()[0])): print("   ", l)
    for x in (a, b):
        if isinstance(x, CNode):
            L.hsl_free(x.h)
            if x.ec: L.dx_ec_free(x.ec)
    return ok

names = sys.argv[2:] or list(SCEN)
res = [run(nm) for nm in names]
print("PASS" if all(res) else f"{res.count(False)} FAILED")
sys.exit(0 if all(res) else 1)
