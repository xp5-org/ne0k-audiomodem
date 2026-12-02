"""hs_link.c: the half-duplex station ID slot and the TX rules asked before keying, two C nodes in virtual time.

    (from ne0k-c89nuklear_gui/) build /tmp/hs_link.so as regress/hs_link_regress.py says, then
    python3 regress/txsched_regress.py /tmp/hs_link.so [scenario ...]

The channel, the C node and the virtual clock are hs_link_regress.py's own, read from that file.  Scenarios:

  id-ext          an OFDM station ID, N0CALL, about 5.9 s, longer than a 5 s window's 3 s slot: A sends IDX1 and the
                  ID over one added window, a 10 s slot; B skips it and hears the ID; data both ways after it, no retry
  id-ext12        the same with a 12-character callsign, about 7.2 s: two added windows, a 15 s slot
  id-plain        an ID that fits the slot: the plain window slot, no IDX1
  hold-window     the TX rules hold A for 30 s: A's windows are skipped, no send is spent on a retry, the data lands
                  after the hold
  refuse-half     the rules refuse A's frames outright: the send fails at once, nothing counts as sent
  refuse-oneway   the same on a oneway link: sent(0), no frame counted

Exit 0 = every scenario passed."""
import sys, os, ctypes as C, numpy as np, contextlib, io, time, importlib.util
from pathlib import Path
if importlib.util.find_spec("reedsolo") is None:               # the C RS core, as ofdm_link._imports picks it
    os.environ.setdefault("RS_BACKEND", "c")

HERE = Path(__file__).resolve().parent
_src = (HERE / "hs_link_regress.py").read_text()
NS = {"__name__": "hs_link_harness", "__file__": str(HERE / "hs_link_regress.py")}
exec(compile(_src[:_src.index("names = sys.argv[2:]")], "hs_link_regress.py", "exec"), NS)
L, H, FS, DT = NS["L"], NS["H"], NS["FS"], NS["DT"]

IDENT = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
class Io(C.Structure):                                       # hsl_io in full: ident is the last field
    _fields_ = NS["Io"]._fields_ + [("ident", IDENT)]
NS["Io"] = Io
L.hsl_new.argtypes = [C.POINTER(NS["Cfg"]), C.POINTER(Io), C.c_char_p, C.c_int]
class St(C.Structure):                                       # hsl_status with room to spare: hsl_get writes the whole C struct
    _fields_ = NS["St"]._fields_ + [("_room", C.c_char * 1024)]
NS["St"] = St
L.hsl_get.argtypes = [C.c_void_p, C.POINTER(St)]
IDSLOT = C.CFUNCTYPE(C.c_void_p, C.c_void_p, C.POINTER(C.c_long))
IDSENT = C.CFUNCTYPE(None, C.c_void_p, C.c_long, C.c_char_p)
GATE = C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_double, C.POINTER(C.c_double), C.c_void_p, C.c_int)
L.hsl_set_ident.argtypes = [C.c_void_p, IDSLOT, IDSENT, C.c_void_p]
L.hsl_set_gate.argtypes = [C.c_void_p, GATE, C.c_void_p]
L.hsl_tx_refused.restype = C.c_long; L.hsl_tx_refused.argtypes = [C.c_void_p]
L.hsl_id_ext_windows.restype = C.c_int; L.hsl_id_ext_windows.argtypes = [C.c_double, C.c_double, C.c_double]
LIBC = C.CDLL(None)
LIBC.malloc.restype = C.c_void_p; LIBC.malloc.argtypes = [C.c_size_t]

PHY = NS["PHY_HS"]
G0 = NS["G0"]


def ofdm_id(call, band):
    """ident.ofdm_id_frame: MSG_IDENT at G = 1, scaled like a handshake message"""
    with contextlib.redirect_stdout(io.StringIO()):
        a = H.make_msg_audio(FS, H.MSG_IDENT, 0, H.ident_body(call), band)
        a, _ = H.scale_hs_tx(a, 0.6, FS, is_probe=False, band=band)
    return np.asarray(a, np.float32)


class Node(NS["CNode"]):
    def __init__(self, name, initiator, opts):
        super().__init__(name, PHY, initiator, opts)
        self.id_pcm, self.id_due, self.id_sent = None, False, []
        self.hold = lambda dur: 0.0                           # seconds held, None = refused
        def slot(u, n):
            if not self.id_due or self.id_pcm is None:
                return None
            x = self.id_pcm
            p = LIBC.malloc(4 * len(x))
            C.memmove(p, x.ctypes.data, 4 * len(x))
            n[0] = len(x)
            return p
        def sent(u, n, why):
            self.id_due = False; self.id_sent.append((n, why.decode()))
        def gate(u, dur, wait, why, cap):
            w = self.hold(dur)
            if w is None:
                C.memmove(why, b"test rule: refused\0", 19)
                return 0
            wait[0] = w
            return 1
        self._cb3 = (IDSLOT(slot), IDSENT(sent), GATE(gate))
        L.hsl_set_ident(self.h, self._cb3[0], self._cb3[1], None)
        L.hsl_set_gate(self.h, self._cb3[2], None)


def run(name):
    NS["T"] = 0.0
    mode = "oneway" if name == "refuse-oneway" else "half"
    opts = dict(NS["DOPTS"], mode=mode, sender="initiator")
    H.HS_OVERRIDES = NS["phy_overrides"](PHY)
    rng = np.random.default_rng(abs(hash(name)) % 2 ** 32)
    a = Node("A", L.hsl_role_auto(1, 2) == 1, dict(opts, node_id=1, peer_id=2))
    b = Node("B", L.hsl_role_auto(2, 1) == 1, dict(opts, node_id=2, peer_id=1))
    pab, pba = NS["Path"](rng, *G0), NS["Path"](rng, *G0)
    n = int(DT * FS)
    t_up, sends, stage = None, [], 0
    a_msgs = [b"after the id, A to B", b"second from A"]
    b_msgs = [b"B answers"]
    retry_at_release = None
    while NS["T"] < 700.0:
        T = NS["T"]
        ta, tb = a.radio.tick(n), b.radio.tick(n)
        ra, rb = pba.run(tb), pab.run(ta)
        a.feed(np.zeros(n, np.float32) if a.radio.active else ra, a.radio.active)
        b.feed(np.zeros(n, np.float32) if b.radio.active else rb, b.radio.active)
        NS["T"] = T + DT
        a.poll(); b.poll()
        A, B = a.result(), b.result()
        if A["failed"] or B["failed"]:
            break
        if not (A["up"] and B["up"]):
            continue
        if t_up is None:
            t_up = NS["T"]
            st = NS["St"](); L.hsl_get(a.h, C.byref(st))
            band = (st.f_lo, st.f_hi)
            if name.startswith("id-ext"):
                a.id_pcm, a.id_due = ofdm_id(ID_CALL[name], band), True
            elif name == "id-plain":
                a.id_pcm = (0.3 * np.sin(2 * np.pi * 1800 * np.arange(int(1.5 * FS)) / FS)).astype(np.float32)
                a.id_due = True
            elif name == "hold-window":
                rel = t_up + 30.0
                a.hold = lambda dur, rel=rel: max(0.0, rel - NS["T"])
            elif name.startswith("refuse"):
                a.hold = lambda dur: None
            a.send(a_msgs[0]); sends.append("A")
            if mode == "half":
                b.send(b_msgs[0])
        if name == "hold-window" and retry_at_release is None and NS["T"] >= t_up + 30.0:
            retry_at_release = a.stats()["retry"]
        if name.startswith("refuse"):
            if a.sent or NS["T"] > t_up + 60.0:
                break
            continue
        if stage == 0 and a.got and len(a.sent) >= 1:
            a.send(a_msgs[1]); stage = 1
        if stage == 1 and len(a.sent) >= 2 and len(b.sent) >= 1:
            break
        if NS["T"] > t_up + 200.0:
            break
    sa, sb = a.stats(), b.stats()
    al, bl = "\n".join(a.logs), "\n".join(b.logs)
    checks = []
    def ck(ok, what):
        checks.append((bool(ok), what))
    ck(t_up is not None, "link up")
    if name.startswith("id-ext"):
        call, ext = ID_CALL[name], ID_EXT[name]
        added = f"{ext} window{'s' * (ext != 1)} added"
        ck(f"IDX windows={ext}" in al and added in al, f"A sends IDX1 and an extended slot, {added}")
        ck(f"rx IDX: the peer's station ID slot adds {ext} window{'s' * (ext != 1)}" in bl, "B reads IDX1")
        ck(f"hs rx IDENT DE {call}" in bl, "B hears the OFDM ID")
        ck(a.id_sent and a.id_sent[0][1] == f"window slot, {added}", f"ID booked as sent: {a.id_sent}")
        ck(b.got == a_msgs and a.got == b_msgs, f"data both ways after the ID: A->B {b.got} B->A {a.got}")
        ck(sa["retry"] == 0 and sb["retry"] == 0, f"no retries: {sa['retry']} {sb['retry']}")
    elif name == "id-plain":
        ck(a.id_sent and a.id_sent[0][1] == "window slot", f"plain window slot: {a.id_sent}")
        ck("IDX" not in al and "rx IDX" not in bl, "no IDX1 frame")
        ck(b.got == a_msgs and a.got == b_msgs, f"data both ways: {b.got} {a.got}")
    elif name == "hold-window":
        ck("TX rules hold" in al and "not inside this window" in al, "A logs the hold once")
        ck(retry_at_release == 0, f"no retry spent while held: {retry_at_release}")
        ck(b.got == a_msgs and a.got == b_msgs, f"data lands after the hold: {b.got} {a.got}")
        ck(sa["fail"] == 0, "no failed send")
    elif name.startswith("refuse"):
        ck(a.sent and a.sent[0] is False, f"the send fails: {a.sent}")
        ck(sa["tx"] == 0, f"nothing counted as sent: tx_frames {sa['tx']}")
        ck(L.hsl_tx_refused(a.h) >= 1, f"refusals counted: {L.hsl_tx_refused(a.h)}")
        ck(not b.got, "B got nothing")
        ck("refused by the TX rules" in al, "A says why")
    ok = all(c for c, _ in checks)
    print(f"{'PASS' if ok else 'FAIL'} {name}  up at {t_up}  A {sa}  B {sb}", flush=True)
    for c, w in checks:
        print(f"    {'ok ' if c else 'BAD'} {w}")
    if not ok:
        for line in (a.logs + b.logs)[-60:]:
            print("      " + line)
    return ok


def unit():
    """hsl_id_ext_windows against ofdm_link.id_ext_windows' cases"""
    cases = [(2.9, 0), (3.0, 0), (3.01, 1), (8.0, 1), (8.01, 2), (13.0, 2), (13.01, 3)]
    bad = [(nd, want, L.hsl_id_ext_windows(nd, 5.0, 1.0)) for nd, want in cases if L.hsl_id_ext_windows(nd, 5.0, 1.0) != want]
    print(("PASS" if not bad else "FAIL") + f" id_ext_windows {bad or ''}", flush=True)
    return not bad


ID_CALL = {"id-ext": "N0CALL", "id-ext12": "VK2ABC/P1234"}
ID_EXT = {"id-ext": 1, "id-ext12": 2}
SCEN = ["id-ext", "id-ext12", "id-plain", "hold-window", "refuse-half", "refuse-oneway"]
if __name__ == "__main__":
    names = sys.argv[2:] or SCEN
    results = [unit()] + [run(nm) for nm in names]
    sys.exit(0 if all(results) else 1)
