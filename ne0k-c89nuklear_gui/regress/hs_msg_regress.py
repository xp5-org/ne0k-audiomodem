"""hs_msg.c (handshake messages on RobustLink) vs the Qt app's Python (ofdm_handshake / ofdm_modem).

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o /tmp/hs_msg.so hs_msg.c hs_dec.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_rl.c ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/hs_msg_regress.py /tmp/hs_msg.so [dmax]

Checks pack_msg / unpack_msg; the MSG_IDENT station ID: ident_body / ident_call, and a 12-character callsign
C TX -> Python RX and Python TX -> C RX on the ham band at 6 dB of the channel's coloured noise; geometry_step_cap / bootstrap_groups / fast_groups_for / make_msg_audio's G
choice, the TX waveform sample for sample, and try_decode_msg both ways (Python TX -> C RX, C TX -> Python RX)
plus the two decoders on the same channel captures.  Exit 0 = pass."""
import sys, ctypes as C, numpy as np, contextlib, io
from scipy.signal import lfilter
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
L = C.CDLL(sys.argv[1])
FS = 48000
class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("pilot_spacing", C.c_int), ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double),
                ("robust_only", C.c_int)]
class Inf(C.Structure):
    _fields_ = [("mtype", C.c_int), ("len", C.c_int), ("groups", C.c_int), ("n_sym", C.c_int), ("cluster", C.c_int),
                ("proof", C.c_uint), ("start", C.c_long), ("coherence", C.c_double), ("evm_pct", C.c_double)]
U8 = C.POINTER(C.c_ubyte); DP = C.POINTER(C.c_double)
DMAX = int(sys.argv[2]) if len(sys.argv) > 2 else 1   # receive decimation cap: 1 is the port at 48 kHz, 4 the 12 kHz receiver
L.hsm_new_dec.restype = C.c_void_p; L.hsm_new_dec.argtypes = [C.POINTER(Cfg), C.c_long, C.c_int, C.c_char_p, C.c_int]
L.hsm_rx_decim.argtypes = [C.c_void_p]
L.hsm_free.argtypes = [C.c_void_p]
for f in ("hsm_n_occupied", "hsm_step_cap", "hsm_bootstrap_groups"): getattr(L, f).argtypes = [C.c_void_p]
L.hsm_fast_groups.argtypes = [C.c_void_p, U8, C.c_int]
L.hsm_groups_for.argtypes = [C.c_void_p, C.c_int, U8, C.c_int]
L.hsm_tx_len.restype = C.c_long; L.hsm_tx_len.argtypes = [C.c_void_p, C.c_int, C.c_int]
L.hsm_tx_build.restype = C.c_long; L.hsm_tx_build.argtypes = [C.c_void_p, U8, C.c_int, C.c_int, DP, C.c_long]
L.hsm_rx.argtypes = [C.c_void_p, DP, C.c_long, C.c_int, U8, C.c_int, C.POINTER(Inf)]
L.hsm_pack.argtypes = [C.c_int, C.c_uint, U8, C.c_int, U8, C.c_int]
L.hsm_unpack.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_int), C.POINTER(C.c_uint), C.c_void_p, C.POINTER(C.c_int)]

def ub(b): return (C.c_ubyte * (len(b) + 1)).from_buffer_copy(bytes(b) + b"\0")
def dbuf(a): a = np.ascontiguousarray(a, np.float64); return a, a.ctypes.data_as(DP)

GEOS = [  # cp, lo, hi, pilot  (messages always n_fft 1024)
    (0.25, 400, 4000, 8),     # HS_BAND
    (0.5, 400, 9000, 8),      # laptop OTA
    (0.375, 400, 9000, 8),    # c89 4096 / 0.375 page
    (0.25, 200, 2700, 8),     # ham band
    (0.125, 600, 3000, 4),    # short CP: geometry cap bites
]
rng = np.random.default_rng(11); fails = 0; cases = 0
def bad(msg):
    global fails; fails += 1; print("FAIL", msg)

# ---- pack / unpack -----------------------------------------------------------------------------
for t in range(300):
    mt = int(rng.integers(0, 15)); pf = int(rng.integers(0, 65536)); body = bytes(rng.integers(0, 256, int(rng.integers(0, 140))).astype(np.uint8))
    out = (C.c_ubyte * 256)(); n = L.hsm_pack(mt, pf, ub(body), len(body), out, 256)
    py = H.pack_msg(mt, pf, body)
    if bytes(out[:n]) != py: bad(f"pack {mt} {len(body)}")
    blob = bytearray(py)
    if t % 3 == 1 and len(blob) > 5: blob[int(rng.integers(0, len(blob)))] ^= 1 << int(rng.integers(0, 8))
    if t % 7 == 2: blob = blob[:int(rng.integers(0, 6))]
    m, p, bl = C.c_int(), C.c_uint(), C.c_int()
    rc = L.hsm_unpack(ub(blob), len(blob), C.byref(m), C.byref(p), None, C.byref(bl))
    pu = H.unpack_msg(bytes(blob))
    if (rc == 0) != (pu is not None) or (pu and (pu[0] != m.value or pu[1] != p.value or len(pu[2]) != bl.value)):
        bad(f"unpack {bytes(blob).hex()} c={rc} py={pu}")
    cases += 1
print(f"pack/unpack: {cases} cases")

def bat_tables(n_data):
    """raw wire tables of the shapes a probe produces: allocate -> fit_wire -> bytes"""
    out = []
    for kind in range(8):
        if kind == 0: b = np.zeros(n_data, int)
        elif kind == 1: b = np.full(n_data, 2)
        elif kind == 2: b = rng.choice([0, 1, 2], n_data, p=[.6, .2, .2])
        elif kind == 3: b = rng.choice([0, 2], n_data, p=[.9, .1])
        elif kind == 4: b = np.where(np.arange(n_data) % 9 < 4, 2, 0)          # comb aliasing with G
        elif kind == 5: b = np.where(np.arange(n_data) < n_data // 3, 2, 0)
        elif kind == 6: b = rng.choice([0, 1, 2, 4], n_data)
        else: b = np.where(rng.random(n_data) < 0.35, 1, 0)
        out.append(H.bat_to_bytes(H.bat_fit_wire(b)))
    return out

# ---- G rule ------------------------------------------------------------------------------------
gcases = 0
handles = {}
for geo in GEOS:
    cp, lo, hi, pil = geo
    H.HS_OVERRIDES = {"cp_ratio": cp, "pilot_spacing": pil}
    band = (float(lo), float(hi))
    cfg = H.hs_msg_cfg(FS, band)
    err = C.create_string_buffer(200)
    h = L.hsm_new_dec(C.byref(Cfg(FS, pil, cp, lo, hi)), 60 * FS, DMAX, err, 200)
    if not h: bad(f"hsm_new {geo}: {err.value}"); continue
    print(f"  {geo}: receive decimation {L.hsm_rx_decim(h)}")
    handles[geo] = h
    if L.hsm_n_occupied(h) != cfg["n_occupied"]: bad(f"n_occ {geo}")
    if L.hsm_step_cap(h) != H.geometry_step_cap(cfg): bad(f"step_cap {geo} c={L.hsm_step_cap(h)} py={H.geometry_step_cap(cfg)}")
    if L.hsm_bootstrap_groups(h) != H.bootstrap_groups(cfg): bad(f"bootstrap {geo}")
    nd = H.hs_cfg(FS, band)["n_data_carriers"]
    for tb in bat_tables(nd) + [b"", bytes([0xFF]), bytes(rng.integers(0, 256, 40).astype(np.uint8))]:
        for mt in (1, 2, 3, 4, 5, 6, 7, 13):
            pyG = 1 if mt in H.HS_RL_ALWAYS_ROBUST else (H.fast_groups_for(tb, cfg) if tb else H.bootstrap_groups(cfg))
            cG = L.hsm_groups_for(h, mt, ub(tb) if tb else None, len(tb))
            if pyG != cG: bad(f"G {geo} mt{mt} table {tb[:8].hex()}.. c={cG} py={pyG}")
            gcases += 1
    print(f"geometry cp {cp} {lo}-{hi}: n_occ {cfg['n_occupied']} step_cap {H.geometry_step_cap(cfg)} bootstrap G {H.bootstrap_groups(cfg)}")
print(f"G rule: {gcases} cases")

# ---- TX waveform --------------------------------------------------------------------------------
def c_tx(h, msg, G):
    n = L.hsm_tx_len(h, len(msg), G); a = np.zeros(n); _, p = dbuf(a)
    if L.hsm_tx_build(h, ub(msg), len(msg), G, a.ctypes.data_as(DP), n) != n: return None
    return a
txc = 0
for geo, h in handles.items():
    cp, lo, hi, pil = geo
    H.HS_OVERRIDES = {"cp_ratio": cp, "pilot_spacing": pil}
    band = (float(lo), float(hi))
    for G in (1, 2, 4, 8):
        for blen in (0, 2, 17, 60, 128):
            body = bytes(rng.integers(0, 256, blen).astype(np.uint8))
            msg = H.pack_msg(1, int(rng.integers(0, 65536)), body)
            with contextlib.redirect_stdout(io.StringIO()):
                py = H.make_msg_audio(FS, 1, int.from_bytes(msg[1:3], "big"), body, band, n_groups=G)
            ca = c_tx(h, msg, G)
            if ca is None or len(ca) != len(py): bad(f"tx len {geo} G{G} {blen}: c={None if ca is None else len(ca)} py={len(py)}"); continue
            e = np.max(np.abs(ca - py)) / max(np.max(np.abs(py)), 1e-12)
            if e > 1e-9: bad(f"tx wave {geo} G{G} {blen}: rel err {e:.2e}")
            txc += 1
print(f"TX waveform: {txc} cases")

# ---- RX ------------------------------------------------------------------------------------------
def chan(x, snr_db, rt60, pre=1.5, post=1.0):
    n = max(1, int(rt60 * FS)); t = np.arange(n) / FS
    ir = rng.standard_normal(n) * np.exp(-6.9 * t / max(rt60, 1e-3)); ir[0] = 1.0; ir /= np.sqrt(np.sum(ir ** 2))
    y = np.convolve(x, ir)
    a, b = int(pre * FS), int(post * FS)
    nz = lfilter([1.0], [1, -0.9], rng.standard_normal(len(y) + a + b))
    sig = np.sqrt(np.mean(x ** 2)); nz *= sig / np.sqrt(np.mean(nz ** 2)) / 10 ** (snr_db / 20)
    nz[a:a + len(y)] += y
    return nz

def c_rx(h, cap, fast_ok=1):
    a, p = dbuf(cap); out = (C.c_ubyte * 300)(); inf = Inf()
    n = L.hsm_rx(h, p, len(a), fast_ok, out, 300, C.byref(inf))
    return (bytes(out[:n]), inf) if n > 0 else (None, inf)

def py_rx(cap, band, fast_ok=True):
    with contextlib.redirect_stdout(io.StringIO()):
        st = {}
        got = H.try_decode_msg(cap, FS, rates=(FS,), band=band, fast_ok=fast_ok, stats_out=st)
    return got, st

rxc = agree = c_only = py_only = both_ok = 0
SNRS = (20, 8, 2, -2, -6, -9)
for geo, h in handles.items():
    cp, lo, hi, pil = geo
    H.HS_OVERRIDES = {"cp_ratio": cp, "pilot_spacing": pil}
    band = (float(lo), float(hi))
    cfg = H.hs_msg_cfg(FS, band)
    for G in sorted({1, H.bootstrap_groups(cfg), 4, 8}):
        if G > cfg["n_occupied"] // 6 and G > 1: continue
        for snr in SNRS:
            for rt in (0.0, 0.15):
                mt = int(rng.choice([1, 2, 3, 4]))
                body = bytes(rng.integers(0, 256, int(rng.choice([0, 2, 40, 120]))).astype(np.uint8))
                pf = int(rng.integers(0, 65536)); msg = H.pack_msg(mt, pf, body)
                for src in ("py", "c"):
                    if src == "py":
                        with contextlib.redirect_stdout(io.StringIO()):
                            tx = H.make_msg_audio(FS, mt, pf, body, band, n_groups=G)
                    else:
                        tx = c_tx(h, msg, G)
                    cap = chan(np.asarray(tx, np.float64), snr, rt)
                    cg, inf = c_rx(h, cap)
                    pg, st = py_rx(cap, band)
                    c_ok = cg == msg; p_ok = pg is not None and pg[1:] == (mt, pf, body)
                    if cg is not None and not c_ok: bad(f"C decoded a WRONG message {geo} G{G} snr{snr}")
                    if pg is not None and not p_ok: bad(f"Py decoded a WRONG message {geo} G{G} snr{snr}")
                    rxc += 1
                    if c_ok == p_ok:
                        agree += 1
                        if c_ok:
                            both_ok += 1
                            if inf.groups != G or abs(inf.start - st.get("frame_start", -99)) > (8 if DMAX > 1 else 0):
                                bad(f"lock differs {geo} G{G} snr{snr}: C G{inf.groups} start {inf.start} py start {st.get('frame_start')}")
                    else:
                        if c_ok: c_only += 1
                        else: py_only += 1
                        print(f"  disagree {src}-TX cp{cp} {lo}-{hi} G{G} snr {snr} rt {rt}: C {'ok' if c_ok else 'miss'} (coh {inf.coherence:.3f})"
                              f" py {'ok' if p_ok else 'miss'} (coh {st.get('coherence')})")
print(f"RX: {rxc} captures, both decode {both_ok}, agree {agree}, C-only {c_only}, Py-only {py_only}")
# decoders differ only in float order (ofdm_acq float32 ring vs numpy), so a capture right at the gate may
# split; more than 3 % disagreement, or any Py-only skew beyond that, is a port bug
if rxc and (rxc - agree) > max(1, 0.03 * rxc): bad(f"RX disagreement {rxc - agree}/{rxc}")
# ---- MSG_IDENT: the ham station ID, always G = 1 ------------------------------------------------------------------
L.hsm_ident_body.argtypes = [C.c_char_p, U8]
L.hsm_ident_call.argtypes = [U8, C.c_int, C.c_char_p]
for call in ("N0CALL", " vk2abc/p1234 ", "A", "DL1-ABCDEFGH", "", "ABCDEFGHIJKLM", "N0 CALL", "N0CALL!", "n0call"):
    out = (C.c_ubyte * 16)(); n = L.hsm_ident_body(call.encode(), out)
    try:
        py = H.ident_body(call)
    except ValueError:
        py = None
    if (n < 0) != (py is None) or (py is not None and bytes(out[:n]) != py): bad(f"ident_body {call!r}: c {n} py {py}")
    raw = call.encode()
    cb = C.create_string_buffer(16)
    rc = L.hsm_ident_call(ub(raw), len(raw), cb)
    if (rc == 0) != (H.ident_call(raw) is not None) or (rc == 0 and cb.value.decode() != H.ident_call(raw)):
        bad(f"ident_call {call!r}")
ham = handles[(0.25, 200, 2700, 8)]
rng = np.random.default_rng(13)
H.HS_OVERRIDES = {"cp_ratio": 0.25, "pilot_spacing": 8}
band = (200.0, 2700.0)
for call in (b"VK2ABC/P1234", b"N0CALL"):
    msg = H.pack_msg(H.MSG_IDENT, 0, call)
    if L.hsm_groups_for(ham, H.MSG_IDENT, None, 0) != 1: bad("IDENT G != 1")
    a = c_tx(ham, msg, 1)
    with contextlib.redirect_stdout(io.StringIO()):
        py_tx = H.make_msg_audio(FS, H.MSG_IDENT, 0, call, band)
    if a is None or len(py_tx) != len(a) or np.max(np.abs(py_tx - a)) > 1e-9 * np.max(np.abs(py_tx)):
        bad(f"IDENT TX waveform {call}"); continue
    for src, tx in (("C", a), ("Py", py_tx)):
        cap = chan(np.asarray(tx, np.float64), 6.0, 0.05)
        if src == "C":
            pg, _ = py_rx(cap, band, fast_ok=False)
            ok = pg is not None and pg[1] == H.MSG_IDENT and H.ident_call(pg[3]) == call.decode()
        else:
            cg, inf = c_rx(ham, cap, 0)
            cb = C.create_string_buffer(16)
            ok = (cg is not None and inf.mtype == H.MSG_IDENT and inf.groups == 1
                  and L.hsm_ident_call(ub(cg[5:]), len(cg) - 5, cb) == 0 and cb.value == call)
        print(f"IDENT {call.decode():>12} {src} TX -> {'Py' if src == 'C' else 'C'} RX at 6 dB: {'ok' if ok else 'MISS'}")
        if not ok: bad(f"IDENT {call} {src} TX not decoded")

for h in handles.values(): L.hsm_free(h)
print("PASS" if not fails else f"{fails} FAILURES")
sys.exit(1 if fails else 0)
