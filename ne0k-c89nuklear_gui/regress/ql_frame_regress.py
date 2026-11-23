"""ql_frame.c (the Qt OFDM data frame) vs the Qt app's Python (ofdm_link.pack_frame / make_data_audio /
AdaptiveDemodulator.decode_samples + OfdmLink._frame_from).

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o /tmp/ql_frame.so ql_frame.c hs_wire.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/ql_frame_regress.py /tmp/ql_frame.so

Checks pack_frame / unpack_frame, the data waveform sample for sample, and decode + _frame_from on the same
channel captures (whole frames, SNR sweep, reverb, cut bursts, a lost chunk, two frames in one capture).
Exit 0 = pass."""
import sys, ctypes as C, numpy as np, contextlib, io
from scipy.signal import lfilter
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
L = C.CDLL(sys.argv[1])
FS = 48000
HDR = 6
class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("chunk_bytes", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double)]
class Rx(C.Structure):
    _fields_ = [("n_stats", C.c_int), ("n_chunks", C.c_int), ("contiguous", C.c_int), ("evm_pct", C.c_double),
                ("first_start", C.c_long), ("last_start", C.c_long), ("body_len", C.c_int),
                ("body", C.c_ubyte * (64 * 256))]
U8 = C.POINTER(C.c_ubyte); DP = C.POINTER(C.c_double)
L.qlf_new.restype = C.c_void_p
L.qlf_new.argtypes = [C.POINTER(Cfg), U8, C.c_int, U8, C.c_int, C.c_char_p, C.c_int]
L.qlf_free.argtypes = [C.c_void_p]
L.qlf_tx_len.restype = C.c_long; L.qlf_tx_len.argtypes = [C.c_void_p, C.c_int]
L.qlf_tx.restype = C.c_long; L.qlf_tx.argtypes = [C.c_void_p, U8, C.c_int, DP, C.c_long]
L.qlf_decode.argtypes = [C.c_void_p, DP, C.c_long, C.POINTER(Rx)]
L.qlf_pack.argtypes = [C.c_int, C.c_int, C.c_int, C.c_int, U8, C.c_int, U8]
L.qlf_unpack.argtypes = [U8, C.c_int, C.POINTER(C.c_int), C.POINTER(C.c_int), C.POINTER(C.c_int), C.POINTER(C.c_int),
                         C.POINTER(U8), C.POINTER(C.c_int)]

def ub(b): return (C.c_ubyte * (len(b) + 1)).from_buffer_copy(bytes(b) + b"\0")
def dbuf(a): a = np.ascontiguousarray(a, np.float64); return a, a.ctypes.data_as(DP)

def pack_frame(seq, ack, data, src, dst):           # ofdm_link.pack_frame (without the module's Qt imports)
    head = bytes([(src << 4) | dst, seq & 0xFF, ack & 0xFF, len(data)])
    return head + H.crc16(head + data).to_bytes(2, "big") + data
def unpack_frame(raw):
    if len(raw) < HDR: return None
    addr, seq, ack, n = raw[0], raw[1], raw[2], raw[3]
    if len(raw) < HDR + n: return None
    data = raw[HDR:HDR + n]
    if H.crc16(raw[:4] + data) != int.from_bytes(raw[4:6], "big"): return None
    return addr >> 4, addr & 0xF, seq, ack, data
def frame_from(chunks):                              # OfdmLink._frame_from, the decode half
    if not (chunks and sorted(chunks) == list(range(len(chunks)))): return None
    return unpack_frame(b"".join(chunks[k] for k in sorted(chunks)))

rng = np.random.default_rng(5); fails = 0
def bad(msg):
    global fails; fails += 1; print("FAIL", msg)

# ---- pack / unpack -------------------------------------------------------------------------------
n_pk = 0
for t in range(400):
    src, dst = int(rng.integers(0, 16)), int(rng.integers(0, 16)); seq, ack = int(rng.integers(0, 256)), int(rng.integers(0, 256))
    data = bytes(rng.integers(0, 256, int(rng.integers(0, 256))).astype(np.uint8))
    out = (C.c_ubyte * 300)(); n = L.qlf_pack(src, dst, seq, ack, ub(data), len(data), out)
    py = pack_frame(seq, ack, data, src, dst)
    if bytes(out[:n]) != py: bad(f"pack {src} {dst} {len(data)}")
    blob = bytearray(py + bytes(rng.integers(0, 256, int(rng.integers(0, 40))).astype(np.uint8)))   # chunk padding
    if t % 3 == 1: blob[int(rng.integers(0, len(blob)))] ^= 1 << int(rng.integers(0, 8))
    if t % 7 == 2: blob = blob[:int(rng.integers(0, len(blob)))]
    a = [C.c_int() for _ in range(4)]; dp = U8(); dn = C.c_int()
    bb = ub(blob); rc = L.qlf_unpack(bb, len(blob), *[C.byref(x) for x in a], C.byref(dp), C.byref(dn))
    pu = unpack_frame(bytes(blob))
    if (rc == 1) != (pu is not None) or (pu and (pu[:4] != tuple(x.value for x in a) or pu[4] != bytes(dp[:dn.value]))):
        bad(f"unpack {bytes(blob).hex()[:40]} c={rc} py={pu is not None}")
    n_pk += 1
print(f"pack/unpack: {n_pk} cases")

GEOS = [  # n_fft, cp, lo, hi, pilot
    (1024, 0.25, 400, 4000, 8),      # HS_BAND
    (1024, 0.5, 400, 9000, 8),       # laptop OTA page
    (4096, 0.375, 400, 9000, 8),     # c89 4096 / 0.375 page
    (2048, 0.25, 200, 2700, 8),      # ham band
]
def snap(nf, lo, hi):
    sp = FS / nf
    return max(1, int(np.ceil(lo / sp))) * sp, min(nf // 2 - 1, int(np.floor(hi / sp))) * sp

def table(n, kind):
    if kind == 0: b = np.full(n, 2)
    elif kind == 1: b = rng.choice([0, 1, 2], n, p=[.3, .3, .4])
    elif kind == 2: b = np.where(np.arange(n) < n // 3, 2, 0)
    elif kind == 3: b = rng.choice([0, 1, 2, 3, 4], n)
    else: b = np.where(rng.random(n) < 0.5, 1, 0)
    if not b.any(): b[0] = 1
    return H.bat_to_bytes(H.bat_fit_wire(b))

n_tx = n_rx = 0; agree_dec = agree_miss = 0
for nf, cp, lo, hi, pil in GEOS:
    H.HS_OVERRIDES = dict(n_fft=nf, cp_ratio=cp, pilot_spacing=pil)
    band = snap(nf, lo, hi)
    for chunk in (32, 64, 255):
        cfg = H.hs_data_cfg(FS, band, chunk)
        nd = cfg["n_data_carriers"]
        for kind in range(5):
            raw = table(nd, kind)
            bat = H.data_bat(raw, FS, band, chunk)
            cc = Cfg(FS, nf, pil, chunk, cp, band[0], band[1]); err = C.create_string_buffer(200)
            q = L.qlf_new(C.byref(cc), ub(raw), len(raw), ub(raw), len(raw), err, 200)
            if not q: bad(f"qlf_new {nf} {cp} {chunk} {kind}: {err.value}"); continue
            # ---- TX waveform ----
            for _ in range(2):
                data = bytes(rng.integers(0, 256, int(rng.integers(0, 256))).astype(np.uint8))
                body = pack_frame(int(rng.integers(0, 256)), int(rng.integers(0, 256)), data, 1, 2)
                py = np.asarray(H.make_data_audio(FS, body, bat, band, chunk), float)
                nl = L.qlf_tx_len(q, len(body)); out = np.zeros(max(nl, 1)); _, op = dbuf(out)
                nw = L.qlf_tx(q, ub(body), len(body), op, nl)
                if nw != len(py) or np.max(np.abs(out[:nw] - py)) > 1e-9:
                    bad(f"tx {nf} {cp} {chunk} kind {kind}: len c={nw} py={len(py)} "
                        f"diff={np.max(np.abs(out[:min(nw, len(py))] - py[:min(nw, len(py))])) if nw > 0 else -1}")
                n_tx += 1
            # ---- RX: the same capture through both decoders ----
            if chunk == 255 and nf == 4096: L.qlf_free(q); continue          # slow in numpy; covered by the others
            dem = M.AdaptiveDemodulator(cfg, bat)
            for case in range(5):
                data = bytes(rng.integers(0, 256, int(rng.integers(1, 120))).astype(np.uint8))
                body = pack_frame(int(rng.integers(0, 256)), 0, data, 2, 1)
                a = np.asarray(H.make_data_audio(FS, body, bat, band, chunk), float)
                a = np.asarray(H.scale_hs_tx(a, 0.3, FS, is_probe=False, band=band)[0], float)
                if case == 1:                                                 # two frames in one capture
                    a = np.concatenate([a, np.asarray(H.scale_hs_tx(H.make_data_audio(FS, pack_frame(7, 3, b"x" * 9, 2, 1), bat, band, chunk), 0.3, FS, is_probe=False, band=band)[0], float)])
                if case == 2:                                                 # cut mid-burst
                    a = a[:int(len(a) * rng.uniform(0.3, 0.9))]
                if case == 3:                                                 # reverb
                    ir = np.zeros(int(0.08 * FS)); ir[0] = 1; t = np.arange(1, len(ir)); ir[1:] = rng.standard_normal(len(t)) * np.exp(-6.9 * t / len(ir)) * 0.05
                    a = lfilter(ir, [1.0], a)
                snr = [30, 12, 30, 15, float(rng.uniform(-2, 8))][case]
                x = np.concatenate([np.zeros(int(rng.integers(2000, 20000))), a, np.zeros(int(rng.integers(2000, 15000)))])
                sig = np.sqrt(np.mean(a ** 2)); x = x + rng.standard_normal(len(x)) * sig * 10 ** (-snr / 20)
                with contextlib.redirect_stdout(io.StringIO()):
                    stats, chunks = dem.decode_samples(x)
                pf = frame_from(chunks)
                r = Rx(); xb, xp = dbuf(x)
                L.qlf_decode(q, xp, len(xb), C.byref(r))
                cf = None
                if r.contiguous:
                    a4 = [C.c_int() for _ in range(4)]; dp = U8(); dn = C.c_int()
                    if L.qlf_unpack(r.body, r.body_len, *[C.byref(v) for v in a4], C.byref(dp), C.byref(dn)):
                        cf = tuple(v.value for v in a4) + (bytes(dp[:dn.value]),)
                same = (r.n_stats == len(stats) and r.n_chunks == len(chunks) and cf == pf
                        and (not stats or r.first_start == stats[0]["frame_start"])
                        and (not stats or abs(r.evm_pct - np.mean([s["evm_pct"] for s in stats])) < 0.05))
                if not same:
                    bad(f"rx {nf} {cp} {chunk} kind {kind} case {case} snr {snr:.0f}: c stats={r.n_stats} chunks={r.n_chunks} "
                        f"frame={cf is not None} start={r.first_start} evm={r.evm_pct:.2f} | py stats={len(stats)} chunks={len(chunks)} "
                        f"frame={pf is not None} start={stats[0]['frame_start'] if stats else -1} "
                        f"evm={np.mean([s['evm_pct'] for s in stats]) if stats else 0:.2f}")
                agree_dec += pf is not None and same; agree_miss += pf is None and same
                n_rx += 1
            L.qlf_free(q)
print(f"tx waveform: {n_tx} cases; rx: {n_rx} captures ({agree_dec} frames decoded by both, {agree_miss} missed by both)")
print("PASS" if not fails else f"FAIL ({fails})")
sys.exit(1 if fails else 0)
