"""ql_frame.c's full-duplex stream calls against the reference the Qt link uses (ofdm_handshake / ofdm_modem):

    qlf_new_bat + qlf_tx_ex   make_data_audio(fs, body, bat, band, chunk, seq0=cseq, gap=False) on a sub-band
    qlf_decode_list           AdaptiveDemodulator(hs_data_cfg(band), bat).decode_samples over a back-to-back stream
    qlf_decode_at             _sc_match + _decode_frame at a chunk's known place (_ec_fill)

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o /tmp/ql_frame.so ql_frame.c hs_wire.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/ql_stream_regress.py /tmp/ql_frame.so
Exit 0 = pass."""
import sys, os, ctypes as C, numpy as np, contextlib, io
from pathlib import Path
R = str(Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
os.environ.setdefault("OFDM_ACQ_BACKEND", "c")
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
from ofdm_fdd import plan_duplex_bands
L = C.CDLL(sys.argv[1])

class QCfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("chunk_bytes", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double)]
class Frm(C.Structure):
    _fields_ = [("start", C.c_long), ("seq", C.c_int), ("evm_pct", C.c_double), ("chunk", C.c_ubyte * 256),
                ("big", C.c_void_p)]
IP, DP = C.POINTER(C.c_int), C.POINTER(C.c_double)
L.qlf_new_bat.restype = C.c_void_p
L.qlf_new_bat.argtypes = [C.POINTER(QCfg), IP, C.POINTER(QCfg), IP, C.c_char_p, C.c_int]
L.qlf_tx_len_ex.restype = C.c_long; L.qlf_tx_len_ex.argtypes = [C.c_void_p, C.c_int, C.c_int]
L.qlf_tx_ex.restype = C.c_long
L.qlf_tx_ex.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_ulong, C.c_int, DP, C.c_long]
L.qlf_rx_frame_len.restype = C.c_long; L.qlf_rx_frame_len.argtypes = [C.c_void_p, C.c_int]
L.qlf_decode_list.argtypes = [C.c_void_p, DP, C.c_long, C.POINTER(Frm), C.c_int, C.c_void_p]
L.qlf_decode_at.argtypes = [C.c_void_p, DP, C.c_long, C.c_int, C.POINTER(Frm)]
L.qlf_free.argtypes = [C.c_void_p]

def qcfg(fs, band, cb):
    c = H.hs_data_cfg(fs, band, cb)
    return QCfg(fs, c["n_fft"], c["pilot_spacing"], cb, c["cp_ratio"], band[0], band[1]), c

def run(name, fs=48000, lo=200.0, hi=2700.0, guard=600.0, cb=32, mine="ul", n_chunks=12, snr_db=25.0, seed=3):
    rng = np.random.default_rng(seed)
    full = H.hs_data_cfg(fs, (lo, hi), cb)
    if guard is None:
        tb = rb = (lo, hi)
    else:
        p = plan_duplex_bands(lo, hi, 0.5, guard, full["n_fft"], full["cp_ratio"], fs, full["pilot_spacing"], 100.0, "high")
        ul, dl = tuple(p["ul_hz"]), tuple(p["dl_hz"])
        tb, rb = (ul, dl) if mine == "ul" else (dl, ul)
    tq, tc = qcfg(fs, tb, cb)
    rq, rc = qcfg(fs, rb, cb)
    tbat = rng.choice([0, 1, 2, 3, 4, 6], tc["n_data_carriers"], p=[.05, .1, .2, .25, .3, .1]).astype(np.int32)
    rbat = rng.choice([0, 1, 2, 3, 4], rc["n_data_carriers"], p=[.05, .15, .3, .3, .2]).astype(np.int32)
    tbat[0] = rbat[0] = 2
    q = L.qlf_new_bat(C.byref(tq), np.ascontiguousarray(tbat).ctypes.data_as(IP), C.byref(rq),
                      np.ascontiguousarray(rbat).ctypes.data_as(IP), None, 0)
    bad = []
    if not q:
        return False, f"{name}: qlf_new_bat failed"
    # TX: chunk waveform per seq0, against make_data_audio
    for cseq in (0, 1, 255, 65535):
        body = bytes(rng.integers(0, 256, cb, dtype=np.uint8))
        ref = H.make_data_audio(fs, body, tbat, tb, cb, seq0=cseq, gap=False)
        n = L.qlf_tx_len_ex(q, cb, 0)
        out = np.zeros(n)
        got = L.qlf_tx_ex(q, body, cb, cseq, 0, out.ctypes.data_as(DP), n)
        if got != len(ref) or np.max(np.abs(out - ref)) > 1e-9:
            bad.append(f"tx seq0={cseq}: len {got}/{len(ref)} diff {np.max(np.abs(out[:len(ref)] - ref[:got])) if got > 0 else -1:.2e}")
    # RX: the peer's back-to-back stream on rb
    n_one = len(H.make_data_audio(fs, b"\0" * cb, rbat, rb, cb, seq0=0, gap=False))
    if L.qlf_rx_frame_len(q, 0) != n_one:
        bad.append(f"rx frame len {L.qlf_rx_frame_len(q, 0)} != {n_one}")
    seq0 = int(rng.integers(0, 65536))
    parts, bodies = [np.zeros(int(0.3 * fs))], {}
    for k in range(n_chunks):
        b = bytes(rng.integers(0, 256, cb, dtype=np.uint8)); s = (seq0 + k) & 0xFFFF
        bodies[s] = b
        parts.append(H.make_data_audio(fs, b, rbat, rb, cb, seq0=s, gap=False))
    parts.append(np.zeros(int(0.3 * fs)))
    x = np.concatenate(parts)
    x = x / np.max(np.abs(x)) * 0.3
    x = x + rng.standard_normal(len(x)) * 0.3 / np.sqrt(2) * 10 ** (-snr_db / 20)
    dem = M.AdaptiveDemodulator(H.hs_data_cfg(fs, rb, cb), rbat)
    with contextlib.redirect_stdout(io.StringIO()):
        st, ch = dem.decode_samples(x)
    ref_list = [(int(s["frame_start"]), int(s["seq"])) for s in st]
    frm = (Frm * 64)()
    xs = np.ascontiguousarray(x, np.float64)
    k = L.qlf_decode_list(q, xs.ctypes.data_as(DP), len(xs), frm, 64, None)
    c_list = [(int(frm[i].start), int(frm[i].seq)) for i in range(k)]
    if c_list != ref_list:
        bad.append(f"decode list differs: ref {ref_list[:6]}... ({len(ref_list)}) c {c_list[:6]}... ({len(c_list)})")
    for i in range(k):
        if bytes(frm[i].chunk[:cb]) != ch.get(frm[i].seq, b"?"):
            bad.append(f"chunk {frm[i].seq} body differs"); break
    # decode at a known place: the 4th chunk, from a slice padded fs/50 each side (as _ec_fill)
    pad = fs // 50
    if len(ref_list) >= 5:
        pos = ref_list[3][0]
        sl = np.ascontiguousarray(x[pos - pad:pos + n_one + pad], np.float64)
        start, _ = dem._sc_match(sl, pad)
        with contextlib.redirect_stdout(io.StringIO()):
            fr = dem._decode_frame(sl, start)
        f1 = Frm()
        r = L.qlf_decode_at(q, sl.ctypes.data_as(DP), len(sl), pad, C.byref(f1))
        if (fr is not None) != (r == 1) or (fr is not None and (fr["seq"] != f1.seq or start != f1.start)):
            bad.append(f"decode_at: ref {None if fr is None else (start, fr['seq'])} c {(r, f1.start, f1.seq)}")
    L.qlf_free(q)
    return not bad, f"{name}: tx {tb[0]:.0f}-{tb[1]:.0f} rx {rb[0]:.0f}-{rb[1]:.0f}, {len(ref_list)} frames decoded" + \
        ("" if not bad else " | " + "; ".join(bad))

CASES = [dict(name="fdd initiator"), dict(name="fdd responder", mine="dl", seed=5),
         dict(name="ec same band", guard=None, seed=7), dict(name="fdd 16 B chunks, noisy", cb=16, snr_db=14, seed=9)]
nbad = 0
for c in CASES:
    ok, msg = run(**c)
    nbad += not ok
    print(("PASS " if ok else "FAIL ") + msg)
print("ql_stream_regress:", "PASS" if not nbad else f"FAIL ({nbad})")
sys.exit(1 if nbad else 0)
