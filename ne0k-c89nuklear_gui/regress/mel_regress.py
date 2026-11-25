"""mel.c (carrier-schedule OFDM) vs the Qt app's carrier_schedule.py.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -I. -o /tmp/mel.so mel.c ql_frame.c hs_wire.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_mod.c $O/ofdm_dem.c $O/ofdm_sync.c $O/ofdm_frame.c ../audiotestserver/tests/c/rs255.c -lm
    python3 regress/mel_regress.py /tmp/mel.so

Checks, per geometry and random scores / tables:
  table     mel_bat = CarrierScore.bat for every step, transpose and folded counts as CarrierScore's
  audio     mel_chunk = CarrierScore.audio of one chunk, sample for sample, boost 0 and 12 dB (0 dB also equals
            make_data_audio of that table)
  decode    a boosted chunk on its step table decodes with the plain demodulator (qlf_decode) of that table
  load      bad score files are refused with load_score's reasons
Exit 0 = pass."""
import sys, os, json, ctypes as C, numpy as np, contextlib, io, importlib.util, tempfile
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H
CS_PATH = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "ne0k-pyqt6-gui" / "modemgui" / "engine"
              / "carrier_schedule.py")
spec = importlib.util.spec_from_file_location("carrier_schedule", CS_PATH)
CS = importlib.util.module_from_spec(spec)
spec.loader.exec_module(CS)

L = C.CDLL(sys.argv[1])
FS = 48000
IP = C.POINTER(C.c_int); DP = C.POINTER(C.c_double); U8 = C.POINTER(C.c_ubyte)
L.mel_load.restype = C.c_void_p
L.mel_load.argtypes = [C.c_char_p, C.c_int, C.c_int, C.c_double, C.c_double, C.c_double, C.c_int, C.c_int, C.c_int,
                       C.c_char_p, C.c_int]
L.mel_free.argtypes = [C.c_void_p]
L.mel_len.argtypes = [C.c_void_p]
L.mel_n_data.argtypes = [C.c_void_p]
L.mel_bat.argtypes = [C.c_void_p, IP, C.c_long, IP]
L.mel_chunk_len.restype = C.c_long; L.mel_chunk_len.argtypes = [C.c_void_p, IP]
L.mel_chunk.restype = C.c_long
L.mel_chunk.argtypes = [C.c_void_p, IP, C.c_uint, U8, C.c_double, DP, C.c_long]
L.mel_summary.argtypes = [C.c_void_p, C.c_char_p, C.c_int]


class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("chunk_bytes", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double)]


class Rx(C.Structure):
    _fields_ = [("n_stats", C.c_int), ("n_chunks", C.c_int), ("contiguous", C.c_int), ("evm_pct", C.c_double),
                ("first_start", C.c_long), ("last_start", C.c_long), ("body_len", C.c_int),
                ("body", C.c_ubyte * (64 * 256))]


L.qlf_new_bat.restype = C.c_void_p
L.qlf_new_bat.argtypes = [C.POINTER(Cfg), IP, C.POINTER(Cfg), IP, C.c_char_p, C.c_int]
L.qlf_free.argtypes = [C.c_void_p]
L.qlf_decode.argtypes = [C.c_void_p, DP, C.c_long, C.POINTER(Rx)]

rng = np.random.default_rng(11)
fails = 0
TMP = tempfile.mkdtemp(prefix="mel_regress_")


def bad(msg):
    global fails
    fails += 1
    print("FAIL", msg)


def ia(a):
    a = np.ascontiguousarray(a, dtype=np.int32)
    return a, a.ctypes.data_as(IP)


def snap(nf, lo, hi):
    sp = FS / nf
    return max(1, int(np.ceil(lo / sp))) * sp, min(nf // 2 - 1, int(np.floor(hi / sp))) * sp


def score(kind, k):
    if kind == 0:                                     # a scale
        steps = [{"notes": [60 + (i * 2) % 12]} for i in range(k)]
    elif kind == 1:                                   # chords
        steps = [{"notes": sorted({int(x) for x in rng.integers(40, 90, int(rng.integers(1, 5)))})} for _ in range(k)]
    else:                                             # wide span: folds
        steps = [{"notes": [int(rng.integers(20, 120))]} for _ in range(k)]
    return {"version": 1, "name": f"t{kind}", "steps": steps}


def write(sc):
    p = os.path.join(TMP, f"s{rng.integers(1 << 30)}.json")
    with open(p, "w") as f:
        json.dump(sc, f)
    return p


def table(n, kind):
    if kind == 0:
        b = np.full(n, 2)
    elif kind == 1:
        b = rng.choice([0, 1, 2], n, p=[.3, .3, .4])
    elif kind == 2:
        b = rng.choice([0, 1, 2, 4, 6], n)
    else:
        b = np.where(np.arange(n) < n // 4, 1, 0)
    if not b.any():
        b[0] = 1
    return np.asarray(b, int)


GEOS = [(1024, 0.25, 200, 2700, 8), (1024, 0.5, 400, 4000, 8), (2048, 0.25, 200, 2700, 8), (512, 0.25, 300, 3000, 4)]
n_tab = n_aud = n_dec = 0
for nf, cp, lo, hi, pil in GEOS:
    H.HS_OVERRIDES = dict(n_fft=nf, cp_ratio=cp, pilot_spacing=pil)
    band = snap(nf, lo, hi)
    for chunk in (32, 64):
        cfg = H.hs_data_cfg(FS, band, chunk)
        nd = cfg["n_data_carriers"]
        for skind in range(3):
            for ncar in (2, 4, 7):
                raw = score(skind, int(rng.integers(3, 24)))
                path = write(raw)
                py = CS.CarrierScore(CS.load_score(path), cfg, ncar)
                err = C.create_string_buffer(200)
                m = L.mel_load(path.encode(), FS, nf, cp, band[0], band[1], pil, chunk, ncar, err, 200)
                if not m:
                    bad(f"mel_load {nf} {chunk}: {err.value}")
                    continue
                if L.mel_n_data(m) != nd or L.mel_len(m) != len(py):
                    bad(f"geometry {nf}/{chunk}: n_data {L.mel_n_data(m)} vs {nd}, steps {L.mel_len(m)} vs {len(py)}")
                s = C.create_string_buffer(400)
                L.mel_summary(m, s, 400)
                want = f"transpose {py.transpose:+d} st"
                if want not in s.value.decode() or f"folded {len(py.folded)} " not in s.value.decode():
                    bad(f"summary {s.value.decode()} vs transpose {py.transpose} folded {len(py.folded)}")
                for tk in range(4):
                    bat = table(nd, tk)
                    _, bp = ia(bat)
                    for step in range(len(py) + 2):
                        out = np.zeros(nd, np.int32)
                        L.mel_bat(m, bp, step, out.ctypes.data_as(IP))
                        ref = py.bat(bat, step)
                        if not np.array_equal(out, ref):
                            bad(f"bat {nf}/{chunk} score{skind} n{ncar} table{tk} step {step}: "
                                f"c={np.flatnonzero(out)} py={np.flatnonzero(ref)}")
                        n_tab += 1
                    # ---- audio of one chunk, both boosts ----
                    step = int(rng.integers(0, len(py)))
                    sb = py.bat(bat, step)
                    _, sbp = ia(sb)
                    body = bytes(rng.integers(0, 256, chunk).astype(np.uint8))
                    seq = int(rng.integers(0, 40)) if tk % 2 else 0   # qlf_decode's body needs chunk 0
                    for boost in (0.0, 12.0):
                        with contextlib.redirect_stdout(io.StringIO()):
                            ref = np.asarray(py.audio(H, FS, body, [sb], band, chunk, boost, seq0=seq), float)
                        nl = L.mel_chunk_len(m, sbp)
                        out = np.zeros(max(nl, 1))
                        nw = L.mel_chunk(m, sbp, seq, (C.c_ubyte * chunk).from_buffer_copy(body), boost,
                                         out.ctypes.data_as(DP), nl)
                        if nw != len(ref) or np.max(np.abs(out[:max(nw, 0)] - ref[:max(nw, 0)])) > 1e-9:
                            bad(f"audio {nf}/{chunk} boost {boost}: len {nw} vs {len(ref)}, max diff "
                                f"{np.max(np.abs(out[:min(nw, len(ref))] - ref[:min(nw, len(ref))])) if nw > 0 else '-'}")
                        n_aud += 1
                        if boost == 0.0:
                            with contextlib.redirect_stdout(io.StringIO()):
                                plain = np.asarray(H.make_data_audio(FS, body, sb, band, chunk, seq0=seq), float) \
                                    if "seq0" in H.make_data_audio.__code__.co_varnames else None
                            if plain is not None and (len(plain) != nw or np.max(np.abs(plain - out[:nw])) > 1e-9):
                                bad(f"0 dB chunk is not make_data_audio ({nf}/{chunk})")
                        elif seq == 0:
                            # ---- the boosted chunk decodes with the plain demodulator of its table ----
                            cc = Cfg(FS, nf, pil, chunk, cp, band[0], band[1])
                            q = L.qlf_new_bat(C.byref(cc), sbp, C.byref(cc), sbp, err, 200)
                            if not q:
                                bad(f"qlf_new_bat: {err.value}")
                                continue
                            x = np.concatenate([np.zeros(2000), out[:nw] / np.max(np.abs(out[:nw])) * 0.3,
                                                np.zeros(2000)])
                            x = x + rng.normal(0, 0.3 * 10 ** (-35 / 20), len(x))
                            rx = Rx()
                            L.qlf_decode(q, x.ctypes.data_as(DP), len(x), C.byref(rx))
                            got = bytes(rx.body[:chunk]) if rx.n_chunks >= 1 else b""
                            if got != body:
                                bad(f"boosted chunk did not decode ({nf}/{chunk} score{skind} table{tk}: "
                                    f"{rx.n_chunks} chunks)")
                            n_dec += 1
                            L.qlf_free(q)
                L.mel_free(m)

# ---- load errors ----
for raw, want in (({"steps": []}, "no steps"), ({"name": "x"}, "no steps"),
                  ({"steps": [{"notes": []}]}, "step 0"), ({"steps": [{"notes": [60]}, {"notes": [200]}]}, "step 1"),
                  ({"steps": [{"notes": [60.5]}]}, "step 0")):
    path = write(raw)
    err = C.create_string_buffer(200)
    m = L.mel_load(path.encode(), FS, 1024, 0.25, 210.9375, 2671.875, 8, 64, 4, err, 200)
    if m:
        bad(f"load accepted {raw}")
        L.mel_free(m)
    elif want not in err.value.decode():
        bad(f"load {raw}: {err.value.decode()} (want '{want}')")
err = C.create_string_buffer(200)
if L.mel_load(b"/nonexistent/score.json", FS, 1024, 0.25, 210.9375, 2671.875, 8, 64, 4, err, 200):
    bad("load of a missing file")
print(f"mel: {n_tab} step tables, {n_aud} chunk waveforms, {n_dec} boosted decodes")
print("PASS" if not fails else f"FAIL: {fails}")
sys.exit(1 if fails else 0)
