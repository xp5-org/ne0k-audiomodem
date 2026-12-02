"""hs_probe.c (probe TX waveform + try_decode_probe BAT and clock_ppm) vs the Qt app's Python (ofdm_handshake / ofdm_modem), byte for byte.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -I../audiotestserver/tests/c -o /tmp/hs_probe.so hs_probe.c hs_dec.c hs_wire.c $O/ofdm_cfg.c $O/ofdm_fft.c $O/ofdm_sym.c $O/ofdm_acq.c $O/ofdm_probe.c -lm
    python3 regress/hs_probe_regress.py /tmp/hs_probe.so [dmax] [isi_derate]

Exit 0 = pass."""
import sys, ctypes as C, numpy as np, contextlib, io
R = str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
L = C.CDLL(sys.argv[1])
class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("max_bits", C.c_int), ("meas_syms", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double), ("probe_s", C.c_double),
                ("margin_db", C.c_double), ("isi_derate", C.c_double)]
class Res(C.Structure):
    _fields_ = [("n_syms", C.c_int), ("n_meas", C.c_int), ("start", C.c_int), ("n_active", C.c_int), ("n_data", C.c_int), ("has_beta", C.c_int), ("has_ppm", C.c_int),
                ("coherence", C.c_double), ("tail_s", C.c_double), ("snr_median_db", C.c_double), ("snr_max_db", C.c_double), ("isi_ratio", C.c_double),
                ("clock_ppm", C.c_double), ("bat", C.c_int * 4096), ("bytes", C.c_ubyte * (4096 * 3 // 8 + 8)), ("n_bytes", C.c_int)]
DMAX = int(sys.argv[2]) if len(sys.argv) > 2 else 1   # receive decimation cap: 1 is the port at 48 kHz, 4 the 12 kHz receiver
DERATE = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0   # ofdm.isi_derate on both sides
# the c89 rule Python lacks until the Qt back-port: a beta over _ISI_BETA_MAX de-rates at the cap
_alloc = M.Modem.allocate
def _alloc_capped(self, res, *a, **k):
    if res.get("isi_ratio") is not None: res = dict(res, isi_ratio=min(res["isi_ratio"], M._ISI_BETA_MAX))
    return _alloc(self, res, *a, **k)
M.Modem.allocate = _alloc_capped
L.hsp_new_dec.restype = C.c_void_p; L.hsp_new_dec.argtypes = [C.POINTER(Cfg), C.c_long, C.c_int, C.c_char_p, C.c_int]
L.hsp_rx_decim.argtypes = [C.c_void_p]
L.hsp_tx_len.restype = C.c_long; L.hsp_tx_len.argtypes = [C.c_void_p]
L.hsp_tx_build.restype = C.c_long; L.hsp_tx_build.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.c_long]
L.hsp_rx.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.c_long, C.c_int, C.POINTER(Res)]
L.hsp_full_syms.argtypes = [C.c_void_p]
GEOS = [  # n_fft, cp, lo, hi, pilot, probe_s, meas, margin, maxbits
    (1024, 0.25, 400, 4000, 8, 5.0, 32, 9.0, 2),     # HS_BAND
    (1024, 0.5, 400, 9000, 8, 5.0, 32, 9.0, 2),      # laptop OTA
    (4096, 0.375, 400, 9000, 8, 5.0, 32, 6.0, 4),    # c89 4096 / 0.375
    (2048, 0.25, 200, 2700, 8, 4.0, 16, 3.0, 2),     # ham band
]
rng = np.random.default_rng(7); fails = cases = 0
def chan(x, snr_db, rt60, ppm=0.0):
    x = H._apply_ppm(x, ppm)
    fs = 48000; n = int(rt60 * fs); t = np.arange(n) / fs
    ir = rng.standard_normal(n) * np.exp(-6.9 * t / rt60); ir[0] = 1.0; ir /= np.sqrt(np.sum(ir ** 2))
    y = np.convolve(x, ir)
    from scipy.signal import lfilter
    nz = lfilter([1.0], [1, -0.9], rng.standard_normal(len(y) + 96000))   # coloured (pink-ish) room noise
    sig = np.sqrt(np.mean(x ** 2)); nz *= sig / np.sqrt(np.mean(nz ** 2)) / 10 ** (snr_db / 20)
    out = nz.copy(); out[48000:48000 + len(y)] += y
    return out
for g in GEOS:
    nf, cp, lo, hi, pil, ps, ms, mg, mb = g
    H.HS_OVERRIDES = dict(n_fft=nf, cp_ratio=cp, pilot_spacing=pil, probe_duration_s=ps, probe_meas_syms=ms,
                          snr_margin_db=mg, max_bits_per_bin=mb, snr_estimator="mean", isi_derate=DERATE)
    band = (lo, hi)
    cfg = Cfg(48000, nf, pil, mb, ms, cp, lo, hi, ps, mg, DERATE)
    err = C.create_string_buffer(128)
    h = L.hsp_new_dec(C.byref(cfg), 48000 * 30, DMAX, err, 128)
    if not h: print("FAIL new", g, err.value); fails += 1; continue
    print(f"  {nf}/{cp} {lo}-{hi}: receive decimation {L.hsp_rx_decim(h)}")
    with contextlib.redirect_stdout(io.StringIO()):
        py = np.asarray(H.make_probe_audio(48000, band), float)
    n = L.hsp_tx_len(h); buf = (C.c_double * n)(); L.hsp_tx_build(h, buf, n); cs = np.frombuffer(buf, float, n)
    cases += 1
    full_py = int(H.hs_cfg(48000, band)["n_probe_syms"])
    if len(py) != n or np.max(np.abs(py - cs)) > 1e-11 or full_py != L.hsp_full_syms(h):
        print("FAIL tx", g, len(py), n, full_py, L.hsp_full_syms(h)); fails += 1; continue
    for snr, rt, ppm in ((30, 0.05, 0.0), (15, 0.2, 40.0), (8, 0.3, -25.0), (3, 0.3, 0.0), (-5, 0.1, 0.0)):
        for cut in (None, 0.6):
            x = chan(py, snr, rt, ppm)
            if cut: x = x[:48000 + int(cut * len(py))]
            cases += 1
            with contextlib.redirect_stdout(io.StringIO()):
                pg = H.try_decode_probe(x, 48000, rates=(48000,), min_syms=12, band=band)
            r = Res(); xa = np.ascontiguousarray(x, float)
            cg = L.hsp_rx(h, xa.ctypes.data_as(C.POINTER(C.c_double)), len(xa), 12, C.byref(r))
            tag = f"{nf}/{cp} {lo}-{hi} snr{snr} rt{rt} ppm{ppm:g} cut{cut}"
            if bool(pg) != bool(cg):
                print(f"FAIL {tag}: found py={bool(pg)} c={cg}" + (f" py n_syms={pg[2]['n_syms']} act={pg[2]['n_active']}" if pg else f" c n_syms={r.n_syms}"))
                fails += 1; continue
            if not pg: print(f"  ok {tag}: none"); continue
            pb = pg[1]; cb = bytes(r.bytes[:r.n_bytes]); i = pg[2]
            pp, cpm = i.get("clock_ppm"), (r.clock_ppm if r.has_ppm else None)
            same = pb == cb and ((pp is None) == (cpm is None)) and (pp is None or abs(pp - cpm) <= 0.011)
            print(f"  {'ok' if same else 'DIFF'} {tag}: syms py {i['n_syms']} c {r.n_syms}  active py {i['n_active']} c {r.n_active}/{r.n_data}  "
                  f"snr_med py {i['snr_median_db']} c {r.snr_median_db:.1f}  start py {i['start_mic']} c {r.start}  clock_ppm py {pp} c {cpm}")
            if not same:
                pbat = M.bytes_to_bat(pb, r.n_data); cbat = np.array(r.bat[:r.n_data])
                print(f"     carriers differing: {int(np.sum(pbat != cbat))} of {r.n_data}; bits py {pbat.sum()} c {cbat.sum()}")
                fails += 1
print(f"{cases} cases, {fails} failed"); sys.exit(1 if fails else 0)
