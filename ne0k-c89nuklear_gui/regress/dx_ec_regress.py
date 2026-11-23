"""dx_ec.c (the duplex ec echo canceller) against the Qt app's EchoCanceller itself (modemgui/engine/ofdm_ec.py).

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -O2 -fPIC -shared -I$O -o /tmp/dx_ec.so dx_ec.c $O/ofdm_fft.c -lm
    python3 regress/dx_ec_regress.py /tmp/dx_ec.so

Both get the same played buffers (add_ref) and captured blocks (add_raw): a probe-like burst, its echo through a
delay and a short room response, noise, and in some cases the far end talking.  Per case: the same on/off verdict,
delay, correlation and training ERLE (to rounding), the same taps, and the same cancelled output.  Exit 0 = pass."""
import sys, ctypes as C, numpy as np, importlib.util as iu
from pathlib import Path
from scipy.signal import lfilter
_sp = iu.spec_from_file_location("ofdm_ec", str(Path(__file__).resolve().parents[2] / "ne0k-pyqt6-gui" / "modemgui"
                                 / "engine" / "ofdm_ec.py"))
EC = iu.module_from_spec(_sp); _sp.loader.exec_module(EC)
L = C.CDLL(sys.argv[1])

class St(C.Structure):
    _fields_ = [("on", C.c_int), ("have_corr", C.c_int), ("taps", C.c_int), ("corr", C.c_double),
                ("delay_ms", C.c_double), ("erle_db", C.c_double), ("why", C.c_char * 64)]
FP = C.POINTER(C.c_float)
L.dx_ec_new.restype = C.c_void_p; L.dx_ec_new.argtypes = [C.c_int, C.c_int]
L.dx_ec_free.argtypes = [C.c_void_p]
L.dx_ec_add_ref.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]
L.dx_ec_add_raw.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]
L.dx_ec_train.argtypes = [C.c_void_p, C.POINTER(St)]
L.dx_ec_cancel.argtypes = [C.c_void_p, C.c_long, FP, C.c_long]

def f32(x): return np.ascontiguousarray(x, np.float32)

def case(name, fs=8000, taps=64, delay_s=0.031, echo_db=-6.0, noise=1e-3, far=0.0, echo=True, seed=1, n_s=2.0):
    rng = np.random.default_rng(seed)
    py, c = EC.EchoCanceller(fs, taps=taps), L.dx_ec_new(fs, taps)
    lead = int(0.5 * fs)
    probe = (0.3 * rng.standard_normal(int(n_s * fs))).astype(np.float32)
    short = (0.3 * rng.standard_normal(int(0.4 * fs))).astype(np.float32)
    i_probe, i_short = lead, lead + len(probe) + fs
    total = i_short + len(short) + 2 * fs
    ref = np.zeros(total); ref[i_probe:i_probe + len(probe)] = probe; ref[i_short:i_short + len(short)] = short
    hroom = np.array([1.0, 0.45, -0.2, 0.1, 0.05]) * 10 ** (echo_db / 20)
    d = int(delay_s * fs)
    ech = np.zeros(total)
    if echo:
        ech[d:] = lfilter(hroom, [1.0], ref)[:total - d]
    raw = ech + noise * rng.standard_normal(total) + far * np.sin(2 * np.pi * 700 * np.arange(total) / fs)
    raw = raw.astype(np.float32)
    for idx, buf in ((i_probe, probe), (i_short, short)):
        py.add_ref(idx, buf); L.dx_ec_add_ref(c, idx, f32(buf).ctypes.data_as(FP), len(buf))
    for a in range(0, total, 1000):
        blk = raw[a:a + 1000]
        py.add_raw(a, blk); L.dx_ec_add_raw(c, a, f32(blk).ctypes.data_as(FP), len(blk))
    sp = py.train(); st = St(); L.dx_ec_train(c, C.byref(st))
    ok = bool(sp.get("on")) == bool(st.on)
    msg = f"{name}: py {sp} | c on={st.on} corr={st.corr:.3f} delay_ms={st.delay_ms:.2f} erle={st.erle_db:.1f} why='{st.why.decode()}'"
    if "corr" in sp:
        ok &= abs(sp["corr"] - round(st.corr, 3)) <= 0.0011
    if sp.get("on") or "erle_db" in sp:
        ok &= abs(sp["delay_ms"] - round(st.delay_ms, 2)) < 0.006 and abs(sp["erle_db"] - st.erle_db) < 0.06
    if sp.get("on"):                                      # cancelled output over the short burst's echo
        a, b = i_short, i_short + len(short) + 400
        x = raw[a:b].copy()
        yp = py.cancel(a, x.copy())
        xc = f32(x.copy()); L.dx_ec_cancel(c, a, xc.ctypes.data_as(FP), len(xc))
        err = float(np.max(np.abs(yp - xc)))
        res_db = 10 * np.log10(np.sum(raw[a:b] ** 2) / max(1e-30, float(np.sum(xc.astype(float) ** 2))))
        ok &= err < 1e-4
        msg += f" | cancel max|diff| {err:.2e}, {res_db:.1f} dB removed"
    L.dx_ec_free(c)
    return ok, msg

CASES = [dict(name="echo, quiet far end"),
         dict(name="echo + far tone", far=0.05),
         dict(name="weak echo", echo_db=-30.0, noise=1e-2),
         dict(name="no echo path", echo=False),
         dict(name="48 kHz, 256 taps", fs=48000, taps=256, delay_s=0.012, n_s=1.0),
         dict(name="long delay", delay_s=0.2)]
bad = 0
for cs in CASES:
    ok, msg = case(**cs)
    bad += not ok
    print(("PASS " if ok else "FAIL ") + msg)
print("dx_ec_regress:", "PASS" if not bad else f"FAIL ({bad})")
sys.exit(1 if bad else 0)
