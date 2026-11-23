"""dx_filt.c (the fdd receive filter) against the reference ofdm_fdd.rx_filter itself (scipy ellipord / ellip /
sosfiltfilt), on the band plans OfdmLink._setup_duplex makes.

    (from ne0k-c89nuklear_gui/)  gcc -std=c89 -O2 -fPIC -shared -o /tmp/dx_filt.so dx_filt.c -lm
    python3 regress/dx_filt_regress.py /tmp/dx_filt.so

Per case: the order and the description match, and the filtered output agrees with the reference to float32
rounding (max |diff| relative to the output peak).  Exit 0 = every case passed."""
import sys, ctypes as C, numpy as np, contextlib, io
from pathlib import Path
R = str(Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H
from ofdm_fdd import rx_filter, plan_duplex_bands
L = C.CDLL(sys.argv[1])

class Dxf(C.Structure):
    _fields_ = [("n_sec", C.c_int), ("ntaps", C.c_int), ("sos", (C.c_double * 6) * 8), ("zi", (C.c_double * 2) * 8),
                ("desc", C.c_char * 80)]
D = C.c_double
L.dxf_design.argtypes = [C.POINTER(Dxf), C.c_int, D, D, D, D, D, D]
L.dxf_filtfilt.argtypes = [C.POINTER(Dxf), C.POINTER(D), C.c_long, C.POINTER(D), C.POINTER(D)]
L.dxf_work_len.restype = C.c_long; L.dxf_work_len.argtypes = [C.POINTER(Dxf), C.c_long]

def case(fs, lo, hi, guard, frac, n_fft=1024, cp=0.5, pilot=4, seed=1, ripple=0.05, stop=50.0, n=None):
    full = H.hs_data_cfg(fs, (lo, hi), 32)
    plan = plan_duplex_bands(lo, hi, frac, guard, full["n_fft"], full["cp_ratio"], fs, full["pilot_spacing"], 100.0, "high")
    ul, dl = tuple(plan["ul_hz"]), tuple(plan["dl_hz"])
    out = []
    for mine, far in ((ul, dl), (dl, ul)):
        mc, fc = H.hs_data_cfg(fs, mine, 32), H.hs_data_cfg(fs, far, 32)
        rng = np.random.default_rng(seed)
        m = n or int(fs * 3.3)
        x = rng.standard_normal(m) * 0.1 + 0.3 * np.sin(2 * np.pi * (mine[0] + 50) * np.arange(m) / fs)
        y, desc = rx_filter(np.asarray(x, np.float64), fs, fc, mc, ripple_db=ripple, stop_db=stop)
        f = Dxf()
        rc = L.dxf_design(C.byref(f), fs, fc["freq_lo_hz"], fc["freq_hi_hz"], mc["freq_lo_hz"], mc["freq_hi_hz"], ripple, stop)
        if y is None:
            out.append((rc != 1, f"{mine}/{far}: reference None, c rc={rc}"))
            continue
        xs = np.ascontiguousarray(x, np.float64)
        yc = np.zeros(m); w = np.zeros(L.dxf_work_len(C.byref(f), m))
        r2 = L.dxf_filtfilt(C.byref(f), xs.ctypes.data_as(C.POINTER(D)), m, yc.ctypes.data_as(C.POINTER(D)),
                            w.ctypes.data_as(C.POINTER(D)))
        err = float(np.max(np.abs(yc - y.astype(np.float64)))) / max(1e-12, float(np.max(np.abs(y))))
        ok = rc == 1 and r2 == 0 and f.desc.decode() == desc and err < 1e-5
        out.append((ok, f"{mine[0]:.0f}-{mine[1]:.0f} rx {far[0]:.0f}-{far[1]:.0f}: ref '{desc}' c '{f.desc.decode()}' "
                        f"sections {f.n_sec} rel err {err:.2e}"))
    return out

CASES = [dict(fs=48000, lo=200, hi=2700, guard=600, frac=0.5),
         dict(fs=48000, lo=200, hi=2700, guard=300, frac=0.4),
         dict(fs=48000, lo=300, hi=3400, guard=600, frac=0.5),
         dict(fs=48000, lo=200, hi=2700, guard=600, frac=0.5, n_fft=512),
         dict(fs=8000, lo=300, hi=3400, guard=500, frac=0.5, n=8000),
         dict(fs=48000, lo=200, hi=2700, guard=600, frac=0.5, n=200),
         dict(fs=48000, lo=500, hi=6000, guard=900, frac=0.6)]
bad = 0
for c in CASES:
    for ok, msg in case(**c):
        bad += not ok
        print(("PASS " if ok else "FAIL ") + msg)
print("dx_filt_regress:", "PASS" if not bad else f"FAIL ({bad})")
sys.exit(1 if bad else 0)
