"""ofdmdet.c (the passive OFDM detector) against meshlib.detect_ofdm_activity, the reference the Qt mesh node runs.

    (from ne0k-c89nuklear_gui/)  O=../audiotestserver/tests/OFDM/c; gcc -std=c89 -pedantic -Wall -DOFDM_C89_MATH -O2 -fPIC -shared -I$O -o $SP/ofdmdet.so ofdmdet.c fftc.c $O/ofdm_cfg.c $O/ofdm_acq.c $O/ofdm_fft.c -lm
    /usr/bin/python3 regress/ofdmdet_regress.py $SP/ofdmdet.so

Each capture goes through both: the verdict must agree and the best coherence differ by at most 0.002.  Captures are
room noise, a 1 kHz key-up tone, a slow sweep, CSS-like chirps, RobustLink messages and a handshake probe at 48 kHz, a
message from a 44.1 kHz sender, a weak message near the threshold, and the energy gate both ways.  resample_poly is
compared sample by sample first.  Exit 0 = every case passed."""
import sys, os, ctypes as C, numpy as np, contextlib, io
from pathlib import Path
R = str(Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM", R + "/MESH"]
os.environ.setdefault("OFDM_ACQ_BACKEND", "c")
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H
    import meshlib
from scipy.signal import resample_poly

L = C.CDLL(sys.argv[1])
class Cfg(C.Structure):
    _fields_ = [("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("cp_ratio", C.c_double), ("thr", C.c_double)]
L.ofdet_defaults.argtypes = [C.POINTER(Cfg)]
L.ofdet_detect.argtypes = [C.POINTER(Cfg), C.POINTER(C.c_float), C.c_long, C.c_int, C.c_double, C.POINTER(C.c_double)]
L.ofdet_resample.restype = C.c_long
L.ofdet_resample.argtypes = [C.POINTER(C.c_double), C.c_long, C.c_int, C.c_int, C.POINTER(C.c_double)]
FS = 48000
rng = np.random.default_rng(7)


def c_detect(x, amb=None, thr=0.5):
    c = Cfg(); L.ofdet_defaults(C.byref(c)); c.thr = thr
    x = np.ascontiguousarray(x, np.float32); b = C.c_double()
    hit = L.ofdet_detect(C.byref(c), x.ctypes.data_as(C.POINTER(C.c_float)), len(x), FS,
                         -1.0 if amb is None else amb, C.byref(b))
    return hit, b.value


def py_detect(x, amb=None, thr=0.5):
    with contextlib.redirect_stdout(io.StringIO()):
        hit, coh = meshlib.detect_ofdm_activity(np.asarray(x, np.float32), FS, thr=thr, amb_rms=amb)
    return int(hit), float(coh)


def noise(n, dbfs=-70.0):
    return (rng.standard_normal(n) * 10 ** (dbfs / 20)).astype(np.float32)


def place(sig, total_s=5.0, at_s=1.0, gain_db=-20.0, nz=-70.0):
    x = noise(int(total_s * FS), nz)
    s = np.asarray(sig, np.float64) / max(1e-9, np.max(np.abs(sig))) * 10 ** (gain_db / 20)
    a = int(at_s * FS); k = min(len(s), len(x) - a)
    x[a:a + k] += s[:k].astype(np.float32)
    return x


def sweep(f0, f1, dur):
    t = np.arange(int(dur * FS)) / FS
    return np.sin(2 * np.pi * (f0 * t + (f1 - f0) * t * t / (2 * dur)))


def chirps(n_sym=12, sym_s=0.25):
    return np.concatenate([sweep(600, 2600, sym_s) for _ in range(n_sym)])


def msg(fs, mtype=H.MSG_GO, body=b""):
    with contextlib.redirect_stdout(io.StringIO()):
        return H.make_msg_audio(fs, mtype, 0, body)


def resample_cases():
    bad = []
    for n, fi, fo in ((1000, 48000, 44100), (48000 * 2 + 17, 48000, 44100), (777, 44100, 48000), (5000, 48000, 48000)):
        x = rng.standard_normal(n)
        want = resample_poly(x, fo // np.gcd(fi, fo), fi // np.gcd(fi, fo)) if fi != fo else x
        m = L.ofdet_resample(x.ctypes.data_as(C.POINTER(C.c_double)), n, fi, fo, None)
        y = np.zeros(max(m, 1))
        L.ofdet_resample(x.ctypes.data_as(C.POINTER(C.c_double)), n, fi, fo, y.ctypes.data_as(C.POINTER(C.c_double)))
        err = np.max(np.abs(y[:m] - want)) if m == len(want) else float("inf")
        ok = m == len(want) and err < 1e-9
        print(f"  resample {fi}->{fo} n={n}: len C {m} scipy {len(want)}  max err {err:.2e}  {'ok' if ok else 'DIFF'}")
        if not ok: bad.append((n, fi, fo))
    return not bad


def cases():
    m48 = msg(48000, H.MSG_ANNOUNCE, bytes([3, 0x0f, 0, 0]))
    m44 = resample_poly(msg(44100, H.MSG_GO), 160, 147)          # a 44.1 kHz sender heard at 48 kHz
    with contextlib.redirect_stdout(io.StringIO()):
        probe = H.make_probe_audio(48000)
    t = np.arange(int(4.0 * FS)) / FS
    nz = noise(int(5 * FS))
    amb = float(np.sqrt(np.mean(nz[:FS] ** 2)))
    return [("room noise", nz, None, 0),
            ("1 kHz key-up tone", place(np.sin(2 * np.pi * 1000 * t)), None, 0),
            ("slow sweep 600-2600 Hz", place(sweep(600, 2600, 4.0)), None, 0),
            ("CSS-like chirps", place(chirps()), None, 0),
            ("RobustLink announce 48k", place(m48), None, 1),
            ("RobustLink GO 48k, 6 s window", place(msg(48000), total_s=8.0, at_s=3.0), None, 1),
            ("handshake probe", place(probe, total_s=6.0, at_s=0.5), None, 1),
            ("GO from a 44.1 kHz sender", place(m44), None, 1),
            ("weak announce -55 dB", place(m48, gain_db=-55.0), None, None),
            ("announce, energy gate passes", place(m48, at_s=2.5), amb, 1),
            ("noise, energy gate stops it", nz, amb, 0),
            ("too short", noise(int(1.2 * FS)), None, 0)]


class Tap(C.Structure):
    _fields_ = [("fs", C.c_int), ("win", C.c_int), ("acc_n", C.c_int), ("keep", C.c_long), ("n", C.c_long),
                ("head", C.c_long), ("ring", C.POINTER(C.c_float)), ("acc", C.c_double), ("amb", C.c_double * 400),
                ("amb_n", C.c_int), ("amb_i", C.c_int)]
L.ofdet_tap_init.argtypes = [C.POINTER(Tap), C.c_int, C.c_double]
L.ofdet_tap_free.argtypes = [C.POINTER(Tap)]
L.ofdet_tap_feed.argtypes = [C.POINTER(Tap), C.POINTER(C.c_float), C.c_long, C.c_int, C.c_int]
L.ofdet_tap_amb.restype = C.c_double; L.ofdet_tap_amb.argtypes = [C.POINTER(Tap)]
L.ofdet_tap_get.restype = C.c_long; L.ofdet_tap_get.argtypes = [C.POINTER(Tap), C.POINTER(C.c_float)]


def tap_cases():
    """MeshNode._detect's buffer (the last period + 1 s, cleared by our TX) and mesh_mac.Ambient (the 20th percentile of
    the last 400 quiet 50 ms levels, none under 20)"""
    import importlib.util, collections
    f = str(Path(__file__).resolve().parents[2] / "ne0k-pyqt6-gui" / "modemgui" / "engine" / "mesh_mac.py")
    sp = importlib.util.spec_from_file_location("qt_mesh_mac", f); mm = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(mm)
    t = Tap(); L.ofdet_tap_init(C.byref(t), FS, 6.0)
    amb, win, ok = mm.Ambient(), FS // 20, True
    held = collections.deque()
    blk = 1024
    for i in range(700):                                       # ~15 s of blocks, busy now and then, one TX at block 300
        x = (rng.standard_normal(blk) * 10 ** ((-70 + 10 * np.sin(i / 17.0)) / 20)).astype(np.float32)
        tx, busy = int(i == 300), int(i % 9 == 0)
        L.ofdet_tap_feed(C.byref(t), x.ctypes.data_as(C.POINTER(C.c_float)), blk, tx, busy)
        if tx:
            held.clear(); acc = []
            continue
        held.extend(x.tolist())
        while len(held) > 6 * FS: held.popleft()
        if i == 0 or tx: acc = []
        acc = (acc if i else []) + x.tolist()
        while len(acc) >= win:
            if not busy: amb.add(float(np.sqrt(np.mean(np.square(np.asarray(acc[:win], np.float64))))))
            acc = acc[win:]
        if i in (5, 100, 299, 301, 450, 699):
            out = np.zeros(int(t.keep), np.float32)
            m = L.ofdet_tap_get(C.byref(t), out.ctypes.data_as(C.POINTER(C.c_float)))
            same = m == len(held) and np.array_equal(out[:m], np.asarray(held, np.float32))
            ca, qa = L.ofdet_tap_amb(C.byref(t)), amb.rms
            amb_ok = (qa is None and ca < 0) or (qa is not None and abs(ca - qa) <= 1e-6 * max(qa, 1e-12))
            print(f"  tap after block {i:3d}: held C {m} Qt {len(held)} {'same' if same else 'DIFF'}  ambient C {ca:.3e}"
                  f" Qt {qa if qa is None else f'{qa:.3e}'}  {'ok' if same and amb_ok else 'DIFF'}")
            ok = ok and same and amb_ok
    L.ofdet_tap_free(C.byref(t))
    return ok


def main():
    ok = resample_cases()
    ok = tap_cases() and ok
    for name, x, amb, want in cases():
        ch, cb = c_detect(x, amb)
        ph, pb = py_detect(x, amb)
        agree = ch == ph and abs(cb - pb) <= 0.002 and (want is None or ch == want)
        print(f"  {name:32s} C hit {ch} coh {cb:.3f}  Qt hit {ph} coh {pb:.3f}  expect {want}  {'ok' if agree else 'DIFF'}")
        ok = ok and agree
    print("PASS" if ok else "FAILED")
    return 0 if ok else 1


sys.exit(main())
