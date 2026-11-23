"""hs_wire.c (BAT wire codec) vs the Qt app's Python (ofdm_handshake / ofdm_modem), byte for byte.

    (from ne0k-c89nuklear_gui/)  gcc -std=c89 -O2 -fPIC -shared -o /tmp/hs_wire.so hs_wire.c
    python3 regress/hs_wire_regress.py /tmp/hs_wire.so

Exit 0 = pass."""
import sys, ctypes as C, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests"))
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "audiotestserver" / "tests" / "OFDM"))
import contextlib, io
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
L = C.CDLL(sys.argv[1])
IA = lambda a: (C.c_int * len(a))(*[int(x) for x in a])
def cb(fn, data, cap=20000):
    buf = (C.c_ubyte * max(1, len(data))).from_buffer_copy(data + b"\0")
    out = (C.c_ubyte * cap)(); n = fn(buf, len(data), out, cap); assert n >= 0, n; return bytes(out[:n])
def c_tobytes(bat):
    out = (C.c_ubyte * 4096)(); n = L.hsw_bat_to_bytes(IA(bat), len(bat), out, 4096); return bytes(out[:n])
def c_coarsen(bat, g):
    o = (C.c_int * len(bat))(); L.hsw_bat_coarsen(IA(bat), len(bat), g, o); return np.array(o[:])
def c_fit(bat):
    o = (C.c_int * len(bat))(); L.hsw_bat_fit_wire(IA(bat), len(bat), 0, o); return np.array(o[:])
def c_frombytes(b, n):
    o = (C.c_int * n)(); bad = L.hsw_bytes_to_bat(b, len(b), n, o); return np.array(o[:]), bad
U = lambda b: (C.c_ubyte * max(1, len(b))).from_buffer_copy(b + b"\0")
rng = np.random.default_rng(1); levels = np.array([0, 1, 2, 4, 6]); fails = 0; cases = 0
def tables():
    for n in (1, 2, 3, 7, 10, 11, 37, 72, 98, 128, 237, 255, 256, 257, 400, 942, 1105, 2047):
        for kind in range(6):
            if kind == 0: b = rng.choice(levels, n)
            elif kind == 1: b = rng.choice([0, 1, 2], n)
            elif kind == 2:   # runs (measured shape)
                b = np.repeat(rng.choice([0, 1, 2], n // 5 + 1), rng.integers(1, 12, n // 5 + 1))[:n]
                if len(b) < n: b = np.concatenate([b, np.zeros(n - len(b), int)])
            elif kind == 3: b = np.zeros(n, int)
            elif kind == 4: b = np.full(n, 2)
            else: b = np.where(rng.random(n) < 0.85, np.repeat(rng.choice([0, 2], n // 8 + 1), 8)[:n], rng.choice([0, 1, 2], n))
            yield np.asarray(b, int)
for bat in tables():
    cases += 1; n = len(bat)
    pb = M.bat_to_bytes(bat); cbb = c_tobytes(bat)
    chk = [("to_bytes", pb == cbb)]
    for g in (0, 2, 4, 8, 12, 33, 128):
        pc = H.bat_coarsen(bat, None if g == 0 else g); chk.append((f"coarsen{g}", np.array_equal(pc, c_coarsen(bat, g))))
    pf = H.bat_fit_wire(bat); cf = c_fit(bat); chk.append(("fit", np.array_equal(pf, cf)))
    for t in (bat, pf):
        tb = M.bat_to_bytes(t); pr = H.bat_rle_pack(tb); cr = cb(L.hsw_rle_pack, tb)
        chk.append(("rle_pack", pr == cr))
        pu = H.bat_rle_unpack(pr); cu = cb(L.hsw_rle_unpack, pr)
        chk.append(("rle_unpack", pu == cu and pu == tb))
    with contextlib.redirect_stdout(io.StringIO()):
        for m in (n, n + 1, max(1, n - 1)):
            pfb = M.bytes_to_bat(pb, m); cfb, _ = c_frombytes(pb, m); chk.append((f"from_bytes{m-n:+d}", np.array_equal(pfb, cfb)))
    bad = [k for k, ok in chk if not ok]
    if bad: fails += 1; print("FAIL n", n, bad)
# legacy / malformed blobs through unpack
for blob in (bytes([0x47, 4, 10]) + bytes([0x92, 0x40]), bytes([0x52, 2, 5, 0, 3]), bytes([0x52, 9, 2]), bytes([0x48, 4, 0, 40, 0xff])):
    cases += 1; pu = H.bat_rle_unpack(blob); cu = cb(L.hsw_rle_unpack, blob)
    if pu != cu: fails += 1; print("FAIL blob", blob.hex(), pu.hex(), cu.hex())
print(f"{cases} cases, {fails} failed")
sys.exit(1 if fails else 0)
