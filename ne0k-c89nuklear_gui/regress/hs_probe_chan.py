"""Channel test of the probe tables: hs_probe receiving at 48 kHz against its decimated receiver, hs_dec.h.

One room channel per case: the probe goes through it and three receivers measure a table -- dmax 1, dmax 4, and dmax 1
on the same capture 37 samples later as the control for how much a table moves with the acquisition grid alone.  Data
frames sent with each table then go through the same impulse response at the same SNR, and the Python demodulator
counts the frames it decodes byte-exact.  ISI derate 2; the app default is 0.  1120 cases, 4 geometries, 40 workers.

    (from ne0k-c89nuklear_gui/)  build hs_probe.so as hs_probe_regress.py says
    python3 regress/hs_probe_chan.py /tmp/hs_probe.so /tmp/hs_probe_chan.jsonl
    python3 regress/hs_probe_chan.py --sum /tmp/hs_probe_chan.jsonl
"""
import sys, json, contextlib, io, itertools, multiprocessing as mp
import ctypes as C, numpy as np
from pathlib import Path
R = str(Path(__file__).resolve().parents[2] / "audiotestserver" / "tests")
sys.path[:0] = [R, R + "/OFDM"]
with contextlib.redirect_stdout(io.StringIO()):
    import ofdm_handshake as H, ofdm_modem as M
from scipy.signal import lfilter, fftconvolve

class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("n_fft", C.c_int), ("pilot_spacing", C.c_int), ("max_bits", C.c_int), ("meas_syms", C.c_int),
                ("cp_ratio", C.c_double), ("f_lo", C.c_double), ("f_hi", C.c_double), ("probe_s", C.c_double),
                ("margin_db", C.c_double), ("isi_derate", C.c_double)]
class Res(C.Structure):
    _fields_ = [("n_syms", C.c_int), ("n_meas", C.c_int), ("start", C.c_int), ("n_active", C.c_int), ("n_data", C.c_int), ("has_beta", C.c_int), ("has_ppm", C.c_int),
                ("coherence", C.c_double), ("tail_s", C.c_double), ("snr_median_db", C.c_double), ("snr_max_db", C.c_double), ("isi_ratio", C.c_double),
                ("clock_ppm", C.c_double), ("bat", C.c_int * 4096), ("bytes", C.c_ubyte * (4096 * 3 // 8 + 8)), ("n_bytes", C.c_int)]
GEOS = {  # n_fft, cp, lo, hi, pilot, probe_s, meas, margin, maxbits
    "hs_band": (1024, 0.25, 400, 4000, 8, 5.0, 32, 9.0, 2),
    "ham":     (2048, 0.25, 200, 2700, 8, 4.0, 16, 3.0, 2),
    "ota1024": (1024, 0.5, 400, 9000, 8, 5.0, 32, 9.0, 2),
    "c89_4096": (4096, 0.375, 400, 9000, 8, 5.0, 32, 6.0, 4),
}
FS = 48000
L = None

def setup(g):
    nf, cp, lo, hi, pil, ps, ms, mg, mb = g
    H.HS_OVERRIDES = dict(n_fft=nf, cp_ratio=cp, pilot_spacing=pil, probe_duration_s=ps, probe_meas_syms=ms,
                          snr_margin_db=mg, max_bits_per_bin=mb, snr_estimator="mean", isi_derate=2.0)
    return (lo, hi), Cfg(FS, nf, pil, mb, ms, cp, lo, hi, ps, mg, 2.0)

def room(rng, rt60):
    n = int(rt60 * FS); t = np.arange(n) / FS
    ir = rng.standard_normal(n) * np.exp(-6.9 * t / rt60); ir[0] = 1.0
    return ir / np.sqrt(np.sum(ir ** 2))

def through(x, ir, rms_ref, snr_db, rng):
    y = fftconvolve(x, ir)
    nz = lfilter([1.0], [1, -0.9], rng.standard_normal(len(y) + 2 * FS))
    nz *= rms_ref / np.sqrt(np.mean(nz ** 2)) / 10 ** (snr_db / 20)
    nz[FS:FS + len(y)] += y
    return nz

def measure(cfg, dmax, x):
    err = C.create_string_buffer(128)
    h = L.hsp_new_dec(C.byref(cfg), FS * 30, dmax, err, 128)
    r = Res(); xa = np.ascontiguousarray(x, float)
    ok = L.hsp_rx(h, xa.ctypes.data_as(C.POINTER(C.c_double)), len(xa), 12, C.byref(r))
    D = L.hsp_rx_decim(h); L.hsp_free(h)
    if not ok: return D, None, r
    return D, bytes(r.bytes[:r.n_bytes]), r

def data_test(band, wire, ir, rms_ref, snr, rng, n_frames):
    bat = H.data_bat(wire, FS, band)
    if int(np.sum(bat)) == 0: return dict(bits=0, sent=0, ok=0, bad_bytes=0, net_bps=0)
    rates = H.data_link_rates(bat, FS, band)
    cfg = H.hs_data_cfg(FS, band)
    payload = bytes((i * 37 + 11) % 251 + 1 for i in range(n_frames * cfg["chunk_bytes"]))
    tx = H.make_data_audio(FS, payload, bat, band)
    tx = tx * (rms_ref / np.sqrt(np.mean(tx ** 2)))
    rx = through(tx, ir, rms_ref, snr, rng)
    dem = M.AdaptiveDemodulator(cfg, bat)
    with contextlib.redirect_stdout(io.StringIO()):
        _, chunks = dem.decode_samples(rx)
    cb = cfg["chunk_bytes"]; good = 0; bad = 0
    for s in range(n_frames):
        want = payload[s * cb:(s + 1) * cb]
        got = chunks.get(s)
        if got is None: continue
        if bytes(got[:cb]) == want: good += 1
        else: bad += sum(a != b for a, b in zip(got, want))
    return dict(bits=int(np.sum(bat)), sent=n_frames, ok=good, bad_bytes=bad, net_bps=rates["net_bps"],
                gbps=rates["gross_bps"])

def init(so):
    global L
    L = C.CDLL(so)
    L.hsp_new_dec.restype = C.c_void_p; L.hsp_new_dec.argtypes = [C.POINTER(Cfg), C.c_long, C.c_int, C.c_char_p, C.c_int]
    L.hsp_rx_decim.argtypes = [C.c_void_p]; L.hsp_free.argtypes = [C.c_void_p]
    L.hsp_rx.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.c_long, C.c_int, C.POINTER(Res)]

def case(args):
    gname, snr, rt, seed = args
    band, cfg = setup(GEOS[gname])
    rng = np.random.default_rng(1000003 * seed + int(snr * 100) + int(rt * 1000) + list(GEOS).index(gname) * 9973)
    with contextlib.redirect_stdout(io.StringIO()):
        probe = np.asarray(H.make_probe_audio(FS, band), float)
    rms = np.sqrt(np.mean(probe ** 2))
    ir = room(rng, rt)
    x = through(probe, ir, rms, snr, rng)
    out = dict(geo=gname, snr=snr, rt=rt, seed=seed)
    tabs = {}
    xs = np.concatenate([x[:37], x])                  # control: the same capture 37 samples later, at the full rate
    for tag, dmax, xx in (("d1", 1, x), ("dn", 4, x), ("d1s", 1, xs)):
        D, wire, r = measure(cfg, dmax, xx)
        out[tag] = dict(D=D, found=wire is not None, active=r.n_active, snr_med=round(r.snr_median_db, 2),
                        start=r.start, ppm=r.clock_ppm if r.has_ppm else None)
        tabs[tag] = wire
    out["same"] = tabs["d1"] == tabs["dn"]
    out["same_s"] = tabs["d1"] == tabs["d1s"]
    # data with each distinct table, the same impulse response, fresh noise of the same seed for both tables
    for tag in ("d1", "dn", "d1s"):
        if tag != "d1" and tabs[tag] == tabs["d1"]:
            out[tag]["data"] = out["d1"]["data"]; continue
        if tabs[tag] is None: out[tag]["data"] = None; continue
        out[tag]["data"] = data_test(band, tabs[tag], ir, rms, snr, np.random.default_rng(seed * 7919 + 1), 8)
    return out

def summary(path):
    import collections
    rows = [json.loads(l) for l in open(path)]
    by=collections.defaultdict(list)
    for r in rows: by[r['geo']].append(r)
    def stat(rs, t):
        bits=ok=sent=bps=0; nd=0; dbits=[]
        for r in rs:
            a=r['d1']['data']; b=r[t]['data']
            if a is None or b is None: continue
            bits+=b['bits']; ok+=b['ok']; sent+=8 if (a['bits'] or b['bits']) else 0
            bps+=b['ok']*b.get('net_bps',0)
            dbits.append(abs(b['bits']-a['bits']))
        return bits, ok, sent, bps, dbits
    print("geo       D  |  differ: dec ctl | bits d1 dec ctl | frames ok of sent d1 dec ctl | delivered byte-rate sum d1 dec ctl | mean |dbits| dec ctl")
    for g,rs in by.items():
        D=rs[0]['dn']['D']
        n_dec=sum(not r['same'] for r in rs); n_ctl=sum(not r['same_s'] for r in rs)
        s1=stat(rs,'d1'); sd=stat(rs,'dn'); sc=stat(rs,'d1s')
        md=sum(sd[4])/len(sd[4]); mc=sum(sc[4])/len(sc[4])
        print(f"{g:9s} {D}  |  {n_dec:3d} {n_ctl:3d} | {s1[0]:6d} {sd[0]:6d} {sc[0]:6d} | {s1[1]}/{s1[2]} {sd[1]}/{sd[2]} {sc[1]}/{sc[2]} | {s1[3]} {sd[3]} {sc[3]} | {md:.2f} {mc:.2f}")
    bb=sum((r[t]['data'] or {}).get('bad_bytes',0) for r in rows for t in ('d1','dn','d1s'))
    print("wrong bytes in decoded frames, all tables:", bb)
    print("found by all three receivers:", sum(r['d1']['found'] and r['dn']['found'] and r['d1s']['found'] for r in rows), "of", len(rows))
    # per SNR for the 12 kHz geometries
    for g in ('hs_band','ham'):
        print(g, "per SNR: frames ok d1/dec/ctl, mean bits d1/dec")
        for snr in sorted({r['snr'] for r in by[g]}):
            rs=[r for r in by[g] if r['snr']==snr]
            s1=stat(rs,'d1'); sd=stat(rs,'dn'); sc=stat(rs,'d1s')
            print(f"   {snr:2d} dB: {s1[1]:3d} {sd[1]:3d} {sc[1]:3d} of {s1[2]:3d}   bits {s1[0]/len(rs):6.1f} {sd[0]/len(rs):6.1f} {sc[0]/len(rs):6.1f}")

if __name__ == "__main__":
    if sys.argv[1] == "--sum": summary(sys.argv[2]); sys.exit(0)
    so, path = sys.argv[1], sys.argv[2]
    jobs = list(itertools.product(GEOS, (3, 6, 9, 12, 15, 20, 30), (0.02, 0.05, 0.1, 0.2), range(10)))
    with mp.Pool(40, init, (so,)) as p, open(path, "w") as f:
        for o in p.imap_unordered(case, jobs):
            f.write(json.dumps(o) + "\n"); f.flush()
