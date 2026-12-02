"""ctypes harness for css_live.c, shared by the CSS receiver regressions: the csl_cfg / csl_packet mirrors, TX
through csl_tx_build, and a receiver fed in 100 ms blocks.  Build the library as regress/flip_rescue_regress.py
says and pass its path to load().  CSL_RX_FS=16000 in the environment runs every receiver at 16 kHz, css.rx_rate.
CSL_BUDGET_MS=2 feeds as the GUI's poll does with a time budget: csl_rx_deadline that far ahead each poll, the queue
run first, the next block read only once it is empty; the decisions must not change, only when packets come out."""
import ctypes as C
import os
import time

import numpy as np

FS, BLOCK = 48000, 4800


class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("f_min", C.c_double), ("f_max", C.c_double), ("dur", C.c_double),
                ("gap_frac", C.c_double), ("taper_cyc", C.c_double), ("chunk", C.c_int), ("crc", C.c_int),
                ("diff", C.c_int), ("rs_t", C.c_int), ("conv", C.c_int), ("ilv", C.c_int),
                ("short_frames", C.c_int), ("hear_own", C.c_int), ("last_flag", C.c_int), ("hang_s", C.c_double),
                ("short_crc", C.c_int), ("chase_hot", C.c_int), ("rx_fs", C.c_int),
                ("mary_bits", C.c_int), ("mary_pre", C.c_int), ("mary_rs_t", C.c_int)]


class Pkt(C.Structure):
    _fields_ = [("src", C.c_int), ("dst", C.c_int), ("type", C.c_int), ("seq", C.c_int), ("len", C.c_int),
                ("frames", C.c_int), ("rs_errors", C.c_int), ("decoder", C.c_int), ("errored", C.c_int),
                ("snr_db", C.c_double), ("sync_score", C.c_double), ("have_ppm", C.c_int), ("ppm", C.c_double),
                ("abs_end", C.c_long), ("data", C.c_ubyte * 512)]


PKT_FN = C.CFUNCTYPE(None, C.c_void_p, C.POINTER(Pkt))
LOG_FN = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
NOW_FN = C.CFUNCTYPE(C.c_double)
_now = NOW_FN(time.perf_counter)
BUDGET_S = float(os.environ.get("CSL_BUDGET_MS", "0")) / 1e3
L = None
TYPES = {}


def load(path):
    global L
    L = C.CDLL(path)
    L.csl_type_name.restype = C.c_char_p
    L.csl_type_name.argtypes = [C.c_int]
    L.csl_pack.argtypes = [C.c_int, C.c_int, C.c_int, C.c_int, C.c_char_p, C.c_int, C.c_char_p]
    L.csl_tx_len.restype = C.c_long
    L.csl_tx_len.argtypes = [C.POINTER(Cfg), C.c_int]
    L.csl_tx_build.restype = C.c_long
    L.csl_tx_build.argtypes = [C.POINTER(Cfg), C.c_char_p, C.c_int, C.POINTER(C.c_float), C.c_long,
                               C.POINTER(C.c_long), C.POINTER(C.c_ubyte), C.c_int, C.POINTER(C.c_int)]
    L.csl_sps_eff.argtypes = [C.POINTER(Cfg)]
    L.csl_rx_new.restype = C.c_void_p
    L.csl_rx_new.argtypes = [C.POINTER(Cfg), C.c_int, PKT_FN, LOG_FN, C.c_void_p, C.c_char_p, C.c_int]
    L.csl_rx_feed.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_int, C.c_int]
    L.csl_rx_drain.argtypes = [C.c_void_p]
    L.csl_rx_deadline.argtypes = [C.c_void_p, C.c_double, NOW_FN]
    L.csl_rx_pump.restype = C.c_long
    L.csl_rx_pump.argtypes = [C.c_void_p]
    L.csl_rx_free.argtypes = [C.c_void_p]
    TYPES.update({L.csl_type_name(t).decode(): t for t in range(16)})
    return L


def cfg(dur=0.05, **kw):
    c = Cfg(fs=FS, f_min=400.0, f_max=6000.0, dur=dur, gap_frac=0.05, taper_cyc=3.0, chunk=8, crc=2, diff=1,
            short_frames=1, hang_s=1.0, rx_fs=int(os.environ.get("CSL_RX_FS", "0")))
    for k, v in kw.items():
        setattr(c, k, v)
    return c


def sps(c):
    return int(FS * c.dur), L.csl_sps_eff(C.byref(c))


def pack(src, dst, mtype, seq, payload=b""):
    out = C.create_string_buffer(len(payload) + 2)
    n = L.csl_pack(src, dst, TYPES[mtype], seq, payload, len(payload), out)
    return out.raw[:n]


def tx(c, raw):
    """(audio, first chirp's start sample, number of symbols) for one packet."""
    cap = L.csl_tx_len(C.byref(c), len(raw)) + FS
    buf = (C.c_float * cap)()
    first, nd = C.c_long(), C.c_int()
    dirs = (C.c_ubyte * 65536)()
    n = L.csl_tx_build(C.byref(c), raw, len(raw), buf, cap, C.byref(first), dirs, len(dirs), C.byref(nd))
    assert n > 0, n
    return np.frombuffer(buf, np.float32, n).astype(np.float64), first.value, nd.value


def chirps(x):
    nz = np.flatnonzero(np.abs(x) > 1e-4)
    return x[nz[0]:nz[-1] + 1]


def receive(c, x, own=()):
    """Packets as (src, dst, seq, type, payload, errored, samples fed when it came out) and the log lines."""
    out, lines = [], []
    fed = [0]
    on_pkt = PKT_FN(lambda u, p: out.append((p[0].src, p[0].dst, p[0].seq, L.csl_type_name(p[0].type).decode(),
                                             bytes(p[0].data[:p[0].len]), p[0].errored, fed[0])))
    on_log = LOG_FN(lambda u, s: lines.append(s.decode("utf-8", "replace")))
    err = C.create_string_buffer(200)
    r = L.csl_rx_new(C.byref(c), 1, on_pkt, on_log, None, err, len(err))
    assert r, err.value
    x = np.ascontiguousarray(x, np.float32)
    for i in range(0, len(x), BLOCK):
        blk = x[i:i + BLOCK]
        fed[0] = i + len(blk)
        txa = int(any(a < i + BLOCK and i < b for a, b in own))
        if BUDGET_S > 0.0:
            L.csl_rx_deadline(r, time.perf_counter() + BUDGET_S, _now)
            while L.csl_rx_pump(r) > 0:
                L.csl_rx_deadline(r, time.perf_counter() + BUDGET_S, _now)
        L.csl_rx_feed(r, blk.ctypes.data_as(C.POINTER(C.c_float)), len(blk), txa)
    fed[0] = len(x)
    L.csl_rx_deadline(r, 0.0, NOW_FN(0))
    L.csl_rx_drain(r)
    L.csl_rx_free(r)
    return out, lines
