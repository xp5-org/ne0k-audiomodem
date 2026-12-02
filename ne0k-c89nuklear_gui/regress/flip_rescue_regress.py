#!/usr/bin/env python3
"""css_live.c flip-rescue guards: a chunk that passed its CRC only through a rescue must not cost or double a
packet.  The C side of Qt tests/test_css_longrx.py, test_flip_rescue_does_not_redeliver_a_short_beacon_through_the
_main_geometry and test_a_flip_rescued_chunk_off_the_packets_timing_does_not_cost_the_packet.

    (from ne0k-c89nuklear_gui/)  T=../audiotestserver/tests; C=$T/CSS/c; gcc -std=c99 -O2 -fPIC -shared \\
        -DOFDM_C89_MATH -I. -I$T/OFDM/c -I$T/c -I$C -o /tmp/csl.so css_live.c css_mfrx.c css_mary.c fftc.c hs_dec.c $C/css_enc.c $T/c/rs255.c \\
        $C/css_pll.c $C/css_corr.c $C/css_pllaux.c $C/css_retro.c $C/css_pfft.c $C/css_trk.c $C/css_dec.c \\
        $C/css_mf.c $C/css_fft.c -lm
    python3 regress/flip_rescue_regress.py /tmp/csl.so

The signals come from csl_tx_build, 0.05 s symbols, chunk 8, CRC-16, both geometries:
  beacon  a BEACON's header and its short-frame CRC, then 0x5a, sent as one main-geometry frame: the short scanner
          reads the real beacon, the main scanner reads hdr|crc|5a|00.. with one weak, loud symbol in its CRC field,
          so its live CRC fails and the energy-ranked chase passes it.  One BEACON with an empty payload must come
          out, never a second one with a 3-byte payload.
  d9      a one-chunk DATA "abc", then 0.5 s later the last frame of a 47-chunk packet, chunk 46, with one weak
          symbol: the least-confidence chase passes it.  A packet's frames go out back to back, so chunk 46 of
          the DATA would arrive 46 frame periods after chunk 0, not one.  The DATA must come out once and whole,
          not be lost as tier 5 with chunks 1-45 missing.
Each case runs with csl_cfg.last_flag off and on; the rescue must show in the log, or the case proves nothing.  With
last_flag on, d9 passes without the timing guard too: the DATA's last-chunk mark closes its packet, so chunk 46
starts another.  The other three cases fail without the guards.

With csl_cfg.short_crc on, the short geometry's CRC carries css_fec.SHORT_CRC_XOR, D3:
  beacon  the same frame built from the masked short frame: its head is a valid short frame, so the main scanner
          names it an alias, runs no rescue, and one BEACON comes out.
  d9      as above, the timing guard still needed: chunk 46 is a genuine frame of another packet.
  long    a one-chunk DATA whose payload starts with the plain short CRC of its header, one weak symbol: the
          rescue passes it, and it must come out whole.  With short_crc off the short-frame rule cuts it to its
          header, about once in 65,536 genuine rescued one-chunk packets; that run is the control.
Exit 0 = every case passed."""
import binascii
import ctypes as C
import sys

import numpy as np

FS, BLOCK = 48000, 4800


class Cfg(C.Structure):
    _fields_ = [("fs", C.c_int), ("f_min", C.c_double), ("f_max", C.c_double), ("dur", C.c_double),
                ("gap_frac", C.c_double), ("taper_cyc", C.c_double), ("chunk", C.c_int), ("crc", C.c_int),
                ("diff", C.c_int), ("rs_t", C.c_int), ("conv", C.c_int), ("ilv", C.c_int),
                ("short_frames", C.c_int), ("hear_own", C.c_int), ("last_flag", C.c_int), ("hang_s", C.c_double),
                ("short_crc", C.c_int), ("chase_hot", C.c_int)]


class Pkt(C.Structure):
    _fields_ = [("src", C.c_int), ("dst", C.c_int), ("type", C.c_int), ("seq", C.c_int), ("len", C.c_int),
                ("frames", C.c_int), ("rs_errors", C.c_int), ("decoder", C.c_int), ("errored", C.c_int),
                ("snr_db", C.c_double), ("sync_score", C.c_double), ("have_ppm", C.c_int), ("ppm", C.c_double),
                ("abs_end", C.c_long), ("data", C.c_ubyte * 512)]


L = C.CDLL(sys.argv[1])
PKT_FN = C.CFUNCTYPE(None, C.c_void_p, C.POINTER(Pkt))
LOG_FN = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p)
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
L.csl_rx_free.argtypes = [C.c_void_p]

TYPES = {L.csl_type_name(t).decode(): t for t in range(16)}


SHORT_XOR = 0x5A3C               # css_fec.SHORT_CRC_XOR[2]


def cfg(last_flag, short_crc=0):
    return Cfg(fs=FS, f_min=400.0, f_max=6000.0, dur=0.05, gap_frac=0.05, taper_cyc=3.0, chunk=8, crc=2, diff=1,
               short_frames=1, last_flag=last_flag, hang_s=1.0, short_crc=short_crc)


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


def weaken(x, at, sps, gain=1.0):
    """The chirp at ``at`` mostly the other direction, low confidence: 0.42 itself, 0.58 time-reversed."""
    seg = x[at:at + sps].copy()
    x[at:at + sps] = (0.42 * seg - 0.58 * seg[::-1]) * gain


def receive(c, x):
    out, lines = [], []
    on_pkt = PKT_FN(lambda u, p: out.append((p[0].src, p[0].dst, p[0].seq, L.csl_type_name(p[0].type).decode(),
                                             bytes(p[0].data[:p[0].len]), p[0].errored)))
    on_log = LOG_FN(lambda u, s: lines.append(s.decode("utf-8", "replace")))
    err = C.create_string_buffer(200)
    r = L.csl_rx_new(C.byref(c), 1, on_pkt, on_log, None, err, len(err))
    assert r, err.value
    x = np.ascontiguousarray(x, np.float32)
    for i in range(0, len(x), BLOCK):
        blk = x[i:i + BLOCK]
        L.csl_rx_feed(r, blk.ctypes.data_as(C.POINTER(C.c_float)), len(blk), 0)
    L.csl_rx_drain(r)
    L.csl_rx_free(r)
    return out, lines


def channel(*parts):
    x = np.concatenate([np.zeros(2 * FS), *parts, np.zeros(6 * FS)]) * 0.5
    return x + np.random.default_rng(0).standard_normal(len(x)) * 0.003


def case_beacon(last_flag, short_crc=0):
    c = cfg(last_flag, short_crc)
    sps, eff = int(FS * c.dur), L.csl_sps_eff(C.byref(c))
    hdr = pack(2, 15, "BEACON", 0)
    seqb = 0x80 if last_flag else 0
    crc = binascii.crc_hqx(bytes([seqb]) + hdr, 0xFFFF) ^ (SHORT_XOR if short_crc else 0)
    x, first, nd = tx(c, hdr + crc.to_bytes(2, "big") + b"\x5a")
    head = nd - 88
    weaken(x, first + (head + 80) * eff, sps, gain=2.0)          # a symbol of the main frame's CRC field
    got, lines = receive(c, channel(x))
    rescued = any("[main] via mf_live_flip" in l for l in lines)
    alias = any("[main]: MF_FRAME_ERROR reason=alias" in l for l in lines)
    ok = (alias and not rescued if short_crc else rescued) and got == [(2, 15, 0, "BEACON", b"", 0)]
    return ok, f"beacon last_flag={last_flag} short_crc={short_crc}: rescued={rescued} alias={alias} got {got}", lines


def case_long(last_flag, short_crc=0):
    c = cfg(last_flag, short_crc)
    c.chase_hot = -1               # the energy-ranked chase off, so the least-confidence chase reaches the weak symbol
    sps, eff = int(FS * c.dur), L.csl_sps_eff(C.byref(c))
    hdr = pack(2, 1, "DATA", 4)
    payload = binascii.crc_hqx(bytes([0x80 if last_flag else 0]) + hdr, 0xFFFF).to_bytes(2, "big") + b"xyz"
    x, first, nd = tx(c, hdr + payload)
    weaken(x, first + (nd - 88 + 60) * eff, sps)                 # a payload symbol after the would-be short CRC
    got, lines = receive(c, channel(x))
    rescued = any("[main] via mf_live_flip" in l for l in lines)
    want = [(2, 1, 4, "DATA", payload, 0)] if short_crc else [(2, 1, 4, "DATA", b"", 0)]
    ok = rescued and got == want
    return ok, f"long last_flag={last_flag} short_crc={short_crc}: rescued={rescued} got {got}", lines


def case_d9(last_flag, short_crc=0):
    c = cfg(last_flag, short_crc)
    sps, eff = int(FS * c.dur), L.csl_sps_eff(C.byref(c))
    data, _, _ = tx(c, pack(2, 1, "DATA", 3, b"abc"))
    nz = np.flatnonzero(np.abs(data) > 1e-4)
    data = data[nz[0]:nz[-1] + 1]
    n = 47
    big, first, nd = tx(c, pack(2, 1, "DATA", 4, bytes((7 * i + 1) & 0xFF for i in range(8 * n - 2))))
    per = nd // n
    f0 = first + (n - 1) * per * eff
    stray = big[f0 - (eff - sps):f0 + per * eff].copy()
    weaken(stray, (eff - sps) + (per - 88 + 44) * eff, sps)     # a payload symbol of chunk 46
    got, lines = receive(c, channel(data, np.zeros(FS // 2), stray))
    rescued = any(l.startswith("css rx chunk 46 [main] via mf_live_flip") for l in lines)
    ok = rescued and got == [(2, 1, 3, "DATA", b"abc", 0)]
    return ok, f"d9 last_flag={last_flag} short_crc={short_crc}: rescued={rescued} got {got}", lines


bad = 0
for fn in (case_beacon, case_d9, case_long):
    for lf, sc in ((0, 0), (1, 0), (0, 1), (1, 1)):
        ok, msg, lines = fn(lf, sc)
        bad += not ok
        print(("PASS " if ok else "FAIL ") + msg)
        if not ok:
            for l in lines:
                if "css rx" in l or "tier" in l or "dropped" in l or "RESCAN" in l:
                    print("    " + l)
print("flip_rescue_regress:", "PASS" if not bad else f"FAIL ({bad})")
sys.exit(1 if bad else 0)
