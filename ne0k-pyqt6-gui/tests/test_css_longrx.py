# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Live CSS receive (engine/css_longrx.py + css_decoder mf hooks): one always-running matched-filter scanner sees
every sample (no level gate), finds where each transmission starts and ends, tracks the clock while it arrives and
keeps its focus through the decode tiers (1-2 live grid, 3 chunk re-scan, 4 transmission re-scan, 5 loss).  The channel is the BT/FM link as measured: 44.1 kHz TX resampled to 48 kHz with a -529.6 ppm clock."""
import dataclasses
import json
import threading
import time
from pathlib import Path

import numpy as np
import pytest
from scipy.signal import resample_poly

from modemgui.engine import css_link as cl
from modemgui.engine.css_longrx import CssLongRx
from modemgui.engine.css_stream import chirp_dirs
from modemgui.engine.events import Decoded
from modemgui.engine.modemcfg import CssConfig

PPM = -529.6
FS = 48000
MSG = b"NE0K-05\n"
TX = CssConfig(symbol_dur=0.5, chunk_size=1, fs=44100, node_id=2, peer_id=1)
RX = CssConfig(symbol_dur=0.5, chunk_size=1, fs=FS, node_id=1, peer_id=2)
BLOCK = 4800


def _geom():
    info = json.loads(Path(cl._info(RX)).read_text())
    return info, int(info.get("training_symbols", 0)) + len(info["preamble"]) + int(info["frame_symbols"])


def _tx_pcm(seq=1):
    return cl.encode_bytes(TX, MSG, seq, 1).astype(np.float64)


def _chirp_grid(pcm):
    sps = int(TX.fs * TX.symbol_dur)
    eff = sps + int(round(sps * TX.symbol_gap_frac))
    first, dirs = chirp_dirs(pcm, TX.fs, TX.f_min, TX.f_max, TX.symbol_dur, sps, eff)
    return first, sps, eff, dirs                  # first chirp's START sample


def _channel(pcm, snr_db=25.0, lead=3.0, tail=3.0, seed=0):
    y = resample_poly(pcm, 160, 147)
    n = int(round(len(y) * (1 + PPM * 1e-6)))
    y = np.interp(np.linspace(0, len(y) - 1, n), np.arange(len(y)), y)
    s = np.sqrt(np.mean(y ** 2))
    x = np.concatenate([np.zeros(int(lead * FS)), y, np.zeros(int(tail * FS))])
    x += np.random.default_rng(seed).standard_normal(len(x)) * s * 10 ** (-snr_db / 20)
    return x.astype(np.float32), int(lead * FS), int(lead * FS) + len(y)


class _Harness:
    def __init__(self):
        self.decoded, self.links, self.lines = [], [], []
        _, cm, _ = cl._imports()
        import css_decoder
        self.stop = threading.Event()
        self.chunk_fed = []                      # samples fed when each live chunk came out
        self.rx = CssLongRx(RX, cl._info(RX), None, node_id=1, hear_own=False, log=self._log,
                            emit=self.decoded.append, emit_link=lambda *a: self.links.append(a),
                            decoded_cls=Decoded, unpack=cm.unpack_packet, decoder_mod=lambda: css_decoder,
                            work=cl._work, stop_event=self.stop)

    def _log(self, m):
        self.lines.append(m)
        if m.startswith("css rx chunk"):
            self.chunk_fed.append(self.rx.fed)

    def run(self, x, bursts=None, pace=True):
        """Feed x in 100 ms blocks, as the RX thread does: no gate, nothing tells the receiver where a burst is
        (``bursts`` only documents where the test put them).  pace: wait for the scanners to drain each block,
        i.e. real time.  Then the audio ends: the receiver drains, closes what is open and runs tier 4."""
        for i in range(0, len(x), BLOCK):
            self.rx.feed(x[i:i + BLOCK], False)
            if pace:
                for s in self.rx.scanners:
                    t = time.monotonic()
                    time.sleep(0.001)
                    while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                        time.sleep(0.001)
        self.rx.stop(drain=True)


def _ok(h, n=1):
    good = [d for d in h.decoded if d.ok and d.payload.rstrip(b"\x00") == MSG]
    assert len(good) >= n, ([(d.ok, d.payload, d.frames, d.frames_errored) for d in h.decoded], h.lines[-15:])
    return good


def test_clean_link_decodes_live_and_reports_the_clock():
    x, a, b = _channel(_tx_pcm())
    h = _Harness()
    h.run(x, [(a, b)])
    d = _ok(h)[0]
    # the true symbol period at the receiver: the 44.1 kHz encoder rounds its gap to whole samples
    true_sps = _chirp_grid(_tx_pcm())[2] * FS / TX.fs * (1 + PPM * 1e-6)
    assert abs(d.grid_sps / true_sps - 1) * 1e6 < 15, (d.grid_sps, true_sps)
    assert h.chunk_fed and h.chunk_fed[0] < b - 5 * FS, "first chunk must come out while the burst is on air"
    assert abs(h.rx.clock["grid_sps"] / true_sps - 1) * 1e6 < 15
    assert not any("tier4" in l or "tier5" in l for l in h.lines), h.lines


def test_weak_flipped_symbol_is_rescued_by_the_chunk_rescan():
    pcm = _tx_pcm()
    info, period = _geom()
    s0, sps, eff, dirs = _chirp_grid(pcm)
    k = 4 * period + int(info.get("training_symbols", 0)) + len(info["preamble"]) + 5
    i = s0 + k * eff
    seg = pcm[i:i + sps].copy()
    pcm[i:i + sps] = 0.42 * seg - 0.58 * seg[::-1]        # mostly the other direction, low confidence
    x, a, b = _channel(pcm)
    h = _Harness()
    h.run(x, [(a, b)])
    _ok(h)
    assert any("MF_RESCAN" in l and "flip" in l for l in h.lines), [l for l in h.lines if "RESCAN" in l or "ERROR" in l]


@pytest.mark.parametrize("where", ["payload", "training"])
def test_sample_slip_relocks_and_later_chunks_decode(where):
    """0.3 symbol of samples lost on the RX path (a BT stall): far outside ±track_search."""
    pcm = _tx_pcm()
    info, period = _geom()
    s0, sps, eff, dirs = _chirp_grid(pcm)
    tr = int(info.get("training_symbols", 0))
    k = 3 * period + (tr + len(info["preamble"]) + 6 if where == "payload" else max(1, tr // 2))
    x, a, b = _channel(pcm)
    cut = a + int(round((s0 + k * eff + sps // 3) * 160 / 147))
    x = np.concatenate([x[:cut], x[cut + int(0.3 * FS * 0.5):]])
    b -= int(0.3 * FS * 0.5)
    h = _Harness()
    h.run(x, [(a, b)])
    assert any("MF_RELOCK" in l and "lost" in l for l in h.lines) or any(
        "MF_RESCAN" in l and "refit" in l for l in h.lines), h.lines[-20:]
    chunks = [l for l in h.lines if l.startswith("css rx chunk ")]
    got = {int(l.split()[3]) for l in chunks}
    assert {4, 5, 6, 7, 8, 9} <= got, chunks
    if where == "training":
        _ok(h)


def test_two_bursts_both_decode_and_the_second_is_seeded():
    p1, p2 = _tx_pcm(1), _tx_pcm(2)
    x1, a1, b1 = _channel(p1, tail=4.0, seed=1)
    x2, a2, b2 = _channel(p2, lead=0.37, tail=3.0, seed=2)           # a new transmission at a new phase
    x = np.concatenate([x1, x2])
    h = _Harness()
    h.run(x, [(a1, b1), (len(x1) + a2, len(x1) + b2)])
    good = _ok(h, 2)
    assert {d.seq for d in good} == {1, 2}
    assert h.rx.bursts == 2 and h.rx.session is not None     # two transmissions, one scanner throughout


def test_packets_back_to_back_come_out_while_the_stream_runs():
    """A CSS broadcast stream (css_bcast): one-frame packets 1.5 s apart.  Noise symbols in the gap read strong now and
    then, so hang_s of weak symbols never shows and the transmission would stay open until the stream stops.  Chunk 0
    starts a packet: each one must be handed up while the next is on the air, once, with no tier 4 re-scan."""
    c = CssConfig(symbol_dur=0.05, node_id=2, peer_id=15)
    tx = dataclasses.replace(c, node_id=1)
    _, cm, _ = cl._imports()
    import css_decoder
    parts = [np.zeros(FS)]
    for k in range(4):
        parts += [cl.encode_type(tx, 15, cm.TYPE_TIME, k, cm.pack_time_payload(1000 + k)), np.zeros(int(1.5 * FS))]
    x = np.concatenate(parts).astype(np.float32) * 0.5
    x += np.random.default_rng(0).standard_normal(len(x)).astype(np.float32) * 0.003
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=2, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
        for s in rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                time.sleep(0.001)
    t = time.monotonic()
    while len(out) < 3 and time.monotonic() - t < 10:
        time.sleep(0.05)
    live = [d.seq for d in out]
    rx.stop(drain=True)
    assert live[:3] == [0, 1, 2], (live, [l for l in lines if "css rx" in l or "tier4" in l])
    assert sorted(d.seq for d in out) == [0, 1, 2, 3]
    assert not any("tier4" in l for l in lines), [l for l in lines if "tier4" in l]


@pytest.mark.parametrize("frac", [-0.2, 0.1, 0.2])
def test_a_stream_packet_off_the_last_lattice_is_read_live(frac):
    """Packets 1.5 s apart, each starting a fraction of a symbol off the previous one's grid, as a broadcast
    sender's do.  After a strong burst the whitener reads most gap symbols strong, so three weak in a row may never
    come and the cadence anchor survives the gap; the next preamble then sits off its lattice.  Its training run-in
    vouches for it: every packet comes out live, with no tier 4 re-scan."""
    c = CssConfig(symbol_dur=0.05, node_id=2, peer_id=15)
    tx = dataclasses.replace(c, node_id=1)
    _, cm, _ = cl._imports()
    import css_decoder
    eff = int(round(FS * c.symbol_dur * (1.0 + c.symbol_gap_frac)))
    parts = [np.zeros(FS)]
    for k in range(4):
        parts += [cl.encode_type(tx, 15, cm.TYPE_TIME, k, cm.pack_time_payload(1000 + k)),
                  np.zeros(int(1.5 * FS) + int(round(frac * eff)))]
    x = np.concatenate(parts).astype(np.float32) * 0.5
    x += np.random.default_rng(0).standard_normal(len(x)).astype(np.float32) * 0.003
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=2, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
        for s in rx.scanners:
            t = time.monotonic()
            time.sleep(0.001)
            while not s.q.waiting and s.is_alive() and time.monotonic() - t < 30:
                time.sleep(0.001)
    t = time.monotonic()
    while len(out) < 3 and time.monotonic() - t < 10:
        time.sleep(0.05)
    live = [d.seq for d in out]
    rx.stop(drain=True)
    assert live[:3] == [0, 1, 2], (live, [l for l in lines if "css rx" in l or "tier4" in l])
    assert sorted(d.seq for d in out) == [0, 1, 2, 3]
    assert not any("tier4" in l for l in lines), [l for l in lines if "tier4" in l]


def test_noise_only_burst_delivers_nothing():
    x = (0.02 * np.random.default_rng(5).standard_normal(20 * FS)).astype(np.float32)
    h = _Harness()
    h.run(x, [(2 * FS, 15 * FS)], pace=False)
    assert not h.decoded


def test_unrecoverable_chunk_goes_through_tier4_to_tier5_and_the_clock_holds():
    """An 8-symbol dead fade inside chunk 6's payload: no chase or refit can rebuild it (4 dead symbols the
    chase does recover: the zeroed decisions are coin flips and the least-confident ones get flipped).  Tier 4 re-scans the
    transmission on the finisher thread, tier 5 declares the loss, and chunks 7-9 still decode live on the grid."""
    pcm = _tx_pcm()
    info, period = _geom()
    s0, sps, eff, dirs = _chirp_grid(pcm)
    k = 6 * period + int(info.get("training_symbols", 0)) + len(info["preamble"]) + 8
    pcm[s0 + k * eff:s0 + (k + 8) * eff] = 0.0
    x, a, b = _channel(pcm)
    h = _Harness()
    h.run(x, [(a, b)])
    got = {int(l.split()[3]) for l in h.lines if l.startswith("css rx chunk ")}
    assert {7, 8, 9} <= got and 6 not in got, got
    assert any("tier4 re-scan" in l for l in h.lines), h.lines[-10:]
    assert any("tier5 packet lost: chunks [6]" in l for l in h.lines), h.lines[-10:]
    assert not [d for d in h.decoded if d.ok]


@pytest.fixture
def node_geometry(monkeypatch):
    """The release bundles ship without audiotestserver/shared.py, so their encoder falls back to the legacy
    16-symbol training run-in (61-symbol frames at 0.5 s instead of 51).  Over the air (2026-11-18) the
    decoder then took 11/13 Barker matches inside that run-in as preambles (payload read 24 symbols early)
    and, after a lattice reset, inside a payload (13 late).  Reproduce that geometry here."""
    _, _, _ = cl._imports()
    import css_encoder
    monkeypatch.setattr(css_encoder, "_default_training_symbols", None)
    yield


def test_long_runin_false_preamble_is_rescued_and_the_lattice_follows(node_geometry):
    info, period = _geom()
    assert int(info["training_symbols"]) == 16 and period == 61
    x, a, b = _channel(_tx_pcm())
    h = _Harness()
    h.run(x, [(a, b)])
    _ok(h)
    chunks = [l for l in h.lines if l.startswith("css rx chunk ")]
    assert len({int(l.split()[3]) for l in chunks}) == 10, chunks
    assert not any("tier4" in l or "tier5" in l for l in h.lines), [l for l in h.lines if "MF_" in l][:20]


def test_a_header_only_frame_is_one_packet_from_both_geometries():
    """A REQ goes out in the short (2-byte) geometry.  The main scanner reads it too, as hdr|crc|00.. with a zero CRC
    field that CRC-16 passes; both scanners must hand up the same 2-byte packet, once (2026-11-19 mesh tests: the
    REQ was acked twice and the ACK came back late)."""
    c = CssConfig(symbol_dur=0.05, node_id=1, peer_id=2)
    _, cm, _ = cl._imports()
    import css_decoder
    pcm = cl.encode_type(dataclasses.replace(c, node_id=2, peer_id=1), 1, cm.TYPE_OFDM_HS_REQ, 5)
    pcm = pcm.astype(np.float32) * 0.5
    x = np.concatenate([np.zeros(2 * FS, np.float32), pcm, np.zeros(10 * FS, np.float32)])
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=1, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
    rx.stop(drain=True)
    got = [(d.src, d.seq, d.type_name, bytes(d.payload)) for d in out]
    assert len(got) == 1 and got[0][3] == b"", (got, [l for l in lines if "css rx" in l])



def test_a_beacon_with_seq_0_keeps_its_zero_header_byte():
    """BEACON is type 0 and goes out with seq 0, so its second header byte is 0x00.  Stripping the zero padding
    took that byte too and left 1 byte -> "did not form a packet": every beacon was dropped live (2026-11-21 laptops
    at 17 ft), the mesh never learnt a neighbour and never sent DATA."""
    c = CssConfig(symbol_dur=0.05, node_id=1, peer_id=2)
    _, cm, _ = cl._imports()
    import css_decoder
    pcm = cl.encode_type(dataclasses.replace(c, node_id=2, peer_id=1), cm.BROADCAST_ID, cm.TYPE_BEACON, 0)
    pcm = pcm.astype(np.float32) * 0.5
    x = np.concatenate([np.zeros(2 * FS, np.float32), pcm, np.zeros(10 * FS, np.float32)])
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=1, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
    rx.stop(drain=True)
    got = [(d.src, d.seq, d.type_name) for d in out]
    assert got == [(2, 0, "BEACON")], (got, [l for l in lines if "css " in l])


def _band(n, lo, hi, rng):
    X = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1 / FS)
    X[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(X, n)


def _bandpower(x, lo=400.0, hi=6000.0):
    X = np.fft.rfft(x)
    f = np.fft.rfftfreq(len(x), 1 / FS)
    return float(np.sum(np.abs(X[(f >= lo) & (f <= hi)]) ** 2)) / len(x) ** 2


@pytest.mark.parametrize("whiten", [True, False])
def test_a_chirp_under_loud_low_band_room_noise_decodes_once_whitened(whiten):
    """The laptops' room (2026-11-19): a fan / hum band below 2.6 kHz 20+ dB over the 3-6 kHz floor.  The chirp is
    plain to see above 3 kHz, but over the flat 400-6000 Hz band it is -30 dB, and the MF -- optimal only in
    WHITE noise -- weighted the drowned half like the clean half and lost it.  mf_whiten (the default) whitens
    against the room's own spectrum first.  The unwhitened run documents why: it must fail here."""
    c = CssConfig(symbol_dur=0.1, chunk_size=1, fs=FS, node_id=1, peer_id=2, amplitude=0.1)
    sig = cl.encode_bytes(c, b"a").astype(np.float64)
    rng = np.random.default_rng(1)
    n = len(sig) + 8 * FS
    room = _band(n, 400, 2600, rng)
    S = _bandpower(sig[np.abs(sig) > 0])
    room *= np.sqrt(S / 10 ** (-30 / 10) / _bandpower(room))
    floor = _band(n, 400, 6000, rng)
    room += floor * np.sqrt(_bandpower(room) / 1e3 / _bandpower(floor))
    x = room.copy()
    x[5 * FS:5 * FS + len(sig)] += sig
    x = np.concatenate([x, np.zeros(3 * FS)]).astype(np.float32)
    _, cm, _ = cl._imports()
    import css_decoder
    out = []
    rx = CssLongRx(c, cl._info(c), None, node_id=2, hear_own=False, log=lambda m: None, emit=out.append,
                   emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec={"mf_whiten": whiten},
                   stop_event=threading.Event())
    for i in range(0, len(x), BLOCK):
        rx.feed(x[i:i + BLOCK], False)
    rx.stop(drain=True)
    got = [(d.text, d.ok) for d in out if d.src == 1]
    assert got == ([("a", True)] if whiten else [])


def test_flip_rescue_does_not_redeliver_a_short_beacon_through_the_main_geometry():
    """A BEACON in the short geometry, then symbols the main scanner reads as the rest of its longer frame:
    hdr|crc|5a|00.. with one weak symbol, so its CRC fails live and the least-confidence chase passes it.  The
    short frame's own CRC sits inside that read; the rescue must hand up the beacon once, never a second
    BEACON with a 3-byte payload.  The energy-ranked chase is off so the least-confidence chase reaches the
    weak symbol."""
    import binascii
    c = CssConfig(symbol_dur=0.05, node_id=1, peer_id=2)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    _, cm, _ = cl._imports()
    import css_decoder
    hdr = cm.pack_packet(2, cm.BROADCAST_ID, cm.TYPE_BEACON, 0)
    crc = binascii.crc_hqx(b"\x00" + hdr, 0xFFFF).to_bytes(2, "big")
    pcm = cl.encode_packet(tx, hdr + crc + b"\x5a", "flip_beacon", short=False).astype(np.float64)
    info = json.loads(Path(cl._info(c)).read_text())
    sps = int(FS * c.symbol_dur)
    eff = sps + int(round(sps * c.symbol_gap_frac))
    s0, _dirs = chirp_dirs(pcm, FS, c.f_min, c.f_max, c.symbol_dur, sps, eff)
    k = int(info.get("training_symbols", 0)) + len(info["preamble"]) + 44     # inside the 0x5a byte
    i = s0 + k * eff
    seg = pcm[i:i + sps].copy()
    pcm[i:i + sps] = 0.42 * seg - 0.58 * seg[::-1]
    x = np.concatenate([np.zeros(2 * FS), 0.5 * pcm, np.zeros(6 * FS)]).astype(np.float32)
    x += np.random.default_rng(0).standard_normal(len(x)).astype(np.float32) * 0.003
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=1, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec={"mf_rescan_chase_hot": 0},
                   stop_event=threading.Event())
    for j in range(0, len(x), BLOCK):
        rx.feed(x[j:j + BLOCK], False)
    rx.stop(drain=True)
    assert any("[main] via mf_live_flip" in l for l in lines), [l for l in lines if "css " in l]
    got = [(d.src, d.dst, d.seq, d.type_name, bytes(d.payload)) for d in out]
    assert got == [(2, 15, 0, "BEACON", b"")], (got, [l for l in lines if "css rx" in l])


def test_a_flip_rescued_chunk_off_the_packets_timing_does_not_cost_the_packet():
    """A one-chunk DATA, then 0.5 s later a main-geometry frame numbered chunk 46 with one weak symbol, so the
    least-confidence chase passes its CRC.  Frames of one packet go out back to back, so chunk 46 of this
    DATA would arrive 46 frame periods after chunk 0, not one: it does not belong to the packet.  The DATA
    must come out once and whole, not be lost as a packet missing chunks 1-45."""
    c = CssConfig(symbol_dur=0.05, node_id=1, peer_id=2)
    tx = dataclasses.replace(c, node_id=2, peer_id=1)
    _, cm, _ = cl._imports()
    import css_decoder
    sps = int(FS * c.symbol_dur)
    eff = sps + int(round(sps * c.symbol_gap_frac))
    data = cl.encode_bytes(tx, b"abc", 3).astype(np.float64)
    nz = np.flatnonzero(np.abs(data) > 1e-4)
    data = data[nz[0]:nz[-1] + 1]
    n = 47
    big = cl.encode_bytes(tx, bytes((7 * i + 1) & 0xFF for i in range(8 * n - 2)), 4).astype(np.float64)
    s0, dirs = chirp_dirs(big, FS, c.f_min, c.f_max, c.symbol_dur, sps, eff)
    per = len(dirs) // n
    f0 = s0 + (n - 1) * per * eff
    stray = big[f0 - (eff - sps):f0 + per * eff].copy()
    i = (eff - sps) + (per - 88 + 44) * eff                  # a payload symbol of the last frame
    seg = stray[i:i + sps].copy()
    stray[i:i + sps] = 0.42 * seg - 0.58 * seg[::-1]
    x = np.concatenate([np.zeros(2 * FS), data, np.zeros(FS // 2), stray, np.zeros(6 * FS)]).astype(np.float32) * 0.5
    x += np.random.default_rng(0).standard_normal(len(x)).astype(np.float32) * 0.003
    out, lines = [], []
    rx = CssLongRx(c, cl._info(c), cl._info(c, short=True), node_id=1, hear_own=False, log=lines.append,
                   emit=out.append, emit_link=lambda *a: None, decoded_cls=Decoded, unpack=cm.unpack_packet,
                   decoder_mod=lambda: css_decoder, work=cl._work, dec={"mf_rescan_chase_hot": 0},
                   stop_event=threading.Event())
    for j in range(0, len(x), BLOCK):
        rx.feed(x[j:j + BLOCK], False)
    rx.stop(drain=True)
    assert any(l.startswith("css rx chunk 46 [main] via mf_live_flip") for l in lines), [l for l in lines if "css " in l]
    got = [(d.src, d.dst, d.seq, d.type_name, bytes(d.payload), d.ok) for d in out]
    assert got == [(2, 1, 3, "DATA", b"abc", True)], (got, [l for l in lines if "css rx" in l or "tier" in l])
