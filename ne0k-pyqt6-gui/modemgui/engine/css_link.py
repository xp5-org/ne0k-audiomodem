# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""CSS text link: encode with the reference CSS modem, TX, and continuous RX.

The modem is the audiotestserver reference (css_encoder / css_decoder from tests/CSS).
``set_backend("c")`` (CssConfig.backend) switches its C cores on, process-wide:
libcssenc for the frame codec both ways (CSS_ENC_BACKEND), libcssmf for the
matched-filter decoder (CSS_MF_BACKEND) and librs255 (RS_BACKEND).

Receive is ALWAYS the continuous multi-tier matched-filter receiver (css_longrx), at
every symbol length: every RX sample is decoded, the decoder finds where transmissions
start and end, and the RMS level is carrier sense (and CW ident) only -- it never
decides what gets decoded.  ``decode_samples`` (one recorded burst, offline / CLI) is
the only other decode entry point.
"""
from __future__ import annotations

import collections
import contextlib
import dataclasses
import json
import os
import sys
import tempfile
import threading
import time
import wave
from pathlib import Path

import numpy as np

from . import cpustats, quietio
from .events import Decoded, LinkEvent
from .modemcfg import CssConfig
from . import cca
from .levelfloor import LevelFloor
from .ofdm_link import KEYUP_LEAD_S

BACKEND = "python"                 # what set_backend last selected
BACKENDS = ("python", "c")
_C_ENV = ("CSS_ENC_BACKEND", "CSS_MF_BACKEND", "RS_BACKEND")
last_codec: dict = {}              # {"enc": c|python, "path": mf|pll, "mf": c|numpy|None, "dec": c|python}
_TESTS = Path(os.environ.get("MODEMGUI_TESTS_DIR",
                             Path(__file__).resolve().parents[3] / "audiotestserver" / "tests"))
_work = Path(tempfile.mkdtemp(prefix="modemgui_css_"))


def _imports():
    for p in (_TESTS, _TESTS / "CSS"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    os.environ.setdefault("AUDIOTOOL_RUN_DIR", str(_work))   # testlib scratch
    import css_encoder, css_modem        # noqa: E401
    import testlib
    return css_encoder, css_modem, testlib


def set_backend(name: str) -> str:
    """Select the CSS DSP cores for this process.  "c" = libcssenc + libcssmf + librs255, and fails
    loudly when one is missing or built for another CPU instead of quietly grading numpy; "python" =
    numpy/reedsolo (RS_BACKEND is left alone: OFDM shares it).  Returns the description to log."""
    global BACKEND
    _imports()
    if name not in BACKENDS:
        raise ValueError(f"css backend {name!r} not in {BACKENDS}")
    if name == "python":
        os.environ.pop("CSS_ENC_BACKEND", None)
        os.environ.pop("CSS_MF_BACKEND", None)
        BACKEND = "python"
        return "python (numpy)"
    import cbackend
    libs = []
    for key in ("css_enc", "css_mf", "rs255"):
        rec = cbackend.BACKENDS[key].probe()
        if not rec["ok"]:
            raise RuntimeError(f"css backend c: {rec['reason']}")
        libs.append(Path(rec["path"]).name + (" (STALE)" if rec.get("stale") else ""))
    for var in _C_ENV:
        os.environ[var] = "c"
    BACKEND = "c"
    return "c (" + ", ".join(libs) + ")"


def _enc_cfg(c: CssConfig, raw: bytes, base: Path, short: bool = False) -> dict:
    """``short``: c is the header-only geometry; with css.short_crc its CRC carries the short mask."""
    import css_fec
    k = int(getattr(c, "crc_bytes", 4))
    return dict(crc_xor=css_fec.SHORT_CRC_XOR[k] if short and getattr(c, "short_crc", False) else 0,
                fs=c.fs, f_min=c.f_min, f_max=c.f_max, symbol_dur=c.symbol_dur,
                amplitude=c.amplitude, symbol_gap_frac=c.symbol_gap_frac,
                edge_taper_cycles=float(getattr(c, "edge_taper_cycles", 0.0)),
                chunk_size=c.chunk_size, diff_encode=c.diff_encode, rs_t=c.rs_t,
                crc_bytes=int(getattr(c, "crc_bytes", 4)),
                last_flag=bool(getattr(c, "last_flag", False)),
                conv_code=(None if c.conv_code in ('', 'none') else c.conv_code),
                interleave_rows=c.interleave_rows, message_bytes=bytes(raw),
                output=str(base) + ".wav", info_out=str(base) + "_i.json",
                result_out=str(base) + "_e.json")


ACK_HOLD_FRAMES = 3                # longest an ACK waits for the receiver's transmission to end, in frame periods
SHORT_CHUNK = 2                   # a header-only css_modem packet (ACK, BEACON) is 2 bytes


def short_cfg(c: CssConfig) -> CssConfig | None:
    """The frame geometry header-only packets go out in (``CssConfig.short_frames``): a 2-byte chunk,
    89 symbols instead of 137 at chunk_size 8 (73 vs 121 with the 2-byte CRC).  The receiver runs a
    second decoder on it.  With ``short_crc`` the short frame's CRC carries its own mask, css_fec.SHORT_CRC_XOR,
    and the main decoder never passes one.  Without it the main decoder reads a short frame too -- hdr|crc|00..
    with a zero CRC field, which the plain CRC passes -- so CssLongRx._unpad_short maps that back to the 2-byte
    header and both scanners hand up the same packet."""
    if not getattr(c, "short_frames", False) or c.chunk_size <= SHORT_CHUNK:
        return None
    return dataclasses.replace(c, chunk_size=SHORT_CHUNK)


def encode_packet(c: CssConfig, raw: bytes, tag: str = "tx", short: bool | None = None) -> np.ndarray:
    """``short``: None = the short geometry for a header-only packet when enabled, True/False = force."""
    enc, _, _ = _imports()
    sc = short_cfg(c)
    use_short = sc is not None and (short if short is not None else len(raw) <= SHORT_CHUNK)
    if use_short:
        c = sc
    with quietio.capture() as out, cpustats.stage("encode"):
        res = enc.encode(_enc_cfg(c, raw, _work / tag, short=use_short))
    if isinstance(res, dict) and res.get("status") == "error":
        raise ValueError(f"css encode failed: {res.get('error')}")
    last_codec["enc"] = "c" if "ENC_BACKEND=c" in out.getvalue() else "python"
    with wave.open(str(_work / tag) + ".wav", "rb") as w:
        return (np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
                .astype(np.float32) / 32768.0)


def encode_bytes(c: CssConfig, payload: bytes, seq: int = 0, dst: int | None = None) -> np.ndarray:
    _, cm, _ = _imports()
    raw = cm.pack_packet(c.node_id, c.peer_id if dst is None else dst, cm.TYPE_DATA, seq % 16,
                         payload)
    return encode_packet(c, raw)


def encode_ack(c: CssConfig, dst: int, seq: int) -> np.ndarray:
    """Header-only ACK to ``dst`` echoing the acknowledged DATA seq (as css_modem_node does)."""
    _, cm, _ = _imports()
    return encode_packet(c, cm.pack_packet(c.node_id, dst, cm.TYPE_ACK, seq % 16), "ack")


def encode_type(c: CssConfig, dst: int, mtype: int, seq: int, payload: bytes = b"",
                tag: str = "ctl") -> np.ndarray:
    """Any css_modem packet type (REQ, BEACON, ...) from this node to ``dst``."""
    _, cm, _ = _imports()
    return encode_packet(c, cm.pack_packet(c.node_id, dst, mtype, seq % 16, payload), tag)


def encode_text(c: CssConfig, text: str, seq: int = 0) -> np.ndarray:
    return encode_bytes(c, text.encode("utf-8"), seq)


def _info(c: CssConfig, max_frames: int = 256, short: bool = False) -> str:
    """Frame-geometry info.json the decoder needs, from a throwaway encode (``short``: the header-only
    frames' geometry, see short_cfg).  The decoder takes crc_xor from it too, so each scanner checks its own
    geometry's CRC."""
    _, cm, _ = _imports()
    tag = "dec_s" if short else "dec"
    encode_packet(c, cm.pack_packet(0, 0, 0, 0), tag, short=short)
    p = _work / f"{tag}_i.json"
    info = json.loads(p.read_text())
    info["frames"] = max_frames
    p.write_text(json.dumps(info))
    return str(p)


_decode_lock = threading.Lock()     # decoder swaps sys.modules; one at a time


@contextlib.contextmanager
def _no_signals():
    """css_decoder.decode() installs a SIGTERM handler, which only works on the
    main thread; our RX runs on a worker, so make that call a no-op there."""
    import signal
    if threading.current_thread() is threading.main_thread():
        yield
        return
    real = signal.signal
    signal.signal = lambda *a, **k: None
    try:
        yield
    finally:
        signal.signal = real


def decode_samples(c: CssConfig, pcm: np.ndarray) -> list[Decoded]:
    """Decode one captured burst.  Returns [] when nothing was recovered."""
    _, cm, tl = _imports()
    pad = np.zeros(c.fs, np.float32)
    cap = np.concatenate([pad, np.asarray(pcm, np.float32), pad])
    ov = {"mf_longsym": True, "mf_longsym_min_dur": 0.0} if c.decoder == "mf" else None
    with _decode_lock, _no_signals(), cpustats.stage("decode"):
        res = tl.decode_array(cap, c.fs, _info(c), ov)
        if not res.get("frames") and short_cfg(c) is not None:      # a header-only packet's short frame
            res = tl.decode_array(cap, c.fs, _info(c, short=True), ov)
    log = res.get("_log") or ""
    mf = "MF_SEGMENTS" in log or "MF_BACKEND=" in log
    last_codec.update(path="mf" if mf else "pll",
                      mf=("c" if "MF_BACKEND=c" in log else "numpy") if mf else None,
                      dec="c" if "DEC_BACKEND=c" in log else "python")
    frames = res.get("frames") or []
    if not frames:
        return []
    raw = b"".join(bytes.fromhex(f["bytes_hex"]) for f in frames)
    try:
        pk = cm.unpack_packet(raw)
    except cm.ModemError:
        return []
    errs = int(res.get("frames_errored") or 0)
    snr = float(np.mean([f.get("snr_db", 0.0) for f in frames]))
    text = pk["payload"].rstrip(b"\x00").decode("utf-8", "replace")
    diag = res.get("diagnostics") or {}
    acq = None
    if diag.get("sync_at_symbol") is not None:        # symbols counted from the 1 s lead-in pad
        acq = max(0.0, diag["sync_at_symbol"] * c.symbol_dur * (1 + c.symbol_gap_frac) - 1.0)
    return [Decoded(text=text, src=pk["src"], dst=pk["dst"], seq=pk["seq"],
                    type_name=pk["type_name"], ok=(errs == 0), frames=len(frames),
                    frames_errored=errs, snr_db=snr,
                    rs_errors=sum(int(f.get("rs_errors") or 0) for f in frames),
                    payload=pk["payload"], acq_s=acq,
                    sync_score=float(diag.get("sync_score") or 0.0),
                    grid_sps=frames[0].get("grid_sps"))]


def _main_open(stream) -> bool:
    """The receiver's main-geometry scanner has a transmission open."""
    return any(sc.primary and sc.burst is not None for sc in getattr(stream, "scanners", ()))


class CssLink:
    """TX + continuous RX on a Session's pipe.  Every RX block goes to the multi-tier receiver
    (``stream``, css_longrx.CssLongRx); a 50 ms RMS level runs beside it as carrier sense and to
    hand level bursts to the CW ident detector.  The level never starts, ends or skips a decode."""

    def __init__(self, session, cfg: CssConfig | None = None, log=lambda m: None) -> None:
        self.session, self.cfg, self.log = session, cfg or CssConfig(), log
        self._seq = 0
        self.last_seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_busy = -1e9
        self._in_burst = False          # the LEVEL carrier sense is open (not a decode gate)
        self.level_floor: LevelFloor | None = None   # level carrier sense threshold (set by _rx)
        self.on_level = None            # f(rms) per 50 ms block: feeds the ambient estimate
        self.backend = ""                # set_backend's description, once applied
        self._codec_logged: dict = {}
        self.stream = None               # the continuous receiver (css_longrx.CssLongRx), from start()
        self._tx_onsets: collections.deque = collections.deque()
        self._pipe_hooked = None

    def _ensure_backend(self) -> None:
        if self.backend:
            return
        c = self.cfg
        self.backend = set_backend(c.backend)
        self.log(f"css dsp backend: {self.backend} symbol_dur={c.symbol_dur}s rx=continuous multi-tier MF")

    def _log_codec(self, keys) -> None:
        """Log what the reference modem reported it ran, on first use and whenever it changes."""
        now = {k: last_codec.get(k) for k in keys}
        if any(now[k] != self._codec_logged.get(k) for k in keys):
            self._codec_logged.update(now)
            self.log("css codec: " + " ".join(f"{k}={v}" for k, v in now.items()))

    def channel_busy(self, settle_s: float = 0.4) -> bool:
        """Carrier sense: the receiver is inside a transmission or its tracker hears chirps, or the level
        sense is open (or was within ``settle_s``)."""
        if self.stream is not None and self.stream.busy():
            return True
        return self._in_burst or time.monotonic() - self._last_busy < settle_s

    def cs_state(self) -> str:
        """Carrier sense, part by part, for INFO: which of them is holding the channel busy."""
        st = self.stream
        trk = None if st is None or st.trk is None else int(st.busy())
        return (f"busy={int(self.channel_busy())} trk={'-' if trk is None else trk} "
                f"in_burst={int(self._in_burst)} last_busy_age={time.monotonic() - self._last_busy:.1f}s "
                f"trk_changes={getattr(st, 'busy_changes', 0)}"
                + ("" if st is None else " " + st.state())
                + ("" if getattr(st, "clock", None) is None else
                   " clock={state} ppm={ppm} trk_ppm={trk}".format(
                       state=st.clock["state"],
                       ppm="-" if st.clock["ppm"] is None else f"{st.clock['ppm']:+.1f}",
                       trk="-" if st.clock["trk_ppm"] is None else f"{st.clock['trk_ppm']:+.0f}"))
                + ("" if self.level_floor is None else
                   f" lvl_thr={self.level_floor.threshold_db():.1f}dB floor="
                   f"{'-' if self.level_floor.floor_db is None else f'{self.level_floor.floor_db:.1f}'}dB"))

    def start(self) -> None:
        pipe = self.session.pipe
        if not pipe:
            raise RuntimeError("session not open")
        self._ensure_backend()
        self._start_rx(pipe)
        self._stop.clear()
        self._thread = threading.Thread(target=self._rx, args=(pipe.subscribe(1024),),
                                        name="css-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self.stream is not None and hasattr(self.stream, "stop"):
            self.stream.stop()
        if self._thread:
            self._thread.join(5.0)
            self._thread = None
        if self._pipe_hooked is not None:
            try:
                self._pipe_hooked.tx_onset_hooks.remove(self._on_tx_onset)
            except ValueError:
                pass
            self._pipe_hooked = None

    def _start_rx(self, pipe) -> None:
        """The receiver, at every symbol length and for every css.decoder value: the continuous multi-tier
        matched-filter decoder (one scanner per frame geometry) + the chirp tracker (css_longrx)."""
        from .css_longrx import CssLongRx
        _, cm, _ = _imports()
        import css_decoder
        sc = short_cfg(self.cfg)
        me = self.cfg.node_id
        self.stream = CssLongRx(
            self.cfg, _info(self.cfg), _info(self.cfg, short=True) if sc is not None else None,
            node_id=me, hear_own=self.cfg.hear_own, log=self.log, emit=self.session._emit,
            emit_link=lambda kind, peer, t0, t1, d: self.session._emit(LinkEvent(kind, me, peer, t0, t1, d)),
            decoded_cls=Decoded, unpack=cm.unpack_packet, decoder_mod=lambda: css_decoder, work=_work)
        pipe.tx_onset_hooks.append(self._on_tx_onset)
        self._pipe_hooked = pipe
        last_codec.update(path="mf_live", mf="c" if BACKEND == "c" else "numpy", dec="python")

    def _on_tx_onset(self, rx_index: int, samples) -> None:
        # sink thread: just queue it; the RX thread reads the chirp schedule off it
        self._tx_onsets.append((rx_index, samples))

    def _play(self, pcm: np.ndarray, peer: int, detail: str) -> float:
        self._log_codec(("enc",))
        air = len(pcm) / self.cfg.fs
        now = time.monotonic()
        self.session._emit(LinkEvent("tx", self.cfg.node_id, peer, now, now + air, detail))
        self.log(f"css tx to {peer}: {detail} airtime {air:.1f}s")
        self.session.play(pcm)
        return air

    def send(self, text: str) -> float:
        """Encode and queue ``text``; returns the airtime in seconds."""
        return self.send_bytes(text.encode("utf-8"))

    def send_bytes(self, payload: bytes, seq: int | None = None, dst: int | None = None) -> float:
        """Send raw bytes (the serial bridge frames its own length).  ``seq`` repeats an
        earlier sequence number for a retransmission; None takes the next one."""
        self._ensure_backend()
        if seq is None:
            seq, self._seq = self._seq, (self._seq + 1) % 16
        self.last_seq = seq
        return self._play(encode_bytes(self.cfg, payload, seq, dst),
                          self.cfg.peer_id if dst is None else dst, f"DATA seq={seq} {len(payload)}B")

    def send_ack(self, dst: int, seq: int) -> float:
        """An ACK skips carrier sense, but never keys while the receiver is inside a transmission: a packet can
        be handed up while its sender is still on the air (no length field marks the last chunk)."""
        self._ensure_backend()
        self._hold_while_receiving(f"ACK seq={seq}")
        return self._play(encode_ack(self.cfg, dst, seq), dst, f"ACK seq={seq}")

    def _hold_while_receiving(self, what: str) -> None:
        """Wait while the main-geometry scanner is inside a transmission, at most ACK_HOLD_FRAMES main frame periods:
        a channel held longer than that is not one packet's remainder.  Only the main scanner: the short scanner
        and the chirp tracker hold their ends a hang longer after every packet, and an ACK that waited on them
        would come seconds late every time."""
        st = self.stream
        if st is None or not _main_open(st):
            return
        cap = ACK_HOLD_FRAMES * st.frame_syms * st.sps_eff / st.fs
        t0 = time.monotonic()
        self.log(f"css {what} held: the receiver is inside a transmission")
        while _main_open(st) and not self._stop.is_set() and time.monotonic() - t0 < cap:
            time.sleep(0.05)
        held = time.monotonic() - t0
        self.log(f"css {what} " + (f"released after {held:.1f}s" if not _main_open(st)
                                   else f"sent anyway: the transmission is still open after {held:.1f}s"))

    def send_type(self, dst: int, mtype: int, seq: int, payload: bytes = b"",
                  detail: str = "") -> float:
        self._ensure_backend()
        return self._play(encode_type(self.cfg, dst, mtype, seq, payload), dst,
                          detail or f"type={mtype} seq={seq}")

    def ack_airtime(self) -> float:
        self._ensure_backend()
        return len(encode_ack(self.cfg, self.cfg.peer_id, 0)) / self.cfg.fs

    def _rx(self, tap) -> None:
        """Every block goes to the receiver first, whatever the level.  The level / signal sense beside it is
        carrier sense, and the level bursts it cuts go to the CW ident detector -- never to a CSS decode.

        Exception, opt-in: CssConfig.power_save (I/Q capture on battery).  Then only what the carrier sense opens,
        plus a pre-roll, reaches the receiver; the rest is passed to CssLongRx.skip() as samples it never got."""
        c = self.cfg
        win = int(0.05 * c.fs)
        self.level_floor = LevelFloor(0.05, c.carrier_db, float(getattr(c, "carrier_margin_db", 0.0)))
        buf: list[np.ndarray] = []
        quiet = 0
        # signal sense: "busy" is a chirp (or another of our signals) found by cca, not a level
        sense = cca.for_session(self.session)
        self.sense = sense
        late = 4 if sense is None else 4 + int(np.ceil(3.0 * c.symbol_dur * (1 + c.symbol_gap_frac) / 0.05))
        pre: collections.deque = collections.deque(maxlen=late)   # pre-roll: the sense opens late
        rem = np.zeros(0, np.float32)
        gate = bool(getattr(c, "power_save", False))
        gpre: collections.deque = collections.deque()           # power save: held-back pre-roll for the receiver
        gpre_n = max(late, int(np.ceil(2 * c.symbol_dur / 0.05)))
        if gate:
            self.log(f"css rx: power save on: decoding only above the carrier sense (pre-roll {gpre_n * 0.05:.2f}s)")
        while not self._stop.is_set():
            b = tap.get(timeout=0.2)
            st = self.stream
            if st is not None:
                while self._tx_onsets:
                    idx, pcm = self._tx_onsets.popleft()
                    try:
                        st.tx_onset(idx, pcm)
                    except Exception as e:
                        self.log(f"css rx: tx schedule failed: {e}")
            if b is None:
                continue
            if st is not None and not gate:
                st.feed(b.samples, b.tx_active)
            if b.tx_active and not c.hear_own:
                if st is not None and gate:
                    st.skip(len(b.samples))
                continue
            x = np.concatenate([rem, b.samples])
            n = len(x) // win * win
            rem = x[n:]
            for seg in x[:n].reshape(-1, win):
                lvl = float(np.sqrt(np.mean(seg * seg)))
                if sense is None:
                    busy = lvl > self.level_floor.update(lvl, bool(buf))
                else:
                    sense.push(seg)
                    busy = bool(sense.flags(sense.n - win, sense.n, win).any())
                if busy:
                    self._last_busy = time.monotonic()
                elif not buf and self.on_level:
                    self.on_level(lvl)
                if busy and not buf:
                    buf.extend(pre); pre.clear()
                self._in_burst = bool(busy or buf)
                if gate and st is not None:
                    if busy or buf:
                        while gpre:
                            st.feed(gpre.popleft(), False)
                        st.feed(seg, False)
                    else:
                        gpre.append(seg)
                        if len(gpre) > gpre_n:
                            st.skip(len(gpre.popleft()))
                if busy or buf:
                    buf.append(seg)
                    quiet = 0 if busy else quiet + win
                    if quiet >= c.hang_s * c.fs:
                        burst = np.concatenate(buf)
                        t1 = time.monotonic() - quiet / c.fs
                        t0 = t1 - (len(burst) - quiet) / c.fs
                        buf.clear(); quiet = 0
                        self._level_burst(burst, t0, t1)
                else:
                    pre.append(seg)

    def _level_burst(self, burst: np.ndarray, t0: float, t1: float) -> None:
        """A level burst ended: offer it to the CW ident detector.  CSS frames in it were (or were not)
        read by the receiver already; nothing here decodes CSS."""
        me = self.cfg.node_id
        # OFDM and CSS never intermix: this listener keeps running under ofdm_only (CssLink.start
        # is unconditional), so it hears every OFDM burst too -- the same keyup()-tone-dominance
        # problem as ofdm_link._is_ident applies here (see note_heard's tail_from).
        tail_from = int(KEYUP_LEAD_S * self.cfg.fs) if len(burst) / self.cfg.fs > KEYUP_LEAD_S else None
        self.session.ident.note_heard(burst, self.cfg.fs, lambda d: self.session._emit(
            LinkEvent("rx", me, -1, t0, t1, d)), tail_from=tail_from)
