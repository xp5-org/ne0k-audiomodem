# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""``pluto:`` -- an ADALM-PlutoSDR or other AD936x board over libiio, as an I/Q device.

Address::

    pluto:URI,f=FREQ[,key=value...]
    pluto:ip:192.168.2.1,f=915M,region=us-15.249,atten=40
    pluto:usb:1.2.5,f=869.525M,region=eu-srd,atten=20,ant=2
    pluto:auto,f=2440M,region=lab-coax

URI is ``auto`` -- the first PlutoSDR a libiio scan finds -- or any libiio URI: ``ip:HOST``, ``usb:B.D.I``,
``local:``.  Keys, sizes take k / M / G:

    f       TX LO, the channel centre; required, so nothing transmits on a default
    rxf     RX LO; default f.  rxf != f is FDD as the Pluto pair model runs it
    hw      AD936x sample rate; default the smallest integer multiple of the session rate >= 2.1 MS/s
    bw      RF analog bandwidth; default hw
    occ     occupied channel width the TX rules check; default the session rate
    atten   TX attenuation, dB, 0..89.75; default 40
    gain    RX gain, dB, or agc; default 40
    pout    dBm out of the board at atten 0 and full scale; default 7, the Pluto spec, measure yours
    ant     antenna gain, dBi; default 3
    loss    cable / attenuator loss between board and antenna, dB; default 0
    fs_dbm  antenna power that reads 0 dBFS at this manual RX gain; unset = no channel sense, no LBT
    region  TX rules ruleset id from txrules/ism_rules.json; overrides the session setting
    access  force one access alternative of the ruleset by mode name
    unkey   seconds of TX silence before the TX LO powers down; default 0.02

Rate.  The session runs at its own rate -- the complex OFDM profile is 200 kS/s -- and the AD936x needs 2.083 MS/s
or more without a FIR filter loaded.  The connector runs the board at an integer multiple k of the session rate and
interpolates TX / decimates RX by k with a windowed-sinc polyphase FIR, state carried across blocks.  hw below
2.083 MS/s is accepted only if the board reads the rate back, which it does when a FIR is loaded.

Keying.  Zeros on the DAC still radiate LO leakage.  The TX LO stays powered down until the pipe hands over a
non-silent block and powers down again after ``unkey`` of silence, so between bursts nothing is on air and the
TX gate's on-air record matches the antenna.  While unkeyed, TX pulls are paced by the wall clock.

Levels.  I/Q 1.0 = DAC full scale, 2047 << 4 in the board's int16.  RX full scale = 2048, the 12-bit ADC.

TX rules.  The sink carries ``tx_gate_hint`` -- centre, occupied width, worst-case EIRP = pout - atten + ant -
loss, channel sense calibration, region -- and the session builds engine/txrules.py's TxGate from it.  This module
enforces nothing itself and imports nothing from the engine.

Only for an I/Q session; an audio session needs the SSB / FM front end, which this connector does not have.
``MODEMGUI_LIBIIO`` names the libiio shared library when the system search misses it.
"""
from __future__ import annotations

import ctypes
import ctypes.util
import math
import os
import sys
import threading
import time
from typing import Callable

import numpy as np

from . import rfhint
from .base import SINK, SOURCE, AudioError, Connector, DeviceInfo, Sink, Source, StreamSpec

LIB_ENV = "MODEMGUI_LIBIIO"
URI_ENV = "MODEMGUI_PLUTO_URI"          # offered in pickers when a scan finds nothing
MIN_HW_RATE = 2.1e6                     # above the 2.083 MS/s AD936x floor without a FIR
MAX_HW_RATE = 61.44e6
HW_BLOCK_S = 0.010                      # per libiio buffer, both ways
TX_FS = 2047 * 16                       # int16 full scale of the 12-bit DAC, MSB aligned
RX_FS = 2048.0                          # 12-bit ADC, LSB aligned
DEF = dict(atten=40.0, gain="40", pout=7.0, ant=3.0, loss=0.0, unkey=0.02)
PHY, RXDEV, TXDEV = "ad9361-phy", "cf-ad9361-lpc", "cf-ad9361-dds-core-lpc"
_SUFFIX = {"k": 1e3, "K": 1e3, "m": 1e6, "M": 1e6, "g": 1e9, "G": 1e9}


def parse_num(text: str, what: str) -> float:
    t = str(text).strip()
    mult = _SUFFIX.get(t[-1:], 1.0)
    if mult != 1.0:
        t = t[:-1]
    try:
        return float(t) * mult
    except ValueError:
        raise AudioError(f"pluto: bad {what} {text!r}") from None


def parse_dev(dev_id: str) -> dict:
    """``URI,f=..[,key=value]`` -> dict of the address keys, numbers parsed, defaults filled."""
    parts = [p.strip() for p in dev_id.split(",") if p.strip()]
    if not parts or "=" in parts[0]:
        raise AudioError("pluto: want pluto:URI,f=FREQ[,key=value]; URI = auto | ip:HOST | usb:B.D.I")
    out: dict = dict(DEF, uri=parts[0])
    for p in parts[1:]:
        k, sep, v = p.partition("=")
        if not sep:
            raise AudioError(f"pluto:{dev_id}: option {p!r}, want key=value")
        if k in ("f", "rxf", "hw", "bw", "occ"):
            out[k] = parse_num(v, k)
        elif k in ("atten", "pout", "ant", "loss", "fs_dbm", "unkey"):
            out[k] = parse_num(v, k)
        elif k == "gain":
            out[k] = v if v == "agc" else str(parse_num(v, "gain"))
        elif k in ("region", "access"):
            out[k] = v
        else:
            raise AudioError(f"pluto:{dev_id}: unknown option {k!r}")
    if "f" not in out:
        raise AudioError(f"pluto:{dev_id}: f=FREQ is required, the TX centre frequency")
    for k in ("f", "rxf"):
        if k in out and not 70e6 <= out[k] <= 6e9:
            raise AudioError(f"pluto:{dev_id}: {k}={out[k]:g} Hz outside the AD936x 70 MHz - 6 GHz")
    if not 0.0 <= out["atten"] <= 89.75:
        raise AudioError(f"pluto:{dev_id}: atten {out['atten']:g} dB outside 0..89.75")
    if "fs_dbm" in out and out["gain"] == "agc":
        raise AudioError(f"pluto:{dev_id}: fs_dbm is a calibration at one manual gain; set gain=DB, not agc")
    return out


def hw_rate(rate: int, want: float | None) -> tuple[int, int]:
    """(board rate, integer factor k) for a session ``rate``; ``want`` = the hw= option or None."""
    if want is None:
        k = max(1, math.ceil(MIN_HW_RATE / rate))
    else:
        k = int(round(want / rate))
        if k < 1 or abs(k * rate - want) > 0.5:
            raise AudioError(f"pluto: hw={want:g} is not an integer multiple of the session rate {rate}")
    if k * rate > MAX_HW_RATE:
        raise AudioError(f"pluto: {k * rate:g} S/s over the AD936x {MAX_HW_RATE:g}")
    return k * rate, k


# -- resampler ----------------------------------------------------------------

def lowpass(k: int, taps_per_phase: int = 36) -> np.ndarray:
    """Kaiser windowed-sinc for an integer rate change by k: passband 0.4, stopband 0.5 of the low rate."""
    n = taps_per_phase * k + 1
    t = np.arange(n) - (n - 1) / 2
    fc = 0.45 / k
    h = 2 * fc * np.sinc(2 * fc * t) * np.kaiser(n, 6.0)
    return (h / h.sum()).astype(np.float64)


class Interp:
    """Streaming polyphase interpolator by k; output length = k x input length."""

    def __init__(self, k: int) -> None:
        self.k = k
        if k == 1:
            return
        h = lowpass(k) * k
        lp = math.ceil(len(h) / k)
        h = np.concatenate([h, np.zeros(lp * k - len(h))])
        self.H = h.reshape(lp, k).T[:, ::-1].T.astype(np.complex64)   # (lp, k), newest input last
        self.state = np.zeros(lp - 1, np.complex64)

    def reset(self) -> None:
        if self.k > 1:
            self.state[:] = 0

    def __call__(self, x: np.ndarray) -> np.ndarray:
        if self.k == 1:
            return np.asarray(x, np.complex64)
        xs = np.concatenate([self.state, np.asarray(x, np.complex64)])
        w = np.lib.stride_tricks.sliding_window_view(xs, self.H.shape[0])
        y = (w @ self.H).reshape(-1)
        self.state = xs[len(xs) - len(self.state):].copy()
        return y.astype(np.complex64)


class Decim:
    """Streaming decimator by k: low-pass, then every k-th sample, phase kept across calls."""

    def __init__(self, k: int) -> None:
        self.k = k
        if k == 1:
            return
        self.h = lowpass(k)[::-1].astype(np.complex64)
        self.buf = np.zeros(len(self.h) - 1, np.complex64)
        self.next = len(self.h) - 1                 # index in buf of the next output's newest input

    def __call__(self, x: np.ndarray) -> np.ndarray:
        if self.k == 1:
            return np.asarray(x, np.complex64)
        L = len(self.h)
        buf = np.concatenate([self.buf, np.asarray(x, np.complex64)])
        if self.next >= len(buf):
            self.buf = buf
            return np.zeros(0, np.complex64)
        w = np.lib.stride_tricks.sliding_window_view(buf, L)[self.next - L + 1::self.k]
        y = w @ self.h
        last = self.next + (len(y) - 1) * self.k
        nxt = last + self.k
        keep = nxt - L + 1
        self.buf = buf[keep:].copy()
        self.next = nxt - keep
        return y.astype(np.complex64)


# -- libiio ---------------------------------------------------------------------

class IioDriver:
    """What the connector needs from libiio; _CtypesIio is the real one, tests pass a fake."""

    def version(self) -> tuple[int, int]: raise NotImplementedError
    def scan(self) -> list[tuple[str, str]]: raise NotImplementedError
    def open(self, uri: str): raise NotImplementedError
    def close(self, ctx) -> None: raise NotImplementedError
    def has_device(self, ctx, dev: str) -> bool: raise NotImplementedError
    def write_attr(self, ctx, dev: str, chan: str, output: bool, attr: str, value: str) -> None: raise NotImplementedError
    def read_attr(self, ctx, dev: str, chan: str, output: bool, attr: str) -> str: raise NotImplementedError
    def enable(self, ctx, dev: str, chan: str, output: bool) -> None: raise NotImplementedError
    def create_buffer(self, ctx, dev: str, nsamples: int): raise NotImplementedError
    def refill(self, buf) -> bytes: raise NotImplementedError
    def push(self, buf, data: bytes) -> None: raise NotImplementedError
    def cancel(self, buf) -> None: raise NotImplementedError
    def destroy_buffer(self, buf) -> None: raise NotImplementedError


def _err(rc: int) -> str:
    return os.strerror(-rc) if rc < 0 else f"rc {rc}"


class _CtypesIio(IioDriver):
    """libiio 0.x C API through ctypes: no Python binding needed, only the shared library."""

    def __init__(self, path: str) -> None:
        lib = ctypes.CDLL(path, use_errno=True)
        if not hasattr(lib, "iio_create_context_from_uri"):
            raise AudioError(f"{path} is libiio 1.x; this connector speaks the libiio 0.x API (0.21 - 0.26)")
        P, C, I, Z = ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_size_t
        sig = {
            "iio_create_context_from_uri": (P, [C]),
            "iio_context_destroy": (None, [P]),
            "iio_context_set_timeout": (I, [P, ctypes.c_uint]),
            "iio_context_find_device": (P, [P, C]),
            "iio_device_find_channel": (P, [P, C, ctypes.c_bool]),
            "iio_channel_attr_write": (ctypes.c_ssize_t, [P, C, C]),
            "iio_channel_attr_read": (ctypes.c_ssize_t, [P, C, ctypes.c_char_p, Z]),
            "iio_channel_enable": (None, [P]),
            "iio_device_create_buffer": (P, [P, Z, ctypes.c_bool]),
            "iio_buffer_destroy": (None, [P]),
            "iio_buffer_cancel": (None, [P]),
            "iio_buffer_refill": (ctypes.c_ssize_t, [P]),
            "iio_buffer_push": (ctypes.c_ssize_t, [P]),
            "iio_buffer_start": (P, [P]),
            "iio_buffer_end": (P, [P]),
            "iio_create_scan_context": (P, [C, ctypes.c_uint]),
            "iio_scan_context_destroy": (None, [P]),
            "iio_scan_context_get_info_list": (ctypes.c_ssize_t, [P, ctypes.POINTER(ctypes.POINTER(P))]),
            "iio_context_info_list_free": (None, [ctypes.POINTER(P)]),
            "iio_context_info_get_uri": (C, [P]),
            "iio_context_info_get_description": (C, [P]),
            "iio_library_get_version": (None, [ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint),
                                               ctypes.c_char_p]),
        }
        for name, (res, args) in sig.items():
            fn = getattr(lib, name)
            fn.restype, fn.argtypes = res, args
        self.lib = lib

    def version(self) -> tuple[int, int]:
        ma, mi, tag = ctypes.c_uint(), ctypes.c_uint(), ctypes.create_string_buffer(8)
        self.lib.iio_library_get_version(ctypes.byref(ma), ctypes.byref(mi), tag)
        return ma.value, mi.value

    def scan(self) -> list[tuple[str, str]]:
        sc = self.lib.iio_create_scan_context(None, 0)
        if not sc:
            return []
        lst = ctypes.POINTER(ctypes.c_void_p)()
        try:
            n = self.lib.iio_scan_context_get_info_list(sc, ctypes.byref(lst))
            out = []
            for i in range(max(0, n)):
                info = lst[i]
                out.append(((self.lib.iio_context_info_get_uri(info) or b"").decode(),
                            (self.lib.iio_context_info_get_description(info) or b"").decode()))
            if n > 0:
                self.lib.iio_context_info_list_free(lst)
            return out
        finally:
            self.lib.iio_scan_context_destroy(sc)

    def open(self, uri: str):
        ctx = self.lib.iio_create_context_from_uri(uri.encode())
        if not ctx:
            raise AudioError(f"pluto: no device at {uri}: {os.strerror(ctypes.get_errno()) or 'not found'}")
        self.lib.iio_context_set_timeout(ctx, 5000)
        return ctx

    def close(self, ctx) -> None:
        self.lib.iio_context_destroy(ctx)

    def _dev(self, ctx, dev: str):
        d = self.lib.iio_context_find_device(ctx, dev.encode())
        if not d:
            raise AudioError(f"pluto: no IIO device {dev!r}: not an AD936x board")
        return d

    def _chan(self, ctx, dev: str, chan: str, output: bool):
        c = self.lib.iio_device_find_channel(self._dev(ctx, dev), chan.encode(), output)
        if not c:
            raise AudioError(f"pluto: {dev} has no {'output' if output else 'input'} channel {chan!r}")
        return c

    def has_device(self, ctx, dev: str) -> bool:
        return bool(self.lib.iio_context_find_device(ctx, dev.encode()))

    def write_attr(self, ctx, dev, chan, output, attr, value) -> None:
        rc = self.lib.iio_channel_attr_write(self._chan(ctx, dev, chan, output), attr.encode(), str(value).encode())
        if rc < 0:
            raise AudioError(f"pluto: {dev}/{chan}/{attr} = {value}: {_err(rc)}")

    def read_attr(self, ctx, dev, chan, output, attr) -> str:
        b = ctypes.create_string_buffer(256)
        rc = self.lib.iio_channel_attr_read(self._chan(ctx, dev, chan, output), attr.encode(), b, 256)
        if rc < 0:
            raise AudioError(f"pluto: read {dev}/{chan}/{attr}: {_err(rc)}")
        return b.value.decode().strip()

    def enable(self, ctx, dev, chan, output) -> None:
        self.lib.iio_channel_enable(self._chan(ctx, dev, chan, output))

    def create_buffer(self, ctx, dev, nsamples):
        b = self.lib.iio_device_create_buffer(self._dev(ctx, dev), nsamples, False)
        if not b:
            raise AudioError(f"pluto: cannot create a {nsamples}-sample buffer on {dev}")
        return b

    def refill(self, buf) -> bytes:
        rc = self.lib.iio_buffer_refill(buf)
        if rc < 0:
            raise AudioError(f"pluto: RX refill: {_err(rc)}")
        s, e = self.lib.iio_buffer_start(buf), self.lib.iio_buffer_end(buf)
        return ctypes.string_at(s, e - s)

    def push(self, buf, data: bytes) -> None:
        s, e = self.lib.iio_buffer_start(buf), self.lib.iio_buffer_end(buf)
        ctypes.memmove(s, data, min(len(data), e - s))
        rc = self.lib.iio_buffer_push(buf)
        if rc < 0:
            raise AudioError(f"pluto: TX push: {_err(rc)}")

    def cancel(self, buf) -> None:
        self.lib.iio_buffer_cancel(buf)

    def destroy_buffer(self, buf) -> None:
        self.lib.iio_buffer_destroy(buf)


def _find_lib() -> str | None:
    p = os.environ.get(LIB_ENV)
    if p:
        return p
    cands = [ctypes.util.find_library("iio"), ctypes.util.find_library("libiio")]
    if sys.platform == "darwin":
        cands.append("/Library/Frameworks/iio.framework/iio")
    for c in cands:
        if c:
            return c
    return None


_driver: IioDriver | None = None
_driver_err = ""


def driver() -> tuple[IioDriver | None, str]:
    """The process-wide libiio driver, or (None, why not).  Loaded once."""
    global _driver, _driver_err
    if _driver is None and not _driver_err:
        path = _find_lib()
        if not path:
            _driver_err = ("libiio not found: install libiio 0.x -- apt install libiio0, brew install libiio, "
                           f"or the ADI Windows installer -- or set {LIB_ENV}")
        else:
            try:
                _driver = _CtypesIio(path)
            except (OSError, AttributeError, AudioError) as e:
                _driver_err = f"libiio at {path} unusable: {e}"
    return _driver, _driver_err


def set_driver(d: IioDriver | None, err: str = "") -> None:
    """Replace the libiio driver: tests pass a fake, None + err simulates a host without libiio."""
    global _driver, _driver_err
    _driver, _driver_err = d, err


# -- device -------------------------------------------------------------------------

def _iq_bytes(x: np.ndarray) -> bytes:
    v = np.empty(2 * len(x), np.float32)
    v[0::2], v[1::2] = x.real, x.imag
    return np.clip(np.round(v * TX_FS), -32768, 32767).astype("<i2").tobytes()


def _iq_from(buf: bytes) -> np.ndarray:
    v = np.frombuffer(buf, "<i2").astype(np.float32) * (1.0 / RX_FS)
    return (v[0::2] + 1j * v[1::2]).astype(np.complex64)


class _Board:
    """One opened board shared by the source and the sink of one address."""

    def __init__(self, owner: "PlutoConnector", dev_id: str, spec: StreamSpec) -> None:
        drv, why = driver()
        if drv is None:
            raise AudioError(f"pluto: {why}")
        self.drv, self.owner, self.dev_id, self.spec = drv, owner, dev_id, spec
        self.o = o = parse_dev(dev_id)
        self.hw, self.k = hw_rate(int(spec.rate), o.get("hw"))
        self.lock = threading.Lock()
        self.src: "PlutoSource | None" = None
        self.snk: "PlutoSink | None" = None
        self.users = 0
        self.keyed = False
        self.tx_keyed_s = 0.0                      # cumulative keyed time, for the on-air check
        uri = o["uri"]
        if uri == "auto":
            found = [u for u, d in drv.scan() if "pluto" in d.lower() or "ad936" in d.lower() or "adalm" in d.lower()]
            if not found:
                raise AudioError("pluto: auto: libiio scan found no PlutoSDR; give ip:HOST or usb:B.D.I")
            uri = found[0]
        self.uri = uri
        self.ctx = drv.open(uri)
        try:
            self._configure()
        except Exception:
            drv.close(self.ctx)
            raise

    def _configure(self) -> None:
        d, c, o = self.drv, self.ctx, self.o
        for dev in (PHY, RXDEV, TXDEV):
            if not d.has_device(c, dev):
                raise AudioError(f"pluto: {self.uri} has no {dev}: not an AD936x board")
        d.write_attr(c, PHY, "altvoltage1", True, "powerdown", "1")       # TX LO off until the first burst
        d.write_attr(c, PHY, "voltage0", False, "sampling_frequency", str(int(self.hw)))
        got = float(d.read_attr(c, PHY, "voltage0", False, "sampling_frequency"))
        if abs(got - self.hw) > 0.005 * self.hw:
            raise AudioError(f"pluto: board runs {got:g} S/s for {self.hw:g}; below 2.083 MS/s the AD936x needs a "
                             "FIR filter loaded -- leave hw= unset")
        bw = int(o.get("bw", self.hw))
        d.write_attr(c, PHY, "voltage0", False, "rf_bandwidth", str(bw))
        d.write_attr(c, PHY, "voltage0", True, "rf_bandwidth", str(bw))
        d.write_attr(c, PHY, "altvoltage0", True, "frequency", str(int(o.get("rxf", o["f"]))))
        d.write_attr(c, PHY, "altvoltage1", True, "frequency", str(int(o["f"])))
        d.write_attr(c, PHY, "voltage0", True, "hardwaregain", f"{-o['atten']:.2f}")
        if o["gain"] == "agc":
            d.write_attr(c, PHY, "voltage0", False, "gain_control_mode", "slow_attack")
        else:
            d.write_attr(c, PHY, "voltage0", False, "gain_control_mode", "manual")
            d.write_attr(c, PHY, "voltage0", False, "hardwaregain", o["gain"])

    @property
    def nblock(self) -> int:
        """Session samples per libiio buffer; the board buffer is k times that."""
        return max(256, int(HW_BLOCK_S * self.spec.rate))

    def key(self, on: bool) -> None:
        if on != self.keyed:
            self.drv.write_attr(self.ctx, PHY, "altvoltage1", True, "powerdown", "0" if on else "1")
            self.keyed = on

    def gate_hint(self) -> dict:
        o = self.o
        return rfhint.make_hint(o["f"], o.get("occ", float(self.spec.rate)),
                                o["pout"] - o["atten"] + o["ant"] - o["loss"], rx_fs_dbm=o.get("fs_dbm"),
                                region=o.get("region", ""), access=o.get("access", ""),
                                burst_tail_s=self.unkey_blocks() * self.nblock / self.spec.rate + HW_BLOCK_S)

    def tune(self, lo: str, hz: float) -> None:
        """Retune one LO, altvoltage0 RX or altvoltage1 TX: the TX gate's hop or agile channel."""
        self.drv.write_attr(self.ctx, PHY, lo, True, "frequency", str(int(hz)))

    def unkey_blocks(self) -> int:
        return max(1, math.ceil(self.o["unkey"] * self.spec.rate / self.nblock))

    def attach(self, end) -> None:
        with self.lock:
            if isinstance(end, PlutoSource):
                if self.src is not None:
                    raise AudioError(f"pluto:{self.dev_id}: source already open")
                self.src = end
            else:
                if self.snk is not None:
                    raise AudioError(f"pluto:{self.dev_id}: sink already open")
                self.snk = end
            self.users += 1

    def detach(self, end) -> None:
        with self.lock:
            if end is self.src:
                self.src = None
            elif end is self.snk:
                self.snk = None
            else:
                return
            self.users -= 1
            last = self.users == 0
        if last:
            try:
                self.key(False)
            except AudioError:
                pass
            self.drv.close(self.ctx)
            self.owner._forget(self.dev_id, self)


class PlutoSource(Source):
    def __init__(self, board: _Board, spec: StreamSpec) -> None:
        self.b, self.spec = board, spec
        self.error, self.finished = None, False
        self._stop = threading.Event()
        self._t: threading.Thread | None = None
        self._buf = None
        board.attach(self)

    def tune(self, hz: float) -> None:
        """The RX LO follows the TX gate's channel: the hop slot's, or the agile one."""
        self.b.tune("altvoltage0", hz)

    def start(self, on_block: Callable[[np.ndarray], None]) -> None:
        b = self.b
        for ch in ("voltage0", "voltage1"):
            b.drv.enable(b.ctx, RXDEV, ch, False)
        self._buf = b.drv.create_buffer(b.ctx, RXDEV, b.nblock * b.k)
        self._dec = Decim(b.k)
        self._on = on_block
        self._t = threading.Thread(target=self._run, daemon=True, name=f"pluto-rx:{b.uri}")
        self._t.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                raw = self.b.drv.refill(self._buf)
            except AudioError as e:
                if not self._stop.is_set():
                    self.error, self.finished = str(e), True
                return
            y = self._dec(_iq_from(raw))
            if len(y):
                try:
                    self._on(y)
                except Exception as e:
                    self.error = f"pluto: RX callback: {type(e).__name__}: {e}"

    def stop(self) -> None:
        self._stop.set()
        if self._buf is not None:
            self.b.drv.cancel(self._buf)
        if self._t is not None:
            self._t.join(2.0)
        if self._buf is not None:
            self.b.drv.destroy_buffer(self._buf)
            self._buf = None
        self.b.detach(self)


class PlutoSink(Sink):
    def __init__(self, board: _Board, spec: StreamSpec) -> None:
        self.b, self.spec = board, spec
        self.error = None
        self.tx_gate_hint = board.gate_hint()
        self.tx_guard_s = 0.02                     # RF: no acoustic flight, only buffer latency
        self.sleep: Callable[[float], None] = time.sleep
        self.clock: Callable[[], float] = time.monotonic
        self._stop = threading.Event()
        self._t: threading.Thread | None = None
        self._buf = None
        board.attach(self)

    def tune(self, hz: float) -> None:
        """Retune the TX LO before a burst on another channel; the pipe calls it from the gate's decision."""
        self.b.tune("altvoltage1", hz)

    def start(self, pull: Callable[[int], np.ndarray]) -> None:
        b = self.b
        for ch in ("voltage0", "voltage1"):
            b.drv.enable(b.ctx, TXDEV, ch, True)
        self._buf = b.drv.create_buffer(b.ctx, TXDEV, b.nblock * b.k)
        self._int = Interp(b.k)
        self._pull = pull
        self._t = threading.Thread(target=self._run, daemon=True, name=f"pluto-tx:{b.uri}")
        self._t.start()

    def step(self, deadline: float, quiet: int) -> tuple[float, int]:
        """One TX block: pull, key, push.  Returns the next unkeyed deadline and the run of silent blocks."""
        b = self.b
        n = b.nblock
        y = np.asarray(self._pull(n), np.complex64)
        loud = bool(np.any(y))
        quiet = 0 if loud else quiet + 1
        if not b.keyed and not loud:
            deadline += n / self.spec.rate              # paced by the clock: nothing goes to the board
            dt = deadline - self.clock()
            if dt > 0:
                self.sleep(dt)
            else:
                deadline = self.clock()
            return deadline, quiet
        if not b.keyed:
            self._int.reset()
            b.key(True)
        b.drv.push(self._buf, _iq_bytes(self._int(y)))
        b.tx_keyed_s += n / self.spec.rate
        if quiet >= b.unkey_blocks():
            b.key(False)
        return self.clock(), quiet

    def _run(self) -> None:
        deadline, quiet = self.clock(), 0
        while not self._stop.is_set():
            try:
                deadline, quiet = self.step(deadline, quiet)
            except AudioError as e:
                if not self._stop.is_set():
                    self.error = str(e)
                return
            except Exception as e:
                self.error = f"pluto: TX: {type(e).__name__}: {e}"
                return

    def stop(self) -> None:
        self._stop.set()
        if self._t is not None:
            self._t.join(2.0)
        try:
            self.b.key(False)
        except AudioError:
            pass
        if self._buf is not None:
            self.b.drv.destroy_buffer(self._buf)
            self._buf = None
        self.b.detach(self)


class PlutoConnector(Connector):
    name = "pluto"
    description = "ADALM-PlutoSDR / AD936x over libiio: complex baseband at a centre frequency"
    iq = True

    def __init__(self) -> None:
        self._boards: dict[str, _Board] = {}
        self._lock = threading.Lock()

    def available(self) -> tuple[bool, str]:
        d, why = driver()
        return (True, "") if d is not None else (False, why)

    def _board(self, dev_id: str, spec: StreamSpec) -> _Board:
        if not spec.iq:
            raise AudioError("pluto: needs an I/Q session; audio modems need the SSB / FM front end, not built")
        with self._lock:
            b = self._boards.get(dev_id)
            if b is None:
                b = self._boards[dev_id] = _Board(self, dev_id, spec)
            elif b.spec.rate != spec.rate:
                raise AudioError(f"pluto:{dev_id}: already open at another rate")
            return b

    def _forget(self, dev_id: str, b: _Board) -> None:
        with self._lock:
            if self._boards.get(dev_id) is b:
                del self._boards[dev_id]

    def list_devices(self) -> list[DeviceInfo]:
        d, _ = driver()
        uris = []
        if d is not None:
            try:
                uris = [(u, desc) for u, desc in d.scan() if "pluto" in desc.lower() or "ad936" in desc.lower()]
            except Exception:
                uris = []
        if not uris:
            uris = [(os.environ.get(URI_ENV, "ip:192.168.2.1"), "PlutoSDR, not found by scan")]
        out = []
        for i, (u, desc) in enumerate(uris):
            for kind in (SOURCE, SINK):
                out.append(DeviceInfo(self.name, f"{u},f=915M", f"{desc} {u}", kind, default=(i == 0),
                                      extra={"needs": "f= and region= on the address"}))
        return out

    def open_source(self, dev_id: str, spec: StreamSpec) -> Source:
        return PlutoSource(self._board(dev_id, spec), spec)

    def open_sink(self, dev_id: str, spec: StreamSpec) -> Sink:
        return PlutoSink(self._board(dev_id, spec), spec)


CONNECTORS = [PlutoConnector]
