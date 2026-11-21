# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""``rtlsdr:`` -- a local RTL-SDR dongle as an FM receiver: the I/O type "libsdr, local".

Address::

    rtlsdr:FREQ[,g=GAIN][,p=PPM][,d=DEVICE][,s=CAPTURE]
    rtlsdr:100M,g=8.7        100 MHz, tuner gain 8.7 dB (the closed-coax laptop link)

It runs the same receiver the RF laptop test proved (m6600 ``~/rtlfm_pulse.sh``)::

    rtl_fm -d D -f FREQ -M fm -s 240k -r RATE -E deemp -g GAIN -p PPM -

and reads its stdout (s16le mono at the session rate) straight into the modem, so no PulseAudio
null sink / pacat hop is needed any more.  ``-s 240k`` is not arbitrary: rtl_fm then captures at
1.2 MS/s (an integer 25 x 48 kHz and a rate the RTL-SDR streams cleanly); ``-s 250k`` captures at
1.25 MS/s and folds the audio around 10 kHz at -30 dBc (linesweep.py explains that alias).  Gain 0
means tuner AGC, which clips on a coax link: give a gain.

Receive only.  An RTL-SDR has no transmitter, so this connector has no sink: the TX side of a
libsdr session stays on the front page's output device (the FM transmitter's audio input, e.g. the
BT-Car), exactly as on the laptop link.

``MODEMGUI_RTL_FM`` names another rtl_fm binary (tests use a fake one that writes a tone).
"""
from __future__ import annotations

import os
import shutil
import subprocess
import threading
from typing import Callable

import numpy as np

from .base import SOURCE, AudioError, Connector, DeviceInfo, Sink, Source, StreamSpec

RTL_FM_ENV = "MODEMGUI_RTL_FM"
DEFAULT_CAPTURE = "240k"                  # rtl_fm -s: 1.2 MS/s hardware rate (see module doc)
DEFAULT_GAIN_DB = 8.7
DEFAULT_ADDRESS = "100M,g=8.7"
_SUFFIX = {"k": 1e3, "K": 1e3, "m": 1e6, "M": 1e6, "g": 1e9, "G": 1e9}


def rtl_fm_binary() -> str | None:
    want = os.environ.get(RTL_FM_ENV) or "rtl_fm"
    return shutil.which(want) or (want if os.path.isfile(want) and os.access(want, os.X_OK) else None)


def parse_hz(text: str) -> float:
    t = str(text).strip()
    mult = _SUFFIX.get(t[-1:], 1.0)
    if mult != 1.0:
        t = t[:-1]
    try:
        v = float(t) * mult
    except ValueError:
        raise AudioError(f"rtlsdr: bad frequency {text!r}") from None
    if not 1e6 <= v <= 2.2e9:                # R820T/E4000 tuning span, roughly
        raise AudioError(f"rtlsdr: frequency {v:g} Hz outside 1 MHz - 2.2 GHz")
    return v


def parse_dev(dev_id: str) -> dict:
    """``FREQ[,g=..][,p=..][,d=..][,s=..]`` -> {freq, gain, ppm, device, capture}."""
    parts = [p.strip() for p in dev_id.split(",") if p.strip()]
    if not parts:
        raise AudioError("rtlsdr: want rtlsdr:FREQ[,g=GAIN][,p=PPM][,d=DEVICE]")
    out = {"freq": parse_hz(parts[0]), "gain": DEFAULT_GAIN_DB, "ppm": 0, "device": 0,
           "capture": DEFAULT_CAPTURE}
    for p in parts[1:]:
        k, sep, v = p.partition("=")
        if not sep:
            raise AudioError(f"rtlsdr:{dev_id}: option {p!r}, want key=value")
        try:
            if k == "g":
                out["gain"] = float(v)
            elif k == "p":
                out["ppm"] = int(v)
            elif k == "d":
                out["device"] = int(v)
            elif k == "s":
                mult = _SUFFIX.get(v[-1:], 1.0)
                if not 0 < float(v[:-1] if mult != 1.0 else v) * mult <= 3.2e6:
                    raise ValueError(v)
                out["capture"] = v
            else:
                raise AudioError(f"rtlsdr:{dev_id}: unknown option {k!r} (g, p, d, s)")
        except ValueError:
            raise AudioError(f"rtlsdr:{dev_id}: bad value for {k}: {v!r}") from None
    return out


def address(freq_hz: float, gain_db: float = DEFAULT_GAIN_DB, ppm: int = 0, device: int = 0) -> str:
    """The ``rtlsdr:`` address for OutputConfig's SDR fields."""
    a = f"rtlsdr:{freq_hz / 1e6:.6g}M,g={gain_db:g}"
    if ppm:
        a += f",p={int(ppm)}"
    if device:
        a += f",d={int(device)}"
    return a


def command(dev_id: str, rate: int, binary: str = "rtl_fm") -> list[str]:
    o = parse_dev(dev_id)
    cmd = [binary, "-d", str(o["device"]), "-f", str(int(round(o["freq"]))), "-M", "fm",
           "-s", str(o["capture"]), "-r", str(int(rate)), "-E", "deemp"]
    if o["gain"]:                             # 0 = leave the tuner on AGC
        cmd += ["-g", f"{o['gain']:g}"]
    if o["ppm"]:
        cmd += ["-p", str(o["ppm"])]
    return cmd + ["-"]


class RtlFmSource(Source):
    """rtl_fm's stdout, s16le mono, pushed in spec.block blocks from a reader thread."""

    def __init__(self, dev_id: str, spec: StreamSpec, binary: str) -> None:
        self.dev_id, self.spec = dev_id, spec
        self.cmd = command(dev_id, spec.rate, binary)
        self.proc: subprocess.Popen | None = None
        self.thread: threading.Thread | None = None
        self.stop_ev = threading.Event()
        self.error = None
        self.finished = False
        self.samples = 0
        self._stderr: list[str] = []

    def start(self, on_block: Callable[[np.ndarray], None]) -> None:
        try:
            self.proc = subprocess.Popen(self.cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                         stderr=subprocess.PIPE, bufsize=0)
        except OSError as e:
            raise AudioError(f"rtlsdr:{self.dev_id}: cannot start {self.cmd[0]}: {e}") from None
        threading.Thread(target=self._drain_stderr, daemon=True, name="rtl_fm-stderr").start()
        self.thread = threading.Thread(target=self._run, args=(on_block,), daemon=True,
                                       name=f"rtlsdr:{self.dev_id}")
        self.thread.start()

    def _drain_stderr(self) -> None:
        p = self.proc
        for line in iter(p.stderr.readline, b""):
            self._stderr.append(line.decode("utf-8", "replace").rstrip())
            del self._stderr[:-20]

    def _run(self, on_block) -> None:
        need = 2 * max(1, int(self.spec.block))
        out = self.proc.stdout
        buf = bytearray()
        while not self.stop_ev.is_set():
            chunk = out.read(need - len(buf))
            if not chunk:
                if not self.stop_ev.is_set():
                    rc = self.proc.wait()
                    tail = " | ".join(self._stderr[-3:]) or "no output"
                    self.error = f"rtlsdr:{self.dev_id}: rtl_fm exited rc={rc}: {tail}"
                    self.finished = True
                return
            buf += chunk
            if len(buf) < need:
                continue
            x = np.frombuffer(bytes(buf), "<i2").astype(np.float32) * (1.0 / 32768.0)
            buf.clear()
            self.samples += len(x)
            try:
                on_block(x)
            except Exception as e:               # a consumer bug must not kill the reader
                self.error = f"rtlsdr:{self.dev_id}: RX callback: {type(e).__name__}: {e}"

    def stop(self) -> None:
        self.stop_ev.set()
        p, self.proc = self.proc, None
        if p is not None and p.poll() is None:
            p.terminate()
            try:
                p.wait(2.0)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait(2.0)
        t, self.thread = self.thread, None
        if t is not None and t is not threading.current_thread():
            t.join(2.0)


class RtlsdrConnector(Connector):
    name = "rtlsdr"
    description = "Local RTL-SDR dongle as an FM receiver (rtl_fm), receive only"

    def available(self) -> tuple[bool, str]:
        return (True, "") if rtl_fm_binary() else (False, "rtl_fm not installed (rtl-sdr package)")

    def list_devices(self) -> list[DeviceInfo]:
        return [DeviceInfo(self.name, DEFAULT_ADDRESS, "RTL-SDR FM 100 MHz", SOURCE, rate_hint=48000)]

    def open_source(self, dev_id: str, spec: StreamSpec) -> Source:
        if spec.iq:
            raise AudioError("rtlsdr: is an FM audio receiver; an I/Q session needs an iq: device")
        b = rtl_fm_binary()
        if b is None:
            raise AudioError("rtlsdr: rtl_fm not installed (rtl-sdr package)")
        parse_dev(dev_id)
        return RtlFmSource(dev_id, spec, b)

    def open_sink(self, dev_id: str, spec: StreamSpec) -> Sink:
        raise AudioError("rtlsdr: an RTL-SDR is receive only; transmit on an audio output "
                         "(the FM transmitter's input) instead")


CONNECTORS = [RtlsdrConnector]
