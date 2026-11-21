# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""``sdiq:`` -- a stereo sound card as complex baseband (the COMPLEX modem's audio-device path).

The real-audio modems (CSS, OFDM) use ``sd:`` and see ONE channel.  The complex OFDM modem
(engine/ofdm_cx.py) needs I and Q, so here the two channels of a stereo device are the two
components.  Which channel is which is the address suffix::

    sdiq:3            L = I, R = Q   (default)
    sdiq:3/iq         the same, spelled out
    sdiq:3/qi         L = Q, R = I   (swapped: an interface or SDR audio output wired the other way)
    sdiq:name=USB Audio/qi

Swapping I and Q mirrors the spectrum, so a wrong choice shows as a mirrored (or never-locking)
signal; flip the suffix rather than the cable.  The device must be opened at a rate it supports
(the I/Q profile's ``fs``: 48000 / 96000 / 192000 on a sound card).  Mono devices are not offered.

Only for an I/Q session (``StreamSpec.iq``); the registry refuses it on an audio pipe.
"""
from __future__ import annotations

from typing import Callable

import numpy as np

from .base import SINK, SOURCE, AudioError, Connector, DeviceInfo, Sink, Source, StreamSpec, as_iq_c64
from . import sounddevice_backend as _sdb

MAPS = {"iq": "L=I R=Q", "qi": "L=Q R=I"}


def split_map(dev_id: str) -> tuple[str, str]:
    """``3/qi`` -> ("3", "qi").  Only a trailing ``/iq`` or ``/qi`` is a map (a device name may hold a slash)."""
    base, sep, tail = dev_id.rpartition("/")
    if sep and tail.lower() in MAPS:
        return base, tail.lower()
    return dev_id, "iq"


def to_complex(frames: np.ndarray, mapping: str) -> np.ndarray:
    """(n, 2) float32 sound-card frames -> complex64 per the map."""
    left, right = frames[:, 0], frames[:, 1]
    i, q = (left, right) if mapping == "iq" else (right, left)
    return (i + 1j * q).astype(np.complex64)


def to_frames(x: np.ndarray, mapping: str, nch: int) -> np.ndarray:
    """complex64 -> (n, nch) float32 frames per the map; channels past the second stay silent."""
    x = as_iq_c64(x)
    out = np.zeros((len(x), nch), np.float32)
    i, q = x.real, x.imag
    out[:, 0], out[:, 1] = (i, q) if mapping == "iq" else (q, i)
    return out


class SdIqSource(Source):
    def __init__(self, dev, mapping: str, spec: StreamSpec) -> None:
        self.spec, self._dev, self._map, self._st = spec, dev, mapping, None

    def start(self, on_block: Callable[[np.ndarray], None]) -> None:
        def cb(indata, frames, t, status):
            if status:
                self.error = str(status)
                self.overflows = getattr(self, "overflows", 0) + 1
            on_block(to_complex(indata, self._map))        # builds a new array: indata is PortAudio's, reused
        try:
            self._st = _sdb._sd.InputStream(device=self._dev, samplerate=self.spec.rate,
                                            blocksize=self.spec.block, channels=2, dtype="float32",
                                            callback=cb, latency="high")
            self._st.start()
        except Exception as e:
            raise AudioError(f"cannot open I/Q input (needs a stereo device): {e}") from e

    def stop(self) -> None:
        if self._st:
            self._st.abort()
            self._st.close()
            self._st = None


class SdIqSink(Sink):
    def __init__(self, dev, mapping: str, spec: StreamSpec) -> None:
        self.spec, self._dev, self._map, self._st = spec, dev, mapping, None

    def start(self, pull: Callable[[int], np.ndarray]) -> None:
        def cb(outdata, frames, t, status):
            if status:
                self.error = str(status)
            outdata[:] = to_frames(pull(frames), self._map, outdata.shape[1])
        try:
            self._st = _sdb._sd.OutputStream(device=self._dev, samplerate=self.spec.rate,
                                             blocksize=self.spec.block, channels=2, dtype="float32", callback=cb)
            self._st.start()
        except Exception as e:
            raise AudioError(f"cannot open I/Q output (needs a stereo device): {e}") from e

    def stop(self) -> None:
        if self._st:
            self._st.abort()
            self._st.close()
            self._st = None


class SdIqConnector(Connector):
    name = "sdiq"
    description = "Stereo sound card as complex baseband: L/R = I/Q or Q/I (PortAudio)"
    iq = True

    def available(self) -> tuple[bool, str]:
        return _sdb.SoundDeviceConnector().available()

    def list_devices(self) -> list[DeviceInfo]:
        """Every stereo-or-wider device, once per map, so the existing pickers choose the map."""
        out = []
        for d in _sdb.SoundDeviceConnector().list_devices():
            if int(d.extra.get("channels", 0)) < 2:
                continue
            for m, text in MAPS.items():
                out.append(DeviceInfo(self.name, d.dev_id if m == "iq" else f"{d.dev_id}/qi",
                                      f"{d.name}  (I/Q: {text})", d.kind, default=False,
                                      rate_hint=d.rate_hint, extra=dict(d.extra, iq_map=m)))
        return out

    def open_source(self, dev_id: str, spec: StreamSpec) -> Source:
        base, m = split_map(dev_id)
        return SdIqSource(_sdb._resolve(base, SOURCE), m, spec)

    def open_sink(self, dev_id: str, spec: StreamSpec) -> Sink:
        base, m = split_map(dev_id)
        return SdIqSink(_sdb._resolve(base, SINK), m, spec)


CONNECTORS = [SdIqConnector]
