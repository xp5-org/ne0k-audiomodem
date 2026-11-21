# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""``gr:`` -- the modem's audio on the GNU Radio RF medium: the I/O types "GNURadio, local/remote".

Address::

    gr:HOST:PORT[/cf32|/sc16]     one node port of a running gr_rf_medium.py

The medium (prereqs/gnuradio/gr_rf_medium.py, the one the gnuradio-* group tests run) is a
simulated shared channel: one TCP I/Q socket per node, each node hears the sum of every OTHER
node's TX (mix-minus), times --gain, plus AWGN / impairments.  The wire and the clocking are
exactly the ``iq:`` connector's (iq_backend.py: one duplex socket, the medium is the sample clock,
TX lockstep with a 0.5 s primed lead) and this connector reuses that link unchanged.  What it adds
is the adaptation that lets the AUDIO modems (CSS, OFDM, mesh, broadcast) ride on it: TX audio goes
out as I with Q = 0, RX takes the real part.  The medium must then run at the session's audio rate
(48 kHz), not the 200 kS/s the complex OFDM tests use.

Remote: someone runs the medium on a GNU Radio host (``gr_rf_medium.py --bind 0.0.0.0
--samp-rate 48000 --nodes N``); each GUI dials ``gr:HOST:BASE+node``.

Local: :class:`LocalMedium` starts gr_rf_medium.py on this machine (127.0.0.1) the first time a
``gr:`` address on it is opened through :func:`ensure_local_medium`, and reuses one already running
there (its ``medium_ready.json`` and pid, NOT a probe connection: the medium gives a node port to
the newest client, so probing would knock a connected GUI off the air).  Several GUIs on one
machine are then nodes 0, 1, ... of the same medium.  The GUI that started it stops it on exit.

The complex OFDM modem (engine/ofdm_cx.py, IqLink) stays on ``iq:`` with an I/Q session; this is
the audio modems' way onto the same medium, not a replacement for it.

Environment: ``MODEMGUI_GR_MEDIUM`` = path of gr_rf_medium.py, ``MODEMGUI_GR_PYTHON`` = the Python
that has GNU Radio (default: /usr/bin/python3 if it imports gnuradio, else this interpreter).
"""
from __future__ import annotations

import atexit
import dataclasses
import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable

import numpy as np

from .base import SINK, SOURCE, AudioError, Connector, DeviceInfo, Sink, Source, StreamSpec
from .iq_backend import IqConnector, parse_dev

MEDIUM_ENV = "MODEMGUI_GR_MEDIUM"
PYTHON_ENV = "MODEMGUI_GR_PYTHON"
DEVICES_ENV = "MODEMGUI_GR_DEVICES"     # comma list of HOST:PORT[/FMT] to offer in pickers
DEFAULT_BASE_PORT = 5601
READY_TIMEOUT_S = 20.0                  # GNU Radio import + flowgraph start on a cold host


# -- the audio <-> I/Q adaptation ------------------------------------------------------------

class _Adapted:
    """Exposes the wrapped iq: end's error / finished, which its link thread sets."""
    inner = None

    @property
    def error(self):
        return self.inner.error if self.inner is not None else None

    @error.setter
    def error(self, v):
        if self.inner is not None:
            self.inner.error = v

    @property
    def finished(self):
        return bool(getattr(self.inner, "finished", False))

    @finished.setter
    def finished(self, v):
        if self.inner is not None:
            self.inner.finished = v


class GrSource(_Adapted, Source):
    def __init__(self, inner: Source, spec: StreamSpec) -> None:
        self.inner, self.spec = inner, spec

    def start(self, on_block: Callable[[np.ndarray], None]) -> None:
        self.inner.start(lambda x: on_block(np.ascontiguousarray(x.real, np.float32)))

    def stop(self) -> None:
        self.inner.stop()


class GrSink(_Adapted, Sink):
    def __init__(self, inner: Sink, spec: StreamSpec) -> None:
        self.inner, self.spec = inner, spec

    def start(self, pull: Callable[[int], np.ndarray]) -> None:
        self.inner.start(lambda n: np.asarray(pull(n), np.float32).astype(np.complex64))

    def stop(self) -> None:
        self.inner.stop()


class GrConnector(Connector):
    name = "gr"
    description = "Audio on the GNU Radio RF medium (gr_rf_medium.py node socket, I = audio, Q = 0)"

    def __init__(self) -> None:
        self._iq = IqConnector()            # one link per address: source and sink share its socket

    def list_devices(self) -> list[DeviceInfo]:
        devs = [d.strip() for d in os.environ.get(DEVICES_ENV, "").split(",") if d.strip()]
        return [DeviceInfo(self.name, d, f"GNU Radio medium {d}", k, rate_hint=48000)
                for d in devs for k in (SOURCE, SINK)]

    def _iq_spec(self, dev_id: str, spec: StreamSpec) -> StreamSpec:
        if spec.iq:
            raise AudioError("gr: carries audio; an I/Q session goes on the iq: connector")
        parse_dev(dev_id)
        return dataclasses.replace(spec, iq=True)

    def open_source(self, dev_id: str, spec: StreamSpec) -> Source:
        return GrSource(self._iq.open_source(dev_id, self._iq_spec(dev_id, spec)), spec)

    def open_sink(self, dev_id: str, spec: StreamSpec) -> Sink:
        return GrSink(self._iq.open_sink(dev_id, self._iq_spec(dev_id, spec)), spec)


CONNECTORS = [GrConnector]


# -- local medium ------------------------------------------------------------------------------

def medium_script() -> Path | None:
    env = os.environ.get(MEDIUM_ENV)
    cands = [Path(env)] if env else []
    # source tree: ne0k-pyqt6-gui/modemgui/audio -> css_ofdm_audiomodem/prereqs/gnuradio
    here = Path(__file__).resolve()
    cands += [here.parents[5] / "prereqs" / "gnuradio" / "gr_rf_medium.py" if len(here.parents) > 5 else None,
              here.parent / "gnuradio" / "gr_rf_medium.py"]       # a package that bundles it
    return next((p for p in cands if p is not None and p.is_file()), None)


_PY_CACHE: dict[str, bool] = {}


def _has_gnuradio(py: str) -> bool:
    if py not in _PY_CACHE:
        try:
            r = subprocess.run([py, "-c", "import gnuradio.gr"], capture_output=True, timeout=30)
            _PY_CACHE[py] = r.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            _PY_CACHE[py] = False
    return _PY_CACHE[py]


def gr_python() -> str | None:
    env = os.environ.get(PYTHON_ENV)
    if env:
        return env if _has_gnuradio(env) else None
    for py in ("/usr/bin/python3", sys.executable):
        if os.path.exists(py) and _has_gnuradio(py):
            return py
    return None


def local_available() -> tuple[bool, str]:
    """Can this machine run the GNU Radio medium itself?"""
    if medium_script() is None:
        return False, f"gr_rf_medium.py not found (set {MEDIUM_ENV})"
    if gr_python() is None:
        return False, f"no Python with GNU Radio (apt install gnuradio, or set {PYTHON_ENV})"
    return True, ""


def _state_dir(base_port: int) -> Path:
    root = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return root / "modemgui" / f"gr_medium_{base_port}"


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except (OSError, ValueError):
        return False


def _port_listening(port: int) -> bool:
    """Is something bound on 127.0.0.1:port?  bind() test, so a running medium never sees a client."""
    s = socket.socket()
    try:
        s.bind(("127.0.0.1", port))
        return False
    except OSError:
        return True
    finally:
        s.close()


class LocalMedium:
    """gr_rf_medium.py on 127.0.0.1, started on demand and shared by the GUIs on this machine."""

    def __init__(self, nodes: int = 2, base_port: int = DEFAULT_BASE_PORT, rate: int = 48000,
                 fmt: str = "cf32", gain: float = 1.0, noise_amp: float = 0.0, impair: str = "") -> None:
        self.nodes, self.base_port, self.rate, self.fmt = int(nodes), int(base_port), int(rate), fmt
        self.gain, self.noise_amp, self.impair = float(gain), float(noise_amp), impair
        self.out = _state_dir(self.base_port)
        self.proc: subprocess.Popen | None = None

    def address(self, node: int) -> str:
        if not 0 <= node < self.nodes:
            raise AudioError(f"GNU Radio medium: node {node} outside 0..{self.nodes - 1}")
        a = f"gr:127.0.0.1:{self.base_port + node}"
        return a + ("/sc16" if self.fmt == "sc16" else "")

    def running(self) -> dict | None:
        """The ready record of a live medium on this base port, or None."""
        try:
            rec = json.loads((self.out / "medium_ready.json").read_text())
        except (OSError, ValueError):
            return None
        return rec if _alive(int(rec.get("pid", 0))) else None

    def ensure(self) -> str:
        """Start the medium unless one already runs here; '' or why it cannot."""
        rec = self.running()
        if rec is not None:
            if int(rec.get("samp_rate", 0)) != self.rate or rec.get("format") != self.fmt:
                return (f"a GNU Radio medium already runs on port {self.base_port} at "
                        f"{rec.get('samp_rate')} S/s {rec.get('format')}, not {self.rate} {self.fmt}")
            if len(rec.get("ports", [])) < self.nodes:
                return f"the medium on port {self.base_port} has {len(rec['ports'])} nodes, need {self.nodes}"
            return ""
        ok, why = local_available()
        if not ok:
            return why
        busy = [p for p in range(self.base_port, self.base_port + self.nodes) if _port_listening(p)]
        if busy:
            return f"port(s) {busy} already in use by something that is not a modemgui medium"
        self.out.mkdir(parents=True, exist_ok=True)
        try:
            (self.out / "medium_ready.json").unlink()
        except FileNotFoundError:
            pass
        cmd = [gr_python(), str(medium_script()), "--nodes", str(self.nodes), "--bind", "127.0.0.1",
               "--base-port", str(self.base_port), "--samp-rate", str(self.rate), "--format", self.fmt,
               "--gain", f"{self.gain:g}", "--noise-amp", f"{self.noise_amp:g}", "--out", str(self.out)]
        if self.impair:
            cmd += ["--impair", self.impair]
        log = open(self.out / "gui_launch.log", "w")
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        log.close()
        atexit.register(self.stop)
        end = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < end:
            if self.running() is not None:
                return ""
            if self.proc.poll() is not None:
                tail = (self.out / "gui_launch.log").read_text(errors="replace").strip().splitlines()[-3:]
                self.proc = None
                return "GNU Radio medium exited: " + (" | ".join(tail) or "no output")
            time.sleep(0.1)
        self.stop()
        return f"GNU Radio medium not ready after {READY_TIMEOUT_S:g} s (log {self.out / 'gui_launch.log'})"

    def stop(self) -> None:
        """Stop the medium if THIS object started it (others' media are left alone)."""
        p, self.proc = self.proc, None
        if p is None or p.poll() is not None:
            return
        p.terminate()                            # SIGTERM: gr_rf_medium stops its flowgraph cleanly
        try:
            p.wait(5.0)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait(2.0)


_LOCAL: dict[int, LocalMedium] = {}
_LOCAL_LOCK = threading.Lock()


def ensure_local_medium(nodes: int, base_port: int, rate: int, fmt: str = "cf32",
                        gain: float = 1.0, noise_amp: float = 0.0) -> LocalMedium:
    """The process-wide LocalMedium for ``base_port``, running; AudioError with the reason if not."""
    with _LOCAL_LOCK:
        m = _LOCAL.get(base_port)
        if m is None or (m.nodes, m.rate, m.fmt) != (int(nodes), int(rate), fmt):
            if m is not None:
                m.stop()
            m = _LOCAL[base_port] = LocalMedium(nodes, base_port, rate, fmt, gain, noise_amp)
        why = m.ensure()
    if why:
        raise AudioError(why)
    return m
