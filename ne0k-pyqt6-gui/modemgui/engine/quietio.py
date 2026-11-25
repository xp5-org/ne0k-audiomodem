# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Per-thread stdout capture for the chatty reference DSP modules.

``contextlib.redirect_stdout`` swaps ``sys.stdout`` for the whole process.  Used from engine threads it swallows
every other thread's prints while a DSP call runs (the window's ``mesh rx:`` delivery line among them), and two
overlapping redirects on different threads can restore each other's buffer and leave ``sys.stdout`` pointing at a
dead StringIO for good.  ``capture()`` diverts only the calling thread's writes; every other thread keeps printing
to the real stream.  Engine code silences DSP output with this, never with ``redirect_stdout``."""
from __future__ import annotations

import contextlib
import io
import sys
import threading

_tls = threading.local()
_install_lock = threading.Lock()


class _Router:
    """Stands in for sys.stdout: writes go to the calling thread's capture buffer if it has one, else to the stream
    that was sys.stdout when the router was installed."""

    def __init__(self, real) -> None:
        self._real = real

    def _target(self):
        sink = getattr(_tls, "sink", None)
        return sink if sink is not None else self._real

    def write(self, s: str) -> int:
        return self._target().write(s)

    def writelines(self, lines) -> None:
        self._target().writelines(lines)

    def flush(self) -> None:
        self._target().flush()

    def __getattr__(self, name):
        return getattr(self._real, name)


def _install() -> None:
    with _install_lock:
        if not isinstance(sys.stdout, _Router):
            sys.stdout = _Router(sys.stdout)


@contextlib.contextmanager
def capture(buf: io.StringIO | None = None):
    """Collect what this thread prints inside the block into ``buf`` (a fresh StringIO if none) and yield it."""
    _install()
    buf = io.StringIO() if buf is None else buf
    prev = getattr(_tls, "sink", None)
    _tls.sink = buf
    try:
        yield buf
    finally:
        _tls.sink = prev
