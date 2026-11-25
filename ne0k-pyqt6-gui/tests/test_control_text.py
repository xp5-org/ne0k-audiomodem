# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Control port TEXT: a send is never dropped silently.  It goes to the link at once, or is logged and kept until
a destination is known, or is refused with a logged reason and an ERR reply."""
import concurrent.futures
import os
import time

import pytest

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.control import ControlServer

from test_control import Client


def test_text_right_after_power_on_is_kept_until_a_neighbour_is_heard(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from modemgui.ui.control_host import GuiHost
    from modemgui.ui.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    w = MainWindow(Session(Registry()), QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))
    srv = ControlServer(GuiHost(w), 0); srv.start()
    pool = concurrent.futures.ThreadPoolExecutor(1)
    c = pool.submit(Client, srv.port).result(10)

    def ask(text: str, timeout: float = 30.0):
        fut = pool.submit(c.cmd, text)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            app.processEvents(); time.sleep(0.01)
        return fut.result(0)

    def spin(pred, timeout: float = 10.0) -> bool:
        end = time.monotonic() + timeout
        while not pred() and time.monotonic() < end:
            app.processEvents(); time.sleep(0.02)
        return pred()

    try:
        # no link: refused, with the reason in the log
        reply = ask("TEXT too early")[1]
        assert reply.startswith("ERR "), reply
        assert any("TEXT refused" in ln for ln in ask("LOG 50")[0])

        assert ask("SET general.topology mesh")[1].startswith("OK")
        assert ask("SET general.node_id 1")[1].startswith("OK")
        assert ask("SET css.decoder auto")[1].startswith("OK")
        assert ask("AUDIO OPEN loop:txt loop:txt")[1].startswith("OK")
        assert ask("POWER ON")[1].startswith("OK") and w.link is not None
        link = w.link
        assert link.best_neighbor() is None               # seconds after power-on: nobody heard yet
        sent = []
        link.send = lambda dst, data: sent.append((dst, data)) or True

        reply = ask("TEXT first after power on")[1]
        assert reply.startswith("OK") and "queued" in reply, reply
        assert any("queued" in ln for ln in ask("LOG 50")[0])
        time.sleep(1.0)
        assert sent == []                                 # kept, not sent to nobody

        link.neighbors[2] = (20.0, time.monotonic())       # a beacon from node 2 is heard
        assert spin(lambda: sent == [(2, b"first after power on")], 10), sent

        assert ask("TEXT second")[1].startswith("OK")       # a destination is known now: straight to the link
        assert spin(lambda: sent[-1:] == [(2, b"second")], 10), sent

        assert ask("POWER OFF")[1].startswith("OK")
        assert ask("AUDIO CLOSE")[1].startswith("OK")
    finally:
        pool.submit(c.close).result(5)
        pool.shutdown()
        srv.stop()
        w.close()
