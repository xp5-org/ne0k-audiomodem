# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""engine/fpucheck.py: the start-up FPU check and the warning it puts beside the modem buttons.

A correct FPU passes quickly, every injected fault fails exactly its own check, a wrong rounding mode set on the
real FPU is caught, and a failed check shows in the Audio I/O panel, the log and the control port."""
from __future__ import annotations

import ctypes
import ctypes.util
import os

import pytest

from modemgui.engine import fpucheck as F


def test_correct_fpu_passes_quickly():
    r = F.run("")
    assert r.ok, r.rows()
    assert r.mant_bits == 52 and r.summary.startswith("ok: 52-bit double") and r.ms < 200
    assert [c.name for c in r.checks] == list(F.NAMES)


@pytest.mark.parametrize("name", F.NAMES)
def test_each_injected_fault_fails_its_own_check(name):
    r = F.run(name)
    assert not r.ok and [c.name for c in r.checks if not c.ok] == [name]
    assert r.summary == "FAULT: " + name + (" 23-bit" if name == "precision" else "")


@pytest.mark.parametrize("mode", [0xC00, 0x800, 0x400])
def test_wrong_rounding_mode_on_the_real_fpu_is_caught(mode):
    """x86 FE_TOWARDZERO, FE_UPWARD, FE_DOWNWARD set on this thread's FPU: what an emulator that drops the rounding
    control would compute."""
    libm = ctypes.CDLL(ctypes.util.find_library("m"))
    libm.fesetround(mode)
    try:
        r = F.run("")
    finally:
        libm.fesetround(0)
    assert not r.ok and "rounding" in r.summary, r.rows()
    assert F.run("").ok


def test_warning_beside_the_modem_buttons(qtbot, tmp_path, monkeypatch):
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    from PySide6.QtCore import QSettings
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui import context_help as ch
    from modemgui.ui.control_host import GuiHost
    from modemgui.ui.main_window import MainWindow

    monkeypatch.setenv("NE0K_FPU_INJECT", "precision,libm")
    monkeypatch.setattr(F, "_LAST", None)
    w = MainWindow(Session(Registry()), QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))
    qtbot.addWidget(w)
    w.show()
    lbl = w.io.fpu_lbl
    assert lbl.isVisible() and lbl.text().startswith("FPU FAULT: precision 23-bit, libm")
    assert "libm: FAILED  sin(1000)" in lbl.toolTip()
    assert ch.topic_for(lbl) == "ui.fpu_lbl"
    assert w.diag.header["fpu"] == "FAULT: precision 23-bit, libm"
    if os.environ.get("FPU_SHOT"):                 # the suite keeps a picture of the panel per host
        w.io.grab().save(os.environ["FPU_SHOT"])
    host = GuiHost(w)
    rows = dict(ln.split("=", 1) for ln in host._fpu(""))
    assert rows["fpu"] == "FAULT: precision 23-bit, libm" and rows["fpu.libm"].startswith("FAIL ")
    assert dict(host.info())["fpu"] == "FAULT: precision 23-bit, libm"

    monkeypatch.setenv("NE0K_FPU_INJECT", "")
    rows = dict(ln.split("=", 1) for ln in host._fpu(""))
    assert rows["fpu"].startswith("ok: 52-bit double") and not lbl.isVisible()
    w.close()
