# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""ui_layout.json, where every element of the main window goes, against the Qt window.

Per region, the Qt window's named widgets must be what the file lists for Qt plus the file's listed differences, no
more and no fewer: a widget added to a dock or toolbar the file does not give it fails here, so does a listed one that
is gone.  The c89 window is checked against the same file by ne0k-c89nuklear_gui/regress/layout_regress.py."""
import json
from collections import Counter
from pathlib import Path

import pytest

GUI = Path(__file__).resolve().parents[1]
DOC = json.loads((GUI / "ui_layout.json").read_text())
KEYS = {"name", "label", "qt", "c89", "when"}


def _items(items):
    return [{"name": it} if isinstance(it, str) else it for it in items]


def _groups():
    """(Qt container objectName, items) per region and tab that Qt has"""
    for r in DOC["regions"]:
        if r.get("qt", True) is False:
            continue
        if r.get("items"):
            yield r["name"], _items(r["items"])
        for t in r.get("tabs", []):
            yield t["tab"], _items(t["items"])


def test_file_is_well_formed():
    seen = set()
    for r in DOC["regions"]:
        assert r["name"] not in seen
        seen.add(r["name"])
        groups = [r.get("items", [])] + [t["items"] for t in r.get("tabs", [])]
        for items in groups:
            names = [it["name"] for it in _items(items)]
            assert len(names) == len(set(names)), (r["name"], names)
            for it in _items(items):
                assert set(it) <= KEYS, it
                assert it.get("qt", True) is not False or it.get("c89", True) is not False, it
    for d in DOC["differences"]:
        assert d["gui"] in ("qt", "c89") and d["region"] in seen | {t["tab"] for r in DOC["regions"] for t in r.get("tabs", [])}
        assert d["todo"]


def test_mode_bar_holds_only_the_mode_menus():
    bar = next(r for r in DOC["regions"] if r["name"] == "bar-status")
    assert [it.get("label") for it in _items(bar["items"])] == ["Modem", "DSP", "Link type", "Link mode"]


@pytest.fixture(scope="module")
def window(tmp_path_factory):
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    ini = str(tmp_path_factory.mktemp("layout") / "s.ini")
    w = MainWindow(Session(Registry()), QSettings(ini, QSettings.IniFormat))
    yield w
    w.close()
    del app


def test_qt_window_matches_the_file(window):
    from PySide6.QtWidgets import QWidget
    ignore = set(DOC["qt_ignore"])
    extra = {}
    for d in DOC["differences"]:
        if d["gui"] == "qt":
            extra.setdefault(d["region"], []).extend(d["names"])
    for region, items in _groups():
        box = window.findChild(QWidget, region)
        assert box is not None, f"Qt has no {region}"
        got = Counter(c.objectName() for c in box.findChildren(QWidget)
                      if c.objectName() and not c.objectName().startswith("qt_") and c.objectName() not in ignore)
        want = Counter([it.get("qt") or it["name"] for it in items if it.get("qt", True) is not False]
                       + extra.get(region, []))
        assert got == want, (f"{region}: drawn but not in ui_layout.json {sorted((got - want).elements())}, "
                             f"in ui_layout.json but not drawn {sorted((want - got).elements())}")
