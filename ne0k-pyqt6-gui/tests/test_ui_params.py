# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""ui_params.json, the settings pages both GUIs are built from, and the Voice page it carries."""
import json
import os
import runpy
from pathlib import Path

import pytest

from modemgui.engine import uipages
from modemgui.engine.appconfig import SECTIONS
from modemgui.engine.modemcfg import VoiceConfig, describe

GUI = Path(__file__).resolve().parents[1]
SHIPPED = GUI / "ui_params.json"
C89 = GUI.parent / "ne0k-c89nuklear_gui"


def test_shipped_file_is_what_the_dataclasses_say():
    assert SHIPPED.read_text() == uipages.dumps(), "run: python3 -m modemgui.engine.uipages ui_params.json"
    assert uipages.main(["--check", str(SHIPPED)]) == 0


def test_every_shown_field_once_with_its_page():
    doc = json.loads(SHIPPED.read_text())
    keys = [p["key"] for p in doc["params"]]
    assert len(keys) == len(set(keys))
    hidden = set(doc["hidden"])
    want = {f"{s}.{d['name']}" for s, c in SECTIONS.items() for d in describe(c)} - hidden
    assert set(keys) == want
    pages = [p["key"] for p in doc["pages"]]
    assert pages == [k for k, _t, _p in uipages.TABS]
    for p in doc["params"]:
        assert pages[p["page_index"]] == p["page"]
        assert p["kind"] in ("int", "float", "bool", "choice", "text", "device")
        if p["kind"] in ("int", "float"):
            assert p["lo"] <= p["default"] <= p["hi"], p["key"]
        if p["kind"] == "choice":
            assert p["default"] in p["choices"], p["key"]


def test_c89_table_is_generated_from_this_file():
    gen = runpy.run_path(str(C89 / "gen_settings.py"))
    rows = gen["rows"](json.loads(SHIPPED.read_text()))
    body = (C89 / "settings_tab.h").read_text().splitlines()
    assert body[3:3 + len(rows)] == rows and body[3 + len(rows)] == '#include "settings_c89.h"'


def test_voice_section_defaults():
    v = VoiceConfig()
    assert (v.enabled, v.mode, v.talk, v.lost, v.mic_device, v.phones_device) == (
        False, "700b", "ptt", "repeat_fade", "", "")
    rows = {p["key"]: p for p in uipages.params() if p["page"] == "voice"}
    assert rows["voice.mic_device"]["kind"] == "device" and rows["voice.mic_device"]["device"] == "in"
    assert rows["voice.phones_device"]["device"] == "out"
    assert rows["voice.mode"]["choices"] == ["700b", "900b", "1200b"]


def _window(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    QApplication.instance() or QApplication([])
    return MainWindow(Session(Registry()), QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))


def test_voice_page_devices_talk_and_clash(tmp_path, monkeypatch):
    from modemgui.audio import SINK, SOURCE
    from modemgui.audio.base import DeviceInfo
    from modemgui.ui.settings_dialog import SettingsDialog, _get, _set
    w = _window(tmp_path)
    fake = {SOURCE: [DeviceInfo("sd", "3", "USB headset mic", SOURCE), DeviceInfo("loop", "a", "loop a", SOURCE),
                     DeviceInfo("pulse", "m", "monitor of out", SOURCE, monitor=True)],
            SINK: [DeviceInfo("sd", "4", "USB headset", SINK), DeviceInfo("pulse", "hp", "Headphones", SINK)]}
    monkeypatch.setattr(w.session, "devices", lambda kind: fake[kind])
    w.app.voice = VoiceConfig(phones_device="sd:9")              # saved, not plugged in now
    dlg = SettingsDialog(w.app, w, "voice", io=w.io)
    assert dlg.tabs.tabText(dlg.tabs.currentIndex()) == "Voice"
    v = dlg.pages["voice"].w
    mic = [v["mic_device"].itemData(i) for i in range(v["mic_device"].count())]
    assert mic == ["", "sd:3"]                                  # sound cards only, no loopback, no monitor
    assert _get(v["phones_device"]) == "sd:9"                   # kept, shown as not found
    assert "not found" in v["phones_device"].currentText()
    _set(v["talk"], "vox")
    assert v["vox_db"].isEnabled() and not v["ptt_key"].isEnabled()
    _set(v["talk"], "ptt")
    assert v["ptt_key"].isEnabled() and not v["vox_db"].isEnabled()
    w.io.rx.addItem("USB headset mic  [sd:3]", "sd:3"); w.io.rx.setCurrentIndex(w.io.rx.count() - 1)
    _set(v["mic_device"], "sd:3")
    assert dlg.voice_clashes() == ["The microphone is the modem's RX device."]
    assert "RX device" in dlg.voice_note.text()
    v["mic_device"].setEditText("pulse:usbmic")                 # typed by hand
    assert _get(v["mic_device"]) == "pulse:usbmic"
    _set(v["mode"], "1200b")
    dlg.apply()
    assert w.app.voice.mode == "1200b" and w.app.voice.mic_device == "pulse:usbmic"
    w.app.save()
    assert w.app.qs.value("voice/mode") == "1200b"
    w.close()
