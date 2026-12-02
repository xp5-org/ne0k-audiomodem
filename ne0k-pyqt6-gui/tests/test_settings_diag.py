# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Settings persistence and the troubleshooting capture."""
import os
import wave
import zipfile

import numpy as np
import pytest

from modemgui.engine.diag import Diagnostics
from modemgui.engine.modemcfg import CssConfig, DiagConfig, HamConfig, OfdmConfig, describe


def test_every_field_is_described_for_the_dialog():
    for cls in (CssConfig, OfdmConfig, DiagConfig):
        for d in describe(cls):
            assert d["label"] and d["group"], (cls.__name__, d["name"])


def test_defaults_match_the_reference_handshake_convention():
    pytest.importorskip("scipy")
    from modemgui.engine.ofdm_link import _imports
    H, _ = _imports()
    c = OfdmConfig()
    for k in ("n_fft", "cp_ratio", "pilot_spacing", "probe_duration_s", "probe_meas_syms",
              "snr_margin_db", "max_bits_per_bin", "snr_estimator"):
        assert getattr(c, k) == H.HS_BAND[k], k


def test_diag_log_wav_and_bundle(tmp_path):
    from modemgui.audio import Registry
    from modemgui.engine import Session
    cfg = DiagConfig(debug_log=True, wav_rx=True, wav_tx=True, out_dir=str(tmp_path))
    d = Diagnostics(cfg, header={"modemgui": "test"})
    d.log("before the file was open")
    d.start_log()
    s = Session(Registry(), 48000, 1024)
    s.open("loop:ab", "loop:ab")
    d.attach(s)
    s.play(np.sin(np.arange(24000) * 0.2).astype(np.float32) * 0.5)
    s.pipe.wait_tx(5)
    import time
    time.sleep(0.5)
    d.detach(); s.close()
    d.log("done")
    z = d.bundle(tmp_path / "b.zip", extra={"settings.json": "{}"})
    d.close()
    names = set(zipfile.ZipFile(z).namelist())
    assert {"debug.log", "header.json", "settings.json"} <= names
    assert any(n.startswith("rx_") and n.endswith(".wav") for n in names)
    assert any(n.startswith("tx_") and n.endswith(".wav") for n in names)
    log = zipfile.ZipFile(z).read("debug.log").decode()
    assert "before the file was open" in log and "recording RX audio" in log
    tx = next(p for p in d.dir.iterdir() if p.name.startswith("tx_"))
    with wave.open(str(tx)) as w:
        assert w.getnframes() >= 24000 and w.getframerate() == 48000
    rx = next(p for p in d.dir.iterdir() if p.name.startswith("rx_"))
    with wave.open(str(rx)) as w:
        assert w.getnframes() >= 24000                        # the loop returned what we played


def test_event_db_holds_log_lines_and_link_events_on_the_rx_wav_timeline(tmp_path):
    # 2026-11-17: long on-air runs (OFDM p2p laptops) need TX/RX WAVs plus an event log that can be queried
    import sqlite3
    import time
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.engine.events import LinkEvent, ProbeReport
    cfg = DiagConfig(wav_rx=True, wav_tx=True, event_db=True, out_dir=str(tmp_path))
    d = Diagnostics(cfg, header={"modemgui": "test"})
    d.log("logged before audio opened")
    s = Session(Registry(), 48000, 1024)
    s.open("loop:edb", "loop:edb")
    d.attach(s)
    time.sleep(0.5)
    d.attach(s)                 # any SET re-applies the diag settings: the open recordings must carry on
    s.play(np.sin(np.arange(24000) * 0.2).astype(np.float32) * 0.5)
    t = time.monotonic()
    s._emit(LinkEvent("tx", 1, 2, t, t + 0.5, "DATA seq=0 28B"))
    s._emit(ProbeReport("measured", 2, 1, np.array([500.0, 600.0]), np.array([12.5, np.nan]),
                        np.array([2, -1]), "active=1"))
    s.pipe.wait_tx(5)
    time.sleep(0.5)
    d.log("after the burst")
    d.detach(); s.close(); d.close()
    dbs = [p for p in d.dir.iterdir() if p.suffix == ".sqlite"]
    assert len(dbs) == 1 and len([p for p in d.dir.iterdir() if p.name.startswith("rx_")]) == 1
    db = dbs[0]
    con = sqlite3.connect(str(db))
    meta = dict(con.execute("select key, value from meta"))
    assert meta["rate"] == "48000" and meta["modemgui"] == "test"
    lines = [r[0] for r in con.execute("select line from log order by id")]
    assert any("logged before audio opened" in l for l in lines) and any("after the burst" in l for l in lines)
    kind, node, peer, detail, rx_index = con.execute(
        "select kind, node, peer, detail, rx_index from events where type='LinkEvent'").fetchone()
    assert (kind, node, peer, detail) == ("tx", 1, 2, "DATA seq=0 28B")
    # the row's place in the rx WAV: about 0.5 s in (it was emitted ~0.5 s after recording started)
    pos = (rx_index - int(meta["wav_rx_start"])) / 48000
    assert 0.2 < pos < 1.5
    data = con.execute("select data from events where type='ProbeReport'").fetchone()[0]
    assert '"snr_db": [12.5, null]' in data
    assert con.execute("select count(*) from events where type in ('Levels', 'Spectrum')").fetchone()[0] == 0


def test_ui_settings_survive_restart_and_tab_switch(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    from modemgui.ui.settings_dialog import SettingsDialog
    QApplication.instance() or QApplication([])
    ini = str(tmp_path / "s.ini")

    def make():
        return MainWindow(Session(Registry()), QSettings(ini, QSettings.IniFormat))

    w = make()
    dlg = SettingsDialog(w.app)
    dlg.pages["css"].w["symbol_dur"].setValue(0.25)
    dlg.pages["css"].w["conv_code"].setCurrentIndex(1)
    dlg.pages["ofdm"].w["n_fft"].setCurrentIndex(2)
    dlg.pages["general"].w["modem"].setCurrentIndex(dlg.pages["general"].w["modem"].findData("ofdm") if dlg.pages["general"].w["modem"].findData("ofdm") >= 0 else 1)
    dlg.pages["diag"].w["wav_rx"].setChecked(True)
    dlg.pages["diag"].w["out_dir"].setText(str(tmp_path / "diag"))
    dlg.apply(); w.app.save(); w._after_settings()
    for i in range(len(w.panes)):                          # switching panes must not reset anything
        w.show_pane(i)
    assert (w.app.css.symbol_dur, w.app.ofdm.n_fft) == (0.25, 2048)
    w.show_pane(2)
    w.close()
    w2 = make()
    assert w2.app.css.symbol_dur == 0.25 and w2.app.css.conv_code == "k7r12"
    assert w2.app.ofdm.n_fft == 2048 and w2.app.general.modem == "ofdm"
    assert w2.app.diag.wav_rx is True and w2.app.diag.out_dir == str(tmp_path / "diag")
    assert w2.current_pane() == 2
    w2.close()


def test_ham_settings_persist_and_reach_the_session(tmp_path):
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from modemgui.ui.appsettings import AppSettings
    qs = QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat)
    a = AppSettings(qs)
    a.ham = HamConfig(enabled=True, callsign="K1ABC", id_mode="both", id_interval_s=300.0,
                      id_end_delay_s=3.0, cw_wpm=20.0)
    a.save()
    b = AppSettings(QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))
    assert b.ham == a.ham and b.ham.enabled is True


def test_help_about_names_ne0k_modem(tmp_path, monkeypatch):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication, QMessageBox
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    QApplication.instance() or QApplication([])
    w = MainWindow(Session(Registry()), QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))
    assert w.windowTitle().startswith("NE0K Modem")
    help_menu = [a.menu() for a in w.menuBar().actions() if a.text() == "&Help"][0]
    assert any("About" in a.text() for a in help_menu.actions())
    shown = []
    monkeypatch.setattr(QMessageBox, "about", lambda parent, title, text: shown.append((title, text)))
    w._about()
    assert shown[0][1].startswith("NE0K Modem\nCopyright 2026 XP5.ORG\nMIT License")


def test_serial_port_settings_menu_and_bridge(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from modemgui.audio import Registry
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    from modemgui.ui.settings_dialog import SettingsDialog
    QApplication.instance() or QApplication([])
    ini = str(tmp_path / "s.ini")
    w = MainWindow(Session(Registry()), QSettings(ini, QSettings.IniFormat))
    assert w.serial_action is w.column.uart.port_btn.defaultAction()
    dlg = SettingsDialog(w.app)
    link = str(tmp_path / "modem0")
    dlg.pages["serial"].w["link_path"].setText(link)
    dlg.pages["serial"].w["buffer"].setValue(64)
    dlg.apply(); w.app.save()
    w.session.open("loop:ab", "loop:ab")
    w._on_status(type("S", (), {"state": "open", "rx": "loop:ab", "tx": "loop:ab", "message": ""})())
    w._toggle_serial()
    assert w.serial is not None and os.path.islink(link) and w.serial.buf_size == 64
    w._toggle_serial()
    assert w.serial is None and not os.path.exists(link)
    w.close()
    w2 = MainWindow(Session(Registry()), QSettings(ini, QSettings.IniFormat))
    assert w2.app.serial.buffer == 64 and w2.app.serial.link_path == link
    w2.close()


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


def test_menus_follow_the_sheet(tmp_path):
    w = _window(tmp_path)
    assert [a.text() for a in w.menuBar().actions()] == ["&File", "&Edit", "&Settings", "&View", "&Help"]
    menu = lambda t: [a.menu() for a in w.menuBar().actions() if a.text() == t][0]
    assert [a.text() for a in menu("&File").actions() if a.text()] == [
        "&Open Settings...", "&Save Settings...", "E&xit"]
    assert [a.text() for a in menu("&Settings").actions()] == [
        "Output Device...", "Modem...", "CSS...", "OFDM...", "Mesh...", "Hub && Spoke...", "Broadcast...",
        "Scheduled Carriers...", "Ident...", "Serial Port...", "Remote Control...", "Debug && Logging...",
        "Voice..."]
    w.close()


def test_dialog_has_the_pages_and_opens_on_the_requested_one(tmp_path):
    from modemgui.ui.settings_dialog import SettingsDialog
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, "diag", io=w.io)
    assert [dlg.tabs.tabText(i) for i in range(dlg.tabs.count())] == [
        "Output Device", "Modem", "CSS", "OFDM", "Mesh", "Hub && Spoke", "Broadcast", "Scheduled Carriers",
        "Ident", "Serial Port", "Remote Control", "Debug && Logging", "Voice", "RF / TX Rules"]
    assert dlg.tabs.tabText(dlg.tabs.currentIndex()) == "Debug && Logging"
    assert {"wav_rx", "wav_tx", "detail", "log_serial"} <= set(dlg.pages["diag"].w)
    assert "link_path" in dlg.pages["serial"].w
    assert "ident_mode" in dlg.pages["ham"].w
    for old, title in (("ports", "Serial Port"), ("udp", "Broadcast"), ("general", "Modem")):   # older page keys
        d = SettingsDialog(w.app, w, old, io=w.io)
        assert d.tabs.tabText(d.tabs.currentIndex()) == title
    w.close()


def test_every_setting_is_on_exactly_one_page_and_addresses_follow_the_modem_page(tmp_path):
    """Generic settings on Modem, each mode's on its own page; nothing lost, nothing twice."""
    from modemgui.engine.modemcfg import describe
    from modemgui.ui.appsettings import SECTIONS
    from modemgui.ui.settings_dialog import HIDDEN, TABS, SettingsDialog, tab_fields
    for sec, cls in SECTIONS.items():
        shown = [d["name"] for _k, _t, parts in TABS for s, g in parts if s == sec for d in tab_fields(cls, s, g)]
        assert sorted(shown) == sorted(d["name"] for d in describe(cls) if d["name"] not in HIDDEN.get(sec, ())), sec
    groups = lambda key: {d["group"] for _k, _t, parts in TABS if _k == key for s, g in parts
                          for d in tab_fields(SECTIONS[s], s, g)}
    assert groups("mode") == {"Mode", "Addressing", "Carrier sense"}
    assert groups("mesh") == {"Mesh beacons", "Mesh channel access", "Mesh tuning", "Blockout"}
    assert groups("sched") == {"Carrier schedule"} and "Carrier schedule" not in groups("ofdm")
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, io=w.io)
    keys = [k for k, _t, _p in TABS]
    g = dlg.pages["general"].w
    g["node_id"].setValue(7); g["peer_id"].setValue(3)
    g["topology"].setCurrentIndex(g["topology"].findData("p2p"))
    assert not dlg.tabs.isTabEnabled(keys.index("mesh")) and not dlg.tabs.isTabEnabled(keys.index("hub"))
    g["topology"].setCurrentIndex(g["topology"].findData("mesh"))
    assert dlg.tabs.isTabEnabled(keys.index("mesh"))
    assert g["modem"].findData("ofdm_broadcast") >= 0
    dlg.apply()
    assert (w.app.css.node_id, w.app.css.peer_id, w.app.ofdm.node_id, w.app.ofdm.peer_id) == (7, 3, 7, 3)
    w.close()


def test_output_page_responding_test_goes_green_or_red(tmp_path):
    import socket
    from modemgui.ui.settings_dialog import SettingsDialog, _set
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, "output", io=w.io)
    out = dlg.pages["output"].w
    _set(out["io_type"], "gnuradio"); _set(out["location"], "remote")
    srv = socket.socket(); srv.bind(("127.0.0.1", 0)); srv.listen(1)
    _set(out["host"], "127.0.0.1"); _set(out["port"], srv.getsockname()[1])
    assert dlg.probe_output()[0] is True
    dlg.test_responding()
    assert "1a7f37" in dlg.resp.styleSheet()
    srv.close()
    assert dlg.probe_output()[0] is False
    _set(out["location"], "local")
    from modemgui.engine import iotype
    ok, why = iotype.availability("gnuradio", "local")
    assert dlg.probe_output()[0] is ok                       # local GNU Radio: true where GNU Radio is installed
    assert "not available yet" not in dlg.probe_output()[1]
    _set(out["io_type"], "libsdr")
    assert dlg.probe_output()[0] is iotype.availability("libsdr", "local")[0]
    w.close()


def test_save_and_open_settings_file_round_trip(tmp_path, monkeypatch):
    import json
    from PySide6.QtWidgets import QFileDialog
    w = _window(tmp_path)
    f = str(tmp_path / "cfg.json")
    w.app.css.symbol_dur = 0.4
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *a, **k: (f, ""))
    w._save_settings_file()
    assert json.load(open(f))["css"]["symbol_dur"] == 0.4
    w.app.css.symbol_dur = 0.1
    monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *a, **k: (f, ""))
    w._open_settings_file()
    assert w.app.css.symbol_dur == 0.4
    w.close()


def test_numeric_ident_mode_silences_the_callsign_and_basic_detail_shortens_log(tmp_path):
    from modemgui.engine import Decoded
    w = _window(tmp_path)
    w.app.ham.enabled = True; w.app.ham.callsign = "K1ABC"
    w._apply_view_settings()
    assert w.session.ident.cfg.enabled is True
    w.app.ham.ident_mode = "numeric"; w.app.diag.detail = "basic"
    w._apply_view_settings()
    assert w.session.ident.cfg.enabled is False and w.feed.detailed is False
    w.feed.on_decoded(Decoded("hi", 1, 15, 0, "DATA", True, 1, 0, 30.0, 0))
    w.close()


def test_moved_settings_follow_their_new_home(tmp_path):
    """Sample rate lives on Output Device, the channel (now with acoustic) on Modem; the CSS / OFDM copies follow."""
    from modemgui.ui.settings_dialog import SettingsDialog
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, io=w.io)
    assert "fs" not in dlg.pages["css"].w and "fs" not in dlg.pages["ofdm"].w and "channel" not in dlg.pages["ofdm"].w
    assert dlg.pages["css"].w["carrier_db"].parent().title() == "Power save"
    assert dlg.pages["css"].w["power_save"].parent().title() == "Power save"
    assert not {"mode", "role", "sender", "keyup_lead_s"} & set(dlg.pages["ofdm"].w)
    assert "Link" not in {d["group"] for d in describe(OfdmConfig) if d["name"] in dlg.pages["ofdm"].w}
    mode_rows = [d["name"] for d in describe(type(w.app.general)) if d["group"] == "Mode"]
    assert mode_rows[:7] == ["phy", "modem", "channel", "topology", "link_type", "role", "sender"]
    o, g = dlg.pages["output"].w, dlg.pages["general"].w
    o["sample_rate"].setCurrentIndex(o["sample_rate"].findData(44100))
    g["channel"].setCurrentIndex(g["channel"].findData("acoustic"))
    dlg.apply(); w._after_settings()
    assert (w.app.css.fs, w.app.ofdm.fs, w.app.ofdm.channel, w.session.rate) == (44100, 44100, "acoustic", 44100)
    w._restart_link()
    assert w.session.keyup_tone is w.app.general.keyup_tone is False   # the tone is its own setting, not the channel's
    w.app.output.io_type = "gnuradio"; w._apply_view_settings()
    assert (w.app.css.fs, w.session.rate) == (48000, 48000)  # the medium runs at 48000 whatever the audio rate
    w.close()


def test_schedule_preview_and_broadcast_captions(tmp_path):
    from pathlib import Path
    from modemgui.engine import carrier_schedule as cs
    from modemgui.engine.modemcfg import OfdmConfig
    from modemgui.ui.settings_dialog import SettingsDialog
    score = Path(__file__).resolve().parents[2] / "audiotestserver" / "tests" / "OFDM" / "fur_elise_score.json"
    if not score.exists():
        pytest.skip("no sample score")
    p = cs.preview(str(score), OfdmConfig(chunk_bytes=32, max_bits_per_bin=2))
    assert p["steps"] == 27 and p["chunks_max"] == 9 and [t["bits"] for t in p["timing"]] == [1, 2]
    slow, fast = p["timing"]
    assert slow["note_s"] > fast["note_s"] > 0 and abs(slow["tune_s"] - 27 * slow["note_s"]) < 1e-6
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, "sched", io=w.io)
    dlg.pages["ofdm"].w["schedule_tx"].setText(str(score))
    text = dlg.update_schedule_summary()
    assert "27 steps" in text and "Receive: off" in text
    from PySide6.QtWidgets import QLabel
    caps = [l.text() for l in dlg.findChildren(QLabel) if l.objectName().endswith("_caption")]
    assert any("UDP" in c for c in caps) and any("virtual serial port" in c for c in caps)
    w.close()


def test_link_type_and_keyup_tone_live_on_the_modem_page(tmp_path):
    from modemgui.ui.settings_dialog import SettingsDialog
    w = _window(tmp_path)
    dlg = SettingsDialog(w.app, w, "mode", io=w.io)
    g = dlg.pages["general"].w
    g["link_type"].setCurrentIndex(g["link_type"].findData("arq"))
    g["role"].setCurrentIndex(g["role"].findData("responder"))
    g["sender"].setCurrentIndex(g["sender"].findData("both"))
    g["keyup_lead_s"].setValue(0.5)
    g["keyup_tone"].setChecked(False)
    assert not g["keyup_lead_s"].isEnabled()
    dlg.apply(); w._after_settings(); w._restart_link()
    assert (w.app.ofdm.mode, w.app.ofdm.role, w.app.ofdm.sender, w.app.ofdm.keyup_lead_s) == \
        ("arq", "responder", "both", 0.5)
    assert w.session.keyup_tone is False and w.session.keyup_lead_s == 0.5
    w.close()


def test_css_power_save_feeds_only_what_the_carrier_sense_opens():
    import numpy as np
    from types import SimpleNamespace
    from modemgui.engine.css_link import CssLink

    class Rx:
        def __init__(self): self.fed = 0; self.skipped = 0
        def feed(self, x, tx): self.fed += len(x)
        def skip(self, n): self.skipped += n
        def tx_onset(self, *a): pass

    class Tap:
        def __init__(self, link, blocks): self.link, self.blocks = link, list(blocks)
        def get(self, timeout=0):
            if not self.blocks:
                self.link._stop.set(); return None
            return self.blocks.pop(0)

    fs = 48000
    quiet = np.zeros(fs, np.float32)
    loud = (0.3 * np.sin(np.arange(fs) * 0.2)).astype(np.float32)
    for on in (False, True):
        link = CssLink.__new__(CssLink)
        link.cfg = CssConfig(power_save=on)
        link.session = SimpleNamespace(); link.log = lambda m: None; link.on_level = None
        link._stop = __import__("threading").Event(); link._tx_onsets = __import__("collections").deque()
        link._last_busy = 0.0; link._in_burst = False; link._level_burst = lambda *a: None
        link.stream = Rx()
        import modemgui.engine.css_link as cl
        old = cl.cca.for_session; cl.cca.for_session = lambda s: None
        try:
            link._rx(Tap(link, [SimpleNamespace(samples=q, tx_active=False) for q in (quiet, quiet, loud, quiet)]))
        finally:
            cl.cca.for_session = old
        if not on:
            assert (link.stream.fed, link.stream.skipped) == (4 * fs, 0)
        else:
            assert link.stream.skipped > fs and 0 < link.stream.fed < 3 * fs
            assert link.stream.fed + link.stream.skipped <= 4 * fs
