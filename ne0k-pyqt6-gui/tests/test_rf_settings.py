# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""RF / TX rules settings page: built from txrules/rf_params.json at run time, stored as a free-form section, applied
to the session.  The point of the design is that a parameter added to the file needs no code change, which the
added-parameter tests here prove on a copy of the file."""
import json
import os
from pathlib import Path

import pytest

from modemgui.audio import AudioError, rfhint

SHIPPED = Path(__file__).resolve().parents[2] / "txrules" / "rf_params.json"


@pytest.fixture
def params_file(tmp_path, monkeypatch):
    """A copy of the shipped parameter file the test may change; returns (path, parsed)."""
    p = tmp_path / "rf_params.json"
    obj = json.loads(SHIPPED.read_text())
    p.write_text(json.dumps(obj))
    monkeypatch.setenv(rfhint.PARAMS_ENV, str(p))
    return p, obj


def add_param(p, obj, **d):
    obj["params"].append(d)
    p.write_text(json.dumps(obj))
    os.utime(p, ns=(1, os.stat(p).st_mtime_ns + 10_000_000))   # a new mtime even on a coarse clock


# -- engine side, no Qt -------------------------------------------------------------

def test_shipped_file_lists_every_key_the_code_reads():
    keys = {d["key"] for d in rfhint.params()}
    assert set(rfhint._checker().CODE_KINDS) <= keys


def test_added_parameter_parses_and_reaches_the_hint(params_file):
    p, obj = params_file
    add_param(p, obj, key="ppm", label="Clock error (ppm)", group="Carrier", kind="number", lo=-100, hi=100)
    assert rfhint.parse("f=1M,ppm=12")["ppm"] == 12.0
    h = rfhint.hint_from("f=1.4M,mod=fm,dev=5k,af=3k,eirp=0,ppm=-3", rfhint.StreamSpec(rate=48000))
    assert h["params"] == {"ppm": -3.0}
    with pytest.raises(AudioError, match="ppm=500 out of range"):
        rfhint.parse("f=1M,ppm=500")


def test_removed_code_key_is_refused(params_file):
    p, obj = params_file
    obj["params"] = [d for d in obj["params"] if d["key"] != "f"]
    p.write_text(json.dumps(obj))
    os.utime(p, ns=(1, os.stat(p).st_mtime_ns + 10_000_000))
    with pytest.raises(AudioError, match="'f' is missing"):
        rfhint.params()


def test_malformed_parameter_file_is_refused(params_file):
    p, _ = params_file
    p.write_text('{"groups": ["A"], "params": [}')
    os.utime(p, ns=(1, os.stat(p).st_mtime_ns + 10_000_000))
    with pytest.raises(AudioError, match="not JSON"):
        rfhint.params()


def test_session_values():
    sv = rfhint.session_values({"describe": True, "f": "915M", "mod": "fm", "dev": "5k", "eirp": "-3",
                                "region": "us-15.249", "margin": "0.9", "hop": False})
    assert sv["tx_region"] == "us-15.249" and sv["tx_margin"] == 0.9
    assert rfhint.parse(sv["tx_rf"]) == {"region": "us-15.249", "margin": 0.9, "f": 915e6, "mod": "fm",
                                          "dev": 5e3, "eirp": -3.0}
    off = rfhint.session_values({"describe": False, "f": "915M", "region": "eu-srd"})
    assert off["tx_rf"] == "" and off["tx_region"] == "eu-srd"


@pytest.mark.parametrize("values,msg", [
    ({"describe": True, "eirp": "0"}, "Centre frequency (Hz): required"),
    ({"describe": True, "f": "915M"}, "give the EIRP"),
    ({"describe": True, "f": "915Q", "eirp": "0"}, "bad f"),
    ({"describe": True, "f": "915M", "eirp": "99"}, "eirp=99 out of range"),
    ({"describe": True, "f": "915M", "eirp": "0", "pout": "7"}, "not both"),
    ({"describe": False, "margin": "2"}, "margin=2 out of range"),
    ({"describe": True, "f": "915M", "eirp": "0", "dev": "5,000"}, "bad dev"),
])
def test_check_values(values, msg):
    assert msg in " ".join(rfhint.check_values(values))


def test_good_values_have_no_problems():
    assert rfhint.check_values({"describe": True, "f": "1.4M", "mod": "fm", "dev": "5k", "af": "3k",
                                "pout": "-30", "region": "lab-coax"}) == []
    assert rfhint.check_values({}) == []


# -- GUI ---------------------------------------------------------------------------------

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


def _dialog(w, page="rf"):
    from modemgui.ui.settings_dialog import SettingsDialog
    return SettingsDialog(w.app, w, page, io=w.io)


def test_rf_tab_is_built_from_the_file(tmp_path):
    from PySide6.QtWidgets import QComboBox, QGroupBox
    w = _window(tmp_path)
    dlg = _dialog(w)
    assert dlg.tabs.tabText(dlg.tabs.currentIndex()) == "RF / TX Rules"
    assert set(dlg.rf.w) == {d["key"] for d in rfhint.params()}
    groups = [b.title() for b in dlg.rf.findChildren(QGroupBox)]
    assert groups == json.loads(SHIPPED.read_text())["groups"]
    region = dlg.rf.w["region"][1]
    assert isinstance(region, QComboBox) and region.findData("eu-srd") > 0 and region.findData("lab-coax") > 0
    assert dlg.rf.w["access"][1].findData("duty") > 0
    w.close()


def test_added_parameter_shows_on_the_page_and_is_saved(tmp_path, params_file):
    p, obj = params_file
    add_param(p, obj, key="ppm", label="Clock error (ppm)", group="Carrier", kind="number", lo=-100, hi=100,
              help="Exciter reference error")
    add_param(p, obj, key="pa", label="Power amplifier", group="Power", kind="choice", choices=["none", "rfpa5"])
    w = _window(tmp_path)
    dlg = _dialog(w)
    _d, ppm = dlg.rf.w["ppm"]
    assert dlg.rf.findChild(type(dlg.rf.describe), "rf_describe") is dlg.rf.describe
    assert ppm.toolTip() == "Exciter reference error"
    dlg.rf.describe.setChecked(True)
    dlg.rf.w["f"][1].setText("1.4M"); dlg.rf.w["mod"][1].setCurrentIndex(dlg.rf.w["mod"][1].findData("fm"))
    dlg.rf.w["dev"][1].setText("5k"); dlg.rf.w["pout"][1].setText("-30")
    dlg.rf.w["region"][1].setCurrentIndex(dlg.rf.w["region"][1].findData("lab-coax"))
    ppm.setText("4"); dlg.rf.w["pa"][1].setCurrentIndex(dlg.rf.w["pa"][1].findData("rfpa5"))
    assert dlg.rf.problems() == []
    assert "ppm=4" in dlg.rf.preview.text() and "pa=rfpa5" in dlg.rf.preview.text()
    dlg.apply(); w.app.save()
    assert w.app.rf["ppm"] == 4.0 and w.app.rf["pa"] == "rfpa5"
    w.close()
    w2 = _window(tmp_path)                      # read back from QSettings
    assert w2.app.rf["ppm"] == 4.0 and w2.app.rf["describe"] is True and w2.app.rf["f"] == 1.4e6
    assert "ppm=4" in w2.session.tx_rf and w2.session.tx_region == "lab-coax"
    w2.close()


def test_bad_values_keep_the_dialog_open(tmp_path):
    w = _window(tmp_path)
    dlg = _dialog(w, "output")
    dlg.rf.describe.setChecked(True)
    dlg.rf.w["f"][1].setText("nine hundred")
    dlg.accept()
    assert dlg.result() == 0 and dlg.tabs.currentIndex() == dlg.tabs.count() - 1
    assert "bad f" in dlg.rf.problem.text()
    w.close()


def test_page_survives_a_broken_parameter_file(tmp_path, params_file):
    p, _ = params_file
    p.write_text("{")
    os.utime(p, ns=(1, os.stat(p).st_mtime_ns + 10_000_000))
    w = _window(tmp_path)                       # the main window still starts; the page shows the reason
    dlg = _dialog(w)
    assert not dlg.rf.ok and "not JSON" in dlg.rf.problem.text()
    dlg.accept()                                # the rest of the settings still apply
    assert dlg.result() == 1
    w.close()


def test_settings_file_round_trip(tmp_path):
    w = _window(tmp_path)
    w.app.rf = rfhint.normalize({"describe": True, "f": "915M", "eirp": "-3", "region": "us-15.249"})
    d = w.app.dump()
    assert d["rf"]["f"] == 915e6
    w.app.rf = {}
    w.app.load_dict(json.loads(json.dumps(d)))
    assert w.app.rf["region"] == "us-15.249" and w.app.rf["describe"] is True
    w.close()


def test_restore_defaults_clears_the_rf_page(tmp_path):
    w = _window(tmp_path)
    w.app.rf = rfhint.normalize({"describe": True, "f": "915M", "eirp": "-3"})
    dlg = _dialog(w)
    dlg._defaults()
    assert dlg.rf.w["f"][1].text() == "" and not dlg.rf.describe.isChecked()
    w.close()
