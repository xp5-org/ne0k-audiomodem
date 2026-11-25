# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Where a send goes once neighbours are known, and PROFILE LOAD keeping settings a profile does not name."""
import json
import time
import types

import pytest

from modemgui.engine import appconfig
from modemgui.engine.mesh_node import MeshConfig
from modemgui.engine.modemcfg import GeneralConfig


class _Mesh:
    """The part of MeshNode that mesh_dst reads: the neighbour table and best_neighbor over it."""
    best_neighbor = __import__("modemgui.engine.mesh_node", fromlist=["MeshNode"]).MeshNode.best_neighbor

    def __init__(self, neighbors, beacon_max_s=300.0):
        self.neighbors = neighbors
        self.mesh = MeshConfig(beacon_max_s=beacon_max_s)


def test_mesh_dst_with_only_old_neighbours_still_has_a_destination():
    """The status line and link.neighbors list every neighbour ever heard; a send must not answer "no neighbour
    heard" while that table names one, even when none was heard inside the live window of 3 x beacon_max_s."""
    g = GeneralConfig(topology="mesh", node_id=1)
    now = time.monotonic()
    m = _Mesh({2: (14.0, now - 1000.0), 3: (20.0, now - 2000.0)}, beacon_max_s=300.0)
    assert appconfig.mesh_dst(g, m) == 2                       # the most recently heard
    m.neighbors[3] = (20.0, now - 5.0)
    assert appconfig.mesh_dst(g, m) == 3                       # live: the strongest
    assert appconfig.mesh_dst(g, _Mesh({})) is None            # nobody heard: nothing to send to
    assert appconfig.mesh_dst(GeneralConfig(topology="mesh", mesh_dst=7), m) == 7


def test_merge_sections_applies_present_keys_and_keeps_missing_ones():
    cfgs = appconfig.defaults()
    cfgs["general"].carrier_detect = "signal"
    cfgs["general"].node_id = 4
    out = appconfig.merge_sections(cfgs, {"general": {"node_id": 9}, "css": {"amplitude": 0.01}})
    assert out["general"].carrier_detect == "signal" and out["general"].node_id == 9
    assert out["css"].amplitude == 0.01
    out = appconfig.merge_sections(cfgs, {"general": {"carrier_detect": "level"}})
    assert out["general"].carrier_detect == "level"


@pytest.fixture
def host(tmp_path):
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from modemgui.ui.appsettings import AppSettings
    from modemgui.ui.control_host import GuiHost
    qs = QSettings(str(tmp_path / "ne0k.ini"), QSettings.Format.IniFormat)
    w = types.SimpleNamespace(app=AppSettings(qs), diag=types.SimpleNamespace(on_line=None),
                              session=types.SimpleNamespace(pipe=None), modem_on=False,
                              _after_settings=lambda: None)
    return GuiHost(w)


def test_profile_save_signal_change_load_restores_signal(host):
    g = host.w.app.general
    g.carrier_detect = "signal"
    host._profile("SAVE quiet")
    host.w.app.general.carrier_detect = "level"
    host._profile("LOAD quiet")
    assert host.w.app.general.carrier_detect == "signal"


def test_profile_without_the_key_keeps_the_current_value(host):
    host.w.app.general.carrier_detect = "signal"
    host._profile("SAVE old")
    path = host._profile_path("old")
    d = json.loads(open(path, encoding="utf-8").read())
    del d["settings"]["general"]["carrier_detect"]              # a profile saved before the setting existed
    d["settings"]["general"]["node_id"] = 9
    open(path, "w", encoding="utf-8").write(json.dumps(d))
    host.w.app.general.node_id = 3
    host._profile("LOAD old")
    assert host.w.app.general.carrier_detect == "signal"
    assert host.w.app.general.node_id == 9
