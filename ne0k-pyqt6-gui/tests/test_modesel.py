# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The top bar's modes (engine/modesel.py): the table, and the c89 build's copy of it, cannot drift.

What these tests pin down:
- the labels, which the user set, so a change to them is a deliberate edit of this file;
- every valid combination reads back as itself from the settings whatever was set before it, so the bar always
  shows what the engine runs;
- every value a mode writes is a value its setting offers;
- an axis always has an allowed option after any valid choice of the axes before it;
- the generated files are current (ui_params.json's ``modes`` block and c89 modesel_tab.h);
- c89 modesel.c, compiled here, gives the same answers as this module on every combination."""
import itertools
import json
import runpy
import shutil
import subprocess
from pathlib import Path

import pytest

from modemgui.engine import modesel as m
from modemgui.engine import uipages
from modemgui.engine.appconfig import defaults

GUI = Path(__file__).resolve().parents[1]
C89 = GUI.parent / "ne0k-c89nuklear_gui"

LABELS = {
    "modem": ["Simple", "IQ Complex"],
    "dsp": ["CSS", "OFDM", "CSS + OFDM", "Vocoder"],
    "waveform": ["Adaptive", "RobustLink"],
    "link": ["Mesh", "P2P", "Broadcast", "Hub", "Hub Relay", "Test Ranging", "Calibrate"],
    "duplex": ["Half Duplex", "Full Duplex EC", "Full Duplex Guard", "Full Duplex IB", "One-way"],
}


def base_settings() -> dict:
    return {f"{s}.{k}": str(v) for s, c in defaults().items() for k, v in c.to_dict().items()}


def test_labels_are_the_agreed_ones():
    got = {a["key"]: [o["label"] for o in a["options"] if o["value"] != m.NA] for a in m.AXES}
    assert got == LABELS
    assert [a["label"] for a in m.AXES if not a.get("parent")] == ["Modem", "DSP", "Link type", "Link mode"]


def test_every_combination_reads_back_as_itself():
    cs = m.combos()
    assert len(cs) >= 20
    for before in cs:
        for sel in cs:
            s = base_settings()
            m.apply(before, s.get, s.__setitem__)
            m.apply(sel, s.get, s.__setitem__)
            assert m.derive(s.get) == (sel, True), (before, sel)


def test_writes_use_values_the_settings_offer():
    doc = json.loads((GUI / "ui_params.json").read_text())
    choices = {p["key"]: [str(c) for c in p["choices"]] for p in doc["params"] if p["kind"] == "choice"}
    bools = {p["key"] for p in doc["params"] if p["kind"] == "bool"}
    for _when, key, vs in m.WRITES + [((), k, vs) for _a, _o, k, vs, _l in m.SUBMENUS]:
        for v in vs:
            if key in bools:
                assert v in ("True", "False"), (key, v)
            else:
                assert key in choices and str(v) in choices[key], (key, v)
    for key, _vs, _when, _why in m.GATES:
        assert key in choices
    for _k, _old, new in m.LEGACY:
        for k, v in new:
            assert v in choices[k], (k, v)


def test_rules_look_only_at_earlier_axes():
    for ax, vs, when, why in m.RULES:
        i = m.AXIS_KEYS.index(ax)
        assert all(m.AXIS_KEYS.index(a) < i for a in when), (ax, when)
        assert set(vs) <= set(m.values(ax)) and why
        for a, ws in when.items():
            assert set(ws) <= set(m.values(a)), (a, ws)


def test_no_dead_ends():
    """After any valid choice of the earlier axes, every axis has an allowed option, and a menu option."""
    def walk(sel, i):
        if i == len(m.AXIS_KEYS):
            return
        key = m.AXIS_KEYS[i]
        ok = m.allowed(sel, key)
        assert ok, (sel, key)
        for v in ok:
            walk({**sel, key: v}, i + 1)
    walk({}, 0)


def test_default_settings_are_a_mode():
    sel, exact = m.derive(base_settings().get)
    assert exact and m.summary(sel) == "Simple, CSS, P2P, Half Duplex"


def test_pick_moves_later_axes_and_refuses_ruled_out():
    sel = m.derive(base_settings().get)[0]
    sel = m.pick(sel, "dsp", "ofdm")
    sel = m.pick(sel, "duplex", "fd_ec")
    sel = m.pick(sel, "link", "hub")
    assert sel["duplex"] == "half"
    with pytest.raises(ValueError, match="half-duplex turns"):
        m.pick(sel, "duplex", "fd_ec")
    sel = m.pick(sel, "modem", "complex")
    assert (sel["link"], sel["duplex"]) == ("p2p", "half")
    assert m.why_not(sel, "duplex", "fd_ib") == ""
    assert "IQ Complex" in m.why_not(m.pick(sel, "modem", "simple"), "duplex", "fd_ib")


def test_legacy_robustlink_modem_value():
    s = base_settings()
    s["general.modem"] = "robustlink"
    m.upgrade(s.get, s.__setitem__)
    s["general.link_type"] = "oneway"
    sel, exact = m.derive(s.get)
    assert exact and sel["waveform"] == "robustlink" and s["general.modem"] == "ofdm_only"


def test_generated_files_are_current():
    assert (GUI / "ui_params.json").read_text() == uipages.dumps(), "run: python3 -m modemgui.engine.uipages ui_params.json"
    gen = runpy.run_path(str(C89 / "gen_settings.py"))
    want = gen["mode_rows"](json.loads((GUI / "ui_params.json").read_text()))
    body = (C89 / "modesel_tab.h").read_text().splitlines()
    assert body[2:] == want, "run: python3 gen_settings.py --modes ../ne0k-pyqt6-gui/ui_params.json > modesel_tab.h"


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("no C compiler")
    exe = tmp_path_factory.mktemp("modesel") / "modesel_harness"
    subprocess.run([cc, "-std=c89", "-pedantic", "-Wall", "-Werror", "-I", str(C89), "-o", str(exe),
                    str(C89 / "regress" / "modesel_harness.c"), str(C89 / "modesel.c")], check=True)
    p = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def ask(line: str) -> str:
        p.stdin.write(line + "\n"); p.stdin.flush()
        return p.stdout.readline().rstrip("\n")
    yield ask
    p.stdin.close(); p.wait(5)


def _idx(sel):
    return " ".join(str(m.values(k).index(sel[k])) for k in m.AXIS_KEYS)


def _mode_keys():
    return sorted({k for _w, k, _v in m.WRITES} | {k for k, _o, _n in m.LEGACY})


def _load(ask, s):
    for k in _mode_keys():
        ask(f"SET {k} {s[k]}")


def test_c_rules_match_python(harness):
    for vals in itertools.product(*(m.values(k) for k in m.AXIS_KEYS)):
        sel = dict(zip(m.AXIS_KEYS, vals))
        for i, key in enumerate(m.AXIS_KEYS):
            for o, v in enumerate(m.values(key)):
                assert harness(f"WHY {_idx(sel)} {i} {o}") == (m.why_not(sel, key, v) or "-"), (sel, key, v)


def test_c_pick_matches_python(harness):
    for sel in m.combos():
        for i, key in enumerate(m.AXIS_KEYS):
            for o, v in enumerate(m.values(key)):
                try:
                    want = "0 " + _idx(m.pick(sel, key, v))
                except ValueError:
                    want = "-1 " + _idx(sel)
                assert harness(f"PICK {_idx(sel)} {i} {o}") == want, (sel, key, v)


def test_c_apply_and_derive_match_python(harness):
    cs = m.combos()
    for before in cs:
        for sel in cs:
            s = base_settings()
            m.apply(before, s.get, s.__setitem__)
            _load(harness, s)
            m.apply(sel, s.get, s.__setitem__)
            harness(f"APPLY {_idx(sel)}")
            for k in _mode_keys():
                assert harness(f"GET {k}") == s[k], (before, sel, k)
            assert harness("DERIVE") == "1 " + _idx(sel)


def test_c_nearest_mode_matches_python(harness):
    """Settings that name no mode (link_type arq on p2p, a hub on CSS): both pick the same nearest one."""
    for changes in ({"general.link_type": "arq"}, {"general.topology": "hub"}, {"general.phy": "complex"},
                    {"general.modem": "robustlink"}, {"voice.enabled": "True"}):
        s = {**base_settings(), **changes}
        _load(harness, s)
        sel, exact = m.derive(s.get)
        assert harness("DERIVE") == f"{int(exact)} {_idx(sel)}", changes
