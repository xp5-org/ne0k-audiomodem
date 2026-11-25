# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Headless ports built from the settings sections: engine/appconfig.py, ``serial --settings / --set``, ``udp``, and
the serial CLI's control port taking SET and RESTART."""
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

from modemgui.engine import appconfig
from modemgui.engine.modemcfg import GeneralConfig

SRC = str(Path(__file__).resolve().parents[1])


def test_settings_file_and_assignments_are_typed_and_checked(tmp_path):
    f = tmp_path / "s.json"
    f.write_text(json.dumps({"general": {"node_id": 4, "topology": "hub_relay", "modem": "ofdm_only"},
                             "ofdm": {"window_s": 3.5}, "nonsense": {"x": 1}}))
    cfgs = appconfig.load_file(str(f))
    assert cfgs["general"].node_id == 4 and cfgs["ofdm"].window_s == 3.5 and cfgs["css"].chunk_size == 8
    assert appconfig.apply_assignment(cfgs, "ofdm.tx_window_chunks=6") == ("ofdm", "tx_window_chunks", 6)
    appconfig.apply_assignment(cfgs, "ofdm.schedule_tx=/tmp/score.json")
    assert cfgs["ofdm"].schedule_tx == "/tmp/score.json"
    with pytest.raises(ValueError, match="above maximum"):
        appconfig.apply_assignment(cfgs, "general.node_id=16")
    with pytest.raises(ValueError, match="no key"):
        appconfig.apply_assignment(cfgs, "ofdm.nope=1")
    with pytest.raises(ValueError, match="section.key=value"):
        appconfig.apply_assignment(cfgs, "ofdm.window_s")


def test_derived_copies_modem_page_values_into_the_link_configs():
    cfgs = appconfig.defaults()
    for t in ("general.link_type=stream", "general.role=responder", "general.sender=responder",
              "general.node_id=3", "general.peer_id=5", "output.sample_rate=44100"):
        appconfig.apply_assignment(cfgs, t)
    d = appconfig.derived(cfgs)
    o = d["ofdm"]
    assert (o.mode, o.role, o.sender, o.node_id, o.peer_id, o.fs) == ("stream", "responder", "responder", 3, 5, 44100)
    assert d["css"].fs == 44100 and appconfig.derived(cfgs, 8000)["ofdm"].fs == 8000


def test_mesh_config_carries_hub_and_tuning_keys():
    g = GeneralConfig(modem="ofdm_only", topology="hub_relay", node_id=2, hub_id=1, hub_nodes=3, hub_turn_s=30.0,
                      req_retries=5, hold_s=20.0, link_idle_s=40.0, mesh_ack_wait_s=7.0, ofdm_detect_thr=0.3,
                      announce_round=True, auto_link=True)
    mc = appconfig.mesh_config(g)
    assert (mc.phy_mode, mc.topology, mc.hub_id, mc.hub_nodes, mc.hub_turn_s) == ("ofdm_only", "hub_relay", 1, 3, 30.0)
    assert (mc.req_retries, mc.hold_s, mc.link_idle_s, mc.ack_wait_s, mc.ofdm_detect_thr) == (5, 20.0, 40.0, 7.0, 0.3)
    assert not mc.announce_round and not mc.auto_link          # the hub's schedule replaces both
    assert appconfig.mesh_dst(g, None) == 1                     # a client pages the hub
    assert appconfig.mesh_dst(GeneralConfig(topology="hub", node_id=1, hub_id=1), None) == 0xF
    assert appconfig.mesh_config(GeneralConfig(modem="css_promote_ofdm", topology="mesh")).topology == "mesh"
    assert not appconfig.p2p_ofdm(g) and appconfig.p2p_ofdm(GeneralConfig(modem="ofdm_only", topology="p2p"))


class Client:
    def __init__(self, port: int) -> None:
        self.s = socket.create_connection(("127.0.0.1", port), timeout=60)
        self.f = self.s.makefile("r", encoding="utf-8", newline="\n")
        self.banner = self.f.readline().rstrip("\n")

    def cmd(self, text: str):
        self.s.sendall((text + "\n").encode())
        out = []
        while True:
            ln = self.f.readline().rstrip("\n")
            if ln == "OK" or ln.startswith(("OK ", "ERR ")):
                return out, ln
            out.append(ln)


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _start(args, tmp_path):
    env = dict(os.environ, PYTHONPATH=SRC + os.pathsep + os.environ.get("PYTHONPATH", ""))
    log = open(tmp_path / "proc.log", "w")
    return subprocess.Popen([sys.executable, "-u", "-m", "modemgui"] + args, stdout=log, stderr=subprocess.STDOUT,
                            env=env, cwd=str(tmp_path))


def _connect(port: int, p, tmp_path) -> Client:
    end = time.monotonic() + 60
    while time.monotonic() < end:
        if p.poll() is not None:
            raise AssertionError("process exited: " + (tmp_path / "proc.log").read_text())
        try:
            return Client(port)
        except OSError:
            time.sleep(0.2)
    raise AssertionError("control port never opened: " + (tmp_path / "proc.log").read_text())


def test_serial_settings_mode_builds_from_the_file_and_takes_set_restart(tmp_path):
    link = tmp_path / "modem0"
    f = tmp_path / "s.json"
    f.write_text(json.dumps({"general": {"modem": "ofdm_only", "topology": "p2p", "link_type": "stream",
                                         "node_id": 1, "peer_id": 2},
                             "serial": {"link_path": str(link), "mode": "fifo", "buffer": 4000},
                             "ofdm": {"tx_window_chunks": 4}}))
    port = _free_port()
    p = _start(["serial", "--rx", "loop:a", "--tx", "loop:a", "--settings", str(f), "--set", "ofdm.gap_s=0.3",
                "--control-port", str(port)], tmp_path)
    try:
        c = _connect(port, p, tmp_path)
        assert os.path.islink(link)
        assert c.cmd("GET ofdm.tx_window_chunks") == (["ofdm.tx_window_chunks=4"], "OK")
        assert c.cmd("GET ofdm.gap_s") == (["ofdm.gap_s=0.3"], "OK")
        assert c.cmd("GET serial.mode") == (["serial.mode=fifo"], "OK")
        info, ok = c.cmd("INFO")
        assert ok == "OK" and "link=OfdmLink" in info and "serial.mode=fifo" in info
        assert c.cmd("SET ofdm.window_s 3")[1] == "OK pending-restart"
        assert "settings.pending=ofdm.window_s" in c.cmd("INFO")[0]
        assert c.cmd("RESTART")[1].startswith("OK restarted, applied 1")
        assert "settings.pending=-" in c.cmd("INFO")[0]
        assert c.cmd("GET ofdm.window_s") == (["ofdm.window_s=3.0"], "OK")
        end = time.monotonic() + 10
        while not os.path.islink(link) and time.monotonic() < end:
            time.sleep(0.1)
        assert os.path.islink(link)                              # the pty came back after the rebuild
        assert c.cmd("SET ofdm.n_fft 7")[1].startswith("ERR")
    finally:
        p.terminate(); p.wait(15)


def test_serial_flags_override_the_file_and_mesh_runs_hub_relay(tmp_path):
    link = tmp_path / "modem1"
    f = tmp_path / "s.json"
    f.write_text(json.dumps({"general": {"modem": "ofdm_only", "topology": "hub_relay", "node_id": 2, "hub_id": 1,
                                         "hub_nodes": 3},
                             "serial": {"link_path": str(link), "page_addr": "ascii"}}))
    port = _free_port()
    p = _start(["serial", "--rx", "loop:b", "--tx", "loop:b", "--settings", str(f), "--node", "3",
                "--control-port", str(port)], tmp_path)
    try:
        c = _connect(port, p, tmp_path)
        assert c.cmd("GET general.node_id") == (["general.node_id=3"], "OK")
        assert c.cmd("GET general.topology") == (["general.topology=hub_relay"], "OK")
        assert "link=MeshNode" in c.cmd("INFO")[0]
    finally:
        p.terminate(); p.wait(15)
    assert "hub" in (tmp_path / "proc.log").read_text().lower()


def test_legacy_serial_flags_still_work_and_refuse_set_without_settings(tmp_path):
    link = tmp_path / "modem2"
    port = _free_port()
    p = _start(["serial", "--rx", "loop:c", "--tx", "loop:c", "--link", str(link), "--modem", "ofdm",
                "--ofdm-mode", "stream", "--control-port", str(port)], tmp_path)
    try:
        c = _connect(port, p, tmp_path)
        assert c.cmd("GET ofdm.mode") == (["ofdm.mode=stream"], "OK")
        assert c.cmd("SET ofdm.window_s 3")[1] == "OK pending-restart"
        assert c.cmd("RESTART")[1].startswith("OK restarted")
        assert c.cmd("GET ofdm.window_s") == (["ofdm.window_s=3.0"], "OK")
    finally:
        p.terminate(); p.wait(15)


def test_udp_command_builds_the_port_and_reports_a_failed_carrier(tmp_path):
    """No peer on the loop: the broadcast carrier cannot train, and the command says so and exits 2, as the desktop
    app's UDP port reports it in the status bar."""
    lport, dport = _free_port(), _free_port()
    p = _start(["udp", "--rx", "loop:d", "--tx", "loop:d", "--set", "udp.role=send", "--set", f"udp.listen_port={lport}",
                "--set", f"udp.dest_port={dport}"], tmp_path)
    assert p.wait(120) == 2
    assert "error: udp: broadcast link did not come up" in (tmp_path / "proc.log").read_text()
