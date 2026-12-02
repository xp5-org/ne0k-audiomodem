# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""TX rules on transmitters other than pluto: the ``;rf:`` suffix and the session RF setting, audio/rfhint.py.

Covers a sample sink that cannot know what is behind it, ``null:`` standing in for ``sd:`` into an FM exciter
such as the AD9850, a real ``iq:`` socket standing in for a local or remote GNU Radio flowgraph, and a fake
libsdr-style connector that describes its own radio with make_hint.
"""
import socket
import threading
import time

import numpy as np
import pytest

from modemgui.audio import AudioError, Registry, StreamSpec, rfhint
from modemgui.audio.base import SINK, Connector, DeviceInfo, Sink
from modemgui.audio import file_backend as fb, iq_backend as ib
from modemgui.engine import Session, TxRule

AUDIO = StreamSpec(rate=48000, block=1024)
IQ = StreamSpec(rate=200000, block=1024, iq=True)


# -- parsing ---------------------------------------------------------------------------

def test_split():
    assert rfhint.split("sd:3;rf:f=1.4M,mod=fm") == ("sd:3", "f=1.4M,mod=fm")
    assert rfhint.split("gr:h:52001/sc16") == ("gr:h:52001/sc16", "")
    assert rfhint.split(None) == (None, "")
    assert rfhint.split("sd:name=a;b;rf:f=1M") == ("sd:name=a;b", "f=1M")


def test_parse_keys_and_suffixes():
    o = rfhint.parse("f=915M,mod=fm,dev=5k,af=3k,pout=10,ant=2,loss=1,atten=3,region=us-15.249,fs_dbm=-30,"
                     "tail=0.02,hop=0,afa=1")
    assert o["f"] == 915e6 and o["dev"] == 5e3 and o["af"] == 3e3 and o["fs_dbm"] == -30 and o["afa"] is True
    assert rfhint.eirp_dbm(o) == pytest.approx(10 - 3 + 2 - 1)


@pytest.mark.parametrize("text,msg", [
    ("f=915X", "bad f"),
    ("f=", "want key=value"),
    ("f915M", "want key=value"),
    ("f=1M,f=2M", "given twice"),
    ("freq=915M", "unknown option 'freq'"),
    ("f=1M,mod=nbfm", "want one of iq, fm, am, ssb"),
    ("f=1M,dev=-5k", "out of range"),
    ("f=-1M", "out of range"),
    ("f=1M,eirp=10,pout=7", "not both"),
    ("f=1M,hop=yes", "want 0 or 1"),
    ("f=nan", "must be finite"),
    ("f=1M,eirp=inf", "must be finite"),
])
def test_parse_errors(text, msg):
    with pytest.raises(AudioError, match=msg):
        rfhint.parse(text)


def test_occupied_width_by_modulation():
    occ = lambda t, spec=AUDIO: rfhint.occupied_hz(rfhint.parse(t), spec)
    assert occ("mod=fm,dev=5k,af=3k") == 16e3            # Carson
    assert occ("mod=fm,dev=5k") == 2 * (5e3 + 24e3)      # af defaults to half the session rate
    assert occ("mod=am,af=3k") == 6e3
    assert occ("mod=ssb,af=2.7k") == 2.7e3
    assert occ("mod=fm,occ=12.5k") == 12.5e3
    assert occ("", IQ) == 200e3
    assert occ("occ=150k", IQ) == 150e3


@pytest.mark.parametrize("text,spec,msg", [
    ("mod=fm", AUDIO, "needs dev="),
    ("", AUDIO, "needs dev="),
    ("mod=iq", AUDIO, "mod=iq on an audio session"),
    ("mod=fm,dev=5k", IQ, "on an I/Q session"),
])
def test_occupied_width_errors(text, spec, msg):
    with pytest.raises(AudioError, match=msg):
        rfhint.occupied_hz(rfhint.parse(text), spec)


def test_hint_needs_centre_and_power():
    with pytest.raises(AudioError, match="f= is required"):
        rfhint.hint_from("mod=iq,eirp=0", IQ)
    with pytest.raises(AudioError, match="give eirp="):
        rfhint.hint_from("f=915M", IQ)
    h = rfhint.hint_from("f=915M,eirp=-3,region=us-15.249,tail=0.01", IQ)
    assert h == dict(centre_hz=915e6, bw_hz=200e3, eirp_dbm=-3.0, rx_fs_dbm=None, region="us-15.249", access="",
                     burst_tail_s=0.01, hopping=False, afa=False, channels="", hop_dwell_s=0.0, hop_seed=1)


# -- registry: any sink ----------------------------------------------------------------

def audio_reg():
    r = Registry(builtins=False, plugins=False)
    r.add(fb.NullConnector())
    return r


def test_registry_attaches_hint_to_a_plain_sink():
    k = audio_reg().open_sink("null:;rf:f=1.4M,mod=fm,dev=5k,af=3k,pout=10,region=lab-coax", AUDIO)
    assert k.tx_gate_hint["centre_hz"] == 1.4e6 and k.tx_gate_hint["bw_hz"] == 16e3
    assert k.tx_gate_hint["eirp_dbm"] == 10.0


def test_registry_without_suffix_leaves_sink_alone():
    k = audio_reg().open_sink("null:", AUDIO)
    assert not getattr(k, "tx_gate_hint", None)


def test_bad_suffix_refused_before_the_device_opens():
    opened = []

    class Probe(fb.NullConnector):
        name = "probe"

        def open_sink(self, dev_id, spec):
            opened.append(dev_id)
            return super().open_sink(dev_id, spec)

    r = Registry(builtins=False, plugins=False)
    r.add(Probe())
    with pytest.raises(AudioError, match="unknown option"):
        r.open_sink("probe:;rf:f=1M,frq=2", AUDIO)
    assert opened == []


def test_source_ignores_the_suffix():
    src = audio_reg().open_source("null:;rf:f=1M,eirp=0", AUDIO)
    assert src is not None


# -- a connector that describes its own radio, as a libsdr port of the AD9850 would --------

class FakeRadioSink(Sink):
    def __init__(self, spec):
        self.spec = spec
        self.tx_gate_hint = rfhint.make_hint(1.4e6, 16e3, -25.0, burst_tail_s=0.005)

    def start(self, pull):
        pass

    def stop(self):
        pass


class FakeRadio(Connector):
    name = "fakesdr"

    def list_devices(self):
        return [DeviceInfo(self.name, "0", "fake radio", SINK)]

    def open_source(self, dev_id, spec):
        raise AudioError("tx only")

    def open_sink(self, dev_id, spec):
        return FakeRadioSink(spec)


def radio_reg():
    r = Registry(builtins=False, plugins=False)
    r.add(FakeRadio())
    return r


def test_self_describing_sink_takes_only_override_keys():
    k = radio_reg().open_sink("fakesdr:0;rf:region=lab-coax,tail=0.05", AUDIO)
    assert k.tx_gate_hint["region"] == "lab-coax" and k.tx_gate_hint["burst_tail_s"] == 0.05
    assert k.tx_gate_hint["centre_hz"] == 1.4e6 and k.tx_gate_hint["eirp_dbm"] == -25.0
    with pytest.raises(AudioError, match="describes its own transmitter"):
        radio_reg().open_sink("fakesdr:0;rf:f=2M,eirp=0", AUDIO)


# -- session ----------------------------------------------------------------------------

def open_session(reg, tx, spec=AUDIO, tx_rf="", region=""):
    s = Session(reg, rate=spec.rate, block=spec.block, iq=spec.iq)
    s.tx_rf = tx_rf
    s.tx_region = region
    s.open(None, tx)
    return s


def plan_events(s):
    return [e.message for e in s.drain() if isinstance(e, TxRule) and e.kind == "plan"]


def test_session_gates_an_audio_sink_with_suffix(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(audio_reg(), "null:;rf:f=869.525M,mod=fm,dev=5k,af=3k,eirp=10,region=eu-srd")
    try:
        assert s.tx_gate is not None and s.pipe.tx_gate is s.tx_gate
        assert s.tx_gate.plan.sub_band.id == "h1.5"
        assert any("eu-srd/h1.5" in m for m in plan_events(s))
    finally:
        s.close()


def test_session_plain_audio_sink_has_no_rules(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(audio_reg(), "null:")
    try:
        assert s.tx_gate is None and s.tx_rules_status() == ""
    finally:
        s.close()


def test_session_rf_setting_for_a_sink_without_suffix(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(audio_reg(), "null:", tx_rf="f=915M,mod=fm,dev=5k,af=3k,eirp=-5", region="us-15.249")
    try:
        assert s.tx_gate.plan.ruleset.id == "us-15.249"
    finally:
        s.close()


def test_session_rf_from_environment(monkeypatch):
    monkeypatch.setenv("MODEMGUI_TX_RF", "f=915M,mod=fm,dev=5k,af=3k,eirp=-5,region=us-15.249")
    s = open_session(audio_reg(), "null:")
    try:
        assert s.tx_gate is not None
    finally:
        s.close()


def test_suffix_wins_over_setting(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(audio_reg(), "null:;rf:f=869.525M,mod=fm,dev=5k,af=3k,eirp=10,region=eu-srd",
                     tx_rf="f=915M,mod=fm,dev=5k,eirp=-5,region=us-15.249")
    try:
        assert s.tx_gate.plan.ruleset.id == "eu-srd"
    finally:
        s.close()


def test_session_rf_needs_region(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    monkeypatch.delenv("MODEMGUI_TX_REGION", raising=False)
    with pytest.raises(AudioError, match="needs a TX region"):
        open_session(audio_reg(), "null:;rf:f=1.4M,mod=fm,dev=5k,eirp=0")


def test_session_refuses_over_power_on_audio_fm(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    with pytest.raises(AudioError, match="TX refused"):
        open_session(audio_reg(), "null:;rf:f=915M,mod=fm,dev=5k,af=3k,pout=20,ant=3,region=us-15.249")


def test_self_describing_connector_gets_the_gate(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(radio_reg(), "fakesdr:0", region="lab-coax")
    try:
        assert s.tx_gate.plan.ruleset.id == "lab-coax" and s.tx_gate.tail_s == 0.005
    finally:
        s.close()


def test_duty_hold_on_an_audio_fm_sink(monkeypatch):
    """The gate holds a plain sound-card style sink exactly as it holds pluto: EU h1.4 is 0.1 % per hour."""
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    s = open_session(audio_reg(), "null:;rf:f=868.95M,mod=fm,dev=5k,af=3k,eirp=10,region=eu-srd")
    try:
        g = s.tx_gate
        assert g.plan.sub_band.id == "h1.4"
        assert g.request(5.0).action == "refuse"
    finally:
        s.close()


# -- a real iq: socket, as a local or remote GNU Radio flowgraph ---------------------------

class FakeMedium:
    """Accepts one node and sends it zeros at about real time, reading what it sends back."""

    def __init__(self, rate):
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.rate = rate
        self.stop = threading.Event()
        self.got = 0
        self.t = threading.Thread(target=self.run, daemon=True)
        self.t.start()

    def run(self):
        self.srv.settimeout(5)
        try:
            c, _ = self.srv.accept()
        except OSError:
            return
        c.settimeout(0.05)
        blk = np.zeros(2048, np.complex64).tobytes()
        while not self.stop.is_set():
            try:
                c.sendall(blk)
            except OSError:
                break
            try:
                self.got += len(c.recv(1 << 16))
            except socket.timeout:
                pass
            except OSError:
                break
            time.sleep(2048 / self.rate)
        c.close()

    def close(self):
        self.stop.set()
        self.srv.close()
        self.t.join(2)


def test_iq_socket_with_suffix_gets_the_gate(monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_RF", raising=False)
    m = FakeMedium(IQ.rate)
    r = Registry(builtins=False, plugins=False)
    r.add(ib.IqConnector())
    try:
        s = open_session(r, f"iq:127.0.0.1:{m.port};rf:f=915M,eirp=-3,region=us-15.249", spec=IQ)
        try:
            assert s.tx_gate is not None and s.tx_gate.plan.ruleset.id == "us-15.249"
            assert s.tx_gate.plan.station.bw_hz == 200e3
        finally:
            s.close()
    finally:
        m.close()


def test_sample_connectors_do_not_describe_themselves():
    """gr:, iq:, sd:, sdiq: carry samples only, so a hint must come from the user, never a default."""
    from modemgui.audio import gr_backend, sdiq_backend, sounddevice_backend
    for mod in (gr_backend, ib, sdiq_backend, sounddevice_backend, fb):
        src = open(mod.__file__).read()
        assert "tx_gate_hint =" not in src, mod.__name__
