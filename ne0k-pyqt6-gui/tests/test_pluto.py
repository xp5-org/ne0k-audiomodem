"""pluto: connector against a fake libiio: address keys, board setup, resampling, TX keying, unavailable reasons,
and the session building the TX gate from the sink's hint."""
import threading
import time

import numpy as np
import pytest

from modemgui.audio import AudioError, Registry, StreamSpec
from modemgui.audio import pluto_backend as pb
from modemgui.engine import Session, TxRule

IQ200 = StreamSpec(200000, 1024, iq=True)


class FakeIio(pb.IioDriver):
    """An AD936x that remembers attributes, rounds the rate like a board without a FIR, and plays ``rx_gen``."""

    def __init__(self, devices=(pb.PHY, pb.RXDEV, pb.TXDEV), rx_gen=None, min_rate=2.083e6, uris=()):
        self.devices, self.rx_gen, self.min_rate, self.uris = set(devices), rx_gen, min_rate, list(uris)
        self.attrs, self.writes, self.pushed, self.enabled = {}, [], [], set()
        self.rx_pos = 0
        self.opened = self.closed = 0
        self.fail_open = None

    def version(self):
        return (0, 26)

    def scan(self):
        return self.uris

    def open(self, uri):
        if self.fail_open:
            raise AudioError(self.fail_open)
        self.opened += 1
        return {"uri": uri}

    def close(self, ctx):
        self.closed += 1

    def has_device(self, ctx, dev):
        return dev in self.devices

    def write_attr(self, ctx, dev, chan, output, attr, value):
        if attr == "sampling_frequency":
            value = str(max(float(value), self.min_rate))
        self.attrs[(dev, chan, output, attr)] = str(value)
        self.writes.append((chan, attr, str(value)))

    def read_attr(self, ctx, dev, chan, output, attr):
        return self.attrs[(dev, chan, output, attr)]

    def enable(self, ctx, dev, chan, output):
        self.enabled.add((dev, chan, output))

    def create_buffer(self, ctx, dev, nsamples):
        return {"dev": dev, "n": nsamples}

    def refill(self, buf):
        time.sleep(0.002)
        n = buf["n"]
        x = self.rx_gen(self.rx_pos, n) if self.rx_gen else np.zeros(n, np.complex64)
        self.rx_pos += n
        v = np.empty(2 * n, np.int16)
        v[0::2] = np.round(x.real * pb.RX_FS)
        v[1::2] = np.round(x.imag * pb.RX_FS)
        return v.tobytes()

    def push(self, buf, data):
        assert len(data) == buf["n"] * 4
        self.pushed.append(data)

    def cancel(self, buf):
        pass

    def destroy_buffer(self, buf):
        pass

    def powerdown(self):
        return self.attrs[(pb.PHY, "altvoltage1", True, "powerdown")]


@pytest.fixture
def fake():
    f = FakeIio()
    pb.set_driver(f)
    yield f
    pb.set_driver(None)


def reg():
    r = Registry(builtins=False, plugins=False)
    r.add(pb.PlutoConnector())
    return r


# -- address and rate --------------------------------------------------------------

def test_address_keys():
    o = pb.parse_dev("ip:192.168.2.1,f=915M,atten=20,ant=2.5,region=us-15.249,gain=agc,occ=150k")
    assert o["uri"] == "ip:192.168.2.1" and o["f"] == 915e6 and o["atten"] == 20 and o["occ"] == 150e3
    assert o["gain"] == "agc" and o["region"] == "us-15.249" and o["pout"] == 7.0


@pytest.mark.parametrize("bad,msg", [
    ("ip:1.2.3.4", "f=FREQ is required"), ("f=915M", "want pluto:URI"), ("auto,f=915M,foo=1", "unknown option"),
    ("auto,f=10M", "outside the AD936x"), ("auto,f=915M,atten=95", "outside 0..89.75"),
    ("auto,f=915M,gain=agc,fs_dbm=-10", "manual gain"), ("auto,f=9x5M", "bad f"),
])
def test_address_errors(bad, msg):
    with pytest.raises(AudioError, match=msg):
        pb.parse_dev(bad)


def test_hw_rate_is_an_integer_multiple_over_the_floor():
    assert pb.hw_rate(200000, None) == (2200000, 11)
    assert pb.hw_rate(48000, None) == (2112000, 44)
    assert pb.hw_rate(1000000, None) == (3000000, 3)
    assert pb.hw_rate(200000, 600e3) == (600000, 3)
    with pytest.raises(AudioError, match="integer multiple"):
        pb.hw_rate(200000, 650e3)


# -- resampler ----------------------------------------------------------------------

def chunks(x, sizes):
    i = 0
    for s in sizes:
        yield x[i:i + s]
        i += s


def test_interp_then_decim_round_trip_in_odd_chunks():
    k, fs = 11, 200000
    t = np.arange(20000) / fs
    x = (0.5 * np.exp(2j * np.pi * 31e3 * t)).astype(np.complex64)
    up, dn = pb.Interp(k), pb.Decim(k)
    sizes = [1, 999, 1024, 3, 5000, 12973]
    y = np.concatenate([dn(up(c)) for c in chunks(x, sizes)])
    assert len(y) == len(x)
    d = 2 * (len(pb.lowpass(k)) - 1) // 2 // k             # two linear-phase FIRs, (n - 1) / 2 hw samples each
    err = y[2000 + d:2000 + d + 10000] - x[2000:12000]
    assert np.sqrt(np.mean(np.abs(err) ** 2)) < 2e-3


def test_decim_rejects_out_of_band():
    k, hw = 11, 2.2e6
    t = np.arange(220000) / hw
    inband = pb.Decim(k)(np.exp(2j * np.pi * 40e3 * t).astype(np.complex64))[2000:]
    alias = pb.Decim(k)(np.exp(2j * np.pi * 150e3 * t).astype(np.complex64))[2000:]   # folds to -50 kHz
    assert abs(np.mean(np.abs(inband)) - 1.0) < 0.01
    assert 20 * np.log10(np.sqrt(np.mean(np.abs(alias) ** 2))) < -50


# -- unavailable reasons ------------------------------------------------------------------

def test_no_libiio_is_a_clear_reason():
    pb.set_driver(None, "libiio not found: install libiio 0.x")
    try:
        r = reg()
        ok, why = r.status()["pluto"]
        assert not ok and "libiio not found" in why
        with pytest.raises(AudioError, match="unavailable: libiio not found"):
            r.open_sink("pluto:auto,f=915M", IQ200)
    finally:
        pb.set_driver(None)


def test_no_device_and_not_an_ad936x(fake):
    fake.fail_open = "pluto: no device at ip:192.168.2.1: Connection refused"
    with pytest.raises(AudioError, match="Connection refused"):
        reg().open_sink("pluto:ip:192.168.2.1,f=915M", IQ200)
    fake.fail_open = None
    fake.devices.discard(pb.PHY)
    with pytest.raises(AudioError, match="not an AD936x board"):
        reg().open_sink("pluto:ip:192.168.2.1,f=915M", IQ200)
    assert fake.closed == fake.opened


def test_auto_without_a_pluto(fake):
    with pytest.raises(AudioError, match="scan found no PlutoSDR"):
        reg().open_sink("pluto:auto,f=915M", IQ200)
    fake.uris = [("usb:1.4.5", "0456:b673 (Analog Devices Inc. PlutoSDR (ADALM-PLUTO)), serial=104473")]
    s = reg().open_sink("pluto:auto,f=915M", IQ200)
    assert s.b.uri == "usb:1.4.5"
    s.stop()


def test_audio_session_refused(fake):
    with pytest.raises(AudioError, match="audio device; this session needs an audio device|I/Q"):
        reg().open_sink("pluto:auto,f=915M", StreamSpec(48000, 1024))


def test_rate_readback_mismatch(fake):
    with pytest.raises(AudioError, match="FIR filter"):
        reg().open_sink("pluto:ip:x,f=915M,hw=600k", IQ200)


# -- board setup and streaming --------------------------------------------------------------

def test_board_setup_writes(fake):
    s = reg().open_sink("pluto:ip:x,f=915M,rxf=916M,atten=25,gain=30", IQ200)
    a = fake.attrs
    assert a[(pb.PHY, "altvoltage1", True, "frequency")] == "915000000"
    assert a[(pb.PHY, "altvoltage0", True, "frequency")] == "916000000"
    assert float(a[(pb.PHY, "voltage0", False, "sampling_frequency")]) == 2.2e6
    assert a[(pb.PHY, "voltage0", True, "hardwaregain")] == "-25.00"
    assert a[(pb.PHY, "voltage0", False, "gain_control_mode")] == "manual"
    assert float(a[(pb.PHY, "voltage0", False, "hardwaregain")]) == 30
    assert fake.powerdown() == "1"                         # nothing on air at open
    h = s.tx_gate_hint
    assert h["centre_hz"] == 915e6 and h["bw_hz"] == 200000 and h["eirp_dbm"] == pytest.approx(7 - 25 + 3)
    assert h["rx_fs_dbm"] is None and h["burst_tail_s"] > 0
    s.stop()
    assert fake.closed == 1


def test_source_and_sink_share_one_board(fake):
    r = reg()
    src = r.open_source("pluto:ip:x,f=915M", IQ200)
    snk = r.open_sink("pluto:ip:x,f=915M", IQ200)
    assert src.b is snk.b and fake.opened == 1
    snk.stop()
    assert fake.closed == 0
    src.stop()
    assert fake.closed == 1


def test_rx_decimates_a_tone(fake):
    hw = 2.2e6
    fake.rx_gen = lambda i0, n: (0.25 * np.exp(2j * np.pi * 20e3 * (i0 + np.arange(n)) / hw)).astype(np.complex64)
    src = reg().open_source("pluto:ip:x,f=915M", IQ200)
    got, done = [], threading.Event()

    def on(b):
        got.append(b)
        if sum(map(len, got)) > 20000:
            done.set()
    src.start(on)
    assert done.wait(10)
    src.stop()
    y = np.concatenate(got)[1000:17384]
    f = np.fft.fftfreq(len(y), 1 / 200000)[np.argmax(np.abs(np.fft.fft(y)))]
    assert abs(f - 20e3) < 50 and abs(np.mean(np.abs(y)) - 0.25) < 0.01
    assert (pb.RXDEV, "voltage0", False) in fake.enabled


def test_tx_keys_only_for_signal(fake):
    snk = reg().open_sink("pluto:ip:x,f=915M,unkey=0.02", IQ200)
    snk._buf = {"dev": pb.TXDEV, "n": snk.b.nblock * snk.b.k}
    snk._int = pb.Interp(snk.b.k)
    clk = [0.0]
    slept = []
    snk.clock = lambda: clk[0]
    snk.sleep = lambda dt: (slept.append(dt), clk.__setitem__(0, clk[0] + dt))
    queue = [0] * 3 + [1] * 2 + [0] * 5
    snk._pull = lambda n: np.full(n, 0.5 * queue.pop(0), np.complex64)
    dl, q = clk[0], 0
    for _ in range(3):
        dl, q = snk.step(dl, q)
    assert not fake.pushed and fake.powerdown() == "1" and len(slept) == 3
    dl, q = snk.step(dl, q)
    assert fake.powerdown() == "0" and len(fake.pushed) == 1
    v = np.frombuffer(fake.pushed[0], "<i2")
    assert np.mean(v[-2000::2]) == pytest.approx(0.5 * pb.TX_FS, rel=0.01)   # settled I level after the FIR
    dl, q = snk.step(dl, q)
    blocks = snk.b.unkey_blocks()                                  # 20 ms at 2000-sample blocks = 2
    for _ in range(blocks):
        dl, q = snk.step(dl, q)
    assert fake.powerdown() == "1" and len(fake.pushed) == 2 + blocks
    dl, q = snk.step(dl, q)
    assert len(fake.pushed) == 2 + blocks                          # unkeyed again: nothing pushed
    snk.stop()


# -- session: the gate from the hint -------------------------------------------------------------

def open_session(addr, region=""):
    s = Session(reg(), rate=200000, block=1024, iq=True)
    s.tx_region = region
    s.open(None, addr)
    return s


def test_session_needs_a_region_for_rf(fake, monkeypatch):
    monkeypatch.delenv("MODEMGUI_TX_REGION", raising=False)
    with pytest.raises(AudioError, match="needs a TX region"):
        open_session("pluto:ip:x,f=915M")
    assert fake.closed == fake.opened


def test_session_refuses_over_power_with_the_fix(fake):
    with pytest.raises(AudioError, match=r"TX refused: .*add 11.2 dB attenuation"):
        open_session("pluto:ip:x,f=915M,atten=0,region=us-15.249")


def test_session_refuses_off_band(fake):
    with pytest.raises(AudioError, match="not inside any sub-band"):
        open_session("pluto:ip:x,f=915M,region=eu-srd,atten=40")


def test_session_installs_the_gate_and_reports_the_plan(fake):
    s = open_session("pluto:ip:x,f=869.525M,region=eu-srd,atten=40")
    try:
        assert s.tx_gate is not None and s.pipe.tx_gate is s.tx_gate
        assert s.tx_gate.plan.sub_band.id == "h1.5" and s.tx_gate.tail_s > 0
        assert s.pipe._tx_guard == pytest.approx(0.02)
        ev = [e for e in s.drain() if isinstance(e, TxRule)]
        assert ev and ev[0].kind == "plan" and "eu-srd/h1.5" in ev[0].message and "duty 10 %" in ev[0].message
        assert "duty 10 %/3600 s: 0.00 of 342.00 s used" in s.tx_rules_status()
    finally:
        s.close()


def test_session_region_setting_when_address_has_none(fake):
    s = open_session("pluto:ip:x,f=915M,atten=40", region="us-15.249")
    try:
        assert s.tx_gate.plan.ruleset.id == "us-15.249"
    finally:
        s.close()


def test_lbt_offered_only_with_rx_calibration(fake):
    with pytest.raises(AudioError, match="channel sense"):
        open_session("pluto:ip:x,f=922M,region=jp-arib,atten=40")
    s = Session(reg(), rate=200000, block=1024, iq=True)
    s.open("pluto:ip:x,f=922M,region=jp-arib,atten=40,gain=40,fs_dbm=-30",
           "pluto:ip:x,f=922M,region=jp-arib,atten=40,gain=40,fs_dbm=-30")
    try:
        assert s.tx_gate.sense is not None and s.pipe.rx_block_hooks
        assert s.tx_gate.plan.access.lbt is not None
    finally:
        s.close()
