"""The three non-audio I/O types: libsdr local (rtlsdr: / rtl_fm), GNU Radio local and remote (gr:).

libsdr: a fake rtl_fm (a Python script that records its argv and writes a 1 kHz tone as s16le) stands
in for the dongle, so the command line is checked against the laptop link's proven pipeline and the
samples are checked end to end through AudioPipe.  GNU Radio: the real gr_rf_medium.py when GNU
Radio is installed (two pipes = two nodes, mix-minus), else skipped; the audio <-> I/Q adaptation is
also checked on test_iq's LoopMedium, which needs no GNU Radio.
"""
import json
import os
import socket
import stat
import sys
import textwrap
import time

import numpy as np
import pytest

from modemgui.audio import AudioError, AudioPipe, Registry, StreamSpec
from modemgui.audio import gr_backend, rtlsdr_backend
from modemgui.engine import iotype
from modemgui.engine.modemcfg import OutputConfig

FS = 48000


def _tone_level(x, f, fs=FS):
    """Amplitude of the f Hz component (single-bin DFT over whole cycles)."""
    n = (len(x) // int(fs / f)) * int(fs / f)
    x = np.asarray(x[:n], float)
    k = np.exp(-2j * np.pi * f * np.arange(n) / fs)
    return 2 * abs(np.dot(x, k)) / n


def _free_base(nodes=2):
    """A base port with ``nodes`` free ports after it."""
    for _ in range(50):
        s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close()
        if p + nodes < 65500 and all(not gr_backend._port_listening(q) for q in range(p, p + nodes)):
            return p
    pytest.skip("no free port run")


# -- libsdr / RTL-SDR -------------------------------------------------------------------------

@pytest.fixture
def fake_rtl_fm(tmp_path, monkeypatch):
    argv_file = tmp_path / "argv.json"
    script = tmp_path / "rtl_fm"
    script.write_text(textwrap.dedent(f"""\
        #!{sys.executable}
        import json, sys, time
        import numpy as np
        json.dump(sys.argv[1:], open({str(argv_file)!r}, "w"))
        rate = int(sys.argv[sys.argv.index("-r") + 1])
        sys.stderr.write("Found 1 device(s): fake\\n"); sys.stderr.flush()
        n, i = rate // 50, 0
        while True:
            t = (i + np.arange(n)) / rate
            y = (0.25 * np.sin(2 * np.pi * 1000 * t) * 32767).astype("<i2")
            try:
                sys.stdout.buffer.write(y.tobytes()); sys.stdout.buffer.flush()
            except BrokenPipeError:
                break
            i += n
            time.sleep(n / rate)
        """))
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv(rtlsdr_backend.RTL_FM_ENV, str(script))
    return argv_file


def test_rtlsdr_address_round_trip():
    a = rtlsdr_backend.address(100e6, 8.7)
    assert a == "rtlsdr:100M,g=8.7"
    o = rtlsdr_backend.parse_dev(a.split(":", 1)[1])
    assert o["freq"] == 100e6 and o["gain"] == 8.7 and o["capture"] == "240k"
    assert rtlsdr_backend.parse_dev("433.92M,g=0,p=-3,d=1,s=900k") == \
        {"freq": 433.92e6, "gain": 0.0, "ppm": -3, "device": 1, "capture": "900k"}
    for bad in ("", "abc", "5", "100M,x=1", "100M,g", "100M,g=hi", "100M,s=9M"):
        with pytest.raises(AudioError):
            rtlsdr_backend.parse_dev(bad)


def test_rtlsdr_command_is_the_laptop_link_pipeline():
    # m6600 ~/rtlfm_pulse.sh: rtl_fm -f 100M -M fm -s 240k -r 48k -E deemp -g 8.7
    cmd = rtlsdr_backend.command("100M,g=8.7", 48000)
    assert cmd == ["rtl_fm", "-d", "0", "-f", "100000000", "-M", "fm", "-s", "240k", "-r", "48000",
                   "-E", "deemp", "-g", "8.7", "-"]
    assert "-g" not in rtlsdr_backend.command("100M,g=0", 48000)      # 0 = tuner AGC


def test_rtlsdr_unavailable_without_rtl_fm(monkeypatch, tmp_path):
    monkeypatch.setenv(rtlsdr_backend.RTL_FM_ENV, str(tmp_path / "nope"))
    ok, why = rtlsdr_backend.RtlsdrConnector().available()
    assert not ok and "rtl_fm" in why
    assert iotype.availability("libsdr", "local") == (False, why)
    with pytest.raises(AudioError, match="rtl_fm"):
        iotype.resolve(OutputConfig(io_type="libsdr"), None, "null:")


def test_rtlsdr_is_receive_only(fake_rtl_fm):
    reg = Registry(plugins=False)
    with pytest.raises(AudioError, match="receive only"):
        reg.open_sink("rtlsdr:100M", StreamSpec(FS, 1024))
    with pytest.raises(AudioError):
        reg.open_source("rtlsdr:100M", StreamSpec(FS, 1024, iq=True))


def test_rtlsdr_source_end_to_end_through_the_pipe(fake_rtl_fm):
    pipe = AudioPipe(Registry(plugins=False), StreamSpec(FS, 1024))
    pipe.open("rtlsdr:100.5M,g=12.5", "null:")
    pipe.start()
    try:
        time.sleep(1.0)
        x, _ = pipe.history()
    finally:
        pipe.close()
    argv = json.load(open(fake_rtl_fm))
    assert argv[argv.index("-f") + 1] == "100500000" and argv[argv.index("-g") + 1] == "12.5"
    assert argv[argv.index("-s") + 1] == "240k" and "deemp" in argv
    assert len(x) > FS // 2
    assert _tone_level(x[-FS // 4:], 1000) == pytest.approx(0.25, rel=0.05)


def test_rtlsdr_dead_dongle_reports_rtl_fm_stderr(tmp_path, monkeypatch):
    script = tmp_path / "rtl_fm"
    script.write_text("#!/bin/sh\necho 'No supported devices found.' >&2\nexit 1\n")
    script.chmod(0o755)
    monkeypatch.setenv(rtlsdr_backend.RTL_FM_ENV, str(script))
    src = Registry(plugins=False).open_source("rtlsdr:100M", StreamSpec(FS, 1024))
    src.start(lambda x: None)
    for _ in range(50):
        if src.finished:
            break
        time.sleep(0.05)
    src.stop()
    assert src.finished and "No supported devices found" in src.error


def test_iotype_libsdr_rx_on_dongle_tx_on_front_page(fake_rtl_fm):
    out = OutputConfig(io_type="libsdr", sdr_freq_mhz=100.0, sdr_gain_db=8.7)
    assert iotype.resolve(out, "sd:4", "sd:2") == ("rtlsdr:100M,g=8.7", "sd:2")
    out.location = "remote"
    assert iotype.availability("libsdr", "remote")[0] is False


# -- GNU Radio: adaptation on a fake medium (no GNU Radio needed) -----------------------------

def test_gr_connector_carries_audio_as_i_and_reads_real_part():
    from test_iq import LoopMedium
    med = LoopMedium(fs=FS, block=960)                 # hears its own TX, like --self-hear 1
    try:
        pipe = AudioPipe(Registry(plugins=False), StreamSpec(FS, 960))
        addr = f"gr:127.0.0.1:{med.port}"
        pipe.open(addr, addr)
        pipe.start()
        time.sleep(0.3)
        t = np.arange(FS) / FS
        tone = (0.3 * np.sin(2 * np.pi * 1500 * t)).astype(np.float32)
        pipe.play(tone)
        assert pipe.wait_tx(5)
        time.sleep(0.8)
        x, _ = pipe.history()
        pipe.close()
    finally:
        med.close()
    assert x.dtype == np.float32                       # an audio session, not I/Q
    on = np.flatnonzero(np.abs(x) > 0.01)
    assert len(on) > 0.9 * FS
    got = x[on[0]:on[0] + FS // 2]
    assert _tone_level(got, 1500) == pytest.approx(0.3, rel=0.02)


def test_gr_connector_refuses_iq_session():
    with pytest.raises(AudioError, match="audio device"):
        Registry(plugins=False).open_source("gr:127.0.0.1:5601", StreamSpec(200000, 2000, iq=True))
    with pytest.raises(AudioError, match="iq:"):                  # the connector refuses it too
        gr_backend.GrConnector().open_source("127.0.0.1:5601", StreamSpec(200000, 2000, iq=True))


def test_iotype_gnuradio_remote_addresses():
    out = OutputConfig(io_type="gnuradio", location="remote", host="10.0.0.7", port=5602)
    assert iotype.resolve(out, "sd:1", "sd:2") == ("gr:10.0.0.7:5602", "gr:10.0.0.7:5602")
    out.gr_format = "sc16"
    assert iotype.resolve(out, None, None)[0] == "gr:10.0.0.7:5602/sc16"
    assert iotype.availability("gnuradio", "remote") == (True, "")
    assert iotype.resolve(OutputConfig(), "sd:1", "sd:2") == ("sd:1", "sd:2")    # audio untouched


def test_local_medium_missing_script_says_why(monkeypatch, tmp_path):
    monkeypatch.setenv(gr_backend.MEDIUM_ENV, str(tmp_path / "missing.py"))
    monkeypatch.setattr(gr_backend, "medium_script", lambda: None)
    ok, why = iotype.availability("gnuradio", "local")
    assert not ok and "gr_rf_medium.py" in why


# -- GNU Radio: the real medium ---------------------------------------------------------------

@pytest.fixture
def real_medium(tmp_path, monkeypatch):
    ok, why = gr_backend.local_available()
    if not ok:
        pytest.skip(f"local GNU Radio medium unavailable: {why}")
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    base = _free_base(2)
    yield base
    m = gr_backend._LOCAL.pop(base, None)
    if m is not None:
        m.stop()


def test_local_medium_starts_once_and_is_shared(real_medium):
    base = real_medium
    out = OutputConfig(io_type="gnuradio", location="local", gr_base_port=base, gr_node=0, gr_nodes=2)
    rx, tx = iotype.resolve(out, None, None, FS)
    assert rx == tx == f"gr:127.0.0.1:{base}"
    m = gr_backend._LOCAL[base]
    pid = m.proc.pid
    rec = m.running()
    assert rec["pid"] == pid and int(rec["samp_rate"]) == FS and len(rec["ports"]) == 2
    # a second GUI (a fresh LocalMedium in another process, same state dir) joins, never respawns
    other = gr_backend.LocalMedium(2, base, FS)
    assert other.ensure() == "" and other.proc is None
    assert gr_backend.LocalMedium(2, base, 44100).ensure().startswith("a GNU Radio medium already runs")
    out.gr_node = 1
    assert iotype.resolve(out, None, None, FS)[0] == f"gr:127.0.0.1:{base + 1}"
    assert gr_backend._LOCAL[base].proc.pid == pid
    m.stop()
    for _ in range(50):
        if m.running() is None:
            break
        time.sleep(0.1)
    assert m.running() is None


def test_two_nodes_hear_each_other_on_the_real_medium(real_medium):
    """Node 0 plays 1 kHz, node 1 plays 2 kHz: each hears only the other (mix-minus, gain 1)."""
    base = real_medium
    m = gr_backend.ensure_local_medium(2, base, FS)
    pipes = []
    try:
        for node in (0, 1):
            p = AudioPipe(Registry(plugins=False), StreamSpec(FS, 960))
            a = m.address(node)
            p.open(a, a)
            p.start()
            pipes.append(p)
        time.sleep(1.0)
        t = np.arange(3 * FS) / FS
        pipes[0].play((0.3 * np.sin(2 * np.pi * 1000 * t)).astype(np.float32))
        pipes[1].play((0.3 * np.sin(2 * np.pi * 2000 * t)).astype(np.float32))
        assert pipes[0].wait_tx(10) and pipes[1].wait_tx(10)
        time.sleep(1.2)
        heard = [p.history()[0] for p in pipes]
    finally:
        for p in pipes:
            p.close()
    for me, (mine, theirs) in enumerate(((1000, 2000), (2000, 1000))):
        x = heard[me]
        on = np.flatnonzero(np.abs(x) > 0.05)
        assert len(on) > 2 * FS, f"node {me} heard {len(on)} samples"
        seg = x[on[0] + FS // 2:on[0] + 2 * FS]          # skip the lead-in, stay inside the 3 s burst
        assert _tone_level(seg, theirs) == pytest.approx(0.3, rel=0.05)
        assert _tone_level(seg, mine) < 0.003           # own TX >= 40 dB down


# -- the GUI -----------------------------------------------------------------------------------

@pytest.fixture
def win(qtbot, tmp_path):
    pytest.importorskip("PySide6")
    from PySide6.QtCore import QSettings
    from modemgui.engine import Session
    from modemgui.ui.main_window import MainWindow
    st = QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat)
    w = MainWindow(Session(Registry()), st)
    qtbot.addWidget(w)
    w.show()
    yield w
    if w.session.is_open:
        w.session.close()


def _pick(win, key):
    win.column.io_type.setCurrentIndex(win.column.io_type.findData(key))


def test_gui_io_type_picker_drives_output_settings(win):
    for key in ("gnuradio", "libsdr", "audio"):
        i = win.column.io_type.findData(key)
        assert win.column.io_type.model().item(i).isEnabled()
        assert "not available" not in win.column.io_type.itemText(i)
        _pick(win, key)
        assert win.app.output.io_type == key
    _pick(win, "gnuradio")
    win.app.output.location = "remote"; win.app.output.host = "10.1.2.3"; win.app.output.port = 5603
    win.io.show_io_type()
    assert win.io.addresses() == ("gr:10.1.2.3:5603", "gr:10.1.2.3:5603")
    assert "10.1.2.3:5603" in win.io.route.text() and not win.io.route.isHidden()
    assert not win.io.rx.isEnabled() and not win.io.tx.isEnabled()
    win.app.output.io_type = "audio"; win._after_settings()        # Settings dialog path
    assert win.column.io_type.currentData() == "audio" and win.io.route.isHidden()


def test_gui_opens_libsdr_without_not_supported(win, fake_rtl_fm):
    _pick(win, "libsdr")
    assert "unavailable" not in win.io.route.text()
    win.io.select(None, "null:")
    win.io.toggle_open()
    try:
        assert win.session.is_open
        assert win.io.addresses()[0] == "rtlsdr:100M,g=8.7"
        time.sleep(0.6)
        x, _ = win.session.pipe.history()
        assert _tone_level(x[-FS // 4:], 1000) == pytest.approx(0.25, rel=0.05)
    finally:
        win.session.close()


def test_gui_opens_local_gnuradio(win, real_medium):
    base = real_medium
    _pick(win, "gnuradio")
    win.app.output.location = "local"; win.app.output.gr_base_port = base; win.app.output.gr_node = 1
    win.io.show_io_type()
    assert "unavailable" not in win.io.route.text()
    win.io.toggle_open()
    try:
        assert win.session.is_open
        assert gr_backend._LOCAL[base].running() is not None
    finally:
        win.session.close()


def test_gui_opens_remote_gnuradio(win, real_medium):
    """'Remote' is any reachable medium: here one started out of process on 127.0.0.1."""
    base = real_medium
    m = gr_backend.ensure_local_medium(2, base, FS)
    _pick(win, "gnuradio")
    win.app.output.location = "remote"; win.app.output.host = "127.0.0.1"; win.app.output.port = base + 1
    win.io.toggle_open()
    try:
        assert win.session.is_open
        time.sleep(1.0)
        st = json.load(open(m.out / "medium_stats.json"))
        assert any(p["node"] == 1 and p["connected"] for p in st["ports"])
    finally:
        win.session.close()


# -- a real modem link over the medium ---------------------------------------------------------

def test_ofdm_mesh_p2p_both_ways_over_local_gnuradio_medium(real_medium):
    """The GUI's p2p mesh node (ofdm_only, arq) on gr: addresses instead of loop: -- the same thing
    test_p2p_arq_both_ways proves on a loop bus, here through gr_rf_medium.py."""
    pytest.importorskip("scipy")
    from modemgui.engine import Session
    from modemgui.engine.mesh_node import MeshConfig, MeshNode
    from modemgui.engine.modemcfg import CssConfig, OfdmConfig
    m = gr_backend.ensure_local_medium(2, real_medium, FS)
    reg, nodes = Registry(plugins=False), {}
    try:
        for nid, peer, node in ((1, 2, 0), (2, 1, 1)):
            s = Session(reg, FS, 960)
            s.open(m.address(node), m.address(node))
            s.keyup_tone = False                                   # a wire-like channel: no PL lead
            n = MeshNode(s, MeshConfig(node_id=nid, phy_mode="ofdm_only", auto_link=True, beacon=False),
                         CssConfig(), OfdmConfig(channel="line"),
                         log=lambda msg, i=nid: print(f"[{i}] {msg}", flush=True))
            n.ring_dst_fn = lambda p=peer: p
            n.got = []
            n.on_data = lambda src, d, n=n: n.got.append((src, d))
            n.session_ = s
            nodes[nid] = n
        for n in nodes.values():
            n.start()
        pb = b"2->1 over GNU Radio " + bytes(range(40))
        assert nodes[2].send(1, pb)
        assert nodes[1].got == [(2, pb)]
        pa = b"1->2 over GNU Radio \x00\xff"
        assert nodes[1].send(2, pa)
        assert nodes[2].got == [(1, pa)]
    finally:
        for n in nodes.values():
            n.stop()
            n.session_.close()
