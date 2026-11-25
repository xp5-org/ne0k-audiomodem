# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Command line for exercising the audio layer before any GUI exists.

    python -m modemgui devices                    what can I open?
    python -m modemgui monitor --rx pulse:        live level meter
    python -m modemgui play --tx sd:3 --tone 1500 send a tone
    python -m modemgui loopback --tx A --rx B     play a tone, check it is heard
    python -m modemgui selfloop --rx A --tx B     send text, decode it on the same pipe
    python -m modemgui serial --link /tmp/modem0 ...  pty + RTS/CTS handshake
    python -m modemgui native                     check the C libraries
    python -m modemgui iq-send --dev iq:H:P ...    complex OFDM (iq profile) over an I/Q socket
    python -m modemgui iq-recv --dev iq:H:P ...    ... and its receiver
    python -m modemgui iq-p2p --dev iq:H:P --role initiator|responder ...
                                                   probe -> BAT exchange, then a message each way
"""
from __future__ import annotations

import argparse
import json
import sys
import time

import numpy as np

from .audio import AudioError, AudioPipe, Registry, StreamSpec
from .audio.file_backend import read_wav
from .engine.selftest import _db, loopback, tone


def cmd_devices(a, reg: Registry) -> int:
    if a.json:
        print(json.dumps({
            "connectors": {n: {"available": ok, "reason": why,
                               "description": reg.connectors[n].description}
                           for n, (ok, why) in reg.status().items()},
            "devices": [{"address": d.address, "name": d.name, "kind": d.kind,
                         "default": d.default, "monitor": d.monitor,
                         "rate_hint": d.rate_hint} for d in reg.list_devices(a.kind)],
            "errors": reg.errors}, indent=2))
        return 0
    for n, (ok, why) in reg.status().items():
        print(f"[{n}] {'ok' if ok else 'UNAVAILABLE: ' + why}  - {reg.connectors[n].description}")
    for d in reg.list_devices(a.kind):
        flags = ("*" if d.default else " ") + ("M" if d.monitor else " ")
        rate = f"{d.rate_hint}Hz" if d.rate_hint else ""
        print(f"  {flags} {d.kind:6} {d.address:60} {rate:8} {d.name}")
    for k, v in reg.errors.items():
        print(f"  ! {k}: {v}", file=sys.stderr)
    return 0


def cmd_monitor(a, reg: Registry) -> int:
    with AudioPipe(reg, StreamSpec(a.rate, a.block)).open(a.rx, None) as p:
        tap = p.subscribe()
        p.start()
        end = time.monotonic() + a.seconds if a.seconds else None
        try:
            while end is None or time.monotonic() < end:
                b = tap.get(timeout=1.0)
                if b is None:
                    if p.rx_finished:
                        break
                    if p.stats.rx_error:
                        print("error:", p.stats.rx_error, file=sys.stderr)
                        return 1
                    continue
                rms = float(np.sqrt(np.mean(b.samples ** 2)))
                bar = "#" * max(0, int((_db(rms) + 80) / 2))
                print(f"\r{_db(b.peak):7.1f} dBpk {_db(rms):7.1f} dBrms "
                      f"clip={p.stats.clipped:<5} {bar:40.40}", end="", flush=True)
        except KeyboardInterrupt:
            pass
    print()
    return 0


def cmd_play(a, reg: Registry) -> int:
    x = read_wav(a.wav, a.rate) if a.wav else tone(a.tone, a.seconds, a.rate)
    with AudioPipe(reg, StreamSpec(a.rate, a.block)).open(None, a.tx) as p:
        p.start()
        p.play(x)
        if not p.wait_tx(len(x) / a.rate + 5):
            print("timed out waiting for TX to drain", file=sys.stderr)
            return 1
        time.sleep(0.3)                    # let the OS buffer play out
    return 0


def cmd_loopback(a, reg: Registry) -> int:
    """Play a tone out of --tx and look for it on --rx.  Exit 0 when heard."""
    r = loopback(reg, a.tx, a.rx, a.rate, a.block, a.tone, a.seconds)
    print(r.summary())
    if r.error:
        print("errors:", r.error, file=sys.stderr)
    return 0 if r.ok else 1


def _css_cfg(a):
    from .engine.modemcfg import PRESETS
    c = PRESETS[a.preset]
    c.hear_own = getattr(a, "hear_own", False)
    c.backend = "c" if getattr(a, "backend", "python") in ("c", "cdx") else "python"
    if getattr(a, "band_lo", None):
        c.f_min = a.band_lo
    if getattr(a, "band_hi", None):
        c.f_max = a.band_hi
    return c


def _wait_decoded(sess, timeout: float, seen: list | None = None):
    """Block until a Decoded event arrives; None on timeout.  Other events go to ``seen``."""
    from .engine import Decoded
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for ev in sess.drain():
            if isinstance(ev, Decoded):
                return ev
            if seen is not None:
                seen.append(ev)
        time.sleep(0.1)
    return None


def cmd_send(a, reg: Registry) -> int:
    from .engine import Session
    from .engine.css_link import CssLink
    s = Session(reg, a.rate, a.block)
    s.open(None, a.tx)
    air = CssLink(s, _css_cfg(a)).send(a.text)
    print(f"sending {len(a.text)} chars, airtime {air:.1f}s")
    s.pipe.wait_tx(air + 10)
    time.sleep(0.5)
    s.close()
    return 0


def cmd_recv(a, reg: Registry) -> int:
    from .engine import Session
    from .engine.css_link import CssLink
    s = Session(reg, a.rate, a.block)
    s.open(a.rx, None)
    link = CssLink(s, _css_cfg(a)); link.start()
    d = _wait_decoded(s, a.seconds)
    link.stop(); s.close()
    if d is None:
        print("RX: nothing decoded", file=sys.stderr)
        return 1
    print(f"RX: {d.text!r} src={d.src} seq={d.seq} ok={d.ok} snr={d.snr_db:.1f}dB")
    return 0 if (a.expect is None or d.text == a.expect) else 1


def cmd_selfloop(a, reg: Registry) -> int:
    """Send --text out of --tx and decode it from --rx in one process."""
    from .engine import Session
    from .engine.css_link import CssLink
    a.hear_own = True
    s = Session(reg, a.rate, a.block)
    s.open(a.rx, a.tx)
    log: list[str] = []
    link = CssLink(s, _css_cfg(a), log=log.append); link.start()
    air = link.send(a.text)
    print(f"backend={link.backend} airtime={air:.1f}s")
    seen: list = []
    d = _wait_decoded(s, air + a.timeout, seen)
    st = s.pipe.stats if s.pipe else None
    link.stop(); s.close()
    if d is None:
        print("SELFLOOP FAIL: nothing decoded", file=sys.stderr)
        print(f"  rx={a.rx} tx={a.tx} rate={a.rate}", file=sys.stderr)
        if st:
            print(f"  pipe: rx_blocks={st.rx_blocks} rx_samples={st.rx_samples} tx_samples={st.tx_samples} "
                  f"peak={st.peak:.4f} clipped={st.clipped} rx_error={st.rx_error} tx_error={st.tx_error}",
                  file=sys.stderr)
        for m in log:
            print(f"  link: {m}", file=sys.stderr)
        for ev in seen:
            print(f"  event: {ev}", file=sys.stderr)
        return 1
    print(f"RX: {d.text!r} src={d.src} seq={d.seq} ok={d.ok} snr={d.snr_db:.1f}dB")
    good = d.ok and d.text == a.text
    print("SELFLOOP " + ("PASS" if good else "FAIL"))
    return 0 if good else 1


def cmd_decodecheck(a, reg) -> int:
    """No audio device: encode a packet and decode it straight back, printing what the decoder saw.
    Separates a broken codec (frozen build, C library) from a broken audio path."""
    import numpy as np
    from .engine import css_link
    from .engine.modemcfg import CssConfig
    cfg = CssConfig(hear_own=True)
    pcm = css_link.encode_text(cfg, a.text)
    print(f"encoded {len(pcm)} samples, peak {float(np.max(np.abs(pcm))):.3f}")
    cap = np.concatenate([np.zeros(int(0.37 * cfg.fs), np.float32), pcm])
    for shift in (0, 0.5, 0.25, 0.75):
        out = css_link.decode_samples(cfg, np.concatenate(
            [np.zeros(int(shift * cfg.symbol_dur * cfg.fs), np.float32), cap]))
        print(f"shift {shift}: {[(d.text, d.ok, d.frames) for d in out]}")
        if out and out[0].ok and out[0].text == a.text:
            print("DECODECHECK PASS")
            return 0
    _, cm, tl = css_link._imports()
    res = tl.decode_array(np.concatenate([np.zeros(cfg.fs, np.float32), cap, np.zeros(cfg.fs, np.float32)]),
                          cfg.fs, css_link._info(cfg))
    print({k: (v if k != "frames" else len(v)) for k, v in res.items() if k != "diagnostics"})
    print("DECODECHECK FAIL")
    return 1


def _given(a, *flags) -> bool:
    """Was one of these flags on the command line itself, as opposed to left at its default?"""
    for t in getattr(a, "_argv", ()):
        if any(t == f or t.startswith(f + "=") for f in flags):
            return True
    return False


def _settings_mode(a) -> bool:
    return bool(getattr(a, "settings", None) or getattr(a, "set", None))


# serial flags -> settings, applied over --settings and under --set when the flag is on the command line
_SERIAL_FLAG_KEYS = (("--node", "node", ("general.node_id",)), ("--peer", "peer", ("general.peer_id",)),
                     ("--role", "role", ("general.role",)), ("--sender", "sender", ("general.sender",)),
                     ("--ofdm-mode", "ofdm_mode", ("general.link_type",)), ("--dst", "dst", ("general.mesh_dst",)),
                     ("--window", "window", ("ofdm.window_s",)), ("--guard", "guard", ("ofdm.guard_s",)),
                     ("--chunk", "chunk", ("ofdm.chunk_bytes",)), ("--gap", "gap", ("ofdm.gap_s",)),
                     ("--hang", "hang", ("ofdm.hang_s",)), ("--stream-poll", "stream_poll", ("ofdm.stream_poll_s",)),
                     ("--max-bits", "max_bits", ("ofdm.max_bits_per_bin",)),
                     ("--snr-margin", "snr_margin", ("ofdm.snr_margin_db",)),
                     ("--band-lo", "band_lo", ("ofdm.freq_lo",)), ("--band-hi", "band_hi", ("ofdm.freq_hi",)),
                     ("--duplex-guard", "duplex_guard", ("ofdm.duplex_guard_hz",)),
                     ("--link", "link", ("serial.link_path",)), ("--buffer", "buffer", ("serial.buffer",)),
                     ("--mode", "mode", ("serial.mode",)), ("--idle", "idle", ("serial.idle_s",)),
                     ("--retries", "retries", ("serial.retries",)),
                     ("--id-mode", "id_mode", ("ham.id_mode",)), ("--id-interval", "id_interval", ("ham.id_interval_s",)),
                     ("--id-end-delay", "id_end_delay", ("ham.id_end_delay_s",)),
                     ("--diag-dir", "diag_dir", ("diag.out_dir",)))
_MESH_PHY_MODEM = {"css_then_ofdm": "css_promote_ofdm", "css_only": "css", "ofdm_only": "ofdm_only"}


def _serial_cfgs(a) -> dict:
    """The settings sections for ``serial --settings / --set``: file, then the flags given, then each --set in order."""
    from .engine import appconfig
    cfgs = appconfig.load_file(a.settings) if a.settings else appconfig.defaults()
    sets = []
    if _given(a, "--preset"):
        cfgs["css"] = _css_cfg(a)
    for flag, dest, keys in _SERIAL_FLAG_KEYS:
        if _given(a, flag) and getattr(a, dest, None) is not None:
            sets += [f"{k}={getattr(a, dest)}" for k in keys]
    if _given(a, "--modem"):
        if a.modem == "css":
            sets += ["general.modem=css"]
        elif a.modem == "ofdm":
            sets += ["general.modem=ofdm_only", "general.topology=p2p"]
        else:
            sets += [f"general.modem={_MESH_PHY_MODEM[a.mesh_phy]}"]
            if cfgs["general"].topology == "p2p":
                sets += ["general.topology=mesh"]
    elif _given(a, "--mesh-phy"):
        sets += [f"general.modem={_MESH_PHY_MODEM[a.mesh_phy]}"]
    if _given(a, "--backend"):
        sets += [f"ofdm.backend={a.backend}", f"css.backend={'c' if a.backend in ('c', 'cdx') else 'python'}"]
    if _given(a, "--hear-own"):
        sets += ["ofdm.hear_own=1", "css.hear_own=1"]
    if _given(a, "--ack", "--no-ack"):
        sets += [f"serial.ack={int(a.ack)}"]
    if _given(a, "--ident"):
        sets += ["ham.enabled=1", "ham.ident_mode=ham", f"ham.callsign={a.ident}"]
    if _given(a, "--debug-log"):
        sets += ["diag.debug_log=1"]
    if _given(a, "--capture-wav"):
        sets += [f"diag.wav_rx={int(a.capture_wav in ('rx', 'both'))}", f"diag.wav_tx={int(a.capture_wav in ('tx', 'both'))}"]
    for t in sets + list(a.set or []):
        try:
            appconfig.apply_assignment(cfgs, t)
        except ValueError as e:
            raise SystemExit(f"error: {e}")
    return cfgs


def _say(diag, tag):
    return lambda m: (diag.log(f"{tag}: {m}"), print(f"{tag}:", m, flush=True, file=sys.__stdout__))


def _settings_bridge(s, cfgs: dict, rate: int, diag):
    """A SerialBridge built from the settings sections the way the desktop app's Serial port button builds it."""
    from .engine import appconfig
    from .engine.mesh_node import MeshNode
    from .engine.serialbridge import SerialBridge
    d = appconfig.derived(cfgs, rate)
    g, sc = d["general"], d["serial"]
    appconfig.apply_session(s, d, log=diag.log)
    s.ident.cfg = appconfig.ident_config(d)
    s.ident.log = _say(diag, "serial")
    link = str(__import__("pathlib").Path(sc.link_path).expanduser())
    slog = _say(diag, "serial")
    if g.modem == "ofdm_broadcast":
        raise SystemExit("error: general.modem ofdm_broadcast has no serial port; use the udp command")
    if appconfig.p2p_ofdm(g):
        br = SerialBridge(s, d["ofdm"], link, sc.buffer, sc.mode, sc.idle_s, log=slog, ack=sc.ack, retries=sc.retries)
        br.start()
        return br
    mesh = MeshNode(s, appconfig.mesh_config(g), d["css"], d["ofdm"], log=_say(diag, "mesh"))
    mesh.ring_dst_fn = lambda m=mesh: appconfig.mesh_dst(g, m)
    mesh.rx_peer = sc.rx_host
    br = SerialBridge(s, mesh, link, sc.buffer, sc.mode, sc.idle_s, log=slog, ack=sc.ack, retries=sc.retries,
                      dst=lambda m=mesh: appconfig.mesh_dst(g, m),
                      page_addr=sc.page_addr if appconfig.is_hub(g) else "off")
    if sc.rx_host and not appconfig.is_hub(g):
        br.rx_filter = lambda src, h=sc.rx_host: src == h
    br.start()
    # ofdm_only outside a hub: no CSS REQ will ever come, so listen to the ring's expected sender from the start
    if mesh.mesh.phy_mode == "ofdm_only" and sc.rx_host and mesh.hub is None:
        mesh._ensure_rx_link(sc.rx_host)
    return br


def _run_port(a, s, diag, build, secs: dict, name: str, remote=None) -> int:
    """Start the port, serve the control port if asked, run until --seconds or Ctrl-C, then tear down."""
    from .engine.control import ControlServer, EngineHost
    try:
        br = build(secs)
    except (RuntimeError, ValueError, OSError) as e:
        print(f"error: {name}: {e}", file=sys.stderr, flush=True)
        s.close(); diag.close()
        return 2
    host, ctl = None, None
    port, bind, allow = a.control_port, a.control_bind, ""
    if port is None and remote is not None and remote.enabled:
        port, bind, allow = remote.port, remote.bind, remote.allow
    if port is not None:
        host = EngineHost(br, secs, rebuild=build, name=name)
        ctl = ControlServer(host, port, bind, allow=allow, log=_say(diag, "control"))
        try:
            ctl.start()
        except (OSError, ValueError) as e:
            print(f"error: control port {bind}:{port}: {e}", file=sys.stderr)
            br.stop(); s.close(); diag.close()
            return 2
    end = time.monotonic() + a.seconds if a.seconds else None
    try:
        while end is None or time.monotonic() < end:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    if ctl:
        ctl.stop()
    br = host.bridge if host else br
    br.stop(); s.close(); diag.close()
    if diag.dir:
        print(f"{name}: diagnostics in {diag.dir}", flush=True)
    print(f"{name}: done tx={br.tx_count}B rx={br.rx_count}B" + (
        f" retries={br.retry_count} failed={br.fail_count}" if hasattr(br, "retry_count") else ""), flush=True)
    return 0


def cmd_serial(a, reg: Registry) -> int:
    """Virtual serial port: a pty plus RTS/CTS control socket over the CSS or OFDM link.

    With --settings FILE.json and / or --set section.key=value the port is built from the desktop app's settings
    sections, exactly as its Serial port button builds it: every setting, any topology including hub and hub_relay.
    Without them the flags alone describe the link, as before."""
    import dataclasses
    from .engine import Session
    from .engine.modemcfg import OfdmConfig
    from .engine.serialbridge import SerialBridge
    from .engine.diag import Diagnostics
    from .engine.modemcfg import DiagConfig
    if _settings_mode(a):
        from .engine import appconfig
        cfgs = _serial_cfgs(a)
        rate = a.rate if _given(a, "--rate") else appconfig.sample_rate(cfgs["output"])
        s = Session(reg, rate, a.block)
        s.open(a.rx, a.tx)
        diag = Diagnostics(cfgs["diag"])
        diag.start_log(); diag.attach(s)
        diag.log("settings: " + " ".join(f"{k}={v}" for sec, obj in cfgs.items() for k, v in
                                          ((f"{sec}.{f.name}", getattr(obj, f.name)) for f in dataclasses.fields(obj))))
        return _run_port(a, s, diag, lambda secs: _settings_bridge(s, secs, rate, diag), cfgs, "serial",
                         remote=cfgs["remote"])

    if not a.link:
        raise SystemExit("error: serial needs --link, or a settings file / --set that gives serial.link_path")
    s = Session(reg, a.rate, a.block)
    s.open(a.rx, a.tx)
    cap = a.capture_wav
    diag = Diagnostics(DiagConfig(debug_log=a.debug_log, wav_rx=cap in ("rx", "both"),
                                  wav_tx=cap in ("tx", "both"), out_dir=a.diag_dir))
    diag.start_log(); diag.attach(s)
    if a.ident:
        from .engine.modemcfg import HamConfig
        s.ident.cfg = HamConfig(enabled=True, callsign=a.ident, id_mode=a.id_mode,
                                id_interval_s=a.id_interval, id_end_delay_s=a.id_end_delay)
        s.ident.log = lambda m: (diag.log(m), print("serial:", m, flush=True, file=sys.__stdout__))
    if a.modem == "mesh":
        from .engine.mesh_node import MeshConfig
        if a.dst is None:
            raise SystemExit("serial --modem mesh needs --dst (the node id the bytes go to)")
        secs = {"mesh": MeshConfig(node_id=a.node, phy_mode=a.mesh_phy), "css": _css_cfg(a),
                "ofdm": OfdmConfig(fs=a.rate, freq_lo=a.band_lo or 400.0, freq_hi=a.band_hi or 4000.0,
                                   chunk_bytes=a.chunk, hear_own=a.hear_own, retries=a.retries, backend=a.backend)}
    elif a.modem == "ofdm":
        secs = {"ofdm": OfdmConfig(fs=a.rate, node_id=a.node, peer_id=a.peer, role=a.role,
                                   window_s=a.window, guard_s=a.guard, chunk_bytes=a.chunk,
                                   freq_lo=a.band_lo or 400.0, freq_hi=a.band_hi or 4000.0,
                                   hear_own=a.hear_own, mode=a.ofdm_mode, sender=a.sender, duplex_guard_hz=a.duplex_guard,
                                   backend=a.backend,
                                   **{k: v for k, v in (("gap_s", a.gap), ("hang_s", a.hang), ("max_bits_per_bin", a.max_bits),
                                                        ("snr_margin_db", a.snr_margin), ("stream_poll_s", a.stream_poll))
                                      if v is not None})}
    else:
        secs = {"css": dataclasses.replace(_css_cfg(a), node_id=a.node, peer_id=a.peer, hear_own=a.hear_own)}
    buf = a.buffer if a.buffer is not None else (4000 if a.modem == "ofdm" and a.ofdm_mode == "stream" else 32)

    def build(secs):
        log = lambda m: (diag.log("serial: " + m), print("serial:", m, flush=True, file=sys.__stdout__))
        if a.modem == "mesh":
            from .engine.mesh_node import MeshNode
            cfg = MeshNode(s, secs["mesh"], secs["css"], secs["ofdm"],
                           log=lambda m: (diag.log("mesh: " + m), print("mesh:", m, flush=True, file=sys.__stdout__)))
        else:
            cfg = secs[a.modem]
        br = SerialBridge(s, cfg, a.link, buf, a.mode, a.idle, log=log, ack=a.ack, retries=a.retries,
                          dst=a.dst if a.modem == "mesh" else None)
        br.start()
        return br

    return _run_port(a, s, diag, build, secs, "serial")


def cmd_udp(a, reg: Registry) -> int:
    """UDP data port without the desktop app: datagrams in on udp.listen_port are sent over OFDM, what the modem
    decodes goes to udp.dest_host:dest_port.  On audio the port runs its own OFDM broadcast carrier, as the desktop
    app's UDP port does.  Settings come from --settings and --set, as for serial."""
    import dataclasses
    from .engine import Session, appconfig
    from .engine.diag import Diagnostics
    from .engine.udpbridge import UdpBridge
    cfgs = appconfig.load_file(a.settings) if a.settings else appconfig.defaults()
    for t in a.set or []:
        try:
            appconfig.apply_assignment(cfgs, t)
        except ValueError as e:
            raise SystemExit(f"error: {e}")
    rate = a.rate if _given(a, "--rate") else appconfig.sample_rate(cfgs["output"])
    s = Session(reg, rate, a.block)
    s.open(a.rx, a.tx)
    diag = Diagnostics(cfgs["diag"])
    diag.start_log(); diag.attach(s)
    from .engine.phy import phy_for
    if not phy_for(s).broadcast_carrier:
        raise SystemExit("error: udp needs an interface with its own broadcast carrier (audio); "
                         "on the complex I/Q PHY use the desktop app")

    def build(secs):
        d = appconfig.derived(secs, rate)
        appconfig.apply_session(s, d, log=diag.log)
        br = UdpBridge(s, d["ofdm"], d["udp"], log=_say(diag, "udp"), node=None, peer=d["general"].peer_id)
        print("udp:", br.start(), flush=True)
        return br

    return _run_port(a, s, diag, build, cfgs, "udp", remote=cfgs["remote"])


def cmd_faxmodem(a, reg: Registry) -> int:
    """Hayes + Class 2 fax modem on an 86Box COM port; the phone line is a SIP call carrying the OFDM link."""
    if sys.platform.startswith("win"):
        print("faxmodem: POSIX only (no pty to attach to on Windows)", file=sys.stderr)
        return 2
    import asyncio
    from .faxmodem import mock, ptyhelpers
    pty = a.pty
    if not pty:
        if not a.vm_path:
            print("faxmodem: give --vm-path (the 86Box -P directory) or --pty", file=sys.stderr)
            return 2
        try:
            pty = ptyhelpers.discover_ptys(a.vm_path, a.com, a.find_timeout)[a.com - 1]
        except RuntimeError as e:
            print(f"faxmodem: {e}", file=sys.stderr)
            return 1
    fax = {"connect_timeout_s": 40.0, "page_timeout_s": 150.0, "train_timeout_s": 60.0,
           "dcn_timeout_s": 20.0, "train_ms": 0, "answer_delay_ms": 0}
    if a.save_dir:
        fax["save_dir"] = a.save_dir
    modem = {"port": a.com, "name": a.name or f"ne0k{a.user}", "user": a.user, "baud": a.baud,
             "media": "ne0k", "fclass": a.fclass, "fax": fax, "listen_port": a.listen_port,
             "ring_interval_ms": a.ring_ms, "pty": pty, "carrier_timeout_s": a.carrier_timeout,
             "ofdm": {"freq_lo": a.band_lo, "freq_hi": a.band_hi, "max_bits_per_bin": a.max_bits}}
    cfg = {"sip": {"server": a.sip_server, "local_host": a.local_host, "register": not a.no_register},
           "modems": [modem]}
    asyncio.run(mock.amain(cfg, [pty]))
    return 0


def cmd_gui(a, reg: Registry) -> int:
    from .ui.app import main as gui_main
    return gui_main(rx=a.rx, tx=a.tx, autosend=a.autosend, hear_own=a.hear_own, settings_file=a.settings,
                    control_port=a.control_port, control_bind=a.control_bind)


def cmd_native(a, reg) -> int:
    from . import native
    return native._main()


def _iq_link(a, reg: Registry, on_frame=None):
    from .engine.iq_link import IqLink, open_iq_session
    from .engine.modemcfg import iq_profile
    over = {k: v for k, v in dict(node_id=a.node, peer_id=a.peer, fs=a.fs, block=a.block,
                                  tx_rms=a.tx_rms, default_bits=a.bits).items() if v is not None}
    if a.gapped:
        over["gapless"] = False
    if getattr(a, "max_rtd", None) is not None:
        over["max_rtd_s"] = a.max_rtd
    if getattr(a, "no_erasures", False):
        over["erasures"] = False
    if getattr(a, "arq_rounds", None) is not None:
        over["arq_rounds"] = a.arq_rounds
    for k in ("fec", "window", "duplex", "callsign", "papr_clip_db", "reprobe_s", "iterate", "iterate_win"):
        if getattr(a, k, None) is not None:
            over[k] = getattr(a, k)
    if getattr(a, "no_track", False):
        over["track"] = False
    if getattr(a, "no_excise", False):
        over["excise"] = False
    if getattr(a, "lbt", False):
        over["lbt"] = True
    cfg = iq_profile(a.profile, **over)
    sess = open_iq_session(cfg, a.dev, registry=reg)
    return sess, IqLink(sess, cfg, on_frame=on_frame).start(), cfg


def cmd_iq_mesh(a, reg: Registry) -> int:
    """One station of a hub & spoke mesh on the complex-baseband modem (engine/iq_mesh.py): train with the hub, then send
    --pages seeded pages of --bytes to every other member (clients' pages go through the hub) and check the pages every
    other member sends us.  Prints MESH lines and MESH PASS or MESH FAIL; --json writes the numbers."""
    import random
    from .engine.iq_mesh import IqPhy, StarMesh
    sess, link, cfg = _iq_link(a, reg)
    me = int(cfg.node_id)
    members = sorted({int(x) for x in a.members.split(",")} | {me, a.hub})
    others = [m for m in members if m != me]

    def page(src: int, dst: int, k: int) -> bytes:
        return random.Random(a.seed + src * 1000 + dst * 10 + k).randbytes(a.bytes)

    want = {(o, page(o, me, k)) for o in others for k in range(a.pages)}
    got: set = set()
    log = lambda m: print(f"MESH {me}: {m}", flush=True)
    mesh = StarMesh(IqPhy(link, log), me, a.hub, members, log=log, on_data=lambda o, d: got.add((o, d)))
    out = dict(node=me, hub=a.hub, members=members)
    t0 = time.monotonic()
    try:
        mesh.start()
        time.sleep(a.lead)
        for dst in others:
            for k in range(a.pages):
                mesh.send(dst, page(me, dst, k))
        end = t0 + a.seconds
        n_send = len(others) * a.pages
        while time.monotonic() < end and not (got >= want and len(mesh.sent_ok) >= n_send):
            time.sleep(0.5)
        done_s = time.monotonic() - t0
        ok_sent = sum(1 for _d, _p, ok in mesh.sent_ok if ok)
        good = got >= want and ok_sent >= n_send
        if good:                                 # keep serving: the other stations may still need the hub / our ACKs
            time.sleep(a.tail)
        out.update(done_s=round(done_s, 1), received=len({g for g in got if g in want}), wanted=len(want),
                   sent_ok=ok_sent, sent=n_send, stats=dict(mesh.stats), wrong=len(got - want))
        print(f"MESH {me}: received {out['received']}/{out['wanted']} pages, sent ok {ok_sent}/{n_send} in {done_s:.1f} s, "
              f"{dict(mesh.stats)}", flush=True)
        if a.json:
            import json
            json.dump(out, open(a.json, "w"), indent=1)
        print("MESH PASS" if good else "MESH FAIL", flush=True)
        return 0 if good else 1
    finally:
        mesh.stop()
        link.stop()
        sess.close()


def cmd_iq_send(a, reg: Registry) -> int:
    """Send a probe (optional) then one message as complex OFDM frames over an iq: device."""
    data = open(a.file, "rb").read() if a.file else a.text.encode()
    sess, link, cfg = _iq_link(a, reg)
    try:
        time.sleep(a.lead)
        for _ in range(a.probes):
            n = link.send_probe()
            print(f"PROBE {n} samples ({n / cfg.fs * 1e3:.0f} ms)", flush=True)
            link.wait_tx(10)
            time.sleep(a.probe_gap)
        for i in range(a.repeat):
            s0, nf = link.send_message(data, seq0=0)
            print(f"SENT {len(data)} bytes in {nf} frames seq0={s0} bits/sym={link.bits_per_symbol} "
                  f"gain={link.gain:.4f}", flush=True)
            if not link.wait_tx(60):
                print("timed out waiting for TX to drain", file=sys.stderr)
                return 1
            time.sleep(a.gap)
        time.sleep(a.tail)
        st = sess.pipe.stats
        print(f"DONE tx_samples={st.tx_samples} rx_samples={st.rx_samples} rx_error={st.rx_error}", flush=True)
        return 1 if st.rx_error or st.tx_error else 0
    finally:
        link.stop(); sess.close()


def _p2p_payload(nbytes: int, seed: int) -> bytes:
    return np.random.default_rng(seed).bytes(nbytes) if nbytes else b""


def cmd_iq_p2p(a, reg: Registry) -> int:
    """Both ends of a P2P transfer: probe -> BAT exchange (IqLink.negotiate), then the initiator
    sends --send-bytes (seeded random, so the far end can check it without a file), the responder
    checks it and answers with its own --send-bytes, the initiator checks that.  Prints
    NEG / SENT / RECV lines and P2P PASS or P2P FAIL; --json writes the numbers."""
    from .engine.iq_link import BAT_MAGIC, MSG_MAGIC
    sess, link, cfg = _iq_link(a, reg)
    initiator = a.role == "initiator"
    out = dict(role=a.role, node=int(cfg.node_id))
    t_end = time.monotonic() + a.seconds
    gate = None
    if a.slot_impair and a.slot_impair != "none":       # test hook: aim an impairment at our agreed table
        from .engine.slotimpair import attach_iq
        gate = attach_iq(link, a.slot_impair, seed=a.slot_seed + int(cfg.node_id))

    def fail(why: str) -> int:
        out["fail"] = why
        print(f"P2P FAIL {why}", flush=True)
        return 1

    arq = not a.no_arq
    out["arq"] = arq
    out["erasures"] = bool(cfg.erasures)

    def recv(since: int) -> tuple[bytes | None, str, float]:
        t0 = time.monotonic()
        if arq:
            data = link.receive_reliable(max(0.0, t_end - time.monotonic()))
            return data, "" if data is not None else "ARQ: no whole message before --seconds", time.monotonic() - t0
        data, why, first = link.receive_msg(MSG_MAGIC, max(0.0, t_end - time.monotonic()), since=since)
        return data, why, time.monotonic() - t0

    def send(data: bytes) -> float:
        t0 = time.monotonic()
        bits0 = link.bits_per_symbol
        air = link.mod.frames_for(len(data) + 12) * link.mod.frame_samples / cfg.fs
        if arq:
            r = link.send_reliable(data, log=lambda m: print(m, flush=True), deadline=t_end)
            nf, ok = r["frames"], r["ok"]
        else:
            r = {}
            _s0, nf = link.send_message(data)
            ok = link.wait_tx(max(5.0, t_end - time.monotonic()))
        dt = time.monotonic() - t0
        extra = (f", ARQ {r['rounds']} rounds, resent {r['resent']} frames, {r['table_updates']} table updates "
                 f"-> {r['tx_bits']} bits/sym" if arq else "")
        print(f"SENT {len(data)} bytes in {nf} frames at {bits0} bits/sym, "
              f"air {air:.2f} s ({8 * len(data) / air / 1e3:.0f} kbit/s) wall {dt:.2f} s"
              f" ({8 * len(data) / max(dt, 1e-3) / 1e3:.0f} kbit/s){extra}", flush=True)
        out.setdefault("sent", []).append(dict(bytes=len(data), frames=nf, bits=bits0, air_s=air, wall_s=dt,
                                              arq=r or None))
        if not ok:
            raise RuntimeError(f"ARQ: {r['why']}" if arq else "TX did not drain")
        return dt

    def check(data, why, dt, expect: bytes, what: str) -> bool:
        st = link.stats
        good = [f for f in link.frames if f.ok and f.payload[:4] != BAT_MAGIC]   # data, not control
        evm = float(np.median([f.evm for f in good[-64:]])) if good else float("nan")
        out.setdefault("recv", []).append(dict(what=what, ok=data == expect, why=why, bytes=len(data or b""),
                                              wait_s=dt, evm=evm, frames_ok=int(st["frames_ok"]),
                                              frames_bad=int(st["frames_bad"])))
        if data is None:
            print(f"RECV {what} FAIL {why} (frames ok {st['frames_ok']} bad {st['frames_bad']})", flush=True)
            return False
        if data != expect:
            print(f"RECV {what} FAIL content differs ({len(data)} bytes, want {len(expect)})", flush=True)
            return False
        print(f"RECV {what} {len(data)} bytes crc ok, evm {evm:.3f}, waited {dt:.2f} s "
              f"(frames ok {st['frames_ok']} bad {st['frames_bad']})", flush=True)
        return True

    try:
        time.sleep(a.lead)
        neg = link.negotiate(initiator, timeout=a.neg_timeout, retry_s=a.retry,
                             log=lambda m: print(m, flush=True))
        res = neg["probe"]
        out["neg"] = {k: v for k, v in neg.items() if k != "probe"}
        if res is not None and res.ok:
            out["neg"]["snr_db_median"] = float(np.median(res.snr_db))
            out["neg"]["cfo_hz"] = float(res.cfo_hz)
            out["neg"]["image_db"] = res.image_db_median
        rtd = f"{neg['rtd_s']:.2f} s" if neg.get("rtd_s") is not None else "-"
        print(f"NEG {'OK' if neg['ok'] else 'FAIL'} settled={int(neg['settled'])} in {neg['seconds']:.1f} s: "
              f"TX {neg['tx_bits']} bits/sym, RX {neg['rx_bits']} bits/sym, RTD {rtd}; {neg['counts']}", flush=True)
        if not neg["ok"]:
            return fail("negotiation")
        if a.min_bits and min(neg["tx_bits"], neg["rx_bits"]) < a.min_bits:
            return fail(f"bit tables below --min-bits {a.min_bits}")
        mine = _p2p_payload(a.send_bytes, a.seed + int(cfg.node_id))
        theirs = _p2p_payload(a.expect_bytes, a.seed + int(cfg.peer_id))
        since = neg["since"]
        if initiator:
            send(mine)
            if not check(*recv(since), theirs, "reply"):
                return fail("reply")
            if arq:     # the replier may not have our last STAT: answer its re-POLLs before closing
                out["linger_s"] = round(link.linger(max(0.0, min(60.0, t_end - time.monotonic()))), 2)
        else:
            if not check(*recv(since), theirs, "message"):
                return fail("message")
            send(mine)
        time.sleep(a.tail)
        st = sess.pipe.stats
        out["pipe"] = dict(tx_samples=int(st.tx_samples), rx_samples=int(st.rx_samples),
                           rx_error=str(st.rx_error or ""), tx_error=str(st.tx_error or ""),
                           dropped=int(link._tap.dropped if link._tap else 0))
        if st.rx_error or st.tx_error:
            return fail(f"device error rx={st.rx_error} tx={st.tx_error}")
        if gate is not None and gate.rules and not max(gate.hits(r.cls) for r in gate.rules):
            return fail("NOHIT: no burst of the slot rule's class went out after the table was agreed")
        print("P2P PASS", flush=True)
        return 0
    except Exception as e:
        return fail(f"{type(e).__name__}: {e}")
    finally:
        out["stats"] = {k: int(v) for k, v in link.stats.items()}
        if gate is not None:
            out["slot"] = rep = gate.report()
            last = rep["picked"][-1]["rules"] if rep["picked"] else []
            print("SLOT %s armed=%d %s bursts %s" % (rep["spec"], rep["armed"], [(x["rule"], x["n_slots"], x["bits_hit"])
                  for x in last], {k: (v["filtered"], v["passed"]) for k, v in rep["bursts"].items()}), flush=True)
        link.stop(); sess.close()
        if a.json:
            with open(a.json, "w") as fh:
                json.dump(out, fh, indent=1, default=str)


def cmd_iq_recv(a, reg: Registry) -> int:
    """Receive one message (and grade probes, with --probe) from an iq: device."""
    def show(f):
        print(f"FRAME seq={f.seq} ok={int(f.ok)} evm={f.evm:.3f} errata={f.errata} cfo={f.cfo_hz:+.1f}Hz "
              f"score={f.score:.2f} at={f.index}", flush=True)
    sess, link, cfg = _iq_link(a, reg, on_frame=show if a.verbose else None)
    try:
        t_end = time.monotonic() + a.seconds
        if a.probe:
            res = None
            while time.monotonic() < t_end:
                time.sleep(0.25)
                res = link.grade_probe(window_s=a.probe_window)
                if res.ok:
                    break
            print(res.summary() if res else "probe: none", flush=True)
            if res is None or not res.ok:
                return 2
            time.sleep(link.prober.samples / cfg.fs)   # don't find the same probe again
        data, why = link.receive_message(max(0.0, t_end - time.monotonic()))
        st = link.stats
        print(f"STATS frames_ok={st['frames_ok']} frames_bad={st['frames_bad']} rx_blocks={st['rx_blocks']} "
              f"dropped={link._tap.dropped if link._tap else 0}", flush=True)
        if data is None:
            print(f"RECV FAIL {why}", flush=True)
            return 1
        if a.out:
            open(a.out, "wb").write(data)
        good = [f for f in link.frames if f.ok]
        evm = float(np.mean([f.evm for f in good])) if good else float("nan")
        cfo = float(np.median([f.cfo_hz for f in good])) if good else float("nan")
        print(f"RECV {len(data)} bytes crc ok evm={evm:.3f} cfo={cfo:+.1f}Hz", flush=True)
        if a.expect is not None and data != a.expect.encode():
            print("RECV MISMATCH vs --expect", flush=True)
            return 1
        if a.expect_file and data != open(a.expect_file, "rb").read():
            print("RECV MISMATCH vs --expect-file", flush=True)
            return 1
        return 0
    finally:
        link.stop(); sess.close()


def main(argv: list[str] | None = None) -> int:
    import faulthandler, signal
    if hasattr(signal, "SIGUSR1"):                 # kill -USR1 <pid> dumps every thread's stack to stderr
        faulthandler.register(signal.SIGUSR1, all_threads=True)
    ap = argparse.ArgumentParser(prog="ne0k-modem", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p, rx=False, tx=False):
        p.add_argument("--rate", type=int, default=48000)
        p.add_argument("--block", type=int, default=1024)
        if rx:
            p.add_argument("--rx", required=True, help="source address, e.g. pulse:NAME, sd:3, file:x.wav")
        if tx:
            p.add_argument("--tx", required=True, help="sink address")

    p = sub.add_parser("devices"); p.set_defaults(fn=cmd_devices)
    p.add_argument("--kind", choices=["source", "sink"]); p.add_argument("--json", action="store_true")
    p = sub.add_parser("monitor"); common(p, rx=True); p.set_defaults(fn=cmd_monitor)
    p.add_argument("--seconds", type=float, default=0)
    p = sub.add_parser("play"); common(p, tx=True); p.set_defaults(fn=cmd_play)
    p.add_argument("--tone", type=float, default=1000.0); p.add_argument("--seconds", type=float, default=2.0)
    p.add_argument("--wav")
    p = sub.add_parser("loopback"); common(p, rx=True, tx=True); p.set_defaults(fn=cmd_loopback)
    p.add_argument("--tone", type=float, default=1500.0); p.add_argument("--seconds", type=float, default=1.5)
    def control(p):
        p.add_argument("--control-port", type=int, default=None, metavar="PORT",
                       help="TCP control/debug port (README: TCP control port); off unless given, 0 = any free port. "
                            "NO AUTHENTICATION")
        p.add_argument("--control-bind", default="127.0.0.1", metavar="ADDR",
                       help="address the control port listens on (default 127.0.0.1; 0.0.0.0 = every interface)")
    def settings(p):
        p.add_argument("--settings", metavar="FILE.json",
                       help="the desktop app's settings file (File > Save settings); every section applies")
        p.add_argument("--set", action="append", metavar="SECTION.KEY=VALUE",
                       help="override one setting, after --settings and the other flags; repeatable")

    def css(p):
        p.add_argument("--preset", default="Fast (POC)", choices=["Fast (POC)", "Robust", "Over the air"])
    p = sub.add_parser("send"); common(p, tx=True); css(p); p.set_defaults(fn=cmd_send)
    p.add_argument("--text", required=True)
    p = sub.add_parser("recv"); common(p, rx=True); css(p); p.set_defaults(fn=cmd_recv)
    p.add_argument("--seconds", type=float, default=60.0); p.add_argument("--expect")
    p = sub.add_parser("selfloop"); common(p, rx=True, tx=True); css(p); p.set_defaults(fn=cmd_selfloop)
    p.add_argument("--text", default="hello modem"); p.add_argument("--timeout", type=float, default=30.0)
    p = sub.add_parser("decodecheck", help="encode then decode in memory (no audio device)")
    p.add_argument("--text", default="one click"); p.set_defaults(fn=cmd_decodecheck)
    p = sub.add_parser("serial", help="virtual serial port (pty + RTS/CTS socket) over CSS or OFDM")
    common(p, rx=True, tx=True); css(p); p.set_defaults(fn=cmd_serial)
    p.add_argument("--link", help="symlink to the pty; control socket is LINK.ctl (default: serial.link_path with --settings / --set)")
    p.add_argument("--modem", choices=["css", "ofdm", "mesh"], default="css",
                   help="ofdm: BAT handshake, then the --ofdm-mode data plane; "
                        "mesh: CSS control + on-demand OFDM link to --dst")
    p.add_argument("--dst", type=int, help="mesh: node id this port's bytes are sent to")
    p.add_argument("--mesh-phy", choices=["css_then_ofdm", "css_only", "ofdm_only"], default="css_then_ofdm",
                   help="mesh: the PHY; ofdm_only is what hub and hub_relay need")
    p.add_argument("--role", choices=["auto", "initiator", "responder"], default="auto",
                   help="ofdm: who probes first (auto: the lower node id)")
    p.add_argument("--ofdm-mode", choices=["half", "oneway", "stream", "full"], default="half",
                   help="ofdm: half = windows with ARQ; oneway/stream = only --sender transmits, no ACK; "
                        "full = band split by direction, both ends talk at once")
    p.add_argument("--sender", choices=["initiator", "responder", "both"], default="initiator",
                   help="ofdm oneway/stream: which role transmits (the other end listens)")
    p.add_argument("--duplex-guard", type=float, default=600.0, help="ofdm full: dead band between directions, Hz")
    p.add_argument("--window", type=float, default=5.0, help="ofdm: TX/RX window seconds (both ends equal)")
    p.add_argument("--guard", type=float, default=1.0, help="ofdm: dead time at each window edge")
    p.add_argument("--chunk", type=int, default=32, help="ofdm: payload bytes per data frame")
    p.add_argument("--gap", type=float, default=None, help="ofdm oneway/stream: quiet between bursts, s (default 1.0)")
    p.add_argument("--hang", type=float, default=None, help="ofdm oneway/stream: burst ends after this much quiet, s (0.6)")
    p.add_argument("--stream-poll", type=float, default=None, help="ofdm stream: decode interval, s (1.0)")
    p.add_argument("--max-bits", type=int, choices=[1, 2, 3, 4, 6], default=None,
                   help="ofdm: max bits per carrier (2 = QPSK default; 4 = 16-QAM needs ~25 dB SNR)")
    p.add_argument("--snr-margin", type=float, default=None, help="ofdm: dB headroom over the modulation floor (9)")
    p.add_argument("--band-lo", type=float, default=None, help="Hz; OFDM default 400, CSS keeps its preset")
    p.add_argument("--band-hi", type=float, default=None, help="Hz; OFDM default 4000.  3300 keeps both inside a phone line")
    p.add_argument("--backend", choices=["python", "c", "cdx"], default="python",
                   help="DSP cores. ofdm/mesh: c = libofdmacq + librs255 (fails if missing), python = numpy/reedsolo; "
                        "css: c (or cdx) = libcssenc + libcssmf + librs255; "
                        "cdx = c + the full-duplex data plane (ofdm --mode full) run by the C engine")
    p.add_argument("--buffer", type=int, default=None, help="TX buffer bytes (1..250; ofdm oneway/stream up to 1048576; default 4000 for ofdm stream, else 32)")
    p.add_argument("--mode", choices=["rts", "auto", "fifo"], default="rts",
                   help="rts: send on RTS rising edge; auto: send when full or idle; "
                        "fifo (ofdm oneway/stream): CTS stays up while the buffer has room, bursts chain back to back")
    p.add_argument("--idle", type=float, default=2.0, help="auto mode idle seconds")
    p.add_argument("--ack", action=argparse.BooleanOptionalAction, default=True,
                   help="peer ACKs each buffer; retransmit when missing (default on)")
    p.add_argument("--retries", type=int, default=3, help="retransmissions before TXFAIL")
    p.add_argument("--node", type=int, default=1); p.add_argument("--peer", type=int, default=2)
    p.add_argument("--seconds", type=float, default=0, help="exit after this long (0 = until Ctrl-C)")
    p.add_argument("--hear-own", action="store_true")
    p.add_argument("--ident", metavar="CALLSIGN", help="ham mode: transmit this callsign as a station ID")
    p.add_argument("--id-mode", choices=["cw", "ascii", "both", "ofdm"], default="cw",
                   help="cw = Morse after frames; ascii = binary ASCII (AFSK) before the framing; "
                        "ofdm = a RobustLink OFDM frame before the framing")
    p.add_argument("--id-interval", type=float, default=600.0, help="timer 1: ID at least this often, seconds")
    p.add_argument("--id-end-delay", type=float, default=5.0, help="timer 2: ID after this much quiet, seconds (0 = off)")
    p.add_argument("--debug-log", action="store_true", help="write debug.log (versions, settings, link events)")
    p.add_argument("--capture-wav", choices=["none", "rx", "tx", "both"], default="none",
                   help="record the audio we received / transmitted (time-aligned WAVs)")
    p.add_argument("--diag-dir", default=str(__import__("pathlib").Path.home() / "modemgui-diagnostics"),
                   help="where --debug-log / --capture-wav write their session folder")
    control(p); settings(p)
    p = sub.add_parser("udp", help="UDP data port over OFDM without the desktop app (settings from --settings / --set)")
    common(p, rx=True, tx=True); control(p); settings(p); p.set_defaults(fn=cmd_udp)
    p.add_argument("--seconds", type=float, default=0, help="exit after this long (0 = until Ctrl-C)")
    p = sub.add_parser("gui", help="desktop app (needs PySide6)")
    p.add_argument("--rx"); p.add_argument("--tx"); p.set_defaults(fn=cmd_gui)
    p.add_argument("--autosend", help="transmit this text once the window is up (demo)")
    p.add_argument("--hear-own", action="store_true", help="decode our own TX (null-sink self-loop)")
    p.add_argument("--settings", metavar="FILE.json", help="apply this settings file (File > Save settings format) for this run only")
    control(p)
    p = sub.add_parser("native"); p.set_defaults(fn=cmd_native)

    def iq(p):
        p.add_argument("--dev", required=True, help="I/Q device, e.g. iq:127.0.0.1:5601 (/sc16 for int16)")
        p.add_argument("--profile", default="iq", help="modemcfg IQ_PROFILES name (iq = 200 ksps, +-50 kHz)")
        p.add_argument("--fs", type=int); p.add_argument("--block", type=int)
        p.add_argument("--tx-rms", type=float); p.add_argument("--bits", type=int, choices=[1, 2, 3, 4, 6])
        p.add_argument("--node", type=int); p.add_argument("--peer", type=int)
        p.add_argument("--gapped", action="store_true", help="a frame gap after every frame (default: back to back)")
        p.add_argument("--no-erasures", action="store_true", help="errors-only RS decode (IqConfig.erasures off)")
        p.add_argument("--fec", choices=["none", "1/2", "2/3", "3/4"], help="inner code (IqConfig.fec; both ends)")
        p.add_argument("--window", choices=["mid", "late"], help="FFT window position (IqConfig.window)")
        p.add_argument("--duplex", choices=["full", "half"], help="keep RX during our TX (full) or mute it (half)")
        p.add_argument("--no-track", action="store_true", help="no decision-directed tracking between SYNCs")
        p.add_argument("--iterate", type=int, help="decoder-aided re-estimation passes on a failed frame (0 = off)")
        p.add_argument("--iterate-win", dest="iterate_win", type=int, help="re-estimation window, +- symbols")
        p.add_argument("--no-excise", action="store_true", help="do not notch narrowband interferers")
        p.add_argument("--lbt", action="store_true", help="listen before talk")
        p.add_argument("--papr-clip", dest="papr_clip_db", type=float, help="clip bursts at this many dB over RMS")
        p.add_argument("--callsign", help="station ID in CW before the first burst and every ident_s")
        p.add_argument("--reprobe", dest="reprobe_s", type=float, help="ARQ re-probe interval, s (0 = never)")
    p = sub.add_parser("iq-send", help="complex OFDM: probe + one message over an iq: device")
    iq(p); p.set_defaults(fn=cmd_iq_send)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--text"); g.add_argument("--file")
    p.add_argument("--probes", type=int, default=0, help="probes to send before the message")
    p.add_argument("--probe-gap", type=float, default=1.0, help="quiet after each probe, s")
    p.add_argument("--repeat", type=int, default=1, help="send the message this many times")
    p.add_argument("--gap", type=float, default=0.5, help="quiet between repeats, s")
    p.add_argument("--lead", type=float, default=0.5, help="wait after connecting, s")
    p.add_argument("--tail", type=float, default=0.5, help="wait after the last burst, s")
    p = sub.add_parser("iq-recv", help="complex OFDM: receive one message (and grade a probe) on an iq: device")
    iq(p); p.set_defaults(fn=cmd_iq_recv)
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--probe", action="store_true", help="first wait for the peer's probe and print its grade")
    p.add_argument("--probe-window", type=float, default=0.6, help="RX history searched per probe attempt, s")
    p.add_argument("--expect"); p.add_argument("--expect-file"); p.add_argument("--out")
    p.add_argument("-v", "--verbose", action="store_true", help="print every frame")
    p = sub.add_parser("iq-p2p", help="complex OFDM: probe -> BAT exchange, then a message each way")
    iq(p); p.set_defaults(fn=cmd_iq_p2p)
    p.add_argument("--role", required=True, choices=["initiator", "responder"])
    p.add_argument("--send-bytes", type=int, default=100000, help="our message size (seeded random)")
    p.add_argument("--expect-bytes", type=int, default=100000, help="the peer's message size")
    p.add_argument("--seed", type=int, default=9000, help="payload seed base (+ node id of the sender)")
    p.add_argument("--seconds", type=float, default=120.0, help="give up after this long, s")
    p.add_argument("--neg-timeout", type=float, default=None,
                   help="probe -> BAT exchange budget, s (default 3 x max RTD + 20)")
    p.add_argument("--retry", type=float, default=3.0,
                   help="first resend after this long without an answer, s (backs off until the RTD is measured)")
    p.add_argument("--max-rtd", type=float, default=None, help="longest round trip to allow for, s (IqConfig.max_rtd_s)")
    p.add_argument("--min-bits", type=int, default=0, help="fail if either table carries fewer bits/sym")
    p.add_argument("--no-arq", action="store_true", help="fire and forget (send_message): a lost frame fails the "
                   "message, as before 2026-11-14.  Default: send_reliable (selective repeat + table updates)")
    p.add_argument("--arq-rounds", type=int, default=None, help="POLL rounds per message (IqConfig.arq_rounds)")
    p.add_argument("--slot-impair", default="", help="test hook: engine/slotimpair rule(s) on our TX once our table "
                   "is agreed, e.g. hot:4:block:data, pilot:all:fuzz@3:ctrl (none: off)")
    p.add_argument("--slot-seed", type=int, default=1, help="fuzz noise seed (+ node id)")
    p.add_argument("--lead", type=float, default=0.5, help="wait after connecting, s")
    p.add_argument("--tail", type=float, default=1.0, help="wait after the last burst, s")
    p.add_argument("--json", help="write the numbers here")
    p = sub.add_parser("iq-mesh", help="complex OFDM hub & spoke mesh station (engine/iq_mesh.py) on an iq: device")
    iq(p); p.set_defaults(fn=cmd_iq_mesh)
    p.add_argument("--hub", type=int, default=1, help="the hub's node id")
    p.add_argument("--members", required=True, help="every station id, comma separated, e.g. 1,2,3 (hub included)")
    p.add_argument("--pages", type=int, default=1, help="pages sent to each other member")
    p.add_argument("--bytes", type=int, default=2000, help="bytes per page (seeded random)")
    p.add_argument("--seed", type=int, default=9000)
    p.add_argument("--seconds", type=float, default=600.0, help="give up after this long, s")
    p.add_argument("--lead", type=float, default=1.0, help="wait after connecting, s")
    p.add_argument("--tail", type=float, default=40.0, help="keep serving this long after we have everything, s")
    p.add_argument("--json", help="write the numbers here")
    p = sub.add_parser("faxmodem", help="Hayes + Class 2 fax modem on an 86Box COM pty, line = SIP call with OFDM over G.711")
    p.set_defaults(fn=cmd_faxmodem)
    p.add_argument("--vm-path", help="86Box -P directory; the COM pty is found from its process")
    p.add_argument("--pty", help="explicit pty slave path (skips discovery)")
    p.add_argument("--com", type=int, default=1, help="COM port number (1 = lowest 86Box console pty)")
    p.add_argument("--baud", type=int, default=19200, help="DTE speed reported in CONNECT")
    p.add_argument("--class", dest="fclass", default="2", choices=["0", "2"], help="service class at power-up")
    p.add_argument("--sip-server", required=True, help="HOST:PORT of the SIP server that routes the numbers")
    p.add_argument("--no-register", action="store_true", help="do not REGISTER the user with the SIP server (default: register, refresh, "
                   "and print READY after the first 200 OK)")
    p.add_argument("--local-host", default=None, help="address to advertise in SIP/SDP (default: auto)")
    p.add_argument("--user", required=True, help="this modem's SIP user / caller id")
    p.add_argument("--name", default=None, help="name in log lines (default ne0k<user>)")
    p.add_argument("--listen-port", type=int, default=0, help="UDP port for incoming SIP INVITEs (the server's target)")
    p.add_argument("--ring-ms", type=int, default=3000, help="RING interval toward the DTE")
    p.add_argument("--band-lo", type=float, default=400.0); p.add_argument("--band-hi", type=float, default=3300.0)
    p.add_argument("--max-bits", type=int, default=6, choices=[1, 2, 3, 4, 6], help="OFDM bits per carrier cap (6 = 64-QAM)")
    p.add_argument("--carrier-timeout", type=float, default=90.0, help="seconds to wait for the OFDM handshake after answer")
    p.add_argument("--save-dir", help="received fax pages are written here")
    p.add_argument("--find-timeout", type=float, default=60.0, help="seconds to wait for the 86Box pty")

    a = ap.parse_args(argv)
    a._argv = list(argv if argv is not None else sys.argv[1:])
    try:
        return a.fn(a, Registry())
    except AudioError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
