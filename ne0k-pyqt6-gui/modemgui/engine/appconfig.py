# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The app's settings sections without Qt: load a settings file, apply ``section.key=value`` overrides, and derive
the configs the engine is built from.  The desktop app and the headless ``serial`` / ``udp`` commands both go
through here, so a settings file means the same thing whichever of them reads it."""
from __future__ import annotations

import dataclasses
import json
from pathlib import Path

from .modemcfg import (CssBcastConfig, CssConfig, DiagConfig, GeneralConfig, HamConfig, OfdmConfig, OutputConfig,
                       PortsConfig, RemoteConfig, SerialConfig, UdpConfig, VoiceConfig)

SECTIONS = {"general": GeneralConfig, "output": OutputConfig, "css": CssConfig, "ofdm": OfdmConfig, "ham": HamConfig,
            "serial": SerialConfig, "udp": UdpConfig, "cssbcast": CssBcastConfig, "diag": DiagConfig,
            "remote": RemoteConfig, "voice": VoiceConfig, "ports": PortsConfig}

# MeshConfig fields that GeneralConfig carries under the same name
MESH_FROM_GENERAL = ("beacon_min_s", "beacon_max_s", "first_beacon_s", "slot_s", "cw_slots", "cw_max_slots",
                     "ack_stagger_s", "ofdm_detect", "airtime_windows", "hs_window_s", "hs_slots", "hs_guard_s",
                     "announce_round", "announce_bat_turn_s", "announce_cycle_s", "announce_bat_mode",
                     "hub_id", "hub_nodes", "hub_turn_s", "hub_cycle_s", "hub_page_timeout_s",
                     "req_retries", "data_retries", "mesh_ack_wait_s", "hold_s", "link_idle_s", "tx_tail_s",
                     "cw_id_hold_s", "id_slot_s", "hs_init_offset_s", "ofdm_detect_period_s", "ofdm_detect_thr")
# GeneralConfig names that differ from the MeshConfig field they set
MESH_RENAMED = {"mesh_ack_wait_s": "ack_wait_s"}


def defaults() -> dict:
    return {name: cls() for name, cls in SECTIONS.items()}


def load_file(path: str, cfgs: dict | None = None) -> dict:
    """Sections from a settings file as the desktop app's File > Save settings writes it: {section: {key: value}}.
    Sections missing from the file keep ``cfgs`` or the defaults; unknown keys are ignored."""
    out = dict(cfgs) if cfgs else defaults()
    d = json.loads(Path(path).expanduser().read_text())
    for name, cls in SECTIONS.items():
        if isinstance(d.get(name), dict):
            out[name] = cls.from_dict(d[name])
    return out


def merge_sections(cfgs: dict, d: dict) -> dict:
    """``cfgs`` with a saved snapshot laid over it, key by key: a key in ``d`` is applied as saved, a key ``d`` lacks
    keeps its value in ``cfgs``, never the default.  A profile written before a setting existed thus leaves that
    setting alone.  Unknown sections and keys are ignored."""
    out = dict(cfgs)
    for name, cls in SECTIONS.items():
        if isinstance(d.get(name), dict) and name in cfgs:
            out[name] = cls.from_dict({**cfgs[name].to_dict(), **d[name]})
    return out


def field_of(cfgs: dict, ref: str) -> tuple[str, str, dataclasses.Field]:
    sec, _, key = ref.strip().partition(".")
    if sec not in cfgs:
        raise ValueError(f"no section {sec!r}; sections: {', '.join(cfgs)}")
    fields = {f.name: f for f in dataclasses.fields(cfgs[sec])}
    if key not in fields:
        raise ValueError(f"no key {key!r} in section {sec!r}")
    return sec, key, fields[key]


def set_value(cfgs: dict, sec: str, key: str, value) -> None:
    """Store an already typed value; an OFDM grid change the engine cannot run is refused with ValueError."""
    from . import ofdmgrid
    cur = cfgs[sec]
    if sec == "ofdm":
        try:
            cfgs[sec] = ofdmgrid.validate_set(cur, key, value)
        except ofdmgrid.GridError as ex:
            raise ValueError(str(ex)) from None
    else:
        cfgs[sec] = dataclasses.replace(cur, **{key: value})


def apply_assignment(cfgs: dict, text: str) -> tuple[str, str, object]:
    """``section.key=value`` -> stored, typed and range checked the way the control port's SET does it."""
    from .control import ControlError, parse_value
    ref, eq, raw = text.partition("=")
    if not eq:
        raise ValueError(f"{text!r}: expected section.key=value")
    sec, key, f = field_of(cfgs, ref)
    try:
        v = parse_value(f, raw)
    except ControlError as ex:
        raise ValueError(f"{sec}.{key}: {ex}") from None
    set_value(cfgs, sec, key, v)
    return sec, key, v


def is_hub(g: GeneralConfig) -> bool:
    """Hub & spoke topology, hub or hub_relay: the hub's schedule runs the channel."""
    return g.topology in ("hub", "hub_relay")


def sample_rate(o: OutputConfig) -> int:
    """One rate for the device and both modems: the sound card's on audio; the GNU Radio medium and rtl_fm give 48000."""
    return int(o.sample_rate) if o.io_type == "audio" else 48000


def derived(cfgs: dict, rate: int | None = None) -> dict:
    """The sections with the copies the modems keep of Modem-page values filled in, as the desktop app does at power
    on: the sample rate into css and ofdm, and channel, link type, role, sender and key-up length into ofdm."""
    out = dict(cfgs)
    g = out["general"]
    rate = int(rate or sample_rate(out["output"]))
    out["css"] = dataclasses.replace(out["css"], fs=rate, node_id=g.node_id, peer_id=g.peer_id)
    out["ofdm"] = dataclasses.replace(out["ofdm"], fs=rate, channel=g.channel, mode=g.link_type, role=g.role,
                                      sender=g.sender, keyup_lead_s=g.keyup_lead_s, node_id=g.node_id,
                                      peer_id=g.peer_id)
    return out


def p2p_ofdm(g: GeneralConfig, phy_name: str = "audio") -> bool:
    """topology p2p with modem ofdm_only on audio: one plain OfdmLink to the peer, mode = general.link_type.
    css / css_promote_ofdm keep the mesh node, which holds their CSS control plane, and so does the complex I/Q PHY."""
    return g.topology == "p2p" and g.modem == "ofdm_only" and phy_name == "audio"


def mesh_phy(g: GeneralConfig) -> str:
    if g.modem in ("ofdm_only", "css_only"):
        return g.modem
    return "css_then_ofdm" if g.modem in ("css_promote_ofdm", "ofdm") else "css_only"


def mesh_config(g: GeneralConfig):
    """The MeshConfig the desktop app builds its mesh node from."""
    from .mesh_node import MeshConfig
    names = {f.name for f in dataclasses.fields(MeshConfig)}
    kw = {}
    for k in MESH_FROM_GENERAL:
        dst = MESH_RENAMED.get(k, k)
        if hasattr(g, k) and dst in names:
            kw[dst] = getattr(g, k)
    mc = MeshConfig(node_id=g.node_id, phy_mode=mesh_phy(g), beacon=g.topology == "mesh" and g.beacon,
                    auto_link=g.auto_link and g.blockout_role == "off",   # blockout trials sequence their own links
                    topology=g.topology if is_hub(g) else "mesh", **kw)
    if is_hub(g):
        mc.announce_round = False                 # the hub's schedule replaces the mesh announce round
        mc.auto_link = False
    return mc


def mesh_dst(g: GeneralConfig, mesh) -> int | None:
    """Where a send goes.  p2p: the configured peer.  Hub: a client sends to the hub, the hub to everyone.
    Mesh: a pinned peer if set, else the strongest neighbour heard recently, else the last one heard: a neighbour the
    table still lists is a destination, so a send never reports "no neighbour" while the status shows one."""
    if g.topology == "p2p":
        return g.peer_id
    if is_hub(g):
        return 0xF if g.node_id == g.hub_id else g.hub_id
    if g.mesh_dst:
        return g.mesh_dst
    best = mesh.best_neighbor()
    if best is None and mesh.neighbors:
        best = max(mesh.neighbors, key=lambda n: mesh.neighbors[n][1])
    return best


def apply_session(session, cfgs: dict, log=lambda m: None) -> None:
    """Session-wide settings every link reads: busy override, key-up tone and carrier detect / sense."""
    from . import cca
    from .ident import KEYUP_TONE_HZ
    g, ham = cfgs["general"], cfgs["ham"]
    session.ignore_busy = bool(g.ignore_busy)
    session.keyup_tone = bool(g.keyup_tone)
    session.keyup_lead_s = float(g.keyup_lead_s)
    session.sense_mode = g.carrier_detect
    session.cs_mode = g.carrier_sense
    tones = ([KEYUP_TONE_HZ] if session.keyup_tone and g.modem != "css" else []) + \
            ([ham.cw_tone_hz] if ham.enabled and ham.ident_mode == "ham" and ham.id_mode in ("cw", "both") else [])
    try:
        session.sense_spec = cca.spec_from_config(
            cfgs["ofdm"] if g.modem != "css" else None,
            cfgs["css"] if g.modem not in ("ofdm_only", "ofdm_broadcast") else None,
            tones=tuple(tones), ofdm_thr=g.sense_ofdm_thr, chirp_thr=g.sense_chirp_thr)
    except Exception as e:                       # never keep the link from starting
        session.sense_mode, session.sense_spec = "level", None
        log(f"carrier detect: falling back to level ({type(e).__name__}: {e})")


def ident_config(cfgs: dict) -> HamConfig:
    """Numeric mode: only the 0-15 node ids identify stations, nothing is announced."""
    ham = cfgs["ham"]
    return dataclasses.replace(ham, enabled=ham.enabled and ham.ident_mode == "ham")
