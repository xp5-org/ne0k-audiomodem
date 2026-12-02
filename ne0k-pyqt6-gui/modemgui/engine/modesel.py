# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The top bar's mode selectors: Modem, DSP, Link type and Link mode, as data both GUIs are built from.

The selectors hold no state of their own.  Every option names the settings it writes, so the bar is always read
back from the settings (``derive``) and a pick is always written to them (``apply``): the bar cannot show one mode
while the engine runs another.  ``uipages`` writes these tables into ui_params.json under ``modes``, and the c89
build compiles ``modesel_tab.h`` from that file (``gen_settings.py --modes``); ``modesel.c`` there runs the same
algorithm as this module, and tests/test_modesel.py checks the two agree on every combination.

Axes, in order.  An axis is checked only against the axes before it, and a pick moves any later axis that it rules
out to that axis's first allowed option:

  modem     Simple / IQ Complex                  general.phy: which PHY, never the device
  dsp       CSS / OFDM / CSS + OFDM / Vocoder    general.modem, voice.enabled (the vocoder rides an OFDM link)
  waveform  Adaptive / RobustLink                ofdm.waveform; shown as the DSP menu's OFDM submenu
  link      Mesh / P2P / Broadcast / Hub / Hub Relay / Test Ranging / Calibrate     general.topology
  duplex    Half Duplex / Full Duplex EC / Full Duplex Guard / Full Duplex IB / One-way
            general.link_type, ofdm.duplex

``na`` is the value of an axis that does not apply (the waveform of CSS, the link mode of a ranging run).  No menu
offers it; the rules make it the only allowed option where it applies.

Adding an option: add it to ``AXES``, give it a rule for every combination it does not support, and a write for
every setting it changes; then regenerate ui_params.json and modesel_tab.h.  tests/test_modesel.py fails when a
combination reads back as another one, a write uses a value its setting does not offer, or an axis has no allowed
option."""
from __future__ import annotations

import itertools

NA = "na"


def _opts(*pairs):
    return [{"value": v, "label": l} for v, l in pairs]


AXES = [
    {"key": "modem", "label": "Modem", "options": _opts(("simple", "Simple"), ("complex", "IQ Complex"))},
    {"key": "dsp", "label": "DSP", "options": _opts(("css", "CSS"), ("ofdm", "OFDM"), ("css_ofdm", "CSS + OFDM"),
                                                                ("vocoder", "Vocoder"))},
    {"key": "waveform", "label": "Waveform", "parent": "dsp", "parent_value": "ofdm",
     "options": _opts(("adaptive", "Adaptive"), ("robustlink", "RobustLink"), (NA, "n/a"))},
    {"key": "link", "label": "Link type",
     "options": _opts(("mesh", "Mesh"), ("p2p", "P2P"), ("broadcast", "Broadcast"), ("hub", "Hub"),
                      ("hub_relay", "Hub Relay"), ("ranging", "Test Ranging"), ("calibrate", "Calibrate"))},
    {"key": "duplex", "label": "Link mode",
     "options": _opts(("half", "Half Duplex"), ("fd_ec", "Full Duplex EC"), ("fd_guard", "Full Duplex Guard"),
                      ("fd_ib", "Full Duplex IB"), ("oneway", "One-way"), (NA, "n/a"))},
]
AXIS_KEYS = [a["key"] for a in AXES]

_ALL_LINKS = ("mesh", "p2p", "broadcast", "hub", "hub_relay", "ranging", "calibrate")
_SHARED = ("mesh", "hub", "hub_relay")
_OFDM_LINK = ("ofdm", "vocoder")                 # DSPs whose link is one OFDM link: link type and mode apply alike

# (axis, options ruled out, when {earlier axis: values}, why).  The first rule that matches gives the tooltip.
RULES = [
    ("dsp", ("css", "css_ofdm"), {"modem": ("complex",)}, "IQ Complex carries OFDM only"),

    ("waveform", ("adaptive", "robustlink"), {"dsp": ("css", "css_ofdm")}, "CSS has no OFDM waveform"),
    ("waveform", (NA,), {"dsp": _OFDM_LINK}, "OFDM needs a waveform"),
    ("waveform", ("robustlink",), {"dsp": ("vocoder",)},
     "RobustLink carries 20-200 b/s, under the vocoder's 725 bps: the vocoder needs the adaptive waveform"),
    ("waveform", ("robustlink",), {"modem": ("complex",)}, "RobustLink runs on the Simple path only"),

    ("link", ("mesh", "hub", "hub_relay"), {"modem": ("complex",)},
     "IQ Complex runs point to point only: a mesh or hub needs a bit table per peer, not built yet"),
    ("link", ("broadcast",), {"modem": ("complex",)}, "IQ Complex has no broadcast carrier yet"),
    ("link", ("ranging", "calibrate"), {"modem": ("complex",)},
     "Ranging and level calibration run on the Simple (audio) path"),
    ("link", ("hub", "hub_relay"), {"dsp": ("css", "css_ofdm")}, "Hub modes are OFDM only"),
    ("link", ("mesh", "hub", "hub_relay"), {"dsp": ("vocoder",)},
     "Speech needs a steady stream: a mesh or hub hands the channel round in turns"),
    ("link", ("ranging", "calibrate"), {"dsp": ("vocoder",)},
     "Ranging and calibration carry no data: pick CSS or OFDM for them"),
    ("link", ("broadcast",), {"dsp": ("css_ofdm",)},
     "CSS + OFDM brings an OFDM link up per transfer and a broadcast has no link: pick CSS or OFDM"),
    ("link", ("mesh", "broadcast", "hub", "hub_relay", "ranging", "calibrate"), {"waveform": ("robustlink",)},
     "RobustLink is a one-way point-to-point waveform: pick Adaptive in the DSP menu"),

    ("duplex", (NA,), {"link": ("mesh", "p2p", "broadcast", "hub", "hub_relay")}, "This link type has a link mode"),
    ("duplex", ("half", "fd_ec", "fd_guard", "fd_ib", "oneway"), {"link": ("ranging", "calibrate")},
     "Ranging and calibration run their own exchange"),
    ("duplex", ("fd_ec", "fd_guard", "fd_ib", "oneway"), {"link": ("mesh",)},
     "A mesh shares the channel in half-duplex turns"),
    ("duplex", ("fd_ec", "fd_guard", "fd_ib", "oneway"), {"link": ("hub", "hub_relay")},
     "The hub runs the channel in half-duplex turns"),
    ("duplex", ("half", "fd_ec", "fd_guard", "fd_ib"), {"link": ("broadcast",)}, "A broadcast is one-way"),
    ("duplex", ("half", "fd_ec", "fd_guard", "fd_ib"), {"waveform": ("robustlink",)}, "RobustLink is one-way"),
    ("duplex", ("fd_ec", "fd_guard"), {"dsp": ("css",), "link": ("p2p",)},
     "CSS full duplex (echo cancel, TDMA-windowed chirps after the handshake) is a TODO in CSS_TODO.md"),
    ("duplex", ("oneway",), {"dsp": ("css",), "link": ("p2p",)}, "CSS sends packets: it has no one-way link"),
    ("duplex", ("oneway",), {"dsp": ("vocoder",), "link": ("p2p",)},
     "One-way speech is a broadcast: pick Link type Broadcast"),
    ("duplex", ("fd_ec", "fd_guard", "fd_ib", "oneway"), {"dsp": ("css_ofdm",), "link": ("p2p",)},
     "CSS + OFDM brings up an ARQ link per transfer"),
    ("duplex", ("fd_ib",), {"modem": ("simple",)}, "In-band full duplex needs IQ Complex"),
    ("duplex", ("fd_ec",), {"modem": ("complex",)},
     "The echo canceller is the audio line's: IQ Complex full duplex is IB"),
    ("duplex", ("fd_guard",), {"modem": ("complex",)}, "FDD by LO offset on IQ Complex is not built yet"),
    ("duplex", ("oneway",), {"modem": ("complex",), "link": ("p2p",)},
     "The IQ Complex link is ARQ both ways: one-way is not built yet"),
]

# (when {axis: values}, setting, accepted values).  apply() writes the first accepted value unless the setting already
# holds one of them, so a submenu's pick (oneway vs stream) survives; derive() takes any of them.
WRITES = [
    ({"modem": ("simple",)}, "general.phy", ("simple",)),
    ({"modem": ("complex",)}, "general.phy", ("complex",)),
    ({"dsp": ("css",)}, "general.modem", ("css",)),
    ({"dsp": ("css_ofdm",)}, "general.modem", ("css_promote_ofdm",)),
    ({"dsp": _OFDM_LINK, "link": tuple(l for l in _ALL_LINKS if l != "broadcast")}, "general.modem", ("ofdm_only",)),
    ({"dsp": _OFDM_LINK, "link": ("broadcast",)}, "general.modem", ("ofdm_broadcast",)),
    ({"dsp": ("vocoder",)}, "voice.enabled", ("True",)),
    ({"dsp": ("css", "ofdm", "css_ofdm")}, "voice.enabled", ("False",)),
    ({"waveform": ("adaptive",)}, "ofdm.waveform", ("adaptive",)),
    ({"waveform": ("robustlink",)}, "ofdm.waveform", ("robustlink",)),
] + [({"link": (l,)}, "general.topology", (l,)) for l in _ALL_LINKS] + [
    ({"link": _SHARED, "dsp": ("ofdm",)}, "general.link_type", ("half", "arq")),
    ({"link": ("broadcast",), "dsp": _OFDM_LINK}, "general.link_type", ("bcast",)),
    ({"link": ("p2p",), "dsp": _OFDM_LINK, "duplex": ("half",)}, "general.link_type", ("half",)),
    ({"duplex": ("fd_ec", "fd_guard", "fd_ib")}, "general.link_type", ("full",)),
    ({"duplex": ("fd_ec",)}, "ofdm.duplex", ("ec",)),
    ({"duplex": ("fd_guard",)}, "ofdm.duplex", ("fdd",)),
    ({"link": ("p2p",), "duplex": ("oneway",)}, "general.link_type", ("oneway", "stream")),
]

# Settings a selected option shows as radio rows under it in its menu: (axis, option, setting, values, labels).
SUBMENUS = [
    ("duplex", "oneway", "general.link_type", ("oneway", "stream"), ("Frames", "Stream")),
    ("duplex", "oneway", "general.sender", ("initiator", "responder", "both"), ("Initiator sends", "Responder sends",
                                                                                 "Both, turn-taking")),
]

# Other settings' choices that a mode rules out: (setting, values, when, why).  The I/O type menu greys them.
GATES = [
    ("output.io_type", ("libsdr",), {"modem": ("complex",)}, "rtl_fm delivers FM audio, not I/Q"),
]

# Values older builds saved: (setting, old value, ((setting, new value), ...)), applied when settings load.
LEGACY = [
    ("general.modem", "robustlink", (("general.modem", "ofdm_only"), ("ofdm.waveform", "robustlink"))),
]


def axis(key: str) -> dict:
    return AXES[AXIS_KEYS.index(key)]


def values(key: str) -> list[str]:
    return [o["value"] for o in axis(key)["options"]]


def label(key: str, value: str) -> str:
    return next(o["label"] for o in axis(key)["options"] if o["value"] == value)


def _match(when: dict, sel: dict) -> bool:
    return all(sel.get(a) in vs for a, vs in when.items())


def why_not(sel: dict, key: str, value: str) -> str:
    """'' when ``value`` is allowed on axis ``key`` after the axes before it in ``sel``, else the first rule's reason."""
    for ax, vs, when, why in RULES:
        if ax == key and value in vs and _match(when, sel):
            return why
    return ""


def allowed(sel: dict, key: str) -> list[str]:
    return [v for v in values(key) if not why_not(sel, key, v)]


def fix(sel: dict, start: str | None = None) -> dict:
    """``sel`` with every axis after ``start`` (all, when None) moved to its first allowed option if it was ruled out."""
    out = dict(sel)
    i0 = 0 if start is None else AXIS_KEYS.index(start) + 1
    for key in AXIS_KEYS[i0:]:
        ok = allowed(out, key)
        if out.get(key) not in ok:
            out[key] = ok[0]
    return out


def pick(sel: dict, key: str, value: str) -> dict:
    """The selection after the user picks ``value`` on axis ``key``: ValueError when it is ruled out."""
    why = why_not(sel, key, value)
    if why:
        raise ValueError(f"{axis(key)['label']} {label(key, value)}: {why}")
    return fix({**sel, key: value}, key)


def combos() -> list[dict]:
    """Every valid selection, in axis option order: the order derive() tries them in."""
    out = []
    for vals in itertools.product(*(values(k) for k in AXIS_KEYS)):
        sel = dict(zip(AXIS_KEYS, vals))
        if all(not why_not(sel, k, sel[k]) for k in AXIS_KEYS):
            out.append(sel)
    return out


def writes(sel: dict) -> list[tuple[str, tuple]]:
    return [(key, vs) for when, key, vs in WRITES if _match(when, sel)]


def apply(sel: dict, get, put) -> list[str]:
    """Write ``sel`` to the settings through get(key) -> str and put(key, str); returns the keys it changed."""
    changed = []
    for key, vs in writes(sel):
        if str(get(key)) not in [str(v) for v in vs]:
            put(key, str(vs[0]))
            changed.append(key)
    return changed


def derive(get) -> tuple[dict, bool]:
    """The selection the settings hold: (sel, True) for the first combination whose writes all hold, else the
    combination that matches the most settings and False (the settings name no top-bar mode)."""
    best, best_n = None, -1
    for sel in combos():
        w = writes(sel)
        n = sum(str(get(k)) in [str(v) for v in vs] for k, vs in w)
        if n == len(w):
            return sel, True
        if n > best_n:
            best, best_n = sel, n
    return best, False


def mismatches(sel: dict, get) -> list[str]:
    """``section.key=value`` for each setting that ``sel`` writes but the settings do not hold."""
    return [f"{k}={get(k)}" for k, vs in writes(sel) if str(get(k)) not in [str(v) for v in vs]]


def upgrade(get, put) -> list[str]:
    """Apply LEGACY to loaded settings; returns the keys it changed."""
    changed = []
    for key, old, new in LEGACY:
        if str(get(key)) == old:
            for k, v in new:
                put(k, v)
                changed.append(k)
    return changed


def gate_why(sel: dict, key: str, value: str) -> str:
    for k, vs, when, why in GATES:
        if k == key and value in vs and _match(when, sel):
            return why
    return ""


def summary(sel: dict) -> str:
    """'Simple, OFDM, P2P, Half Duplex' (the waveform only when it is RobustLink)."""
    parts = [label(k, sel[k]) for k in AXIS_KEYS if sel[k] != NA and (k != "waveform" or sel[k] == "robustlink")]
    return ", ".join(parts)


def document() -> dict:
    """The ``modes`` block of ui_params.json."""
    def w(when):
        return {a: list(vs) for a, vs in when.items()}
    return {"axes": [{**{k: v for k, v in a.items() if k != "options"},
                      "options": [{**o, "menu": o["value"] != NA} for o in a["options"]]} for a in AXES],
            "rules": [{"axis": a, "values": list(vs), "when": w(when), "reason": why} for a, vs, when, why in RULES],
            "writes": [{"when": w(when), "key": k, "values": list(vs)} for when, k, vs in WRITES],
            "submenus": [{"axis": a, "value": v, "key": k, "values": list(vs), "labels": list(ls)}
                         for a, v, k, vs, ls in SUBMENUS],
            "gates": [{"key": k, "values": list(vs), "when": w(when), "reason": why} for k, vs, when, why in GATES],
            "legacy": [{"key": k, "old": o, "set": [list(p) for p in new]} for k, o, new in LEGACY]}
