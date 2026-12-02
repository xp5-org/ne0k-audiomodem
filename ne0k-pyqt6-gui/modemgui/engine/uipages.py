# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The settings pages without Qt, and the UI params file both GUIs are built from.

The config dataclasses in ``modemcfg`` describe every field; ``TABS`` says which page shows which groups.  This module
joins the two into one list, ``params()``, and writes it as ``ui_params.json``:

    python3 -m modemgui.engine.uipages ui_params.json        write the file
    python3 -m modemgui.engine.uipages --check ui_params.json  exit 1 when the file is not what the code says

The Qt dialog reads the same tables directly.  The c89 build compiles its settings table from the file with
``ne0k-c89nuklear_gui/gen_settings.py``, so a field added to a dataclass reaches both GUIs through one file.  Schema:
ne0k-pyqt6-gui/UI_PARAMS.md."""
from __future__ import annotations

import json
import sys
from pathlib import Path

from . import modesel
from .appconfig import SECTIONS
from .modemcfg import describe

SCHEMA_VERSION = 1

# Settings-menu pages: (key, title, ((section, groups), ...)).  groups None = every group of that section that no
# other page claims, so a new group lands on its section's home page.  "Modem" holds what every mode shares; each
# topology / PHY / mode has its own page.  Titles use && for a literal & in a Qt tab label.  The c89 build numbers its
# pages in this order, so a new page goes at the end.
TABS = (("output", "Output Device", (("output", None),)),
        ("mode", "Modem", (("general", ("Mode", "Addressing", "Carrier sense", "Power save")),)),
        ("css", "CSS", (("css", None),)),
        ("ofdm", "OFDM", (("ofdm", None),)),
        ("mesh", "Mesh", (("general", None),)),
        ("hub", "Hub && Spoke", (("general", ("Hub & spoke",)),)),
        ("bcast", "Broadcast", (("udp", None), ("cssbcast", None))),
        ("sched", "Scheduled Carriers", (("ofdm", ("Carrier schedule",)),)),
        ("ham", "Ident", (("ham", None),)),
        ("serial", "Serial Port", (("serial", None),)),
        ("remote", "Remote Control", (("remote", None),)),
        ("diag", "Debug && Logging", (("diag", None),)),
        ("voice", "Voice", (("voice", None),)),
        ("ports", "Ports", (("ports", None),)))
PAGE_ALIASES = {"ports": "serial", "general": "mode", "udp": "bcast", "cssbcast": "bcast"}   # older page keys
# Set once elsewhere, the CSS / OFDM copies follow: addressing and the channel on the Modem page, the sample rate on
# Output Device, an audio-device setting; I/Q devices have their own.
HIDDEN = {"css": ("node_id", "peer_id", "fs"),
          "ofdm": ("node_id", "peer_id", "fs", "channel", "mode", "role", "sender", "keyup_lead_s")}
# A section heads its part of a page with a caption and what it is for.
SECTION_CAPTIONS = {
    "udp": ("OFDM streaming broadcast (UDP)",
            "Modem = ofdm_broadcast: one continuous OFDM carrier, no handshake.  The sender airs the UDP datagrams an "
            "encoder (ffmpeg) sends to it; every listener hands what it decodes to a player (VLC)."),
    "cssbcast": ("CSS text broadcast (virtual serial port)",
                 "A separate one-way port: text the host writes to a tty (a pty, like the serial port) goes out as CSS "
                 "broadcast packets with a time code; each listener writes it to its own tty and keeps the clock.  "
                 "Uses the CSS page's band and symbol settings.  Opened instead of the serial port, not with it."),
    "voice": ("Speech vocoder",
              "Two sides.  Speech: the microphone and headphones below, at 8 kHz, coded at 725, 925 or 1200 bps.  "
              "Modem: the front-page devices and Output Device > I/O type carry the coded voice on air, a second sound "
              "card, an RTL-SDR or the GNU Radio medium.  Keep the two sides on different devices."),
}
# Qt widget ranges when a field gives none; the c89 table and the dialog both use them.
INT_RANGE = (0, 1_000_000)
FLOAT_RANGE = (-1e6, 1e6)


def tab_fields(cls, sec: str, groups) -> list[dict]:
    """The described fields of ``cls`` that page (sec, groups) shows."""
    claimed = {g for _k, _t, parts in TABS for s, gs in parts if s == sec and gs for g in gs}
    return [d for d in describe(cls) if d["name"] not in HIDDEN.get(sec, ())
            and (d["group"] in groups if groups else d["group"] not in claimed)]


def kind_of(d: dict) -> str:
    """int, float, bool, choice, device or text."""
    if d.get("device"):
        return "device"
    if d.get("choices"):
        return "choice"
    return {bool: "bool", int: "int", float: "float"}.get(d["kind"], "text")


def widget_range(d: dict) -> tuple:
    """lo, hi of the spin box a number field gets: its own, else INT_RANGE or FLOAT_RANGE."""
    lo, hi = INT_RANGE if d["kind"] is int else FLOAT_RANGE
    return (lo if d.get("lo") is None else d["lo"]), (hi if d.get("hi") is None else d["hi"])


def plain_title(title: str) -> str:
    return title.replace("&&", "&")


def params() -> list[dict]:
    """Every field a settings page shows, in page order, as the JSON rows of ui_params.json."""
    out = []
    for pi, (key, title, parts) in enumerate(TABS):
        for sec, groups in parts:
            for d in tab_fields(SECTIONS[sec], sec, groups):
                k = kind_of(d)
                row = {"key": f"{sec}.{d['name']}", "page": key, "page_index": pi, "group": d["group"],
                       "label": d["label"], "kind": k, "default": d["default"]}
                if d.get("choices"):
                    row["choices"] = list(d["choices"])
                if k in ("int", "float"):
                    row["lo"], row["hi"] = widget_range(d)
                    if k == "float":
                        row["step"] = d.get("step") or 0.1
                if k == "device":
                    row["device"] = d["device"]
                row["help"] = d.get("tip") or ""
                out.append(row)
    return out


def document() -> dict:
    return {"about": "Settings pages of both ne0k GUIs, written by modemgui/engine/uipages.py from the config "
                     "dataclasses.  Do not edit; change modemcfg.py and regenerate.  Schema: ne0k-pyqt6-gui/UI_PARAMS.md.",
            "version": SCHEMA_VERSION,
            "pages": [{"key": k, "title": plain_title(t), "sections": [s for s, _g in parts],
                       **({"captions": {s: list(SECTION_CAPTIONS[s]) for s, _g in parts if s in SECTION_CAPTIONS}}
                          if any(s in SECTION_CAPTIONS for s, _g in parts) else {})}
                      for k, t, parts in TABS],
            "hidden": [f"{s}.{n}" for s, ns in HIDDEN.items() for n in ns],
            "params": params(),
            "modes": modesel.document()}


def dumps() -> str:
    return json.dumps(document(), indent=1, ensure_ascii=False) + "\n"


def main(argv: list[str]) -> int:
    check = "--check" in argv
    paths = [a for a in argv if a != "--check"]
    if len(paths) != 1:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    path = Path(paths[0])
    text = dumps()
    if check:
        if not path.exists() or path.read_text() != text:
            print(f"{path}: out of date; run python3 -m modemgui.engine.uipages {path}")
            return 1
        print(f"ok: {path}: {len(document()['params'])} parameters")
        return 0
    path.write_text(text)
    print(f"wrote {path}: {len(document()['params'])} parameters on {len(TABS)} pages")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
