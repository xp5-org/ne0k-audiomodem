# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""I/O type -> device addresses: what "Audio / GNURadio / libsdr, local / remote" opens.

The front page's I/O Type picker and Settings > Output Device store the choice in OutputConfig;
the modem itself only ever sees two connector addresses (RX, TX).  This module is the one place
that maps one to the other, so the GUI, the control port and the tests agree:

    audio              the front-page RX / TX devices, as picked
    libsdr   local     RX rtlsdr:FREQ,g=..  (rtl_fm FM receiver)      TX the front-page output
    gnuradio local     RX = TX = gr:127.0.0.1:BASE+node  (medium started here if not running)
    gnuradio remote    RX = TX = gr:HOST:PORT            (a medium on another host)

libsdr remote (rtl_tcp) is not built; :func:`availability` says so instead of failing at open.
"""
from __future__ import annotations

from ..audio import gr_backend, rtlsdr_backend
from ..audio.base import AudioError

KINDS = ("audio", "gnuradio", "libsdr")


def availability(kind: str, location: str = "local") -> tuple[bool, str]:
    """(can this I/O type be opened on this machine, why not).  Cheap enough for a menu."""
    if kind == "audio":
        return True, ""
    if kind == "libsdr":
        if location == "remote":
            return False, "remote libsdr (rtl_tcp) is not supported yet"
        return rtlsdr_backend.RtlsdrConnector().available()
    if kind == "gnuradio":
        if location == "remote":
            return True, ""                   # only the far end needs GNU Radio
        return gr_backend.local_available()
    return False, f"unknown I/O type {kind!r}"


def describe(out) -> str:
    """One line for the I/O panel / log: what this OutputConfig opens."""
    k = out.io_type
    if k == "libsdr":
        return f"libsdr: RTL-SDR FM {out.sdr_freq_mhz:g} MHz, gain {out.sdr_gain_db:g} dB (RX only)"
    if k == "gnuradio":
        if out.location == "remote":
            return f"GNU Radio medium {out.host}:{out.port} (remote)"
        return f"GNU Radio medium 127.0.0.1:{out.gr_base_port + out.gr_node} (local, node {out.gr_node})"
    return "audio devices"


def resolve(out, rx_ui: str | None, tx_ui: str | None, rate: int = 48000,
            start_medium: bool = True) -> tuple[str | None, str | None]:
    """(rx, tx) addresses to open for OutputConfig ``out``.  ``rx_ui`` / ``tx_ui`` are the
    front-page picks (used by audio, and by libsdr for TX).  gnuradio local starts the medium
    unless ``start_medium`` is False.  AudioError with the reason when it cannot be opened."""
    kind = out.io_type
    if kind == "audio":
        return rx_ui, tx_ui
    ok, why = availability(kind, out.location)
    if not ok:
        raise AudioError(f"{kind} ({out.location}): {why}")
    if kind == "libsdr":
        rx = rtlsdr_backend.address(out.sdr_freq_mhz * 1e6, out.sdr_gain_db, out.sdr_ppm, out.sdr_device)
        return rx, tx_ui
    fmt = "" if out.gr_format == "cf32" else "/" + out.gr_format
    if out.location == "remote":
        a = f"gr:{out.host}:{int(out.port)}{fmt}"
        return a, a
    nodes = max(int(out.gr_nodes), int(out.gr_node) + 1)
    if start_medium:
        m = gr_backend.ensure_local_medium(nodes, int(out.gr_base_port), int(rate), out.gr_format,
                                           noise_amp=float(out.gr_noise_amp))
        a = m.address(int(out.gr_node))
    else:
        a = f"gr:127.0.0.1:{int(out.gr_base_port) + int(out.gr_node)}{fmt}"
    return a, a
