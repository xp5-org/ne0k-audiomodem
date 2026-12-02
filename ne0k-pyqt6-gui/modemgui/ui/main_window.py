# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
from __future__ import annotations

import collections
import dataclasses
import json
import os
import platform
import sys
import threading
import time
from pathlib import Path

from PySide6.QtCore import QSettings, QTimer, Qt, Signal
from PySide6.QtGui import QAction, QDesktopServices, QGuiApplication
from PySide6.QtCore import QUrl
from PySide6.QtWidgets import (QDockWidget, QFileDialog, QMainWindow, QMessageBox, QStatusBar, QTabWidget, QToolBar)

from ..audio import SINK, SOURCE, AudioError, rfhint
from .. import APP_NAME, __version__, native
from ..engine import OfdmData, Session, fpucheck
from ..engine.diag import Diagnostics
from ..engine.mesh_node import MeshConfig, MeshNode
from ..engine.p2p_link import P2pLink
from .appsettings import AppSettings
from .bridge import EngineBridge
from .control_column import ControlColumn
from . import context_help
from .inspector import Inspector, name_widgets
from .io_panel import IoPanel
from .lockbar import LockBar
from .log_view import LogView
from .modem_feed import ModemFeed
from .pianoroll import LinkLog, PianoRoll
from .probe_view import ProbePanel
from .settings_dialog import TABS as SETTINGS_TABS, SettingsDialog
from .spectro_view import SpectroView
from .statusstrip import StatusStrip


STATE_VERSION = 6                          # bump when the dock set changes (tabs -> docks 1 -> 2, BAT dock 2 -> 3, status strip 4 -> 5, 800x600 layout 5 -> 6)


def g_hub(g) -> bool:
    """Hub & spoke topology (hub / hub_relay): the hub's schedule runs the channel."""
    from ..engine.appconfig import is_hub
    return is_hub(g)


def _echo(line: str) -> None:
    """Also write a line to the process stdout (the run's modemgui.log), timestamped like the CLI path does."""
    try:
        print(f"{time.strftime('%H:%M:%S')} {line}", flush=True, file=sys.__stdout__)
    except Exception:
        pass


class _LoggedStatusBar(QStatusBar):
    """Every status-bar message (errors such as 'Mesh link: OFDM_ONLY VIOLATION ...' included) is also logged:
    to the diagnostics log and stdout, so nothing is shown on screen without leaving a trace in the log files."""

    def __init__(self, parent, log) -> None:
        super().__init__(parent)
        self._log = log

    def showMessage(self, text: str, timeout: int = 0) -> None:
        if text:
            self._log("status: " + text)
        super().showMessage(text, timeout)


class MainWindow(QMainWindow):
    _link_cal_done = Signal(object)        # Calibrate link worker -> GUI thread: the rows, or the error text

    def __init__(self, session: Session | None = None, settings: QSettings | None = None):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME} {__version__}")
        self.resize(800, 600)              # the whole program must fit 800x600
        self.settings = settings or QSettings("XP5-ORG", "modemgui")
        self.app = AppSettings(self.settings)
        self.modem_on = False                 # powered on: Start modem pressed (audio open is separate)
        self.link: MeshNode | None = None     # css = control plane only, ofdm = CSS + on-demand OFDM links
        self.serial = None                    # engine.serialbridge.SerialBridge (POSIX only)
        self.udp = None                       # engine.udpbridge.UdpBridge (data stream over UDP)
        self.bcast = None                     # engine.css_bcast.CssBcastPort (one-way CSS text + time code)
        self.session = session or Session()
        self.bridge = EngineBridge(self.session, parent=self)
        self.diag = Diagnostics(self.app.diag, header={"modemgui": __version__,
                                                       "platform": platform.platform()})
        self.logview = LogView()
        self.diag.on_line = self.logview.add
        try:
            for v in native.inventory():
                self.diag.header[f"c lib {v['lib']}"] = "ok" if v["ok"] else "ERR"
        except Exception as e:
            self.diag.header["c libs"] = f"unavailable: {e}"
        self.diag.start_log()
        self.setStatusBar(_LoggedStatusBar(self, lambda m: (self.diag.log(m), _echo(m))))
        self.session.ident.cfg, self.session.ident.log = self.app.ham, self.diag.log

        self.io = IoPanel(self.session, self.settings)
        self._fpu_check()
        dock = QDockWidget("I/O", self)
        dock.setObjectName("dock-io")
        self.io_dock = dock
        self.column = ControlColumn(self.io)
        self.io.output_provider = lambda: self.app.output       # I/O type -> addresses (engine/iotype.py)
        self.column.set_io_type(self.app.output.io_type)
        self.column.io_type_changed.connect(self._set_io_type)
        self.io.iq_cfg_provider = self._iq_cfg
        self.io.show_io_type()
        dock.setWidget(self.column)
        self.addDockWidget(Qt.LeftDockWidgetArea, dock)

        self.linklog = LinkLog()
        self.spectro = SpectroView(log=self.linklog)
        self.spectro.col_dt = self.session._stft_args[1] / self.session.spec.rate
        self.pianoroll = PianoRoll(self.linklog)
        self.pll = LockBar()               # one PLL bar for whichever modem is active
        pll_bar = QToolBar("PLL", self)
        pll_bar.setObjectName("bar-pll"); pll_bar.setMovable(False)
        pll_bar.addWidget(self.pll)
        self.addToolBar(Qt.BottomToolBarArea, pll_bar)
        self.strip = StatusStrip(self.session)
        top_bar = QToolBar("Status", self)
        top_bar.setObjectName("bar-status"); top_bar.setMovable(False)
        top_bar.addWidget(self.strip)
        self.addToolBar(Qt.TopToolBarArea, top_bar)
        self.strip.start()
        self.bat = ProbePanel()
        self.feed = ModemFeed(self.pll, self.logview.add, self)
        # Every pane is a dock: drag a title bar to tile it beside/above/below another, onto
        # another pane to tab with it, or out of the window to float it.
        self.setDockNestingEnabled(True)
        self.setTabPosition(Qt.AllDockWidgetAreas, QTabWidget.North)
        self.setDocumentMode(True)
        self.panes: list[QDockWidget] = []
        self._front = 0                    # last pane raised to the top of its tab group
        for title, w in (("Spectrograph", self.spectro), ("Event Log", self.pianoroll),
                         ("BAT", self.bat), ("Log", self.logview)):
            d = QDockWidget(title, self)
            d.setObjectName("dock-" + title.lower())
            d.setWidget(w)
            d.visibilityChanged.connect(lambda vis, i=len(self.panes): vis and setattr(self, "_front", i))
            self.panes.append(d)
        self._reset_layout()

        self.io.power_clicked.connect(self._toggle_power)
        self.io.calibrate_clicked.connect(self._toggle_link_cal)
        self._link_cal_done.connect(self._on_link_cal_done)
        self._link_cal_stop: threading.Event | None = None
        self.bridge.status.connect(self.io.on_status)
        self.bridge.levels.connect(self.io.on_levels)
        self.level_hist: collections.deque = collections.deque(maxlen=200)     # ~10 s of Levels, for INFO / the control port
        self.bridge.levels.connect(lambda lv: self.level_hist.append((time.monotonic(), lv)))
        self.bridge.levels.connect(self.strip.on_levels)
        self.bridge.spectrum.connect(self.spectro.on_spectrum)
        self.bridge.status.connect(lambda st: st.state == "closed" and self.spectro.clear())
        self.bridge.decoded.connect(self._mesh_event)       # the mesh control plane reads CSS packets
        self.bridge.link.connect(self._mesh_event)
        self.bridge.decoded.connect(self.feed.on_decoded)
        self.bridge.probe.connect(self.bat.on_probe)
        self.bridge.ofdm_data.connect(self.feed.on_data)
        self.bridge.decoded.connect(lambda d: self.column.link_info.record_rx(len(d.payload) or len(d.text)))
        self.bridge.ofdm_data.connect(lambda d: self.column.link_info.record_rx(d.nbytes))
        self._info_timer = QTimer(self); self._info_timer.setInterval(500)
        self._info_timer.timeout.connect(self._refresh_info); self._info_timer.start()
        self.bridge.link.connect(self.pianoroll.on_link)
        self.bridge.link.connect(self.spectro.on_link)
        self.bridge.link.connect(self.feed.on_link)
        self.bridge.status.connect(self._on_status)
        self.io.message.connect(self.statusBar().showMessage)
        self.libs_lbl = self._backend_label()
        self.statusBar().addPermanentWidget(self.libs_lbl)
        self.statusBar().setObjectName("statusbar")

        self._build_menus(dock)
        name_widgets(self)
        self.inspector = Inspector(self)
        self.inspect_action.setShortcut("Ctrl+Shift+I")
        self.help_action.setShortcut("Ctrl+Shift+H")
        self.inspect_action.triggered.connect(lambda on: self.inspector.toggle(on, Inspector.NAMES))
        self.help_action.triggered.connect(lambda on: self.inspector.toggle(on, Inspector.HELP))
        self.inspector.mode_changed = self._inspect_mode_changed
        context_help.install()                          # right-click anything for its help
        self.feed.set_link(None)
        self._apply_view_settings()
        self._show_mode()

        # What the user had last time: window, docks, tab, draft message, overlay.
        geo = self.settings.value("window/geometry")
        if geo:
            self.restoreGeometry(geo)
        state = self.settings.value("window/state")
        if state:
            self.restoreState(state, STATE_VERSION)
        try:
            self.show_pane(int(self.settings.value("ui/tab", 0)))
        except (TypeError, ValueError):
            pass
        self.spectro.overlay.setChecked(str(self.settings.value("ui/overlay", "false")).lower() == "true")
        self.spectro.overlay.toggled.connect(lambda on: self.settings.setValue("ui/overlay", on))

    def _show_mode(self) -> None:
        g = self.app.general
        if g_hub(g):
            self.column.set_mode(f"{g.modem.upper()}, hub & spoke{' + relay' if g.topology == 'hub_relay' else ''}, "
                                 + (f"HUB (node {g.node_id}) of {g.hub_nodes}" if g.node_id == g.hub_id
                                    else f"node {g.node_id}, hub {g.hub_id}"))
            return
        self.column.set_mode(f"{g.modem.upper()}, {'point to point' if g.topology == 'p2p' else 'mesh'}, "
                             f"node {g.node_id}" + (f" -> {g.peer_id}" if g.topology == "p2p" else ", beacons " + ("on" if g.beacon else "off")))

    def _bridge_counts(self) -> None:
        """The UDP / serial data port moves bytes without the mesh link: count what it carried (the bcast link's
        aired / delivered payload for UDP) into Link Info, and show the carrier's payload rate as the link rate."""
        br = self.udp or self.serial or self.bcast
        if br is None:
            self._br_seen = None
            return
        L = getattr(br, "link", None)
        if self.bcast:
            sent, got = br.tx_count, br.rx_count
        elif self.udp and self.udp.via_node:
            sent, got = br.tx_count, br.rx_count
        elif self.udp:
            sent, got = L.bcast_bytes if self.app.udp.role == "send" else 0, br.rx_count
        else:
            sent, got = br.tx_count, br.rx_count
        last = getattr(self, "_br_seen", None)
        if last is None or last[0] is not br:
            last = (br, 0, 0)
        if sent > last[1]:
            self.column.link_info.record_tx(sent - last[1])
        if got > last[2]:
            self.column.link_info.record_rx(got - last[2])
        self._br_seen = (br, max(sent, last[1]), max(got, last[2]))
        if self.udp and L is not None and not self.udp.via_node:
            send = self.app.udp.role == "send"
            self.column.link_info.set_linkrate(0 if send else L.phy_bps, L.phy_bps if send else 0)

    def _refresh_info(self) -> None:
        m = self.link
        detail = ""
        self._bridge_counts()
        if self.udp is not None and self.udp.via_node:
            detail = (f"UDP {'in' if self.app.udp.role == 'send' else 'out'}: "
                      f"{self.udp.tx_count} B sent, {self.udp.rx_count} B received")
        elif self.udp is not None:
            L = self.udp.link
            if self.app.udp.role == "send":
                detail = (f"OFDM broadcast sender: chunks aired {L.bcast_chunks}, payload {L.bcast_bytes} B, "
                          f"backlog dropped {L.bcast_dropped} B")
            else:
                detail = (f"OFDM broadcast listener (from node {self.app.udp.sender_id}): chunks {L.bcast_chunks}, "
                          f"payload {L.bcast_bytes} B, lost {L.lost_frames}, bad {L.rx_errors}")
        if self.bcast is not None:
            b = self.bcast
            if b.send_role:
                detail = (f"CSS broadcast sender: packets {b.pkts} (text {b.data_pkts}, TIME {b.time_pkts}), "
                          f"text sent {b.tx_count} B, queued {len(b._txq)} B")
            else:
                detail = (f"CSS broadcast listener (from node {self.app.cssbcast.sender_id}): PLL "
                          f"{'locked' if b.pll_locked else 'searching'}; {b.time_line()}; packets {b.pkts}, "
                          f"text {b.rx_count} B, lost {b.lost}")
        if isinstance(m, P2pLink):
            detail = m.describe()
            self.column.link_info.detail.setStyleSheet("")
        elif m is not None and m.phy.describe(m):                      # a PHY with its own status line (complex: no neighbours)
            detail = m.phy.describe(m)
        elif m is not None:
            links = ", ".join(f"{k} {v}" for k, v in m.link_states().items()) or "none"
            near = ", ".join(f"{n} ({snr:.0f} dB)" for n, (snr, _) in sorted(m.neighbors.items())) or "none"
            phy_label = {"css_only": "CSS only", "ofdm_only": "OFDM only"}.get(m.mesh.phy_mode, "CSS + OFDM")
            detail = (f"node {m.me}, {phy_label}; "
                      f"heard: {near}; beacons sent {m.beacons_tx}; "
                      f"OFDM links: {links}; tx {m.tx_count} / rx {m.rx_count}, "
                      f"CSS fallbacks {m.css_fallbacks}, requests {m.reqs}")
            if m.ofdm_only_violations:
                detail = (f"⚠ OFDM_ONLY VIOLATION ×{len(m.ofdm_only_violations)}: "
                          f"{m.ofdm_only_violations[-1]} ⚠\n") + detail
                self.column.link_info.detail.setStyleSheet("color: red; font-weight: bold")
            else:
                self.column.link_info.detail.setStyleSheet("")
        self.column.link_info.refresh(detail)
        self.column.uart.refresh(self.serial)

    def _reset_layout(self) -> None:
        """Default arrangement (css_modem_UI.xls, second mock): I/O on the left, Spectrograph /
        Event Log / BAT stacked on the right, Log tabbed with BAT -- four panes stacked do not fit 600 px."""
        for d in self.panes:
            d.setFloating(False)
            self.addDockWidget(Qt.RightDockWidgetArea, d)
            d.show()
        for a, b in zip(self.panes[:2], self.panes[1:3]):
            self.splitDockWidget(a, b, Qt.Vertical)
        self.tabifyDockWidget(self.panes[2], self.panes[3])
        self.panes[2].raise_()
        self.resizeDocks([self.io_dock], [250], Qt.Horizontal)     # control column is narrow

    def _tab_all(self) -> None:
        for d in self.panes:
            d.setFloating(False)
            self.addDockWidget(Qt.RightDockWidgetArea, d)
            d.show()
        for d in self.panes[1:]:
            self.tabifyDockWidget(self.panes[0], d)
        self.panes[0].raise_()

    def reset_layout(self) -> None:
        self.io_dock.show(); self.io_dock.setFloating(False)
        self.addDockWidget(Qt.LeftDockWidgetArea, self.io_dock)
        self._reset_layout()

    def arrange(self, mode: str) -> None:
        """Preset arrangements of the six panes; drag title bars from there for anything else."""
        if mode == "tabbed":
            return self._tab_all()
        if mode == "stacked":
            return self._reset_layout()
        for d in self.panes:
            d.setFloating(False)
            self.addDockWidget(Qt.RightDockWidgetArea, d)
            d.show()
        first = self.panes[0]
        if mode in ("vertical", "horizontal"):
            o = Qt.Vertical if mode == "vertical" else Qt.Horizontal
            for a, b in zip(self.panes, self.panes[1:]):
                self.splitDockWidget(a, b, o)
        else:                                         # two columns, three rows
            left, right = self.panes[0::2], self.panes[1::2]
            self.splitDockWidget(left[0], right[0], Qt.Horizontal)
            for col in (left, right):
                for a, b in zip(col, col[1:]):
                    self.splitDockWidget(a, b, Qt.Vertical)

    def show_pane(self, i: int) -> None:
        d = self.panes[i]
        d.show(); d.raise_()
        self._front = i

    def current_pane(self) -> int:
        return self._front

    # compat with the CSS-only window: the live CSS settings
    @property
    def css_cfg(self):
        return self.app.css

    # -- menus -------------------------------------------------------------

    def _build_menus(self, io_dock) -> None:
        mb = self.menuBar()
        m = mb.addMenu("&File")
        m.addAction("&Open Settings...", self._open_settings_file, "Ctrl+O")
        m.addAction("&Save Settings...", self._save_settings_file, "Ctrl+S")
        m.addSeparator()
        m.addAction("E&xit", self.close, "Ctrl+Q")

        m = mb.addMenu("&Edit")
        m.addAction("&Copy status", lambda: QGuiApplication.clipboard().setText(
            self.statusBar().currentMessage()), "Ctrl+C")
        m.addAction("Send &ID now", self._send_id_now, "Ctrl+I")

        m = mb.addMenu("&Settings")
        self.settings_actions = {}
        for key, title, _parts in SETTINGS_TABS:      # one entry per settings page, in page order
            self.settings_actions[key] = m.addAction(title + "...", lambda k=key: self._open_settings(k))

        # The virtual serial port is opened from the Serial uart info group on the front page.
        self.serial_action = QAction("Open virtual serial port", self)
        self.serial_action.setCheckable(True); self.serial_action.setShortcut("Ctrl+P")
        self.serial_action.triggered.connect(lambda _=False: self._toggle_serial())
        if not hasattr(os, "openpty"):                  # Windows has no pty
            self.serial_action.setEnabled(False)
            self.serial_action.setToolTip("Virtual serial port needs a POSIX pty (Linux, macOS, FreeBSD).")
        self.addAction(self.serial_action)
        self.column.uart.set_action(self.serial_action)

        m = mb.addMenu("&View")
        m.addAction(io_dock.toggleViewAction())
        ov = m.addAction("Event &overlay on spectrograph")
        ov.setCheckable(True)
        ov.toggled.connect(self.spectro.overlay.setChecked)
        self.spectro.overlay.toggled.connect(ov.setChecked)
        m.addAction("&Clear events", self.pianoroll.clear)
        m.addSeparator()
        for d in self.panes:
            m.addAction(d.toggleViewAction())
        lm = m.addMenu("&Layout")
        for label, mode in (("&Default (stacked + tabs)", "stacked"), ("&All tabbed", "tabbed"),
                            ("Stacked &vertically", "vertical"),
                            ("Side by &side", "horizontal"), ("&Grid (2 columns)", "grid")):
            lm.addAction(label, lambda mode=mode: self.arrange(mode))
        m.addAction("&Reset layout", self.reset_layout)
        m.addSeparator()
        self.inspect_action = m.addAction("&Inspect UI names")
        self.inspect_action.setCheckable(True)
        self.help_action = m.addAction("Setting &help (click a setting)")
        self.help_action.setCheckable(True)

        m = mb.addMenu("&Help")
        m.addAction("&C library inventory", self._show_inventory)
        m.addAction("Open &capture folder", self._open_capture_dir)
        m.addAction("Save &diagnostic bundle...", self._save_bundle)
        m.addAction(f"&About {APP_NAME}", self._about)

    def _inspect_mode_changed(self, mode) -> None:
        self.inspect_action.setChecked(mode == Inspector.NAMES)
        self.help_action.setChecked(mode == Inspector.HELP)

    # -- settings ----------------------------------------------------------

    def _open_settings(self, page: str | None = None) -> None:
        if self.modem_on and page not in ("ham", "diag", "remote"):
            self.statusBar().showMessage("Stop the modem to change its settings (power it off and on again).")
            return
        dlg = SettingsDialog(self.app, self, page if isinstance(page, str) else None, io=self.io)
        if dlg.exec():
            dlg.apply()
            self.app.save()
            self._after_settings()
            self.statusBar().showMessage("Settings applied.")

    def _set_io_type(self, key: str) -> None:
        """Front-page I/O Type picker: store it like Settings > Output Device would."""
        self.app.output.io_type = key
        self._apply_view_settings()                 # the rate follows the I/O type
        self.app.save()
        self.io.show_io_type()
        self.diag.log(f"I/O type {key} ({self.app.output.location})")

    def _after_settings(self) -> None:
        self.column.set_io_type(self.app.output.io_type)
        self.io.show_io_type()
        self._apply_diag()
        self._apply_remote()
        self._show_mode()

    def _apply_remote(self) -> str | None:
        """Start, restart or stop the TCP control port to match Settings > Remote Control.
        Returns an error text when the port cannot be opened."""
        r = self.app.remote
        want = (r.bind, r.port, r.allow) if r.enabled else None
        cur = getattr(self, "control", None)
        if cur is not None and want == getattr(self, "_control_at", None):
            return None
        if cur is not None:
            cur.stop(); self.control = None; self._control_at = None
        if want is None:
            return None
        from ..engine.control import ControlServer
        from .control_host import GuiHost
        if getattr(self, "_control_host", None) is None:
            self._control_host = GuiHost(self)
        try:
            srv = ControlServer(self._control_host, r.port, r.bind, allow=r.allow,
                                log=lambda m: (self.diag.log("control: " + m), _echo("control: " + m)))
            srv.start()
        except ValueError as e:                     # a host filter entry that is no address / network
            msg = f"remote control host filter: {e}"
            self.statusBar().showMessage(msg)
            return msg
        except OSError as e:
            msg = f"remote control port {r.bind}:{r.port}: {e}"
            self.statusBar().showMessage(msg)
            return msg
        self.control, self._control_at = srv, want
        return None

    # -- modem power -----------------------------------------------------------

    def _toggle_power(self) -> None:
        if self.modem_on:
            self._power_off()
        else:
            self._power_on()

    def _power_on(self) -> None:
        if not self.session.is_open:
            self.statusBar().showMessage("Open audio first.")
            return
        if self._link_cal_stop is not None:
            self.statusBar().showMessage("Link calibration is running: stop it first.")
            return
        want, dev_iq = self.app.general.phy, bool(self.session.spec.iq)
        if (want == "complex") != dev_iq:                 # the Modem setting picks the PHY, never the device
            msg = (f"Modem is {'IQ Complex' if want == 'complex' else 'Simple'} but the open device is "
                   f"{'I/Q' if dev_iq else 'a real audio channel'}: pick the matching Modem or device (general.phy)")
            self.diag.log(f"power on refused: {msg}")
            self.statusBar().showMessage(msg)
            return
        self.modem_on = True
        self.io.set_powered(True)
        self._show_mode()
        self.diag.log("modem powered on")
        self._restart_link()
        self.diag.snapshot(self.app.dump())
        if self.app.general.modem == "ofdm_broadcast":       # the mode is the UDP streaming carrier, no mesh
            self._start_udp()                                # its status line says how the port came up
            return
        if self.app.cssbcast.autostart and not (self.udp or self.serial or self.bcast) and self._phy().has_css:
            self._start_bcast()
        elif self.app.udp.autostart and not self.udp and not self.serial:
            self._start_udp()
        elif self.app.serial.autostart and not self.serial and not self.udp:
            self._start_serial()
        self.statusBar().showMessage("Modem on: linking with the peer.")

    def _power_off(self) -> None:
        self.modem_on = False
        if self.serial:
            self._stop_serial()
        if self.udp:
            self._stop_udp()
        if self.bcast:
            self._stop_bcast()
        if self.link:
            self.link.stop(); self.link = None
            self.feed.set_link(None)
        # drop whatever the stopped link left queued for the speaker: a long CSS burst (minutes at 0.3-0.5 s
        # symbols) otherwise keeps playing after "Modem off" and over the next run
        self.session.stop_tx()
        self.io.set_powered(False)
        self._show_mode()
        self.diag.log("modem powered off")
        self.statusBar().showMessage("Modem off.")

    # -- link calibration ------------------------------------------------------

    def _fpu_check(self) -> None:
        """The start-up FPU check: the log gets the verdict and each failed check, the I/O panel the warning."""
        res = fpucheck.last()
        self.diag.header["fpu"] = res.summary
        self.diag.log(f"fpu check: {res.summary}")
        for c in res.checks:
            if not c.ok:
                self.diag.log(f"fpu check: {c.name} FAILED: {c.detail}")
        if not res.ok:
            msg = ("fpu check: WARNING: this CPU or emulator computes wrong floating point results; the modem may "
                   "decode nothing or garbage")
            self.diag.log(msg); _echo(msg)
        self.io.set_fpu(res)

    def _toggle_link_cal(self) -> None:
        """Calibrate link: engine/linkcal.py at the current OFDM settings and defaults, as CALIBRATE LINK with no
        arguments; pressed again it stops after the current step."""
        if self._link_cal_stop is not None:
            self._link_cal_stop.set()
            self.statusBar().showMessage("Stopping link calibration...")
            return
        if not self.session.is_open or self.modem_on:
            self.statusBar().showMessage("Link calibration needs the audio open and the modem off.")
            return
        from ..engine import linkcal
        g = self.app.general
        base = dataclasses.replace(self.app.ofdm, node_id=g.node_id, peer_id=g.peer_id, fs=self.session.spec.rate)
        stop = self._link_cal_stop = threading.Event()
        self.io.set_calibrating(True)
        n = linkcal.ROUNDS
        self.diag.log(f"link calibration: {n} rounds {linkcal.GAP_S:g} s apart at n_fft {base.n_fft}, role "
                      f"{linkcal.default_role(base.node_id, base.peer_id)}; press Calibrate link on the peer too")
        self.statusBar().showMessage(f"Calibrating the link: {n} rounds with the peer, a few minutes.")

        def work():
            try:
                res = linkcal.run_pair(self.session, base, log=self.diag.log, stop=stop)
                self._link_cal_done.emit(linkcal.summary_rows(res) if res else "stopped before the first round")
            except Exception as ex:                       # a failed run is reported, never left with the button stuck
                self._link_cal_done.emit(f"{type(ex).__name__}: {ex}")
        threading.Thread(target=work, name="modemgui-linkcal", daemon=True).start()

    def _on_link_cal_done(self, out) -> None:
        stopped = self._link_cal_stop is not None and self._link_cal_stop.is_set()
        self._link_cal_stop = None
        self.io.set_calibrating(False)
        if isinstance(out, str):
            self.diag.log(f"link calibration: {out}")
            self.statusBar().showMessage(f"Link calibration: {out}")
            return
        rows = dict(out)
        for k, v in out:
            self.diag.log(f"{k}={v}")
        verdicts = [v for k, v in out if k.endswith(".verdict")]
        head = (("PASS" if rows.get("lcal.ok") == "yes" else "FAIL") + (", stopped early" if stopped else "")
                + f"\nrecommend: {rows.get('lcal.recommend', '?')}")
        text = "\n\n".join([head] + verdicts + [f"clock offset, ppm: {rows.get('lcal.clock_ppm', '?')}",
                                                 f"device rates, Hz: {rows.get('lcal.native_hz', '?')}"])
        self.statusBar().showMessage(f"Link calibration: {head.splitlines()[0]}")
        box = QMessageBox(QMessageBox.Information if rows.get("lcal.ok") == "yes" else QMessageBox.Warning,
                          "Link calibration", text, QMessageBox.Ok, self)
        box.setObjectName("link_cal_result")
        box.setDetailedText("\n".join(f"{k}={v}" for k, v in out))
        box.open()

    def _send_id_now(self) -> None:
        if not self.session.is_open:
            self.statusBar().showMessage("Open audio first.")
            return
        try:
            air = self.session.ident.send_now("manual")
            self.statusBar().showMessage(f"ID sent, {air:.1f} s on air.")
        except Exception as e:
            self.statusBar().showMessage(f"ID not sent: {e} (Settings > Ident Settings)")

    def _open_settings_file(self) -> None:
        if self.modem_on:
            self.statusBar().showMessage("Stop the modem to load settings.")
            return
        path, _ = QFileDialog.getOpenFileName(self, "Open settings", str(Path.home()), "Settings (*.json)")
        if not path:
            return
        try:
            self.app.load_dict(json.loads(Path(path).read_text()))
        except (OSError, ValueError) as e:
            self.statusBar().showMessage(f"Could not open settings: {e}")
            return
        self.app.save()
        self._after_settings()
        self.statusBar().showMessage(f"Settings loaded from {path}")

    def _save_settings_file(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "Save settings", str(Path.home() / "modemgui-settings.json"),
                                              "Settings (*.json)")
        if path:
            Path(path).write_text(json.dumps(self.app.dump(), indent=2))
            self.statusBar().showMessage(f"Settings saved to {path}")

    def _apply_view_settings(self) -> None:
        self.feed.detailed = self.app.diag.detail == "detailed"
        self.session.tx_channels = self.app.output.tx_channels      # used when audio is next opened
        try:                                                         # RF / TX rules page, used at the next open
            for k, v in rfhint.session_values(self.app.rf).items():
                setattr(self.session, k, v)
        except AudioError as e:                                      # a bad rf_params.json: say so, keep the old values
            self.statusBar().showMessage(f"RF settings not applied: {e}")
        # One rate for the device and both modems: Output Device > Audio on sound cards; the GNU Radio medium and
        # rtl_fm deliver 48000.  The CSS / OFDM pages no longer show their copies of it, nor of the channel.
        o = self.app.output
        rate = int(o.sample_rate) if o.io_type == "audio" else 48000
        self.session.rate = rate
        self.spectro.col_dt = self.session._stft_args[1] / rate
        self.app.css = dataclasses.replace(self.app.css, fs=rate)
        g = self.app.general
        self.app.ofdm = dataclasses.replace(self.app.ofdm, fs=rate, channel=g.channel, mode=g.link_type,
                                            role=g.role, sender=g.sender, keyup_lead_s=g.keyup_lead_s)
        # numeric mode: only the 0-15 node ids identify stations, nothing is announced
        self.session.ident.cfg = dataclasses.replace(
            self.app.ham, enabled=self.app.ham.enabled and self.app.ham.ident_mode == "ham")

    def _apply_diag(self) -> None:
        self.diag.cfg = self.app.diag
        self._apply_view_settings()
        if self.app.diag.debug_log:
            self.diag.start_log()
        else:
            self.diag.stop_log()
        if self.session.is_open:
            self.diag.attach(self.session)

    def _open_capture_dir(self) -> None:
        d = Path(self.app.diag.out_dir).expanduser()
        d.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(d)))

    def _save_bundle(self) -> None:
        name = time.strftime("modemgui-diag-%Y%m%d_%H%M%S.zip")
        path, _ = QFileDialog.getSaveFileName(self, "Save diagnostic bundle",
                                              str(Path(self.app.diag.out_dir).expanduser() / name),
                                              "Zip (*.zip)")
        if not path:
            return
        out = self.diag.bundle(path, extra=self._bundle_extra())
        self.statusBar().showMessage(f"Diagnostic bundle saved: {out}")

    def _bundle_extra(self) -> dict:
        try:
            inv = json.dumps(native.inventory(), indent=2, default=str)
        except Exception as e:
            inv = f"unavailable: {e}"
        return {"settings.json": json.dumps(self.app.dump(), indent=2, default=str),
                "c_libraries.json": inv}

    # -- virtual serial port ---------------------------------------------------

    def _toggle_serial(self) -> None:
        if self.serial:
            self._stop_serial()
            self._restart_link()
        else:
            self._start_serial()

    def _start_serial(self) -> None:
        if not self.modem_on:
            self.serial_action.setChecked(False)
            self.statusBar().showMessage("Start the modem first.")
            return
        if not self.session.is_open:
            self.serial_action.setChecked(False)
            self.statusBar().showMessage("Open audio first.")
            return
        from ..engine.serialbridge import SerialBridge
        sc = self.app.serial
        if self.link:                                  # the bridge starts and stops its own mesh node
            self.link.stop(); self.link = None
            self.feed.set_link(None)
        if self._p2p_ofdm():                           # p2p ofdm_only: the bridge runs the plain OfdmLink itself
            g = self.app.general
            try:
                br = SerialBridge(self.session, dataclasses.replace(self.app.ofdm, node_id=g.node_id, peer_id=g.peer_id),
                                  str(Path(sc.link_path).expanduser()), sc.buffer, sc.mode, sc.idle_s,
                                  log=lambda m: self.app.diag.log_serial and (self.diag.log("serial: " + m), _echo("serial: " + m)),
                                  ack=sc.ack, retries=sc.retries)
                # the link's own lines always reach the debug log as the window's p2p link logs them (the bridge's
                # log is gated by diag.log_serial), and so does each delivery
                plog = lambda m: (self.diag.log("p2p: " + m), _echo("p2p: " + m))
                br.link.log = lambda m, p=g.peer_id: plog(f"ofdm[{p}] {m}")
                to_host = br.link.on_data              # the bridge's receive queue; the Log hears it too
                br.link.on_data = lambda d, p=g.peer_id: (plog(f"ofdm rx {len(d)}B from {p}"), self._mesh_rx(p, d),
                                                          to_host(d))
                br.start()
            except Exception as e:
                self.diag.log(f"serial port failed: {type(e).__name__}: {e}")
                self.serial_action.setChecked(False)
                self.statusBar().showMessage(f"Serial port: {e}")
                self._restart_link()
                return
            self.feed.set_link(br.link)
            self.serial = br
            self.serial_action.setChecked(True)
            self.statusBar().showMessage(f"Serial port open: {br.link_path} (RTS/CTS on {br.ctl_path})")
            return
        try:
            mesh = self._make_mesh()                   # whichever PHY the session carries (audio: CSS / OFDM, I/Q: complex)
            br = SerialBridge(self.session, mesh, str(Path(sc.link_path).expanduser()), sc.buffer,
                              sc.mode, sc.idle_s, log=lambda m: self.app.diag.log_serial and (self.diag.log("serial: " + m), _echo("serial: " + m)),
                              ack=sc.ack, retries=sc.retries, dst=lambda: self._mesh_dst(mesh),
                              page_addr=sc.page_addr if g_hub(self.app.general) else "off")
            to_host = mesh.on_data                     # the bridge's receive queue; the Log hears it too
            mesh.on_data = lambda src, d: (self._mesh_rx(src, d), to_host(src, d))
            if sc.rx_host and not g_hub(self.app.general):
                br.rx_filter = lambda src, h=sc.rx_host: src == h
            br.start()
            self.link = mesh
            self._listen_rx_host(mesh)
        except Exception as e:
            self.diag.log(f"serial port failed: {type(e).__name__}: {e}")
            self.serial_action.setChecked(False)
            self.statusBar().showMessage(f"Serial port: {e}")
            self._restart_link()
            return
        self.serial = br
        self.serial_action.setChecked(True)
        self.statusBar().showMessage(f"Serial port open: {br.link_path} (RTS/CTS on {br.ctl_path})")

    def _stop_serial(self) -> None:
        br, self.serial = self.serial, None
        self.serial_action.setChecked(False)
        if br:
            br.stop()
            self.link = None
            self.statusBar().showMessage(f"Serial port closed (tx {br.tx_count} B, rx {br.rx_count} B).")

    # -- UDP data port (the data-stream alternative to the serial port) -------

    def _start_udp(self) -> None:
        if not self.modem_on:
            self.statusBar().showMessage("Start the modem first.")
            return
        from ..engine.udpbridge import UdpBridge
        carrier = self._phy().broadcast_carrier        # else the datagrams ride the running node's link
        if not carrier and self.link is None:
            self.statusBar().showMessage("UDP port: the link is not running (see the log).")
            return
        if self.link and carrier:
            self.link.stop(); self.link = None
            self.feed.set_link(None)
        try:
            br = UdpBridge(self.session, self.app.ofdm, self.app.udp,
                           log=lambda m: (self.diag.log("udp: " + m), _echo("udp: " + m)),
                           node=None if carrier else self.link, peer=self.app.general.peer_id)
            what = br.start()
        except Exception as e:
            self.diag.log(f"udp port failed: {type(e).__name__}: {e}")
            self.statusBar().showMessage(f"UDP port: {e}")
            self._restart_link()
            return
        self.udp = br
        self.statusBar().showMessage(f"UDP port open: {what}")
        u = self.app.udp
        self.column.set_mode(f"{'OFDM broadcast' if carrier else 'Link'}, node {self.app.general.node_id}, "
                             + ("sender (UDP in)" if u.role == "send" else f"listener of node {u.sender_id} (UDP out)"))

    def _stop_udp(self) -> None:
        br, self.udp = self.udp, None
        if br:
            self._show_mode()
            br.stop()
            self.statusBar().showMessage(f"UDP port closed (tx {br.tx_count} B, rx {br.rx_count} B).")

    # -- CSS broadcast port (one-way text + time code on a pty) -----------------

    def _start_bcast(self) -> None:
        if not self.modem_on:
            self.statusBar().showMessage("Start the modem first.")
            return
        from ..engine.css_bcast import CssBcastPort
        if not self._phy().has_css:
            self.statusBar().showMessage("CSS broadcast needs the CSS modem: not available on this interface (I/Q).")
            return
        if self.link:
            self.link.stop(); self.link = None
            self.feed.set_link(None)
        try:
            br = CssBcastPort(self.session, self.app.css, self.app.cssbcast,
                              log=lambda m: (self.diag.log("bcast: " + m), _echo("bcast: " + m)))
            what = br.start()
        except Exception as e:
            self.diag.log(f"bcast port failed: {type(e).__name__}: {e}")
            self.statusBar().showMessage(f"CSS broadcast port: {e}")
            self._restart_link()
            return
        self.bcast = br
        self.statusBar().showMessage(f"CSS broadcast port open: {what} ({br.link_path}, TIME on {br.ctl_path})")
        b = self.app.cssbcast
        self.column.set_mode(f"CSS broadcast, node {self.app.css.node_id}, "
                             + ("sender (tty in)" if b.role == "send" else f"listener of node {b.sender_id} (tty out)"))

    def _stop_bcast(self) -> None:
        br, self.bcast = self.bcast, None
        if br:
            self._show_mode()
            br.stop()
            self.statusBar().showMessage(f"CSS broadcast port closed (tx {br.tx_count} B, rx {br.rx_count} B).")

    # -- links -------------------------------------------------------------

    def _p2p_ofdm(self) -> bool:
        """general.topology p2p with general.modem ofdm_only on audio: one plain OfdmLink to the peer
        (engine/p2p_link.py), mode = general.link_type.  The modem setting picks the PHY, the topology picks mesh
        or not; a pair needs no mesh.  css / css_promote_ofdm keep the mesh node (their CSS control plane lives
        there), and so does the complex I/Q PHY (its own links, iq_phy.py)."""
        g = self.app.general
        return g.topology == "p2p" and g.modem == "ofdm_only" and self._phy().name == "audio"

    def _make_p2p(self) -> P2pLink:
        g = self.app.general
        lk = P2pLink(self.session, self.app.ofdm, g.node_id, g.peer_id,
                     log=lambda m: (self.diag.log("p2p: " + m), _echo("p2p: " + m)))
        lk.on_data = self._mesh_rx
        return lk

    def _make_mesh(self) -> MeshNode:
        from ..engine.appconfig import mesh_config
        mc = mesh_config(self.app.general)
        mesh = MeshNode(self.session, mc, self.app.css,
                        self.app.ofdm, log=lambda m: (self.diag.log("mesh: " + m), _echo("mesh: " + m)), own_events=False)
        mesh.on_data = self._mesh_rx
        mesh.ring_dst_fn = lambda m=mesh: self._mesh_dst(m)
        mesh.rx_peer = self.app.serial.rx_host
        return mesh

    def _mesh_dst(self, mesh: MeshNode) -> int | None:
        """p2p: the configured peer.  Mesh: a pinned peer if set, else the strongest neighbour heard."""
        from ..engine.appconfig import mesh_dst
        return mesh_dst(self.app.general, mesh)

    def _mesh_rx(self, src: int, data: bytes) -> None:
        self.session._emit(OfdmData(len(data), data.decode("utf-8", "replace"), bytes(data)))

    def _mesh_event(self, ev) -> None:
        if self.bcast is not None:
            self.bcast.handle(ev)
        if self.link is not None:
            self.link.handle(ev)

    def _iq_cfg(self):
        """IqConfig the I/O panel opens an I/Q device with (device rate = complex rate; node ids from Settings)."""
        from ..engine.modemcfg import iq_device_cfg
        g = self.app.general
        return iq_device_cfg(int(self.app.output.sample_rate), g.node_id, g.peer_id)

    def _phy(self):
        """What sits under the modem for the open interface (audio or I/Q): ask it, never test the interface."""
        from ..engine.phy import phy_for
        return phy_for(self.session)

    def _restart_link(self) -> None:
        self.session.ignore_busy = bool(self.app.general.ignore_busy)   # read by every pre-TX silence check
        self.session.keyup_tone = bool(self.app.general.keyup_tone)     # read by ofdm_link.keyup() on every burst
        self.session.keyup_lead_s = float(self.app.general.keyup_lead_s)
        self._apply_sense()
        if not self._phy().broadcast_carrier and self.link and (self.serial or self.udp):
            return                                           # a bridge is using the running node
        if self.link:
            self.link.stop(); self.link = None
            self.feed.set_link(None)
            self.session.stop_tx()          # the old link's queued burst must not play under the new one
        if not self.modem_on or not self.session.is_open or self.serial or self.udp or self.bcast:
            return
        if self.app.general.modem == "ofdm_broadcast" and self._phy().broadcast_carrier:   # no mesh: _power_on opens the UDP port
            return
        if self.app.general.topology in ("broadcast", "ranging", "calibrate"):
            # no data link: the CSS broadcast port, or the RANGE / CALIBRATE LINK tools run the air
            self.diag.log(f"topology {self.app.general.topology}: no data link started")
            return
        try:
            link = self._make_p2p() if self._p2p_ofdm() else self._make_mesh()
            link.start()
        except Exception as e:
            self.diag.log(f"mesh failed to start: {type(e).__name__}: {e}")
            self.statusBar().showMessage(f"Mesh link: {e}")
            return
        self.link = link
        self.feed.set_link(link)
        self.diag.log(f"{'p2p link' if isinstance(link, P2pLink) else 'mesh node'} {link.me} started "
                      f"({self.app.general.modem})")
        self._listen_rx_host(link)
        self._schedule_blockout(link)

    def _apply_sense(self) -> None:
        """general.carrier_detect -> the session: every capture made from here on finds bursts, and judges the
        channel busy, by recognising the modem's own signals (engine/cca.py) instead of by level."""
        from ..engine.appconfig import SECTIONS, apply_session
        g = self.app.general
        apply_session(self.session, {n: getattr(self.app, n) for n in SECTIONS}, log=self.diag.log)
        if g.carrier_detect == "signal":
            self.diag.log(f"carrier detect: signal {self.session.sense_spec}")

    def _listen_rx_host(self, mesh: MeshNode) -> None:
        """ofdm_only, outside a blockout window: there is no broadcast to trigger a responder link
        the way _on_blockout_req does, and no CSS REQ either (that is the whole point of
        ofdm_only) -- so for the one peer this node's own ring position (serial.rx_host) already
        says it expects to hear from, listen from the start instead of waiting for a signal that
        is never coming.  Every path that (re)creates the mesh node must call this: the serial
        bridge builds a fresh node, and without it that node is an initiator with no responder
        anywhere on the ring, so no handshake can ever complete."""
        if isinstance(mesh, P2pLink):                 # trained from power-on by itself: initiator or responder
            return
        if mesh.mesh.phy_mode == "ofdm_only" and self.app.serial.rx_host and mesh.hub is None:
            mesh._ensure_rx_link(self.app.serial.rx_host)

    def _schedule_blockout(self, mesh: MeshNode) -> None:
        """settings-driven blockout trial (general.blockout_role), same idea as the ham ident
        timer: the running GUI performs the real protocol action on its own, no manual click
        needed, so an unattended distributed run exercises it exactly as a user would -- see
        MeshNode.send_blockout / mesh_mac.Blockout."""
        g = self.app.general
        if g.topology != "mesh" or g.blockout_role == "off":
            return
        payload = g.blockout_payload.encode()
        if g.blockout_role == "announce":
            def fire() -> None:
                if self.link is mesh:          # the link may have been torn down/restarted by then
                    # announce_end=False: the peer may reply ('reply' role, the two-way case).
                    # Ending the window right after our own leg both cut that reply off and
                    # put our END on the air on top of the peer's first reply probe, so
                    # bystanders never decoded it.  The replier ends the window after its leg.
                    # If no reply comes, MeshNode._await_reply ends it for us.
                    threading.Thread(target=mesh.send_blockout, args=(g.blockout_peer, payload),
                                     kwargs={"duration_s": g.blockout_duration_s,
                                             "announce_end": False}, daemon=True).start()
            if g.blockout_go_file:
                # A distributed test group already knows (via its own barrier) when every member
                # is actually up and listening -- wait for ITS signal, not a guessed elapsed time
                # since this node's own mesh link started (see mesh_group_template.py's
                # "modems_up" barrier + the go-file step that follows it).
                def wait_for_go() -> None:
                    deadline = time.monotonic() + 300.0
                    while self.link is mesh and not os.path.exists(g.blockout_go_file):
                        if time.monotonic() > deadline:
                            self.diag.log(f"mesh: blockout go-file {g.blockout_go_file} never "
                                          "appeared -- giving up")
                            return
                        time.sleep(0.2)
                    if self.link is mesh:
                        fire()
                threading.Thread(target=wait_for_go, daemon=True).start()
            else:
                QTimer.singleShot(max(0, int(g.blockout_at_s * 1000)), fire)
        elif g.blockout_role == "reply":
            def wait_and_reply() -> None:
                deadline = time.monotonic() + g.blockout_duration_s + g.blockout_at_s + 60.0
                while self.link is mesh and not mesh.blockout.participant:
                    if time.monotonic() > deadline:
                        self.diag.log("mesh: blockout reply gave up -- never saw the announce")
                        return
                    time.sleep(0.5)
                if self.link is mesh and mesh.blockout.participant:
                    if mesh.mesh.phy_mode == "ofdm_only":
                        # ofdm_only: no CSS REQ/ACK is going to gate our own send against the
                        # announcer's leg still being in flight (see mesh_node.py's _send_ofdm/
                        # _on_blockout_req) -- wait for the announcer's actual payload to land
                        # on our own listener (opened the moment we became a participant), not
                        # just its handshake ("link up" fires before the data frame does), before
                        # taking the channel for our own reply -- single radio, one transmission
                        # at a time.
                        # A payload longer than one frame (carrier-schedule OFDM: one note per frame) lands
                        # piece by piece, so wait for all of it: both legs send blockout_payload, so
                        # its length is what the announcer's leg delivers.
                        rx0 = mesh.rx_count
                        b0 = mesh.ofdm_rx_bytes.get(g.blockout_peer, 0)
                        while self.link is mesh and time.monotonic() < deadline:
                            if mesh.rx_count > rx0 and \
                                    mesh.ofdm_rx_bytes.get(g.blockout_peer, 0) - b0 >= len(payload):
                                break
                            time.sleep(0.5)
                    # drop the link we just received the announcer's leg on: single radio, one
                    # link at a time -- see MeshNode.release_link / _on_req.
                    mesh.release_link(g.blockout_peer)
                    mesh.send(g.blockout_peer, payload)
                    # Both legs are now done: resume the mesh for every bystander.
                    mesh.release_link(g.blockout_peer)
                    if mesh.mesh.phy_mode == "ofdm_only" and self.link is mesh:
                        mesh.end_blockout()
            threading.Thread(target=wait_and_reply, daemon=True).start()

    def _on_status(self, st) -> None:
        if st.state == "open":
            self.diag.log(f"audio open rx={self.io.describe(st.rx, SOURCE)} "
                          f"tx={self.io.describe(st.tx, SINK)} rate={self.session.spec.rate}")
            self.diag.log("settings: " + json.dumps(self.app.dump(), default=str))
            self.diag.attach(self.session)
        elif st.state == "closed":
            self._power_off()
            self.diag.log("audio closed")
            self.diag.detach()
        elif st.state == "error":
            self.diag.log(f"engine error: {st.message}")
        self.column.set_locked(st.state == "open")
        self.feed.set_open(st.state == "open")
        self.pianoroll.set_active(st.state == "open")

    def send_text(self, text: str) -> None:
        """Transmit one message on the open link (the --autosend demo hook; the GUI has no send box)."""
        if self.serial:
            self.statusBar().showMessage("The serial port owns the link.")
            return
        if not self.link:
            self.statusBar().showMessage("Open audio first.")
            return
        # the link's one outbox, shared with the control port's TEXT: a message sent before any neighbour is known
        # waits for one instead of being dropped, and the status line shows where it stands for a few seconds only
        from ..engine.outbox import outbox_for
        link = self.link
        box = outbox_for(link, lambda: self._mesh_dst(link), self.diag.log, alive=lambda: self.link is link,
                         on_sent=self.column.link_info.record_tx)
        self.statusBar().showMessage(box.submit(text.encode("utf-8")), 8000)

    # -- help --------------------------------------------------------------

    def _show_inventory(self) -> None:
        try:
            rows = [f"{'OK ' if v['ok'] else 'ERR'} {v['lib']}" for v in native.inventory()]
        except Exception as e:
            rows = [f"unavailable: {e}"]
        QMessageBox.information(self, "C libraries", "\n".join(rows))

    def _about(self) -> None:
        QMessageBox.about(self, f"About {APP_NAME}",
                          f"{APP_NAME}\nCopyright 2026 XP5.ORG\nMIT License\n\n"
                          f"Version {__version__}\n{self._backend_label().text()}")

    def _backend_label(self):
        from PySide6.QtWidgets import QLabel
        try:
            libs = native.inventory()
            ok = [v["lib"] for v in libs if v["ok"]]
            text = f"C libs: {len(ok)}/{len(libs)} loaded" + ("" if ok else " - Python fallback")
        except Exception as e:               # status bar must never block startup
            text = f"C libs: unavailable ({e})"
        return QLabel(text)

    def closeEvent(self, ev) -> None:
        if getattr(self, "control", None) is not None:
            self.control.stop(); self.control = None
        if self.serial:
            self._stop_serial()
        if self.link:
            self.link.stop()
        self.settings.setValue("window/geometry", self.saveGeometry())
        self.settings.setValue("window/state", self.saveState(STATE_VERSION))
        self.settings.setValue("ui/tab", self.current_pane())
        self.app.save()
        self.session.close()
        self.diag.close()
        super().closeEvent(ev)
