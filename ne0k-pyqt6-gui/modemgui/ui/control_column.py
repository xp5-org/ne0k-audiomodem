# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Left column of the front page (css_modem_UI.xls): I/O type and modem, I/O settings, link
info and serial uart info, always visible beside the dockable displays."""
from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QComboBox, QFormLayout, QGroupBox, QLabel, QScrollArea, QVBoxLayout, QWidget

from .io_panel import IoPanel
from .linkinfo_panel import LinkInfoPanel
from .uart_panel import UartPanel

# (key, label, built): audio / gnuradio / libsdr have connectors (engine/iotype.py); the last two
# are still placeholders.  Location (local / remote) and the SDR / medium details are under
# Settings > Output Device.
IO_TYPES = (("audio", "Audio", True), ("gnuradio", "GNURadio", True), ("libsdr", "libsdr", True),
            ("local", "Local", False), ("network", "Network", False))


class ControlColumn(QScrollArea):
    io_type_changed = Signal(str)

    def __init__(self, io: IoPanel, parent=None) -> None:
        super().__init__(parent)
        self.io = io
        self.link_info = LinkInfoPanel()
        self.uart = UartPanel()
        self.io_type = QComboBox()
        self.io_type.setToolTip("Location (local / remote), RTL-SDR frequency and GNU Radio medium: "
                                "Settings > Output Device.")
        for key, label, ok in IO_TYPES:
            self.io_type.addItem(label if ok else f"{label} (not available yet)", key)
            if not ok:
                item = self.io_type.model().item(self.io_type.count() - 1)
                item.setEnabled(False)
        self.io_type.currentIndexChanged.connect(
            lambda _i: self.io_type_changed.emit(self.io_type.currentData()))
        self.mode = QLabel(); self.mode.setWordWrap(True)
        self.mode.setToolTip("Set under Settings > Modem.")
        form = QFormLayout()
        form.addRow("I/O Type", self.io_type)
        form.addRow("Mode", self.mode)
        top = QGroupBox("I/O Type")
        top.setLayout(form)
        inner = QWidget(); lay = QVBoxLayout(inner)
        for w in (top, io, self.link_info, self.uart):
            lay.addWidget(w)
        lay.addStretch(1)
        self.setWidget(inner); self.setWidgetResizable(True)

    def set_mode(self, text: str) -> None:
        self.mode.setText(text)

    def set_io_type(self, key: str) -> None:
        """Show ``key`` without emitting io_type_changed (settings already hold it)."""
        i = self.io_type.findData(key)
        if i >= 0 and i != self.io_type.currentIndex():
            self.io_type.blockSignals(True)
            self.io_type.setCurrentIndex(i)
            self.io_type.blockSignals(False)

    def set_locked(self, locked: bool) -> None:
        """The I/O type can't change while audio is open."""
        self.io_type.setEnabled(not locked)
