# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Input/output selection, open/close, loopback test and level meters."""
from __future__ import annotations

import threading

from PySide6.QtCore import QSettings, Qt, Signal
from PySide6.QtWidgets import (QComboBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout,
                               QLabel, QProgressBar, QPushButton, QVBoxLayout,
                               QWidget)

from ..audio import SINK, SOURCE
from ..engine import Levels, Session, Status
from ..engine import iotype

METER_FLOOR_DB = -80


class IoPanel(QWidget):
    message = Signal(str)
    power_clicked = Signal()
    calibrate_clicked = Signal()        # Calibrate link: start, or stop the one running
    _test_done = Signal(str)            # worker thread -> GUI thread

    def __init__(self, session: Session, settings: QSettings | None = None, parent=None):
        super().__init__(parent)
        self.session = session
        self.settings = settings or QSettings()
        self.rx = QComboBox(); self.tx = QComboBox()
        for c in (self.rx, self.tx):
            c.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
            c.setMinimumContentsLength(12)    # long device names elide; the drop-down shows them whole
        self.refresh_btn = QPushButton("Refresh")
        self.open_btn = QPushButton("Open audio")
        self.power_btn = QPushButton("Start modem")
        self.power_btn.setEnabled(False)
        self.power_btn.setToolTip("Power the modem on: it handshakes and trains with its peer right away. "
                                  "Stop it to change modem settings.")
        self.test_btn = QPushButton("Test loopback")
        self.cal_btn = QPushButton("Calibrate link")
        self.cal_btn.setEnabled(False)
        self.cal_btn.setToolTip("Run the modem's real OFDM handshake probe, table and DATA frames with the peer a few "
                                "times and PASS or FAIL the pair, with each side's clock offset and device rates.  "
                                "Modem off; press it on both hosts within a minute or so, with the same OFDM "
                                "settings.  Same as CALIBRATE LINK on the control port.")
        self.fpu_lbl = QLabel(); self.fpu_lbl.setWordWrap(True)    # the start-up FPU check failed: set_fpu
        self.fpu_lbl.setStyleSheet("color: #c62828; font-weight: bold")
        self.fpu_lbl.hide()
        self.unavail = QLabel(); self.unavail.setWordWrap(True)
        self.unavail.setStyleSheet("color: gray")
        self.route = QLabel(); self.route.setWordWrap(True)       # what a non-audio I/O type opens
        self.route.setStyleSheet("color: #1565c0")
        self.route.hide()
        # -> the OutputConfig in force (MainWindow sets it); None = plain audio devices only
        self.output_provider = None
        self.iq_cfg_provider = None         # -> the IqConfig a complex (sdiq:) pick runs at (MainWindow)

        self.peak = QProgressBar(); self.peak.setRange(METER_FLOOR_DB, 0)
        self.peak.setTextVisible(False)
        self.peak_lbl = QLabel("-- dBFS")
        self.clip_lbl = QLabel("clip 0")
        self.tx_lbl = QLabel("TX"); self.tx_lbl.setAlignment(Qt.AlignCenter)
        self._tx_style(False)

        dev = QFormLayout()
        dev.addRow("Input (RX)", self.rx)
        dev.addRow("Output (TX)", self.tx)
        row = QGridLayout()                 # 2 x 2: four buttons in one row made the column ~400 px wide
        for i, b in enumerate((self.open_btn, self.power_btn, self.refresh_btn, self.test_btn)):
            row.addWidget(b, i // 2, i % 2)
        row.addWidget(self.cal_btn, 2, 0, 1, 2)
        meters = QHBoxLayout()
        meters.addWidget(self.peak, 1); meters.addWidget(self.peak_lbl)
        meters.addWidget(self.clip_lbl); meters.addWidget(self.tx_lbl)
        box = QGroupBox("Audio I/O")
        lay = QVBoxLayout(box)
        lay.addLayout(dev); lay.addWidget(self.route); lay.addWidget(self.unavail); lay.addLayout(row); lay.addWidget(self.fpu_lbl)
        lay.addLayout(meters)
        outer = QVBoxLayout(self); outer.setContentsMargins(0, 0, 0, 0); outer.addWidget(box)

        self.rx.currentIndexChanged.connect(lambda _i: self.show_io_type())
        self.tx.currentIndexChanged.connect(lambda _i: self.show_io_type())
        self.refresh_btn.clicked.connect(self.refresh)
        self.open_btn.clicked.connect(self.toggle_open)
        self.test_btn.clicked.connect(self.run_test)
        self.power_btn.clicked.connect(self.power_clicked)
        self.cal_btn.clicked.connect(self.calibrate_clicked)
        self._test_done.connect(self._on_test_done)
        self.refresh()

    # -- devices ------------------------------------------------------------

    def refresh(self) -> None:
        """Repopulate from the registry.  Selection is restored by address, then by
        saved display name (an index like sd:3 moves when a USB device is replugged)."""
        saved = {"rx": self._saved("rx"), "tx": self._saved("tx")}
        for combo, kind, key in ((self.rx, SOURCE, "rx"), (self.tx, SINK, "tx")):
            want_addr = combo.currentData() or saved[key][0]
            want_name = saved[key][1]
            combo.blockSignals(True)
            combo.clear()
            combo.addItem("(none)", None)
            for d in self.session.devices(kind):
                label = f"{d.name}  [{d.address}]" + ("  (monitor)" if d.monitor else "")
                combo.addItem(label, d.address)
                combo.setItemData(combo.count() - 1, d.name, Qt.UserRole + 1)
            i = combo.findData(want_addr) if want_addr else -1
            if i < 0 and want_name:
                i = next((j for j in range(combo.count())
                          if combo.itemData(j, Qt.UserRole + 1) == want_name), -1)
            combo.setCurrentIndex(max(i, 0))
            combo.blockSignals(False)
        bad = [f"{n}: {why}" for n, (ok, why) in self.session.connector_status().items() if not ok]
        self.unavail.setText("Unavailable - " + "; ".join(bad) if bad else "")

    def select(self, rx: str | None, tx: str | None) -> None:
        """Show addresses opened from the command line; unknown ones get an entry."""
        for combo, addr in ((self.rx, rx), (self.tx, tx)):
            if not addr:
                continue
            i = combo.findData(addr)
            if i < 0:
                combo.addItem(f"{addr}  [{addr}]", addr)
                i = combo.count() - 1
            combo.setCurrentIndex(i)

    def describe(self, addr: str | None, kind: str) -> str:
        """``sd:2 [Device name]`` for the log; the bare address when the device is gone."""
        if not addr:
            return "none"
        for d in self.session.devices(kind):
            if d.address == addr:
                return f"{addr} [{d.name}]"
        return addr

    def _saved(self, key: str) -> tuple[str | None, str | None]:
        return (self.settings.value(f"io/{key}_addr"), self.settings.value(f"io/{key}_name"))

    def _save(self) -> None:
        for key, combo in (("rx", self.rx), ("tx", self.tx)):
            self.settings.setValue(f"io/{key}_addr", combo.currentData() or "")
            self.settings.setValue(f"io/{key}_name",
                                   combo.itemData(combo.currentIndex(), Qt.UserRole + 1) or "")

    # -- open / test --------------------------------------------------------

    def _output(self):
        return self.output_provider() if self.output_provider is not None else None

    def addresses(self, start_medium: bool = True) -> tuple[str | None, str | None]:
        """(rx, tx) the Open button opens: the picks for Audio, else engine/iotype.resolve."""
        out = self._output()
        rx, tx = self.rx.currentData(), self.tx.currentData()
        if out is None or out.io_type == "audio":
            return rx, tx
        return iotype.resolve(out, rx, tx, self.session.spec.rate, start_medium=start_medium)

    def show_io_type(self) -> None:
        """Grey out the pickers the I/O type does not use and say what it opens instead."""
        out = self._output()
        kind = out.io_type if out is not None else "audio"
        is_open = self.session.is_open
        self.rx.setEnabled(not is_open and kind == "audio")
        self.tx.setEnabled(not is_open and kind != "gnuradio")
        if kind == "audio":
            path = self.signal_path()
            self.route.setText(path)
            self.route.setStyleSheet("color: #c62828" if path.startswith("MIXED") else "color: #1565c0")
            self.route.setVisible(bool(path))
            return
        ok, why = iotype.availability(kind, out.location)
        self.route.setText(iotype.describe(out) + ("" if ok else f" -- unavailable: {why}"))
        self.route.setStyleSheet("color: #1565c0" if ok else "color: #c62828")
        self.route.show()

    def signal_path(self) -> str:
        """Which modem path the picked devices feed: "Simple path -- real audio (sd:...)" for a
        sound card / Pulse / file, "Complex path -- I/Q, L=I R=Q" for an ``sdiq:`` stereo card
        (L=Q R=I when swapped).  Empty with nothing picked."""
        from ..audio.sdiq_backend import MAPS, split_map
        picks = [a for a in (self.rx.currentData(), self.tx.currentData()) if a]
        if not picks:
            return ""
        iq = [a.partition(":")[0] in ("sdiq", "iq") for a in picks]
        if any(iq) and not all(iq):
            return "MIXED: an I/Q device and an audio device are picked -- the session needs both the same kind"
        if not any(iq):
            return "Simple path: real audio (one channel) -> CSS / OFDM modem"
        maps = {MAPS[split_map(a.partition(":")[2])[1]] for a in picks if a.startswith("sdiq:")}
        return "Complex path: I/Q baseband -> complex OFDM modem" + (f" ({', '.join(sorted(maps))})" if maps else "")

    def is_complex(self) -> bool:
        out = self._output()
        picks = [a for a in (self.rx.currentData(), self.tx.currentData()) if a]
        return (out is None or out.io_type == "audio") and bool(picks) and all(a.startswith(("sdiq:", "iq:")) for a in picks)

    def toggle_open(self) -> None:
        if self.session.is_open:
            self.session.close()
            return
        self._save()
        if self.signal_path().startswith("MIXED"):
            self.message.emit("open failed: " + self.signal_path())
            return
        try:
            self.session.use_iq(self.iq_cfg_provider() if self.is_complex() and self.iq_cfg_provider else None)
            rx, tx = self.addresses()
        except Exception as e:           # nothing opened yet: say why the I/O type cannot
            self.message.emit(f"open failed: {e}")
            return
        try:
            self.session.open(rx, tx)
        except Exception as e:           # engine already emitted Status(error)
            self.message.emit(f"open failed: {e}")

    def run_test(self) -> None:
        rx, tx = self.rx.currentData(), self.tx.currentData()
        if not rx or not tx:
            self.message.emit("Pick both an input and an output to test.")
            return
        if self.session.is_open:
            self.session.close()
        self.test_btn.setEnabled(False)
        self.message.emit("Testing loopback...")

        def work():
            try:
                self._test_done.emit(self.session.loopback_test(tx, rx).summary())
            except Exception as e:
                self._test_done.emit(f"FAIL: {e}")
        threading.Thread(target=work, daemon=True, name="loopback-test").start()

    def _on_test_done(self, text: str) -> None:
        self.test_btn.setEnabled(True)
        self.message.emit(text)

    # -- engine events ------------------------------------------------------

    def set_fpu(self, res) -> None:
        """Show the FPU warning under the modem buttons when the start-up check failed; engine/fpucheck.py."""
        if res.ok:
            self.fpu_lbl.hide()
            return
        self.fpu_lbl.setText(f"FPU {res.summary}.  Faulty FPU: the modem may decode nothing or garbage.")
        self.fpu_lbl.setToolTip("\n".join(f"{c.name}: {'ok' if c.ok else 'FAILED'}  {c.detail}" for c in res.checks))
        self.fpu_lbl.show()

    def on_status(self, st: Status) -> None:
        self.open_btn.setText("Close audio" if st.state == "open" else "Open audio")
        self.power_btn.setEnabled(st.state == "open")
        self.cal_btn.setEnabled(st.state == "open" and self.power_btn.text() == "Start modem")
        if st.state != "open":
            self.set_powered(False)
        for w in (self.rx, self.tx, self.refresh_btn, self.test_btn):
            w.setEnabled(st.state != "open")
        if st.state != "open":
            self.show_io_type()
        if st.state != "open":
            self.peak.setValue(METER_FLOOR_DB); self.peak_lbl.setText("-- dBFS")
            self._tx_style(False)
        if st.state == "error":
            self.message.emit(f"audio error: {st.message}")

    def set_powered(self, on: bool) -> None:
        self.power_btn.setText("Stop modem" if on else "Start modem")
        self.open_btn.setEnabled(not on)             # audio stays open while the modem runs
        self.cal_btn.setEnabled(not on and self.session.is_open)     # link calibration runs its own links

    def set_calibrating(self, on: bool) -> None:
        """While a link calibration runs its button stops it, and the modem and the audio stay as they are."""
        self.cal_btn.setText("Stop calibration" if on else "Calibrate link")
        self.cal_btn.setEnabled(on or self.session.is_open)
        self.power_btn.setEnabled(not on and self.session.is_open)
        self.open_btn.setEnabled(not on)

    def on_levels(self, lv: Levels) -> None:
        self.peak.setValue(int(max(METER_FLOOR_DB, lv.peak_db)))
        self.peak_lbl.setText(f"{lv.peak_db:6.1f} dBFS")
        self.clip_lbl.setText(f"clip {lv.clipped}")
        self.clip_lbl.setStyleSheet("color: red" if lv.clipped else "")
        self._tx_style(lv.tx_active)

    def _tx_style(self, on: bool) -> None:
        self.tx_lbl.setStyleSheet(
            "background:#c33;color:white;padding:2px 6px;border-radius:3px" if on
            else "background:#444;color:#888;padding:2px 6px;border-radius:3px")
