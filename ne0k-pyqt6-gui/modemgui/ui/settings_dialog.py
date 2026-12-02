# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Settings dialog, generated from the config dataclasses' own field descriptions
(``modemcfg.describe``): one page per menu entry of css_modem_UI.xls, one group box per ``group``."""
from __future__ import annotations

import dataclasses
import socket

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
                               QFileDialog, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QPushButton, QScrollArea, QSpinBox, QTabWidget, QVBoxLayout, QWidget)

from ..engine.modemcfg import OFDM_PRESETS, PRESETS, CssConfig, describe
from ..engine.uipages import HIDDEN, PAGE_ALIASES, SECTION_CAPTIONS, TABS, tab_fields, widget_range
from .appsettings import SECTIONS, AppSettings

SECTION_OF = {c: k for k, c in SECTIONS.items()}      # config class -> its inspector / help prefix

# Text fields that name a file or folder get a Browse... button: (folder?, dialog title, file filter).
BROWSE = {"out_dir": (True, "Capture folder", ""),
          "schedule_tx": (False, "Carrier score for frames we send", "Carrier score (*.json)"),
          "schedule_rx": (False, "Carrier score for frames we receive", "Carrier score (*.json)"),
          "bat_file": (False, "Saved BAT", "BAT (*.json)"),
          "codebook": (False, "Vocoder codebook", "Codebook (*.bin)")}
SPEECH_CONNECTORS = ("sd", "pulse")         # sound cards: the only devices the voice page offers
KEEP_ON_PRESET = ("node_id", "peer_id", "role", "mode", "sender", "hear_own", "backend", "fs")


def _make(d: dict, devices=None):
    """Widget for one described field.  devices maps "in" and "out" to the label, address pairs a device field offers."""
    kind, val = d["kind"], d["default"]
    if d.get("device"):
        w = QComboBox(); w.setEditable(True); w.addItem("(system default)", "")
        for label, addr in (devices or {}).get(d["device"], ()):
            w.addItem(label, addr)
        return w
    if d.get("choices"):
        w = QComboBox()
        for c in d["choices"]:
            w.addItem(str(c), c)
        return w
    if kind is bool:
        return QCheckBox()
    if kind is int:
        lo, hi = widget_range(d)
        w = QSpinBox(); w.setRange(int(lo), int(hi))
        return w
    if kind is float:
        w = QDoubleSpinBox(); w.setDecimals(3)
        w.setRange(*widget_range(d))
        w.setSingleStep(d.get("step") or 0.1)
        return w
    return QLineEdit()


def _set(w, v) -> None:
    if isinstance(w, QComboBox):
        i = w.findData(v)
        if i < 0:
            i = w.findText(str(v))
        if i < 0 and w.isEditable() and v:      # a device not plugged in now: keep the saved address
            w.addItem(f"{v}  (not found)", v); i = w.count() - 1
        w.setCurrentIndex(max(i, 0))
    elif isinstance(w, QCheckBox):
        w.setChecked(bool(v))
    elif isinstance(w, QLineEdit):
        w.setText(str(v))
    else:
        w.setValue(v)


def _get(w):
    if isinstance(w, QComboBox):
        if w.isEditable() and w.currentText() != w.itemText(w.currentIndex()):
            return w.currentText().strip()       # an address typed in by hand
        return w.currentData()
    if isinstance(w, QCheckBox):
        return w.isChecked()
    if isinstance(w, QLineEdit):
        return w.text()
    return w.value()


class _Section:
    """One config section's widgets, gathered from every page that shows part of it."""

    def __init__(self, cls, cfg) -> None:
        self.cls, self.w, self.preset = cls, {}, None
        self._cfg = cfg                      # fields no page shows (HIDDEN) keep their value from here

    def load(self, cfg, only=None) -> None:
        self._cfg = cfg if only is None else self._cfg
        for k, v in cfg.to_dict().items():
            if k in self.w and (only is None or k in only):
                _set(self.w[k], v)

    def config(self):
        return self.cls.from_dict({**self._cfg.to_dict(), **{k: _get(w) for k, w in self.w.items()}})


class _Page(QWidget):
    """Part of one section on a settings page: optional caption, then one group box per field group.  The page
    holding it scrolls them all together (one scroll area per page)."""

    def __init__(self, sect: _Section, sec: str, fields: list[dict], caption=None, devices=None) -> None:
        super().__init__()
        cls = sect.cls
        self.names = [d["name"] for d in fields]
        col = QVBoxLayout(self); col.setContentsMargins(0, 0, 0, 0)
        if caption:
            head = QLabel(f"<b>{caption[0]}</b>"); head.setObjectName(sec + "_caption")
            about = QLabel(caption[1]); about.setWordWrap(True); about.setObjectName(sec + "_about")
            col.addWidget(head); col.addWidget(about)
        forms: dict[str, QFormLayout] = {}
        for d in fields:
            form = forms.get(d["group"])
            if form is None:
                box = QGroupBox(d["group"]); form = QFormLayout(box); col.addWidget(box)
                forms[d["group"]] = form
            w = _make(d, devices)
            key = f"{SECTION_OF[cls]}.{d['name']}"
            w.setObjectName(d["name"]); w.setProperty("helpKey", key)
            if d.get("tip"):
                w.setToolTip(d["tip"])
            sect.w[d["name"]] = w
            label = QLabel(d["label"]); label.setToolTip(d.get("tip") or "")
            label.setObjectName(d["name"] + "_label"); label.setProperty("helpKey", key)
            if d["name"] in BROWSE and isinstance(w, QLineEdit):
                folder, title, filt = BROWSE[d["name"]]
                b = QPushButton("Browse..."); b.setObjectName(d["name"] + "_browse"); row = QHBoxLayout()
                row.addWidget(w, 1); row.addWidget(b)
                pick = ((lambda w, title=title: QFileDialog.getExistingDirectory(self, title, w.text()))
                        if folder else
                        (lambda w, title=title, filt=filt: QFileDialog.getOpenFileName(self, title, w.text(), filt)[0]))
                b.clicked.connect(lambda _=0, w=w, pick=pick: w.setText(pick(w) or w.text()))
                form.addRow(label, row)
            else:
                form.addRow(label, w)


RF_TAB = ("rf", "RF / TX Rules")


def choice_list(d: dict) -> list[str]:
    """A choice parameter's values: its own list, or the regions / access modes of the rules file now."""
    if d.get("choices"):
        return list(d["choices"])
    from ..engine import txrules
    sets = txrules.rulesets()
    if d.get("choices_from") == "regions":
        return list(sets)
    return sorted({a.mode for rs in sets.values() for sb in rs.sub_bands for a in sb.access})


class RfPage(QWidget):
    """RF / TX rules page, built when the dialog opens from txrules/rf_params.json: one group box per group of
    the file, one row per parameter, so a parameter added to the file shows here with no code change.  Values are
    kept as text and checked by audio/rfhint.check_values; nothing on the page knows a parameter by name."""

    def __init__(self, values: dict) -> None:
        super().__init__()
        from ..audio import AudioError, rfhint
        self.rfhint, self.w = rfhint, {}
        col = QVBoxLayout(self); col.setContentsMargins(0, 0, 0, 0)
        self.describe = QCheckBox("Describe the TX device here"); self.describe.setObjectName("rf_describe")
        self.describe.setToolTip("On: these values describe what a TX device that cannot describe itself puts on "
                                 "air, a sound card into an FM exciter, a GNU Radio or iq: socket to a real radio; "
                                 "an ;rf: suffix on the TX address still wins.  Off: only region, access and margin "
                                 "apply, to transmitters that describe themselves, such as pluto:.")
        about = QLabel("ISM TX rules for RF transmitters.  The fields come from rf_params.json and the regions from "
                       "ism_rules.json; both are read when this dialog opens.")
        about.setWordWrap(True); about.setObjectName("rf_about")
        col.addWidget(about); col.addWidget(self.describe)
        self.problem = QLabel(""); self.problem.setObjectName("rf_problems"); self.problem.setWordWrap(True)
        self.problem.setStyleSheet("color:#c62828")
        self.preview = QLabel(""); self.preview.setObjectName("rf_preview"); self.preview.setWordWrap(True)
        self.preview.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.preview.setStyleSheet("font-family: monospace")
        try:
            pf = rfhint.param_file()
        except (AudioError, OSError) as e:
            self.ok = False
            self.problem.setText(str(e)); col.addWidget(self.problem)
            self._values = dict(values)
            return
        self.ok, self._values = True, dict(values)
        forms: dict[str, QFormLayout] = {}
        for g in pf["groups"]:
            box = QGroupBox(g); forms[g] = QFormLayout(box); col.addWidget(box)
        for d in pf["params"]:
            w = self._widget(d)
            w.setObjectName("rf_" + d["key"])
            tip = d.get("help", "")
            w.setToolTip(tip)
            label = QLabel(d["label"]); label.setToolTip(tip); label.setObjectName("rf_" + d["key"] + "_label")
            forms[d["group"]].addRow(label, w)
            self.w[d["key"]] = (d, w)
        col.addWidget(QLabel("Transmitter description sent to the session:"))
        col.addWidget(self.preview); col.addWidget(self.problem)
        self.load(values)
        self.describe.toggled.connect(self.refresh)
        for d, w in self.w.values():
            sig = (w.toggled if isinstance(w, QCheckBox) else w.currentIndexChanged if isinstance(w, QComboBox)
                   else w.textChanged)
            sig.connect(self.refresh)
        self.refresh()

    @staticmethod
    def _widget(d: dict):
        kind = d["kind"]
        if kind == "flag":
            return QCheckBox()
        if kind == "choice":
            w = QComboBox(); w.addItem("", "")
            try:
                items = choice_list(d)
            except Exception as e:           # a bad rules file must not take the dialog down
                items = []
                w.setToolTip(f"choices unavailable: {e}")
            for c in items:
                w.addItem(c, c)
            return w
        w = QLineEdit()
        if kind == "number":
            lo, hi = d.get("lo"), d.get("hi")
            hint = f"{lo:g} .. {hi:g}" if lo is not None and hi is not None else ""
            if d.get("si"):
                hint += ", k M G allowed"
            if "default" in d:
                hint = f"default {d['default']:g}; " + hint
            w.setPlaceholderText(hint.strip(", "))
        elif "default" in d:
            w.setPlaceholderText(f"default {d['default']}")
        return w

    def load(self, values: dict) -> None:
        if not self.ok:
            return
        v = self.rfhint.normalize(values)
        self.describe.setChecked(bool(v.get(self.rfhint.DESCRIBE)))
        for key, (d, w) in self.w.items():
            x = v.get(key)
            if isinstance(w, QCheckBox):
                w.setChecked(bool(x))
            elif isinstance(w, QComboBox):
                i = w.findData("" if x is None else str(x))
                if i < 0 and x:                  # a saved value the current file no longer offers: keep it visible
                    w.addItem(str(x), str(x)); i = w.count() - 1
                w.setCurrentIndex(max(i, 0))
            else:
                w.setText("" if x is None else (f"{x:.12g}" if isinstance(x, float) else str(x)))

    def values(self) -> dict:
        if not self.ok:
            return dict(self._values)
        out = dict(self._values)              # keys the file no longer lists keep their saved value
        out[self.rfhint.DESCRIBE] = self.describe.isChecked()
        for key, (d, w) in self.w.items():
            out[key] = (w.isChecked() if isinstance(w, QCheckBox) else w.currentData() if isinstance(w, QComboBox)
                        else w.text().strip())
        return self.rfhint.normalize(out)

    def problems(self) -> list[str]:
        if not self.ok:
            return [self.problem.text()]
        try:
            return self.rfhint.check_values(self.values())
        except Exception as e:
            return [f"{type(e).__name__}: {e}"]

    def refresh(self, *_a) -> None:
        errs = self.problems()
        self.problem.setText("\n".join(errs))
        try:
            sv = self.rfhint.session_values(self.values())
        except Exception:
            sv = {}
        text = sv.get("tx_rf") or "(not describing a TX device)"
        self.preview.setText(f";rf:{text}" if sv.get("tx_rf") else text)


class SettingsDialog(QDialog):
    def __init__(self, app: AppSettings, parent=None, page: str | None = None, io=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Settings")
        self.resize(620, 540)                # fits inside the 800x600 main window
        self.app, self.io = app, io
        self.pages: dict[str, _Section] = {}         # section -> its widgets (one section may span pages)
        self.tab_names: dict[str, list[tuple[str, list[str]]]] = {}   # page key -> (section, field names)
        tabs = self.tabs = QTabWidget(); tabs.setUsesScrollButtons(True)
        devices = self._devices()
        for key, title, parts in TABS:
            holder = QWidget(); lay = QVBoxLayout(holder); lay.setContentsMargins(0, 0, 0, 0)
            inner = QWidget(); col = QVBoxLayout(inner)
            self.tab_names[key] = []
            for sec, groups in parts:
                cfg = getattr(app, sec)
                sect = self.pages.setdefault(sec, _Section(type(cfg), cfg))
                presets = None if groups else PRESETS if sec == "css" else OFDM_PRESETS if sec == "ofdm" else None
                if presets is not None:      # above the scroll area: always in view
                    sect.preset = QComboBox(); sect.preset.addItem("(custom)"); sect.preset.addItems(presets)
                    row = QHBoxLayout(); row.addWidget(QLabel("Preset")); row.addWidget(sect.preset, 1)
                    lay.addLayout(row)
                pg = _Page(sect, sec, tab_fields(sect.cls, sec, groups), SECTION_CAPTIONS.get(sec), devices)
                self.tab_names[key].append((sec, pg.names))
                col.addWidget(pg)
            if key == "output":
                col.addWidget(self._audio_mirror()); col.addLayout(self._responding_row())
            if key == "sched":
                col.addWidget(self._schedule_summary())
            if key == "voice":
                self.voice_note = QLabel(""); self.voice_note.setObjectName("voice_clash")
                self.voice_note.setWordWrap(True); self.voice_note.setStyleSheet("color:#c62828")
                col.addWidget(self.voice_note)
            col.addStretch(1)
            sc = QScrollArea(); sc.setWidgetResizable(True); sc.setWidget(inner)
            lay.addWidget(sc, 1)
            tabs.addTab(holder, title)
        self.rf = RfPage(getattr(app, "rf", {}) or {})
        sc = QScrollArea(); sc.setWidgetResizable(True); sc.setWidget(self.rf)
        tabs.addTab(sc, RF_TAB[1])
        for sect in self.pages.values():
            sect.load(sect._cfg)
        v = self.pages["voice"].w
        for k in ("mic_device", "phones_device"):
            v[k].currentTextChanged.connect(self._voice_changed)
        v["talk"].currentIndexChanged.connect(self._voice_changed)
        self._voice_changed()
        sched_at = [k for k, _t, _p in TABS].index("sched")
        tabs.currentChanged.connect(lambda i: i == sched_at and self.update_schedule_summary())
        g = self.pages["general"].w
        g["topology"].currentIndexChanged.connect(self._topology_changed)
        self._topology_changed()
        g["keyup_tone"].toggled.connect(g["keyup_lead_s"].setEnabled)
        g["keyup_lead_s"].setEnabled(g["keyup_tone"].isChecked())
        self.pages["css"].preset.currentTextChanged.connect(self._css_preset)
        self.pages["ofdm"].preset.currentTextChanged.connect(self._ofdm_preset)
        keys = [k for k, _t, _p in TABS] + [RF_TAB[0]]
        page = PAGE_ALIASES.get(page, page)
        if page not in keys:                 # a section name: the first page that shows it
            page = next((k for k, _t, parts in TABS if any(s == page for s, _g in parts)), None)
        if page in keys:
            tabs.setCurrentIndex(keys.index(page))
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel | QDialogButtonBox.RestoreDefaults)
        bb.accepted.connect(self.accept); bb.rejected.connect(self.reject)
        bb.button(QDialogButtonBox.RestoreDefaults).clicked.connect(self._defaults)
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("Both ends of a link must use the same band, timing and PHY settings."))
        lay.addWidget(tabs, 1); lay.addWidget(bb)

    def _devices(self) -> dict:
        """Sound devices for the device pickers, from the front page's registry: {"in": [...], "out": [...]}.
        Only plain sound devices: a voice device is a microphone or headphones, never an I/Q or network one."""
        out = {"in": [], "out": []}
        session = getattr(self.io, "session", None)
        if session is None:
            return out
        from ..audio import SINK, SOURCE
        for k, kind in (("in", SOURCE), ("out", SINK)):
            try:
                devs = session.devices(kind)
            except Exception:                 # a registry fault must not take the dialog down
                continue
            out[k] = [(f"{d.name}  [{d.address}]", d.address) for d in devs
                      if d.connector in SPEECH_CONNECTORS and not d.monitor]
        return out

    def voice_clashes(self) -> list[str]:
        """Voice devices that are also the modem's front-page devices: speech and modem audio would mix."""
        if not self.io or "voice" not in self.pages:
            return []
        v, out = self.pages["voice"].w, []
        if _get(v["mic_device"]) and _get(v["mic_device"]) == self.io.rx.currentData():
            out.append("The microphone is the modem's RX device.")
        if _get(v["phones_device"]) and _get(v["phones_device"]) == self.io.tx.currentData():
            out.append("The headphones are the modem's TX device.")
        return out

    def _voice_changed(self, *_a) -> None:
        v = self.pages["voice"].w
        talk = _get(v["talk"])
        v["ptt_key"].setEnabled(talk == "ptt")
        for k in ("vox_db", "vox_hang_s"):
            v[k].setEnabled(talk == "vox")
        self.voice_note.setText("  ".join(self.voice_clashes()))

    def _topology_changed(self) -> None:
        """A mesh has no configured peer and beacons; point to point has a peer and no beacons."""
        g = self.pages["general"].w
        topo = _get(g["topology"])
        mesh = topo == "mesh"
        hub = topo in ("hub", "hub_relay")
        g["peer_id"].setEnabled(topo == "p2p")
        keys = [k for k, _t, _p in TABS]
        self.tabs.setTabEnabled(keys.index("mesh"), mesh)
        self.tabs.setTabEnabled(keys.index("hub"), hub)
        for k in ("beacon", "beacon_min_s", "beacon_max_s", "first_beacon_s",
                  "airtime_windows", "hs_window_s", "hs_slots"):
            g[k].setEnabled(mesh)
        for k in ("hub_id", "hub_nodes", "hub_turn_s", "hub_cycle_s", "hub_page_timeout_s"):
            if k in g:
                g[k].setEnabled(hub)

    def _audio_mirror(self) -> QGroupBox:
        """Read-only copy of the front-page audio choice; change it there."""
        box = QGroupBox("Audio (set on the front page)")
        form = QFormLayout(box)
        rx = self.io.rx.currentText() if self.io else "-"
        tx = self.io.tx.currentText() if self.io else "-"
        for name, text in (("In (RX)", rx), ("Out (TX)", tx)):
            form.addRow(name, QLabel(text or "-"))
        return box

    def _schedule_summary(self) -> QGroupBox:
        """What the score files hold and how long a note / frame / the whole tune plays with this page's and the
        OFDM page's settings (carrier_schedule.preview).  Worked out when the page is shown or Update pressed."""
        box = QGroupBox("Loaded scores and frame timing")
        v = QVBoxLayout(box)
        self.sched_text = QLabel("Pick a score file, then Update."); self.sched_text.setObjectName("schedule_summary")
        self.sched_text.setWordWrap(True); self.sched_text.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.sched_text.setStyleSheet("font-family: monospace")
        b = QPushButton("Update"); b.setObjectName("schedule_update"); b.clicked.connect(self.update_schedule_summary)
        v.addWidget(self.sched_text); v.addWidget(b, 0, Qt.AlignLeft)
        return box

    def update_schedule_summary(self) -> str:
        from ..engine import carrier_schedule as cs
        ofdm = self.pages["ofdm"].config()
        ofdm = dataclasses.replace(ofdm, fs=int(_get(self.pages["output"].w["sample_rate"])))
        out = []
        for name, label in (("schedule_tx", "Send"), ("schedule_rx", "Receive")):
            path = getattr(ofdm, name)
            if not path:
                out.append(f"{label}: off (no score)")
                continue
            try:
                out.append(f"{label}: " + cs.preview_text(cs.preview(path, ofdm)))
            except Exception as e:           # a bad file must not take the dialog down
                out.append(f"{label}: {path}: {type(e).__name__}: {e}")
        out.append("Timing assumes a flat BAT of that many bits per carrier; the real table comes from the handshake.  "
                   "Carrier scores are used in OFDM arq mode (mesh P2P) only.")
        text = "\n\n".join(out)
        self.sched_text.setText(text)
        return text

    def _responding_row(self) -> QHBoxLayout:
        self.resp_btn = QPushButton("Test connection")
        self.resp = QLabel("not tested")
        self.resp_btn.clicked.connect(self.test_responding)
        row = QHBoxLayout(); row.addWidget(self.resp_btn); row.addWidget(self.resp, 1)
        return row

    def probe_output(self) -> tuple[bool, str]:
        """Is the chosen output answering?  Audio: a device is selected.  GNURadio remote: the
        medium's node port accepts.  Local libsdr: rtl_fm is installed.  Local GNURadio: GNU Radio
        and gr_rf_medium.py are here (or a medium already runs on the base port)."""
        from ..audio import gr_backend
        from ..engine import iotype
        w = self.pages["output"].w
        kind, loc = _get(w["io_type"]), _get(w["location"])
        if kind == "audio":
            ok = bool(self.io) and all(c.currentText() not in ("", "(none)") for c in (self.io.rx, self.io.tx))
            return ok, "audio devices selected" if ok else "no audio device selected"
        if kind == "gnuradio" and loc == "local":
            base = _get(w["gr_base_port"])
            rec = gr_backend.LocalMedium(base_port=base).running()
            if rec is not None:
                return True, f"GNU Radio medium running on 127.0.0.1:{base} ({rec.get('samp_rate'):g} S/s)"
            ok, why = iotype.availability(kind, loc)
            return ok, "GNU Radio found; the medium starts when audio is opened" if ok else why
        if kind == "libsdr":
            ok, why = iotype.availability(kind, loc)
            return ok, "rtl_fm found; the RTL-SDR opens with audio" if ok else why
        if loc == "remote":
            host, port = _get(w["host"]), _get(w["port"])
            try:
                socket.create_connection((host, port), timeout=1.5).close()
                return True, f"{host}:{port} answers"
            except OSError as e:
                return False, f"{host}:{port}: {e}"
        return False, f"{kind} connector not available yet"

    def test_responding(self) -> None:
        ok, msg = self.probe_output()
        self.resp.setText(msg)
        self.resp.setStyleSheet(f"color:{'#1a7f37' if ok else '#c62828'};font-weight:bold")

    def _keep(self, pg: _Page) -> dict:
        cur = pg.config().to_dict()
        return {k: cur[k] for k in KEEP_ON_PRESET if k in cur}

    def _css_preset(self, name: str) -> None:
        if name in PRESETS:
            pg = self.pages["css"]
            pg.load(dataclasses.replace(PRESETS[name], **{k: v for k, v in self._keep(pg).items()
                                                          if k in CssConfig.__dataclass_fields__}))

    def _ofdm_preset(self, name: str) -> None:
        if name in OFDM_PRESETS:
            pg = self.pages["ofdm"]
            base = pg.cls().to_dict(); base.update(self._keep(pg)); base.update(OFDM_PRESETS[name])
            pg.load(pg.cls.from_dict(base))

    def _defaults(self) -> None:
        """Restore Defaults: only the fields on the page in front."""
        if self.tabs.currentIndex() >= len(TABS):
            self.rf.load({})
            return
        for sec, names in self.tab_names[TABS[self.tabs.currentIndex()][0]]:
            self.pages[sec].load(self.pages[sec].cls(), only=names)

    def accept(self) -> None:
        """OK stays on the RF page while its values cannot be used, and says why there."""
        errs = self.rf.problems()
        if errs and self.rf.ok:
            self.tabs.setCurrentIndex(len(TABS))
            self.rf.refresh()
            return
        super().accept()

    def apply(self) -> None:
        """Copy the edited values into the AppSettings the dialog was built from."""
        self.app.rf = self.rf.values()
        for key, sect in self.pages.items():
            setattr(self.app, key, sect.config())
        g, o = self.app.general, self.app.output     # the CSS / OFDM copies that are not shown follow these
        rate = int(o.sample_rate) if o.io_type == "audio" else 48000
        self.app.css = dataclasses.replace(self.app.css, node_id=g.node_id, peer_id=g.peer_id, fs=rate)
        self.app.ofdm = dataclasses.replace(self.app.ofdm, node_id=g.node_id, peer_id=g.peer_id, fs=rate,
                                            channel=g.channel, mode=g.link_type, role=g.role, sender=g.sender,
                                            keyup_lead_s=g.keyup_lead_s)
