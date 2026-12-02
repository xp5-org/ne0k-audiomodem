# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""All user settings in one place, persisted in QSettings.

Every dataclass field is stored under ``<section>/<field>`` -- the dialog, the engine and the
disk all follow the same field list, so adding a setting to ``modemcfg`` is the whole job.
Switching tabs never touches them (they live here, not in the widgets); they are written when
the dialog is accepted and again on close."""
from __future__ import annotations

import dataclasses

from PySide6.QtCore import QSettings

from ..audio import rfhint
from ..engine.appconfig import SECTIONS
from ..engine.modemcfg import CssBcastConfig, CssConfig, DiagConfig, GeneralConfig, HamConfig, OfdmConfig, OutputConfig, RemoteConfig, SerialConfig, UdpConfig, VoiceConfig


class AppSettings:
    def __init__(self, qs: QSettings) -> None:
        self.qs = qs
        self.general: GeneralConfig
        self.output: OutputConfig
        self.css: CssConfig
        self.ofdm: OfdmConfig
        self.ham: HamConfig
        self.serial: SerialConfig
        self.udp: UdpConfig
        self.cssbcast: CssBcastConfig
        self.diag: DiagConfig
        self.remote: RemoteConfig
        self.voice: VoiceConfig
        for name, cls in SECTIONS.items():
            setattr(self, name, self._load(name, cls))
        self.rf: dict = self._load_rf()           # RF / TX rules page: keys from txrules/rf_params.json
        # settings saved before the channel moved to Modem and the sample rate to Output Device kept them on the
        # OFDM / CSS pages: carry those values over once
        if self.qs.value("general/channel") is None and self.qs.value("ofdm/channel") is not None:
            self.general.channel = self.ofdm.channel
        # link type and key-up tone moved from the OFDM page to Modem > Mode; the tone used to follow the channel
        if self.qs.value("general/link_type") is None and self.qs.value("ofdm/mode") is not None:
            self.general.link_type = self.ofdm.mode
        for k in ("role", "sender"):              # also moved from the OFDM page's Link group
            if self.qs.value(f"general/{k}") is None and self.qs.value(f"ofdm/{k}") is not None:
                setattr(self.general, k, getattr(self.ofdm, k))
        if self.qs.value("general/keyup_tone") is None and (self.qs.value("general/channel") is not None
                                                          or self.qs.value("ofdm/channel") is not None):
            self.general.keyup_tone = self.general.channel == "radio" and float(self.ofdm.keyup_lead_s) > 0
        if self.qs.value("general/keyup_lead_s") is None and float(self.ofdm.keyup_lead_s) > 0:
            self.general.keyup_lead_s = float(self.ofdm.keyup_lead_s)
        if self.qs.value("output/sample_rate") is None and int(self.css.fs) in (48000, 44100):
            self.output.sample_rate = int(self.css.fs)

    def _load(self, section: str, cls):
        stored = {}
        for f in dataclasses.fields(cls):
            v = self.qs.value(f"{section}/{f.name}")
            if v is not None:
                stored[f.name] = v
        return cls.from_dict(stored)

    def _load_rf(self) -> dict:
        self.qs.beginGroup("rf")
        try:
            raw = {k: self.qs.value(k) for k in self.qs.childKeys()}
        finally:
            self.qs.endGroup()
        return rfhint.normalize(raw)

    def save(self) -> None:
        for name in SECTIONS:
            for k, v in getattr(self, name).to_dict().items():
                self.qs.setValue(f"{name}/{k}", v)
        self.qs.remove("rf")
        for k, v in self.rf.items():
            self.qs.setValue(f"rf/{k}", "" if v is None else v)
        self.qs.sync()

    def dump_cfgs(self) -> dict:
        return {name: getattr(self, name) for name in SECTIONS}

    def dump(self) -> dict:
        return {**{name: getattr(self, name).to_dict() for name in SECTIONS}, "rf": dict(self.rf)}

    def load_dict(self, d: dict, keep_missing: bool = False) -> None:
        """Replace the sections present in ``d`` (a file written by ``dump``); unknown keys are ignored.
        keep_missing: a key the section in ``d`` lacks keeps its current value instead of going back to the default."""
        if isinstance(d.get("rf"), dict):
            self.rf = rfhint.normalize({**self.rf, **d["rf"]} if keep_missing else d["rf"])
        if keep_missing:
            from ..engine.appconfig import merge_sections
            for name, cfg in merge_sections(self.dump_cfgs(), d).items():
                setattr(self, name, cfg)
            return
        for name, cls in SECTIONS.items():
            if isinstance(d.get(name), dict):
                setattr(self, name, cls.from_dict(d[name]))
