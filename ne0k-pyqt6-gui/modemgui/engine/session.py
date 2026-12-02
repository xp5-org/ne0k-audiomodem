# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Session: the engine's single entry point.

Owns the AudioPipe and one worker thread that drains a tap and turns audio into
events (levels, spectrum).  Thread-safe to call from the UI thread; the UI never
touches the pipe directly.  Modem sessions (OFDM/CSS decode, TX) attach here in
later phases as additional consumers of the same tap.
"""
from __future__ import annotations

import math
import os
import queue
import dataclasses
import threading
import time

import numpy as np

from ..audio import AudioError, AudioPipe, DeviceInfo, Registry, StreamSpec, rfhint
from .ident import Identifier
from .events import Event, Levels, Spectrum, Status, TxRule
from .selftest import LoopbackResult, loopback
from .spectro import Stft

LEVEL_HZ = 20.0
RF_ENV = "MODEMGUI_TX_RF"          # default for Session.tx_rf: what a plain sample sink puts on air


def _db(x: float) -> float:
    return 20 * math.log10(x) if x > 1e-9 else -180.0



CS_BATCH = 4096    # samples per carrier-sense detector push (cs_presence): ~85 ms at 48 kHz

class Session:
    def __init__(self, registry: Registry | None = None, rate: int = 48000,
                 block: int = 1024, nfft: int = 2048, hop: int = 512, iq: bool = False) -> None:
        self.registry = registry or Registry()
        self.spec = StreamSpec(rate, block, iq)   # iq: complex baseband on an iq: device (IqConfig)
        self.events: "queue.Queue[Event]" = queue.Queue(maxsize=512)
        self.dropped_events = 0                   # events _emit threw away because the queue was full
        self._stft_args = (nfft, hop)
        self._pipe: AudioPipe | None = None
        self._worker: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.ident = Identifier(self)       # ham-mode station ID; inert until HamConfig.enabled
        self.tx_hooks: list = []            # f(samples, rx_sample_index): called for every play()
        self.event_hooks: list = []         # f(event): every event as it is emitted, on the emitting thread
        self.ignore_busy = False            # GeneralConfig.ignore_busy: skip the energy checks before TX
        self.sense_mode = "level"           # GeneralConfig.carrier_sense: level | signal (off = ignore_busy)
        self.sense_spec = None              # cca.SenseSpec: what "our signal" is, for sense_mode signal
        self.cs_mode = "symbol"             # GeneralConfig.carrier_sense: the wait before keying up hears our symbols
                                            # (cca.cs_for) or, "level", the level over the room floor
        self._cs: dict = {}                 # SenseSpec.key() -> the session's shared carrier-sense detector (cs_presence)
        self.tx_channels = "both"           # OutputConfig.tx_channels, taken into the spec at the next open()
        self.rate = rate                    # OutputConfig.sample_rate, taken into the spec at the next open()
        self.keyup_tone = False             # GeneralConfig.keyup_tone: ofdm_link.keyup() leads each burst with a tone
        # TX rules, engine/txrules.py: the region ruleset an RF sink transmits under.  A sink's own region=
        # option wins; then this; then $MODEMGUI_TX_REGION.  An RF sink with none of them does not open.
        self.tx_region = ""
        self.tx_access = ""                 # force one access alternative by mode name; "" = first that fits
        self.tx_margin = 0.95
        self.tx_rf = ""                     # rf keys for a sink that carries no description: audio/rfhint.py
        self.tx_gate = None                 # the open pipe's TxGate, None for a sink with no RF hint

    # -- events -------------------------------------------------------------

    def _emit(self, ev: Event) -> None:
        for h in self.event_hooks:          # diagnostics (EventDb): must be quick and never raise
            try:
                h(ev)
            except Exception:
                pass
        while True:
            try:
                self.events.put_nowait(ev)
                return
            except queue.Full:                  # UI stalled: drop oldest, never block audio
                try:
                    old = self.events.get_nowait()
                except queue.Empty:
                    continue
                self.dropped_events += 1
                if self.dropped_events == 1 or type(old).__name__ not in ("Levels", "Spectrum"):
                    print(f"session: event queue full, dropped {type(old).__name__} "
                          f"({self.dropped_events} dropped so far)", flush=True)

    def _emit_raw_error(self, msg: str) -> None:
        self._emit(Status("error", msg))

    def drain(self) -> list[Event]:
        out = []
        while True:
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                return out

    # -- devices ------------------------------------------------------------

    def devices(self, kind: str | None = None) -> list[DeviceInfo]:
        return self.registry.list_devices(kind)

    def connector_status(self) -> dict[str, tuple[bool, str]]:
        return self.registry.status()

    # -- lifecycle ----------------------------------------------------------

    @property
    def is_open(self) -> bool:
        return self._pipe is not None

    @property
    def pipe(self) -> AudioPipe | None:
        return self._pipe

    def use_iq(self, cfg=None) -> None:
        """Complex session (``cfg`` an IqConfig: rate = cfg.fs, block = cfg.block) or, with None, the real-audio
        session.  Takes effect at the next open()."""
        if cfg is None:
            self.spec = dataclasses.replace(self.spec, iq=False, block=1024)
        else:
            self.rate = int(cfg.fs)
            self.spec = dataclasses.replace(self.spec, iq=True, rate=int(cfg.fs), block=int(cfg.block))

    def open(self, rx: str | None, tx: str | None) -> None:
        with self._lock:
            if self._pipe:
                self._close_locked()
            if (self.spec.tx_channels, self.spec.rate) != (self.tx_channels, self.rate):
                self.spec = dataclasses.replace(self.spec, tx_channels=self.tx_channels, rate=int(self.rate))
            pipe = AudioPipe(self.registry, self.spec)
            try:
                pipe.open(rx, tx)
                self._install_gate(pipe, rx, tx)
                pipe.start()
            except AudioError as e:
                pipe.close()
                self._emit(Status("error", str(e), rx, tx))
                raise
            self._pipe = pipe
            self._stop.clear()
            self._worker = threading.Thread(target=self._run, args=(pipe, pipe.subscribe(256)),
                                            name="modemgui-session", daemon=True)
            self._worker.start()
            self.ident.reset(); self.ident.start()
            self._emit(Status("open", "", rx, tx))

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _tx_rule_event(self, kind: str, msg: str) -> None:
        print(f"txrules: {msg}", flush=True)
        self._emit(TxRule(kind, msg))

    def _install_gate(self, pipe: AudioPipe, rx: str | None, tx: str | None) -> None:
        """Build the TX gate an RF sink asks for, from its ``tx_gate_hint`` and the region setting."""
        from . import txrules
        self.tx_gate = None
        rf = self.tx_rf or os.environ.get(RF_ENV, "")
        if rf and pipe.sink is not None and not getattr(pipe.sink, "tx_gate_hint", None):
            rfhint.apply(pipe.sink, rf, self.spec, f"{tx}: TX RF setting")
        hint = getattr(pipe.sink, "tx_gate_hint", None)
        if not hint:
            return
        region = hint.get("region") or self.tx_region or os.environ.get(txrules.REGION_ENV, "")
        if not region:
            raise AudioError(f"{tx}: an RF transmitter needs a TX region, e.g. region=lab-coax on the address; "
                             f"have {', '.join(txrules.region_ids())}")
        fs_dbm = hint.get("rx_fs_dbm")
        can_sense = fs_dbm is not None and rx is not None
        try:
            chans = txrules.parse_channels(hint.get("channels") or "")
            st = txrules.Station(float(hint["centre_hz"]), float(hint["bw_hz"]), hint.get("eirp_dbm"),
                                 bool(hint.get("hopping", False)), bool(hint.get("afa", False)), can_sense,
                                 channels=chans, hop_dwell_s=float(hint.get("hop_dwell_s") or 0.0),
                                 hop_seed=int(hint.get("hop_seed", 1)))
            plan = txrules.plan(region, st, hint.get("access") or self.tx_access or None)
        except txrules.RulesError as e:
            raise AudioError(f"{tx}: TX refused: {e}") from None
        # a hop schedule is a function of the clock, so two hosts follow it together only on wall time
        clock = time.time if plan.hopping else time.monotonic
        sense = txrules.ChannelSense(float(fs_dbm), clock=clock) if can_sense else None
        gate = txrules.TxGate(plan, clock=clock, sense=sense, margin=float(hint.get("margin") or self.tx_margin),
                              on_event=self._tx_rule_event,
                              tail_s=float(hint.get("burst_tail_s", 0.0)))
        tune_rx = getattr(getattr(pipe, "_src", None), "tune", None)
        if tune_rx is not None and (plan.hopping or plan.agile):
            here = {"hz": None}

            def follow(b, gate=gate, here=here, tune_rx=tune_rx):
                hz = gate.rx_channel_hz()
                if hz is not None and hz != here["hz"]:
                    here["hz"] = hz
                    tune_rx(hz)
            pipe.rx_block_hooks.append(follow)
        if sense is not None:
            rate = float(self.spec.rate)

            def feed(b, sense=sense, rate=rate):
                x = b.samples
                p = float(np.mean(np.abs(x) ** 2)) if len(x) else 0.0
                sense.feed(len(x) / rate, 10 * math.log10(p) if p > 1e-20 else -200.0, b.tx_active)
            pipe.rx_block_hooks.append(feed)
        pipe.tx_gate = self.tx_gate = gate
        self._tx_rule_event("plan", plan.describe())

    def tx_hold_s(self, dur_s: float) -> float | None:
        """Seconds the TX rules hold a burst of ``dur_s`` before it may key: 0.0 with no gate or when clear, None
        when the rules refuse it outright.  Schedulers ask this before they key up, and treat a hold as a busy
        channel, so a hold never counts against their airtime timers."""
        g = self.tx_gate
        return 0.0 if g is None else g.hold_s(dur_s)

    def tx_rules_status(self) -> str:
        """One line for the status bar: the plan, window use, holds and refusals; "" with no gate."""
        g = self.tx_gate
        return g.status() if g is not None else ""

    def _close_locked(self) -> None:
        if not self._pipe:
            return
        self._stop.set()
        self.ident.stop()
        if self._worker:
            self._worker.join(2.0)
        self._pipe.close()
        self._pipe = self._worker = None
        self._emit(Status("closed"))

    # -- TX -----------------------------------------------------------------

    def play(self, samples: np.ndarray, ident: bool = True) -> None:
        """Queue a modem frame for TX, with the station ID around it when one is due.  ``ident=False``
        for timed protocol slots that cannot take extra audio (the caller sends the ID itself)."""
        if not self._pipe:
            raise AudioError("not open")
        self.play_raw(self.ident.wrap(samples, inline=ident))

    def play_raw(self, samples: np.ndarray) -> None:
        if not self._pipe:
            raise AudioError("not open")
        for h in list(self.tx_hooks):
            try:
                h(samples, self._pipe.stats.rx_samples)
            except Exception:               # a diagnostics hook must never break TX
                pass
        self._pipe.play(samples)

    def stop_tx(self) -> None:
        if self._pipe:
            self._pipe.stop_tx()

    # -- checks -------------------------------------------------------------

    def loopback_test(self, tx: str, rx: str) -> LoopbackResult:
        """Blocking (~3 s); call from a worker thread.  Needs its own pipe, so it
        fails on exclusive-access devices that are already open in this session."""
        return loopback(self.registry, tx, rx, self.spec.rate, self.spec.block)

    def cs_presence(self, spec):
        """The session's carrier-sense detector for ``spec``: one per spec, shared by every capture of this session
        (p2p link, mesh receiver, announce round, each mesh link) and fed once, here, from the worker's tap with our
        own transmission muted.  A detector per capture whitened and correlated the same audio a dozen times in a
        mesh node; the decoders starved (hub relay decodes 2 s -> 7-8 s, 2026-11-23)."""
        from . import cca
        with self._lock:
            p = self._cs.get(spec.key())
            if p is None:
                p = self._cs[spec.key()] = cca.Presence(spec)
                p.shared = True
            return p

    # -- worker -------------------------------------------------------------

    def _run(self, pipe: AudioPipe, tap) -> None:
        stft = Stft(self.spec.rate, *self._stft_args, iq=self.spec.iq)
        acc = {"pk": 0.0, "ss": 0.0, "n": 0}
        cs_buf: list[np.ndarray] = []
        cs_n = 0
        pend_cols: list[np.ndarray] = []
        pend_tx: list[np.ndarray] = []
        pend_index: list[int] = []
        tx_now = False

        def flush() -> None:
            # Called on the LEVEL_HZ cadence AND whenever the tap goes idle, so the
            # tail of a burst (or a short file) is never stranded in the buffers.
            if pend_cols:
                self._emit(Spectrum(pend_index[0], np.concatenate(pend_cols),
                                    np.concatenate(pend_tx), stft.freqs))
                pend_cols.clear(); pend_tx.clear(); pend_index.clear()
            if acc["n"]:
                s = pipe.stats
                self._emit(Levels(_db(acc["pk"]), _db(math.sqrt(acc["ss"] / acc["n"])),
                                  s.clipped, tx_now, s.rx_samples, tap.dropped))
                acc.update(pk=0.0, ss=0.0, n=0)

        last = time.monotonic()
        while not self._stop.is_set():
            b = tap.get(timeout=0.1)
            if b is None:
                flush()
                if pipe.stats.rx_error:
                    self._emit(Status("error", pipe.stats.rx_error))
                    return
                continue
            tx_now = b.tx_active
            if self._cs and not self.spec.iq:
                cs_buf.append(np.zeros(len(b.samples), np.float32) if tx_now else b.samples)
                cs_n += len(b.samples)
                if cs_n >= CS_BATCH:            # fewer, larger pushes: each one hands the GIL around
                    x = np.concatenate(cs_buf)
                    cs_buf.clear(); cs_n = 0
                    for p in list(self._cs.values()):
                        try:
                            p.push(x)
                        except Exception:       # carrier sense must never stop the meter / spectrum
                            pass
            acc["pk"] = max(acc["pk"], b.peak)
            acc["ss"] += float(np.vdot(b.samples, b.samples).real)   # |x|^2, real or I/Q
            acc["n"] += len(b.samples)
            idx, cols = stft.feed(b.samples, b.index)
            if len(cols):
                if not pend_index:
                    pend_index.append(idx)
                pend_cols.append(cols)
                pend_tx.append(np.full(len(cols), b.tx_active))
            now = time.monotonic()
            if now - last >= 1.0 / LEVEL_HZ:
                last = now
                flush()
