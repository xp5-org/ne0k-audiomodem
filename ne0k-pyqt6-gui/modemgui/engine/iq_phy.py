# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The complex OFDM modem as a PHY under the link modes.

CSS, real-audio OFDM and complex OFDM are modulations; mesh, point to point, hub and the rest are link modes
that sit above whichever one is in use (``MeshNode`` and the bridges).  ``MeshNode`` drives a per-peer link
object: ``start / stop / send / wait_settled / up / state / fail_reason / on_data / last_activity / cfg``.
``OfdmLink`` is that object for real audio; ``IqPeerLink`` is it for the complex modem, on one ``IqLink`` (the
node's single I/Q session) shared by every peer link:

  start()  probe -> BAT exchange with the peer (``IqLink.negotiate``), in a thread; ``up`` once it settled
  send()   one ARQ message (``IqLink.send_reliable``: POLL / STAT selective repeat); True when the peer has it
  on_data  every message the peer's ARQ delivered

One IqLink negotiates with one peer (its ``IqConfig.peer_id``), so this PHY serves point-to-point link modes.
A mesh / hub with several peers needs a table per peer on the one receiver and is not built yet.
"""
from __future__ import annotations

import threading
import time
from types import SimpleNamespace


class IqPeerLink:
    def __init__(self, iq, peer: int, requester: bool, log=lambda m: None, hs_timeout_s: float = 60.0) -> None:
        self.iq, self.peer, self.requester, self.log = iq, int(peer), bool(requester), log
        self.cfg = SimpleNamespace(peer_id=self.peer, hs_timeout_s=float(hs_timeout_s), sender="both")
        self.role = "initiator" if requester else "responder"
        self.state = "idle"                     # idle | handshake | up | failed | closed  (OfdmLink's words)
        self.fail_reason = ""
        self.last_activity = time.monotonic()
        self.on_data = None                     # f(bytes)
        self.on_state = None                    # f("up" | "failed" | ...)
        self.rx_gate = None                     # OfdmLink hooks the mesh sets; the complex PHY has no use for them
        self.shared_rx = False
        self.preset = None
        self._settled = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def up(self) -> bool:
        return self.state == "up"

    def passive_listen(self) -> bool:
        return self.state == "handshake" and not self.requester

    def wants_ack(self) -> bool:
        return False                            # the ARQ is inside send_reliable; the mesh's ACK wait is not used

    def _set(self, st: str) -> None:
        self.state = st
        if st in ("up", "failed"):
            self._settled.set()
        if self.on_state:
            try:
                self.on_state(st)
            except Exception:
                pass

    def start(self) -> None:
        self.iq.on_message = self._msg
        self._settled.clear()
        self._set("handshake")
        self._thread = threading.Thread(target=self._negotiate, name=f"iq-peer-{self.peer}", daemon=True)
        self._thread.start()

    def _negotiate(self) -> None:
        try:
            if self.iq.up:                      # settled earlier (a replaced link object): keep the tables
                self._set("up")
                return
            r = self.iq.negotiate(initiator=self.requester, timeout=self.cfg.hs_timeout_s,
                                  log=lambda m: self.log(m))
            if self.state == "closed":
                return
            if r.get("ok"):
                self.last_activity = time.monotonic()
                self.log(f"complex link up: {self.iq.bits_per_symbol} bits/symbol, rtd {r.get('rtd_s')}")
                self._set("up")
            else:
                self.fail_reason = str(r.get("why") or r.get("error") or "negotiate failed")
                self._set("failed")
        except Exception as e:
            self.fail_reason = f"{type(e).__name__}: {e}"
            self._set("failed")

    def wait_settled(self, timeout: float) -> bool:
        self._settled.wait(timeout)
        return self.up

    def _msg(self, data: bytes) -> None:
        self.last_activity = time.monotonic()
        if self.on_data:
            self.on_data(data)

    def send(self, data: bytes) -> bool:
        if not self.up:
            return False
        r = self.iq.send_reliable(bytes(data), log=self.log)
        self.last_activity = time.monotonic()
        if not r.get("ok"):
            self.fail_reason = str(r.get("why") or "")
        return bool(r.get("ok"))

    def stop(self) -> None:
        self.state = "closed"
        self._settled.set()
        if self.iq.on_message == self._msg:
            self.iq.on_message = None
