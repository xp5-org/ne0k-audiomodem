# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Point-to-point OFDM: the window's link for general.topology p2p with general.modem ofdm_only.

general.modem picks the PHY and general.topology picks mesh or not; the two are independent.  A p2p pair needs no
mesh (no announce round, beacons, shared mesh receiver or MAC), so this runs ONE plain :class:`OfdmLink` to the peer
on the OFDM settings as they are -- mode = general.link_type (half / oneway / stream / full / arq), role and sender
from Modem -- the link the CLI's ``serial --modem ofdm`` and the c89 build run.  Before 2026-11-22 the window built
a MeshNode for p2p too, which forced mode "arq" (or one "full" link) whatever link_type said.

Like MeshNode for p2p it is trained from power-on: the link starts at once (initiator probes, responder listens),
and a keeper replaces it when it has failed or closed.  The window drives it through the same few calls it uses on
a MeshNode: ``send(dst, data)``, ``on_data(src, data)``, ``link_states()``, ``handle(ev)``, ``start`` / ``stop``.
"""
from __future__ import annotations

import dataclasses
import threading

from .modemcfg import OfdmConfig
from .ofdm_link import OfdmLink


class P2pLink:
    def __init__(self, session, cfg: OfdmConfig, node_id: int, peer_id: int, log=lambda m: None) -> None:
        self.session, self.me, self.peer = session, node_id, peer_id
        self.cfg = dataclasses.replace(cfg, node_id=node_id, peer_id=peer_id)
        self.log = log
        self.on_data = None                  # f(src, bytes)
        self.link: OfdmLink | None = None
        self.tx_count = self.rx_count = 0
        self.ring_dst_fn = lambda: self.peer
        self.rx_peer = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._keeper_t: threading.Thread | None = None

    # -- the one link ---------------------------------------------------------

    def _new(self) -> OfdmLink:
        lk = OfdmLink(self.session, self.cfg, log=lambda m: self.log(f"ofdm[{self.peer}] {m}"))
        lk.on_data = self._rx
        return lk

    def _ensure(self) -> OfdmLink:
        """The link to the peer, started; a new one when the last has failed or closed."""
        with self._lock:
            lk = self.link
            if lk is not None and lk.state not in ("failed", "closed"):
                return lk
            old, self.link = lk, self._new()
            lk = self.link
        if old is not None:
            old.stop()
        self.log(f"p2p link to {self.peer}: {lk.role}, {self.cfg.mode}")
        lk.start()
        return lk

    def _keeper(self) -> None:
        while not self._stop.wait(2.0):
            try:
                self._ensure()
            except Exception as e:
                self.log(f"p2p link to {self.peer}: {type(e).__name__}: {e}")

    def _rx(self, data: bytes) -> None:
        self.rx_count += 1
        self.log(f"ofdm rx {len(data)}B from {self.peer}")      # the delivery line the mesh node logs too
        if self.on_data:
            self.on_data(self.peer, data)

    # -- what the window calls ------------------------------------------------

    @property
    def state(self) -> str:
        lk = self.link
        return lk.state if lk is not None else "closed"

    def start(self) -> None:
        self._stop.clear()
        self._ensure()
        self._keeper_t = threading.Thread(target=self._keeper, name="p2p-keeper", daemon=True)
        self._keeper_t.start()

    def stop(self) -> None:
        self._stop.set()
        if self._keeper_t:
            self._keeper_t.join(5.0)
        with self._lock:
            lk, self.link = self.link, None
        if lk is not None:
            lk.stop()

    def handle(self, ev) -> None:
        """Session events: the link subscribes to the audio itself, nothing to route."""

    def send(self, dst: int, data: bytes) -> bool:
        if dst != self.peer:
            self.log(f"p2p: no link to node {dst} (the peer is {self.peer})")
            return False
        lk = self._ensure()
        if not lk.wait_settled(lk.cfg.hs_timeout_s) or not lk.up:
            self.log(f"p2p send to {dst}: link not up ({lk.fail_reason or lk.state})")
            return False
        try:
            ok = lk.send(data)
        except Exception as e:               # too long for the window, or a listen-only end of a one-way link
            self.log(f"p2p send: {type(e).__name__}: {e}")
            ok = False
        if ok:
            self.tx_count += 1
        else:
            self.log(f"OFDM to {dst} failed ({self.cfg.mode}, ofdm_only)")
        return ok

    def link_states(self) -> dict:
        lk = self.link
        return {f"{self.peer}/{self.cfg.mode}": lk.state} if lk is not None else {}

    def describe(self) -> str:
        lk = self.link
        st = lk.state if lk is not None else "none"
        cap = f", capacity {lk.capacity} B" if lk is not None and lk.up else ""
        gen = (f"; table gen tx {lk.tx_gen} / rx {lk.rx_gen}" if lk is not None and (lk.tx_gen or lk.rx_gen) else "")
        return (f"node {self.me} -> {self.peer}, OFDM only, point to point ({self.cfg.mode}, "
                f"{lk.role if lk else self.cfg.role}): link {st}{cap}; tx {self.tx_count} / rx {self.rx_count}{gen}")
