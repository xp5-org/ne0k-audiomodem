# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The modem's PHY, as the link modes see it.

The modem (MeshNode: mesh, point to point, hub, the serial / UDP bridges, the GUI) must not care which kind of
interface sits under it:

    AudioPhy   one real channel (``sd:`` ...): CSS and real-audio OFDM
    IqPhy      complex baseband (``sdiq:`` stereo card, ``iq:`` socket): complex OFDM

Everything that differs between them is asked of the ``Phy`` the node holds; nothing above this file tests the
session's interface kind.  A PHY says what it can do (``has_css``, ``has_duplex``, ``has_beacon``,
``one_link``, ``broadcast_carrier``), makes the per-peer link objects the node drives (``new_link``: the
``OfdmLink`` surface -- start / stop / send / wait_settled / up / state / on_data ...), refuses link modes it
cannot carry (``adapt``) and reports its own status (``describe``).
"""
from __future__ import annotations


class Phy:
    name = "?"
    has_css = True            # a CSS control plane / CSS data exist on this PHY
    has_duplex = True         # OfdmConfig.mode "full" (split sub-bands, echo cancel) is available
    has_beacon = True         # the OFDM beacon frame of the mesh exists
    one_link = False          # the node keeps ONE trained peer link and needs no shared receiver / announce round
    broadcast_carrier = True  # the UDP port can run its own continuous broadcast carrier (no node needed)

    def adapt(self, mesh):
        """The MeshConfig this PHY can carry, or ValueError saying what it cannot."""
        return mesh

    def new_link(self, node, peer: int, requester: bool):
        raise NotImplementedError

    def stop(self) -> None:
        pass

    def describe(self, node) -> str:
        return ""


class AudioPhy(Phy):
    name = "audio"

    def new_link(self, node, peer: int, requester: bool):
        return node._new_audio_link(peer, requester)


class IqPhy(Phy):
    """Complex OFDM (engine/iq_link.py) on the session's I/Q stream.  One IqLink negotiates with one peer, so the
    link modes it carries are point to point; a mesh / hub needs a bit table per peer on one receiver."""
    name = "iq"
    has_css = False
    has_duplex = False
    has_beacon = False
    one_link = True
    broadcast_carrier = False

    def __init__(self, session, cfg=None) -> None:
        import threading
        self.session, self._cfg = session, cfg
        self.link = None                     # the node's one IqLink, shared by its peer links
        self._lock = threading.Lock()

    def adapt(self, mesh):
        if mesh.announce_round or mesh.beacon or mesh.topology != "mesh":
            raise ValueError("the complex modem runs point to point so far: no mesh beacons / announce round, "
                             "no hub topologies (they need a bit table per peer on one receiver)")
        mesh.phy_mode = "ofdm_only"          # no CSS on this PHY
        return mesh

    def _shared(self, node):
        with self._lock:
            if self.link is None:
                from .iq_link import IqLink
                from .modemcfg import iq_device_cfg
                cfg = self._cfg or iq_device_cfg(self.session.spec.rate, node.me, node.ofdm_cfg.peer_id)
                self.link = IqLink(self.session, cfg).start()
            return self.link

    def new_link(self, node, peer: int, requester: bool):
        from .iq_phy import IqPeerLink
        lk = IqPeerLink(self._shared(node), peer, requester, log=lambda m, p=peer: node.log(f"cx[{p}] {m}"),
                        hs_timeout_s=node.ofdm_cfg.hs_timeout_s)
        lk.on_data = lambda d, p=peer: node._ofdm_rx(p, d)
        return lk

    def stop(self) -> None:
        with self._lock:
            lk, self.link = self.link, None
        if lk is not None:
            lk.stop()

    def describe(self, node) -> str:
        q = self.link
        st = q.stats if q is not None else {}
        states = ", ".join(f"{k} {v}" for k, v in node.link_states().items()) or "none"
        return (f"complex modem, node {node.me}, links: {states}"
                + (f"; {q.bits_per_symbol} bits/symbol, frames ok {st['frames_ok']} bad {st['frames_bad']}, "
                   f"ARQ ok {st['arq_ok']} failed {st['arq_fail']}, delivered {st['arq_delivered']}" if q is not None else "")
                + f"; tx {node.tx_count} / rx {node.rx_count}")


def phy_for(session, cfg=None) -> Phy:
    """The PHY of the session's interface (``cfg``: an explicit IqConfig for the complex one)."""
    return IqPhy(session, cfg) if session.spec.iq else AudioPhy()
