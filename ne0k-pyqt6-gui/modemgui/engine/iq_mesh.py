# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Hub & spoke mesh with a PHY seam: the MAC knows nothing about DSP, the I/Q complex modem plugs in below it.

The existing mesh code (mesh_node / mesh_rx / ofdm_announce / hub_mac) is audio and simple-OFDM all the way down: bursts
are found by an RMS gate, keyed up with a tone, decoded with ofdm_handshake's try_decode_*.  This module is the
DSP-agnostic part, written against the small ``Phy`` interface below, plus ``IqPhy``, the adapter for ``IqLink``
(complex-baseband OFDM on an ``iq:`` device: GNU Radio medium, SDR, loopback).  Another PHY (the audio OfdmLink, CSS)
only has to implement the same eight calls.

The network is one shared half-duplex channel, one hub (``hub``), every other member a client.  Clients never key up on
their own initiative: everything they send answers the hub.  Per client the hub runs

    TRAIN   hub: K_TRAIN(c), then the pairwise probe -> BAT exchange (Phy.train, hub = initiator).  The tables are kept per
            client; before every exchange with c the hub switches the PHY to them (Phy.use).
    POLL    K_POLL(c); c answers K_DATA (a page follows, sent reliably) or K_NONE.  A page for another client is queued at the
            hub and forwarded in that client's turn (station -> station through the hub); a page to 0xF reaches everyone.
    PAGES   the hub's own and forwarded pages for c: K_PAGE(c) + one reliable message each, then K_END(c).

Everything on the control plane (K_*) is a short message at the base table that every station can decode; only the station
it names acts on it.  Every other station is ``muted`` (Phy.window(False)): it answers no ARQ poll and stores no chunk for
traffic that is not its own, and it is silent anyway, so the hub's exchange with one client is a clean pair.  A client that
misses ``miss_limit`` polls is dropped and retrained; one that forgot its tables answers K_NONE with the retrain flag.

Page header (inside the reliable message): [origin u8][destination u8, 0xF = all][page id u8] + data.
"""
from __future__ import annotations

import collections
import struct
import threading
import time
from typing import Callable

MESH_MAGIC = b"IQH1"
K_BEACON, K_TRAIN, K_POLL, K_NONE, K_DATA, K_PAGE, K_END = range(7)
K_NAMES = ("BEACON", "TRAIN", "POLL", "NONE", "DATA", "PAGE", "END")
BROADCAST = 0xF
F_RETRAIN = 1                       # K_NONE flag: I hold no tables for you, train me
ENV = struct.Struct(">BBB")         # kind, src, dst
PAGE_HDR = 3
MAX_PAGE_TRIES = 3


class Phy:
    """What the mesh MAC needs from a PHY.  All calls block; times are seconds."""

    def ctl_send(self, data: bytes) -> None:
        """Broadcast a short control message every station can decode (base table); returns when it has aired."""
        raise NotImplementedError

    def ctl_recv(self, timeout: float) -> bytes | None:
        """The next control message heard, or None."""
        raise NotImplementedError

    def train(self, peer: int, initiator: bool, timeout: float):
        """Pairwise training (probe -> table exchange) with ``peer``; an opaque state for ``use``, or None."""
        raise NotImplementedError

    def use(self, peer: int, state) -> None:
        """Switch to the tables ``train`` returned for ``peer``."""
        raise NotImplementedError

    def page_send(self, data: bytes, timeout: float) -> bool:
        """Reliable one-message transfer to the peer in use."""
        raise NotImplementedError

    def page_recv(self, timeout: float) -> bytes | None:
        raise NotImplementedError

    def page_reset(self) -> list[bytes]:
        """A new sender is about to be heard: forget partial transfers.  Returns whole pages that arrived but were never
        asked for (the control message announcing them was lost): the MAC delivers them rather than drop them."""
        return []

    def window(self, on: bool) -> None:
        """on: this station takes part in the exchange running now; off: it ignores everyone else's."""

    def settle(self) -> None:
        """After a transfer: keep answering the peer's polls a moment (its last acknowledgement may be lost)."""


def pack_env(kind: int, src: int, dst: int, args: bytes = b"") -> bytes:
    return ENV.pack(kind, src & 0xFF, dst & 0xFF) + args


def unpack_env(b: bytes):
    if len(b) < ENV.size or b[0] > K_END:
        return None
    k, s, d = ENV.unpack(b[:ENV.size])
    return k, s, d, b[ENV.size:]


class StarMesh:
    def __init__(self, phy: Phy, me: int, hub: int, members: list[int], *, log: Callable[[str], None] = lambda m: None,
                 on_data: Callable[[int, bytes], None] | None = None, train_s: float = 45.0, reply_s: float = 25.0,
                 page_s: float = 180.0, cycle_s: float = 0.5, retrain_s: float = 6.0, miss_limit: int = 3,
                 train_gap_s: float = 1.0) -> None:
        self.phy, self.me, self.hub, self.log, self.on_data = phy, me, hub, log, on_data
        self.members = sorted(set(members) | {me, hub})
        self.clients = [m for m in self.members if m != hub]
        self.train_s, self.reply_s, self.page_s = train_s, reply_s, page_s
        self.cycle_s, self.retrain_s, self.miss_limit, self.train_gap_s = cycle_s, retrain_s, miss_limit, train_gap_s
        self.is_hub = me == hub
        self.state: dict[int, object] = {}          # hub: client -> PHY tables; client: {hub: tables}
        self.misses: dict[int, int] = collections.defaultdict(int)
        self.next_train: dict[int, float] = {}
        self.out: dict[int, collections.deque] = collections.defaultdict(collections.deque)   # hub: per client; client: [hub]
        self.lock = threading.Lock()
        self._pid = 0
        self.stats = collections.Counter()
        self.sent_ok: list[tuple[int, int, bool]] = []                      # (dst, page id, ok) of pages we originated
        self._stop = threading.Event()
        self._th: threading.Thread | None = None
        self.up = threading.Event()                  # client: trained with the hub; hub: at least one client trained

    # -- lifecycle ------------------------------------------------------------

    def start(self) -> "StarMesh":
        self._stop.clear()
        self._th = threading.Thread(target=self._run_hub if self.is_hub else self._run_client, name="iq-mesh", daemon=True)
        self._th.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._th:
            self._th.join(10.0)

    # -- pages -----------------------------------------------------------------

    def send(self, dst: int, data: bytes) -> int:
        """Queue a page for ``dst`` (0xF = everyone); it goes out in this station's next turn.  Returns the page id."""
        with self.lock:
            self._pid = (self._pid + 1) & 0xFF
            blob = bytes([self.me, dst & 0xFF, self._pid]) + bytes(data)
            if self.is_hub:
                self._route(blob, local=True)
            else:
                self.out[self.hub].append([blob, 0])
            return self._pid

    def _route(self, blob: bytes, local: bool = False) -> None:
        """Hub: a page just arrived (or was made here): deliver it here and/or queue it for its destination."""
        origin, dst = blob[0], blob[1]
        if dst in (self.me, BROADCAST) and not local:
            self._deliver(origin, blob[PAGE_HDR:])
        if dst == BROADCAST:
            for c in self.clients:
                if c != origin:
                    self.out[c].append([blob, 0])
        elif dst != self.me:
            if dst in self.clients:
                self.out[dst].append([blob, 0])
            else:
                self.stats["page_unroutable"] += 1
                self.log(f"page from {origin} to unknown station {dst}: dropped")

    def _deliver(self, origin: int, data: bytes) -> None:
        self.stats["pages_in"] += 1
        if self.on_data:
            try:
                self.on_data(origin, data)
            except Exception as e:             # pragma: no cover - a host callback never kills the MAC
                self.log(f"on_data raised {type(e).__name__}: {e}")

    def _late(self, pages: list[bytes]) -> None:
        """Pages the PHY held that no announcement claimed: route (hub) or deliver (client) them now."""
        for blob in pages or []:
            if len(blob) < PAGE_HDR:
                continue
            self.stats["pages_late"] += 1
            if self.is_hub:
                with self.lock:
                    self._route(blob)
            else:
                self._deliver(blob[0], blob[PAGE_HDR:])

    # -- control messages -------------------------------------------------------

    def _ctl(self, kind: int, dst: int, args: bytes = b"") -> None:
        self.stats["ctl_" + K_NAMES[kind].lower()] += 1
        self.phy.ctl_send(pack_env(kind, self.me, dst, args))

    def _env(self, timeout: float, src: int | None = None):
        """Next control message addressed to us (or broadcast), from ``src`` when given; None on timeout."""
        end = time.monotonic() + timeout
        while not self._stop.is_set():
            left = end - time.monotonic()
            if left <= 0:
                return None
            raw = self.phy.ctl_recv(min(left, 2.0))
            e = unpack_env(raw) if raw else None
            if e is None:
                continue
            k, s, d, a = e
            if d not in (self.me, BROADCAST) or (src is not None and s != src):
                continue
            return k, s, d, a
        return None

    # -- hub -----------------------------------------------------------------------

    def _run_hub(self) -> None:
        self.log(f"hub {self.me}: clients {self.clients}")
        while not self._stop.is_set():
            for c in self.clients:
                if self._stop.is_set():
                    return
                if c not in self.state:
                    if time.monotonic() < self.next_train.get(c, 0.0):
                        continue
                    if not self._train(c):
                        self.next_train[c] = time.monotonic() + self.retrain_s
                        continue
                self._service(c)
            self._stop.wait(self.cycle_s)

    def _train(self, c: int) -> bool:
        self.phy.window(True)
        self._ctl(K_TRAIN, c)
        time.sleep(self.train_gap_s)                  # the client starts its responder on hearing this
        st = self.phy.train(c, True, self.train_s)
        if st is None:
            self.log(f"hub: training with {c} failed")
            self.stats["train_fail"] += 1
            return False
        self.state[c] = st
        self.misses[c] = 0
        self.up.set()
        self.stats["trained"] += 1
        self.log(f"hub: trained {c}")
        return True

    def _drop(self, c: int, why: str) -> None:
        self.state.pop(c, None)
        self.next_train[c] = time.monotonic() + self.retrain_s
        self.stats["dropped"] += 1
        self.log(f"hub: dropped {c} ({why})")

    def _service(self, c: int) -> None:
        self.phy.use(c, self.state[c])
        self._late(self.phy.page_reset())
        self._ctl(K_POLL, c)
        e = self._env(self.reply_s, src=c)
        if e is None:
            self.misses[c] += 1
            self.stats["poll_miss"] += 1
            if self.misses[c] >= self.miss_limit:
                self._drop(c, "missed %d polls" % self.misses[c])
            return
        self.misses[c] = 0
        kind, _s, _d, args = e
        if kind == K_NONE and args[:1] == bytes([F_RETRAIN]):
            self._drop(c, "asked for retraining")
            return
        while kind == K_DATA:                          # the client's pages, each announced, then K_NONE
            blob = self.phy.page_recv(self.page_s)
            if blob and len(blob) >= PAGE_HDR:
                with self.lock:
                    self._route(blob)
                self.stats["pages_from_clients"] += 1
            else:
                self.stats["page_lost_in"] += 1
                self.log(f"hub: page from {c} did not arrive")
            e = self._env(self.reply_s, src=c)
            kind = e[0] if e else K_NONE
        self._late(self.phy.page_reset())
        sent = 0
        while sent < 4:
            with self.lock:
                item = self.out[c][0] if self.out[c] else None
            if item is None:
                break
            self._ctl(K_PAGE, c)
            ok = self.phy.page_send(item[0], self.page_s)
            with self.lock:
                item[1] += 1
                if ok or item[1] >= MAX_PAGE_TRIES:
                    self.out[c].popleft()
                    if item[0][0] == self.me:
                        self.sent_ok.append((c, item[0][2], ok))
            self.stats["pages_out" if ok else "page_lost_out"] += 1
            if not ok:
                break
            sent += 1
        self._ctl(K_END, c)
        self.phy.settle()

    # -- client ----------------------------------------------------------------------

    def _run_client(self) -> None:
        self.phy.window(False)
        self.log(f"client {self.me}: hub {self.hub}")
        while not self._stop.is_set():
            e = self._env(2.0, src=self.hub)
            if e is None:
                continue
            kind = e[0]
            if kind == K_TRAIN:
                self._c_train()
            elif kind == K_POLL:
                self._c_turn()

    def _c_train(self) -> None:
        self.phy.window(True)
        try:
            st = self.phy.train(self.hub, False, self.train_s)
        finally:
            self.phy.window(False)
        if st is not None:
            self.state[self.hub] = st
            self.phy.use(self.hub, st)
            self.up.set()
            self.stats["trained"] += 1
            self.log("client: trained with the hub")
        else:
            self.stats["train_fail"] += 1

    def _c_turn(self) -> None:
        self.phy.window(True)
        try:
            if self.hub not in self.state:
                self._ctl(K_NONE, self.hub, bytes([F_RETRAIN]))
                return
            self.phy.use(self.hub, self.state[self.hub])
            self._late(self.phy.page_reset())
            sent = 0
            while sent < 4:
                with self.lock:
                    item = self.out[self.hub][0] if self.out[self.hub] else None
                if item is None:
                    break
                self._ctl(K_DATA, self.hub)
                ok = self.phy.page_send(item[0], self.page_s)
                with self.lock:
                    item[1] += 1
                    if ok or item[1] >= MAX_PAGE_TRIES:
                        self.out[self.hub].popleft()
                        self.sent_ok.append((item[0][1], item[0][2], ok))
                self.stats["pages_out" if ok else "page_lost_out"] += 1
                sent += 1
                if not ok:
                    break
            self._ctl(K_NONE, self.hub)                # end of our pages
            while not self._stop.is_set():
                e = self._env(self.page_s + self.reply_s, src=self.hub)
                if e is None or e[0] == K_END:
                    break
                if e[0] == K_PAGE:
                    blob = self.phy.page_recv(self.page_s)
                    if blob and len(blob) >= PAGE_HDR:
                        self._deliver(blob[0], blob[PAGE_HDR:])
                    else:
                        self.stats["page_lost_in"] += 1
            self.phy.settle()
        finally:
            self.phy.window(False)


class IqPhy(Phy):
    """``Phy`` on an ``IqLink``: control = base-table messages with MESH_MAGIC, training = IqLink.negotiate, pages =
    send_reliable / receive_reliable, window = IqLink.mute."""

    def __init__(self, link, log: Callable[[str], None] = lambda m: None) -> None:
        self.link, self.log = link, log
        self.since = link.rx_now()
        self._seen: collections.deque = collections.deque(maxlen=16)   # (frame seq, body) of messages already returned

    def ctl_send(self, data: bytes) -> None:
        lk = self.link
        lk.send_message(data, magic=MESH_MAGIC, mod=lk.base, repeat_s=lk._ctl_repeat())
        lk.wait_tx(60.0)

    def ctl_recv(self, timeout: float) -> bytes | None:
        lk = self.link
        end = time.monotonic() + timeout
        while True:
            data, _why, first = lk.receive_msg(MESH_MAGIC, max(timeout, 4.0), since=self.since)
            if first is None:
                return None
            self.since = first.index + 1               # a header we could not complete is skipped, not retried forever
            if data is not None:
                key = (first.seq, data)
                if key in self._seen:                   # the link airs control messages twice (ctl_repeat_s): same seq
                    continue
                self._seen.append(key)
                return data
            if time.monotonic() >= end:
                return None

    def train(self, peer: int, initiator: bool, timeout: float):
        r = self.link.negotiate(initiator, timeout=timeout, retry_s=3.0, log=self.log)
        self.since = self.link.rx_now()
        if not r.get("ok"):
            return None
        return {"tx_bat": r["tx_bat"], "rx_bat": r["rx_bat"], "far_snr_db": r.get("far_snr_db")}

    def use(self, peer: int, state) -> None:
        lk = self.link
        lk.set_tx_bat(state["tx_bat"])
        lk.set_rx_tables(([state["rx_bat"]] if state.get("rx_bat") else []) + [lk.base.bat])

    def page_send(self, data: bytes, timeout: float) -> bool:
        r = self.link.send_reliable(data, deadline=time.monotonic() + timeout)
        return bool(r.get("ok"))

    def page_recv(self, timeout: float) -> bytes | None:
        return self.link.receive_reliable(timeout)

    def page_reset(self) -> list[bytes]:
        left = []
        while True:
            try:
                left.append(self.link.messages.popleft())
            except IndexError:
                break
        self.link.arq_reset()
        return left

    def window(self, on: bool) -> None:
        self.link.mute = not on

    def settle(self) -> None:
        self.link.linger(10.0)


class LoopPhy(Phy):
    """In-memory PHY for the MAC selftest: no DSP.  One shared ``bus`` (a dict); control messages go to every station, a
    page only to the station the sender ``use``s, training rendezvouses the two ends."""

    def __init__(self, bus: dict, me: int) -> None:
        self.bus, self.me = bus, me
        self.ctl = collections.deque()
        self.pages = collections.deque()
        self.cv = threading.Condition()
        self.peer: int | None = None
        self.on = False
        bus.setdefault("nodes", {})[me] = self
        self.fail_train: set[int] = set()

    def ctl_send(self, data: bytes) -> None:
        for n, p in self.bus["nodes"].items():
            if n != self.me:
                with p.cv:
                    p.ctl.append(data)
                    p.cv.notify_all()
        time.sleep(0.01)

    def ctl_recv(self, timeout: float):
        with self.cv:
            if not self.ctl:
                self.cv.wait(timeout)
            return self.ctl.popleft() if self.ctl else None

    def train(self, peer: int, initiator: bool, timeout: float):
        if peer in self.fail_train:
            return None
        key = tuple(sorted((self.me, peer)))
        ev = self.bus.setdefault("train", {}).setdefault(key, threading.Barrier(2))
        try:
            ev.wait(timeout)
        except threading.BrokenBarrierError:
            ev.reset()
            return None
        return {"peer": peer}

    def use(self, peer: int, state) -> None:
        self.peer = peer

    def page_send(self, data: bytes, timeout: float) -> bool:
        p = self.bus["nodes"][self.peer]
        if not p.on:
            return False                              # the receiver is muted: nobody answers the poll
        with p.cv:
            p.pages.append(data)
            p.cv.notify_all()
        return True

    def page_recv(self, timeout: float):
        with self.cv:
            if not self.pages:
                self.cv.wait(timeout)
            return self.pages.popleft() if self.pages else None

    def page_reset(self) -> list[bytes]:
        with self.cv:
            left = list(self.pages)
            self.pages.clear()
        return left

    def window(self, on: bool) -> None:
        self.on = on


def selftest() -> int:
    bus: dict = {}
    got: dict[int, list] = {1: [], 2: [], 3: [], 4: []}
    nodes = {}
    for n in (1, 2, 3, 4):
        phy = LoopPhy(bus, n)
        nodes[n] = StarMesh(phy, n, 1, [1, 2, 3, 4], on_data=lambda o, d, n=n: got[n].append((o, d)),
                            train_s=5, reply_s=3, page_s=3, cycle_s=0.02, retrain_s=0.2, train_gap_s=0.05)
    nodes[1].phy.on = True
    for n in (2, 3, 4):
        nodes[n].phy.on = False
    for n in (2, 3, 4, 1):
        nodes[n].start()
    nodes[2].send(1, b"to hub")
    nodes[2].send(3, b"relay 2->3")
    nodes[3].send(2, b"relay 3->2")
    nodes[1].send(4, b"hub->4")
    nodes[4].send(BROADCAST, b"hello all")
    end = time.monotonic() + 15
    want = {1: {(2, b"to hub"), (4, b"hello all")}, 2: {(3, b"relay 3->2"), (4, b"hello all")},
            3: {(2, b"relay 2->3"), (4, b"hello all")}, 4: {(1, b"hub->4")}}
    while time.monotonic() < end and any(set(got[n]) != w for n, w in want.items()):
        time.sleep(0.05)
    for m in nodes.values():
        m.stop()
    for n, w in want.items():
        assert set(got[n]) == w, (n, got[n], w)
    assert all(nodes[n].up.is_set() for n in nodes)
    # a client that cannot be trained is retried and does not block the others; a client that forgot its tables is retrained
    bus2: dict = {}
    got2: list = []
    a = LoopPhy(bus2, 1); b = LoopPhy(bus2, 2); c = LoopPhy(bus2, 3)
    a.fail_train = {2}
    h = StarMesh(a, 1, 1, [1, 2, 3], train_s=1, reply_s=1, page_s=1, cycle_s=0.02, retrain_s=0.2, train_gap_s=0.05)
    m3 = StarMesh(c, 3, 1, [1, 2, 3], on_data=lambda o, d: got2.append((o, d)), train_s=1, reply_s=1, page_s=1)
    a.on = True
    h.start(); m3.start()
    h.send(3, b"x")
    for _ in range(100):
        if got2:
            break
        time.sleep(0.05)
    assert got2 == [(1, b"x")] and h.stats["train_fail"] >= 1 and 2 not in h.state
    m3.state.clear()                                  # forgot its tables
    h.send(3, b"y")
    for _ in range(200):
        if len(got2) > 1:
            break
        time.sleep(0.05)
    h.stop(); m3.stop()
    assert got2[-1] == (1, b"y") and h.stats["dropped"] >= 1, (got2, dict(h.stats))
    assert unpack_env(pack_env(K_POLL, 1, 2, b"z")) == (K_POLL, 1, 2, b"z") and unpack_env(b"\xff\0\0") is None
    print("iq_mesh selftest OK")
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(selftest())
