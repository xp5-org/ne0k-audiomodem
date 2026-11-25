# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""User sends on a running link: one worker hands them to ``link.send`` in order.

A send is never dropped silently.  While the destination is unknown, which in a mesh means no neighbour has been
heard yet, the message is logged and kept; it goes as soon as ``dst_fn`` names a node.  Every outcome is logged:
delivered, not delivered, failed, or discarded because the link went away with messages still waiting."""
import collections
import threading


class Outbox:
    def __init__(self, link, dst_fn, log, alive=lambda: True, on_sent=lambda n: None, poll_s: float = 0.25) -> None:
        self.link, self.dst_fn, self.log, self.alive, self.on_sent = link, dst_fn, log, alive, on_sent
        self.poll_s = poll_s
        self._q: collections.deque[bytes] = collections.deque()
        self._cv = threading.Condition()
        self._thread: threading.Thread | None = None

    def pending(self) -> int:
        with self._cv:
            return len(self._q)

    def submit(self, data: bytes) -> str:
        """Take one message; the answer says where it stands."""
        dst = self.dst_fn()
        with self._cv:
            self._q.append(bytes(data))
            waiting = len(self._q)
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._run, name="outbox", daemon=True)
                self._thread.start()
            self._cv.notify()
        if dst is None:
            msg = f"queued {len(data)} B: no mesh neighbour heard yet, sends when one is ({waiting} waiting)"
        else:
            msg = f"sending {len(data)} B to node {dst}" + (f" ({waiting} waiting)" if waiting > 1 else "")
        self.log(f"outbox: {msg}")
        return msg

    def _run(self) -> None:
        while True:
            with self._cv:
                while not self._q:
                    if not self.alive():
                        return
                    self._cv.wait(self.poll_s)
            if not self.alive():
                self._discard("the link stopped")
                return
            dst = self.dst_fn()
            if dst is None:
                with self._cv:
                    self._cv.wait(self.poll_s)
                continue
            with self._cv:
                data = self._q.popleft()
            try:
                if self.link.send(dst, data):
                    self.on_sent(len(data))
                    self.log(f"outbox: {len(data)} B delivered to node {dst}")
                else:
                    self.log(f"outbox: send of {len(data)} B to node {dst} not delivered")
            except Exception as e:
                self.log(f"outbox: send of {len(data)} B to node {dst} failed: {type(e).__name__}: {e}")

    def _discard(self, why: str) -> None:
        with self._cv:
            n, self._q = len(self._q), collections.deque()
        if n:
            self.log(f"outbox: {n} queued message(s) discarded, {why}")


def outbox_for(link, dst_fn, log, alive, on_sent) -> Outbox:
    """The one outbox of ``link``, made on first use, so every sender on that link shares its order."""
    box = getattr(link, "outbox", None)
    if box is None:
        box = link.outbox = Outbox(link, dst_fn, log, alive=alive, on_sent=on_sent)
    return box
