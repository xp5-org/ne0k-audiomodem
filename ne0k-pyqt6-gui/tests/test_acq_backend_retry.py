# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""The reference's libofdmacq loader keeps only a successful load.  A failed probe (one missed stat on the NFS tree)
was cached for good: every later decode in that process raised BackendUnavailable, and the mesh receiver of a node
heard nothing again."""
import time

from modemgui.engine import ofdm_link


def test_a_failed_probe_is_tried_again(monkeypatch):
    ofdm_link._imports()
    import cbackend
    import ofdm_acq_c as A
    b = A._backend()
    real = b.probe
    monkeypatch.setattr(A, "_LIB", {})
    monkeypatch.setattr(A, "_FAILED", {})
    monkeypatch.setattr(b, "probe", lambda: dict(real(), ok=False, reason="simulated stat miss"))
    assert not A.available()
    try:
        A.require()
        raise AssertionError("require() did not raise")
    except cbackend.BackendUnavailable as e:
        assert str(e) == "simulated stat miss"          # the failed probe's own reason, not a fresh one's None
    monkeypatch.setattr(b, "probe", real)
    if not real()["ok"]:
        return                                          # no library on this host: nothing to load on the retry
    assert not A.available()                            # inside the retry window
    A._FAILED[b.key] = (time.monotonic() - A._RETRY_S - 1.0, "old")
    assert A.available() and A._LIB[b.key] is not None
