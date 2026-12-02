# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Ham mode: station ID audio (CW, binary ASCII) and the two timers."""
import time

import numpy as np
import pytest

from modemgui.audio import Registry
from modemgui.engine import Session
from modemgui.engine.ident import (MORSE, Identifier, ascii_audio, cw_audio, decode_ascii, id_text)
from modemgui.engine.modemcfg import HamConfig, describe

FS = 48000


def _cw_decode(pcm: np.ndarray, wpm: float) -> str:
    """Key the envelope, then read dots/dashes/gaps by length."""
    dot = 1.2 / wpm * FS
    on = np.convolve(np.abs(pcm), np.ones(int(dot / 4)) / (dot / 4), "same") > 0.05
    edges = np.flatnonzero(np.diff(on.astype(int))) + 1
    runs = np.diff(np.concatenate([[0], edges, [len(on)]]))
    state = bool(on[0]); out = ""; code = ""
    inv = {v: k for k, v in MORSE.items()}
    for i, r in enumerate(runs):
        if state:
            code += "." if r < 2 * dot else "-"
        elif i and r >= 2 * dot:
            out += inv.get(code, "?"); code = ""
            if r >= 5 * dot:
                out += " "
        state = not state
    return (out + inv.get(code, "?")) if code else out


def test_every_ham_field_is_described():
    for d in describe(HamConfig):
        assert d["label"] and d["group"], d["name"]


def test_cw_carries_the_callsign():
    pcm = cw_audio(id_text("n0call"), FS, 15, 800, 0.3)
    assert _cw_decode(pcm, 15) == "DE N0CALL"
    assert np.max(np.abs(pcm)) <= 0.3 + 1e-6


@pytest.mark.parametrize("baud", [110.0, 300.0, 600.0])
def test_binary_ascii_round_trip(baud):
    pcm = ascii_audio("w1aw/p", FS, baud, 0.3)
    assert decode_ascii(pcm, FS, baud) == "DE W1AW/P"
    noisy = pcm + np.random.default_rng(1).normal(0, 0.05, len(pcm)).astype(np.float32)
    assert decode_ascii(noisy, FS, baud) == "DE W1AW/P"


class _S:
    class spec:
        rate = FS


def _ident(**kw):
    return Identifier(_S(), HamConfig(enabled=True, callsign="N0CALL", **kw))


def test_disabled_or_no_callsign_leaves_frames_alone():
    x = np.ones(1000, np.float32)
    assert Identifier(_S(), HamConfig()).wrap(x) is x
    assert Identifier(_S(), HamConfig(enabled=True, callsign="  ")).wrap(x) is x


def test_interval_timer_ascii_goes_in_front_cw_goes_behind():
    x = np.full(FS, 0.5, np.float32)
    a = _ident(id_mode="ascii", id_interval_s=60)
    out = a.wrap(x)                                 # first frame of the session is an ID
    assert len(out) > len(x) and np.array_equal(out[-len(x):], x)
    assert decode_ascii(out[:-len(x)], FS, 300.0) == "DE N0CALL"
    assert a.wrap(x) is x                           # inside the interval: untouched

    c = _ident(id_mode="cw", id_interval_s=60)
    out = c.wrap(x)
    assert np.array_equal(out[:len(x)], x) and len(out) > len(x) + int(1.5 * FS)
    assert not np.any(out[len(x):len(x) + int(1.4 * FS)])      # the gap

    b = _ident(id_mode="both", id_interval_s=60)
    assert len(b.wrap(x)) > len(out)


def test_interval_elapses_and_ids_again():
    i = _ident(id_mode="cw", id_interval_s=10)
    x = np.zeros(100, np.float32)
    i.wrap(x)
    assert i.wrap(x) is x
    i._last_id -= 11
    assert len(i.wrap(x)) > len(x)
    assert len(i.sent) == 2


def test_frames_inside_the_interval_owe_no_id():
    """The first frame IDs and starts the id_interval_s timer; later frames inside it, carried or timed (inline=False),
    owe nothing: no end-of-transmission ID follows them."""
    s = Session(Registry(), FS, 1024)
    s.ident.cfg = HamConfig(enabled=True, callsign="N0CALL", id_mode="cw", id_interval_s=3600,
                            id_end_delay_s=1.0, cw_wpm=30)
    s.open("loop:id", "loop:id")
    try:
        frame = np.sin(np.arange(FS // 2) * 0.2).astype(np.float32) * 0.5
        s.play(frame)                               # first frame: ID rides with it
        s.play(frame)
        s.play(frame, ident=False)
        time.sleep(3.0)
        assert [r for _, _, r in s.ident.sent] == ["interval"]
    finally:
        s.close()


def test_near_the_mark_the_id_goes_first():
    """A transmission that would end within ID_MARGIN_S of the interval mark (or past it) needs the ID first."""
    from modemgui.engine.ident import ID_MARGIN_S
    i = _ident(id_mode="cw", id_interval_s=600)
    x = np.zeros(FS, np.float32)
    assert i.due() and len(i.wrap(x)) > len(x)      # the start
    assert not i.due(1.0) and i.wrap(x) is x
    i._last_id -= 600 - ID_MARGIN_S - 5             # 5 s before the margin: a 1 s burst is fine, a 10 s one is not
    assert not i.due(1.0) and i.due(10.0)
    assert len(i.wrap(np.zeros(10 * FS, np.float32))) > 10 * FS


def test_a_due_id_on_a_timed_burst_is_sent_on_its_own_after_it():
    """A due ID that a timed burst (inline=False) could not carry is owed; timer 2 sends it once the line is quiet."""
    s = Session(Registry(), FS, 1024)
    s.ident.cfg = HamConfig(enabled=True, callsign="N0CALL", id_mode="cw", id_interval_s=3600,
                            id_end_delay_s=1.0, cw_wpm=30)
    s.open("loop:idt", "loop:idt")
    try:
        s.play(np.zeros(FS // 10, np.float32), ident=False)      # nothing sent yet: the ID is due, and owed
        t0 = time.monotonic()
        while not s.ident.sent and time.monotonic() - t0 < 10:
            time.sleep(0.05)
        assert [r for _, _, r in s.ident.sent] == ["end of transmission"]
        assert time.monotonic() - t0 >= 0.9            # waited out the quiet time
        time.sleep(2.0)
        assert len(s.ident.sent) == 1                # nothing more owed
    finally:
        s.close()


def test_end_timer_off_when_zero():
    s = Session(Registry(), FS, 1024)
    s.ident.cfg = HamConfig(enabled=True, callsign="N0CALL", id_interval_s=3600, id_end_delay_s=0)
    s.open("loop:id0", "loop:id0")
    try:
        f = np.zeros(2000, np.float32)
        s.play(f); s.play(f)
        time.sleep(1.5)
        assert len(s.ident.sent) == 1
    finally:
        s.close()


def test_send_now_needs_a_callsign():
    s = Session(Registry(), FS, 1024)
    s.open("loop:idn", "loop:idn")
    try:
        with pytest.raises(ValueError):
            s.ident.send_now()
        s.ident.cfg = HamConfig(enabled=True, callsign="K1ABC", id_mode="ascii")
        assert s.ident.send_now() > 0.5
    finally:
        s.close()


@pytest.mark.parametrize("mode,kind", [("ascii", "ascii"), ("cw", "cw")])
def test_css_link_hears_the_id_and_still_decodes_the_frame(mode, kind):
    """ID rides with a real CSS frame through a loop device; RX takes the ID burst as an ID (not
    an error) and decodes the frame that follows/precedes it."""
    from modemgui.engine.css_link import CssLink
    from modemgui.engine.events import Decoded
    from modemgui.engine.modemcfg import CssConfig
    s = Session(Registry(), FS, 1024)
    s.ident.cfg = HamConfig(enabled=True, callsign="N0CALL", id_mode=mode, id_end_delay_s=0)
    lg: list[str] = []
    s.open("loop:idcss", "loop:idcss")
    link = CssLink(s, CssConfig(symbol_dur=0.05, hear_own=True), log=lg.append)
    link.start()
    got: list = []
    try:
        link.send("hi")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60:
            got += s.drain()
            if any(isinstance(e, Decoded) for e in got) and s.ident.heard:
                break
            time.sleep(0.2)
    finally:
        link.stop(); s.close()
    dec = [e for e in got if isinstance(e, Decoded)]
    assert dec and dec[0].text == "hi" and dec[0].ok, lg
    assert s.ident.heard and s.ident.heard[0][1:] == (kind, "DE N0CALL"), (s.ident.heard, lg)
    assert not any("no frames decoded" in m for m in lg)


def test_keyup_tone_is_not_an_id():
    """The OFDM keyup lead (1 kHz) alone, or two of them beating on a shared line, used to decode as E/T strings."""
    from modemgui.engine.ident import KEYUP_TONE_HZ, heard_ident
    fs = 48000
    t = np.arange(int(2.0 * fs)) / fs
    one = 0.3 * np.sin(2 * np.pi * KEYUP_TONE_HZ * t)
    beat = one + 0.3 * np.sin(2 * np.pi * (KEYUP_TONE_HZ + 3.0) * t)
    for x in (one, beat, np.concatenate([np.zeros(fs // 2), one[: fs // 3], np.zeros(fs // 2)])):
        assert heard_ident(x.astype(np.float32), fs, tone_hz=800.0) is None
        assert heard_ident(x.astype(np.float32), fs) is None
    cw = cw_audio(id_text("CEC6U"), fs, 15.0, 800.0, 0.3)
    assert heard_ident(cw, fs, tone_hz=800.0) == ("cw", "DE CEC6U")


def test_same_id_through_several_listeners_is_logged_once():
    from modemgui.engine.ident import Identifier
    lines = []
    idt = Identifier(None, HamConfig(enabled=True, callsign="6Z8CC"), log=lines.append)
    cw = cw_audio(id_text("CEMER"), 48000, 15.0, 800.0, 0.3)
    assert idt.note_heard(cw, 48000) and idt.note_heard(cw, 48000)
    assert len(idt.heard) == 1 and lines == ["ident heard (cw): DE CEMER"]


def test_announce_hears_an_id_glued_to_its_frame():
    """The start-of-session ID runs into the announce's keyup with less than the burst-ending quiet between."""
    from modemgui.engine.ident import KEYUP_TONE_HZ, heard_ident
    from modemgui.engine.ofdm_announce import _before_keyup
    fs = 48000
    cw = cw_audio(id_text("CEMER"), fs, 15.0, 800.0, 0.3)
    rng = np.random.default_rng(1)
    burst = np.concatenate([np.zeros(fs // 2), cw, np.zeros(int(0.4 * fs)),
                            0.3 * np.sin(2 * np.pi * KEYUP_TONE_HZ * np.arange(2 * fs) / fs),
                            0.1 * rng.standard_normal(5 * fs)]).astype(np.float32)
    assert heard_ident(_before_keyup(burst, fs), fs, tone_hz=800.0) == ("cw", "DE CEMER")


def test_a_click_at_the_end_does_not_turn_the_id_into_dashes():
    """Seen live: the first 4 ms of the next keyup tone at the end of the ID set the dot length -> 'T T T ... E'."""
    from modemgui.engine.ident import heard_ident
    fs = 48000
    cw = cw_audio(id_text("QKRE0"), fs, 15.0, 800.0, 0.3)
    blip = 0.3 * np.sin(2 * np.pi * 800.0 * np.arange(int(0.004 * fs)) / fs)
    x = np.concatenate([cw, np.zeros(int(0.3 * fs)), blip]).astype(np.float32)
    assert heard_ident(x, fs, tone_hz=800.0) == ("cw", "DE QKRE0")


def _g711_leg(x: np.ndarray) -> np.ndarray:
    """48 kHz -> 8 kHz mu-law -> 48 kHz, the SIP conference leg (band-limited, so the keying edges ring)."""
    t = np.arange(191) - 95
    h = np.sinc(2 * 3600.0 / FS * t) * np.hamming(191)
    h /= h.sum()
    y = np.convolve(x.astype(np.float64), h, "same")[::6]
    c = np.round(np.sign(y) * np.log1p(255 * np.minimum(np.abs(y), 1)) / np.log1p(255) * 127) / 127
    up = np.zeros(len(y) * 6)
    up[::6] = np.sign(c) * (256 ** np.abs(c) - 1) / 255 * 6
    return np.convolve(up, h, "same").astype(np.float32)


@pytest.mark.parametrize("wpm", [12.0, 15.0, 20.0, 30.0])
def test_heard_cw_id_reads_back(wpm):
    from modemgui.engine.ident import heard_ident
    pcm = _g711_leg(cw_audio(id_text("ktq4u"), FS, wpm, 800, 0.3))
    assert heard_ident(pcm, FS, tone_hz=800.0) == ("cw", "DE KTQ4U")


def test_heard_cw_id_survives_a_jitter_buffer_insert_inside_an_element():
    # 5071: the conference's jitter buffer put ~1026 samples of silence into a dot of node A's ID; node C
    # took the 15 ms stub after the gap for the dot length and read "T T T T T N T T ..."
    from modemgui.engine.ident import heard_ident
    rx = _g711_leg(cw_audio(id_text("ktq4u"), FS, 15, 800, 0.3))   # the insert lands after the leg
    keyed = np.flatnonzero(np.abs(rx) > 0.01)
    bad = []
    # every 15 ms across the whole ID: inside dots and dashes, on their edges, inside spaces
    for at in range(int(keyed[0]), int(keyed[-1]), 720):
        for n in (1122,):
            got = heard_ident(np.concatenate([rx[:at], np.zeros(n, np.float32), rx[at:]]), FS, tone_hz=800.0)
            if got != ("cw", "DE KTQ4U"):
                bad.append((at, n, got))
    assert not bad, bad[:5]


# -- id_mode ofdm: MSG_IDENT on RobustLink at the most robust step ------------------------------------------

HAM_BAND = (200.0, 2700.0)


@pytest.mark.parametrize("call", ["N0CALL", "VK2ABC/P1234", "DL1-ABCDEFGH"])
def test_ofdm_id_frame_carries_a_12_character_callsign_through_noise(call):
    """The OFDM ID is MSG_IDENT at G = 1 on the ham band: a callsign of up to 12 characters decodes at 0 dB
    in-band SNR, with silence round it, and the end it reports is past the frame."""
    from modemgui.engine.ident import decode_ofdm_id, ofdm_id_air_s, ofdm_id_frame
    pcm = ofdm_id_frame(call, FS, HAM_BAND, 0.6)
    lo, hi = ofdm_id_air_s(FS, HAM_BAND)
    assert lo <= len(pcm) / FS <= hi <= 9.0
    rng = np.random.default_rng(len(call))
    x = np.concatenate([np.zeros(FS // 2), pcm, np.zeros(FS)])
    x = x + rng.standard_normal(len(x)) * float(np.std(pcm))
    got = decode_ofdm_id(x, FS, HAM_BAND)
    assert got is not None and got[0] == call.upper()
    assert FS // 2 + len(pcm) - FS // 4 <= got[1] <= FS // 2 + len(pcm) + FS


def test_ofdm_id_is_always_the_robust_step_and_checks_the_callsign():
    from modemgui.engine.ofdm_link import _imports
    H = _imports()[0]
    assert H.MSG_IDENT in H.HS_RL_ALWAYS_ROBUST and H._MSG_NAMES[H.MSG_IDENT] == "IDENT"
    assert H.ident_body(" vk2abc/p ") == b"VK2ABC/P"
    for bad in ("", "ABCDEFGHIJKLM", "N0 CALL", "N0CALL!"):
        with pytest.raises(ValueError):
            H.ident_body(bad)
    assert H.ident_call(b"N0CALL") == "N0CALL" and H.ident_call(b"n0call") is None and H.ident_call(b"") is None
    # a message of another type is not an ID
    from modemgui.engine.ident import decode_ofdm_id
    other = H.make_msg_audio(FS, H.MSG_BEACON, 0, b"N0CALL", HAM_BAND)
    assert decode_ofdm_id(np.concatenate([np.zeros(FS // 2), other, np.zeros(FS // 2)]), FS, HAM_BAND) is None


def test_identifier_ofdm_mode_keys_up_and_the_peer_logs_de_call():
    """Identifier in id_mode ofdm: the standalone ID is the key-up lead tone and the frame; a frame carries it in
    front, ascii_gap_s before the frame; hear_ofdm logs 'DE <CALL>' once: a second listener's copy is a duplicate."""
    from modemgui.engine.ident import after_keyup
    s = Session(Registry(), FS, 1024)
    s.keyup_tone = True                                        # off by default; this test is about the lead
    idt = Identifier(s, HamConfig(enabled=True, callsign="VK2ABC/P1234", id_mode="ofdm", id_interval_s=600))
    idt.ofdm_band = HAM_BAND
    lead = idt.ofdm()
    bare = idt.ofdm(lead=False)
    k = after_keyup(lead, FS)
    assert abs(k - (len(lead) - len(bare))) <= FS // 20 and len(lead) - len(bare) >= FS
    frame = np.full(FS, 0.1, np.float32)
    out = idt.wrap(frame)
    assert len(out) == len(lead) + int(idt.cfg.ascii_gap_s * FS) + len(frame)
    assert [m for _, m, _ in idt.sent] == ["ofdm"]
    peer, logged = Identifier(s), []
    peer.log = logged.append
    x = np.concatenate([np.zeros(FS // 4), lead, np.zeros(FS // 2)])
    assert peer.hear_ofdm(x, FS, HAM_BAND) is not None
    assert peer.hear_ofdm(x, FS, HAM_BAND) is not None        # decoded again, logged once
    assert [h[1:] for h in peer.heard] == [("ofdm", "DE VK2ABC/P1234")]
    assert logged == ["ident heard (ofdm): DE VK2ABC/P1234"]
