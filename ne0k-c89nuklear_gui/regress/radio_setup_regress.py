#!/usr/bin/env python3
"""Station radio layouts: one radio or two and more, every layout a c89 user can wire, each cell a live link.

usage: radio_setup_regress.py <ne0k-nuklear binary> [work dir] [--only CELL ...] [--group single|dual] [--list]
       Run from ne0k-c89nuklear_gui/.  The GNU Radio medium needs /usr/bin/python3 with gnuradio; pluto_sim only numpy.

Every station is a headless c89 node on its control port; nothing Qt or Python runs as a modem.  Sound-card and I/Q
radios are nodes of a GNU Radio medium, gr_rf_medium.py, one medium per band.  A Pluto is a board of pluto_sim.py,
which serves the iiod protocol sdr_pluto.c speaks, so the sdr: path runs whole: sdrsvc.c, chan.c, the chains, the
1 / n TX sum and the keyed TX LO, with no hardware.

A cell passes when every message it sends arrives whole at its receiver, on the port it was sent to, and the
cell's own check holds.  Station A is the one whose layout the cell is about; B, C, D and E are plain one-radio
peers.  Ids: A 1, B 2, C 3, D 4, E 5.

single, one radio for RX and TX
  s-audio-half      one sound-card radio, one band, a half link; a message each way
  s-audio-fdd       one sound-card radio, full duplex by sub-bands of the one audio band, ofdm.duplex fdd; both ways
                    at once
  s-iq-1freq        one I/Q radio on one frequency, the complex link; both ways
  s-pluto-1freq     one Pluto per station, RX and TX on one channel, the complex link over sdr:; both ways
  s-pluto-split     one Pluto per station split inside its LO window: RX on one channel, TX on another, txf=, the
                    other station mirrored; both ways at once, and each board's TX LO sat where the split puts it

dual, two radios and more at one station
  d-audio-rxtx      RX on one sound-card radio and TX on another, as an RTL-SDR beside an FM exciter: A hears band 1
                    and sends on band 2, B the other way round; a half link; both ways
  d-audio-rxtx-fdd  the same two radios, link type full: both ways at once
  d-audio-2ports    two sound-card radios on ports 0 and 1, a link to B on band 1 and to C on band 2,
                    ports.iso_01 independent; A to B, A to C, B to A, C to A
  d-audio-2ports-mute   the same with ports.iso_01 mute
  d-audio-2ports-turns  the same with ports.iso_01 turns
  d-pluto-2ch       one Pluto, two channels in its one window, ports 0 and 1, links to B and C; INFO lists one radio
                    with two channels
  d-pluto-2r2t      one 2r2t Pluto: RX1/TX1 on port 0 to B, RX2/TX2 on port 1 to C, ports.iso_01 independent
  d-pluto-2r2t-turns    the same with turns: both ports given a long message at once, and the board's two TX chains
                    never key together, read from the bus's key log
  d-pluto-mirror    two channels mirrored about the LO: the attach warns that the I/Q image lands on the other
  d-audio-pluto     a sound-card radio on port 0 to B and a Pluto on port 1 to C
  d-sdrd-2proc      two modem processes share one Pluto through sdrd, each on its own channel, links to B and C
  d-bridge-repeat   a cross-band repeater: R on band 1 with A and on band 2 with C, ports.bridge repeat; a message
                    from A comes out at C and one from C at A
  d-4ports          four sound-card radios, ports 0 to 3, a link on each to B, C, D and E
  d-pluto-2x1       Alamouti transmit diversity, mimo.tx_diversity: each station a 2r2t board from Settings > Radios,
                    both TX chains sending, one RX chain; every chain pair of the bus fades on its own, --fade-seed;
                    both ways, both boards key both TX chains together, and INFO shows Alamouti decoded frames
  d-pluto-2x2       the same with receive diversity, mimo.rx_diversity mrc, RX chain 2 the board's other chain: INFO
                    also shows chain 2 lined up and frames combined
  d-pluto-2x1-tx2dead   the 2x1 layout with both boards' TX chain 2 60 dB down every path, an antenna not fitted:
                    both ways, and INFO at each end reads TX chain 2 at least 10 dB under chain 1
  d-pluto-2x2-0wl   the 2x2 layout with each board's two antennas at one spot, --spacing 0: the chains of a board
                    fade together, no diversity left, and the link still delivers both ways with frames combined

air, a real board: run only with --group air and RADIO_AIR_DEV set, after telling the user, at the approved level
  air-sdrd-pair     the lab Pluto shared by two modem processes through sdrd, one channel, its TX1A stub heard by
                    RX1A: a message each way.  RADIO_AIR_DEV is the board, pluto:ip:192.168.1.182; RADIO_ATTEN the TX
                    attenuation, 19 dB or more, about -12 dBm at 19; RADIO_AIR_F the channel, 433.92 MHz by default;
                    RADIO_REGION a TX rules region, optional as for any user

The table at the end is one row per cell; exit 0 when every cell run passed."""
import atexit
import os
import re
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from c89node import Node  # noqa: E402

CDIR = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(CDIR, ".."))
GR_PY = os.environ.get("MODEMGUI_GR_PYTHON", "/usr/bin/python3")
MEDIUM = os.environ.get("MODEMGUI_GR_MEDIUM",
                        os.path.abspath(os.path.join(REPO, "..", "..", "prereqs", "gnuradio", "gr_rf_medium.py")))
SIM = os.path.join(HERE, "pluto_sim.py")
F1, F2 = 433.92e6, 434.02e6                     # two channels 100 kHz apart, both inside one LO window
ATTEN = 40.0                                    # pluto_sim; the air cell takes RADIO_ATTEN, 19 dB or more
LINK_S = float(os.environ.get("RADIO_LINK_S", "240"))
MSG_S = float(os.environ.get("RADIO_MSG_S", "180"))

CELLS = []                                      # name, group, function
live, procs, results = [], [], {}


def cell(name, group):
    def wrap(fn):
        CELLS.append((name, group, fn))
        return fn
    return wrap


class Fail(Exception):
    pass


def need(cond, why):
    if not cond:
        raise Fail(why)


def last(r):
    return r[-1] if r else ""


def kv(lines):
    out = {}
    for ln in lines:
        for m in re.finditer(r"([\w.]+)=(\S*)", ln):
            out[m.group(1)] = m.group(2)
    return out


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def free_ports(n):
    for base in range(24000, 60000, 11):
        ok = True
        for p in range(base, base + n):
            s = socket.socket()
            try:
                s.bind(("127.0.0.1", p))
            except OSError:
                ok = False
            s.close()
        if ok:
            return base
    raise RuntimeError("no free ports")


def _cleanup():
    for n in live:
        try:
            n.p.kill()
        except Exception:
            pass
    for p in procs:
        try:
            p.kill()
        except Exception:
            pass


atexit.register(_cleanup)


# -- the radios ------------------------------------------------------------------------------------------------------

def medium(cd, tag, nodes=2):
    """One band: a GNU Radio medium of nodes; returns its base port, node k at base + k."""
    base = free_ports(nodes)
    log = open(os.path.join(cd, f"medium_{tag}.log"), "w")
    m = subprocess.Popen([GR_PY, MEDIUM, "--nodes", str(nodes), "--bind", "127.0.0.1", "--base-port", str(base),
                          "--samp-rate", "48000", "--format", "cf32", "--gain", "1", "--noise-amp", "0.001"],
                         stdout=log, stderr=subprocess.STDOUT)
    procs.append(m)
    time.sleep(4.0)
    need(m.poll() is None, f"GNU Radio medium {tag} exited, medium_{tag}.log")
    return base


def gr(base, k):
    return f"gr:127.0.0.1:{base + k}"


def plutos(cd, chains, extra=()):
    """pluto_sim boards, chains per board; returns the base port and the key log path."""
    base = free_ports(len(chains))
    keylog = os.path.join(cd, "keys.log")
    log = open(os.path.join(cd, "pluto_sim.log"), "w")
    p = subprocess.Popen([sys.executable, "-u", SIM, "--boards", str(len(chains)), "--base-port", str(base),
                          "--chains", ",".join(str(c) for c in chains), "--keylog", keylog, *extra],
                         stdout=log, stderr=subprocess.STDOUT)
    procs.append(p)
    end = time.monotonic() + 15
    while time.monotonic() < end:
        need(p.poll() is None, "pluto_sim exited, pluto_sim.log")
        with open(os.path.join(cd, "pluto_sim.log")) as f:
            if "PLUTO_SIM READY" in f.read():
                return base, keylog
        time.sleep(0.2)
    raise Fail("pluto_sim never said READY")


def sdr(base, k, f, txf=None, rxch=0, txch=0, via=None, dev=None, atten=None):
    """The sdr: address of a channel on board k; via = an sdrd port: the channel from the radio server; dev = a real
    board's address in place of the bus's board k."""
    dev = dev or f"pluto:ip:127.0.0.1:{base + k}"
    if via:
        dev = f"sdrd:127.0.0.1:{via}/{dev}"
    a = f"sdr:{dev},f={f:.0f}"
    if txf is not None:
        a += f",txf={txf:.0f}"
    if rxch or txch:
        a += f",rxch={rxch},txch={txch}"
    return a + f",atten={ATTEN if atten is None else atten:g},gain=40,hold=0.2"


# -- the stations ----------------------------------------------------------------------------------------------------

def station(cd, name, nid, role, phy="simple", link="half", extra=(), region=None):
    """region: a TX rules region for the node's RF transmitters; none by default, as a user starts"""
    n = Node(BIN, os.path.join(cd, name), free_port(), env_extra={"MODEMGUI_TX_REGION": region} if region else None)
    n.name, n.nid = name, nid
    live.append(n)
    sets(n, [("general.modem", "ofdm_only"), ("general.phy", phy), ("general.topology", "p2p"),
             ("general.link_type", link), ("general.role", role), ("general.node_id", nid), *extra])
    return n


def sets(n, pairs):
    for k, v in pairs:
        r = n.ctl(f"SET {k} {v}")
        need(not last(r).startswith("ERR"), f"{n.name} SET {k} {v}: {last(r)}")


def port(n, k, rx, tx, peer, role, link="half", extra=()):
    """Port k of station n: its own radio, a p2p link to peer."""
    p = f"ports.p{k}_"
    sets(n, [(p + "rx", rx), (p + "tx", tx), (p + "topology", "p2p"), (p + "link_type", link), (p + "role", role),
             (p + "node_id", n.nid), (p + "peer_id", peer), *extra, (p + "enabled", "True")])


def audio(n, rx, tx):
    r = n.ctl(f"AUDIO OPEN {rx} {tx}")
    need(last(r).startswith("OK"), f"{n.name} AUDIO OPEN {rx} {tx}: {last(r)}")


def power(*nodes):
    for n in nodes:
        r = n.ctl("POWER ON")
        need(last(r).startswith("OK"), f"{n.name} POWER ON: {last(r)}")


def up0(n):
    return n.info().get("ofdm.link") == "up"


def upk(n, k):
    i = kv(n.ctl(f"@{k} INFO"))
    return i.get("port.link") == "up" or i.get("status", "").startswith("up")


def wait_up(links, timeout=LINK_S):
    """links: node and port pairs; every one up within timeout."""
    end = time.monotonic() + timeout
    todo = list(links)
    while todo and time.monotonic() < end:
        todo = [(n, k) for n, k in todo if not (up0(n) if k == 0 else upk(n, k))]
        if todo:
            time.sleep(2.0)
    need(not todo, "link never up: " + ", ".join(f"{n.name} port {k}" for n, k in todo))


def send(n, k, msg):
    r = n.ctl(f"TEXT {msg}" if k == 0 else f"@{k} SEND {msg}")
    need(last(r).startswith("OK"), f"{n.name} port {k} send: {last(r)}")


def arrived(n, k, msg, m0, timeout=MSG_S):
    """msg came out of station n on port k after mark m0."""
    end = time.monotonic() + timeout
    pat = re.compile(rf"port {k} RX ok: {len(msg)} B") if k else None
    while time.monotonic() < end:
        if k == 0:
            if n.info().get("last_rx") == msg:
                return
        elif any(pat.search(ln) for _, ln in n.lines_since(m0)) and n.info().get("last_rx") == msg:
            return
        time.sleep(1.0)
    raise Fail(f"{n.name} port {k}: {msg!r} never arrived, last_rx={n.info().get('last_rx')!r}")


def deliver(pairs):
    """pairs: source, its port, destination, its port, text; sent one at a time, each checked before the next."""
    for s, sk, d, dk, msg in pairs:
        m0 = d.mark()
        send(s, sk, msg)
        arrived(d, dk, msg, m0)


def deliver_together(pairs):
    """All sent at once, then each checked: both directions, or every port, on air together."""
    marks = [d.mark() for _, _, d, _, _ in pairs]
    for s, sk, _, _, msg in pairs:
        send(s, sk, msg)
    for (s, sk, d, dk, msg), m0 in zip(pairs, marks):
        arrived(d, dk, msg, m0)


def keys(path):
    out = []
    if os.path.exists(path):
        for ln in open(path):
            m = re.match(r"KEY board=(\d+) chain=(\d+) t0=([\d.]+) t1=([\d.]+)", ln)
            if m:
                out.append((int(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4))))
    return out


# -- single radio ----------------------------------------------------------------------------------------------------

def two_audio(cd, link, extra=()):
    m = medium(cd, "band1")
    a = station(cd, "A", 1, "initiator", link=link, extra=extra)
    b = station(cd, "B", 2, "responder", link=link, extra=extra)
    audio(a, gr(m, 0), gr(m, 0))
    audio(b, gr(m, 1), gr(m, 1))
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    return a, b


@cell("s-audio-half", "single")
def s_audio_half(cd):
    a, b = two_audio(cd, "half")
    deliver([(a, 0, b, 0, "half A to B"), (b, 0, a, 0, "half B to A")])
    return "both ways on one radio, half"


@cell("s-audio-fdd", "single")
def s_audio_fdd(cd):
    a, b = two_audio(cd, "full", [("ofdm.duplex", "fdd")])
    deliver_together([(a, 0, b, 0, "fdd A to B"), (b, 0, a, 0, "fdd B to A")])
    return "both ways at once on sub-bands of one radio"


@cell("s-iq-1freq", "single")
def s_iq_1freq(cd):
    m = medium(cd, "iq")
    a = station(cd, "A", 1, "initiator", phy="complex")
    b = station(cd, "B", 2, "responder", phy="complex")
    audio(a, f"iq:127.0.0.1:{m}", f"iq:127.0.0.1:{m}")
    audio(b, f"iq:127.0.0.1:{m + 1}", f"iq:127.0.0.1:{m + 1}")
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    need(a.info().get("ofdm.link.phy", "").startswith("complex"), "A: the link is not the complex one")
    deliver([(a, 0, b, 0, "iq A to B"), (b, 0, a, 0, "iq B to A")])
    return "complex link both ways on one I/Q radio"


def two_plutos(cd, fa, ta, fb, tb):
    base, kl = plutos(cd, [1, 1])
    a = station(cd, "A", 1, "initiator", phy="complex")
    b = station(cd, "B", 2, "responder", phy="complex")
    aa, ba = sdr(base, 0, fa, ta), sdr(base, 1, fb, tb)
    audio(a, aa, aa)
    audio(b, ba, ba)
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    return a, b, kl


@cell("s-pluto-1freq", "single")
def s_pluto_1freq(cd):
    a, b, _ = two_plutos(cd, F1, None, F1, None)
    deliver([(a, 0, b, 0, "pluto A to B"), (b, 0, a, 0, "pluto B to A")])
    return "complex link over sdr: on one channel"


@cell("s-pluto-split", "single")
def s_pluto_split(cd):
    a, b, _ = two_plutos(cd, F1, F2, F2, F1)
    sa = [ln for ln in a.ctl("INFO") if ln.startswith("sdr:")]
    lo = f"LO rx {(F1 - 48000) / 1e6:.3f} tx {(F2 - 48000) / 1e6:.3f} MHz"     # off= is the session rate by default
    need(any(lo in ln for ln in sa), f"A INFO: want '{lo}', got {sa}")
    deliver_together([(a, 0, b, 0, "split A to B"), (b, 0, a, 0, "split B to A")])
    return "RX and TX on two channels of one window, both ways at once"


# -- two radios and more ---------------------------------------------------------------------------------------------

def rxtx_split(cd, link, extra=()):
    m1, m2 = medium(cd, "band1"), medium(cd, "band2")
    a = station(cd, "A", 1, "initiator", link=link, extra=extra)
    b = station(cd, "B", 2, "responder", link=link, extra=extra)
    audio(a, gr(m1, 0), gr(m2, 0))              # A hears band 1, sends on band 2
    audio(b, gr(m2, 1), gr(m1, 1))              # B the other way round
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    return a, b


@cell("d-audio-rxtx", "dual")
def d_audio_rxtx(cd):
    a, b = rxtx_split(cd, "half")
    deliver([(a, 0, b, 0, "rxtx A to B"), (b, 0, a, 0, "rxtx B to A")])
    return "RX radio and TX radio apart, half"


@cell("d-audio-rxtx-fdd", "dual")
def d_audio_rxtx_fdd(cd):
    a, b = rxtx_split(cd, "full", [("ofdm.duplex", "fdd")])
    deliver_together([(a, 0, b, 0, "rxtx full A to B"), (b, 0, a, 0, "rxtx full B to A")])
    return "RX radio and TX radio apart, both ways at once"


def two_ports_audio(cd, iso):
    m1, m2 = medium(cd, "band1"), medium(cd, "band2")
    a = station(cd, "A", 1, "initiator", extra=[("ports.iso_01", iso)])
    b = station(cd, "B", 2, "responder")
    c = station(cd, "C", 3, "responder")
    audio(a, gr(m1, 0), gr(m1, 0))
    port(a, 1, gr(m2, 0), gr(m2, 0), 3, "initiator")
    audio(b, gr(m1, 1), gr(m1, 1))
    audio(c, gr(m2, 1), gr(m2, 1))
    power(b, c, a)
    wait_up([(a, 0), (b, 0), (a, 1), (c, 0)])
    deliver([(a, 0, b, 0, f"{iso} A to B"), (a, 1, c, 0, f"{iso} A to C"),
             (b, 0, a, 0, f"{iso} B to A"), (c, 0, a, 1, f"{iso} C to A")])
    need(f"port.rx={gr(m2, 0)}" in " ".join(a.ctl("@1 INFO")), "A @1 INFO does not name port 1's radio")
    return a


@cell("d-audio-2ports", "dual")
def d_audio_2ports(cd):
    two_ports_audio(cd, "independent")
    return "two radios, two links, independent"


@cell("d-audio-2ports-mute", "dual")
def d_audio_2ports_mute(cd):
    two_ports_audio(cd, "mute")
    return "two radios, two links, mute"


@cell("d-audio-2ports-turns", "dual")
def d_audio_2ports_turns(cd):
    two_ports_audio(cd, "turns")
    return "two radios, two links, turns"


def pluto_two_ports(cd, chains, a0, a1, b_addr, c_addr, iso="independent"):
    base, kl = plutos(cd, chains)
    a = station(cd, "A", 1, "initiator", phy="complex", extra=[("ports.iso_01", iso)])
    b = station(cd, "B", 2, "responder", phy="complex")
    c = station(cd, "C", 3, "responder", phy="complex")
    x0, x1 = a0(base), a1(base)
    audio(a, x0, x0)
    port(a, 1, x1, x1, 3, "initiator")
    xb, xc = b_addr(base), c_addr(base)
    audio(b, xb, xb)
    audio(c, xc, xc)
    power(b, c, a)
    wait_up([(a, 0), (b, 0), (a, 1), (c, 0)])
    return a, b, c, kl


@cell("d-pluto-2ch", "dual")
def d_pluto_2ch(cd):
    a, b, c, _ = pluto_two_ports(cd, [1, 1, 1], lambda p: sdr(p, 0, F1), lambda p: sdr(p, 0, F2),
                                 lambda p: sdr(p, 1, F1), lambda p: sdr(p, 2, F2))
    deliver([(a, 0, b, 0, "2ch A to B"), (a, 1, c, 0, "2ch A to C"), (b, 0, a, 0, "2ch B to A"), (c, 0, a, 1, "2ch C to A")])
    sd = [ln for ln in a.ctl("INFO") if ln.startswith("sdr:")]
    need(len(sd) >= 3, f"A INFO: want one radio line and two channel lines, got {sd}")
    return "two channels in one Pluto window"


@cell("d-pluto-2r2t", "dual")
def d_pluto_2r2t(cd):
    a, b, c, _ = pluto_two_ports(cd, [2, 1, 1], lambda p: sdr(p, 0, F1), lambda p: sdr(p, 0, F2, rxch=1, txch=1),
                                 lambda p: sdr(p, 1, F1), lambda p: sdr(p, 2, F2))
    deliver([(a, 0, b, 0, "2r2t A to B"), (a, 1, c, 0, "2r2t A to C"), (b, 0, a, 0, "2r2t B to A"), (c, 0, a, 1, "2r2t C to A")])
    return "RX1/TX1 and RX2/TX2 of one board on two ports"


@cell("d-pluto-2r2t-turns", "dual")
def d_pluto_2r2t_turns(cd):
    a, b, c, kl = pluto_two_ports(cd, [2, 1, 1], lambda p: sdr(p, 0, F1), lambda p: sdr(p, 0, F2, rxch=1, txch=1),
                                  lambda p: sdr(p, 1, F1), lambda p: sdr(p, 2, F2), iso="turns")
    big = "T" * 1500
    deliver_together([(a, 0, b, 0, big + "B"), (a, 1, c, 0, big + "C")])
    k0 = [(t0, t1) for bd, ch, t0, t1 in keys(kl) if bd == 0 and ch == 0]
    k1 = [(t0, t1) for bd, ch, t0, t1 in keys(kl) if bd == 0 and ch == 1]
    need(k0 and k1, f"key log: chain 0 keyed {len(k0)} times, chain 1 {len(k1)}: both must key")
    both = [(x, y) for x in k0 for y in k1 if min(x[1], y[1]) - max(x[0], y[0]) > 0.05]
    need(not both, f"turns: the two chains keyed together {len(both)} times, first {both[0] if both else ''}")
    return f"turns kept: chain 0 keyed {len(k0)}, chain 1 {len(k1)}, never together"


def mimo_plutos(cd, rx2, extra=()):
    """Two 2r2t boards, the main link of each from Settings > Radios with transmit diversity on; returns A, B and the
    bus's key log."""
    base, kl = plutos(cd, [2, 2], extra=("--fade-seed", "11", "--fade-s", "3", *extra))
    st = []
    for k, (nm, nid, role) in enumerate((("A", 1, "initiator"), ("B", 2, "responder"))):
        st.append(station(cd, nm, nid, role, phy="complex", extra=[
            ("radio.r1_type", "pluto"), ("radio.r1_device", f"ip:127.0.0.1:{base + k}"),
            ("radio.r1_rx_mhz", f"{F1 / 1e6:.6f}"), ("radio.r1_tx_mhz", f"{F1 / 1e6:.6f}"),
            ("radio.r1_atten_db", f"{ATTEN:g}"), ("radio.r1_gain_db", "40"), ("radio.r1_on", "True"),
            ("mimo.tx_diversity", "alamouti"), ("mimo.rx_diversity", "mrc" if rx2 else "off")]))
    a, b = st
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    return a, b, kl


def mimo_check(a, b, kl, rx2, dead2=False):
    for n in (a, b):
        i = n.info()
        tx = i.get("mimo.tx", "")
        need(tx.startswith("alamouti"), f"{n.name} INFO mimo.tx: {tx!r}")
        f = dict(x.split("=", 1) for x in tx.split()[1:])
        need(int(f.get("frames", "0")) > 0, f"{n.name}: no Alamouti decoded frame, {tx}")
        if dead2:
            need(float(f["tx1_db"]) - float(f["tx2_db"]) >= 10.0, f"{n.name}: TX chain 2 not read as missing, {tx}")
        if rx2:
            rx = i.get("mimo.rx", "")
            need("lined_up=1" in rx and " frames=0 " not in rx, f"{n.name} INFO mimo.rx: {rx!r}")
    for bd in (0, 1):                            # both TX chains of each board keyed together
        k0 = [(t0, t1) for b_, ch, t0, t1 in keys(kl) if b_ == bd and ch == 0]
        k1 = [(t0, t1) for b_, ch, t0, t1 in keys(kl) if b_ == bd and ch == 1]
        both = [(x, y) for x in k0 for y in k1 if min(x[1], y[1]) - max(x[0], y[0]) > 0.05]
        need(dead2 or both, f"board {bd}: TX chains 0 and 1 never keyed together, {len(k0)} and {len(k1)} bursts")


@cell("d-pluto-2x1", "dual")
def d_pluto_2x1(cd):
    a, b, kl = mimo_plutos(cd, False)
    deliver([(a, 0, b, 0, "2x1 A to B " + "x" * 600), (b, 0, a, 0, "2x1 B to A " + "y" * 600)])
    mimo_check(a, b, kl, False)
    return "Alamouti on two TX chains, one RX chain, both ways"


@cell("d-pluto-2x2", "dual")
def d_pluto_2x2(cd):
    a, b, kl = mimo_plutos(cd, True)
    deliver([(a, 0, b, 0, "2x2 A to B " + "x" * 600), (b, 0, a, 0, "2x2 B to A " + "y" * 600)])
    mimo_check(a, b, kl, True)
    return "Alamouti on two TX chains, MRC over two RX chains, both ways"


@cell("d-pluto-2x2-0wl", "dual")
def d_pluto_2x2_0wl(cd):
    a, b, kl = mimo_plutos(cd, True, extra=("--spacing", "0"))
    deliver([(a, 0, b, 0, "0wl A to B " + "x" * 600), (b, 0, a, 0, "0wl B to A " + "y" * 600)])
    mimo_check(a, b, kl, True)
    return "Alamouti and MRC with every chain of a board fading together, both ways"


@cell("d-pluto-2x1-tx2dead", "dual")
def d_pluto_2x1_tx2dead(cd):
    dead = []
    for t in (0, 1):
        for r in (0, 1):
            dead += ["--hpath", f"{t}.1>{1 - t}.{r}=60"]
    a, b, kl = mimo_plutos(cd, False, extra=dead)
    deliver([(a, 0, b, 0, "tx2 dead A to B"), (b, 0, a, 0, "tx2 dead B to A")])
    mimo_check(a, b, kl, False, dead2=True)
    return "Alamouti with TX chain 2 unheard: one chain's link, chain 2 read as missing"


@cell("d-pluto-mirror", "dual")
def d_pluto_mirror(cd):
    base, _ = plutos(cd, [1])
    a = station(cd, "A", 1, "initiator", phy="complex")
    x0 = sdr(base, 0, F1)
    audio(a, x0, x0)
    m0 = a.mark()
    port(a, 1, sdr(base, 0, F1 - 96000.0), sdr(base, 0, F1 - 96000.0), 3, "initiator")
    power(a)
    need(a.wait_log(r"mirrors .* about the LO", 30, m0) is not None, "no mirror warning in A's log")
    return "the I/Q image warning at attach"


@cell("d-audio-pluto", "dual")
def d_audio_pluto(cd):
    m = medium(cd, "band1")
    base, _ = plutos(cd, [1, 1])
    a = station(cd, "A", 1, "initiator")
    b = station(cd, "B", 2, "responder")
    c = station(cd, "C", 3, "responder", phy="complex")
    audio(a, gr(m, 0), gr(m, 0))
    x1, xc = sdr(base, 0, F1), sdr(base, 1, F1)
    port(a, 1, x1, x1, 3, "initiator")
    audio(b, gr(m, 1), gr(m, 1))
    audio(c, xc, xc)
    power(b, c, a)
    wait_up([(a, 0), (b, 0), (a, 1), (c, 0)])
    deliver([(a, 0, b, 0, "mix A to B"), (a, 1, c, 0, "mix A to C"), (b, 0, a, 0, "mix B to A"), (c, 0, a, 1, "mix C to A")])
    return "a sound-card radio and a Pluto at one station"


@cell("d-sdrd-2proc", "dual")
def d_sdrd_2proc(cd):
    base, _ = plutos(cd, [1, 1, 1])
    sp = start_sdrd(cd)
    a1 = station(cd, "A1", 1, "initiator", phy="complex")
    a2 = station(cd, "A2", 4, "initiator", phy="complex")
    b = station(cd, "B", 2, "responder", phy="complex")
    c = station(cd, "C", 3, "responder", phy="complex")
    x1, x2 = sdr(base, 0, F1, via=sp), sdr(base, 0, F2, via=sp)
    xb, xc = sdr(base, 1, F1), sdr(base, 2, F2)
    audio(a1, x1, x1)
    audio(a2, x2, x2)
    audio(b, xb, xb)
    audio(c, xc, xc)
    power(b, c, a1, a2)
    wait_up([(a1, 0), (b, 0), (a2, 0), (c, 0)])
    deliver([(a1, 0, b, 0, "sdrd A1 to B"), (a2, 0, c, 0, "sdrd A2 to C"), (b, 0, a1, 0, "sdrd B to A1"),
             (c, 0, a2, 0, "sdrd C to A2")])
    return "two processes on one Pluto through sdrd"


@cell("d-bridge-repeat", "dual")
def d_bridge_repeat(cd):
    m1, m2 = medium(cd, "band1"), medium(cd, "band2")
    r = station(cd, "R", 4, "responder", extra=[("ports.bridge", "repeat"), ("ports.iso_01", "independent")])
    a = station(cd, "A", 1, "initiator")
    c = station(cd, "C", 3, "initiator")
    audio(r, gr(m1, 0), gr(m1, 0))
    port(r, 1, gr(m2, 0), gr(m2, 0), 3, "responder")
    audio(a, gr(m1, 1), gr(m1, 1))
    audio(c, gr(m2, 1), gr(m2, 1))
    power(r, a, c)
    wait_up([(r, 0), (a, 0), (r, 1), (c, 0)])
    deliver([(a, 0, c, 0, "repeat A to C"), (c, 0, a, 0, "repeat C to A")])
    return "a message crosses the bands through R"


@cell("d-4ports", "dual")
def d_4ports(cd):
    ms = [medium(cd, f"band{k + 1}") for k in range(4)]
    a = station(cd, "A", 1, "initiator", extra=[(f"ports.iso_{x}{y}", "independent")
                                               for x, y in ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))])
    peers = [station(cd, nm, 2 + k, "responder") for k, nm in enumerate("BCDE")]
    audio(a, gr(ms[0], 0), gr(ms[0], 0))
    for k in (1, 2, 3):
        port(a, k, gr(ms[k], 0), gr(ms[k], 0), 2 + k, "initiator")
    for k, p in enumerate(peers):
        audio(p, gr(ms[k], 1), gr(ms[k], 1))
    power(*peers, a)
    wait_up([(a, k) for k in range(4)] + [(p, 0) for p in peers])
    deliver([(a, k, p, 0, f"4p A to {p.name}") for k, p in enumerate(peers)]
            + [(p, 0, a, k, f"4p {p.name} to A") for k, p in enumerate(peers)])
    return "four radios, four links"


def start_sdrd(cd):
    sdrd = os.path.join(os.path.dirname(BIN), "sdrd")
    need(os.access(sdrd, os.X_OK), f"no sdrd beside the binary: {sdrd}")
    sp = free_port()
    p = subprocess.Popen([sdrd, "-l", "127.0.0.1", "-p", str(sp), "-v"], stdout=open(os.path.join(cd, "sdrd.log"), "w"),
                         stderr=subprocess.STDOUT)
    procs.append(p)
    time.sleep(1.0)
    need(p.poll() is None, "sdrd exited, sdrd.log")
    return sp


@cell("air-sdrd-pair", "air")
def air_sdrd_pair(cd):
    dev = os.environ.get("RADIO_AIR_DEV", "")
    att = float(os.environ.get("RADIO_ATTEN", "19"))
    f = float(os.environ.get("RADIO_AIR_F", "433.92e6"))
    need(dev.startswith("pluto:ip:"), "RADIO_AIR_DEV is not set to a board, pluto:ip:HOST: nothing sent")
    need(att >= 19.0, f"RADIO_ATTEN {att:g} dB is under the approved 19 dB: nothing sent")
    reg = os.environ.get("RADIO_REGION") or None
    sp = start_sdrd(cd)
    a = station(cd, "A", 1, "initiator", phy="complex", region=reg)
    b = station(cd, "B", 2, "responder", phy="complex", region=reg)
    x = sdr(0, 0, f, via=sp, dev=dev, atten=att)
    audio(a, x, x)
    audio(b, x, x)
    power(b, a)
    wait_up([(a, 0), (b, 0)])
    deliver([(a, 0, b, 0, "air A to B"), (b, 0, a, 0, "air B to A")])
    return f"two processes on {dev} at atten {att:g} dB"


# -- driver ----------------------------------------------------------------------------------------------------------

def main(argv):
    global BIN
    if "--list" in argv:
        for nm, grp, fn in CELLS:
            print(f"{grp:6s} {nm}")
        return 0
    args = [a for a in argv if not a.startswith("--")]
    only = []
    if "--only" in argv:
        i = argv.index("--only") + 1
        while i < len(argv) and not argv[i].startswith("--"):
            only.append(argv[i])
            i += 1
        args = [a for a in args if a not in only]
    group = argv[argv.index("--group") + 1] if "--group" in argv else None
    if group:
        args = [a for a in args if a != group]
    if not args:
        print(__doc__)
        return 2
    BIN = os.path.abspath(args[0])
    D = os.path.abspath(args[1]) if len(args) > 1 else tempfile.mkdtemp(prefix="radio_setup_")
    os.makedirs(D, exist_ok=True)
    unknown = [o for o in only if o not in {c[0] for c in CELLS}]
    if unknown:
        print(f"unknown cell {unknown}; --list names them")
        return 2
    for nm, grp, fn in CELLS:
        if (only and nm not in only) or (group and grp != group) or (grp == "air" and group != "air" and nm not in only):
            continue
        cd = os.path.join(D, nm)
        os.makedirs(cd, exist_ok=True)
        t0 = time.monotonic()
        print(f"== {nm}", flush=True)
        try:
            results[nm] = (True, fn(cd))
        except Fail as e:
            results[nm] = (False, str(e))
        except Exception as e:
            results[nm] = (False, f"{type(e).__name__}: {e}")
        finally:
            for n in live:
                try:
                    n.stop()
                except Exception:
                    pass
            for p in procs:
                p.kill()
            live.clear()
            procs.clear()
        ok, why = results[nm]
        print(f"   {'PASS' if ok else 'FAIL'} {nm} {time.monotonic() - t0:.0f} s  {why}", flush=True)
    print("\ncell                    result")
    for nm, (ok, why) in results.items():
        print(f"{nm:23s} {'PASS' if ok else 'FAIL'}  {why}")
    bad = [nm for nm, (ok, _) in results.items() if not ok]
    print(f"RESULT {'PASS' if results and not bad else 'FAIL'} {len(results) - len(bad)}/{len(results)}")
    return 0 if results and not bad else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
