#!/usr/bin/env python3
"""Performance checks of the ne0k nuklear modem on the P54C guest, linuxpuppet vm-ne0k-ms5172-p54c, driven over COM1.

The guest's COM1 console is bridged to a TCP port on the host by ne0k_serial_bridge.py; every guest reading here is an
INFO over that console: load.dsp_pct, load.cpu_pct, load.ctl_pct, load.ctl_max_ms, load.poll_gap_max_ms,
audio.rx.behind_s and audio.rx.overflows.  The shares and the two maxima cover the time since the previous INFO;
load.frame_ms is the smoothed cost of one idle frame.

  p54c_perf.py iq      --out DIR [--com1 2323] [--peer-bin BIN] [--medium gr_rf_medium.py] [--listen-s 60]
  p54c_perf.py console --out DIR [--com1 2323] [--ctl-fwd 25555] [--window-s 60]
  p54c_perf.py display --out DIR [--com1 2323] [--window-s 60]
  p54c_perf.py css     --out DIR [--com1 2323] [--window-s 60] [--messages 2] [--deliver-s 120]
  p54c_perf.py bond    --out DIR [--com1 2323] [--peer-bin BIN] [--listen-s 60] [--bond-phases rx2,tx2,pair]

The spectrograph is off, ui.spectrograph False, in every mode but display: a user of a low-end machine turns it
off, so iq and console measure the modem without it.  display measures what it costs.

iq: the I/Q modems over a GNU Radio medium on the host at 48 kS/s sc16.  The guest dials iq:10.0.2.2:BASE through
86Box SLiRP; the peer is the same binary run natively on the host, on BASE+1.  Two phases:
  simple   general.modem robustlink: RobustLink on the I channel of the I/Q device;
  complex  general.modem ofdm_only: the complex-baseband OFDM link, negotiated first.
  css-simple  general.modem css on gr:, mono audio carried as I on the medium: the Simple path, AudioPhy;
  css-iq      general.modem css on iq:, CSS on the I channel of the I/Q device.
The css phases set css.rx_rate --rx-rate on both ends and css.hear_own False, so each end decodes the other.
Each phase listens for --listen-s, then sends 3 messages each way.  It passes when every message arrives, the guest
ends less than 2 s behind real time, and the medium dropped none of the guest's RX for being read too slowly.  The
medium's per-port counters are in DIR/medium/medium_stats.json.

console: the guest on loop: audio with the modem on; one window per load, each --window-s long:
  baseline  INFO every 10 s only;
  help      HELP over COM1 once a second, each reply checked against the first;
  menu      the tty console, remote.console_mode tty: /help, /info and /list ofdm typed a character at a time;
  tcp       the TCP control port, enabled over COM1 on 0.0.0.0:5555 and reached through the SLiRP forward on
            --ctl-fwd: HELP and INFO once a second, and 20 HELPs in one write every 10 s.
The baseline starts once audio.rx.behind_s holds still: two readings 10 s apart within 0.5 s, or after 180 s.
A load window passes when its longest gap between receive polls is under twice the baseline's or the baseline's plus
100 ms, whichever is larger, and when every reply came back whole.  Then, when the baseline keeps up, ending under
1 s behind: its RX overflows per second and its growth of audio.rx.behind_s are no worse than the baseline's by more
than 1 a second and 1 s.  When the baseline cannot keep up, the RX ring is full in every window and overflows only
count the excess, so the window must keep the receive DSP's share instead: load.dsp_pct no more than 2 points under
the baseline's.

display: the same loop: setup, then three windows of --window-s with ui.spectrograph True, False and True again.  It
measures what the spectrograph costs: the mean of the two on windows minus the off window, for load.dsp_pct,
load.ui_pct and load.cpu_pct.  It passes when every SET applies, GET reads it back, every INFO answers and every
window draws a frame.

css: the same loop: setup with general.modem css and css.hear_own True at the GUI's CSS defaults, so the receiver
decodes the guest's own transmissions, and css.rx_rate --rx-rate, 16000 by default: a low-end machine receives at 16 kHz.  A listen window of --window-s with nothing sent, then --messages SENDs one
after another, each followed by INFO every 5 s until link.rx_own counts it or --deliver-s passes.  Each row has the
SEND reply time, the time from SEND to the decode, and the load over that span.  It passes when every message is
heard back with no CSS frame errors.

bond: Settings > Link bond with two narrowband legs, each an I/Q device at 48 kS/s sc16 on a GNU Radio medium of its
own, so the two legs are two links on two frequencies.  Ports 1 and 2 are the legs, both ends at the session rate
of loop: audio, the peer the same binary run natively on the host.  Phases:
  rx2   the peer's two TX legs into the guest's two RX legs: the guest demodulates both links, its heaviest load;
  tx2   the guest's two TX legs into the peer's two RX legs;
  pair  guest port 1 TX and port 2 RX against the peer's port 1 RX and port 2 TX, repeats on, both ends sending.
Stripe in rx2 and tx2, repeats off; each phase listens for --listen-s, then sends --messages SENDs of 1500 B each
way the legs run.  A phase passes when every message arrives, BOND counts no bad CRC on the guest's RX legs, the
guest ends less than 2 s behind real time, and neither medium dropped the guest's RX for being read too slowly.

Prints one table and a RESULT line; writes DIR/result.json.  Exit 0 = PASS.
"""
import argparse, json, os, re, socket, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
MEDIUM = os.path.abspath(os.path.join(REPO, "..", "..", "prereqs", "gnuradio", "gr_rf_medium.py"))
END = re.compile(r"^(OK|ERR)\b")
KEYS = ("load.dsp_pct", "load.cpu_pct", "load.ui_pct", "load.ctl_pct", "load.ctl_max_ms", "load.poll_gap_max_ms", "load.frame_ms",
        "audio.rx.behind_s", "audio.rx.overflows", "version", "status", "ofdm.link.phy", "modem", "audio",
        "link.tx", "link.rx_own", "css.frames", "css.frame_errors", "css.workspace_mb", "css.geometry", "css.rx_fs", "css.rx_pending",
        "mem.rss_kb")


class Console:
    """One control console: the guest's COM1 through its TCP bridge, or a TCP control port.  cmd() sends one line and
    returns the reply lines up to the closing OK / ERR.  tty: the console is in remote.console_mode tty, so a command
    is typed with a leading / and, with cps, a character at a time as a person would."""

    def __init__(self, port, eol, wait_s=600.0, name="com1"):
        self.port, self.eol, self.name, self.tty, self.buf = port, eol, name, False, b""
        self.connect(wait_s)

    def connect(self, wait_s):
        self.buf = b""
        t0 = time.time()
        while True:
            try:
                self.s = socket.create_connection(("127.0.0.1", self.port), timeout=5)
                break
            except OSError:
                if time.time() - t0 > wait_s:
                    raise
                time.sleep(2)
        self.s.settimeout(0.2)

    def drain(self, quiet_s=0.5):
        t = time.time()
        while time.time() - t < quiet_s:
            try:
                b = self.s.recv(65536)
                if not b:
                    raise ConnectionError(self.name + " closed")
                t = time.time()
            except socket.timeout:
                pass
        self.buf = b""

    def send_raw(self, data):
        self.s.sendall(data)

    def read_reply(self, tmo):
        """lines up to the first OK / ERR line, or None on timeout"""
        t0 = time.time()
        while time.time() - t0 < tmo:
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("latin1").replace("\r", "")
                if line.startswith("ne0k> "):
                    line = line[6:]
                self.lines.append(line)
                if END.match(line):
                    return self.lines
            try:
                b = self.s.recv(65536)
                if not b:
                    raise ConnectionError(self.name + " closed")
                self.buf += b
            except socket.timeout:
                pass
        return None

    def cmd(self, line, tmo=60.0, cps=0):
        self.lines = []
        text = ("/" + line if self.tty else line).encode() + self.eol
        if cps:
            for i in range(len(text)):
                self.s.sendall(text[i:i + 1])
                time.sleep(1.0 / cps)
        else:
            self.s.sendall(text)
        t0 = time.time()
        r = self.read_reply(tmo)
        if r is not None and self.tty and r and r[0].endswith(line):
            r = r[1:]                                    # the echo of what was typed
        return r, time.time() - t0


def info(con, tmo=60.0):
    r, dt = con.cmd("INFO", tmo)
    if r is None:
        return None
    d = {"t": time.time(), "info_s": dt}
    for l in r:
        k, _, v = l.partition("=")
        if k in KEYS:
            d[k] = v
    return d


def num(d, k):
    try:
        return float(d[k])
    except (KeyError, ValueError, TypeError):
        return float("nan")


def summarize(samples):
    """samples[0] only resets the guest's maxima; the window is samples[1:]"""
    w = samples[1:]
    if not w:
        return {}
    span = w[-1]["t"] - samples[0]["t"]
    mean = lambda k: sum(num(s, k) for s in w) / len(w)
    return {
        "n": len(w), "span_s": round(span, 1),
        "dsp_pct": round(mean("load.dsp_pct"), 1), "cpu_pct": round(mean("load.cpu_pct"), 1),
        "ui_pct": round(mean("load.ui_pct"), 1), "ctl_pct": round(mean("load.ctl_pct"), 2),
        "ctl_max_ms": max(num(s, "load.ctl_max_ms") for s in w),
        "gap_max_ms": max(num(s, "load.poll_gap_max_ms") for s in w),
        "frame_ms": max(num(s, "load.frame_ms") for s in w),
        "behind_grow_s": round(num(w[-1], "audio.rx.behind_s") - num(samples[0], "audio.rx.behind_s"), 2),
        "behind_end_s": num(w[-1], "audio.rx.behind_s"),
        "overflow_per_s": round((num(w[-1], "audio.rx.overflows") - num(samples[0], "audio.rx.overflows")) / span, 2)
        if span > 0 else 0.0,
        "info_s_max": round(max(s["info_s"] for s in w), 2),
    }


def window(con, seconds, load=None, every=1.0, sample_s=10.0):
    """INFO at the start and every sample_s; load() every `every` seconds in between.  Returns the summary and the problems."""
    probs = []
    first = info(con)
    if first is None:
        return {}, ["no INFO answer at the window start"]
    samples, t0, nxt, last_load = [first], time.time(), time.time() + sample_s, 0.0
    while time.time() - t0 < seconds:
        if load and time.time() - last_load >= every:
            last_load = time.time()
            p = load()
            if p:
                probs.append(p)
        if time.time() >= nxt:
            nxt += sample_s
            s = info(con)
            if s is None:
                probs.append("no INFO answer at %.0f s" % (time.time() - t0))
            else:
                samples.append(s)
        time.sleep(0.05)
    s = info(con)
    if s is not None:
        samples.append(s)
    return summarize(samples), probs


def table(rows, cols):
    print("  ".join("%-12s" % c for c in cols))
    for r in rows:
        print("  ".join("%-12s" % (r.get(c, "") if not isinstance(r.get(c), float) else "%.2f" % r[c]) for c in cols))


def must(con, line, tmo=60.0, ok_prefix="OK"):
    r, _ = con.cmd(line, tmo)
    if r is None or not r[-1].startswith(ok_prefix):
        raise RuntimeError("%s: %r -> %r" % (con.name, line, r[-3:] if r else "no answer"))
    return r


def boot(com, wait_s):
    """the guest answers INFO with the load.* keys this check reads.  While it boots the bridge may drop the
    connection and the console's opening banner may end a reply early, so only a reply with version= counts."""
    t0 = time.time()
    while time.time() - t0 < wait_s:
        try:
            com.drain(0.5)
            d = info(com, 20)
        except (ConnectionError, OSError):
            time.sleep(2)
            com.connect(max(10.0, wait_s - (time.time() - t0)))
            continue
        if d and "version" in d and "load.dsp_pct" in d:
            com.drain(1.0)
            return d
        if d and "version" in d:
            raise RuntimeError("the guest's INFO has no load.dsp_pct: its image predates the load counters, rebuild it")
        time.sleep(3)
    raise RuntimeError("no INFO answer on COM1 in %.0f s" % wait_s)


# ------------------------------------------------------------------------------------------------------------- iq
def free_base(n):
    for base in range(26000, 60000, 11):
        ok = True
        for p in range(base, base + n):
            s = socket.socket()
            try:
                s.bind(("0.0.0.0", p))
            except OSError:
                ok = False
            s.close()
        if ok:
            return base
    raise RuntimeError("no free ports")


def medium_port(out, idx):
    try:
        return json.load(open(os.path.join(out, "medium", "medium_stats.json")))["ports"][idx]
    except (OSError, ValueError, KeyError, IndexError):
        return {}


PARTIAL = {}                                               # rows of the phases done so far, kept on a later error


def open_iq(con, addr, tries=3):
    """AUDIO OPEN on an I/Q address, tried again after 10 s: the medium takes the newest client on its port"""
    for i in range(tries):
        r, _ = con.cmd("AUDIO OPEN %s %s" % (addr, addr), 90)
        if r and r[-1].startswith("OK"):
            return
        print("  %s AUDIO OPEN try %d: %s" % (con.name, i + 1, r[-1] if r else "no answer"), flush=True)
        time.sleep(10)
    raise RuntimeError("%s: AUDIO OPEN %s failed %d times" % (con.name, addr, tries))


def read_text(con):
    r, _ = con.cmd("READTEXT", 30)
    if not r:
        return ""
    return "".join(l[5:] for l in r if l.startswith("TEXT "))


def run_iq(a):
    base = free_base(3)
    peer_ctl = base + 2
    os.makedirs(os.path.join(a.out, "medium"), exist_ok=True)
    os.makedirs(os.path.join(a.out, "peer"), exist_ok=True)
    procs = []
    try:
        med = subprocess.Popen([a.gr_python, a.medium, "--nodes", "2", "--bind", "127.0.0.1", "--base-port", str(base),
                                "--samp-rate", "48000", "--format", "sc16", "--gain", "1", "--noise-amp", "0.001",
                                "--out", os.path.join(a.out, "medium")],
                               stdout=open(os.path.join(a.out, "medium", "stdout.log"), "w"), stderr=subprocess.STDOUT)
        procs.append(med)
        t0 = time.time()
        while not os.path.exists(os.path.join(a.out, "medium", "medium_ready.json")):
            if med.poll() is not None or time.time() - t0 > 60:
                raise RuntimeError("the GNU Radio medium did not start: medium/stdout.log")
            time.sleep(0.5)
        env = dict(os.environ, HOME=os.path.join(a.out, "peer"))
        peer_p = subprocess.Popen([a.peer_bin, "--headless", "--control-port", str(peer_ctl)], env=env,
                                  stdout=open(os.path.join(a.out, "peer", "stdout.log"), "w"), stderr=subprocess.STDOUT)
        procs.append(peer_p)
        com = Console(a.com1, b"\r", a.boot_s)
        boot(com, a.boot_s)
        must(com, "SET ui.spectrograph False")
        peer = Console(peer_ctl, b"\n", 30, "peer")
        peer.drain(0.3)
        rows, ok_all = [], True
        PARTIAL["phases"] = rows
        css = (("css.rx_rate", a.rx_rate), ("css.hear_own", "False"))
        phy = (("general.phy", "simple"),)              # the Modem setting picks the PHY, never the device
        phases = {"simple": ("robustlink", "iq", phy), "complex": ("ofdm_only", "iq", (("general.phy", "complex"),)),
                  "css-iq": ("css", "iq", css + phy), "css-simple": ("css", "gr", css + phy)}
        for phase in a.phases.split(","):
            modem, scheme, extra = phases[phase]
            g_addr = "%s:%s:%d/sc16" % (scheme, a.guest_host, base)
            p_addr = "%s:127.0.0.1:%d/sc16" % (scheme, base + 1)
            print("== %s: general.modem %s on %s" % (phase, modem, g_addr), flush=True)
            for con, me, other, addr in ((com, 1, 2, g_addr), (peer, 2, 1, p_addr)):
                con.cmd("POWER OFF", 60)
                con.cmd("AUDIO CLOSE", 60)
                for k, v in (("general.modem", modem), ("general.topology", "p2p"), ("general.role", "auto"),
                             ("general.node_id", me), ("general.peer_id", other)) + extra:
                    must(con, "SET %s %s" % (k, v))
                open_iq(con, addr)
            for con in (com, peer):
                must(con, "POWER ON", 120)
            up_s = None
            if modem == "ofdm_only":
                t0 = time.time()
                while time.time() - t0 < a.link_s:
                    g = info(com)
                    if g and g.get("status") == "link up" and g.get("ofdm.link.phy", "").startswith("complex"):
                        up_s = round(time.time() - t0, 1)
                        break
                    time.sleep(5)
            m0 = medium_port(a.out, 0)
            summ, probs = window(com, a.listen_s)
            m1 = medium_port(a.out, 0)
            span = summ.get("span_s") or a.listen_s
            summ["lagdrop_per_s"] = round((m1.get("rx_lagdrop", 0) - m0.get("rx_lagdrop", 0)) / span, 1)
            summ["underrun_per_s"] = round((m1.get("underrun", 0) - m0.get("underrun", 0)) / span, 1)
            summ["guest_rx_sps"] = round((m1.get("rx_out", 0) - m0.get("rx_out", 0)) / span)
            summ["guest_tx_sps"] = round((m1.get("tx_in", 0) - m0.get("tx_in", 0)) / span)
            got = {"h2g": 0, "g2h": 0}
            read_text(com), read_text(peer)
            for d, src, dst in (("h2g", peer, com), ("g2h", com, peer)):
                sent = []
                for i in range(3):
                    msg = "p54c-%s-%s-%d" % (phase, d, i)
                    r, _ = src.cmd("SEND " + msg, 60)
                    sent.append(msg)
                    print("  %s SEND %s -> %s" % (src.name, msg, r[-1] if r else "no answer"), flush=True)
                    time.sleep(a.gap_s)
                text, t0 = "", time.time()
                while time.time() - t0 < a.deliver_s and sum(m in text for m in sent) < len(sent):
                    time.sleep(5)
                    text += read_text(dst)
                got[d] = sum(m in text for m in sent)
            g_end = info(com) or {}
            summ.update(phase=phase, link_up_s=up_s, h2g=got["h2g"], g2h=got["g2h"],
                        behind_after_s=num(g_end, "audio.rx.behind_s"))
            if modem == "css":
                summ.update(css_rx_fs=g_end.get("css.rx_fs"), css_frame_errors=g_end.get("css.frame_errors"),
                            css_workspace_mb=g_end.get("css.workspace_mb"), rss_kb=g_end.get("mem.rss_kb"))
            fails = list(probs)
            if modem == "ofdm_only" and up_s is None:
                fails.append("complex link never came up in %d s" % a.link_s)
            if got["h2g"] < 3 or got["g2h"] < 3:
                fails.append("delivered %d/3 host to guest, %d/3 guest to host" % (got["h2g"], got["g2h"]))
            if not summ.get("behind_end_s", 99) < 2.0:
                fails.append("guest %.1f s behind real time" % summ.get("behind_end_s", float("nan")))
            if summ["guest_rx_sps"] < 1000:
                fails.append("the guest exchanged no I/Q with the medium while it listened: %d samples a second in, "
                             "%d out, against 48000" % (summ["guest_rx_sps"], summ["guest_tx_sps"]))
            elif summ["lagdrop_per_s"] > 0:
                fails.append("medium dropped %.0f guest RX samples a second: the guest reads its socket too slowly"
                             % summ["lagdrop_per_s"])
            summ["result"] = "FAIL" if fails else "PASS"
            summ["why"] = "; ".join(fails)
            ok_all &= not fails
            rows.append(summ)
            print("  %s %s" % (summ["result"], summ["why"]), flush=True)
        for con in (com, peer):
            con.cmd("POWER OFF", 60)
            con.cmd("AUDIO CLOSE", 60)
        print()
        table(rows, ("phase", "result", "link_up_s", "h2g", "g2h", "dsp_pct", "cpu_pct", "ui_pct", "gap_max_ms",
                     "behind_end_s", "overflow_per_s", "guest_rx_sps", "guest_tx_sps", "lagdrop_per_s"))
        return ok_all, {"base_port": base, "phases": rows}
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()


# ------------------------------------------------------------------------------------------------------------ bond
def bond_lines(con):
    r, _ = con.cmd("BOND", 30)
    return [l for l in (r or []) if l.startswith("bond.")]


def run_bond(a):
    base = free_base(5)                                  # a medium a leg on base and base + 2, the peer's control on + 4
    peer_ctl = base + 4
    procs, meds = [], []
    try:
        for leg in (1, 2):
            md = os.path.join(a.out, "medium%d" % leg)
            os.makedirs(md, exist_ok=True)
            mp = subprocess.Popen([a.gr_python, a.medium, "--nodes", "2", "--bind", "127.0.0.1", "--base-port",
                                   str(base + 2 * (leg - 1)), "--samp-rate", "48000", "--format", "sc16", "--gain", "1",
                                   "--noise-amp", "0.001", "--out", md],
                                  stdout=open(os.path.join(md, "stdout.log"), "w"), stderr=subprocess.STDOUT)
            procs.append(mp)
            meds.append(md)
        t0 = time.time()
        while not all(os.path.exists(os.path.join(md, "medium_ready.json")) for md in meds):
            if any(p.poll() is not None for p in procs) or time.time() - t0 > 60:
                raise RuntimeError("a GNU Radio medium did not start: medium1/stdout.log, medium2/stdout.log")
            time.sleep(0.5)
        os.makedirs(os.path.join(a.out, "peer"), exist_ok=True)
        env = dict(os.environ, HOME=os.path.join(a.out, "peer"))
        peer_p = subprocess.Popen([a.peer_bin, "--headless", "--control-port", str(peer_ctl)], env=env,
                                  stdout=open(os.path.join(a.out, "peer", "stdout.log"), "w"), stderr=subprocess.STDOUT)
        procs.append(peer_p)
        com = Console(a.com1, b"\r", a.boot_s)
        boot(com, a.boot_s)
        must(com, "SET ui.spectrograph False")
        peer = Console(peer_ctl, b"\n", 30, "peer")
        peer.drain(0.3)
        mstat = lambda leg, idx: json_port(meds[leg - 1], idx)
        rows, ok_all = [], True
        PARTIAL["phases"] = rows
        legs = {"rx2": (("rx", "rx"), ("tx", "tx")), "tx2": (("tx", "tx"), ("rx", "rx")), "pair": (("tx", "rx"), ("rx", "tx"))}
        for phase in a.bond_phases.split(","):
            g_legs, p_legs = legs[phase]
            print("== bond %s: guest legs %s, peer legs %s" % (phase, ",".join(g_legs), ",".join(p_legs)), flush=True)
            for con, me, other, host, side, lg in ((com, 1, 2, a.guest_host, 0, g_legs), (peer, 2, 1, "127.0.0.1", 1, p_legs)):
                con.cmd("POWER OFF", 60)
                con.cmd("AUDIO CLOSE", 60)
                kv = [("general.modem", "ofdm_only"), ("general.phy", "complex"), ("general.topology", "p2p"),
                      ("general.node_id", me), ("general.peer_id", other), ("bond.peer_id", other),
                      ("bond.spread", "stripe"), ("bond.arq", "auto" if phase == "pair" else "off"), ("bond.enabled", "True")]
                for k in (1, 2):
                    addr = "iq:%s:%d/sc16" % (host, base + 2 * (k - 1) + side)
                    kv += [("bond.p%d_leg" % k, lg[k - 1]), ("ports.p%d_%s" % (k, lg[k - 1]), addr)]
                kv.append(("bond.p3_leg", "off"))
                for k, v in kv:
                    must(con, "SET %s %s" % (k, v))
                must(con, "AUDIO OPEN loop: loop:", 90)
            for con in (com, peer):
                must(con, "POWER ON", 120)
            m0 = [mstat(1, 0), mstat(2, 0)]
            summ, probs = window(com, a.listen_s)
            m1 = [mstat(1, 0), mstat(2, 0)]
            span = summ.get("span_s") or a.listen_s
            summ["lagdrop_per_s"] = round(sum(m1[i].get("rx_lagdrop", 0) - m0[i].get("rx_lagdrop", 0) for i in (0, 1)) / span, 1)
            summ["guest_rx_sps"] = round(sum(m1[i].get("rx_out", 0) - m0[i].get("rx_out", 0) for i in (0, 1)) / span)
            summ["guest_tx_sps"] = round(sum(m1[i].get("tx_in", 0) - m0[i].get("tx_in", 0) for i in (0, 1)) / span)
            read_text(com), read_text(peer)
            dirs = {"rx2": (("h2g", peer, com),), "tx2": (("g2h", com, peer),), "pair": (("h2g", peer, com), ("g2h", com, peer))}[phase]
            got, t_send = {"h2g": None, "g2h": None}, {}
            for d, src, dst in dirs:
                sent = []
                t_send[d] = time.time()
                for i in range(a.messages):
                    msg = ("p54c-bond-%s-%s-%d-" % (phase, d, i)) * 60
                    msg = msg[:1500]
                    r, _ = src.cmd("SEND " + msg, 60)
                    sent.append(msg)
                    print("  %s SEND %d B -> %s" % (src.name, len(msg), r[-1] if r else "no answer"), flush=True)
                text, t0 = "", time.time()
                while time.time() - t0 < a.deliver_s and sum(m in text for m in sent) < len(sent):
                    time.sleep(5)
                    text += read_text(dst)
                got[d] = sum(m in text for m in sent)
                summ["%s_s" % d] = round(time.time() - t_send[d], 1)
            g_end = info(com) or {}
            bl = bond_lines(com)
            json.dump(bl, open(os.path.join(a.out, "bond_%s.json" % phase), "w"), indent=1)
            bad = sum(int(re.search(r"bad_crc=(\d+)", l).group(1)) for l in bl if l.startswith("bond.leg") and "=rx " in l)
            summ.update(phase=phase, h2g=got["h2g"], g2h=got["g2h"], rx_bad_crc=bad,
                        behind_after_s=num(g_end, "audio.rx.behind_s"))
            fails = list(probs)
            for d in ("h2g", "g2h"):
                if got[d] is not None and got[d] < a.messages:
                    fails.append("%s delivered %d/%d" % (d, got[d], a.messages))
            if bad:
                fails.append("%d bad segment CRCs on the guest's RX legs" % bad)
            if not summ.get("behind_end_s", 99) < 2.0:
                fails.append("guest %.1f s behind real time" % summ.get("behind_end_s", float("nan")))
            if summ["lagdrop_per_s"] > 0:
                fails.append("the media dropped %.0f guest RX samples a second: the guest reads its sockets too slowly"
                             % summ["lagdrop_per_s"])
            summ["result"] = "FAIL" if fails else "PASS"
            summ["why"] = "; ".join(fails)
            ok_all &= not fails
            rows.append(summ)
            print("  %s %s" % (summ["result"], summ["why"]), flush=True)
            for l in bl:
                print("   ", l)
        for con in (com, peer):
            con.cmd("SET bond.enabled False", 60)
            con.cmd("POWER OFF", 60)
            con.cmd("AUDIO CLOSE", 60)
        print()
        table(rows, ("phase", "result", "h2g", "g2h", "h2g_s", "g2h_s", "dsp_pct", "cpu_pct", "gap_max_ms", "behind_end_s",
                     "overflow_per_s", "guest_rx_sps", "guest_tx_sps", "lagdrop_per_s", "rx_bad_crc"))
        return ok_all, {"base_port": base, "phases": rows}
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()


def json_port(md, idx):
    try:
        return json.load(open(os.path.join(md, "medium_stats.json")))["ports"][idx]
    except (OSError, ValueError, KeyError, IndexError):
        return {}


# -------------------------------------------------------------------------------------------------------- console
def loop_on(a, modem="ofdm_only", extra=()):
    """Boot, spectrograph off, open loop: audio, modem on, and wait until audio.rx.behind_s holds still."""
    com = Console(a.com1, b"\r", a.boot_s)
    boot(com, a.boot_s)
    com.cmd("POWER OFF", 60)
    com.cmd("AUDIO CLOSE", 60)
    for k, v in (("general.modem", modem), ("general.topology", "p2p"), ("remote.console_mode", "protocol"),
                 ("ui.spectrograph", "False")) + tuple(extra):
        must(com, "SET %s %s" % (k, v))
    must(com, "AUDIO OPEN loop: loop:", 90)
    must(com, "POWER ON", 120)
    time.sleep(a.settle_s)
    t0, prev = time.time(), None
    while time.time() - t0 < 180:                        # a guest that cannot keep up first fills its RX ring
        d = info(com)
        b = num(d or {}, "audio.rx.behind_s")
        if prev is not None and abs(b - prev) < 0.5:
            break
        prev = b
        time.sleep(10)
    return com


def run_display(a):
    com = loop_on(a)
    rows, fails = [], []
    PARTIAL["windows"] = rows
    for name, val in (("spec_on", "True"), ("spec_off", "False"), ("spec_on_again", "True")):
        must(com, "SET ui.spectrograph %s" % val)
        r, _ = com.cmd("GET ui.spectrograph")
        if not r or "ui.spectrograph=%s" % val not in r:
            fails.append("%s: GET ui.spectrograph gave %r" % (name, r))
        print("== %s" % name, flush=True)
        com.drain(1.0)
        s, probs = window(com, a.window_s)
        if s and not s["ui_pct"] > 0.0:
            probs.append("the window drew no frame")
        s.update(load=name, why="; ".join(probs))
        fails += ["%s: %s" % (name, p) for p in probs]
        rows.append(s)
    com.cmd("POWER OFF", 60)
    com.cmd("AUDIO CLOSE", 60)
    for r in rows:
        r["result"] = "FAIL" if r["why"] else "PASS"
    print()
    table(rows, ("load", "result", "dsp_pct", "cpu_pct", "ui_pct", "frame_ms", "gap_max_ms",
                 "behind_end_s", "behind_grow_s", "overflow_per_s", "info_s_max"))
    for f in fails:
        print(f)
    if any("dsp_pct" not in r for r in rows):
        return False, {"windows": rows}
    on = [r for r in rows if r["load"] != "spec_off"]
    off = rows[1]
    saved = dict((k, round(sum(r[k] for r in on) / len(on) - off[k], 2)) for k in ("dsp_pct", "ui_pct", "cpu_pct"))
    print("spectrograph cost, mean of the two on windows minus off: %s" % saved)
    return not fails, {"windows": rows, "spectrograph_cost": saved}

def run_css(a):
    com = loop_on(a, "css", (("css.hear_own", "True"), ("css.rx_rate", a.rx_rate)))
    rows, fails = [], []
    PARTIAL["windows"] = rows
    print("== listen", flush=True)
    com.drain(1.0)
    s, probs = window(com, a.window_s)
    s.update(load="listen", why="; ".join(probs))
    fails += ["listen: %s" % p for p in probs]
    rows.append(s)
    d = info(com) or {}
    geom, own0 = d.get("css.geometry", "?"), num(d, "link.rx_own")
    err0 = num(d, "css.frame_errors")
    print("css.geometry=%s" % geom, flush=True)
    print("css.rx_fs=%s" % d.get("css.rx_fs", "?"), flush=True)
    for i in range(a.messages):
        name = "msg%d" % (i + 1)
        print("== %s" % name, flush=True)
        first = info(com)
        r, send_s = com.cmd("SEND p54c css %d" % (i + 1), 300)
        if not r or not r[-1].startswith("OK"):
            fails.append("%s: SEND -> %r" % (name, r[-2:] if r else "no answer"))
            break
        t_send, heard_s, samples = time.time(), None, [first]
        while time.time() - t_send < a.deliver_s:
            time.sleep(5)
            d = info(com)
            if d is None:
                continue
            samples.append(d)
            if num(d, "link.rx_own") >= own0 + i + 1:
                heard_s = round(d["t"] - t_send, 1)
                break
        s = summarize(samples)
        s.update(load=name, send_s=round(send_s, 2), heard_s=heard_s if heard_s is not None else "never",
                 why="" if heard_s is not None else "not heard back in %.0f s" % a.deliver_s)
        if heard_s is None:
            fails.append("%s: %s" % (name, s["why"]))
        rows.append(s)
    d = info(com) or {}
    errs = num(d, "css.frame_errors") - err0
    if errs > 0:
        fails.append("%d CSS frame errors" % errs)
    com.cmd("POWER OFF", 60)
    com.cmd("AUDIO CLOSE", 60)
    for r in rows:
        r["result"] = "FAIL" if r["why"] else "PASS"
    print()
    table(rows, ("load", "result", "send_s", "heard_s", "dsp_pct", "cpu_pct", "ctl_max_ms", "gap_max_ms",
                 "behind_end_s", "behind_grow_s", "overflow_per_s", "info_s_max"))
    print("css.workspace_mb=%s mem.rss_kb=%s" % (d.get("css.workspace_mb"), d.get("mem.rss_kb")))
    for f in fails:
        print(f)
    return not fails, {"windows": rows, "css_geometry": geom, "frame_errors": errs,
                       "css_workspace_mb": d.get("css.workspace_mb"), "mem_rss_kb": d.get("mem.rss_kb")}


def run_console(a):
    com = loop_on(a)
    ref_help, _ = com.cmd("HELP")
    if not ref_help or not ref_help[-1].startswith("OK") or len(ref_help) < 10:
        raise RuntimeError("HELP over COM1: %r" % (ref_help[-3:] if ref_help else "no answer"))

    def help_load():
        r, _ = com.cmd("HELP")
        return None if r == ref_help else "HELP over COM1 came back different: %d lines, want %d" % (
            len(r or []), len(ref_help))

    def menu_load():
        for c in ("help", "info", "list ofdm"):
            r, _ = com.cmd(c, 60, cps=a.cps)
            if not r or not r[-1].startswith("OK"):
                return "tty /%s: %r" % (c, r[-2:] if r else "no answer")
        return None

    rows, ok_all = [], True
    PARTIAL["windows"] = rows
    print("== baseline", flush=True)
    base, probs = window(com, a.window_s)
    base.update(load="baseline", problems=probs)
    rows.append(base)
    print("== help", flush=True)
    s, probs = window(com, a.window_s, help_load, 1.0)
    s.update(load="help", problems=probs)
    rows.append(s)
    print("== menu", flush=True)
    must(com, "SET remote.console_mode tty")
    com.tty = True
    com.drain(1.0)
    s, probs = window(com, a.window_s, menu_load, 2.0)
    r, _ = com.cmd("set remote.console_mode protocol")
    com.tty = False
    if not (r and r[-1].startswith("OK ne0k-control")):  # the switch back greets once the guest polls the port again
        com.lines = []
        r = com.read_reply(60)
        while r and not r[-1].startswith("OK ne0k-control"):
            com.lines = []
            r = com.read_reply(60)
        if not r:
            raise RuntimeError("COM1: no greeting after the switch back to protocol mode")
    s.update(load="menu", problems=probs)
    rows.append(s)
    print("== tcp", flush=True)
    for k, v in (("remote.bind", "0.0.0.0"), ("remote.port", "5555"), ("remote.enabled", "True")):
        must(com, "SET %s %s" % (k, v))
    time.sleep(2)
    tcp = Console(a.ctl_fwd, b"\n", 60, "tcp")
    tcp.lines = []
    hello = tcp.read_reply(60)                           # the greeting comes once the busy guest gets to accept()
    if not hello or not hello[-1].startswith("OK ne0k-control"):
        raise RuntimeError("TCP control port: no greeting: %r" % hello)
    tcp_ref, _ = tcp.cmd("HELP")
    burst = {"n": 0}

    def tcp_load():
        burst["n"] += 1
        if burst["n"] % 10 == 0:
            tcp.lines = []
            tcp.send_raw(b"HELP\n" * 20)
            for i in range(20):
                tcp.lines = []
                r = tcp.read_reply(60)
                if r != tcp_ref:
                    return "TCP burst HELP %d came back different" % i
            return None
        r, _ = tcp.cmd("HELP")
        if r != tcp_ref:
            return "TCP HELP came back different"
        r, _ = tcp.cmd("INFO")
        return None if r and r[-1].startswith("OK") else "TCP INFO: no OK"

    first = []
    if tcp_ref != ref_help:                              # both kept for a look; the window still runs on its own reference
        for nm, r in (("help_com1.txt", ref_help), ("help_tcp.txt", tcp_ref)):
            open(os.path.join(a.out, nm), "w").write("\n".join(r or []) + "\n")
        first.append("HELP over TCP differs from HELP over COM1: help_com1.txt, help_tcp.txt")
    s, probs = window(com, a.window_s, tcp_load, 1.0)
    probs = first + probs
    s.update(load="tcp", problems=probs)
    rows.append(s)
    com.cmd("POWER OFF", 60)
    com.cmd("AUDIO CLOSE", 60)

    gap_lim = max(2.0 * base["gap_max_ms"], base["gap_max_ms"] + 100.0)
    for r in rows:
        fails = list(r.pop("problems"))
        if r["load"] != "baseline":
            if r["gap_max_ms"] > gap_lim:
                fails.append("receive poll gap %.0f ms, limit %.0f" % (r["gap_max_ms"], gap_lim))
            if base["behind_end_s"] < 1.0:
                if r["overflow_per_s"] > base["overflow_per_s"] + 1.0:
                    fails.append("RX overflows %.1f/s against %.1f/s" % (r["overflow_per_s"], base["overflow_per_s"]))
                if r["behind_grow_s"] > base["behind_grow_s"] + 1.0:
                    fails.append("fell %.1f s further behind, baseline %.1f" % (r["behind_grow_s"], base["behind_grow_s"]))
            elif r["dsp_pct"] < base["dsp_pct"] - 2.0:
                fails.append("receive DSP got %.1f %% of real time against %.1f %%" % (r["dsp_pct"], base["dsp_pct"]))
        r["result"] = "FAIL" if fails else "PASS"
        r["why"] = "; ".join(fails)
        ok_all &= not fails
    print()
    table(rows, ("load", "result", "dsp_pct", "cpu_pct", "ui_pct", "ctl_pct", "ctl_max_ms", "gap_max_ms",
                 "behind_end_s", "behind_grow_s", "overflow_per_s", "info_s_max"))
    for r in rows:
        if r["why"]:
            print("%s: %s" % (r["load"], r["why"]))
    return ok_all, {"gap_limit_ms": gap_lim, "windows": rows}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("mode", choices=("iq", "console", "display", "css", "bond"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--com1", type=int, default=2323)
    ap.add_argument("--ctl-fwd", type=int, default=25555)
    ap.add_argument("--peer-bin", default="/testsrc/disk_artifacts/linuxpuppet/nuklear/ne0k-nuklear")
    ap.add_argument("--medium", default=MEDIUM)
    ap.add_argument("--guest-host", default="10.0.2.2", help="the host as the guest dials it; 127.0.0.1 for a native stand-in")
    ap.add_argument("--gr-python", default="/usr/bin/python3")
    ap.add_argument("--boot-s", type=float, default=600.0)
    ap.add_argument("--listen-s", type=float, default=60.0)
    ap.add_argument("--phases", default="simple,complex", help="iq phases in order, from simple, complex, css-simple and css-iq")
    ap.add_argument("--link-s", type=int, default=240)
    ap.add_argument("--deliver-s", type=float, default=120.0)
    ap.add_argument("--gap-s", type=float, default=8.0)
    ap.add_argument("--window-s", type=float, default=60.0)
    ap.add_argument("--settle-s", type=float, default=20.0)
    ap.add_argument("--cps", type=float, default=20.0)
    ap.add_argument("--messages", type=int, default=2)
    ap.add_argument("--rx-rate", default="16000", help="css: css.rx_rate, 16000 or full")
    ap.add_argument("--bond-phases", default="rx2,tx2,pair", help="bond phases in order, from rx2, tx2 and pair")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()
    try:
        ok, res = {"iq": run_iq, "console": run_console, "display": run_display, "css": run_css, "bond": run_bond}[a.mode](a)
    except Exception as e:                                 # a harness failure is a FAIL with its reason
        ok, res = False, dict(PARTIAL, error="%s: %s" % (type(e).__name__, e))
        print("ERROR", res["error"])
    res.update(mode=a.mode, wall_s=round(time.time() - t0, 1), result="PASS" if ok else "FAIL")
    json.dump(res, open(os.path.join(a.out, "result.json"), "w"), indent=1)
    print("RESULT %s %s, %.0f s" % (res["result"], a.mode, res["wall_s"]))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
