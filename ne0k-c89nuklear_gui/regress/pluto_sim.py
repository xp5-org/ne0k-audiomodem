#!/usr/bin/env python3
"""PlutoSDR boards on one simulated RF bus, served over the iiod text protocol that sdr_pluto.c speaks.

usage: pluto_sim.py --boards N [--base-port 30431] [--chains 1,2,1] [--loss-db 30] [--iso-db 50] [--path A>B=DB ...]
                    [--hpath A.c>B.d=DB,DEG ...] [--fade-seed N] [--fade-s 2] [--noise-dbfs -75] [--keylog FILE]
                    [--ready FILE] [--stat-s 5] [--bind 127.0.0.1]

Board k listens on BIND:BASE+k, and a modem opens it as sdr:pluto:ip:127.0.0.1:BASE+k,f=...  Each board has one or
two RX and TX chains; --chains gives the count per board, 2 being a 2r2t board such as the lab Pluto.

The bus runs on the wall clock in 20 ms blocks at the boards' sample rate.  Every block, every powered TX chain's
samples reach every RX chain of every board whose window holds them:
  - shifted by the difference of the two LOs,
  - scaled by the TX attenuation, the path and the RX gain: rx = tx * 10^((gain - atten - path) / 20),
  - with complex white noise at --noise-dbfs added on every RX chain.
The path between two boards is --loss-db, and --path A>B=DB sets one direction of one pair.  Between the chains of
one board, its own TX leaking into its own receivers, the path is --iso-db.

Every TX chain to RX chain pair between two boards is one complex gain on top of that path, 1 unless set, so two
chains on two chains see the same channel four times over: rank 1, which spatial multiplexing cannot use and from
which transmit diversity gains nothing.
  --hpath A.c>B.d=DB,DEG   board A's TX chain c to board B's RX chain d: DB more loss and DEG of phase, fixed;
  --fade-seed N            every pair also fades: a Rayleigh draw of mean power 1 per pair, flat across the band,
                           a new draw every --fade-s seconds, the same sequence for the same N.
  --spacing WL             the two antennas of a 2 chain board stand WL wavelengths apart, at every board; the fades
                           of two chains on one board then correlate as J0(2 pi WL), the Jakes figure for a room
                           that scatters from every direction: 0 apart moves them together, 0.25 gives 0.47, 0.5
                           gives -0.30, 1 gives 0.22.  Unset, every pair fades on its own.  DEBUG loopback 1 feeds a board's TX
straight into its own RX and nothing else, as the AD936x digital loopback does.

The board refuses what the real one refuses:
  - a sample rate under 2.083 MS/s without the FIR enabled,
  - a rate other than the bus rate, which the first board to open a buffer sets,
  - a LO outside 70 MHz - 6 GHz,
  - a chain the board does not have.
It does not model phase noise, the I/Q image, AGC or the analog filter's shape.  A TX whose offset lies outside the
RX window, half the RX rf_bandwidth either side of the LO, is not heard at all.

--keylog writes one line per TX burst: board, chain, start and end in bus seconds, peak dBFS.  A test reads it to see
when each station keyed and on which chain.  The bus prints PLUTO_SIM READY once every board listens, and --ready
writes the same line to a file."""
import argparse
import math
import os
import socket
import sys
import threading
import time
from collections import deque

import numpy as np

BLK_DIV = 50                      # 20 ms blocks, as aio.c and sdrsvc.c
TX_FS = 2047.0 * 16.0             # sdr_pluto.c caps.tx_fs
RX_FS = 2048.0                    # sdr_pluto.c caps.rx_fs
F_MIN, F_MAX = 70e6, 6e9
RATE_MIN, RATE_MIN_FIR = 2.083e6, 520834.0
KEY_DBFS = -50.0                  # a TX block above this is part of a burst
EINVAL, ENOENT, EBUSY, ETIMEDOUT, ENOSYS = 22, 2, 16, 110, 38
PHY, TXDEV, RXDEV = "iio:device0", "iio:device3", "iio:device4"


def dbfs(x):
    if x.size == 0:
        return -200.0
    p = float(np.mean(np.abs(x) ** 2))
    return 10.0 * math.log10(p) if p > 1e-20 else -200.0



def bessel_j0(x):
    """J0 by its power series, good to 1e-12 for the x a spacing of a few wavelengths gives."""
    term, tot, k = 1.0, 1.0, 1
    while abs(term) > 1e-15 and k < 80:
        term *= -(x * x / 4.0) / (k * k)
        tot += term
        k += 1
    return tot

class Board:
    def __init__(self, bus, k, nch):
        self.bus, self.k, self.nch = bus, k, nch
        self.a = {}                                   # dir, chan, attr -> value text
        for c in range(nch):
            v = f"voltage{c}"
            self.a[("INPUT", v, "hardwaregain")] = "40"
            self.a[("INPUT", v, "gain_control_mode")] = "manual"
            self.a[("INPUT", v, "rf_bandwidth")] = "18000000"
            self.a[("OUTPUT", v, "hardwaregain")] = "-40.00"
            self.a[("OUTPUT", v, "rf_bandwidth")] = "18000000"
        self.a[("INPUT", "voltage0", "sampling_frequency")] = "30720000"
        self.a[("OUTPUT", "altvoltage0", "frequency")] = "2400000000"
        self.a[("OUTPUT", "altvoltage1", "frequency")] = "2450000000"
        self.a[("OUTPUT", "altvoltage1", "powerdown")] = "1"
        self.a[("INPUT", "out", "voltage_filter_fir_en")] = "0"
        self.a[("DEBUG", "", "loopback")] = "0"
        self.fir_loaded = False
        self.rx_mask = self.tx_mask = 0
        self.rx_open = self.tx_open = False
        self.rx_buf = bytearray()
        self.tx_q = deque()                           # complex64 blocks, one row per TX chain
        self.tx_qn = 0
        self.tx_nsamp = 0
        self.tx_cyclic = None
        self.cv = threading.Condition(bus.lk)
        self.under = self.over = 0
        self.rate_bad_logged = False
        self.cyc_pos = 0
        self.cyc_pending = False

    # -- attributes -----------------------------------------------------------------------------------------------
    def num(self, d, c, at, dflt=0.0):
        try:
            return float(self.a.get((d, c, at), dflt))
        except ValueError:
            return dflt

    def rate(self):
        return self.num("INPUT", "voltage0", "sampling_frequency")

    def write(self, d, c, at, val):
        """The board's answer to an attribute write: 0 or a negative errno."""
        if at == "sampling_frequency":
            try:
                r = float(val)
            except ValueError:
                return -EINVAL
            fir = self.a.get(("INPUT", "out", "voltage_filter_fir_en")) == "1" and self.fir_loaded
            if r < (RATE_MIN_FIR if fir else RATE_MIN) or r > 61.44e6:
                return -EINVAL
            br = self.bus.rate
            if br and abs(r - br) > 0.5 and self.bus.any_open():
                self.bus.log(f"board {self.k}: refused {r:.0f} S/s, the bus runs {br:.0f} S/s")
                return -EBUSY
            for x in ("INPUT", "OUTPUT"):
                for ch in range(self.nch):
                    self.a[(x, f"voltage{ch}", "sampling_frequency")] = f"{r:.0f}"
            return 0
        if at == "frequency" and c.startswith("altvoltage"):
            try:
                f = float(val)
            except ValueError:
                return -EINVAL
            if f < F_MIN or f > F_MAX:
                return -EINVAL
        if c.startswith("voltage") and c[7:].isdigit() and int(c[7:]) >= self.nch and d in ("INPUT", "OUTPUT"):
            return -ENOENT
        if at == "filter_fir_config":
            self.fir_loaded = "DEC 4" in val
            return 0
        self.a[(d, c, at)] = val
        return 0

    def read(self, d, c, at):
        if (d, c, at) in self.a:
            return self.a[(d, c, at)]
        if c.startswith("voltage") and c[7:].isdigit() and int(c[7:]) >= self.nch:
            return None
        return "0"

    def lo_rx(self):
        return self.num("OUTPUT", "altvoltage0", "frequency")

    def lo_tx(self):
        return self.num("OUTPUT", "altvoltage1", "frequency")

    def tx_powered(self):
        return self.a.get(("OUTPUT", "altvoltage1", "powerdown"), "1") == "0"

    def loopback(self):
        return self.a.get(("DEBUG", "", "loopback"), "0") == "1"

    def xml(self):
        def chans(kind):
            return "".join(f'<channel id="voltage{i}" type="{kind}" />' for i in range(2 * self.nch))
        model = "Analog Devices PlutoSDR Rev.C (Z7010-AD9363A)" + (" 2r2t" if self.nch > 1 else "") + ", pluto_sim"
        return ('<?xml version="1.0" encoding="utf-8"?><context name="network" description="pluto_sim">'
                f'<context-attribute name="hw_model" value="{model}" />'
                f'<context-attribute name="hw_serial" value="sim{self.k:04d}" />'
                '<context-attribute name="fw_version" value="v0.38-sim" />'
                f'<device id="{PHY}" name="ad9361-phy"></device>'
                f'<device id="{TXDEV}" name="cf-ad9361-dds-core-lpc">{chans("output")}</device>'
                f'<device id="{RXDEV}" name="cf-ad9361-lpc">{chans("input")}</device>'
                '</context>\n')


class Bus:
    def __init__(self, args):
        self.args = args
        self.lk = threading.Lock()
        self.rate = 0.0
        self.boards = [Board(self, k, n) for k, n in enumerate(args.chains)]
        self.paths = {}
        for p in args.path or []:
            ab, db = p.split("=")
            a, b = ab.split(">")
            self.paths[(int(a), int(b))] = float(db)
        self.phase = {}
        self.hfix = {}                                # board, chain, board, chain -> complex gain
        for p in args.hpath or []:
            ab, v = p.split("=")
            a, b = ab.split(">")
            db, _, deg = v.partition(",")
            ka, ca = (int(x) for x in a.split("."))
            kb, cb = (int(x) for x in b.split("."))
            self.hfix[(ka, ca, kb, cb)] = 10.0 ** (-float(db) / 20.0) * np.exp(1j * math.radians(float(deg or 0.0)))
        self.fade = {}                                # TX board, RX board -> its 2 by 2 draw and the draw's epoch
        rho = bessel_j0(2.0 * math.pi * args.spacing) if args.spacing is not None else 0.0
        c, s = (math.sqrt(1.0 + rho) + math.sqrt(1.0 - rho)) / 2.0, (math.sqrt(1.0 + rho) - math.sqrt(1.0 - rho)) / 2.0
        self.corr = np.array([[c, s], [s, c]])        # square root of the 2 chain correlation matrix: c^2+s^2 = 1, 2cs = rho
        self.frng = np.random.default_rng(args.fade_seed) if args.fade_seed is not None else None
        self.t_bus = 0.0
        self.keys = {}                                # board, chain -> the burst's start and peak
        self.quiet = {}
        self.keylog = open(args.keylog, "a", buffering=1) if args.keylog else None
        self.rng = np.random.default_rng(1)
        self.late = 0

    def log(self, s):
        print(f"[{self.t_bus:9.2f}] {s}", flush=True)

    def any_open(self):
        return any(b.rx_open or b.tx_open for b in self.boards)

    def pair_gain(self, pk):
        """The complex gain of one TX chain to RX chain pair, on top of the board path."""
        h = self.hfix.get(pk, 1.0)
        if self.frng is None or pk[0] == pk[2]:
            return h
        ep = int(self.t_bus // self.args.fade_s) if self.args.fade_s > 0 else 0
        bk = (pk[0], pk[2])
        f = self.fade.get(bk)
        if f is None or f[1] != ep:
            g = (self.frng.standard_normal((2, 2)) + 1j * self.frng.standard_normal((2, 2))) / math.sqrt(2.0)
            f = (self.corr @ g @ self.corr, ep)       # TX chains by RX chains, the same spacing at both ends
            self.fade[bk] = f
        return h * f[0][pk[1], pk[3]]

    def path_db(self, k, b):
        if k == b:
            return self.args.iso_db
        return self.paths.get((k, b), self.args.loss_db)

    # -- one block of the bus -------------------------------------------------------------------------------------
    def tx_block(self, bd, B):
        """bd's TX chains for this block, one complex64 row per chain, or None; taken from its queue."""
        if not bd.tx_open or not bd.tx_mask:
            return None
        nt = bin(bd.tx_mask).count("1")
        if bd.tx_cyclic is not None:
            cyc = bd.tx_cyclic
            reps = int(math.ceil((bd.cyc_pos + B) / cyc.shape[1])) + 1
            x = np.tile(cyc, (1, reps))[:, bd.cyc_pos:bd.cyc_pos + B]
            bd.cyc_pos = (bd.cyc_pos + B) % cyc.shape[1]
            return x
        out = np.zeros((nt, B), np.complex64)
        got = 0
        while got < B and bd.tx_q:
            h = bd.tx_q[0]
            m = min(B - got, h.shape[1])
            out[:, got:got + m] = h[:, :m]
            got += m
            if m == h.shape[1]:
                bd.tx_q.popleft()
            else:
                bd.tx_q[0] = h[:, m:]
        bd.tx_qn -= got
        if got < B:
            bd.under += 1
        bd.cv.notify_all()
        return out

    def note_keys(self, k, chains, x, t):
        for i, c in enumerate(chains):
            lv = dbfs(x[i])
            key = (k, c)
            if lv > KEY_DBFS:
                if key not in self.keys:
                    self.keys[key] = [t, lv]
                else:
                    self.keys[key][1] = max(self.keys[key][1], lv)
                self.quiet[key] = 0
            elif key in self.keys:
                self.quiet[key] = self.quiet.get(key, 0) + 1
                if self.quiet[key] >= 2:
                    t0, pk = self.keys.pop(key)
                    if self.keylog:
                        self.keylog.write(f"KEY board={k} chain={c} t0={t0:.3f} t1={t:.3f} peak_dbfs={pk:.1f}\n")

    def step(self):
        """One block: every board's TX, mixed into every board's RX."""
        rate = self.rate
        B = int(round(rate / BLK_DIV))
        t = self.t_bus
        tx = {}
        for bd in self.boards:
            if abs(bd.rate() - rate) > 0.5:
                if (bd.rx_open or bd.tx_open) and not bd.rate_bad_logged:
                    self.log(f"board {bd.k}: runs {bd.rate():.0f} S/s, the bus {rate:.0f}: off the bus")
                    bd.rate_bad_logged = True
                continue
            x = self.tx_block(bd, B)
            if x is None:
                continue
            chains = [c for c in range(bd.nch) if bd.tx_mask & (1 << c)]
            self.note_keys(bd.k, chains, x, t)
            for i, c in enumerate(chains):
                if np.any(x[i]):
                    att = -bd.num("OUTPUT", f"voltage{c}", "hardwaregain", -40.0)
                    tx[(bd.k, c)] = (x[i], att, bd.lo_tx(), bd.tx_powered())
        n = np.arange(B, dtype=np.float64)
        sig = 10.0 ** (self.args.noise_dbfs / 20.0) / math.sqrt(2.0)
        for bd in self.boards:
            if not bd.rx_open or not bd.rx_mask or abs(bd.rate() - rate) > 0.5:
                continue
            chains = [c for c in range(bd.nch) if bd.rx_mask & (1 << c)]
            frame = np.zeros((len(chains), B), np.complex128)
            for i, c in enumerate(chains):
                acc = (self.rng.standard_normal(B) + 1j * self.rng.standard_normal(B)) * sig
                gain = bd.num("INPUT", f"voltage{c}", "hardwaregain", 40.0)
                half_bw = 0.5 * min(bd.num("INPUT", f"voltage{c}", "rf_bandwidth", rate), rate)
                lb = bd.loopback()
                for (k, tc), (x, att, lo, powered) in tx.items():
                    if lb:                             # digital loopback: chain c's TX samples as they are, LO or not
                        if k == bd.k and tc == c:
                            acc += x
                        continue
                    if not powered:
                        continue
                    df = lo - bd.lo_rx()
                    if abs(df) > half_bw:
                        continue
                    g = 10.0 ** ((gain - att - self.path_db(k, bd.k)) / 20.0)
                    pk = (k, tc, bd.k, c)
                    ph0 = self.phase.get(pk, 0.0)
                    w = 2.0 * math.pi * df / rate
                    acc += g * self.pair_gain(pk) * x * np.exp(1j * (ph0 + w * n))
                    self.phase[pk] = (ph0 + w * B) % (2.0 * math.pi)
                frame[i] = acc
            q = np.empty((B, 2 * len(chains)), np.int16)
            s = np.clip(np.round(frame * RX_FS), -32768, 32767)
            for i in range(len(chains)):
                q[:, 2 * i] = s[i].real
                q[:, 2 * i + 1] = s[i].imag
            bd.rx_buf += q.tobytes()
            cap = int(2.0 * rate) * 4 * len(chains)
            if len(bd.rx_buf) > cap:                  # nobody read for 2 s: the oldest is lost, as an overflow
                del bd.rx_buf[:len(bd.rx_buf) - cap]
                bd.over += 1
            bd.cv.notify_all()
        self.t_bus += B / rate

    def run(self):
        last_stat = time.monotonic()
        t_next = None
        while True:
            with self.lk:
                rate = self.rate if self.any_open() else 0.0
            if not rate:
                t_next = None
                time.sleep(0.02)
                continue
            now = time.monotonic()
            if t_next is None:
                t_next = now
            if now < t_next:
                time.sleep(t_next - now)
            elif now - t_next > 0.5:                  # fell behind: start the clock again, counted
                self.late += 1
                t_next = now
            with self.lk:
                self.step()
            t_next += 1.0 / BLK_DIV
            if self.args.stat_s and time.monotonic() - last_stat > self.args.stat_s:
                last_stat = time.monotonic()
                with self.lk:
                    for bd in self.boards:
                        if bd.rx_open or bd.tx_open:
                            self.log(f"board {bd.k}: rate {bd.rate():.0f} rx_lo {bd.lo_rx():.0f} tx_lo {bd.lo_tx():.0f} "
                                     f"rx {bd.rx_mask:x} tx {bd.tx_mask:x} powered {int(bd.tx_powered())} "
                                     f"loopback {int(bd.loopback())} under {bd.under} over {bd.over} late {self.late}")


class Conn(threading.Thread):
    """One client connection to one board: the control, RX or TX socket of sdr_pluto.c."""

    def __init__(self, bus, bd, sk):
        super().__init__(daemon=True)
        self.bus, self.bd, self.sk = bus, bd, sk
        self.buf = b""
        self.timeout_ms = 5000

    def need(self, n):
        while len(self.buf) < n:
            d = self.sk.recv(65536)
            if not d:
                raise EOFError
            self.buf += d
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def line(self):
        while b"\n" not in self.buf:
            d = self.sk.recv(65536)
            if not d:
                raise EOFError
            self.buf += d
        ln, self.buf = self.buf.split(b"\n", 1)
        return ln.decode("ascii", "replace").strip()

    def say(self, v, payload=b""):
        self.sk.sendall(f"{v}\n".encode() + payload)

    def run(self):
        try:
            while True:
                ln = self.line()
                if ln:
                    self.cmd(ln.split())
        except (EOFError, OSError):
            pass
        finally:
            try:
                self.sk.close()
            except OSError:
                pass

    def cmd(self, t):
        bd, op = self.bd, t[0].upper()
        if op == "PRINT":
            x = bd.xml().encode()
            self.say(len(x), x)
        elif op == "VERSION":
            self.sk.sendall(b"0.25.0000000\n")
        elif op == "TIMEOUT":
            self.timeout_ms = int(t[1]) if len(t) > 1 else 5000
            self.say(0)
        elif op == "EXIT":
            raise EOFError
        elif op == "READ":
            d, c, at = self.attr_key(t[2:])
            with self.bus.lk:
                v = bd.read(d, c, at)
            if v is None:
                self.say(-ENOENT)
            else:
                x = (v + "\n").encode()
                self.say(len(x), x)
        elif op == "WRITE":
            n = int(t[-1])
            d, c, at = self.attr_key(t[2:-1])
            val = self.need(n).rstrip(b"\0").decode("ascii", "replace")
            with self.bus.lk:
                rc = bd.write(d, c, at, val)
            self.say(n if rc == 0 else rc)
        elif op == "OPEN":
            self.open(t)
        elif op == "CLOSE":
            with self.bus.lk:
                if t[1] == RXDEV:
                    bd.rx_open, bd.rx_mask, bd.rx_buf = False, 0, bytearray()
                elif t[1] == TXDEV:
                    bd.tx_open, bd.tx_mask, bd.tx_cyclic = False, 0, None
                    bd.tx_q.clear()
                    bd.tx_qn = 0
                bd.cv.notify_all()
            self.say(0)
        elif op == "READBUF":
            self.readbuf(int(t[2]))
        elif op == "WRITEBUF":
            self.writebuf(int(t[2]))
        else:
            self.say(-ENOSYS)

    @staticmethod
    def attr_key(rest):
        """WRITE / READ arguments after the device: [attr], [DEBUG attr] or [dir chan attr]."""
        if len(rest) == 1:
            return ("DEV", "", rest[0])
        if len(rest) == 2:
            return (rest[0].upper(), "", rest[1])
        return (rest[0].upper(), rest[1], rest[2])

    def open(self, t):
        bd = self.bd
        dev, nsamp, mask = t[1], int(t[2]), int(t[3], 16)
        cyclic = len(t) > 4 and t[4].upper() == "CYCLIC"
        chains = 0
        for c in range(8):
            if mask & (3 << (2 * c)):
                if c >= bd.nch:
                    self.say(-EINVAL)
                    return
                chains |= 1 << c
        with self.bus.lk:
            r = bd.rate()
            if self.bus.rate and abs(r - self.bus.rate) > 0.5 and self.bus.any_open():
                self.bus.log(f"board {bd.k}: OPEN at {r:.0f} S/s refused, the bus runs {self.bus.rate:.0f}")
                self.say(-EBUSY)
                return
            if not self.bus.any_open():
                self.bus.rate = r
                self.bus.log(f"bus rate {r:.0f} S/s, set by board {bd.k}")
            if dev == RXDEV:
                bd.rx_mask, bd.rx_open, bd.rx_buf = chains, True, bytearray()
            elif dev == TXDEV:
                bd.tx_mask, bd.tx_open, bd.tx_nsamp = chains, True, nsamp
                bd.tx_cyclic = None
                bd.cyc_pending = cyclic
                bd.tx_q.clear()
                bd.tx_qn = 0
            else:
                self.say(-ENOENT)
                return
        self.say(0)

    def readbuf(self, want):
        bd = self.bd
        end = time.monotonic() + self.timeout_ms / 1000.0
        with self.bus.lk:
            if not bd.rx_open:
                self.say(-EINVAL)
                return
            while len(bd.rx_buf) < want:
                left = end - time.monotonic()
                if left <= 0 or not bd.rx_open:
                    self.say(-ETIMEDOUT)
                    return
                bd.cv.wait(left)
            data = bytes(bd.rx_buf[:want])
            del bd.rx_buf[:want]
            mask = 0
            for c in range(bd.nch):
                if bd.rx_mask & (1 << c):
                    mask |= 3 << (2 * c)
        self.sk.sendall(f"{want}\n{mask:08x}\n".encode() + data)

    def writebuf(self, n):
        bd = self.bd
        with self.bus.lk:
            if not bd.tx_open:
                self.say(-EINVAL)
                return
            nt = bin(bd.tx_mask).count("1")
        self.say(n)
        raw = self.need(n)
        x = np.frombuffer(raw, np.int16).astype(np.float32).reshape(-1, 2 * nt) / TX_FS
        blk = np.empty((nt, x.shape[0]), np.complex64)
        for i in range(nt):
            blk[i] = x[:, 2 * i] + 1j * x[:, 2 * i + 1]
        end = time.monotonic() + self.timeout_ms / 1000.0
        with self.bus.lk:
            if bd.cyc_pending:
                bd.tx_cyclic, bd.cyc_pos = blk, 0
                bd.cyc_pending = False
            else:
                while bd.tx_open and bd.tx_qn >= 4 * max(bd.tx_nsamp, 1):   # four kernel buffers queued: wait
                    left = end - time.monotonic()
                    if left <= 0:
                        self.say(-ETIMEDOUT)
                        return
                    bd.cv.wait(left)
                bd.tx_q.append(blk)
                bd.tx_qn += blk.shape[1]
        self.say(n)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--boards", type=int, default=2)
    ap.add_argument("--base-port", type=int, default=30431)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--chains", default="", help="RX/TX chains per board, comma-separated: 1 or 2")
    ap.add_argument("--loss-db", type=float, default=30.0)
    ap.add_argument("--iso-db", type=float, default=50.0)
    ap.add_argument("--path", action="append", help="A>B=DB: the path from board A's TX to board B's RX")
    ap.add_argument("--hpath", action="append", help="A.c>B.d=DB,DEG: one TX chain to RX chain pair's extra loss and phase")
    ap.add_argument("--fade-seed", type=int, help="Rayleigh block fading on every pair between boards, this seed")
    ap.add_argument("--fade-s", type=float, default=2.0, help="seconds a fading draw holds")
    ap.add_argument("--spacing", type=float, help="antenna spacing in wavelengths on 2 chain boards; the fades correlate")
    ap.add_argument("--noise-dbfs", type=float, default=-75.0)
    ap.add_argument("--keylog")
    ap.add_argument("--ready")
    ap.add_argument("--stat-s", type=float, default=5.0)
    a = ap.parse_args()
    ch = [int(x) for x in a.chains.split(",") if x.strip()] if a.chains else []
    ch += [1] * (a.boards - len(ch))
    if len(ch) != a.boards or any(c not in (1, 2) for c in ch):
        ap.error("--chains takes 1 or 2 per board, at most --boards entries")
    a.chains = ch
    bus = Bus(a)
    socks = []
    for k in range(a.boards):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((a.bind, a.base_port + k))
        s.listen(8)
        socks.append(s)

        def serve(s=s, bd=bus.boards[k]):
            while True:
                c, _ = s.accept()
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                Conn(bus, bd, c).start()
        threading.Thread(target=serve, daemon=True).start()
    ready = "PLUTO_SIM READY " + " ".join(f"board{k}={a.bind}:{a.base_port + k}/{ch[k]}ch" for k in range(a.boards))
    print(ready, flush=True)
    if a.ready:
        with open(a.ready, "w") as f:
            f.write(ready + "\n")
    try:
        bus.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main())
