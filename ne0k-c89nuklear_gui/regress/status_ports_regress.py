"""The control port's status lines for the link bond and M-ary CSS: what the TCP control port and the serial console
both answer, since both run ctl_cmd.

    python3 regress/status_ports_regress.py <ne0k-nuklear binary> [work dir]   (from ne0k-c89nuklear_gui/)

1. bond off: HELP lists BOND, BOND replies ERR, INFO has no bond lines.
2. bond on, port 1 a TX leg and port 2 an RX leg on null: devices, Link type P2P: BOND lists bond.legs, bond.tx,
   bond.rx and one bond.legK line a leg; BOND LEGS adds @1 and @2 port lines naming the leg; BOND RESET zeroes the
   counters; @1 INFO names the leg; INFO carries the same bond lines.
3. M-ary CSS on loop: css.mary names the bits, M and preamble set, css.receiver=mary, css.mary.rx and css.mary.last
   are there and the binary tier lines are not.

Receive diversity, mimo.rx, needs two clock-shared I/Q chains; iq_link_regress.py checks its counters in virtual time.
"""
import os, sys, tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from c89node import Node

BIN = os.path.abspath(sys.argv[1])
WORK = sys.argv[2] if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="status_ports_")
PORT = 5731
fails = []


def fail(m):
    print("  FAIL", m)
    fails.append(m)


def has(lines, prefix):
    return [l for l in lines if l.startswith(prefix)]


n = Node(BIN, WORK, PORT)
try:
    print("1. bond off")
    if not any("BOND" in l for l in n.ctl("HELP")):
        fail("HELP does not list BOND")
    r = n.ctl("BOND")
    if not r[-1].startswith("ERR"):
        fail(f"BOND with the bond off replied {r[-1]!r}, not ERR")
    if has(n.ctl("INFO"), "bond."):
        fail("INFO prints bond lines with the bond off")

    print("2. bond on: one TX and one RX leg on null: devices")
    for cmd in ("SET general.topology p2p", "SET ports.p1_tx null:", "SET ports.p2_rx null:", "SET bond.p1_leg tx",
                "SET bond.p2_leg rx", "SET bond.enabled True", "AUDIO OPEN loop: loop:", "POWER ON"):
        n.ok(cmd)
    r = n.ok("BOND")
    for want in ("bond.legs=", "bond.tx ", "bond.rx ", "bond.leg1=tx ", "bond.leg2=rx "):
        if not has(r, want):
            fail(f"BOND has no {want!r} line: {r}")
    if has(r, "bond.leg3="):
        fail("BOND prints a line for port 3, which is no leg")
    leg2 = (has(r, "bond.leg2=rx ") or [""])[0]
    for k in ("bytes=", "segs=", "bad_crc=", "last_rx_s=", "last_seg_s="):
        if leg2 and k not in leg2:
            fail(f"bond.leg2 has no {k}: {leg2}")
    r = n.ok("BOND LEGS")
    if not has(r, "@1 port.bond_leg=tx"):
        fail(f"BOND LEGS has no @1 port.bond_leg=tx line: {r}")
    if not has(r, "@2 port.bond_leg=rx"):
        fail(f"BOND LEGS has no @2 port.bond_leg=rx line: {r}")
    if n.ok("BOND RESET")[-1] != "OK counters reset":
        fail("BOND RESET did not reply OK counters reset")
    tx = (has(n.ok("BOND"), "bond.tx ") or [""])[0]
    if "msgs=0 " not in tx:
        fail(f"bond.tx after BOND RESET: {tx}")
    if not has(n.ctl("@1 INFO"), "port.bond_leg=tx"):
        fail("@1 INFO does not name the TX leg")
    if not has(n.ctl("INFO"), "bond.leg1=tx "):
        fail("INFO lacks the bond.leg1 line")
    n.ok("SET bond.enabled False")
    n.ok("POWER OFF")

    print("3. M-ary CSS on loop")
    for cmd in ("SET general.modem css", "SET css.modulation mary", "SET css.mary_bits 4", "POWER ON"):
        n.ok(cmd)
    r = n.ctl("INFO")
    m = (has(r, "css.mary=") or [""])[0]
    if "bits " not in m or " M " not in m or "preamble" not in m:
        fail(f"css.mary line: {m!r}")
    if not has(r, "css.receiver=mary"):
        fail(f"css.receiver is {has(r, 'css.receiver=')}, not mary")
    if not has(r, "css.mary.rx=state "):
        fail("INFO has no css.mary.rx line")
    if not has(r, "css.mary.last=score "):
        fail("INFO has no css.mary.last line")
    if has(r, "css.tier4_runs=") or has(r, "css.grid_ppm="):
        fail("INFO prints the binary receiver's tier lines in M-ary")
finally:
    n.stop()

print("FAIL" if fails else "PASS", f"{len(fails)} problem(s), log {n.logpath}")
sys.exit(1 if fails else 0)
