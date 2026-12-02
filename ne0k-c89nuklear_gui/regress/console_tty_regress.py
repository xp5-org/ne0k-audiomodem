"""Serial console, NE0K_SERIAL, in both remote.console_mode values, on a pty as a terminal would see it.

    python3 regress/console_tty_regress.py <ne0k-nuklear binary> [work dir]   (from ne0k-c89nuklear_gui/)

protocol: the greeting, a command answered with OK and nothing echoed.
tty, switched with SET on the TCP control port: the banner and prompt; typed bytes echoed; backspace, DEL and Ctrl-U
erase with backspace-space-backspace; an arrow key's escape sequence dropped; /command runs a command; a plain line is
SEND <line>; Ctrl-C drops the line; a line the modem prints while a line is being typed comes above the prompt, which
comes back with the typed part; /set remote.console_mode protocol hands the port back, with the greeting and no echo.  The modem is in its loopback demo, no audio
open, so every SEND is decoded at once and comes back as a received message.
PASS = all of it holds."""
import os, pty, select, sys, tempfile, time, tty

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "regress"))
from c89node import Node  # noqa: E402

BIN = os.path.abspath(sys.argv[1])
D = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="console_tty_")
os.makedirs(D, exist_ok=True)
fails = []

master, slave = pty.openpty()
tty.setraw(master)
spath = os.ttyname(slave)
PROMPT = b"ne0k> "


def read_for(secs, until=None):
    out, end = b"", time.monotonic() + secs
    while time.monotonic() < end:
        r, _, _ = select.select([master], [], [], 0.05)
        if r:
            out += os.read(master, 4096)
            if until is not None and until in out:
                time.sleep(0.15)
                r, _, _ = select.select([master], [], [], 0.05)
                if r:
                    out += os.read(master, 4096)
                break
    return out


def type_(b, secs=1.0, until=None):
    os.write(master, b)
    return read_for(secs, until)


def check(ok, what, got):
    print(("PASS " if ok else "FAIL ") + what + ("" if ok else f"   got {got!r}"))
    if not ok:
        fails.append(what)


n = Node(BIN, D, 7631, env_extra={"NE0K_SERIAL": spath})
try:
    g = read_for(3, b"\r\n")
    check(b"OK ne0k-control 1" in g, "protocol: greeting on open", g)
    r = type_(b"INFO\r", 3, b"\r\nOK")
    check(r.startswith(b"version=") and b"\r\nOK" in r, "protocol: INFO answered with OK, nothing echoed", r[:80])

    n.ok("SET remote.console_mode tty")
    b = read_for(3, PROMPT)
    check(b"ne0k modem console" in b and b.endswith(PROMPT), "tty: banner, then the prompt", b)

    r = type_(b"/infx", 0.5)
    check(r == b"/infx", "tty: typed bytes echoed", r)
    r = type_(b"\x7f\x08", 0.5)
    check(r == b"\b \b\b \b", "tty: DEL and backspace erase one character each", r)
    r = type_(b"fo\x1b[A\x1bOB", 0.5)
    check(r == b"fo", "tty: arrow-key escape sequences dropped", r)
    r = type_(b"\r", 3, b"\r\nOK")
    check(r.startswith(b"\r\nversion=") and b"/info" not in r, "tty: /info runs INFO", r[:80])
    r += read_for(1, PROMPT)
    check(r.endswith(PROMPT), "tty: the prompt after the answer", r[-40:])

    r = type_(b"zz\x15", 0.5)
    check(r == b"zz\b \b\b \b", "tty: Ctrl-U erases the line", r)
    r = type_(b"abc\x03", 0.8)
    check(r == b"abc^C\r\n" + PROMPT, "tty: Ctrl-C drops the line, new prompt", r)

    r = type_(b"/STATUS\r\n", 2, PROMPT)
    check(b"CTS 1" in r and r.count(PROMPT) == 1, "tty: CR LF is one Enter; /STATUS answered", r)

    r = type_(b"hello tty\r", 3, PROMPT)
    check(b"OK queued" in r, "tty: a plain line goes to SEND", r)
    check(b"RX: hello tty\r\n" in r, "tty: the demo loopback's decode prints as RX: text", r)

    type_(b"par", 0.5)
    n.ok("SEND from\x01tcp")                              # the demo transfer decodes it: an RX line nobody typed for
    a = read_for(3, PROMPT + b"par")
    blank = b"\r" + b" " * (len(PROMPT) + 3) + b"\r"
    check(a == blank + b"RX: from\\x01tcp\r\n" + PROMPT + b"par" or a == blank + b"RX: from.tcp\r\n" + PROMPT + b"par",
          "tty: an async line prints above the prompt, the typed part kept; a byte that does not print is '.'", a)
    type_(b"\x15", 0.3)

    r = type_(b"/set remote.console_mode protocol\r", 3, b"OK ne0k-control 1")
    check(b"OK ne0k-control 1" in r, "tty -> protocol: the greeting again", r)
    read_for(0.5)
    r = type_(b"STATUS\r", 2, b"\r\nOK")
    check(not r.startswith(b"STATUS") and b"OK" in r and PROMPT not in r, "protocol again: no echo, no prompt", r)
finally:
    n.stop()

print("CONSOLE TTY " + ("FAIL: " + "; ".join(fails) if fails else "PASS"))
sys.exit(1 if fails else 0)
