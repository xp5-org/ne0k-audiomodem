"""fpucheck.c against the Qt app's engine/fpucheck.py, and both against real FPU faults.
    python3 regress/fpucheck_regress.py <work dir> [ne0k-nuklear binary]
Builds regress/fpucheck_drv.c three ways: strict C89, with the x87 doing the double arithmetic and its precision
control word set, and with the C99 rounding modes.  PASS =
  - a correct FPU passes every check in C and in Python;
  - each injected fault fails exactly that check, with the same summary line in C and in Python;
  - an x87 left at single precision, the Direct3D and old DOS extender setting, fails with a 23-bit mantissa, and the
    double and extended settings pass;
  - round toward zero, up and down each fail, with the same summary in C and in Python;
  - the binary, when given, logs the verdict at start, answers FPU and INFO on the control port with and without an
    injected fault, and its --selftest prints PASS fpu.
Control port 5631 on 127.0.0.1.  Exit 0 = pass."""
import ctypes
import ctypes.util
import os
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "..", "ne0k-pyqt6-gui"))
from modemgui.engine import fpucheck as F     # noqa: E402

W = sys.argv[1]
BIN = sys.argv[2] if len(sys.argv) > 2 else None
os.makedirs(W, exist_ok=True)
fails = 0


def check(ok, what):
    global fails
    print(("  ok   " if ok else "  FAIL ") + what, flush=True)
    fails += not ok


def build(name, flags):
    out = os.path.join(W, name)
    cmd = ["cc"] + flags + ["-O2", "-I" + HERE, "-o", out, os.path.join(HERE, "regress", "fpucheck_drv.c"),
                            os.path.join(HERE, "fpucheck.c"), os.path.join(HERE, "fftc.c"), "-lm"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    check(r.returncode == 0, f"build {name}: {' '.join(flags)}" + (f"\n{r.stderr}" if r.returncode else ""))
    return out


def crun(exe, *args):
    r = subprocess.run([exe] + list(args), capture_output=True, text=True)
    rows = dict(ln.split("=", 1) for ln in r.stdout.splitlines() if "=" in ln)
    return r.returncode, rows


def strip_time(s):
    return s.split(" in ")[0] if s.startswith("ok:") else s


STRICT = ["-std=c89", "-pedantic", "-Wall", "-Wextra", "-Wdeclaration-after-statement", "-Werror"]
c89 = build("drv_c89", STRICT)
x87 = build("drv_x87", ["-std=gnu89", "-mfpmath=387", "-DX87PC"])
fenv = build("drv_fenv", ["-std=c99", "-DFENV"])
if fails:
    sys.exit(1)

print("correct FPU")
rc, rows = crun(c89)
py = F.run("")
check(rc == 0 and rows["fpu"].startswith("ok: 52-bit double"), "C: " + rows["fpu"])
check(py.ok and py.mant_bits == 52, "Python: " + py.summary)
check(py.ms < 200 and float(rows["fpu"].split(" in ")[1].split()[0]) < 200, f"quick: C {rows['fpu'].split(' in ')[1]}, "
      f"Python {py.ms:.1f} ms")

print("injected faults")
for inj in list(F.NAMES) + ["fdiv,precision,fft"]:
    rc, rows = crun(c89, inj)
    py = F.run(inj)
    want = "FAULT: " + ", ".join(n + (" 23-bit" if n == "precision" else "") for n in F.NAMES if n in inj.split(","))
    bad_c = sorted(k[4:] for k, v in rows.items() if k.startswith("fpu.") and v.startswith("FAIL"))
    check(rc == 1 and rows["fpu"] == want == py.summary and bad_c == sorted(inj.split(",")),
          f"{inj}: C {rows['fpu']!r}  Python {py.summary!r}")

print("x87 precision control")
for pc, ok in (("0x000", False), ("0x200", True), ("0x300", True)):
    rc, rows = crun(x87, "", pc)
    good = rows["fpu"].startswith("ok") if ok else ("precision 23-bit" in rows["fpu"] and rc == 1)
    check(good, f"PC {pc}: {rows['fpu']}" + ("" if good else "\n" + "\n".join(f"    {k}={v}" for k, v in rows.items())))

print("rounding modes")
libm = ctypes.CDLL(ctypes.util.find_library("m"))
MODES = {"zero": 0xC00, "up": 0x800, "down": 0x400}       # x86 fenv.h FE_TOWARDZERO / FE_UPWARD / FE_DOWNWARD
for mode, fe in MODES.items():
    rc, rows = crun(fenv, "", mode)
    libm.fesetround(fe)
    try:
        py = F.run("")
    finally:
        libm.fesetround(0)
    check(rc == 1 and "rounding" in rows["fpu"] and rows["fpu"] == py.summary,
          f"{mode}: C {rows['fpu']!r}  Python {py.summary!r}")
rc, rows = crun(fenv, "", "near")
check(rc == 0, "near: " + strip_time(rows["fpu"]))

if BIN:
    print("binary")
    r = subprocess.run([BIN, "--selftest"], capture_output=True, text=True, timeout=600)
    check("PASS fpu ok: 52-bit double" in r.stdout, "--selftest: " +
          next((ln for ln in r.stdout.splitlines() if " fpu " in ln), "no fpu line"))
    for inj, want_ok in (("", True), ("precision,libm", False)):
        env = dict(os.environ, NE0K_FPU_INJECT=inj)
        log = open(os.path.join(W, f"headless_{inj or 'none'}.log"), "w")
        p = subprocess.Popen([BIN, "--headless", "--control-port", "5631"], stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            s = None
            for _ in range(50):
                try:
                    s = socket.create_connection(("127.0.0.1", 5631), 1)
                    break
                except OSError:
                    time.sleep(0.2)
            s.sendall(b"FPU\nINFO\nQUIT\n")
            buf, t0 = b"", time.time()
            while b"OK bye" not in buf and time.time() - t0 < 10:
                d = s.recv(65536)
                if not d:
                    break
                buf += d
            lines = buf.decode(errors="replace").splitlines()
        finally:
            p.terminate(); p.wait(10); log.close()
        logtxt = open(os.path.join(W, f"headless_{inj or 'none'}.log")).read()
        fpu_rows = [ln for ln in lines if ln.startswith("fpu=")]
        fpu_ok = "OK" in lines
        if want_ok:
            good = len(fpu_rows) == 2 and all(r.startswith("fpu=ok") for r in fpu_rows) and "fpu check: ok" in logtxt
        else:
            good = (len(fpu_rows) == 2 and all(r == "fpu=FAULT: precision 23-bit, libm" for r in fpu_rows)
                    and "fpu.libm=FAIL" in buf.decode() and "fpu check: WARNING" in logtxt)
        check(good and fpu_ok, f"headless inject={inj or 'none'}: " + " | ".join(fpu_rows))

print("FPUCHECK " + ("PASS" if not fails else f"FAIL {fails}"))
sys.exit(1 if fails else 0)
