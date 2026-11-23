"""A headless c89 node for the regress scripts: control port, its stdout log with arrival times, CAPTURE as numpy.

    n = Node(binary, workdir, port)          # starts it; n.ctl("INFO") -> reply lines; n.info() -> dict
    n.wait_log(r"hs tx probe", 30)           # -> (t, line) of the first matching line after n.mark(), or None
    n.lines_since(mark)                      # [(t, line)], t = seconds since the node started
    n.capture(secs) -> (fs, float32 array)   # CAPTURE: the last secs of the receive stream (loop: = our own TX)
    n.stop()
"""
import base64, io, os, re, socket, subprocess, threading, time, wave

import numpy as np


class Node:
    def __init__(self, binary, workdir, port, env_extra=None, argv=None, cwd=None, connect_s=5.0):
        """argv: another program with the same control protocol (the Qt GUI: python -m modemgui gui --control-port P),
        started in cwd and given connect_s to open its port; binary is then unused."""
        os.makedirs(os.path.join(workdir, "home"), exist_ok=True)
        self.dir, self.port = workdir, port
        env = dict(os.environ, HOME=os.path.join(workdir, "home"), XDG_CONFIG_HOME=os.path.join(workdir, "home"))
        env.update(env_extra or {})
        self.logpath = os.path.join(workdir, f"node{port}.log")
        self.t0 = time.monotonic()
        argv = argv or [binary, "--headless", "--control-port", str(port), "--control-bind", "127.0.0.1"]
        self.p = subprocess.Popen(argv, env=env, cwd=cwd or workdir, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.log, self._lk = [], threading.Lock()
        self._fh = open(self.logpath, "w")
        threading.Thread(target=self._read, daemon=True).start()
        end = time.monotonic() + connect_s
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", port), timeout=60)
                break
            except OSError:
                if time.monotonic() > end or self.p.poll() is not None:
                    raise RuntimeError(f"{argv[0]}: control port {port} never opened (log {self.logpath})")
                time.sleep(0.1)
        self.f = self.sock.makefile("rw")
        self.f.readline()

    def _read(self):
        for line in self.p.stdout:
            line = line.rstrip("\n")
            self._fh.write(line + "\n"); self._fh.flush()
            with self._lk:
                self.log.append((time.monotonic() - self.t0, line))

    def now(self):
        return time.monotonic() - self.t0

    def ctl(self, cmd):
        self.f.write(cmd + "\n"); self.f.flush()
        out = []
        while True:
            line = self.f.readline().rstrip("\n")
            out.append(line)
            if line.startswith(("OK", "ERR")):
                return out

    def ok(self, cmd):
        r = self.ctl(cmd)
        if r[-1].startswith("ERR"):
            raise RuntimeError(f"{cmd}: {r[-1]}")
        return r

    def info(self):
        return dict(l.split("=", 1) for l in self.ctl("INFO") if "=" in l)

    def mark(self):
        with self._lk:
            return len(self.log)

    def lines_since(self, mark):
        with self._lk:
            return list(self.log[mark:])

    def wait_log(self, pattern, timeout, mark=0):
        rx, end = re.compile(pattern), time.monotonic() + timeout
        while True:
            for t, l in self.lines_since(mark):
                if rx.search(l):
                    return t, l
            if time.monotonic() > end:
                return None
            time.sleep(0.1)

    def capture(self, secs):
        r = self.ok(f"CAPTURE {secs}")
        b64 = next(l.split("=", 1)[1] for l in r if l.startswith("capture.wav_b64="))
        w = wave.open(io.BytesIO(base64.b64decode(b64)))
        x = np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float32) / 32768.0
        return w.getframerate(), x

    def stop(self):
        try:
            self.ctl("QUIT")
        except Exception:
            pass
        self.p.terminate()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()
