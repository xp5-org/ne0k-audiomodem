#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""mode_seq.py -- two-station sequence view of a modes/*.json handshake, run from its rules.

  python3 mode_seq.py link.handshake.json            run every scenario, write out/<id>.seq.<scenario>.svg and .txt
  python3 mode_seq.py --check link.handshake.json    run them and compare with each scenario's expect; exit 1 on a mismatch
  python3 mode_seq.py --trace link.handshake.json    print each scenario's trace

Both stations follow the handshake machine's transitions, the send-turn rules and the listen rules, at the settings'
defaults and the sequence section's air_s burst lengths.  A scenario only names the bursts that are lost.

What the run models, from hs_link.c hsl_poll:
  - one send turn at a time per station: carrier sense while the other station's burst is on the air, at most
    defer_max, then own_gap after our last burst, the burst, tx_tail; the deadline moves by the turn's length
  - during a turn a station neither decodes nor times out, and listening restarts when the turn ends
  - every poll a station decodes the earliest whole burst it listens for that began after it started listening, once
    min_capture has been heard; a message moves the listening start to now
  - retries go up by one on each timeout before the conditions are read, and back to 0 when the state changes
Not modeled: damaged proofs, the rx gate, split probes, the key-up tone, half-window timing of a resent GO.
"""
import json, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROLES = ("initiator", "responder")
SHORT = {"initiator": "I", "responder": "R"}


class Rules:
    def __init__(self, d):
        self.d = d
        self.hs = [m for m in d["machines"] if m["id"] == "handshake"][0]
        self.states = {s["id"]: s for s in self.hs["states"]}
        self.defaults = {s["key"]: s["default"] for s in d["settings"]}
        self.seq = d["sequence"]
        self.timer_s = {k: self.seconds(t["seconds"]) for k, t in d["timers"].items()}

    def seconds(self, expr):
        e = re.sub(r"\b((?:ofdm|general)\.[a-z0-9_]+)", lambda m: repr(float(self.defaults[m.group(1)])), expr)
        return float(eval(e, {"__builtins__": {}}, {"max": max, "min": min}))


class Station:
    def __init__(self, role):
        self.role = role
        self.state = "idle"
        self.retries = 0
        self.deadline = None
        self.queue = []
        self.phase = None
        self.t_turn = 0.0
        self.own_end = -1e9
        self.listen = -20.0
        self.last_poll = -1e9
        self.go_aired = False
        self.burst = None
        self.reason = ""
        self.ended = None


def cond_ok(c, st, ctx):
    """one rule per condition string the rules file uses; a new string must get its rule here"""
    n = ctx["hs_retries"]
    rules = {
        "initiator": st.role == "initiator",
        "responder": st.role == "responder",
        "retries <= ofdm.hs_retries": st.retries <= n,
        "retries > ofdm.hs_retries": st.retries > n,
        "retries + 1 <= ofdm.hs_retries": st.retries + 1 <= n,
        "retries + 1 > ofdm.hs_retries": st.retries + 1 > n,
        "rx_gate open": True,
        "rx_gate closed": False,
        "proof == crc16(BAT_I)": True,
        "proof != crc16(BAT_I)": False,
        "proof == crc16(BAT_R)": True,
        "proof != crc16(BAT_R)": False,
        "responder and link mode half or arq": st.role == "responder" and ctx["link_mode"] in ("half", "arq"),
        "no send turn running": st.phase is None and not st.queue,
    }
    if c not in rules:
        raise SystemExit("mode_seq.py: condition %r has no rule; add it to cond_ok" % c)
    return rules[c]


def on_matches(on, ev):
    if on == ev:
        return True
    if on.startswith("heard_msg:") and ev.startswith("heard_msg:"):
        return ev.split(":", 1)[1] in [x.strip() for x in on.split(":", 1)[1].split(" or ")]
    return False


class Run:
    def __init__(self, rules, sc):
        self.r = rules
        self.sc = sc
        self.st = {k: Station(k) for k in ROLES}
        self.bursts = []
        self.trace = []
        self.sent_n = {}
        self.ctx = {"hs_retries": int(rules.defaults["ofdm.hs_retries"]), "link_mode": sc.get("link_mode", "half")}
        self.t = 0.0

    def log(self, who, kind, text, **kw):
        e = {"t": round(self.t, 2), "who": who, "kind": kind, "text": text}
        e.update(kw)
        self.trace.append(e)

    def lost(self, who, name):
        for k in (name, "*"):
            self.sent_n[(who, k)] = self.sent_n.get((who, k), 0) + 1
        for L in self.sc.get("lose", []):
            if L["from"] == who and L["burst"] in (name, "*"):
                if L.get("nth", 1) == 0 or L["nth"] == self.sent_n[(who, L["burst"])]:
                    return True
        return False

    def fire(self, s, ev):
        """the first transition from s's state on ev whose condition holds; False when none"""
        if ev == "timeout":
            s.retries += 1
        for tr in self.r.hs["transitions"]:
            if tr.get("reachable") is False:
                continue
            if tr["from"] not in (s.state, "*") or not on_matches(tr["on"], ev):
                continue
            if tr.get("if") and not cond_ok(tr["if"], s, self.ctx):
                continue
            self.take(s, tr, ev)
            return True
        return False

    def take(self, s, tr, ev):
        old = s.state
        for a in tr.get("do", []):
            if a.startswith("send "):
                name = re.match(r"send ([A-Z_]+)", a).group(1)
                s.queue.append(name)
            elif a == "retries + 1":
                s.retries += 1
        if tr["to"] != old:
            s.retries = 0
        s.state = tr["to"]
        if tr.get("arm"):
            s.deadline = self.t + self.r.timer_s[tr["arm"]]
            self.log(s.role, "arm", "%s %.0f s" % (tr["arm"], self.r.timer_s[tr["arm"]]), due=round(s.deadline, 2))
        elif s.state != old or self.r.states[s.state].get("final"):
            s.deadline = None
        if tr.get("reason"):
            s.reason = tr["reason"] if tr["reason"] != "the state's name" else old
        self.log(s.role, "move", "%s -> %s" % (old, s.state), on=ev, tr=tr.get("id", ""), frm=old, to=s.state,
                 sends=[a for a in tr.get("do", []) if a.startswith("send ")], retries=s.retries)

    def peer(self, s):
        return self.st["responder" if s.role == "initiator" else "initiator"]

    def air_busy(self, s):
        """hs_link.c air_busy: the other station's burst anywhere in the last busy_look"""
        p, look = self.peer(s).role, self.r.timer_s["busy_look"]
        return any(b["from"] == p and not b["lost"] and b["t0"] <= self.t and b["t1"] > self.t - look for b in self.bursts)

    def step_turn(self, s):
        T = self.r.timer_s
        if s.phase == "cs":
            if self.air_busy(s) and self.t < s.t_turn + T["defer_max"]:
                return
            s.phase = "gap"
        if s.phase == "gap":
            if self.t < s.own_end + T["own_gap"]:
                return
            name = s.queue[0]
            air = float(self.r.seq["air_s"][name])
            b = {"from": s.role, "name": name, "t0": self.t, "t1": self.t + air, "lost": self.lost(s.role, name),
                 "heard": None, "heard_t": None}
            self.bursts.append(b)
            s.burst = b
            s.phase = "play"
            self.log(s.role, "send", name, air=air, lost=b["lost"], waited=round(self.t - s.t_turn, 2))
            return
        if s.phase == "play":
            if self.t < s.burst["t1"]:
                return
            s.phase = "tail"
        if s.phase == "tail":
            if self.t < s.burst["t1"] + T["tx_tail"]:
                return
            s.own_end = s.burst["t1"]
            if s.deadline is not None:
                s.deadline += self.t - s.t_turn
            s.listen = self.t
            if s.burst["name"] == "GO":
                s.go_aired = True
            s.queue.pop(0)
            s.phase = None
            s.burst = None

    def decode(self, s):
        T = self.r.timer_s
        listens = self.r.states[s.state].get("listens", [])
        if not listens or self.t - s.listen <= T["min_capture"]:
            return
        p = self.peer(s).role
        whole = [b for b in self.bursts if b["from"] == p and not b["lost"] and b["heard"] is None
                 and b["t0"] >= s.listen - 1e-9 and b["t1"] <= self.t + 1e-9]
        if "msg" in listens:
            msgs = [b for b in whole if b["name"] != "PROBE"]
            if msgs:
                b = min(msgs, key=lambda x: x["t1"])
                b["heard"], b["heard_t"] = s.role, self.t
                self.log(s.role, "heard", b["name"])
                self.fire(s, "heard_msg:" + b["name"])
                s.listen = self.t
                return
        if "probe" in listens:
            pr = [b for b in whole if b["name"] == "PROBE"]
            if pr:
                b = min(pr, key=lambda x: x["t1"])
                b["heard"], b["heard_t"] = s.role, self.t
                self.log(s.role, "heard", "PROBE")
                self.fire(s, "heard_probe")

    def step(self, s):
        T = self.r.timer_s
        if s.ended == "failed":
            return
        if s.phase:
            self.step_turn(s)
            return
        if s.queue:
            s.t_turn = self.t
            s.phase = "cs"
            self.step_turn(s)
            return
        if s.state == "r_linger" and s.go_aired:
            self.fire(s, "go_aired")
        if self.r.states[s.state].get("final"):
            if s.ended is None:
                s.ended = s.state
                self.log(s.role, "end", s.state if s.state != "failed" else "failed: " + s.reason)
            if s.state == "failed":
                return
        elif self.t >= T["hs_timeout"]:
            self.fire(s, "elapsed:hs_timeout")
            return
        if self.t - s.last_poll >= T["poll"] - 1e-9:
            s.last_poll = self.t
            self.decode(s)
        if s.deadline is not None and self.t >= s.deadline and not s.queue:
            self.log(s.role, "timeout", "%s, retries %d" % (s.state, s.retries + 1))
            self.fire(s, "timeout")

    def run(self, dt=0.05, until=420.0):
        T = self.r.timer_s
        started = {k: False for k in ROLES}
        idle = 0.0
        while self.t <= until:
            for k in ROLES:
                s = self.st[k]
                if not started[k]:
                    if self.fire(s, "start"):
                        started[k] = True
                    elif self.t >= T["start_delay"] - 1e-9 and self.fire(s, "after:start_delay"):
                        started[k] = True
                    continue
                self.step(s)
            ends = [self.st[k].ended for k in ROLES]
            quiet = all(self.st[k].phase is None and not self.st[k].queue for k in ROLES)
            if all(ends) and quiet:
                idle += dt
                if idle > T["wait_msg_r"] + 5 or "failed" in ends and all(e for e in ends) and idle > 1:
                    if all(e == "done" for e in ends) or idle > T["wait_msg_r"] + 5 or "failed" in ends:
                        break
            else:
                idle = 0.0
            self.t = round(self.t + dt, 4)
        return self

    def summary(self):
        return {
            "initiator": self.st["initiator"].ended or self.st["initiator"].state,
            "responder": self.st["responder"].ended or self.st["responder"].state,
            "bursts": ["%s %s%s" % (SHORT[b["from"]], b["name"], " lost" if b["lost"] else "" if b["heard"] else " unheard")
                       for b in self.bursts],
        }


def text_trace(run):
    out = ["%s: %s" % (run.sc["id"], run.sc["title"]), ""]
    for e in run.trace:
        if e["kind"] == "arm":
            continue
        who = SHORT[e["who"]]
        if e["kind"] == "move":
            extra = (" sends " + ", ".join(x[5:] for x in e["sends"])) if e["sends"] else ""
            out.append("%7.1f s  %s  %-22s on %s%s" % (e["t"], who, e["text"], e["on"], extra))
        elif e["kind"] == "send":
            out.append("%7.1f s  %s  sends %s, %.1f s of air%s%s" % (e["t"], who, e["text"], e["air"],
                       ", LOST" if e["lost"] else "", ", after %.1f s waiting" % e["waited"] if e["waited"] > 0.05 else ""))
        else:
            out.append("%7.1f s  %s  %s %s" % (e["t"], who, e["kind"], e["text"]))
    s = run.summary()
    out += ["", "end: initiator %s, responder %s" % (s["initiator"], s["responder"])]
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- SVG

def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def svg(run, rules):
    W, XI, XR = 860, 250, 610
    events = sorted({0.0} | {e["t"] for e in run.trace} | {round(b["t0"], 2) for b in run.bursts}
                    | {round(b["t1"], 2) for b in run.bursts})
    PX, CAP, TOP = 16.0, 5.0, 100
    on_air = [(b["t0"], b["t1"]) for b in run.bursts]
    ymap, y, prev, breaks = {}, TOP, None, []
    for t in events:
        if prev is not None:
            dt = t - prev
            busy = any(a < t and b > prev for a, b in on_air)
            if dt > CAP and not busy:                    # nothing on the air: a shaded break
                breaks.append((y + 24, y + 58, dt))
                y += 70
            elif dt > 2 * CAP:                           # a long burst: drawn shorter, still to scale inside
                y += 2 * CAP * PX
            else:
                y += max(dt * PX, 0)
        ymap[t] = y
        prev = t

    def Y(t):
        t = round(t, 2)
        if t in ymap:
            return ymap[t]
        lo = max(k for k in events if k <= t)
        hi = min(k for k in events if k >= t)
        return ymap[lo] + (ymap[hi] - ymap[lo]) * (t - lo) / (hi - lo)

    def arrow(x0, y0, x1, y1, col):
        import math
        a = math.atan2(y1 - y0, x1 - x0)
        p = [(x1, y1), (x1 - 10 * math.cos(a) + 4 * math.sin(a), y1 - 10 * math.sin(a) - 4 * math.cos(a)),
             (x1 - 10 * math.cos(a) - 4 * math.sin(a), y1 - 10 * math.sin(a) + 4 * math.cos(a))]
        return '<polygon points="%s" fill="%s"/>' % (" ".join("%.1f,%.1f" % q for q in p), col)

    rows = {"initiator": [], "responder": []}
    H = int(y + 90)
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" font-family="Helvetica, Arial, sans-serif">'
         % (W, H, W, H),
         '<rect width="100%" height="100%" fill="#ffffff"/>',
         '<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
         '<path d="M0,0 L10,5 L0,10 z" fill="#333"/></marker>'
         '<marker id="ahl" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
         '<path d="M0,0 L10,5 L0,10 z" fill="#c03030"/></marker></defs>',
         '<text x="%d" y="26" font-size="16" font-weight="bold" text-anchor="middle">%s</text>' % (W // 2, esc(run.sc["title"])),
         '<text x="%d" y="44" font-size="11" fill="#555" text-anchor="middle">%s link, times at the illustrative air_s burst lengths and the settings defaults</text>'
         % (W // 2, esc(run.sc.get("link_mode", "half")))]
    for x, role, col in ((XI, "initiator", "#dbe9ff"), (XR, "responder", "#ffe9d6")):
        o.append('<rect x="%d" y="56" width="140" height="26" rx="6" fill="%s" stroke="#333"/>' % (x - 70, col))
        o.append('<text x="%d" y="74" font-size="13" text-anchor="middle" font-weight="bold">%s</text>' % (x, role.capitalize()))
        o.append('<line x1="%d" y1="82" x2="%d" y2="%d" stroke="#888" stroke-dasharray="4,3"/>' % (x, x, H - 40))
    for y0, y1, dt in breaks:
        ym = (y0 + y1) / 2
        o.append('<rect x="20" y="%.0f" width="%d" height="%.0f" fill="#f4f4f4"/>' % (y0 + 4, W - 40, y1 - y0 - 8))
        o.append('<text x="%d" y="%.0f" font-size="10" fill="#777" text-anchor="middle">%.1f s waiting, nothing on the air</text>' % (W // 2, ym + 4, dt))
    # time axis
    shown = -99
    for t in events:
        if Y(t) - shown >= 14:
            o.append('<text x="14" y="%.0f" font-size="9" fill="#777">%.1f s</text>' % (Y(t) + 3, t))
            shown = Y(t)
    X = {"initiator": XI, "responder": XR}
    # bursts
    for b in run.bursts:
        xa, xb = X[b["from"]], X["responder" if b["from"] == "initiator" else "initiator"]
        ya, yb = Y(b["t0"]), Y(b["t1"])
        o.append('<rect x="%d" y="%.0f" width="8" height="%.0f" fill="%s"/>' % (xa - 4, ya, max(yb - ya, 2), "#c03030" if b["lost"] else "#333"))
        mx, my = (xa + xb) / 2, (ya + yb) / 2
        if b["lost"]:
            ex = xa + (xb - xa) * 0.62
            ey = ya + (yb - ya) * 0.62
            o.append('<line x1="%d" y1="%.0f" x2="%.0f" y2="%.0f" stroke="#c03030" stroke-width="1.6" stroke-dasharray="6,4"/>' % (xa, ya, ex, ey))
            o.append('<text x="%.0f" y="%.0f" font-size="18" fill="#c03030" text-anchor="middle" font-weight="bold">&#215;</text>' % (ex, ey + 6))
            lab, col = "%s, lost" % b["name"], "#c03030"
        else:
            dash = "" if b["heard"] else ' stroke-dasharray="3,3"'
            o.append('<line x1="%d" y1="%.0f" x2="%d" y2="%.0f" stroke="#333" stroke-width="1.6"%s/>' % (xa, ya, xb, yb, dash))
            o.append(arrow(xa, ya, xb, yb, "#333" if b["heard"] else "#999"))
            lab, col = (b["name"], "#000") if b["heard"] else ("%s, not decoded" % b["name"], "#777")
        o.append('<text x="%.0f" y="%.0f" font-size="11" fill="%s" text-anchor="middle" font-weight="bold">%s</text>' % (mx, my - 5, col, esc(lab)))
        o.append('<text x="%.0f" y="%.0f" font-size="9" fill="#777" text-anchor="middle">%.1f s of air</text>' % (mx, my + 7, b["t1"] - b["t0"]))
    # state moves, timeouts and ends beside each lifeline
    for e in run.trace:
        x = X[e["who"]]
        side = -1 if e["who"] == "initiator" else 1
        tx = x + side * 14
        anchor = "end" if side < 0 else "start"
        yy = Y(e["t"])
        if e["kind"] == "move":
            col = "#c03030" if e["to"] == "failed" else "#1d6b1d" if e["to"] == "done" else "#000"
            o.append('<circle cx="%d" cy="%.0f" r="4" fill="%s"/>' % (x, yy, col))
            name = e["to"] if e["frm"] != e["to"] else "stays in " + e["to"]
            o.append('<text x="%d" y="%.0f" font-size="11" font-weight="bold" fill="%s" text-anchor="%s">%s</text>'
                     % (tx, yy + 2, col, anchor, esc(name)))
            o.append('<text x="%d" y="%.0f" font-size="9" fill="#666" text-anchor="%s">on %s</text>' % (tx, yy + 13, anchor, esc(e["on"])))
        elif e["kind"] == "arm":
            o.append('<text x="%d" y="%.0f" font-size="9" fill="#2b5fa8" text-anchor="%s">timer %s</text>'
                     % (tx, yy + 24, anchor, esc(e["text"])))
        elif e["kind"] == "timeout":
            o.append('<text x="%d" y="%.0f" font-size="11" fill="#b06000" text-anchor="%s">timeout in %s</text>' % (tx, yy - 8, anchor, esc(e["text"])))
        elif e["kind"] == "end":
            col = "#c03030" if e["text"].startswith("failed") else "#1d6b1d"
            o.append('<rect x="%d" y="%.0f" width="128" height="20" rx="5" fill="%s" stroke="%s"/>'
                     % (x - 64, yy + 18, "#ffd6d6" if col == "#c03030" else "#d6f5d6", col))
            o.append('<text x="%d" y="%.0f" font-size="10" text-anchor="middle" fill="%s">%s</text>' % (x, yy + 32, col, esc(e["text"][:24])))
    o.append("</svg>")
    return "\n".join(o) + "\n"


def main(argv):
    files = [a for a in argv if not a.startswith("--")]
    if not files:
        print(__doc__)
        return 2
    bad = 0
    for fn in files:
        path = fn if os.path.exists(fn) else os.path.join(HERE, fn)
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        if "sequence" not in d:
            print("%s: no sequence section, nothing to run" % d.get("id", fn))
            continue
        rules = Rules(d)
        out = os.path.join(HERE, "out")
        os.makedirs(out, exist_ok=True)
        for sc in rules.seq["scenarios"]:
            run = Run(rules, sc).run()
            got = run.summary()
            if "--trace" in argv:
                print(text_trace(run))
            exp = sc.get("expect")
            if exp is None:
                print("%s: no expect; this run gives %s" % (sc["id"], json.dumps(got)))
                bad += 1
            elif exp != got:
                print("%s: expected %s\n%s  got      %s" % (sc["id"], json.dumps(exp), " " * len(sc["id"]), json.dumps(got)))
                bad += 1
            else:
                print("%s: OK, initiator %s, responder %s, %d bursts" % (sc["id"], got["initiator"], got["responder"], len(got["bursts"])))
            if "--check" in argv:
                continue
            base = os.path.join(out, "%s.seq.%s" % (d["id"], sc["id"]))
            with open(base + ".svg", "w", encoding="utf-8") as f:
                f.write(svg(run, rules))
            with open(base + ".txt", "w", encoding="utf-8") as f:
                f.write(text_trace(run))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
