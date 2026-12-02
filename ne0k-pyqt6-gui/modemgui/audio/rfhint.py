# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""What a transmitter puts on air, for the ISM TX rules: one description shared by every connector.

The TX rules, engine/txrules.py, act on a sink's ``tx_gate_hint``: centre, occupied width, worst-case EIRP, RX
calibration, region and keying tail.  A connector that drives a radio itself, such as ``pluto:`` or a libsdr
connector, builds its hint with :func:`make_hint`.  A connector that only carries samples cannot know what sits
behind it: ``gr:`` and ``iq:`` may reach a simulated medium or a GNU Radio flowgraph feeding a real SDR, and
``sd:`` may feed an FM transmitter's audio input, or the AD9850 FM exciter.  For those the user says what is on
air, with an ``;rf:`` suffix on the TX address or the session's RF setting, and the registry attaches the hint
to the opened sink.  Without either, such a sink carries no hint and the session applies no rules, as for a
sound card feeding a ham rig under its licence.

Suffix, the same keys in the session setting without the ``rf:`` prefix::

    gr:10.0.0.5:52001;rf:f=915M,mod=iq,eirp=10,region=us-15.249
    sd:3;rf:f=1.4M,mod=fm,dev=5k,af=3k,pout=10,ant=0,region=lab-coax
    iq:127.0.0.1:52001/sc16;rf:f=2440M,occ=200k,pout=0,ant=2,loss=1,region=eu-srd

Keys come from txrules/rf_params.json, the same file the RF settings page of both GUIs is built from: its key, kind,
range and k/M/G suffix rule.  The file is read again whenever it changes, so a parameter added there parses here
and appears on the settings page with no rebuild; one the code does not read reaches the hint under "params".
The keys the code reads, txrules_check.CODE_KINDS:

    f        centre frequency, required
    mod      iq | fm | am | ssb: how the session's samples become RF; default iq on an I/Q session and fm on
             an audio session.  It sets the occupied width when occ is not given:
             iq the session rate, fm Carson's rule 2 x dev + 2 x af, am 2 x af, ssb af
    dev      FM peak deviation in Hz, required with mod=fm unless occ is given
    af       highest audio frequency the modem sends; default half the session rate
    occ      occupied bandwidth in Hz, overrides the mod rule
    eirp     worst-case EIRP in dBm; or give pout, the output at full scale in dBm, with ant and loss in dB
    pout, ant, loss, atten   EIRP = pout - atten + ant - loss; ant, loss and atten default to 0
    region, access, margin   the ruleset id, a forced access alternative and the gate's safety margin
    fs_dbm   RX calibration: dBm at the antenna for a full-scale RX sample; needed for listen-before-talk
    tail     seconds the transmitter stays keyed after the last sample, counted as on-air time; default 0
    hop, afa 1 when the transmitter frequency-hops or has adaptive frequency agility

The file is found as the rules file is: $MODEMGUI_RF_PARAMS, rf_params.json beside a frozen executable, then the
source tree's txrules/rf_params.json.

A sink whose connector builds its own hint keeps its centre, width and power; on its address the suffix may set
only region, access, fs_dbm and tail.
"""
from __future__ import annotations

import importlib
import os
import sys
from pathlib import Path

from .base import AudioError, StreamSpec

SEP = ";rf:"
PARAMS_ENV = "MODEMGUI_RF_PARAMS"
PARAMS_FILE = "rf_params.json"
_SUFFIX = {"k": 1e3, "K": 1e3, "m": 1e6, "M": 1e6, "g": 1e9, "G": 1e9}
_cache: dict = {}


def params_path() -> Path:
    p = os.environ.get(PARAMS_ENV, "")
    if p:
        return Path(p)
    tried = []
    if getattr(sys, "frozen", False):
        tried.append(Path(sys.executable).resolve().parent / PARAMS_FILE)
    tried.append(Path(__file__).resolve().parents[3] / "txrules" / PARAMS_FILE)
    for c in tried:
        if c.is_file():
            return c
    raise AudioError(f"no RF parameter file: tried {', '.join(map(str, tried))}; set {PARAMS_ENV}")


def _checker():
    """engine/txrules_check, standard library only; imported when first needed so the audio layer loads alone."""
    return importlib.import_module(__name__.rsplit(".", 2)[0] + ".engine.txrules_check")


def param_file() -> dict:
    """The parameter file, validated, re-read when its path or modification time changes."""
    p = params_path()
    try:
        stamp = (str(p), p.stat().st_mtime_ns)
    except OSError as e:
        raise AudioError(f"RF parameter file {p}: {e.strerror or e}") from None
    if _cache.get("stamp") != stamp:
        obj, errs = _checker().check_file(p)
        if errs:
            more = f" and {len(errs) - 8} more" if len(errs) > 8 else ""
            raise AudioError(f"RF parameter file {p} refused: " + "; ".join(errs[:8]) + more)
        if "params" not in obj:
            raise AudioError(f"RF parameter file {p} has no params list")
        _cache.update(stamp=stamp, obj=obj, by_key={d["key"]: d for d in obj["params"]})
    return _cache["obj"]


def params() -> list[dict]:
    """The parameter definitions in file order: key, label, group, kind and the optional range, choices, help."""
    return list(param_file()["params"])


def param(key: str) -> dict | None:
    param_file()
    return _cache["by_key"].get(key)


def override_keys() -> tuple[str, ...]:
    return tuple(d["key"] for d in params() if d.get("override"))


def parse_num(text: str, what: str, where: str = "rf", si: bool = True) -> float:
    t = str(text).strip()
    mult = _SUFFIX.get(t[-1:], 1.0) if si else 1.0
    if mult != 1.0:
        t = t[:-1]
    try:
        v = float(t) * mult
    except ValueError:
        want = "a number with an optional k, M or G" if si else "a plain number"
        raise AudioError(f"{where}: bad {what} {text!r}, want {want}") from None
    if v != v or v in (float("inf"), float("-inf")):
        raise AudioError(f"{where}: {what} must be finite")
    return v


def split(address: str | None) -> tuple[str | None, str]:
    """``conn:dev;rf:keys`` -> ("conn:dev", "keys"); an address with no suffix -> (address, "")."""
    if not address or SEP not in address:
        return address, ""
    base, _, rf = address.rpartition(SEP)
    return base, rf.strip()


def parse(text: str, where: str = "rf") -> dict:
    """``f=915M,eirp=10`` -> {"f": 915e6, "eirp": 10.0}, checked against the parameter file: unknown keys, values
    of the wrong kind or out of range are AudioError."""
    out: dict = {}
    for p in (x.strip() for x in str(text).split(",")):
        if not p:
            continue
        k, sep, v = p.partition("=")
        k, v = k.strip(), v.strip()
        if not sep or not v:
            raise AudioError(f"{where}: option {p!r}, want key=value")
        if k in out:
            raise AudioError(f"{where}: {k} given twice")
        d = param(k)
        if d is None:
            raise AudioError(f"{where}: unknown option {k!r}; have {', '.join(x['key'] for x in params())}")
        out[k] = value(d, v, where)
    if "eirp" in out and any(k in out for k in ("pout", "ant", "loss", "atten")):
        raise AudioError(f"{where}: give eirp, or pout with ant / loss / atten, not both")
    return out


def value(d: dict, v, where: str = "rf"):
    """One value as its parameter's kind says, range and choices checked."""
    k, kind = d["key"], d["kind"]
    if kind == "number":
        x = v if isinstance(v, (int, float)) and not isinstance(v, bool) else parse_num(v, k, where, d.get("si", False))
        x = float(x)
        if x != x or x in (float("inf"), float("-inf")):
            raise AudioError(f"{where}: {k} must be finite")
        lo, hi = d.get("lo"), d.get("hi")
        if (lo is not None and x < lo) or (hi is not None and x > hi):
            rng = f"{lo:g} .. {hi:g}" if lo is not None and hi is not None else (f"at least {lo:g}" if lo is not None
                                                                                  else f"at most {hi:g}")
            raise AudioError(f"{where}: {k}={x:g} out of range, want {rng}")
        return x
    if kind == "flag":
        if isinstance(v, bool):
            return v
        if str(v) not in ("0", "1"):
            raise AudioError(f"{where}: {k}={v!r}, want 0 or 1")
        return str(v) == "1"
    v = str(v)
    if kind == "choice" and d.get("choices") and v not in d["choices"]:
        raise AudioError(f"{where}: {k}={v!r}, want one of {', '.join(d['choices'])}")
    if any(c in v for c in ",;=") or any(ord(c) < 32 for c in v):
        raise AudioError(f"{where}: {k}={v!r} holds , ; = or a control character")
    return v


def to_text(values: dict) -> str:
    """Settings values -> the ``k=v,...`` text :func:`parse` reads; blank, None and False are left out."""
    out = []
    for d in params():
        v = values.get(d["key"])
        if v is None or v == "" or v is False:
            continue
        if d["kind"] == "flag":
            v = "1"
        elif d["kind"] == "number" and isinstance(v, (int, float)):
            v = f"{float(v):.12g}"
        out.append(f"{d['key']}={v}")
    return ",".join(out)


def occupied_hz(o: dict, spec: StreamSpec, where: str = "rf") -> float:
    if "occ" in o:
        return float(o["occ"])
    mod = o.get("mod") or ("iq" if spec.iq else "fm")
    if mod == "iq":
        if not spec.iq:
            raise AudioError(f"{where}: mod=iq on an audio session; say how the audio reaches RF: mod=fm, am "
                             f"or ssb, or give occ")
        return float(spec.rate)
    if spec.iq:
        raise AudioError(f"{where}: mod={mod} on an I/Q session; use mod=iq or give occ")
    af = float(o.get("af", spec.rate / 2))
    if mod == "fm":
        if "dev" not in o:
            raise AudioError(f"{where}: mod=fm needs dev=, the peak deviation, or occ=")
        return 2.0 * (float(o["dev"]) + af)
    return 2.0 * af if mod == "am" else af


def eirp_dbm(o: dict, where: str = "rf") -> float:
    if "eirp" in o:
        return float(o["eirp"])
    if "pout" not in o:
        raise AudioError(f"{where}: give eirp=, or pout= the full-scale output in dBm with ant= and loss=")
    return float(o["pout"]) - float(o.get("atten", 0.0)) + float(o.get("ant", 0.0)) - float(o.get("loss", 0.0))


def make_hint(centre_hz: float, bw_hz: float, eirp: float | None, *, region: str = "", access: str = "",
              rx_fs_dbm: float | None = None, burst_tail_s: float = 0.0, hopping: bool = False,
              afa: bool = False, margin: float | None = None, params: dict | None = None,
              channels: str = "", hop_dwell_s: float = 0.0, hop_seed: int = 1) -> dict:
    """The ``tx_gate_hint`` dict engine/txrules reads.  A connector that drives a radio calls this itself.
    ``channels``: the hop or agility set as the channels parameter writes it."""
    h = dict(centre_hz=float(centre_hz), bw_hz=float(bw_hz), eirp_dbm=None if eirp is None else float(eirp),
             rx_fs_dbm=rx_fs_dbm, region=region, access=access, burst_tail_s=float(burst_tail_s),
             hopping=bool(hopping), afa=bool(afa), channels=str(channels or ""), hop_dwell_s=float(hop_dwell_s or 0.0),
             hop_seed=int(hop_seed if hop_seed is not None else 1))
    if margin is not None:
        h["margin"] = float(margin)
    if params:
        h["params"] = dict(params)
    return h


def _extra(o: dict) -> dict:
    """Parameters from the file that the code does not read: passed on as they are."""
    return {k: v for k, v in o.items() if k not in _checker().CODE_KINDS}


def hint_from(text: str, spec: StreamSpec, where: str = "rf") -> dict:
    """The full hint from ``;rf:`` keys or the session RF setting."""
    o = parse(text, where)
    if "f" not in o:
        raise AudioError(f"{where}: f= is required, the TX centre frequency")
    return make_hint(o["f"], occupied_hz(o, spec, where), eirp_dbm(o, where), region=o.get("region", ""),
                     access=o.get("access", ""), rx_fs_dbm=o.get("fs_dbm"), burst_tail_s=o.get("tail", 0.0),
                     hopping=o.get("hop", False), afa=o.get("afa", False), margin=o.get("margin"),
                     params=_extra(o), channels=o.get("channels", ""), hop_dwell_s=o.get("hop_dwell", 0.0),
                     hop_seed=o.get("hop_seed", 1))


def apply(sink, text: str, spec: StreamSpec, where: str = "rf") -> None:
    """Attach the hint ``text`` describes to ``sink``.  A sink that describes itself takes only the override keys of the parameter file."""
    own = getattr(sink, "tx_gate_hint", None)
    if not own:
        sink.tx_gate_hint = hint_from(text, spec, where)
        return
    o = parse(text, where)
    allowed = override_keys()
    bad = sorted(set(o) - set(allowed))
    if bad:
        raise AudioError(f"{where}: this connector describes its own transmitter; on its address put "
                         f"{', '.join(bad)} as its own options, the rf suffix may set only {', '.join(allowed)}")
    h = dict(own)
    for k, hk in (("region", "region"), ("access", "access"), ("fs_dbm", "rx_fs_dbm"), ("tail", "burst_tail_s"),
                  ("margin", "margin"), ("hop", "hopping"), ("afa", "afa"), ("channels", "channels"),
                  ("hop_dwell", "hop_dwell_s"), ("hop_seed", "hop_seed")):
        if k in o:
            h[hk] = o[k]
    extra = _extra(o)
    if extra:
        h["params"] = {**h.get("params", {}), **extra}
    sink.tx_gate_hint = h


# -- the RF settings section, the same in both GUIs -------------------------------------------------------------
#
# A free-form {key: value} section, not a config dataclass, so that the parameter file alone decides what it holds.
# ``describe`` is the page's own switch: on, the values describe a TX device that does not describe itself; off,
# only region, access and margin apply, to transmitters that do.

DESCRIBE = "describe"
SESSION_KEYS = ("region", "access", "margin")


def normalize(values: dict | None) -> dict:
    """Stored or loaded values -> typed values: flags as bool, numbers as float or None, the rest as text.  A key
    the parameter file no longer lists is kept, so editing the file never loses a saved value."""
    out: dict = {}
    for k, v in (values or {}).items():
        if k == DESCRIBE:
            out[k] = v is True or str(v).lower() in ("1", "true", "yes")
            continue
        try:
            d = param(k)
        except AudioError:
            d = None
        if d is None:
            out[k] = v
        elif d["kind"] == "flag":
            out[k] = v is True or str(v).lower() in ("1", "true", "yes")
        elif d["kind"] == "number":
            if v is None or str(v).strip() == "":
                out[k] = None
            else:
                try:
                    out[k] = float(v) if isinstance(v, (int, float)) else parse_num(v, k, "rf", True)
                except AudioError:
                    out[k] = str(v)
        else:
            out[k] = "" if v is None else str(v)
    return out


def check_values(values: dict) -> list[str]:
    """Problems with the settings values, as the settings page shows them; empty when they are usable."""
    v = normalize(values)
    errs = []
    known = {d["key"]: d for d in params()}
    for k, x in v.items():
        d = known.get(k)
        if d is None or x is None or x == "" or x is False:
            continue
        try:
            value(d, x, d["label"])
        except AudioError as e:
            errs.append(str(e))
    if v.get(DESCRIBE):
        for d in known.values():
            if d.get("required") and v.get(d["key"]) in (None, ""):
                errs.append(f"{d['label']}: required to describe the TX device")
        if v.get("eirp") in (None, "") and v.get("pout") in (None, ""):
            errs.append("Power: give the EIRP, or the output at full scale")
        if errs:
            return errs
        try:
            parse(to_text({k: x for k, x in v.items() if k in known}), "RF settings")
        except AudioError as e:
            errs.append(str(e))
    return errs


def session_values(values: dict | None) -> dict:
    """The Session attributes the RF settings set: tx_rf, tx_region, tx_access, tx_margin."""
    v = normalize(values)
    keys = {d["key"] for d in params()}
    margin = v.get("margin")
    return dict(tx_rf=to_text({k: x for k, x in v.items() if k in keys}) if v.get(DESCRIBE) else "",
                tx_region=str(v.get("region") or ""), tx_access=str(v.get("access") or ""),
                tx_margin=float(margin) if isinstance(margin, float) else 0.95)
