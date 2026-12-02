# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Strict checker for the ISM TX rules file, txrules/ism_rules.json, and the transmitter parameter file,
txrules/rf_params.json.

Standard library only and free of package imports, so a build host runs it as a plain script with no venv:

    python3 modemgui/engine/txrules_check.py ../txrules/ism_rules.json ../txrules/rf_params.json

It prints one line per problem, each prefixed with the path into the file, and exits 1 when there is any.
engine/txrules.py runs the same check on every load, so the GUI refuses the file a build would have refused.

Rules:

  * The file is UTF-8 JSON, an optional BOM allowed, at most MAX_BYTES.  NaN, Infinity and duplicate keys in one
    object are errors: plain json would take them silently.
  * Every object has a fixed set of keys.  A missing required key, an unknown key or a value of the wrong type is an
    error; a number written as a string, such as "915e6" or "915M", is the wrong type, and so is true for a number.
  * Region ids, sub-band ids and access modes are lower-case ASCII letters, digits and . _ -, starting with a letter
    or digit.  Free text, name, src and about, may hold any printable character but no control characters.
  * Values must be in range: band edges in LO_HZ_MIN .. HI_HZ_MAX with lo below hi, EIRP in EIRP_MIN .. EIRP_MAX,
    fractions in 0 .. 1, durations above zero, and limits that come in pairs come as a pair.
  * Sub-band ids are unique in a ruleset and access modes unique in a sub-band, because the access setting and the
    logs pick one by that name.
  * A file whose top level has "params" is a parameter file.  Each parameter has a key, label, group and kind;
    number, choice, flag or text.  Range, step and k/M/G suffixes belong to numbers, choices to choice; a choice
    takes its list from "choices" or from "choices_from", never both; a default must fit its own kind and range.
    Every key in CODE_KINDS must be there with that kind, because the code reads it.  Other parameters are free:
    the settings page shows them and they reach the transmitter description as they are.
"""
import difflib
import json
import math
import re
import sys

MAX_BYTES = 1 << 20
LO_HZ_MIN, HI_HZ_MAX = 1e3, 1e11
EIRP_MIN, EIRP_MAX = -100.0, 60.0
ID_RE = re.compile(r"[a-z0-9][a-z0-9._-]{0,63}\Z")
CTRL_RE = re.compile(r"[\x00-\x08\x0b-\x1f\x7f-\x9f  ﻿]")

NUM, BOOL, TEXT, IDENT, LIST, OBJ = "number", "true/false", "text", "id", "list", "object"

TOP_KEYS = {"rulesets": (OBJ, True), "about": (TEXT, False)}
RULESET_KEYS = {"name": (TEXT, True), "verify": (BOOL, True), "sub_bands": (LIST, True)}
SUB_KEYS = {"id": (IDENT, True), "lo_hz": (NUM, True), "hi_hz": (NUM, True), "max_eirp_dbm": (NUM, True),
            "src": (TEXT, True), "access": (LIST, False), "min_bw_hz": (NUM, False), "max_bw_hz": (NUM, False),
            "requires_hopping": (BOOL, False), "hop": (OBJ, False)}
HOP_KEYS = {"min_channels": (NUM, True), "min_spacing_hz": (NUM, False), "spacing_bw_frac": (NUM, False)}
ACCESS_KEYS = {"mode": (IDENT, True), "max_eirp_dbm": (NUM, False), "duty_max": (NUM, False),
               "duty_window_s": (NUM, False), "mu_max": (NUM, False), "max_burst_s": (NUM, False),
               "on_max_s": (NUM, False), "on_window_s": (NUM, False), "min_off_s": (NUM, False),
               "min_off_frac": (NUM, False), "lbt": (OBJ, False), "requires_afa": (BOOL, False),
               "afa_min_channels": (NUM, False), "per_channel": (BOOL, False), "src": (TEXT, False)}
LBT_KEYS = {"listen_s": (NUM, True), "listen_rand_s": (NUM, False), "threshold_dbm": (NUM, False),
            "threshold_dbm_per_mhz": (NUM, False), "power_ref_dbm": (NUM, False)}


class _Dup(ValueError):
    pass


def _pairs(pairs):
    out = {}
    for k, v in pairs:
        if k in out:
            raise _Dup(f"duplicate key {k!r}")
        out[k] = v
    return out


def _no_const(name):
    raise ValueError(f"{name} is not allowed, write a finite number")


def parse(data, name="rules file"):
    """Bytes or text to the JSON value, or ValueError with a line and column the user can find."""
    if isinstance(data, bytes):
        if len(data) > MAX_BYTES:
            raise ValueError(f"{name}: {len(data)} bytes, over the {MAX_BYTES} byte limit")
        try:
            data = data.decode("utf-8-sig")
        except UnicodeDecodeError as e:
            raise ValueError(f"{name}: not UTF-8 at byte {e.start}") from None
    elif data.startswith("﻿"):
        data = data[1:]
    try:
        return json.loads(data, object_pairs_hook=_pairs, parse_constant=_no_const)
    except json.JSONDecodeError as e:
        raise ValueError(f"{name}: not JSON: {e.msg} at line {e.lineno} column {e.colno}") from None
    except ValueError as e:
        raise ValueError(f"{name}: {e}") from None


def _type_ok(kind, v):
    if kind == NUM:
        return isinstance(v, (int, float)) and not isinstance(v, bool)
    if kind == BOOL:
        return isinstance(v, bool)
    if kind in (TEXT, IDENT):
        return isinstance(v, str)
    if kind == LIST:
        return isinstance(v, list)
    return isinstance(v, dict)


def _keys(where, d, spec, errs):
    """Type and presence check of one object; True when it is an object at all."""
    if not isinstance(d, dict):
        errs.append(f"{where}: must be an object, got {type(d).__name__}")
        return False
    for k in d:
        if k not in spec:
            near = difflib.get_close_matches(k.lower(), spec, n=1, cutoff=0.75)
            hint = f", did you mean {near[0]!r}" if near else f"; allowed: {', '.join(sorted(spec))}"
            errs.append(f"{where}: unknown key {k!r}{hint}")
    for k, (kind, required) in spec.items():
        if k not in d:
            if required:
                errs.append(f"{where}: missing required key {k!r}")
            continue
        v = d[k]
        if not _type_ok(kind, v):
            got = "a string" if isinstance(v, str) else type(v).__name__
            errs.append(f"{where}.{k}: must be {kind}, got {got} {json.dumps(v)[:40]}")
        elif kind == NUM and not math.isfinite(v):
            errs.append(f"{where}.{k}: must be finite")
        elif kind == IDENT and not ID_RE.match(v):
            errs.append(f"{where}.{k}: {v!r} is not a valid id: lower-case a-z, 0-9, . _ -, up to 64")
        elif kind == TEXT and CTRL_RE.search(v):
            errs.append(f"{where}.{k}: holds a control character at {CTRL_RE.search(v).start()}")
    return True


def _num(d, k):
    v = d.get(k)
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def _range(where, d, k, lo, hi, errs, lo_open=False):
    v = _num(d, k)
    if v is None:
        return
    if (v <= lo if lo_open else v < lo) or v > hi:
        lo_txt = f"above {lo:g}" if lo_open else f"at least {lo:g}"
        errs.append(f"{where}.{k}: {v:g} out of range, must be {lo_txt} and at most {hi:g}")


def _pair(where, d, a, b, errs):
    if (a in d) != (b in d):
        have, need = (a, b) if a in d else (b, a)
        errs.append(f"{where}: {have!r} needs {need!r}")


def _check_lbt(where, d, errs):
    if not _keys(where, d, LBT_KEYS, errs):
        return
    _range(where, d, "listen_s", 0.0, 60.0, errs, lo_open=True)
    _range(where, d, "listen_rand_s", 0.0, 60.0, errs)
    _range(where, d, "threshold_dbm", -150.0, 0.0, errs)
    _range(where, d, "threshold_dbm_per_mhz", -150.0, 0.0, errs)
    _range(where, d, "power_ref_dbm", EIRP_MIN, EIRP_MAX, errs)
    n = ("threshold_dbm" in d) + ("threshold_dbm_per_mhz" in d)
    if n != 1:
        errs.append(f"{where}: needs exactly one of 'threshold_dbm' and 'threshold_dbm_per_mhz', has {n}")
    if "power_ref_dbm" in d and "threshold_dbm_per_mhz" not in d:
        errs.append(f"{where}: 'power_ref_dbm' only goes with 'threshold_dbm_per_mhz'")


def _check_access(where, d, errs):
    if not _keys(where, d, ACCESS_KEYS, errs):
        return
    _range(where, d, "max_eirp_dbm", EIRP_MIN, EIRP_MAX, errs)
    _range(where, d, "duty_max", 0.0, 1.0, errs, lo_open=True)
    _range(where, d, "mu_max", 0.0, 1.0, errs, lo_open=True)
    for k in ("duty_window_s", "on_window_s", "max_burst_s", "on_max_s"):
        _range(where, d, k, 0.0, 86400.0, errs, lo_open=True)
    _range(where, d, "min_off_s", 0.0, 86400.0, errs)
    _range(where, d, "min_off_frac", 0.0, 1000.0, errs)
    _pair(where, d, "on_max_s", "on_window_s", errs)
    if ("duty_max" in d or "mu_max" in d) and "duty_window_s" not in d:
        errs.append(f"{where}: 'duty_max' or 'mu_max' needs 'duty_window_s'")
    if "duty_window_s" in d and "duty_max" not in d and "mu_max" not in d:
        errs.append(f"{where}: 'duty_window_s' needs 'duty_max' or 'mu_max'")
    _range(where, d, "afa_min_channels", 1.0, 1000.0, errs)
    if "afa_min_channels" in d and not d.get("requires_afa"):
        errs.append(f"{where}: 'afa_min_channels' only goes with 'requires_afa': true")
    on, win = _num(d, "on_max_s"), _num(d, "on_window_s")
    if on is not None and win is not None and on > win:
        errs.append(f"{where}: on_max_s {on:g} is longer than on_window_s {win:g}")
    if "lbt" in d:
        _check_lbt(f"{where}.lbt", d["lbt"], errs)


def _check_sub(where, d, errs):
    if not _keys(where, d, SUB_KEYS, errs):
        return
    _range(where, d, "lo_hz", LO_HZ_MIN, HI_HZ_MAX, errs)
    _range(where, d, "hi_hz", LO_HZ_MIN, HI_HZ_MAX, errs)
    _range(where, d, "max_eirp_dbm", EIRP_MIN, EIRP_MAX, errs)
    _range(where, d, "min_bw_hz", 0.0, HI_HZ_MAX, errs)
    _range(where, d, "max_bw_hz", 0.0, HI_HZ_MAX, errs, lo_open=True)
    bmin, bmax = _num(d, "min_bw_hz"), _num(d, "max_bw_hz")
    if bmin is not None and bmax is not None and not bmin < bmax:
        errs.append(f"{where}: min_bw_hz {bmin:g} must be below max_bw_hz {bmax:g}")
    if "hop" in d:
        hw = f"{where}.hop"
        if not d.get("requires_hopping"):
            errs.append(f"{where}: 'hop' only goes with 'requires_hopping': true")
        if _keys(hw, d["hop"], HOP_KEYS, errs):
            _range(hw, d["hop"], "min_channels", 1.0, 10000.0, errs)
            _range(hw, d["hop"], "min_spacing_hz", 0.0, HI_HZ_MAX, errs)
            _range(hw, d["hop"], "spacing_bw_frac", 0.0, 100.0, errs)
    lo, hi = _num(d, "lo_hz"), _num(d, "hi_hz")
    if lo is not None and hi is not None and not lo < hi:
        errs.append(f"{where}: lo_hz {lo:g} must be below hi_hz {hi:g}")
    acc = d.get("access")
    if isinstance(acc, list):
        if not acc:
            errs.append(f"{where}.access: empty; leave the key out for unrestricted access")
        modes = set()
        for i, a in enumerate(acc):
            aw = f"{where}.access[{i}]"
            _check_access(aw, a, errs)
            m = a.get("mode") if isinstance(a, dict) else None
            if isinstance(m, str):
                if m in modes:
                    errs.append(f"{aw}.mode: {m!r} used twice in this sub-band")
                modes.add(m)


def validate(obj):
    """Every problem in a parsed rules file, as 'path: what is wrong' lines; empty when the file is good."""
    errs = []
    if not _keys("top", obj, TOP_KEYS, errs):
        return errs
    sets = obj.get("rulesets")
    if not isinstance(sets, dict):
        return errs
    if not sets:
        errs.append("rulesets: empty, the file must define at least one region")
    for rid, rs in sets.items():
        where = f"rulesets[{rid!r}]"
        if not ID_RE.match(rid):
            errs.append(f"{where}: region id is not valid: lower-case a-z, 0-9, . _ -, up to 64")
        if not _keys(where, rs, RULESET_KEYS, errs):
            continue
        subs = rs.get("sub_bands")
        if not isinstance(subs, list):
            continue
        ids = set()
        for i, s in enumerate(subs):
            sw = f"{where}.sub_bands[{i}]"
            _check_sub(sw, s, errs)
            sid = s.get("id") if isinstance(s, dict) else None
            if isinstance(sid, str):
                if sid in ids:
                    errs.append(f"{sw}.id: {sid!r} used twice in this ruleset")
                ids.add(sid)
    return errs


PKEY_RE = re.compile(r"[a-z][a-z0-9_]{0,31}\Z")
KINDS = ("number", "choice", "flag", "text")
CHOICES_FROM = ("regions", "access_modes")
RESERVED_KEYS = ("describe",)
CODE_KINDS = {"f": "number", "mod": "choice", "dev": "number", "af": "number", "occ": "number", "eirp": "number",
              "pout": "number", "ant": "number", "loss": "number", "atten": "number", "region": "choice",
              "access": "choice", "margin": "number", "fs_dbm": "number", "tail": "number", "hop": "flag",
              "afa": "flag", "channels": "text", "hop_dwell": "number", "hop_seed": "number"}
PTOP_KEYS = {"about": (TEXT, False), "groups": (LIST, True), "params": (LIST, True)}
PARAM_KEYS = {"key": (TEXT, True), "label": (TEXT, True), "group": (TEXT, True), "kind": (TEXT, True),
              "help": (TEXT, False), "lo": (NUM, False), "hi": (NUM, False), "step": (NUM, False),
              "si": (BOOL, False), "required": (BOOL, False), "override": (BOOL, False), "default": (OBJ, False),
              "choices": (LIST, False), "choices_from": (TEXT, False)}


def _check_param(where, d, groups, errs):
    spec = {k: v for k, v in PARAM_KEYS.items() if k != "default"}
    default = d.get("default") if isinstance(d, dict) else None
    if isinstance(d, dict) and "default" in d:
        d = {k: v for k, v in d.items() if k != "default"}
        has_default = True
    else:
        has_default = False
    if not _keys(where, d, spec, errs):
        return None
    key, kind = d.get("key"), d.get("kind")
    if isinstance(key, str) and not PKEY_RE.match(key):
        errs.append(f"{where}.key: {key!r} is not a valid key: a-z first, then a-z, 0-9, _, up to 32")
    if isinstance(key, str) and key in RESERVED_KEYS:
        errs.append(f"{where}.key: {key!r} is reserved for the settings page itself")
    if isinstance(d.get("label"), str) and not d["label"].strip():
        errs.append(f"{where}.label: empty")
    if isinstance(d.get("group"), str) and isinstance(groups, list) and d["group"] not in groups:
        errs.append(f"{where}.group: {d['group']!r} is not in groups")
    if isinstance(kind, str) and kind not in KINDS:
        errs.append(f"{where}.kind: {kind!r}, want one of {', '.join(KINDS)}")
        return key
    num_only = [k for k in ("lo", "hi", "step", "si") if k in d]
    if kind != "number" and num_only:
        errs.append(f"{where}: {', '.join(num_only)} only go with kind number")
    if kind != "choice" and ("choices" in d or "choices_from" in d):
        errs.append(f"{where}: choices only go with kind choice")
    if kind == "choice":
        n = ("choices" in d) + ("choices_from" in d)
        if n != 1:
            errs.append(f"{where}: a choice needs exactly one of 'choices' and 'choices_from', has {n}")
        ch = d.get("choices")
        if isinstance(ch, list):
            if not ch:
                errs.append(f"{where}.choices: empty")
            for i, c in enumerate(ch):
                if not isinstance(c, str) or not ID_RE.match(c):
                    errs.append(f"{where}.choices[{i}]: {c!r} is not a valid choice: lower-case a-z, 0-9, . _ -")
            if isinstance(ch, list) and len(set(map(str, ch))) != len(ch):
                errs.append(f"{where}.choices: a choice is listed twice")
        cf = d.get("choices_from")
        if isinstance(cf, str) and cf not in CHOICES_FROM:
            errs.append(f"{where}.choices_from: {cf!r}, want one of {', '.join(CHOICES_FROM)}")
    lo, hi = _num(d, "lo"), _num(d, "hi")
    if lo is not None and hi is not None and lo > hi:
        errs.append(f"{where}: lo {lo:g} is above hi {hi:g}")
    st = _num(d, "step")
    if st is not None and st <= 0:
        errs.append(f"{where}.step: must be above 0")
    if has_default:
        dw = f"{where}.default"
        if kind == "number":
            if not _type_ok(NUM, default) or not math.isfinite(default):
                errs.append(f"{dw}: must be a finite number")
            elif (lo is not None and default < lo) or (hi is not None and default > hi):
                errs.append(f"{dw}: {default:g} outside lo..hi")
        elif kind == "flag" and not isinstance(default, bool):
            errs.append(f"{dw}: must be true/false")
        elif kind == "text" and (not isinstance(default, str) or CTRL_RE.search(default)):
            errs.append(f"{dw}: must be text with no control characters")
        elif kind == "choice" and (not isinstance(default, str)
                                   or (isinstance(d.get("choices"), list) and default not in d["choices"])):
            errs.append(f"{dw}: must be one of the choices")
    return key


def validate_params(obj):
    """Every problem in a parsed parameter file; empty when the file is good."""
    errs = []
    if not _keys("top", obj, PTOP_KEYS, errs):
        return errs
    groups = obj.get("groups")
    if isinstance(groups, list):
        if not groups:
            errs.append("groups: empty")
        for i, g in enumerate(groups):
            if not isinstance(g, str) or not g.strip() or CTRL_RE.search(g):
                errs.append(f"groups[{i}]: must be non-empty text")
        if len(set(map(str, groups))) != len(groups):
            errs.append("groups: a group is listed twice")
    params = obj.get("params")
    if not isinstance(params, list):
        return errs
    seen = {}
    for i, p in enumerate(params):
        where = f"params[{i}]"
        key = _check_param(where, p, groups, errs)
        if isinstance(key, str):
            if key in seen:
                errs.append(f"{where}.key: {key!r} already defined at params[{seen[key]}]")
            seen.setdefault(key, i)
    for key, kind in CODE_KINDS.items():
        if key not in seen:
            errs.append(f"params: {key!r} is missing; the transmitter description reads it, kind {kind}")
        else:
            p = params[seen[key]]
            if isinstance(p, dict) and p.get("kind") != kind:
                errs.append(f"params[{seen[key]}].kind: {key!r} must be {kind}, the code reads it so")
    return errs


def check_bytes(data, name="rules file"):
    """Parse and validate a rules file or, when its top level has "params", a parameter file.  Returns
    (obj or None, problems)."""
    try:
        obj = parse(data, name)
    except ValueError as e:
        return None, [str(e)]
    if isinstance(obj, dict) and "params" in obj and "rulesets" not in obj:
        return obj, [f"{name}: {e}" for e in validate_params(obj)]
    return obj, [f"{name}: {e}" for e in validate(obj)]


def check_file(path):
    try:
        with open(path, "rb") as f:
            data = f.read(MAX_BYTES + 1)
    except OSError as e:
        return None, [f"{path}: {e.strerror or e}"]
    return check_bytes(data, str(path))


def main(argv):
    if not argv:
        print("usage: txrules_check.py RULES.json ...", file=sys.stderr)
        return 2
    bad = 0
    for p in argv:
        obj, errs = check_file(p)
        for e in errs:
            print(e)
        if errs:
            bad += 1
        else:
            n = f"{len(obj['params'])} parameters" if "params" in obj else f"{len(obj['rulesets'])} rulesets"
            print(f"ok: {p}: {n}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
