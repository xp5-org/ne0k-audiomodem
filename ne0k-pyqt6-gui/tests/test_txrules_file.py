# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Rules-file checks: the shipped txrules/ism_rules.json is valid, and every kind of hand-editing mistake is caught.

Standard library unittest only, and txrules_check is loaded by file path, so the build runs this with a bare
python3 and no venv, numpy or pytest:

    python3 -m unittest discover -s tests -p test_txrules_file.py

pytest collects it too.  RULES_FILE in the environment points the shipped-file tests at another file.

Every malformed case states the text the error must contain, so a check that starts passing the bad input, or
reports it without saying where, fails here.
"""
import copy
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

GUI = Path(__file__).resolve().parents[1]
CHECK_PY = GUI / "modemgui" / "engine" / "txrules_check.py"
SHIPPED = Path(os.environ.get("RULES_FILE") or GUI.parent / "txrules" / "ism_rules.json")
SHIPPED_PARAMS = Path(os.environ.get("RF_PARAMS_FILE") or GUI.parent / "txrules" / "rf_params.json")

_spec = importlib.util.spec_from_file_location("txrules_check", CHECK_PY)
tc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tc)


def good():
    """A small valid file that every mutation starts from."""
    return {"about": "test", "rulesets": {
        "xx-a": {"name": "A", "verify": False, "sub_bands": [
            {"id": "s1", "lo_hz": 868.0e6, "hi_hz": 868.6e6, "max_eirp_dbm": 14.0, "src": "t",
             "access": [
                 {"mode": "duty", "duty_max": 0.01, "duty_window_s": 3600.0},
                 {"mode": "lbt", "max_burst_s": 4.0, "min_off_s": 0.05,
                  "lbt": {"threshold_dbm": -80.0, "listen_s": 0.005, "listen_rand_s": 0.005}}]},
            {"id": "s2", "lo_hz": 2.4e9, "hi_hz": 2.4835e9, "max_eirp_dbm": 20.0, "src": "t"}]},
        "none": {"name": "none", "verify": False, "sub_bands": []}}}


def problems(obj):
    return tc.validate(obj)


def problems_text(text):
    return tc.check_bytes(text.encode("utf-8") if isinstance(text, str) else text, "f.json")[1]


class ShippedFile(unittest.TestCase):
    def test_shipped_file_is_valid(self):
        obj, errs = tc.check_file(SHIPPED)
        self.assertEqual(errs, [], "\n".join(errs))
        self.assertGreaterEqual(len(obj["rulesets"]), 2)

    def test_shipped_file_has_the_named_regions(self):
        obj, _ = tc.check_file(SHIPPED)
        for rid in ("none", "lab-coax", "us-15.249", "us-15.247-dts", "eu-srd", "au-lipd", "nz-gurl", "jp-arib"):
            self.assertIn(rid, obj["rulesets"])

    def test_every_sub_band_cites_its_source(self):
        obj, _ = tc.check_file(SHIPPED)
        for rid, rs in obj["rulesets"].items():
            for sb in rs["sub_bands"]:
                self.assertTrue(sb["src"].strip(), f"{rid}/{sb['id']} has an empty src")

    def test_shipped_file_is_plain_ascii_json(self):
        raw = SHIPPED.read_bytes()
        self.assertFalse(raw.startswith(b"\xef\xbb\xbf"), "shipped file must not carry a BOM")
        self.assertNotIn(b"\t", raw)
        self.assertNotIn(b"\r", raw)

    def test_good_fixture_is_valid(self):
        self.assertEqual(problems(good()), [])


class BadText(unittest.TestCase):
    """Mistakes in the JSON text itself: the user's editor, a paste, a half-saved file."""

    CASES = [
        ("empty file", "", "not JSON"),
        ("only spaces", "   \n", "not JSON"),
        ("truncated", json.dumps(good())[:-5], "not JSON"),
        ("trailing comma", '{"rulesets": {"none": {"name": "n", "verify": false, "sub_bands": [],}}}', "not JSON"),
        ("single quotes", "{'rulesets': {}}", "not JSON"),
        ("line comment", '{"rulesets": {} // note\n}', "not JSON"),
        ("hash comment", '# rules\n{"rulesets": {}}', "not JSON"),
        ("smart quotes", '{“rulesets”: {}}', "not JSON"),
        ("unquoted key", '{rulesets: {}}', "not JSON"),
        ("hex number", '{"rulesets": {"x": {"name": "x", "verify": false, "sub_bands": [0x10]}}}', "not JSON"),
        ("leading plus", '{"about": "a", "rulesets": {"x": {"name": "x", "verify": +1}}}', "not JSON"),
        ("NaN", '{"rulesets": {"x": {"name": "x", "verify": false, "sub_bands": [{"lo_hz": NaN}]}}}', "NaN"),
        ("Infinity", '{"rulesets": {"x": {"name": "x", "verify": false, "sub_bands": [{"hi_hz": Infinity}]}}}',
         "Infinity"),
        ("duplicate key", '{"rulesets": {"x": {"name": "a", "name": "b", "verify": false, "sub_bands": []}}}',
         "duplicate key 'name'"),
        ("duplicate region", '{"rulesets": {"x": {"name": "a", "verify": false, "sub_bands": []},'
                             ' "x": {"name": "b", "verify": false, "sub_bands": []}}}', "duplicate key 'x'"),
        ("top is a list", "[]", "top: must be an object"),
        ("top is a number", "3", "top: must be an object"),
        ("two documents", '{"rulesets": {}} {"rulesets": {}}', "not JSON"),
    ]

    def test_bad_text(self):
        for label, text, want in self.CASES:
            with self.subTest(label):
                errs = problems_text(text)
                self.assertTrue(errs, f"{label}: accepted")
                self.assertIn(want, " ".join(errs), f"{label}: {errs}")

    def test_error_gives_line_and_column(self):
        text = json.dumps(good(), indent=2).replace('"s2"', '"s2",,', 1)
        errs = problems_text(text)
        self.assertRegex(errs[0], r"line \d+ column \d+")

    def test_not_utf8(self):
        raw = json.dumps(good()).replace('"A"', '"Å"').encode("latin-1")
        self.assertIn("not UTF-8", " ".join(problems_text(raw)))

    def test_utf8_bom_is_accepted(self):
        self.assertEqual(problems_text(b"\xef\xbb\xbf" + json.dumps(good()).encode()), [])

    def test_crlf_and_tabs_are_accepted(self):
        self.assertEqual(problems_text(json.dumps(good(), indent="\t").replace("\n", "\r\n")), [])

    def test_oversize_file(self):
        big = b'{"about": "' + b"x" * (tc.MAX_BYTES + 10) + b'", "rulesets": {}}'
        self.assertIn("byte limit", " ".join(problems_text(big)))

    def test_missing_file(self):
        _, errs = tc.check_file("/nonexistent/ism_rules.json")
        self.assertTrue(errs and "/nonexistent/ism_rules.json" in errs[0])

    def test_directory_instead_of_file(self):
        with tempfile.TemporaryDirectory() as d:
            _, errs = tc.check_file(d)
            self.assertTrue(errs and d in errs[0])


def _sub(o, i=0, rid="xx-a"):
    return o["rulesets"][rid]["sub_bands"][i]


def _acc(o, j=0):
    return _sub(o)["access"][j]


def _lbt(o):
    return _acc(o, 1)["lbt"]


def mut(fn):
    o = good()
    fn(o)
    return o


class BadStructure(unittest.TestCase):
    """Valid JSON that does not say what the user meant: wrong characters, types, missing params, bad values."""

    CASES = [
        # top level
        ("no rulesets", lambda o: o.pop("rulesets"), "missing required key 'rulesets'"),
        ("rulesets is a list", lambda o: o.update(rulesets=[]), "top.rulesets: must be object"),
        ("empty rulesets", lambda o: o.update(rulesets={}), "at least one region"),
        ("unknown top key", lambda o: o.update(regions={}), "top: unknown key 'regions'"),
        ("misspelt top key", lambda o: o.update(rulesetss=o.pop("rulesets")), "did you mean 'rulesets'"),
        ("about is a number", lambda o: o.update(about=3), "top.about: must be text"),
        # region ids: wrong characters
        ("upper-case region id", lambda o: o["rulesets"].update({"EU-SRD": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("space in region id", lambda o: o["rulesets"].update({"eu srd": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("empty region id", lambda o: o["rulesets"].update({"": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("non-ASCII region id", lambda o: o["rulesets"].update({"eu-srð": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("en dash in region id", lambda o: o["rulesets"].update({"eu–srd": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("slash in region id", lambda o: o["rulesets"].update({"us/15.249": o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        ("overlong region id", lambda o: o["rulesets"].update({"a" * 65: o["rulesets"].pop("xx-a")}),
         "region id is not valid"),
        # ruleset
        ("ruleset is a list", lambda o: o["rulesets"].update({"xx-a": []}), "must be an object"),
        ("ruleset no name", lambda o: o["rulesets"]["xx-a"].pop("name"), "missing required key 'name'"),
        ("ruleset no verify", lambda o: o["rulesets"]["xx-a"].pop("verify"), "missing required key 'verify'"),
        ("ruleset no sub_bands", lambda o: o["rulesets"]["xx-a"].pop("sub_bands"),
         "missing required key 'sub_bands'"),
        ("verify as string", lambda o: o["rulesets"]["xx-a"].update(verify="true"), "verify: must be true/false"),
        ("verify as 1", lambda o: o["rulesets"]["xx-a"].update(verify=1), "verify: must be true/false"),
        ("sub_bands is an object", lambda o: o["rulesets"]["xx-a"].update(sub_bands={}), "sub_bands: must be list"),
        ("unknown ruleset key", lambda o: o["rulesets"]["xx-a"].update(subbands=[]),
         "did you mean 'sub_bands'"),
        ("control char in name", lambda o: o["rulesets"]["xx-a"].update(name="A\x07"), "control character"),
        ("NUL in name", lambda o: o["rulesets"]["xx-a"].update(name="A\x00B"), "control character"),
        ("zero-width BOM in name", lambda o: o["rulesets"]["xx-a"].update(name="﻿A"), "control character"),
        # sub-band: missing params
        ("sub-band no id", lambda o: _sub(o).pop("id"), "missing required key 'id'"),
        ("sub-band no lo_hz", lambda o: _sub(o).pop("lo_hz"), "missing required key 'lo_hz'"),
        ("sub-band no hi_hz", lambda o: _sub(o).pop("hi_hz"), "missing required key 'hi_hz'"),
        ("sub-band no eirp", lambda o: _sub(o).pop("max_eirp_dbm"), "missing required key 'max_eirp_dbm'"),
        ("sub-band no src", lambda o: _sub(o).pop("src"), "missing required key 'src'"),
        ("sub-band is a string", lambda o: o["rulesets"]["xx-a"]["sub_bands"].append("s3"), "must be an object"),
        ("sub-band is null", lambda o: o["rulesets"]["xx-a"]["sub_bands"].append(None), "must be an object"),
        # sub-band: wrong types and characters
        ("freq with unit suffix", lambda o: _sub(o).update(lo_hz="868M"), "lo_hz: must be number, got a string"),
        ("freq as quoted number", lambda o: _sub(o).update(hi_hz="868.6e6"), "hi_hz: must be number, got a string"),
        ("freq with comma", lambda o: _sub(o).update(lo_hz="868,000,000"), "must be number"),
        ("eirp with unit", lambda o: _sub(o).update(max_eirp_dbm="14 dBm"), "must be number"),
        ("eirp as bool", lambda o: _sub(o).update(max_eirp_dbm=True), "must be number, got bool"),
        ("eirp as null", lambda o: _sub(o).update(max_eirp_dbm=None), "must be number"),
        ("freq as list", lambda o: _sub(o).update(lo_hz=[868e6]), "must be number"),
        ("id upper case", lambda o: _sub(o).update(id="H1.4"), "is not a valid id"),
        ("id with space", lambda o: _sub(o).update(id="h1 4"), "is not a valid id"),
        ("id as number", lambda o: _sub(o).update(id=14), "id: must be id"),
        ("requires_hopping as string", lambda o: _sub(o).update(requires_hopping="no"), "must be true/false"),
        ("misspelt sub-band key", lambda o: _sub(o).update(max_eirp_dBm=_sub(o).pop("max_eirp_dbm")),
         "did you mean 'max_eirp_dbm'"),
        ("misspelt access key", lambda o: _sub(o).update(acess=_sub(o).pop("access")), "did you mean 'access'"),
        ("unit key instead", lambda o: _sub(o).update(lo_mhz=868.0), "unknown key 'lo_mhz'"),
        # sub-band: values
        ("lo equals hi", lambda o: _sub(o).update(hi_hz=868.0e6), "must be below hi_hz"),
        ("lo above hi", lambda o: _sub(o).update(lo_hz=869e6), "must be below hi_hz"),
        ("freq in MHz by mistake", lambda o: _sub(o).update(lo_hz=868.0, hi_hz=868.6), "out of range"),
        ("negative freq", lambda o: _sub(o).update(lo_hz=-1.0), "out of range"),
        ("freq too high", lambda o: _sub(o).update(hi_hz=1e12), "out of range"),
        ("eirp in mW by mistake", lambda o: _sub(o).update(max_eirp_dbm=100.0), "out of range"),
        ("eirp absurdly low", lambda o: _sub(o).update(max_eirp_dbm=-200.0), "out of range"),
        ("negative min_bw", lambda o: _sub(o).update(min_bw_hz=-5.0), "out of range"),
        ("duplicate sub-band id", lambda o: _sub(o, 1).update(id="s1"), "'s1' used twice"),
        ("empty access list", lambda o: _sub(o).update(access=[]), "access: empty"),
        ("access is an object", lambda o: _sub(o).update(access={"mode": "free"}), "access: must be list"),
        # access
        ("access no mode", lambda o: _acc(o).pop("mode"), "missing required key 'mode'"),
        ("access is a string", lambda o: _sub(o).update(access=["duty"]), "must be an object"),
        ("mode upper case", lambda o: _acc(o).update(mode="Duty"), "is not a valid id"),
        ("mode empty", lambda o: _acc(o).update(mode=""), "is not a valid id"),
        ("duplicate mode", lambda o: _acc(o, 1).update(mode="duty"), "'duty' used twice"),
        ("duty as percent", lambda o: _acc(o).update(duty_max=10), "out of range"),
        ("duty as percent string", lambda o: _acc(o).update(duty_max="1%"), "must be number"),
        ("duty zero", lambda o: _acc(o).update(duty_max=0), "out of range"),
        ("duty negative", lambda o: _acc(o).update(duty_max=-0.1), "out of range"),
        ("duty without window", lambda o: _acc(o).pop("duty_window_s"), "needs 'duty_window_s'"),
        ("window without duty", lambda o: _acc(o).pop("duty_max"), "'duty_window_s' needs"),
        ("window zero", lambda o: _acc(o).update(duty_window_s=0), "out of range"),
        ("window as time text", lambda o: _acc(o).update(duty_window_s="1h"), "must be number"),
        ("mu over one", lambda o: _acc(o).update(mu_max=1.5), "out of range"),
        ("burst zero", lambda o: _acc(o, 1).update(max_burst_s=0), "out of range"),
        ("burst negative", lambda o: _acc(o, 1).update(max_burst_s=-4), "out of range"),
        ("burst in ms by mistake", lambda o: _acc(o, 1).update(max_burst_s=4000000), "out of range"),
        ("off-time negative", lambda o: _acc(o, 1).update(min_off_s=-0.05), "out of range"),
        ("off frac negative", lambda o: _acc(o, 1).update(min_off_frac=-1), "out of range"),
        ("on_max without window", lambda o: _acc(o, 1).update(on_max_s=100), "'on_max_s' needs 'on_window_s'"),
        ("on_window without max", lambda o: _acc(o, 1).update(on_window_s=3600), "'on_window_s' needs 'on_max_s'"),
        ("on_max over window", lambda o: _acc(o, 1).update(on_max_s=4000, on_window_s=3600), "longer than"),
        ("access eirp as text", lambda o: _acc(o).update(max_eirp_dbm="10"), "must be number"),
        ("requires_afa as string", lambda o: _acc(o).update(requires_afa="yes"), "must be true/false"),
        ("afa channels without afa", lambda o: _acc(o).update(afa_min_channels=2), "only goes with 'requires_afa'"),
        ("afa channels zero", lambda o: _acc(o).update(requires_afa=True, afa_min_channels=0), "out of range"),
        ("per_channel as string", lambda o: _acc(o).update(per_channel="yes"), "must be true/false"),
        ("max_bw not above min_bw", lambda o: _sub(o).update(min_bw_hz=5e5, max_bw_hz=2.5e5), "must be below max_bw_hz"),
        ("max_bw zero", lambda o: _sub(o).update(max_bw_hz=0), "out of range"),
        ("hop without requires_hopping", lambda o: _sub(o).update(hop={"min_channels": 50}),
         "'hop' only goes with 'requires_hopping'"),
        ("hop no min_channels", lambda o: _sub(o).update(requires_hopping=True, hop={"min_spacing_hz": 25e3}),
         "missing required key 'min_channels'"),
        ("hop spacing negative", lambda o: _sub(o).update(requires_hopping=True,
                                                          hop={"min_channels": 50, "min_spacing_hz": -1}), "out of range"),
        ("hop bw frac text", lambda o: _sub(o).update(requires_hopping=True,
                                                      hop={"min_channels": 50, "spacing_bw_frac": "1"}), "must be number"),
        ("hop misspelt key", lambda o: _sub(o).update(requires_hopping=True, hop={"min_channel": 50}),
         "did you mean 'min_channels'"),
        ("unknown access key", lambda o: _acc(o).update(duty_percent=1), "unknown key 'duty_percent'"),
        ("misspelt access param", lambda o: _acc(o, 1).update(max_burst=4.0), "did you mean 'max_burst_s'"),
        # lbt
        ("lbt is a number", lambda o: _acc(o, 1).update(lbt=-80), "lbt: must be object"),
        ("lbt no listen", lambda o: _lbt(o).pop("listen_s"), "missing required key 'listen_s'"),
        ("lbt no threshold", lambda o: _lbt(o).pop("threshold_dbm"), "exactly one of"),
        ("lbt two thresholds", lambda o: _lbt(o).update(threshold_dbm_per_mhz=-100), "exactly one of"),
        ("lbt power ref alone", lambda o: _lbt(o).update(power_ref_dbm=20), "only goes with"),
        ("lbt threshold positive", lambda o: _lbt(o).update(threshold_dbm=10), "out of range"),
        ("lbt threshold text", lambda o: _lbt(o).update(threshold_dbm="-80dBm"), "must be number"),
        ("lbt listen zero", lambda o: _lbt(o).update(listen_s=0), "out of range"),
        ("lbt listen in us by mistake", lambda o: _lbt(o).update(listen_s=5000), "out of range"),
        ("lbt rand negative", lambda o: _lbt(o).update(listen_rand_s=-0.001), "out of range"),
        ("lbt unknown key", lambda o: _lbt(o).update(threshold=-80), "unknown key 'threshold'"),
    ]

    def test_bad_structure(self):
        for label, fn, want in self.CASES:
            with self.subTest(label):
                errs = problems(mut(fn))
                self.assertTrue(errs, f"{label}: accepted")
                self.assertIn(want, " ".join(errs), f"{label}: {errs}")

    def test_errors_name_the_place(self):
        errs = problems(mut(lambda o: _lbt(o).update(threshold_dbm="x")))
        self.assertIn("rulesets['xx-a'].sub_bands[0].access[1].lbt.threshold_dbm", errs[0])

    def test_every_problem_reported_at_once(self):
        def many(o):
            _sub(o).update(lo_hz="868M")
            _acc(o).update(duty_max=5)
            _sub(o, 1).pop("src")
        self.assertGreaterEqual(len(problems(mut(many))), 3)

    def test_mutations_do_not_leak(self):
        for _, fn, _ in self.CASES:
            fn(copy.deepcopy(good()))
        self.assertEqual(problems(good()), [])

    def test_every_key_in_the_schema_is_exercised(self):
        """A key added to the schema without a bad-value case here fails this test."""
        text = " ".join(label + " " + want for label, _, want in self.CASES)
        text += " " + " ".join(json.dumps(mut(fn)) for _, fn, _ in self.CASES)
        for spec in (tc.TOP_KEYS, tc.RULESET_KEYS, tc.SUB_KEYS, tc.ACCESS_KEYS, tc.LBT_KEYS):
            for k in spec:
                self.assertIn(k, text)


def pgood():
    """A small valid parameter file: every key the code reads, plus one free parameter."""
    kinds = dict(tc.CODE_KINDS)
    params = []
    for k, kind in kinds.items():
        d = {"key": k, "label": k.upper(), "group": "G", "kind": kind}
        if kind == "choice":
            d["choices_from" if k in ("region", "access") else "choices"] = (
                "regions" if k == "region" else "access_modes" if k == "access" else ["iq", "fm"])
        params.append(d)
    params.append({"key": "ppm", "label": "PPM", "group": "H", "kind": "number", "lo": -100, "hi": 100,
                   "step": 1, "default": 0, "help": "clock"})
    return {"about": "t", "groups": ["G", "H"], "params": params}


def _p(o, key):
    return next(d for d in o["params"] if d["key"] == key)


def pmut(fn):
    o = pgood()
    fn(o)
    return o


class ShippedParams(unittest.TestCase):
    def test_shipped_params_file_is_valid(self):
        obj, errs = tc.check_file(SHIPPED_PARAMS)
        self.assertEqual(errs, [], "\n".join(errs))
        self.assertIn("params", obj)

    def test_good_fixture_is_valid(self):
        self.assertEqual(tc.validate_params(pgood()), [])

    def test_kind_detected_by_top_level(self):
        obj, errs = tc.check_bytes(json.dumps(pgood()).encode(), "p.json")
        self.assertEqual(errs, [])


class BadParams(unittest.TestCase):
    """Hand edits to rf_params.json: the settings page and the ;rf: parser are built from it, so each must fail
    the build instead of the GUI."""

    CASES = [
        ("no params", lambda o: o.pop("params"), "missing required key 'params'"),
        ("no groups", lambda o: o.pop("groups"), "missing required key 'groups'"),
        ("params is an object", lambda o: o.update(params={}), "params: must be list"),
        ("empty groups", lambda o: o.update(groups=[]), "groups: empty"),
        ("blank group name", lambda o: o["groups"].append(" "), "must be non-empty text"),
        ("group twice", lambda o: o["groups"].append("G"), "listed twice"),
        ("unknown top key", lambda o: o.update(param=[]), "unknown key 'param'"),
        ("param is a string", lambda o: o["params"].append("ppm"), "must be an object"),
        ("no key", lambda o: _p(o, "ppm").pop("key"), "missing required key 'key'"),
        ("no label", lambda o: _p(o, "ppm").pop("label"), "missing required key 'label'"),
        ("blank label", lambda o: _p(o, "ppm").update(label="  "), "label: empty"),
        ("no group", lambda o: _p(o, "ppm").pop("group"), "missing required key 'group'"),
        ("no kind", lambda o: _p(o, "ppm").pop("kind"), "missing required key 'kind'"),
        ("group not listed", lambda o: _p(o, "ppm").update(group="Z"), "not in groups"),
        ("key upper case", lambda o: _p(o, "ppm").update(key="PPM"), "not a valid key"),
        ("key with dash", lambda o: _p(o, "ppm").update(key="clock-ppm"), "not a valid key"),
        ("key with dot", lambda o: _p(o, "ppm").update(key="rf.ppm"), "not a valid key"),
        ("key non-ASCII", lambda o: _p(o, "ppm").update(key="pp\u00b5"), "not a valid key"),
        ("key starts with digit", lambda o: _p(o, "ppm").update(key="2ppm"), "not a valid key"),
        ("key too long", lambda o: _p(o, "ppm").update(key="p" * 33), "not a valid key"),
        ("reserved key", lambda o: _p(o, "ppm").update(key="describe"), "reserved"),
        ("duplicate key", lambda o: o["params"].append(dict(_p(o, "ppm"))), "already defined"),
        ("unknown kind", lambda o: _p(o, "ppm").update(kind="float"), "kind: 'float'"),
        ("kind as number", lambda o: _p(o, "ppm").update(kind=1), "kind: must be text"),
        ("misspelt param key", lambda o: _p(o, "ppm").update(hlep="x"), "did you mean 'help'"),
        ("lo as string", lambda o: _p(o, "ppm").update(lo="-100"), "lo: must be number"),
        ("lo above hi", lambda o: _p(o, "ppm").update(lo=200), "above hi"),
        ("step zero", lambda o: _p(o, "ppm").update(step=0), "step: must be above 0"),
        ("si as string", lambda o: _p(o, "ppm").update(si="yes"), "si: must be true/false"),
        ("required as 1", lambda o: _p(o, "ppm").update(required=1), "required: must be true/false"),
        ("override as string", lambda o: _p(o, "ppm").update(override="true"), "override: must be true/false"),
        ("help with control char", lambda o: _p(o, "ppm").update(help="a\x1bb"), "control character"),
        ("default out of range", lambda o: _p(o, "ppm").update(default=500), "outside lo..hi"),
        ("default as string", lambda o: _p(o, "ppm").update(default="0"), "finite number"),
        ("range on a flag", lambda o: _p(o, "hop").update(lo=0), "only go with kind number"),
        ("si on a choice", lambda o: _p(o, "mod").update(si=True), "only go with kind number"),
        ("choices on a number", lambda o: _p(o, "ppm").update(choices=["a"]), "only go with kind choice"),
        ("choice without list", lambda o: _p(o, "mod").pop("choices"), "exactly one of"),
        ("choice with both lists", lambda o: _p(o, "region").update(choices=["eu-srd"]), "exactly one of"),
        ("empty choices", lambda o: _p(o, "mod").update(choices=[]), "choices: empty"),
        ("choice upper case", lambda o: _p(o, "mod").update(choices=["IQ"]), "not a valid choice"),
        ("choice with comma", lambda o: _p(o, "mod").update(choices=["a,b"]), "not a valid choice"),
        ("choice listed twice", lambda o: _p(o, "mod").update(choices=["fm", "fm"]), "listed twice"),
        ("choice not text", lambda o: _p(o, "mod").update(choices=[1]), "not a valid choice"),
        ("bad choices_from", lambda o: _p(o, "region").update(choices_from="countries"), "choices_from"),
        ("flag default text", lambda o: _p(o, "hop").update(default="no"), "true/false"),
        ("choice default not listed", lambda o: _p(o, "mod").update(default="ssb"), "one of the choices"),
        ("code key missing", lambda o: o["params"].remove(_p(o, "f")), "'f' is missing"),
        ("code key wrong kind", lambda o: _p(o, "f").update(kind="text"), "'f' must be number"),
        ("code flag wrong kind", lambda o: _p(o, "hop").update(kind="number"), "'hop' must be flag"),
    ]

    def test_bad_params(self):
        for label, fn, want in self.CASES:
            with self.subTest(label):
                errs = tc.validate_params(pmut(fn))
                self.assertTrue(errs, f"{label}: accepted")
                self.assertIn(want, " ".join(errs), f"{label}: {errs}")

    def test_errors_name_the_place(self):
        o = pgood()
        i = o["params"].index(_p(o, "ppm"))
        _p(o, "ppm").update(lo="x")
        self.assertIn(f"params[{i}].lo", tc.validate_params(o)[0])

    def test_broken_json_text(self):
        for text in ('{"params": [', "{'params': []}", '{"params": [], "params": []}'):
            with self.subTest(text):
                _, errs = tc.check_bytes(text.encode(), "p.json")
                self.assertTrue(errs)


class CommandLine(unittest.TestCase):
    def run_check(self, *paths):
        return subprocess.run([sys.executable, str(CHECK_PY), *map(str, paths)], capture_output=True, text=True)

    def test_good_file_exits_0(self):
        r = self.run_check(SHIPPED, SHIPPED_PARAMS)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("ok:", r.stdout)

    def test_bad_file_exits_1_with_every_problem(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "bad.json"
            o = good()
            _sub(o).update(lo_hz="868M")
            _acc(o).update(duty_max=5)
            p.write_text(json.dumps(o))
            r = self.run_check(p)
        self.assertEqual(r.returncode, 1)
        self.assertIn("lo_hz", r.stdout)
        self.assertIn("duty_max", r.stdout)

    def test_no_arguments_exits_2(self):
        self.assertEqual(self.run_check().returncode, 2)

    def test_runs_without_the_package(self):
        """The build calls it with a bare python3: it must import nothing from modemgui."""
        src = CHECK_PY.read_text()
        self.assertNotIn("from .", src)
        self.assertNotIn("import modemgui", src)


if __name__ == "__main__":
    unittest.main()
