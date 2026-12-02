"""Compare vqrate.py runs whose codebooks were trained on different speech.

usage: vqab.py OUT_DIR LABEL=RUN_DIR LABEL=RUN_DIR ...
The first arm is the reference. Each RUN_DIR holds the vq_scores.json and listen/ of one vqrate.py
run, all scored on the same three test sets: LibriSpeech held-out speakers, the TV talk show clip
and the radio test dir. Prints the sweep with every arm's STOI and its delta to the reference,
the log spectral distortion at every codebook size, and a verdict per arm at the point the
reference chose.

Verdict rule at that point: an arm is worth keeping when clean STOI drops by no more than
CLEAN_TOL and TV show or radio STOI rises by at least GAIN_MIN. STOI is a crude proxy, so the
verdict only says which way to listen first.

OUT_DIR/listen gets one wav per arm for the TV show and radio clips at the chosen point, named
tv_show_<label>.wav and radio_<label>.wav, beside tv_show.wav and radio.wav, the inputs.
"""
import json
import os
import shutil
import sys

CLEAN_TOL = 0.01
GAIN_MIN = 0.005
COLS = (("stoi_test", "test"), ("stoi_tv_show", "tv_show"), ("stoi_radio", "radio"))


def load(d):
    return json.load(open(os.path.join(d, "vq_scores.json")))


def key(t):
    return t["frame_ms"], t["lsp_bits"]


def main(out, arms):
    runs = [(lab, d, load(d)) for lab, d in arms]
    for lab, _, r in runs:
        if "stoi_radio" not in r["sweep"][0] or "stoi_tv_show" not in r["sweep"][0]:
            print("AB1 FAIL arm %s has no radio or tv_show column" % lab)
            sys.exit(1)
    print("AB1 PASS " + " ".join("%s_train_min=%.1f%s" % (lab, r["train_minutes"], "" if r.get("libri_trained", True) else "_radio_only")
                                 for lab, _, r in runs) + " radio_test_files=%d" % runs[0][2]["radio_test_files"])
    ref_lab, ref_dir, ref = runs[0]
    print("   unquantized stoi: test %.3f  radio %.3f" % (ref["stoi_unquantized"], ref["stoi_radio_unquantized"]))
    by = [{key(t): t for t in r["sweep"]} for _, _, r in runs]
    rows = []
    for col, name in COLS:
        print("   %s STOI, %s" % (name, "  ".join("%-14s" % lab if i == 0 else "%-14s" % (lab + " delta") for i, (lab, _, _) in enumerate(runs))))
        for t in ref["sweep"]:
            k = key(t)
            v0 = t[col]
            cells = ["%.3f         " % v0] + ["%.3f %+.3f  " % (b[k][col], b[k][col] - v0) for b in by[1:]]
            print("   %2d ms %2d bits %5.0f bps  %s" % (k[0], k[1], t["bps"], " ".join(cells)))
    for t in ref["sweep"]:
        k = key(t)
        rows.append({"frame_ms": k[0], "lsp_bits": k[1], "bps": t["bps"],
                     "arms": {lab: {c: b[k][c] for c, _ in COLS} for (lab, _, _), b in zip(runs, by)}})
    print("   lsd dB per arm, LibriSpeech test | radio test")
    for k in ref["lsd"]:
        print("   %-7s %s | %s" % (k, " ".join("%s %.2f" % (lab, r["lsd"][k]["mean_db"]) for lab, _, r in runs),
                                  " ".join("%s %.2f" % (lab, r["lsd_radio"][k]["mean_db"]) for lab, _, r in runs)))
    c = ref["chosen"]
    verdicts = {}
    for (lab, _, _), b in zip(runs[1:], by[1:]):
        u, t = b[key(c)], by[0][key(c)]
        dc, dt, dr = (u[col] - t[col] for col, _ in COLS)
        keep = dc >= -CLEAN_TOL and max(dt, dr) >= GAIN_MIN
        verdicts[lab] = "keep" if keep else ("clean_cost_too_high" if dc < -CLEAN_TOL else "no_gain")
        print("AB2 PASS %s against %s at %dms/%dbits %.0f bps: clean %+.3f tv_show %+.3f radio %+.3f verdict=%s" % (
            lab, ref_lab, c["frame_ms"], c["lsp_bits"], c["bps"], dc, dt, dr, verdicts[lab]))
    listen = os.path.join(out, "listen")
    os.makedirs(listen, exist_ok=True)
    for clip in ("tv_show", "radio"):
        shutil.copyfile(os.path.join(ref_dir, "listen", clip + "_original.wav"), os.path.join(listen, clip + ".wav"))
        shutil.copyfile(os.path.join(ref_dir, "listen", clip + "_unquantized.wav"), os.path.join(listen, clip + "_unquantized.wav"))
        for lab, d, _ in runs:
            shutil.copyfile(os.path.join(d, "listen", clip + "_chosen_vq.wav"), os.path.join(listen, "%s_%s.wav" % (clip, lab)))
    print("   listen: %s, tv_show_<arm>.wav and radio_<arm>.wav at the chosen point" % listen)
    json.dump({"arms": [lab for lab, _, _ in runs], "rows": rows, "chosen": c, "verdicts": verdicts},
              open(os.path.join(out, "ab_compare.json"), "w"), indent=1)
    print("VQAB DONE")


if __name__ == "__main__":
    main(sys.argv[1], [tuple(a.split("=", 1)) for a in sys.argv[2:]])
