"""1x2 receive diversity, link level: the complex link in virtual time, both ends faded, one antenna against
selection and MRC on the same fading draws.

    python3 regress/div_link_perf.py <iq_link.so> [snr_db=12] [seeds=1-8] [limit_s=120]   (from ne0k-c89nuklear_gui/)

Each draw: A sends a 3000 B message, B a 220 B reply, every receive chain faded on its own, chain 2 starting late.
A row a draw: delivered or not, seconds from link up to both messages done, frames ok and bad.  Then per mode the
draws delivered, the median and mean time over the draws every mode delivered, the goodput those times give and
the bad frames.

Grades, floors set from the first host run on 2026-12-01 less a margin.  That run at 12 dB: one antenna delivered
4/8, selection 7/8, MRC 8/8; over the 4 common draws the median was 17.5 s, 14.4 s and 1.9 s.
  MRC delivers at least as many draws as one antenna, and selection at least one fewer than one antenna at worst;
  MRC's median time over the common draws at most 0.6 of one antenna's, selection's at most 0.9.
"""
import contextlib, io, os, statistics, sys

so = sys.argv[1]
opt = dict(a.split("=", 1) for a in sys.argv[2:] if "=" in a)
SNR = float(opt.get("snr_db", 12))
lo, _, hi = opt.get("seeds", "1-8").partition("-")
SEEDS = list(range(int(lo), int(hi or lo) + 1))
LIMIT = float(opt.get("limit_s", 120))
sys.argv = [sys.argv[0], so]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import iq_link_regress as R

MSG_A, MSG_B = (R.MSG[:3000],), (b"faded reply" * 20,)
BYTES = len(MSG_A[0]) + len(MSG_B[0])
MODES = ((0, "one"), (2, "select"), (1, "mrc"))
res = {m: {} for _, m in MODES}
print(f"1x2 receive diversity, link level: {SNR:g} dB, draws {SEEDS[0]}-{SEEDS[-1]}, {BYTES} B a draw, cap {LIMIT:g} s")
for sd in SEEDS:
    row = []
    for dm, mn in MODES:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            ok = R.run("divperf-%d" % sd, snr_db=SNR, msgs_a=MSG_A, msgs_b=MSG_B, limit_s=LIMIT,
                       div=dict(mode=dm, fade=True, skew_s=0.37, fade_seed=sd, need_lock=False))
        x = dict(R.run.last, ok=ok)
        x["dt"] = x["t"] - x["up"] if x["up"] is not None else None
        res[mn][sd] = x
        row.append(f"{mn} {'ok  ' if ok else 'FAIL'} {x['dt'] if x['dt'] is not None else -1:6.1f} s "
                   f"frames {x['frames_ok']}/{x['frames_bad']}")
    print(f"draw {sd} | " + " | ".join(row), flush=True)

common = [sd for sd in SEEDS if all(res[m][sd]["ok"] for _, m in MODES)]
summ = {}
print(f"\nover the {len(common)} draws every mode delivered:")
for _, mn in MODES:
    dts = [res[mn][sd]["dt"] for sd in common]
    nd = sum(res[mn][sd]["ok"] for sd in SEEDS)
    med = statistics.median(dts) if dts else float("nan")
    mean = statistics.mean(dts) if dts else float("nan")
    bad = sum(res[mn][sd]["frames_bad"] for sd in common)
    summ[mn] = dict(n=nd, med=med)
    print(f"  {mn:6s} delivered {nd}/{len(SEEDS)}  median {med:6.1f} s  mean {mean:6.1f} s  goodput {BYTES / med if dts else 0:6.1f} B/s"
          f"  bad frames {bad}")

fails = []
if summ["mrc"]["n"] < summ["one"]["n"]:
    fails.append(f"MRC delivered {summ['mrc']['n']}, one antenna {summ['one']['n']}")
if summ["select"]["n"] < summ["one"]["n"] - 1:
    fails.append(f"selection delivered {summ['select']['n']}, one antenna {summ['one']['n']}")
if not common:
    fails.append("no draw every mode delivered")
else:
    if summ["mrc"]["med"] > 0.6 * summ["one"]["med"]:
        fails.append(f"MRC median {summ['mrc']['med']:.1f} s over 0.6 of one antenna's {summ['one']['med']:.1f} s")
    if summ["select"]["med"] > 0.9 * summ["one"]["med"]:
        fails.append(f"selection median {summ['select']['med']:.1f} s over 0.9 of one antenna's {summ['one']['med']:.1f} s")
for f in fails:
    print("FAIL", f)
print(f"{'FAIL' if fails else 'PASS'} {len(fails)} problem(s)")
sys.exit(1 if fails else 0)
