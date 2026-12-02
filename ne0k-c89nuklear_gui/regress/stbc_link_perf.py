"""Alamouti transmit diversity, link level: the complex link in virtual time, every TX chain to every RX chain faded on
its own, one antenna each end against 2x1, 1x2 and 2x2 on the same fading draws.

    python3 regress/stbc_link_perf.py <iq_link.so> [snr_db=12] [seeds=1-8] [limit_s=120]   (from ne0k-c89nuklear_gui/)

Each draw: A sends a 3000 B message, B a 220 B reply.  1x1 and 1x2 send on TX chain 1 alone; 2x1 and 2x2 send on both
TX chains, each at the level one chain sends, as two radio PAs do.  1x2 and 2x2 receive on two chains with MRC, chain 2
starting late.  A row a draw: delivered or not, seconds from link up to both messages done, frames ok and bad.  Then
per mode the draws delivered, the median and mean time over the draws every mode delivered, the goodput those times
give and the bad frames.

Grades, floors set from the first host run on 2026-12-01 less a margin.  That run at 12 dB: 1x1 delivered 6/8, 2x1,
1x2 and 2x2 8/8; over the 6 common draws the median was 30.3 s, 8.1 s, 1.9 s and 1.7 s, and 2x2 had 27 bad frames to
1x2's 61:
  2x1 delivers at least as many draws as 1x1, and 2x2 at least as many as 1x2;
  2x1's median time over the common draws at most 0.5 of 1x1's, 2x2's at most 1.2 of 1x2's;
  2x2's bad frames over the common draws no more than 1x2's.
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
MODES = ((0, 0, "1x1"), (0, 1, "2x1"), (1, 0, "1x2"), (1, 1, "2x2"))   # rx diversity mode, tx2, name
res = {m: {} for _, _, m in MODES}
print(f"Alamouti transmit diversity, link level: {SNR:g} dB, draws {SEEDS[0]}-{SEEDS[-1]}, {BYTES} B a draw, cap {LIMIT:g} s")
for sd in SEEDS:
    row = []
    for dm, t2, mn in MODES:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            # TX chain 1's paths are the same draws in every mode; a tx2 run adds TX chain 2's after them
            ok = R.run("stbcperf-%d" % sd, snr_db=SNR, msgs_a=MSG_A, msgs_b=MSG_B, limit_s=LIMIT,
                       div=dict(mode=dm, tx2=bool(t2), fade=True, skew_s=0.37, fade_seed=sd, need_lock=False))
        x = dict(R.run.last, ok=ok)
        x["dt"] = x["t"] - x["up"] if x["up"] is not None else None
        res[mn][sd] = x
        row.append(f"{mn} {'ok  ' if ok else 'FAIL'} {x['dt'] if x['dt'] is not None else -1:6.1f} s "
                   f"frames {x['frames_ok']}/{x['frames_bad']}")
    print(f"draw {sd} | " + " | ".join(row), flush=True)

common = [sd for sd in SEEDS if all(res[m][sd]["ok"] for _, _, m in MODES)]
summ = {}
print(f"\nover the {len(common)} draws every mode delivered:")
for _, _, mn in MODES:
    dts = [res[mn][sd]["dt"] for sd in common]
    nd = sum(res[mn][sd]["ok"] for sd in SEEDS)
    med = statistics.median(dts) if dts else float("nan")
    mean = statistics.mean(dts) if dts else float("nan")
    bad = sum(res[mn][sd]["frames_bad"] for sd in common)
    summ[mn] = dict(n=nd, med=med, bad=bad)
    print(f"  {mn:4s} delivered {nd}/{len(SEEDS)}  median {med:6.1f} s  mean {mean:6.1f} s  goodput {BYTES / med if dts else 0:6.1f} B/s"
          f"  bad frames {bad}")

fails = []
if summ["2x1"]["n"] < summ["1x1"]["n"]:
    fails.append(f"2x1 delivered {summ['2x1']['n']}, 1x1 {summ['1x1']['n']}")
if summ["2x2"]["n"] < summ["1x2"]["n"]:
    fails.append(f"2x2 delivered {summ['2x2']['n']}, 1x2 {summ['1x2']['n']}")
if not common:
    fails.append("no draw every mode delivered")
else:
    if summ["2x1"]["med"] > 0.5 * summ["1x1"]["med"]:
        fails.append(f"2x1 median {summ['2x1']['med']:.1f} s over 0.5 of 1x1's {summ['1x1']['med']:.1f} s")
    if summ["2x2"]["med"] > 1.2 * summ["1x2"]["med"]:
        fails.append(f"2x2 median {summ['2x2']['med']:.1f} s over 1.2 of 1x2's {summ['1x2']['med']:.1f} s")
    if summ["2x2"]["bad"] > summ["1x2"]["bad"]:
        fails.append(f"2x2 bad frames {summ['2x2']['bad']}, 1x2's {summ['1x2']['bad']}")
for f in fails:
    print("FAIL", f)
print(f"{'FAIL' if fails else 'PASS'} {len(fails)} problem(s)")
sys.exit(1 if fails else 0)
