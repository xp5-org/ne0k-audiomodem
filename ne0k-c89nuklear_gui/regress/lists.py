#!/usr/bin/env python3
"""The c89 regression lists: every regress script, what it needs, and which list runs it.

usage: lists.py show [LIST]                                   the entries, one line each
       lists.py libs OUT                                      build every shared library the unit list loads
       lists.py run ENTRY --bin NE0K-NUKLEAR --out OUT        one entry; its log is OUT/ENTRY.log
       lists.py run-list LIST --bin NE0K-NUKLEAR --out OUT    every entry of LIST in order, then a table
       Run from ne0k-c89nuklear_gui/.  The testlists c89-regress-unit, c89-radio-single, c89-radio-dual and
       c89-radio-air call it, one entry a step.

Lists, by who the user is:
  unit    no audio device, no medium, no radio: the C files against the Qt engine's Python on the same input,
          in virtual time or byte for byte, and single nodes on loop:
  single  one radio a station: a sound-card radio, an I/Q radio, one Pluto on one channel or split inside its
          window.  Live nodes in real time on the GNU Radio medium and on pluto_sim.py
  dual    two radios and more a station: RX and TX on two radios, two to four ports, two channels or both chains
          of one Pluto, a sound-card radio beside a Pluto, two processes on one Pluto through sdrd, a cross-band
          repeater.  The pluto_sim checks of sdrtool come first, so a failing cell is not the mock's fault
  air     the lab Pluto, on air at 19 dB attenuation or more, about -12 dBm.  Never run without telling the user
          first: the testlist is watched and pinned to the manager

Not in any list, run on their own:
  gaps_regress.py, qt_interop_live.py, hub_interop_live.py   a Qt app as the peer
  ui_shots.py, layout_regress.py                              the GUI under Xvfb, the c89-ui-shots testlist
  voc_regress.py, voice_live.py, voc_stt_regress.py           the vocoder testlists, with the codebook and speech:
                                                              c89-voc-stt the codec, c89-voc-hop1 one hop
  hs_probe_chan.py, hs_probe_isi.py, css_rx_bench.py, p54c_perf.py   measurements, no pass or fail

Tokens in a command: {bin} the ne0k-nuklear binary, {sdrtool} OUT/sdrtool, {lib:NAME} OUT/lib/NAME.so, {out} OUT/ENTRY,
{py} this Python, {qtpy} the Qt venv's Python for the scripts that import the Qt engine as their reference,
{grpy} the Python with gnuradio, {sim} regress/pluto_sim.py."""
import os
import shlex
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CDIR = os.path.dirname(HERE)
O = "../audiotestserver/tests/OFDM/c"
T = "../audiotestserver/tests"
RS = "../audiotestserver/tests/c/rs255.c"
QTPY = os.environ.get("QT_PYTHON", "/opt/venv/bin/python")
GRPY = os.environ.get("MODEMGUI_GR_PYTHON", "/usr/bin/python3")

OFDM_CORE = [f"{O}/ofdm_cfg.c", f"{O}/ofdm_fft.c", f"{O}/ofdm_sym.c"]
OFDM_FRAME = [f"{O}/ofdm_mod.c", f"{O}/ofdm_dem.c", f"{O}/ofdm_sync.c", f"{O}/ofdm_frame.c"]
HS_LINK = ["hs_link.c", "mel.c", "batstore.c", "cca.c", "fftc.c", "hs_msg.c", "hs_dec.c", "hs_probe.c", "hs_wire.c",
           "ql_frame.c", "dx_filt.c", "dx_ec.c", f"{O}/ofdm_fdd.c", f"{O}/ofdm_hs.c", *OFDM_CORE, f"{O}/ofdm_acq.c",
           f"{O}/ofdm_rl.c", f"{O}/ofdm_probe.c", *OFDM_FRAME, RS]
C89 = ["-std=c89", "-DOFDM_C89_MATH", "-O2", "-fPIC", "-shared", f"-I{O}", f"-I{T}/c", "-I."]
BAT = ["-DOFDM_HS_BAT_MAX=1544"]
CSS = f"{T}/CSS/c"

# name -> compiler flags and sources, as each script's docstring builds it
LIBS = {
    "hs_wire": (C89, ["hs_wire.c"]),
    "hs_msg": (C89, ["hs_msg.c", "hs_dec.c", *OFDM_CORE, f"{O}/ofdm_acq.c", f"{O}/ofdm_rl.c", RS]),
    "hs_probe": (C89, ["hs_probe.c", "hs_dec.c", "hs_wire.c", *OFDM_CORE, f"{O}/ofdm_acq.c", f"{O}/ofdm_probe.c"]),
    "ql_frame": (C89, ["ql_frame.c", "hs_wire.c", *OFDM_CORE, *OFDM_FRAME, RS]),
    "mel": (C89, ["mel.c", "ql_frame.c", "hs_wire.c", *OFDM_CORE, *OFDM_FRAME, RS]),
    "hs_link": (C89 + BAT, HS_LINK),
    "mesh": (C89 + BAT + ["-Wno-long-long"], ["mesh.c", *HS_LINK]),
    "hub": (C89 + BAT, ["hub.c", *HS_LINK]),
    "iq_link": (C89, ["iq_link.c", f"{O}/ofdm_cx*.c", *OFDM_CORE, f"{O}/ofdm_acq.c", f"{O}/ofdm_probe.c", *OFDM_FRAME, RS]),
    "dx_ec": (C89, ["dx_ec.c", f"{O}/ofdm_fft.c"]),
    "dx_filt": (C89, ["dx_filt.c"]),
    "ofdmdet": (C89, ["ofdmdet.c", "fftc.c", f"{O}/ofdm_cfg.c", f"{O}/ofdm_acq.c", f"{O}/ofdm_fft.c"]),
    "lp": (C89, ["lineprobe.c", "linesweep.c", "fftc.c"]),
    "csl": (["-std=c99", "-O2", "-fPIC", "-shared", "-DOFDM_C89_MATH", "-I.", f"-I{T}/OFDM/c", f"-I{T}/c", f"-I{CSS}"],
            ["css_live.c", "css_mfrx.c", "css_mary.c", "fftc.c", "hs_dec.c", f"{CSS}/css_enc.c", RS, f"{CSS}/css_pll.c", f"{CSS}/css_corr.c",
             f"{CSS}/css_pllaux.c", f"{CSS}/css_retro.c", f"{CSS}/css_pfft.c", f"{CSS}/css_trk.c", f"{CSS}/css_dec.c",
             f"{CSS}/css_mf.c", f"{CSS}/css_fft.c"]),
}

# entry, list, command, timeout in s, what it checks
E = []


def cell_text(name):
    """A radio_setup_regress cell's description, from that script's docstring."""
    out, on = [], False
    for ln in open(os.path.join(HERE, "radio_setup_regress.py")).read().split('"""')[1].splitlines():
        if ln.startswith("  " + name + " "):
            out, on = [ln[len(name) + 2:].strip()], True
        elif on and ln.startswith("    ") and ln.strip():
            out.append(ln.strip())
        elif on:
            break
    return " ".join(out) or "radio_setup_regress " + name


def e(name, lst, cmd, tmo, what):
    E.append((name, lst, cmd, tmo, what))


# -- unit: C against the Qt engine's Python, no device --------------------------------------------------------------
e("hs_wire", "unit", "{py} regress/hs_wire_regress.py {lib:hs_wire}", 300, "the BAT wire codec, RLE and proofs")
e("hs_msg", "unit", "{py} regress/hs_msg_regress.py {lib:hs_msg}", 900, "handshake messages, the station ID message")
e("hs_probe", "unit", "{py} regress/hs_probe_regress.py {lib:hs_probe}", 900, "the probe and its BAT")
e("ql_frame", "unit", "{py} regress/ql_frame_regress.py {lib:ql_frame}", 600, "the Qt 6-byte link frame, sample for sample")
e("ql_stream", "unit", "{py} regress/ql_stream_regress.py {lib:ql_frame}", 600, "the stream data plane frames")
e("mel", "unit", "{py} regress/mel_regress.py {lib:mel}", 600, "frames sized in time per geometry")
e("hs_link", "unit", "{py} -u regress/hs_link_regress.py {lib:hs_link}", 3600,
  "two links in virtual time: half, oneway, stream, full, arq, bcast, table changes")
e("txsched", "unit", "{py} -u regress/txsched_regress.py {lib:hs_link}", 2400, "the ID slots and holds the TX rules ask for")
e("iq_link", "unit", "{py} -u regress/iq_link_regress.py {lib:iq_link}", 2400, "the complex link in virtual time")
e("div_perf", "unit", "gcc -O2 -DOFDM_C89_MATH -I. -I" + O + " -I" + T + "/c regress/div_perf.c " + O + "/ofdm_cx*.c "
  + " ".join(OFDM_CORE + OFDM_FRAME) + " " + O + "/ofdm_acq.c " + O + "/ofdm_probe.c " + RS + " -lm -o {out}/div_perf && {out}/div_perf 400",
  1800, "1x2 receive diversity per frame: SNR for 50% and 90% one chain, selection, MRC; flat, Rayleigh, weak and dead chain 2")
e("alamouti_perf", "unit", "gcc -O2 -DOFDM_C89_MATH -I. -I" + O + " -I" + T + "/c regress/alamouti_perf.c " + O + "/ofdm_cx*.c "
  + " ".join(OFDM_CORE + OFDM_FRAME) + " " + O + "/ofdm_acq.c " + O + "/ofdm_probe.c " + RS
  + " -lm -o {out}/alamouti_perf && {out}/alamouti_perf 400",
  1800, "Alamouti transmit diversity per frame: 1x1, 1x2, 2x1 at half and full power, 2x2; flat, Rayleigh, "
  "antennas 1, 0.5, 0.25 and 0 wavelengths apart, TX chain 2 dead")
BOND_PERF = ("gcc -O2 -DOFDM_C89_MATH -I. -I" + O + " -I" + T + "/c regress/bond_perf.c bond.c iq_link.c " + O + "/ofdm_cx*.c "
             + " ".join(OFDM_CORE + OFDM_FRAME) + " " + O + "/ofdm_acq.c " + O + "/ofdm_probe.c " + RS + " -lm -o {out}/bond_perf")
e("bond_perf_layer", "unit", BOND_PERF + " && for s in stripe parity mirror; do {out}/bond_perf layer=1 legs=3 spread=$s want_mbps=50 "
  "|| exit 1; done", 300, "the bond layer alone over ideal legs: at least 50 Mbit/s of CPU in each spread")
e("bond_perf", "unit", BOND_PERF + " && {out}/bond_perf fs=2000000 legs=2 bits=4 want_mbps=2 max_load=0.8", 1800,
  "the bond over two one-way I/Q legs at 2 MS/s: 2 Mbit/s goodput, each end under 0.8 of a core")
e("div_link_perf", "unit", "{py} -u regress/div_link_perf.py {lib:iq_link}", 3600,
  "1x2 receive diversity on the link: time to deliver over 8 fading draws, one antenna against selection and MRC")
e("stbc_link_perf", "unit", "{py} -u regress/stbc_link_perf.py {lib:iq_link}", 3600,
  "Alamouti transmit diversity on the link: time to deliver over 8 fading draws, 1x1 against 2x1, 1x2 and 2x2")
e("mesh", "unit", "{grpy} -u regress/mesh_regress.py {lib:mesh}", 3600, "two and three mesh nodes in virtual time")
e("hub", "unit", "{grpy} -u regress/hub_regress.py {lib:hub}", 3600, "hub and hub_relay in virtual time")
e("dx_ec", "unit", "{py} regress/dx_ec_regress.py {lib:dx_ec}", 600, "the full-duplex echo canceller")
e("dx_filt", "unit", "{py} regress/dx_filt_regress.py {lib:dx_filt}", 300, "the full-duplex band filters")
e("ofdmdet", "unit", "{grpy} regress/ofdmdet_regress.py {lib:ofdmdet}", 600, "the passive OFDM detector")
e("css_rx", "unit", "{py} regress/css_rx_regress.py {lib:csl}", 1800, "the CSS receiver cases")
e("flip_rescue", "unit", "{py} regress/flip_rescue_regress.py {lib:csl}", 900, "the CSS flip rescue")
e("lineprobe", "unit", "{qtpy} regress/lineprobe_regress.py {lib:lp}", 900, "LINEPROBE comb and sweep against Python")
e("calib", "unit", "{qtpy} regress/calib_regress.py {out}", 900, "CALIBRATE probe and rows against calibrate.py")
e("cca", "unit", "{qtpy} regress/cca_regress.py {out}", 900, "signal carrier sense against cca.py")
e("css_sense", "unit", "{qtpy} regress/css_sense_regress.py {out}", 900, "CSS carrier sense against CssLink")
e("linkcal", "unit", "{qtpy} regress/linkcal_regress.py {out}", 600, "CALIBRATE LINK rows and frames")
e("volcal", "unit", "{qtpy} regress/volcal_regress.py {out}", 600, "CALIBRATE VOLUME against volcal.py")
e("fpucheck", "unit", "{py} regress/fpucheck_regress.py {out} {bin}", 600, "the start-up FPU check and its faults")
e("txgate", "unit", "{py} regress/txgate_regress.py {bin} {out}", 900, "the TX rules gate against txrules.py")
e("rfpage", "unit", "{py} regress/rfpage_regress.py {bin} {out}", 600, "the RF page and rules file check")
e("keys", "unit", "{py} -u regress/keys_regress.py {bin} {out} --no-air", 3600, "SET tells the truth, every read key acts")
e("status_ports", "unit", "{py} regress/status_ports_regress.py {bin} {out}", 300, "BOND, @k INFO and the M-ary CSS INFO lines")
e("console_tty", "unit", "{py} regress/console_tty_regress.py {bin} {out}", 300, "the serial console in both modes")
e("audio_out", "unit", "{py} regress/audio_out_regress.py {bin} {out}", 600, "output.sample_rate and tx_channels")

# -- single: one radio a station -----------------------------------------------------------------------------------
e("hs_link_live", "single", "{py} -u regress/hs_link_live.py {bin} {out} 240", 900,
  "two nodes on an acoustic model, one sound card each: handshake and data")
e("linkcal_live", "single", "{py} -u regress/linkcal_live.py {bin} {out}", 900, "CALIBRATE LINK between two live nodes")
e("keys_air", "single", "{py} -u regress/keys_regress.py {bin} {out} --only air", 1200, "the keys only a link shows")
for c in ("s-audio-half", "s-audio-fdd", "s-iq-1freq", "s-pluto-1freq", "s-pluto-split"):
    e(c, "single", "{grpy} -u regress/radio_setup_regress.py {bin} {out} --only " + c, 900, cell_text(c))

# -- dual: two radios and more a station ---------------------------------------------------------------------------
e("sim_info", "dual", "{py} -u {sim} --boards 1 --chains 2 --base-port 30991 --stat-s 0 & S=$!; sleep 2; "
  "{sdrtool} info pluto:ip:127.0.0.1:30991 > {out}/info.log; rc=$?; kill $S; cat {out}/info.log; "
  "grep -q 'RESULT PASS' {out}/info.log && exit $rc", 120, "the mock board, pluto_sim, answers sdrtool info as 2r2t")
for ch in (0, 1):
    e(f"sim_loop_ch{ch}", "dual",
      "{py} -u {sim} --boards 1 --chains 2 --base-port 30992 --iso-db 40 --stat-s 0 & S=$!; sleep 2; "
      "{sdrtool} loop pluto:ip:127.0.0.1:30992 f=433.92M tone=100k atten=50,40,30,20 gain=60 chain=" + str(ch) +
      " out={out} > {out}/loop.log; kill $S; cat {out}/loop.log; grep -q 'RESULT PASS' {out}/loop.log", 300,
      f"loop on chain {ch} of the mock: digital, the attenuation steps, TX LO off")
e("sim_desense", "dual", "{py} -u {sim} --boards 1 --chains 2 --base-port 30993 --iso-db 50 --stat-s 0 & S=$!; sleep 2; "
  "{sdrtool} desense pluto:ip:127.0.0.1:30993 f=433.92M txch=0 atten=40 gain=40 > {out}/desense.log; rc=$?; kill $S; "
  "cat {out}/desense.log; grep -q 'suggests' {out}/desense.log && grep -q 'RESULT PASS' {out}/desense.log", 300,
  "desense on the mock's two chains suggests independent, mute or turns per RX chain")
for c in ("d-audio-rxtx", "d-audio-rxtx-fdd", "d-audio-2ports", "d-audio-2ports-mute", "d-audio-2ports-turns",
          "d-pluto-2ch", "d-pluto-2r2t", "d-pluto-2r2t-turns", "d-pluto-mirror", "d-audio-pluto", "d-sdrd-2proc",
          "d-bridge-repeat", "d-4ports", "d-pluto-2x1", "d-pluto-2x2", "d-pluto-2x1-tx2dead",
          "d-pluto-2x2-0wl"):
    e(c, "dual", "{grpy} -u regress/radio_setup_regress.py {bin} {out} --only " + c, 1200, cell_text(c))

# -- air: the lab Pluto, watched -----------------------------------------------------------------------------------
AIR = "pluto:ip:192.168.1.182"
e("air_info", "air", "{sdrtool} info " + AIR + " | tee {out}/info.log | grep -q 'RESULT PASS'", 60,
  "the board answers, two chains")
e("air_loop_ch1", "air", "{sdrtool} loop " + AIR + " f=433.92M tone=100k atten=50,40,30,20 gain=60 chain=1 "
  "out={out} | tee {out}/loop.log | grep -q 'RESULT PASS'", 240,
  "RX2/TX2: digital, then over the air at 50 to 20 dB attenuation, then TX LO off")
e("air_desense", "air", "{sdrtool} desense " + AIR + " f=433.92M txch=0 atten=19 gain=40 | tee {out}/desense.log | grep -q 'RESULT PASS'",
  300, "TX1 at 19 dB, every RX chain's floor: the iso setting the board needs")
e("air_sdrd_pair", "air", "RADIO_AIR_DEV=" + AIR + " RADIO_ATTEN=19 {grpy} -u regress/radio_setup_regress.py {bin} {out} "
  "--group air", 900, "two modem processes on the board through sdrd, a message each way")

LISTS = ("unit", "single", "dual", "air")


def lib_path(out, name):
    return os.path.join(out, "lib", name + ".so")


def build_lib(out, name):
    flags, srcs = LIBS[name]
    os.makedirs(os.path.join(out, "lib"), exist_ok=True)
    cmd = "gcc " + " ".join(flags) + " -o " + shlex.quote(lib_path(out, name)) + " " + " ".join(srcs) + " -lm"
    print("lib", name, flush=True)
    return subprocess.call(cmd, shell=True, cwd=CDIR)


def expand(cmd, name, out, binary):
    od = os.path.join(out, name)
    os.makedirs(od, exist_ok=True)
    for k in LIBS:
        cmd = cmd.replace("{lib:%s}" % k, shlex.quote(lib_path(out, k)))
    return (cmd.replace("{bin}", shlex.quote(os.path.abspath(binary)) if binary else "")
               .replace("{out}", shlex.quote(od)).replace("{py}", shlex.quote(sys.executable))
               .replace("{qtpy}", shlex.quote(QTPY)).replace("{grpy}", shlex.quote(GRPY))
               .replace("{sdrtool}", shlex.quote(os.path.join(out, "sdrtool")))
               .replace("{sim}", shlex.quote(os.path.join(HERE, "pluto_sim.py"))))


def need_sdrtool(out):
    path = os.path.join(out, "sdrtool")
    if os.access(path, os.X_OK):
        return 0
    cmd = ("cc -std=c89 -pedantic -Wall -Wextra -Wdeclaration-after-statement -O2 sdrtool.c sdr.c sdr_pluto.c "
           "sdr_rtltcp.c fftc.c -lm -o " + shlex.quote(path))
    print("sdrtool", flush=True)
    return subprocess.call(cmd, shell=True, cwd=CDIR)


def run(name, out, binary):
    ent = next((x for x in E if x[0] == name), None)
    if not ent:
        print(f"no entry {name}; lists.py show names them")
        return 2
    _, lst, cmd, tmo, what = ent
    for k in LIBS:
        if "{lib:%s}" % k in cmd and not os.path.exists(lib_path(out, k)) and build_lib(out, k):
            print(f"FAIL {name}: library {k} did not build")
            return 1
    if "{sdrtool}" in cmd and need_sdrtool(out):
        print(f"FAIL {name}: sdrtool did not build")
        return 1
    line = expand(cmd, name, out, binary)
    log = os.path.join(out, name + ".log")
    t0 = time.monotonic()
    with open(log, "w") as f:
        f.write(f"# {name}: {what}\n# {line}\n")
        f.flush()
        p = subprocess.Popen(["bash", "-c", line], cwd=CDIR, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rc = p.wait(timeout=tmo)
        except subprocess.TimeoutExpired:
            rc = 124
        try:                                     # nodes a crashed or timed out script left behind hold the stage open
            os.killpg(p.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        if rc == 124:
            p.wait()
    tail = open(log).read().splitlines()[-15:]
    print("\n".join(tail))
    print(f"{'PASS' if rc == 0 else 'FAIL'} {name} rc {rc} {time.monotonic() - t0:.0f} s, log {log}", flush=True)
    return rc


def main(a):
    if not a or a[0] not in ("show", "libs", "run", "run-list"):
        print(__doc__)
        return 2
    if a[0] == "show":
        for name, lst, cmd, tmo, what in E:
            if len(a) < 2 or a[1] == lst:
                print(f"{lst:6s} {name:20s} {tmo:5d} s  {what}")
        return 0
    if a[0] == "libs":
        return max([build_lib(os.path.abspath(a[1]), k) for k in LIBS] or [0])
    binary = a[a.index("--bin") + 1] if "--bin" in a else None
    out = os.path.abspath(a[a.index("--out") + 1]) if "--out" in a else os.path.abspath("lists_out")
    os.makedirs(out, exist_ok=True)
    if a[0] == "run":
        return run(a[1], out, binary)
    if a[1] not in LISTS:
        print(f"lists are {', '.join(LISTS)}")
        return 2
    res = [(x[0], run(x[0], out, binary)) for x in E if x[1] == a[1]]
    print(f"\n{a[1]} list")
    for name, rc in res:
        print(f"  {'PASS' if rc == 0 else 'FAIL'} {name}")
    bad = [n for n, rc in res if rc]
    print(f"RESULT {'PASS' if not bad else 'FAIL'} {len(res) - len(bad)}/{len(res)}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
