"""Control-port settings keys: does SET tell the truth, and does a key that claims an effect have one?

    python3 regress/keys_regress.py <ne0k-nuklear binary> [work dir] [--no-air] [--only SECTION ...]   (from ne0k-c89nuklear_gui/)

1. keys_read.h is what gen_keys_read.sh makes from the sources now (build.sh checks the same).
2. Every table key: DESCRIBE says apply=none exactly for the keys nobody reads, and SET <a valid non-default value>
   replies "OK stored (not implemented in the c89 build)" exactly for those.
3. Behaviour probes, one headless node on loop: (its TX comes back as its RX), per key: set a value, then look for the
   effect -- INFO (ofdm.grid, css.geometry, counters), the node's own log (TX airtime / peak, handshake lines and
   their timing), or the transmitted audio itself (CAPTURE: level, CW pitch, waveform).  Sections: grid, css, rl, ham,
   hs, io, hub (the hub MAC alone: its cycle, a client's page timeout, the PORT's page address).
4. remote.*: the GUI under Xvfb (headless mode always listens on --control-port, so remote.enabled cannot matter there).
5. air (skip with --no-air, ~5 min): two headless nodes over hs_air2.py for the keys only a link shows (BAT margin,
   half-duplex window / guard / chunk, retries, sender, frame gap, burst hang, UDP data port, end-of-transmission ID,
   the carrier schedule: score steps sent and decoded on them, carriers per step, the note boost in the received audio).
Every read key must end up probed or be listed in NOT_PROBED with the reason.  PASS = all of it holds."""
import glob, os, re, shutil, socket, subprocess, sys, tempfile, threading, time

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "regress"))
from c89node import Node  # noqa: E402

args = [a for a in sys.argv[1:]]
AIR = "--no-air" not in args
ONLY = set(args[args.index("--only") + 1:]) if "--only" in args else None
args = [a for a in args if not a.startswith("--")] if ONLY is None else [a for a in args[:args.index("--only")] if not a.startswith("--")]
BIN = os.path.abspath(args[0])
D = os.path.abspath(args[1]) if len(args) > 1 else tempfile.mkdtemp(prefix="keys_regress_")
os.makedirs(D, exist_ok=True)
fails, probed = [], set()

# keys whose effect this test cannot show, and why (each must be a read key; anything read and neither probed nor here fails)
NOT_PROBED = {
    "ofdm.wait_msg_s": "only matters when a handshake message is lost after the probe exchange (needs a peer that dies mid-handshake)",
    "ofdm.isi_derate": "scales by the ISI the probe measures; the loop and hs_air2 channels have none to speak of, so the BAT is the same",
    "ofdm.table_adapt": "acts only when carriers drop out mid-link; hs_air2 has no notch: qt_interop_live.py jam=audio,notch=... checks it",
}
# the announce round, the mesh node's tuning and the CSS control plane of css_promote_ofdm
for _k in ("general.announce_round", "general.announce_bat_mode", "general.announce_cycle_s"):
    NOT_PROBED[_k] = ("mesh_regress.py announce2-c-c / announce3-c-c-c / announce-bcast3-c-c-c: the round, the pair turns, the "
                      "broadcast BAT round on confirmed tables, TEXT in the data turns across cycles of 180 s")
NOT_PROBED["general.announce_bat_turn_s"] = ("mesh_regress.py announce-* run at 60 s, every turn ending on its GO or pass; "
                                             "NOT COVERED YET: no test lets a turn time out")
NOT_PROBED["general.link_idle_s"] = ("mesh_regress.py idle-reap-c-c: with auto_link off the link closes after 30 s quiet; "
                                     "css_promote_ofdm reads it the same way, no test varies it there")
NOT_PROBED["general.tx_tail_s"] = ("mesh_regress.py bcast-tail-c-c: the quiet between two own frames grows with it on the "
                                   "broadcast plane; css_promote_ofdm's outbox runs it at the default")
for _k in ("general.req_retries", "general.data_retries", "general.mesh_ack_wait_s"):
    NOT_PROBED[_k] = "gaps_regress.py promote runs the CSS control plane at the defaults; no test varies it"
NOT_PROBED["general.hold_s"] = ("NOT COVERED YET: css_promote_ofdm holds off after a REQ between two other nodes; the promote "
                                "probes run two nodes only")
NOT_PROBED["general.cw_id_hold_s"] = ("NOT COVERED YET: carrier sense stays busy ham.cw_gap_s + it after a burst with a ham CW "
                                      "ID on; no test runs a mesh or promote link with a CW ID")
NOT_PROBED["ofdm.hear_own"] = ("NOT COVERED YET: the OFDM link decodes its own TX too, for a self-loop through a null sink; "
                               "the loop: device needs two ends to show it")
# the voice channel: voc_regress.py checks the codec, voice_live.py two nodes; the probes below the rest
for _k in ("voice.enabled", "voice.mode", "voice.codebook", "voice.mic_device", "voice.phones_device", "voice.playout_ms",
           "voice.mode_byte"):
    NOT_PROBED[_k] = ("voice_live.py: A's file: microphone through two nodes on hs_air2.py to B's file: headphones, matched "
                      "against voctool's decode; --bare with mode_byte off")
NOT_PROBED["voice.lost"] = ("voc_regress.py V4: repeat_fade and silence on a lost superframe; voice_live.py counts the ones "
                            "the channel played as lost")
NOT_PROBED["voice.ptt_key"] = "a key held in the window: the GUI only; VOICE TALK ON is the same switch, the voice probe uses it"
NOT_PROBED["voice.mic_gain_db"] = "NOT COVERED YET: scales the microphone before the encoder and the VOX level"
NOT_PROBED.update({"ports.p%d_%s" % (k, f): "NOT COVERED YET: port %d of ports.c, a second OFDM station on its own "
                   "devices; no port test runs yet" % k
                   for k in (1, 2, 3) for f in ("enabled", "rx", "tx", "topology", "link_type", "role", "node_id", "peer_id",
                                                "hub_id")})
NOT_PROBED.update({"ports.iso_%s" % p: "NOT COVERED YET: TX between ports, mute or turns; no port test runs yet"
                   for p in ("01", "02", "03", "12", "13", "23")})
_probed_slot = {"input.i2_" + f for f in ("on", "use", "type", "device", "level_db", "filter", "lo_hz", "hi_hz", "agc", "agc_db")} | \
               {"output.o2_" + f for f in ("on", "use", "type", "device", "level_db")}
NOT_PROBED.update({"%s.%s%d_%s" % (sec, pre, k, f): "NOT COVERED YET: Settings > I/O slot %d, devslot.c; only Input 2 and "
                   "Output 2 as the vocoder's files are probed" % k
                   for sec, pre, fs in (("input", "i", ("on", "use", "type", "device", "rate", "bits", "channel", "level_db",
                                                        "filter", "lo_hz", "hi_hz", "compressor", "agc", "agc_db", "ptt_key")),
                                        ("output", "o", ("on", "use", "type", "device", "rate", "bits", "channel", "level_db",
                                                         "filter", "lo_hz", "hi_hz", "compressor", "agc", "agc_db", "key_line",
                                                         "key_device")))
                   for k in (1, 2, 3, 4) for f in fs if "%s.%s%d_%s" % (sec, pre, k, f) not in _probed_slot})
_probed_r1 = {"on", "role", "type", "gr_signal", "gr_medium", "host", "port", "gr_nodes", "gr_base_port", "gr_node",
              "gr_format", "gr_noise_amp", "rx_mhz", "gain_db", "rtl_ppm", "rtl_index", "bw_khz"}
NOT_PROBED.update({"radio.r%d_%s" % (k, f): "NOT COVERED YET: Settings > I/O > Radios, devslot.c's sdr: and iq: addresses"
                   for k in (1, 2, 3, 4) for f in ("on", "role", "type", "direction", "device", "host", "port", "gr_signal",
                                                   "gr_medium", "gr_format", "gr_nodes", "gr_base_port", "gr_node",
                                                   "gr_noise_amp", "rx_mhz", "tx_mhz", "rx_chain", "tx_chain", "rate_ksps",
                                                   "bw_khz", "gain_db", "atten_db", "rtl_ppm", "rtl_index")
                   if not (k == 1 and f in _probed_r1)})
NOT_PROBED["ports.bridge"] = "NOT COVERED YET: repeat, mesh relay and hub backbone across ports; no port test runs yet"
NOT_PROBED["ports.backbone_port"] = "NOT COVERED YET: with ports.bridge hub_backbone"
NOT_PROBED["ofdm.frame_ms"] = ("chunks sized in time on stream, half, oneway and arq links: pluto-bridge-sim "
                               "speed_fill_frame_ms runs two nodes with it set and checks the chunk size and rate in the log")
NOT_PROBED["ofdm.frame_max_ms"] = ("with frame_ms: the ceiling a chunk grows to for frame_min_bytes, read at the link's "
                                   "sizing and logged there")
NOT_PROBED["ofdm.frame_min_bytes"] = ("with frame_ms: the payload floor of a chunk, read at the link's sizing and logged "
                                      "there")
NOT_PROBED["ofdm.half_reprobe"] = ("c89 only, both ends: PRQ1 and the probe in window-sized parts on a half link; "
                                   "it acts once a carrier is graded out, no probe here grades one")
# keys a link data plane reads, from the 1e / 1f ports
for _k in ("ofdm.duplex", "ofdm.ec_taps"):
    NOT_PROBED[_k] = "hs_link_regress.py full-fdd-* / full-ec-c-c set it and check the full-duplex data plane"
for _k in ("ofdm.ack_wait_s", "ofdm.stream_poll_s"):
    NOT_PROBED[_k] = "hs_link_regress.py arq / stream scenarios run with it set on both ends; no scenario varies it"
for _k in ("ofdm.duplex_split", "ofdm.duplex_guard_hz", "ofdm.dl_frac", "ofdm.ratio", "ofdm.ec_window", "ofdm.reprobe_s",
           "ofdm.reprobe_off_s", "ofdm.reprobe_bits", "ofdm.table_fall_s", "ofdm.table_rise_s"):
    NOT_PROBED[_k] = "NOT COVERED YET: main.c copies it into hsl_cfg, but no test changes it and looks for the effect"
# the captures and the PORT pty: gaps_regress.py diag / port probe them on c89 and Qt side by side
for _k in ("diag.debug_log", "diag.out_dir", "diag.wav_rx", "diag.wav_tx"):
    NOT_PROBED[_k] = "gaps_regress.py diag: the WAVs land in diag.out_dir, DIAG LIST / GET fetch them, RX and TX on one timeline"
for _k in ("serial.autostart", "serial.buffer", "serial.idle_s", "serial.link_path", "serial.mode"):
    NOT_PROBED[_k] = "gaps_regress.py port: PORT OPEN at serial.link_path, BUF n/serial.buffer, the rts trigger on <link>.ctl"
# carrier sense by signal detection (cca.c): its own regressions
NOT_PROBED["general.carrier_detect"] = ("gaps_regress.py cs: the link's carrier state reads as Qt's; hs_link_regress.py "
                                        "half-sig-c-c runs the handshake and data with bursts found by the detector")
NOT_PROBED["general.sense_ofdm_thr"] = ("cca_regress.py runs the detector at Qt's thresholds block for block; gaps_regress.py cs "
                                        "reads it back in the carrier state (the default only)")
NOT_PROBED["general.sense_chirp_thr"] = ("acts only on a CSS chirp in the detector spec: the c89 ofdm_only link has none and CSS "
                                         "signal sense is not ported; cca_regress.py checks the CAD at it")
# the OFDM broadcast carrier and the arq TX windows: two-node probes against the Qt app, and the virtual-time link
for _k in ("udp.role", "udp.chunk_bytes", "udp.sender_id", "udp.bat_file"):
    NOT_PROBED[_k] = ("gaps_regress.py udpbcast: ofdm_broadcast send / receive from a BAT PUT, 128 B chunks, datagrams whole "
                      "at udp.dest_port, both ways with Qt; hs_link_regress.py bcast-* the carrier and hsl_preset")
NOT_PROBED["ofdm.tx_window_chunks"] = ("gaps_regress.py arqwin: 600 B in reserved windows, both ways with Qt; "
                                       "hs_link_regress.py arqwin-c-c / arqwin-drop-c-c")
NOT_PROBED["udp.autostart"] = "gaps_regress.py udpauto: POWER ON on a CSS p2p link takes udp.listen_port; c89 only"
# the CSS broadcast port and css_promote_ofdm: two-node probes against the Qt app on the GNU Radio medium
for _k in ("cssbcast.autostart", "cssbcast.role", "cssbcast.link_path", "cssbcast.sender_id"):
    NOT_PROBED[_k] = "gaps_regress.py cssbcast: autostart opens the pty at link_path, send -> receive of sender_id, TIME lock"
for _k in ("cssbcast.text_bytes", "cssbcast.time_every", "cssbcast.gap_s", "cssbcast.tx_latency_s"):
    NOT_PROBED[_k] = "gaps_regress.py cssbcast runs at the defaults (DATA / TIME packets on the air); no test varies it"
NOT_PROBED["general.auto_link"] = "gaps_regress.py promote: on (the default), the initiator trains the link at POWER ON"
for _k in ("general.slot_s", "general.cw_slots", "general.cw_max_slots", "general.ack_stagger_s"):
    NOT_PROBED[_k] = "gaps_regress.py promote runs the CSS outbox at the defaults; no test varies it"
# blockout on the ofdm_only mesh node: three virtual-time nodes, and the REQ / END audio against Qt's codec
for _k in ("general.blockout_role", "general.blockout_peer", "general.blockout_at_s", "general.blockout_duration_s",
           "general.blockout_payload"):
    NOT_PROBED[_k] = ("mesh_regress.py blockout-*: announce and reply legs, a muted bystander, BLOCKOUT_REQ / END "
                      "decoded by Qt's try_decode_msg and Qt's REQ muting a c89 node")
for _k in ("output.sample_rate", "output.tx_channels"):
    NOT_PROBED[_k] = ("audio_out_regress.py: a file: sink at 44100 that a 44100 node decodes, a gr: device kept at "
                      "48000, tx_channels both / left / right / an I/Q sink in the WAV it writes")
NOT_PROBED["general.blockout_go_file"] = "mesh_regress.py blockout-gofile-c-c: the announce waits for the file, not the timer"
# the ofdm_only mesh node (mesh.c): two-node probes against the Qt app, and the virtual-time node
NOT_PROBED["general.beacon"] = ("gaps_regress.py mesh: on (the default), 'heard OFDM beacon from N' both ways with Qt; "
                                "mesh_regress.py beacon-*")
NOT_PROBED["general.first_beacon_s"] = ("mesh_regress.py beacon-c-qt runs it at 0 (the beacon at the id stagger), the rest at "
                                        "the default 20 s")
for _k in ("general.beacon_min_s", "general.beacon_max_s"):
    NOT_PROBED[_k] = "gaps_regress.py mesh runs at the defaults: one beacon per node inside the probe, no test varies it"
NOT_PROBED["remote.console_mode"] = "console_tty_regress.py: NE0K_SERIAL on a pty, both modes, echo, editing, the prompt, RX lines"
NOT_PROBED["serial.rx_host"] = "the mesh node listens for it before any beacon is heard; no test sets it"
# airtime windows, the passive OFDM detector and the broadcast plane: virtual-time nodes in mesh_regress.py / ofdmdet_regress.py
for _k in ("general.airtime_windows", "general.hs_window_s", "general.hs_slots", "general.hs_guard_s",
           "general.hs_init_offset_s"):
    NOT_PROBED[_k] = ("mesh_regress.py airtime-math against Qt's Airtime, airtime-c-c, airtime-gate-c-c, mesh3-air-c-c-c; "
                      "the windows run on the wall clock, which one node over the control port cannot show")
for _k in ("general.ofdm_detect", "general.ofdm_detect_period_s", "general.ofdm_detect_thr"):
    NOT_PROBED[_k] = ("ofdmdet_regress.py: twelve captures through C and Qt's detect_ofdm_activity; the re-arm needs a "
                      "given-up OFDM upgrade, which one node cannot show")
for _k in ("serial.ack", "serial.retries"):
    NOT_PROBED[_k] = ("gaps_regress.py serialack: CSS p2p, the buffer ACKed and TXDONE, the receiver off and TXFAIL after "
                      "RETRY 1 and RETRY 2, c89 and Qt both ways; the port's retries on a p2p ofdm_only link are not probed")
NOT_PROBED["ofdm.fallback_bits"] = ("hs_link_regress.py arq-auto-*: rate cap auto keeps the tables on a clear path, falls back "
                                    "to RobustLink on thin ones; the choice needs a trained link, which one node cannot show")
NOT_PROBED["ofdm.fade_misses"] = ("hs_link_regress.py arq-fade-*: a path that fades after link up moves both ends to "
                                   "RobustLink mid-link; the move needs a trained link, which one node cannot show")
NOT_PROBED["general.id_slot_s"] ="mesh_regress.py bcast15-c / bcast15-nohop-c run the broadcast plane at the default 0.1 s"
for _k in ("general.mesh_plane", "general.hop_limit", "general.mesh_retries"):
    NOT_PROBED[_k] = ("mesh_regress.py bcast-*: 2, 3 and 15 nodes that all hear each other and a 4-node line that needs "
                      "two relays; the plane only shows between nodes")
# the hub MAC (hub.c): what one node cannot show
NOT_PROBED["general.hub_turn_s"] = ("only a POLL to a trained client carries it: hub_regress.py relay3 runs the hub at 20 s and "
                                    "looks for 'tx POLL to=2 00c8'; hub_interop_live.py runs the default with Qt on the air")


def fail(msg):
    fails.append(msg)
    print("   FAIL", msg)


def check(ok, what, detail="", keys=()):
    probed.update(keys)
    print(f"   {'ok  ' if ok else 'FAIL'} {what}" + (f"  [{detail}]" if detail else ""))
    if not ok:
        fails.append(f"{what} {detail}")
    return ok


def want(section):
    return ONLY is None or section in ONLY


# -- 1. keys_read.h is current ---------------------------------------------------------------------------------------
gen = subprocess.run(["sh", os.path.join(HERE, "gen_keys_read.sh"), HERE], capture_output=True, text=True, check=True).stdout
have = open(os.path.join(HERE, "keys_read.h")).read()
if gen != have:
    fail("keys_read.h is stale: sh gen_keys_read.sh > keys_read.h")
READ = set(re.findall(r'^    "([a-z_]+\.[a-z_0-9]+)",$', gen, re.M))
print(f"1. keys_read.h: {len(READ)} keys read, {'current' if gen == have else 'STALE'}")
for k in NOT_PROBED:
    if k not in READ:
        fail(f"NOT_PROBED names {k}, which nothing reads")

port_n = [5700]


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def node(name, env=None):
    return Node(BIN, os.path.join(D, name), free_port(), env_extra=env)


# -- 2. honest SET / DESCRIBE replies, every key ---------------------------------------------------------------------
if want("honest"):
    n = node("honest")
    SKIP_SET = {"remote.enabled", "remote.bind", "remote.port", "remote.allow", "output.io_type", "output.location"}
    keys = [l.split("=", 1)[0] for l in n.ctl("LIST")[:-1]]
    n_ok = 0
    for k in keys:
        d = dict(l.split("=", 1) for l in n.ctl("DESCRIBE " + k) if "=" in l)
        if (d.get("apply") != "none") != (k in READ):
            fail(f"DESCRIBE {k}: apply={d.get('apply')} but the key is {'read' if k in READ else 'never read'}")
            continue
        if k in SKIP_SET:
            n_ok += 1
            continue
        old, typ, ch = d.get(k, ""), d.get("type"), [c for c in d.get("choices", "").split("|") if c]
        if ch:
            new = next((c for c in ch if c != old), old)
        elif typ == "bool":
            new = "False" if old.lower() in ("true", "1") else "True"
        elif typ in ("int", "float"):
            new = str(int(float(old or 0)) + 1) if typ == "int" else repr(float(old or 0) * 0.9 + 0.01)
        else:
            new = (old + "x") if old else "x"
        r = n.ctl(f"SET {k} {new}")
        stored = any(l.startswith("OK stored (not implemented") for l in r)
        if r[-1].startswith("ERR"):
            if k in READ and "rejected" in r[-1]:
                n_ok += 1
            else:
                fail(f"SET {k} {new}: {r[-1]}")
        elif stored == (k in READ):
            fail(f"SET {k} {new}: replied {r[-1]!r} but the key is {'read' if k in READ else 'never read'}")
        else:
            n_ok += 1
        n.ctl(f"SET {k} {old}")
    n.stop()
    print(f"2. SET / DESCRIBE: {n_ok} of {len(keys)} keys reply as the sources say ({len(keys) - len(READ)} stored only)")

# -- 2b. a combination the engine rejects is reported on every path that applies it ----------------------------------
if want("reject"):
    n = node("reject")
    lo = float(n.ctl("GET ofdm.freq_lo")[0].split("=", 1)[1])
    BAD = f"ofdm.freq_hi {lo + 10:g}"                   # under one carrier above freq_lo: rk_reopen fails

    def rej(r, what):
        # the reply names the key put back, and only that key: the others already match the running engine
        if not (r[-1].startswith("ERR rejected") and f"{BAD} put back to" in r[-1]) or \
                any(k in r[-1] for k in ("ofdm.freq_lo", "ofdm.n_fft", "ofdm.pilot_spacing", "ofdm.cp_ratio")):
            fail(f"reject: {what} replied {r[-1]!r}, not ERR rejected naming {BAD} alone")

    def hi():
        return n.ctl("GET ofdm.freq_hi")[0].split("=", 1)[1]

    good = hi()
    rej(n.ctl("SET " + BAD), "SET with the modem off")
    n.ok("AUDIO OPEN loop: loop:")
    n.ok("POWER ON")
    r = n.ctl("SET " + BAD)
    if r[-1] != "OK pending-restart":
        fail(f"reject: SET while on replied {r[-1]!r}, not OK pending-restart")
    rej(n.ctl("RESTART"), "RESTART")
    if hi() != good:
        fail(f"reject: ofdm.freq_hi reads {hi()} after the rejected RESTART, not {good}")
    n.ok("SET " + BAD)
    n.ok("POWER OFF")
    rej(n.ctl("POWER ON"), "POWER ON with a pending bad SET")
    if n.info().get("modem") != "on":
        fail(f"reject: modem={n.info().get('modem')} after the rejected POWER ON, not on: it runs on the old settings")
    if hi() != good:
        fail(f"reject: ofdm.freq_hi reads {hi()} after the rejected POWER ON, not {good}")
    n.ok("POWER OFF")
    r = n.ctl("POWER ON")
    if not r[-1].startswith("OK"):
        fail(f"reject: a clean POWER ON after the rejection replied {r[-1]!r}")
    n.ok("SET ofdm.max_bits_per_bin 10")                # 1024-QAM: the engine's ofdm_dx must take it
    r = n.ctl("RESTART")
    if r[-1] != "OK restarted" or n.ctl("GET ofdm.max_bits_per_bin")[0] != "ofdm.max_bits_per_bin=10":
        fail(f"reject: max_bits_per_bin 10 on RESTART replied {r[-1]!r}, reads {n.ctl('GET ofdm.max_bits_per_bin')[0]}")
    n.stop()
    print("2b. rejected OFDM combination: SET off, RESTART and POWER ON each reply ERR naming the key put back")

# -- 2c. the voice channel and the diagnostics on one node on loop: ---------------------------------------------------
VQ = os.environ.get("NE0K_VQ", os.path.join(os.path.dirname(BIN), "ne0k_vq_v1.bin"))
if want("voice") and os.path.exists(VQ):
    print("2c. the voice channel on one node")
    n = node("voice")
    vd = os.path.join(D, "voice"); os.makedirs(vd, exist_ok=True)
    mic = os.path.join(vd, "mic.wav")
    t = np.arange(4 * 8000) / 8000.0
    tone = (0.3 * np.sin(2 * np.pi * 140 * t) * (0.6 + 0.4 * np.sin(2 * np.pi * 2.0 * t))).astype(np.float64)
    import wave as _w
    with _w.open(mic, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(8000); w.writeframes(np.round(tone * 32767).astype("<i2").tobytes())

    def vstat():
        line = next((l for l in n.ctl("VOICE") if l.startswith("voice=")), "")
        return dict(kv.split("=", 1) for kv in line.split() if "=" in kv)

    def vrun(kv, secs=5.0):
        out = os.path.join(vd, "out_%d.wav" % len(os.listdir(vd)))
        sets(n, dict({"voice.enabled": "True", "voice.codebook": VQ, "voice.mic_device": "file:" + mic,
                      "voice.phones_device": "file:" + out}, **kv))
        time.sleep(secs)
        st = vstat()
        n.ok("SET voice.enabled False")
        time.sleep(1.0)
        with _w.open(out, "rb") as w:
            y = np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32768.0
        return st, float(np.sqrt(np.mean(y ** 2))) if len(y) else 0.0

    n.ok("SET general.modem ofdm_only")
    n.ok("AUDIO OPEN loop: loop:")
    n.ok("POWER ON")
    st1, r1 = vrun({"voice.talk": "open", "voice.sidetone": "True", "voice.phones_level": 0.8})
    st2, r2 = vrun({"voice.talk": "open", "voice.sidetone": "True", "voice.phones_level": 0.4})
    check(r1 > 0.01 and 0.4 < r2 / max(r1, 1e-9) < 0.6, "voice.sidetone on -> our coded voice in the headphones; "
          "voice.phones_level 0.4 against 0.8 -> half the level", f"rms {r1:.4f} / {r2:.4f}", ["voice.sidetone", "voice.phones_level"])
    st3, r3 = vrun({"voice.talk": "open", "voice.sidetone": "False", "voice.phones_level": 0.8})
    check(r3 < 0.002 and int(st3.get("sent", 0)) > 0, "voice.sidetone off -> nothing of ours in the headphones, the link still "
          "gets the superframes", f"rms {r3:.4f}, sent {st3.get('sent')}", ["voice.talk"])
    st4, _ = vrun({"voice.talk": "vox", "voice.vox_db": -60, "voice.vox_hang_s": 0.5})
    st5, _ = vrun({"voice.talk": "vox", "voice.vox_db": -3})
    check(int(st4.get("sent", 0)) > 0 and int(st5.get("sent", 0)) == 0, "voice.talk vox: over voice.vox_db -60 -> sent, under "
          "-3 dBFS -> nothing", f"sent {st4.get('sent')} / {st5.get('sent')}", ["voice.vox_db"])
    sets(n, {"voice.enabled": "True", "voice.codebook": VQ, "voice.mic_device": "file:" + mic, "voice.phones_device": "null:",
             "voice.talk": "ptt"})
    time.sleep(2.0)
    quiet0 = int(vstat().get("sent", 0))
    n.ok("VOICE TALK ON"); time.sleep(3.0); n.ok("VOICE TALK OFF"); time.sleep(1.0)
    talked = int(vstat().get("sent", 0))
    m = n.mark()
    sets(n, {"voice.talk": "vox", "voice.vox_db": -60, "voice.vox_hang_s": 3.0, "voice.mic_device": "file:" + mic})
    on_at = n.wait_log(r"voice: talking", 10, m)
    end_at = n.wait_log(r"voice: over", 20, m)
    n.ok("SET voice.enabled False")
    check(quiet0 == 0 and talked > 0, "voice.talk ptt: nothing until VOICE TALK ON, superframes while it is on",
          f"before {quiet0}, after {talked}")
    span = end_at[0] - on_at[0] if on_at and end_at else None
    check(span is not None and 6.0 <= span <= 8.5, "voice.vox_hang_s 3 -> the spurt of a 4 s tone ends 3 s after it",
          f"talking for {span if span is None else round(span, 1)} s", ["voice.vox_hang_s"])

    # VOCODER > Talk: the PTT key's delays, from VOICE TALK ON and OFF to the talk spurt's log lines
    sets(n, {"voice.enabled": "True", "voice.codebook": VQ, "voice.mic_device": "file:" + mic, "voice.phones_device": "null:",
             "voice.talk": "ptt", "voice.ptt_delay_on_ms": 1500, "voice.ptt_delay_off_ms": 1000})
    time.sleep(2.0)
    t_on = n.mark(); n.ok("VOICE TALK ON")
    a = n.wait_log(r"voice: talking", 6, t_on)
    time.sleep(2.5)
    t_off = n.mark(); n.ok("VOICE TALK OFF")
    b = n.wait_log(r"voice: over", 6, t_off)
    n.ok("SET voice.enabled False")
    d_on = a[0] - t_on if a else None
    d_off = b[0] - t_off if b else None
    check(d_on is not None and 1.3 <= d_on <= 2.2 and d_off is not None and 0.8 <= d_off <= 1.7,
          "voice.ptt_delay_on_ms 1500 -> talking 1.5 s after the key; voice.ptt_delay_off_ms 1000 -> over 1 s after it",
          f"on after {d_on if d_on is None else round(d_on, 2)} s, over after {d_off if d_off is None else round(d_off, 2)} s",
          ["voice.ptt_delay_on_ms", "voice.ptt_delay_off_ms"])

    # Settings > I/O: the microphone and headset as Input 2 and Output 2, the old voice.* devices pointed elsewhere
    def srun(i2, o2, secs=5.0):
        out = os.path.join(vd, "slot_%d.wav" % len(os.listdir(vd)))
        kv = {"voice.mic_device": "null:", "voice.phones_device": "null:", "voice.talk": "open", "voice.sidetone": "True",
              "input.i2_on": "True", "input.i2_use": "voice_mic", "input.i2_type": "file", "input.i2_device": mic,
              "input.i2_level_db": 0, "input.i2_filter": "off", "input.i2_agc": "False", "input.i2_compressor": "off",
              "output.o2_on": "True", "output.o2_use": "voice_phones", "output.o2_type": "file", "output.o2_device": out,
              "output.o2_level_db": 0, "output.o2_filter": "off", "output.o2_compressor": "off", "output.o2_agc": "False"}
        kv.update({"input.i2_" + k: v for k, v in i2.items()}); kv.update({"output.o2_" + k: v for k, v in o2.items()})
        sets(n, dict({"voice.enabled": "True", "voice.codebook": VQ}, **kv))
        time.sleep(secs)
        n.ok("SET voice.enabled False")
        time.sleep(1.0)
        if not os.path.exists(out):
            return 0.0
        with _w.open(out, "rb") as w:
            y = np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32768.0
        return float(np.sqrt(np.mean(y ** 2))) if len(y) else 0.0

    s0 = srun({}, {})
    s1 = srun({}, {"level_db": -6.02})
    check(s0 > 0.01 and 0.4 < s1 / max(s0, 1e-9) < 0.6, "input.i2 and output.o2 used for the vocoder -> the slots' files carry "
          "the speech, not voice.mic_device; output.o2_level_db -6 -> half the level",
          f"rms {s0:.4f} / {s1:.4f}", ["input.i2_on", "input.i2_use", "input.i2_type", "input.i2_device", "output.o2_on",
                                       "output.o2_use", "output.o2_type", "output.o2_device", "output.o2_level_db"])
    s2 = srun({"filter": "custom", "lo_hz": 1000, "hi_hz": 3000}, {})
    check(s2 < 0.3 * s0, "input.i2_filter custom 1000 to 3000 Hz -> the 140 Hz tone is gone before the encoder",
          f"rms {s2:.4f} against {s0:.4f}", ["input.i2_filter", "input.i2_lo_hz", "input.i2_hi_hz"])
    s3 = srun({"level_db": -20}, {})
    s4 = srun({"level_db": -20, "agc": "True", "agc_db": -12}, {})
    check(s4 > 2.0 * s3, "input.i2_agc on, target -12 dBFS -> a microphone 20 dB down comes back up",
          f"rms {s3:.4f} without, {s4:.4f} with", ["input.i2_level_db", "input.i2_agc", "input.i2_agc_db"])
    sets(n, {"input.i2_on": "False", "output.o2_on": "False"})
    n.stop()

if want("diag"):
    print("2d. the event log, the log detail and the serial lines on one node")
    n = node("diag")
    dd = os.path.join(D, "diagcap")
    sets(n, {"diag.out_dir": dd, "diag.event_db": "True", "general.modem": "ofdm_only"})
    n.ok("AUDIO OPEN loop: loop:")
    n.ok("POWER ON")
    n.ok("SEND event log probe")
    time.sleep(4.0)
    n.ok("SET diag.event_db False")
    time.sleep(0.5)
    import sqlite3 as _sq
    dbs = sorted(glob.glob(os.path.join(dd, "*", "events_*.sqlite")))
    rows = logs = 0
    if dbs:
        con = _sq.connect(dbs[-1])
        rows = con.execute("select count(*) from events where type='LinkEvent'").fetchone()[0]
        logs = con.execute("select count(*) from log where line like '%event log probe%' or line like 'TX%'").fetchone()[0]
        meta = dict(con.execute("select key, value from meta").fetchall())
        con.close()
    check(bool(dbs) and rows > 0 and logs > 0 and "wav_rx_start" in (meta if dbs else {}),
          "diag.event_db on -> events_*.sqlite in diag.out_dir with log and LinkEvent rows, as engine/eventdb.py's",
          f"{dbs[-1] if dbs else 'no file'}: {rows} events, {logs} log lines", ["diag.event_db"])
    for flag in ("False", "True"):
        n.ok(f"SET diag.log_serial {flag}")
        m = n.mark()
        r = n.ctl("PORT OPEN")
        hit = n.wait_log(r"^serial: ready", 3, m)
        n.ctl("PORT CLOSE")
        check((hit is not None) == (flag == "True"), f"diag.log_serial {flag} -> the serial bridge's lines "
              f"{'in' if flag == 'True' else 'not in'} the log", f"{r[-1]}; {hit[1] if hit else 'no serial: line'}", ["diag.log_serial"])
    n.ok("POWER OFF")
    sets(n, {"general.modem": "css", "diag.detail": "basic"})
    n.ok("POWER ON")
    m = n.mark()
    n.ok("SEND det")
    hit = n.wait_log(r"^RX ok \(CSS\)", 40, m)
    check(hit is not None and hit[1].startswith('RX ok (CSS): 3 B "det"'), "diag.detail basic -> one short line per CSS packet",
          hit[1] if hit else "no CSS RX line", ["diag.detail"])
    n.stop()

# -- 3. behaviour probes on one node ---------------------------------------------------------------------------------
print("3. behaviour probes (one node, loop:)")


def sets(n, kv):
    for k, v in kv.items():
        n.ok(f"SET {k} {v}")


def restart(n, kv=None, settle=1.0):
    sets(n, kv or {})
    m = n.mark()
    n.ok("RESTART")
    time.sleep(settle)
    return m


def tx_line(n, kind, text="hi"):
    """SEND on the current modem; ('TX CSS packet' | 'TX RobustLink') -> (airtime, peak) once it has played out."""
    m = n.mark()
    n.ok(f"SEND {text}")
    hit = n.wait_log(rf"TX {kind}: \d+ B, ([0-9.]+) s on air, peak ([0-9.]+) FS", 20, m)
    if not hit:
        return None, None
    mm = re.search(r"([0-9.]+) s on air, peak ([0-9.]+) FS", hit[1])
    air, pk = float(mm.group(1)), float(mm.group(2))
    time.sleep(air + 1.0)
    return air, pk


def ident(n):
    m = n.mark()
    r = n.ctl("IDENT")
    if r[-1].startswith("ERR"):
        return None
    hit = n.wait_log(r"ident \S+ sent \(.*?([0-9.]+) s on air\)", 5, m)
    if not hit:
        return None
    air = float(re.search(r"([0-9.]+) s on air\)", hit[1]).group(1))
    time.sleep(air + 1.5)
    return air


def burst(x, fs):
    """The loudest contiguous burst in a capture (50 ms RMS over a tenth of the peak RMS), trimmed."""
    w = fs // 20
    e = np.sqrt(np.convolve(x * x, np.ones(w) / w, "same"))
    on = np.flatnonzero(e > 0.1 * e.max())
    return x[on[0]:on[-1]] if len(on) else x


def xcorr_max(a, b):
    n = len(a) + len(b)
    nf = 1 << (n - 1).bit_length()
    c = np.fft.irfft(np.fft.rfft(a, nf) * np.conj(np.fft.rfft(b, nf)), nf)
    return float(np.abs(c).max() / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))


def peak_hz(x, fs):
    s = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    return float(np.fft.rfftfreq(len(x), 1 / fs)[int(np.argmax(s))])


# 3a. OFDM grid, CSS geometry, modem, role (INFO / hs: line right after RESTART)
if want("grid"):
    n = node("grid")
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem ofdm_only"); n.ok("POWER ON"); time.sleep(1)

    def grid_probe(kv, test, what, keys):
        m = restart(n, kv)
        i, logl = n.info(), [l for _, l in n.lines_since(m)]
        check(test(i, logl), what, f"ofdm.grid={i.get('ofdm.grid')!r} css.geometry={i.get('css.geometry')!r} "
              f"modulation={i.get('modulation')} hs={[l[:90] for l in logl if l.startswith('hs')][-1:]}", keys)

    base = n.info()
    data_car = lambda i: re.search(r"(\d+) data carriers", i.get("ofdm.grid", "")).group(1)
    grid_probe({"ofdm.n_fft": 512}, lambda i, l: "n_fft 512" in i["ofdm.grid"], "ofdm.n_fft 512 -> INFO ofdm.grid", ["ofdm.n_fft"])
    # ...and the handshake runs on it (Qt: the probe scores min(40, n_occupied) carriers; 512 has fewer than 40 at 200-2700 Hz)
    grid_probe({}, lambda i, l: any(x.startswith("hs: initiator, ") and "n_fft 512" in x for x in l),
               "ofdm.n_fft 512 -> the handshake starts on it", ["ofdm.n_fft"])
    grid_probe({"ofdm.n_fft": 1024, "ofdm.cp_ratio": 0.5}, lambda i, l: "cp 0.5" in i["ofdm.grid"], "ofdm.cp_ratio 0.5 -> ofdm.grid", ["ofdm.cp_ratio"])
    grid_probe({"ofdm.cp_ratio": 0.25, "ofdm.max_bits_per_bin": 4}, lambda i, l: "x 4 bit" in i["ofdm.grid"],
               "ofdm.max_bits_per_bin 4 -> ofdm.grid", ["ofdm.max_bits_per_bin"])
    grid_probe({"ofdm.max_bits_per_bin": 2, "ofdm.freq_hi": 2400}, lambda i, l: "-2400 Hz" in i["ofdm.grid"], "ofdm.freq_hi 2400 -> ofdm.grid", ["ofdm.freq_hi"])
    grid_probe({"ofdm.freq_hi": 2700, "ofdm.freq_lo": 400}, lambda i, l: "400-" in i["ofdm.grid"], "ofdm.freq_lo 400 -> ofdm.grid", ["ofdm.freq_lo"])
    grid_probe({"ofdm.freq_lo": 200, "ofdm.pilot_spacing": 4}, lambda i, l: data_car(i) != data_car(base),
               f"ofdm.pilot_spacing 4 -> fewer data carriers than at 8 ({data_car(base)})", ["ofdm.pilot_spacing"])
    grid_probe({"ofdm.pilot_spacing": 8, "ofdm.amplitude": 0.5}, lambda i, l: i.get("ofdm.amplitude") == "0.5", "ofdm.amplitude 0.5 -> INFO", ["ofdm.amplitude"])
    grid_probe({"ofdm.amplitude": 0.3, "css.symbol_dur": 0.1}, lambda i, l: "0.100 s symbols" in i["css.geometry"], "css.symbol_dur 0.1 -> css.geometry", ["css.symbol_dur"])
    grid_probe({"css.symbol_dur": 0.05, "css.f_min": 600}, lambda i, l: "600-" in i["css.geometry"], "css.f_min 600 -> css.geometry", ["css.f_min"])
    grid_probe({"css.f_min": 400, "css.f_max": 5000}, lambda i, l: "-5000 Hz" in i["css.geometry"], "css.f_max 5000 -> css.geometry", ["css.f_max"])
    grid_probe({"css.f_max": 6000, "css.chunk_size": 16}, lambda i, l: "chunk 16 B" in i["css.geometry"], "css.chunk_size 16 -> css.geometry", ["css.chunk_size"])
    grid_probe({"css.chunk_size": 8, "css.crc_bytes": 4}, lambda i, l: "CRC-32" in i["css.geometry"], "css.crc_bytes 4 -> css.geometry", ["css.crc_bytes"])
    grid_probe({"css.crc_bytes": 2, "general.role": "responder"}, lambda i, l: any(x.startswith("hs: responder") for x in l),
               "general.role responder -> hs: responder", ["general.role"])
    grid_probe({"general.role": "auto", "general.node_id": 2}, lambda i, l: any(x.startswith("hs: responder") for x in l),
               "general.role auto, nothing to send -> responder: point to point waits for a message", ["general.node_id"])
    grid_probe({"general.node_id": 1, "general.link_type": "bcast"},
               lambda i, l: any("link_type bcast has no data plane" in x for x in l), "general.link_type bcast -> 'no data plane' line", ["general.link_type"])
    grid_probe({"general.link_type": "half", "general.topology": "mesh"},
               lambda i, l: i.get("link") == "mesh node 1" and any(x.startswith("mesh node 1 started") for x in l),
               "general.topology mesh -> the mesh node (INFO link, start line)", ["general.topology"])
    grid_probe({"general.topology": "hub"},
               lambda i, l: i.get("link") == "mesh node 1" and any(x.startswith("hub: HUB id=1 hub=1 nodes=3 relay=False") for x in l),
               "general.topology hub -> the hub MAC as the hub (INFO link, start line)", ["general.topology"])
    grid_probe({"general.topology": "hub_relay", "general.hub_nodes": 4},
               lambda i, l: any(x.startswith("hub: HUB id=1 hub=1 nodes=4 relay=True") for x in l)
               and i.get("hub.role", "").endswith("nodes=4 relay=on"),
               "general.topology hub_relay + hub_nodes 4 -> relay on, 4 stations (start line, INFO hub.role)", ["general.hub_nodes"])
    m_ = n.mark()
    check(n.wait_log(r"hub: tx BEACON to=15 04\w\w03", 30, m_) is not None,
          "general.hub_nodes 4 + hub_relay -> the beacon says 4 nodes, JOIN_OPEN | RELAY (args 04..03)", "", ["general.hub_nodes"])
    grid_probe({"general.hub_id": 2},
               lambda i, l: any(x.startswith("hub: client id=1 hub=2 nodes=4") for x in l) and i.get("hub.registered") == "no",
               "general.hub_id 2 -> node 1 is a client of hub 2 (start line, INFO hub.registered)", ["general.hub_id"])
    grid_probe({"general.topology": "hub", "general.hub_id": 1, "general.hub_nodes": 3, "general.link_type": "full"},
               lambda i, l: any("needs general.modem ofdm_only, OFDM half duplex" in x for x in l),
               "general.topology hub + link_type full -> refused (half duplex only, as MeshNode)", ["general.topology"])
    sets(n, {"general.link_type": "half"})
    grid_probe({"general.topology": "p2p", "ofdm.snr_estimator": "percentile"}, lambda i, l: any("snr_estimator percentile" in x for x in l),
               "ofdm.snr_estimator percentile -> 'graded with mean' line", ["ofdm.snr_estimator"])
    grid_probe({"ofdm.snr_estimator": "mean", "general.power_save": "True", "general.carrier_db": -30},
               lambda i, l: any("power save on: decoding only above -30.0 dBFS" in x for x in l), "general.power_save + general.carrier_db -30 -> gated receiver",
               ["general.power_save"])
    grid_probe({"general.power_save": "False", "general.carrier_db": -55, "general.modem": "robustlink"}, lambda i, l: i.get("modulation") == "robustlink",
               "general.modem robustlink -> INFO modulation", ["general.modem"])
    n.stop()

# 3b. CSS: TX airtime / peak, the audio, own-frame decoding, the power-save gate
if want("css"):
    n = node("css")
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem css"); n.ok("POWER ON"); time.sleep(1)
    restart(n)
    a0, p0 = tx_line(n, "CSS packet")

    def first_packet(kv):
        """A fresh node's first CSS packet (its sequence number counts up for good, so only first packets repeat)."""
        f = node("cssw")
        f.ok("AUDIO OPEN loop: loop:"); f.ok("SET general.modem css"); sets(f, kv); f.ok("POWER ON"); time.sleep(1)
        air, _ = tx_line(f, "CSS packet")
        fs, cap = f.capture((air or 8) + 2)
        f.stop()
        shutil.rmtree(os.path.join(D, "cssw"), ignore_errors=True)
        return air, burst(cap, fs)

    _, b0 = first_packet({})
    _, b0r = first_packet({})
    rep = xcorr_max(b0, b0r)
    print(f"   (base: {a0} s on air, peak {p0}; two fresh nodes' first packets correlate {rep:.4f})")

    def css_tx(kv, what, keys, test):
        restart(n, kv)
        air, pk = tx_line(n, "CSS packet")
        fs, cap = n.capture((air or a0) + 2)
        c = xcorr_max(b0, burst(cap, fs)) if air else 0.0
        check(air is not None and test(air, pk, c), what, f"{air} s on air, peak {pk}, waveform corr {c:.4f} vs base", keys)
        restart(n, {k: v for k, v in BASE_CSS.items() if k in kv})

    BASE_CSS = {"css.amplitude": 0.8, "css.symbol_gap_frac": 0.05, "css.conv_code": "none", "css.rs_t": 0, "css.interleave_rows": 0,
                "css.short_frames": "True", "css.edge_taper_cycles": 3.0, "css.diff_encode": "True"}
    css_tx({"css.amplitude": 0.4}, "css.amplitude 0.4 -> TX peak 0.4", ["css.amplitude"], lambda a, p, c: abs(p - 0.4) < 0.02)
    css_tx({"css.symbol_gap_frac": 0.3}, "css.symbol_gap_frac 0.3 -> longer airtime", ["css.symbol_gap_frac"], lambda a, p, c: a > a0 * 1.15)
    css_tx({"css.conv_code": "k7r12"}, "css.conv_code k7r12 -> longer airtime (rate 1/2)", ["css.conv_code"], lambda a, p, c: a > a0 * 1.3)
    css_tx({"css.rs_t": 4}, "css.rs_t 4 -> longer airtime (parity)", ["css.rs_t"], lambda a, p, c: a > a0)
    if rep < 0.98:
        fail(f"CSS TX does not repeat (corr {rep:.3f}): the waveform probes below mean nothing")
    for kv, what, lim in (({"css.interleave_rows": 4}, "css.interleave_rows 4 -> different symbols on air", 0.05),
                          ({"css.edge_taper_cycles": 20}, "css.edge_taper_cycles 20 -> different chirp edges on air", 0.002),
                          ({"css.diff_encode": "False"}, "css.diff_encode False -> different symbols on air", 0.05)):
        air, b = first_packet(kv)
        c = xcorr_max(b0, b)
        check(air is not None and c < rep - lim, what, f"corr {c:.4f} vs {rep:.4f} for the same settings", list(kv))
    # short frames are for header-only packets (ACKs); the receiver runs a second decoder geometry for them
    for sf, geo in (("True", "on 2 geometries"), ("False", "on 1 geometr")):
        m = restart(n, {"css.short_frames": sf})
        hit = n.wait_log(r"^css rx: continuous", 3, m)
        check(hit is not None and geo in hit[1], f"css.short_frames {sf} -> receiver {geo.replace('geometr', 'geometry')}",
              hit[1][60:130] if hit else "no receiver line", ["css.short_frames"])
    restart(n, {"css.short_frames": "True"})
    # own frames: decoded and logged only with hear_own
    for ho, wanted in (("True", True), ("False", False)):
        restart(n, {"css.hear_own": ho})
        m = n.mark()
        tx_line(n, "CSS packet")
        got = n.wait_log(r"heard own CSS", 25, m) is not None
        check(got == wanted, f"css.hear_own {ho} -> own packet {'decoded' if wanted else 'not decoded'}", "", ["css.hear_own"])
    # power save: the gate's receiver-on / -off lines.  hang_s: how long the receiver stays on after our packet
    hold = {}
    for hang in (0.5, 4.0):
        restart(n, {"general.power_save": "True", "css.hear_own": "True", "css.hang_s": hang, "general.carrier_db": -55, "general.carrier_margin_db": 10})
        m = n.mark()
        air, _ = tx_line(n, "CSS packet")
        # the receiver stays on while it decodes our packet (~10 s), then for hang_s of quiet
        on, off = n.wait_log(r"power save: carrier, receiver on", 1, m), n.wait_log(r"power save: quiet, receiver off", 35, m)
        hold[hang] = (off[0] - on[0] - air) if on and off and air else None
    check(None not in hold.values() and hold[4.0] - hold[0.5] > 2.0, "css.hang_s 0.5 -> 4 -> the gate holds the receiver ~3.5 s longer",
          f"held {hold}", ["css.hang_s"])
    check(hold.get(0.5) is not None, "general.power_save True -> receiver gated on our packet", "", ["general.power_save"])
    n.stop()
    # threshold and margin: a -30 dBFS noise floor on the loop; where does the gate settle?
    n = node("cssnoise")
    n.ok("AUDIO OPEN loop: loop:-30"); n.ok("SET general.modem css"); n.ok("POWER ON"); time.sleep(1)

    def gate_end(kv):
        m = restart(n, dict({"general.power_save": "True", "css.hear_own": "True", "css.hang_s": 0.5}, **kv), settle=12)
        st = [l for _, l in n.lines_since(m) if "power save: " in l and "receiver o" in l]
        return "on" if st and st[-1].endswith("receiver on") else "off"

    g = {(c, mg): gate_end({"general.carrier_db": c, "general.carrier_margin_db": mg}) for c, mg in ((-60, 0), (-10, 0), (-100, 0), (-100, 25))}
    check(g[(-60, 0)] == "on" and g[(-10, 0)] == "off", "general.carrier_db -60 / -10 over -30 dBFS noise -> gate on / off", str(g), ["general.carrier_db"])
    check(g[(-100, 0)] == "on" and g[(-100, 25)] == "off", "general.carrier_margin_db 0 / 25 over the room floor -> gate on / off", str(g),
          ["general.carrier_margin_db"])
    n.stop()

# 3c. RobustLink: the receiver's build line, TX airtime / peak
if want("rl"):
    n = node("rl")
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem robustlink"); n.ok("POWER ON"); time.sleep(1)

    def rl_line(kv):
        m = restart(n, kv)
        hit = n.wait_log(r"^rl rx: ", 5, m)
        return hit[1] if hit else ""

    def bps(l):
        mm = re.search(r"([0-9.]+) b/s net", l)
        return float(mm.group(1)) if mm else None

    def ncar(l):
        mm = re.search(r"\((\d+) carriers\)", l)
        return int(mm.group(1)) if mm else None

    L0 = rl_line({})
    RL0 = {"rl.n_fft": 4096, "rl.cp_ratio": 0.375, "rl.freq_lo": 400, "rl.freq_hi": 9000, "rl.groups": 16, "rl.fec": "cc", "rl.ecc": 10,
           "rl.track": "clock", "rl.mrc": "noise", "rl.gate": 0.18}
    for k, v, pat, rate in (("rl.n_fft", 2048, "n_fft 2048", True), ("rl.cp_ratio", 0.25, "cp 0.25", True), ("rl.freq_lo", 1000, "1000-9000 Hz", "car"),
                            ("rl.freq_hi", 5000, "400-5000 Hz", "car"), ("rl.groups", 4, "G4 ", True), ("rl.fec", "rs", " rs ecc", True),
                            ("rl.ecc", 20, "ecc 20", True), ("rl.track", "dd", "track dd", False), ("rl.mrc", "white", "mrc white", False),
                            ("rl.gate", 0.3, "gate 0.30", False)):
        l = rl_line({k: v})
        if rate == "car":
            ok, how, det = pat in l and ncar(l) != ncar(L0), " (carrier count changes)", f"{ncar(L0)} -> {ncar(l)} carriers"
        elif rate:
            ok, how, det = pat in l and bps(l) != bps(L0), " (net rate changes)", f"{bps(L0)} -> {bps(l)} b/s"
        else:
            ok, how, det = pat in l, " (config echo: RX-side tracking only)", ""
        check(ok, f"{k} {v} -> receiver built with it" + how, det, [k])
        rl_line({k: RL0[k]})
    a0, p0 = tx_line(n, "RobustLink")
    restart(n, {"rl.n_lead": 2}); a1, _ = tx_line(n, "RobustLink")
    check(a0 and a1 and a1 < a0, "rl.n_lead 6 -> 2 -> shorter TX", f"{a0} -> {a1} s", ["rl.n_lead"])
    restart(n, {"ofdm.amplitude": 0.2}); _, p1 = tx_line(n, "RobustLink")
    check(p1 is not None and abs(p1 - 0.2) < 0.02, "ofdm.amplitude 0.2 -> TX peak 0.2", f"{p0} -> {p1}", ["ofdm.amplitude"])
    n.stop()

# 3d. station ID: when it is sent, its airtime, its level and pitch on air
if want("ham"):
    n = node("ham")
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem css"); n.ok("POWER ON"); time.sleep(1)
    sets(n, {"ham.callsign": "N0CALL", "ham.id_mode": "cw"})
    a_cw = ident(n)
    sets(n, {"ham.id_mode": "both"}); a_both = ident(n)
    sets(n, {"ham.id_mode": "cw", "ham.cw_wpm": 30}); a_fast = ident(n)
    check(None not in (a_cw, a_both, a_fast) and a_both > a_cw > a_fast, "ham.callsign / id_mode / cw_wpm -> IDENT airtime",
          f"cw {a_cw}, both {a_both}, cw 30 wpm {a_fast}", ["ham.callsign", "ham.id_mode", "ham.cw_wpm"])
    sets(n, {"ham.cw_wpm": 15, "ham.id_mode": "ascii"}); a300 = ident(n)
    sets(n, {"ham.ascii_baud": 110}); a110 = ident(n)
    check(None not in (a300, a110) and a110 > a300 * 2, "ham.ascii_baud 300 -> 110 -> ASCII ID ~2.7x longer", f"{a300} -> {a110} s", ["ham.ascii_baud"])
    sets(n, {"ham.ascii_baud": 300, "ham.id_mode": "both"}); g0 = ident(n)
    sets(n, {"ham.ascii_gap_s": 3.25}); g1 = ident(n)
    check(None not in (g0, g1) and abs((g1 - g0) - 2.0) < 0.2, "ham.ascii_gap_s 1.25 -> 3.25 -> the ID 2 s longer", f"{g0} -> {g1} s", ["ham.ascii_gap_s"])
    sets(n, {"ham.ascii_gap_s": 1.25, "ham.id_mode": "cw", "ham.id_amplitude": 0.6, "ham.cw_tone_hz": 1200})
    air = ident(n)
    fs, cap = n.capture((air or 8) + 2)
    b = burst(cap, fs)
    check(air is not None and abs(float(np.abs(b).max()) - 0.6) < 0.05, "ham.id_amplitude 0.6 -> ID peak 0.6 on air", f"{np.abs(b).max():.3f}", ["ham.id_amplitude"])
    check(air is not None and abs(peak_hz(b, fs) - 1200) < 20, "ham.cw_tone_hz 1200 -> CW at 1200 Hz on air", f"{peak_hz(b, fs):.0f} Hz", ["ham.cw_tone_hz"])
    sets(n, {"ham.id_amplitude": 0.3, "ham.cw_tone_hz": 800})

    HAM0 = {"ham.callsign": "N0CALL", "ham.id_mode": "cw", "ham.enabled": "True", "ham.ident_mode": "ascii", "ham.id_interval_s": 600}

    def send_ids(kv, two=False, wait=0.0):
        """A fresh node (no ID sent yet: the 10-minute timer has not started), CSS SEND with ham settings kv: the ident lines
        it produced (two=True: a second SEND `wait` s after the first one played out)."""
        f = node("hamsend")
        f.ok("AUDIO OPEN loop: loop:"); f.ok("SET general.modem css"); sets(f, dict(HAM0, **kv)); f.ok("POWER ON"); time.sleep(1)
        m = f.mark()
        tx_line(f, "CSS packet")
        if two:
            time.sleep(wait)
            tx_line(f, "CSS packet")
        time.sleep(0.5)
        out = [l for _, l in f.lines_since(m) if re.search(r"ident \S+ sent", l)]
        f.stop()
        shutil.rmtree(os.path.join(D, "hamsend"), ignore_errors=True)
        return out

    on = send_ids({})
    off = send_ids({"ham.enabled": "False"})
    num = send_ids({"ham.enabled": "True", "ham.ident_mode": "numeric"})
    check(len(on) == 1 and "with frame" in on[0] and not off, "ham.enabled True / False -> the first frame carries the ID / does not",
          f"{len(on)} / {len(off)}", ["ham.enabled"])
    check(not num, "ham.ident_mode numeric -> no callsign ID on the frame", f"{len(num)}", ["ham.ident_mode"])
    long_ = send_ids({}, two=True)
    short = send_ids({"ham.id_interval_s": 10}, two=True, wait=4.0)
    check(len(long_) == 1 and len(short) == 2, "ham.id_interval_s 600 -> 10 -> the second frame carries the ID again",
          f"{len(long_)} / {len(short)} IDs", ["ham.id_interval_s"])
    airs = {}
    for gap in (1.5, 4.0):
        ids = send_ids({"ham.cw_gap_s": gap})
        mm = re.search(r"([0-9.]+) s on air", ids[0]) if ids else None
        airs[gap] = float(mm.group(1)) if mm else None
    check(None not in airs.values() and abs(airs[4.0] - airs[1.5] - 2.5) < 0.2, "ham.cw_gap_s 1.5 -> 4 -> frame + ID 2.5 s longer", str(airs), ["ham.cw_gap_s"])
    n.stop()

# 3e. the OFDM handshake on its own: probe airtime and timing, retries, timeout, carrier sense, receive polling
if want("hs"):
    n = node("hs")
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem ofdm_only"); n.ok("SET general.role initiator"); n.ok("POWER ON"); time.sleep(1)

    def first_probe(kv, wait=25):
        m = restart(n, kv, settle=0)
        t_start = n.wait_log(r"^hs: initiator", 5, m)
        hit = n.wait_log(r"hs tx probe \(([0-9.]+) s\)", wait, m)
        hs = t_start[1] if t_start else ""
        if not (t_start and hit):
            return None, None, hs
        air = float(re.search(r"\(([0-9.]+) s\)", hit[1]).group(1))
        time.sleep(max(0.0, hit[0] + air + 0.5 - n.now()))       # let it play out: the next RESTART would wait for our own TX
        return air, hit[0] - t_start[0], hs

    p0, d0, hs0 = first_probe({"general.keyup_tone": "True"})
    print(f"   (base: probe {p0} s on air incl. key-up, {d0:.1f} s after the start)" if p0 else "   (base probe not seen)")
    p, _, _ = first_probe({"general.keyup_tone": "False"})
    check(p0 and p and abs(p0 - p - 2.0) < 0.15, "general.keyup_tone False -> probe 2 s shorter (no key-up lead)", f"{p0} -> {p} s", ["general.keyup_tone"])
    p, _, _ = first_probe({"general.keyup_tone": "True", "general.keyup_lead_s": 1.0})
    check(p0 and p and abs(p0 - p - 1.0) < 0.15, "general.keyup_lead_s 1 -> probe 1 s shorter", f"{p0} -> {p} s", ["general.keyup_lead_s"])
    p, _, hs = first_probe({"general.keyup_tone": "True", "general.keyup_lead_s": 2.0, "ofdm.probe_duration_s": 8})
    check(p0 and p and p > p0 + 2.5 and "8.0 s probe" in hs, "ofdm.probe_duration_s 8 -> longer probe", f"{p0} -> {p} s", ["ofdm.probe_duration_s"])
    # measurement symbols are carved out of the same probe length: the probe audio changes, not its length
    def probe_audio(kv):
        p, _, _ = first_probe(kv)
        fs, cap = n.capture((p or 7) + 2)
        return burst(cap, fs)

    sets(n, {"ofdm.probe_duration_s": 5})
    pa, pb, pc = probe_audio({}), probe_audio({}), probe_audio({"ofdm.probe_meas_syms": 96})
    r_same, r_meas = xcorr_max(pa, pb), xcorr_max(pa, pc)
    check(r_same > 0.95 and r_meas < r_same - 0.03, "ofdm.probe_meas_syms 32 -> 96 -> a different probe on air (same length)",
          f"corr {r_meas:.3f} vs {r_same:.3f} for the same settings", ["ofdm.probe_meas_syms"])
    sets(n, {"ofdm.probe_meas_syms": 32})
    # timeout: a lone initiator gives up after hs_timeout_s
    m = restart(n, {"ofdm.hs_timeout_s": 20}, settle=0)
    t0 = n.now()
    hit = n.wait_log(r"hs: (fail|handshake failed)", 40, m)
    check(hit is not None and 15 < hit[0] - t0 < 32, "ofdm.hs_timeout_s 20 -> a lone initiator fails after ~20 s",
          f"{(hit[0] - t0) if hit else None}", ["ofdm.hs_timeout_s"])
    # retries and the wait between probes: wait 20 s (Qt's floor), 1 retry -> probe, probe ~27 s later, fail
    m = restart(n, {"ofdm.hs_timeout_s": 300, "ofdm.wait_probe_s": 20, "ofdm.hs_retries": 1}, settle=0)
    hit = n.wait_log(r"hs: fail", 90, m)
    probes = [t for t, l in n.lines_since(m) if "hs tx probe" in l]
    gap = probes[1] - probes[0] if len(probes) > 1 else None
    check(hit is not None and len(probes) == 2, "ofdm.hs_retries 1 -> two probes, then the handshake fails", f"{len(probes)} probes", ["ofdm.hs_retries"])
    check(gap is not None and abs(gap - (p0 + 20)) < 4, "ofdm.wait_probe_s 20 -> the next probe ~20 s after the last one ends",
          f"{gap} s between probe starts (probe {p0} s)", ["ofdm.wait_probe_s"])
    sets(n, {"ofdm.wait_probe_s": 40, "ofdm.hs_retries": 2})
    n.ok("AUDIO CLOSE")
    # carrier sense: -20 dBFS noise on the loop holds the first probe back (up to 15 s) unless ignored or under the threshold
    n.ok("AUDIO OPEN loop: loop:-20"); n.ok("POWER ON")
    time.sleep(2)
    # steady noise is the room once carrier sense follows the room floor (general.carrier_margin_db, 2026-11-23): the
    # busy channel of these probes is the old fixed threshold, margin 0.  They are level sense: with
    # general.carrier_sense symbol, the default, noise is never one of our symbols and nothing here would hold
    sets(n, {"general.carrier_sense": "level"})
    _, droom, _ = first_probe({})
    _, dbusy, _ = first_probe({"general.carrier_margin_db": 0})
    _, dign, _ = first_probe({"general.ignore_busy": "True"})
    _, dthr, _ = first_probe({"general.ignore_busy": "False", "general.carrier_db": -10})
    restart(n, {"general.carrier_db": -55, "general.carrier_margin_db": 10}, settle=0)
    _, dsym, _ = first_probe({"general.carrier_sense": "symbol", "general.carrier_margin_db": 0})
    restart(n, {"general.carrier_margin_db": 10}, settle=0)
    check(None not in (dbusy, dsym) and dbusy > 10 and dsym < 5,
          "general.carrier_sense symbol -> the -20 dBFS noise is not one of our symbols: the probe goes at once, margin 0 too (level: held)",
          f"level {dbusy} s, symbol {dsym} s", ["general.carrier_sense"])
    check(None not in (dbusy, droom) and dbusy > 10 and droom < 5,
          "general.carrier_margin_db 10 -> steady -20 dBFS noise is the room, the probe goes at once (0: held as busy)",
          f"margin 0 {dbusy} s, margin 10 {droom} s", ["general.carrier_margin_db"])
    check(None not in (dbusy, dign) and dbusy > 10 and dign < 5, "general.ignore_busy True -> probe at once over a busy channel",
          f"busy {dbusy}, ignored {dign} s", ["general.ignore_busy"])
    check(None not in (dbusy, dthr) and dthr < 5, "general.carrier_db -10 -> the -20 dBFS noise no longer counts as busy",
          f"busy {dbusy}, -10 dB threshold {dthr} s", ["general.carrier_db"])
    # receive polling: decode attempts over 15 s of noise (a quiet line gives the receiver nothing to try)
    dec = {}
    for ps in (0.5, 5.0):
        restart(n, {"general.carrier_db": -55, "general.ignore_busy": "True", "ofdm.poll_s": ps}, settle=25)   # probe at once, then listen
        mm = re.search(r"decodes=(\d+)", n.info().get("ofdm.link.tx", ""))
        dec[ps] = int(mm.group(1)) if mm else None
    check(None not in dec.values() and dec[5.0] <= 6 and dec[0.5] >= 2 * dec[5.0] + 2, "ofdm.poll_s 0.5 -> 5 -> fewer receive attempts in 25 s", str(dec), ["ofdm.poll_s"])
    n.stop()

# 3f. I/O type: the device address the settings build (gr: / rtlsdr:), what reaches the GNU Radio medium and rtl_fm
if want("io"):
    fake = os.path.join(D, "fakebin")
    os.makedirs(fake, exist_ok=True)
    argf = os.path.join(D, "rtl_fm.args")
    with open(os.path.join(fake, "rtl_fm"), "w") as f:
        f.write(f'#!/bin/sh\necho "$@" > {argf}\nwhile :; do head -c 9600 /dev/zero; sleep 0.1; done\n')
    os.chmod(os.path.join(fake, "rtl_fm"), 0o755)
    n = node("io", env={"PATH": fake + os.pathsep + os.environ["PATH"]})

    def getv(k):
        return next((l.split("=", 1)[1] for l in n.ctl(f"GET {k}") if l.startswith(k + "=")), "")

    # Radio 1, GNU Radio connecting to a node: AUDIO OPEN with no address goes to its host and port
    sets(n, {"radio.r1_on": "True", "radio.r1_role": "modem", "radio.r1_type": "gnuradio", "radio.r1_gr_signal": "audio",
             "radio.r1_gr_medium": "connect", "radio.r1_host": "127.0.0.9", "radio.r1_port": 6123})
    r = n.ctl("AUDIO OPEN")
    check("127.0.0.9:6123" in r[-1], "radio.r1_type gnuradio + gr_medium connect + host / port -> connects to host:port", r[-1][:90],
          ["radio.r1_on", "radio.r1_role", "radio.r1_type", "radio.r1_gr_signal", "radio.r1_gr_medium", "radio.r1_host", "radio.r1_port"])
    sets(n, {"radio.r1_gr_medium": "start", "radio.r1_gr_nodes": 3, "radio.r1_gr_base_port": 7300, "radio.r1_gr_node": 2,
             "radio.r1_gr_format": "sc16", "radio.r1_gr_noise_amp": 0.05})
    r = n.ctl("AUDIO OPEN")
    ok = r[-1].startswith("OK") and "gr:127.0.0.1:7302/sc16" in r[-1]
    if r[-1].startswith("ERR") and ("GNU Radio" in r[-1] or "gr_rf_medium" in r[-1]):
        print(f"   skip GNU Radio local medium: {r[-1][:100]}")
        NOT_PROBED.update({k: "no GNU Radio on this host" for k in ("radio.r1_gr_nodes", "radio.r1_gr_base_port", "radio.r1_gr_node",
                                                                   "radio.r1_gr_format", "radio.r1_gr_noise_amp")})
    else:
        check(ok, "radio.r1_gr_medium start + gr_base_port 7300 + gr_node 2 + gr_format sc16 -> gr:127.0.0.1:7302/sc16", r[-1][:90],
              ["radio.r1_gr_base_port", "radio.r1_gr_node", "radio.r1_gr_format"])
        ps = subprocess.run(["ps", "-eo", "args"], capture_output=True, text=True).stdout
        med = next((l for l in ps.splitlines() if "gr_rf_medium" in l and "--base-port 7300" in l), "")
        check("--nodes 3" in med and "--noise-amp 0.05" in med and "--format sc16" in med,
              "radio.r1_gr_nodes 3 + gr_noise_amp 0.05 -> the medium runs 3 nodes with that noise", med[-120:],
              ["radio.r1_gr_nodes", "radio.r1_gr_noise_amp"])
        n.ctl("AUDIO CLOSE")
        for l in ps.splitlines():
            if "gr_rf_medium" in l and "--base-port 7300" in l:
                subprocess.run(["pkill", "-f", "gr_rf_medium.*--base-port 7300"])
    # Radio 1, an RTL-SDR: receive only, rtl_fm's arguments from its fields; transmit stays on the dock
    sets(n, {"radio.r1_type": "rtlsdr", "radio.r1_rx_mhz": 99.5, "radio.r1_gain_db": 20, "radio.r1_rtl_ppm": 5, "radio.r1_rtl_index": 1})
    r = n.ctl("AUDIO OPEN")
    time.sleep(1.0)
    a = open(argf).read().split() if os.path.exists(argf) else []
    kv = dict(zip(a[::2], a[1::2]))
    check(r[-1].startswith("OK") and kv.get("-f") == "99500000" and kv.get("-g") == "20" and kv.get("-p") == "5" and kv.get("-d") == "1",
          "radio.r1_type rtlsdr + rx_mhz / gain_db / rtl_ppm / rtl_index -> rtl_fm -f 99500000 -g 20 -p 5 -d 1", " ".join(a)[:100],
          ["radio.r1_rx_mhz", "radio.r1_gain_db", "radio.r1_rtl_ppm", "radio.r1_rtl_index"])
    n.ctl("AUDIO CLOSE")
    # Channel bandwidth: the complex modem's I/Q rate, @RATE = kHz / 0.84
    sets(n, {"radio.r1_type": "gnuradio", "radio.r1_gr_signal": "iq", "radio.r1_gr_medium": "connect", "radio.r1_gr_format": "cf32",
             "radio.r1_bw_khz": 150})
    r = n.ctl("AUDIO OPEN")
    check("iq:127.0.0.9:6123@178571" in r[-1], "radio.r1_bw_khz 150 -> iq:...@178571, the I/Q rate the carriers fill 0.84 of",
          r[-1][:90], ["radio.r1_bw_khz"])
    n.ctl("AUDIO CLOSE")
    # an old dock of gnuradio or libsdr: moved onto the first radio that is off, the dock back to sound cards
    sets(n, {"radio.r1_on": "False", "radio.r1_bw_khz": 0, "output.location": "remote", "output.host": "127.0.0.8",
             "output.port": 6124, "output.gr_format": "sc16"})
    sets(n, {"output.io_type": "gnuradio"})
    got = {k: getv(k) for k in ("output.io_type", "radio.r1_on", "radio.r1_type", "radio.r1_gr_medium", "radio.r1_host",
                                "radio.r1_port", "radio.r1_gr_format")}
    check(got == {"output.io_type": "audio", "radio.r1_on": "True", "radio.r1_type": "gnuradio", "radio.r1_gr_medium": "connect",
                  "radio.r1_host": "127.0.0.8", "radio.r1_port": "6124", "radio.r1_gr_format": "sc16"},
          "output.io_type gnuradio, the old dock -> Radio 1 with its location / host / port / gr_format; the dock back to audio",
          str(got)[:140], ["output.io_type", "output.location", "output.host", "output.port", "output.gr_format"])
    sets(n, {"radio.r1_on": "False", "output.sdr_freq_mhz": 88.1, "output.sdr_gain_db": 30, "output.sdr_ppm": 2, "output.sdr_device": 0})
    sets(n, {"output.io_type": "libsdr"})
    got = {k: getv(k) for k in ("output.io_type", "radio.r1_on", "radio.r1_type", "radio.r1_rx_mhz", "radio.r1_gain_db", "radio.r1_rtl_ppm")}
    check(got.get("output.io_type") == "audio" and got.get("radio.r1_type") == "rtlsdr" and float(got.get("radio.r1_rx_mhz") or 0) == 88.1
          and float(got.get("radio.r1_gain_db") or 0) == 30 and got.get("radio.r1_rtl_ppm") == "2",
          "output.io_type libsdr, the old dock -> Radio 1 an RTL-SDR with sdr_freq_mhz / sdr_gain_db / sdr_ppm", str(got)[:140],
          ["output.sdr_freq_mhz", "output.sdr_gain_db", "output.sdr_ppm", "output.sdr_device"])
    NOT_PROBED.update({k: "the old dock's local medium: moved onto a radio's gr_nodes / gr_base_port / gr_node / gr_noise_amp, "
                       "probed there" for k in ("output.gr_nodes", "output.gr_base_port", "output.gr_node", "output.gr_noise_amp")})
    sets(n, {"radio.r1_on": "False"})
    # UDP data port, listen side: a datagram to listen_host:listen_port goes on the air
    n.ok("AUDIO OPEN loop: loop:"); n.ok("SET general.modem css"); n.ok("POWER ON")
    sets(n, {"udp.listen_host": "127.0.0.2", "udp.listen_port": 7411})
    n.ok("UDP OPEN")
    time.sleep(0.5)
    m = n.mark()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(b"via udp", ("127.0.0.2", 7411))
    hit = n.wait_log(r"TX CSS packet: 7 B", 10, m)
    check(hit is not None, "udp.listen_host 127.0.0.2 + listen_port 7411 -> a datagram there is transmitted", "", ["udp.listen_host", "udp.listen_port"])
    n.stop()

# 3x. the hub MAC alone on loop: (its own bursts are muted, so it never hears a client): the cycle, a page's timeout, the
#     PORT's '@<id>:' page address
if want("hub"):
    n = node("hub")
    n.ok("AUDIO OPEN loop: loop:")
    sets(n, {"general.modem": "ofdm_only", "general.topology": "hub", "general.hub_id": 1, "general.hub_nodes": 2,
             "ofdm.freq_lo": 200, "ofdm.freq_hi": 2700, "general.hub_cycle_s": 30})
    m = n.mark()
    n.ok("POWER ON")
    b1 = n.wait_log(r"hub: tx BEACON", 20, m)
    b2 = n.wait_log(r"hub: tx BEACON to=15 0202", 60, m)
    gap = b2[0] - b1[0] if b1 and b2 else None
    check(gap is not None and 29.0 < gap < 36.0, "general.hub_cycle_s 30 -> an idle hub beacons every 30 s (2 nodes: the join "
          "window alone is ~13 s)", f"{gap and round(gap, 1)} s between beacons", ["general.hub_cycle_s"])
    # a client with no hub on the air: its page waits for a poll that never comes, then times out
    m = restart(n, {"general.hub_id": 2, "general.hub_page_timeout_s": 30})
    t0 = time.time()
    n.ok("TEXT never polled")
    hit = n.wait_log(r"hub: page id=\d+ to=2 timed out after 30s", 45, m)
    check(hit is not None and 25.0 < time.time() - t0 < 40.0, "general.hub_page_timeout_s 30 -> an unpolled client page fails after 30 s",
          f"{hit[1][:60] if hit else 'no timeout line'} after {time.time() - t0:.0f} s", ["general.hub_page_timeout_s"])
    # the PORT: '@3:' names the destination under page_addr ascii (hub_relay lets a client address a station); off: the hub
    link = os.path.join(tempfile.mkdtemp(prefix="kp", dir="/tmp"), "m")
    for pa, want_to in (("ascii", "3"), ("off", "2")):
        m = restart(n, {"general.topology": "hub_relay", "serial.page_addr": pa, "serial.link_path": link, "serial.mode": "rts",
                        "serial.autostart": "False"})
        r = n.ctl("PORT OPEN")
        mm = re.search(r"OK (\S+) ctl=(\S+)", r[-1])
        if not mm:
            fail(f"PORT OPEN: {r[-1]}")
            break
        sk = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM); sk.connect(mm.group(2))
        fd = os.open(mm.group(1), os.O_RDWR | os.O_NOCTTY)
        os.write(fd, b"@3:hello")
        time.sleep(0.5)
        sk.sendall(b"RTS 1\n")
        hit = n.wait_log(r"hub: page queued id=\d+ to=(\d+) (\d+)B", 10, m)
        got = re.search(r"to=(\d+) (\d+)B", hit[1]).groups() if hit else None
        check(got == (want_to, "5" if pa == "ascii" else "8"),
              f"serial.page_addr {pa} -> '@3:hello' on the PORT is a page to {want_to}" + (" without the prefix" if pa == "ascii" else ""),
              hit[1][:70] if hit else "no page queued", ["serial.page_addr"])
        sk.close(); os.close(fd)
        n.ctl("PORT CLOSE")
    n.stop()

# -- 4. remote control: the GUI (no --control-port) under Xvfb, settings from its cfg file ----------------------------
if want("remote"):
    print("4. remote.* (GUI under Xvfb)")
    if not (shutil.which("Xvfb") and shutil.which("xdotool")):
        NOT_PROBED.update({k: "no Xvfb on this host" for k in ("remote.enabled", "remote.bind", "remote.port", "remote.allow")})
        print("   skip: no Xvfb / xdotool")
    else:
        xv = subprocess.Popen(["Xvfb", ":77", "-screen", "0", "1280x800x24"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)

        seen = set()

        def gui(name, cfg):
            d = os.path.join(D, name)
            os.makedirs(os.path.join(d, "home"), exist_ok=True)
            open(os.path.join(d, "ne0k-nuklear.cfg"), "w").write("".join(f"{k}={v}\n" for k, v in cfg.items()))
            p = subprocess.Popen([BIN], cwd=d, env=dict(os.environ, DISPLAY=":77", HOME=os.path.join(d, "home"), NE0K_CONTROL=""),
                                 stdout=open(os.path.join(d, "gui.log"), "w"), stderr=subprocess.STDOUT)
            # the GUI reads ne0k-nuklear.cfg only on Open Settings (Ctrl+O), as a user would load it
            xenv = dict(os.environ, DISPLAY=":77")
            def wins():
                return set(subprocess.run(["xdotool", "search", "--name", ""], capture_output=True, text=True, env=xenv).stdout.split())
            w, t = [], time.time()
            while not w and time.time() - t < 10:                    # no _NET_WM_PID: the window that appeared since the start
                time.sleep(0.3)
                w = sorted(wins() - seen)
            seen.update(w)
            for wid in w[-1:]:
                time.sleep(1.0)
                subprocess.run(["xdotool", "windowfocus", "--sync", wid], env=xenv, timeout=10)
                subprocess.run(["xdotool", "key", "--window", wid, "ctrl+o"], env=xenv, timeout=10)
            return p

        def greets(host, port):
            try:
                s = socket.create_connection((host, port), timeout=3)
                s.settimeout(3)
                g = s.recv(200)
                s.close()
                return g.startswith(b"OK ne0k-control")
            except OSError:
                return False

        g1 = gui("gui1", {"remote.enabled": "True", "remote.bind": "127.0.0.3", "remote.port": 7521})
        g2 = gui("gui2", {"remote.enabled": "False", "remote.bind": "127.0.0.1", "remote.port": 7522})
        g3 = gui("gui3", {"remote.enabled": "True", "remote.bind": "127.0.0.1", "remote.port": 7523, "remote.allow": "10.0.0.0/8"})
        g4 = gui("gui4", {"remote.enabled": "True", "remote.bind": "127.0.0.1", "remote.port": 7524, "remote.allow": "127.0.0.0/8"})
        time.sleep(3.0)
        r1, r1b, r2, r3 = greets("127.0.0.3", 7521), greets("127.0.0.1", 7521), greets("127.0.0.1", 7522), greets("127.0.0.1", 7523)
        r4 = greets("127.0.0.1", 7524)
        check(r1 and not r2, "remote.enabled True / False -> the GUI listens / does not", f"{r1} / {r2}", ["remote.enabled"])
        check(r1 and not r1b, "remote.bind 127.0.0.3 + remote.port 7521 -> answers there, not on 127.0.0.1", f"{r1} / {r1b}", ["remote.bind", "remote.port"])
        check(not r3 and r4, "remote.allow 10.0.0.0/8 / 127.0.0.0/8 -> a 127.0.0.1 client is turned away / let in", f"{r3} / {r4}", ["remote.allow"])
        for p in (g1, g2, g3, g4):
            p.terminate()
        xv.terminate()

# -- 5. two nodes on the air -----------------------------------------------------------------------------------------
if AIR and want("air"):
    print("5. two nodes over hs_air2.py (link keys)")
    AD = os.path.join(D, "air")
    os.makedirs(AD, exist_ok=True)
    for f in ("txA", "rxA", "txB", "rxB"):
        if not os.path.exists(os.path.join(AD, f)):
            os.mkfifo(os.path.join(AD, f))
    airpy = os.path.join(HERE, "regress", "hs_air2.py")
    if not os.path.exists(os.path.join(AD, "air.py")):
        os.symlink(airpy, os.path.join(AD, "air.py"))

    def bat_bits(hexs):
        return sum(int(c, 16) for c in hexs) if hexs else None

    def link(tag, common, a_kv=None, b_kv=None, tmo=200):
        air = subprocess.Popen([sys.executable, airpy, AD], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        nodes = {}
        for nm, nid, peer, kv in (("A", 1, 2, a_kv or {}), ("B", 2, 1, b_kv or {})):
            nd = Node(BIN, AD, free_port())
            nd.name = nm
            sets(nd, dict({"general.modem": "ofdm_only", "general.node_id": nid,
                           "general.role": "initiator" if nm == "A" else "responder"}, **common, **kv))
            nd.ok(f'AUDIO OPEN "cmd:cat rx{nm}" "cmd:python3 air.py --copy tx{nm}"')
            nodes[nm] = nd
        for nd in nodes.values():
            nd.ok("POWER ON")
        t0 = time.time()
        while time.time() - t0 < tmo:
            st = {nm: nd.info() for nm, nd in nodes.items()}
            if all(s.get("ofdm.link") in ("up", "failed") for s in st.values()):
                break
            time.sleep(2)
        print(f"   ({tag}: link {st['A'].get('ofdm.link')}/{st['B'].get('ofdm.link')} after {time.time() - t0:.0f} s)")
        return air, nodes, st

    def unlink(air, nodes):
        for nd in nodes.values():
            nd.stop()
        air.terminate()
        time.sleep(1)

    # R0: half duplex, 1 retry, ham ID ascii with a 10 s interval and a 2 s end-of-transmission delay
    HAM = {"ham.enabled": "True", "ham.callsign": "N0CALL", "ham.id_mode": "ascii", "ham.id_interval_s": 10, "ham.id_end_delay_s": 2}
    air, nodes, st = link("R0 half", dict({"general.link_type": "half", "ofdm.retries": 1}, **HAM))
    A, Bn = nodes["A"], nodes["B"]
    bits0 = bat_bits(st["A"].get("ofdm.link.my_tx_bat"))
    up_ok = st["A"].get("ofdm.link") == st["B"].get("ofdm.link") == "up"
    if up_ok:
        m_up = A.mark()
        A.ok("SEND r0 over half")
        t = time.time()
        while time.time() - t < 60 and Bn.info().get("last_rx") != "r0 over half":
            time.sleep(1)
        time.sleep(6)
        eot = [(t_, l) for nd in (A, Bn) for t_, l in nd.lines_since(0) if "end of transmission" in l]
        check(bool(eot), "ham.id_end_delay_s 2 (interval 10 s) -> a due ID a half-duplex window could not carry goes out on its own",
              f"{len(eot)} end-of-transmission IDs", ["ham.id_end_delay_s"])
        Bn.ok("POWER OFF")                   # B stops answering; its audio keeps running (stopping it would stall the shared air)
        m = A.mark()
        A.ok("SEND r0b lost")
        hit = A.wait_log(r"no ACK after \d+ retries", 120, m)
        sends = [l for _, l in A.lines_since(m) if re.match(r"tx DATA", l)]
        check(hit is not None and "after 1 retries" in hit[1] and len(sends) == 2, "ofdm.retries 1 -> a lost frame is sent twice, then fails",
              f"{len(sends)} sends, {hit[1] if hit else 'no failure'}", ["ofdm.retries"])
    else:
        fail("R0 link did not come up: no half-duplex probes")
    unlink(air, nodes)

    # R1: half duplex with a window that holds no frame
    air, nodes, st = link("R1 half", {"general.link_type": "half", "ofdm.window_s": 2, "ofdm.guard_s": 1, "ofdm.chunk_bytes": 40})
    room = [l for nd in nodes.values() for _, l in nd.lines_since(0) if "leaves no room" in l]
    check(any("window_s=2 guard_s=1 keyup_lead_s=0 leaves no room for one 40-byte frame" in l for l in room),
          "ofdm.window_s 2 + guard_s 1 + chunk_bytes 40 -> the half-duplex window is refused", (room or ["no such line"])[0][:100],
          ["ofdm.window_s", "ofdm.guard_s", "ofdm.chunk_bytes"])
    unlink(air, nodes)

    # R2: oneway, the responder sends; A hears with a 3 s burst hang and hands frames to a UDP destination;
    #     B takes its data from a UDP listen port and leaves 4 s between frames
    rxs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rxs.bind(("127.0.0.3", 7433)); rxs.settimeout(1.0)
    got = []

    def _pump():
        while True:
            try:
                d, _ = rxs.recvfrom(2048)
                got.append((time.monotonic(), d))
            except socket.timeout:
                continue
            except OSError:
                return
    threading.Thread(target=_pump, daemon=True).start()
    air, nodes, st = link("R2 oneway", {"general.link_type": "oneway", "general.sender": "responder", "ofdm.snr_margin_db": 15},
                          a_kv={"ofdm.hang_s": 3, "udp.dest_host": "127.0.0.3", "udp.dest_port": 7433},
                          b_kv={"ofdm.gap_s": 4, "udp.listen_host": "127.0.0.2", "udp.listen_port": 7434})
    A, Bn = nodes["A"], nodes["B"]
    bits2 = bat_bits(st["A"].get("ofdm.link.my_tx_bat"))
    check(None not in (bits0, bits2) and bits2 < bits0, "ofdm.snr_margin_db 9 -> 15 -> fewer bits in the negotiated table",
          f"{bits0} -> {bits2} bits", ["ofdm.snr_margin_db"])
    if st["A"].get("ofdm.link") == st["B"].get("ofdm.link") == "up":
        A.ok("UDP OPEN"); Bn.ok("UDP OPEN")
        mb = Bn.mark()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.sendto(b"first frame from B", ("127.0.0.2", 7434))
        Bn.wait_log(r"OFDM send done", 30, mb)        # the data port refuses a datagram while the last send is on the air
        s.sendto(b"second frame from B", ("127.0.0.2", 7434))
        t = time.time()
        while time.time() - t < 90 and len(got) < 2:
            time.sleep(1)
        txs = [(t_, l) for t_, l in Bn.lines_since(mb) if l.startswith("tx DATA")]
        check(len(txs) >= 1, "general.sender responder (oneway) -> the responder sends", f"{len(txs)} frames from B", ["general.sender"])
        check([d for _, d in got] == [b"first frame from B", b"second frame from B"],
              "udp.listen_* (B) -> on the air -> udp.dest_host 127.0.0.3 + dest_port 7433 (A)", f"{[d for _, d in got]}",
              ["udp.dest_host", "udp.dest_port"])
        if len(txs) >= 2:
            air0 = float(re.search(r"\(([0-9.]+)s\)", txs[0][1]).group(1))
            gap = txs[1][0] - txs[0][0] - air0
            check(gap > 3.8, "ofdm.gap_s 4 -> 4 s of silence between the sender's frames", f"{gap:.1f} s", ["ofdm.gap_s"])
            rx = [t_ for t_, l in A.lines_since(0) if l.startswith("RX ok")]
            # A's hang: from the end of B's first frame to A's decode (both node clocks are monotonic since their own start)
            if rx:
                endB = Bn.t0 + txs[0][0] + air0
                lag = (A.t0 + rx[0]) - endB
                check(lag > 2.8, "ofdm.hang_s 3 (receiver) -> it waits 3 s of quiet before decoding the burst", f"{lag:.1f} s", ["ofdm.hang_s"])
            else:
                fail("R2: A logged no RX ok")
        else:
            fail("R2: B sent fewer than two frames: no gap / hang probe")
    else:
        fail("R2 link did not come up")
    unlink(air, nodes)
    rxs.close()

    # R3: arq, both ends send, both hold one carrier score: frames play its steps at 3 carriers' bits per note and are
    #     decoded on them; A's notes go out at 0 dB over the pilots, B's at the default 12 dB, judged on each node's own
    #     TX capture (diag.wav_tx: over the air the room's colour and the leakage of the boosted carriers blur it)
    import json as _json
    score = os.path.join(AD, "score.json")
    with open(score, "w") as f_:
        _json.dump({"version": 1, "name": "keys", "steps": [{"notes": [n_]} for n_ in (60, 64, 67, 72, 76, 79)]}, f_)
    air, nodes, st = link("R3 schedule", {"general.link_type": "arq", "general.sender": "both", "general.keyup_tone": "False",
                                          "ofdm.schedule_tx": score, "ofdm.schedule_rx": score, "ofdm.schedule_step_carriers": 3},
                          a_kv={"ofdm.schedule_boost_db": 0, "diag.wav_tx": "True", "diag.out_dir": os.path.join(AD, "diagA")},
                          b_kv={"diag.wav_tx": "True", "diag.out_dir": os.path.join(AD, "diagB")})
    A, Bn = nodes["A"], nodes["B"]

    def spectra(x, fs):
        # per-bin power of every burst in a capture (50 ms RMS over a tenth of the peak, 0.3 s gaps split)
        w = fs // 20
        e = np.sqrt(np.convolve(x * x, np.ones(w) / w, "same"))
        on = e > 0.1 * e.max()
        out, i = [], 0
        while i < len(on):
            if not on[i]:
                i += 1
                continue
            j = i
            while j < len(on) and (on[j] or (j + int(0.3 * fs) < len(on) and on[j:j + int(0.3 * fs)].any())):
                j += 1
            seg, k = x[i:j], (j - i) // 1024
            if k >= 2:
                out.append((j - i, np.mean(np.abs(np.fft.rfft(seg[:k * 1024].reshape(k, 1024) * np.hanning(1024), axis=1)) ** 2, axis=0)))
            i = j
        return out                                   # (length, spectrum) in time order

    def note_over_pilot(x, fs):
        # the scheduled frame (our last burst over 1 s): its 3 strongest data carriers over its pilots
        # (occupied index % 8 == 0), dB
        sp = [p for n, p in spectra(x, fs) if n > fs]
        if not sp:
            return None
        r = sp[-1]
        lo, hi = int(np.ceil(400 / (fs / 1024))), int(np.floor(4000 / (fs / 1024)))   # the air links run the default band
        occ = np.arange(lo, hi + 1)
        pil, dat = occ[(occ - lo) % 8 == 0], occ[(occ - lo) % 8 != 0]
        return float(10 * np.log10(np.sort(r[dat])[-3:].mean() / r[pil].mean()))

    if st["A"].get("ofdm.link") == st["B"].get("ofdm.link") == "up":
        ratios = {}
        for tx, rx, txt in ((A, Bn, "r3 from a on the score"), (Bn, A, "r3 from b on the score")):
            m = tx.mark()
            tx.ok(f"SEND {txt}")
            t = time.time()
            while time.time() - t < 90 and rx.info().get("last_rx") != txt:
                time.sleep(1)
            line = next((l for _, l in tx.lines_since(m) if "schedule steps" in l), "")
            cars = [int(c) for c in re.findall(r"\] ([0-9/]+) carriers", line)[0].split("/")] if re.search(r"\] ([0-9/]+) carriers", line) else []
            sched = rx.info().get("ofdm.link.schedule", "")
            nf = int(re.search(r"frames on a score step (\d+)", sched).group(1)) if "frames on a score step" in sched else 0
            check(rx.info().get("last_rx") == txt and nf >= 1, f"ofdm.schedule_tx / schedule_rx -> {tx.name}'s frame plays score steps, "
                  f"{rx.name} decodes it on them", f"{line[:110]!r}; {rx.name} {sched}", ["ofdm.schedule_tx", "ofdm.schedule_rx"])
            check(bool(cars) and max(cars) <= 3, "ofdm.schedule_step_carriers 3 -> each chunk on at most 3 carriers (2-bit table: "
                  "3 carriers' bits; the default 4)", f"{cars}", ["ofdm.schedule_step_carriers"])
        r3_up = True
    else:
        fail("R3 link did not come up: no schedule probes")
        r3_up = False
    for nd in nodes.values():                        # AUDIO CLOSE closes the TX captures (a stopped node leaves them unflushed)
        nd.ctl("AUDIO CLOSE")
    unlink(air, nodes)
    if r3_up:
        ratios = {}
        for nm in ("A", "B"):                       # tx_<session>.wav: s16 mono after the 44-byte header
            wavs = sorted(glob.glob(os.path.join(AD, f"diag{nm}", "**", "tx_*.wav"), recursive=True), key=os.path.getmtime)
            x = np.frombuffer(open(wavs[-1], "rb").read()[44:], dtype="<i2").astype(np.float64) / 32768.0 if wavs else np.zeros(0)
            ratios[nm] = note_over_pilot(x, 48000) if len(x) > 48000 else None
        d = None if None in ratios.values() else ratios["B"] - ratios["A"]
        check(d is not None and d > 5.0, "ofdm.schedule_boost_db 0 (A) vs 12 (B) -> the note carriers stand that much over the pilots",
              f"notes over pilots in each TX capture: A {ratios.get('A')} dB, B {ratios.get('B')} dB", ["ofdm.schedule_boost_db"])
elif not AIR:
    for k in ("ham.id_end_delay_s", "ofdm.retries", "ofdm.snr_margin_db", "ofdm.window_s", "ofdm.guard_s", "ofdm.chunk_bytes", "general.sender",
              "udp.dest_host", "udp.dest_port", "ofdm.gap_s", "ofdm.hang_s", "ofdm.schedule_tx", "ofdm.schedule_rx",
              "ofdm.schedule_step_carriers", "ofdm.schedule_boost_db"):
        NOT_PROBED.setdefault(k, "air section skipped (--no-air)")

# -- coverage --------------------------------------------------------------------------------------------------------
if ONLY is None:
    gap = sorted(READ - probed - set(NOT_PROBED))
    print(f"coverage: {len(probed & READ)} of {len(READ)} read keys probed; not probed, with reason: {len(set(NOT_PROBED) & READ)}")
    for k in sorted(set(NOT_PROBED) & READ - probed):
        print(f"   {k}: {NOT_PROBED[k]}")
    if gap:
        fail(f"read keys with no probe and no reason: {' '.join(gap)}")
print("PASS" if not fails else f"FAIL ({len(fails)})")
sys.exit(1 if fails else 0)
