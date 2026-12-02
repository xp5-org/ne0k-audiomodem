#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# build.sh -- C89 Nuklear demo for Linux and macOS: compile, selftest, package.  POSIX sh, C compiler only.
#
#   build.sh <ne0k-audiomodem checkout> <work dir> <out dir>
#
# No Python, no make, no zip(1): the zip is written by mkzip.c, built here with the same
# strict flags as the demo.  Output: <out>/ne0k-modem-c89-linux-<arch>.zip, or on macOS
# <out>/ne0k-modem-c89-macos-universal.zip holding NE0K-Modem.app (arm64 + x86_64, macOS 11+,
# Cocoa + system frameworks only: double-click, nothing to install).  CODESIGN_ID signs the app
# with a Developer ID; the default is an ad-hoc signature.
set -e
SRC="$1"; WORK="$2"; OUT="$3"
[ -d "$SRC/ne0k-c89nuklear_gui" ] || { echo "no ne0k-c89nuklear_gui in $SRC"; exit 1; }
HERE="$SRC/ne0k-c89nuklear_gui"
T="$SRC/audiotestserver/tests"
O="$T/OFDM/c"
ARCH=$(uname -m)
CC="${CC:-cc}"
STRICT="-std=c89 -pedantic -Wall -Wextra -Wdeclaration-after-statement -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544"
INC="-I$O -I$T/c -I$T/CSS/c -I$HERE"
# the RF / TX Rules files: beside the binary in a release, else this source tree's txrules/, see rfpage.h
RFDIR="$SRC/txrules"; RFDEF="-DRFP_SRC_DIR=\"$RFDIR\""
# About > DSP C libraries: the git revision of the DSP sources, + when they have changes not committed
DSPREV=$(git -C "$T" log -1 --format=%h -- OFDM/c CSS/c c 2>/dev/null || true); [ -n "$DSPREV" ] || DSPREV=unknown   # set -e: a git that refuses the tree must not end the build
[ "$DSPREV" = unknown ] || git -C "$T" diff --quiet -- OFDM/c CSS/c c 2>/dev/null || DSPREV="$DSPREV+"
RFDEF="$RFDEF -DNE0K_DSP_REV=\"$DSPREV\""

# platform: window layer, dead-code stripping, dependency lister, zip name, where the binary goes
APPDIR=; COMPAT=
case "$(uname -s)" in
Darwin)
    PLAT=macos; ARCH=universal; LDD="otool -L"
    MACFLAGS="-arch arm64 -arch x86_64 -mmacosx-version-min=11.0"
    PLATSRC="$HERE/plat_mac.c"
    PLATLIB="-framework AppKit -framework QuartzCore -framework CoreGraphics -framework AudioToolbox -framework CoreAudio -framework CoreFoundation -lobjc"
    AIOSRC="$HERE/aio.c $HERE/aio_mac.c $HERE/aio_p1.c $HERE/aio_p2.c $HERE/aio_p3.c"
    GC="-Wl,-dead_strip"
    APPDIR=NE0K-Modem.app; BINREL="$APPDIR/Contents/MacOS/ne0k-nuklear" ;;
*)
    PLAT=linux; LDD=ldd; MACFLAGS=
    PLATSRC="$HERE/plat_x11.c"; PLATLIB="-lX11 -lpthread -ldl"      # Pulse / ALSA are dlopen()ed at run time
    AIOSRC="$HERE/aio.c $HERE/aio_p1.c $HERE/aio_p2.c $HERE/aio_p3.c"
    # old fmod symbol: runs on glibc 2.35 (Ubuntu 22.04 m6600) when built on glibc >= 2.38
    # (COMPAT also goes on the css_pll C99 line: css_util.h's fmod lands in css_pllaux.o)
    [ "$(uname -m)" = x86_64 ] && COMPAT="-include $HERE/glibc_compat.h" && INC="$INC $COMPAT"
    GC="-ffunction-sections -fdata-sections -Wl,--gc-sections"
    BINREL=ne0k-nuklear ;;
esac

DEMOS="$SRC/demos"
S="$WORK/stage/ne0k-nuklear"; BIN="$S/$BINREL"
rm -rf "$WORK"; mkdir -p "$S/src" "$S/demos/udp_chat" "$(dirname "$BIN")" "$OUT"

# Core sources this build links: the OFDM link engine, RS, the CSS chirp.
CORES="$O/ofdm_cfg.c $O/ofdm_dem.c $O/ofdm_fft.c $O/ofdm_mod.c $O/ofdm_sym.c $O/ofdm_sync.c \
$O/ofdm_frame.c $O/ofdm_dx.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_hs.c $O/ofdm_probe.c $O/ofdm_rxs.c $O/ofdm_rxf.c $O/ofdm_fdd.c \
$O/ofdm_cx.c $O/ofdm_cxmod.c $O/ofdm_cxsync.c $O/ofdm_cxdem.c $O/ofdm_cxprobe.c $O/ofdm_cxacq.c $O/ofdm_cxfec.c $T/c/rs255.c $T/CSS/c/css_enc.c"
# css_pll (the C CSS receiver, port of css_decoder.decode()) is C99: built apart, linked in for CSSBENCH
C="$T/CSS/c"
PLL="$C/css_pll.c $C/css_corr.c $C/css_pllaux.c $C/css_retro.c $C/css_pfft.c $C/css_trk.c $C/css_dec.c $C/css_mf.c $C/css_fft.c"
APP="$HERE/dsp.c $HERE/selftest.c $HERE/bench.c $HERE/bench_css.c $HERE/dspbench.c $HERE/main.c $HERE/css_live.c $HERE/css_mfrx.c $HERE/css_mary.c $HERE/drift.c $HERE/ranging.c $HERE/rl_live.c $HERE/ofdm_live.c $HERE/hs_wire.c $HERE/hs_probe.c $HERE/hs_msg.c $HERE/hs_dec.c $HERE/hs_link.c $HERE/batstore.c $HERE/diagcap.c $HERE/calib.c $HERE/linkcal.c $HERE/nprng.c $HERE/fftc.c $HERE/fpucheck.c $HERE/cca.c $HERE/cssbcast.c $HERE/promote.c $HERE/ofdmdet.c $HERE/mesh.c $HERE/hub.c $HERE/mel.c $HERE/iq_link.c $HERE/ql_frame.c $HERE/dx_filt.c $HERE/dx_ec.c $HERE/ident.c $HERE/rfpage.c $HERE/txgate.c $HERE/css_sense.c $HERE/volcal.c $HERE/lineprobe.c $HERE/linesweep.c $HERE/modesel.c $HERE/ne0kvoc.c $HERE/spk.c $HERE/chan.c $HERE/sdr.c $HERE/sdr_pluto.c $HERE/sdr_rtltcp.c $HERE/sdrsvc.c $HERE/ports.c $HERE/bond.c $HERE/devslot.c $HERE/divrx.c $HERE/screensaver_circles.c $AIOSRC $PLATSRC"

echo "== keys_read.h matches the sources (gen_keys_read.sh) =="
mkdir -p "$WORK"; sh "$HERE/gen_keys_read.sh" "$HERE" > "$WORK/keys_read.h"
cmp -s "$WORK/keys_read.h" "$HERE/keys_read.h" || { diff "$HERE/keys_read.h" "$WORK/keys_read.h"; echo "FAIL: keys_read.h is stale (a settings key gained or lost its reader): sh gen_keys_read.sh > keys_read.h"; exit 1; }
echo "== settings_tab.h and settings_help.h match the definition in ui/ (gen_settings.py --ui) =="
UIP="$HERE/ui/modes.json"
if command -v python3 >/dev/null 2>&1; then
    python3 "$HERE/gen_settings.py" --ui "$HERE/ui" > "$WORK/settings_tab.h" || exit 1
    cmp -s "$WORK/settings_tab.h" "$HERE/settings_tab.h" || { diff "$HERE/settings_tab.h" "$WORK/settings_tab.h"; echo "FAIL: settings_tab.h is stale: python3 gen_settings.py --ui ui > settings_tab.h"; exit 1; }
    python3 "$HERE/gen_settings.py" --ui-help "$HERE/ui" > "$WORK/settings_help.h" || exit 1
    cmp -s "$WORK/settings_help.h" "$HERE/settings_help.h" || { echo "FAIL: settings_help.h is stale: python3 gen_settings.py --ui-help ui > settings_help.h"; exit 1; }
    echo "== main.c draws the main window, the Settings dialog and the dialogs as ui/ defines them (ui_check.py) =="
    python3 "$HERE/ui_check.py" || { echo "FAIL: main.c and the definition in ui/ differ: see ui_check.py"; exit 1; }
    if [ -f "$UIP" ]; then
        python3 "$HERE/gen_settings.py" --modes "$UIP" > "$WORK/modesel_tab.h"
        cmp -s "$WORK/modesel_tab.h" "$HERE/modesel_tab.h" || { diff "$HERE/modesel_tab.h" "$WORK/modesel_tab.h"; echo "FAIL: modesel_tab.h is stale (the top bar's modes changed in ui/modes.json): python3 gen_settings.py --modes ui/modes.json > modesel_tab.h"; exit 1; }
    fi
    echo "== the mode rules in modes/ match the C, and their scenarios their expected results =="
    for r in "$HERE"/modes/*.json; do
        python3 "$HERE/modes/mode_chart.py" --check "$r" || { echo "FAIL: $r no longer matches the C: see modes/README.txt"; exit 1; }
        python3 "$HERE/modes/mode_seq.py" --check "$r" || { echo "FAIL: a scenario of $r changed: see modes/README.txt"; exit 1; }
    done
    python3 "$HERE/modes/mode_uml.py" --check || { echo "FAIL: modes_tab.h is stale: python3 modes/mode_uml.py, on a machine with Graphviz"; exit 1; }
else
    echo "skip: no python3"
fi
echo "== compile css_pll (C99) =="
mkdir -p "$WORK/pll"; PLLO=
for f in $PLL; do o="$WORK/pll/$(basename "$f" .c).o"; $CC -std=c99 -O2 $MACFLAGS $COMPAT -ffunction-sections -fdata-sections -I$C -I$T/c -c "$f" -o "$o"; PLLO="$PLLO $o"; done
echo "== compile (strict C89, -Wdeclaration-after-statement) =="
$CC $STRICT -O2 $MACFLAGS $INC $RFDEF $CORES $APP $PLLO $GC $PLATLIB -lm -o "$BIN"
cp "$BIN" "$WORK/ne0k-nuklear.sym"     # the same binary with its symbol table, for a debugger's stack; not shipped
strip "$BIN"

echo "== headless selftest =="
"$BIN" --selftest | tee "$WORK/selftest.log"
grep -q "SELFTEST PASS" "$WORK/selftest.log"
echo "== headless live selftest: streaming RX / TX through the loop: device, AWGN, three levels =="
"$BIN" --selftest-live | tee -a "$WORK/selftest.log"
grep -q "LIVE SELFTEST PASS" "$WORK/selftest.log"
echo "== RF parameter and TX rules files: the checks the RF page and the TX gate run =="
"$BIN" --rf-check "$RFDIR/rf_params.json" "$RFDIR/ism_rules.json"

echo "== demos shipped beside the GUI (no chat box in the GUI: data goes through its UDP port) =="
$CC $STRICT -O2 $MACFLAGS "$DEMOS/udp_chat/udp_chat.c" -o "$WORK/stage/ne0k-nuklear/demos/udp_chat/udp_chat"
strip "$WORK/stage/ne0k-nuklear/demos/udp_chat/udp_chat"
echo "== sdrd: the radio server, sdrsvc.c in a process of its own =="
$CC $STRICT -O2 $MACFLAGS $INC "$HERE/sdrd.c" "$HERE/sdrsvc.c" "$HERE/chan.c" "$HERE/sdr.c" "$HERE/sdr_pluto.c" "$HERE/sdr_rtltcp.c" "$HERE/fftc.c" -lpthread -lm -o "$S/sdrd"
strip "$S/sdrd"
echo "== voctool: the voice codec on the command line, the VOCODER-7c checks run it =="
$CC $STRICT -O2 $MACFLAGS "$HERE/voctool.c" "$HERE/ne0kvoc.c" -lm -o "$S/voctool"
strip "$S/voctool"

echo "== zip builder =="
$CC $STRICT -O2 "$HERE/mkzip.c" -o "$WORK/mkzip"

echo "== stage =="
# RF / TX Rules data, read at run time: beside the binary, in the macOS bundle its Resources, sealed by codesign
RFDEST="$S"; [ -n "$APPDIR" ] && RFDEST="$S/$APPDIR/Contents/Resources" && mkdir -p "$RFDEST"
cp "$RFDIR/rf_params.json" "$RFDIR/ism_rules.json" "$RFDEST/"; cp "$RFDIR/README.md" "$RFDEST/ism_rules_README.md"
# the voice codebook ne0k_vq_v1.bin, the vq_bin output of list vocoder-7a: the release lists place it and name it
# in NE0K_VQ_BIN; voice.codebook blank reads this copy, so it goes in the same place as the RF data
VQDEST=
if [ -n "$NE0K_VQ_BIN" ]; then cp "$NE0K_VQ_BIN" "$RFDEST/ne0k_vq_v1.bin"; VQDEST="$RFDEST/ne0k_vq_v1.bin"
else echo "voice codebook: NE0K_VQ_BIN is unset, the zip ships without ne0k_vq_v1.bin"; fi
if [ -n "$APPDIR" ]; then
    sed "s/@VERSION@/$(date +%Y.%m.%d)/" "$HERE/Info.plist.in" > "$S/$APPDIR/Contents/Info.plist"
    # strip dropped the linker's signature; sign the whole bundle (seals Info.plist too)
    codesign --force --sign "${CODESIGN_ID:--}" "$S/$APPDIR"
    codesign --verify --verbose "$S/$APPDIR"
fi
for f in $CORES $PLL; do cp "$f" "$S/src/"; done
cp "$C"/css_*.h "$HERE/css_bench_tab.h" "$HERE/gen_css_bench.py" "$S/src/"
for f in "$O"/ofdm_*.h "$T/c/rs255.h" "$T/CSS/c"/css_enc.h "$HERE"/dsp.h; do cp "$f" "$S/src/"; done
cp "$HERE/dsp.c" "$HERE/selftest.c" "$HERE/bench.c" "$HERE/bench_css.c" "$HERE/dspbench.c" "$HERE/dspbench.h" "$HERE/main.c" "$HERE/plat.h" "$HERE/plat_x11.c" "$HERE/plat_mac.c" "$HERE/font.h" "$HERE/font10x20.h" "$HERE/gen_font.py" \
   "$HERE/Info.plist.in" "$HERE/mkzip.c" "$HERE/build.sh" "$HERE/prereq.sh" "$S/src/"
cp "$HERE/nuklear.h" "$HERE/modes_tab.h" "$HERE/settings_tab.h" "$HERE/settings_help.h" "$HERE/gen_help.py" "$HERE/gen_settings.py" "$HERE/keys_read.h" "$HERE/gen_keys_read.sh" "$HERE/glibc_compat.h" "$S/src/"
mkdir -p "$S/src/ui"; cp "$HERE"/ui/*.schema.json "$HERE"/ui/*.uischema.json "$HERE/ui/modes.json" "$S/src/ui/"
mkdir -p "$S/src/modes"; cp "$HERE"/modes/*.json "$HERE"/modes/*.py "$HERE/modes/README.txt" "$S/src/modes/"
cp "$HERE/aio.h" "$HERE/aio.c" "$HERE/aio_mac.c" "$HERE/css_live.h" "$HERE/css_live.c" "$HERE/css_mfrx.c" "$HERE/css_mfrx.h" "$HERE/css_mary.c" "$HERE/css_mary.h" "$HERE/drift.h" "$HERE/drift.c" "$HERE/ranging.h" "$HERE/ranging.c" "$HERE/rl_live.c" "$HERE/rl_live.h" "$HERE/ofdm_live.c" "$HERE/hs_wire.c" "$HERE/hs_wire.h" "$HERE/hs_probe.c" "$HERE/hs_probe.h" "$HERE/hs_msg.c" "$HERE/hs_msg.h" "$HERE/hs_dec.c" "$HERE/hs_dec.h" "$HERE/hs_link.c" "$HERE/hs_link.h" "$HERE/batstore.c" "$HERE/batstore.h" "$HERE/diagcap.c" "$HERE/diagcap.h" "$HERE/calib.c" "$HERE/calib.h" "$HERE/linkcal.c" "$HERE/linkcal.h" "$HERE/nprng.c" "$HERE/nprng.h" "$HERE/fftc.c" "$HERE/fftc.h" "$HERE/fpucheck.c" "$HERE/fpucheck.h" "$HERE/cca.c" "$HERE/cca.h" "$HERE/cssbcast.c" "$HERE/cssbcast.h" "$HERE/promote.c" "$HERE/promote.h" "$HERE/ofdmdet.c" "$HERE/ofdmdet.h" "$HERE/mesh.c" "$HERE/mesh.h" "$HERE/hub.c" "$HERE/hub.h" "$HERE/mel.c" "$HERE/mel.h" "$HERE/iq_link.c" "$HERE/iq_link.h" "$HERE/ql_frame.c" "$HERE/ql_frame.h" "$HERE/dx_filt.c" "$HERE/dx_filt.h" "$HERE/dx_ec.c" "$HERE/dx_ec.h" "$HERE/ident.c" "$HERE/ident.h" "$HERE/rfpage.c" "$HERE/rfpage.h" "$HERE/txgate.c" "$HERE/txgate.h" "$HERE/css_sense.c" "$HERE/css_sense.h" "$HERE/volcal.c" "$HERE/volcal.h" "$HERE/lineprobe.c" "$HERE/linesweep.c" "$HERE/modesel.c" "$HERE/modesel.h" "$HERE/modesel_tab.h" "$HERE/lineprobe.h" "$HERE/lpmath.h" "$HERE/ofdm_live.h" "$S/src/"
cp "$HERE/ne0kvoc.c" "$HERE/ne0kvoc.h" "$HERE/spk.c" "$HERE/spk.h" "$HERE/voctool.c" "$HERE/sdr.c" "$HERE/sdr.h" "$HERE/sdr_pluto.c" "$HERE/sdr_rtltcp.c" "$HERE/chan.c" "$HERE/chan.h" "$HERE/sdrsvc.c" "$HERE/sdrsvc.h" "$HERE/sdrd.c" "$HERE/sdrd_proto.h" "$HERE/ports.c" "$HERE/ports.h" "$HERE/bond.c" "$HERE/bond.h" "$HERE/devslot.c" "$HERE/devslot.h" "$HERE/divrx.c" "$HERE/divrx.h" "$HERE/screensaver_circles.c" "$HERE/screensaver_circles.h" "$HERE/aio_ops.h" "$HERE/aio_rename.h" "$HERE/aio_p1.c" "$HERE/aio_p2.c" "$HERE/aio_p3.c" "$S/src/"
# GNU Radio medium for the I/O type "GNU Radio, local" (needs a Python with GNU Radio on the machine; aio_gr_local)
mkdir -p "$S/gnuradio"
G="$SRC/../../prereqs/gnuradio"
for f in gr_rf_medium.py impair.py pluto_pair.py; do [ -f "$G/$f" ] && cp "$G/$f" "$S/gnuradio/"; done
cp "$DEMOS/udp_chat/udp_chat.c" "$S/demos/udp_chat/"
cp "$HERE/README.txt" "$S/README.txt"
cp "$WORK/selftest.log" "$S/selftest.log"
# release-node entry point: releasenode.py runs a bundle's own ne0k-modem, with args like ["gui", ...]
cat > "$S/ne0k-modem" <<EOF
#!/bin/sh
# Launcher for release nodes: runs the C89 Nuklear GUI. A leading "gui" (the Qt bundle's verb) is dropped.
D=\$(cd "\$(dirname "\$0")" && pwd)
[ "\$1" = gui ] && shift
exec "\$D/$BINREL" "\$@"
EOF
chmod 755 "$S/ne0k-modem"
# macOS: the one file the user approves once; it clears the download quarantine from the whole folder, then starts the app
if [ -n "$APPDIR" ]; then
    cat > "$S/ne0k.command" <<'LAUNCH'
#!/bin/bash
here="$(cd "$(dirname "$0")" && pwd)"
xattr -dr com.apple.quarantine "$here" 2>/dev/null
if [ "$#" -eq 0 ]; then
    nohup "$here/ne0k-modem" gui >/dev/null 2>&1 &
    osascript -e 'tell application "Terminal" to close (every window whose name contains "ne0k.command")' >/dev/null 2>&1 &
    exit 0
fi
exec "$here/ne0k-modem" "$@"
LAUNCH
    chmod 755 "$S/ne0k.command"
    printf '\nmacOS: double-click ne0k.command, approve it once under System Settings > Privacy & Security > Open Anyway.\nIt clears the download quarantine from this folder so the app starts without further prompts.\n' >> "$S/README.txt"
fi
( cd "$S" && echo "binary: $(wc -c < "$BINREL") bytes"; $LDD "$BINREL" 2>/dev/null || true
  [ -z "$APPDIR" ] || lipo -info "$BINREL"
  if [ -n "$VQDEST" ]; then echo "voice codebook: ne0k_vq_v1.bin $(wc -c < "$VQDEST") bytes"; else echo "voice codebook: none"; fi ) > "$S/BUILD.txt"

# zip list: entry name + path, binary first
LIST="$WORK/ziplist.txt"; : > "$LIST"
echo "ne0k-nuklear/$BINREL $BIN" >> "$LIST"
( cd "$S" && find ne0k-modem $( [ -n "$APPDIR" ] && echo ne0k.command ) voctool sdrd README.txt BUILD.txt selftest.log src demos gnuradio $APPDIR $( [ -z "$APPDIR" ] && echo rf_params.json ism_rules.json ism_rules_README.md ) $( [ -z "$APPDIR" ] && [ -n "$VQDEST" ] && echo ne0k_vq_v1.bin ) -type f | grep -vx "$BINREL" | sort ) | while read -r rel; do
    echo "ne0k-nuklear/$rel $S/$rel" >> "$LIST"
done
# shellcheck disable=SC2046
ZIP="$OUT/ne0k-modem-c89-$PLAT-$ARCH.zip"
rm -f "$ZIP"
set -- "$ZIP"
while read -r name path; do set -- "$@" "$name" "$path"; done < "$LIST"
"$WORK/mkzip" "$@"
ls -l "$ZIP"
echo "== done =="
