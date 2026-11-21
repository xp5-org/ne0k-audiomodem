#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# build.sh -- C89 Nuklear demo for Linux and macOS: compile, selftest, package.  POSIX sh, C compiler only.
#
#   build.sh <ne0k-audiomodem checkout> <work dir> <out dir>
#
# No Python, no make, no zip(1): the zip is written by mkzip.c, built here with the same
# strict flags as the demo.  Output: <out>/ne0k-c89nuklear-linux-<arch>.zip, or on macOS
# <out>/ne0k-c89nuklear-macos-universal.zip holding NE0K-Modem.app (arm64 + x86_64, macOS 11+,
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
STRICT="-std=c89 -pedantic -Wall -Wextra -Wdeclaration-after-statement -DOFDM_C89_MATH"
INC="-I$O -I$T/c -I$T/CSS/c -I$HERE"

# platform: window layer, dead-code stripping, dependency lister, zip name, where the binary goes
APPDIR=
case "$(uname -s)" in
Darwin)
    PLAT=macos; ARCH=universal; LDD="otool -L"
    MACFLAGS="-arch arm64 -arch x86_64 -mmacosx-version-min=11.0"
    PLATSRC="$HERE/plat_mac.c"
    PLATLIB="-framework AppKit -framework QuartzCore -framework CoreGraphics -lobjc"
    GC="-Wl,-dead_strip"
    APPDIR=NE0K-Modem.app; BINREL="$APPDIR/Contents/MacOS/ne0k-nuklear" ;;
*)
    PLAT=linux; LDD=ldd; MACFLAGS=
    PLATSRC="$HERE/plat_x11.c"; PLATLIB=-lX11
    GC="-ffunction-sections -fdata-sections -Wl,--gc-sections"
    BINREL=ne0k-nuklear ;;
esac

DEMOS="$SRC/demos"
S="$WORK/stage/ne0k-nuklear"; BIN="$S/$BINREL"
rm -rf "$WORK"; mkdir -p "$S/src" "$S/demos/udp_chat" "$(dirname "$BIN")" "$OUT"

# Core sources this build links: the OFDM link engine, RS, the CSS chirp.
CORES="$O/ofdm_cfg.c $O/ofdm_dem.c $O/ofdm_fft.c $O/ofdm_mod.c $O/ofdm_sym.c $O/ofdm_sync.c \
$O/ofdm_frame.c $O/ofdm_dx.c $O/ofdm_acq.c $O/ofdm_probe.c $T/c/rs255.c $T/CSS/c/css_enc.c"
APP="$HERE/dsp.c $HERE/selftest.c $HERE/bench.c $HERE/main.c $PLATSRC"

echo "== compile (strict C89, -Wdeclaration-after-statement) =="
$CC $STRICT -O2 $MACFLAGS $INC $CORES $APP $GC $PLATLIB -lm -o "$BIN"
strip "$BIN"

echo "== headless selftest =="
"$BIN" --selftest | tee "$WORK/selftest.log"
grep -q "SELFTEST PASS" "$WORK/selftest.log"

echo "== demos shipped beside the GUI (no chat box in the GUI: data goes through its UDP port) =="
$CC $STRICT -O2 $MACFLAGS "$DEMOS/udp_chat/udp_chat.c" -o "$WORK/stage/ne0k-nuklear/demos/udp_chat/udp_chat"
strip "$WORK/stage/ne0k-nuklear/demos/udp_chat/udp_chat"

echo "== zip builder =="
$CC $STRICT -O2 "$HERE/mkzip.c" -o "$WORK/mkzip"

echo "== stage =="
if [ -n "$APPDIR" ]; then
    sed "s/@VERSION@/$(date +%Y.%m.%d)/" "$HERE/Info.plist.in" > "$S/$APPDIR/Contents/Info.plist"
    # strip dropped the linker's signature; sign the whole bundle (seals Info.plist too)
    codesign --force --sign "${CODESIGN_ID:--}" "$S/$APPDIR"
    codesign --verify --verbose "$S/$APPDIR"
fi
for f in $CORES; do cp "$f" "$S/src/"; done
for f in "$O"/ofdm_*.h "$T/c/rs255.h" "$T/CSS/c"/css_enc.h "$HERE"/dsp.h; do cp "$f" "$S/src/"; done
cp "$HERE/dsp.c" "$HERE/selftest.c" "$HERE/bench.c" "$HERE/main.c" "$HERE/plat.h" "$HERE/plat_x11.c" "$HERE/plat_mac.c" "$HERE/font.h" \
   "$HERE/Info.plist.in" "$HERE/mkzip.c" "$HERE/build.sh" "$HERE/prereq.sh" "$S/src/"
cp "$HERE/nuklear.h" "$HERE/settings_tab.h" "$HERE/gen_settings.sh" "$S/src/"
cp "$DEMOS/udp_chat/udp_chat.c" "$S/demos/udp_chat/"
cp "$HERE/README.txt" "$S/README.txt"
cp "$WORK/selftest.log" "$S/selftest.log"
( cd "$S" && echo "binary: $(wc -c < "$BINREL") bytes"; $LDD "$BINREL" 2>/dev/null || true
  [ -z "$APPDIR" ] || lipo -info "$BINREL" ) > "$S/BUILD.txt"

# zip list: entry name + path, binary first
LIST="$WORK/ziplist.txt"; : > "$LIST"
echo "ne0k-nuklear/$BINREL $BIN" >> "$LIST"
( cd "$S" && find README.txt BUILD.txt selftest.log src demos $APPDIR -type f | grep -vx "$BINREL" | sort ) | while read -r rel; do
    echo "ne0k-nuklear/$rel $S/$rel" >> "$LIST"
done
# shellcheck disable=SC2046
ZIP="$OUT/ne0k-c89nuklear-$PLAT-$ARCH.zip"
rm -f "$ZIP"
set -- "$ZIP"
while read -r name path; do set -- "$@" "$name" "$path"; done < "$LIST"
"$WORK/mkzip" "$@"
ls -l "$ZIP"
echo "== done =="
