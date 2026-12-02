#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# smoke.sh <zip> <dir> -- unpack the zip and run the demo.  POSIX sh + cc, no Python, no unzip(1):
# the zip is unpacked by the shipped src/mkzip.c itself (-x), which also proves the shipped source builds.
# macOS: also proves the .app is self-contained (signed bundle, both architectures, links only
# system libraries), the double-click promise.
set -e
ZIP="$1"; D="$2"
rm -rf "$D"; mkdir -p "$D"
BOOT="$D.mkzip"; rm -rf "$BOOT"; mkdir -p "$BOOT"
# bootstrap: a tiny first extraction needs a reader, so build mkzip from the build tree next to the zip
cc -std=c89 -pedantic -O2 "$(dirname "$0")/mkzip.c" -o "$BOOT/mkzip"
"$BOOT/mkzip" -x "$ZIP" "$D"
cd "$D/ne0k-nuklear"
case "$(uname -s)" in
Darwin) MAC=1; LDD="otool -L"; BIN=./NE0K-Modem.app/Contents/MacOS/ne0k-nuklear ;;
*) MAC=; LDD=ldd; BIN=./ne0k-nuklear ;;
esac
echo "-- shipped mkzip.c builds with strict C89:"
cc -std=c89 -pedantic -Wall -Wextra -Wdeclaration-after-statement src/mkzip.c -o "$D/mkzip_shipped"
[ -x "$BIN" ] || { echo "FAIL: $BIN missing or lost its execute bit"; exit 1; }
for f in README.txt BUILD.txt src/build.sh src/mkzip.c src/main.c src/plat_x11.c src/plat_mac.c src/font.h src/font10x20.h src/nuklear.h \
         demos/udp_chat/udp_chat demos/udp_chat/udp_chat.c; do [ -f "$f" ] || { echo "FAIL: missing $f"; exit 1; }; done
echo "binary: $(wc -c < "$BIN") bytes   zip: $(wc -c < "$ZIP") bytes"
if $LDD "$BIN" | grep -Ei 'python|libQt|pyside' ; then echo "FAIL: Python/Qt dependency"; exit 1; fi
echo "-- shared libraries:"; $LDD "$BIN" | sed 's/(0x.*//'
if [ -n "$MAC" ]; then
    echo "-- app bundle is self-contained"
    [ -f NE0K-Modem.app/Contents/Info.plist ] || { echo "FAIL: no Info.plist"; exit 1; }
    # library lines are indented; the unindented ones are otool's per-architecture headers
    if otool -L "$BIN" | grep '^[[:space:]]' | grep -v -e '^[[:space:]]*/System/Library/' -e '^[[:space:]]*/usr/lib/'; then
        echo "FAIL: links a library a stock Mac does not have"; exit 1
    fi
    lipo -info "$BIN"
    for a in arm64 x86_64; do lipo "$BIN" -verify_arch $a || { echo "FAIL: no $a slice"; exit 1; }; done
    codesign --verify --strict --verbose NE0K-Modem.app
    echo "APP-SELF-CONTAINED"
fi
"$BIN" --selftest | tee "$D/smoke_selftest.log"
grep -q "SELFTEST PASS" "$D/smoke_selftest.log"
echo "-- RF / TX Rules data ships beside the binary and passes the checks of the RF page and the TX gate"
RFD=.; [ -n "$MAC" ] && RFD=NE0K-Modem.app/Contents/Resources
for f in rf_params.json ism_rules.json ism_rules_README.md; do [ -f "$RFD/$f" ] || { echo "FAIL: missing $RFD/$f"; exit 1; }; done
"$BIN" --rf-check "$RFD/rf_params.json" "$RFD/ism_rules.json"
echo "-- the voice codebook ships beside the RF data: voice.codebook blank reads it"
[ -s "$RFD/ne0k_vq_v1.bin" ] || { echo "FAIL: missing $RFD/ne0k_vq_v1.bin, build with NE0K_VQ_BIN set"; exit 1; }

# GUI checks: Linux under a headless X server (xvfb-run, or a bare Xvfb), macOS in the login session
XVFB=$(command -v Xvfb 2>/dev/null || true)
gui() {
    if [ -n "$MAC" ]; then B="$BIN" sh -c "$1"; return $?; fi
    if command -v xvfb-run >/dev/null 2>&1; then B="$BIN" xvfb-run -a sh -c "$1"; return $?; fi
    "$XVFB" :97 -screen 0 1024x768x24 >/dev/null 2>&1 & xp=$!; sleep 1
    B="$BIN" DISPLAY=:97 sh -c "$1"; hr=$?; kill $xp 2>/dev/null; wait $xp 2>/dev/null; return $hr
}
if [ -n "$MAC" ] || command -v xvfb-run >/dev/null 2>&1 || [ -n "$XVFB" ]; then
    echo "-- GUI stays up for 3 s"
    gui '"$B" & p=$!; sleep 3; kill -0 $p || exit 1; kill $p; echo GUI-UP'
    echo "-- UDP data port round trip: demos/udp_chat -> GUI loopback modem -> udp_chat"
    gui '"$B" --udp & p=$!; sleep 2; printf "smoke udp line 1\nsmoke udp line 2\n" | ./demos/udp_chat/udp_chat -1 -w 5; rc=$?; kill $p; [ $rc -eq 0 ] && echo UDP-ROUNDTRIP'
    if [ -n "$MAC" ]; then
        # what a double-click does: LaunchServices starts the bundle (cwd /, no terminal, no args)
        echo "-- open NE0K-Modem.app (Finder double-click path)"
        open -n ./NE0K-Modem.app
        sleep 3
        p=$(pgrep -f "$D/ne0k-nuklear/NE0K-Modem.app/Contents/MacOS/ne0k-nuklear" | head -1 || true)
        [ -n "$p" ] || { echo "FAIL: the app did not stay up when opened"; exit 1; }
        screencapture -x "$D/gui_screen.png" 2>/dev/null || echo "(screencapture failed: no screen recording permission?)"
        kill "$p"
        echo "DOUBLE-CLICK-OK"
    fi
else
    echo "-- no xvfb-run or Xvfb: GUI start skipped"
fi
echo "SMOKE PASS"
