#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# smoke_i586fb.sh <zip> <dir> -- unpack with the shipped mkzip -x; the binary must be a static 32-bit ELF, pass --selftest.
set -e
ZIP="$1"; D="$2"
rm -rf "$D" "$D.mkzip"; mkdir -p "$D" "$D.mkzip"
cc -std=c89 -pedantic -O2 "$(dirname "$0")/mkzip.c" -o "$D.mkzip/mkzip"
"$D.mkzip/mkzip" -x "$ZIP" "$D"
cd "$D/ne0k-nuklear"
BIN=./ne0k-nuklear
[ -x "$BIN" ] || { echo "FAIL: $BIN missing or lost its execute bit"; exit 1; }
for f in README.txt BUILD.txt src/plat_fb.c src/main.c src/nuklear.h demos/udp_chat/udp_chat ne0k_vq_v1.bin; do [ -f "$f" ] || { echo "FAIL: missing $f"; exit 1; }; done
if command -v file >/dev/null; then file "$BIN" | grep -q "ELF 32-bit.*statically linked" || { echo "FAIL: not a static 32-bit ELF"; file "$BIN"; exit 1; }; fi
echo "binary: $(wc -c < "$BIN") bytes   zip: $(wc -c < "$ZIP") bytes"
"$BIN" --selftest | grep -q "SELFTEST PASS" || { echo "FAIL: selftest"; exit 1; }
echo "smoke ok"
