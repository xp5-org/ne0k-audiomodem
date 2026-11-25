#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# build_i586fb.sh -- the nuklear modem for a Pentium-class (i586, P54C) single-app Linux guest:
# static 32-bit binary on the framebuffer + evdev (plat_fb.c), no X, no shared libraries.
#
#   build_i586fb.sh <ne0k-audiomodem checkout> <work dir> <out dir>
#
# Output: <out>/ne0k-c89nuklear-linux-i586fb.zip (binary, README, selftest.log, sources, udp_chat demo).
# MUSL_PREFIX = an i586-built musl (see prereq_i586fb.sh); without it CC (default cc) is used and the ISA gate
# below will fail on glibc's cmov/endbr32 unless ALLOW_HOST_LIBC=1 (for a quick compile+selftest only).
set -e
SRC="$1"; WORK="$2"; OUT="$3"
[ -d "$SRC/ne0k-c89nuklear_gui" ] || { echo "no ne0k-c89nuklear_gui in $SRC"; exit 1; }
HERE="$SRC/ne0k-c89nuklear_gui"; DEMOS="$SRC/demos"
T="$SRC/audiotestserver/tests"; O="$T/OFDM/c"
if [ -n "$MUSL_PREFIX" ]; then CC="$MUSL_PREFIX/bin/musl-gcc"; else CC="${CC:-cc}"; fi
CPU="-m32 -march=i586 -mtune=pentium -mno-sse -mno-mmx -mfpmath=387 -fcf-protection=none -no-pie -Wl,-melf_i386"
STRICT="-std=c89 -pedantic -Wall -Wextra -Wdeclaration-after-statement -DOFDM_C89_MATH -DOFDM_HS_BAT_MAX=1544"
# the distro crtbegin/crtend/libgcc carry endbr32+cmov: use only musl's own start files (C needs nothing else)
if [ -n "$MUSL_PREFIX" ]; then NOSTART="-nostartfiles"; CRT0="$MUSL_PREFIX/lib/crt1.o $MUSL_PREFIX/lib/crti.o"; CRTN="$MUSL_PREFIX/lib/crtn.o"; else NOSTART=; CRT0=; CRTN=; fi
INC="-I$O -I$T/c -I$T/CSS/c -I$HERE"
CORES="$O/ofdm_cfg.c $O/ofdm_dem.c $O/ofdm_fft.c $O/ofdm_mod.c $O/ofdm_sym.c $O/ofdm_sync.c \
$O/ofdm_frame.c $O/ofdm_dx.c $O/ofdm_acq.c $O/ofdm_rl.c $O/ofdm_hs.c $O/ofdm_probe.c $O/ofdm_rxs.c $O/ofdm_rxf.c $O/ofdm_fdd.c \
$O/ofdm_cx.c $O/ofdm_cxmod.c $O/ofdm_cxsync.c $O/ofdm_cxdem.c $O/ofdm_cxprobe.c $O/ofdm_cxacq.c $O/ofdm_cxfec.c $T/c/rs255.c $T/CSS/c/css_enc.c"
# css_pll (the C CSS receiver, port of css_decoder.decode()) is C99: built apart, linked in for CSSBENCH
C="$T/CSS/c"
PLL="$C/css_pll.c $C/css_corr.c $C/css_pllaux.c $C/css_retro.c $C/css_pfft.c $C/css_trk.c $C/css_dec.c $C/css_mf.c $C/css_fft.c"
APP="$HERE/i586_libgcc.c $HERE/dsp.c $HERE/selftest.c $HERE/bench.c $HERE/bench_css.c $HERE/main.c $HERE/aio.c $HERE/css_live.c $HERE/css_mfrx.c $HERE/drift.c $HERE/ranging.c $HERE/rl_live.c $HERE/ofdm_live.c $HERE/hs_wire.c $HERE/hs_probe.c $HERE/hs_msg.c $HERE/hs_link.c $HERE/batstore.c $HERE/diagcap.c $HERE/calib.c $HERE/nprng.c $HERE/fftc.c $HERE/cca.c $HERE/cssbcast.c $HERE/promote.c $HERE/mesh.c $HERE/hub.c $HERE/mel.c $HERE/iq_link.c $HERE/ql_frame.c $HERE/dx_filt.c $HERE/dx_ec.c $HERE/ident.c $HERE/plat_fb.c"
S="$WORK/stage/ne0k-nuklear"; BIN="$S/ne0k-nuklear"
rm -rf "$WORK"; mkdir -p "$S/src" "$S/demos/udp_chat" "$OUT"

echo "== keys_read.h matches the sources (gen_keys_read.sh) =="
mkdir -p "$WORK"; sh "$HERE/gen_keys_read.sh" "$HERE" > "$WORK/keys_read.h"
cmp -s "$WORK/keys_read.h" "$HERE/keys_read.h" || { diff "$HERE/keys_read.h" "$WORK/keys_read.h"; echo "FAIL: keys_read.h is stale (a settings key gained or lost its reader): sh gen_keys_read.sh > keys_read.h"; exit 1; }
echo "== compile css_pll (C99, i586) =="
mkdir -p "$WORK/pll"; PLLO=
for f in $PLL; do o="$WORK/pll/$(basename "$f" .c).o"; $CC -std=c99 -O2 $CPU -ffunction-sections -fdata-sections -I$C -I$T/c -c "$f" -o "$o"; PLLO="$PLLO $o"; done
echo "== compile (strict C89, i586 static, framebuffer) =="
$CC $STRICT -O2 $CPU -static -ffunction-sections -fdata-sections -Wl,--gc-sections $NOSTART $INC $CRT0 $CORES $APP $PLLO -lpthread -lm $CRTN -o "$BIN"
strip "$BIN"
$CC -std=c89 -Wall -Wno-long-long -O2 $CPU -static $NOSTART $CRT0 "$HERE/i586_libgcc.c" "$DEMOS/udp_chat/udp_chat.c" $CRTN -o "$S/demos/udp_chat/udp_chat"
strip "$S/demos/udp_chat/udp_chat"

echo "== no post-Pentium instructions (cmov, endbr32, MMX/SSE) =="
BAD=$(objdump -d "$BIN" "$S/demos/udp_chat/udp_chat" | grep -E -w 'cmov[a-z]*|endbr32|pxor|movdq[au]|movap[sd]|movup[sd]|movd|movq|emms|%xmm[0-9]|%mm[0-9]' | head -5 || true)
if [ -n "$BAD" ]; then
    echo "$BAD"
    [ -n "$ALLOW_HOST_LIBC" ] && echo "WARNING: not Pentium-safe (ALLOW_HOST_LIBC set)" || { echo "FAIL: not Pentium-safe: need an i586 musl (MUSL_PREFIX)"; exit 1; }
fi

echo "== headless selftest =="
"$BIN" --selftest | tee "$WORK/selftest.log"
grep -q "SELFTEST PASS" "$WORK/selftest.log"

echo "== zip builder =="
cc -std=c89 -pedantic -O2 "$HERE/mkzip.c" -o "$WORK/mkzip"

echo "== stage =="
for f in $CORES $PLL; do cp "$f" "$S/src/"; done
cp "$C"/css_*.h "$HERE/css_bench_tab.h" "$HERE/gen_css_bench.py" "$S/src/"
for f in "$O"/ofdm_*.h "$T/c/rs255.h" "$T/CSS/c"/css_enc.h "$HERE"/dsp.h; do cp "$f" "$S/src/"; done
cp "$HERE/dsp.c" "$HERE/selftest.c" "$HERE/bench.c" "$HERE/bench_css.c" "$HERE/main.c" "$HERE/aio.c" "$HERE/aio.h" "$HERE/css_live.c" "$HERE/css_live.h" "$HERE/css_mfrx.c" "$HERE/css_mfrx.h" "$HERE/drift.c" "$HERE/drift.h" "$HERE/ranging.c" "$HERE/rl_live.c" "$HERE/rl_live.h" "$HERE/ofdm_live.c" "$HERE/hs_wire.c" "$HERE/hs_wire.h" "$HERE/hs_probe.c" "$HERE/hs_probe.h" "$HERE/hs_msg.c" "$HERE/hs_msg.h" "$HERE/hs_link.c" "$HERE/hs_link.h" "$HERE/batstore.c" "$HERE/batstore.h" "$HERE/diagcap.c" "$HERE/diagcap.h" "$HERE/calib.c" "$HERE/calib.h" "$HERE/nprng.c" "$HERE/nprng.h" "$HERE/fftc.c" "$HERE/fftc.h" "$HERE/cca.c" "$HERE/cca.h" "$HERE/cssbcast.c" "$HERE/cssbcast.h" "$HERE/promote.c" "$HERE/promote.h" "$HERE/mesh.c" "$HERE/mesh.h" "$HERE/hub.c" "$HERE/hub.h" "$HERE/mel.c" "$HERE/mel.h" "$HERE/ql_frame.c" "$HERE/ql_frame.h" "$HERE/dx_filt.c" "$HERE/dx_filt.h" "$HERE/dx_ec.c" "$HERE/dx_ec.h" "$HERE/ident.c" "$HERE/ident.h" "$HERE/ofdm_live.h" "$HERE/ranging.h" "$HERE/plat.h" "$HERE/plat_fb.c" "$HERE/i586_libgcc.c" "$HERE/font.h" "$HERE/mkzip.c" \
   "$HERE/build_i586fb.sh" "$HERE/prereq_i586fb.sh" "$HERE/nuklear.h" "$HERE/settings_tab.h" "$HERE/settings_c89.h" "$HERE/gen_settings.sh" "$HERE/keys_read.h" "$HERE/gen_keys_read.sh" "$S/src/"
cp "$DEMOS/udp_chat/udp_chat.c" "$S/demos/udp_chat/"
cp "$HERE/README.txt" "$S/README.txt"; cp "$WORK/selftest.log" "$S/selftest.log"
( cd "$S" && echo "binary: $(wc -c < ne0k-nuklear) bytes"; echo "CC: $CC"; file ne0k-nuklear 2>/dev/null || true ) > "$S/BUILD.txt"
LIST="$WORK/ziplist.txt"; : > "$LIST"
echo "ne0k-nuklear/ne0k-nuklear $BIN" >> "$LIST"
( cd "$S" && find README.txt BUILD.txt selftest.log src demos -type f | sort ) | while read -r rel; do
    echo "ne0k-nuklear/$rel $S/$rel" >> "$LIST"
done
ZIP="$OUT/ne0k-c89nuklear-linux-i586fb.zip"
rm -f "$ZIP"; set -- "$ZIP"
while read -r name path; do set -- "$@" "$name" "$path"; done < "$LIST"
"$WORK/mkzip" "$@"
ls -l "$ZIP"
echo "== done =="
