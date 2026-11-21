#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# prereq_i586fb.sh -- what build_i586fb.sh needs: gcc able to do -m32 and an i586-built musl in $MUSL_PREFIX
# (bin/musl-gcc).  The host glibc is NOT usable: its static libc holds cmov/endbr32, which #UD on a P54C.
# musl build: ./configure --prefix=$MUSL_PREFIX --target=i386 --disable-shared \
#   CFLAGS="-m32 -march=i586 -mtune=pentium -mno-sse -mno-mmx -fcf-protection=none -fno-stack-protector -O2" LDFLAGS=-m32
set -e
for t in cc strip objdump; do command -v $t >/dev/null || { echo "MISSING tool: $t"; exit 1; }; done
[ -n "$MUSL_PREFIX" ] && [ -x "$MUSL_PREFIX/bin/musl-gcc" ] || { echo "MISSING i586 musl: $MUSL_PREFIX/bin/musl-gcc (see header of this script)"; exit 1; }
echo 'int main(void){return 0;}' > "${TMPDIR:-/tmp}/p586.$$.c"
"$MUSL_PREFIX/bin/musl-gcc" -m32 -march=i586 -static -Wl,-melf_i386 "${TMPDIR:-/tmp}/p586.$$.c" -o "${TMPDIR:-/tmp}/p586.$$" \
    || { rm -f "${TMPDIR:-/tmp}/p586.$$"*; echo "musl-gcc cannot link a 32-bit static binary"; exit 1; }
rm -f "${TMPDIR:-/tmp}/p586.$$"*
echo "prereqs ok"
