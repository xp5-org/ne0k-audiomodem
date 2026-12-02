#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# prereq_i586fb.sh -- what build_i586fb.sh needs: gcc able to do -m32 and an i586-built musl in $MUSL_PREFIX
# (bin/musl-gcc).  The host glibc is NOT usable: its static libc holds cmov/endbr32, which #UD on a P54C.
# musl build: ./configure --prefix=$MUSL_PREFIX --target=i386 --disable-shared \
#   CFLAGS="-m32 -march=i586 -mtune=pentium -mno-sse -mno-mmx -fcf-protection=none -fno-stack-protector -O2" LDFLAGS=-m32
# When $MUSL_PREFIX has no musl-gcc yet, this script builds it there with the flags above from the pinned release
# MUSL_VER, checked against MUSL_SHA256: a host that never built it gets it on its first run.
set -e
MUSL_VER=1.2.5
MUSL_SHA256=a9a118bbe84d8764da0ea0d28b3ab3fae8477fc7e4085d90102b8596fc7c75e4
for t in cc strip objdump; do command -v $t >/dev/null || { echo "MISSING tool: $t"; exit 1; }; done
[ -n "$MUSL_PREFIX" ] || { echo "MUSL_PREFIX is not set"; exit 1; }
if [ ! -x "$MUSL_PREFIX/bin/musl-gcc" ]; then
    for t in curl make tar sha256sum; do command -v $t >/dev/null || { echo "MISSING tool to build musl: $t"; exit 1; }; done
    B="${TMPDIR:-/tmp}/musl-i586-build.$$"
    rm -rf "$B"; mkdir -p "$B"
    echo "building musl $MUSL_VER for i586 into $MUSL_PREFIX"
    curl -fsSL "https://musl.libc.org/releases/musl-$MUSL_VER.tar.gz" -o "$B/musl.tar.gz"
    echo "$MUSL_SHA256  $B/musl.tar.gz" | sha256sum -c - >/dev/null || { echo "musl-$MUSL_VER.tar.gz: checksum mismatch"; rm -rf "$B"; exit 1; }
    tar -xzf "$B/musl.tar.gz" -C "$B"
    ( cd "$B/musl-$MUSL_VER" &&
      ./configure --prefix="$MUSL_PREFIX" --target=i386 --disable-shared \
          CFLAGS="-m32 -march=i586 -mtune=pentium -mno-sse -mno-mmx -fcf-protection=none -fno-stack-protector -O2" LDFLAGS=-m32 >/dev/null &&
      make -j"$(nproc 2>/dev/null || echo 2)" >/dev/null && make install >/dev/null ) || { echo "musl build failed"; rm -rf "$B"; exit 1; }
    rm -rf "$B"
fi
[ -x "$MUSL_PREFIX/bin/musl-gcc" ] || { echo "MISSING i586 musl: $MUSL_PREFIX/bin/musl-gcc"; exit 1; }
echo 'int main(void){return 0;}' > "${TMPDIR:-/tmp}/p586.$$.c"
"$MUSL_PREFIX/bin/musl-gcc" -m32 -march=i586 -static -Wl,-melf_i386 "${TMPDIR:-/tmp}/p586.$$.c" -o "${TMPDIR:-/tmp}/p586.$$" \
    || { rm -f "${TMPDIR:-/tmp}/p586.$$"*; echo "musl-gcc cannot link a 32-bit static binary"; exit 1; }
rm -f "${TMPDIR:-/tmp}/p586.$$"*
echo "prereqs ok"
