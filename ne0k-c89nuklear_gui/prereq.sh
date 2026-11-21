#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
# prereq.sh -- check what build.sh needs.
#   Linux: a C compiler, ldd, strip, the Xlib headers (libx11-dev).
#   macOS: the Xcode command line tools only (cc, strip, lipo, otool, codesign; the SDK carries
#          AppKit/QuartzCore/CoreGraphics).  No XQuartz, no Homebrew.
set -e
case "$(uname -s)" in
Darwin)
    for t in cc strip lipo otool codesign; do
        command -v $t >/dev/null || { echo "MISSING tool: $t -- xcode-select --install"; exit 1; }
    done
    SDK=$(xcrun --show-sdk-path 2>/dev/null || true)
    [ -n "$SDK" ] && [ -d "$SDK/System/Library/Frameworks/AppKit.framework" ] \
        || { echo "MISSING macOS SDK (AppKit) -- xcode-select --install"; exit 1; }
    echo "SDK: $SDK" ;;
*)
    for t in cc ldd strip; do command -v $t >/dev/null || { echo "MISSING tool: $t"; exit 1; }; done
    [ -f /usr/include/X11/Xlib.h ] || { echo "MISSING libx11-dev"; exit 1; } ;;
esac
cc --version | head -1
echo "prereqs ok"
