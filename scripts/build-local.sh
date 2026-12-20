#!/usr/bin/env bash
# Convenience local build (Linux/macOS): configure, build, run simulation tests.
# For installers use packaging/windows/build-installer.ps1 or packaging/macos/build-dmg.sh.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="$ROOT/build/local"
cmake -S "$ROOT" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release "$@"
cmake --build "$BUILD" -j "$(nproc 2>/dev/null || sysctl -n hw.ncpu)"
"$BUILD/ariFS-simtest"
echo "Built: $BUILD/ariFS"
