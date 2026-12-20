#!/usr/bin/env bash
# Build ariFS for macOS and produce dist/ariFS.dmg.
# Requires: Xcode command-line tools (or Xcode), CMake.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BUILD="$ROOT/build/macos"
mkdir -p "$ROOT/dist"

cmake -S "$ROOT" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j "$(sysctl -n hw.ncpu)"
"$BUILD/ariFS-simtest"

APP="$BUILD/ariFS.app"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Frameworks"
cp "$BUILD/ariFS" "$APP/Contents/MacOS/ariFS"
chmod +x "$APP/Contents/MacOS/ariFS"

# Bundle the SDL3 shared library next to the executable and fix rpaths.
SDL_DYLIB="$(find "$BUILD/_deps" -name 'libSDL3*.dylib' -type f | grep -v stub | head -n 1 || true)"
if [ -n "${SDL_DYLIB:-}" ]; then
  cp "$SDL_DYLIB" "$APP/Contents/Frameworks/"
  LIBNAME="$(basename "$SDL_DYLIB")"
  install_name_tool -id "@executable_path/../Frameworks/$LIBNAME" "$APP/Contents/Frameworks/$LIBNAME" || true
  install_name_tool -change "$LIBNAME" "@executable_path/../Frameworks/$LIBNAME" "$APP/Contents/MacOS/ariFS" || true
  install_name_tool -add_rpath "@executable_path/../Frameworks" "$APP/Contents/MacOS/ariFS" || true
fi
cp "$ROOT/packaging/macos/Info.plist" "$APP/Contents/Info.plist"

rm -f "$ROOT/dist/ariFS.dmg"
hdiutil create -volname "ariFS" -srcfolder "$APP" -ov -format UDZO "$ROOT/dist/ariFS.dmg"
echo "Disk image ready: dist/ariFS.dmg"
