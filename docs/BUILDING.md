# Building ariFS

ariFS is a native C++20 flight simulator (SDL3 + OpenGL 3.3 / OpenGL ES 3.0).
The simulation core has **no external dependencies**; the full application
fetches SDL3 automatically via CMake FetchContent (requires internet at
configure time only — the game itself runs fully offline).

## Layout

| Path | Contents |
| --- | --- |
| `src/sim/` | Flight model, A320 systems (FBW/AP/ATH/ECAM), world/weather, save system |
| `src/render/` | OpenGL renderer, terrain/airports, A320 model + cockpit displays, fonts |
| `src/app/src/ui/src/input/src/audio/` | App entry, menus/HUD, keyboard/touch/gamepad, synthesized audio |
| `packaging/` | Windows Inno Setup, macOS `.app`/DMG, Android Gradle project |
| `tools/sim_test.cpp` | Headless simulation test-suite (`ariFS-simtest`) |

## Quick build (any desktop OS)

Requirements: CMake ≥ 3.16, a C++20 compiler (GCC 11+ / Clang 14+ / MSVC 2022),
and the usual SDL build dependencies for your platform (on Linux:
`libx11-dev libgl1-mesa-dev libasound2-dev`; on Windows/macOS the toolchain
is sufficient).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/ariFS-simtest        # simulation tests (must pass)
./build/ariFS                # launch the simulator
```

`scripts/build-local.sh` wraps the above for Linux/macOS.

Headless-only build (simulation library + tests, no SDL/Window):

```bash
cmake -S . -B build -DARIFS_HEADLESS_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build -j && ./build/ariFS-simtest
```

## Windows installer (`ariFS-Setup.exe`)

Prerequisites: Visual Studio 2022 (C++ workload), Inno Setup 6
(`choco install innosetup -y`).

```powershell
./packaging/windows/build-installer.ps1
# -> dist\ariFS-Setup.exe   (x64, Windows 10/11)
```

## macOS disk image (`ariFS.dmg`)

Prerequisites: Xcode command-line tools, CMake.

```bash
bash packaging/macos/build-dmg.sh
# -> dist/ariFS.dmg  (ariFS.app bundled with libSDL3)
```

Note: the app uses an OpenGL 3.3 core context (deprecated but fully supported
on macOS 11+). The DMG produced locally/CI is unsigned — right-click → Open on
first launch, or `xattr -dr com.apple.quarantine ariFS.app`.

## Android APK (`ariFS.apk`, ARM64)

Prerequisites: JDK 17, Android SDK platform 34 + build-tools 34 + NDK
26.1.10909125 + CMake 3.22.1.

```bash
cd packaging/android
./gradlew assembleDebug     # or assembleRelease (see signing note)
# -> app/build/outputs/apk/debug/app-debug.apk
```

The Gradle project drives the top-level CMake build with the NDK toolchain
(`arm64-v8a`), producing `libmain.so` for SDLActivity.

Release signing (optional): set `ARIFS_KEYSTORE`, `ARIFS_KEYSTORE_PASSWORD`,
`ARIFS_KEY_ALIAS`, `ARIFS_KEY_PASSWORD` in the environment; `assembleRelease`
then produces a store-signed APK. Without a keystore, CI uploads a
debug-signed APK (installable for testing, not for store distribution).

## CI

`.github/workflows/build.yml` builds all four deliverables on every push:

- `ariFS-Setup.exe` (Windows, Inno Setup)
- `ariFS.dmg` (macOS)
- `ariFS.apk` (Android, ARM64)
- `ariFS-linux.tar.gz` (Linux bonus)

Pushing a `v*` tag publishes a GitHub Release with all artifacts attached.
Add the keystore secrets above to get a signed release APK.

## Data files

Settings and flight saves are stored in the platform app-data directory
(Windows: `%LOCALAPPDATA%\ariFS\ariFS`, macOS:
`~/Library/Application Support/ariFS/ariFS`, Linux:
`~/.local/share/ariFS/ariFS`, fallback `./.arifs`). The game needs no other
files and runs fully offline.
