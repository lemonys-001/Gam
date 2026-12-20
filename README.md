# ariFS — Airbus A320 Flight Simulator

A real, native, cross-platform flight simulator written in C++20 with SDL3 and
OpenGL (3.3 desktop / OpenGL ES 3.0 on Android). No browser, no Electron, no
web views — compiled binaries for Windows (`.exe` installer), macOS (`.dmg`),
Android (`.apk`, ARM64) and Linux, built by GitHub Actions
(`.github/workflows/build.yml`) and attached to releases.

## Highlights

- **Independent 6-DOF flight model** — lift/drag curves with flap/gear/ground-
  effect/stall behaviour, weight & balance, thrust model, wind + turbulence,
  3-point landing-gear ground handling with nosewheel steering, tailstrike and
  crash/damage modelling. Sub-stepped at 240 Hz.
- **Fully functional Airbus A320neo systems** — electrics, hydraulics, engine
  start/spool/EGT/fuel flow, full-authority-style fly-by-wire with yaw damper,
  autopilot (HDG/ALT/VS/APP with autoland flare), autothrottle, alpha-floor
  protection, gear/flap actuation, ground spoilers + autobrake, ECAM warnings,
  GPWS, and injectable failures (engine/hydraulic/gear/APU).
- **Procedural 3D world** — analytic terrain with mountains, sea, and two
  airports (KARI paved 3200 m runway + terminal/apron/tower; KBLU grass strip),
  runway markings/numbers, PAPIs, edge lighting, animated windsocks, clouds,
  day/night cycle with sun/moon/stars, and weather presets (Clear, Windy, Rain,
  Fog, Thunderstorm, Golden Hour, Clear Night) with gusts and turbulence.
- **Detailed cockpit** — 3D exterior + modelled flight deck with live PFD, ND,
  ECAM (ENG/FUEL pages), overhead panel, sidesticks and throttle levers that
  reflect the simulation state. Cold & dark startup is fully supported.
- **Graphics presets** — Performance/Low/Medium/High/Ultra with render scaling,
  MSAA, shadow mapping, LOD-style terrain streaming, and GPU auto-detection.
- **Controls** — keyboard, mouse (free-look + throttle wheel), joystick,
  gamepad, pedals axis mapping, and Android touch controls (virtual stick,
  throttle/rudder sliders, buttons) plus optional gyro tilt assist.
- **Audio** — synthesized engine/wind/servo/UI sounds; no audio assets.
- **Offline & persistent** — settings and flight saves in the platform
  app-data folder; no accounts, no network, no telemetry.

## Controls (summary)

Full list in-game under **Controls**. Essentials: `W/S/A/D` or arrows stick,
`Q/E` rudder, `PgUp/PgDn` throttle, `G` gear, `F`/`Shift+F` flaps, `Space`
parking brake, `1` autopilot, `2` autothrottle, `3` approach, `V` camera,
`7/8/9/0` batteries/ext-power/APU, `Z/X` engine start, `Esc` pause menu.

## Building

See [docs/BUILDING.md](docs/BUILDING.md). Short version:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/ariFS-simtest   # headless simulation tests
./build/ariFS           # fly
```

Platform installers:

- Windows: `packaging/windows/build-installer.ps1` → `dist/ariFS-Setup.exe`
- macOS: `bash packaging/macos/build-dmg.sh` → `dist/ariFS.dmg`
- Android: `cd packaging/android && ./gradlew assembleDebug` → `.apk`

## Project layout

```
src/sim/      physics + A320 systems + world/weather + saves (no dependencies)
src/render/   OpenGL renderer, terrain/airports, A320 model, cockpit displays
src/ui/       menus, HUD, touch controls, pause screen
src/input/    keyboard/mouse/joystick/gamepad/touch/gyro
src/audio/    synthesized engine/wind/UI audio (SDL stream)
src/app/      SDL window, main loop, session/camera management
packaging/    Windows/macOS/Android packaging projects
tools/        ariFS-simtest headless test suite
third_party/  Khronos GL headers + stb_truetype (fonts embedded at build time)
```

## License

MIT (see repository). SDL3 is fetched at build time (zlib). Embedded font:
DejaVu Sans (public domain / unmodified subset notice in
`src/render/font_data.hpp.license`).
