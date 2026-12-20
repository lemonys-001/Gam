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
  ECAM (ENG/FUEL/ELEC/HYD/GEAR pages), overhead panel, sidesticks and throttle
  levers that reflect the simulation state. Cold & dark startup is fully
  supported.
- **Interactive 3D cockpit controls** — every overhead toggle (BAT 1/2, EXT
  PWR, APU, ENG 1/2, LAND lights), the gear/flap/speedbrake levers, throttle
  quadrant, FCU speed/heading/altitude knobs, ECAM page button and the 3D MCDU
  are clickable, tappable and draggable (mouse or touch) and wired to the real
  systems. Full overlay MCDU (IDENT/INIT/F-PLN/PERF/NAV): enter fuel, ZFW,
  flex temperature, flap config for V-speeds, and a waypoint route the ND draws
  and the autopilot can steer. 3-tank fuel sequencing (centre first), reverser,
  electrical bus logic and hydraulic dependencies are all simulated.
- **10 cameras** — chase, captain, first officer, overhead panel, centre
  pedestal, main panel, external front/rear and both wings, with smooth
  transitions, drag-look, pinch zoom (cockpit views) and double-tap view reset.
- **Graphics presets** — Performance/Low/Medium/High/Ultra plus dedicated
  Android Performance/Balanced/High presets, with render scaling, MSAA, shadow
  mapping, LOD-style terrain streaming, GPU auto-detection and an adaptive
  quality governor that holds frame-time targets on phones.
- **Mobile (Android)** — forced landscape with immersive fullscreen, virtual
  sidestick/throttle/rudder plus gear/flap/brake/reverser/autopilot/MCDU/camera
  buttons, adjustable layout (drag the buttons) and opacity, persistence across
  launches.
- **Audio driven by state** — engine start/stop tones, starter motor, APU
  whine, wind, gear/flap transit sounds, switch clicks and master-warning
  alerts all follow the simulation.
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
