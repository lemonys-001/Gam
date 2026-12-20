// ariFS application entry point: SDL3 windowing + OpenGL context, game loop,
// flight-session management, camera work, settings/save application.
#include "../audio/audio.hpp"
#include "../input/input.hpp"
#include "../render/gl.hpp"
#include "../render/renderer.hpp"
#include "../render/text.hpp"
#include "../sim/aircraft.hpp"
#include "../sim/savegame.hpp"
#include "../ui/ui.hpp"
#include <SDL3/SDL.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>

using namespace arifs;

namespace {

double wrap360(double a) {
    a = std::fmod(a, 360.0);
    return a < 0 ? a + 360.0 : a;
}

std::string prefDir() {
    char* p = SDL_GetPrefPath("ariFS", "ariFS");
    std::string s = p ? p : "./.arifs";
    SDL_free(p);
    std::error_code ec;
    std::filesystem::create_directories(s, ec);
    return s;
}

struct SpawnCfg {
    int airport = 0;
    int mode = 0;  // 0 cold, 1 takeoff, 2 airborne
    std::string weatherId = "Clear";
    double tod = 10.0;
};

}  // namespace

static int arifsMain(int /*argc*/, char** /*argv*/) {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD | SDL_INIT_JOYSTICK | SDL_INIT_SENSOR) < 0) {
        std::fprintf(stderr, "[ariFS] SDL init failed: %s\n", SDL_GetError());
        return 1;
    }
#ifdef ARIFS_GLES
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
#endif
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 0);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    SDL_Window* window = SDL_CreateWindow("ariFS - Airbus A320 Flight Simulator", 1280, 800,
                                          SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_MAXIMIZED);
    if (!window) {
        std::fprintf(stderr, "[ariFS] window failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_GLContext gl = SDL_GL_CreateContext(window);
    if (!gl) {
        std::fprintf(stderr, "[ariFS] GL context failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_GL_SetSwapInterval(1);
#ifndef ARIFS_GLES
    if (!glLoadAll()) {
        std::fprintf(stderr, "[ariFS] failed to load OpenGL entry points\n");
        return 1;
    }
#endif
    if (!fonts().init()) {
        std::fprintf(stderr, "[ariFS] embedded font init failed\n");
        return 1;
    }

    std::string dir = prefDir();
    std::string settingsPath = dir + "/settings.txt";
    std::string savePath = dir + "/flight-save.txt";
    Settings settings;
    bool hadSettings = loadSettingsFile(settingsPath, settings);
    if (!hadSettings) {
#ifdef ARIFS_GLES
        const char* rend = (const char*)glGetString(GL_RENDERER);
#else
        const char* rend = (const char*)g_gl.GetString(GL_RENDERER);
#endif
        settings.graphicsPreset = Renderer::recommendedPreset(rend ? rend : "");
    }

    World world;
    Aircraft aircraft(world);
    aircraft.weather = weatherPreset(settings.lastWeatherId);
    aircraft.weather.timeOfDay = settings.timeOfDay;
    const AirportDef& homeAp = world.airports()[0];
    aircraft.spawnColdDark(homeAp);

    Renderer renderer;
    if (!renderer.init(world)) {
        std::fprintf(stderr, "[ariFS] renderer init failed\n");
        return 1;
    }
    renderer.setPreset(settings.graphicsPreset);

    Input input;
    input.init();
    input.setSettings(InputSettings{settings.sensitivity, settings.invertY, settings.deadzone, settings.gyroControl});

    Audio audio;
    audio.init();
    audio.setVolume((float)settings.volume);

    UI ui;
    ui.init(&input);
    ui.setAudio(&audio);
    ui.settings = settings;
    ui.setSetupFromSettings(settings, world);

    int winW = 1280, winH = 800;
    SDL_GetWindowSize(window, &winW, &winH);
    renderer.resize(winW, winH);
    ui.resize(winW, winH);

    enum class AppState { Menu, Flying };
    AppState state = AppState::Menu;
    bool paused = false;
    bool quit = false;
    // Camera modes: 0 chase, 1 captain, 2 first officer, 3 overhead,
    // 4 pedestal, 5 panel, 6 external front, 7 external rear, 8 wing L, 9 wing R.
    int camMode = 0;
    int prevCamMode = -1;
    Vec3 smoothLocalPos{0, 0, 0}, smoothLocalTgt{0, 0, 0};  // aircraft-local, for transitions
    bool smoothLocalInit = false;
    Vec3 lastCamPos{0, 0, 0}, lastCamTgt{0, 0, 0}, lastCamUp{0, 1, 0};
    double lastCamFov = 1.05;
    bool lastCamValid = false;
    double fovScale = 1.0;  // pinch zoom (1 = preset)
    // Cockpit pointer interaction state
    bool ptrDown = false;
    double ptrDownX = 0, ptrDownY = 0, ptrLastX = 0, ptrLastY = 0, ptrStartT = 0;
    double lastEmptyTapT = -1e9;
    double prevPinchDist = 0;
    CockpitHotspotId ptrHit = CockpitHotspotId::None;
    CockpitHotspotId ptrDragging = CockpitHotspotId::None;
    bool seatLeft = true;
    bool landingLights = false;
    double lookYaw = 0, lookPitch = 0;
    Vec3 chasePos = aircraft.model().state.pos + Vec3{-40, 6, 0};
    double simAcc = 0;
    double fpsEma = 60;
    // Render interpolation: physics runs at fixed 120 Hz; the renderer draws
    // between the previous and current physics states for smooth motion at
    // any display refresh / frame rate.
    Vec3 prevPos = aircraft.model().state.pos;
    Quat prevQuat = aircraft.model().state.quat;
    Vec3 interpPos = prevPos;
    Quat interpQuat = prevQuat;
    // Adaptive resolution governor state (mobile GPUs are fragment-bound).
    double govTimer = 0;
    double dynAbs = renderer.presetInfo().renderScale;
    bool prevMasterWarning = false;
    SpawnCfg lastCfg;
    auto applySpawn = [&](int aptIdx, int mode, const std::string& wxId, double tod) {
        aptIdx = std::max(0, std::min(aptIdx, (int)world.airports().size() - 1));
        const AirportDef& ap = world.airports()[aptIdx];
        aircraft.weather = weatherPreset(wxId);
        aircraft.weather.timeOfDay = tod;
        if (mode == 0) aircraft.spawnColdDark(ap);
        else if (mode == 1) aircraft.spawnTakeoff(ap);
        else aircraft.spawnAirborne(ap, 300.0, 74.0, ap.runwayHeadingDeg, 12000.0, 4600.0);
        ControlInput& c = input.mutableControls();
        c.throttle = 0;
        c.speedbrake = 0;
        c.brake = 0;
        c.gearDownCmd = true;
        c.flapLever = (mode == 0 ? 0 : (mode == 1 ? 1 : 3));
        c.parkingBrake = (mode == 0);
        c.autobrake = false;
        lastCfg = SpawnCfg{aptIdx, mode, wxId, tod};
        const FlightModel& fm = aircraft.model();
        chasePos = fm.state.pos + fm.state.quat.rotate({-36, 0, -8});
        lookYaw = lookPitch = 0;
        landingLights = false;
        paused = false;
    };
    applySpawn(0, 0, settings.lastWeatherId, settings.timeOfDay);
    state = AppState::Menu;
    ui.setScreen(UiScreen::Menu);

    using Clock = std::chrono::steady_clock;
    auto lastT = Clock::now();
    double elapsed = 0;
    const ControlInput zeroInput;

    while (!quit) {
        auto nowT = Clock::now();
        double frameDt = std::max(0.001, std::min(0.1, std::chrono::duration<double>(nowT - lastT).count()));
        lastT = nowT;
        elapsed += frameDt;
        fpsEma = fpsEma * 0.92 + (1.0 / std::max(1e-4, frameDt)) * 0.08;

        // ---- adaptive resolution governor: bias the FBO scale toward the
        // preset's frame-time target (only between a floor and the preset
        // cap). Periodically re-evaluated; cheap and self-correcting.
        govTimer += frameDt;
        if (govTimer > 0.6 && state == AppState::Flying) {
            govTimer = 0;
            static const double kTargetMs[8] = {33, 26, 22, 17, 17, 33, 26, 17};
            double targetMs = kTargetMs[std::max(0, std::min(7, renderer.presetIndex()))];
            double emaMs = 1000.0 / std::max(1.0, fpsEma);
            double cap = renderer.presetInfo().renderScale;
            double want = dynAbs;
            if (emaMs > targetMs * 1.12) want = dynAbs * 0.88;
            else if (emaMs < targetMs * 0.78) want = dynAbs * 1.06;
            want = std::max(0.32, std::min(cap, want));
            if (std::abs(want - dynAbs) > cap * 0.015) {
                dynAbs = want;
                renderer.setRenderScaleAbs(dynAbs);
            }
        }

        if (!input.poll()) break;

        int nw = winW, nh = winH;
        SDL_GetWindowSize(window, &nw, &nh);
        if (nw != winW || nh != winH) {
            winW = nw; winH = nh;
            renderer.resize(winW, winH);
            ui.resize(winW, winH);
        }

        A320Systems& sys = aircraft.systems();
        ControlInput& cmd = input.mutableControls();

        // ---- discrete actions (flight only, except pause toggle)
        if (state == AppState::Flying) {
            if (input.pressed(UiAction::Gear)) cmd.gearDownCmd = !cmd.gearDownCmd;
            if (input.pressed(UiAction::FlapDown)) cmd.flapLever = std::min(4, cmd.flapLever + 1);
            if (input.pressed(UiAction::FlapUp)) cmd.flapLever = std::max(0, cmd.flapLever - 1);
            if (input.pressed(UiAction::Autobrake)) cmd.autobrake = !cmd.autobrake;
            if (input.pressed(UiAction::APMaster)) sys.ap.master = !sys.ap.master;
            if (input.pressed(UiAction::ATH)) sys.athActive = !sys.athActive;
            if (input.pressed(UiAction::APP)) {
                sys.ap.appMode = !sys.ap.appMode;
                sys.ap.appArmed = true;
            }
            if (input.pressed(UiAction::HDGMode)) { sys.ap.hdgMode = true; sys.ap.altHold = false; sys.ap.vsMode = false; }
            if (input.pressed(UiAction::ALTMode)) { sys.ap.altHold = true; sys.ap.hdgMode = false; sys.ap.vsMode = false; }
            if (input.pressed(UiAction::VSMode)) { sys.ap.vsMode = true; sys.ap.hdgMode = false; sys.ap.altHold = false; }
            if (input.pressed(UiAction::HdgPlus)) sys.ap.hdgSelDeg = wrap360(sys.ap.hdgSelDeg + 5.0);
            if (input.pressed(UiAction::HdgMinus)) sys.ap.hdgSelDeg = wrap360(sys.ap.hdgSelDeg - 5.0);
            if (input.pressed(UiAction::AltPlus)) {
                if (sys.ap.vsMode) sys.ap.vsSelFpm = std::min(6000.0, sys.ap.vsSelFpm + 100.0);
                else sys.ap.altSelFt = std::min(45000.0, sys.ap.altSelFt + 500.0);
            }
            if (input.pressed(UiAction::AltMinus)) {
                if (sys.ap.vsMode) sys.ap.vsSelFpm = std::max(-6000.0, sys.ap.vsSelFpm - 100.0);
                else sys.ap.altSelFt = std::max(0.0, sys.ap.altSelFt - 500.0);
            }
            if (input.pressed(UiAction::CameraNext)) { camMode = (camMode + 1) % 10; lookYaw = lookPitch = 0; fovScale = 1.0; }
            if (input.pressed(UiAction::CameraPrev)) { camMode = (camMode + 9) % 10; lookYaw = lookPitch = 0; fovScale = 1.0; }
            if (input.pressed(UiAction::SeatToggle)) {
                seatLeft = !seatLeft;
                camMode = seatLeft ? 1 : 2;
                lookYaw = lookPitch = 0;
            }
            if (input.pressed(UiAction::ReverserToggle)) { cmd.reverser = !cmd.reverser; audio.click(); }
            if (input.pressed(UiAction::McduToggle)) {
                if (ui.screen() == UiScreen::Mcdu) ui.setScreen(UiScreen::Flight);
                else ui.setScreen(UiScreen::Mcdu);
                audio.click();
            }
            if (input.pressed(UiAction::LandingLights)) landingLights = !landingLights;
            if (input.pressed(UiAction::Battery1)) sys.setBattery(0, !sys.bat1);
            if (input.pressed(UiAction::Battery2)) sys.setBattery(1, !sys.bat2);
            if (input.pressed(UiAction::ExtPower)) sys.setExternalPower(!sys.extPower);
            if (input.pressed(UiAction::APU)) {
                if (sys.apuRunning) sys.stopAPU(); else { sys.startAPU(); audio.starter(); }
            }
            if (input.pressed(UiAction::Engine1Start)) {
                if (sys.engines[0].running()) sys.stopEngine(0); else { sys.startEngine(0); audio.starter(); }
            }
            if (input.pressed(UiAction::Engine2Start)) {
                if (sys.engines[1].running()) sys.stopEngine(1); else { sys.startEngine(1); audio.starter(); }
            }
            if (input.pressed(UiAction::TimeNext)) aircraft.weather.timeOfDay = std::fmod(aircraft.weather.timeOfDay + 1.0 + 24.0, 24.0);
            if (input.pressed(UiAction::TimePrev)) aircraft.weather.timeOfDay = std::fmod(aircraft.weather.timeOfDay - 1.0 + 24.0, 24.0);
            if (input.pressed(UiAction::SaveQuick)) {
                if (saveFlightFile(savePath, aircraft, "Quick Save")) audio.beepInfo();
            }
            if (input.pressed(UiAction::LoadQuick)) {
                if (loadFlightFile(savePath, aircraft)) { camMode = 0; chasePos = aircraft.model().state.pos + aircraft.model().state.quat.rotate({-36, 0, -8}); audio.beepInfo(); }
            }
            if (input.pressed(UiAction::ResetFlight)) applySpawn(lastCfg.airport, lastCfg.mode, lastCfg.weatherId, lastCfg.tod);
            if (input.pressed(UiAction::Pause)) {
                paused = !paused;
                ui.setScreen(paused ? UiScreen::Pause : UiScreen::Flight);
            }
        } else {
            // menu: allow pause action to do nothing; consume edges to avoid leaks into flight
            (void)input.pressed(UiAction::Pause);
        }

        // ---- cockpit hotspot interaction (tap / drag / pinch-to-zoom) ----
        {
            auto raycastHotspot = [&](double px, double py) -> CockpitHotspotId {
                if (!lastCamValid) return CockpitHotspotId::None;
                Vec3 fwd = (lastCamTgt - lastCamPos).normalized();
                Vec3 right = fwd.cross(lastCamUp).normalized();
                Vec3 up2 = right.cross(fwd);
                double aspect = (double)std::max(1, winW) / (double)std::max(1, winH);
                double ndcX = (px / std::max(1, winW)) * 2.0 - 1.0;
                double ndcY = 1.0 - (py / std::max(1, winH)) * 2.0;
                double th = std::tan(0.5 * lastCamFov * fovScale);
                Vec3 dir = (fwd + right * (ndcX * th * aspect) + up2 * (ndcY * th)).normalized();
                CockpitHotspotId best = CockpitHotspotId::None;
                double bestT = 1e18;
                for (const auto& hs : renderer.cockpitHotspots()) {
                    Vec3 c = interpPos + interpQuat.rotate(hs.center);
                    Vec3 oc = c - lastCamPos;
                    double tca = oc.dot(dir);
                    if (tca < 0.1) continue;
                    double d2 = oc.dot(oc) - tca * tca;
                    double r = hs.radius * (1.0 + tca * 0.015);
                    if (d2 > r * r) continue;
                    if (tca < bestT) { bestT = tca; best = hs.id; }
                }
                return best;
            };
            auto activateHotspot = [&](CockpitHotspotId id) {
                switch (id) {
                    case CockpitHotspotId::Bat1: sys.setBattery(0, !sys.bat1); break;
                    case CockpitHotspotId::Bat2: sys.setBattery(1, !sys.bat2); break;
                    case CockpitHotspotId::ExtPwr: sys.setExternalPower(!sys.extPower); break;
                    case CockpitHotspotId::Apu:
                        if (sys.apuRunning) sys.stopAPU(); else { sys.startAPU(); audio.starter(); }
                        break;
                    case CockpitHotspotId::Eng1:
                        if (sys.engines[0].running() || sys.engines[0].mode == EngineState::Mode::Starting) sys.stopEngine(0);
                        else { sys.startEngine(0); audio.starter(); }
                        break;
                    case CockpitHotspotId::Eng2:
                        if (sys.engines[1].running() || sys.engines[1].mode == EngineState::Mode::Starting) sys.stopEngine(1);
                        else { sys.startEngine(1); audio.starter(); }
                        break;
                    case CockpitHotspotId::LandLights: landingLights = !landingLights; break;
                    case CockpitHotspotId::GearLever: cmd.gearDownCmd = !cmd.gearDownCmd; break;
                    case CockpitHotspotId::FlapLever: cmd.flapLever = (cmd.flapLever + 1) % 5; break;
                    case CockpitHotspotId::SpeedbrakeLever: cmd.speedbrake = cmd.speedbrake > 0.5 ? 0.0 : 1.0; break;
                    case CockpitHotspotId::EcamlPage: sys.ecamLowerPage = (sys.ecamLowerPage + 1) % 4; break;
                    case CockpitHotspotId::Mcdu: ui.setScreen(UiScreen::Mcdu); break;
                    default: break;
                }
                audio.click();
            };
            bool interactOk = state == AppState::Flying && !paused && ui.screen() == UiScreen::Flight;
            // Primary pointer: mouse, else first active touch finger.
            double px = -1, py = -1;
            bool pDown = false;
            int touchCount = 0;
            double pinchD = 0;
            {
                const FingerState* f0 = nullptr;
                const FingerState* f1 = nullptr;
                for (const auto& f : input.fingers) {
                    if (!f.down) continue;
                    touchCount++;
                    if (!f0) f0 = &f;
                    else if (!f1) f1 = &f;
                }
                // NB: Input fingers are normalized 0..1; mouse is in pixels.
                if (touchCount >= 2 && f0 && f1)
                    pinchD = std::hypot(((double)f0->x - f1->x) * winW, ((double)f0->y - f1->y) * winH);
                if (input.mouseDown) { px = input.mouseX; py = input.mouseY; pDown = true; }
                else if (f0) { px = f0->x * winW; py = f0->y * winH; pDown = true; }
            }
            bool downEdge = pDown && !ptrDown;
            bool upEdge = !pDown && ptrDown;
            if (downEdge) {
                ptrDownX = px; ptrDownY = py; ptrLastX = px; ptrLastY = py;
                ptrStartT = elapsed;
                ptrHit = interactOk ? raycastHotspot(px, py) : CockpitHotspotId::None;
                ptrDragging = (ptrHit == CockpitHotspotId::Throttle || ptrHit == CockpitHotspotId::FcuSpd ||
                               ptrHit == CockpitHotspotId::FcuHdg || ptrHit == CockpitHotspotId::FcuAlt)
                                  ? ptrHit : CockpitHotspotId::None;
            }
            if (pDown && ptrDragging != CockpitHotspotId::None && interactOk) {
                double dx = px - ptrLastX, dy = py - ptrLastY;
                switch (ptrDragging) {
                    case CockpitHotspotId::Throttle:
                        cmd.throttle = std::max(0.0, std::min(1.0, cmd.throttle - dy * 0.0035));
                        break;
                    case CockpitHotspotId::FcuHdg:
                        sys.ap.hdgSelDeg = wrap360(sys.ap.hdgSelDeg + dx * 0.06);
                        break;
                    case CockpitHotspotId::FcuAlt:
                        sys.ap.altSelFt = std::max(0.0, std::min(45000.0, sys.ap.altSelFt - dy * 3.0));
                        break;
                    case CockpitHotspotId::FcuSpd:
                        sys.ap.spdSelKt = std::max(0.0, std::min(399.0, sys.ap.spdSelKt - dy * 0.12));
                        break;
                    default: break;
                }
            }
            if (upEdge) {
                if (ptrDragging == CockpitHotspotId::FcuAlt)
                    sys.ap.altSelFt = std::round(sys.ap.altSelFt / 100.0) * 100.0;
                if (ptrDragging == CockpitHotspotId::FcuSpd)
                    sys.ap.spdSelKt = std::round(sys.ap.spdSelKt);
                double moved = std::hypot(ptrLastX - ptrDownX, ptrLastY - ptrDownY);
                double held = elapsed - ptrStartT;
                if (interactOk && moved < 18.0 && held < 0.45) {
                    if (ptrHit != CockpitHotspotId::None &&
                        ptrHit != CockpitHotspotId::Throttle && ptrHit != CockpitHotspotId::FcuSpd &&
                        ptrHit != CockpitHotspotId::FcuHdg && ptrHit != CockpitHotspotId::FcuAlt) {
                        activateHotspot(ptrHit);
                        lastEmptyTapT = -1e9;
                    } else if (ptrHit == CockpitHotspotId::None) {
                        if (elapsed - lastEmptyTapT < 0.35) {  // double-tap empty space: reset view
                            lookYaw = lookPitch = 0;
                            fovScale = 1.0;
                            lastEmptyTapT = -1e9;
                        } else {
                            lastEmptyTapT = elapsed;
                        }
                    }
                }
                ptrDragging = CockpitHotspotId::None;
                ptrHit = CockpitHotspotId::None;
            }
            // Pinch-to-zoom (two fingers, interior cameras)
            if (interactOk && pinchD > 0 && camMode >= 1 && camMode <= 5) {
                if (prevPinchDist > 0 && pinchD > 1)
                    fovScale = std::max(0.55, std::min(1.5, fovScale * prevPinchDist / pinchD));
                prevPinchDist = pinchD;
            } else {
                prevPinchDist = 0;
            }
            if (pDown) { ptrLastX = px; ptrLastY = py; }
            ptrDown = pDown;
            if (!interactOk) { ptrDragging = CockpitHotspotId::None; ptrHit = CockpitHotspotId::None; }
        }

        // ---- simulation (fixed 120 Hz steps)
        if (!paused) {
            const FlightState& stNow = aircraft.model().state;
            prevPos = stNow.pos;
            prevQuat = stNow.quat;
            simAcc += frameDt;
            const double h = 1.0 / 120.0;
            int steps = 0;
            const ControlInput& useIn = (state == AppState::Flying) ? input.controls() : zeroInput;
            while (simAcc >= h && steps < 24) {
                aircraft.step(h, useIn);
                simAcc -= h;
                steps++;
            }
            if (steps >= 24) simAcc = 0;
            // Interpolate render transform between physics steps.
            const FlightState& stNew = aircraft.model().state;
            double alpha = std::max(0.0, std::min(1.0, simAcc / h));
            if ((stNew.pos - prevPos).length() > 400.0) {
                prevPos = stNew.pos;  // teleport (spawn/load): snap, don't swoop
                prevQuat = stNew.quat;
            }
            interpPos = prevPos + (stNew.pos - prevPos) * alpha;
            interpQuat = Quat::slerp(prevQuat, stNew.quat, alpha);
            // world clock: 1 game-hour per real minute
            aircraft.weather.timeOfDay = std::fmod(aircraft.weather.timeOfDay + frameDt / 60.0, 24.0);
            if (aircraft.weather.timeOfDay < 0) aircraft.weather.timeOfDay += 24.0;
        }

        // ---- camera
        // Modes: 0 chase, 1 captain, 2 first officer, 3 overhead, 4 pedestal,
        // 5 panel, 6 external front, 7 external rear, 8 left wing, 9 right wing.
        // Non-chase modes compute desired positions in aircraft-local space and
        // damp toward them (smooth transitions that track the aircraft rigidly).
        CameraFrame cam;
        cam.fovRad = 1.05;
        const FlightModel& fm = aircraft.model();
        Vec3 acPos = interpPos;
        Quat q = interpQuat;
        Vec3 shake{0, 0, 0};
        bool lookDragFree = ptrDragging == CockpitHotspotId::None;
        auto updLook = [&](double sens) {
            if (!lookDragFree) return;
            float dxPix = input.lookDX, dyPix = input.lookDY;
            lookYaw = std::max(-2.7, std::min(2.7, lookYaw + dxPix * sens));
            lookPitch = std::max(-1.25, std::min(1.15, lookPitch - dyPix * sens));
        };
        auto lookDir = [&](double baseYaw, double basePitch) {
            double dy = lookYaw + baseYaw, dp = lookPitch + basePitch;
            return Vec3{(float)(std::cos(dp) * std::cos(dy)), (float)(std::cos(dp) * std::sin(dy)),
                        (float)(-std::sin(dp))};
        };
        if (state == AppState::Menu) {
            double a = elapsed * 0.07;
            Vec3 center = acPos + Vec3{0, 1.0, 0};
            cam.pos = center + Vec3{std::cos(a) * 46.0, 9.0 + std::sin(elapsed * 0.11) * 2.5, std::sin(a) * 46.0};
            cam.target = center;
            cam.up = {0, 1, 0};
            cam.fovRad = 0.95;
            smoothLocalInit = false;
        } else if (camMode >= 1 && camMode <= 5) {
            // Cockpit family
            updLook(0.0035);
            Vec3 eyeLocal;
            double basePitch = -0.05;
            switch (camMode) {
                case 1: eyeLocal = {15.9f, seatLeft ? -0.55f : 0.55f, -0.85f}; break;
                case 2: eyeLocal = {15.9f, 0.55f, -0.85f}; break;
                case 3: eyeLocal = {14.30f, 0, -0.55f}; basePitch = 0.82; break;
                case 4: eyeLocal = {14.15f, 0, 0.15f}; basePitch = -0.55; break;
                default: eyeLocal = {14.65f, 0, -0.50f}; basePitch = 0.10; break;
            }
            Vec3 dirBody = lookDir(0.0, basePitch);
            Vec3 wantPosL = eyeLocal;
            Vec3 wantTgtL = eyeLocal + dirBody * 12.0;
            if (!smoothLocalInit) {
                smoothLocalPos = wantPosL;
                smoothLocalTgt = wantTgtL;
                smoothLocalInit = true;
            } else if (camMode != prevCamMode && lastCamValid) {
                // glide from wherever the previous camera was (aircraft-local)
                smoothLocalPos = q.rotateInv(lastCamPos - acPos);
                smoothLocalTgt = q.rotateInv(lastCamTgt - acPos);
            }
            double k = 1.0 - std::exp(-7.0 * frameDt);
            smoothLocalPos = smoothLocalPos + (wantPosL - smoothLocalPos) * k;
            smoothLocalTgt = smoothLocalTgt + (wantTgtL - smoothLocalTgt) * k;
            double thr = input.controls().throttle;
            double n1 = (sys.engines[0].n1 + sys.engines[1].n1) * 0.5;
            double amp = 0.0022 + n1 * 0.00006 + (fm.tm.onGround && fm.tm.groundSpeedMs > 1 ? 0.0025 : 0.0);
            Vec3 shLocal{std::sin(elapsed * 47.0) * amp, std::sin(elapsed * 39.0 + 1.7) * amp, std::sin(elapsed * 53.0 + 0.6) * amp * 0.7};
            shake = q.rotate(shLocal);
            cam.pos = acPos + q.rotate(smoothLocalPos);
            cam.target = acPos + q.rotate(smoothLocalTgt) + shake;
            cam.up = q.rotate({0, 0, -1});
            cam.fovRad = camMode == 5 ? 1.0 : 1.12;
        } else if (camMode == 8 || camMode == 9) {
            // Wing-mounted cameras: look around from the wing root/tip area
            updLook(0.0035);
            Vec3 eyeLocal = camMode == 8 ? Vec3{-0.5f, -15.5f, -0.6f} : Vec3{-0.5f, 15.5f, -0.6f};
            Vec3 dirBody = lookDir(0.0, -0.03);
            Vec3 wantPosL = eyeLocal;
            Vec3 wantTgtL = eyeLocal + dirBody * 30.0;
            if (!smoothLocalInit) {
                smoothLocalPos = wantPosL;
                smoothLocalTgt = wantTgtL;
                smoothLocalInit = true;
            } else if (camMode != prevCamMode && lastCamValid) {
                // glide from wherever the previous camera was (aircraft-local)
                smoothLocalPos = q.rotateInv(lastCamPos - acPos);
                smoothLocalTgt = q.rotateInv(lastCamTgt - acPos);
            }
            double k = 1.0 - std::exp(-7.0 * frameDt);
            smoothLocalPos = smoothLocalPos + (wantPosL - smoothLocalPos) * k;
            smoothLocalTgt = smoothLocalTgt + (wantTgtL - smoothLocalTgt) * k;
            cam.pos = acPos + q.rotate(smoothLocalPos);
            cam.target = acPos + q.rotate(smoothLocalTgt);
            cam.up = q.rotate({0, 0, -1});
            cam.fovRad = 1.15;
        } else if (camMode == 6 || camMode == 7) {
            // External front/rear orbit (drag to orbit around the aircraft)
            updLook(0.004);
            double az = (camMode == 6 ? 0.0 : kPi) + lookYaw;
            double el = std::max(-0.4, std::min(0.95, 0.14 + lookPitch));
            double R = camMode == 6 ? 44.0 : 48.0;
            Vec3 wantPosL{(float)(std::cos(el) * std::cos(az) * R), (float)(std::cos(el) * std::sin(az) * R),
                          (float)(-std::sin(el) * R)};
            Vec3 wantTgtL{6.0f, 0, -0.5f};
            if (!smoothLocalInit) {
                smoothLocalPos = wantPosL;
                smoothLocalTgt = wantTgtL;
                smoothLocalInit = true;
            } else if (camMode != prevCamMode && lastCamValid) {
                // glide from wherever the previous camera was (aircraft-local)
                smoothLocalPos = q.rotateInv(lastCamPos - acPos);
                smoothLocalTgt = q.rotateInv(lastCamTgt - acPos);
            }
            double k = 1.0 - std::exp(-7.0 * frameDt);
            smoothLocalPos = smoothLocalPos + (wantPosL - smoothLocalPos) * k;
            smoothLocalTgt = smoothLocalTgt + (wantTgtL - smoothLocalTgt) * k;
            cam.pos = acPos + q.rotate(smoothLocalPos);
            cam.target = acPos + q.rotate(smoothLocalTgt);
            Vec3 acUp = q.rotate({0, 0, -1});
            cam.up = acUp.dot({0, 1, 0}) > 0.25 ? Vec3{0, 1, 0} : acUp;
            cam.fovRad = 1.0;
        } else {
            // chase with look-offset orbit blend
            float dxPix = input.lookDX, dyPix = input.lookDY;
            if (lookDragFree) {
                lookYaw = std::max(-2.4, std::min(2.4, lookYaw + dxPix * 0.004));
                lookPitch = std::max(-1.1, std::min(1.3, lookPitch - dyPix * 0.004));
            }
            double decay = std::exp(-0.55 * frameDt);
            lookYaw *= decay; lookPitch *= decay;
            Vec3 offBody{-36.0, 0, -8.0};
            double cy = std::cos(lookYaw), sy = std::sin(lookYaw);
            Vec3 base = offBody;
            double rx = base.x * cy - base.y * sy;
            double ry = base.x * sy + base.y * cy;
            double rz = base.z - lookPitch * 18.0;
            Vec3 desired = acPos + q.rotate({(float)rx, (float)ry, (float)rz});
            double k = 1.0 - std::exp(-3.2 * frameDt);
            chasePos = chasePos * (1.0 - k) + desired * k;
            cam.pos = chasePos;
            cam.target = acPos + q.rotate({12.0f, 0, -1.0f});
            Vec3 acUp = q.rotate({0, 0, -1});
            cam.up = acUp.dot({0, 1, 0}) > 0.25 ? Vec3{0, 1, 0} : acUp;
            smoothLocalInit = false;
        }
        prevCamMode = camMode;
        lastCamPos = cam.pos;
        lastCamTgt = cam.target;
        lastCamUp = cam.up;
        lastCamFov = cam.fovRad;
        lastCamValid = true;
        cam.fovRad *= fovScale;

        // ---- render scene
        SceneView view;
        view.aircraft = &aircraft;
        view.world = &world;
        view.weather = &aircraft.weather;
        view.camera = cam;
        view.cockpitView = (state == AppState::Flying && camMode >= 1 && camMode <= 5);
        view.shake = shake;
        view.pilotInput = &input.controls();
        view.forceLandingLights = landingLights;
        view.useRenderPos = true;
        view.renderPos = interpPos;
        view.renderQuat = interpQuat;
        renderer.render(view);

        // ---- UI
        UiFrameData fd;
        fd.tm = &fm.tm;
        fd.sys = &sys;
        fd.wx = &aircraft.weather;
        fd.world = &world;
        fd.altFt = fm.state.pos.y * 3.28084;
        fd.fps = (float)fpsEma;
        fd.throttle = input.controls().throttle;
        fd.cameraMode = camMode;
        fd.landingLights = landingLights;
        fd.inFlight = (state == AppState::Flying);
        {
            std::error_code ec;
            fd.hasSave = std::filesystem::exists(savePath, ec);
            if (fd.hasSave && (ui.screen() == UiScreen::Menu || ui.screen() == UiScreen::Pause)) {
                std::string label, when;
                if (flightFileLabel(savePath, label, when)) fd.saveLabel = label + " · " + when;
            }
        }
        UiActionsOut act = ui.frame(fd, renderer);

        // settings application/persistence
        if (act.autoPreset) {
#ifdef ARIFS_GLES
            const char* rend = (const char*)glGetString(GL_RENDERER);
#else
            const char* rend = (const char*)g_gl.GetString(GL_RENDERER);
#endif
            ui.settings.graphicsPreset = Renderer::recommendedPreset(rend ? rend : "");
            settings = ui.settings;
            renderer.setPreset(settings.graphicsPreset);
            dynAbs = renderer.presetInfo().renderScale;
            settings.renderScale = renderer.presetInfo().renderScale;
            settings.shadows = renderer.presetInfo().shadowSize > 0;
            saveSettingsFile(settingsPath, settings);
            audio.beepInfo();
        }
        if (ui.settingsDirty()) {
            ui.clearSettingsDirty();
            settings = ui.settings;
            settings.renderScale = renderer.presetInfo().renderScale;
            settings.shadows = renderer.presetInfo().shadowSize > 0;
            saveSettingsFile(settingsPath, settings);
            input.setSettings(InputSettings{settings.sensitivity, settings.invertY, settings.deadzone, settings.gyroControl});
            audio.setVolume((float)settings.volume);
            if (settings.graphicsPreset != renderer.presetIndex()) {
                renderer.setPreset(settings.graphicsPreset);
                dynAbs = renderer.presetInfo().renderScale;
            }
        }

        // ---- UI actions
        if (act.quitApp) quit = true;
        if (act.startFlight) {
            applySpawn(act.startAirport, act.startMode, act.weatherId, act.timeOfDay);
            state = AppState::Flying;
            camMode = (act.startMode == 0) ? 1 : 0;
            ui.setScreen(UiScreen::Flight);
            settings.lastAirportIcao = world.airports()[std::max(0, std::min(act.startAirport, (int)world.airports().size() - 1))].icao;
            settings.lastWeatherId = act.weatherId;
            settings.timeOfDay = act.timeOfDay;
            ui.settings.lastAirportIcao = settings.lastAirportIcao;
            ui.settings.lastWeatherId = settings.lastWeatherId;
            ui.settings.timeOfDay = settings.timeOfDay;
            saveSettingsFile(settingsPath, settings);
            audio.beepInfo();
        }
        if (act.resume) { paused = false; ui.setScreen(UiScreen::Flight); }
        if (act.openMcdu) { ui.setScreen(UiScreen::Mcdu); audio.click(); }
        if (act.closeMcdu) { ui.setScreen(UiScreen::Flight); audio.click(); }
        if (act.mcduPage >= 0) {
            sys.fms.page = (A320Systems::FmsState::Page)act.mcduPage;
            sys.fms.scratchError = false;
            audio.click();
        }
        if (!act.mcduInput.empty()) {
            for (char ch : act.mcduInput)
                if (sys.fms.scratch.size() < 20) sys.fms.scratch.push_back(ch);
            sys.fms.scratchError = false;
        }
        if (act.mcduExec) { sys.fmsExec(world); audio.click(); }
        if (act.mcduDel) { if (!sys.fms.scratch.empty()) sys.fms.scratch.pop_back(); sys.fms.scratchError = false; }
        if (act.mcduClr) { sys.fms.scratch.clear(); sys.fms.scratchError = false; }
        if (act.saveFlight) {
            if (saveFlightFile(savePath, aircraft, "Manual Save")) audio.beepInfo();
        }
        if (act.loadFlight) {
            if (loadFlightFile(savePath, aircraft)) {
                state = AppState::Flying;
                paused = false;
                camMode = 0;
                const FlightModel& fm2 = aircraft.model();
                chasePos = fm2.state.pos + fm2.state.quat.rotate({-36, 0, -8});
                ui.setScreen(UiScreen::Flight);
                audio.beepInfo();
            }
        }
        if (act.restartFlight) {
            applySpawn(lastCfg.airport, lastCfg.mode, lastCfg.weatherId, lastCfg.tod);
            ui.setScreen(UiScreen::Flight);
        }
        if (act.toMenu) {
            state = AppState::Menu;
            paused = false;
            ui.setScreen(UiScreen::Menu);
            applySpawn(lastCfg.airport, 0, settings.lastWeatherId, settings.timeOfDay);
        }
        if (act.failKind >= 0) {
            sys.injectFailure((FailKind)act.failKind);
            audio.beepWarn();
        }
        if (act.clearFailures) sys.clearFailures();
        if (!act.newWeatherId.empty()) {
            double tod = aircraft.weather.timeOfDay;
            aircraft.weather = weatherPreset(act.newWeatherId);
            aircraft.weather.timeOfDay = tod;
        }
        if (act.newTimeOfDay >= 0) aircraft.weather.timeOfDay = act.newTimeOfDay;

        // ---- audio
        audio.update(frameDt, fm.tm, sys, input.controls().throttle);
        if (sys.masterWarning && !prevMasterWarning) audio.beepWarn();
        prevMasterWarning = sys.masterWarning;

        SDL_GL_SwapWindow(window);
    }

    // persist current selections on exit
    settings.lastWeatherId = ui.settings.lastWeatherId;
    settings.timeOfDay = aircraft.weather.timeOfDay;
    saveSettingsFile(settingsPath, settings);

    audio.shutdown();
    input.shutdown();
    renderer.shutdown();
    SDL_GL_DestroyContext(gl);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}

#ifdef __ANDROID__
extern "C" int SDL_main(int argc, char** argv) { return arifsMain(argc, argv); }
#else
int main(int argc, char** argv) { return arifsMain(argc, argv); }

#ifdef _WIN32
// The WIN32 executable subsystem expects WinMain; SDL3 no longer ships an
// SDL3main library, so forward to our entry point (argc/argv are unused).
#  include <windows.h>
extern "C" int WINAPI WinMain(HINSTANCE /*hInstance*/, HINSTANCE /*hPrevInstance*/,
                              LPSTR /*lpCmdLine*/, int /*nShowCmd*/) {
    return arifsMain(0, nullptr);
}
#endif
#endif
