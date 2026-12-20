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
    int camMode = 0;  // 0 chase, 1 cockpit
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
            if (input.pressed(UiAction::CameraNext)) { camMode = 1 - camMode; lookYaw = lookPitch = 0; }
            if (input.pressed(UiAction::CameraPrev)) { camMode = 1 - camMode; lookYaw = lookPitch = 0; }
            if (input.pressed(UiAction::SeatToggle)) { seatLeft = !seatLeft; lookYaw = lookPitch = 0; }
            if (input.pressed(UiAction::LandingLights)) landingLights = !landingLights;
            if (input.pressed(UiAction::Battery1)) sys.setBattery(0, !sys.bat1);
            if (input.pressed(UiAction::Battery2)) sys.setBattery(1, !sys.bat2);
            if (input.pressed(UiAction::ExtPower)) sys.setExternalPower(!sys.extPower);
            if (input.pressed(UiAction::APU)) {
                if (sys.apuRunning) sys.stopAPU(); else sys.startAPU();
            }
            if (input.pressed(UiAction::Engine1Start)) {
                if (sys.engines[0].running()) sys.stopEngine(0); else sys.startEngine(0);
            }
            if (input.pressed(UiAction::Engine2Start)) {
                if (sys.engines[1].running()) sys.stopEngine(1); else sys.startEngine(1);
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
        CameraFrame cam;
        cam.fovRad = 1.05;
        const FlightModel& fm = aircraft.model();
        Vec3 acPos = interpPos;
        Quat q = interpQuat;
        Vec3 shake{0, 0, 0};
        if (state == AppState::Menu) {
            double a = elapsed * 0.07;
            Vec3 center = acPos + Vec3{0, 1.0, 0};
            cam.pos = center + Vec3{std::cos(a) * 46.0, 9.0 + std::sin(elapsed * 0.11) * 2.5, std::sin(a) * 46.0};
            cam.target = center;
            cam.up = {0, 1, 0};
            cam.fovRad = 0.95;
        } else if (camMode == 1) {
            // cockpit
            float dxPix = input.lookDX, dyPix = input.lookDY;
            lookYaw = std::max(-2.7, std::min(2.7, lookYaw + dxPix * 0.0035));
            lookPitch = std::max(-1.25, std::min(1.0, lookPitch - dyPix * 0.0035));
            double dirYaw = lookYaw, dirPitch = lookPitch - 0.05;
            Vec3 eyeLocal{15.9f, seatLeft ? -0.55f : 0.55f, -0.85f};
            Vec3 eye = acPos + q.rotate(eyeLocal);
            double thr = input.controls().throttle;
            double n1 = (sys.engines[0].n1 + sys.engines[1].n1) * 0.5;
            double amp = 0.0022 + n1 * 0.00006 + (fm.tm.onGround && fm.tm.groundSpeedMs > 1 ? 0.0025 : 0.0);
            Vec3 shLocal{std::sin(elapsed * 47.0) * amp, std::sin(elapsed * 39.0 + 1.7) * amp, std::sin(elapsed * 53.0 + 0.6) * amp * 0.7};
            shake = q.rotate(shLocal);
            Vec3 dirBody{std::cos(dirPitch) * std::cos(dirYaw), std::cos(dirPitch) * std::sin(dirYaw), -std::sin(dirPitch)};
            cam.pos = eye;
            cam.target = eye + q.rotate(dirBody) * 12.0 + shake;
            cam.up = q.rotate({0, 0, -1});
            cam.fovRad = 1.12;
        } else {
            // chase with look-offset orbit blend
            float dxPix = input.lookDX, dyPix = input.lookDY;
            lookYaw = std::max(-2.4, std::min(2.4, lookYaw + dxPix * 0.004));
            lookPitch = std::max(-1.1, std::min(1.3, lookPitch - dyPix * 0.004));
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
        }

        // ---- render scene
        SceneView view;
        view.aircraft = &aircraft;
        view.world = &world;
        view.weather = &aircraft.weather;
        view.camera = cam;
        view.cockpitView = (state == AppState::Flying && camMode == 1);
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
