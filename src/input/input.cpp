// ariFS input implementation (SDL3). See input.hpp for the control scheme.
#include "input.hpp"
#include <SDL3/SDL.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace arifs {
namespace {

bool mapScancode(SDL_Scancode sc, UiAction& out) {
    switch (sc) {
        case SDL_SCANCODE_G: out = UiAction::Gear; return true;
        case SDL_SCANCODE_R: out = UiAction::ReverserToggle; return true;
        case SDL_SCANCODE_M: out = UiAction::McduToggle; return true;
        case SDL_SCANCODE_F: out = UiAction::FlapDown; return true;
        case SDL_SCANCODE_V: out = UiAction::CameraNext; return true;
        case SDL_SCANCODE_SPACE: out = UiAction::ParkingBrake; return true;
        case SDL_SCANCODE_1: out = UiAction::APMaster; return true;
        case SDL_SCANCODE_2: out = UiAction::ATH; return true;
        case SDL_SCANCODE_3: out = UiAction::APP; return true;
        case SDL_SCANCODE_4: out = UiAction::HDGMode; return true;
        case SDL_SCANCODE_5: out = UiAction::ALTMode; return true;
        case SDL_SCANCODE_6: out = UiAction::VSMode; return true;
        case SDL_SCANCODE_LEFTBRACKET: out = UiAction::HdgMinus; return true;
        case SDL_SCANCODE_RIGHTBRACKET: out = UiAction::HdgPlus; return true;
        case SDL_SCANCODE_SEMICOLON: out = UiAction::AltMinus; return true;
        case SDL_SCANCODE_APOSTROPHE: out = UiAction::AltPlus; return true;
        case SDL_SCANCODE_ESCAPE: out = UiAction::Pause; return true;
        case SDL_SCANCODE_P: out = UiAction::Pause; return true;
        case SDL_SCANCODE_F5: out = UiAction::SaveQuick; return true;
        case SDL_SCANCODE_F9: out = UiAction::LoadQuick; return true;
        case SDL_SCANCODE_F2: out = UiAction::ResetFlight; return true;
        case SDL_SCANCODE_T: out = UiAction::TimeNext; return true;
        case SDL_SCANCODE_L: out = UiAction::LandingLights; return true;
        case SDL_SCANCODE_7: out = UiAction::Battery1; return true;
        case SDL_SCANCODE_8: out = UiAction::Battery2; return true;
        case SDL_SCANCODE_9: out = UiAction::ExtPower; return true;
        case SDL_SCANCODE_0: out = UiAction::APU; return true;
        case SDL_SCANCODE_Z: out = UiAction::Engine1Start; return true;
        case SDL_SCANCODE_X: out = UiAction::Engine2Start; return true;
        case SDL_SCANCODE_C: out = UiAction::APU; return true;
        default: return false;
    }
}

double applyDeadzone(double v, double dz) {
    double a = std::abs(v);
    if (a < dz) return 0.0;
    double s = std::min(1.0, (a - dz) / std::max(1e-6, 1.0 - dz));
    return v < 0 ? -s : s;
}

}  // namespace

bool Input::init() {
    started_ = true;
    // open first gamepad / joystick found (SDL3 id-based API)
    int nJoy = 0;
    SDL_JoystickID* joyIds = SDL_GetJoysticks(&nJoy);
    for (int i = 0; i < nJoy; i++) {
        if (SDL_IsGamepad(joyIds[i])) {
            pad_ = SDL_OpenGamepad(joyIds[i]);
            if (pad_) break;
        }
    }
    if (!pad_) {
        for (int i = 0; i < nJoy; i++) {
            joy_ = SDL_OpenJoystick(joyIds[i]);
            if (joy_) break;
        }
    }
    SDL_free(joyIds);
    // optional accelerometer for tilt-assist (touch devices)
    int nSens = 0;
    SDL_SensorID* sensIds = SDL_GetSensors(&nSens);
    if (nSens > 0 && sensIds) sensor_ = SDL_OpenSensor(sensIds[0]);
    SDL_free(sensIds);
    controls_.throttle = 0.0;
    controls_.parkingBrake = false;
    return true;
}

void Input::shutdown() {
    if (pad_) { SDL_CloseGamepad((SDL_Gamepad*)pad_); pad_ = nullptr; }
    if (joy_) { SDL_CloseJoystick((SDL_Joystick*)joy_); joy_ = nullptr; }
    if (sensor_) { SDL_CloseSensor((SDL_Sensor*)sensor_); sensor_ = nullptr; }
}

bool Input::poll() {
    edges_.fill(false);
    mouseClicked = false;
    mouseReleased = false;
    lookDX = 0;
    lookDY = 0;
    quitRequested_ = false;
    bool shiftHeld = false;
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
        switch (ev.type) {
            case SDL_EVENT_QUIT:
                quitRequested_ = true;
                break;
            case SDL_EVENT_KEY_DOWN: {
                SDL_Scancode sc = ev.key.scancode;
                if (sc < 512) keyDown_[(size_t)sc] = true;
                SDL_Keymod mod = SDL_GetModState();
                shiftHeld = (mod & SDL_KMOD_SHIFT) != 0;
                if (ev.key.repeat) break;
                UiAction a;
                if (sc == SDL_SCANCODE_F && shiftHeld) {
                    edges_[(size_t)UiAction::FlapUp] = true;
                } else if (sc == SDL_SCANCODE_V && shiftHeld) {
                    edges_[(size_t)UiAction::CameraPrev] = true;
                } else if (sc == SDL_SCANCODE_T && shiftHeld) {
                    edges_[(size_t)UiAction::TimePrev] = true;
                } else if (sc == SDL_SCANCODE_C && shiftHeld) {
                    edges_[(size_t)UiAction::SeatToggle] = true;
                } else if (mapScancode(sc, a)) {
                    edges_[(size_t)a] = true;
                    level_[(size_t)a] = true;
                }
                break;
            }
            case SDL_EVENT_KEY_UP: {
                SDL_Scancode sc = ev.key.scancode;
                if (sc < 512) keyDown_[(size_t)sc] = false;
                UiAction a;
                if (mapScancode(sc, a)) level_[(size_t)a] = false;
                break;
            }
            case SDL_EVENT_MOUSE_MOTION: {
                float dx = ev.motion.xrel, dy = ev.motion.yrel;
                mouseX = ev.motion.x;
                mouseY = ev.motion.y;
                if (mouseHeld_ || ev.motion.state & SDL_BUTTON_RMASK) {
                    lookDX += dx;
                    lookDY += dy;
                }
                break;
            }
            case SDL_EVENT_MOUSE_BUTTON_DOWN: {
                mouseX = ev.button.x;
                mouseY = ev.button.y;
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    mouseDown = true;
                    mouseClicked = true;
                    mouseHeld_ = true;
                }
                if (ev.button.button == SDL_BUTTON_RIGHT) rightMouseDown = true;
                break;
            }
            case SDL_EVENT_MOUSE_BUTTON_UP: {
                mouseX = ev.button.x;
                mouseY = ev.button.y;
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    mouseDown = false;
                    mouseReleased = true;
                    mouseHeld_ = false;
                }
                if (ev.button.button == SDL_BUTTON_RIGHT) rightMouseDown = false;
                break;
            }
            case SDL_EVENT_MOUSE_WHEEL: {
                // mouse wheel drives throttle
                controls_.throttle = std::max(0.0, std::min(1.0, controls_.throttle - ev.wheel.y * 0.05));
                break;
            }
            case SDL_EVENT_FINGER_DOWN:
            case SDL_EVENT_FINGER_MOTION:
            case SDL_EVENT_FINGER_UP: {
                anyTouchSeen = true;
                SDL_FingerID id = ev.tfinger.fingerID;
                float fx = ev.tfinger.x, fy = ev.tfinger.y;
                // tfinger coords are normalized 0..1 of the window; the UI layer multiplies
                // by its canvas size (fingers[].x/y stay normalized).
                int slot = -1;
                for (int i = 0; i < 8; i++) if (fingers[i].id == id) slot = i;
                if (slot < 0) {
                    for (int i = 0; i < 8; i++) if (!fingers[i].down) { slot = i; break; }
                }
                if (slot >= 0) {
                    fingers[slot].id = (int)id;
                    fingers[slot].x = fx;
                    fingers[slot].y = fy;
                    fingers[slot].down = ev.type != SDL_EVENT_FINGER_UP;
                }
                touchDown = ev.type != SDL_EVENT_FINGER_UP;
                break;
            }
            case SDL_EVENT_GAMEPAD_ADDED: {
                if (!pad_) pad_ = SDL_OpenGamepad(ev.gdevice.which);
                break;
            }
            case SDL_EVENT_GAMEPAD_REMOVED: {
                if (pad_ && SDL_GetGamepadID((SDL_Gamepad*)pad_) == ev.gdevice.which) {
                    SDL_CloseGamepad((SDL_Gamepad*)pad_);
                    pad_ = nullptr;
                }
                break;
            }
            default:
                break;
        }
    }
    (void)shiftHeld;

    // ---- read current gamepad/joystick state
    if (pad_) {
        SDL_Gamepad* gp = (SDL_Gamepad*)pad_;
        padAxis_[0] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_LEFTX) / 32767.0f;
        padAxis_[1] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_LEFTY) / 32767.0f;
        padAxis_[2] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_RIGHTX) / 32767.0f;
        padAxis_[3] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) / 32767.0f;
        padAxis_[4] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_LEFT_TRIGGER) / 32767.0f;
        padAxis_[5] = SDL_GetGamepadAxis(gp, SDL_GAMEPAD_AXIS_RIGHTY) / 32767.0f;
        for (int i = 0; i < 16; i++) padBtn_[i] = SDL_GetGamepadButton(gp, (SDL_GamepadButton)i);
        // edge buttons
        auto padEdge = [&](int btn, UiAction a) {
            if (padBtn_[btn] && !padPrev_[btn]) edges_[(size_t)a] = true;
        };
        padEdge(SDL_GAMEPAD_BUTTON_SOUTH, UiAction::Gear);
        padEdge(SDL_GAMEPAD_BUTTON_EAST, UiAction::FlapDown);
        padEdge(SDL_GAMEPAD_BUTTON_NORTH, UiAction::FlapUp);
        padEdge(SDL_GAMEPAD_BUTTON_WEST, UiAction::CameraNext);
        padEdge(SDL_GAMEPAD_BUTTON_START, UiAction::Pause);
        padEdge(SDL_GAMEPAD_BUTTON_BACK, UiAction::APMaster);
        padEdge(SDL_GAMEPAD_BUTTON_DPAD_UP, UiAction::AltPlus);
        padEdge(SDL_GAMEPAD_BUTTON_DPAD_DOWN, UiAction::AltMinus);
        padEdge(SDL_GAMEPAD_BUTTON_DPAD_LEFT, UiAction::HdgMinus);
        padEdge(SDL_GAMEPAD_BUTTON_DPAD_RIGHT, UiAction::HdgPlus);
        for (int i = 0; i < 16; i++) padPrev_[i] = padBtn_[i];
    }
    if (joy_) {
        SDL_Joystick* js = (SDL_Joystick*)joy_;
        int na = SDL_GetNumJoystickAxes(js);
        for (int i = 0; i < std::min(8, na); i++) joyAxis_[i] = SDL_GetJoystickAxis(js, i) / 32767.0f;
        int nb = SDL_GetNumJoystickButtons(js);
        for (int i = 0; i < std::min(16, nb); i++) joyBtn_[i] = SDL_GetJoystickButton(js, i);
        auto joyEdge = [&](int btn, UiAction a) {
            if (btn < 16 && joyBtn_[btn] && !joyPrev_[btn]) edges_[(size_t)a] = true;
        };
        joyEdge(0, UiAction::Gear);
        joyEdge(1, UiAction::FlapDown);
        joyEdge(2, UiAction::FlapUp);
        joyEdge(3, UiAction::CameraNext);
        joyEdge(4, UiAction::APMaster);
        joyEdge(5, UiAction::Pause);
        joyEdge(7, UiAction::Autobrake);
        for (int i = 0; i < 16; i++) joyPrev_[i] = joyBtn_[i];
    }
    // gyro/accel tilt assist
    gyroPitch_ = gyroRoll_ = 0;
    if (settings_.gyro && sensor_) {
        float xyz[3] = {0, 0, 0};
        if (SDL_GetSensorData((SDL_Sensor*)sensor_, xyz, 3)) {
            // landscape phone: x right, y up-ish gravity component
            gyroRoll_ = std::max(-1.0, std::min(1.0, xyz[0] / 9.81));
            gyroPitch_ = std::max(-1.0, std::min(1.0, -xyz[1] / 9.81));
        }
    }

    // ---- keyboard continuous axes (smoothed)
    auto key = [&](SDL_Scancode a, SDL_Scancode b) {
        double t = 0;
        if (keyDown_[(size_t)a]) t -= 1.0;
        if (keyDown_[(size_t)b]) t += 1.0;
        return t;
    };
    double tgtPitch = key(SDL_SCANCODE_W, SDL_SCANCODE_S) + key(SDL_SCANCODE_UP, SDL_SCANCODE_DOWN);
    double tgtRoll = key(SDL_SCANCODE_A, SDL_SCANCODE_D) + key(SDL_SCANCODE_LEFT, SDL_SCANCODE_RIGHT);
    double tgtYaw = key(SDL_SCANCODE_Q, SDL_SCANCODE_E) + key(SDL_SCANCODE_COMMA, SDL_SCANCODE_PERIOD);
    tgtPitch = std::max(-1.0, std::min(1.0, tgtPitch));
    tgtRoll = std::max(-1.0, std::min(1.0, tgtRoll));
    tgtYaw = std::max(-1.0, std::min(1.0, tgtYaw));
    double rate = 7.0 / 60.0;  // per-frame approach at ~60fps (poll called per frame)
    smoothPitch_ += std::max(-rate, std::min(rate, tgtPitch - smoothPitch_));
    smoothRoll_ += std::max(-rate, std::min(rate, tgtRoll - smoothRoll_));
    smoothYaw_ += std::max(-rate, std::min(rate, tgtYaw - smoothYaw_));

    double dz = settings_.deadzone;
    double sens = settings_.sensitivity;
    double pitch = smoothPitch_ * sens;
    double roll = smoothRoll_ * sens;
    double yaw = smoothYaw_ * sens;
    if (settings_.invertY) pitch = -pitch;
    // joystick/gamepad override-add
    if (joy_) {
        double jp = applyDeadzone(-joyAxis_[1], dz) * sens;
        double jr = applyDeadzone(joyAxis_[0], dz) * sens;
        if (std::abs(jp) > 0.01) pitch = jp;
        if (std::abs(jr) > 0.01) roll = jr;
        if (std::abs(joyAxis_[2]) > dz && SDL_GetNumJoystickAxes((SDL_Joystick*)joy_) > 2)
            controls_.throttle = std::max(0.0, std::min(1.0, (joyAxis_[2] + 1.0) * 0.5));
    }
    if (pad_) {
        double gp2 = applyDeadzone(-padAxis_[1], dz) * sens;
        if (settings_.invertY) gp2 = -gp2;
        double gr2 = applyDeadzone(padAxis_[0], dz) * sens;
        if (std::abs(gp2) > 0.01) pitch = gp2;
        if (std::abs(gr2) > 0.01) roll = gr2;
        yaw += applyDeadzone(padAxis_[2], dz) * sens;
        // triggers: RT throttle up, LT throttle down (rate per frame)
        controls_.throttle = std::max(0.0, std::min(1.0, controls_.throttle + (padAxis_[3] - padAxis_[4]) * 0.02));
    }
    // touch axes override when active
    if (touchStickActive) {
        pitch = touchPitch * sens;
        roll = touchRoll * sens;
        yaw = touchYaw * sens;
        if (settings_.invertY) pitch = -pitch;
    } else if (settings_.gyro) {
        pitch += gyroPitch_ * 0.7;
        roll += gyroRoll_ * 0.7;
    }
    if (touchThrottleActive) controls_.throttle = touchThrottle;

    controls_.pitch = std::max(-1.0, std::min(1.0, pitch));
    controls_.roll = std::max(-1.0, std::min(1.0, roll));
    controls_.yaw = std::max(-1.0, std::min(1.0, yaw));

    // throttle keys
    if (keyDown_[(size_t)SDL_SCANCODE_PAGEUP]) controls_.throttle = std::min(1.0, controls_.throttle + 0.012);
    if (keyDown_[(size_t)SDL_SCANCODE_PAGEDOWN]) controls_.throttle = std::max(0.0, controls_.throttle - 0.012);
    // speedbrake lever keys (- / =)
    if (keyDown_[(size_t)SDL_SCANCODE_MINUS]) controls_.speedbrake = std::max(0.0, controls_.speedbrake - 0.02);
    if (keyDown_[(size_t)SDL_SCANCODE_EQUALS]) controls_.speedbrake = std::min(1.0, controls_.speedbrake + 0.02);
    // brakes: B hold / touch / gamepad west held? (west is camera edge) use south button is gear; use pad axis LT when throttle near 0 handled by sim (brake only when lever idle? systems: brake pedal separate) — B key + touch:
    bool brakeHeld = keyDown_[(size_t)SDL_SCANCODE_B] || touchBrake;
    if (joy_ && SDL_GetNumJoystickButtons((SDL_Joystick*)joy_) > 6 && joyBtn_[6]) brakeHeld = true;
    controls_.brake = brakeHeld ? 1.0 : 0.0;
    // parking brake toggled on action edge (App may also toggle; keep single source here mirror)
    if (edges_[(size_t)UiAction::ParkingBrake]) controls_.parkingBrake = !controls_.parkingBrake;

    return !quitRequested_;
}

}  // namespace arifs
