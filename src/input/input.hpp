// ariFS input: keyboard, mouse, joystick, gamepad, touch and optional gyro.
// Produces the sim ControlInput plus edge-triggered discrete actions consumed
// by the app layer. Touch axes are written by the UI layer (virtual sticks).
#pragma once
#include "../sim/types.hpp"
#include <array>
#include <vector>

namespace arifs {

enum class UiAction {
    None = 0,
    Gear, FlapDown, FlapUp, ParkingBrake, Autobrake,
    APMaster, ATH, APP, HDGMode, ALTMode, VSMode,
    HdgMinus, HdgPlus, AltMinus, AltPlus,
    CameraNext, CameraPrev, SeatToggle,
    Pause, SaveQuick, LoadQuick, ResetFlight,
    TimeNext, TimePrev, LandingLights,
    Engine1Start, Engine2Start, APU, Battery1, Battery2, ExtPower,
    FailEng1, FailEng2, FailHydBlue, FailGearStuck, FailAPU, ClearFailures,
    ReverserToggle, McduToggle,
    Count
};

struct InputSettings {
    double sensitivity = 1.0;
    bool invertY = false;
    double deadzone = 0.06;
    bool gyro = false;
};

struct FingerState {
    int id = -1;
    float x = 0, y = 0;      // pixels (window coords, y down)
    bool down = false;
};

class Input {
public:
    bool init();
    void shutdown();
    // Pump all SDL events. Returns false when the window close was requested.
    bool poll();
    void setSettings(const InputSettings& s) { settings_ = s; }
    const InputSettings& settings() const { return settings_; }

    const ControlInput& controls() const { return controls_; }
    ControlInput& mutableControls() { return controls_; }
    bool pressed(UiAction a) {
        bool v = edges_[(size_t)a];
        edges_[(size_t)a] = false;
        return v;
    }
    bool isDown(UiAction a) const { return level_[(size_t)a]; }
    void raiseEdge(UiAction a) { edges_[(size_t)a] = true; }  // used by UI touch buttons

    // pointer state for UI hit-testing (pixels, y down)
    float mouseX = 0, mouseY = 0;
    bool mouseDown = false;
    bool mouseClicked = false;   // edge: pressed this frame
    bool mouseReleased = false;  // edge
    std::array<FingerState, 8> fingers{};
    bool touchDown = false;      // any finger down edge info via fingers[]
    bool anyTouchSeen = false;
    // accumulated look drag (pixels) this frame; caller consumes
    float lookDX = 0, lookDY = 0;
    bool rightMouseDown = false;

    // touch-provided axes (written by UI virtual controls)
    double touchPitch = 0, touchRoll = 0, touchYaw = 0;
    bool touchStickActive = false;
    double touchThrottle = 0;
    bool touchThrottleActive = false;
    bool touchBrake = false;

    bool gamepadConnected() const { return pad_ != nullptr; }
    bool joystickConnected() const { return joy_ != nullptr; }

private:
    InputSettings settings_;
    ControlInput controls_;
    std::array<bool, (size_t)UiAction::Count> edges_{};
    std::array<bool, (size_t)UiAction::Count> level_{};
    bool keyDown_[512] = {};
    bool quitRequested_ = false;
    bool started_ = false;

    void* pad_ = nullptr;   // SDL_Gamepad*
    void* joy_ = nullptr;   // SDL_Joystick*
    void* sensor_ = nullptr;  // SDL_Sensor* (accelerometer) for optional tilt assist
    float joyAxis_[8] = {};
    float padAxis_[6] = {};
    bool padBtn_[16] = {};
    bool joyBtn_[16] = {};
    bool padPrev_[16] = {};
    bool joyPrev_[16] = {};
    double smoothPitch_ = 0, smoothRoll_ = 0, smoothYaw_ = 0;
    double gyroPitch_ = 0, gyroRoll_ = 0;
    bool mouseHeld_ = false;
    bool touchThrottleInit_ = false;
};

}  // namespace arifs
