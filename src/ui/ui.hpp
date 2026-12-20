// ariFS user interface: native immediate-mode UI painted on a CPU canvas and
// presented as a textured quad by the renderer. Screens: main menu, flight
// setup, settings, controls reference, in-flight HUD (with touch controls),
// and pause menu. All buttons are functional and wired to the sim/app state.
#pragma once
#include "../audio/audio.hpp"
#include "../input/input.hpp"
#include "../render/renderer.hpp"
#include "../sim/savegame.hpp"
#include "../sim/systems.hpp"
#include "../sim/types.hpp"
#include <string>

namespace arifs {

enum class UiScreen { Menu, Setup, Settings, Controls, Flight, Pause, Mcdu };

struct UiFrameData {
    const Telemetry* tm = nullptr;
    const A320Systems* sys = nullptr;
    const WeatherState* wx = nullptr;
    const World* world = nullptr;
    float fps = 0;
    double altFt = 0;
    double throttle = 0;
    int cameraMode = 0;  // 0 chase, 1 cockpit
    bool landingLights = false;
    bool inFlight = false;
    bool hasSave = false;
    std::string saveLabel;
};

struct UiActionsOut {
    bool startFlight = false;
    int startAirport = 0;
    int startMode = 0;  // 0 cold & dark, 1 ready for takeoff, 2 final approach
    std::string weatherId = "Clear";
    double timeOfDay = 10.0;
    bool resume = false;
    bool openMcdu = false;
    bool closeMcdu = false;
    std::string mcduInput;   // keypad characters queued this frame
    int mcduPage = -1;       // -1 none, else FmsState::Page
    bool mcduExec = false, mcduDel = false, mcduClr = false;
    bool saveFlight = false;
    bool loadFlight = false;
    bool restartFlight = false;
    bool toMenu = false;
    bool quitApp = false;
    bool autoPreset = false;
    int failKind = -1;
    bool clearFailures = false;
    std::string newWeatherId;  // live weather change (empty = none)
    double newTimeOfDay = -1;  // live clock change (<0 = none)
};

class UI {
public:
    bool init(Input* input);
    void resize(int w, int h);
    UiActionsOut frame(const UiFrameData& d, Renderer& renderer);
    void setScreen(UiScreen s) { screen_ = s; }
    void setAudio(Audio* a) { audio_ = a; }
    UiScreen screen() const { return screen_; }
    void openSettings(UiScreen back) {
        settingsBack_ = back;
        screen_ = UiScreen::Settings;
    }
    Settings settings;  // working copy; App reads after frames when dirty
    bool settingsDirty() const { return settingsDirty_; }
    void clearSettingsDirty() { settingsDirty_ = false; }
    // remembered setup selections (also persisted into settings by App)
    int setupAirport() const { return setupAirport_; }
    int setupWeather() const { return setupWeather_; }
    int setupMode() const { return setupMode_; }
    void setSetupFromSettings(const Settings& s, const World& world);

private:
    struct Pt { float x = 0, y = 0; };
    Input* input_ = nullptr;
    Audio* audio_ = nullptr;
    Canvas canvas_;
    int winW_ = 1280, winH_ = 800;
    float S_ = 1.0f;  // UI scale
    UiScreen screen_ = UiScreen::Menu;
    UiScreen settingsBack_ = UiScreen::Menu;
    bool settingsDirty_ = false;
    int setupAirport_ = 0, setupWeather_ = 0, setupMode_ = 0;
    double setupTod_ = 10.0;
    double pauseTod_ = -1;  // <0 = not initialized from current weather yet
    bool prevFingerDown_[8] = {};
    // touch widgets
    int joyFinger_ = -1;
    float joyBaseX_ = 0, joyBaseY_ = 0;
    int thrFinger_ = -1;
    bool layoutEdit_ = false;
    int editFinger_ = -1;
    std::string editLabel_;
    float editGrabDX_ = 0, editGrabDY_ = 0;
    int rudFinger_ = -1;
    std::string activeSlider_;

    // pointer helpers
    bool fingerDownEdge(int i) const;
    bool anyFingerDown() const;
    Pt primaryPos() const;        // mouse if down/hovering UI, else first active finger (pixels)
    bool primaryDown() const;
    bool pointerClickedAt(float x, float y, float w, float h) const;
    bool pointerDownAt(float x, float y, float w, float h) const;

    // widget helpers (draw + interact). Coordinates in canvas pixels.
    bool button(float x, float y, float w, float h, const std::string& label, bool primary = false,
                bool enabled = true, bool danger = false);
    bool segmented(float x, float y, float w, float h, const std::vector<std::string>& labels, int& selected);
    double slider(const std::string& id, float x, float y, float w, double value, double vmin, double vmax);
    bool toggleWidget(float x, float y, float w, const std::string& label, bool& value);
    void panel(float x, float y, float w, float h, uint32_t fill, uint32_t border);
    void chip(float x, float y, const std::string& label, uint32_t color, bool filled);
    float textW(const std::string& s, float size, bool bold) { return canvas_.textWidth(s, size, bold); }

    void drawMenu(const UiFrameData& d, UiActionsOut& out);
    void drawSetup(const UiFrameData& d, UiActionsOut& out);
    void drawSettings(const UiFrameData& d, UiActionsOut& out);
    void drawControls(const UiFrameData& d, UiActionsOut& out);
    void drawFlightHud(const UiFrameData& d, UiActionsOut& out);
    void drawPause(const UiFrameData& d, UiActionsOut& out);
    void drawTouchControls(const UiFrameData& d, UiActionsOut& out);
    void drawMcdu(const UiFrameData& d, UiActionsOut& out);
};

}  // namespace arifs
