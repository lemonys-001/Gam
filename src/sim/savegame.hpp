// ariFS persistence: settings + full flight state saved as human-readable text.
// Files live in the platform application-data directory (resolved by the app layer
// via SDL_GetPrefPath; headless/test builds fall back to $ARIFS_DATA_DIR or ./.arifs).
#pragma once
#include "aircraft.hpp"
#include <map>
#include <string>
#include <utility>

namespace arifs {

struct Settings {
    int graphicsPreset = 1;      // 0 Performance,1 Low,2 Medium,3 High,4 Ultra
    double renderScale = 1.0;
    bool shadows = true;
    double volume = 0.8;
    double sensitivity = 1.0;
    bool invertY = false;
    double deadzone = 0.06;
    bool touchControls = true;
    bool gyroControl = false;
    double touchOffsetX = 0, touchOffsetY = 0;  // customizable touch cluster offset
    double touchOpacity = 0.85;                 // touch-control overlay opacity (0.3..1)
    // Per-button touch layout offsets (name -> dx,dy pixels), drag-customizable.
    std::map<std::string, std::pair<double, double>> touchBtnOffsets;
    std::string lastAirportIcao = "KARI";
    std::string lastWeatherId = "Clear";
    double timeOfDay = 10.0;
    int lastAircraft = 0;
    bool pausedOnce = false;
};

std::string defaultDataDir();
bool saveSettingsFile(const std::string& path, const Settings& s);
bool loadSettingsFile(const std::string& path, Settings& s);

// Flight save/load (full dynamic + systems state).
bool saveFlightFile(const std::string& path, const Aircraft& ac, const std::string& label);
bool loadFlightFile(const std::string& path, Aircraft& ac);
bool flightFileLabel(const std::string& path, std::string& labelOut, std::string& whenOut);

}  // namespace arifs
